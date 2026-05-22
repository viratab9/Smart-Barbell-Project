//
//  BluetoothManager.swift
//  Smart Barbell
//
//  Created by Baylor Virata on 5/15/26.
//

import Combine
import CoreBluetooth
import Foundation

// BluetoothManager owns the whole data path from BLE to the SwiftUI screen:
// 1. scan for the Nordic UART Service
// 2. connect to the BLE module
// 3. receive CSV packets from the STM32
// 4. parse IMU/battery values
// 5. estimate tilt and bar velocity for display
final class BluetoothManager: NSObject, ObservableObject {
    // These @Published values are watched by ContentView. Whenever one changes,
    // SwiftUI refreshes the parts of the screen that use that value.
    @Published var statusText = "Not connected"
    @Published var latestPacket = ""
    @Published var axMg = 0
    @Published var ayMg = 0
    @Published var azMg = 0
    @Published var gxMdps = 0
    @Published var gyMdps = 0
    @Published var gzMdps = 0
    @Published var batteryMv = 0
    @Published var notificationCount = 0
    @Published var byteCount = 0
    @Published var currentVelocityMetersPerSecond = 0.0
    @Published var peakVelocityMetersPerSecond = 0.0
    @Published var meanVelocityMetersPerSecond = 0.0
    @Published var repIsActive = false
    @Published var repCount = 0
    
    // Unit conversions for display. The STM32 sends accelerometer data in mg
    // and gyro data in mdps, so the app converts them into common SI units.
    var axMetersPerSecondSquared: Double { Double(axMg) * 0.00980665 }
    var ayMetersPerSecondSquared: Double { Double(ayMg) * 0.00980665 }
    var azMetersPerSecondSquared: Double { Double(azMg) * 0.00980665 }
    var gxDegreesPerSecond: Double { Double(gxMdps) / 1000.0 }
    var gyDegreesPerSecond: Double { Double(gyMdps) / 1000.0 }
    var gzDegreesPerSecond: Double { Double(gzMdps) / 1000.0 }
    var batteryVolts: Double { Double(batteryMv) / 1000.0 }
    
    // Roll and pitch are simple accelerometer-based tilt estimates.
    // They work best when the bar is still or moving slowly because the
    // accelerometer is then mostly measuring gravity.
    var rollDegrees: Double {
        atan2(Double(ayMg), Double(azMg)) * 180.0 / .pi
    }
    
    var pitchDegrees: Double {
        let ay = Double(ayMg)
        let az = Double(azMg)
        return atan2(-Double(axMg), sqrt(ay * ay + az * az)) * 180.0 / .pi
    }
    
    // Core Bluetooth objects. CBCentralManager represents the iPhone as the
    // central device. CBPeripheral represents the Nordic UART BLE module.
    private var centralManager: CBCentralManager!
    private var uartPeripheral: CBPeripheral?
    private var notifyCharacteristic: CBCharacteristic?
    
    // Incoming BLE data can arrive in partial chunks, so the app buffers text
    // until it sees a complete line ending or a complete 7-field CSV packet.
    private var receiveBuffer = ""
    
    // Raw packet/byte counters are kept separately from @Published display
    // values so the BLE stream can be fast without repainting the UI every time.
    private var totalNotificationCount = 0
    private var totalByteCount = 0
    
    // Pending values hold the most recent parsed packet. The UI receives these
    // values only when updateDisplayIfNeeded allows another screen refresh.
    private var pendingLatestPacket = ""
    private var pendingAxMg = 0
    private var pendingAyMg = 0
    private var pendingAzMg = 0
    private var pendingGxMdps = 0
    private var pendingGyMdps = 0
    private var pendingGzMdps = 0
    private var pendingBatteryMv = 0
    private var lastDisplayUpdate = Date.distantPast
    
    // Simple low-pass filtered acceleration in mg. This smooths vibration and
    // noise before the app estimates velocity.
    private var filteredAxMg = 0.0
    private var filteredAyMg = 0.0
    private var filteredAzMg = 0.0
    private var hasFilteredSample = false
    
    // Velocity and rep-tracking state. Velocity is estimated by integrating
    // acceleration over time during a detected rep.
    private var lastVelocityUpdate: Date?
    private var velocityMetersPerSecond = 0.0
    private var peakVelocityForCurrentRep = 0.0
    private var velocitySumForCurrentRep = 0.0
    private var velocitySampleCountForCurrentRep = 0
    private var isRepActive = false
    private var completedRepCount = 0
    private var quietSampleCount = 0
    
    // Nordic UART Service UUIDs. The STM32 sends UART text to the nRF52840,
    // and the iPhone receives that text from the NUS TX notify characteristic.
    private let nusServiceUUID = CBUUID(string: "6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
    private let nusTxCharacteristicUUID = CBUUID(string: "6E400003-B5A3-F393-E0A9-E50E24DCCA9E")

    // Tuning constants. These are intentionally simple for the prototype and
    // can be adjusted after comparing app readings to video or another reference.
    private let displayUpdateInterval = 0.10
    private let filterAlpha = 0.15
    private let repStartAccelerationThreshold = 0.35
    private let repStopAccelerationThreshold = 0.15
    private let repStopVelocityThreshold = 0.05
    private let quietSamplesNeeded = 12

    override init() {
        super.init()

        // Passing queue: nil makes Core Bluetooth call delegate methods on the
        // main queue, which is convenient because SwiftUI state updates also
        // need to happen on the main thread.
        centralManager = CBCentralManager(delegate: self, queue: nil)
    }

    // Starts scanning for peripherals that advertise the Nordic UART Service.
    // This keeps the scan focused on the barbell BLE module instead of every
    // nearby Bluetooth device.
    func startScanning() {
        guard centralManager.state == .poweredOn else {
            statusText = "Bluetooth is not ready"
            return
        }

        statusText = "Scanning..."
        centralManager.scanForPeripherals(withServices: [nusServiceUUID], options: nil)
    }

    // Disconnects from the current BLE module, if one is connected.
    func disconnect() {
        if let uartPeripheral {
            centralManager.cancelPeripheralConnection(uartPeripheral)
        }
    }

    // Clears velocity/rep statistics without disconnecting from BLE. This is
    // useful during testing when starting a fresh set or trial.
    func resetVelocityStats() {
        velocityMetersPerSecond = 0.0
        peakVelocityForCurrentRep = 0.0
        velocitySumForCurrentRep = 0.0
        velocitySampleCountForCurrentRep = 0
        isRepActive = false
        completedRepCount = 0
        quietSampleCount = 0
        lastVelocityUpdate = nil
        currentVelocityMetersPerSecond = 0.0
        peakVelocityMetersPerSecond = 0.0
        meanVelocityMetersPerSecond = 0.0
        repIsActive = false
        repCount = 0
    }

    // Called whenever the BLE notify characteristic sends bytes to the phone.
    // The data is UTF-8 text from the STM32, but BLE can split text across
    // notifications, so this function reconstructs full CSV lines.
    private func handleReceivedData(_ data: Data) {
        totalNotificationCount += 1
        totalByteCount += data.count

        guard let text = String(data: data, encoding: .utf8) else {
            pendingLatestPacket = "Received \(data.count) non-UTF8 bytes"
            updateDisplayIfNeeded(force: true)
            return
        }

        receiveBuffer += text

        while let newlineRange = receiveBuffer.rangeOfCharacter(from: .newlines) {
            let line = String(receiveBuffer[..<newlineRange.lowerBound])
                .trimmingCharacters(in: .whitespacesAndNewlines)

            receiveBuffer.removeSubrange(...newlineRange.lowerBound)

            if !line.isEmpty {
                parsePacket(line)
            }
        }

        let bufferedLine = receiveBuffer.trimmingCharacters(in: .whitespacesAndNewlines)
        if looksLikeCompletePacket(bufferedLine) {
            parsePacket(bufferedLine)
            receiveBuffer.removeAll()
        }

        updateDisplayIfNeeded()
    }

    // Converts one CSV packet into numeric values. Expected packet format:
    // ax_mg,ay_mg,az_mg,gx_mdps,gy_mdps,gz_mdps,batt_mV
    private func parsePacket(_ line: String) {
        let parts = line.split(separator: ",")

        guard parts.count >= 6 else {
            return
        }

        pendingLatestPacket = line
        pendingAxMg = Int(parts[0]) ?? 0
        pendingAyMg = Int(parts[1]) ?? 0
        pendingAzMg = Int(parts[2]) ?? 0
        pendingGxMdps = Int(parts[3]) ?? 0
        pendingGyMdps = Int(parts[4]) ?? 0
        pendingGzMdps = Int(parts[5]) ?? 0

        if parts.count >= 7 {
            pendingBatteryMv = Int(parts[6]) ?? 0
        }

        updateFilteredAcceleration()
        updateVelocityEstimate()
    }

    // Some BLE notifications may arrive as exactly one complete CSV packet
    // without a newline. This helper detects that case.
    private func looksLikeCompletePacket(_ line: String) -> Bool {
        let parts = line.split(separator: ",")
        return parts.count >= 7 && parts.prefix(7).allSatisfy { Int($0) != nil }
    }

    // Publishes pending values to SwiftUI at about 10 Hz. The BLE stream may be
    // around 100 Hz, so throttling display updates keeps the UI smooth and avoids
    // unnecessary redraw work.
    private func updateDisplayIfNeeded(force: Bool = false) {
        let now = Date()
        guard force || now.timeIntervalSince(lastDisplayUpdate) >= displayUpdateInterval else {
            return
        }

        latestPacket = pendingLatestPacket
        axMg = pendingAxMg
        ayMg = pendingAyMg
        azMg = pendingAzMg
        gxMdps = pendingGxMdps
        gyMdps = pendingGyMdps
        gzMdps = pendingGzMdps
        batteryMv = pendingBatteryMv
        currentVelocityMetersPerSecond = abs(velocityMetersPerSecond)
        peakVelocityMetersPerSecond = peakVelocityForCurrentRep
        meanVelocityMetersPerSecond = meanVelocityForCurrentRep()
        repIsActive = isRepActive
        repCount = completedRepCount
        notificationCount = totalNotificationCount
        byteCount = totalByteCount
        lastDisplayUpdate = now
    }

    // Low-pass filters the latest acceleration sample. This reduces noise and
    // vibration before estimating bar acceleration and velocity.
    private func updateFilteredAcceleration() {
        let ax = Double(pendingAxMg)
        let ay = Double(pendingAyMg)
        let az = Double(pendingAzMg)

        if hasFilteredSample {
            filteredAxMg += filterAlpha * (ax - filteredAxMg)
            filteredAyMg += filterAlpha * (ay - filteredAyMg)
            filteredAzMg += filterAlpha * (az - filteredAzMg)
        } else {
            filteredAxMg = ax
            filteredAyMg = ay
            filteredAzMg = az
            hasFilteredSample = true
        }
    }

    // Early prototype acceleration estimate. It uses the magnitude of the
    // filtered acceleration vector, subtracts 1 g, and converts mg to m/s2.
    // This is useful for first velocity testing, but later I should replace it
    // with gravity-corrected vertical acceleration from orientation fusion.
    private func estimateBarAcceleration() -> Double {
        let magnitudeMg = sqrt(
            filteredAxMg * filteredAxMg +
            filteredAyMg * filteredAyMg +
            filteredAzMg * filteredAzMg
        )

        return (magnitudeMg - 1000.0) * 0.00980665
    }

    // Integrates acceleration over time to estimate velocity. It also detects a
    // rough "rep active" window using acceleration thresholds, then tracks current,
    // peak, and mean speed during that window.
    private func updateVelocityEstimate() {
        let now = Date()
        defer { lastVelocityUpdate = now }

        guard let lastVelocityUpdate else {
            return
        }

        let dt = now.timeIntervalSince(lastVelocityUpdate)
        guard dt > 0.001 && dt < 0.05 else {
            return
        }

        let acceleration = estimateBarAcceleration()
        let accelerationMagnitude = abs(acceleration)

        if !isRepActive && accelerationMagnitude > repStartAccelerationThreshold {
            isRepActive = true
            quietSampleCount = 0
            velocityMetersPerSecond = 0.0
            peakVelocityForCurrentRep = 0.0
            velocitySumForCurrentRep = 0.0
            velocitySampleCountForCurrentRep = 0
        }

        guard isRepActive else {
            velocityMetersPerSecond = 0.0
            return
        }

        velocityMetersPerSecond += acceleration * dt

        if accelerationMagnitude < repStopAccelerationThreshold {
            quietSampleCount += 1
            velocityMetersPerSecond *= 0.94
        } else {
            quietSampleCount = 0
        }

        let speed = abs(velocityMetersPerSecond)
        peakVelocityForCurrentRep = max(peakVelocityForCurrentRep, speed)
        velocitySumForCurrentRep += speed
        velocitySampleCountForCurrentRep += 1

        if quietSampleCount >= quietSamplesNeeded && speed < repStopVelocityThreshold {
            isRepActive = false
            velocityMetersPerSecond = 0.0
            quietSampleCount = 0
            completedRepCount += 1
        }
    }

    // Mean velocity is the average speed over the currently active or most
    // recently completed rep window.
    private func meanVelocityForCurrentRep() -> Double {
        guard velocitySampleCountForCurrentRep > 0 else {
            return 0.0
        }

        return velocitySumForCurrentRep / Double(velocitySampleCountForCurrentRep)
    }
}

// CBCentralManagerDelegate handles iPhone-level Bluetooth events:
// Bluetooth state changes, device discovery, connection, and disconnection.
extension BluetoothManager: CBCentralManagerDelegate {
    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        switch central.state {
        case .poweredOn:
            statusText = "Bluetooth ready"
        case .poweredOff:
            statusText = "Bluetooth is off"
        case .unauthorized:
            statusText = "Bluetooth permission denied"
        case .unsupported:
            statusText = "Bluetooth unsupported"
        default:
            statusText = "Bluetooth unavailable"
        }
    }
    
    // Called when the scan finds a peripheral advertising the Nordic UART Service.
    // This prototype connects to the first matching device it sees.
    func centralManager(
        _ central: CBCentralManager,
        didDiscover peripheral: CBPeripheral,
        advertisementData: [String: Any],
        rssi RSSI: NSNumber
    ) {
        statusText = "Found device, connecting..."
        uartPeripheral = peripheral
        uartPeripheral?.delegate = self
        
        centralManager.stopScan()
        centralManager.connect(peripheral, options: nil)
    }
    
    // Once connected, ask the peripheral for its Nordic UART Service.
    func centralManager(
        _ central: CBCentralManager,
        didConnect peripheral: CBPeripheral
    ) {
        statusText = "Connected"
        peripheral.discoverServices([nusServiceUUID])
    }

    // Clears connection references when the BLE link drops or the user disconnects.
    func centralManager(
        _ central: CBCentralManager,
        didDisconnectPeripheral peripheral: CBPeripheral,
        error: Error?
    ) {
        statusText = "Disconnected"
        uartPeripheral = nil
        notifyCharacteristic = nil
    }

    // Reports a failed connection attempt to the UI.
    func centralManager(
        _ central: CBCentralManager,
        didFailToConnect peripheral: CBPeripheral,
        error: Error?
    ) {
        statusText = "Failed to connect"
    }
}

// CBPeripheralDelegate handles data and service discovery inside the connected
// Nordic UART peripheral.
extension BluetoothManager: CBPeripheralDelegate {
    // After discovering services, look for the Nordic UART Service and then ask
    // for its TX notify characteristic.
    func peripheral(
        _ peripheral: CBPeripheral,
        didDiscoverServices error: Error?
    ) {
        guard let services = peripheral.services else {
            return
        }

        for service in services where service.uuid == nusServiceUUID {
            peripheral.discoverCharacteristics([nusTxCharacteristicUUID], for: service)
        }
    }

    // After discovering characteristics, subscribe to NUS TX notifications.
    // NUS naming is from the peripheral's perspective: TX means the BLE module
    // transmits data to the iPhone.
    func peripheral(
        _ peripheral: CBPeripheral,
        didDiscoverCharacteristicsFor service: CBService,
        error: Error?
    ) {
        guard let characteristics = service.characteristics else {
            return
        }

        for characteristic in characteristics where characteristic.uuid == nusTxCharacteristicUUID {
            notifyCharacteristic = characteristic
            peripheral.setNotifyValue(true, for: characteristic)
            statusText = "Receiving data"
        }
    }

    // Called every time the BLE module sends a notification. This is where live
    // UART bytes enter the app.
    func peripheral(
        _ peripheral: CBPeripheral,
        didUpdateValueFor characteristic: CBCharacteristic,
        error: Error?
    ) {
        guard characteristic.uuid == nusTxCharacteristicUUID,
              let data = characteristic.value else {
            return
        }

        handleReceivedData(data)
    }
}
