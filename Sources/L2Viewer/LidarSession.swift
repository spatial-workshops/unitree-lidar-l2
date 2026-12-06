import AppKit
import Foundation
import LidarKit
import Observation
import UniformTypeIdentifiers

/// App model: owns the connection to the lidar, the live preview, scans and files.
@MainActor
@Observable
final class LidarSession {
    enum ConnectionState: Equatable {
        case disconnected
        case waitingForData
        case streaming
        case failed(String)
    }

    /// What the Device section shows. Rounded so unchanged readings compare equal and don't
    /// trigger SwiftUI updates.
    struct DeviceInfo: Equatable {
        var firmware: String?
        var packetsPerSecond = 0
        var pointsPerSecond = 0
        var apdTemperature: Float?
        var imuTemperature: Float?
        var dirtyIndex: Float?
        var acceleration: SIMD3<Float>?
    }

    enum ScanMode: String, CaseIterable, Identifiable {
        case still = "Static"
        case handheld = "Handheld"
        var id: String { rawValue }
    }

    enum DisplaySource: String, CaseIterable, Identifiable {
        case live = "Live"
        case scan = "Scan"
        var id: String { rawValue }
    }

    // Connection settings (persisted).
    var lidarIP = UserDefaults.standard.string(forKey: "lidarIP") ?? L2Protocol.defaultLidarIP {
        didSet { UserDefaults.standard.set(lidarIP, forKey: "lidarIP") }
    }
    var lidarPort = UserDefaults.standard.object(forKey: "lidarPort") as? Int ?? Int(L2Protocol.defaultLidarPort) {
        didSet { UserDefaults.standard.set(lidarPort, forKey: "lidarPort") }
    }
    var localPort = UserDefaults.standard.object(forKey: "localPort") as? Int ?? Int(L2Protocol.defaultHostPort) {
        didSet { UserDefaults.standard.set(localPort, forKey: "localPort") }
    }

    private(set) var connectionState: ConnectionState = .disconnected
    private(set) var device = DeviceInfo()
    /// Waiting for data for more than a few seconds: show the connection checklist.
    private(set) var showNoDataHint = false
    private(set) var lastError: String?

    // Scanning.
    var scanMode: ScanMode = .still {
        didSet {
            if scanMode == .handheld, scanDuration < 30 { scanDuration = 60 }
            if scanMode == .still, scanDuration > 60 { scanDuration = 10 }
        }
    }
    var scanDuration: Double = 10
    /// Handheld: use the gyro for prediction / deskewing (off = lidar-only ICP, for comparison).
    var handheldUsesIMU = true
    private(set) var isScanning = false
    /// Handheld: remaining frames are being processed after the scan stopped.
    private(set) var isFinishing = false
    private(set) var handheldStatus: HandheldOdometry.Status?
    private(set) var scanTrajectory: [SIMD3<Float>] = []
    private(set) var scanProgress: Double = 0
    private(set) var scanPointCount = 0
    private(set) var scan: PointCloud?
    private(set) var scanName = "Scan"

    // Display.
    var displaySource: DisplaySource = .live {
        didSet { refreshDisplay(fit: true) }
    }
    var settings = RenderSettings()
    var minRange: Double = 0.05 {
        didSet { capture.setRangeLimits(min: Float(minRange), max: Float(maxRange)) }
    }
    var maxRange: Double = 30 {
        didSet { capture.setRangeLimits(min: Float(minRange), max: Float(maxRange)) }
    }
    private(set) var displayedPointCount = 0

    @ObservationIgnored let store = PointCloudStore()
    @ObservationIgnored let viewer = ViewerController()
    @ObservationIgnored private let capture = CaptureBuffer()
    @ObservationIgnored private var connection: LidarUDPConnection?
    @ObservationIgnored private var timer: Timer?
    @ObservationIgnored private var lastSlowUpdate = Date.distantPast
    @ObservationIgnored private var previewRevision = -1
    @ObservationIgnored private var connectedAt = Date()
    @ObservationIgnored private var scanStartedAt = Date()
    @ObservationIgnored private var lastNudge = Date()
    @ObservationIgnored private var mapper: HandheldMapper?
    @ObservationIgnored private var lastColorRangeAt = Date.distantPast
    @ObservationIgnored private var hasFitHandheld = false
    @ObservationIgnored private var lastRateSample: (time: Date, packets: Int, points: Int)?

    init() {
        capture.setRangeLimits(min: Float(minRange), max: Float(maxRange))
    }

    var isConnected: Bool {
        switch connectionState {
        case .waitingForData, .streaming: true
        default: false
        }
    }

    var statusText: String {
        switch connectionState {
        case .disconnected: "Not connected"
        case .waitingForData:
            showNoDataHint ? "No data yet — see the connection checklist" : "Listening for the lidar…"
        case .streaming: "Streaming"
        case .failed(let message): message
        }
    }

    // MARK: Connection

    func connect() {
        disconnect()
        lastError = nil
        let config = LidarConnectionConfig(
            lidarIP: lidarIP.trimmingCharacters(in: .whitespaces),
            lidarPort: UInt16(clamping: lidarPort),
            localPort: UInt16(clamping: localPort))
        let conn = LidarUDPConnection(config: config)
        let capture = self.capture
        conn.onPacket = { packet in capture.ingest(packet) }
        conn.onDatagram = { bytes in capture.noteDatagram(bytes: bytes) }
        do {
            try conn.start()
        } catch {
            connectionState = .failed(error.localizedDescription)
            lastError = error.localizedDescription
            return
        }
        connection = conn
        capture.reset()
        lastRateSample = nil
        connectedAt = Date()
        lastNudge = connectedAt
        lastSlowUpdate = .distantPast
        connectionState = .waitingForData
        showNoDataHint = false

        // The L2 starts spinning on power-up by default, but ask anyway in case it was
        // left in standby, and ask for its firmware version.
        conn.startRotation()
        conn.requestVersion()

        startTimer()
        displaySource = .live // (re)attaches the renderer to the live window
    }

    func disconnect() {
        if isScanning { finishScan() }
        connection?.stop()
        connection = nil
        if case .failed = connectionState {} else { set(\.connectionState, .disconnected) }
        set(\.device.packetsPerSecond, 0)
        set(\.device.pointsPerSecond, 0)
        set(\.showNoDataHint, false)
    }

    func startMotor() { connection?.startRotation() }
    func stopMotor() { connection?.stopRotation() }

    // MARK: Scanning

    func startScan() {
        guard isConnected, !isScanning, !isFinishing else { return }
        scanProgress = 0
        scanPointCount = 0
        scanStartedAt = Date()
        switch scanMode {
        case .still:
            capture.beginScan()
            isScanning = true
        case .handheld:
            var config = HandheldOdometry.Config()
            config.maxRange = Float(maxRange)
            config.useIMU = handheldUsesIMU
            let mapper = HandheldMapper(config: config)
            self.mapper = mapper
            capture.setTap { packet in mapper.ingest(packet) }
            isScanning = true
            handheldStatus = HandheldOdometry.Status()
            hasFitHandheld = false
            previewRevision = -1
            lastColorRangeAt = .distantPast
            scan = nil
            scanTrajectory = []
            scanName = "Handheld scan (recording)"
            displaySource = .scan
        }
    }

    func finishScan() {
        guard isScanning else { return }
        isScanning = false
        if let mapper {
            capture.setTap(nil)
            self.mapper = nil
            isFinishing = true
            let started = scanStartedAt
            mapper.finish { [weak self] result in
                MainActor.assumeIsolated {
                    guard let self else { return }
                    self.isFinishing = false
                    self.handheldStatus = result.status
                    self.scan = result.cloud
                    self.scanTrajectory = result.trajectory
                    self.scanName = "Handheld \(Self.timeFormatter.string(from: started))"
                    self.displaySource = .scan
                }
            }
            return
        }
        let points = capture.endScan()
        let elapsed = Date().timeIntervalSince(scanStartedAt)
        scanProgress = 1
        scan = PointCloud(points: points, capturedAt: scanStartedAt, duration: elapsed)
        scanTrajectory = []
        scanName = "Scan \(Self.timeFormatter.string(from: scanStartedAt))"
        displaySource = .scan // didSet refreshes the display and frames the cloud
    }

    /// Handheld: show the mapper's latest preview (built on its own queue; never blocks).
    private func updateHandheldPreview(now: Date, slow: Bool) {
        guard let mapper else { return }
        if slow {
            let snap = mapper.snapshot()
            set(\.handheldStatus, snap.status)
            set(\.scanPointCount, snap.status.outputPoints)
            if displaySource == .scan { store.setTrajectory(snap.trajectory) }
        }
        guard displaySource == .scan, let preview = mapper.preview(ifNewerThan: previewRevision) else { return }
        previewRevision = preview.revision
        let fit = !hasFitHandheld && preview.points.count > 20_000
        if fit { hasFitHandheld = true }
        let recolor = fit || now.timeIntervalSince(lastColorRangeAt) > 2
        if recolor { lastColorRangeAt = now }
        store.replace(preview.points, fitView: fit, updateColorRanges: recolor)
        set(\.displayedPointCount, preview.points.count)
    }

    // MARK: Files

    func loadDemo() {
        disconnect()
        connectionState = .disconnected
        scanTrajectory = []
        scan = DemoScene.makeRoom()
        scanName = "Demo room (synthetic)"
        displaySource = .scan
    }

    func openPLY() {
        let panel = NSOpenPanel()
        panel.allowedContentTypes = [UTType(filenameExtension: "ply") ?? .data]
        panel.allowsMultipleSelection = false
        guard panel.runModal() == .OK, let url = panel.url else { return }
        do {
            var cloud = try PLY.read(from: url)
            cloud.duration = 0
            scanTrajectory = []
            scan = cloud
            scanName = url.lastPathComponent
            displaySource = .scan
        } catch {
            presentError("Could not open \(url.lastPathComponent)", error)
        }
    }

    func exportTrajectory() {
        guard !scanTrajectory.isEmpty else { return }
        let panel = NSSavePanel()
        panel.allowedContentTypes = [.commaSeparatedText]
        panel.nameFieldStringValue = "L2-trajectory-\(Self.fileTimeFormatter.string(from: scan?.capturedAt ?? Date())).csv"
        guard panel.runModal() == .OK, let url = panel.url else { return }
        var csv = "frame,x,y,z\n"
        for (i, p) in scanTrajectory.enumerated() {
            csv += "\(i),\(p.x),\(p.y),\(p.z)\n"
        }
        do {
            try csv.write(to: url, atomically: true, encoding: .utf8)
        } catch {
            presentError("Could not save the trajectory", error)
        }
    }

    func exportPLY() {
        guard let scan else { return }
        let panel = NSSavePanel()
        panel.allowedContentTypes = [UTType(filenameExtension: "ply") ?? .data]
        panel.nameFieldStringValue = "L2-\(Self.fileTimeFormatter.string(from: scan.capturedAt)).ply"
        guard panel.runModal() == .OK, let url = panel.url else { return }
        do {
            try PLY.write(scan, to: url)
        } catch {
            presentError("Could not save the scan", error)
        }
    }

    // MARK: Display

    func resetView() { viewer.resetView() }

    private func refreshDisplay(fit: Bool) {
        switch displaySource {
        case .scan:
            if mapper != nil { // handheld recording: the preview timer fills the view
                previewRevision = -1
                hasFitHandheld = !fit
                return
            }
            let points = scan?.points ?? []
            store.replace(points, fitView: fit)
            store.setTrajectory(scanTrajectory)
            displayedPointCount = points.count
        case .live:
            store.setTrajectory([])
            // The renderer reads the capture buffer directly, at a capped rate.
            store.showLive(capture, fitView: fit)
            displayedPointCount = capture.liveCount
        }
    }

    // MARK: Timer

    private func startTimer() {
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: 1.0 / 10.0, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.tick() }
        }
        timer?.tolerance = 0.02
    }

    /// Runs at 10 Hz while connected. Everything here is cheap, and observable state is only
    /// written when it actually changes (see `set`), so SwiftUI does not re-render the
    /// sidebar or the menus on every tick. Point data never passes through here in live mode.
    private func tick() {
        guard connection != nil else {
            timer?.invalidate()
            timer = nil
            return
        }
        let now = Date()
        let slow = now.timeIntervalSince(lastSlowUpdate) >= 0.5
        if slow { lastSlowUpdate = now }

        let lastPacketAt = capture.snapshotStats().lastPacketAt
        if let lastPacketAt, now.timeIntervalSince(lastPacketAt) < 2 {
            set(\.connectionState, .streaming)
            set(\.showNoDataHint, false)
        } else if connectionState == .streaming {
            set(\.connectionState, .waitingForData)
            set(\.showNoDataHint, true)
        } else if connectionState == .waitingForData {
            set(\.showNoDataHint, now.timeIntervalSince(connectedAt) > 3)
            if now.timeIntervalSince(lastNudge) > 2 {
                // Keep nudging the lidar while we wait (e.g. it is still booting).
                lastNudge = now
                connection?.startRotation()
                connection?.requestVersion()
            }
        }

        if slow { updateDeviceInfo(now: now) }

        if isScanning, mapper != nil {
            updateHandheldPreview(now: now, slow: slow)
        }
        if isScanning {
            let elapsed = now.timeIntervalSince(scanStartedAt)
            set(\.scanProgress, (min(elapsed / scanDuration, 1) * 100).rounded() / 100)
            if slow, mapper == nil { set(\.scanPointCount, capture.scanPointCount) }
            if elapsed >= scanDuration { finishScan() }
        }
        if slow, displaySource == .live { set(\.displayedPointCount, capture.liveCount) }
    }

    private func updateDeviceInfo(now: Date) {
        let s = capture.snapshotStats()
        var info = device
        let packets = s.pointPackets + s.imuPackets + s.otherPackets
        if let last = lastRateSample {
            let dt = now.timeIntervalSince(last.time)
            if dt >= 1 {
                info.packetsPerSecond = Int((Double(packets - last.packets) / dt).rounded())
                info.pointsPerSecond = Int((Double(s.pointsReceived - last.points) / dt).rounded())
                lastRateSample = (now, packets, s.pointsReceived)
            }
        } else {
            lastRateSample = (now, packets, s.pointsReceived)
        }
        info.firmware = s.version.map { "\($0.softwareString) (hw \($0.hardwareString))" }
        func round(_ v: Float, _ step: Float) -> Float { (v / step).rounded() * step }
        info.apdTemperature = s.state.map { round($0.apdTemperature, 0.1) }
        info.imuTemperature = s.state.map { round($0.imuTemperature, 0.1) }
        info.dirtyIndex = s.state.map { round($0.dirtyIndex, 0.001) }
        info.acceleration = s.imu.map { a in
            let v = a.linearAcceleration
            return SIMD3(round(v.x, 0.05), round(v.y, 0.05), round(v.z, 0.05))
        }
        set(\.device, info)
    }

    /// Writes an observable property only if the value changed. With `@Observable`, every
    /// write notifies observers, even when the value is identical.
    private func set<T: Equatable>(_ keyPath: ReferenceWritableKeyPath<LidarSession, T>, _ value: T) {
        if self[keyPath: keyPath] != value { self[keyPath: keyPath] = value }
    }

    // MARK: Helpers

    private func presentError(_ title: String, _ error: Error) {
        lastError = "\(title): \(error.localizedDescription)"
        let alert = NSAlert()
        alert.messageText = title
        alert.informativeText = error.localizedDescription
        alert.runModal()
    }

    private static let timeFormatter: DateFormatter = {
        let f = DateFormatter()
        f.dateStyle = .none
        f.timeStyle = .medium
        return f
    }()

    private static let fileTimeFormatter: DateFormatter = {
        let f = DateFormatter()
        f.dateFormat = "yyyyMMdd-HHmmss"
        return f
    }()
}
