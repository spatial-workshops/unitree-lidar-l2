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
    private(set) var stats = CaptureBuffer.Stats()
    private(set) var packetsPerSecond: Double = 0
    private(set) var pointsPerSecond: Double = 0
    private(set) var lastError: String?

    // Scanning.
    var scanDuration: Double = 10
    private(set) var isScanning = false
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
    @ObservationIgnored private var liveRevision = -1
    @ObservationIgnored private var hasFitLive = false
    @ObservationIgnored private var connectedAt = Date()
    @ObservationIgnored private var scanStartedAt = Date()
    @ObservationIgnored private var lastNudge = Date()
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
            Date().timeIntervalSince(connectedAt) > 3
                ? "No data yet — see the connection checklist"
                : "Listening for the lidar…"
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
        liveRevision = -1
        hasFitLive = false
        lastRateSample = nil
        connectedAt = Date()
        lastNudge = connectedAt
        connectionState = .waitingForData

        // The L2 starts spinning on power-up by default, but ask anyway in case it was
        // left in standby, and ask for its firmware version.
        conn.startRotation()
        conn.requestVersion()

        startTimer()
        if displaySource != .live { displaySource = .live }
    }

    func disconnect() {
        if isScanning { finishScan() }
        connection?.stop()
        connection = nil
        if case .failed = connectionState {} else { connectionState = .disconnected }
        packetsPerSecond = 0
        pointsPerSecond = 0
    }

    func startMotor() { connection?.startRotation() }
    func stopMotor() { connection?.stopRotation() }

    // MARK: Scanning

    func startScan() {
        guard isConnected, !isScanning else { return }
        capture.beginScan()
        isScanning = true
        scanProgress = 0
        scanPointCount = 0
        scanStartedAt = Date()
    }

    func finishScan() {
        guard isScanning else { return }
        let points = capture.endScan()
        let elapsed = Date().timeIntervalSince(scanStartedAt)
        isScanning = false
        scanProgress = 1
        scan = PointCloud(points: points, capturedAt: scanStartedAt, duration: elapsed)
        scanName = "Scan \(Self.timeFormatter.string(from: scanStartedAt))"
        displaySource = .scan // didSet refreshes the display and frames the cloud
    }

    // MARK: Files

    func loadDemo() {
        disconnect()
        connectionState = .disconnected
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
            scan = cloud
            scanName = url.lastPathComponent
            displaySource = .scan
        } catch {
            presentError("Could not open \(url.lastPathComponent)", error)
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
            let points = scan?.points ?? []
            store.replace(points, fitView: fit)
            displayedPointCount = points.count
        case .live:
            liveRevision = -1
            hasFitLive = !fit
            pullLive()
        }
    }

    private func pullLive() {
        guard displaySource == .live, let snap = capture.liveSnapshot(ifNewerThan: liveRevision) else { return }
        liveRevision = snap.revision
        let shouldFit = !hasFitLive && snap.points.count > 20_000
        if shouldFit { hasFitLive = true }
        // Recompute colour ranges only occasionally so colours don't flicker.
        store.replace(snap.points, fitView: shouldFit, updateColorRanges: shouldFit || store.count == 0)
        displayedPointCount = snap.points.count
    }

    // MARK: Timer

    private func startTimer() {
        timer?.invalidate()
        timer = Timer.scheduledTimer(withTimeInterval: 1.0 / 20.0, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.tick() }
        }
    }

    private func tick() {
        guard connection != nil else {
            timer?.invalidate()
            timer = nil
            return
        }
        let s = capture.snapshotStats()
        stats = s

        let now = Date()
        if let last = lastRateSample {
            let dt = now.timeIntervalSince(last.time)
            if dt >= 1 {
                packetsPerSecond = Double(s.pointPackets + s.imuPackets + s.otherPackets - last.packets) / dt
                pointsPerSecond = Double(s.pointsReceived - last.points) / dt
                lastRateSample = (now, s.pointPackets + s.imuPackets + s.otherPackets, s.pointsReceived)
            }
        } else {
            lastRateSample = (now, s.pointPackets + s.imuPackets + s.otherPackets, s.pointsReceived)
        }

        if let lastPacket = s.lastPacketAt, now.timeIntervalSince(lastPacket) < 2 {
            connectionState = .streaming
        } else if connectionState == .streaming {
            connectionState = .waitingForData
            connectedAt = now.addingTimeInterval(-10) // show the "no data" hint straight away
        } else if connectionState == .waitingForData, now.timeIntervalSince(lastNudge) > 2 {
            // Keep nudging the lidar while we wait (e.g. it is still booting).
            lastNudge = now
            connection?.startRotation()
            connection?.requestVersion()
        }

        if isScanning {
            let elapsed = now.timeIntervalSince(scanStartedAt)
            scanProgress = min(elapsed / scanDuration, 1)
            scanPointCount = capture.scanPointCount
            if elapsed >= scanDuration { finishScan() }
        }

        pullLive()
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
