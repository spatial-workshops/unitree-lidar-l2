import Foundation

/// Thread-safe sink for packets arriving from the receive thread.
///
/// Keeps a rolling window of the most recent points for the live preview, collects every
/// point while a scan is running, and tracks statistics about the stream.
public final class CaptureBuffer: @unchecked Sendable {
    public struct Stats: Sendable {
        public var datagrams = 0
        public var bytes = 0
        public var pointPackets = 0
        public var imuPackets = 0
        public var otherPackets = 0
        public var pointsReceived = 0
        public var lastPacketAt: Date?
        public var version: LidarVersionPacket?
        public var state: LidarInsideState?
        public var imu: LidarIMUPacket?
        public var lastAck: LidarAckPacket?

        public init() {}
    }

    private let lock = NSLock()
    private var stats = Stats()

    // Live ring buffer.
    private var ring: [LidarPoint]
    private var ringWrite = 0
    private var ringCount = 0
    private var ringRevision = 0

    // Scan collection.
    private var scanning = false
    private var scanPoints = [LidarPoint]()
    private let maxScanPoints: Int

    private var rangeMin: Float = 0.05
    private var rangeMax: Float = 100

    /// Points closer than `min` or farther than `max` (meters) are discarded.
    public func setRangeLimits(min: Float, max: Float) {
        lock.withLock {
            rangeMin = min
            rangeMax = max
        }
    }

    /// Size of the live window, in points.
    public let livePointCapacity: Int

    public init(livePointCapacity: Int = 200_000, maxScanPoints: Int = 30_000_000) {
        self.livePointCapacity = livePointCapacity
        ring = [LidarPoint](repeating: LidarPoint(x: 0, y: 0, z: 0, intensity: 0), count: livePointCapacity)
        self.maxScanPoints = maxScanPoints
    }

    // MARK: Producer side (receive thread)

    public func noteDatagram(bytes: Int) {
        lock.withLock {
            stats.datagrams += 1
            stats.bytes += bytes
            stats.lastPacketAt = Date()
        }
    }

    /// Extra consumer for every packet (e.g. a `HandheldMapper` while a handheld scan runs).
    private var tap: (@Sendable (LidarPacket) -> Void)?

    public func setTap(_ tap: (@Sendable (LidarPacket) -> Void)?) {
        lock.withLock { self.tap = tap }
    }

    public func ingest(_ packet: LidarPacket) {
        if let tap = lock.withLock({ self.tap }) { tap(packet) }
        switch packet {
        case .points(let p):
            // Do the trigonometry outside the lock.
            let (lo, hi) = lock.withLock { (rangeMin, rangeMax) }
            let pts = p.points(rangeMin: lo, rangeMax: hi)
            lock.withLock {
                stats.pointPackets += 1
                stats.pointsReceived += pts.count
                stats.state = p.state
                stats.lastPacketAt = Date()
                for point in pts {
                    ring[ringWrite] = point
                    ringWrite = (ringWrite + 1) % ring.count
                    ringCount = min(ringCount + 1, ring.count)
                }
                ringRevision += 1
                if scanning, scanPoints.count < maxScanPoints {
                    scanPoints.append(contentsOf: pts)
                }
            }
        case .imu(let imu):
            lock.withLock {
                stats.imuPackets += 1
                stats.imu = imu
                stats.lastPacketAt = Date()
            }
        case .version(let v):
            lock.withLock { stats.version = v; stats.otherPackets += 1 }
        case .ack(let a):
            lock.withLock { stats.lastAck = a; stats.otherPackets += 1 }
        case .other:
            lock.withLock { stats.otherPackets += 1 }
        }
    }

    // MARK: Consumer side

    public func snapshotStats() -> Stats { lock.withLock { stats } }

    /// Returns the live window if it changed since `revision`.
    public func liveSnapshot(ifNewerThan revision: Int) -> (points: [LidarPoint], revision: Int)? {
        lock.withLock {
            guard ringRevision != revision else { return nil }
            return (Array(ring[0..<ringCount]), ringRevision)
        }
    }

    /// Changes whenever new live points arrive (cheap to poll).
    public var liveRevision: Int { lock.withLock { ringRevision } }
    public var liveCount: Int { lock.withLock { ringCount } }

    /// Copies the live window straight into `destination` (e.g. a Metal buffer), avoiding
    /// intermediate arrays. Returns the number of points copied and the revision.
    public func copyLive(into destination: UnsafeMutableRawPointer, capacity: Int) -> (count: Int, revision: Int) {
        lock.withLock {
            let n = min(ringCount, capacity)
            ring.withUnsafeBytes { src in
                destination.copyMemory(from: src.baseAddress!, byteCount: n * MemoryLayout<LidarPoint>.stride)
            }
            return (n, ringRevision)
        }
    }

    public func clearLive() {
        lock.withLock {
            ringWrite = 0
            ringCount = 0
            ringRevision += 1
        }
    }

    public func beginScan() {
        lock.withLock {
            scanPoints.removeAll(keepingCapacity: false)
            scanPoints.reserveCapacity(2_000_000)
            scanning = true
        }
    }

    public var scanPointCount: Int { lock.withLock { scanPoints.count } }
    public var isScanning: Bool { lock.withLock { scanning } }

    /// Stops collecting and hands over the collected points.
    public func endScan() -> [LidarPoint] {
        lock.withLock {
            scanning = false
            let out = scanPoints
            scanPoints = []
            return out
        }
    }

    public func reset() {
        lock.withLock {
            stats = Stats()
            ringWrite = 0
            ringCount = 0
            ringRevision += 1
            scanning = false
            scanPoints = []
        }
    }
}
