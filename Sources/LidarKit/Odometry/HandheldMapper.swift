import Foundation
import simd

/// Runs `HandheldOdometry` live: packets are handed over from the receive thread, frames
/// are processed on a private serial queue, and the UI polls snapshots.
public final class HandheldMapper: @unchecked Sendable {
    public struct Snapshot: Sendable {
        public var status: HandheldOdometry.Status
        public var trajectory: [SIMD3<Float>]
    }

    public struct Result: Sendable {
        public var cloud: PointCloud
        public var trajectory: [SIMD3<Float>]
        public var status: HandheldOdometry.Status
    }

    private let lock = NSLock()
    private var inboxPoints: [TimedPoint] = []
    private var inboxIMU: [IMUSample] = []
    private var scheduled = false
    private var finished = false
    private var published = Snapshot(status: .init(), trajectory: [])

    // Decimated copy of the registered cloud, rebuilt on the mapper queue (never on main).
    private var preview: [LidarPoint] = []
    private var previewRevision = 0
    private var lastPreviewBuild = Date.distantPast
    /// Most points the live preview carries; more than this only costs upload bandwidth.
    public var maxPreviewPoints = 1_500_000
    public var previewInterval: TimeInterval = 0.5

    private let queue = DispatchQueue(label: "L2 handheld mapper", qos: .userInitiated)
    private let odometry: HandheldOdometry // only touched on `queue`
    private let startedAt = Date()

    public init(config: HandheldOdometry.Config = .init()) {
        odometry = HandheldOdometry(config: config)
    }

    /// Call from any thread (typically the UDP receive thread).
    public func ingest(_ packet: LidarPacket) {
        switch packet {
        case .points(let p):
            var pts = [TimedPoint]()
            pts.reserveCapacity(p.pointCount)
            p.appendTimedPoints(to: &pts)
            lock.withLock {
                guard !finished else { return }
                inboxPoints.append(contentsOf: pts)
            }
            scheduleIfNeeded()
        case .imu(let imu):
            lock.withLock {
                guard !finished else { return }
                inboxIMU.append(IMUSample(imu))
            }
        default:
            break
        }
    }

    public func snapshot() -> Snapshot { lock.withLock { published } }

    /// The latest decimated preview of the registered cloud, if newer than `revision`.
    /// Never blocks on frame processing.
    public func preview(ifNewerThan revision: Int) -> (points: [LidarPoint], revision: Int)? {
        lock.withLock {
            guard previewRevision != revision else { return nil }
            return (preview, previewRevision)
        }
    }

    /// Stops accepting data, processes what is left and returns the result on the main queue.
    public func finish(completion: @escaping @Sendable (Result) -> Void) {
        lock.withLock { finished = true }
        queue.async { [self] in
            drainInbox()
            odometry.flush()
            let result = Result(
                cloud: PointCloud(points: odometry.output, capturedAt: startedAt,
                                  duration: Date().timeIntervalSince(startedAt)),
                trajectory: odometry.trajectory,
                status: odometry.status)
            DispatchQueue.main.async { completion(result) }
        }
    }

    private func scheduleIfNeeded() {
        let go = lock.withLock { () -> Bool in
            if scheduled { return false }
            scheduled = true
            return true
        }
        guard go else { return }
        queue.async { [self] in
            lock.withLock { scheduled = false }
            drainInbox()
            odometry.process()
            let snap = Snapshot(status: odometry.status, trajectory: odometry.trajectory)
            var newPreview: [LidarPoint]?
            if Date().timeIntervalSince(lastPreviewBuild) >= previewInterval {
                lastPreviewBuild = Date()
                newPreview = decimated(odometry.output, maxPoints: maxPreviewPoints)
            }
            lock.withLock {
                published = snap
                if let newPreview {
                    preview = newPreview
                    previewRevision += 1
                }
            }
        }
    }

    private func decimated(_ all: [LidarPoint], maxPoints: Int) -> [LidarPoint] {
        guard all.count > maxPoints, maxPoints > 0 else { return all }
        let step = Double(all.count) / Double(maxPoints)
        var out = [LidarPoint]()
        out.reserveCapacity(maxPoints)
        for i in 0..<maxPoints { out.append(all[Int(Double(i) * step)]) }
        return out
    }

    private func drainInbox() {
        let (pts, imu) = lock.withLock { () -> ([TimedPoint], [IMUSample]) in
            defer {
                inboxPoints.removeAll(keepingCapacity: true)
                inboxIMU.removeAll(keepingCapacity: true)
            }
            return (inboxPoints, inboxIMU)
        }
        // IMU first so the gyro covers the new points' time span.
        for s in imu { odometry.add(imu: s) }
        odometry.add(points: pts)
    }
}
