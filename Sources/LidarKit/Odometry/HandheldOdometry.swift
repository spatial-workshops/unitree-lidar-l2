import Foundation
import simd

/// Lidar-inertial odometry for handheld scanning.
///
/// Pipeline, per ~0.1 s frame of points:
/// 1. **Initialise** (sensor held still for `initDuration`): estimate the gyro bias and the
///    gravity direction from the IMU, so the map comes out level (+Z up).
/// 2. **Predict** the new pose: rotation from the integrated gyro, translation from a
///    constant-velocity model.
/// 3. **Deskew**: the lidar keeps moving while a frame is collected, so every point is moved
///    into the sensor frame at the end of the frame using the gyro rotation at its own
///    timestamp (plus the predicted velocity).
/// 4. **Register** the deskewed frame against the local voxel map with robust ICP to fix
///    the remaining drift (the IMU alone cannot give position).
/// 5. **Integrate** the frame into the map and the output cloud.
///
/// Not thread-safe: feed and process it from one thread or queue (see `HandheldMapper`).
public final class HandheldOdometry {
    public struct Config: Sendable {
        /// Duration of one registration frame.
        public var frameDuration: Double = 0.1
        /// How long the sensor must be held still at the start.
        public var initDuration: Double = 1.0
        /// Points closer than this are dropped (removes the operator's hand/body).
        public var minRange: Float = 0.5
        public var maxRange: Float = 40
        /// Voxel size of the registration map.
        public var mapVoxelSize: Float = 0.3
        /// Voxel size used to thin the frame before ICP.
        public var sourceVoxelSize: Float = 0.15
        public var maxPointsPerVoxel = 20
        /// Initial ICP correspondence threshold (adapted as tracking runs).
        public var initialThreshold: Float = 1.0
        /// Keep at most this many points in the output cloud.
        public var maxOutputPoints = 40_000_000
        /// Use the gyro for prediction and deskewing (turn off to compare).
        public var useIMU = true
        /// Deskew points within each frame.
        public var deskew = true

        public init() {}
    }

    public enum Phase: Sendable, Equatable {
        case initializing
        case tracking
    }

    public struct Status: Sendable, Equatable {
        public var phase: Phase = .initializing
        public var framesProcessed = 0
        public var framesDegraded = 0
        public var lastCorrespondences = 0
        public var lastIterations = 0
        public var lastRMSE: Float = 0
        public var imuSamples = 0
        /// False if IMU timestamps do not overlap the point timestamps.
        public var imuInSync = true
        public var gyroBias = SIMD3<Float>(repeating: 0)
        public var distanceTravelled: Float = 0
        public var mapVoxels = 0
        public var outputPoints = 0
        public var pose = Pose.identity
        public init() {}
    }

    public let config: Config
    public private(set) var status = Status()
    /// Registered, deskewed points in the world frame (gravity aligned, origin = start pose).
    public private(set) var output: [LidarPoint] = []
    /// Sensor positions, one per frame.
    public private(set) var trajectory: [SIMD3<Float>] = []
    public private(set) var poses: [(time: Double, pose: Pose)] = []

    private var pending: [TimedPoint] = []
    private var initIMU: [IMUSample] = []
    private var gyro = GyroIntegrator()
    private var map: VoxelMap
    private var lastFrameEnd: Double = 0
    private var velocity = SIMD3<Float>(repeating: 0)
    private var sigma: Float
    private var sigmaSamples = 0

    public init(config: Config = Config()) {
        self.config = config
        map = VoxelMap(voxelSize: config.mapVoxelSize, maxPointsPerVoxel: config.maxPointsPerVoxel)
        sigma = config.initialThreshold / 3
    }

    // MARK: Input

    public func add(points: [TimedPoint]) {
        let lo = config.minRange * config.minRange, hi = config.maxRange * config.maxRange
        for tp in points {
            let p = tp.point
            let d2 = p.x * p.x + p.y * p.y + p.z * p.z
            if d2 >= lo, d2 <= hi { pending.append(tp) }
        }
    }

    public func add(imu: IMUSample) {
        status.imuSamples += 1
        if status.phase == .initializing {
            initIMU.append(imu)
        } else {
            gyro.add(imu)
        }
    }

    // MARK: Processing

    /// Processes every complete frame available. Returns the number of frames processed.
    @discardableResult
    public func process() -> Int {
        var processed = 0
        if status.phase == .initializing {
            guard initialize() else { return 0 }
            processed += 1
        }
        while let frameEnd = nextFrameEnd() {
            processFrame(until: frameEnd)
            processed += 1
        }
        return processed
    }

    /// Processes whatever is left (end of scan).
    public func flush() {
        process()
        if status.phase == .tracking, let last = pending.last, last.time > lastFrameEnd {
            processFrame(until: last.time)
        }
    }

    // MARK: Initialisation

    private func initialize() -> Bool {
        pending.sort { $0.time < $1.time }
        guard let first = pending.first, let last = pending.last,
              last.time - first.time >= config.initDuration else { return false }

        var gravityBody = SIMD3<Float>(0, 0, 1)
        if config.useIMU, !initIMU.isEmpty {
            // Only samples inside the hold-still window (if the clocks agree).
            let window = initIMU.filter { $0.time >= first.time - 0.1 && $0.time <= last.time }
            let still = window.count >= 10 ? window : initIMU
            var gSum = SIMD3<Float>(repeating: 0), aSum = SIMD3<Float>(repeating: 0)
            for s in still {
                gSum += s.gyro
                aSum += s.accel
            }
            let n = Float(still.count)
            gyro.bias = gSum / n
            if simd_length(aSum) > 0 { gravityBody = simd_normalize(aSum / n) }
            for s in initIMU.sorted(by: { $0.time < $1.time }) { gyro.add(s) }
            status.gyroBias = gyro.bias
        }
        initIMU = []

        // Rotate the body so measured "up" (specific force) becomes world +Z.
        let start = Pose(rotation: rotationBetween(gravityBody, SIMD3(0, 0, 1)), translation: .zero)
        let frame = pending
        pending = []
        lastFrameEnd = last.time
        // The sensor was still, so no deskewing is needed for the first frame.
        integrate(frame.map { ($0.point, $0.point.position) }, pose: start, time: last.time, addToMap: true)
        status.phase = .tracking
        checkIMUSync(at: last.time)
        return true
    }

    private func checkIMUSync(at t: Double) {
        guard config.useIMU, let lo = gyro.earliestTime, let hi = gyro.latestTime else {
            status.imuInSync = false
            return
        }
        status.imuInSync = t >= lo - 0.5 && t <= hi + 0.5
    }

    // MARK: Tracking

    private func nextFrameEnd() -> Double? {
        guard status.phase == .tracking, let latest = pending.last?.time else { return nil }
        let candidate = lastFrameEnd + config.frameDuration
        guard latest > candidate else { return nil }
        // Wait for the gyro to catch up (it arrives interleaved with point packets), unless
        // the IMU is missing or on another clock.
        if config.useIMU, status.imuInSync, let imuLatest = gyro.latestTime,
           imuLatest < candidate, latest - candidate < 0.3 {
            return nil
        }
        // If we fell behind, take a bigger bite (deskewing copes with longer frames).
        let backlog = latest - candidate
        return backlog > 0.5 ? lastFrameEnd + min(backlog, 0.3) : candidate
    }

    private func processFrame(until frameEnd: Double) {
        // Split off the frame's points (pending is in arrival order, which is time order).
        let split = pending.firstIndex { $0.time > frameEnd } ?? pending.count
        let frame = pending[..<split].filter { $0.time > lastFrameEnd - 0.05 }
        pending.removeFirst(split)
        let frameStart = lastFrameEnd
        let dt = Float(frameEnd - frameStart)
        defer { lastFrameEnd = frameEnd }
        guard !frame.isEmpty else { return }

        checkIMUSync(at: frameEnd)
        let useGyro = config.useIMU && status.imuInSync

        // 1. Predict.
        let previous = poses.last!.pose
        var deltaR: simd_quatf
        if useGyro, let r = gyro.relativeRotation(from: frameEnd, to: frameStart) {
            deltaR = r
        } else if poses.count >= 2 {
            // Constant angular velocity from the last two poses.
            let a = poses[poses.count - 2], b = poses[poses.count - 1]
            let rel = (a.pose.rotation.inverse * b.pose.rotation).normalized
            let ratio = Float((frameEnd - frameStart) / max(b.time - a.time, 1e-3))
            deltaR = simd_slerp(simd_quatf(ix: 0, iy: 0, iz: 0, r: 1), rel, min(ratio, 3))
        } else {
            deltaR = simd_quatf(ix: 0, iy: 0, iz: 0, r: 1)
        }
        let predicted = Pose(rotation: (previous.rotation * deltaR).normalized,
                             translation: previous.translation + velocity * dt)

        // 2. Deskew into the sensor frame at `frameEnd`.
        let velocityBody = predicted.rotation.inverse.act(velocity)
        let inverseDelta = deltaR.inverse
        let identity = simd_quatf(ix: 0, iy: 0, iz: 0, r: 1)
        var deskewed = [(LidarPoint, SIMD3<Float>)]()
        deskewed.reserveCapacity(frame.count)
        // Rotation lookups are cached per ~2 ms bucket; the gyro is far smoother than that.
        var cacheTime = -Double.infinity
        var cacheRotation = identity
        for tp in frame {
            let p = tp.point.position
            guard config.deskew else {
                deskewed.append((tp.point, p))
                continue
            }
            if abs(tp.time - cacheTime) > 0.002 {
                cacheTime = tp.time
                if useGyro, let r = gyro.relativeRotation(from: tp.time, to: frameEnd) {
                    cacheRotation = r
                } else {
                    let u = Float((tp.time - frameStart) / max(frameEnd - frameStart, 1e-6))
                    cacheRotation = simd_slerp(inverseDelta, identity, min(max(u, 0), 1))
                }
            }
            let back = Float(frameEnd - tp.time)
            deskewed.append((tp.point, cacheRotation.act(p) - velocityBody * back))
        }

        // 3. Register.
        let source = voxelDownsample(deskewed.map(\.1), voxelSize: config.sourceVoxelSize)
        let threshold = min(max(3 * sigma, 0.1), 2.0)
        let result = ICP.register(source, to: map, initial: predicted,
                                  maxCorrespondenceDistance: threshold, kernel: sigma / 3)
        status.lastCorrespondences = result.correspondences
        status.lastIterations = result.iterations
        status.lastRMSE = result.rmse

        let ok = result.correspondences >= max(30, source.count / 10)
        let pose = ok ? result.pose : predicted
        if !ok { status.framesDegraded += 1 }

        // 4. Adapt the correspondence threshold from how far the prediction was off.
        let correction = predicted.inverse * pose
        let modelError = simd_length(correction.translation) + 2 * config.maxRange * sin(quatAngle(correction.rotation) / 2)
        if ok, simd_length(pose.translation - previous.translation) > 0.02 || quatAngle(deltaR) > 0.005 {
            sigmaSamples += 1
            let e2 = modelError * modelError
            let s2 = sigma * sigma + (e2 - sigma * sigma) / Float(min(sigmaSamples, 50))
            sigma = max(s2.squareRoot(), 0.05)
        }

        // 5. Velocity and map update.
        if dt > 0 {
            let newVelocity = (pose.translation - previous.translation) / dt
            velocity = ok ? newVelocity : velocity * 0.5
        }
        status.distanceTravelled += simd_length(pose.translation - previous.translation)
        integrate(deskewed, pose: pose, time: frameEnd, addToMap: ok)
        status.framesProcessed += 1

        if map.voxelCount > 600_000 {
            map.removeFar(from: pose.translation, radius: config.maxRange * 1.5)
        }
    }

    private func integrate(_ points: [(LidarPoint, SIMD3<Float>)], pose: Pose, time: Double, addToMap: Bool) {
        let R = simd_float3x3(pose.rotation)
        let t = pose.translation
        var world = [SIMD3<Float>]()
        world.reserveCapacity(points.count)
        let room = config.maxOutputPoints - output.count
        if room > 0 { output.reserveCapacity(output.count + min(room, points.count)) }
        for (i, (src, body)) in points.enumerated() {
            let w = R * body + t
            world.append(w)
            if i < room {
                output.append(LidarPoint(x: w.x, y: w.y, z: w.z, intensity: src.intensity))
            }
        }
        if addToMap {
            map.add(voxelDownsample(world, voxelSize: config.mapVoxelSize * 0.5))
        }
        poses.append((time, pose))
        trajectory.append(t)
        status.pose = pose
        status.mapVoxels = map.voxelCount
        status.outputPoints = output.count
    }

    /// Registration-map points (downsampled), handy for a lightweight preview.
    public func mapPoints() -> [SIMD3<Float>] { map.allPoints() }
}
