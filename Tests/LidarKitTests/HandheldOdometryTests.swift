import Foundation
import simd
import XCTest
@testable import LidarKit

/// End-to-end test of the handheld pipeline on simulated data: a room with a few boxes,
/// scanned by a sensor that is held still for a moment and then waved around.
final class HandheldOdometryTests: XCTestCase {
    func testTracksSimulatedHandheldMotion() throws {
        let sim = HandheldSimulator()
        let data = sim.generate(duration: 6, pointsPerSecond: 64_000)

        let start = Date()
        let odometry = HandheldOdometry()
        feed(odometry, data)
        odometry.flush()
        let elapsed = Date().timeIntervalSince(start)

        let status = odometry.status
        XCTAssertEqual(status.phase, .tracking)
        XCTAssertGreaterThan(status.framesProcessed, 40)

        // Gyro bias must be recovered from the hold-still phase.
        XCTAssertLessThan(simd_length(status.gyroBias - sim.gyroBias), 0.003)

        let (posErr, rotErr) = trajectoryError(odometry, sim)
        let mapErr = medianSceneDistance(odometry.output, sim)
        report("handheld (IMU+deskew)", elapsed: elapsed, frames: status.framesProcessed,
               degraded: status.framesDegraded, posErr: posErr, rotErr: rotErr, mapErr: mapErr)

        XCTAssertLessThan(posErr, 0.05, "max position error (m)")
        XCTAssertLessThan(rotErr, 1.0, "max rotation error (deg)")
        XCTAssertLessThan(mapErr, 0.02, "median distance of output points to true surfaces (m)")
        XCTAssertLessThan(status.framesDegraded, 3)
    }

    func testDeskewImprovesMapSharpness() throws {
        let sim = HandheldSimulator()
        let data = sim.generate(duration: 4, pointsPerSecond: 30_000)

        var config = HandheldOdometry.Config()
        config.deskew = false
        let naive = HandheldOdometry(config: config)
        feed(naive, data)
        naive.flush()

        let full = HandheldOdometry()
        feed(full, data)
        full.flush()

        let naiveErr = medianSceneDistance(naive.output, sim)
        let fullErr = medianSceneDistance(full.output, sim)
        report("no deskew", elapsed: 0, frames: naive.status.framesProcessed, degraded: naive.status.framesDegraded,
               posErr: trajectoryError(naive, sim).0, rotErr: trajectoryError(naive, sim).1, mapErr: naiveErr)
        XCTAssertLessThan(fullErr, naiveErr)
    }

    func testGyroIntegratorRecoversRotation() {
        var g = GyroIntegrator()
        // 1 rad/s about Z for 1 s at 200 Hz.
        for i in 0...200 {
            g.add(IMUSample(time: Double(i) / 200, gyro: SIMD3(0, 0, 1), accel: SIMD3(0, 0, 9.81)))
        }
        let r = g.relativeRotation(from: 1.0, to: 0.0)!
        XCTAssertEqual(quatAngle(r), 1.0, accuracy: 1e-3)
        XCTAssertEqual(r.axis.z, 1, accuracy: 1e-3)
        // Mid-point interpolation.
        XCTAssertEqual(quatAngle(g.relativeRotation(from: 0.5025, to: 0)!), 0.5025, accuracy: 1e-3)
    }

    func testICPRecoversKnownOffset() {
        // Three orthogonal planes, sampled on a grid.
        var pts = [SIMD3<Float>]()
        for i in 0..<40 {
            for j in 0..<40 {
                let a = Float(i) * 0.1, b = Float(j) * 0.1
                pts.append(SIMD3(a, b, 0))
                pts.append(SIMD3(a, 0, b))
                pts.append(SIMD3(0, a, b))
            }
        }
        var map = VoxelMap(voxelSize: 0.3)
        map.add(pts)
        let truth = Pose(rotation: quatExp(SIMD3(0.02, -0.03, 0.05)), translation: SIMD3(0.1, -0.05, 0.08))
        let source = voxelDownsample(pts, voxelSize: 0.15).map { truth.inverse.apply($0) }
        let result = ICP.register(source, to: map, initial: .identity, maxCorrespondenceDistance: 1.0, kernel: 0.1)
        XCTAssertLessThan(simd_length(result.pose.translation - truth.translation), 0.005)
        XCTAssertLessThan(quatAngle(result.pose.rotation.inverse * truth.rotation), 0.002)
    }

    // MARK: Helpers

    private func feed(_ odometry: HandheldOdometry, _ data: HandheldSimulator.Output) {
        // Interleave like the real stream: ~1 packet of 300 points, IMU as time passes.
        var imuIndex = 0
        var i = 0
        while i < data.points.count {
            let chunk = Array(data.points[i..<min(i + 300, data.points.count)])
            let t = chunk.last!.time
            while imuIndex < data.imu.count, data.imu[imuIndex].time <= t {
                odometry.add(imu: data.imu[imuIndex])
                imuIndex += 1
            }
            odometry.add(points: chunk)
            if (i / 300) % 10 == 0 { odometry.process() }
            i += 300
        }
        while imuIndex < data.imu.count {
            odometry.add(imu: data.imu[imuIndex])
            imuIndex += 1
        }
    }

    /// Max errors over all frames: estimated pose vs ground truth (both start at origin).
    private func trajectoryError(_ o: HandheldOdometry, _ sim: HandheldSimulator) -> (Float, Float) {
        // The estimate's world frame is gravity-aligned at the start pose; the simulator's
        // initial attitude is a pure pitch, so after levelling both frames coincide.
        var maxPos: Float = 0, maxRot: Float = 0
        for (t, pose) in o.poses {
            let truth = sim.pose(at: t)
            maxPos = max(maxPos, simd_length(pose.translation - truth.translation))
            maxRot = max(maxRot, quatAngle(pose.rotation.inverse * truth.rotation) * 180 / .pi)
        }
        return (maxPos, maxRot)
    }

    private func medianSceneDistance(_ points: [LidarPoint], _ sim: HandheldSimulator) -> Float {
        guard !points.isEmpty else { return .infinity }
        let step = max(1, points.count / 20_000)
        var d = stride(from: 0, to: points.count, by: step).map { sim.scene.distance(to: points[$0].position) }
        d.sort()
        return d[d.count / 2]
    }

    private func report(_ name: String, elapsed: TimeInterval, frames: Int, degraded: Int,
                        posErr: Float, rotErr: Float, mapErr: Float) {
        let msg = String(format: "%@: %d frames (%d degraded), %.1f ms/frame, max pos err %.3f m, max rot err %.2f°, median map err %.4f m",
                         name, frames, degraded, frames > 0 ? elapsed * 1000 / Double(frames) : 0, posErr, rotErr, mapErr)
        print(msg)
        // Surfaces as an annotation on GitHub Actions.
        if ProcessInfo.processInfo.environment["GITHUB_ACTIONS"] != nil {
            print("::notice title=Odometry::\(msg)")
        }
    }
}

// MARK: - Simulator

struct Box {
    var lo: SIMD3<Float>
    var hi: SIMD3<Float>

    /// Ray/box hit distance from outside (slab method).
    func hit(origin o: SIMD3<Float>, direction d: SIMD3<Float>) -> Float? {
        let inv = 1 / d
        let t1 = (lo - o) * inv, t2 = (hi - o) * inv
        let tmin = pointwiseMin(t1, t2).max(), tmax = pointwiseMax(t1, t2).min()
        guard tmax >= max(tmin, 0) else { return nil }
        return tmin > 0 ? tmin : nil
    }

    func distance(to p: SIMD3<Float>) -> Float {
        let c = (lo + hi) / 2, h = (hi - lo) / 2
        let q = abs(p - c) - h
        let outside = simd_length(pointwiseMax(q, .zero))
        let inside = min(q.max(), 0)
        return abs(outside + inside)
    }
}

struct Scene {
    var room = Box(lo: SIMD3(-4, -3, -1.2), hi: SIMD3(6, 4, 2.0))
    var boxes = [
        Box(lo: SIMD3(2.0, 1.0, -1.2), hi: SIMD3(2.6, 1.6, 2.0)),   // pillar
        Box(lo: SIMD3(-2.5, -2.0, -1.2), hi: SIMD3(-1.5, -0.8, -0.4)), // low cabinet
        Box(lo: SIMD3(3.5, -2.5, -1.2), hi: SIMD3(5.0, -1.5, 0.5)),  // shelf
        Box(lo: SIMD3(-1.0, 2.8, 0.2), hi: SIMD3(0.5, 4.0, 1.0)),    // wall unit
    ]

    func cast(origin o: SIMD3<Float>, direction d: SIMD3<Float>) -> Float? {
        // Inside the room: exit distance.
        let inv = 1 / d
        let t1 = (room.lo - o) * inv, t2 = (room.hi - o) * inv
        var best = pointwiseMax(t1, t2).min()
        for b in boxes {
            if let t = b.hit(origin: o, direction: d), t < best { best = t }
        }
        return best.isFinite && best > 0 ? best : nil
    }

    func distance(to p: SIMD3<Float>) -> Float {
        let q = p - room.lo, r = room.hi - p
        var d = min(min(q.min(), r.min()), Float.infinity)
        d = abs(d)
        for b in boxes { d = min(d, b.distance(to: p)) }
        return d
    }
}

struct HandheldSimulator {
    struct Output {
        var points: [TimedPoint]
        var imu: [IMUSample]
    }

    let scene = Scene()
    let stillTime: Double = 1.3
    let gyroBias = SIMD3<Float>(0.010, -0.020, 0.006)
    let initialTilt = simd_quatf(angle: 0.12, axis: SIMD3(0, 1, 0)) // pure pitch
    let t0: Double = 1_000 // lidar clock offset

    /// Ground-truth sensor pose (body -> world) at lidar time `t`.
    func pose(at t: Double) -> Pose {
        let tau = Float(max(0, t - t0 - stillTime))
        // Smooth ramp-in so velocity starts at zero.
        let ramp = tau < 1 ? tau * tau * (3 - 2 * tau) : 1
        let p = SIMD3<Float>(0.9 * sin(0.5 * tau), 0.6 * (1 - cos(0.45 * tau)), 0.12 * sin(1.1 * tau)) * ramp
        let yaw = 0.7 * sin(0.8 * tau) * ramp
        let pitch = 0.18 * sin(1.3 * tau) * ramp
        let roll = 0.15 * sin(1.7 * tau) * ramp
        let q = simd_quatf(angle: yaw, axis: SIMD3(0, 0, 1))
            * simd_quatf(angle: pitch, axis: SIMD3(0, 1, 0))
            * simd_quatf(angle: roll, axis: SIMD3(1, 0, 0))
        return Pose(rotation: (q * initialTilt).normalized, translation: p)
    }

    func generate(duration: Double, pointsPerSecond: Double) -> Output {
        var rng = SplitMix64(seed: 7)
        var points = [TimedPoint]()
        let n = Int(duration * pointsPerSecond)
        points.reserveCapacity(n)
        let golden = Float.pi * (3 - 5.0.squareRoot().float)
        for i in 0..<n {
            let t = t0 + Double(i) / pointsPerSecond
            // Spiral-ish coverage of most of the sphere (the L2 sees 360° x 96°+).
            let z = Float(rng.nextUnit()) * 1.6 - 0.6
            let r = (1 - z * z).squareRoot()
            let phi = Float(i) * golden + Float(rng.nextUnit()) * 0.01
            let dirBody = SIMD3<Float>(r * cos(phi), r * sin(phi), z)
            let pose = self.pose(at: t)
            let dirWorld = pose.rotation.act(dirBody)
            guard let range = scene.cast(origin: pose.translation, direction: dirWorld) else { continue }
            let noisy = range + Float(rng.nextUnit() - 0.5) * 0.01
            let pBody = dirBody * noisy
            points.append(TimedPoint(point: LidarPoint(x: pBody.x, y: pBody.y, z: pBody.z, intensity: 100), time: t))
        }

        var imu = [IMUSample]()
        let rate = 250.0
        let h = 1e-3
        for k in 0..<Int(duration * rate) {
            let t = t0 + Double(k) / rate
            let qa = pose(at: t - h).rotation, qb = pose(at: t + h).rotation
            let dq = (qa.inverse * qb).normalized
            let angle = quatAngle(dq)
            let axis = angle > 1e-9 ? dq.axis * (dq.real < 0 ? -1 : 1) : SIMD3<Float>(0, 0, 1)
            let omega = axis * angle / Float(2 * h)
            // Specific force = R^T (a + g); acceleration by finite differences.
            let p0 = pose(at: t - 0.01).translation, p1 = pose(at: t).translation, p2 = pose(at: t + 0.01).translation
            let a = (p2 - 2 * p1 + p0) / Float(0.01 * 0.01)
            let f = pose(at: t).rotation.inverse.act(a + SIMD3(0, 0, 9.81))
            imu.append(IMUSample(time: t, gyro: omega + gyroBias, accel: f))
        }
        return Output(points: points, imu: imu)
    }
}

private extension Double {
    var float: Float { Float(self) }
}
