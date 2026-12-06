import Foundation

/// Generates a synthetic "room" point cloud roughly like what an L2 sitting on a desk
/// would see, so the viewer can be tried without hardware.
public enum DemoScene {
    public static func makeRoom(pointCount: Int = 400_000, seed: UInt64 = 42) -> PointCloud {
        var rng = SplitMix64(seed: seed)
        func r(_ lo: Float, _ hi: Float) -> Float { lo + (hi - lo) * Float(rng.nextUnit()) }
        func noise() -> Float { r(-0.01, 0.01) }

        // Room is 8 x 6 x 3 m, lidar at origin, 0.8 m above the floor.
        let xMin: Float = -3, xMax: Float = 5, yMin: Float = -3, yMax: Float = 3
        let floorZ: Float = -0.8, ceilZ: Float = 2.2

        var pts = [LidarPoint]()
        pts.reserveCapacity(pointCount)
        for _ in 0..<pointCount {
            let pick = r(0, 1)
            let p: SIMD3<Float>
            var reflect: Float = r(20, 80)
            switch pick {
            case ..<0.25: p = SIMD3(r(xMin, xMax), r(yMin, yMax), floorZ + noise())
            case ..<0.40: p = SIMD3(r(xMin, xMax), r(yMin, yMax), ceilZ + noise())
            case ..<0.52: p = SIMD3(xMax + noise(), r(yMin, yMax), r(floorZ, ceilZ))
            case ..<0.62: p = SIMD3(xMin + noise(), r(yMin, yMax), r(floorZ, ceilZ))
            case ..<0.74: p = SIMD3(r(xMin, xMax), yMax + noise(), r(floorZ, ceilZ))
            case ..<0.84: p = SIMD3(r(xMin, xMax), yMin + noise(), r(floorZ, ceilZ))
            case ..<0.92:
                // A table: top plus legs.
                if r(0, 1) < 0.7 {
                    p = SIMD3(r(1.5, 3.0), r(-1.0, 0.0), -0.05 + noise())
                } else {
                    let lx: Float = r(0, 1) < 0.5 ? 1.55 : 2.95
                    let ly: Float = r(0, 1) < 0.5 ? -0.95 : -0.05
                    p = SIMD3(lx + noise(), ly + noise(), r(floorZ, -0.05))
                }
            default:
                // A pillar / person-sized cylinder.
                let a = r(0, 2 * .pi)
                p = SIMD3(2.0 + 0.25 * cos(a), 1.6 + 0.25 * sin(a), r(floorZ, 1.0))
                reflect = r(120, 220)
            }
            // The L2 sees a hemisphere-ish field of view; drop what's straight below it.
            if p.z < -0.3, (p.x * p.x + p.y * p.y) < 0.4 { continue }
            pts.append(LidarPoint(x: p.x, y: p.y, z: p.z, intensity: reflect))
        }
        return PointCloud(points: pts, capturedAt: Date(), duration: 0)
    }
}

struct SplitMix64 {
    var state: UInt64
    init(seed: UInt64) { state = seed }
    mutating func next() -> UInt64 {
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
    mutating func nextUnit() -> Double { Double(next() >> 11) / Double(1 << 53) }
}
