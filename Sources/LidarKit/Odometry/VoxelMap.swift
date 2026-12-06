import Foundation
import simd

/// Sparse voxel grid storing a few points per voxel, with fast nearest-neighbour lookup.
/// This is the "local map" that new frames are registered against (KISS-ICP style).
///
/// Uses its own open-addressing hash table: the generic `Dictionary` is several times
/// slower for the millions of lookups ICP performs per second.
struct VoxelMap {
    let voxelSize: Float
    let maxPointsPerVoxel: Int

    private var keys: [UInt64]
    private var slots: [Int32]
    private var mask: Int
    private var occupied = 0

    private(set) var voxelKeys: [UInt64] = []
    private var counts: [UInt8] = []
    private var points: [SIMD3<Float>] = [] // voxelCount * maxPointsPerVoxel

    private static let empty = UInt64.max

    init(voxelSize: Float, maxPointsPerVoxel: Int = 20, initialCapacity: Int = 1 << 16) {
        self.voxelSize = voxelSize
        self.maxPointsPerVoxel = maxPointsPerVoxel
        var cap = 1
        while cap < initialCapacity { cap <<= 1 }
        keys = [UInt64](repeating: Self.empty, count: cap)
        slots = [Int32](repeating: -1, count: cap)
        mask = cap - 1
    }

    var voxelCount: Int { voxelKeys.count }
    var isEmpty: Bool { voxelKeys.isEmpty }

    @inline(__always)
    private func coords(_ p: SIMD3<Float>) -> SIMD3<Int32> {
        SIMD3<Int32>(p / voxelSize, rounding: .down)
    }

    @inline(__always)
    private static func key(_ c: SIMD3<Int32>) -> UInt64 {
        let o: Int64 = 1 << 20
        let x = UInt64(truncatingIfNeeded: Int64(c.x) + o) & 0x1F_FFFF
        let y = UInt64(truncatingIfNeeded: Int64(c.y) + o) & 0x1F_FFFF
        let z = UInt64(truncatingIfNeeded: Int64(c.z) + o) & 0x1F_FFFF
        return x | (y << 21) | (z << 42)
    }

    @inline(__always)
    private func hash(_ k: UInt64) -> Int {
        Int(truncatingIfNeeded: (k &* 0x9E37_79B9_7F4A_7C15) >> 20) & mask
    }

    @inline(__always)
    private func find(_ k: UInt64) -> Int32 {
        var i = hash(k)
        while true {
            let existing = keys[i]
            if existing == k { return slots[i] }
            if existing == Self.empty { return -1 }
            i = (i + 1) & mask
        }
    }

    private mutating func insertSlot(_ k: UInt64) -> Int32 {
        if (occupied + 1) * 2 > keys.count { grow() }
        var i = hash(k)
        while true {
            let existing = keys[i]
            if existing == k { return slots[i] }
            if existing == Self.empty {
                let v = Int32(voxelKeys.count)
                keys[i] = k
                slots[i] = v
                occupied += 1
                voxelKeys.append(k)
                counts.append(0)
                points.append(contentsOf: repeatElement(SIMD3<Float>(repeating: 0), count: maxPointsPerVoxel))
                return v
            }
            i = (i + 1) & mask
        }
    }

    private mutating func grow() {
        let newCap = keys.count * 2
        keys = [UInt64](repeating: Self.empty, count: newCap)
        slots = [Int32](repeating: -1, count: newCap)
        mask = newCap - 1
        for (v, k) in voxelKeys.enumerated() {
            var i = hash(k)
            while keys[i] != Self.empty { i = (i + 1) & mask }
            keys[i] = k
            slots[i] = Int32(v)
        }
    }

    /// Adds points (already in the map frame). Full voxels ignore further points.
    mutating func add<S: Sequence>(_ newPoints: S) where S.Element == SIMD3<Float> {
        for p in newPoints {
            let v = Int(insertSlot(Self.key(coords(p))))
            let n = Int(counts[v])
            if n < maxPointsPerVoxel {
                points[v * maxPointsPerVoxel + n] = p
                counts[v] = UInt8(n + 1)
            }
        }
    }

    /// Nearest stored point to `q` among the 27 surrounding voxels.
    @inline(__always)
    func nearest(to q: SIMD3<Float>) -> (point: SIMD3<Float>, distanceSquared: Float)? {
        let c = coords(q)
        var best = Float.greatestFiniteMagnitude
        var bestPoint = SIMD3<Float>(repeating: 0)
        for dz in Int32(-1)...1 {
            for dy in Int32(-1)...1 {
                for dx in Int32(-1)...1 {
                    let v = find(Self.key(c &+ SIMD3(dx, dy, dz)))
                    if v < 0 { continue }
                    let base = Int(v) * maxPointsPerVoxel
                    let n = Int(counts[Int(v)])
                    for i in 0..<n {
                        let p = points[base + i]
                        let d = simd_distance_squared(p, q)
                        if d < best {
                            best = d
                            bestPoint = p
                        }
                    }
                }
            }
        }
        return best < .greatestFiniteMagnitude ? (bestPoint, best) : nil
    }

    /// Keeps only voxels within `radius` of `center` (bounds memory on long walks).
    mutating func removeFar(from center: SIMD3<Float>, radius: Float) {
        var kept = VoxelMap(voxelSize: voxelSize, maxPointsPerVoxel: maxPointsPerVoxel, initialCapacity: keys.count / 2)
        let r2 = radius * radius
        for v in 0..<voxelKeys.count {
            let n = Int(counts[v])
            guard n > 0 else { continue }
            let first = points[v * maxPointsPerVoxel]
            if simd_distance_squared(first, center) <= r2 {
                kept.add(points[(v * maxPointsPerVoxel)..<(v * maxPointsPerVoxel + n)])
            }
        }
        self = kept
    }

    /// All stored points (for debugging / display).
    func allPoints() -> [SIMD3<Float>] {
        var out = [SIMD3<Float>]()
        out.reserveCapacity(voxelKeys.count * 4)
        for v in 0..<voxelKeys.count {
            let n = Int(counts[v])
            out.append(contentsOf: points[(v * maxPointsPerVoxel)..<(v * maxPointsPerVoxel + n)])
        }
        return out
    }
}

/// Keeps one point per voxel (the first one seen) — a cheap, order-preserving downsample.
func voxelDownsample(_ pts: [SIMD3<Float>], voxelSize: Float) -> [SIMD3<Float>] {
    var seen = Set<SIMD3<Int32>>()
    seen.reserveCapacity(pts.count / 2)
    var out = [SIMD3<Float>]()
    out.reserveCapacity(pts.count / 2)
    for p in pts {
        if seen.insert(SIMD3<Int32>(p / voxelSize, rounding: .down)).inserted {
            out.append(p)
        }
    }
    return out
}
