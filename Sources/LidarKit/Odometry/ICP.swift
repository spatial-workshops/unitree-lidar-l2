import Foundation
import simd

/// Point-to-point ICP against a `VoxelMap`, solved with Gauss-Newton on SE(3) and a
/// Geman-McClure robust kernel (the scheme used by KISS-ICP).
enum ICP {
    struct Result {
        var pose: Pose
        var correspondences: Int
        var iterations: Int
        var rmse: Float
    }

    static func register(_ source: [SIMD3<Float>], to map: VoxelMap, initial: Pose,
                         maxCorrespondenceDistance: Float, kernel: Float,
                         maxIterations: Int = 30, convergence: Float = 1e-4) -> Result {
        var pose = initial
        let maxD2 = maxCorrespondenceDistance * maxCorrespondenceDistance
        let k2 = kernel * kernel
        var correspondences = 0
        var rmse: Float = 0
        var iteration = 0

        // Split the correspondence search across cores; each chunk owns its accumulator.
        let chunkCount = min(ProcessInfo.processInfo.activeProcessorCount, max(1, source.count / 256))
        let chunkSize = (source.count + chunkCount - 1) / max(chunkCount, 1)
        let accumulators = (0..<chunkCount).map { _ in Accumulator() }

        while iteration < maxIterations {
            iteration += 1
            let R = simd_float3x3(pose.rotation)
            let t = pose.translation

            DispatchQueue.concurrentPerform(iterations: chunkCount) { c in
                let acc = accumulators[c]
                acc.reset()
                let lo = c * chunkSize, hi = min(lo + chunkSize, source.count)
                guard lo < hi else { return }
                for i in lo..<hi {
                    let w = R * source[i] + t
                    guard let match = map.nearest(to: w), match.distanceSquared < maxD2 else { continue }
                    let r = w - match.point
                    let r2 = match.distanceSquared
                    let weight = Double(k2 / ((kernel + r2) * (kernel + r2)))
                    acc.n += 1
                    acc.sumSq += Double(r2)
                    // Rows of the 3x6 Jacobian d r / d(v, ω) = [ I | -[w]x ].
                    accumulate(&acc.H, &acc.g, axis: 0, rot: SIMD3(0, w.z, -w.y), residual: r.x, weight: weight)
                    accumulate(&acc.H, &acc.g, axis: 1, rot: SIMD3(-w.z, 0, w.x), residual: r.y, weight: weight)
                    accumulate(&acc.H, &acc.g, axis: 2, rot: SIMD3(w.y, -w.x, 0), residual: r.z, weight: weight)
                }
            }

            var H = [Double](repeating: 0, count: 36)
            var g = [Double](repeating: 0, count: 6)
            var n = 0
            var sumSq: Double = 0
            for acc in accumulators {
                for k in 0..<36 { H[k] += acc.H[k] }
                for k in 0..<6 { g[k] += acc.g[k] }
                n += acc.n
                sumSq += acc.sumSq
            }

            correspondences = n
            rmse = n > 0 ? Float((sumSq / Double(n)).squareRoot()) : 0
            guard n >= 6, let delta = solve6(H, g.map { -$0 }) else { break }

            let v = SIMD3<Float>(Float(delta[0]), Float(delta[1]), Float(delta[2]))
            let omega = SIMD3<Float>(Float(delta[3]), Float(delta[4]), Float(delta[5]))
            let dq = quatExp(omega)
            pose = Pose(rotation: (dq * pose.rotation).normalized, translation: dq.act(pose.translation) + v)

            if simd_length(v) + simd_length(omega) < convergence { break }
        }
        return Result(pose: pose, correspondences: correspondences, iterations: iteration, rmse: rmse)
    }

    /// Per-thread normal-equation accumulator.
    private final class Accumulator: @unchecked Sendable {
        var H = [Double](repeating: 0, count: 36)
        var g = [Double](repeating: 0, count: 6)
        var n = 0
        var sumSq: Double = 0

        func reset() {
            for k in 0..<36 { H[k] = 0 }
            for k in 0..<6 { g[k] = 0 }
            n = 0
            sumSq = 0
        }
    }

    @inline(__always)
    private static func accumulate(_ H: inout [Double], _ g: inout [Double], axis: Int,
                                   rot: SIMD3<Float>, residual: Float, weight: Double) {
        // Jacobian row: e_axis in the translation block, `rot` in the rotation block.
        let wr = weight * Double(residual)
        let rx = Double(rot.x), ry = Double(rot.y), rz = Double(rot.z)
        H[axis * 6 + axis] += weight
        H[axis * 6 + 3] += weight * rx
        H[axis * 6 + 4] += weight * ry
        H[axis * 6 + 5] += weight * rz
        H[3 * 6 + axis] += weight * rx
        H[4 * 6 + axis] += weight * ry
        H[5 * 6 + axis] += weight * rz
        H[3 * 6 + 3] += weight * rx * rx
        H[3 * 6 + 4] += weight * rx * ry
        H[3 * 6 + 5] += weight * rx * rz
        H[4 * 6 + 3] += weight * ry * rx
        H[4 * 6 + 4] += weight * ry * ry
        H[4 * 6 + 5] += weight * ry * rz
        H[5 * 6 + 3] += weight * rz * rx
        H[5 * 6 + 4] += weight * rz * ry
        H[5 * 6 + 5] += weight * rz * rz
        g[axis] += wr
        g[3] += wr * rx
        g[4] += wr * ry
        g[5] += wr * rz
    }

    /// Solves the symmetric positive-definite 6x6 system H x = b (Cholesky, lightly damped).
    static func solve6(_ H: [Double], _ b: [Double]) -> [Double]? {
        var L = [Double](repeating: 0, count: 36)
        var trace: Double = 0
        for i in 0..<6 { trace += H[i * 7] }
        let damping: Double = 1e-9 * trace + 1e-12
        for i in 0..<6 {
            for j in 0...i {
                var sum = H[i * 6 + j] + (i == j ? damping : 0)
                for k in 0..<j { sum -= L[i * 6 + k] * L[j * 6 + k] }
                if i == j {
                    guard sum > 0 else { return nil }
                    L[i * 6 + i] = sum.squareRoot()
                } else {
                    L[i * 6 + j] = sum / L[j * 6 + j]
                }
            }
        }
        var y = [Double](repeating: 0, count: 6)
        for i in 0..<6 {
            var sum = b[i]
            for k in 0..<i { sum -= L[i * 6 + k] * y[k] }
            y[i] = sum / L[i * 6 + i]
        }
        var x = [Double](repeating: 0, count: 6)
        for i in stride(from: 5, through: 0, by: -1) {
            var sum = y[i]
            for k in (i + 1)..<6 { sum -= L[k * 6 + i] * x[k] }
            x[i] = sum / L[i * 6 + i]
        }
        return x
    }
}
