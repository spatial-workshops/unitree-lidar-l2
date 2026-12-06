import Foundation
import simd

/// Integrates gyro readings into an orientation history, so the sensor's rotation can be
/// looked up for any timestamp (used to deskew points and to predict the next pose).
///
/// The orientation is relative to the first integrated sample; only *relative* rotations
/// between two times are meaningful.
struct GyroIntegrator {
    struct Entry {
        var time: Double
        var orientation: simd_quatf
        var rate: SIMD3<Float>
    }

    var bias = SIMD3<Float>(repeating: 0)
    /// How much history to keep, in seconds.
    var horizon: Double = 10

    private(set) var history: [Entry] = []
    private var head = 0 // index of the oldest live entry (amortised trimming)

    var latestTime: Double? { history.last?.time }
    var earliestTime: Double? { head < history.count ? history[head].time : nil }

    mutating func add(_ s: IMUSample) {
        let rate = s.gyro - bias
        guard let last = history.last else {
            history.append(Entry(time: s.time, orientation: simd_quatf(ix: 0, iy: 0, iz: 0, r: 1), rate: rate))
            return
        }
        let dt = s.time - last.time
        if dt <= 0 { return } // duplicate / out of order
        var q = last.orientation
        if dt < 0.2 {
            // Trapezoidal rate, body-frame (right) multiplication.
            let w = (last.rate + rate) * 0.5 * Float(dt)
            q = (q * quatExp(w)).normalized
        } // else: a gap in the data; hold orientation rather than integrate garbage.
        history.append(Entry(time: s.time, orientation: q, rate: rate))

        // Trim old entries.
        while head < history.count - 1, s.time - history[head].time > horizon { head += 1 }
        if head > 4096 {
            history.removeFirst(head)
            head = 0
        }
    }

    /// Orientation at time `t`, interpolated; extrapolates up to `slack` seconds past the ends.
    func orientation(at t: Double, slack: Double = 0.05) -> simd_quatf? {
        guard head < history.count else { return nil }
        let first = history[head], last = history[history.count - 1]
        if t <= first.time {
            return first.time - t <= slack ? first.orientation : nil
        }
        if t >= last.time {
            guard t - last.time <= slack else { return nil }
            return (last.orientation * quatExp(last.rate * Float(t - last.time))).normalized
        }
        // Binary search for the bracketing pair.
        var lo = head, hi = history.count - 1
        while hi - lo > 1 {
            let mid = (lo + hi) / 2
            if history[mid].time <= t { lo = mid } else { hi = mid }
        }
        let a = history[lo], b = history[hi]
        let u = Float((t - a.time) / (b.time - a.time))
        return simd_slerp(a.orientation, b.orientation, u)
    }

    /// Rotation that takes a vector in the body frame at `t1` to the body frame at `t0`:
    /// R(t0)^-1 · R(t1).
    func relativeRotation(from t1: Double, to t0: Double) -> simd_quatf? {
        guard let q0 = orientation(at: t0), let q1 = orientation(at: t1) else { return nil }
        return (q0.inverse * q1).normalized
    }
}
