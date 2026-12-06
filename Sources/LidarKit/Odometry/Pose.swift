import Foundation
import simd

/// A lidar point with an absolute timestamp on the lidar's clock (seconds).
public struct TimedPoint: Sendable {
    public var point: LidarPoint
    public var time: Double

    public init(point: LidarPoint, time: Double) {
        self.point = point
        self.time = time
    }
}

/// One IMU reading in the lidar frame (the L2's IMU axes are parallel to the lidar's).
public struct IMUSample: Sendable {
    public var time: Double
    /// rad/s
    public var gyro: SIMD3<Float>
    /// m/s² (specific force: reads about +9.8 on the up axis at rest)
    public var accel: SIMD3<Float>

    public init(time: Double, gyro: SIMD3<Float>, accel: SIMD3<Float>) {
        self.time = time
        self.gyro = gyro
        self.accel = accel
    }

    public init(_ packet: LidarIMUPacket) {
        self.init(time: packet.info.timestamp, gyro: packet.angularVelocity, accel: packet.linearAcceleration)
    }
}

/// Rigid transform: p_world = rotation * p_body + translation.
public struct Pose: Sendable, Equatable {
    public var rotation: simd_quatf
    public var translation: SIMD3<Float>

    public static let identity = Pose(rotation: simd_quatf(ix: 0, iy: 0, iz: 0, r: 1), translation: .zero)

    public init(rotation: simd_quatf, translation: SIMD3<Float>) {
        self.rotation = rotation
        self.translation = translation
    }

    @inline(__always)
    public func apply(_ p: SIMD3<Float>) -> SIMD3<Float> { rotation.act(p) + translation }

    public var inverse: Pose {
        let inv = rotation.inverse
        return Pose(rotation: inv, translation: -inv.act(translation))
    }

    /// self ∘ other
    public static func * (a: Pose, b: Pose) -> Pose {
        Pose(rotation: (a.rotation * b.rotation).normalized, translation: a.rotation.act(b.translation) + a.translation)
    }

    public var matrix: simd_float3x3 { simd_float3x3(rotation) }
}

/// Exponential map of a rotation vector (axis * angle) to a unit quaternion.
@inline(__always)
func quatExp(_ w: SIMD3<Float>) -> simd_quatf {
    let angle = simd_length(w)
    if angle < 1e-9 {
        return simd_quatf(ix: w.x * 0.5, iy: w.y * 0.5, iz: w.z * 0.5, r: 1).normalized
    }
    return simd_quatf(angle: angle, axis: w / angle)
}

/// Rotation angle of a unit quaternion (radians, 0...π).
@inline(__always)
func quatAngle(_ q: simd_quatf) -> Float {
    2 * atan2(simd_length(q.imag), abs(q.real))
}

/// Smallest rotation taking unit vector `a` onto unit vector `b`.
func rotationBetween(_ a: SIMD3<Float>, _ b: SIMD3<Float>) -> simd_quatf {
    let an = simd_normalize(a), bn = simd_normalize(b)
    let d = simd_dot(an, bn)
    if d > 0.999999 { return simd_quatf(ix: 0, iy: 0, iz: 0, r: 1) }
    if d < -0.999999 {
        var axis = simd_cross(SIMD3(1, 0, 0), an)
        if simd_length(axis) < 1e-3 { axis = simd_cross(SIMD3(0, 1, 0), an) }
        return simd_quatf(angle: .pi, axis: simd_normalize(axis))
    }
    return simd_quatf(from: an, to: bn)
}
