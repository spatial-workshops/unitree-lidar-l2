import simd

/// Turntable camera orbiting a target point in a Z-up world (the lidar frame is Z-up).
struct OrbitCamera {
    var target = SIMD3<Float>(0, 0, 0)
    var distance: Float = 8
    /// Rotation around +Z, radians.
    var yaw: Float = -.pi * 0.75
    /// Elevation above the XY plane, radians.
    var pitch: Float = 0.5
    var fieldOfView: Float = 50 * .pi / 180

    var eye: SIMD3<Float> {
        let c = cos(pitch)
        return target + distance * SIMD3(c * cos(yaw), c * sin(yaw), sin(pitch))
    }

    mutating func orbit(dx: Float, dy: Float) {
        yaw -= dx * 0.008
        pitch = min(max(pitch + dy * 0.008, -1.55), 1.55)
    }

    mutating func pan(dx: Float, dy: Float, viewHeight: Float) {
        let forward = simd_normalize(target - eye)
        let right = simd_normalize(simd_cross(forward, SIMD3(0, 0, 1)))
        let up = simd_cross(right, forward)
        // Move so the point under the cursor follows the mouse.
        let worldPerPixel = 2 * distance * tan(fieldOfView / 2) / max(viewHeight, 1)
        target += (-dx * right + dy * up) * worldPerPixel
    }

    mutating func zoom(factor: Float) {
        distance = min(max(distance * factor, 0.05), 5_000)
    }

    mutating func fit(_ center: SIMD3<Float>, radius: Float) {
        target = center
        distance = max(radius, 0.5) / sin(fieldOfView / 2) * 0.9
    }

    func viewMatrix() -> simd_float4x4 {
        lookAt(eye: eye, center: target, up: SIMD3(0, 0, 1))
    }

    func projectionMatrix(aspect: Float) -> simd_float4x4 {
        let near = max(distance * 0.002, 0.005)
        let far = distance * 50 + 500
        return perspective(fovy: fieldOfView, aspect: aspect, near: near, far: far)
    }
}

/// Right-handed look-at matrix.
func lookAt(eye: SIMD3<Float>, center: SIMD3<Float>, up: SIMD3<Float>) -> simd_float4x4 {
    let f = simd_normalize(center - eye)
    let s = simd_normalize(simd_cross(f, up))
    let u = simd_cross(s, f)
    return simd_float4x4(columns: (
        SIMD4(s.x, u.x, -f.x, 0),
        SIMD4(s.y, u.y, -f.y, 0),
        SIMD4(s.z, u.z, -f.z, 0),
        SIMD4(-simd_dot(s, eye), -simd_dot(u, eye), simd_dot(f, eye), 1)
    ))
}

/// Right-handed perspective projection with Metal's [0, 1] clip-space depth.
func perspective(fovy: Float, aspect: Float, near: Float, far: Float) -> simd_float4x4 {
    let ys = 1 / tan(fovy * 0.5)
    let xs = ys / aspect
    let zs = far / (near - far)
    return simd_float4x4(columns: (
        SIMD4(xs, 0, 0, 0),
        SIMD4(0, ys, 0, 0),
        SIMD4(0, 0, zs, -1),
        SIMD4(0, 0, zs * near, 0)
    ))
}
