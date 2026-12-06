import Foundation

/// A single lidar return. 16 bytes, laid out to be uploaded directly to the GPU as a `float4`.
public struct LidarPoint: Sendable, Equatable {
    public var x: Float
    public var y: Float
    public var z: Float
    /// Reflectivity, 0-255.
    public var intensity: Float

    public init(x: Float, y: Float, z: Float, intensity: Float) {
        self.x = x
        self.y = y
        self.z = z
        self.intensity = intensity
    }

    public var position: SIMD3<Float> { SIMD3(x, y, z) }
    public var distance: Float { (x * x + y * y + z * z).squareRoot() }
}

public struct BoundingBox: Sendable, Equatable {
    public var min: SIMD3<Float>
    public var max: SIMD3<Float>

    public var center: SIMD3<Float> { (min + max) * 0.5 }
    public var size: SIMD3<Float> { max - min }
    public var radius: Float {
        let s = size
        return 0.5 * (s.x * s.x + s.y * s.y + s.z * s.z).squareRoot()
    }
}

/// A captured point cloud plus some metadata.
public struct PointCloud: Sendable {
    public var points: [LidarPoint]
    public var capturedAt: Date
    public var duration: TimeInterval

    public init(points: [LidarPoint], capturedAt: Date = Date(), duration: TimeInterval = 0) {
        self.points = points
        self.capturedAt = capturedAt
        self.duration = duration
    }

    public var count: Int { points.count }
    public var isEmpty: Bool { points.isEmpty }

    public var bounds: BoundingBox? { Self.bounds(of: points) }

    public static func bounds<C: Collection>(of points: C) -> BoundingBox? where C.Element == LidarPoint {
        guard let first = points.first else { return nil }
        var lo = first.position, hi = first.position
        for p in points {
            let v = p.position
            lo = pointwiseMin(lo, v)
            hi = pointwiseMax(hi, v)
        }
        return BoundingBox(min: lo, max: hi)
    }
}

/// Which scalar drives the false-colour ramp.
public enum ColorField: Int, CaseIterable, Identifiable, Sendable {
    case height = 0
    case distance = 1
    case intensity = 2

    public var id: Int { rawValue }

    public var title: String {
        switch self {
        case .height: "Height (Z)"
        case .distance: "Distance"
        case .intensity: "Intensity"
        }
    }

    public func value(of p: LidarPoint) -> Float {
        switch self {
        case .height: p.z
        case .distance: p.distance
        case .intensity: p.intensity
        }
    }
}

public enum PointCloudStatistics {
    /// Robust (percentile-clipped) value range of a field, estimated from a sample so it
    /// stays cheap on clouds with millions of points.
    public static func range<C: RandomAccessCollection>(of field: ColorField, in points: C,
                             lowerPercentile: Double = 0.02, upperPercentile: Double = 0.98,
                             sampleSize: Int = 50_000) -> ClosedRange<Float>
        where C.Element == LidarPoint, C.Index == Int {
        guard !points.isEmpty else { return 0...1 }
        let stride = Swift.max(1, points.count / sampleSize)
        var values = [Float]()
        values.reserveCapacity(points.count / stride + 1)
        var i = points.startIndex
        while i < points.endIndex {
            let v = field.value(of: points[i])
            if v.isFinite { values.append(v) }
            i += stride
        }
        guard !values.isEmpty else { return 0...1 }
        values.sort()
        let lo = values[Int(Double(values.count - 1) * lowerPercentile)]
        var hi = values[Int(Double(values.count - 1) * upperPercentile)]
        if hi <= lo { hi = lo + 1e-3 }
        return lo...hi
    }
}
