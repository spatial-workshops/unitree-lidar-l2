import Foundation
import LidarKit

/// Hands point data from the app model to the renderer without going through SwiftUI.
/// The renderer polls `revision` every frame and re-uploads only when it changed.
final class PointCloudStore: @unchecked Sendable {
    private let lock = NSLock()
    private var points: [LidarPoint] = []
    private var bounds: BoundingBox?
    private var colorRanges: [ColorField: ClosedRange<Float>] = [:]
    private(set) var revision = 0
    private var fitRevision = 0
    private var liveSource: CaptureBuffer?

    var count: Int { lock.withLock { points.count } }

    /// Replaces the displayed points. `fitView` asks the renderer to frame the new cloud.
    func replace(_ newPoints: [LidarPoint], fitView: Bool, updateColorRanges: Bool = true) {
        var ranges: [ColorField: ClosedRange<Float>] = [:]
        if updateColorRanges {
            for field in ColorField.allCases {
                ranges[field] = PointCloudStatistics.range(of: field, in: newPoints, sampleSize: 20_000)
            }
            if !newPoints.isEmpty { ranges[.intensity] = 0...max(ranges[.intensity]!.upperBound, 1) }
        }
        let newBounds = fitView ? PointCloud.bounds(of: newPoints) : nil
        lock.withLock {
            points = newPoints
            liveSource = nil
            if updateColorRanges { colorRanges = ranges }
            if fitView {
                bounds = newBounds
                fitRevision += 1
            }
            revision += 1
        }
    }

    /// Shows the capture buffer's live window. The renderer copies it straight into GPU
    /// memory at a capped rate, so no point arrays pass through the main thread.
    func showLive(_ source: CaptureBuffer, fitView: Bool) {
        lock.withLock {
            points = []
            liveSource = source
            if fitView { fitRevision += 1 }
            revision += 1
        }
    }

    private var trajectory: [SIMD3<Float>] = []
    private var trajectoryRevision = 0

    /// Sensor path to draw (empty hides it).
    func setTrajectory(_ path: [SIMD3<Float>]) {
        lock.withLock {
            trajectory = path
            trajectoryRevision += 1
        }
    }

    func trajectory(ifNewerThan seen: Int) -> (path: [SIMD3<Float>], revision: Int)? {
        lock.withLock {
            guard trajectoryRevision != seen else { return nil }
            return (trajectory, trajectoryRevision)
        }
    }

    struct Snapshot {
        var points: [LidarPoint]
        var revision: Int
        var fitRevision: Int
        var bounds: BoundingBox?
        var colorRanges: [ColorField: ClosedRange<Float>]
        var liveSource: CaptureBuffer?
    }

    func snapshot(ifNewerThan seen: Int) -> Snapshot? {
        lock.withLock {
            guard revision != seen else { return nil }
            return Snapshot(points: points, revision: revision, fitRevision: fitRevision,
                            bounds: bounds, colorRanges: colorRanges, liveSource: liveSource)
        }
    }
}
