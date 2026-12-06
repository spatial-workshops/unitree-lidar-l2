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
            if updateColorRanges { colorRanges = ranges }
            if fitView {
                bounds = newBounds
                fitRevision += 1
            }
            revision += 1
        }
    }

    struct Snapshot {
        var points: [LidarPoint]
        var revision: Int
        var fitRevision: Int
        var bounds: BoundingBox?
        var colorRanges: [ColorField: ClosedRange<Float>]
    }

    func snapshot(ifNewerThan seen: Int) -> Snapshot? {
        lock.withLock {
            guard revision != seen else { return nil }
            return Snapshot(points: points, revision: revision, fitRevision: fitRevision,
                            bounds: bounds, colorRanges: colorRanges)
        }
    }
}
