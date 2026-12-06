import Foundation
import LidarKit
import MetalKit
import simd

struct RenderSettings: Equatable {
    var colorField: ColorField = .height
    var pointSize: Float = 2
    var showGrid = true
    var showAxes = true
    var showTrajectory = true
    /// While orbiting/panning, clouds larger than this draw every Nth point to stay fluid.
    var interactivePointBudget = 2_000_000
    var background = SIMD3<Double>(0.06, 0.06, 0.08)
}

private struct Uniforms {
    var mvp: simd_float4x4
    var pointSize: Float
    var colorField: UInt32
    var rangeMin: Float
    var rangeMax: Float
    /// Draw every `stride`-th point (level of detail while interacting).
    var stride: UInt32
}

private struct LineVertex {
    var position: SIMD4<Float>
    var color: SIMD4<Float>
}

/// Draws the point cloud (plus a ground grid and axes) with Metal.
final class PointCloudRenderer: NSObject, MTKViewDelegate {
    let device: MTLDevice
    let store: PointCloudStore
    var camera = OrbitCamera() { didSet { needsRedraw = true } }
    var settings = RenderSettings() { didSet { if settings != oldValue { needsRedraw = true } } }

    /// Frames are only rendered when something changed; the last frame stays on screen.
    private var needsRedraw = true
    private var lastInteraction: CFTimeInterval = 0
    private var lastStride = 1

    // Live mode: points are copied straight from the capture buffer into a small pool of
    // reusable GPU buffers, at most `liveUploadRate` times per second.
    private var liveSource: CaptureBuffer?
    private var livePool: [MTLBuffer] = []
    private var livePoolIndex = 0
    private var seenLiveRevision = -1
    private var lastLiveUpload: CFTimeInterval = 0
    private var liveFitPending = false
    private let liveUploadRate: Double = 15

    private let queue: MTLCommandQueue
    private let pointPipeline: MTLRenderPipelineState
    private let linePipeline: MTLRenderPipelineState
    private let depthState: MTLDepthStencilState

    private var pointBuffer: MTLBuffer?
    private var pointCount = 0
    private var seenRevision = -1
    private var seenFitRevision = 0
    private var colorRanges: [ColorField: ClosedRange<Float>] = [:]

    private var gridBuffer: MTLBuffer?
    private var gridVertexCount = 0
    private var axesBuffer: MTLBuffer?
    private var trajectoryBuffer: MTLBuffer?
    private var trajectoryVertexCount = 0
    private var seenTrajectoryRevision = -1

    init?(view: MTKView, store: PointCloudStore) {
        guard let device = view.device ?? MTLCreateSystemDefaultDevice(),
              let queue = device.makeCommandQueue() else { return nil }
        self.device = device
        self.queue = queue
        self.store = store

        view.colorPixelFormat = .bgra8Unorm
        view.depthStencilPixelFormat = .depth32Float
        view.sampleCount = 1

        do {
            let library = try device.makeLibrary(source: shaderSource, options: nil)

            let p = MTLRenderPipelineDescriptor()
            p.label = "points"
            p.vertexFunction = library.makeFunction(name: "point_vertex")
            p.fragmentFunction = library.makeFunction(name: "point_fragment")
            p.colorAttachments[0].pixelFormat = view.colorPixelFormat
            p.depthAttachmentPixelFormat = view.depthStencilPixelFormat
            pointPipeline = try device.makeRenderPipelineState(descriptor: p)

            let l = MTLRenderPipelineDescriptor()
            l.label = "lines"
            l.vertexFunction = library.makeFunction(name: "line_vertex")
            l.fragmentFunction = library.makeFunction(name: "line_fragment")
            l.colorAttachments[0].pixelFormat = view.colorPixelFormat
            l.colorAttachments[0].isBlendingEnabled = true
            l.colorAttachments[0].sourceRGBBlendFactor = .sourceAlpha
            l.colorAttachments[0].destinationRGBBlendFactor = .oneMinusSourceAlpha
            l.depthAttachmentPixelFormat = view.depthStencilPixelFormat
            linePipeline = try device.makeRenderPipelineState(descriptor: l)
        } catch {
            NSLog("L2Viewer: failed to build Metal pipelines: \(error)")
            return nil
        }

        let d = MTLDepthStencilDescriptor()
        d.depthCompareFunction = .less
        d.isDepthWriteEnabled = true
        guard let depthState = device.makeDepthStencilState(descriptor: d) else { return nil }
        self.depthState = depthState

        super.init()
        buildGrid(halfExtent: 10, spacing: 1)
        buildAxes(length: 1)
    }

    // MARK: Geometry helpers

    private func buildGrid(halfExtent: Int, spacing: Float) {
        var verts = [LineVertex]()
        let e = Float(halfExtent) * spacing
        for i in -halfExtent...halfExtent {
            let v = Float(i) * spacing
            let alpha: Float = i == 0 ? 0.35 : 0.15
            let c = SIMD4<Float>(0.7, 0.7, 0.75, alpha)
            verts.append(LineVertex(position: SIMD4(-e, v, 0, 1), color: c))
            verts.append(LineVertex(position: SIMD4(e, v, 0, 1), color: c))
            verts.append(LineVertex(position: SIMD4(v, -e, 0, 1), color: c))
            verts.append(LineVertex(position: SIMD4(v, e, 0, 1), color: c))
        }
        gridVertexCount = verts.count
        gridBuffer = device.makeBuffer(bytes: verts, length: verts.count * MemoryLayout<LineVertex>.stride)
    }

    private func buildAxes(length l: Float) {
        let r = SIMD4<Float>(1, 0.25, 0.25, 1), g = SIMD4<Float>(0.3, 1, 0.3, 1), b = SIMD4<Float>(0.3, 0.5, 1, 1)
        let verts = [
            LineVertex(position: SIMD4(0, 0, 0, 1), color: r), LineVertex(position: SIMD4(l, 0, 0, 1), color: r),
            LineVertex(position: SIMD4(0, 0, 0, 1), color: g), LineVertex(position: SIMD4(0, l, 0, 1), color: g),
            LineVertex(position: SIMD4(0, 0, 0, 1), color: b), LineVertex(position: SIMD4(0, 0, l, 1), color: b),
        ]
        axesBuffer = device.makeBuffer(bytes: verts, length: verts.count * MemoryLayout<LineVertex>.stride)
    }

    func setNeedsRedraw() {
        needsRedraw = true
    }

    /// Call on every mouse/trackpad camera interaction.
    func noteInteraction() {
        lastInteraction = CACurrentMediaTime()
    }

    private var currentPoints: UnsafeBufferPointer<LidarPoint>? {
        guard let pointBuffer, pointCount > 0 else { return nil }
        return UnsafeBufferPointer(start: pointBuffer.contents().bindMemory(to: LidarPoint.self, capacity: pointCount),
                                   count: pointCount)
    }

    func resetView() {
        guard let points = currentPoints, let b = PointCloud.bounds(of: points) else {
            camera = OrbitCamera()
            return
        }
        let yaw = camera.yaw, pitch = camera.pitch
        camera = OrbitCamera()
        camera.yaw = yaw
        camera.pitch = pitch
        camera.fit(b.center, radius: b.radius)
    }

    private func uploadIfNeeded(now: CFTimeInterval) {
        if let snap = store.snapshot(ifNewerThan: seenRevision) {
            seenRevision = snap.revision
            needsRedraw = true
            liveSource = snap.liveSource
            if let live = liveSource {
                seenLiveRevision = -1
                colorRanges = [:] // recomputed from the first live upload
                lastLiveUpload = 0
                if snap.fitRevision != seenFitRevision {
                    seenFitRevision = snap.fitRevision
                    liveFitPending = true
                }
                if livePool.first.map({ $0.length < live.livePointCapacity * MemoryLayout<LidarPoint>.stride }) ?? true {
                    let length = live.livePointCapacity * MemoryLayout<LidarPoint>.stride
                    livePool = (0..<3).compactMap { _ in device.makeBuffer(length: length, options: .storageModeShared) }
                }
            } else {
                colorRanges = snap.colorRanges
                pointCount = snap.points.count
                if pointCount > 0 {
                    // A fresh buffer per static update, so we never overwrite memory the GPU
                    // may still be reading for the previous frame.
                    pointBuffer = snap.points.withUnsafeBytes { raw in
                        device.makeBuffer(bytes: raw.baseAddress!, length: raw.count, options: .storageModeShared)
                    }
                    if pointBuffer == nil { pointCount = 0 }
                } else {
                    pointBuffer = nil
                }
                if snap.fitRevision != seenFitRevision {
                    seenFitRevision = snap.fitRevision
                    if let b = snap.bounds {
                        camera.fit(b.center, radius: b.radius)
                    }
                }
            }
        }

        // Live window: copy into the next pooled buffer (round-robin, so the GPU can still be
        // reading the previous ones).
        if let live = liveSource, !livePool.isEmpty, now - lastLiveUpload >= 1 / liveUploadRate,
           live.liveRevision != seenLiveRevision {
            lastLiveUpload = now
            let buffer = livePool[livePoolIndex]
            livePoolIndex = (livePoolIndex + 1) % livePool.count
            let (n, revision) = live.copyLive(into: buffer.contents(), capacity: live.livePointCapacity)
            seenLiveRevision = revision
            pointBuffer = buffer
            pointCount = n
            needsRedraw = true
            if (liveFitPending && n > 20_000) || colorRanges.isEmpty, let points = currentPoints {
                var ranges: [ColorField: ClosedRange<Float>] = [:]
                for field in ColorField.allCases {
                    ranges[field] = PointCloudStatistics.range(of: field, in: points, sampleSize: 20_000)
                }
                ranges[.intensity] = 0...max(ranges[.intensity]!.upperBound, 1)
                colorRanges = ranges
                if liveFitPending, n > 20_000, let b = PointCloud.bounds(of: points) {
                    camera.fit(b.center, radius: b.radius)
                    liveFitPending = false
                }
            }
        }
    }

    private func uploadTrajectoryIfNeeded() {
        guard let traj = store.trajectory(ifNewerThan: seenTrajectoryRevision) else { return }
        seenTrajectoryRevision = traj.revision
        guard traj.path.count >= 1 else {
            trajectoryBuffer = nil
            trajectoryVertexCount = 0
            needsRedraw = true
            return
        }
        let color = SIMD4<Float>(1, 0.85, 0.1, 1)
        var verts = [LineVertex]()
        verts.reserveCapacity(traj.path.count * 2 + 6)
        for i in 1..<max(traj.path.count, 1) {
            verts.append(LineVertex(position: SIMD4(traj.path[i - 1], 1), color: color))
            verts.append(LineVertex(position: SIMD4(traj.path[i], 1), color: color))
        }
        // Small cross at the current sensor position.
        let p = traj.path[traj.path.count - 1], s: Float = 0.1
        let marker = SIMD4<Float>(1, 1, 1, 1)
        for axis in 0..<3 {
            var d = SIMD3<Float>(repeating: 0)
            d[axis] = s
            verts.append(LineVertex(position: SIMD4(p - d, 1), color: marker))
            verts.append(LineVertex(position: SIMD4(p + d, 1), color: marker))
        }
        trajectoryVertexCount = verts.count
        needsRedraw = true
        trajectoryBuffer = device.makeBuffer(bytes: verts, length: verts.count * MemoryLayout<LineVertex>.stride)
    }

    // MARK: MTKViewDelegate

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {
        needsRedraw = true
    }

    func draw(in view: MTKView) {
        let now = CACurrentMediaTime()
        uploadIfNeeded(now: now)
        uploadTrajectoryIfNeeded()

        // Level of detail: thin out big clouds while the camera is being dragged, then draw
        // everything again once the interaction stops.
        let interacting = now - lastInteraction < 0.25
        var stride = 1
        if interacting, pointCount > settings.interactivePointBudget, settings.interactivePointBudget > 0 {
            stride = (pointCount + settings.interactivePointBudget - 1) / settings.interactivePointBudget
        }
        guard needsRedraw || stride != lastStride else { return }
        needsRedraw = false
        lastStride = stride

        let bg = settings.background
        view.clearColor = MTLClearColor(red: bg.x, green: bg.y, blue: bg.z, alpha: 1)

        guard let pass = view.currentRenderPassDescriptor,
              let drawable = view.currentDrawable,
              let commandBuffer = queue.makeCommandBuffer(),
              let encoder = commandBuffer.makeRenderCommandEncoder(descriptor: pass) else { return }

        let size = view.drawableSize
        let aspect = Float(size.width / max(size.height, 1))
        let mvp = camera.projectionMatrix(aspect: aspect) * camera.viewMatrix()
        let scale = Float(view.window?.backingScaleFactor ?? 2)
        let range = colorRanges[settings.colorField] ?? 0...1

        var uniforms = Uniforms(mvp: mvp, pointSize: settings.pointSize * scale,
                                colorField: UInt32(settings.colorField.rawValue),
                                rangeMin: range.lowerBound, rangeMax: range.upperBound,
                                stride: UInt32(stride))

        encoder.setDepthStencilState(depthState)

        // Points.
        if pointCount > 0, let pointBuffer {
            encoder.setRenderPipelineState(pointPipeline)
            encoder.setVertexBuffer(pointBuffer, offset: 0, index: 0)
            encoder.setVertexBytes(&uniforms, length: MemoryLayout<Uniforms>.stride, index: 1)
            encoder.drawPrimitives(type: .point, vertexStart: 0, vertexCount: pointCount / stride)
        }

        // Grid & axes.
        encoder.setRenderPipelineState(linePipeline)
        encoder.setVertexBytes(&uniforms, length: MemoryLayout<Uniforms>.stride, index: 1)
        if settings.showGrid, let gridBuffer {
            encoder.setVertexBuffer(gridBuffer, offset: 0, index: 0)
            encoder.drawPrimitives(type: .line, vertexStart: 0, vertexCount: gridVertexCount)
        }
        if settings.showAxes, let axesBuffer {
            encoder.setVertexBuffer(axesBuffer, offset: 0, index: 0)
            encoder.drawPrimitives(type: .line, vertexStart: 0, vertexCount: 6)
        }
        if settings.showTrajectory, trajectoryVertexCount > 0, let trajectoryBuffer {
            encoder.setVertexBuffer(trajectoryBuffer, offset: 0, index: 0)
            encoder.drawPrimitives(type: .line, vertexStart: 0, vertexCount: trajectoryVertexCount)
        }

        encoder.endEncoding()
        commandBuffer.present(drawable)
        commandBuffer.commit()
    }
}
