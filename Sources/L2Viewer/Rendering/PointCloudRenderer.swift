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
    var background = SIMD3<Double>(0.06, 0.06, 0.08)
}

private struct Uniforms {
    var mvp: simd_float4x4
    var pointSize: Float
    var colorField: UInt32
    var rangeMin: Float
    var rangeMax: Float
}

private struct LineVertex {
    var position: SIMD4<Float>
    var color: SIMD4<Float>
}

/// Draws the point cloud (plus a ground grid and axes) with Metal.
final class PointCloudRenderer: NSObject, MTKViewDelegate {
    let device: MTLDevice
    let store: PointCloudStore
    var camera = OrbitCamera()
    var settings = RenderSettings()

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

    func resetView() {
        guard let snap = store.snapshot(ifNewerThan: -2), let b = snap.bounds ?? PointCloud.bounds(of: snap.points) else {
            camera = OrbitCamera()
            return
        }
        let yaw = camera.yaw, pitch = camera.pitch
        camera = OrbitCamera()
        camera.yaw = yaw
        camera.pitch = pitch
        camera.fit(b.center, radius: b.radius)
    }

    private func uploadIfNeeded() {
        guard let snap = store.snapshot(ifNewerThan: seenRevision) else { return }
        seenRevision = snap.revision
        colorRanges = snap.colorRanges
        pointCount = snap.points.count
        if pointCount > 0 {
            // A fresh buffer per update, so we never overwrite memory the GPU may still be
            // reading for the previous frame. Updates happen at most ~20x per second.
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

    private func uploadTrajectoryIfNeeded() {
        guard let traj = store.trajectory(ifNewerThan: seenTrajectoryRevision) else { return }
        seenTrajectoryRevision = traj.revision
        guard traj.path.count >= 1 else {
            trajectoryBuffer = nil
            trajectoryVertexCount = 0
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
        trajectoryBuffer = device.makeBuffer(bytes: verts, length: verts.count * MemoryLayout<LineVertex>.stride)
    }

    // MARK: MTKViewDelegate

    func mtkView(_ view: MTKView, drawableSizeWillChange size: CGSize) {}

    func draw(in view: MTKView) {
        uploadIfNeeded()
        uploadTrajectoryIfNeeded()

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
                                rangeMin: range.lowerBound, rangeMax: range.upperBound)

        encoder.setDepthStencilState(depthState)

        // Points.
        if pointCount > 0, let pointBuffer {
            encoder.setRenderPipelineState(pointPipeline)
            encoder.setVertexBuffer(pointBuffer, offset: 0, index: 0)
            encoder.setVertexBytes(&uniforms, length: MemoryLayout<Uniforms>.stride, index: 1)
            encoder.drawPrimitives(type: .point, vertexStart: 0, vertexCount: pointCount)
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
