import AppKit
import MetalKit
import SwiftUI

/// Imperative handle the SwiftUI side uses to poke the renderer (e.g. "reset view").
@MainActor
final class ViewerController {
    fileprivate weak var view: OrbitMTKView?

    func resetView() {
        view?.renderer?.resetView()
    }
}

/// SwiftUI wrapper around the Metal point-cloud view.
struct PointCloudView: NSViewRepresentable {
    let store: PointCloudStore
    var settings: RenderSettings
    var controller: ViewerController

    func makeNSView(context: Context) -> NSView {
        let view = OrbitMTKView(frame: .zero, device: MTLCreateSystemDefaultDevice())
        guard view.device != nil, let renderer = PointCloudRenderer(view: view, store: store) else {
            let label = NSTextField(labelWithString: "Metal is not available on this Mac.")
            label.alignment = .center
            return label
        }
        renderer.settings = settings
        view.renderer = renderer
        view.delegate = renderer
        view.preferredFramesPerSecond = 60
        view.enableSetNeedsDisplay = false
        view.isPaused = false
        controller.view = view
        return view
    }

    func updateNSView(_ nsView: NSView, context: Context) {
        guard let view = nsView as? OrbitMTKView else { return }
        if let renderer = view.renderer, renderer.settings != settings {
            renderer.settings = settings
        }
        controller.view = view
    }
}

/// MTKView that turns mouse / trackpad input into orbit-camera moves.
///
/// - Left drag: orbit
/// - Right drag, Option+drag or two-finger drag with Shift: pan
/// - Scroll wheel / two-finger scroll / pinch: zoom
/// - Double-click: frame the whole cloud
final class OrbitMTKView: MTKView {
    var renderer: PointCloudRenderer?

    override var acceptsFirstResponder: Bool { true }
    override func acceptsFirstMouse(for event: NSEvent?) -> Bool { true }

    override func mouseDown(with event: NSEvent) {
        window?.makeFirstResponder(self)
        if event.clickCount == 2 {
            renderer?.resetView()
        }
    }

    override func viewDidMoveToWindow() {
        super.viewDidMoveToWindow()
        renderer?.setNeedsRedraw()
    }

    override func viewDidChangeBackingProperties() {
        super.viewDidChangeBackingProperties()
        renderer?.setNeedsRedraw()
    }

    override func mouseDragged(with event: NSEvent) {
        guard let renderer else { return }
        renderer.noteInteraction()
        if event.modifierFlags.contains(.option) || event.modifierFlags.contains(.shift) {
            renderer.camera.pan(dx: Float(event.deltaX), dy: Float(event.deltaY), viewHeight: Float(bounds.height))
        } else {
            renderer.camera.orbit(dx: Float(event.deltaX), dy: Float(event.deltaY))
        }
    }

    override func rightMouseDragged(with event: NSEvent) {
        renderer?.noteInteraction()
        renderer?.camera.pan(dx: Float(event.deltaX), dy: Float(event.deltaY), viewHeight: Float(bounds.height))
    }

    override func otherMouseDragged(with event: NSEvent) {
        rightMouseDragged(with: event)
    }

    override func scrollWheel(with event: NSEvent) {
        guard let renderer else { return }
        renderer.noteInteraction()
        if event.modifierFlags.contains(.shift) {
            // Shift + two-finger scroll pans.
            renderer.camera.pan(dx: Float(-event.scrollingDeltaX), dy: Float(-event.scrollingDeltaY),
                                viewHeight: Float(bounds.height))
            return
        }
        let delta = Float(event.hasPreciseScrollingDeltas ? event.scrollingDeltaY * 0.01 : event.scrollingDeltaY * 0.1)
        renderer.camera.zoom(factor: exp(-delta))
    }

    override func magnify(with event: NSEvent) {
        renderer?.noteInteraction()
        renderer?.camera.zoom(factor: Float(1 / max(1 + event.magnification, 0.1)))
    }

    override func keyDown(with event: NSEvent) {
        switch event.charactersIgnoringModifiers {
        case "f", "r": renderer?.resetView()
        default: super.keyDown(with: event)
        }
    }
}
