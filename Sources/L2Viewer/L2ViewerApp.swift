import AppKit
import SwiftUI

@main
struct L2ViewerApp: App {
    @NSApplicationDelegateAdaptor(AppDelegate.self) private var appDelegate
    @State private var session = LidarSession()

    var body: some Scene {
        WindowGroup("L2 Viewer") {
            ContentView(session: session)
                .frame(minWidth: 900, minHeight: 600)
        }
        .commands {
            CommandGroup(after: .newItem) {
                Button("Open PLY…") { session.openPLY() }
                    .keyboardShortcut("o")
                Button("Export Scan as PLY…") { session.exportPLY() }
                    .keyboardShortcut("e")
                    .disabled(session.scan == nil)
            }
            CommandMenu("Lidar") {
                Button(session.isConnected ? "Disconnect" : "Connect") {
                    session.isConnected ? session.disconnect() : session.connect()
                }
                .keyboardShortcut("k")
                Button("Start Scan") { session.startScan() }
                    .keyboardShortcut("s", modifiers: [.command, .shift])
                    .disabled(session.connectionState != .streaming || session.isScanning)
                Divider()
                Button("Reset View") { session.resetView() }
                    .keyboardShortcut("0")
            }
        }
    }
}

final class AppDelegate: NSObject, NSApplicationDelegate {
    func applicationDidFinishLaunching(_ notification: Notification) {
        // Needed when launched as a bare executable (`swift run`) rather than an .app bundle.
        NSApp.setActivationPolicy(.regular)
        NSApp.activate()
    }

    func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}
