import LidarKit
import SwiftUI

struct ContentView: View {
    @Bindable var session: LidarSession

    var body: some View {
        NavigationSplitView {
            Sidebar(session: session)
                .navigationSplitViewColumnWidth(min: 280, ideal: 300, max: 380)
        } detail: {
            ZStack(alignment: .bottomLeading) {
                PointCloudView(store: session.store, settings: session.settings, controller: session.viewer)
                    .ignoresSafeArea()
                ViewerOverlay(session: session)
                    .padding(10)
            }
            .navigationTitle(session.displaySource == .scan ? session.scanName : "Live")
            .toolbar {
                ToolbarItem(placement: .principal) {
                    Picker("Source", selection: $session.displaySource) {
                        ForEach(LidarSession.DisplaySource.allCases) { Text($0.rawValue).tag($0) }
                    }
                    .pickerStyle(.segmented)
                    .frame(width: 160)
                }
                ToolbarItem {
                    Button { session.resetView() } label: {
                        Label("Reset View", systemImage: "scope")
                    }
                    .help("Frame the whole cloud (F or double-click)")
                }
            }
        }
    }
}

private struct ViewerOverlay: View {
    var session: LidarSession

    var body: some View {
        VStack(alignment: .leading, spacing: 2) {
            Text("\(session.displayedPointCount.formatted()) points")
                .font(.callout.monospacedDigit())
            Text("Drag: orbit · Right/⌥-drag: pan · Scroll/pinch: zoom · F: frame")
                .font(.caption)
                .foregroundStyle(.secondary)
        }
        .padding(8)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 8))
    }
}

private struct Sidebar: View {
    @Bindable var session: LidarSession

    var body: some View {
        Form {
            connectionSection
            deviceSection
            scanSection
            displaySection
            filesSection
        }
        .formStyle(.grouped)
    }

    // MARK: Sections

    private var connectionSection: some View {
        Section("Connection") {
            TextField("Lidar IP", text: $session.lidarIP)
                .disabled(session.isConnected)
            TextField("Lidar port", value: $session.lidarPort, format: .number.grouping(.never))
                .disabled(session.isConnected)
            TextField("Local port", value: $session.localPort, format: .number.grouping(.never))
                .disabled(session.isConnected)

            HStack {
                statusDot
                Text(session.statusText)
                    .font(.callout)
                    .foregroundStyle(.secondary)
                    .lineLimit(2)
                Spacer()
                if session.isConnected {
                    Button("Disconnect") { session.disconnect() }
                } else {
                    Button("Connect") { session.connect() }
                        .buttonStyle(.borderedProminent)
                }
            }

            if case .waitingForData = session.connectionState {
                Text("Checklist: lidar powered (12 V) and spinning · Ethernet cable connected · this Mac's Ethernet adapter set to 192.168.1.2 / 255.255.255.0 · L2Viewer allowed under System Settings › Privacy & Security › Local Network.")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }
        }
    }

    private var statusDot: some View {
        let color: Color = switch session.connectionState {
        case .streaming: .green
        case .waitingForData: .orange
        case .failed: .red
        case .disconnected: .gray
        }
        return Circle().fill(color).frame(width: 9, height: 9)
    }

    private var deviceSection: some View {
        Section("Device") {
            let s = session.stats
            LabeledContent("Firmware", value: s.version.map { "\($0.softwareString) (hw \($0.hardwareString))" } ?? "—")
            LabeledContent("Packets / s", value: session.isConnected ? String(format: "%.0f", session.packetsPerSecond) : "—")
            LabeledContent("Points / s", value: session.isConnected ? String(format: "%.0f", session.pointsPerSecond) : "—")
            if let state = s.state {
                LabeledContent("APD temperature", value: String(format: "%.1f °C", state.apdTemperature))
                LabeledContent("IMU temperature", value: String(format: "%.1f °C", state.imuTemperature))
                LabeledContent("Dirty index", value: String(format: "%.3f", state.dirtyIndex))
            }
            if let imu = s.imu {
                let a = imu.linearAcceleration
                LabeledContent("Accel (m/s²)", value: String(format: "%.2f, %.2f, %.2f", a.x, a.y, a.z))
            }
            HStack {
                Button("Start motor") { session.startMotor() }
                Button("Stop motor") { session.stopMotor() }
            }
            .disabled(!session.isConnected)
        }
    }

    private var scanSection: some View {
        Section("Scan") {
            Picker("Duration", selection: $session.scanDuration) {
                Text("5 s").tag(5.0)
                Text("10 s").tag(10.0)
                Text("20 s").tag(20.0)
                Text("30 s").tag(30.0)
                Text("60 s").tag(60.0)
            }
            .disabled(session.isScanning)

            if session.isScanning {
                ProgressView(value: session.scanProgress) {
                    Text("Scanning… \(session.scanPointCount.formatted()) points")
                        .font(.callout.monospacedDigit())
                }
                Button("Stop Early") { session.finishScan() }
            } else {
                Button {
                    session.startScan()
                } label: {
                    Label("Start Scan", systemImage: "dot.radiowaves.left.and.right")
                        .frame(maxWidth: .infinity)
                }
                .buttonStyle(.borderedProminent)
                .disabled(session.connectionState != .streaming)

                Text("Keep the lidar still. The L2's non-repetitive scan pattern fills in detail the longer you scan.")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }

            if let scan = session.scan {
                LabeledContent("Last scan", value: "\(scan.count.formatted()) points")
                Button("Export PLY…") { session.exportPLY() }
            }
        }
    }

    private var displaySection: some View {
        Section("Display") {
            Picker("Colour by", selection: $session.settings.colorField) {
                ForEach(ColorField.allCases) { Text($0.title).tag($0) }
            }
            LabeledContent("Point size") {
                Slider(value: $session.settings.pointSize, in: 1...8)
            }
            Toggle("Ground grid (1 m)", isOn: $session.settings.showGrid)
            Toggle("Axes (X red, Y green, Z blue)", isOn: $session.settings.showAxes)
            LabeledContent("Range filter") {
                HStack(spacing: 4) {
                    TextField("min", value: $session.minRange, format: .number.precision(.fractionLength(0...2)))
                        .frame(width: 50)
                    Text("–")
                    TextField("max", value: $session.maxRange, format: .number.precision(.fractionLength(0...1)))
                        .frame(width: 50)
                    Text("m")
                }
            }
        }
    }

    private var filesSection: some View {
        Section("Files") {
            Button("Open PLY…") { session.openPLY() }
            Button("Load Demo Cloud") { session.loadDemo() }
                .help("A synthetic room, for trying the viewer without the lidar")
        }
    }
}
