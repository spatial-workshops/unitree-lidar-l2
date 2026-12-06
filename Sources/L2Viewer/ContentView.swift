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
        // Each section is its own view so SwiftUI only re-renders the section whose data
        // changed (e.g. telemetry updates touch the Device section only).
        Form {
            ConnectionSection(session: session)
            DeviceSection(session: session)
            ScanSection(session: session)
            DisplaySection(session: session)
            FilesSection(session: session)
        }
        .formStyle(.grouped)
    }
}

// MARK: - Sidebar sections

private struct ConnectionSection: View {
    @Bindable var session: LidarSession

    var body: some View {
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
}

private struct DeviceSection: View {
    @Bindable var session: LidarSession

    var body: some View {
        Section("Device") {
            let d = session.device
            let live = session.isConnected
            LabeledContent("Firmware", value: d.firmware ?? "—")
            LabeledContent("Packets / s", value: live ? "\(d.packetsPerSecond)" : "—")
            LabeledContent("Points / s", value: live ? d.pointsPerSecond.formatted() : "—")
            if let t = d.apdTemperature {
                LabeledContent("APD temperature", value: String(format: "%.1f °C", t))
            }
            if let t = d.imuTemperature {
                LabeledContent("IMU temperature", value: String(format: "%.1f °C", t))
            }
            if let dirty = d.dirtyIndex {
                LabeledContent("Dirty index", value: String(format: "%.3f", dirty))
            }
            if let a = d.acceleration {
                LabeledContent("Accel (m/s²)", value: String(format: "%.2f, %.2f, %.2f", a.x, a.y, a.z))
            }
            HStack {
                Button("Start motor") { session.startMotor() }
                Button("Stop motor") { session.stopMotor() }
            }
            .disabled(!session.isConnected)
        }
    }
}

private struct ScanSection: View {
    @Bindable var session: LidarSession

    var body: some View {
        Section("Scan") {
            Picker("Mode", selection: $session.scanMode) {
                ForEach(LidarSession.ScanMode.allCases) { Text($0.rawValue).tag($0) }
            }
            .pickerStyle(.segmented)
            .disabled(session.isScanning || session.isFinishing)

            Picker("Duration", selection: $session.scanDuration) {
                if session.scanMode == .still {
                    Text("5 s").tag(5.0)
                    Text("10 s").tag(10.0)
                    Text("20 s").tag(20.0)
                    Text("30 s").tag(30.0)
                    Text("60 s").tag(60.0)
                } else {
                    Text("30 s").tag(30.0)
                    Text("1 min").tag(60.0)
                    Text("2 min").tag(120.0)
                    Text("5 min").tag(300.0)
                }
            }
            .disabled(session.isScanning || session.isFinishing)

            if session.scanMode == .handheld {
                Toggle("Use IMU (gyro) for motion correction", isOn: $session.handheldUsesIMU)
                    .disabled(session.isScanning || session.isFinishing)
            }

            if session.isScanning {
                ProgressView(value: session.scanProgress) {
                    Text("Scanning… \(session.scanPointCount.formatted()) points")
                        .font(.callout.monospacedDigit())
                }
                if session.scanMode == .handheld, let status = session.handheldStatus {
                    HandheldStatusView(status: status)
                }
                Button(session.scanMode == .handheld ? "Finish" : "Stop Early") { session.finishScan() }
            } else if session.isFinishing {
                ProgressView {
                    Text("Processing remaining frames…").font(.callout)
                }
            } else {
                Button {
                    session.startScan()
                } label: {
                    Label("Start Scan", systemImage: session.scanMode == .handheld ? "figure.walk" : "dot.radiowaves.left.and.right")
                        .frame(maxWidth: .infinity)
                }
                .buttonStyle(.borderedProminent)
                .disabled(session.connectionState != .streaming)

                Text(session.scanMode == .still
                     ? "Keep the lidar still. The L2's non-repetitive scan pattern fills in detail the longer you scan."
                     : "Hold the lidar still for the first second (it measures gravity and gyro bias), then walk slowly. Avoid fast spins and featureless spaces like long blank corridors.")
                    .font(.caption)
                    .foregroundStyle(.secondary)
            }

            if let scan = session.scan, !session.isScanning {
                LabeledContent("Last scan", value: "\(scan.count.formatted()) points")
                if let status = session.handheldStatus, !session.scanTrajectory.isEmpty {
                    LabeledContent("Path length", value: String(format: "%.1f m", status.distanceTravelled))
                    if status.framesDegraded > 0 {
                        LabeledContent("Frames not registered", value: "\(status.framesDegraded) of \(status.framesProcessed)")
                    }
                }
                Button("Export PLY…") { session.exportPLY() }
                if !session.scanTrajectory.isEmpty {
                    Button("Export Trajectory CSV…") { session.exportTrajectory() }
                }
            }
        }
    }
}

private struct DisplaySection: View {
    @Bindable var session: LidarSession

    var body: some View {
        Section("Display") {
            Picker("Colour by", selection: $session.settings.colorField) {
                ForEach(ColorField.allCases) { Text($0.title).tag($0) }
            }
            LabeledContent("Point size") {
                Slider(value: $session.settings.pointSize, in: 1...8)
            }
            Toggle("Ground grid (1 m)", isOn: $session.settings.showGrid)
            Toggle("Axes (X red, Y green, Z blue)", isOn: $session.settings.showAxes)
            Toggle("Sensor path (handheld)", isOn: $session.settings.showTrajectory)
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
}

private struct FilesSection: View {
    @Bindable var session: LidarSession

    var body: some View {
        Section("Files") {
            Button("Open PLY…") { session.openPLY() }
            Button("Load Demo Cloud") { session.loadDemo() }
                .help("A synthetic room, for trying the viewer without the lidar")
        }
    }
}

private struct HandheldStatusView: View {
    let status: HandheldOdometry.Status

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            if status.phase == .initializing {
                Label("Hold still — calibrating…", systemImage: "hand.raised.fill")
                    .foregroundStyle(.orange)
            } else {
                Label("Tracking", systemImage: "location.fill")
                    .foregroundStyle(.green)
                Text(String(format: "%.1f m travelled · %d frames", status.distanceTravelled, status.framesProcessed))
                Text("ICP: \(status.lastCorrespondences) matches, \(status.lastIterations) iterations, RMSE \(String(format: "%.3f", status.lastRMSE)) m")
                if status.framesDegraded > 0 {
                    Text("\(status.framesDegraded) frames could not be registered — slow down")
                        .foregroundStyle(.orange)
                }
                if !status.imuInSync {
                    Text("IMU timestamps don't match the point data; using lidar-only tracking")
                        .foregroundStyle(.orange)
                }
            }
        }
        .font(.caption.monospacedDigit())
    }
}
