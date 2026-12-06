// l2probe — command-line check that the Unitree L2 is reachable and streaming.
//
//   swift run l2probe                       # listen 10 s with factory defaults
//   swift run l2probe --seconds 30
//   swift run l2probe --lidar-ip 192.168.1.62 --lidar-port 6101 --local-port 6201
//   swift run l2probe --stop                # put the motor in standby and exit
//   swift run l2probe --start               # spin the motor up and exit
//   swift run l2probe --ply scan.ply        # also save every point received to a PLY

import Foundation
import LidarKit

var config = LidarConnectionConfig()
var seconds = 10.0
var command: String?
var plyPath: String?

var args = CommandLine.arguments.dropFirst()
func nextValue(_ flag: String) -> String {
    guard let v = args.popFirst() else {
        FileHandle.standardError.write(Data("missing value for \(flag)\n".utf8))
        exit(2)
    }
    return v
}
while let arg = args.popFirst() {
    switch arg {
    case "--lidar-ip": config.lidarIP = nextValue(arg)
    case "--lidar-port": config.lidarPort = UInt16(nextValue(arg)) ?? config.lidarPort
    case "--local-port": config.localPort = UInt16(nextValue(arg)) ?? config.localPort
    case "--bind": config.bindAddress = nextValue(arg)
    case "--seconds": seconds = Double(nextValue(arg)) ?? seconds
    case "--start": command = "start"
    case "--stop": command = "stop"
    case "--ply": plyPath = nextValue(arg)
    case "-h", "--help":
        print("""
        usage: l2probe [--lidar-ip IP] [--lidar-port N] [--local-port N] [--bind IP]
                       [--seconds S] [--ply FILE] [--start | --stop]
        """)
        exit(0)
    default:
        FileHandle.standardError.write(Data("unknown argument \(arg)\n".utf8))
        exit(2)
    }
}

print("L2 probe: lidar \(config.lidarIP):\(config.lidarPort), listening on \(config.bindAddress):\(config.localPort)")

let capture = CaptureBuffer()
let connection = LidarUDPConnection(config: config)
let printedFirst = ManagedFlag()
connection.onDatagram = { capture.noteDatagram(bytes: $0) }
connection.onPacket = { packet in
    capture.ingest(packet)
    if case .points(let p) = packet, printedFirst.setOnce() {
        let pts = p.points()
        print("First point packet: seq \(p.info.seq), \(p.pointCount) samples, \(pts.count) valid points")
        for pt in pts.prefix(5) {
            print(String(format: "  (%.3f, %.3f, %.3f)  intensity %.0f", pt.x, pt.y, pt.z, pt.intensity))
        }
    }
}

do {
    try connection.start()
} catch {
    print("error: \(error.localizedDescription)")
    exit(1)
}

switch command {
case "start":
    connection.startRotation()
    Thread.sleep(forTimeInterval: 0.5)
    print("Sent start-rotation command.")
    exit(0)
case "stop":
    connection.stopRotation()
    Thread.sleep(forTimeInterval: 0.5)
    print("Sent standby (stop rotation) command.")
    exit(0)
default:
    break
}

connection.startRotation()
connection.requestVersion()
if plyPath != nil { capture.beginScan() }

var lastPrinted = capture.snapshotStats()
var printedVersion = false
for second in 1...max(1, Int(seconds.rounded(.up))) {
    Thread.sleep(forTimeInterval: 1)
    let s = capture.snapshotStats()
    if !printedVersion, let v = s.version {
        print("Lidar firmware \(v.softwareString), hardware \(v.hardwareString) \(v.name)")
        printedVersion = true
    }
    var line = String(format: "[%3ds] datagrams %5d  point pkts %4d  imu pkts %4d  points %6d",
                      second,
                      s.datagrams - lastPrinted.datagrams,
                      s.pointPackets - lastPrinted.pointPackets,
                      s.imuPackets - lastPrinted.imuPackets,
                      s.pointsReceived - lastPrinted.pointsReceived)
    if let st = s.state {
        line += String(format: "  APD %.1f°C", st.apdTemperature)
    }
    print(line)
    lastPrinted = s
    if s.datagrams == 0, second == 3 {
        print("""
        No data yet. Check:
          • the lidar has 12 V power and is spinning
          • this machine's Ethernet adapter has IP 192.168.1.2, mask 255.255.255.0
          • nothing else (e.g. L2Viewer) is already using UDP port \(config.localPort)
          • the firewall / Local Network permission allows incoming UDP
        """)
    }
}

if let plyPath {
    let points = capture.endScan()
    let url = URL(fileURLWithPath: plyPath)
    do {
        try PLY.write(PointCloud(points: points, duration: seconds), to: url)
        print("Wrote \(points.count) points to \(url.path)")
    } catch {
        print("error writing PLY: \(error.localizedDescription)")
    }
}

connection.stop()
let total = capture.snapshotStats()
print("Done. \(total.pointPackets) point packets, \(total.imuPackets) IMU packets, \(total.pointsReceived) points.")
exit(total.datagrams > 0 ? 0 : 1)

final class ManagedFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var value = false
    /// Returns true the first time only.
    func setOnce() -> Bool {
        lock.withLock {
            if value { return false }
            value = true
            return true
        }
    }
}
