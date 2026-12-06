import Foundation
import XCTest
@testable import LidarKit

final class ProtocolTests: XCTestCase {
    func testCRC32MatchesStandardCheckValue() {
        XCTAssertEqual(L2Protocol.crc32(Array("123456789".utf8)), 0xCBF4_3926)
        XCTAssertEqual(L2Protocol.crc32([UInt8]()), 0)
    }

    func testStartRotationPacketLayout() {
        let bytes = [UInt8](L2Protocol.startRotationPacket())
        XCTAssertEqual(bytes.count, 32)
        XCTAssertEqual(Array(bytes[0..<4]), [0x55, 0xAA, 0x05, 0x0A])
        XCTAssertEqual(Array(bytes[4..<8]), [100, 0, 0, 0])     // user command packet
        XCTAssertEqual(Array(bytes[8..<12]), [32, 0, 0, 0])     // total size
        XCTAssertEqual(Array(bytes[12..<20]), [2, 0, 0, 0, 0, 0, 0, 0]) // standby, value 0 = start
        let crc = L2Protocol.crc32(bytes[12..<20])
        XCTAssertEqual(Array(bytes[20..<24]), L2Protocol.le(crc))
        XCTAssertEqual(Array(bytes[30..<32]), [0x00, 0xFF])
    }

    func testFramerDecodesCommandPacketAndSkipsGarbage() {
        var framer = PacketFramer()
        let garbage: [UInt8] = [1, 2, 3, 0x55, 0xAA]
        let packet = [UInt8](L2Protocol.stopRotationPacket())
        let out = framer.feed(garbage + packet + packet)
        XCTAssertEqual(out.count, 2)
        if case .other(let type, let size) = out[0] {
            XCTAssertEqual(type, 100)
            XCTAssertEqual(size, 32)
        } else {
            XCTFail("expected .other")
        }
    }

    func testFramerHandlesSplitPackets() {
        var framer = PacketFramer()
        let packet = [UInt8](makePointPacket(ranges: [1000]))
        XCTAssertTrue(framer.feed(packet[0..<500]).isEmpty)
        XCTAssertEqual(framer.feed(packet[500...]).count, 1)
    }

    func testFramerRejectsCorruptedPacket() {
        var framer = PacketFramer()
        var packet = [UInt8](makePointPacket(ranges: [1000]))
        packet[200] ^= 0xFF
        XCTAssertTrue(framer.feed(packet).isEmpty)
        XCTAssertEqual(framer.crcErrors, 1)
    }

    func testPointConversionWithIdealCalibration() throws {
        // With zero offsets/angles: x = -sin(theta)*cos(alpha)*r, y = cos(theta)*cos(alpha)*r,
        // z = sin(alpha)*r.
        let packet = makePointPacket(ranges: [2000, 0, 3000], angleMin: 0, angleIncrement: .pi / 2,
                                     horizontalStart: 0, horizontalStep: 0)
        var framer = PacketFramer()
        let decoded = framer.feed([UInt8](packet))
        guard case .points(let p) = try XCTUnwrap(decoded.first) else { return XCTFail("expected points") }
        XCTAssertEqual(p.pointCount, 3)
        XCTAssertEqual(p.ranges, [2000, 0, 3000])
        XCTAssertEqual(p.intensities, [10, 11, 12])

        let pts = p.points()
        XCTAssertEqual(pts.count, 2) // the zero range is skipped
        XCTAssertEqual(pts[0].x, 0, accuracy: 1e-5)
        XCTAssertEqual(pts[0].y, 2, accuracy: 1e-5)
        XCTAssertEqual(pts[0].z, 0, accuracy: 1e-5)
        XCTAssertEqual(pts[0].intensity, 10)
        // Third sample: alpha = pi -> pointing backwards (-y).
        XCTAssertEqual(pts[1].y, -3, accuracy: 1e-4)
        XCTAssertEqual(pts[1].z, 0, accuracy: 1e-4)
    }

    func testPLYRoundTrip() throws {
        let cloud = PointCloud(points: [
            LidarPoint(x: 1, y: 2, z: 3, intensity: 4),
            LidarPoint(x: -1, y: -2.5, z: 0.25, intensity: 255),
        ])
        let url = FileManager.default.temporaryDirectory.appendingPathComponent("l2-test-\(UUID()).ply")
        defer { try? FileManager.default.removeItem(at: url) }
        try PLY.write(cloud, to: url)
        let read = try PLY.read(from: url)
        XCTAssertEqual(read.points, cloud.points)
    }

    func testPLYReadsASCII() throws {
        let text = """
        ply
        format ascii 1.0
        element vertex 2
        property float x
        property float y
        property float z
        end_header
        1 2 3
        4 5 6

        """
        let url = FileManager.default.temporaryDirectory.appendingPathComponent("l2-test-\(UUID()).ply")
        defer { try? FileManager.default.removeItem(at: url) }
        try Data(text.utf8).write(to: url)
        let read = try PLY.read(from: url)
        XCTAssertEqual(read.points.map(\.position), [SIMD3(1, 2, 3), SIMD3(4, 5, 6)])
    }

    // MARK: Helpers

    /// Builds a 1044-byte point-data packet the way the lidar would.
    private func makePointPacket(ranges: [UInt16], angleMin: Float = 0, angleIncrement: Float = 0.01,
                                 horizontalStart: Float = 0, horizontalStep: Float = 0) -> Data {
        var payload = [UInt8]()
        func u32(_ v: UInt32) { payload += L2Protocol.le(v) }
        func f32(_ v: Float) { u32(v.bitPattern) }

        // DataInfo
        u32(7); u32(1020); u32(1_700_000_000); u32(0)
        // LidarInsideState
        u32(0); u32(0); f32(0); f32(0); f32(0); f32(40); f32(0); f32(0); f32(35)
        // LidarCalibParam: a, b, theta bias, alpha bias, beta, xi, range bias, range scale
        f32(0); f32(0); f32(0); f32(0); f32(0); f32(0); f32(0); f32(0.001)
        // Line info
        f32(horizontalStart); f32(horizontalStep); f32(0.1); f32(0.05); f32(100)
        f32(angleMin); f32(angleIncrement); f32(1e-5)
        u32(UInt32(ranges.count))
        for i in 0..<300 {
            let r = i < ranges.count ? ranges[i] : 0
            payload += [UInt8(r & 0xFF), UInt8(r >> 8)]
        }
        for i in 0..<300 { payload.append(i < ranges.count ? UInt8(10 + i) : 0) }
        XCTAssertEqual(payload.count, 1020)
        return L2Protocol.makePacket(type: 102, payload: payload)
    }
}
