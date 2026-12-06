import Foundation

/// Wire protocol of the Unitree L2 4D LiDAR.
///
/// Derived from `unitree_lidar_protocol.h` / `unitree_lidar_utilities.h` in
/// https://github.com/unitreerobotics/unilidar_sdk2 (SDK 2.0.x). Every packet is
///
///     FrameHeader (12 bytes) | payload | FrameTail (12 bytes)
///
/// FrameHeader: 0x55 0xAA 0x05 0x0A, uint32 packet_type, uint32 packet_size (whole packet)
/// FrameTail:   uint32 crc32(payload), uint32 msg_type_check, 2 reserved bytes, 0x00 0xFF
///
/// All multi-byte values are little-endian.
public enum L2Protocol {
    public static let headerMagic: [UInt8] = [0x55, 0xAA, 0x05, 0x0A]
    public static let tailMagic: [UInt8] = [0x00, 0xFF]
    public static let headerSize = 12
    public static let tailSize = 12
    /// Largest packet the parser accepts (the 2D scan packet is 5,528 bytes).
    public static let maxPacketSize = 16 * 1024

    public enum PacketType: UInt32, Sendable {
        case userCommand = 100
        case ack = 101
        case pointData = 102
        case pointData2D = 103
        case imuData = 104
        case version = 105
        case timeStamp = 106
        case workModeConfig = 107
        case ipAddressConfig = 108
        case macAddressConfig = 109
    }

    /// `cmd_type` values for a user command packet (type 100).
    public enum UserCommand: UInt32, Sendable {
        case reset = 1
        /// value 0 = start rotating, value 1 = standby (motor stops)
        case standby = 2
        case versionGet = 3
        case latency = 4
        case configReset = 5
        case configGet = 6
        case configAutoStandby = 7
    }

    /// Default network configuration shipped from the factory.
    public static let defaultLidarIP = "192.168.1.62"
    public static let defaultHostIP = "192.168.1.2"
    public static let defaultLidarPort: UInt16 = 6101
    public static let defaultHostPort: UInt16 = 6201

    /// CRC-32 (IEEE 802.3, reflected, poly 0xEDB88320), identical to the SDK's `crc32`.
    public static func crc32<C: Collection>(_ bytes: C) -> UInt32 where C.Element == UInt8 {
        var crc: UInt32 = 0xFFFF_FFFF
        for byte in bytes {
            crc = crcTable[Int((crc ^ UInt32(byte)) & 0xFF)] ^ (crc >> 8)
        }
        return ~crc
    }

    private static let crcTable: [UInt32] = (0..<256).map { i -> UInt32 in
        var c = UInt32(i)
        for _ in 0..<8 {
            c = (c & 1) != 0 ? (0xEDB8_8320 ^ (c >> 1)) : (c >> 1)
        }
        return c
    }

    /// Wraps a payload in a header and tail, as the SDK does when it talks to the lidar.
    public static func makePacket(type: UInt32, payload: [UInt8]) -> Data {
        let size = UInt32(headerSize + payload.count + tailSize)
        var out = [UInt8]()
        out.reserveCapacity(Int(size))
        out += headerMagic
        out += le(type)
        out += le(size)
        out += payload
        out += le(crc32(payload))
        out += le(UInt32(0)) // msg_type_check
        out += [0, 0] // reserved
        out += tailMagic
        return Data(out)
    }

    /// A user control command packet (32 bytes).
    public static func userCommandPacket(_ command: UserCommand, value: UInt32) -> Data {
        makePacket(type: PacketType.userCommand.rawValue, payload: le(command.rawValue) + le(value))
    }

    public static func startRotationPacket() -> Data { userCommandPacket(.standby, value: 0) }
    public static func stopRotationPacket() -> Data { userCommandPacket(.standby, value: 1) }
    public static func resetPacket() -> Data { userCommandPacket(.reset, value: 1) }
    public static func versionRequestPacket() -> Data { userCommandPacket(.versionGet, value: 0) }

    static func le(_ v: UInt32) -> [UInt8] {
        [UInt8(v & 0xFF), UInt8((v >> 8) & 0xFF), UInt8((v >> 16) & 0xFF), UInt8((v >> 24) & 0xFF)]
    }
}

// MARK: - Decoded packets

public struct LidarDataInfo: Sendable, Equatable {
    public var seq: UInt32
    public var payloadSize: UInt32
    public var stampSec: UInt32
    public var stampNsec: UInt32
    public var timestamp: Double { Double(stampSec) + Double(stampNsec) / 1e9 }
}

public struct LidarInsideState: Sendable, Equatable {
    public var sysRotationPeriod: UInt32
    public var comRotationPeriod: UInt32
    public var dirtyIndex: Float
    public var packetLostUp: Float
    public var packetLostDown: Float
    public var apdTemperature: Float
    public var apdVoltage: Float
    public var laserVoltage: Float
    public var imuTemperature: Float
}

public struct LidarCalibration: Sendable, Equatable {
    public var aAxisDist: Float      // m
    public var bAxisDist: Float      // m
    public var thetaAngleBias: Float // rad
    public var alphaAngleBias: Float // rad
    public var betaAngle: Float      // rad
    public var xiAngle: Float        // rad
    public var rangeBias: Float      // mm
    public var rangeScale: Float
}

/// One 3D point-data packet: up to 300 range samples of a single scan line.
public struct LidarPointPacket: Sendable {
    public var info: LidarDataInfo
    public var state: LidarInsideState
    public var calibration: LidarCalibration
    public var comHorizontalAngleStart: Float
    public var comHorizontalAngleStep: Float
    public var scanPeriod: Float
    public var rangeMin: Float
    public var rangeMax: Float
    public var angleMin: Float
    public var angleIncrement: Float
    public var timeIncrement: Float
    public var pointCount: Int
    public var ranges: [UInt16]
    public var intensities: [UInt8]

    public static let maxPoints = 300
    /// 12 header + 1020 payload + 12 tail.
    public static let packetSize = 1044
}

public struct LidarIMUPacket: Sendable, Equatable {
    public var info: LidarDataInfo
    /// (x, y, z, w)
    public var quaternion: SIMD4<Float>
    public var angularVelocity: SIMD3<Float>
    public var linearAcceleration: SIMD3<Float>
}

public struct LidarVersionPacket: Sendable, Equatable {
    public var hardware: [UInt8]
    public var software: [UInt8]
    public var name: String
    public var date: String

    public var hardwareString: String { hardware.map(String.init).joined(separator: ".") }
    public var softwareString: String { software.map(String.init).joined(separator: ".") }
}

public struct LidarAckPacket: Sendable, Equatable {
    public var packetType: UInt32
    public var commandType: UInt32
    public var commandValue: UInt32
    public var status: UInt32
    public var succeeded: Bool { status == 1 }
}

public enum LidarPacket: Sendable {
    case points(LidarPointPacket)
    case imu(LidarIMUPacket)
    case version(LidarVersionPacket)
    case ack(LidarAckPacket)
    case other(type: UInt32, size: Int)
}

// MARK: - Decoding

/// Little-endian reader over a validated packet.
struct ByteReader {
    let bytes: UnsafeRawBufferPointer

    func u8(_ o: Int) -> UInt8 { bytes[o] }
    func u16(_ o: Int) -> UInt16 { UInt16(littleEndian: bytes.loadUnaligned(fromByteOffset: o, as: UInt16.self)) }
    func u32(_ o: Int) -> UInt32 { UInt32(littleEndian: bytes.loadUnaligned(fromByteOffset: o, as: UInt32.self)) }
    func f32(_ o: Int) -> Float { Float(bitPattern: u32(o)) }

    func info(_ o: Int) -> LidarDataInfo {
        LidarDataInfo(seq: u32(o), payloadSize: u32(o + 4), stampSec: u32(o + 8), stampNsec: u32(o + 12))
    }

    func string(_ o: Int, length: Int) -> String {
        let raw = (0..<length).map { u8(o + $0) }.prefix { $0 != 0 }
        return String(decoding: raw, as: UTF8.self)
    }
}

extension LidarPacket {
    /// Decodes one complete, already framed and CRC-checked packet.
    static func decode(type: UInt32, packet: UnsafeRawBufferPointer) -> LidarPacket {
        let r = ByteReader(bytes: packet)
        let size = packet.count
        let d = L2Protocol.headerSize // start of payload

        switch L2Protocol.PacketType(rawValue: type) {
        case .pointData where size >= LidarPointPacket.packetSize:
            let state = LidarInsideState(
                sysRotationPeriod: r.u32(d + 16), comRotationPeriod: r.u32(d + 20),
                dirtyIndex: r.f32(d + 24), packetLostUp: r.f32(d + 28), packetLostDown: r.f32(d + 32),
                apdTemperature: r.f32(d + 36), apdVoltage: r.f32(d + 40),
                laserVoltage: r.f32(d + 44), imuTemperature: r.f32(d + 48))
            let calib = LidarCalibration(
                aAxisDist: r.f32(d + 52), bAxisDist: r.f32(d + 56),
                thetaAngleBias: r.f32(d + 60), alphaAngleBias: r.f32(d + 64),
                betaAngle: r.f32(d + 68), xiAngle: r.f32(d + 72),
                rangeBias: r.f32(d + 76), rangeScale: r.f32(d + 80))
            let n = min(Int(r.u32(d + 116)), LidarPointPacket.maxPoints)
            let rangesOffset = d + 120
            let intensitiesOffset = rangesOffset + 2 * LidarPointPacket.maxPoints
            return .points(LidarPointPacket(
                info: r.info(d), state: state, calibration: calib,
                comHorizontalAngleStart: r.f32(d + 84), comHorizontalAngleStep: r.f32(d + 88),
                scanPeriod: r.f32(d + 92), rangeMin: r.f32(d + 96), rangeMax: r.f32(d + 100),
                angleMin: r.f32(d + 104), angleIncrement: r.f32(d + 108), timeIncrement: r.f32(d + 112),
                pointCount: n,
                ranges: (0..<n).map { r.u16(rangesOffset + 2 * $0) },
                intensities: (0..<n).map { r.u8(intensitiesOffset + $0) }))

        case .imuData where size >= 80:
            return .imu(LidarIMUPacket(
                info: r.info(d),
                quaternion: SIMD4(r.f32(d + 16), r.f32(d + 20), r.f32(d + 24), r.f32(d + 28)),
                angularVelocity: SIMD3(r.f32(d + 32), r.f32(d + 36), r.f32(d + 40)),
                linearAcceleration: SIMD3(r.f32(d + 44), r.f32(d + 48), r.f32(d + 52))))

        case .version where size >= 104:
            return .version(LidarVersionPacket(
                hardware: (0..<4).map { r.u8(d + $0) },
                software: (0..<4).map { r.u8(d + 4 + $0) },
                name: r.string(d + 8, length: 24),
                date: r.string(d + 32, length: 8)))

        case .ack where size >= 40:
            return .ack(LidarAckPacket(
                packetType: r.u32(d), commandType: r.u32(d + 4),
                commandValue: r.u32(d + 8), status: r.u32(d + 12)))

        default:
            return .other(type: type, size: size)
        }
    }
}

// MARK: - Point conversion

extension LidarPointPacket {
    /// Converts the packet's polar samples to Cartesian points in the lidar frame (meters).
    ///
    /// Direct port of `parseFromPacketToPointCloud` from the Unitree SDK.
    /// Frame: origin at the centre of the bottom mounting surface, +X opposite the cable
    /// outlet, +Z up.
    public func appendPoints(to out: inout [LidarPoint], rangeMin userMin: Float = 0, rangeMax userMax: Float = 100) {
        forEachPoint(rangeMin: userMin, rangeMax: userMax) { point, _ in out.append(point) }
    }

    /// Appends points with absolute lidar timestamps (packet stamp + per-sample time step),
    /// as needed for motion correction.
    public func appendTimedPoints(to out: inout [TimedPoint], rangeMin userMin: Float = 0, rangeMax userMax: Float = 100) {
        let t0 = info.timestamp
        forEachPoint(rangeMin: userMin, rangeMax: userMax) { point, dt in
            out.append(TimedPoint(point: point, time: t0 + Double(dt)))
        }
    }

    /// Calls `body` with each valid point and its time offset (seconds) from the packet stamp.
    @inline(__always)
    func forEachPoint(rangeMin userMin: Float, rangeMax userMax: Float, _ body: (LidarPoint, Float) -> Void) {
        let c = calibration
        let sinBeta = sin(c.betaAngle), cosBeta = cos(c.betaAngle)
        let sinXi = sin(c.xiAngle), cosXi = cos(c.xiAngle)
        let cosBetaSinXi = cosBeta * sinXi
        let sinBetaCosXi = sinBeta * cosXi
        let sinBetaSinXi = sinBeta * sinXi
        let cosBetaCosXi = cosBeta * cosXi

        var alpha = angleMin + c.alphaAngleBias
        var theta = comHorizontalAngleStart + c.thetaAngleBias

        for j in 0..<pointCount {
            defer {
                alpha += angleIncrement
                theta += comHorizontalAngleStep
            }
            let dt = Float(j) * timeIncrement
            let raw = ranges[j]
            if raw < 1 { continue }
            let range = c.rangeScale * (Float(raw) + c.rangeBias)
            if range < rangeMin || range > rangeMax { continue }
            if range < userMin || range > userMax { continue }

            let sinAlpha = sin(alpha), cosAlpha = cos(alpha)
            let sinTheta = sin(theta), cosTheta = cos(theta)

            let a = (-cosBetaSinXi + sinBetaCosXi * sinAlpha) * range + c.bAxisDist
            let b = cosAlpha * cosXi * range
            let cz = (sinBetaSinXi + cosBetaCosXi * sinAlpha) * range

            body(LidarPoint(
                x: cosTheta * a - sinTheta * b,
                y: sinTheta * a + cosTheta * b,
                z: cz + c.aAxisDist,
                intensity: Float(intensities[j])), dt)
        }
    }

    public func points(rangeMin: Float = 0, rangeMax: Float = 100) -> [LidarPoint] {
        var out = [LidarPoint]()
        out.reserveCapacity(pointCount)
        appendPoints(to: &out, rangeMin: rangeMin, rangeMax: rangeMax)
        return out
    }
}
