import Foundation

/// Splits a byte stream (UDP datagrams or serial data) into validated L2 packets.
///
/// A datagram normally carries exactly one packet, but the framer copes with several
/// packets per datagram, packets split across reads and garbage between packets.
public struct PacketFramer: Sendable {
    public private(set) var crcErrors = 0
    public private(set) var droppedBytes = 0

    private var buffer = [UInt8]()
    private var start = 0

    public init() {}

    public mutating func reset() {
        buffer.removeAll(keepingCapacity: true)
        start = 0
    }

    /// Appends bytes and returns every complete packet now available.
    public mutating func feed<C: Collection>(_ bytes: C) -> [LidarPacket] where C.Element == UInt8 {
        buffer.append(contentsOf: bytes)
        var packets = [LidarPacket]()
        let magic = L2Protocol.headerMagic

        while buffer.count - start >= L2Protocol.headerSize {
            // Find the header magic.
            if !(buffer[start] == magic[0] && buffer[start + 1] == magic[1]
                 && buffer[start + 2] == magic[2] && buffer[start + 3] == magic[3]) {
                start += 1
                droppedBytes += 1
                continue
            }

            let type = readU32(start + 4)
            let size = Int(readU32(start + 8))
            guard size >= L2Protocol.headerSize + L2Protocol.tailSize, size <= L2Protocol.maxPacketSize else {
                start += 1
                droppedBytes += 1
                continue
            }
            guard buffer.count - start >= size else { break } // wait for more bytes

            let end = start + size
            let tailOK = buffer[end - 2] == L2Protocol.tailMagic[0] && buffer[end - 1] == L2Protocol.tailMagic[1]
            let payload = buffer[(start + L2Protocol.headerSize)..<(end - L2Protocol.tailSize)]
            let crcOK = L2Protocol.crc32(payload) == readU32(end - L2Protocol.tailSize)

            guard tailOK, crcOK else {
                if tailOK { crcErrors += 1 }
                start += 1
                droppedBytes += 1
                continue
            }

            let packet = buffer.withUnsafeBytes { raw in
                LidarPacket.decode(type: type, packet: UnsafeRawBufferPointer(rebasing: raw[start..<end]))
            }
            packets.append(packet)
            start = end
        }

        // Compact the buffer.
        if start > 0 {
            buffer.removeFirst(start)
            start = 0
        }
        if buffer.count > 4 * L2Protocol.maxPacketSize { // never grow without bound
            droppedBytes += buffer.count
            buffer.removeAll(keepingCapacity: true)
        }
        return packets
    }

    private func readU32(_ o: Int) -> UInt32 {
        UInt32(buffer[o]) | UInt32(buffer[o + 1]) << 8 | UInt32(buffer[o + 2]) << 16 | UInt32(buffer[o + 3]) << 24
    }
}
