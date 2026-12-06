import Foundation
#if canImport(Darwin)
import Darwin
#elseif canImport(Glibc)
import Glibc
#endif

public struct LidarConnectionConfig: Sendable, Equatable, Codable {
    /// IP address of the lidar (factory default 192.168.1.62).
    public var lidarIP: String
    /// UDP port the lidar listens on for commands (factory default 6101).
    public var lidarPort: UInt16
    /// UDP port on this Mac that the lidar streams to (factory default 6201).
    public var localPort: UInt16
    /// Local address to bind. "0.0.0.0" accepts data on any interface; the lidar itself
    /// sends to 192.168.1.2 by default, so your Ethernet adapter must have that address.
    public var bindAddress: String

    public init(lidarIP: String = L2Protocol.defaultLidarIP,
                lidarPort: UInt16 = L2Protocol.defaultLidarPort,
                localPort: UInt16 = L2Protocol.defaultHostPort,
                bindAddress: String = "0.0.0.0") {
        self.lidarIP = lidarIP
        self.lidarPort = lidarPort
        self.localPort = localPort
        self.bindAddress = bindAddress
    }
}

public enum LidarConnectionError: LocalizedError {
    case socket(String)
    case invalidAddress(String)

    public var errorDescription: String? {
        switch self {
        case .socket(let message): "Socket error: \(message)"
        case .invalidAddress(let address): "Invalid IP address: \(address)"
        }
    }
}

/// UDP link to an L2 in Ethernet mode.
///
/// Received packets are delivered on a private background thread through `onPacket`;
/// hop to the main actor yourself if you touch UI state.
public final class LidarUDPConnection: @unchecked Sendable {
    public let config: LidarConnectionConfig

    /// Called on the receive thread for every validated packet.
    public var onPacket: (@Sendable (LidarPacket) -> Void)?
    /// Called on the receive thread for every datagram (byte count), handy for diagnostics.
    public var onDatagram: (@Sendable (Int) -> Void)?

    private let lock = NSLock()
    private var fd: Int32 = -1
    private var running = false
    private var thread: Thread?
    private var lidarAddress = sockaddr_in()

    public init(config: LidarConnectionConfig = LidarConnectionConfig()) {
        self.config = config
    }

    deinit { stop() }

    public var isRunning: Bool { lock.withLock { running } }

    /// Opens and binds the UDP socket and starts receiving.
    public func start() throws {
        try lock.withLock {
            guard !running else { return }

            lidarAddress = try Self.makeAddress(config.lidarIP, port: config.lidarPort)
            var local = try Self.makeAddress(config.bindAddress, port: config.localPort)

            #if canImport(Darwin)
            let s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)
            #else
            let s = socket(AF_INET, Int32(SOCK_DGRAM.rawValue), Int32(IPPROTO_UDP))
            #endif
            guard s >= 0 else { throw LidarConnectionError.socket(Self.errnoString()) }

            var yes: Int32 = 1
            setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &yes, socklen_t(MemoryLayout<Int32>.size))
            // Allows a quick reconnect while the previous socket is still winding down.
            setsockopt(s, SOL_SOCKET, SO_REUSEPORT, &yes, socklen_t(MemoryLayout<Int32>.size))
            // The lidar streams ~1 MB/s; give the kernel room to absorb UI hiccups.
            var rcvbuf: Int32 = 8 * 1024 * 1024
            setsockopt(s, SOL_SOCKET, SO_RCVBUF, &rcvbuf, socklen_t(MemoryLayout<Int32>.size))
            // Wake up periodically so stop() is honoured promptly.
            var tv = timeval(tv_sec: 0, tv_usec: 200_000)
            setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, socklen_t(MemoryLayout<timeval>.size))

            let bound = withUnsafePointer(to: &local) {
                $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                    bind(s, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
                }
            }
            guard bound == 0 else {
                let message = Self.errnoString()
                close(s)
                throw LidarConnectionError.socket("cannot bind UDP port \(config.localPort): \(message)")
            }

            fd = s
            running = true
            let t = Thread { [weak self] in self?.receiveLoop(socket: s) }
            t.name = "L2 UDP receive"
            t.qualityOfService = .userInitiated
            thread = t
            t.start()
        }
    }

    public func stop() {
        lock.withLock {
            guard running else { return }
            running = false
            // The receive loop closes the socket when it notices `running == false`.
            thread = nil
        }
    }

    /// Sends a raw packet to the lidar's command port.
    @discardableResult
    public func send(_ data: Data) -> Bool {
        let (s, address) = lock.withLock { (fd, lidarAddress) }
        guard s >= 0 else { return false }
        var addr = address
        let sent = data.withUnsafeBytes { buf in
            withUnsafePointer(to: &addr) {
                $0.withMemoryRebound(to: sockaddr.self, capacity: 1) {
                    sendto(s, buf.baseAddress, buf.count, 0, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
                }
            }
        }
        return sent == data.count
    }

    public func startRotation() { send(L2Protocol.startRotationPacket()) }
    public func stopRotation() { send(L2Protocol.stopRotationPacket()) }
    public func requestVersion() { send(L2Protocol.versionRequestPacket()) }

    // MARK: - Private

    private func receiveLoop(socket s: Int32) {
        var framer = PacketFramer()
        var buffer = [UInt8](repeating: 0, count: 65_536)

        while lock.withLock({ running }) {
            let n = buffer.withUnsafeMutableBytes { recv(s, $0.baseAddress, $0.count, 0) }
            if n <= 0 { continue } // timeout or transient error
            onDatagram?(n)
            // UDP preserves datagram boundaries; a packet never spans datagrams, so a
            // fresh framer state per datagram keeps one bad datagram from affecting the next.
            framer.reset()
            for packet in framer.feed(buffer[0..<n]) {
                onPacket?(packet)
            }
        }

        close(s)
        lock.withLock { if fd == s { fd = -1 } }
    }

    private static func makeAddress(_ ip: String, port: UInt16) throws -> sockaddr_in {
        var addr = sockaddr_in()
        #if canImport(Darwin)
        addr.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        #endif
        addr.sin_family = sa_family_t(AF_INET)
        addr.sin_port = port.bigEndian
        guard inet_pton(AF_INET, ip, &addr.sin_addr) == 1 else {
            throw LidarConnectionError.invalidAddress(ip)
        }
        return addr
    }

    private static func errnoString() -> String { String(cString: strerror(errno)) }
}
