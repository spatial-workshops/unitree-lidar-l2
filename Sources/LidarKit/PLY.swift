import Foundation

/// Reading and writing point clouds as PLY files (readable by CloudCompare, MeshLab,
/// Open3D, Blender, ...).
public enum PLY {
    public enum PLYError: LocalizedError {
        case notPLY
        case unsupported(String)
        case truncated

        public var errorDescription: String? {
            switch self {
            case .notPLY: "The file is not a PLY file."
            case .unsupported(let what): "Unsupported PLY file: \(what)"
            case .truncated: "The PLY file ended unexpectedly."
            }
        }
    }

    /// Writes a binary little-endian PLY with float x, y, z, intensity per vertex.
    public static func write(_ cloud: PointCloud, to url: URL) throws {
        let header = """
        ply
        format binary_little_endian 1.0
        comment Captured with L2Viewer (Unitree L2 4D LiDAR)
        comment captured_at \(ISO8601DateFormatter().string(from: cloud.capturedAt))
        comment duration_seconds \(cloud.duration)
        element vertex \(cloud.count)
        property float x
        property float y
        property float z
        property float intensity
        end_header

        """
        var data = Data(header.utf8)
        cloud.points.withUnsafeBytes { raw in
            // LidarPoint is four little-endian Float32s on every Mac, matching the header.
            data.append(contentsOf: raw)
        }
        try data.write(to: url, options: .atomic)
    }

    /// Reads x, y, z (and intensity / scalar_intensity / reflectivity if present) from
    /// ASCII or binary little-endian PLY files.
    public static func read(from url: URL) throws -> PointCloud {
        let data = try Data(contentsOf: url, options: .mappedIfSafe)
        guard let headerEnd = data.range(of: Data("end_header".utf8)) else { throw PLYError.notPLY }
        var bodyStart = headerEnd.upperBound
        // Skip the line terminator after end_header.
        while bodyStart < data.endIndex, data[bodyStart] == 0x0D || data[bodyStart] == 0x0A {
            bodyStart += 1
            if data[bodyStart - 1] == 0x0A { break }
        }
        let headerText = String(decoding: data[data.startIndex..<headerEnd.lowerBound], as: UTF8.self)
        let lines = headerText.split(whereSeparator: \.isNewline).map { $0.trimmingCharacters(in: .whitespaces) }
        guard lines.first == "ply" else { throw PLYError.notPLY }

        enum Format { case ascii, binaryLE }
        var format: Format?
        var vertexCount = 0
        var inVertex = false
        var seenVertex = false
        var properties: [(name: String, type: String)] = []

        for line in lines {
            let parts = line.split(separator: " ").map(String.init)
            guard let keyword = parts.first else { continue }
            switch keyword {
            case "format":
                switch parts.dropFirst().first {
                case "ascii": format = .ascii
                case "binary_little_endian": format = .binaryLE
                default: throw PLYError.unsupported("format \(parts.dropFirst().first ?? "?")")
                }
            case "element":
                if inVertex { inVertex = false }
                if parts.count >= 3, parts[1] == "vertex" {
                    if seenVertex { break }
                    // Only elements *before* vertex would need skipping; we require vertex first.
                    guard properties.isEmpty else { throw PLYError.unsupported("elements before vertex") }
                    vertexCount = Int(parts[2]) ?? 0
                    inVertex = true
                    seenVertex = true
                } else if !seenVertex {
                    throw PLYError.unsupported("elements before vertex")
                }
            case "property":
                if inVertex {
                    if parts.count >= 2, parts[1] == "list" { throw PLYError.unsupported("list property on vertex") }
                    guard parts.count >= 3 else { continue }
                    properties.append((name: parts[2], type: parts[1]))
                }
            default:
                continue
            }
        }
        guard let format else { throw PLYError.notPLY }

        let names = properties.map(\.name)
        guard let ix = names.firstIndex(of: "x"), let iy = names.firstIndex(of: "y"), let iz = names.firstIndex(of: "z") else {
            throw PLYError.unsupported("vertex has no x/y/z")
        }
        let ii = names.firstIndex(of: "intensity") ?? names.firstIndex(of: "scalar_intensity") ?? names.firstIndex(of: "reflectivity")

        var points = [LidarPoint]()
        points.reserveCapacity(vertexCount)

        switch format {
        case .ascii:
            let body = String(decoding: data[bodyStart...], as: UTF8.self)
            var lineIterator = body.split(whereSeparator: \.isNewline).makeIterator()
            for _ in 0..<vertexCount {
                guard let line = lineIterator.next() else { throw PLYError.truncated }
                let v = line.split(separator: " ").compactMap { Float($0) }
                guard v.count >= properties.count else { throw PLYError.truncated }
                points.append(LidarPoint(x: v[ix], y: v[iy], z: v[iz], intensity: ii.map { v[$0] } ?? 0))
            }

        case .binaryLE:
            var offsets = [Int]()
            var stride = 0
            var types = [String]()
            for p in properties {
                guard let size = typeSize(p.type) else { throw PLYError.unsupported("property type \(p.type)") }
                offsets.append(stride)
                types.append(p.type)
                stride += size
            }
            guard data.count - (bodyStart - data.startIndex) >= stride * vertexCount else { throw PLYError.truncated }
            data.withUnsafeBytes { raw in
                let base = bodyStart - data.startIndex
                func value(_ vertex: Int, _ prop: Int) -> Float {
                    readScalar(raw, at: base + vertex * stride + offsets[prop], type: types[prop])
                }
                for i in 0..<vertexCount {
                    points.append(LidarPoint(x: value(i, ix), y: value(i, iy), z: value(i, iz),
                                             intensity: ii.map { value(i, $0) } ?? 0))
                }
            }
        }
        return PointCloud(points: points, capturedAt: Date())
    }

    private static func typeSize(_ t: String) -> Int? {
        switch t {
        case "char", "int8", "uchar", "uint8": 1
        case "short", "int16", "ushort", "uint16": 2
        case "int", "int32", "uint", "uint32", "float", "float32": 4
        case "double", "float64": 8
        default: nil
        }
    }

    private static func readScalar(_ raw: UnsafeRawBufferPointer, at o: Int, type: String) -> Float {
        switch type {
        case "char", "int8": Float(raw.loadUnaligned(fromByteOffset: o, as: Int8.self))
        case "uchar", "uint8": Float(raw.loadUnaligned(fromByteOffset: o, as: UInt8.self))
        case "short", "int16": Float(Int16(littleEndian: raw.loadUnaligned(fromByteOffset: o, as: Int16.self)))
        case "ushort", "uint16": Float(UInt16(littleEndian: raw.loadUnaligned(fromByteOffset: o, as: UInt16.self)))
        case "int", "int32": Float(Int32(littleEndian: raw.loadUnaligned(fromByteOffset: o, as: Int32.self)))
        case "uint", "uint32": Float(UInt32(littleEndian: raw.loadUnaligned(fromByteOffset: o, as: UInt32.self)))
        case "float", "float32": Float(bitPattern: UInt32(littleEndian: raw.loadUnaligned(fromByteOffset: o, as: UInt32.self)))
        case "double", "float64": Float(Double(bitPattern: UInt64(littleEndian: raw.loadUnaligned(fromByteOffset: o, as: UInt64.self))))
        default: 0
        }
    }
}
