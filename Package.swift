// swift-tools-version: 6.0
import PackageDescription

let package = Package(
    name: "L2Viewer",
    platforms: [
        .macOS(.v15) // macOS Sequoia and later
    ],
    products: [
        .executable(name: "L2Viewer", targets: ["L2Viewer"]),
        .executable(name: "l2probe", targets: ["l2probe"]),
        .library(name: "LidarKit", targets: ["LidarKit"]),
    ],
    targets: [
        // Device protocol, UDP client, point-cloud model and file I/O.
        // Foundation-only so it can be reused by other tools (and unit tested).
        .target(name: "LidarKit"),

        // The SwiftUI + Metal macOS application.
        .executableTarget(
            name: "L2Viewer",
            dependencies: ["LidarKit"]
        ),

        // Small command-line tool for checking the network connection to the lidar.
        .executableTarget(
            name: "l2probe",
            dependencies: ["LidarKit"]
        ),

        .testTarget(
            name: "LidarKitTests",
            dependencies: ["LidarKit"]
        ),
    ],
    swiftLanguageModes: [.v5]
)
