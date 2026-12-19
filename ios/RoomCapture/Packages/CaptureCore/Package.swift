// swift-tools-version:5.9
// Pure capture logic for RoomCapture: geometry conventions, shot triggering, motion/blur
// estimation, coverage estimation, guidance and the on-disk dataset format.
// No ARKit, UIKit or AVFoundation here, so `swift test` runs it on a Mac.
import PackageDescription

let package = Package(
    name: "CaptureCore",
    platforms: [.iOS(.v16), .macOS(.v13)],
    products: [
        .library(name: "CaptureCore", targets: ["CaptureCore"]),
    ],
    targets: [
        .target(name: "CaptureCore"),
        .testTarget(name: "CaptureCoreTests", dependencies: ["CaptureCore"]),
    ]
)
