import XCTest
import simd
@testable import CaptureCore

final class DatasetTests: XCTestCase {
    var dir: URL!

    override func setUpWithError() throws {
        dir = FileManager.default.temporaryDirectory.appendingPathComponent("capturecore-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
    }

    override func tearDownWithError() throws { try? FileManager.default.removeItem(at: dir) }

    func record(_ index: Int, _ p: CameraPose) -> FrameRecord {
        FrameRecord.make(index: index, segment: 0, timestamp: p.timestamp,
                         capturedAt: Date(timeIntervalSince1970: 1_800_000_000),
                         trigger: .auto, tracking: .normal, source: .highResolution,
                         cameraToWorld: p.transform,
                         intrinsics: CameraIntrinsics(fx: 3000, fy: 3000, cx: 2016, cy: 1512, width: 4032, height: 3024),
                         exposure: .init(durationSeconds: 0.01, offsetEV: 0, ambientIntensityLumens: 900, colorTemperatureKelvin: 5000),
                         quality: .init(linearSpeedMetersPerSecond: 0.1, angularSpeedDegreesPerSecond: 5,
                                        predictedBlurPixels: 0.8, relativeSharpness: 0.95))
    }

    func testRecordFields() {
        let r = record(7, makePose(position: [1, 2, 3], t: 12.5))
        XCTAssertEqual(r.image.file, "images/frame_00007.jpg")
        XCTAssertEqual(r.image.exifOrientation, 1)
        XCTAssertEqual(r.pose.positionMeters, [1, 2, 3])
        XCTAssertEqual(r.pose.cameraToWorldARKit.count, 16)
    }

    func testLogRoundTripSurvivesTruncatedLine() throws {
        let url = dir.appendingPathComponent(DatasetLayout.framesFile)
        let w = try FrameLogWriter(url: url)
        let a = record(1, makePose(t: 1)), b = record(2, makePose(yaw: 0.5, position: [0.3, 0, 0], t: 2))
        try w.append(a)
        try w.append(b)
        try w.close()
        // Reopening appends rather than truncates.
        let w2 = try FrameLogWriter(url: url)
        try w2.append(record(3, makePose(t: 3)))
        try w2.close()
        // Simulate a crash mid-write.
        let h = try FileHandle(forWritingTo: url)
        try h.seekToEnd()
        try h.write(contentsOf: Data("{\"index\":4,\"seg".utf8))
        try h.close()

        let read = try FrameLog.read(url)
        XCTAssertEqual(read.count, 3)
        XCTAssertEqual(read[0], a)
        XCTAssertEqual(read[1], b)
        XCTAssertEqual(FrameLog.lineCount(url), 4)
    }

    func testTransformsJSONUsesARKitMatrixDirectly() throws {
        let p = makePose(yaw: deg(30), position: [1, 1.5, -2], t: 4)
        let data = try DatasetExporter.transformsJSON([record(1, p)])
        let obj = try JSONSerialization.jsonObject(with: data) as! [String: Any]
        XCTAssertEqual(obj["camera_model"] as? String, "OPENCV")
        let frame = (obj["frames"] as! [[String: Any]])[0]
        XCTAssertEqual(frame["file_path"] as? String, "images/frame_00001.jpg")
        XCTAssertEqual(frame["w"] as? Int, 4032)
        let m = frame["transform_matrix"] as! [[Double]]
        XCTAssertEqual(m[0][3], 1, accuracy: 1e-6)
        XCTAssertEqual(m[1][3], 1.5, accuracy: 1e-6)
        XCTAssertEqual(m[2][3], -2, accuracy: 1e-6)
        XCTAssertEqual(m[0][0], Double(cos(deg(30))), accuracy: 1e-6)
    }

    func testColmapPoseProjectsCorrectly() throws {
        // Camera at (0, 0, 2) looking down world −Z. A world point at the origin is 2 m
        // straight ahead: in OpenCV camera coordinates (0, 0, +2), at the principal point.
        let r = record(1, makePose(position: [0, 0, 2]))
        let text = DatasetExporter.colmapText([r])
        let line = text.images.split(separator: "\n").first { !$0.hasPrefix("#") }!
        let f = line.split(separator: " ")
        XCTAssertEqual(f.count, 10)
        let q = simd_quatd(ix: Double(f[2])!, iy: Double(f[3])!, iz: Double(f[4])!, r: Double(f[1])!)
        let t = SIMD3(Double(f[5])!, Double(f[6])!, Double(f[7])!)
        let pc = q.act(SIMD3<Double>(0, 0, 0)) + t
        XCTAssertEqual(pc.z, 2, accuracy: 1e-6)
        XCTAssertEqual(pc.x, 0, accuracy: 1e-6)
        // A point above the origin (world +Y) must appear above centre: OpenCV y < 0.
        let up = q.act(SIMD3<Double>(0, 0.5, 0)) + t
        XCTAssertLessThan(up.y, 0)
        XCTAssertEqual(String(f[9]), "frame_00001.jpg")
        XCTAssertTrue(text.cameras.contains("1 PINHOLE 4032 3024 3000 3000 2016 1512"))
        // Each image is followed by an empty POINTS2D line.
        XCTAssertTrue(text.images.hasSuffix("frame_00001.jpg\n\n"))
    }

    func testWriteDerivedFiles() throws {
        try DatasetExporter.writeDerivedFiles(sessionDirectory: dir, records: [record(1, makePose())])
        for f in ["transforms.json", "colmap/sparse/0/cameras.txt", "colmap/sparse/0/images.txt", "colmap/sparse/0/points3D.txt"] {
            XCTAssertTrue(FileManager.default.fileExists(atPath: dir.appendingPathComponent(f).path), f)
        }
    }

    func testSessionInfoRoundTrip() throws {
        var s = SessionInfo(sessionId: "abc", appVersion: "1.0", deviceModel: "iPhone13,1", systemVersion: "18.0",
                            createdAt: Date(timeIntervalSince1970: 1_800_000_000),
                            videoFormat: .init(width: 1920, height: 1440, framesPerSecond: 60),
                            highResolutionSupported: true, requestedStillMode: .highResolution, trigger: .standard)
        s.frameCount = 12
        let data = try DatasetJSON.encoder(pretty: true).encode(s)
        XCTAssertEqual(try DatasetJSON.decoder().decode(SessionInfo.self, from: data), s)
    }
}
