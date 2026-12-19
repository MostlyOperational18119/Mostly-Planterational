import Foundation
import simd

/// Files and folders of one capture session. See docs/DATASET_SCHEMA.md.
public enum DatasetLayout {
    public static let formatVersion = 1
    public static let imagesDirectory = "images"
    public static let framesFile = "frames.jsonl"
    public static let sessionFile = "session.json"
    public static let transformsFile = "transforms.json"
    public static let colmapDirectory = "colmap/sparse/0"
    public static let readmeFile = "DATASET.md"

    public static func imageName(index: Int) -> String { String(format: "frame_%05d.jpg", index) }
    public static func imagePath(index: Int) -> String { "\(imagesDirectory)/\(imageName(index: index))" }
}

public enum CaptureTrigger: String, Codable, Equatable { case auto, manual }

public enum ImageSource: String, Codable, Equatable {
    /// `ARSession.captureHighResolutionFrame` still (iOS 16+, e.g. 4032×3024).
    case highResolution
    /// The regular ARKit video frame (e.g. 1920×1440).
    case videoFrame
}

/// One line of frames.jsonl: an image and everything known about it when it was taken.
public struct FrameRecord: Codable, Equatable {
    public struct Image: Codable, Equatable {
        /// Relative to the session folder.
        public var file: String
        public var width: Int
        public var height: Int
        /// Always 1: pixels are stored as the sensor delivered them (landscape), unrotated.
        public var exifOrientation: Int
        /// How the phone was held (informational).
        public var heldOrientation: HeldOrientation
        /// Image roll, degrees: 0 = world-up toward the image top (landscape right),
        /// 90 = world-up toward the image left (phone held portrait).
        public var rollDegrees: Double
        public var source: ImageSource
    }

    public struct Intrinsics: Codable, Equatable {
        public var fx: Double, fy: Double, cx: Double, cy: Double
    }

    public struct Pose: Codable, Equatable {
        /// Camera-to-world, ARKit convention (camera looks −Z, +Y up), row-major.
        public var cameraToWorldARKit: [Double]
        public var positionMeters: [Double]
    }

    public struct Exposure: Codable, Equatable {
        public var durationSeconds: Double?
        public var offsetEV: Double?
        public var ambientIntensityLumens: Double?
        public var colorTemperatureKelvin: Double?

        public init(durationSeconds: Double?, offsetEV: Double?, ambientIntensityLumens: Double?,
                    colorTemperatureKelvin: Double?) {
            self.durationSeconds = durationSeconds; self.offsetEV = offsetEV
            self.ambientIntensityLumens = ambientIntensityLumens
            self.colorTemperatureKelvin = colorTemperatureKelvin
        }
    }

    public struct Quality: Codable, Equatable {
        public var linearSpeedMetersPerSecond: Double
        public var angularSpeedDegreesPerSecond: Double
        /// Estimated blur over the exposure, in pixels of this image.
        public var predictedBlurPixels: Double
        /// Live-preview sharpness vs. the recent best (1 ≈ as sharp as recent frames).
        public var relativeSharpness: Double?

        public init(linearSpeedMetersPerSecond: Double, angularSpeedDegreesPerSecond: Double,
                    predictedBlurPixels: Double, relativeSharpness: Double?) {
            self.linearSpeedMetersPerSecond = linearSpeedMetersPerSecond
            self.angularSpeedDegreesPerSecond = angularSpeedDegreesPerSecond
            self.predictedBlurPixels = predictedBlurPixels
            self.relativeSharpness = relativeSharpness
        }
    }

    public var index: Int
    /// Increments when ARKit tracking was reset or interrupted: poses in different
    /// segments may not share a world frame.
    public var segment: Int
    /// `ARFrame.timestamp` of the image (seconds since device boot).
    public var timestamp: Double
    public var capturedAt: Date
    public var trigger: CaptureTrigger
    public var tracking: TrackingStatus
    public var image: Image
    public var intrinsics: Intrinsics
    public var pose: Pose
    public var exposure: Exposure
    public var quality: Quality

    public var cameraToWorld: simd_double4x4 { CoordinateConventions.fromRowMajor(pose.cameraToWorldARKit) }
}

public extension FrameRecord {
    /// Assembles a record from raw values (the app's ARKit glue calls this).
    static func make(index: Int, segment: Int, timestamp: Double, capturedAt: Date,
                     trigger: CaptureTrigger, tracking: TrackingStatus, source: ImageSource,
                     cameraToWorld: simd_float4x4, intrinsics: CameraIntrinsics,
                     exposure: Exposure, quality: Quality) -> FrameRecord {
        let (held, roll) = HeldOrientation.from(cameraToWorld: cameraToWorld)
        let c2w = CoordinateConventions.double(cameraToWorld)
        return FrameRecord(
            index: index, segment: segment, timestamp: timestamp, capturedAt: capturedAt,
            trigger: trigger, tracking: tracking,
            image: Image(file: DatasetLayout.imagePath(index: index), width: intrinsics.width,
                         height: intrinsics.height, exifOrientation: 1, heldOrientation: held,
                         rollDegrees: Double(roll), source: source),
            intrinsics: Intrinsics(fx: intrinsics.fx, fy: intrinsics.fy, cx: intrinsics.cx, cy: intrinsics.cy),
            pose: Pose(cameraToWorldARKit: CoordinateConventions.rowMajor(c2w),
                       positionMeters: [c2w.columns.3.x, c2w.columns.3.y, c2w.columns.3.z]),
            exposure: exposure, quality: quality)
    }
}

/// session.json: written at start, rewritten when the session finishes.
public struct SessionInfo: Codable, Equatable {
    public struct VideoFormat: Codable, Equatable {
        public var width: Int, height: Int, framesPerSecond: Int
        public init(width: Int, height: Int, framesPerSecond: Int) {
            self.width = width; self.height = height; self.framesPerSecond = framesPerSecond
        }
    }

    public var formatVersion: Int
    public var sessionId: String
    public var appVersion: String
    public var deviceModel: String
    public var systemVersion: String
    public var createdAt: Date
    public var finishedAt: Date?
    public var videoFormat: VideoFormat?
    public var highResolutionSupported: Bool
    public var requestedStillMode: ImageSource
    public var trigger: ShotTriggerConfig
    public var frameCount: Int
    public var segmentCount: Int
    public var worldConvention: String
    public var cameraConvention: String

    public init(sessionId: String, appVersion: String, deviceModel: String, systemVersion: String,
                createdAt: Date, videoFormat: VideoFormat?, highResolutionSupported: Bool,
                requestedStillMode: ImageSource, trigger: ShotTriggerConfig) {
        self.formatVersion = DatasetLayout.formatVersion
        self.sessionId = sessionId; self.appVersion = appVersion
        self.deviceModel = deviceModel; self.systemVersion = systemVersion
        self.createdAt = createdAt; self.finishedAt = nil
        self.videoFormat = videoFormat; self.highResolutionSupported = highResolutionSupported
        self.requestedStillMode = requestedStillMode; self.trigger = trigger
        self.frameCount = 0; self.segmentCount = 1
        self.worldConvention = "ARKit world: right-handed, metres, +Y up (gravity), origin = session start"
        self.cameraConvention = "ARKit/OpenGL camera: +X right, +Y up, looks along -Z (in the stored landscape image)"
    }
}

public enum DatasetJSON {
    public static func encoder(pretty: Bool) -> JSONEncoder {
        let e = JSONEncoder()
        e.dateEncodingStrategy = .iso8601
        e.outputFormatting = pretty ? [.prettyPrinted, .sortedKeys, .withoutEscapingSlashes]
                                    : [.sortedKeys, .withoutEscapingSlashes]
        return e
    }

    public static func decoder() -> JSONDecoder {
        let d = JSONDecoder()
        d.dateDecodingStrategy = .iso8601
        return d
    }
}

/// Appends records to frames.jsonl, one JSON object per line. Each line is written in
/// one `write` after its image is on disk, so a crash loses at most the last shot.
public final class FrameLogWriter {
    private let handle: FileHandle
    private let encoder = DatasetJSON.encoder(pretty: false)

    public init(url: URL) throws {
        if !FileManager.default.fileExists(atPath: url.path) {
            FileManager.default.createFile(atPath: url.path, contents: nil)
        }
        handle = try FileHandle(forWritingTo: url)
        try handle.seekToEnd()
    }

    public func append(_ record: FrameRecord) throws {
        var data = try encoder.encode(record)
        data.append(0x0A)
        try handle.write(contentsOf: data)
    }

    public func close() throws { try handle.close() }
}

public enum FrameLog {
    /// Reads every complete record. A truncated or corrupt line (e.g. from a crash
    /// mid-write) is skipped, not fatal.
    public static func read(_ url: URL) throws -> [FrameRecord] {
        let data = try Data(contentsOf: url)
        let decoder = DatasetJSON.decoder()
        return data.split(separator: 0x0A).compactMap { line in
            try? decoder.decode(FrameRecord.self, from: Data(line))
        }
    }

    /// Number of non-empty lines, without decoding.
    public static func lineCount(_ url: URL) -> Int {
        guard let data = try? Data(contentsOf: url) else { return 0 }
        return data.split(separator: 0x0A).count
    }
}

/// Derived exports, regenerated from frames.jsonl at export time.
public enum DatasetExporter {
    // Nerfstudio transforms.json: transform_matrix is camera-to-world in the OpenGL
    // camera convention, which is ARKit's, so no flip.
    struct Transforms: Encodable {
        struct Frame: Encodable {
            let file_path: String
            let transform_matrix: [[Double]]
            let fl_x: Double, fl_y: Double, cx: Double, cy: Double
            let w: Int, h: Int
            let segment: Int
            let timestamp: Double
        }
        let camera_model = "OPENCV"
        let k1 = 0.0, k2 = 0.0, p1 = 0.0, p2 = 0.0
        let source = "RoomCapture (ARKit poses; metric, +Y up)"
        let frames: [Frame]
    }

    public static func transformsJSON(_ records: [FrameRecord]) throws -> Data {
        let frames = records.map { r in
            Transforms.Frame(file_path: r.image.file,
                             transform_matrix: CoordinateConventions.rows(r.cameraToWorld),
                             fl_x: r.intrinsics.fx, fl_y: r.intrinsics.fy,
                             cx: r.intrinsics.cx, cy: r.intrinsics.cy,
                             w: r.image.width, h: r.image.height,
                             segment: r.segment, timestamp: r.timestamp)
        }
        return try DatasetJSON.encoder(pretty: true).encode(Transforms(frames: frames))
    }

    /// COLMAP text model: one PINHOLE camera per image (ARKit reports per-frame
    /// intrinsics), world-to-camera poses in OpenCV convention, no 3D points.
    public static func colmapText(_ records: [FrameRecord]) -> (cameras: String, images: String, points: String) {
        var cameras = "# Camera list with one line of data per camera:\n"
            + "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n"
            + "# Number of cameras: \(records.count)\n"
        var images = "# Image list with two lines of data per image:\n"
            + "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n"
            + "#   POINTS2D[] as (X, Y, POINT3D_ID)\n"
            + "# Number of images: \(records.count), mean observations per image: 0\n"
        for (i, r) in records.enumerated() {
            let id = i + 1
            let k = r.intrinsics
            cameras += "\(id) PINHOLE \(r.image.width) \(r.image.height) \(fmt(k.fx)) \(fmt(k.fy)) \(fmt(k.cx)) \(fmt(k.cy))\n"
            let w2c = CoordinateConventions.openCVWorldToCamera(arkit: r.cameraToWorld)
            let q = CoordinateConventions.quaternionWXYZ(CoordinateConventions.rotation(w2c))
            let t = w2c.columns.3
            let name = (r.image.file as NSString).lastPathComponent
            images += "\(id) \(fmt(q.w)) \(fmt(q.x)) \(fmt(q.y)) \(fmt(q.z)) \(fmt(t.x)) \(fmt(t.y)) \(fmt(t.z)) \(id) \(name)\n\n"
        }
        let points = "# 3D point list with one line of data per point:\n"
            + "#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[] as (IMAGE_ID, POINT2D_IDX)\n"
            + "# Number of points: 0, mean track length: 0\n"
        return (cameras, images, points)
    }

    /// Writes transforms.json and colmap/sparse/0/{cameras,images,points3D}.txt into the session.
    public static func writeDerivedFiles(sessionDirectory dir: URL, records: [FrameRecord]) throws {
        try transformsJSON(records).write(to: dir.appendingPathComponent(DatasetLayout.transformsFile), options: .atomic)
        let colmapDir = dir.appendingPathComponent(DatasetLayout.colmapDirectory, isDirectory: true)
        try FileManager.default.createDirectory(at: colmapDir, withIntermediateDirectories: true)
        let c = colmapText(records)
        try c.cameras.write(to: colmapDir.appendingPathComponent("cameras.txt"), atomically: true, encoding: .utf8)
        try c.images.write(to: colmapDir.appendingPathComponent("images.txt"), atomically: true, encoding: .utf8)
        try c.points.write(to: colmapDir.appendingPathComponent("points3D.txt"), atomically: true, encoding: .utf8)
    }

    private static func fmt(_ v: Double) -> String { String(format: "%.9g", v) }
}
