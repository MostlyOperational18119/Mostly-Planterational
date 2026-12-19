import CaptureCore
import CoreImage
import CoreVideo
import Foundation
import ImageIO
import UniformTypeIdentifiers

/// Writes one session folder: JPEGs into images/, one frames.jsonl line per saved image,
/// and session.json. Encoding happens on a private serial queue; at most `maxPending`
/// pixel buffers are held at once, so memory stays flat however many shots are taken.
final class SessionRecorder {
    let directory: URL
    private(set) var info: SessionInfo

    private let queue = DispatchQueue(label: "RoomCapture.recorder", qos: .userInitiated)
    private let ciContext = CIContext(options: [.cacheIntermediates: false])
    private let colorSpace = CGColorSpace(name: CGColorSpace.sRGB)!
    private let log: FrameLogWriter
    private let state = Locked(State())
    let maxPending: Int

    private struct State {
        var pending = 0
        var saved = 0
        var failed = 0
        var bytes: Int64 = 0
        var nextIndex = 1
    }

    /// Creates Documents/Sessions/<yyyyMMdd-HHmmss>/.
    init(info: SessionInfo, maxPending: Int = 2) throws {
        let fm = FileManager.default
        directory = SessionLibrary.rootURL.appendingPathComponent(info.sessionId, isDirectory: true)
        try fm.createDirectory(at: directory.appendingPathComponent(DatasetLayout.imagesDirectory),
                               withIntermediateDirectories: true)
        self.info = info
        self.maxPending = maxPending
        log = try FrameLogWriter(url: directory.appendingPathComponent(DatasetLayout.framesFile))
        try writeInfo()
    }

    var isBusy: Bool { state.get().pending >= maxPending }
    var pendingCount: Int { state.get().pending }
    var savedCount: Int { state.get().saved }
    var failedCount: Int { state.get().failed }
    var bytesWritten: Int64 { state.get().bytes }

    /// Reserves the next image index (1-based, never reused within the session).
    func reserveIndex() -> Int {
        var i = 0
        state.update { i = $0.nextIndex; $0.nextIndex += 1 }
        return i
    }

    /// Encodes and saves the image, then appends its record. The completion runs on the
    /// recorder queue.
    func save(pixelBuffer: CVPixelBuffer, exif: [String: Any]?, record: FrameRecord,
              completion: @escaping (Result<FrameRecord, Error>) -> Void) {
        state.update { $0.pending += 1 }
        queue.async { [self] in
            let result: Result<FrameRecord, Error> = autoreleasepool {
                do {
                    let url = directory.appendingPathComponent(record.image.file)
                    let bytes = try encodeJPEG(pixelBuffer, exif: exif, to: url)
                    do {
                        try log.append(record)
                    } catch {
                        try? FileManager.default.removeItem(at: url)
                        throw error
                    }
                    state.update { $0.saved += 1; $0.bytes += bytes }
                    return .success(record)
                } catch {
                    state.update { $0.failed += 1 }
                    return .failure(error)
                }
            }
            state.update { $0.pending -= 1 }
            completion(result)
        }
    }

    /// Waits for queued saves, rewrites session.json and closes the log.
    func finish(segmentCount: Int, completion: @escaping () -> Void) {
        queue.async { [self] in
            info.finishedAt = Date()
            info.frameCount = state.get().saved
            info.segmentCount = segmentCount
            try? writeInfo()
            try? log.close()
            completion()
        }
    }

    func updateInfo(_ body: @escaping (inout SessionInfo) -> Void) {
        queue.async { [self] in body(&info); try? writeInfo() }
    }

    private func writeInfo() throws {
        let data = try DatasetJSON.encoder(pretty: true).encode(info)
        try data.write(to: directory.appendingPathComponent(DatasetLayout.sessionFile), options: .atomic)
    }

    enum EncodeError: Error { case render, destination, finalize }

    /// JPEG at quality 0.92, pixels unrotated (orientation 1), ARKit's EXIF attached.
    private func encodeJPEG(_ buffer: CVPixelBuffer, exif: [String: Any]?, to url: URL) throws -> Int64 {
        let image = CIImage(cvPixelBuffer: buffer)
        guard let cg = ciContext.createCGImage(image, from: image.extent, format: .RGBA8, colorSpace: colorSpace) else {
            throw EncodeError.render
        }
        guard let dest = CGImageDestinationCreateWithURL(url as CFURL, UTType.jpeg.identifier as CFString, 1, nil) else {
            throw EncodeError.destination
        }
        var props: [CFString: Any] = [
            kCGImageDestinationLossyCompressionQuality: 0.92,
            kCGImagePropertyOrientation: 1,
        ]
        if var exif {
            exif.removeValue(forKey: kCGImagePropertyExifPixelXDimension as String)
            exif.removeValue(forKey: kCGImagePropertyExifPixelYDimension as String)
            props[kCGImagePropertyExifDictionary] = exif
        }
        CGImageDestinationAddImage(dest, cg, props as CFDictionary)
        guard CGImageDestinationFinalize(dest) else { throw EncodeError.finalize }
        let size = (try? url.resourceValues(forKeys: [.fileSizeKey]).fileSize) ?? 0
        return Int64(size)
    }
}
