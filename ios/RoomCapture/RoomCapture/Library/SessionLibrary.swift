import CaptureCore
import Combine
import Foundation

struct SessionSummary: Identifiable, Equatable {
    var id: String { url.lastPathComponent }
    var url: URL
    var info: SessionInfo?
    var frameCount: Int
    var bytes: Int64
    var createdAt: Date
}

/// The sessions in Documents/Sessions. That folder is visible in the Files app
/// ("On My iPhone › RoomCapture") and in Finder over USB.
final class SessionLibrary: ObservableObject {
    @Published private(set) var sessions: [SessionSummary] = []

    static var rootURL: URL {
        let docs = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        let root = docs.appendingPathComponent("Sessions", isDirectory: true)
        try? FileManager.default.createDirectory(at: root, withIntermediateDirectories: true)
        return root
    }

    func refresh() {
        DispatchQueue.global(qos: .userInitiated).async {
            let list = Self.scan()
            DispatchQueue.main.async { self.sessions = list }
        }
    }

    func delete(_ s: SessionSummary) {
        try? FileManager.default.removeItem(at: s.url)
        sessions.removeAll { $0.id == s.id }
    }

    static func summary(of dir: URL) -> SessionSummary {
        let fm = FileManager.default
        let info = (try? Data(contentsOf: dir.appendingPathComponent(DatasetLayout.sessionFile)))
            .flatMap { try? DatasetJSON.decoder().decode(SessionInfo.self, from: $0) }
        let count = FrameLog.lineCount(dir.appendingPathComponent(DatasetLayout.framesFile))
        let created = info?.createdAt
            ?? (try? dir.resourceValues(forKeys: [.creationDateKey]).creationDate) ?? Date.distantPast
        return SessionSummary(url: dir, info: info, frameCount: count, bytes: fm.allocatedSize(of: dir), createdAt: created)
    }

    private static func scan() -> [SessionSummary] {
        let fm = FileManager.default
        let dirs = (try? fm.contentsOfDirectory(at: rootURL, includingPropertiesForKeys: [.isDirectoryKey])) ?? []
        return dirs
            .filter { (try? $0.resourceValues(forKeys: [.isDirectoryKey]).isDirectory) == true }
            .map(summary(of:))
            .sorted { $0.createdAt > $1.createdAt }
    }
}

/// Builds the shareable dataset: regenerates the derived files, copies the schema
/// document in, and zips the session folder (all on-device; nothing is uploaded).
enum DatasetExport {
    enum ExportError: LocalizedError {
        case noFrames, zipFailed(String)
        var errorDescription: String? {
            switch self {
            case .noFrames: return "This session has no saved images."
            case .zipFailed(let m): return "Couldn't create the zip: \(m)"
            }
        }
    }

    /// Writes transforms.json, colmap/ and DATASET.md into the session folder.
    static func prepare(_ dir: URL) throws -> Int {
        let records = try FrameLog.read(dir.appendingPathComponent(DatasetLayout.framesFile))
        guard !records.isEmpty else { throw ExportError.noFrames }
        try DatasetExporter.writeDerivedFiles(sessionDirectory: dir, records: records)
        if let doc = Bundle.main.url(forResource: "DATASET_SCHEMA", withExtension: "md") {
            let dest = dir.appendingPathComponent(DatasetLayout.readmeFile)
            try? FileManager.default.removeItem(at: dest)
            try FileManager.default.copyItem(at: doc, to: dest)
        }
        return records.count
    }

    /// Zips the folder into tmp/ using the system's built-in zipping
    /// (NSFileCoordinator `.forUploading`). Needs free space about the size of the session.
    static func zip(_ dir: URL) throws -> URL {
        let outDir = FileManager.default.temporaryDirectory.appendingPathComponent("Exports", isDirectory: true)
        try? FileManager.default.removeItem(at: outDir)  // keep only the latest zip
        try FileManager.default.createDirectory(at: outDir, withIntermediateDirectories: true)
        let dest = outDir.appendingPathComponent("RoomCapture-\(dir.lastPathComponent).zip")
        var coordError: NSError?
        var copyError: Error?
        NSFileCoordinator().coordinate(readingItemAt: dir, options: .forUploading, error: &coordError) { zipped in
            do { try FileManager.default.moveItem(at: zipped, to: dest) } catch { copyError = error }
        }
        if let e = coordError ?? copyError { throw ExportError.zipFailed(e.localizedDescription) }
        return dest
    }

    static func cleanUpZips() {
        try? FileManager.default.removeItem(at: FileManager.default.temporaryDirectory.appendingPathComponent("Exports"))
    }
}
