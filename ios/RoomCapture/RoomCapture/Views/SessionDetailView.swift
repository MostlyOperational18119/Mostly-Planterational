import CaptureCore
import SwiftUI
import UIKit
import simd

struct SessionDetailView: View {
    let session: SessionSummary
    @ObservedObject var library: SessionLibrary
    @Environment(\.dismiss) private var dismiss

    @State private var stats: Stats?
    @State private var exporting = false
    @State private var exportStep = ""
    @State private var shareURL: URL?
    @State private var errorText: String?
    @State private var confirmDelete = false
    @State private var notice: String?

    struct Stats {
        var records: [FrameRecord]
        var coverage: CoverageMap
        var segments: Int { Set(records.map(\.segment)).count }
        var highRes: Int { records.filter { $0.image.source == .highResolution }.count }
        var manual: Int { records.filter { $0.trigger == .manual }.count }
        var limited: Int { records.filter { $0.tracking != .normal }.count }
        var blurry: Int { records.filter { $0.quality.predictedBlurPixels > 4 }.count }
        var sizes: String { Set(records.map { "\($0.image.width)×\($0.image.height)" }).sorted().joined(separator: ", ") }
    }

    var body: some View {
        List {
            if let s = stats {
                Section("Coverage (estimate)") {
                    HStack(spacing: 12) {
                        DirectionCoverageView(map: s.coverage, current: nil).frame(width: 130, height: 130)
                        TopDownMapView(shots: s.coverage.shots, current: nil)
                            .frame(height: 130)
                            .background(Color.black.opacity(0.85), in: RoundedRectangle(cornerRadius: 10))
                    }
                    .padding(.vertical, 4)
                }
                Section("Images") {
                    LabeledContent("Count", value: "\(s.records.count)")
                    LabeledContent("Resolution", value: s.sizes)
                    LabeledContent("High-res stills", value: "\(s.highRes)")
                    LabeledContent("Manual shots", value: "\(s.manual)")
                    LabeledContent("Tracking segments", value: "\(s.segments)")
                    if s.limited > 0 { LabeledContent("Shot with limited tracking", value: "\(s.limited)") }
                    if s.blurry > 0 { LabeledContent("Predicted blur > 4 px", value: "\(s.blurry)") }
                    LabeledContent("Size on disk", value: Format.bytes(session.bytes))
                }
            } else {
                ProgressView()
            }

            Section {
                Button {
                    export()
                } label: {
                    if exporting {
                        HStack { ProgressView(); Text(exportStep).padding(.leading, 6) }
                    } else {
                        Label("Export & share dataset (.zip)", systemImage: "square.and.arrow.up")
                    }
                }
                .disabled(exporting || (stats?.records.isEmpty ?? true))
                Button {
                    prepareOnly()
                } label: {
                    Label("Prepare files only (use Files app / Finder)", systemImage: "folder")
                }
                .disabled(exporting || (stats?.records.isEmpty ?? true))
            } footer: {
                Text("Export writes transforms.json (Nerfstudio), colmap/sparse/0 (COLMAP text) and DATASET.md into the session folder, then zips it. Zipping needs free space about the size of the session; for very large sessions, \"Prepare files only\" and copy the folder over USB instead.")
            }

            Section {
                Button("Delete session", role: .destructive) { confirmDelete = true }
            }
        }
        .navigationTitle(session.id)
        .navigationBarTitleDisplayMode(.inline)
        .task { await load() }
        .sheet(item: Binding(get: { shareURL.map(ShareItem.init) }, set: { if $0 == nil { shareURL = nil; DatasetExport.cleanUpZips() } })) { item in
            ActivityView(items: [item.url])
        }
        .alert("Export failed", isPresented: Binding(get: { errorText != nil }, set: { if !$0 { errorText = nil } })) {
            Button("OK", role: .cancel) {}
        } message: { Text(errorText ?? "") }
        .alert("Files ready", isPresented: Binding(get: { notice != nil }, set: { if !$0 { notice = nil } })) {
            Button("OK", role: .cancel) {}
        } message: { Text(notice ?? "") }
        .confirmationDialog("Delete this session and all its images?", isPresented: $confirmDelete, titleVisibility: .visible) {
            Button("Delete", role: .destructive) {
                library.delete(session)
                dismiss()
            }
        }
    }

    private func load() async {
        let url = session.url.appendingPathComponent(DatasetLayout.framesFile)
        let result: Stats = await Task.detached {
            let records = (try? FrameLog.read(url)) ?? []
            var map = CoverageMap()
            for r in records {
                map.add(CameraPose(transform: simd_float4x4(r.cameraToWorld), timestamp: r.timestamp),
                        manual: r.trigger == .manual)
            }
            return Stats(records: records, coverage: map)
        }.value
        stats = result
    }

    private func export() {
        exporting = true
        exportStep = "Writing metadata…"
        let dir = session.url
        DispatchQueue.global(qos: .userInitiated).async {
            do {
                _ = try DatasetExport.prepare(dir)
                DispatchQueue.main.async { exportStep = "Zipping…" }
                let zip = try DatasetExport.zip(dir)
                DispatchQueue.main.async { exporting = false; shareURL = zip }
            } catch {
                DispatchQueue.main.async { exporting = false; errorText = error.localizedDescription }
            }
        }
    }

    private func prepareOnly() {
        exporting = true
        exportStep = "Writing metadata…"
        let dir = session.url
        DispatchQueue.global(qos: .userInitiated).async {
            do {
                let n = try DatasetExport.prepare(dir)
                DispatchQueue.main.async {
                    exporting = false
                    library.refresh()
                    notice = "Wrote metadata for \(n) images into Sessions/\(dir.lastPathComponent). Copy that folder with the Files app or Finder."
                }
            } catch {
                DispatchQueue.main.async { exporting = false; errorText = error.localizedDescription }
            }
        }
    }
}

private struct ShareItem: Identifiable {
    let url: URL
    var id: String { url.path }
}

struct ActivityView: UIViewControllerRepresentable {
    let items: [Any]
    func makeUIViewController(context: Context) -> UIActivityViewController {
        UIActivityViewController(activityItems: items, applicationActivities: nil)
    }
    func updateUIViewController(_ vc: UIActivityViewController, context: Context) {}
}

private extension simd_float4x4 {
    init(_ m: simd_double4x4) {
        self.init(columns: (SIMD4<Float>(m.columns.0), SIMD4<Float>(m.columns.1),
                            SIMD4<Float>(m.columns.2), SIMD4<Float>(m.columns.3)))
    }
}
