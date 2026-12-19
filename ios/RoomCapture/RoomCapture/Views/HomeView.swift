import ARKit
import AVFoundation
import CaptureCore
import SwiftUI

@main
struct RoomCaptureApp: App {
    var body: some Scene {
        WindowGroup {
            HomeView()
        }
    }
}

struct HomeView: View {
    @StateObject private var library = SessionLibrary()
    @State private var capturing = false
    @State private var showGuide = false
    @State private var openSession: SessionSummary?

    var body: some View {
        NavigationStack {
            List {
                Section {
                    Button {
                        capturing = true
                    } label: {
                        HStack(spacing: 14) {
                            Image(systemName: "camera.viewfinder")
                                .font(.system(size: 30, weight: .semibold))
                                .frame(width: 52, height: 52)
                                .background(Color.accentColor.gradient, in: RoundedRectangle(cornerRadius: 12))
                                .foregroundStyle(.white)
                            VStack(alignment: .leading, spacing: 2) {
                                Text("New capture").font(.headline)
                                Text("Auto shots as you walk; poses saved with every image")
                                    .font(.subheadline).foregroundStyle(.secondary)
                            }
                        }
                        .padding(.vertical, 6)
                    }
                    .disabled(!ARWorldTrackingConfiguration.isSupported)
                    Button { showGuide = true } label: {
                        Label("How to capture a room", systemImage: "book")
                    }
                } footer: {
                    if !ARWorldTrackingConfiguration.isSupported {
                        Text("ARKit world tracking isn't available here (the Simulator never supports it). Run on an iPhone.")
                    }
                }

                Section("Device") {
                    LabeledContent("Model", value: DeviceInfo.model)
                    LabeledContent("High-res stills", value: highResText)
                    LabeledContent("Video format", value: videoFormatText)
                    if let free = DeviceInfo.freeBytes() {
                        LabeledContent("Free space", value: Format.bytes(free))
                    }
                }

                Section {
                    if library.sessions.isEmpty {
                        Text("No captures yet").foregroundStyle(.secondary)
                    }
                    ForEach(library.sessions) { s in
                        NavigationLink(value: s.id) { SessionRow(session: s) }
                    }
                    .onDelete { idx in idx.map { library.sessions[$0] }.forEach(library.delete) }
                } header: {
                    Text("Sessions")
                } footer: {
                    Text("Also in the Files app under On My iPhone › RoomCapture › Sessions, and in Finder when the phone is connected by USB.")
                }
            }
            .navigationTitle("RoomCapture")
            .navigationDestination(for: String.self) { id in
                if let s = library.sessions.first(where: { $0.id == id }) {
                    SessionDetailView(session: s, library: library)
                }
            }
            .refreshable { library.refresh() }
            .onAppear { library.refresh() }
            .sheet(isPresented: $showGuide) { GuideView() }
            .fullScreenCover(isPresented: $capturing, onDismiss: { library.refresh() }) {
                CameraPermissionGate {
                    CaptureView { _ in capturing = false }
                } onCancel: {
                    capturing = false
                }
            }
        }
    }

    private var highResText: String {
        guard ARWorldTrackingConfiguration.isSupported else { return "—" }
        if let f = ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing {
            return "Yes (video \(Int(f.imageResolution.width))×\(Int(f.imageResolution.height)))"
        }
        return "No — video frames only"
    }

    private var videoFormatText: String {
        guard ARWorldTrackingConfiguration.isSupported else { return "—" }
        let f = ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing
            ?? CaptureController.bestFourByThreeFormat()
        guard let f else { return "—" }
        return "\(Int(f.imageResolution.width))×\(Int(f.imageResolution.height)) @ \(f.framesPerSecond) fps"
    }
}

struct SessionRow: View {
    let session: SessionSummary

    var body: some View {
        VStack(alignment: .leading, spacing: 3) {
            Text(session.createdAt, format: .dateTime.month().day().hour().minute())
                .font(.headline)
            HStack(spacing: 10) {
                Label("\(session.frameCount)", systemImage: "photo.on.rectangle")
                Label(Format.bytes(session.bytes), systemImage: "internaldrive")
                if (session.info?.segmentCount ?? 1) > 1 {
                    Label("\(session.info!.segmentCount) segments", systemImage: "scissors")
                }
                if session.info?.finishedAt == nil {
                    Label("unfinished", systemImage: "exclamationmark.circle").foregroundStyle(.orange)
                }
            }
            .font(.caption)
            .foregroundStyle(.secondary)
        }
    }
}

/// Asks for camera access before ARKit starts, with a way out if it was denied.
struct CameraPermissionGate<Content: View>: View {
    @ViewBuilder let content: () -> Content
    let onCancel: () -> Void
    @State private var status = AVCaptureDevice.authorizationStatus(for: .video)

    var body: some View {
        switch status {
        case .authorized:
            content()
        case .notDetermined:
            ProgressView("Requesting camera access…")
                .task {
                    let granted = await AVCaptureDevice.requestAccess(for: .video)
                    status = granted ? .authorized : .denied
                }
        default:
            VStack(spacing: 16) {
                Image(systemName: "camera.fill").font(.system(size: 44)).foregroundStyle(.secondary)
                Text("Camera access needed").font(.title2.bold())
                Text("RoomCapture uses the camera and ARKit motion tracking to take photos and record where each was taken. Everything stays on this iPhone.")
                    .multilineTextAlignment(.center).foregroundStyle(.secondary)
                Button("Open Settings") {
                    if let url = URL(string: UIApplication.openSettingsURLString) { UIApplication.shared.open(url) }
                }
                .buttonStyle(.borderedProminent)
                Button("Cancel", action: onCancel)
            }
            .padding(32)
        }
    }
}
