import ARKit
import CaptureCore
import SceneKit
import SwiftUI

/// The AR camera view. Tapping focuses and meters at that point.
struct ARViewContainer: UIViewRepresentable {
    let controller: CaptureController

    func makeUIView(context: Context) -> ARSCNView {
        let view = ARSCNView(frame: .zero)
        view.rendersCameraGrain = false
        view.rendersMotionBlur = false
        controller.attach(view)
        let tap = UITapGestureRecognizer(target: context.coordinator, action: #selector(Coordinator.tapped(_:)))
        view.addGestureRecognizer(tap)
        return view
    }

    func updateUIView(_ uiView: ARSCNView, context: Context) {}

    func makeCoordinator() -> Coordinator { Coordinator(controller: controller) }

    final class Coordinator: NSObject {
        let controller: CaptureController
        init(controller: CaptureController) { self.controller = controller }

        @objc func tapped(_ g: UITapGestureRecognizer) {
            guard let v = g.view else { return }
            let p = g.location(in: v)
            controller.focus(at: p, in: v.bounds.size)
            NotificationCenter.default.post(name: .focusTapped, object: NSValue(cgPoint: p))
        }
    }
}

extension Notification.Name {
    static let focusTapped = Notification.Name("RoomCapture.focusTapped")
}

struct CaptureView: View {
    @StateObject private var controller = CaptureController()
    let onFinish: (URL?) -> Void

    @State private var showCoverage = true
    @State private var showSettings = false
    @State private var flash = false
    @State private var focusPoint: CGPoint?
    @State private var confirmReset = false

    private var hud: HUDState { controller.hud }
    /// The controller republishes the camera controls' changes, so this stays live.
    private var camera: CameraControls { controller.cameraControls }

    var body: some View {
        ZStack {
            ARViewContainer(controller: controller).ignoresSafeArea()

            if let p = focusPoint {
                RoundedRectangle(cornerRadius: 6)
                    .stroke(Color.yellow, lineWidth: 1.5)
                    .frame(width: 70, height: 70)
                    .position(p)
                    .ignoresSafeArea()
                    .allowsHitTesting(false)
                    .transition(.opacity)
            }

            Color.white.opacity(flash ? 0.35 : 0).ignoresSafeArea().allowsHitTesting(false)

            VStack(spacing: 8) {
                topBar
                guidanceBanner
                Spacer()
                HStack(alignment: .bottom) {
                    if showCoverage { CoveragePanel(snapshot: controller.coverage).transition(.move(edge: .leading).combined(with: .opacity)) }
                    Spacer()
                    sideButtons
                }
                bottomBar
            }
            .padding(.horizontal, 12)
            .padding(.bottom, 4)

            if controller.isFinishing {
                ZStack {
                    Color.black.opacity(0.55).ignoresSafeArea()
                    VStack(spacing: 12) {
                        ProgressView().tint(.white)
                        Text("Saving \(hud.pendingCount) pending image(s)…").foregroundStyle(.white)
                    }
                }
            }
        }
        .statusBarHidden()
        .onChange(of: controller.shutterCount) { _ in
            withAnimation(.easeOut(duration: 0.05)) { flash = true }
            withAnimation(.easeIn(duration: 0.25).delay(0.05)) { flash = false }
        }
        .onReceive(NotificationCenter.default.publisher(for: .focusTapped)) { n in
            guard let v = n.object as? NSValue else { return }
            withAnimation { focusPoint = v.cgPointValue }
            DispatchQueue.main.asyncAfter(deadline: .now() + 1.2) { withAnimation { focusPoint = nil } }
        }
        .sheet(isPresented: $showSettings) {
            CaptureSettingsView(controller: controller, camera: camera)
                .presentationDetents([.medium, .large])
        }
        .alert("Camera problem", isPresented: Binding(
            get: { controller.errorMessage != nil && !controller.isFinishing },
            set: { _ in })) {
            Button("OK", role: .cancel) {}
        } message: {
            Text(controller.errorMessage ?? "")
        }
        .confirmationDialog("Reset tracking?", isPresented: $confirmReset, titleVisibility: .visible) {
            Button("Reset tracking", role: .destructive) { controller.resetTracking() }
        } message: {
            Text("Starts a new world origin (segment \(hud.segment + 1)). Images already taken are kept, but their poses won't line up with new ones. Use only if tracking has clearly drifted.")
        }
    }

    // MARK: - Pieces

    private var topBar: some View {
        HStack(spacing: 6) {
            Pill(symbol: trackingSymbol, text: hud.tracking.shortText, tint: hud.tracking.isNormal ? .green : .orange)
            Pill(symbol: motionSymbol, text: motionText, tint: motionTint)
            Spacer()
            VStack(alignment: .trailing, spacing: 1) {
                Text("\(hud.savedCount)")
                    .font(.system(size: 22, weight: .bold, design: .rounded).monospacedDigit())
                Text(storageText).font(.system(size: 10).monospacedDigit()).opacity(0.8)
            }
            .foregroundStyle(.white)
            .padding(.horizontal, 10).padding(.vertical, 4)
            .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 10))
            .environment(\.colorScheme, .dark)
        }
        .padding(.top, 6)
    }

    private var guidanceBanner: some View {
        HStack(spacing: 8) {
            Image(systemName: hud.guidance.symbol)
            Text(hud.guidance.text).font(.subheadline.weight(.semibold)).lineLimit(2)
            Spacer(minLength: 0)
        }
        .foregroundStyle(.white)
        .padding(.horizontal, 12).padding(.vertical, 8)
        .background(guidanceColor.opacity(0.75), in: RoundedRectangle(cornerRadius: 12))
        .animation(.easeInOut(duration: 0.2), value: hud.guidance.text)
    }

    private var sideButtons: some View {
        VStack(spacing: 10) {
            RoundButton(symbol: showCoverage ? "map.fill" : "map", label: "Coverage") {
                withAnimation(.spring(response: 0.3)) { showCoverage.toggle() }
            }
            RoundButton(symbol: controller.showFrustums ? "camera.metering.matrix" : "camera.metering.none", label: "Show camera markers") {
                controller.showFrustums.toggle()
            }
            RoundButton(symbol: camera.focusLocked && camera.exposureLocked ? "lock.fill" : "lock.open", label: "Lock focus, exposure and white balance") {
                camera.lockAll(!(camera.focusLocked && camera.exposureLocked))
            }
            .opacity(camera.isAvailable ? 1 : 0.35)
            .disabled(!camera.isAvailable)
            RoundButton(symbol: "slider.horizontal.3", label: "Capture settings") { showSettings = true }
            RoundButton(symbol: "arrow.counterclockwise", label: "Reset tracking") { confirmReset = true }
        }
    }

    private var bottomBar: some View {
        HStack {
            Button {
                controller.autoCapture.toggle()
            } label: {
                VStack(spacing: 3) {
                    Image(systemName: controller.autoCapture ? "pause.fill" : "play.fill").font(.title2)
                    Text(controller.autoCapture ? "Auto on" : "Paused").font(.caption2.weight(.semibold))
                }
                .frame(width: 76, height: 60)
            }
            .accessibilityLabel(controller.autoCapture ? "Pause auto capture" : "Resume auto capture")

            Spacer()

            Button(action: controller.capture) {
                ZStack {
                    Circle().stroke(Color.white, lineWidth: 4).frame(width: 74, height: 74)
                    Circle().fill(hud.pendingCount > 0 ? Color.white.opacity(0.6) : Color.white).frame(width: 60, height: 60)
                    if hud.pendingCount > 0 { ProgressView().tint(.black) }
                }
            }
            .accessibilityLabel("Take photo")

            Spacer()

            Button {
                controller.finish { url in onFinish(url) }
            } label: {
                VStack(spacing: 3) {
                    Image(systemName: "checkmark.circle.fill").font(.title2)
                    Text("Finish").font(.caption2.weight(.semibold))
                }
                .frame(width: 76, height: 60)
            }
        }
        .foregroundStyle(.white)
        .padding(.horizontal, 8).padding(.vertical, 6)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 22))
        .environment(\.colorScheme, .dark)
    }

    // MARK: - Derived text

    private var trackingSymbol: String {
        hud.tracking.isNormal ? "location.fill" : "location.slash"
    }

    private var motionText: String {
        if let r = hud.waitReason, r == .tooMuchMotion { return "Too fast" }
        switch hud.motionQuality {
        case .good: return "Steady"
        case .fair: return "OK"
        case .poor: return "Blurry"
        }
    }

    private var motionSymbol: String {
        hud.motionQuality == .poor ? "hand.raised.fill" : "camera.aperture"
    }

    private var motionTint: Color {
        switch hud.motionQuality {
        case .good: return .green
        case .fair: return .yellow
        case .poor: return .red
        }
    }

    private var storageText: String {
        var s = Format.bytes(hud.bytesWritten)
        if let f = hud.freeBytes { s += " · \(Format.bytes(f)) free" }
        return s
    }

    private var guidanceColor: Color {
        switch hud.guidance.severity {
        case .good: return .green
        case .info: return .blue
        case .warning: return .orange
        case .critical: return .red
        }
    }
}

struct Pill: View {
    let symbol: String
    let text: String
    let tint: Color

    var body: some View {
        HStack(spacing: 5) {
            Circle().fill(tint).frame(width: 8, height: 8)
            Image(systemName: symbol).font(.caption)
            Text(text).font(.caption.weight(.semibold))
        }
        .foregroundStyle(.white)
        .padding(.horizontal, 10).padding(.vertical, 6)
        .background(.ultraThinMaterial, in: Capsule())
        .environment(\.colorScheme, .dark)
    }
}

struct RoundButton: View {
    let symbol: String
    let label: String
    let action: () -> Void

    var body: some View {
        Button(action: action) {
            Image(systemName: symbol)
                .font(.system(size: 17, weight: .semibold))
                .foregroundStyle(.white)
                .frame(width: 44, height: 44)
                .background(.ultraThinMaterial, in: Circle())
                .environment(\.colorScheme, .dark)
        }
        .accessibilityLabel(label)
    }
}

/// Still mode, auto-capture thresholds and camera controls.
struct CaptureSettingsView: View {
    @ObservedObject var controller: CaptureController
    @ObservedObject var camera: CameraControls

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    Picker("Image source", selection: $controller.stillMode) {
                        ForEach(StillMode.allCases) { m in
                            Text(m.label).tag(m)
                        }
                    }
                    .disabled(!controller.highResolutionSupported)
                    LabeledContent("Saving as", value: controller.hud.effectiveStillMode.label
                                   + (controller.hud.stillSize.isEmpty ? "" : " · \(controller.hud.stillSize)"))
                } header: {
                    Text("Images")
                } footer: {
                    Text(controller.highResolutionSupported
                         ? "High-res stills are sharper (full sensor) but take longer per shot. If they fail, the app falls back to video frames (\(Int(controller.videoResolution.width))×\(Int(controller.videoResolution.height)))."
                         : "This device/iOS doesn't offer ARKit high-res stills; video frames (\(Int(controller.videoResolution.width))×\(Int(controller.videoResolution.height))) are saved.")
                }

                Section {
                    SliderRow(title: "Move", value: $controller.trigger.minTranslationMeters, range: 0.1...1.0, step: 0.05, format: "%.2f m")
                    SliderRow(title: "Turn", value: $controller.trigger.minRotationDegrees, range: 5...30, step: 1, format: "%.0f°")
                    SliderRow(title: "Max blur", value: $controller.trigger.maxPredictedBlurPixels, range: 0.5...6, step: 0.5, format: "%.1f px")
                    Stepper(value: $controller.trigger.minIntervalSeconds, in: 0.3...3, step: 0.1) {
                        LabeledContent("Min interval", value: String(format: "%.1f s", controller.trigger.minIntervalSeconds))
                    }
                    Button("Restore defaults") { controller.trigger = .standard }
                } header: {
                    Text("Auto capture")
                } footer: {
                    Text("A shot is taken after moving or turning this much since the last one, when tracking is normal and the predicted blur (from speed × exposure) is under the limit. Smaller values = more overlap, more images.")
                }

                Section {
                    if camera.isAvailable {
                        Toggle("Lock focus", isOn: Binding(get: { camera.focusLocked }, set: camera.setFocusLocked))
                            .disabled(!camera.supportsFocusLock)
                        Toggle("Lock exposure", isOn: Binding(get: { camera.exposureLocked }, set: camera.setExposureLocked))
                            .disabled(!camera.supportsExposureLock)
                        Toggle("Lock white balance", isOn: Binding(get: { camera.whiteBalanceLocked }, set: camera.setWhiteBalanceLocked))
                            .disabled(!camera.supportsWhiteBalanceLock)
                        VStack(alignment: .leading) {
                            LabeledContent("Exposure bias", value: String(format: "%+.1f EV", camera.exposureBias))
                            Slider(value: Binding(get: { camera.exposureBias }, set: camera.setExposureBias),
                                   in: camera.biasRange, step: 0.1)
                        }
                        if let e = camera.lastError { Text(e).foregroundStyle(.red).font(.footnote) }
                    } else {
                        Text("Camera controls aren't available on this device.").foregroundStyle(.secondary)
                    }
                } header: {
                    Text("Camera")
                } footer: {
                    Text("Tap the preview to focus and meter there. Lock everything once the exposure looks right for most of the room — consistent images reconstruct better. Unlock if you move between very bright and dark areas.")
                }

                Section("Live") {
                    LabeledContent("Speed", value: String(format: "%.2f m/s · %.0f°/s", controller.hud.linearSpeed, controller.hud.angularSpeedDegrees))
                    LabeledContent("Predicted blur", value: String(format: "%.1f px", controller.hud.predictedBlurPixels))
                    LabeledContent("Sharpness", value: controller.hud.relativeSharpness.map { String(format: "%.0f%% of recent best", $0 * 100) } ?? "warming up")
                    LabeledContent("Tracking segment", value: "\(controller.hud.segment)")
                    if controller.hud.failedCount > 0 {
                        LabeledContent("Failed saves", value: "\(controller.hud.failedCount)")
                    }
                }
            }
            .navigationTitle("Capture settings")
            .navigationBarTitleDisplayMode(.inline)
        }
    }
}

struct SliderRow: View {
    let title: String
    @Binding var value: Float
    let range: ClosedRange<Float>
    let step: Float
    let format: String

    var body: some View {
        VStack(alignment: .leading, spacing: 2) {
            LabeledContent(title, value: String(format: format, value))
            Slider(value: $value, in: range, step: step)
        }
    }
}
