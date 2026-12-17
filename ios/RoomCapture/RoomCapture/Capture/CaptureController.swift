import ARKit
import CaptureCore
import Combine
import SceneKit
import UIKit

enum StillMode: String, CaseIterable, Identifiable {
    case highResolution, videoFrame
    var id: String { rawValue }
    var label: String { self == .highResolution ? "High-res still" : "Video frame" }
    var source: ImageSource { self == .highResolution ? .highResolution : .videoFrame }
}

struct HUDState {
    var tracking: TrackingStatus = .initializing
    var motionQuality: MotionQuality = .good
    var predictedBlurPixels: Float = 0
    var relativeSharpness: Double?
    var linearSpeed: Float = 0
    var angularSpeedDegrees: Float = 0
    var savedCount = 0
    var pendingCount = 0
    var failedCount = 0
    var bytesWritten: Int64 = 0
    var freeBytes: Int64?
    var guidance = GuidanceMessage("Starting camera…", .info, "camera")
    var waitReason: WaitReason?
    var segment = 0
    var effectiveStillMode: StillMode = .videoFrame
    var stillSize: String = ""
    var interrupted = false
    var thermalSerious = false
}

struct CoverageSnapshot {
    var map = CoverageMap()
    var current: CameraPose?
}

/// Runs the AR session and the capture loop. Frames arrive on `arQueue`; everything with
/// an `ar` prefix in its comment is touched only there. Published state is pushed to the
/// main thread at ~10 Hz.
final class CaptureController: NSObject, ObservableObject, ARSessionDelegate {
    @Published private(set) var hud = HUDState()
    @Published private(set) var coverage = CoverageSnapshot()
    @Published private(set) var shutterCount = 0
    @Published private(set) var errorMessage: String?
    @Published private(set) var isFinishing = false
    @Published var autoCapture = true { didSet { settings.update { $0.autoCapture = autoCapture } } }
    @Published var stillMode: StillMode { didSet { settings.update { $0.stillMode = stillMode } } }
    @Published var trigger = ShotTriggerConfig.standard { didSet { settings.update { $0.trigger = trigger } } }
    @Published var showFrustums = true { didSet { frustumRoot.isHidden = !showFrustums } }

    let cameraControls = CameraControls()
    let session = ARSession()
    let highResolutionSupported: Bool
    let videoResolution: CGSize

    private struct Settings {
        var autoCapture = true
        var stillMode: StillMode
        var trigger = ShotTriggerConfig.standard
    }

    private let configuration: ARWorldTrackingConfiguration
    private let settings: Locked<Settings>
    private let arQueue = DispatchQueue(label: "RoomCapture.ar", qos: .userInteractive)
    private let frustumRoot = SCNNode()
    private lazy var autoGeometry = Self.frustumGeometry(color: UIColor.systemTeal)
    private lazy var manualGeometry = Self.frustumGeometry(color: UIColor.systemYellow)
    private let haptics = UIImpactFeedbackGenerator(style: .light)
    private var recorder: SessionRecorder?
    private var cameraSubscription: AnyCancellable?

    // ar: capture-loop state
    private var shotTrigger = ShotTrigger()
    private var motion = MotionEstimator()
    private var sharpness = SharpnessTracker()
    private var coverageMap = CoverageMap()
    private var parallax = ParallaxTracker()
    private var tracking: TrackingStatus = .initializing
    private var currentPose: CameraPose?
    private var segment = 0
    private var captureInFlight = false
    private var manualRequested = false
    private var fallbackTrigger: CaptureTrigger?
    private var highResFailures = 0
    private var lastStillSize = ""
    private var lastBlur: Float = 0
    private var lastWait: WaitReason?
    private var lastSharpnessTime: TimeInterval = 0
    private var lastHUDTime: TimeInterval = 0
    private var lastFreeCheck: TimeInterval = -10
    private var freeBytes: Int64?
    private var interrupted = false
    private var finished = false

    /// After this many consecutive high-res failures, fall back to video frames.
    private let maxHighResFailures = 3

    override init() {
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity
        config.isAutoFocusEnabled = true
        config.isLightEstimationEnabled = true
        if let format = ARWorldTrackingConfiguration.recommendedVideoFormatForHighResolutionFrameCapturing {
            config.videoFormat = format
            highResolutionSupported = true
        } else {
            if let best = Self.bestFourByThreeFormat() { config.videoFormat = best }
            highResolutionSupported = false
        }
        configuration = config
        videoResolution = config.videoFormat.imageResolution
        let mode: StillMode = highResolutionSupported ? .highResolution : .videoFrame
        stillMode = mode
        settings = Locked(Settings(stillMode: mode))
        super.init()
        cameraSubscription = cameraControls.objectWillChange.sink { [weak self] _ in
            self?.objectWillChange.send()
        }
        session.delegate = self
        session.delegateQueue = arQueue
    }

    /// Largest 4:3 format (full sensor width, no crop), fastest frame rate on ties.
    static func bestFourByThreeFormat() -> ARConfiguration.VideoFormat? {
        ARWorldTrackingConfiguration.supportedVideoFormats
            .filter { abs($0.imageResolution.width / $0.imageResolution.height - 4.0 / 3.0) < 0.01 }
            .max { a, b in
                let pa = a.imageResolution.width * a.imageResolution.height
                let pb = b.imageResolution.width * b.imageResolution.height
                return pa == pb ? a.framesPerSecond < b.framesPerSecond : pa < pb
            }
    }

    // MARK: - Lifecycle (main thread)

    func attach(_ view: ARSCNView) {
        view.session = session
        view.automaticallyUpdatesLighting = false
        view.scene.rootNode.addChildNode(frustumRoot)
        start()
    }

    private func start() {
        guard recorder == nil else { return }
        guard ARWorldTrackingConfiguration.isSupported else {
            errorMessage = "ARKit world tracking isn't available on this device (or in the Simulator)."
            return
        }
        let id: String = {
            let f = DateFormatter()
            f.locale = Locale(identifier: "en_US_POSIX")
            f.dateFormat = "yyyyMMdd-HHmmss"
            return f.string(from: Date())
        }()
        let fmt = configuration.videoFormat
        let info = SessionInfo(
            sessionId: id, appVersion: DeviceInfo.appVersion, deviceModel: DeviceInfo.model,
            systemVersion: DeviceInfo.systemVersion, createdAt: Date(),
            videoFormat: .init(width: Int(fmt.imageResolution.width), height: Int(fmt.imageResolution.height),
                               framesPerSecond: fmt.framesPerSecond),
            highResolutionSupported: highResolutionSupported,
            requestedStillMode: stillMode.source, trigger: trigger)
        do {
            recorder = try SessionRecorder(info: info)
        } catch {
            errorMessage = "Couldn't create the session folder: \(error.localizedDescription)"
            return
        }
        session.run(configuration, options: [.resetTracking, .removeExistingAnchors])
        cameraControls.attach()
        haptics.prepare()
        UIApplication.shared.isIdleTimerDisabled = true
    }

    /// Manual shutter: taken on the next frame, regardless of motion thresholds.
    func capture() {
        arQueue.async { self.manualRequested = true }
    }

    /// Starts a new tracking segment with a fresh world origin.
    func resetTracking() {
        session.run(configuration, options: [.resetTracking, .removeExistingAnchors])
        frustumRoot.childNodes.forEach { $0.removeFromParentNode() }
        arQueue.async { [self] in
            segment += 1
            coverageMap.reset()
            parallax.reset()
            shotTrigger.reset()
            motion.reset()
            sharpness.reset()
        }
    }

    /// Waits for queued images, writes session.json and stops the camera.
    func finish(completion: @escaping (URL?) -> Void) {
        guard !isFinishing else { return }
        isFinishing = true
        autoCapture = false
        arQueue.async { [self] in
            finished = true
            guard let recorder else {
                DispatchQueue.main.async { self.stop(); completion(nil) }
                return
            }
            recorder.updateInfo { [stillMode] in $0.requestedStillMode = stillMode.source }
            recorder.finish(segmentCount: segment + 1) {
                DispatchQueue.main.async {
                    self.stop()
                    completion(recorder.directory)
                }
            }
        }
    }

    private func stop() {
        session.pause()
        UIApplication.shared.isIdleTimerDisabled = false
    }

    /// Tap to focus/expose: converts a view point to capture-device coordinates through
    /// the inverse of ARKit's display transform (handles the aspect-fill crop).
    func focus(at point: CGPoint, in viewSize: CGSize) {
        guard let frame = session.currentFrame, viewSize.width > 0, viewSize.height > 0 else { return }
        let toImage = frame.displayTransform(for: .portrait, viewportSize: viewSize).inverted()
        let normalized = CGPoint(x: point.x / viewSize.width, y: point.y / viewSize.height)
        let p = normalized.applying(toImage)
        cameraControls.focusAndExpose(atDevicePoint: CGPoint(x: min(max(p.x, 0), 1), y: min(max(p.y, 0), 1)))
    }

    // MARK: - ARSessionDelegate (arQueue)

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard let recorder, !finished else { return }
        let camera = frame.camera
        let pose = CameraPose(transform: camera.transform, timestamp: frame.timestamp)
        currentPose = pose
        tracking = Self.status(camera.trackingState)
        if tracking.isNormal { interrupted = false }
        motion.update(pose)
        let s = settings.get()
        shotTrigger.config = s.trigger

        // Blur is predicted in pixels of the video frame; the record scales it to the still.
        let exposure = camera.exposureDuration > 0 ? camera.exposureDuration : 1.0 / 60
        lastBlur = motion.predictedBlurPixels(exposureSeconds: exposure, focalPixels: camera.intrinsics[0][0])

        if frame.timestamp - lastSharpnessTime > 0.2 {
            lastSharpnessTime = frame.timestamp
            if let v = Self.sharpness(of: frame.capturedImage) { sharpness.add(v) }
        }

        let busy = captureInFlight || recorder.isBusy
        if let t = fallbackTrigger {
            if !busy {
                fallbackTrigger = nil
                save(frame: frame, trigger: t, source: .videoFrame)
            }
        } else if manualRequested {
            if !busy {
                manualRequested = false
                beginCapture(.manual, frame: frame, pose: pose, mode: s.stillMode)
            }
        } else {
            let d = shotTrigger.evaluate(pose: pose, trackingNormal: tracking.isNormal, paused: !s.autoCapture,
                                         busy: busy, predictedBlurPixels: lastBlur)
            switch d {
            case .capture:
                lastWait = nil
                beginCapture(.auto, frame: frame, pose: pose, mode: s.stillMode)
            case .wait(let r):
                lastWait = r
            }
        }

        if frame.timestamp - lastHUDTime > 0.1 {
            lastHUDTime = frame.timestamp
            publish(now: frame.timestamp, settings: s)
        }
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        arQueue.async { self.tracking = Self.status(camera.trackingState) }
    }

    func sessionWasInterrupted(_ session: ARSession) {
        arQueue.async { self.interrupted = true }
    }

    func sessionInterruptionEnded(_ session: ARSession) {
        // ARKit tries to relocalize into the old world frame, but can't promise it:
        // later shots get a new segment number so the desktop side can check.
        arQueue.async { [self] in
            segment += 1
            motion.reset()
            shotTrigger.reset()
        }
    }

    func sessionShouldAttemptRelocalization(_ session: ARSession) -> Bool { true }

    func session(_ session: ARSession, didFailWithError error: Error) {
        DispatchQueue.main.async { self.errorMessage = error.localizedDescription }
    }

    // MARK: - Capture (arQueue)

    private var useHighResolution: Bool {
        highResolutionSupported && highResFailures < maxHighResFailures
    }

    private func beginCapture(_ trigger: CaptureTrigger, frame: ARFrame, pose: CameraPose, mode: StillMode) {
        shotTrigger.recordShot(pose)
        guard mode == .highResolution, useHighResolution else {
            save(frame: frame, trigger: trigger, source: .videoFrame)
            return
        }
        captureInFlight = true
        session.captureHighResolutionFrame { [weak self] still, error in
            guard let self else { return }
            self.arQueue.async {
                self.captureInFlight = false
                guard !self.finished else { return }
                if let still {
                    self.highResFailures = 0
                    self.save(frame: still, trigger: trigger, source: .highResolution)
                } else {
                    // Degrade gracefully: this shot comes from the next video frame.
                    self.highResFailures += 1
                    self.fallbackTrigger = trigger
                    if self.highResFailures == self.maxHighResFailures {
                        let reason = error?.localizedDescription ?? "unknown error"
                        DispatchQueue.main.async {
                            self.errorMessage = "High-res stills failed (\(reason)); using video frames."
                        }
                    }
                }
            }
        }
    }

    private func save(frame: ARFrame, trigger: CaptureTrigger, source: ImageSource) {
        guard let recorder, !finished else { return }
        let camera = frame.camera
        let buffer = frame.capturedImage
        let w = CVPixelBufferGetWidth(buffer), h = CVPixelBufferGetHeight(buffer)
        // Intrinsics are reported for camera.imageResolution; rescale if the buffer differs.
        let k = CameraIntrinsics(arkit: camera.intrinsics,
                                 width: Int(camera.imageResolution.width),
                                 height: Int(camera.imageResolution.height))
            .scaled(toWidth: w, height: h)
        let blurScale = Float(w) / Float(videoResolution.width)
        let light = frame.lightEstimate
        let record = FrameRecord.make(
            index: recorder.reserveIndex(), segment: segment, timestamp: frame.timestamp,
            capturedAt: Date(), trigger: trigger, tracking: Self.status(camera.trackingState),
            source: source, cameraToWorld: camera.transform, intrinsics: k,
            exposure: .init(durationSeconds: camera.exposureDuration > 0 ? camera.exposureDuration : nil,
                            offsetEV: Double(camera.exposureOffset),
                            ambientIntensityLumens: light.map { Double($0.ambientIntensity) },
                            colorTemperatureKelvin: light.map { Double($0.ambientColorTemperature) }),
            quality: .init(linearSpeedMetersPerSecond: Double(motion.linearSpeed),
                           angularSpeedDegreesPerSecond: Double(motion.angularSpeed * 180 / .pi),
                           predictedBlurPixels: Double(lastBlur * blurScale),
                           relativeSharpness: sharpness.relativeScore))
        lastStillSize = "\(w)×\(h)"
        let pose = CameraPose(transform: camera.transform, timestamp: frame.timestamp)
        let shotSegment = segment
        recorder.save(pixelBuffer: buffer, exif: frame.exifData, record: record) { [weak self] result in
            guard let self else { return }
            self.arQueue.async { self.didSave(result, pose: pose, manual: trigger == .manual, segment: shotSegment) }
        }
    }

    private func didSave(_ result: Result<FrameRecord, Error>, pose: CameraPose, manual: Bool, segment shotSegment: Int) {
        switch result {
        case .success:
            guard shotSegment == segment else { break }  // tracking was reset meanwhile
            coverageMap.add(pose, manual: manual)
            parallax.recordShot(at: pose.position)
            DispatchQueue.main.async { [self] in
                let node = SCNNode(geometry: manual ? manualGeometry : autoGeometry)
                node.simdTransform = pose.transform
                frustumRoot.addChildNode(node)
                shutterCount += 1
                haptics.impactOccurred()
            }
        case .failure(let error):
            DispatchQueue.main.async { self.errorMessage = "Couldn't save an image: \(error.localizedDescription)" }
        }
        publish(now: lastHUDTime, settings: settings.get())
    }

    private func publish(now: TimeInterval, settings s: Settings) {
        guard let recorder else { return }
        if now - lastFreeCheck > 5 {
            lastFreeCheck = now
            freeBytes = DeviceInfo.freeBytes()
        }
        let thermal = ProcessInfo.processInfo.thermalState
        let thermalSerious = thermal == .serious || thermal == .critical
        let quality = MotionQuality.classify(predictedBlurPixels: lastBlur, limit: s.trigger.maxPredictedBlurPixels)
        let sharpLow = (sharpness.relativeScore ?? 1) < 0.45
        let storageLow = (freeBytes ?? .max) < 800_000_000
        var h = HUDState()
        h.tracking = interrupted ? .relocalizing : tracking
        h.motionQuality = quality
        h.predictedBlurPixels = lastBlur
        h.relativeSharpness = sharpness.relativeScore
        h.linearSpeed = motion.linearSpeed
        h.angularSpeedDegrees = motion.angularSpeed * 180 / .pi
        h.savedCount = recorder.savedCount
        h.pendingCount = recorder.pendingCount + (captureInFlight ? 1 : 0)
        h.failedCount = recorder.failedCount
        h.bytesWritten = recorder.bytesWritten
        h.freeBytes = freeBytes
        h.guidance = GuidanceEngine.message(for: GuidanceInput(
            tracking: h.tracking, motion: quality, sharpnessLow: sharpLow, coverage: coverageMap,
            currentForward: currentPose?.forward, shotsSinceStep: parallax.shotsSinceStep,
            autoPaused: !s.autoCapture, storageLow: storageLow, thermalSerious: thermalSerious))
        h.waitReason = lastWait
        h.segment = segment
        h.effectiveStillMode = (s.stillMode == .highResolution && useHighResolution) ? .highResolution : .videoFrame
        h.stillSize = lastStillSize
        h.interrupted = interrupted
        h.thermalSerious = thermalSerious
        let snapshot = CoverageSnapshot(map: coverageMap, current: currentPose)
        DispatchQueue.main.async {
            self.hud = h
            self.coverage = snapshot
        }
    }

    // MARK: - Helpers

    static func status(_ state: ARCamera.TrackingState) -> TrackingStatus {
        switch state {
        case .normal: return .normal
        case .notAvailable: return .notAvailable
        case .limited(let reason):
            switch reason {
            case .initializing: return .initializing
            case .relocalizing: return .relocalizing
            case .excessiveMotion: return .excessiveMotion
            case .insufficientFeatures: return .insufficientFeatures
            @unknown default: return .limited
            }
        }
    }

    /// Laplacian variance of the luma plane (plane 0 of ARKit's 420f buffer).
    static func sharpness(of buffer: CVPixelBuffer) -> Double? {
        CVPixelBufferLockBaseAddress(buffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(buffer, .readOnly) }
        guard CVPixelBufferGetPlaneCount(buffer) > 0,
              let base = CVPixelBufferGetBaseAddressOfPlane(buffer, 0) else { return nil }
        let w = CVPixelBufferGetWidthOfPlane(buffer, 0)
        let h = CVPixelBufferGetHeightOfPlane(buffer, 0)
        let bpr = CVPixelBufferGetBytesPerRowOfPlane(buffer, 0)
        let bytes = UnsafeRawBufferPointer(start: base, count: bpr * h)
        return Sharpness.laplacianVariance(luma: bytes, width: w, height: h, bytesPerRow: bpr, step: 12)
    }

    /// A small wireframe camera: apex at the lens, image rectangle in front (camera −Z),
    /// with a tick on the image's top edge (camera +Y).
    static func frustumGeometry(color: UIColor) -> SCNGeometry {
        let d: Float = 0.10, hw: Float = 0.064, hh: Float = 0.048
        let v: [SCNVector3] = [
            SCNVector3(0, 0, 0),
            SCNVector3(-hw, -hh, -d), SCNVector3(hw, -hh, -d), SCNVector3(hw, hh, -d), SCNVector3(-hw, hh, -d),
            SCNVector3(0, hh * 1.5, -d),
        ]
        let idx: [Int32] = [0, 1, 0, 2, 0, 3, 0, 4, 1, 2, 2, 3, 3, 4, 4, 1, 3, 5, 5, 4]
        let g = SCNGeometry(sources: [SCNGeometrySource(vertices: v)],
                            elements: [SCNGeometryElement(indices: idx, primitiveType: .line)])
        let m = SCNMaterial()
        m.lightingModel = .constant
        m.diffuse.contents = color
        m.isDoubleSided = true
        g.materials = [m]
        return g
    }
}
