import Foundation
import simd

public struct ShotTriggerConfig: Codable, Equatable {
    /// Take a shot after moving this far from the last one.
    public var minTranslationMeters: Float
    /// …or after turning this much. 12° keeps ~75–80% overlap with the ~60° wide camera.
    public var minRotationDegrees: Float
    /// Never faster than this, whatever the motion.
    public var minIntervalSeconds: TimeInterval
    /// Skip auto shots whose predicted motion blur exceeds this, in pixels of the live
    /// video frame (≈1920 px wide; a 4032 px still blurs ~2.1× as many of its pixels).
    public var maxPredictedBlurPixels: Float

    public init(minTranslationMeters: Float = 0.25, minRotationDegrees: Float = 12,
                minIntervalSeconds: TimeInterval = 0.6, maxPredictedBlurPixels: Float = 2) {
        self.minTranslationMeters = minTranslationMeters
        self.minRotationDegrees = minRotationDegrees
        self.minIntervalSeconds = minIntervalSeconds
        self.maxPredictedBlurPixels = maxPredictedBlurPixels
    }

    public static let standard = ShotTriggerConfig()
}

public enum CaptureReason: String, Equatable { case firstShot, moved, rotated }

public enum WaitReason: String, Equatable {
    case paused, trackingLimited, saving, tooSoon, tooMuchMotion, notEnoughChange
}

public enum TriggerDecision: Equatable {
    case capture(CaptureReason)
    case wait(WaitReason)

    public var shouldCapture: Bool {
        if case .capture = self { return true }
        return false
    }
}

/// Decides when to take an automatic shot from how far the camera moved or turned
/// since the last one. The caller records each shot it actually starts.
public struct ShotTrigger {
    public var config: ShotTriggerConfig
    public private(set) var lastShot: CameraPose?

    public init(config: ShotTriggerConfig = .standard) { self.config = config }

    public func evaluate(pose: CameraPose, trackingNormal: Bool, paused: Bool, busy: Bool,
                         predictedBlurPixels: Float) -> TriggerDecision {
        if paused { return .wait(.paused) }
        if !trackingNormal { return .wait(.trackingLimited) }
        if busy { return .wait(.saving) }
        if let last = lastShot, pose.timestamp - last.timestamp < config.minIntervalSeconds {
            return .wait(.tooSoon)
        }
        if predictedBlurPixels > config.maxPredictedBlurPixels { return .wait(.tooMuchMotion) }
        guard let last = lastShot else { return .capture(.firstShot) }
        if simd_distance(pose.position, last.position) >= config.minTranslationMeters {
            return .capture(.moved)
        }
        let turned = PoseMath.rotationAngle(from: last.rotation, to: pose.rotation) * 180 / .pi
        if turned >= config.minRotationDegrees { return .capture(.rotated) }
        return .wait(.notEnoughChange)
    }

    public mutating func recordShot(_ pose: CameraPose) { lastShot = pose }
    public mutating func reset() { lastShot = nil }
}

/// Counts shots taken without real translation. Photogrammetry triangulates from
/// parallax: turning in place adds views but no depth.
public struct ParallaxTracker {
    public var stepMeters: Float
    public private(set) var shotsSinceStep = 0
    private var anchor: SIMD3<Float>?

    public init(stepMeters: Float = 0.5) { self.stepMeters = stepMeters }

    public mutating func recordShot(at position: SIMD3<Float>) {
        if let a = anchor, simd_distance(a, position) < stepMeters {
            shotsSinceStep += 1
        } else {
            anchor = position
            shotsSinceStep = 1
        }
    }

    public mutating func reset() { anchor = nil; shotsSinceStep = 0 }
}
