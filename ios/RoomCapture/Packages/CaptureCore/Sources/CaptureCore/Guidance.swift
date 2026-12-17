import Foundation
import simd

/// ARKit's tracking state without ARKit (mapped in the app).
public enum TrackingStatus: String, Codable, Equatable {
    case normal
    case notAvailable
    case initializing
    case relocalizing
    case excessiveMotion
    case insufficientFeatures
    case limited

    public var isNormal: Bool { self == .normal }

    public var shortText: String {
        switch self {
        case .normal: return "Tracking"
        case .notAvailable: return "No tracking"
        case .initializing: return "Starting…"
        case .relocalizing: return "Relocalizing"
        case .excessiveMotion: return "Too fast"
        case .insufficientFeatures: return "Low detail"
        case .limited: return "Limited"
        }
    }
}

public struct GuidanceMessage: Equatable {
    public enum Severity: Int, Equatable { case good, info, warning, critical }
    public var text: String
    public var severity: Severity
    /// SF Symbol name.
    public var symbol: String

    public init(_ text: String, _ severity: Severity, _ symbol: String) {
        self.text = text; self.severity = severity; self.symbol = symbol
    }
}

public struct GuidanceInput {
    public var tracking: TrackingStatus
    public var motion: MotionQuality
    public var sharpnessLow: Bool
    public var coverage: CoverageMap
    public var currentForward: SIMD3<Float>?
    public var shotsSinceStep: Int
    public var autoPaused: Bool
    public var storageLow: Bool
    public var thermalSerious: Bool

    public init(tracking: TrackingStatus, motion: MotionQuality = .good, sharpnessLow: Bool = false,
                coverage: CoverageMap = CoverageMap(), currentForward: SIMD3<Float>? = nil,
                shotsSinceStep: Int = 0, autoPaused: Bool = false, storageLow: Bool = false,
                thermalSerious: Bool = false) {
        self.tracking = tracking; self.motion = motion; self.sharpnessLow = sharpnessLow
        self.coverage = coverage; self.currentForward = currentForward
        self.shotsSinceStep = shotsSinceStep; self.autoPaused = autoPaused
        self.storageLow = storageLow; self.thermalSerious = thermalSerious
    }
}

/// Picks the single most useful instruction for the operator. Order: anything that ruins
/// shots, then anything that leaves holes, then encouragement.
public enum GuidanceEngine {
    public static let turningInPlaceLimit = 10
    public static let minShotsForCoverageHints = 8

    public static func message(for i: GuidanceInput) -> GuidanceMessage {
        switch i.tracking {
        case .normal: break
        case .initializing:
            return .init("Move the phone slowly side to side to start tracking", .warning, "arrow.left.and.right")
        case .relocalizing:
            return .init("Return to where you were before the interruption", .warning, "location.magnifyingglass")
        case .excessiveMotion:
            return .init("Slow down — tracking can't keep up", .critical, "tortoise")
        case .insufficientFeatures:
            return .init("Not enough detail — aim at textured areas, add light", .critical, "eye.trianglebadge.exclamationmark")
        case .notAvailable, .limited:
            return .init("Tracking limited — hold steady", .critical, "exclamationmark.triangle")
        }
        if i.storageLow {
            return .init("Storage almost full — finish and export", .critical, "externaldrive.badge.exclamationmark")
        }
        if i.thermalSerious {
            return .init("Phone is hot — pause to let it cool", .warning, "thermometer.high")
        }
        if i.motion == .poor {
            return .init("Moving too fast — shots would blur", .warning, "hand.raised")
        }
        if i.sharpnessLow {
            return .init("Image looks soft — steady the phone or add light", .warning, "camera.metering.unknown")
        }
        if i.autoPaused {
            return .init("Auto capture paused", .info, "pause.circle")
        }
        if i.shotsSinceStep >= turningInPlaceLimit {
            return .init("Step 1–2 m sideways — turning in place adds no depth", .warning, "figure.walk")
        }
        let c = i.coverage
        guard c.totalShots >= minShotsForCoverageHints else {
            return .init("Walk slowly along the walls, phone pointed into the room", .good, "figure.walk")
        }
        if let gap = c.largestGap(in: .horizon), gap.length >= 3 {
            let target = CoverageMap.centerAzimuth(start: gap.start, length: gap.length)
            return .init(turnHint(to: target, from: i.currentForward, what: "walls"), .info, "arrow.triangle.turn.up.right.circle")
        }
        if c.coverage(of: .ceiling) < 0.5 || c.coverage(of: .lookingUp) < 0.5 {
            let band: CoverageMap.Band = c.coverage(of: .lookingUp) < 0.5 ? .lookingUp : .ceiling
            if let gap = c.largestGap(in: band), gap.length >= 3 {
                let target = CoverageMap.centerAzimuth(start: gap.start, length: gap.length)
                return .init(turnHint(to: target, from: i.currentForward, what: "tilt up for the ceiling"), .info, "arrow.up.circle")
            }
            return .init("Tilt up — capture the upper walls and ceiling", .info, "arrow.up.circle")
        }
        if c.coverage(of: .lookingDown) < 0.34 {
            return .init("Tilt down a little — include the floor edges", .info, "arrow.down.circle")
        }
        if c.distinctPositions < 6 {
            return .init("Good coverage — now repeat from other spots in the room", .good, "figure.walk.motion")
        }
        return .init("Looking good — keep overlapping each shot", .good, "checkmark.circle")
    }

    /// "Turn left ~90° …" relative to the current heading (estimate).
    public static func turnHint(to targetAzimuth: Float, from forward: SIMD3<Float>?, what: String) -> String {
        guard let f = forward else { return "Unseen area at heading \(Int(targetAzimuth))° — \(what)" }
        let delta = PoseMath.normalizeDegrees(targetAzimuth - PoseMath.azimuthDegrees(f))
        let amount = Int((abs(delta) / 15).rounded() * 15)
        if amount < 20 { return "Unseen area ahead — \(what)" }
        if amount > 160 { return "Unseen area behind you — \(what)" }
        return "Unseen area ~\(amount)° to your \(delta > 0 ? "right" : "left") — \(what)"
    }
}
