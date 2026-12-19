import Foundation
import simd

/// Camera speed from consecutive poses, and the motion blur it predicts.
public struct MotionEstimator {
    /// Exponential smoothing factor per update (0 = frozen, 1 = no smoothing).
    public var smoothing: Float
    /// Smoothed speeds.
    public private(set) var linearSpeed: Float = 0   // m/s
    public private(set) var angularSpeed: Float = 0  // rad/s
    private var previous: CameraPose?

    public init(smoothing: Float = 0.3) { self.smoothing = smoothing }

    public mutating func update(_ pose: CameraPose) {
        defer { previous = pose }
        guard let prev = previous else { return }
        let dt = Float(pose.timestamp - prev.timestamp)
        // Skip duplicate frames and gaps (session interruptions) rather than spike.
        guard dt > 1e-4, dt < 0.5 else { return }
        let v = simd_distance(pose.position, prev.position) / dt
        let w = PoseMath.rotationAngle(from: prev.rotation, to: pose.rotation) / dt
        linearSpeed += smoothing * (v - linearSpeed)
        angularSpeed += smoothing * (w - angularSpeed)
    }

    public mutating func reset() {
        previous = nil
        linearSpeed = 0
        angularSpeed = 0
    }

    /// Image-space blur in pixels over one exposure: rotation sweeps the image by
    /// ω·f pixels per second; translation by v·f/Z for a scene at depth Z.
    /// Conservative: treats all rotation as panning (roll blurs the centre less).
    public static func predictedBlurPixels(angularSpeed: Float, linearSpeed: Float,
                                           exposureSeconds: Double, focalPixels: Float,
                                           sceneDepthMeters: Float = 2.5) -> Float {
        let depth = max(sceneDepthMeters, 0.3)
        return Float(exposureSeconds) * focalPixels * (angularSpeed + linearSpeed / depth)
    }

    public func predictedBlurPixels(exposureSeconds: Double, focalPixels: Float,
                                    sceneDepthMeters: Float = 2.5) -> Float {
        Self.predictedBlurPixels(angularSpeed: angularSpeed, linearSpeed: linearSpeed,
                                 exposureSeconds: exposureSeconds, focalPixels: focalPixels,
                                 sceneDepthMeters: sceneDepthMeters)
    }
}

public enum MotionQuality: String, Codable, Equatable {
    case good, fair, poor

    /// good below half the limit, fair up to the limit, poor beyond it.
    public static func classify(predictedBlurPixels blur: Float, limit: Float) -> MotionQuality {
        if blur < 0.5 * limit { return .good }
        if blur <= limit { return .fair }
        return .poor
    }
}

/// Image sharpness from the luma plane: variance of the 4-neighbour Laplacian, sampled
/// at full resolution on a sparse grid so fine-scale blur is still visible.
public enum Sharpness {
    /// - Parameters:
    ///   - luma: 8-bit luminance plane (e.g. plane 0 of ARKit's 420f buffer).
    ///   - step: grid spacing in pixels between sampled locations.
    public static func laplacianVariance(luma: UnsafeRawBufferPointer, width: Int, height: Int,
                                         bytesPerRow: Int, step: Int = 8) -> Double {
        guard width > 2, height > 2, step > 0,
              luma.count >= bytesPerRow * (height - 1) + width else { return 0 }
        var sum = 0.0
        var sumSq = 0.0
        var n = 0.0
        var y = 1
        while y < height - 1 {
            let row = y * bytesPerRow
            var x = 1
            while x < width - 1 {
                let c = Int(luma[row + x])
                let lap = Int(luma[row + x - 1]) + Int(luma[row + x + 1])
                    + Int(luma[row - bytesPerRow + x]) + Int(luma[row + bytesPerRow + x]) - 4 * c
                let d = Double(lap)
                sum += d
                sumSq += d * d
                n += 1
                x += step
            }
            y += step
        }
        guard n > 1 else { return 0 }
        let mean = sum / n
        return max(0, sumSq / n - mean * mean)
    }
}

/// Sharpness relative to what this scene recently achieved. Absolute Laplacian variance
/// depends on texture, so the useful signal is a drop against the recent best.
public struct SharpnessTracker {
    public let capacity: Int
    public let minimumSamples: Int
    private var samples: [Double] = []

    public init(capacity: Int = 90, minimumSamples: Int = 10) {
        self.capacity = capacity
        self.minimumSamples = minimumSamples
    }

    public mutating func add(_ value: Double) {
        samples.append(value)
        if samples.count > capacity { samples.removeFirst(samples.count - capacity) }
    }

    public mutating func reset() { samples.removeAll() }

    /// The latest sample divided by the window's 80th percentile; nil until warmed up.
    public var relativeScore: Double? {
        guard samples.count >= minimumSamples, let last = samples.last else { return nil }
        let sorted = samples.sorted()
        let p80 = sorted[min(sorted.count - 1, Int(Double(sorted.count - 1) * 0.8))]
        guard p80 > 0 else { return nil }
        return min(1.5, last / p80)
    }
}
