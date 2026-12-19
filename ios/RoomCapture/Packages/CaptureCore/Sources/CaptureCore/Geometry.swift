import Foundation
import simd

/// A camera pose as ARKit reports it.
///
/// `transform` is **camera-to-world** in ARKit's conventions:
/// - World: right-handed, metres, +Y up (gravity aligned), origin and heading where the
///   AR session started.
/// - Camera: +X along the sensor's long side toward the Home-button end of the phone,
///   +Y up in the landscape-right sensor image, and the camera **looks along −Z**
///   (the OpenGL / Nerfstudio / Blender camera convention).
public struct CameraPose: Equatable {
    public var transform: simd_float4x4
    /// Seconds, on the same clock as `ARFrame.timestamp` (system uptime).
    public var timestamp: TimeInterval

    public init(transform: simd_float4x4, timestamp: TimeInterval) {
        self.transform = transform
        self.timestamp = timestamp
    }

    public var position: SIMD3<Float> {
        SIMD3(transform.columns.3.x, transform.columns.3.y, transform.columns.3.z)
    }

    public var rotation: simd_float3x3 {
        simd_float3x3(columns: (
            SIMD3(transform.columns.0.x, transform.columns.0.y, transform.columns.0.z),
            SIMD3(transform.columns.1.x, transform.columns.1.y, transform.columns.1.z),
            SIMD3(transform.columns.2.x, transform.columns.2.y, transform.columns.2.z)
        ))
    }

    /// Unit optical axis (viewing direction) in world coordinates.
    public var forward: SIMD3<Float> {
        let z = SIMD3(transform.columns.2.x, transform.columns.2.y, transform.columns.2.z)
        return -simd_normalize(z)
    }
}

public enum PoseMath {
    /// Angle in radians of the relative rotation between two orientations, in [0, π].
    /// Uses atan2 of the sine and cosine parts, which stays accurate for small angles.
    public static func rotationAngle(from a: simd_float3x3, to b: simd_float3x3) -> Float {
        let r = a.transpose * b
        // r[c][r] is column c, row r.
        let trace = Double(r[0][0] + r[1][1] + r[2][2])
        let sx = Double(r[1][2] - r[2][1])
        let sy = Double(r[2][0] - r[0][2])
        let sz = Double(r[0][1] - r[1][0])
        let sinPart = 0.5 * (sx * sx + sy * sy + sz * sz).squareRoot()
        let cosPart = (trace - 1) / 2
        return Float(atan2(sinPart, cosPart))
    }

    /// Heading of a direction in degrees, (−180, 180]: 0 = world −Z (the direction the phone
    /// faced when the session started), +90 = world +X (to the right of that).
    public static func azimuthDegrees(_ d: SIMD3<Float>) -> Float {
        let deg = atan2(d.x, -d.z) * 180 / .pi
        return normalizeDegrees(deg)
    }

    /// Angle above the horizon in degrees, [−90, 90]: +90 straight up (ceiling).
    public static func elevationDegrees(_ d: SIMD3<Float>) -> Float {
        let n = simd_normalize(d)
        return asin(max(-1, min(1, n.y))) * 180 / .pi
    }

    /// Wraps an angle into (−180, 180].
    public static func normalizeDegrees(_ a: Float) -> Float {
        var x = fmod(a, 360)
        if x <= -180 { x += 360 }
        if x > 180 { x -= 360 }
        return x
    }
}

/// How the phone was held for a shot, in `UIInterfaceOrientation` naming.
/// Pixels are never rotated: the stored image is always in the sensor's landscape
/// orientation (EXIF orientation 1), so this is informational, for viewing.
public enum HeldOrientation: String, Codable, Equatable {
    case portrait
    case portraitUpsideDown
    case landscapeLeft
    case landscapeRight
    /// Camera pointing nearly straight up or down; the roll is not meaningful.
    case nearVertical

    /// Derives the orientation from where world-up falls in the image plane.
    /// - Returns: the orientation and the image roll in degrees (0 = landscape right,
    ///   i.e. world-up along camera +Y; +90 = portrait, world-up along camera −X).
    public static func from(cameraToWorld c2w: simd_float4x4) -> (HeldOrientation, Float) {
        let pose = CameraPose(transform: c2w, timestamp: 0)
        let upInCamera = pose.rotation.transpose * SIMD3<Float>(0, 1, 0)
        let planar = SIMD2(upInCamera.x, upInCamera.y)
        // Roll: angle of world-up in the image plane, measured from camera +Y toward −X.
        let roll = atan2(-planar.x, planar.y) * 180 / .pi
        if simd_length(planar) < 0.35 { return (.nearVertical, roll) }
        let o: HeldOrientation
        switch roll {
        case -45..<45: o = .landscapeRight
        case 45..<135: o = .portrait
        case -135 ..< -45: o = .portraitUpsideDown
        default: o = .landscapeLeft
        }
        return (o, roll)
    }
}
