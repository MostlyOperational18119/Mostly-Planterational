import Foundation
import simd

/// Conversions between ARKit's pose convention and the ones desktop tools expect.
/// All export math is in `Double`.
public enum CoordinateConventions {
    /// Converts an ARKit `simd_float4x4` to double precision.
    public static func double(_ m: simd_float4x4) -> simd_double4x4 {
        simd_double4x4(columns: (
            SIMD4<Double>(m.columns.0), SIMD4<Double>(m.columns.1),
            SIMD4<Double>(m.columns.2), SIMD4<Double>(m.columns.3)
        ))
    }

    /// Flips camera Y and Z: OpenGL/ARKit camera (x right, y up, looks −z) ↔ OpenCV/COLMAP
    /// camera (x right, y down, looks +z). It is its own inverse.
    public static let flipYZ = simd_double4x4(diagonal: SIMD4(1, -1, -1, 1))

    /// Camera-to-world in OpenCV camera convention, same world frame as ARKit.
    public static func openCVCameraToWorld(arkit c2w: simd_double4x4) -> simd_double4x4 {
        c2w * flipYZ
    }

    /// World-to-camera in OpenCV camera convention (what COLMAP's images.txt stores).
    public static func openCVWorldToCamera(arkit c2w: simd_double4x4) -> simd_double4x4 {
        rigidInverse(openCVCameraToWorld(arkit: c2w))
    }

    /// Inverse of a rotation + translation matrix: [Rᵀ | −Rᵀt].
    public static func rigidInverse(_ m: simd_double4x4) -> simd_double4x4 {
        let r = rotation(m)
        let t = SIMD3(m.columns.3.x, m.columns.3.y, m.columns.3.z)
        let rt = r.transpose
        let ti = -(rt * t)
        return simd_double4x4(columns: (
            SIMD4(rt.columns.0, 0), SIMD4(rt.columns.1, 0), SIMD4(rt.columns.2, 0), SIMD4(ti, 1)
        ))
    }

    public static func rotation(_ m: simd_double4x4) -> simd_double3x3 {
        simd_double3x3(columns: (
            SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
            SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
            SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z)
        ))
    }

    /// The 16 entries in row-major order (row 0 first), as written to JSON.
    public static func rowMajor(_ m: simd_double4x4) -> [Double] {
        (0..<4).flatMap { row in (0..<4).map { col in m[col][row] } }
    }

    /// 4 rows of 4, as Nerfstudio's `transform_matrix` expects.
    public static func rows(_ m: simd_double4x4) -> [[Double]] {
        (0..<4).map { row in (0..<4).map { col in m[col][row] } }
    }

    /// Builds a matrix from 16 row-major entries.
    public static func fromRowMajor(_ v: [Double]) -> simd_double4x4 {
        precondition(v.count == 16)
        var m = simd_double4x4()
        for row in 0..<4 { for col in 0..<4 { m[col][row] = v[row * 4 + col] } }
        return m
    }

    /// Hamilton unit quaternion (w, x, y, z) of a rotation matrix, with w ≥ 0
    /// (COLMAP's QW QX QY QZ). Shepperd's method.
    public static func quaternionWXYZ(_ r: simd_double3x3) -> (w: Double, x: Double, y: Double, z: Double) {
        func e(_ row: Int, _ col: Int) -> Double { r[col][row] }
        let trace = e(0, 0) + e(1, 1) + e(2, 2)
        var w, x, y, z: Double
        if trace > 0 {
            let s = (trace + 1).squareRoot() * 2
            w = 0.25 * s
            x = (e(2, 1) - e(1, 2)) / s
            y = (e(0, 2) - e(2, 0)) / s
            z = (e(1, 0) - e(0, 1)) / s
        } else if e(0, 0) > e(1, 1) && e(0, 0) > e(2, 2) {
            let s = (1 + e(0, 0) - e(1, 1) - e(2, 2)).squareRoot() * 2
            w = (e(2, 1) - e(1, 2)) / s
            x = 0.25 * s
            y = (e(0, 1) + e(1, 0)) / s
            z = (e(0, 2) + e(2, 0)) / s
        } else if e(1, 1) > e(2, 2) {
            let s = (1 + e(1, 1) - e(0, 0) - e(2, 2)).squareRoot() * 2
            w = (e(0, 2) - e(2, 0)) / s
            x = (e(0, 1) + e(1, 0)) / s
            y = 0.25 * s
            z = (e(1, 2) + e(2, 1)) / s
        } else {
            let s = (1 + e(2, 2) - e(0, 0) - e(1, 1)).squareRoot() * 2
            w = (e(1, 0) - e(0, 1)) / s
            x = (e(0, 2) + e(2, 0)) / s
            y = (e(1, 2) + e(2, 1)) / s
            z = 0.25 * s
        }
        let n = (w * w + x * x + y * y + z * z).squareRoot()
        w /= n; x /= n; y /= n; z /= n
        if w < 0 { w = -w; x = -x; y = -y; z = -z }
        return (w, x, y, z)
    }
}

/// Pinhole intrinsics in pixels of a specific image resolution.
/// The principal point is in ARKit's convention, origin at the image's top-left; scaling
/// multiplies it directly (no half-pixel adjustment, an error of at most 0.5 px).
public struct CameraIntrinsics: Codable, Equatable {
    public var fx: Double
    public var fy: Double
    public var cx: Double
    public var cy: Double
    public var width: Int
    public var height: Int

    public init(fx: Double, fy: Double, cx: Double, cy: Double, width: Int, height: Int) {
        self.fx = fx; self.fy = fy; self.cx = cx; self.cy = cy
        self.width = width; self.height = height
    }

    /// From `ARCamera.intrinsics` (column-major: [0][0] = fx, [1][1] = fy, [2][0] = cx,
    /// [2][1] = cy), valid for `ARCamera.imageResolution`.
    public init(arkit k: simd_float3x3, width: Int, height: Int) {
        self.init(fx: Double(k[0][0]), fy: Double(k[1][1]),
                  cx: Double(k[2][0]), cy: Double(k[2][1]),
                  width: width, height: height)
    }

    /// The same camera described for an image resized to `w × h` (no crop).
    public func scaled(toWidth w: Int, height h: Int) -> CameraIntrinsics {
        guard w != width || h != height else { return self }
        let sx = Double(w) / Double(width)
        let sy = Double(h) / Double(height)
        return CameraIntrinsics(fx: fx * sx, fy: fy * sy, cx: cx * sx, cy: cy * sy, width: w, height: h)
    }

    public var horizontalFOVDegrees: Double { 2 * atan(Double(width) / (2 * fx)) * 180 / .pi }
    public var verticalFOVDegrees: Double { 2 * atan(Double(height) / (2 * fy)) * 180 / .pi }
}
