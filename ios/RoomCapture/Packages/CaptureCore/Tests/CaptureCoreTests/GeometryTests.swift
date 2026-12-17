import XCTest
import simd
@testable import CaptureCore

/// Camera-to-world for a camera at `position`, rotated by `yaw` (about world +Y, CCW seen
/// from above, so positive yaw turns left) then `pitch` (about camera +X, positive tilts up).
func makePose(yaw: Float = 0, pitch: Float = 0, roll: Float = 0, position: SIMD3<Float> = .zero,
          t: TimeInterval = 0) -> CameraPose {
    let q = simd_quatf(angle: yaw, axis: [0, 1, 0])
        * simd_quatf(angle: pitch, axis: [1, 0, 0])
        * simd_quatf(angle: roll, axis: [0, 0, 1])
    var m = simd_float4x4(q)
    m.columns.3 = SIMD4(position, 1)
    return CameraPose(transform: m, timestamp: t)
}

func deg(_ d: Float) -> Float { d * .pi / 180 }

final class GeometryTests: XCTestCase {
    func testForwardIsMinusZ() {
        XCTAssertEqual(makePose().forward, SIMD3(0, 0, -1))
    }

    func testAzimuthAndElevation() {
        // Turning right (negative yaw) by 90° faces world +X → azimuth +90.
        XCTAssertEqual(PoseMath.azimuthDegrees(makePose(yaw: deg(-90)).forward), 90, accuracy: 1e-3)
        XCTAssertEqual(PoseMath.azimuthDegrees(makePose(yaw: deg(90)).forward), -90, accuracy: 1e-3)
        XCTAssertEqual(PoseMath.elevationDegrees(makePose(pitch: deg(60)).forward), 60, accuracy: 1e-3)
        XCTAssertEqual(PoseMath.elevationDegrees(makePose(pitch: deg(-30)).forward), -30, accuracy: 1e-3)
    }

    func testRotationAngleIsAccurateForSmallAndLargeAngles() {
        let a = makePose().rotation
        XCTAssertEqual(PoseMath.rotationAngle(from: a, to: makePose(yaw: deg(0.2)).rotation) * 180 / .pi, 0.2, accuracy: 1e-3)
        XCTAssertEqual(PoseMath.rotationAngle(from: a, to: makePose(pitch: deg(37)).rotation) * 180 / .pi, 37, accuracy: 1e-3)
        XCTAssertEqual(PoseMath.rotationAngle(from: a, to: makePose(yaw: deg(179)).rotation) * 180 / .pi, 179, accuracy: 1e-2)
    }

    func testNormalizeDegrees() {
        XCTAssertEqual(PoseMath.normalizeDegrees(190), -170)
        XCTAssertEqual(PoseMath.normalizeDegrees(-180), 180)
        XCTAssertEqual(PoseMath.normalizeDegrees(720), 0)
    }

    func testHeldOrientation() {
        // Sensor-native pose = landscape right.
        XCTAssertEqual(HeldOrientation.from(cameraToWorld: makePose().transform).0, .landscapeRight)
        // Phone upright in portrait: camera rolled so world-up is camera −X.
        let portrait = makePose(roll: deg(-90))
        let (o, r) = HeldOrientation.from(cameraToWorld: portrait.transform)
        XCTAssertEqual(o, .portrait)
        XCTAssertEqual(r, 90, accuracy: 1e-3)
        XCTAssertEqual(HeldOrientation.from(cameraToWorld: makePose(roll: deg(90)).transform).0, .portraitUpsideDown)
        XCTAssertEqual(HeldOrientation.from(cameraToWorld: makePose(roll: deg(180)).transform).0, .landscapeLeft)
        XCTAssertEqual(HeldOrientation.from(cameraToWorld: makePose(pitch: deg(85)).transform).0, .nearVertical)
        // Portrait, tilted up 60° toward a high ceiling: still portrait.
        XCTAssertEqual(HeldOrientation.from(cameraToWorld: makePose(pitch: deg(60), roll: deg(-90)).transform).0, .portrait)
    }
}

final class ConventionTests: XCTestCase {
    func testOpenCVFlipAtIdentity() {
        let c2w = CoordinateConventions.openCVCameraToWorld(arkit: matrix_identity_double4x4)
        // OpenCV camera looks +Z_cam, which must still map to world −Z.
        let lookCV = c2w * SIMD4<Double>(0, 0, 1, 0)
        XCTAssertEqual(lookCV.z, -1, accuracy: 1e-12)
        let downCV = c2w * SIMD4<Double>(0, 1, 0, 0)
        XCTAssertEqual(downCV.y, -1, accuracy: 1e-12)
    }

    func testWorldToCameraIsInverse() {
        let p = CoordinateConventions.double(makePose(yaw: deg(30), pitch: deg(20), position: [1, 2, 3]).transform)
        let w2c = CoordinateConventions.openCVWorldToCamera(arkit: p)
        let product = w2c * CoordinateConventions.openCVCameraToWorld(arkit: p)
        for c in 0..<4 { for r in 0..<4 { XCTAssertEqual(product[c][r], c == r ? 1 : 0, accuracy: 1e-6) } }
        // The camera centre maps to the camera origin.
        let centre = w2c * SIMD4<Double>(1, 2, 3, 1)
        XCTAssertEqual(simd_length(SIMD3(centre.x, centre.y, centre.z)), 0, accuracy: 1e-6)
    }

    func testQuaternionMatchesSimd() {
        for (yaw, pitch, roll) in [(0, 0, 0), (30, 10, 5), (170, -80, 20), (-120, 45, 179)] as [(Float, Float, Float)] {
            let r = CoordinateConventions.rotation(CoordinateConventions.double(
                makePose(yaw: deg(yaw), pitch: deg(pitch), roll: deg(roll)).transform))
            let q = CoordinateConventions.quaternionWXYZ(r)
            XCTAssertGreaterThanOrEqual(q.w, 0)
            let back = simd_double3x3(simd_quatd(ix: q.x, iy: q.y, iz: q.z, r: q.w))
            for c in 0..<3 { for row in 0..<3 { XCTAssertEqual(back[c][row], r[c][row], accuracy: 1e-6) } }
        }
    }

    func testRowMajorRoundTrip() {
        let m = CoordinateConventions.double(makePose(yaw: 0.3, position: [4, 5, 6]).transform)
        let v = CoordinateConventions.rowMajor(m)
        XCTAssertEqual(v[3], 4, accuracy: 1e-6)   // row 0, col 3 = tx
        XCTAssertEqual(v[11], 6, accuracy: 1e-6)  // row 2, col 3 = tz
        XCTAssertEqual(v[15], 1)
        XCTAssertEqual(CoordinateConventions.fromRowMajor(v), m)
    }

    func testIntrinsicsFromARKitAndScaling() {
        // ARKit's matrix is column-major: cx, cy live in column 2.
        let k = simd_float3x3(columns: ([1450, 0, 0], [0, 1451, 0], [962, 718, 1]))
        let i = CameraIntrinsics(arkit: k, width: 1920, height: 1440)
        XCTAssertEqual(i.fx, 1450); XCTAssertEqual(i.fy, 1451)
        XCTAssertEqual(i.cx, 962); XCTAssertEqual(i.cy, 718)
        let s = i.scaled(toWidth: 3840, height: 2880)
        XCTAssertEqual(s.fx, 2900); XCTAssertEqual(s.cx, 1924); XCTAssertEqual(s.cy, 1436)
        XCTAssertEqual(s.horizontalFOVDegrees, i.horizontalFOVDegrees, accuracy: 1e-9)
        XCTAssertEqual(i.scaled(toWidth: 1920, height: 1440), i)
    }
}
