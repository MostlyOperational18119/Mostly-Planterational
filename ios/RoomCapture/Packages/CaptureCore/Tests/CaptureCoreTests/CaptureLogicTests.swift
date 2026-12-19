import XCTest
import simd
@testable import CaptureCore

final class ShotTriggerTests: XCTestCase {
    func evaluate(_ t: ShotTrigger, _ p: CameraPose, tracking: Bool = true, paused: Bool = false,
                  busy: Bool = false, blur: Float = 0) -> TriggerDecision {
        t.evaluate(pose: p, trackingNormal: tracking, paused: paused, busy: busy, predictedBlurPixels: blur)
    }

    func testFirstShotThenThresholds() {
        var t = ShotTrigger()
        XCTAssertEqual(evaluate(t, makePose(t: 0)), .capture(.firstShot))
        t.recordShot(makePose(t: 0))
        XCTAssertEqual(evaluate(t, makePose(position: [0.1, 0, 0], t: 1)), .wait(.notEnoughChange))
        XCTAssertEqual(evaluate(t, makePose(position: [0.3, 0, 0], t: 1)), .capture(.moved))
        XCTAssertEqual(evaluate(t, makePose(yaw: deg(8), t: 1)), .wait(.notEnoughChange))
        XCTAssertEqual(evaluate(t, makePose(yaw: deg(13), t: 1)), .capture(.rotated))
        XCTAssertEqual(evaluate(t, makePose(pitch: deg(13), t: 1)), .capture(.rotated))
    }

    func testGates() {
        var t = ShotTrigger()
        t.recordShot(makePose(t: 0))
        let far = makePose(position: [1, 0, 0], t: 2)
        XCTAssertEqual(evaluate(t, far, paused: true), .wait(.paused))
        XCTAssertEqual(evaluate(t, far, tracking: false), .wait(.trackingLimited))
        XCTAssertEqual(evaluate(t, far, busy: true), .wait(.saving))
        XCTAssertEqual(evaluate(t, far, blur: 10), .wait(.tooMuchMotion))
        XCTAssertEqual(evaluate(t, makePose(position: [1, 0, 0], t: 0.3)), .wait(.tooSoon))
        XCTAssertTrue(evaluate(t, far).shouldCapture)
    }

    func testParallaxTracker() {
        var p = ParallaxTracker(stepMeters: 0.5)
        for _ in 0..<5 { p.recordShot(at: [0.1, 0, 0]) }
        XCTAssertEqual(p.shotsSinceStep, 5)
        p.recordShot(at: [1, 0, 0])
        XCTAssertEqual(p.shotsSinceStep, 1)
    }
}

final class MotionTests: XCTestCase {
    func testSpeedsFromPoses() {
        var m = MotionEstimator(smoothing: 1)
        m.update(makePose(t: 0))
        m.update(makePose(yaw: deg(3), position: [0.02, 0, 0], t: 1.0 / 60))
        XCTAssertEqual(m.linearSpeed, 1.2, accuracy: 1e-3)
        XCTAssertEqual(m.angularSpeed * 180 / .pi, 180, accuracy: 0.1)
    }

    func testGapsAreIgnored() {
        var m = MotionEstimator(smoothing: 1)
        m.update(makePose(t: 0))
        m.update(makePose(position: [5, 0, 0], t: 3))  // after an interruption
        XCTAssertEqual(m.linearSpeed, 0)
    }

    func testPredictedBlur() {
        // 30°/s pan, 1/60 s exposure, f = 1450 px → 0.5236 × 1450 / 60 ≈ 12.7 px.
        let b = MotionEstimator.predictedBlurPixels(angularSpeed: deg(30), linearSpeed: 0,
                                                    exposureSeconds: 1.0 / 60, focalPixels: 1450)
        XCTAssertEqual(b, 12.65, accuracy: 0.05)
        let t = MotionEstimator.predictedBlurPixels(angularSpeed: 0, linearSpeed: 0.5,
                                                    exposureSeconds: 0.01, focalPixels: 1000, sceneDepthMeters: 2.5)
        XCTAssertEqual(t, 2, accuracy: 1e-4)
        XCTAssertEqual(MotionQuality.classify(predictedBlurPixels: 1, limit: 3), .good)
        XCTAssertEqual(MotionQuality.classify(predictedBlurPixels: 2, limit: 3), .fair)
        XCTAssertEqual(MotionQuality.classify(predictedBlurPixels: 4, limit: 3), .poor)
    }

    func testSharpness() {
        let w = 64, h = 48
        func variance(_ f: (Int, Int) -> UInt8) -> Double {
            var buf = [UInt8](repeating: 0, count: w * h)
            for y in 0..<h { for x in 0..<w { buf[y * w + x] = f(x, y) } }
            return buf.withUnsafeBytes { Sharpness.laplacianVariance(luma: $0, width: w, height: h, bytesPerRow: w, step: 3) }
        }
        XCTAssertEqual(variance { _, _ in 128 }, 0)
        let crisp = variance { x, y in (x + y) % 2 == 0 ? 255 : 0 }
        let soft = variance { x, _ in UInt8(128 + 60 * sin(Double(x) / 6)) }
        XCTAssertGreaterThan(crisp, 1000 * max(soft, 1))
    }

    func testSharpnessTracker() {
        var s = SharpnessTracker(capacity: 20, minimumSamples: 5)
        for _ in 0..<4 { s.add(100) }
        XCTAssertNil(s.relativeScore)
        s.add(100)
        XCTAssertEqual(s.relativeScore ?? 0, 1, accuracy: 1e-9)
        s.add(30)
        XCTAssertEqual(s.relativeScore ?? 0, 0.3, accuracy: 1e-9)
    }
}

final class CoverageTests: XCTestCase {
    func testBinsAndBands() {
        XCTAssertEqual(CoverageMap.azimuthBin(forAzimuth: 0), 0)
        XCTAssertEqual(CoverageMap.azimuthBin(forAzimuth: 14), 0)
        XCTAssertEqual(CoverageMap.azimuthBin(forAzimuth: -14), 0)
        XCTAssertEqual(CoverageMap.azimuthBin(forAzimuth: 16), 1)
        XCTAssertEqual(CoverageMap.azimuthBin(forAzimuth: -16), 11)
        XCTAssertEqual(CoverageMap.azimuthBin(forAzimuth: 180), 6)
        XCTAssertEqual(CoverageMap.band(forElevation: 0), .horizon)
        XCTAssertEqual(CoverageMap.band(forElevation: 60), .ceiling)
        XCTAssertEqual(CoverageMap.band(forElevation: 90), .ceiling)
        XCTAssertEqual(CoverageMap.band(forElevation: -90), .floor)
        XCTAssertEqual(CoverageMap.band(forElevation: -30), .lookingDown)
    }

    func testAddAndGaps() {
        var c = CoverageMap()
        XCTAssertEqual(c.largestGap(in: .horizon)?.length, 12)
        // Headings 0…150 covered (bins 0…5), turning right.
        for a in stride(from: Float(0), through: 150, by: 30) { c.add(makePose(yaw: deg(-a))) }
        XCTAssertEqual(c.coverage(of: .horizon), 0.5)
        let gap = c.largestGap(in: .horizon)!
        XCTAssertEqual(gap.start, 6)
        XCTAssertEqual(gap.length, 6)
        XCTAssertEqual(CoverageMap.centerAzimuth(start: gap.start, length: gap.length), 255, accuracy: 1e-3)
        XCTAssertEqual(c.coverage(of: .ceiling), 0)
        c.add(makePose(pitch: deg(70)))
        XCTAssertEqual(c.count(.ceiling, 0), 1)
    }

    func testGapWrapsAround() {
        var c = CoverageMap()
        for bin in 3...8 { c.add(makePose(yaw: deg(-Float(bin) * 30))) }
        let gap = c.largestGap(in: .horizon)!
        XCTAssertEqual(gap.start, 9)
        XCTAssertEqual(gap.length, 6)
    }

    func testDistinctPositions() {
        var c = CoverageMap()
        c.add(makePose(position: [0.1, 0, 0.1]))
        c.add(makePose(position: [0.2, 1, 0.2]))  // same floor cell, different height
        c.add(makePose(position: [1.1, 0, 0.1]))
        XCTAssertEqual(c.distinctPositions, 2)
    }
}

final class GuidanceTests: XCTestCase {
    func testTrackingProblemsComeFirst() {
        let m = GuidanceEngine.message(for: GuidanceInput(tracking: .excessiveMotion, motion: .poor, storageLow: true))
        XCTAssertEqual(m.severity, .critical)
        XCTAssertTrue(m.text.contains("Slow down"))
    }

    func testTurningInPlace() {
        let m = GuidanceEngine.message(for: GuidanceInput(tracking: .normal, shotsSinceStep: 12))
        XCTAssertTrue(m.text.contains("sideways"))
    }

    func testPointsAtHorizonGap() {
        var c = CoverageMap()
        for a in stride(from: Float(0), through: 150, by: 15) { c.add(makePose(yaw: deg(-a), position: [Float(a) / 30, 0, 0])) }
        // Facing heading 150; the gap is centred on 255 → turn right ~105°.
        let m = GuidanceEngine.message(for: GuidanceInput(tracking: .normal, coverage: c,
                                                          currentForward: makePose(yaw: deg(-150)).forward))
        XCTAssertTrue(m.text.contains("right"), m.text)
        XCTAssertTrue(m.text.contains("105"), m.text)
    }

    func testAsksForCeilingOnceWallsAreDone() {
        var c = CoverageMap()
        for bin in 0..<12 { c.add(makePose(yaw: deg(-Float(bin) * 30), position: [Float(bin), 0, 0])) }
        let m = GuidanceEngine.message(for: GuidanceInput(tracking: .normal, coverage: c, currentForward: [0, 0, -1]))
        XCTAssertTrue(m.text.lowercased().contains("tilt up") || m.text.contains("ceiling"), m.text)
    }

    func testTurnHint() {
        XCTAssertTrue(GuidanceEngine.turnHint(to: -90, from: [0, 0, -1], what: "x").contains("left"))
        XCTAssertTrue(GuidanceEngine.turnHint(to: 5, from: [0, 0, -1], what: "x").contains("ahead"))
        XCTAssertTrue(GuidanceEngine.turnHint(to: 180, from: [0, 0, -1], what: "x").contains("behind"))
    }
}
