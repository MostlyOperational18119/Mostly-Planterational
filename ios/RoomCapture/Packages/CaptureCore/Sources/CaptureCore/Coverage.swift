import Foundation
import simd

/// A rough, camera-only estimate of what has been photographed: which viewing directions
/// (heading × elevation) have shots, and where the shots were taken from. It knows
/// nothing about the room's geometry, so "missed" means "no camera pointed that way",
/// not "this surface is unseen".
public struct CoverageMap: Equatable {
    public enum Band: Int, CaseIterable, Codable {
        case floor = 0, lookingDown, horizon, lookingUp, ceiling

        public var label: String {
            switch self {
            case .floor: return "Floor"
            case .lookingDown: return "Low"
            case .horizon: return "Walls"
            case .lookingUp: return "High"
            case .ceiling: return "Ceiling"
            }
        }
    }

    /// Band edges in degrees of elevation; band i spans [edges[i], edges[i+1]).
    public static let bandEdges: [Float] = [-90, -50, -20, 20, 50, 90.0001]
    public static let azimuthBins = 12
    public static var binWidthDegrees: Float { 360 / Float(azimuthBins) }

    public struct Shot: Equatable {
        public var position: SIMD3<Float>
        public var forward: SIMD3<Float>
        public var azimuth: Float
        public var elevation: Float
        public var manual: Bool
    }

    public private(set) var counts: [Int] = Array(repeating: 0, count: Band.allCases.count * azimuthBins)
    public private(set) var shots: [Shot] = []
    public var positionCellMeters: Float = 0.5
    public private(set) var positionCells: [SIMD2<Int32>: Int] = [:]

    public init() {}

    public static func band(forElevation e: Float) -> Band {
        for i in 0..<(bandEdges.count - 1) where e >= bandEdges[i] && e < bandEdges[i + 1] {
            return Band(rawValue: i)!
        }
        return e < 0 ? .floor : .ceiling
    }

    /// Bin 0 is centred on heading 0 (the session's initial facing).
    public static func azimuthBin(forAzimuth a: Float) -> Int {
        let shifted = PoseMath.normalizeDegrees(a) + binWidthDegrees / 2
        var b = Int(floor(shifted / binWidthDegrees)) % azimuthBins
        if b < 0 { b += azimuthBins }
        return b
    }

    public static func azimuthCenter(ofBin b: Int) -> Float {
        PoseMath.normalizeDegrees(Float(b) * binWidthDegrees)
    }

    public mutating func add(_ pose: CameraPose, manual: Bool = false) {
        let f = pose.forward
        let az = PoseMath.azimuthDegrees(f)
        let el = PoseMath.elevationDegrees(f)
        counts[index(Self.band(forElevation: el), Self.azimuthBin(forAzimuth: az))] += 1
        shots.append(Shot(position: pose.position, forward: f, azimuth: az, elevation: el, manual: manual))
        let p = pose.position
        let key = SIMD2(Int32(floor(p.x / positionCellMeters)), Int32(floor(p.z / positionCellMeters)))
        positionCells[key, default: 0] += 1
    }

    public mutating func reset() { self = CoverageMap() }

    public var totalShots: Int { shots.count }

    public func count(_ band: Band, _ bin: Int) -> Int { counts[index(band, bin)] }

    /// Fraction of headings in the band with at least one shot.
    public func coverage(of band: Band) -> Double {
        let covered = (0..<Self.azimuthBins).filter { count(band, $0) > 0 }.count
        return Double(covered) / Double(Self.azimuthBins)
    }

    /// Longest run of empty headings in a band (wrapping around), or nil if none empty.
    public func largestGap(in band: Band) -> (start: Int, length: Int)? {
        let n = Self.azimuthBins
        let empty = (0..<n).map { count(band, $0) == 0 }
        if empty.allSatisfy({ $0 }) { return (0, n) }
        var best: (Int, Int)?
        // Start just after an occupied bin so wrapping runs are counted once.
        guard let firstFull = empty.firstIndex(of: false) else { return nil }
        var runStart = -1
        var runLength = 0
        for k in 1...n {
            let i = (firstFull + k) % n
            if empty[i] {
                if runLength == 0 { runStart = i }
                runLength += 1
                if best == nil || runLength > best!.1 { best = (runStart, runLength) }
            } else {
                runLength = 0
            }
        }
        return best.map { (start: $0.0, length: $0.1) }
    }

    /// Centre heading of a run of bins.
    public static func centerAzimuth(start: Int, length: Int) -> Float {
        azimuthCenter(ofBin: start) + Float(length - 1) * binWidthDegrees / 2
    }

    /// Distinct 0.5 m floor cells shots were taken from: a parallax / walking proxy.
    public var distinctPositions: Int { positionCells.count }

    private func index(_ band: Band, _ bin: Int) -> Int { band.rawValue * Self.azimuthBins + bin }
}
