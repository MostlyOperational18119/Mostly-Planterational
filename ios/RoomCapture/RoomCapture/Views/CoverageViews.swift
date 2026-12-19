import CaptureCore
import SwiftUI
import simd

extension CoverageMap.Band {
    var color: Color {
        switch self {
        case .floor: return .indigo
        case .lookingDown: return .blue
        case .horizon: return .green
        case .lookingUp: return .orange
        case .ceiling: return .pink
        }
    }
}

/// Top-down map of where each shot was taken and which way it pointed. Screen up is
/// the direction the phone faced when the session started. Colour = elevation band.
struct TopDownMapView: View {
    let shots: [CoverageMap.Shot]
    let current: CameraPose?

    var body: some View {
        Canvas { ctx, size in
            var xs = shots.map(\.position.x), zs = shots.map(\.position.z)
            if let c = current { xs.append(c.position.x); zs.append(c.position.z) }
            let minX = xs.min() ?? 0, maxX = xs.max() ?? 0, minZ = zs.min() ?? 0, maxZ = zs.max() ?? 0
            let span = max(max(maxX - minX, maxZ - minZ), 2) * 1.25
            let cx = (minX + maxX) / 2, cz = (minZ + maxZ) / 2
            let scale = CGFloat(min(size.width, size.height)) / CGFloat(span)
            func pt(_ x: Float, _ z: Float) -> CGPoint {
                CGPoint(x: size.width / 2 + CGFloat(x - cx) * scale, y: size.height / 2 + CGFloat(z - cz) * scale)
            }

            // 1 m grid.
            var grid = Path()
            let half = span / 2
            for g in stride(from: floor(cx - half), through: cx + half, by: 1) {
                grid.move(to: pt(g, cz - half)); grid.addLine(to: pt(g, cz + half))
            }
            for g in stride(from: floor(cz - half), through: cz + half, by: 1) {
                grid.move(to: pt(cx - half, g)); grid.addLine(to: pt(cx + half, g))
            }
            ctx.stroke(grid, with: .color(.white.opacity(0.12)), lineWidth: 0.5)

            for s in shots {
                let p = pt(s.position.x, s.position.z)
                let dir = SIMD2(s.forward.x, s.forward.z)
                let len = simd_length(dir)
                let color = CoverageMap.band(forElevation: s.elevation).color
                if len > 0.2 {
                    let d = dir / len * 9
                    var tick = Path()
                    tick.move(to: p)
                    tick.addLine(to: CGPoint(x: p.x + CGFloat(d.x), y: p.y + CGFloat(d.y)))
                    ctx.stroke(tick, with: .color(color.opacity(0.9)), lineWidth: 1.2)
                }
                let r: CGFloat = s.manual ? 3 : 2.2
                ctx.fill(Path(ellipseIn: CGRect(x: p.x - r, y: p.y - r, width: 2 * r, height: 2 * r)), with: .color(color))
            }

            if let c = current {
                let p = pt(c.position.x, c.position.z)
                let f = c.forward
                let angle = atan2(CGFloat(f.x), CGFloat(-f.z))  // 0 = screen up
                var tri = Path()
                tri.move(to: CGPoint(x: 0, y: -9))
                tri.addLine(to: CGPoint(x: 6, y: 6))
                tri.addLine(to: CGPoint(x: -6, y: 6))
                tri.closeSubpath()
                let t = CGAffineTransform(translationX: p.x, y: p.y).rotated(by: angle)
                ctx.fill(tri.applying(t), with: .color(.white))
                ctx.stroke(tri.applying(t), with: .color(.black.opacity(0.6)), lineWidth: 1)
            }
        }
        .overlay(alignment: .bottomLeading) {
            Text("top view · 1 m grid").font(.system(size: 9)).foregroundStyle(.white.opacity(0.6)).padding(4)
        }
    }
}

/// Which viewing directions have shots, seen as a dome around you: the centre is
/// straight up (ceiling), the outer ring is the floor, and the top of the dial is the
/// way you face now — so a gap on the left means "turn left". Red-outlined cells have
/// no shots yet (an estimate from camera directions only).
struct DirectionCoverageView: View {
    let map: CoverageMap
    let current: CameraPose?

    var body: some View {
        Canvas { ctx, size in
            let center = CGPoint(x: size.width / 2, y: size.height / 2)
            let rMax = min(size.width, size.height) / 2 - 2
            let bands = CoverageMap.Band.allCases.count
            let ring = rMax / CGFloat(bands)
            let heading = current.map { PoseMath.azimuthDegrees($0.forward) } ?? 0
            let width = Double(CoverageMap.binWidthDegrees)

            for band in CoverageMap.Band.allCases {
                // Ceiling innermost, floor outermost.
                let outer = CGFloat(bands - band.rawValue) * ring
                let inner = outer - ring
                for bin in 0..<CoverageMap.azimuthBins {
                    let az = Double(CoverageMap.azimuthCenter(ofBin: bin)) - Double(heading)
                    let start = Angle.degrees(-90 + az - width / 2 + 1)
                    let end = Angle.degrees(-90 + az + width / 2 - 1)
                    var cell = Path()
                    cell.addArc(center: center, radius: outer - 1, startAngle: start, endAngle: end, clockwise: false)
                    cell.addArc(center: center, radius: max(inner + 1, 0.5), startAngle: end, endAngle: start, clockwise: true)
                    cell.closeSubpath()
                    let n = map.count(band, bin)
                    if n == 0 {
                        ctx.fill(cell, with: .color(.red.opacity(0.12)))
                        ctx.stroke(cell, with: .color(.red.opacity(0.45)), lineWidth: 0.6)
                    } else {
                        ctx.fill(cell, with: .color(band.color.opacity(min(0.35 + 0.2 * Double(n), 0.95))))
                    }
                }
            }

            // Facing marker and current elevation.
            var mark = Path()
            mark.move(to: CGPoint(x: center.x, y: center.y - rMax - 1))
            mark.addLine(to: CGPoint(x: center.x - 5, y: center.y - rMax + 7))
            mark.addLine(to: CGPoint(x: center.x + 5, y: center.y - rMax + 7))
            mark.closeSubpath()
            ctx.fill(mark, with: .color(.white))
            if let c = current {
                let el = CGFloat(PoseMath.elevationDegrees(c.forward))
                let r = (90 - el) / 180 * rMax
                let p = CGPoint(x: center.x, y: center.y - r)
                ctx.fill(Path(ellipseIn: CGRect(x: p.x - 4, y: p.y - 4, width: 8, height: 8)), with: .color(.white))
                ctx.stroke(Path(ellipseIn: CGRect(x: p.x - 4, y: p.y - 4, width: 8, height: 8)), with: .color(.black), lineWidth: 1)
            }
        }
        .accessibilityLabel("Direction coverage: \(Int(map.coverage(of: .horizon) * 100))% of walls, \(Int(map.coverage(of: .ceiling) * 100))% of ceiling directions")
    }
}

struct CoveragePanel: View {
    let snapshot: CoverageSnapshot

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            HStack(spacing: 8) {
                DirectionCoverageView(map: snapshot.map, current: snapshot.current)
                    .frame(width: 118, height: 118)
                TopDownMapView(shots: snapshot.map.shots, current: snapshot.current)
                    .frame(width: 118, height: 118)
                    .background(Color.black.opacity(0.25), in: RoundedRectangle(cornerRadius: 8))
            }
            HStack(spacing: 10) {
                ForEach([CoverageMap.Band.ceiling, .lookingUp, .horizon, .lookingDown], id: \.self) { b in
                    HStack(spacing: 3) {
                        Circle().fill(b.color).frame(width: 6, height: 6)
                        Text("\(b.label) \(Int(snapshot.map.coverage(of: b) * 100))%")
                    }
                }
            }
            .font(.system(size: 10, weight: .medium).monospacedDigit())
            .foregroundStyle(.white.opacity(0.85))
            Text("Estimated from camera directions only")
                .font(.system(size: 9)).foregroundStyle(.white.opacity(0.55))
        }
        .padding(10)
        .background(.ultraThinMaterial, in: RoundedRectangle(cornerRadius: 14))
        .environment(\.colorScheme, .dark)
    }
}
