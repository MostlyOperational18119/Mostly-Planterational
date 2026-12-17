// Renders the 1024×1024 app icon: swift scripts/make_icon.swift <out.png>
import AppKit
let size = 1024
let out = CommandLine.arguments.count > 1 ? CommandLine.arguments[1] : "AppIcon.png"
let cs = CGColorSpace(name: CGColorSpace.sRGB)!
let ctx = CGContext(data: nil, width: size, height: size, bitsPerComponent: 8, bytesPerRow: 0,
                    space: cs, bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue)!
let s = CGFloat(size)
let grad = CGGradient(colorsSpace: cs, colors: [CGColor(red: 0.04, green: 0.30, blue: 0.42, alpha: 1),
                                                CGColor(red: 0.05, green: 0.55, blue: 0.52, alpha: 1)] as CFArray,
                      locations: [0, 1])!
ctx.drawLinearGradient(grad, start: .zero, end: CGPoint(x: s, y: s), options: [])
// A room in perspective: floor, back wall, ceiling lines.
ctx.setStrokeColor(CGColor(red: 1, green: 1, blue: 1, alpha: 0.9))
ctx.setLineWidth(22); ctx.setLineJoin(.round); ctx.setLineCap(.round)
let inner = CGRect(x: s * 0.34, y: s * 0.36, width: s * 0.32, height: s * 0.30)
ctx.stroke(inner)
for (a, b) in [(CGPoint(x: s * 0.12, y: s * 0.12), CGPoint(x: inner.minX, y: inner.minY)),
               (CGPoint(x: s * 0.88, y: s * 0.12), CGPoint(x: inner.maxX, y: inner.minY)),
               (CGPoint(x: s * 0.12, y: s * 0.88), CGPoint(x: inner.minX, y: inner.maxY)),
               (CGPoint(x: s * 0.88, y: s * 0.88), CGPoint(x: inner.maxX, y: inner.maxY))] {
    ctx.move(to: a); ctx.addLine(to: b)
}
ctx.strokePath()
// Camera markers along the floor.
ctx.setFillColor(CGColor(red: 1, green: 0.82, blue: 0.25, alpha: 1))
for i in 0..<5 {
    let x = s * (0.30 + 0.10 * CGFloat(i)), y = s * 0.20
    ctx.move(to: CGPoint(x: x, y: y + 44)); ctx.addLine(to: CGPoint(x: x - 34, y: y - 26)); ctx.addLine(to: CGPoint(x: x + 34, y: y - 26))
    ctx.closePath(); ctx.fillPath()
}
let img = ctx.makeImage()!
let rep = NSBitmapImageRep(cgImage: img)
try! rep.representation(using: .png, properties: [:])!.write(to: URL(fileURLWithPath: out))
print("wrote \(out)")
