import SwiftUI

/// Field instructions, shown from the home screen. Mirrors README "Field capture".
struct GuideView: View {
    @Environment(\.dismiss) private var dismiss

    private let steps: [(String, String, String)] = [
        ("lightbulb.max", "Light the room evenly",
         "Turn on every light. Avoid direct sun patches and bright windows in shot if you can (blinds down). Nothing should move: no people walking through, robots off."),
        ("lock", "Frame, tap, lock",
         "Point at a typical wall, tap to focus and meter, then tap the lock button so focus, exposure and white balance stay fixed. Unlock only when moving into a much brighter or darker area."),
        ("figure.walk", "Walk the perimeter",
         "Walk slowly along the walls, about 1–1.5 m in from them, with the phone pointed into the room and across at the opposite wall. Auto capture fires every ~25 cm or ~12°."),
        ("arrow.up.circle", "Then the high parts",
         "Do a second lap tilted up ~40–60° for the upper walls, trusses and ceiling. A high ceiling needs this lap — the direction dial's inner rings show it."),
        ("arrow.down.circle", "And the floor and middle",
         "A lap tilted down for the floor edges, then a few passes through the middle of the room looking outward to tie the walls together."),
        ("hand.raised", "Move smoothly",
         "Keep the motion pill green. Slow, steady walking beats stop-and-go. Don't spin in place — photogrammetry needs you to move between shots (parallax)."),
        ("viewfinder", "Fill the gaps",
         "Red cells on the direction dial are directions with no shots yet; the banner says which way to turn. These are estimates from camera directions only — glance around for anything you skipped."),
        ("checkmark.circle", "Finish and export",
         "Tap Finish, open the session, and Export & share the .zip (AirDrop to a Mac works well), or copy the session folder over USB with Finder."),
    ]

    var body: some View {
        NavigationStack {
            List {
                Section {
                    ForEach(steps, id: \.1) { s in
                        HStack(alignment: .top, spacing: 14) {
                            Image(systemName: s.0)
                                .font(.title3).frame(width: 30)
                                .foregroundStyle(Color.accentColor)
                            VStack(alignment: .leading, spacing: 4) {
                                Text(s.1).font(.headline)
                                Text(s.2).font(.subheadline).foregroundStyle(.secondary)
                            }
                        }
                        .padding(.vertical, 4)
                    }
                }
                Section("Rules of thumb") {
                    Text("• 200–500 images for a large room; more for clutter")
                    Text("• Every surface should appear in 3+ images from different spots")
                    Text("• Plain walls and glossy floors are hard: include edges, posters, equipment")
                    Text("• If tracking is lost, return to a spot you already captured and hold still")
                    Text("• Keep the phone cool and above 20% battery; 12 MP stills are 2–5 MB each")
                }
                .font(.subheadline)
            }
            .navigationTitle("How to capture")
            .toolbar { Button("Done") { dismiss() } }
        }
    }
}
