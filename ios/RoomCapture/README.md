# RoomCapture

A standalone iPhone app for photographing a room for **desktop photogrammetry or Gaussian
splatting**. It is written for an iPhone 12 mini (no LiDAR), and runs on any iPhone with
ARKit and iOS 16 or later. ARKit world tracking records the pose of every photo, auto
capture fires as you walk and turn, and the live UI warns about tracking loss, motion blur
and directions you haven't photographed yet. Everything stays on the phone. When you are
done, you export one folder or `.zip` that holds the images, per-image poses and
intrinsics, Nerfstudio `transforms.json` and a COLMAP text model.

It is separate from the robot code, the simulator and the desktop pipeline in this repo.

```
ios/RoomCapture/
├── project.yml                 XcodeGen spec (the generated RoomCapture.xcodeproj is checked in)
├── RoomCapture/                the app: SwiftUI + ARKit + SceneKit
│   ├── Capture/                CaptureController (AR session, auto/manual capture loop),
│   │                           SessionRecorder (JPEG + frames.jsonl writer), CameraControls
│   ├── Library/                session list, export (metadata + zip)
│   ├── Views/                  home, capture HUD, coverage dial + map, settings, guide
│   └── Resources/              asset catalog (icon rendered by scripts/make_icon.swift)
├── Packages/CaptureCore/       pure logic, no ARKit/UIKit: conventions, shot trigger,
│                               blur/sharpness, coverage, guidance, dataset format + tests
└── docs/DATASET_SCHEMA.md      output format and coordinate conventions (shipped in each export)
```

## Install on your iPhone

You need a Mac with Xcode 15 or later (built here with Xcode 27.3), a USB cable, and an
Apple ID. A free Apple ID works; its builds expire after 7 days and you re-install.

1. Open `ios/RoomCapture/RoomCapture.xcodeproj` in Xcode.
2. Select the **RoomCapture** target, then **Signing & Capabilities**:
   - **Team**: pick your Apple ID. If it isn't listed, add it under Xcode › Settings › Accounts.
   - **Bundle Identifier**: change `org.example.roomcapture` to something unique, e.g.
     `com.<yourname>.roomcapture`. Free accounts can't use an ID someone else has registered.
3. Plug in the iPhone and unlock it. Tap **Trust** if it asks.
4. Turn on **Developer Mode** on the phone (iOS 16+): Settings › Privacy & Security ›
   Developer Mode. The phone restarts. The option only appears after Xcode has seen the phone once.
5. In Xcode's toolbar, choose your iPhone as the run destination and press **Run** (⌘R).
6. With a free account, the first launch is blocked. On the phone, open Settings › General ›
   VPN & Device Management, tap your Apple ID, and choose **Trust**. Then launch again.
7. On first capture, allow **camera** access. If you denied it, the app shows a button to
   Settings.

If you change `project.yml`, run `xcodegen generate` in this folder (`brew install xcodegen`).
Signing set in Xcode's UI is lost on regeneration, so to keep it, put `DEVELOPMENT_TEAM` and
the bundle ID into `project.yml`.

## Field capture (high-ceiling room)

The same steps are in the app under **How to capture a room**.

1. **Prepare the room.** Turn on every light. Close the blinds against direct sun. Nothing
   should move: no people walking through, robots off. Charge the phone to more than 50%.
   Expect roughly 2–5 MB per 12 MP image.
2. **Start a capture.** Hold the phone upright and move it slowly side to side until the
   tracking pill reads *Tracking*.
3. **Lock the camera.** Point at a typical wall and tap it to focus and meter, then tap the
   🔒 button to lock focus, exposure and white balance. Locked settings give consistent
   images, which reconstruct better. Unlock only if you move between very bright and very
   dark areas.
4. **Lap 1, the walls.** Walk slowly around the room about 1–1.5 m in from the walls, with
   the phone pointed into the room at the opposite wall. Auto capture fires about every
   25 cm of movement or 12° of turning. Keep the motion pill green.
5. **Lap 2, up high.** Repeat tilted up 40–60° to get the upper walls, trusses and ceiling.
   A high ceiling needs this lap. On the direction dial, the centre rings are the ceiling.
6. **Lap 3, floor and middle.** Do a lap tilted down for the floor edges. Then make a few
   passes through the middle of the room looking outward.
7. **Fill the gaps.** Red cells on the direction dial are directions with no shots yet, and
   the banner suggests which way to turn. This is only an estimate from camera directions:
   the app doesn't know the room's shape, so glance around for anything you skipped.
8. **Don't spin in place.** If you take about 10 shots without moving 0.5 m, the banner tells
   you to step sideways, because turning on the spot gives no depth (parallax).
9. **Finish.** Tap **Finish**, open the session, and choose **Export & share** to get a
   `.zip`. AirDrop to a Mac works. For very large sessions, use **Prepare files only** and
   copy `Sessions/<name>` with Finder (phone connected by USB › Files › RoomCapture) or the
   Files app.

A large room usually needs 200–500 images. Each surface should appear in at least 3 images
taken from different places.

### Capture controls

| Control | What it does |
|---|---|
| Shutter | Manual shot on the next frame, ignoring the movement thresholds (taken even when tracking is limited; the record notes the tracking state) |
| Pause / Auto on | Pauses or resumes automatic shots. Tracking keeps running, so poses stay in the same world frame |
| 🗺 | Shows or hides the coverage panel: direction dial (top = where you face, centre = ceiling) and top-down map of shot positions and directions |
| Camera-marker button | Shows or hides wireframe markers in AR at every shot's position and direction (teal = auto, yellow = manual) |
| 🔒 | Locks or unlocks focus, exposure and white balance together |
| Sliders button | Image source (high-res still vs video frame), auto-capture thresholds, separate locks, exposure bias, live speed, blur and sharpness readouts |
| ↺ | Resets tracking: a new world origin, starting a new **segment** |
| Tap on preview | Focuses and meters at that point |

## How it works

- **Images.** By default the app uses ARKit **high-resolution stills**
  (`captureHighResolutionFrame`, iOS 16+, the full 12 MP sensor), with the AR video format
  set to `recommendedVideoFormatForHighResolutionFrameCapturing`. If the device has no such
  format, or 3 high-res captures in a row fail, it saves the regular ARKit **video frame**
  instead (largest 4:3 format, usually 1920×1440) and tells you. Each record states its
  `source`.
- **Pose pairing.** Every image is saved with the camera transform, intrinsics and timestamp
  of the ARFrame it came from. A high-res still has its own ARFrame, so it carries its own
  pose, not the preview's. Pixels are never rotated: the conventions are in
  [docs/DATASET_SCHEMA.md](docs/DATASET_SCHEMA.md).
- **Auto trigger** (`ShotTrigger`). A shot is taken when the camera has moved ≥ 0.25 m or
  turned ≥ 12° since the last one, at least 0.6 s has passed, tracking is normal, the writer
  isn't backed up, and the **predicted blur** is under 2 px. Predicted blur is exposure ×
  focal length × (angular speed + linear speed / 2.5 m), in video-frame pixels. All
  thresholds can be changed in Settings.
- **Quality feedback.** ARKit tracking state; predicted motion blur from VIO speeds and the
  actual exposure time; and a live **sharpness** score (Laplacian variance of the luma plane
  5×/s, relative to the recent 80th percentile). Thermal state and free storage are also
  watched.
- **Coverage.** Shots are binned by viewing direction (12 headings × 5 elevation bands) and
  by 0.5 m floor cell. The guidance engine picks one instruction, in priority order:
  tracking problem → storage or heat → blur → turning in place → biggest unseen heading →
  ceiling → floor → more positions.
- **Memory.** At most 2 images are being encoded at once. Each is written as a JPEG and then
  as one appended line in `frames.jsonl`. Nothing accumulates in RAM, so sessions of
  hundreds of images only need disk space, and a crash loses at most the shot being saved.
- **Segments.** After an ARKit interruption (app backgrounded, phone call) or a manual reset,
  later images get the next `segment` number. Their poses may not share a frame with earlier
  ones; see the schema.

## Tests and checks

```bash
cd ios/RoomCapture/Packages/CaptureCore && swift test      # 33 tests, macOS, ~1 s
cd ios/RoomCapture && xcodebuild -project RoomCapture.xcodeproj -scheme RoomCapture \
  -destination 'platform=iOS Simulator,name=iPhone 16 Pro' test                  # same tests on iOS
xcodebuild -project RoomCapture.xcodeproj -scheme RoomCapture \
  -destination 'generic/platform=iOS' CODE_SIGNING_ALLOWED=NO build             # device build
```

The tests cover the ARKit→OpenCV/COLMAP conversions (quaternions, world-to-camera, a
projection check), intrinsics parsing and scaling, held-orientation detection, shot-trigger
thresholds and gates, the parallax counter, speed and blur prediction, Laplacian sharpness,
coverage binning and gap finding (including wrap-around), guidance priorities and turn
hints, the JSONL writer and reader (including a truncated last line), `transforms.json`, the
COLMAP text output, and the `session.json` round trip.

## Limitations

- **Not yet run on a real iPhone.** Everything above was compiled and unit-tested on a Mac
  and launched in the Simulator, but the Simulator has no ARKit world tracking, so the
  capture screen itself has never run. Check on the device first:
  - high-res still support and its resolution on the 12 mini (the home screen shows both);
  - whether focus, exposure and white-balance locks through ARKit's configurable capture
    device actually hold while ARKit runs;
  - tap-to-focus mapping, which assumes ARKit's normalized image coordinates match
    AVFoundation's point of interest;
  - how long a high-res capture takes, which limits the auto-shot rate.
- **Coverage is an estimate.** It only knows which way the camera pointed, not what it saw.
  Without LiDAR there is no depth, so it can't detect occluded surfaces or measure real
  overlap.
- **Blur prediction is a model.** It assumes a 2.5 m scene depth and treats all rotation as
  panning. In a big room the translation term is overestimated close up and underestimated
  far away. The sharpness score is relative, so it can't tell a featureless wall from a
  blurry photo.
- **ARKit poses drift**, and ARKit reports no lens distortion. Use them as initialisation or
  priors, and let SfM refine them.
- No HEIC or RAW, no continuing an old session (each capture starts a new folder and world
  frame), and no in-app image review or deletion. Delete bad frames on the desktop, using the
  `quality` fields to find them.
- Zipping makes a temporary copy about the size of the session. For multi-GB sessions, copy
  the folder over USB instead.
- The project is portrait-only and iPhone-only, with a deployment target of iOS 16.
