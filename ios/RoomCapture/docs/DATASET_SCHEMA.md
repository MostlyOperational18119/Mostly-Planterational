# RoomCapture dataset (format version 1)

One capture session is one folder. Its name is the local start time, `yyyyMMdd-HHmmss`.
The app copies this file into every exported session as `DATASET.md`.

```
20261216-141503/
├── images/frame_00001.jpg …   JPEG, quality 0.92, sRGB, pixels never rotated
├── frames.jsonl               one JSON object per image: pose, intrinsics, quality (source of truth)
├── session.json               device, video format, capture settings, frame/segment counts
├── transforms.json            Nerfstudio / gsplat format         (written at export)
├── colmap/sparse/0/           COLMAP text model, poses only       (written at export)
│   ├── cameras.txt
│   ├── images.txt
│   └── points3D.txt           empty
└── DATASET.md                 this file                          (written at export)
```

`frames.jsonl` is appended while capturing, one line per image after the image is on disk,
so an interrupted session is still readable (a final partial line, if any, should be skipped).
`transforms.json` and `colmap/` are regenerated from it on every export.

## Coordinate conventions

**World frame** (ARKit `worldAlignment = .gravity`): right-handed, **metres**, **+Y up**
(opposite gravity). The origin is where the phone was when the session started; −Z is
roughly the direction it faced then. The heading is arbitrary — it is not north.

**Camera frame — ARKit / OpenGL convention**, relative to the stored image:
+X to the right of the image, +Y to the top of the image, and the camera **looks along −Z**.
This is the convention of Nerfstudio, Blender and OpenGL.

**OpenCV / COLMAP convention** (+X right, **+Y down**, **looks along +Z**) is the ARKit
camera rotated 180° about X:
`T_c2w_opencv = T_c2w_arkit · diag(1, −1, −1, 1)`.

**Images are stored as the sensor delivers them, in landscape** (EXIF orientation 1), even
when the phone was held upright — a portrait capture appears rotated 90° in an image
viewer. This is deliberate: intrinsics and poses describe the stored pixels exactly, with no
rotation to undo. `image.heldOrientation` and `image.rollDegrees` tell you how to rotate
an image for viewing only.

**Intrinsics** are a pinhole model in pixels of the stored image (origin at the top-left):
`fx, fy, cx, cy`. They are ARKit's per-frame values (they vary a little with focus).
Where the stored resolution differs from ARKit's reported `imageResolution`, they are scaled
linearly. ARKit reports **no lens distortion**; the wide camera's residual distortion is small
but not zero — let your SfM tool refine it if you need accuracy.

**Timestamps**: `timestamp` is `ARFrame.timestamp` — seconds since the device booted, the
clock all ARKit data uses. `capturedAt` is the wall-clock time (ISO 8601) the image was handed
to the writer.

## frames.jsonl record

One line per image (pretty-printed here):

```json
{
  "index": 12,
  "segment": 0,
  "timestamp": 18234.512345,
  "capturedAt": "2026-12-16T14:15:22Z",
  "trigger": "auto",
  "tracking": "normal",
  "image": {
    "file": "images/frame_00012.jpg",
    "width": 4032, "height": 3024,
    "exifOrientation": 1,
    "heldOrientation": "portrait",
    "rollDegrees": 88.4,
    "source": "highResolution"
  },
  "intrinsics": { "fx": 2995.1, "fy": 2995.1, "cx": 2012.7, "cy": 1508.3 },
  "pose": {
    "cameraToWorldARKit": [r00, r01, r02, tx,  r10, r11, r12, ty,  r20, r21, r22, tz,  0, 0, 0, 1],
    "positionMeters": [tx, ty, tz]
  },
  "exposure": {
    "durationSeconds": 0.0083, "offsetEV": 0.0,
    "ambientIntensityLumens": 920.0, "colorTemperatureKelvin": 4800.0
  },
  "quality": {
    "linearSpeedMetersPerSecond": 0.21,
    "angularSpeedDegreesPerSecond": 6.3,
    "predictedBlurPixels": 0.9,
    "relativeSharpness": 0.97
  }
}
```

| Field | Meaning |
|---|---|
| `index` | 1-based, unique within the session, matches the file name. Gaps mean a failed save. |
| `segment` | Tracking segment. Increments when the user resets tracking, or after an ARKit interruption (app backgrounded, camera taken over). ARKit usually relocalizes into the same world frame after an interruption, but it can't promise it: **check that segments line up before trusting poses across them**, or treat each segment separately. |
| `trigger` | `auto` (movement/rotation threshold) or `manual` (shutter button). |
| `tracking` | ARKit tracking state when the image was taken: `normal`, or a limited reason (`initializing`, `relocalizing`, `excessiveMotion`, `insufficientFeatures`, `limited`, `notAvailable`). Auto shots are only taken when `normal`; manual shots are taken regardless, so filter on this. |
| `image.source` | `highResolution` = ARKit high-resolution still (iOS 16+, typically 4032×3024 on 12 MP phones); `videoFrame` = the ARKit video frame (typically 1920×1440). Sessions can mix both if high-res capture failed and the app fell back. |
| `pose.cameraToWorldARKit` | 4×4 camera-to-world, **row-major**, ARKit camera convention, for the moment this image was exposed (high-res stills carry their own pose, not the preview frame's). |
| `exposure.*` | From ARKit: exposure time, exposure offset, and the light estimate. Any may be `null`. |
| `quality.predictedBlurPixels` | Motion blur estimate in pixels **of this image**: exposure × focal length × (angular speed + linear speed / 2.5 m). A model, not a measurement — useful for ranking or filtering. |
| `quality.relativeSharpness` | Laplacian-variance sharpness of the live preview at that moment divided by the recent 80th percentile; ~1 = as sharp as usual, < 0.5 = noticeably soft. `null` in the first seconds. |

## session.json

Device model identifier (e.g. `iPhone13,1` = iPhone 12 mini), iOS and app version, the ARKit
video format, whether high-res stills were supported, the auto-capture thresholds, start and
finish times, `frameCount` and `segmentCount`. `finishedAt` is `null` if the app was killed
during capture; the images and `frames.jsonl` are still valid.

## transforms.json (Nerfstudio)

Standard Nerfstudio layout with **per-frame intrinsics** (`fl_x, fl_y, cx, cy, w, h` in each
frame) and `camera_model: "OPENCV"` with zero distortion. `transform_matrix` is camera-to-world
in the OpenGL convention — which is ARKit's, so it is the ARKit matrix unchanged. Extra keys
`segment` and `timestamp` per frame are ignored by Nerfstudio. Nerfstudio re-centres and
re-orients poses by default (`--orientation-method`, `--center-method`).

## colmap/sparse/0 (COLMAP text model)

- `cameras.txt`: one `PINHOLE` camera per image (ARKit intrinsics vary per frame).
- `images.txt`: `IMAGE_ID QW QX QY QZ TX TY TZ CAMERA_ID NAME`, **world-to-camera**, OpenCV
  convention, followed by an empty 2D-points line. `NAME` is the file name inside `images/`.
- `points3D.txt`: empty — ARKit poses only, no triangulated points.

Ways to use it:
1. **Pose priors / known-pose triangulation**: run feature extraction and matching in COLMAP
   on `images/`, then `colmap point_triangulator` with this model as `--input_path` (camera and
   image IDs must match the database; import with the same names). Then optionally
   `bundle_adjuster` to refine.
2. **Ignore it** and run normal SfM (COLMAP, GLOMAP, RealityScan, Metashape) on `images/`; use
   the ARKit poses afterwards to fix metric scale and gravity direction.

ARKit poses are visual-inertial odometry: metric and gravity-aligned, but they **drift**
(typically centimetres over a room, more after fast motion or long sessions). Treat them as a
good initialisation, not ground truth.
