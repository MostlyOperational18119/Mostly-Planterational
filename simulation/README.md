# Wall-E desktop simulator

Run the Java robot loop against a local MuJoCo field. This branch includes
3D keyboard/gamepad driving, test routes, contact detection and offline replay.
Nothing connects to a Control Hub. Desktop libraries stay out of the APK.

## Start from the repository root

Use the normal Android project prerequisites and uv. The launcher uses Android
Studio's bundled JDK on macOS. Elsewhere set JAVA_HOME to a compatible JDK.
The setup steps are only needed once per checkout.

```sh
uv venv --python 3.12 simulation/.venv
uv pip install --python simulation/.venv/bin/python -r simulation/requirements.txt
./simulation/run live
```

The default body is the measured 15.4 × 14.25 inch rectangle. No CAD is required.
Connect an SDL-compatible controller before launch, or use the keyboard. Escape
closes the window and saves the run. Live mode ends after 120 seconds by default.

| Action | Keyboard | Controller |
|---|---|---|
| Forward, back, left, right | W, S, A, D | Left stick |
| Turn left or right | Q, E | Right stick X |
| Slow keyboard movement | Left Shift | Use partial stick input |
| Collect or eject | R, F | RB, LB |
| Toggle ramp | Up | D-pad up |
| Raise intake or select pollen | Right | D-pad right |
| Select nectar | B + right | B + D-pad right |

## 3D cameras

Live driving and replay start in Follow. The camera controls work in both modes.
The robot always drives relative to its own heading, regardless of the view.

| Input | View |
|---|---|
| 1 | Fixed overview of the field |
| 2 | Follow the robot with the camera facing a fixed direction |
| 3 | Chase the robot and turn with it |
| Left drag / scroll | Orbit / zoom |
| C | Show the recorded collision outlines through the 3D models |
| Tab | Switch between 3D and the overhead map |

The viewer needs OpenGL 3.3 for 3D. Use `SIM_VIEW=2d ./simulation/run live`
for the lighter map view. Headless scenarios don't load the renderer.

With the local exports in place, the first 3D launch converts
`simulation/cad/field-cad-step.step` and `simulation/cad/Wall-E.glb` to
simplified meshes. To prepare them separately, run
`simulation/.venv/bin/python simulation/assets3d.py` from the repository root.
Allow about a minute for a cold build. The ignored `*.render.npz` caches are
rebuilt when the source or importer changes. Missing models fall back to
simple shapes. No network service or Onshape account is needed to render.

The field mesh is centred at (72, 72) inches. STEP +Y is up, -Z points along
field +X and -X points toward the red wall. Clear wall panels are omitted
for visibility. The CAD robot is drawn at its wheel-centre reference, even
when the selected physics body is the measured rectangle. Wheel spin follows
chassis motion using a no-slip estimate. Intake geometry and field game pieces
are static. The recorded contact outlines are the authoritative physics
geometry. Old replays retain the collision boxes saved with their runs.

## Repeat a drive and inspect the result

```sh
./simulation/run out-back
./simulation/run replay
./simulation/run turn
./simulation/run corner
./simulation/run wall
./simulation/run drive --sticks 0 0.45 0 --seconds 1
./simulation/run out-back --delay-ms 12 --odom-scale 1.05
./simulation/run replay simulation/runs/out-back-measured-12ms-1.05x.csv
```

The out-and-back uses the team's TestRoutines command with intake and eject.
Turn and corner run the same quarter turn at different wall distances. Wall
reverses into the back wall, pulls away and stops. Drive accepts constant
forward, left and counterclockwise stick inputs from -1 to 1.

The map shows the collision footprint in teal, the sensed pose in gold when
odometry errors are enabled, and contacts in red. Space pauses, left/right step
by 0.1 s, Home restarts and clicking the timeline seeks. Runs save a CSV and
matching JSON in the ignored simulation/runs directory. Keep both files together.
A repeat replaces the same named run. Use --label to keep separate trials.
Metadata includes the projected robot outline, so keep CAD-derived runs private.

## Try the flower regression

Coordinates are inches from the back and right walls, with the alliance wall at
y = 144. The initial heading is zero toward +X. Each --via X Y DEGREES drives
a straight leg holding the previous heading, then turns in place. A waypoint at
the current position can turn without translating. Use --seconds to limit a run.
A controller timeout or --fail-on-contact failure still saves a replay.

```sh
# Expected to fail on the estimated flower box
./simulation/run route --start 10 131 --via 108 136 0 --seconds 2 --fail-on-contact --label flower-direct
./simulation/run replay simulation/runs/flower-direct-measured.csv

# Same destination, with room to pass
./simulation/run route --start 10 131 --via 30 122 0 --via 66 122 0 --via 108 136 0 --fail-on-contact --label flower-clear
./simulation/run replay simulation/runs/flower-clear-measured.csv
```

## What runs where

The Gradle simulate task loads DesktopSim from the debug unit test classpath.
It starts world.py as a subprocess. Each frame supplies relative pose, field
velocity, stick inputs and button states. SimRobot runs Robot.cycle(), Pedro
with the competition Foresight configuration, Ivy and the existing fake FTC
devices. It returns normalized drive commands and intake motor/servo outputs.
Desktop input bindings exercise subsystem commands directly. Android OpMode
lifecycle, the full DriveTeleOp and the separate dynamic-auto branch are outside
this harness. Existing Java unit tests retain their fast SimForesight model.

MuJoCo advances a planar rigid body in 2 ms increments. Controller time is
real elapsed time, with a nominal 5 ms loop. A stall over 50 ms drops excess
physics time. Repeated runs can vary slightly. The field uses approximate solid
keep-outs for both HIVEs and boxes measured from Flower Layer B for all four flowers. Full-power translation
speeds follow the team's AutoTune measurements. Mass, yaw inertia, acceleration,
friction, turn speed and velocity response are provisional. The current model
applies body forces without simulating individual mecanum rollers. Odometry
defaults to ideal. Optional delay and distance scaling affect sensor readings
only. Servo and intake values are commands. There is no articulated mechanism,
game-piece interaction or rendered camera feed yet.

## Verification

```sh
simulation/.venv/bin/python -m unittest discover -s simulation -v
simulation/.venv/bin/python simulation/check_runs.py -v
./gradlew :TeamCode:testDebugUnitTest
```

The first suite runs without Java or private CAD. The rendering smoke test skips when OpenGL is unavailable. The second launches the JVM
for each scenario and checks the saved results. It deliberately exercises
collisions, including the direct flower route. The third is the team's JVM suite.

## Optional private CAD

From the repository root, try `./simulation/run wall --body Assembly` or
`./simulation/run turn --body Drivetrain`. These load the GLB on each launch.
The desktop model assumes GLB -Z is robot forward and -X is left. Confirm the
camera direction and intake pose before interpreting field clearances. The
full outline is longer than the measured robot. Some near-wall starting
positions will be rejected with this body.

For the standalone footprint checks below, run from the simulation directory. Keep all exports in the
ignored cad directory. The default input is a compressed Onshape GLB named
`cad/Wall-E.glb`. Both scripts also accept a different GLB path. No STEP
conversion or network upload is required.

```sh
.venv/bin/python footprint.py --wall-in 15.5
.venv/bin/python wall_check.py
```

The unit tests use synthetic bodies. The scripts decode the private mesh locally,
apply nested transforms, exclude named pollen and nectar bodies, and compare the
NEW DT subassembly with all retained bodies. The detached 96 mm U-channel
behind the Limelight and two floating 24-tooth gears below the floor are
excluded by part name or number and centre position (1 mm tolerance).
Mounted copies remain in the simulation. If the export origin changes,
check the exclusion list again. The origin is the mean of four Wheel
Core bounding-box centres. Confirm its offset to the real odometry origin before
using these measurements for planning. Floor diagnostics assume 104 mm wheels.

The planar hull preserves the outermost point toward an infinite full-height wall.
At zero degrees the wall is toward GLB +Z. At 90 degrees it is toward +X.
A negative gap indicates penetration. The worst gap uses the maximum vertex
radius over a continuous turn. The MuJoCo check samples every degree at two
fixed distances and compares contact with the projected gap, allowing 0.1 mm
for grazing contacts. It uses a thin extrusion, with no motor or motion model.

Check detached parts and mechanism poses before trusting the full outline.
A full-height projection can overstate contact with a low obstacle. The drive
outline omits protruding mechanisms. Neither represents a validated driving
envelope yet.
