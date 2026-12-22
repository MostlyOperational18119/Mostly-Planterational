# Wall-E desktop simulator

Run the Java robot loop against a local MuJoCo field. This branch includes
live 3D autos, keyboard/gamepad driving, contact detection and offline replay.
Nothing connects to a Control Hub. Desktop libraries stay out of the APK.

## Start from the repository root

Install stable Rust with Cargo, a C compiler, and the normal Android project
prerequisites. The launcher uses Android Studio’s bundled JDK on macOS.
Elsewhere set `JAVA_HOME` to a compatible JDK. Linux and Windows also need
CMake for bundled SDL2 and the platform’s usual SDL2 build dependencies.

Install the [MuJoCo 4.1.0 native SDK](https://github.com/google-deepmind/mujoco/releases/tag/4.1.0).
Set `MUJOCO_DIR` to the extracted folder containing `include/mujoco` and
`lib`, or place those directories in the ignored `simulation/mujoco/` folder.
On macOS you can also point `MUJOCO_DIR` directly at `mujoco.framework`.
On Windows add the directory containing `mujoco.dll` to `PATH` and run the
launcher from Git Bash.

If you already installed the old simulator on macOS, you can reuse its
native library with this one-time copy from the repository root.

```sh
mkdir -p simulation/mujoco/lib
cp -R simulation/.venv/lib/python3.12/site-packages/mujoco/include simulation/mujoco/
cp simulation/.venv/lib/python3.12/site-packages/mujoco/libmujoco.4.1.0.dylib simulation/mujoco/lib/
```

The launcher builds the Rust binary automatically. Driving, simulating and
replaying recordings all work without a Python interpreter.

```sh
./simulation/run live
./simulation/run auto --alliance red --start audience --live
./simulation/run replay simulation/runs/auto-red-audience-measured.csv
```

The default body is the measured 15.4 × 14.25 inch rectangle. No CAD is required.
Connect a compatible controller before launch, or use the keyboard. Escape
closes the window and saves the run. Live mode ends after 120 seconds by default.

| Action | Keyboard | Controller |
|---|---|---|
| Forward, back, left, right | W, S, A, D | Left stick |
| Turn left or right | Q, E | Right stick X |
| Slow keyboard movement | Left Shift | Use partial stick input |
| Toggle manual launch | X | X |
| Collect or eject | R, F | RB, LB |
| Toggle ramp | Up | D-pad up |
| Raise intake or select pollen | Right | D-pad right |
| Select nectar | B + right | B + D-pad right |

## macOS window

On macOS, Rust uses `objc2` to call AppKit and Game Controller directly.
The executable links against the SDK selected by Xcode. Linux and Windows
use SDL2. To try SDL2 on macOS, install CMake and run with `SIM_UI=sdl`.
The SDL replay uses the keyboard shortcuts below and minus/equals for speed.

The resizable window renders at the display’s backing resolution. Choose a
camera or Map in the top bar. Drag to orbit, then scroll or pinch to zoom.
Click the window before driving. Switching away clears keyboard input and
stops reading the gamepad. **Stop & Save** ends a live run.

In replay, use the transport controls to step a frame or play at ¼×, ½×,
1× or 2×. The slider shows orange marks for planner decisions and red marks
for obstacle contact. Pick a decision from the menu to pause at its sample.

## 3D cameras

Live driving and ordinary replays start in Follow. The hive demo opens on the HIVEs. The camera controls work in both modes.
The robot always drives relative to its own heading, regardless of the view.

| Input | View |
|---|---|
| 1 | Fixed overview of the field |
| 2 | Follow the robot with the camera facing a fixed direction |
| 3 | Chase the robot and turn with it |
| 4 | Orbit the HIVE pivots |
| 5 | Side view along the shot trajectory |
| 6 | Close-up of the front intake and ramp |
| 7 | Transfer and launcher cutaway for new recordings and live runs |
| Left drag / scroll | Orbit / zoom |
| C | Show the recorded collision outlines through the 3D models |
| Tab | Switch between 3D and the overhead map |

The viewer needs OpenGL 3.3 for 3D. Use `SIM_VIEW=2d ./simulation/run live`
for the lighter map view. Headless scenarios don't load the renderer.

For detailed models, place the private exports at
`simulation/cad/field-cad-step.step` and `simulation/cad/Wall-E.glb`.
Run the offline converter after adding or changing an export.

```sh
uv venv --python 3.12 simulation/.venv
uv pip install --python simulation/.venv/bin/python -r simulation/requirements.txt
simulation/.venv/bin/python simulation/assets3d.py
```

The converter also writes `cad/hulls.json` for the optional collision bodies.
The Rust viewer reads the prepared files directly. Use `SIM_SIMPLE=1` to
render the bundled procedural meshes even with local caches present.
Allow about a minute for a cold build. The ignored `*.render.npz` caches are
rebuilt when the source or importer changes. Missing models fall back to
simple shapes. No network service or Onshape account is needed to render.

The Rust OpenGL renderer uses custom GLSL shaders, 4× multisampling, a directional
shadow map and screen-space contact shading. It decodes the Onshape robot's
sRGB swatches before lighting and converts back to sRGB for display. Only the
STEP field's pure red and blue alliance colors receive a separate tint.

The field mesh is centred at (72, 72) inches. STEP +Y is up, -Z points along
field +X and -X points toward the red wall. Clear wall panels are omitted
for visibility. HIVE skins use a separate transparent pass with angle-dependent
highlights. The ribs and AprilTag plates stay opaque, and only solid parts
cast shadows. The CAD robot is drawn at its wheel-centre reference, even
when the selected physics body is the measured rectangle. Wheel spin follows
chassis motion using a no-slip estimate. The intake, roller, ramp, HIVEs and pieces
follow the recorded physics. Older replays without mechanism angles retain
the exported robot pose.

## Try the articulated intake

```sh
./simulation/run intake
./simulation/run replay simulation/runs/intake-measured.csv
```

This demo uses the same fake SDK buttons as live driving. It lowers the ramp,
approaches the flower, takes four Pollen, moves away, folds the ramp, lowers
the intake to Pollen height and reverses the roller to eject.

For manual practice, run `./simulation/run live --start 21 48.6 --heading 180` and press
**6**. Leave the roller raised, press **Up** to deploy the ramp, hold **R**
and drive slowly toward the flower with **Shift + W**. Stop when the held
count starts rising. Pull clear with **S** before folding the ramp with **Up**.
The ramp sweeps farther out during deployment than at its final position.

For loose Pollen, keep the ramp up and press **Right** to lower the roller.
Use **B + Right** for your alliance's Nectar. Hold **R** to collect or **F**
to eject. Loose pieces need physical contact with the spinning roller at the
matching height. Flower pickup uses the deployed lip's proximity to the base
of the stack and the raised roller. Intake capture places a Pollen at the
transfer entrance only when there is room, with a minimum of 180 ms between
pickups. Preloads start in the channel. From there, each Pollen is a free
MuJoCo body, including while held against the gate. Manual ejection still
places a piece outside the intake. Nectar storage remains abstract and
prevents further Pollen entering until the Nectar is ejected.

The servo readouts show Java commands and simulated hinge angles relative
to the CAD pose. The map and **C** overlay show the moving
collision outlines. The simulator models a roller cylinder, arm crossbar
and ramp lip. These can contact field obstacles and push the chassis.
The links use gravity compensation and ignore internal self-collisions.

The current GLB puts the shared pivot 6.02 inches behind the wheel centre
and 4.84 inches above the floor. The provisional angles in `native/src/physics.rs` are
114.6° raised, 15.5° for Nectar and 0° for Pollen, with the ramp moving
from 120.3° to −13.5°. Verify these limits, servo travel time, torque,
roller speed and flower reach against the robot before relying on clearances.

## Run the planner autos

```sh
./simulation/run auto --live --alliance red --start audience
./simulation/run replay simulation/runs/auto-red-audience-measured.csv
./simulation/run auto --alliance blue --start scoring
./simulation/run replay simulation/runs/auto-blue-scoring-measured.csv
```

Both alliances support both starts. The default is red audience. Add `--live`
to watch from Field view. Press **5** for the shot, **6** for pickup, or **1**
to return to the field. The planner controls the robot throughout. **Esc** or
closing the window ends the run and saves a partial replay. The window closes
automatically when the run ends. Omit `--live` to run headless.

The match clock starts after the viewer loads. The main thread draws the
latest state while the simulator records every controller sample. Replay
the saved run to pause or step through it. Older recordings preserve their
original robot orientation and trajectories. Run the auto again to see the
corrected intake and launcher alignment.

The replay opens in Field view. The teal
outline marks the alliance loading zone. Gold timeline ticks mark planner
decisions and shot checks. Seek to a tick to compare the plan with the actual
held and released counts. The final panel reports how the routine ended and
whether the robot overlapped the loading zone. A completed simulation can
still miss park. Use `--fail-on-contact` to flag obstacle contact, including
intentional approaches that touch a flower.

The simulator runs the Java planner directly from this checkout. The desktop
harness starts PlannedRoutine with the same 28-second deadline and localization
guard as AutoBase. The default 30-second simulation limit leaves time to stop.
Each run saves 0.35 seconds after the command ends. The start pose and three
preloaded Pollen come from Java. MuJoCo starts 0.01 inches clear of flush walls
to avoid reporting contact at rest. Blue uses a half-turn of the same field.
Parking uses GameRules and the measured robot rectangle at the physical pose,
even with delayed odometry or an alternative collision hull.

SimPlanner feeds the real Vision subsystem synthetic tag positions for the
near end of the alliance HIVE, using its physical pivot angle. The Limelight
looks forward over the hood at 45° up. The lens position uses the CAD camera
centre, 5.73 in behind the robot centre and 11.94 in above the floor. The
70° × 55° field of view is estimated. The default camera samples on the first
controller cycle at least 10 ms after the previous sample. Set
`--camera-ms 20 --vision-delay-ms 35` to hold each result between polls and deliver it 35 ms
late with its original capture time. Pipeline delay defaults to zero. The
model omits occlusion and image processing. The planner
estimates inventory from pickup attempts. It receives no simulator piece count.

### Dome mirror vision

```sh
./simulation/run auto --mirror --start audience --live
./simulation/run auto --mirror --loose --mirror-ms 25 --mirror-delay-ms 40 --fail-on-contact
./simulation/run replay simulation/runs/auto-red-audience-measured-loose.csv
```

`--mirror` enables a second camera for auto. Normal matches use the full
`PlannedRoutine`, which may prefer the line or a flower to a loose ball.
Add `--loose` for a fixed-start drill with an empty hopper and no scheduled
field pickups. The planner chooses two targets from the confirmed ball map
and `CollectRoutines` chases each by ID. A closer opponent nectar tests target
selection. Try `--alliance blue` to rotate the lane and swap nectar colours.
The drill ends after two reported collections, without shooting or parking.
Roller contact and intake height determine actual pickups independently.

The upward-facing camera sees an ideal 360° reflection. The simulated dome
is 17 in high, with image up pointing forward. The floor ring spans 10–138 in
at 150–470 px. The encoder corrects for ball centre height, masks the example
265–275° rear mast sector, and casts 720 rays against wall, HIVE and flower
footprints. It packs the nearest eight visible floor balls and seven nearest
obstacle sectors into 32 v3 words. This models geometry without image noise,
signs, hopper counts or other robots.

`--mirror-ms` sets the minimum capture interval (1–1000 ms, default 25).
The next controller poll carries the 32 words after battery voltage when a
capture is due. Java timestamps that poll and delivers the result after
`--mirror-delay-ms` (0–1000 ms, default 20), retaining the capture time for
pose history. The real mirror subsystem rejects stale samples after 150 ms.
Without `--mirror` the original protocol and recording layout are unchanged.

Recordings end in `-mirror` or `-loose`. Green squares mark raw detections
at the capture pose. The optional `mirror` array in the game NPZ holds the
latest 32 words per controller cycle. The JSON `inventory` gives final
physical counts in pollen, red nectar, blue nectar order.

### Back-wall pickup

From the audience start the planner joins the lane
32 in from the alliance wall, past the area where the tipped HIVE can drop
Nectar. It drives intake-first with the ramp up and the roller at Pollen height, then raises the roller for travel.
The planner turns at a staging target 12.49 in from the back wall, starts
the intake, slides at 0.35 power toward the 8 in lane and sweeps at 0.30
power with heading and lateral correction. It stops after 400 ms without
0.3 in of progress or when it reaches the end. The square chassis has
0.875 in of nominal side clearance. The team confirmed tape pickup on the
robot. In simulation, inventory is sensitive to placement and timing.
At 18.6 in/s, Pollen spaced 2.89 in apart arrive about 155 ms apart.
The simulated intake needs at least 180 ms between transfers, so whether
each piece stays in contact matters. Measure throughput before tuning the
real lane or sweep to a simulated count.

### Reproduce a missed tape approach

The second run deliberately introduces a large pod error. The planner can
report success with the roller several inches outside the lane. The
inventory check should return an error after saving the run.

```sh
./simulation/run auto --start audience --alliance red --require-tape-pickup
./simulation/run auto --start audience --alliance red --require-tape-pickup \
  --loop-ms 20 --drive-delay-ms 10 --delay-ms 8 --pod-error 5 0 --label wall-miss
./simulation/run replay simulation/runs/wall-miss-measured-8ms-1x-loop20-drive10-pods5_0.csv
```

The back-wall report counts changes in physical turn direction before intake
starts, ignoring rates below 5°/s. It covers the whole approach, including
the initial turn. Check the heading and contact columns in the CSV to see
where the reversals happen. `--require-tape-pickup` requires a completed
back-wall attempt with positive intake power and a net gain in held pieces.
Use it for audience runs that should collect. A successful park alone can
otherwise hide a skipped sweep.

These are **stress inputs**, not measurements of the Control Hub.

- `--loop-ms` sets a minimum controller cycle period (default 5 ms). Read
  the actual intervals from the CSV. Scheduling and JVM time can extend them.
- `--drive-delay-ms` holds each drive request until its scheduled application
  time (default 0 ms). The CSV records requested power. The intake, gate and
  launcher do not get this extra delay.
- `--delay-ms` selects older pose and velocity samples independently of the
  controller period. Sensor and motor delays round up to the 2 ms physics step.
- `--pod-error FORWARD LEFT` models residual pod offsets in inches, actual
  minus configured. FORWARD is the fore/aft location error of the strafe pod,
  LEFT the lateral error of the forward pod. Both default to zero. A turn
  changes the reported position and velocity, leaving ground truth alone.
- `--velocity-ms 20` estimates velocity from the last 20 ms of delayed
  pose samples. The interval rounds up to a 2 ms physics tick. The default
  uses instantaneous velocity. Neither option alters physical motion directly.
- `--start-error 0.5 0.25 1` places the actual robot half an inch farther
  along alliance X, a quarter inch along Y and one degree counterclockwise
  from the configured auto start. Odometry still starts at the expected
  pose. Vision and parking use physical truth. A pose that intersects a
  wall or other obstacle is rejected.

With `--pod-error 5 0`, a 90° left turn introduces −5 in of reported X
error. When odometry says 8 in, the physical centre is about 13 in out.

To check this hypothesis on the robot, use **Test: Heading** in open space.
Mark the chassis centre, zero with X, release the controls and turn the robot
90° left by hand about that mark. Record the final X, Y and heading, and
check that the centre stayed put. For an exact quarter turn with negligible
translation, the equivalent FORWARD and LEFT errors are (Y − X)/2 and
−(X + Y)/2. Repeat before drawing conclusions. In a failed auto, capture
the Driver Station's remaining distance and lane offset.
Avoid changing tuned offsets based on the synthetic example.

### Flower pickup

From the scoring start the planner skips the back-wall
line. A 0.5% distance error across the field can shift the robot by 0.64 in,
enough to hit the wall or miss Pollen. The planner can still choose either
flower when time allows.

The old far-flower approach drove the chassis into the
base at x = 129.8 in while trying to reach x = 131 in. Both flower pickups
now approach square with the front ramp lowered, stop driving during the
dwell and pull clear before folding. The planner budgets the return to the
staging pose, so a late second shot can lead directly to park. Both approaches
target 18.35 in from the wall. The planner budgets 6 in/s. The original
speed-limited follower asked for about 0.09 power and stalled under the
provisional forward friction. The short flower legs now use 0.22 power,
dropping to 0.16 in the final 2 in before the extra-reach target. At 0.68 in
remaining, the robot brakes for 200 ms and finishes at 0.16 power if needed.
Progress is measured along the approach axis so a sideways error cannot
keep the robot pushing past the flower. The robot backs out at 0.22 power.
Each leg has a timeout. If the retreat ends outside the staging pose tolerance, the
routine stops with the ramp down and skips parking to avoid turning into
the flower.
Verify reach, coasting distance and fold clearance on the robot.

## Shoot from the robot

```sh
./simulation/run shoot
./simulation/run replay simulation/runs/shoot-measured.csv
./simulation/run live --start 16 84.75 --preload 3
```

The demo starts at (16, 84.75) facing the raised red CELL, about 42 inches
from its tags. It presses X at 0.2 and 2.8 seconds. Use `--alliance blue`
to mirror the demo. In live mode press **5** for the shot camera, then **X**
to start or stop the manual launch. Aim with the drivetrain. An open feed
keeps running until you toggle it off. The shot counter counts releases,
including misses. The HIVE angle shows whether the load tipped it.

Use `--start X Y` and `--heading DEGREES` to vary the shot (0 faces +X).
`--preload 0` through `--preload 4` moves Pollen from the sideline supply
into the robot. The default is three for shoot and zero otherwise. Try
`--rpm 2300 --label reference` to override the Java target for a trial.

Press **7** to watch the simulated mechanism through the side plate.
The blue transfer surfaces feed Pollen around the bend to the red stop.
The orange flywheel and teal counter-rollers pinch each ball. The white
stripes follow the measured shaft angles. In replay use **,** and **.**
to inspect individual samples. Press **5** for the flight. Older replays
retain the recorded trajectories and lack the shaft data for the cutaway.

The simulator returns the flywheel joint speed to the fake encoder each
cycle. Java runs Outtake, ShootingRoutines.feed, Transfer, OutGate and Intake.
After the speed and settle checks, Java commands the gate open. The stop
takes time to retract and can deflect under load. A Pollen already past it
can still launch after a cancellation.

Friction with the driven surfaces accelerates and spins the ball and slows
the wheels. Contact determines the exit speed, angle and interval between
shots. The counter counts upward crossings at 12 inches above the floor.
MuJoCo continues the flight with gravity, collisions and approximate
quadratic drag. Heading zero points the intake along +X. Try
`./simulation/run shoot --heading 180 --label away` to shoot away from the
red HIVE.

### Calibration limits

- The cutaway shows simplified collision geometry. Overlapping blue rollers
  approximate the moving belt and tubing. The real servo linkage is represented
  by a sliding stop with a provisional 120 ms stroke. The intake handoff
  omits the funnel and flexible tubing deformation.
- The 72 mm Rhino axle is 9.13 inches high in the current GLB. Older notes
  put it at 14.5 inches. The 4.40 inch hood ends at 23.3° above horizontal.
  The nominal CAD gap is too wide to squeeze Pollen. The simulated
  counter-rollers leave an estimated 2.60 inch gap for a 2.80 inch ball.
  Soft contacts approximate compression of the tread and shell.
- Free speed is 4,350 RPM at 12 V. The counter-rollers use the team's 3:2
  gearing. Motor response, inertia, friction and torque limits are estimates
  in `native/src/field.xml`. The shot table is empty and Java targets 2,450 RPM.
  Compare logged RPM droop, feed timing and high-speed side video before
  trusting predicted shot ranges or jam rates. Spin affects contact, while
  aerodynamic lift is omitted.

## Try a HIVE tip

```sh
./simulation/run hive
./simulation/run replay simulation/runs/hive-measured.csv
```

The demo adds three Pollen to the red HIVE at 0.3, 0.9 and 1.5 seconds.
Use `--alliance blue` to test the other HIVE. In live mode, press **4** for
the HIVE view, **H** to change the target, **P** to drop one Pollen or **N**
for one matching Nectar. These keys transfer pieces from the finite sideline
supply into the raised CELL. Wait for the tray to settle between tips. The
fixture skips feeds during the swing or when there is no room or supply.
It bypasses the robot so you can test the field in isolation.

Each HIVE pivots independently up to 30 degrees either way. Gravity, impact
and the position of each piece determine the torque. The 47 mm effective centre-of-mass height was fitted with test drops spread across the tray. The practice-field loads
used to fit the effective centre of mass are eight Pollen (0.055 lb each),
five Nectar (0.091 lb each), or three of each including the three starting
Nectar. The tests check each load and one fewer piece. Different impacts or
packing can change when a tip starts.

The two opposed AndyMark [970A dampers](https://andymark.com/am-1762) per HIVE
use the [pivot holder](https://andymark.com/am-5864) geometry to estimate a
3.54 inch lever arm. A plunger resists compression on approach to its stop.
The assumed engagement angle of 19 degrees, damping of 290 N s/m and hinge
inertia still need a timed field video. Compare with `--damper 0` to disable
plunger resistance while keeping bearing drag. Tip timing is provisional.

The 40 Pollen and 16 Nectar are rigid spheres. They roll, collide and spill
from open-ended CELLs. The model simplifies the tray walls and roof and flower posts,
and omits the HIVE support frame from ball collisions. Contact alerts report chassis and
mechanism contact with field obstacles. Ball contacts do not trigger them.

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

### Drive calibration and stress tests

```sh
./simulation/run drive --sticks 0 0.12 0 --seconds 0.6 --label strafe-low
./simulation/run drive --sticks 0 0.35 0 --seconds 0.6 --label strafe-high
./simulation/run auto --start scoring --breakaway 0.10 0.20 0.06 --volts 12.6 --sag 1.5
./simulation/run auto --wheel-scale 0.95 1 1 1 --velocity-ms 20 --start-error 0.5 0 0
```

The drivetrain applies body-frame forces and yaw torque at every MuJoCo
substep. Static friction opposes effort up to a breakaway threshold. As the
chassis moves, resistance transitions to rolling drag, allowing smaller
steering inputs while moving. The 12 V full speeds (74.09 forward and
58.21 sideways in/s), FLOAT decelerations (51.20 and 62.15 in/s²) and
BRAKE distance curves come from the team's Foresight AutoTune constants.
BRAKE uses the slope of the fitted distance curve to estimate deceleration.
The Java bridge passes the four normalized, cached motor writes and the
zero-power mode. BRAKE and FLOAT differ when the entire drive is neutral.

- `--breakaway F L Y` defaults to 0.10 forward, 0.20 left and 0.06 yaw at
  12 V. The first two are JVM test assumptions. Yaw, the transition speed,
  acceleration limits and motor response times are provisional. Setting all
  three to zero disables static resistance while retaining rolling losses.
- `--volts` defaults to 12. The drive, intake, transfer and flywheel respond
  to terminal voltage. The robot's battery subsystem reads it every 100 ms.
  `--sag` gives the estimated drop in volts with all four drive motors
  stalled at full power. It defaults to zero. The load estimate uses duty,
  back EMF and approximate mechanism loads. It does not predict battery life.
- `--wheel-scale FL FR BL BR` multiplies wheel effort after the hub write
  cache and drive delay. All four default to 1. This models a weak motor
  approximately, without individual wheel slip or roller contacts.

For calibration, start each axis from rest on practice tiles in both
directions. Record the smallest repeatable normalized power that starts
motion and the loaded voltage. Multiply that power by volts / 12 to get
the corresponding breakaway input. Separately measure the lowest power
that sustains motion. Compare stopping distances from the same initial
speed with BRAKE and FLOAT. Repeat with a charged and a partly used pack.
Change one simulator option at a time and compare the CSV velocity traces.

The map shows the collision footprint in teal, the sensed pose in gold when
odometry errors are enabled, and contacts in red. Space pauses, left/right step
by 0.1 s, comma/period step one recorded frame, Home restarts and clicking the timeline seeks. Runs save a CSV, matching JSON and a compressed `.game.npz` file in the ignored
simulation/runs directory. Keep all three files together. Each game frame contains
red and blue hinge angles in radians, the held count and XYZ centres in inches
in `native/src/field.xml` piece order. New recordings also have an `outtake` array containing
measured RPM, target RPM, motor power, transfer power, modeled gate position
and cumulative shots released. The `rotors` array holds shaft angles in radians
for the flywheel, counter-rollers and transfer surfaces. The `mechanism` array holds the arm angle,
ramp angle and roller spin in radians for each frame. Older two-file replays show the initial field layout.
New recordings include a `drive` array with six columns per frame. These
are terminal volts, BRAKE (1) or FLOAT (0), and applied FL, FR, BL, BR
duties before wheel scaling. These can lag the CSV commands. The JSON
records model inputs and overrides add suffixes to the filenames.
A repeat replaces the same named run. Use --label to keep separate trials.
Metadata includes the projected robot outline, so keep CAD-derived runs private.

## Try the flower regression

Coordinates are inches from the back and right walls, with the alliance wall at
y = 144. The initial heading is zero toward +X. Each --via X Y DEGREES drives
a straight leg holding the previous heading, then turns in place. A waypoint at
the current position can turn without translating. Use --seconds to limit a run.
A controller timeout or --fail-on-contact failure still saves a replay.

```sh
# Expected to fail on the flower base
./simulation/run route --start 10 131 --via 108 136 0 --seconds 2 --fail-on-contact --label flower-direct
./simulation/run replay simulation/runs/flower-direct-measured.csv

# Same destination, with room to pass
./simulation/run route --start 10 131 --via 30 122 0 --via 66 122 0 --via 108 136 0 --fail-on-contact --label flower-clear
./simulation/run replay simulation/runs/flower-clear-measured.csv
```

## What runs where

The Gradle simulate task loads DesktopSim from the debug unit test classpath.
It starts the Rust executable as a subprocess. Each frame supplies relative pose, field
velocity, stick inputs and button states. SimRobot runs Robot.cycle(), Pedro
with the competition Foresight configuration, Ivy and the existing fake FTC
devices. It applies Pedro’s wheel power cache threshold and returns normalized drive commands and intake, transfer, gate and flywheel outputs.
Desktop input bindings exercise subsystem commands directly. Android OpMode
lifecycle and the full DriveTeleOp are outside this harness. Existing Java unit tests retain their fast SimForesight model.

MuJoCo advances the planar chassis and 3D pieces in 2 ms increments,
using 0.5 ms substeps while Pollen passes through the launcher. Controller time is
real elapsed time, with a nominal 5 ms loop. A stall over 50 ms drops excess
physics time. Repeated runs can vary slightly. The field uses approximate solid
keep-outs for both HIVEs. Each of the four flowers is two boxes from the CAD
figures in `PlannedRoutineFlowerTest` (distances along the approach, from the
near wall): a front plate 0.4 in high from the base's front edge at 137.53 in
to the bottom Pollen's front at 138.64 in, an opening at floor level where that
Pollen rests (140.04 in), and a full-height rear support from 141.22 in to
142.66 in, all across the 6.07 in base width. The chassis or a ramp lowered too
far hits the plate; the lip at `FLOWER_RAMP_POSITION` passes over it into the
opening. Contacts with either part report as the flower's name, and maps and
route checks draw the whole footprint. Full-power translation
speeds follow the team's AutoTune measurements. Mass, yaw inertia, acceleration,
friction, turn speed and velocity response are provisional. The current model
applies body forces without simulating individual mecanum rollers. Odometry
defaults to ideal. Optional delay and distance scaling affect sensor readings
only. The simulator has no rendered camera feed yet.

## Verification

```sh
cargo test --locked --manifest-path simulation/native/Cargo.toml
simulation/.venv/bin/python -m unittest discover -s simulation -v
simulation/.venv/bin/python simulation/check_runs.py -v
./gradlew :TeamCode:testDebugUnitTest
```

The Rust tests exercise MuJoCo, recording round trips and, on macOS,
offscreen rendering. They need neither Java nor private CAD. The optional
Python tests cover offline import and run the JVM against the native simulator
to check saved results. They use the converter environment above. The final
command runs the team’s JVM suite.

### Continuous integration

The Robot simulation workflow runs three parallel jobs on Ubuntu 24.04 (JVM unit
tests, simulator Python tests, and MuJoCo end-to-end checks) on pushes to
`master`, pull requests and manual runs, cancelling superseded PR runs. It uses
the measured body without private CAD. `check_runs.py` resolves the Java
classpath once via `:TeamCode:simulateClasspath` and runs scenarios in parallel
(use `-j 1` for serial execution). Both Gradle jobs use `gradle/actions/setup-gradle`
with `--build-cache`, so unchanged `FtcRobotController` and `TeamCode` compile
tasks (and unchanged unit-test results) come from cache. The cache is saved on
`master` and restored on pull requests. `.github/gradle/fixed-build-time.gradle`
pins `BuildConfig.APP_BUILD_TIME`, which otherwise changes on every build and
defeats the cache. On failure, download the `simulation-runs`
artifact within seven days and extract it into `simulation/runs/`. Keep the CSV,
JSON and game NPZ together, then run e.g.
`./simulation/run replay simulation/runs/auto-red-audience-measured.csv`.

The four planner scenarios check recorded contacts after the run so that a
known contact cannot hide failures in pickup, shooting or parking. Any flower
contact fails nominal runs: with the flower bases modelled, the planner's extra 3.5 in
of reach at `FLOWER_RAMP_POSITION` carries the lip over the front plate and
under the bottom pollen with ~0.3 in clearance to the rear uprights (under the
0.995x odometry under-read test, the lip touches the far-flower rear support
during the collect window and stops on the stall guard). Audience starts also brush the alliance wall during the tape
sweep. That contact may span at most 0.8 s and must end within 0.2 s of the
next decision. These limits describe the current simulation and do not
establish safe clearance on the robot. Use `--fail-on-contact` on an individual
run for strict detection. Revisit this allowance when changing the sweep.

The red audience check requires over 0.2 in of back-wall clearance through
the lane entry, at least two physical pickups and a shot for every collected
piece. The 0.875 in nominal gap is smaller during lateral overshoot, and the
number collected varies with transfer timing.

## Optional private CAD

From the repository root, try `./simulation/run wall --body Assembly` or
`./simulation/run turn --body Drivetrain`. These read the hulls generated by the offline converter.
The intake end (GLB +Z) is robot forward and GLB +X is left. The
simulator excludes articulated parts from the fixed Assembly hull. The
standalone footprint report still measures the complete exported pose.
The full outline is longer than the measured robot. Some near-wall starting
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
