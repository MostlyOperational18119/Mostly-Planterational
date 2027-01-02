# CLAUDE.md

## What this repo is

The **FTC SDK** (`FtcRobotController`) plus team code for **BIOBUZZ**, competing in the
**FIRST Tech Challenge 2026–27 season**.

`FtcRobotController/`, `build.common.gradle`, `libs/`, `doc/`, and the (very large)
`README.md` come from FIRST's upstream
[FtcRobotController](https://github.com/FIRST-Tech-Challenge/FtcRobotController) repo
(currently v12.0). **Don't edit them** unless a task is specifically about
upgrading the SDK — keeping them pristine is what makes SDK updates mergeable.

All team code lives in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
├── Robot.java        Subsystem registry + the loop contract (startCycle/read/update/
│                     execute/write/telemetry). OpModes call robot.cycle().
│                     aimError() — vision's aim corrected for the turn since capture;
│                     shotDistance() — distance to the up CELL, last sighting held;
│                     DEBUG_TIMING per-phase timing line
├── subsystems/       Drive.java — Pedro Follower wrapped as a requirable subsystem; manual
│                     drive from three axes or one DrivePowers supplier (teleopDrive, suspends),
│                     robotCentric (ends when interrupted, for routines)
│                     Intake.java — one open-loop motor ("intake"), collect/eject/off; its encoder
│                     feeds PickupDetector: sensedHeld() raises the planner's held count,
│                     knownFull() ends collecting at 4 (ACT_ON_COUNT, Panels, switches both off)
│                     Transfer.java — open-loop motor ("transfer") lifting pollen into the
│                     flywheel, feed/reverse/off
│                     Outtake.java — flywheel ("outtake"), velocity control in write();
│                     SHOT_POINTS distance→rpm table, voltage compensated.
│                     spin/spinFor/spinAt/off, atSpeed/readyToFeed
│                     Battery.java — battery voltage, sampled every 100 ms (not bulk data)
│                     Vision.java — HIVE CELL clusters relative to the robot; which CELL is up
│                     Mirror.java — other robots (RobotTracker) and floor balls (BallMap) from
│                     the mirror camera, placed with the pose at each frame's capture (Robot
│                     calls track() after follower.update()); setFieldMap for planner autos
│                     (field.FieldMap.mirrorFieldMap); nearestCollectible(alliance, x, y)
├── vision/           VisionSource (interface) / LimelightSource (the only Limelight3A user)
│                     VisionSample — LLResult reduced to per-tag robot-frame positions
│                     ClusterFit — cluster centre from 2–4 of its tags; CellSighting
│                     FieldFrame — FTC field frame (m, centre) ↔ Pedro (in, corner)
│                     MirrorFrame — decodes the mirror camera's packed Python output (format v3:
│                     floor balls, obstacles with edges to ~1°, red/blue ROBOT SIGN candidates
│                     standing on obstacles, hopper) in image terms
│                     MirrorSource / LimelightMirrorSource / MirrorSample — the mirror pipeline's
│                     output; LimelightSource.ROLE picks APRILTAGS or MIRROR for our one Limelight
│                     MirrorCalibration — mirror pixel radius → floor inches (measured table),
│                     image angle → robot bearing (forward angle, mirror flip, camera offset);
│                     ballDistance corrects for a ball's centre height with the dome height
│                     FieldMap — walls + fixed structures (HIVES) as rectangles, pose's frame
│                     RobotTracker — other robots from the camera's obstacles, no signs needed:
│                     map vetoes structure, pieces re-joined in inches (a grey robot's corners
│                     come as separate pieces), alpha-beta tracks (separate range/cross gains),
│                     closing speed + time to contact; signs vote alliance.
│                     Tracks are shown in telemetry; nothing acts on them yet
│                     BallMap — piece map of floor balls in the pose's frame: kept while out of
│                     view (behind a robot, mast mask, blind ring, beyond the 8 sent), dropped
│                     after 3 misses in plain view or when we drive over it; nearestCollectible
│                     = pollen or own nectar, clear of the opponent's (isCollectible, shared).
│                     Used by CollectRoutines, the planner's floor balls and the TeleOp assist
├── field/            Cell.java — the four HIVE CELLS and their tag IDs (manual §9.9)
│                     Alliance.java
│                     FieldMap.java — the field in the alliance frame (x from the back wall,
│                     y = 144 − from the alliance wall; one map for both alliances): HIVES as
│                     keep-outs, LOADING ZONE, starts, shot spots, pickups, park; robot size;
│                     mirrorFieldMap (walls + HIVES for Mirror), ballReachable, hitsObstacle
│                     GameRules.java — rules decisions check (clock, possession limit 4,
│                     preload, PARK); lists the rules still to encode for a TeleOp planner
│                     Router.java — shortest route round the HIVES (grown by the robot's radius);
│                     a start/goal inside a grown box may leave it, but never across the HIVE
├── util/             Subsystem.java (the periodic hook Ivy lacks)
│                     HubManager.java / LynxHubs.java (bulk-cache control)
│                     LoopTimer.java, WriteGate.java, Timeouts.java, Fork.java
│                     Aim.java — bearing / turn / distance to a goal, pure math
│                     PoseHistory.java — wall-clock-keyed poses: heading for latency correction,
│                     whole pose for placing mirror frames
│                     AimController.java — chassis aim law (P + kS, capped), Panels-tunable
│                     PickupDetector.java — balls held from the intake motor's speed, normalized
│                     to 12 V: transient dips count, sustained slowdowns read LOADED (2+) / FULL
│                     (4); calibrated on the robot's "Intake Test" CSV traces (2026-12-31)
│                     ShotMap.java — launch speed by distance, interpolated measured table
│                     RangeController.java — drives to the shooting distance on vision range
│                     ChaseController.java — steers the intake (front, INTAKE_DIRECTION 0) onto
│                     a floor ball, Panels-tunable
│                     ChaseTarget.java — keeps a chase's target ID unless another ball is
│                     SWITCH_MARGIN_IN closer; find(pieces, id)
├── pedroPathing/     Constants.java — Pedro 3 configs (drivetrainConfig, localizerConfig,
│                     foresightConfig), createFollower, LOCALIZER_INSTALLED, FORESIGHT_TUNED
│                     StubLocalizer.java — fixed pose, for a chassis without odometry
│                     UntunedAlgorithm.java — stands in for Foresight when FORESIGHT_TUNED is false
│                     Tuning.java — @Tuner registrations for the AutoTune webpage
│                     procedures/ — AutoTune procedures, copied unchanged from the Quickstart
├── routines/         TestRoutines.java — routine trees as static factories (§8.2)
│                     ShootingRoutines.java — aimAndShoot: aim on vision, then feed;
│                     teleopShoot: hold-to-shoot (aim + drive to range + feed when ready);
│                     shootIfUp / rangeAndShoot: range and shoot if the target CELL is up
│                     Planner.java — pure decision: top up from a near floor ball / shoot /
│                     collect at a preset pickup / collect a floor ball / carry / park, from
│                     pose, time left, pieces held (estimated), which CELL is up and the
│                     mapped floor balls (Situation.balls; none = the plan without them)
│                     held = bookkept count, raised to the intake encoder's (fuseHeld)
│                     PlannedRoutine.java — runs the planner's steps, building each path when
│                     it decides; never turns within a robot radius of a wall. Floor balls
│                     from Mirror at each decision; a ball is chased directly when near and
│                     clear, else a path stops BALL_APPROACH_IN short first; a ball whose
│                     chase comes back empty is skipped until one is collected
│                     CollectRoutines.java — chases mapped floor balls with the intake running
│                     and its servos set for the ball (setWall at the end): collectNearest,
│                     collect(count, timeout); collectBall(id) for the planner, ending if the
│                     ball goes, an obstacle is ahead (LOOKAHEAD_IN) or it stalls (STALL_MS)
├── auto/             TestAuto.java — "Test: Out and Back", step 5 of §10
│                     AimAndShootAuto.java — "Test: Aim and Shoot", no localizer needed
│                     TestPaths.java — TestAuto's Paths, built at init
│                     AutoBase.java — shared autonomous lifecycle and failure containment
│                     RedPlannerAuto / BluePlannerAuto — "Red/Blue: Planner": the planner
│                     autonomous (PlannerAutoBase): start picked with dpad left/right in init,
│                     previews the first decision from what vision sees (PlannerAutos.firstPlan)
└── teleop/           DriveTeleOp.java — driver control on the loop contract; hold Y to shoot,
                      hold left trigger for the floor-ball collect assist
                      ShotCalibration.java — measures the flywheel, records SHOT_POINTS
                      IntakeServoCalibration.java — tunes intake and ramp presets on the robot
                      DriveMotorTest.java — one drive motor at a time (disabled)
                      HeadingTest.java — "Test: Heading": Pinpoint heading sign vs the turn
                      command (a mismatch makes heading control spin), and straight-line drift
                      HardwareCheck.java — inventory and one-device testing for a new robot

limelight/            mirror_pipeline.py — Limelight 3A Python pipeline for the omnidirectional
                      mirror camera (paste into the Limelight UI; this copy is the source of truth).
                      Obstacles (robots) start where the floor stops looking like floor, or where
                      vertical edges start — they image as radial lines, so a robot the floor's
                      colour, or facing us with its signs out of view, still shows.
                      Output: 32 packed 24-bit integers, because LLResult.getPythonOutput() keeps
                      only 32 — the format is in its docstring and MirrorFrame; change both.
                      test_mirror_pipeline.py — synthetic-image tests (numpy + opencv-python-headless
                      in a venv; see its docstring); `golden` prints MirrorFrameTest's input

TeamCode/src/test/java/org/firstinspires/ftc/teamcode/
├── sim/              SimRobot (real Robot + Follower over fakes), SimDrivetrain,
│                     SimLocalizer, SimForesight, FakeMotor, FakeVisionSource; with a
│                     MirrorWorld, a FakeMirrorSource camera and balls picked up when driven over
├── util/             tier 1: WriteGate, LoopTimer, Timeouts, Aim, AimController,
│                     PoseHistory, ShotMap, PickupDetector, RangeController, ChaseController, ChaseTarget
├── vision/           tier 1: FieldFrame, ClusterFit, MirrorFrame (against the script's golden output),
│                     MirrorCalibration, RobotTracker, BallMap (on MirrorWorld: rays cast against
│                     simulated robots, walls and structures, balls in front of them, encoded as
│                     the script would)
├── field/            tier 1: CellTest (tag IDs against the manual), FieldMapTest, RouterTest
├── auto/             tier 1: PlannerAutosTest (init preview changes with the up CELL)
├── subsystems/       tier 2: IntakeTest, TransferTest, OuttakeTest, DriveTest, VisionTest,
│                     BatteryTest, MirrorTest (pose at capture, stale/foreign frames, balls)
├── routines/         tier 1: PlannerTest; tier 2: TestRoutinesTest, ShootingRoutinesTest,
│                     PlannedRoutineTest (incl. routing round a HIVE to a mapped ball, skipping
│                     one the chase can't reach), CollectRoutinesTest
└── RobotTest.java    tier 2: aimError latency correction, phase timing
```

`Drive`, `Intake`, `Transfer`, `Outtake` and `Vision` are the whole robot (plus `Battery`,
which only reads the voltage). Every step of the
architecture doc's implementation order (§10) has code; what is left needs the robot:

- **Step 1:** the ≤ 6 ms median loop has never been measured on hardware. Turn on
  `Robot.DEBUG_TIMING` (Panels) for the per-phase breakdown.
- **Step 3:** the flywheel is the closed-loop subsystem. The hood is fixed, so the launch
  speed is chosen by distance: `Outtake.spinFor` looks up `SHOT_POINTS` (a measured
  distance→rpm table, interpolated, ends held) with the Limelight's distance to the up CELL
  (`Robot.shotDistance`, last sighting held while out of view). `SHOT_POINTS` is still empty,
  so in practice it runs **closed loop at a fixed `TARGET_RPM = 2450`**. `KV = 1/4350` is
  measured on the plated robot (`ShotCalibration`'s free-speed test), and the controller has an
  integral term (`KI`, active within `INTEGRAL_ZONE_RPM`) to remove what is left; feeding waits
  for ±`AT_SPEED_TOLERANCE_RPM`, held for `ShootingRoutines.GATE_SETTLE_MS`, before the out gate opens.
  `TICKS_PER_REV = 28`, `KP` and `KI` are still unverified/untuned. Its output is
  voltage compensated (× 12 V ÷ `Battery.volts()`), because intake current sagged the battery
  enough to drop shots; `SPIN_POWER`/`KV`/`KP` are therefore "at 12 V". The
  **"Calibrate: Flywheel and Shots"** OpMode (`ShotCalibration`) measures all of it, in the
  order in `Outtake`'s Javadoc. Planned: a Pinpoint fallback for the distance once the HIVE's
  field coordinates are known.
- **Step 5:** Pedro is tuned, so `TestAuto` can run; its on-robot run (wall-clock time and
  loop period) is still to do. Real routines need this season's field coordinates.
- **Step 6:** `AimAndShootAuto` runs without odometry; `ShootingRoutines.AIM_TIMEOUT_MS` and
  `FEED_MS` are placeholders.
- **TeleOp shooting works on the robot** — hold Y (`ShootingRoutines.teleopShoot`): with the
  flywheel at a fixed speed, the robot closes on the one range that scores
  (`RangeController.SHOT_DISTANCE_IN = 42`, measured, on the live vision distance) while
  aiming, and feeds once aimed (`ShootingRoutines.SHOOT_AIM_TOLERANCE_DEG`, deliberately
  wider than the aim controller's 1.5° deadband, or a robot resting just outside it never
  feeds), in range and at speed. Once feeding starts it latches until Y is released. The
  TeleOp status line's `shoot (Y): waiting on …` names whichever condition is blocking.
  Lateral tolerance (±12 in, per the team) is left to the driver's strafe. X is a manual
  flywheel+transfer toggle for when vision is unusable. Known limit: pollen bounces out at
  the fixed hood angle — mechanical, not code. Autonomous ranging (`rangeAndShoot`) only
  drives forward: every auto shooting spot has a wall just behind, and backing up rammed it.
  Closer than range counts as in range there, so it shoots from where it is.
- **Floor balls** (mirror camera, not yet driven: the domes have not arrived). TeleOp: hold
  the left trigger to chase the nearest mapped collectible with the intake running; the
  servos move only while it has a target, and with none the sticks drive as normal. Planner
  autos set the mirror's map to the field frame and collect floor balls when the rules above
  allow. `ChaseController`'s gains, `Planner.BALL_COLLECT_MS`/`CHASE_IN_PER_S` and
  `CollectRoutines.LOOKAHEAD_IN` are estimates to check on the robot.
- **Balls held** (intake encoder, `PickupDetector`): calibrated on bench traces, not yet run in
  a match. The planner plans with the larger of its bookkept count and `Intake.sensedHeld()`
  (the encoder starts at 0 with the preload aboard, so it only ever raises the count); chases,
  line sweeps and pickup dwells end on `Intake.knownFull()`; TeleOp rumbles once on full and
  the collect assist stops chasing. If the count misbehaves, `Intake.ACT_ON_COUNT = false`
  (Panels) takes it out of every decision; telemetry still shows it.
- **Step 7:** the latency correction is live now the Pinpoint is in, but untested on the
  robot; once it is, `AimController`'s gains can go up.
  `Robot.LATENCY_CORRECTION` (Panels) switches it off to rule it in or out. Aiming has
  hysteresis (`AimController.Settle`): once inside `TOLERANCE` (1.5°) it holds still until the
  error passes `REAIM` (3°, = the shot's tolerance) — without it the robot wiggled left and
  right at the start of autonomous, hunting across the deadband's edge.

## Libraries

Declared in `build.dependencies.gradle` (Maven Central, plus `https://mymaven.bylazar.com/releases`
for Panels and `https://repo.dairy.foundation/releases` for Sloth):

| Dependency | Version | Purpose |
|---|---|---|
| `com.pedropathing:revhub` | 3.0.2 | **Pedro Pathing 3** — follower, Foresight, Mecanum, Pinpoint (brings `com.pedropathing:core`) |
| `com.pedropathing:tuning` | 1.0.3-beta.1 | **AutoTune** — robot-hosted tuning webpage (needs Sloth from `repo.dairy.foundation`). 1.0.2's scanner NPEs on the first `@Tuner`, leaving the page empty |
| `com.pedropathing.ivy:core` | 1.1.1 | **Ivy** — command/scheduler framework |
| `com.bylazar:fullpanels` | 1.0.19 | Panels dashboard (`PanelsTelemetry`) |

### Pedro Pathing

Path-following and localization library used for both autonomous and TeleOp driving.
**Version 3** — a ground-up rewrite of 2.x, not an upgrade: `com.pedropathing.math.Pose`
(`x()`/`heading()`, heading normalised to [0, 2π)), `Path` built with
`Paths.line(a, b).constant(h)`, and a `Follower(Localizer, Drivetrain, Algorithm)` driven by
four mode changes — `follow`, `hold`, `manual`, `stop` — none of which touches hardware
(motors are written in `follower.update()`). Configured in `pedroPathing/Constants.java`.

Drive motors are `motorFL`/`motorFR`/`motorBL`/`motorBR` (`Mecanum`, directions verified on
the robot; its `CachedMotor`s gate writes). Localization is a **goBILDA Pinpoint** (I2C
`"pinpoint"`, two 4-Bar pods, both directions FORWARD). The pod offsets are the Pinpoint
Tuner's output — x pod −3.5 in, y pod −0.5 in — not the tape-measured −3.0 / 0.0. Building
the localizer recalibrates the Pinpoint IMU and sleeps 500 ms — init only, robot still.

**Tuning is AutoTune**, a webpage the Robot Controller hosts at
`http://192.168.43.1:10158` (starts with the app; Panels stays on 8001). `Tuning.java`
registers its procedures with `@Tuner`; each prints Java to paste into `Constants`. Order:
Mecanum Tuner → Pinpoint Tuner → Foresight Tuner → Tests. Re-run the affected tuners after
any drivetrain, pod or weight change.

**Pedro is tuned**: `drivetrainConfig`, `localizerConfig` and `foresightConfig` hold
AutoTune's output, and `Constants.FORESIGHT_TUNED = true`. Paths, `turnTo`/`hold`,
`TestAuto` and the TeleOp A-button snap are all live. The flag stays as a switch: Foresight
cannot be constructed without its measurements, so setting it `false` (say, after clearing
`foresightConfig` to re-tune) puts `UntunedAlgorithm` in its place — manual driving still
works, following/holding commands zero power, and anything checking
`Constants.canFollowPaths()` refuses.

`Constants.LOCALIZER_INSTALLED` (`true`) is the same kind of switch for odometry: `false`
puts `StubLocalizer` in, for a chassis without pods.

The Pinpoint is an I2C device, read inside `follower.update()` (phase 3) — the one I2C read
the loop budget accepts. Check the `update` figure in `Robot.DEBUG_TIMING`'s phase line.
The other non-bulk read is the battery voltage (`VoltageSensor.getVoltage()` is its own hub
transaction, `LynxGetADCCommand`): `Battery` samples it once per 100 ms in phase 2, so it
shows in the `read` max, not the median.

Docs: <https://pedropathing.com/docs/pathing> ·
[Quickstart](https://github.com/Pedro-Pathing/Quickstart) (source of `procedures/`)

### Limelight 3A (vision)

Computer vision runs **on the camera, not on the Control Hub.** The Limelight 3A executes the
AprilTag/neural pipeline on its own processor and returns a finished result over
Ethernet-over-USB. Driver: `com.qualcomm.hardware.limelightvision.Limelight3A`, shipped with
the SDK — no extra dependency.

Two things matter when writing code against it (both verified in the SDK 12.0 sources):

- The driver runs **its own polling thread** (`ScheduledExecutorService`, 100 Hz by default)
  and stores the result in a `volatile` field. `getLatestResult()` just reads that field, so
  it is free to call on the control thread. Do **not** write a second vision thread.
- **Every other method is a blocking HTTP call.** `pipelineSwitch()` and `getStatus()` block
  up to 100 ms; `updateRobotOrientation()` — required per frame by MegaTag2 — is a POST with a
  **15-second** read timeout. On the control thread that is a worse stall than anything in
  last season's code. Init-time only, or a dedicated background thread. See architecture §7.3.

**BIOBUZZ: no botpose (MegaTag1 or 2).** Every tag (IDs 30–45) is on a HIVE CELL, and each
HIVE is a seesaw that tips ±30° during the match (manual §9.6, §9.9). A field-map solve is
only right while every HIVE sits as the map assumes, and there are no fixed tags to fall back
on. So `LimelightSource` passes each tag's **robot-relative** position
(`getTargetPoseRobotSpace()`), `ClusterFit` fits a CELL's row of four tags (offsets ±2.75,
±6.5 in) into a cluster centre from ≥ 2 of them, and `Vision` exposes per-CELL
`CellSighting`s (bearing, floor distance, height) plus `upCell(alliance)` — the CELL to
launch into. Both CELLS' clusters face down in either state; the up one is ~15 in higher,
so height decides (`UP_CELL_MIN_HEIGHT_IN`, derived from the manual's drawings). Age is
measured from the shutter (`parsedAt − capture − targeting latency`). Vision does **not**
localize the robot; field pose comes from the Pinpoint alone.

**Aiming turns the whole robot — there is no turret.** The flywheel is fixed to the chassis.
`Vision.aimError(alliance)` is the turn (radians, CCW +) that puts the launcher's line of fire
through the alliance's up CELL; `Drive.aimedTeleopDrive` servos it to zero through
`AimController` while the driver keeps translation, falling back to the turn stick when the
target is out of view. It closes the loop on the vision measurement, so it needs no
odometry. In `DriveTeleOp`: alliance chosen in init (X blue, B red), right trigger held to
aim, Y held to aim, drive to range and shoot. The flywheel fires straight forward from the robot's centreline (confirmed from the
CAD: `AimController.LAUNCH_DIRECTION = 0`, `LAUNCHER_LEFT_OFFSET_IN = 0`), so aiming points
robot forward at the target. The gains are untuned starting points, live-editable in
Panels. Vision lag (~30–50 ms) limits the gains. `Robot.aimError` corrects for it by
subtracting the heading change since the frame's capture (`PoseHistory`, wall-clock
keyed like the Limelight's timestamps). It depends on the Pinpoint's heading; on
`StubLocalizer` the change is always zero and the correction does nothing.

Camera-side setup (verified on the robot): an AprilTag pipeline at index 0 (36h11, full 3D,
tag size **82 mm** — the black square, measured; matches the manual's 3.25 in), and the
camera's mounting entered in the Limelight UI (front-right, pitched up 45°, yaw/roll 0) so
robot-space z is height above the floor. The robot config must name it exactly `limelight`,
or `LimelightSource` silently falls back to no camera and telemetry shows `OFFLINE`.

**One Limelight, two jobs.** `LimelightSource.ROLE` (read at init) gives it to `Vision`
(`APRILTAGS`, pipeline 0) or to `Mirror` (`MIRROR`, the Python pipeline at
`LimelightMirrorSource.PIPELINE`, a placeholder 1). The other then reads `OFFLINE`. With the
mirror, aiming falls back to the turn stick, until the AprilTags move to a webcam.
`Mirror`'s calibration (`CALIBRATION_TABLE`, forward angle, flip, dome offset, `DOME_HEIGHT_IN`) is placeholders
until the domes arrive.

**`t6t_rs` does not follow Limelight's docs.** The docs say robot space is x forward / y
right / z up; on our camera the values arrive in camera-style axes (x right / y down /
z forward) with the mounting applied. With the docs' mapping a CELL straight ahead read a
~+90° aim error and its height as its distance. `LimelightSource.CAMERA_STYLE_AXES = true`
(Panels-editable) maps forward = z, left = −x (`LEFT_SIGN = −1`), up = −y. Verified: with
the robot facing a CELL it reads `fwd 40.1 left 0.2 up 45.5 … +0.4° spacing x1.00`. The `spacing` figure on
each CELL line is the fit's measured/true tag spacing (rejected outside 0.75–1.25); ~1.00
means tag size and `Cell` offsets match the field. Under `TOO_FEW_TAGS` telemetry lists the
tag IDs seen and why each CELL's fit failed. The up CELL measured 45.5 in (manual-derived
estimate 49); `UP_CELL_MIN_HEIGHT_IN = 41.3` still separates it from the down CELL but has
not been checked against a measured down CELL. `FieldFrame` copies Pedro 2's
`FTCCoordinates.convertToPedro` (Pedro 3 has no FTC-frame conversion) and is unverified.

Docs: <https://docs.limelightvision.io/> ·
[FTC setup](https://docs.limelightvision.io/docs/docs-limelight/getting-started/ftc)

### Ivy

Pedro's command framework (`com.pedropathing.ivy`) — commands, command groups, and a
**static, single-threaded, cooperative** `Scheduler`. Key points when writing code against it:

- `Scheduler.reset()` **must** be the first line of `runOpMode()` — its state is static and
  leaks between OpModes.
- `Scheduler.execute()` is called once per loop iteration; it gives each running command one
  `execute()` turn. **Nothing may block** — a blocking command blocks the whole robot.
- `Scheduler` is **not thread-safe.** Never call `schedule()` / `cancel()` off the control
  thread (this matters for vision).
- Composition: `Groups.sequential/parallel/race/deadline/repeat/loop`,
  `Commands.instant/waitMs/waitUntil/infinite/branch/match/lazy`.
- Since 1.1.0 Ivy is split into `com.pedropathing.ivy:core` (Pedro-independent; what we use)
  and `:pedro` (`PedroCommands`, for Pedro 3). Ivy 1.0.0 must not be used with Pedro 3: its
  `Commands.waitMs` was built on Pedro 2's `Timer` and throws `NoClassDefFoundError`.
- Requirements are `Set<Object>` (use the subsystem instance) with `priority()` plus
  `InterruptedBehavior` / `ConflictBehavior` / `BlockedBehavior`.

Docs: <https://pedropathing.com/docs/ivy>

**Ivy has no subsystem abstraction and no periodic hook** — the read/compute/write runtime
around it is ours to build. See the architecture doc.

**Known bugs in Ivy 1.1.1** (verified in source; its core is 1.0.0's apart from `waitMs` —
full list and mitigations in the architecture doc, §2.1):
- `PedroCommands` (the `:pedro` module, not a dependency here) still declares **no
  requirements** and **no `end()`**, has no `turnTo`, and `hold(follower)` captures the pose
  when the command is *built*. `Drive` implements `follow`/`turnTo`/`hold` itself — always go
  through `Drive`'s factories.
- `Command.proxy()` has an inverted `done()` condition — don't use it.
- `Sequential` starts its next step one cycle after the previous one ends (it checks
  `done()` before `execute()`); each nesting level of groups adds a cycle at boundaries.

## Architecture

**Dynamic auto** (the planner: `FieldMap`, `Router`, `Planner`, `PlannedRoutine`): status, what
to measure first and known limits are in
[`docs/dynamic-auto-handoff.md`](docs/dynamic-auto-handoff.md).

**[`docs/architecture/autonomous-command-architecture.md`](docs/architecture/autonomous-command-architecture.md)**
is the design document for the Ivy + Pedro autonomous stack. Read it before writing
subsystem, command, or OpMode code.

It specifies the non-blocking loop contract, the `Subsystem`/`Robot` layering, latency
budgets (bulk caching, write gating), how to overlap mechanism motion with path following,
continuous background aiming, Limelight 3A integration and vision-latency correction, and the
Ivy caveats to work around.

The short version — these are hard rules for new code:

1. **Never block.** No `sleep()`, no `while (motor.isBusy())` on the control thread.
2. **Hardware I/O only in `Subsystem.read()` / `write()`.** Commands mutate setpoint fields.
3. **Every command declares `.requiring(subsystem)`.**
4. **Every wait has a timeout.**
5. **Default to `parallel` / `deadline`; `sequential` is a deliberate choice.**
6. **Build `PathChain`s at init, never mid-routine** — except `PlannedRoutine`, which builds
   a few straight legs at each *decision point* (never per loop).
7. **On the control thread, the only `Limelight3A` calls are `getLatestResult()` and
   `isConnected()`.** Everything else blocks.

Motivation: in the 2025–26 season, non-drivetrain mechanisms were driven synchronously,
which starved `follower.update()` and made aiming act on stale pose estimates. The whole
design exists to make sensor→actuator latency exactly one (short) loop period.

## Build

```bash
./gradlew :TeamCode:assembleDebug        # build the team code APK
./gradlew :TeamCode:compileDebugJavaWithJavac   # fast compile check
./gradlew installDebug                   # deploy to a connected Robot Controller
```

Android Gradle Plugin 9.4.0, Java 8 source/target, `minSdk 24`, `compileSdk 30`.
`minSdk 24` means `java.util.function` and `java.util.stream` (which Ivy uses heavily) are
available without desugaring.

Verify changes compile, then check the loop-timing telemetry on the hardware. See
**Testing** below for what can and cannot be tested off the robot.

## Testing

```bash
./gradlew :TeamCode:testDebugUnitTest      # tiers 1 and 2, ~10 s, no robot needed
```

Tiers 1 and 2 below exist; tier 3 does not. This section records what was measured about the
obstacles, because the shape of the harness follows from it.

### Why the FTC SDK resists unit testing

The SDK ships as Android AARs, so anything that touches the Android runtime cannot load in a
JVM unit test. Verified against the SDK 12.0 sources:

| | Loads on a plain JVM? |
|---|---|
| `DcMotorEx`, `DcMotor`, `Servo`, `HardwareDevice`, `Telemetry` | **Yes** — plain interfaces, no `android.*` imports |
| Pedro `core` (`Follower`, `Localizer`, `Drivetrain`, `Pose`, `Path`, Foresight) and Ivy `core` | **Yes** — ordinary Java jars |
| `HardwareMap` | No — requires an `android.content.Context` and `com.qualcomm.robotcore.R` |
| `LynxModule` | No — concrete class over USB/RS-485 comms |
| `LinearOpMode` / `OpMode` | No — extends `OpModeInternal`, needs the app's event loop |

So the untestable surface is small and well-defined: **`HardwareMap`, the hubs, and the
OpMode base class.** Everything else our code is built from already runs headless.

### What the current code does about it

These are deliberate choices in the shell, not accidents — keep them when adding subsystems:

1. **`Robot` has a hardware-free constructor**, `Robot(HubManager, Follower, Battery, Intake,
   Transfer, Outtake, Vision)` —
   one parameter per hardware-backed subsystem — with
   `Robot.fromHardwareMap(hw)` as the competition path. A `HardwareMap` never reaches
   anything below that factory.
2. **New subsystems take their devices, never a `HardwareMap`** — `new Lift(DcMotorEx motor)`
   plus a static `fromHardwareMap` factory that does the lookups. `DcMotorEx` is an
   interface, so the constructor-injected form is testable and the factory is the only
   untestable line.
3. **Bulk caching sits behind `HubManager`**, so `LynxModule` is confined to `LynxHubs`;
   tests pass `HubManager.NONE`. Likewise `Limelight3A`/`LLResult` (built on Android's
   `org.json`, a stub on the JVM) are confined to `LimelightSource` behind `VisionSource`;
   tests pass `VisionSource.NONE` or a `FakeVisionSource`.
4. **The loop lives in `Robot.cycle()`, not in the OpMode.** OpModes are ~20 lines of glue.
   Anything that can call `cycle()` in a `for` loop can run the robot.
5. **Pure logic has zero SDK imports** — `LoopTimer` (clock injectable), `WriteGate`,
   `Timeouts`. These need nothing but JUnit.

Point 4 plus point 1 turns out to be enough for real tests today. `Follower`'s public
constructor takes `(Localizer, Drivetrain, Algorithm)` — all three interfaces from Pedro's
plain `core` jar. A hand-written fake localizer and a recording drivetrain give a **simulated robot with no
Android and no mocking framework at all.** This was confirmed by spiking it: the team code
compiles with plain `javac`, and a headless harness scheduling `drive.teleopDrive(...)` and
calling `robot.cycle()` in a loop drives the fake drivetrain, gets preempted by
`drive.turnTo(0)`, and resumes driver control when the turn completes — the full
requirement/suspend/resume path, off the robot.

### The three tiers, in the order they should be built

1. **Pure logic** — `LoopTimer`, `WriteGate`, `Timeouts`, and any aim/geometry math. JUnit
   only. Nothing blocks this today.
2. **Simulated robot** — fake `Localizer` + recording `Drivetrain`, subsystems built from
   mocked SDK interfaces, routines stepped with `robot.cycle()`. Asserts the things that
   actually go wrong: a routine that never finishes, a command that ends without releasing a
   requirement, two commands fighting over an actuator, a missing timeout.
3. **Stub SDK** *(the later project)* — headless `HardwareMap`, hubs and `LinearOpMode` so
   OpModes themselves can run. Tier 2 covers everything below the OpMode, so this only buys
   the last glue layer — worth scoping against Robolectric, which solves the same problem by
   supplying an Android runtime instead of a stub. The hazard to design around is classpath
   collision: a stub sharing fully-qualified names with the real AARs must *replace* them on
   the test classpath, not sit alongside them.

How it is set up: JUnit 4.13.2, declared in `TeamCode/build.gradle` (not
`build.common.gradle`, which stays upstream-pristine). No mocking framework —
`sim/FakeMotor` fakes `DcMotorEx` with a `java.lang.reflect.Proxy`, and
`returnDefaultValues` has not been needed. `SimLocalizer` integrates over **real** time
because the follower times its own loop with `System.nanoTime()`, so tier-2 tests take as
long as the motion they simulate (a 24 in leg ≈ 1 s). The sim runs the real Foresight on
`SimForesight`'s config — numbers matched to the sim, not the robot. The simulated
drivetrain has no inertia: it proves routines terminate and hand the drivetrain over
correctly, not that Foresight is tuned.
When adding a subsystem, give it an `XTest` beside `IntakeTest` and a `FakeMotor` in
`SimRobot`. Still open: whether tier 3 is a stub SDK or Robolectric.

None of this replaces the loop-timing telemetry check on the hardware — a test can prove a
routine terminates, but only the robot can tell you the loop held 6 ms.

## Conventions

- OpModes are annotated `@Autonomous` / `@TeleOp` with an explicit `name` and `group`.
- Package by role: `subsystems/`, `commands/`, `routines/`, `auto/`, `teleop/`,
  `pedroPathing/`, `vision/`, `field/`, `util/`.
- Field-unit convention follows Pedro (inches, radians) — heading in **radians** at API
  boundaries; convert only for display.

## Recording decisions

The team notebook, **`../Mostly-Noterational`** (GitHub `MostlyOperational18119/Mostly-Noterational`),
is where every subteam's work and decisions go, for the engineering portfolio. **Whenever a notable
programming decision is settled in a session** — an approach chosen over alternatives, one tried and
dropped, a measurement that changes the design (like choosing launch speed from a distance table
because the hood is fixed) — record it there with the **`record-decision`** skill
(`.claude/skills/record-decision/`), without waiting to be asked. Committing and pushing notebook
entries is pre-authorized; commits and pushes in *this* repo still need the user to ask.
