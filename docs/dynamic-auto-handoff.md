# Dynamic auto: handoff notes

Branch `feat/dynamic-auto`, started 2026-12-12 from `master` (after the plated bring-up, #17).
Why it was done this way, and the options turned down, are in the team notebook:
`Mostly-Noterational/decisions/2026-12-12-autonomous-planner-over-field-map.md`.

## What it is

The old autos are fixed routes: lists of offsets from one assumed start pose, sized for an
18 in robot. They broke whenever the start or the robot changed. The planner instead knows
where things are on the field, and decides at each step what to do next.

| File | Job |
|---|---|
| `field/FieldMap.java` | The field in the **alliance frame**: x = inches from the back wall, y = 144 − inches from the alliance wall. It is one map for both alliances, because blue's field is red's turned 180°. It holds both HIVES as keep-outs, the LOADING ZONE, the two starts, a shooting spot for each CELL, the pickups (back-wall line, near flower against the alliance wall, far flower), the park spot and the robot's size. |
| `field/GameRules.java` | The rules the decisions check: the 30 s clock, possession limit 4, preload 3, PARK. It also lists rules not yet encoded, which a TeleOp planner will need. |
| `field/Router.java` | Routes around both HIVEs and the alliance-wall flower. The flower gets 3 in of extra clearance beyond the normal 2 in turning margin. The final intentional flower pickup uses a separate straight drive. |
| `routines/Planner.java` | A pure decision function. **Shoot** if it holds pollen and can reach a spot for a CELL that may be up, shoot and still park. Prefer a **collection** that leaves time to shoot and park. If none fits, try the quickest pickup within the possession limit, reserving time to park from its endpoint. Otherwise **park**. With floor balls mapped by the mirror camera it also tops up from a near ball before shooting a short load, falls back to the cheapest floor ball once the preset pickups are done, and carries one into TeleOp when no preset carry fits; with none mapped the plan is unchanged. |
| `routines/PlannedRoutine.java` | The Ivy command that carries out the plan. It asks the planner, runs that step, updates what it knows (the up CELL from vision, pieces held), and asks again. It builds each path when it decides (CLAUDE.md rule 6's one exception), and never turns within a robot radius of a wall. |
| `auto/AutoOption`, `AutoMenus`, `AutoMenuBase` | Two **Planner** options at the end of both menus, one for each start. The follower's pose is set in `FieldMap`'s frame at START. The fixed autos are unchanged and still the defaults. |

Where to place the robot for each start, drawn to scale:
<https://claude.ai/artifact/Tnssv2UYapb7BKMDRWRiQM> (private until it is shared with you). In short:

- **Audience start:** back against the back wall (red: audience/GARDEN end), centre 60 in
  from the alliance wall, shooter facing the HIVE.
- **Scoring corner:** far corner by the LOADING ZONE, side against the alliance wall, shooter
  against the far wall.

## Status

- **Tests:** 205 pass. They cover the map, the router and the planner's decisions (tier 1),
  and a full planned run on the simulated robot that parks without touching a HIVE (tier 2).
- **Never driven on the robot.**

## First things to do on the robot

1. **Run each Planner option once**, everyone off the field. The Driver Station's header
   shows each decision and why, for example `plan: 8.2s: COLLECT at back-wall line (room for 4, …)`.
   Check:
   - it goes round the HIVES, not under them;
   - it arrives facing the CELL it is about to shoot;
   - after the back-wall pickup, it moves away from the alliance wall, passes the flower
     with its centre about 20.5 in from the wall, then returns to the LOADING ZONE.
     The model assumes a 5 in square flower base centred 47 in from the back wall.
     Check its position against `FieldMap.NEAR_FLOWER_BACK_WALL_IN` if clearance looks tight.
2. **Measure the timings it plans with.** After the audience preload, look for
   `COLLECT at back-wall line`. If the header says `intake + park`, the planner expects to
   carry pollen into TeleOp. It checks the clock again after intake and shoots if time permits.
   - From either start, after shooting at the audience spot, check that the robot moves
     clear of the wall, turns in place, then strafes into the pickup lane. The turn target
     is about 15.5 in from the wall. The intake starts as soon as the turn is done (within
     5° and 3 in of the strafe), and keeps running through the strafe and the sweep.
     The strafe and sweep run on direct motor power (`PlannedRoutine.LINE_SLIDE_POWER`
     0.35, `LINE_SWEEP_POWER` 0.3), not Pedro paths: Foresight's tuning has no
     static-friction term, so its speed-capped paths asked for ~0.12 power and the chassis
     barely moved. If the sweep is too fast for the intake, or too slow to move, tune
     `LINE_SWEEP_POWER` in Panels. A
     strafe that comes in short no longer skips the pickup; the sweep corrects it. Only
     `not facing the lane` (heading more than 20° off) skips it, and the message gives
     dx, dy and heading. Capture the drive pose and the turn on video if the robot still
     touches the wall.
   - After the back-wall sweep, the next plan shows `Back-wall line` and the estimated
     distance to the endpoint. Expect `in range` within 1.5 in, then 0.5 s of intake with
     the drive stopped. `timeout` means the routine cut the drive short. `follower ended`
     means Pedro finished outside tolerance. For remote diagnosis, photograph the final
     status and note whether the intake reached the last piece. The sweep now runs parallel
     to the wall with the robot centre 10 in out.
   - `ShootingRoutines.PRELOAD_FEED_MS` (5000) and `FIELD_FEED_MS` (6500): how long feeding
     3 or 4 pollen really takes. The feed now ends early once the CELL shot at reads down
     for `TIP_CONFIRM_MS` (300), after at least `FEED_MIN_MS` (800). If the HIVE doesn't
     tip, it also ends `SHOT_QUIET_MS` (700) after the flywheel's last dip of
     `SHOT_DIP_RPM` (150, unmeasured: check the dip on Panels). The status line shows
     `shot: <why>, <s>, <n> dips` — why is HIVE tipped, flywheel quiet or feed cap.
   - When the routine ends, the flywheel, transfer and intake stop (`Robot.stopMechanisms`),
     idles included, for every auto on `AutoBase`.
   - `Planner.DRIVE_IN_PER_S` (30): the average speed over a route, starts and stops included.
   - `Planner.AIM_ALLOWANCE_MS` (1500): aiming, ranging and spin-up before a feed.
3. **Check the field positions** (`FieldMap`, Panels-editable). They come from the manual's
   drawings, not a real field:
   - the HIVE's far edge (72 in from the alliance wall, a guess);
   - the shooting spots (back 12 and back 120, both 60 in from the alliance wall);
   - the flower pickups (the near flower's stop, `NEAR_FLOWER_PICKUP_ALLIANCE_WALL_IN`, is
     worked out from the robot's length, not driven);

## Known limits

- **Pieces held are an estimate.** Nothing counts them. It assumes the preload, plus each
  pickup's expected count, and zero after a shot.
- **The far CELL may be shot twice.** If the CELL that should be up after a shot can't be
  reached in time, the planner may go back to the one it just shot. It only shoots if that
  CELL reads up on arrival.
- **The follower ends a little short of the final heading** in the sim (about 12° on a 180°
  turn). Aiming takes the rest before any shot.
- **The fixed autos' starts** are 1–2 in off `FieldMap`'s: they assumed an 18 in robot.
- **Floor balls** need the mirror camera (`LimelightSource.ROLE = MIRROR`), whose
  calibration waits for the domes; until then `Situation.balls` stays empty. A ball within
  about `CollectRoutines.LOOKAHEAD_IN` of a HIVE's edge is tried once, stopped by the
  obstacle guard, and skipped. Tracked robots are not keep-outs yet.

## Next steps

- The mirror camera: floor balls are planned and collected (`CollectRoutines.collectBall`);
  still to do: treat tracked robots as keep-outs in `Router`.
- A TeleOp planner. First encode the rules `GameRules` lists as not yet checked: endgame
  length, own-alliance nectar only, what counts as possession, contact penalties. Then keep
  the rule that any stick input hands control back to the driver.
- Once a planner option has been driven, make it the menu default.
