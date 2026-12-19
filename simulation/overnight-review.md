# Planner review for December 17

Local changes are on `feat/robot-simulation`. No robot deployment or push.

> These results predate the CAD orientation correction. The current planner
> approaches pickups intake-first. Rerun before comparing clearances.

## Morning results

All 24 final runs collected four Pollen and parked without reported contact
or timeout. This includes both alliances and starts at all six odometry
settings below. Nominal replays are in `simulation/runs/morningfix-<alliance>-<start>-measured.csv`.

| Start | Replay time | Pickup | Released | Held at park |
| --- | ---: | --- | ---: | ---: |
| Red audience | 22.54 s | Back-wall line | 7 | 0 |
| Blue audience | 22.56 s | Back-wall line | 7 | 0 |
| Red scoring | 20.03 s | Near flower | 3 | 4 |
| Blue scoring | 20.06 s | Near flower | 3 | 4 |

All 227 JVM tests, 32 Python unit tests and 10 end-to-end checks passed.
The three planner integration tests passed again after the final tuning.
The smallest sampled gaps in the final matrix were 0.15 in at the lifting
crossbar, 0.19 in at the chassis and 0.33 in at the near-flower lip. Earlier
runs reached 0.12 in. Check physical clearance before full-speed use.

## Back-wall pickup

The original sweep ran shooter-first with the roller raised. Even with the
roller lowered, the 10 in lane put the nearest roller edge at x = 5.45 in.
The Pollen centres are at x = 2.71 in and their outer edges at 4.11 in.
Starting the sweep alongside the HIVE also let spilled Nectar lodge under
the roller in one trial.

The audience path joins the lane at (7.95, 112) in alliance coordinates, reverses
to (7.95, 131.7) with the ramp up and roller at Pollen height, and stows it
after the dwell. The commanded speed limit is 13 in/s. A missed alignment
or sweep no longer earns a full load. The actual count is still an estimate
on the robot. The simulator's contacts and transfer rules are unchanged.

## Initial measured-chassis runs before stress testing

Each run parked without reported obstacle contact. Released counts are
launches, not confirmed scores. The last column is the minimum simulated
chassis gap to the back wall from the pickup decision to the next decision.

| Start | Replay time | Collected | Released | Held at park | Gap |
| --- | ---: | ---: | ---: | ---: | ---: |
| Red audience | 22.52 s | 4 | 7 | 0 | 0.63 in |
| Blue audience | 22.58 s | 4 | 7 | 0 | 0.60 in |
| Red scoring | 18.70 s | 4 | 3 | 4 | 0.59 in |
| Blue scoring | 18.70 s | 4 | 3 | 4 | 0.60 in |

Replay from the repository root with
`./simulation/run replay simulation/runs/night-red-audience-measured.csv`.
Substitute the alliance and start for the other runs.

## Odometry stress checks

For each start and alliance I crossed 0 and 15 ms of delay with linear
distance multipliers 0.995, 1.000 and 1.005. These are sensitivity checks,
not measured Pinpoint errors. Scale applies to displacement from the start.
The runs use the measured chassis, ideal simulated tag visibility and the
existing pickup physics. I checked physical inventory at the next decision,
contact frames throughout the run and final parking.

Before the changes, all four nominal runs passed. All 20 perturbed runs
parked, but eight touched walls and four others collected fewer than four
Pollen. A scoring start travels about 128 in across the field, so a 0.5%
scale error moves the pickup lane about 0.64 in. Under-reading brought
the chassis into the wall. Over-reading left three Pollen held, or just
one with delay. The planner credited four in each case.

Scoring starts now skip the narrow line and took the near flower in these
runs. The ramp grazed the base in five of the first 12 flower trials, so
I moved the near stop 0.35 in farther out. Audience starts still use the
line. Stopping 0.30 in earlier leaves space for the crossbar to swing out
as the roller rises.

**First stress retest** — All 24 runs collected four Pollen and parked with no
reported obstacle contact. Audience replays took 22.50–22.60 s and released
seven. Scoring replays took 19.26–19.39 s and released three, carrying four
into park. All 34 targeted JVM tests and three planner integration tests
passed, including both delayed regression cases.

The smallest sampled gaps were about 0.17 in from chassis to back wall,
0.12 in from lifting crossbar to alliance wall and 0.24 in from deployed
lip to flower base. These estimates use the simulated geometry and saved
poses. They are too small to assume the physical robot clears.

Compare the same delayed under-read case by replacing `verified` with
`stress` in the replay filename to see the original contact.

```sh
./simulation/run replay simulation/runs/verified-red-audience-measured-15ms-0.995x.csv
./simulation/run auto --alliance red --start audience --delay-ms 15 --odom-scale 0.995 --fail-on-contact
```

## Morning review

A stalled flower retreat used to fold the ramp against the base. The new
test freezes the localizer at the stack and checks that the drive and intake
stop with the ramp down. If the robot fails to return within 1.5 in and
5 degrees of staging, the planner reports the blocked retreat and ends
the routine. It deliberately gives up the park in that case.

The no-inertia JVM drivetrain also exposed a short stop. The near flower
depended on coasting into reach. Both flower approaches now target 18.35 in
off the wall at 6 in/s with a 0.25 in stopping tolerance. The JVM test checks
the lip against both stack reach and base clearance. Pickup physics and
match timing are unchanged.

In a separate red audience test, a temporary simulator fixture shortened
the second feed from 6.5 to 4.5 s to allow an extra far-flower visit. It
collected four more Pollen, pulled clear and parked without contact at
24.06 s. That timing override is outside the project.

## Before field use

Check the real odometry origin and widest protrusion against the wall.
Verify the rear roller reaches the line with the ramp up. Test the approach,
stop and exit at reduced power on a clear field before a full run. The narrow
gap makes the result sensitive to lateral error and heading. Check that the
last ball enters before the roller lifts and that the robot clears the corner
before it turns. Servo angles and drive response remain provisional.
