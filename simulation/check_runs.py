"""End-to-end checks using the real Java controller. Run separately from unit tests."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import json
import math
import os
import subprocess
import sys
import time
import unittest
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
_CLASSPATH_READY = False

# Schedule long full-auto runs first (LPT) so parallel workers finish together.
_LONG_TESTS = (
    "test_back_wall_false_success_is_detected",
    "test_planner_audience_collects_before_second_feed",
    "test_pickup_clearance_audience_delayed_odometry",
    "test_pickup_clearance_scoring_delayed_odometry",
    "test_planner_scoring_start",
    "test_hive_recording",
    "test_shoot_through_sdk",
    "test_flower_blocks_direct_leg_but_detour_reaches_goal",
    "test_intake_cycle",
)


def _ensure_sim_executable():
    """Build field-sim once before fanning out when SIM_EXECUTABLE is not pre-set."""
    if os.environ.get("SIM_EXECUTABLE"):
        return
    env = os.environ.copy()
    env.setdefault("CMAKE_POLICY_VERSION_MINIMUM", "3.5")
    cmd = ["cargo", "build", "-q", "--locked", "--manifest-path", str(HERE / "native/Cargo.toml")]
    if env.get("SIM_UI") == "sdl":
        cmd.extend(["--features", "portable"])
    subprocess.run(cmd, cwd=ROOT, env=env, check=True)
    target = Path(env.get("CARGO_TARGET_DIR") or (HERE / "native/target")) / "debug/field-sim"
    if (target.with_suffix(".exe")).is_file():
        target = target.with_suffix(".exe")
    os.environ["SIM_EXECUTABLE"] = str(target.resolve())


def _ensure_classpath():
    """Resolve DesktopSim's classpath once so each run skips Gradle startup."""
    global _CLASSPATH_READY
    if _CLASSPATH_READY or os.environ.get("SIM_CLASSPATH"):
        _CLASSPATH_READY = True
        return
    gradle = ROOT / ("gradlew.bat" if os.name == "nt" else "gradlew")
    env = os.environ.copy()
    jbr = Path("/Applications/Android Studio.app/Contents/jbr/Contents/Home")
    if jbr.is_dir():
        env["JAVA_HOME"] = str(jbr)
    subprocess.run(
        [str(gradle), "-q", ":TeamCode:simulateClasspath"],
        cwd=ROOT, env=env, check=True,
    )
    os.environ["SIM_CLASSPATH"] = (ROOT / "TeamCode/build/simulate.classpath").read_text().strip()
    _CLASSPATH_READY = True


def run(name, *args, label=None, expect_contact=False, delay_ms=0, scale=1):
    cmd = [str(HERE / "run"), name, *args]
    if label:
        cmd.extend(["--label", label])
    suffix = ""
    if delay_ms or scale != 1:
        cmd.extend(["--delay-ms", str(delay_ms), "--odom-scale", str(scale)])
        suffix = f"-{delay_ms:g}ms-{scale:g}x"
    if "--mirror" in args:
        suffix += "-loose" if "--loose" in args else "-mirror"
    result = subprocess.run(cmd, check=False, timeout=180, capture_output=True, text=True)
    if expect_contact:
        if result.returncode == 0 or "Contact detected: flower" not in result.stderr:
            raise AssertionError(result.stderr)
    elif result.returncode:
        raise AssertionError(result.stderr)
    with (HERE / "runs" / f"{label or name}-measured{suffix}.csv").open() as file:
        return [
            {k: v if k == "contact" else float(v) for k, v in row.items()}
            for row in csv.DictReader(file)
        ]


class ControllerTest(unittest.TestCase):
    def check_planner_contacts(self, rows, decisions, flower, allow_flower_stop=False):
        # Any unexpected flower contact fails: at nominal odometry the deployed
        # lip clears both the front plate and rear uprights. Under 0.995x
        # odometry scale across 128 in (+0.64 in overshoot), a 3.5 in extra
        # reach lets the lip touch the far-flower rear support during the
        # collect window until the stall guard stops it. Audience autos also
        # brush the alliance wall at the end of the tape sweep.
        windows = {}
        for (first, event), (end, _) in zip(decisions, decisions[1:]):
            if "COLLECT at back-wall line" in event and flower == "far-flower":
                windows["alliance"] = (first, end, 0.2, 0.8)
            if allow_flower_stop and "COLLECT at far flower" in event and flower == "far-flower":
                windows[flower] = (first, end, 0.0, 2.2)

        onset = {}
        for i, row in enumerate(rows):
            if not row["contact"]:
                continue
            for obstacle in row["contact"].split(","):
                message = f"{obstacle} contact at {row['seconds']:.3f}s"
                self.assertIn(obstacle, windows, message)
                first, end, grace, max_span = windows[obstacle]
                self.assertGreaterEqual(i, first, message)
                self.assertLessEqual(row["seconds"], rows[end]["seconds"] + grace, message)
                start = onset.setdefault(obstacle, row["seconds"])
                self.assertLessEqual(row["seconds"] - start, max_span, message)

    def test_mirror_loose_pickups(self):
        rows = run("auto", "--mirror", "--loose", "--mirror-ms", "25",
                   "--mirror-delay-ms", "40", "--fail-on-contact", label="mirror")
        meta = json.loads((HERE / "runs/mirror-measured-loose.json").read_text())
        events = [event for _, event in meta["decisions"]]
        targets = [event for event in events if "COLLECT_BALL" in event]
        self.assertEqual(len(targets), 2, events)
        self.assertIn("(POLLEN)", targets[0])
        self.assertIn("(RED_NECTAR)", targets[1])
        self.assertEqual(meta["result"], "finished")
        self.assertEqual(meta["inventory"], [1, 1, 0])
        self.assertFalse(any(row["contact"] for row in rows))
        self.assertEqual(rows[-1]["active"], 0)
        with np.load(HERE / "runs/mirror-measured-loose.game.npz") as data:
            words = data["mirror"].astype(int)
            self.assertEqual(set(words[0, 5:13] & 3), {0, 1, 2, 3})
            self.assertGreater(words[-1, 2], 3)
            self.assertEqual(data["frames"][-1, 2], 2)
            # The closer blue nectar (first blue reserve nectar) stayed put.
            xy = data["frames"][:, 3 + 51 * 3:5 + 51 * 3]
            self.assertLess(np.max(np.linalg.norm(xy - [36, 128], axis=1)), 0.1)

    def test_intake_cycle(self):
        rows = run("intake", "--fail-on-contact")
        with np.load(HERE / "runs/intake-measured.game.npz") as data:
            held = data["frames"][:, 2]
            lift, ramp, spin = data["mechanism"].T
        self.assertEqual(len(rows), len(lift))
        self.assertEqual(max(held), 4)
        self.assertEqual(held[-1], 0)
        self.assertLess(ramp[np.flatnonzero(held)[0]], 0)
        self.assertGreater(lift[0], 1.9)
        self.assertLess(abs(lift[-1]), 0.01)
        self.assertGreater(ramp[-1], 2)
        self.assertLess(min(np.diff(spin)), 0)
        self.assertGreater(max(np.diff(spin)), 0)

    def test_planner_scoring_start(self):
        rows = run(
            "auto", "--alliance", "blue", "--start", "scoring",
            label="auto-blue-scoring",
        )
        path = HERE / "runs/auto-blue-scoring-measured.json"
        meta = json.loads(path.read_text())
        self.check_planner_contacts(rows, meta["decisions"], "opposite-flower")
        decisions = [event for _, event in meta["decisions"]]
        self.assertIn("far spot", decisions[0])
        self.assertIn("Skipping shot", decisions)
        self.assertTrue(any("audience spot" in d for d in decisions))
        self.assertTrue(any("COLLECT at near flower" in d for d in decisions))
        self.assertIn("PARK", decisions[-1])
        self.assertTrue(meta["parked"])
        self.assertEqual(meta["result"], "finished")
        self.assertLess(rows[-1]["seconds"], 30)
        self.assertFalse(rows[-1]["active"])
        with np.load(path.with_suffix(".game.npz")) as data:
            self.assertEqual(data["outtake"][-1, -1], 3)
            self.assertGreater(data["frames"][-1, 1], 0)
            self.assertEqual(data["frames"][-1, 2], 4)

    def test_planner_audience_collects_before_second_feed(self):
        rows = run(
            "auto", "--alliance", "red", "--start", "audience",
            "--require-tape-pickup", label="auto-red-audience",
        )
        path = HERE / "runs/auto-red-audience-measured.json"
        meta = json.loads(path.read_text())
        self.assertTrue(meta["parked"])
        self.assertEqual(meta["result"], "finished")
        with np.load(path.with_suffix(".game.npz")) as data:
            # Use physical inventory at the decision, independent of the planner's estimate.
            decisions = meta["decisions"]
            self.check_planner_contacts(rows, decisions, "far-flower")
            pickup = next(i for i, event in decisions if "COLLECT at back-wall line" in event)
            shoot = next(i for i, event in decisions if i > pickup and "SHOOT at far spot" in event)
            # Keep the chassis square inside its turning radius and check the
            # nearest corner, including lateral overshoot entering the lane.
            sweep = rows[pickup:shoot]
            near = [r for r in sweep if r["x_in"] < 10.5]
            self.assertTrue(near)
            for r in near:
                h = r["heading_rad"]
                self.assertAlmostEqual(h, math.pi / 2, delta=math.radians(5))
                gap = r["x_in"] - 7.7 * abs(math.cos(h)) - 7.125 * abs(math.sin(h))
                self.assertGreater(gap, 0.2)
            self.assertEqual(data["frames"][pickup, 2], 0)
            # Transfer timing varies. Require multiple pickups and verify
            # every collected piece was fired in addition to the preloads.
            collected = data["frames"][shoot, 2]
            self.assertGreaterEqual(collected, 2)
            self.assertEqual(data["outtake"][-1, -1], 3 + collected)

    def test_back_wall_false_success_is_detected(self):
        # A large lever-arm error puts the roller outside the tape. The planner
        # still runs the intake and claims success based on odometry alone.
        result = subprocess.run(
            [str(HERE / "run"), "auto", "--start", "audience", "--alliance", "red",
             "--loop-ms", "20", "--drive-delay-ms", "10", "--delay-ms", "8",
             "--pod-error", "5", "0", "--require-tape-pickup", "--label", "wall-miss"],
            capture_output=True, text=True, timeout=90,
        )
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("No confirmed back-wall pickup", result.stderr)
        self.assertIn("intake started=true, inventory change +0", result.stderr)
        path = HERE / "runs/wall-miss-measured-8ms-1x-loop20-drive10-pods5_0.csv"
        with path.open() as file:
            rows = list(csv.DictReader(file))
        decisions = json.loads(path.with_suffix(".json").read_text())["decisions"]
        first = next(i for i, msg in decisions if "COLLECT at back-wall line" in msg)
        end = next(i for i, msg in decisions if i > first and "back-wall line: in range" in msg)
        self.assertTrue(any(float(r["intake"]) > 0 for r in rows[first:end]))
        self.assertGreater(float(rows[end]["x_in"]) - float(rows[end]["odom_x_in"]), 4)
        with np.load(path.with_suffix(".game.npz")) as data:
            self.assertEqual(data["frames"][first:end+1, 2].max(), 0)
            # Give delayed hub writes time to arrive after AutoBase shutdown.
            np.testing.assert_array_equal(data["drive"][-1, 2:], 0)
            np.testing.assert_array_equal(data["outtake"][-1, 1:4], 0)
            self.assertEqual(float(rows[-1]["intake"]), 0)

    def test_breakaway_and_battery_through_sdk(self):
        for power in (0.12, 0.35):
            label = f"strafe-{int(100 * power)}"
            subprocess.run(
                [str(HERE / "run"), "drive", "--seconds", "0.6", "--sticks", "0", str(power), "0",
                 "--volts", "11.8", "--sag", "1.5", "--label", label],
                check=True, timeout=90, capture_output=True, text=True,
            )
            path = HERE / "runs" / f"{label}-measured-11.8V-sag1.5.csv"
            with path.open() as file:
                rows = list(csv.DictReader(file))
            with np.load(path.with_suffix(".game.npz")) as data:
                drive = data["drive"]
                self.assertEqual(len(rows), len(drive))
                self.assertLess(drive[:, 0].min(), 11.8)
                np.testing.assert_allclose(drive[-1, 2:], [-power, power, power, -power])
            travel = float(rows[-1]["y_in"]) - float(rows[0]["y_in"])
            if power < 0.2:
                self.assertLess(abs(travel), 0.01)
            else:
                self.assertGreater(travel, 5)

    def test_drive_delay_precedes_sensor_delay(self):
        subprocess.run(
            [str(HERE / "run"), "drive", "--seconds", "0.6", "--loop-ms", "12",
             "--drive-delay-ms", "100", "--delay-ms", "80", "--label", "timing"],
            check=True, timeout=90, capture_output=True, text=True,
        )
        path = HERE / "runs/timing-measured-80ms-1x-loop12-drive100-pods0_0.csv"
        with path.open() as file:
            rows = list(csv.DictReader(file))
        command = next(float(r["seconds"]) for r in rows if float(r["forward"]) > 0)
        # Physical motion starts after the write. The reading follows 80 ms later.
        for key, delay in (("x_in", 0.1), ("odom_x_in", 0.18)):
            start = float(rows[0][key])
            first = next(float(r["seconds"]) for r in rows if float(r[key]) > start + 0.001)
            self.assertGreaterEqual(first - command, delay)
            self.assertLess(first - command, delay + 0.06)

    def _check_pickup_clearance(self, start, scale):
        label = f"pickup-{start}"
        rows = run(
            "auto", "--alliance", "red", "--start", start,
            label=label, delay_ms=15, scale=scale,
        )
        path = HERE / "runs" / f"{label}-measured-15ms-{scale:g}x.json"
        meta = json.loads(path.read_text())
        flower = "far-flower" if start == "audience" else "flower"
        self.check_planner_contacts(
            rows, meta["decisions"], flower, allow_flower_stop=scale < 1
        )
        self.assertTrue(meta["parked"])
        self.assertEqual(meta["result"], "finished")
        with np.load(path.with_suffix(".game.npz")) as data:
            self.assertEqual(data["frames"][:, 2].max(), 4)

    def test_pickup_clearance_audience_delayed_odometry(self):
        # A short reading pushed the lifting crossbar into the audience-side corner.
        self._check_pickup_clearance("audience", 0.995)

    def test_pickup_clearance_scoring_delayed_odometry(self):
        # A long reading moved the scoring start's roller off the back-wall line.
        self._check_pickup_clearance("scoring", 1.005)

    def test_shoot_through_sdk(self):
        rows = run("shoot", "--alliance", "blue", label="blue-shots")
        with np.load(HERE / "runs/blue-shots-measured.game.npz") as data:
            frames, outtake = data["frames"], data["outtake"]
            rotors = data["rotors"]
        self.assertEqual(len(rows), len(rotors))
        self.assertTrue(np.isfinite(rotors).all())
        self.assertGreater(rotors[-1, 0], 0)
        self.assertLess(rotors[-1, 1], 0)
        self.assertEqual(len(rows), len(outtake))
        rpm, target, power, transfer, gate, shots = outtake.T
        self.assertEqual(shots[-1], 3)
        self.assertEqual(frames[0, 2], 3)
        self.assertEqual(frames[-1, 2], 0)
        first_feed = np.flatnonzero(transfer > 0.5)[0]
        self.assertGreater(target[first_feed], 0)
        self.assertLess(abs(rpm[first_feed] - target[first_feed]), 100)
        self.assertGreater(power.max(), 0.9)
        # The physical stop flexes slightly under the queued load.
        np.testing.assert_allclose(gate[:first_feed], 0.74, atol=0.003)
        releases = np.flatnonzero(np.diff(shots) > 0) + 1
        self.assertTrue(np.all(gate[releases] > 0.88))
        self.assertAlmostEqual(gate[-1], 0.74, places=3)
        self.assertEqual(target[-1], 0)
        self.assertAlmostEqual(math.degrees(frames[-1, 1]), 30, delta=0.05)
        np.testing.assert_allclose(np.degrees(frames[:, 0]), 30, atol=0.05)

    def test_hive_recording(self):
        rows = run("hive", "--alliance", "blue", "--fail-on-contact", label="blue-tip")
        with np.load(HERE / "runs/blue-tip-measured.game.npz") as recording:
            frames = recording["frames"]
        self.assertEqual(len(frames), len(rows))
        self.assertTrue(np.isfinite(frames).all())
        # The initial Nectar settle against the back wall during the first 0.1 s.
        np.testing.assert_allclose(np.degrees(frames[:, 0]), 30, atol=0.05)
        self.assertAlmostEqual(math.degrees(frames[0, 1]), -30, delta=0.01)
        self.assertAlmostEqual(math.degrees(frames[-1, 1]), 30, delta=0.01)

    def test_out_back(self):
        rows = run("out-back")
        self.assertFalse(any(r["contact"] for r in rows))
        self.assertAlmostEqual(max(r["x_in"] for r in rows), 48, delta=1)
        self.assertAlmostEqual(rows[-1]["x_in"], 24, delta=1)
        self.assertLess(rows[-1]["seconds"], 4.5)
        self.assertFalse(rows[-1]["active"])
        self.assertEqual(rows[-1]["intake"], 0)
        collect = next(i for i, r in enumerate(rows) if r["intake"] > 0)
        eject = next(i for i, r in enumerate(rows) if r["intake"] < 0)
        self.assertLess(collect, eject)
        self.assertAlmostEqual(rows[collect]["x_in"], 31.2, delta=2)

    def test_same_turn_only_contacts_wall_near_corner(self):
        clear = run("turn")
        corner = run("corner")
        self.assertFalse(any(r["contact"] for r in clear))
        self.assertTrue(any(r["contact"] == "back" for r in corner))
        self.assertGreater(max(r["x_in"] for r in corner), 10)
        for rows in (clear, corner):
            self.assertAlmostEqual(rows[-1]["heading_rad"], math.pi / 2, delta=0.06)

    def test_flower_blocks_direct_leg_but_detour_reaches_goal(self):
        start = ["--start", "10", "131", "--fail-on-contact"]
        goal = ["--via", "108", "136", "0"]
        direct = run(
            "route", *start, *goal, "--seconds", "2", label="flower-direct", expect_contact=True
        )
        self.assertTrue(any(r["contact"] == "flower" for r in direct))
        detour = run(
            "route",
            *start,
            "--via",
            "30",
            "122",
            "0",
            "--via",
            "66",
            "122",
            "0",
            *goal,
            label="flower-clear",
        )
        self.assertAlmostEqual(detour[-1]["x_in"], 108, delta=1)
        self.assertAlmostEqual(detour[-1]["y_in"], 136, delta=1)

    def test_manual_drive_into_wall_and_back(self):
        rows = run("wall")
        self.assertTrue(any(r["contact"] == "back" and r["forward"] < 0 for r in rows))
        self.assertAlmostEqual(min(r["x_in"] for r in rows), 7.7, delta=0.2)
        self.assertGreater(rows[-1]["x_in"], 20)
        self.assertFalse(rows[-1]["contact"])


def _run_case(method_name):
    start = time.monotonic()
    case = ControllerTest(method_name)
    result = unittest.TestResult()
    case.run(result)
    return method_name, result, time.monotonic() - start


def _main(argv=None):
    default_jobs = int(os.environ.get("SIM_JOBS") or min(6, max(2, os.cpu_count() or 4)))
    parser = argparse.ArgumentParser(description="Run end-to-end MuJoCo controller checks.")
    parser.add_argument("-v", "--verbose", action="store_true", help="Print each test as it finishes")
    parser.add_argument("-j", "--jobs", type=int, default=default_jobs,
                        help=f"Parallel worker count (default: {default_jobs})")
    parser.add_argument("tests", nargs="*", help="Optional test method names to run")
    args = parser.parse_args(argv)

    loader = unittest.TestLoader()
    all_names = loader.getTestCaseNames(ControllerTest)
    if args.tests:
        names = [t.split(".")[-1] for t in args.tests]
        unknown = [n for n in names if n not in all_names]
        if unknown:
            parser.error(f"Unknown test(s): {', '.join(unknown)}")
    else:
        priority = {name: i for i, name in enumerate(_LONG_TESTS)}
        names = sorted(all_names, key=lambda n: (priority.get(n, len(_LONG_TESTS)), n))

    _ensure_sim_executable()
    _ensure_classpath()
    jobs = max(1, min(args.jobs, len(names)))
    t0 = time.monotonic()
    failures = []
    errors = []

    if jobs == 1:
        outcomes = [_run_case(n) for n in names]
    else:
        outcomes = []
        with ThreadPoolExecutor(max_workers=jobs) as pool:
            futs = [pool.submit(_run_case, n) for n in names]
            for fut in as_completed(futs):
                name, res, elapsed = fut.result()
                outcomes.append((name, res, elapsed))
                status = "ok" if res.wasSuccessful() else ("ERROR" if res.errors else "FAIL")
                if args.verbose:
                    print(f"{name} ... {status} ({elapsed:.1f}s)", file=sys.stderr, flush=True)
                else:
                    print("." if res.wasSuccessful() else ("E" if res.errors else "F"),
                          end="", file=sys.stderr, flush=True)

    if jobs == 1:
        for name, res, elapsed in outcomes:
            status = "ok" if res.wasSuccessful() else ("ERROR" if res.errors else "FAIL")
            if args.verbose:
                print(f"{name} ... {status} ({elapsed:.1f}s)", file=sys.stderr, flush=True)
            else:
                print("." if res.wasSuccessful() else ("E" if res.errors else "F"),
                      end="", file=sys.stderr, flush=True)

    for _, res, _ in outcomes:
        failures.extend(res.failures)
        errors.extend(res.errors)

    if not args.verbose:
        print(file=sys.stderr)
    for label, items in (("ERROR", errors), ("FAIL", failures)):
        for test, tb in items:
            print("=" * 70, file=sys.stderr)
            print(f"{label}: {test}", file=sys.stderr)
            print("-" * 70, file=sys.stderr)
            print(tb, file=sys.stderr)

    elapsed = time.monotonic() - t0
    print("-" * 70, file=sys.stderr)
    print(f"Ran {len(names)} tests in {elapsed:.3f}s ({jobs} workers)", file=sys.stderr)
    if failures or errors:
        print(f"\nFAILED (failures={len(failures)}, errors={len(errors)})", file=sys.stderr)
        sys.exit(1)
    print("\nOK", file=sys.stderr)


if __name__ == "__main__":
    _main()
