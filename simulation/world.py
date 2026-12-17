"""Planar MuJoCo field. The desktop JVM owns the real-time robot loop."""

import argparse
import csv
import json
import math
import sys
import time
from collections import deque
from contextlib import redirect_stdout
from pathlib import Path

import mujoco
import numpy as np

import intake as mechanism
import launcher
from footprint import INCH, measure, read_parts
from game import DAMPING, Game, game_xml

# Inches, alliance frame. Retain the planner's conservative HIVE keep-outs.
# The official STEP has Y up and its origin at field centre. Flower layer B
# extends 65.53 to 70.66 in from centre, and spans 20.36 to 26.43 in laterally.
BOXES = {
    "back": (-1, 72, 2, 148),
    "far": (145, 72, 2, 148),
    "right": (72, -1, 144, 2),
    "alliance": (72, 145, 144, 2),
    "hive": (74.5, 84.5, 45, 25),
    "opposite": (69.5, 59.5, 45, 25),
    "flower": (48.605, 140.095, 6.07, 5.13),
    "opposite-flower": (95.395, 3.905, 6.07, 5.13),
    "back-flower": (3.905, 48.605, 5.13, 6.07),
    "far-flower": (140.095, 95.395, 5.13, 6.07),
}
# Keep the controller's start at TestPaths.START (0,0,0). Translate to the field.
STARTS = {
    "out-back": (24, 24),
    "wall": (32, 24),
    "turn": (24, 24),
    "corner": (9, 24),
    "drive": (24, 24),
    "live": (24, 24),
    "hive": (24, 24),
    "shoot": (16, 84.75),
    "intake": (21, 48.6),
    "route": (24, 24),
}
COLUMNS = [
    "seconds",
    "x_in",
    "y_in",
    "heading_rad",
    "vx_ips",
    "vy_ips",
    "omega",
    "forward",
    "strafe",
    "turn",
    "intake",
    "servo",
    "ramp",
    "active",
    "odom_x_in",
    "odom_y_in",
    "odom_heading_rad",
    "contact",
]
STEP = 0.002
MASS = 12.0  # provisional kg
YAW_INERTIA = 0.32  # provisional kg m^2


def footprint(mode):
    if mode == "measured":
        return np.array([[-7.7, -7.125], [7.7, -7.125], [7.7, 7.125], [-7.7, 7.125]]) * INCH
    with Path(__file__).with_name("cad").joinpath("Wall-E.glb").open("rb") as file:
        hulls, *_ = measure(read_parts(file), articulated=True)
    # Keep hulls in the same local coordinates as the cached CAD meshes.
    return -hulls[mode][:, ::-1]


class Field:
    def __init__(self, hull, start, heading=0):
        boxes = []
        for name, (x, y, w, h) in BOXES.items():
            # Chassis keep-outs stay solid. Thin perimeter panels separately
            # contain game pieces without reaching into the sideline supply.
            if name in ("back", "far", "right", "alliance"):
                wx, wy = (x - 72) * 72.35 / 73 + 72, (y - 72) * 72.35 / 73 + 72
                boxes.append(
                    f'<geom type="box" pos="{wx * INCH} {wy * INCH} {6 * INCH}" size="{(0.04 if w == 2 else 72) * INCH} {(0.04 if h == 2 else 72) * INCH} {6 * INCH}" contype="0" conaffinity="2"/>'
                )
            boxes.append(
                f'<geom name="{name}" conaffinity="5" type="box" pos="{x * INCH} {y * INCH} 0" '
                f'size="{w * INCH / 2} {h * INCH / 2} .25"/>'
            )
        points = " ".join(f"{x} {y} {z}" for z in (-0.05, 0.05) for x, y in hull)
        self.model = mujoco.MjModel.from_xml_string(f"""
        <mujoco>
          <option timestep="{STEP}" gravity="0 0 -9.81"/>
          <default><geom friction=".35" solref=".008 1"/></default>
          <asset><mesh name="outline" vertex="{points}"/></asset>
          <worldbody>
            {"".join(boxes)}
            <body name="robot">
              <inertial mass="{MASS}" pos="0 0 0" diaginertia=".25 .25 {YAW_INERTIA}"/>
              <joint type="slide" axis="1 0 0"/>
              <joint type="slide" axis="0 1 0"/>
              <joint type="hinge" axis="0 0 1"/>
              <body name="cad" quat="0 0 0 1">
                <geom name="chassis" mass="0" conaffinity="3" type="mesh" mesh="outline"/>
                {mechanism.bodies()}
              </body>
              {launcher.bodies()}
            </body>
            {game_xml()}
          </worldbody>
          {mechanism.ACTUATORS}
        </mujoco>""")
        self.data = mujoco.MjData(self.model)
        self.data.qpos[:2] = np.asarray(start) * INCH
        self.data.qpos[2] = heading
        self.intake = mechanism.Intake(self.model, self.data)
        self.game = Game(self.data, self.intake)
        self.obstacles = {self.model.geom(name).id: name for name in BOXES}
        mujoco.mj_forward(self.model, self.data)
        if self.contacts():
            raise ValueError("Start intersects an obstacle. Move the start or change footprint.")

    def state(self):
        x, y, angle = self.data.qpos[:3]
        vx, vy, omega = self.data.qvel[:3]
        return x / INCH, y / INCH, angle, vx / INCH, vy / INCH, omega

    def step(
        self, forward, strafe, turn, intake=0, servo=0.15, power=0, transfer=0, gate=0.76, ramp=0.08
    ):
        # Closed-loop velocity approximation with finite traction. Linear speed
        # limits from Constants.foresightConfig, response times await field data.
        d = self.data
        c, s = math.cos(d.qpos[2]), math.sin(d.qpos[2])
        vx, vy, omega = d.qvel[:3]
        ax = (forward * 74.087 * INCH - (c * vx + s * vy)) / 0.095
        ay = (strafe * 58.215 * INCH - (-s * vx + c * vy)) / 0.115
        scale = MASS / max(1, math.hypot(ax, ay) / 6.0)
        d.qfrc_applied[0] = scale * (c * ax - s * ay)
        d.qfrc_applied[1] = scale * (s * ax + c * ay)
        d.qfrc_applied[2] = YAW_INERTIA * max(-30, min(30, (turn * 6.28 - omega) / 0.085))
        self.intake.command(STEP, intake, servo, ramp)
        self.game.step(intake)
        # At 2,450 RPM the tread moves 18 mm in a normal tick. Resolve the
        # pinch at 0.5 ms while keeping the same controller sample interval.
        steps = 4 if any(self.game.balls[i, 2] > 7 * INCH for i in self.game.held) else 1
        self.model.opt.timestep = STEP / steps
        contacts = set()
        for _ in range(steps):
            self.game.launcher.step(self.game, STEP / steps, power, transfer, gate, intake)
            mujoco.mj_step(self.model, d)
            contacts.update(self.contacts())
        return contacts

    def contacts(self):
        # Only the chassis and articulated intake collide with the named keep-outs.
        return {self.obstacles[i] for i in self.data.contact.geom.ravel() if i in self.obstacles}


class Odometry:
    """Return delayed wheel-distance readings relative to the start pose."""

    def __init__(self, start, delay_ms, scale):
        self.start = start
        self.delay = delay_ms / 1000
        self.scale = scale
        self.samples = deque()

    def read(self, t, state):
        self.samples.append((t, state))
        while len(self.samples) > 1 and self.samples[1][0] <= t - self.delay:
            self.samples.popleft()
        x, y, angle, vx, vy, omega = self.samples[0][1]
        return (
            (x - self.start[0]) * self.scale,
            (y - self.start[1]) * self.scale,
            angle,
            vx * self.scale,
            vy * self.scale,
            omega,
        )


def run(args):
    hull = footprint(args.body)
    scenario = {
        "hive": "manual",
        "shoot": "manual",
        "intake": "manual",
        "live": "manual",
        "wall": "manual",
        "drive": "manual",
        "corner": "turn",
    }.get(args.scenario, args.scenario)
    print(scenario)
    auto = scenario == "auto"
    if auto:
        print(args.alliance.upper(), args.placement.upper())
        x, y, angle, preload, *zone = map(float, input().split())
        # A nominally flush wall start generates zero-depth contacts in MuJoCo.
        start = (
            x + math.copysign(0.01, 72 - x),
            y + math.copysign(0.01, 72 - y) if args.placement == "scoring" else y,
        )
        args.preload = int(preload)
    else:
        blue_shot = args.scenario == "shoot" and args.alliance == "blue"
        start = args.start or ((128, 59.25) if blue_shot else STARTS[args.scenario])
        default_heading = 180 if blue_shot or args.scenario == "intake" else 0
        angle = math.radians(args.heading if args.heading is not None else default_heading)
    field = Field(hull, start, angle)
    field.game.damping = args.damper
    field.game.alliance = args.alliance
    field.game.preload(args.preload)
    launcher = field.game.launcher
    odometry = Odometry(start, args.delay_ms, args.odom_scale)
    meta = {
        "scenario": args.scenario,
        "damper": args.damper,
        "alliance": args.alliance,
        "game": [],
        "outtake": [],
        "rotors": [],
        "mechanism": [],
        "body": args.body,
        "boxes": BOXES,
        "via": args.via,
        "cad_yaw": math.pi,  # Intake is CAD -X and controller +X.
        "hull": (hull / INCH).tolist(),
        "delay_ms": args.delay_ms,
        "odom_scale": args.odom_scale,
    }
    if auto:
        meta.update(placement=args.placement, zone=zone, decisions=[])
    view = None
    if args.scenario == "live":
        from viewer import make_viewer

        view = make_viewer(meta)
    if args.live:
        import multiprocessing

        from viewer import watch_auto

        ctx = multiprocessing.get_context("spawn")
        pipe, child = ctx.Pipe()
        viewer = ctx.Process(target=watch_auto, args=(meta, child), daemon=True)
        viewer.start()
        child.close()
        # Let the viewer load the CAD before the JVM starts its match clock.
        pipe.poll(None)
        sent = 0
    if scenario == "route":
        print(len(args.via))
        for x, y, degrees in args.via:
            print(x - start[0], y - start[1], math.radians(degrees))
    if input() != "ready":
        raise RuntimeError("Missing Java handshake")
    rows = []
    output = [0.0] * 11
    output[9] = launcher.gate
    finish = None
    epoch = time.monotonic()
    next_draw = 0
    closing = False
    drops = 0
    while True:
        # Advance under the previous command to the next measured sensor time.
        # Pedro and Ivy use JVM wall time. Avoid simulating an entire debugger pause.
        now = time.monotonic()
        lag = now - epoch - field.data.time
        if lag > 0.05:
            epoch += lag - 0.05
        target = now - epoch
        contacts = set()
        while field.data.time + STEP <= target:
            if args.scenario == "hive" and drops < 3 and field.data.time >= 0.3 + 0.6 * drops:
                if not field.game.feed(int(args.alliance == "blue")):
                    raise RuntimeError("HIVE feed failed")
                drops += 1
            contacts.update(field.step(*output[:5], *output[7:10], ramp=output[5]))
        t = field.data.time
        state = field.state()
        x, y, *_ = state
        sticks = args.sticks if args.scenario == "drive" else (0, 0, 0)
        if args.scenario == "wall":
            sticks = (-0.55 if t < 1.45 else 0.45 if t < 2.15 else 0, 0, 0)
        buttons = 0
        if args.scenario == "shoot" and (0.2 <= t < 0.3 or 2.8 <= t < 2.9):
            buttons = 32
        if args.scenario == "intake":
            # Deploy clear of the flower, approach, then back away before folding.
            if t < 0.1 or 2.6 <= t < 2.7:
                buttons |= 4
            if 0.5 <= t < 2:
                buttons |= 1
            if 0.6 <= t < 0.95:
                sticks = (0.12, 0, 0)
            if 2 <= t < 2.5:
                sticks = (-0.3, 0, 0)
            if 3.2 <= t < 3.3:
                buttons |= 8
            if 3.8 <= t < 5:
                buttons |= 2
        if view:
            controls = view.controls()
            if controls is None:
                closing = True
            else:
                sticks, buttons = controls
                for hive, nectar in view.feeds:
                    field.game.feed(hive, nectar)
                view.feeds.clear()
        sensed = odometry.read(t, state)
        truth = (*state[:3], field.game.angles[int(args.alliance == "blue")]) if auto else ()
        print(*sensed, *sticks, buttons, launcher.rpm, args.rpm, *truth)
        response = input()
        if auto:
            response, parked, result, event = response.split("\t")
            meta["result"] = result
            meta["parked"] = parked == "1"
            if event:
                meta["decisions"].append([len(rows), event])
                print(
                    f"{t:.2f}s  {event}  [held {len(field.game.held)}, released {launcher.shots}]",
                    file=sys.stderr,
                )
        output = list(map(float, response.split()))
        if len(output) != 11 or not all(map(math.isfinite, output)):
            raise ValueError(f"Invalid actuator frame {output}")
        meta["outtake"].append(
            (launcher.rpm, output[10], output[7], output[8], launcher.gate, launcher.shots)
        )
        meta["rotors"].append(launcher.snapshot())
        meta["mechanism"].append(field.intake.snapshot())
        meta["game"].append(field.game.snapshot())
        rows.append(
            [
                t,
                *state,
                *output[:7],
                sensed[0] + start[0],
                sensed[1] + start[1],
                sensed[2],
                ",".join(sorted(contacts)),
            ]
        )
        if args.live and pipe.poll():
            if pipe.recv():
                samples = {k: meta[k][sent:] for k in ("game", "outtake", "mechanism", "rotors")}
                status = {k: meta[k] for k in ("decisions", "parked", "result")}
                pipe.send((rows[sent:], samples, status))
                sent = len(rows)
            else:
                closing = True
                meta["result"] = "stopped"
        if view and t >= next_draw:
            view.draw(rows, len(rows) - 1)
            next_draw = t + 1 / 45
        if not output[6] and finish is None:
            finish = t + 0.35
        if closing or t >= args.seconds or (finish is not None and t >= finish):
            break
        time.sleep(max(0, now + 0.005 - time.monotonic()))
    print("stop")
    if args.live:
        pipe.close()
        viewer.join(timeout=2)
    suffix = ""
    if args.delay_ms or args.odom_scale != 1:
        suffix = f"-{args.delay_ms:g}ms-{args.odom_scale:g}x"
    path = Path("runs") / f"{args.label or args.scenario}-{args.body}{suffix}.csv"
    path.parent.mkdir(exist_ok=True)
    np.savez_compressed(
        path.with_suffix(".game.npz"),
        frames=np.asarray(meta.pop("game")),
        mechanism=np.asarray(meta.pop("mechanism"), dtype="f4"),
        rotors=np.asarray(meta.pop("rotors"), dtype="f4"),
        outtake=np.asarray(meta.pop("outtake"), dtype="f4"),
    )
    meta["game_version"] = 1
    path.with_suffix(".json").write_text(json.dumps(meta))
    with path.open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(COLUMNS)
        writer.writerows(rows)
    hit = sorted({row[-1] for row in rows if row[-1]})
    print(
        f"{path}: {t:.2f}s, {len(rows)} frames, final ({x:.2f}, {y:.2f}) in, "
        f"{math.degrees(state[2]):.1f} deg, contacts {hit or 'none'}",
        file=sys.stderr,
    )
    if args.scenario == "shoot":
        red, blue = np.degrees(field.game.angles)
        print(
            f"{launcher.shots} released, {len(field.game.held)} held, HIVE angles red {red:+.1f}°, blue {blue:+.1f}°",
            file=sys.stderr,
        )
    if auto:
        print(
            f"{args.alliance} {args.placement} {meta['result']}: {launcher.shots} released, {len(field.game.held)} held, parked={meta['parked']}",
            file=sys.stderr,
        )
    if args.fail_on_contact and hit:
        raise SystemExit(f"Contact detected: {', '.join(hit)}")
    if scenario != "manual" and finish is None and not closing:
        raise SystemExit("Controller did not finish within the scenario deadline")
    if args.via:
        gx, gy, degrees = args.via[-1]
        miss = math.hypot(gx - x, gy - y)
        error = math.remainder(math.degrees(state[2]) - degrees, 360)
        print(f"Goal error {miss:.2f} in, {error:+.1f} deg", file=sys.stderr)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=[*STARTS, "auto"], nargs="?", default="out-back")
    parser.add_argument(
        "--body", choices=["measured", "Drivetrain", "Assembly"], default="measured"
    )
    parser.add_argument("--live", action="store_true", help="watch the planner auto in real time")
    parser.add_argument("--preload", type=int, choices=range(5), help="start with 0-4 Pollen")
    parser.add_argument(
        "--rpm", type=float, default=0, help="override launch RPM, zero uses Java target"
    )
    parser.add_argument("--heading", type=float, help="initial field heading in degrees")
    parser.add_argument("--start", nargs="+", help="X Y in inches, or audience/scoring for auto")
    parser.add_argument(
        "--sticks", nargs=3, type=float, default=(0.4, 0, 0), metavar=("FORWARD", "LEFT", "CCW")
    )
    parser.add_argument(
        "--via",
        nargs=3,
        type=float,
        action="append",
        default=[],
        metavar=("X", "Y", "DEGREES"),
        help="route waypoint, turn on arrival",
    )
    parser.add_argument("--label", help="output name, e.g. flower-detour")
    parser.add_argument(
        "--fail-on-contact", action="store_true", help="fail after saving the trace"
    )
    parser.add_argument(
        "--damper", type=float, default=DAMPING, help="970A compression damping in N s/m"
    )
    parser.add_argument("--alliance", choices=["red", "blue"], default="red")
    parser.add_argument("--seconds", type=float)
    parser.add_argument("--delay-ms", type=float, default=0, help="odometry latency")
    parser.add_argument("--odom-scale", type=float, default=1, help="linear odometry multiplier")
    with redirect_stdout(sys.stderr):  # keep argparse help out of the JVM protocol
        args = parser.parse_args()
    if args.live and args.scenario != "auto":
        parser.error("--live is only for auto")
    if args.scenario == "auto":
        if args.start not in (None, ["audience"], ["scoring"]):
            parser.error("auto --start expects audience or scoring")
        args.placement = (args.start or ["audience"])[0]
        args.start = None
        if not args.label:
            args.label = f"auto-{args.alliance}-{args.placement}"
        if args.preload is not None or args.rpm:
            parser.error("auto uses the planner preload and Java RPM target")
    elif args.start:
        try:
            x, y = map(float, args.start)
            args.start = (x, y)
        except ValueError:
            parser.error("--start expects X Y")
    if args.preload is None:
        args.preload = 3 if args.scenario == "shoot" else 0
    if not 0 <= args.rpm <= 4350:
        parser.error("Expected RPM in [0,4350]")
    if args.heading is not None and (
        args.scenario not in ("live", "shoot") or not math.isfinite(args.heading)
    ):
        parser.error("Use a finite heading with live or shoot")
    if not math.isfinite(args.damper) or args.damper < 0:
        parser.error("Expected finite nonnegative damping")
    if args.label and not all(c.isalnum() or c in "-_" for c in args.label):
        parser.error("Use letters, digits, dashes and underscores in the label")
    if bool(args.via) != (args.scenario == "route"):
        parser.error("Use route with one or more --via X Y DEGREES")
    if any(not (0 <= x <= 144 and 0 <= y <= 144 and math.isfinite(a)) for x, y, a in args.via):
        parser.error("Waypoints must be on the field with finite headings")
    if not 0 <= args.delay_ms <= 1000 or not 0 < args.odom_scale <= 10:
        parser.error("Expected delay 0..1000 ms and distance scale in (0, 10]")
    if any(not -1 <= value <= 1 for value in args.sticks):
        parser.error("Stick inputs must be in [-1,1]")
    if args.start and any(not 0 <= value <= 144 for value in args.start):
        parser.error("Start must be on the 144 inch field")
    if args.seconds is None:
        args.seconds = {
            "auto": 30,
            "intake": 5.5,
            "live": 120,
            "route": 15,
            "wall": 2.7,
            "drive": 3,
            "corner": 3,
            "turn": 3,
        }.get(args.scenario, 8)
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("Expected a positive, finite duration")
    run(args)
