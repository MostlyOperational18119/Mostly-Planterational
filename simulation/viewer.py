"""Local live driver station and offline replay. No CAD files needed to replay."""

import bisect
import csv
import json
import math
import os
import sys
import textwrap
from pathlib import Path

import numpy as np

from game import PIECES, START
from intake import outlines
from launcher import WHEELS

os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"  # stdout carries the physics protocol
import pygame as pg
from pygame._sdl2 import controller

INK = "#e6eff6"
MUTED = "#95a8bc"
TEAL = "#5ae1c0"
GOLD = "#ffcb73"
RED = "#ff7369"
BG = "#0b121e"
PANEL = "#131f30"


def make_viewer(meta, replay=False):
    if sys.platform == "darwin" and os.environ.get("SIM_UI") != "pygame":
        try:
            from cocoa_viewer import CocoaViewer
        except ImportError as exc:
            print(
                f"AppKit unavailable ({exc}). Install simulation/requirements.txt. Using pygame.",
                file=sys.stderr,
            )
        else:
            return CocoaViewer(meta, replay, MapSurface)
    return Viewer(meta, replay)


class Viewer:
    def __init__(self, meta, replay=False):
        pg.display.init()
        pg.font.init()
        self.scene = None
        use_3d = os.environ.get("SIM_VIEW") != "2d"
        self.extra = 232 if use_3d else 0
        self.display = pg.Window(
            "18119  /  Wall-E simulator", size=(1040 + self.extra, 790), allow_high_dpi=True
        )
        self.sync_surface()
        if use_3d:
            try:
                from scene import Scene

                self.scene = Scene(meta, self.px(880, 648))
            except (ImportError, RuntimeError, ValueError, OSError) as exc:
                print(f"3D unavailable, using map: {exc}", file=sys.stderr)
        self.map = self.scene is None
        self.meta = meta
        self.map_surface = MapSurface(meta)
        self.replay = replay
        self.feeds = []
        self.hive = int(meta.get("alliance") == "blue")
        self.pad = None
        if not replay and "decisions" not in meta:
            controller.init()
            for i in range(controller.get_count()):
                if controller.is_controller(i):
                    self.pad = controller.Controller(i)
                    break

    def px(self, *points):
        return tuple(round(v * self.scale) for v in points)

    def sync_surface(self):
        # SDL mouse events and window dimensions use points. The backing surface
        # can have twice as many pixels on each axis, even in a fixed-size window.
        self.window = self.display.get_surface()
        scale = self.window.get_width() / self.display.size[0]
        if scale != getattr(self, "scale", None):
            self.scale = scale
            self.fonts = {s: pg.font.Font(None, round(s * scale)) for s in (18, 22, 26, 34)}
            if self.scene:
                self.scene.resize(self.px(880, 648))

    def camera_event(self, event):
        if event.type in (pg.WINDOWDISPLAYCHANGED, pg.WINDOWSIZECHANGED):
            self.sync_surface()
        if self.scene is None:
            return
        camera = self.scene.camera
        if event.type == pg.KEYDOWN:
            if event.key == pg.K_TAB:
                self.map = not self.map
            if event.key == pg.K_c:
                self.scene.overlay = not self.scene.overlay
            modes = {
                pg.K_1: "field",
                pg.K_2: "follow",
                pg.K_3: "chase",
                pg.K_4: "hive",
                pg.K_5: "shot",
                pg.K_6: "intake",
            }
            if "rotors" in self.meta:
                modes[pg.K_7] = "feed"
            if event.key in modes:
                self.map = False
                camera.preset(modes[event.key])
        if not self.map:
            if event.type == pg.MOUSEWHEEL:
                camera.zoom(event.y)
            if event.type == pg.MOUSEMOTION and event.buttons[0] and event.pos[1] < 722:
                camera.orbit(*event.rel)

    def controls(self):
        for event in pg.event.get():
            self.camera_event(event)
            if event.type == pg.KEYDOWN:
                if event.key == pg.K_h:
                    self.hive = 1 - self.hive
                if event.key in (pg.K_p, pg.K_n):
                    self.feeds.append((self.hive, event.key == pg.K_n))
            if event.type in (pg.QUIT, pg.WINDOWCLOSE) or (
                event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE
            ):
                return None
        keys = pg.key.get_pressed()
        speed = 0.35 if keys[pg.K_LSHIFT] else 0.75
        sticks = [
            speed * (keys[a] - keys[b])
            for a, b in [(pg.K_w, pg.K_s), (pg.K_a, pg.K_d), (pg.K_q, pg.K_e)]
        ]
        buttons = [keys[key] for key in (pg.K_r, pg.K_f, pg.K_UP, pg.K_RIGHT, pg.K_b, pg.K_x)]
        if self.pad and self.pad.attached():
            for i, axis in enumerate(
                (pg.CONTROLLER_AXIS_LEFTY, pg.CONTROLLER_AXIS_LEFTX, pg.CONTROLLER_AXIS_RIGHTX)
            ):
                value = -self.pad.get_axis(axis) / 32768
                if abs(value) > 0.08:
                    sticks[i] = value
            for i, button in enumerate(
                (
                    pg.CONTROLLER_BUTTON_RIGHTSHOULDER,
                    pg.CONTROLLER_BUTTON_LEFTSHOULDER,
                    pg.CONTROLLER_BUTTON_DPAD_UP,
                    pg.CONTROLLER_BUTTON_DPAD_RIGHT,
                    pg.CONTROLLER_BUTTON_B,
                    pg.CONTROLLER_BUTTON_X,
                )
            ):
                buttons[i] |= self.pad.get_button(button)
        return sticks, sum(1 << i for i, held in enumerate(buttons) if held)

    def text(self, x, y, content, size=22, color=INK):
        if x >= 708:
            x += self.extra
        self.window.blit(self.fonts[size].render(content, True, color), self.px(x, y))

    def draw(self, rows, index):
        (
            t,
            x,
            y,
            a,
            vx,
            vy,
            _omega,
            f,
            s,
            turn,
            intake,
            servo,
            ramp,
            _active,
            ox,
            oy,
            _oa,
            contact,
        ) = rows[index]
        win = self.window
        win.fill(BG)
        self.text(28, 22, "18119    /    WALL-E", 26, TEAL)
        title = self.meta["scenario"].upper() + "     /     " + self.meta["body"]
        if "decisions" in self.meta:
            title = f"AUTO   /   {self.meta['alliance']}   /   {self.meta['placement']}".upper()
        self.text(258, 24, title, 22)
        if self.map:
            win.blit(self.map_surface.draw(rows, index, self.px(648)[0]), self.px(28, 64))
        else:
            frame = self.scene.draw(rows, index)
            win.blit(pg.image.frombytes(frame, self.scene.size, "RGBA", True), self.px(28, 64))
        if self.scene:
            mode = "MAP" if self.map else self.scene.camera.mode.upper()
            self.text(
                500,
                24,
                f"{mode}  /  1 Field   2 Follow   3 Chase   4 HIVE   5 Shot   6 Intake",
                18,
                GOLD,
            )
            self.text(
                28,
                720,
                "Drag to orbit     Scroll to zoom     C  Outlines     Tab  Map / 3D"
                + ("     7  Feed cutaway" if "rotors" in self.meta else ""),
                18,
                MUTED,
            )
        if self.meta["delay_ms"] or self.meta["odom_scale"] != 1:
            self.text(708, 696, f"Odometry error    {math.hypot(x - ox, y - oy):.2f} in", 22, GOLD)
        self.text(708, 23, "REPLAY" if self.replay else "LIVE", 22, GOLD)
        self.text(898, 18, f"{t:6.2f} s", 34)
        for i, (label, value) in enumerate(
            (
                ("Field X / Y", f"{x:.1f} / {y:.1f} in"),
                ("Heading", f"{math.degrees(a):.1f} deg"),
                ("Speed", f"{math.hypot(vx, vy):.1f} in/s"),
                ("Contact", contact or "Clear"),
            )
        ):
            self.text(708, 77 + i * 36, label, 22, MUTED)
            self.text(840, 77 + i * 36, value, 22, RED if i == 3 and contact else INK)
        self.text(708, 238, "MOTOR COMMANDS", 18, MUTED)
        for i, (label, value) in enumerate(
            zip(("Forward", "Left", "Turn", "Intake"), (f, s, turn, intake))
        ):
            top = 272 + i * 38
            self.text(708, top, label)
            pg.draw.rect(win, "#28384a", self.px(802 + self.extra, top + 3, 140, 10))
            pg.draw.rect(
                win,
                TEAL if value >= 0 else GOLD,
                self.px(872 + self.extra + min(0, value * 70), top + 3, abs(value * 70), 10),
            )
            self.text(953, top, f"{value:+.2f}")
        self.text(708, 446, f"Intake servo   {servo:.2f}     Ramp   {ramp:.2f}")
        if "mechanism" in self.meta:
            lift, fold, _ = self.meta["mechanism"][index]
            self.text(
                38,
                678,
                f"Intake  {math.degrees(lift):.1f}°     Ramp  {math.degrees(fold):.1f}°",
                18,
                GOLD,
            )
        if "game" in self.meta:
            red, blue, held = self.meta["game"][index][:3]
            self.text(
                708,
                476,
                f"HIVE    Red {math.degrees(red):+.1f}°    Blue {math.degrees(blue):+.1f}°    Held {int(held)}/4",
                18,
                TEAL,
            )
            if not self.replay and "decisions" not in self.meta:
                self.text(
                    708,
                    722,
                    f"H  Target {('Red', 'Blue')[self.hive]}     P  Drop Pollen     N  Drop Nectar",
                    18,
                    GOLD,
                )
        if "outtake" in self.meta:
            rpm, target, _, _, gate, shots = self.meta["outtake"][index]
            self.text(
                708,
                505,
                f"{rpm:.0f} / {target:.0f} RPM     Gate {gate:.2f}     Shots {int(shots)}",
                18,
                GOLD,
            )
        if "decisions" in self.meta:
            self.draw_plan(rows, index)
        else:
            self.text(708, 535, "REPLAY CONTROLS" if self.replay else "DRIVER CONTROLS", 18, MUTED)
            hints = (
                [
                    "Space    Play / pause",
                    "Arrows   0.1 s      , / .   One frame",
                    "Click timeline to seek",
                    "Home    Restart",
                    "Esc    Close",
                ]
                if self.replay
                else [
                    "WASD    Drive        Q / E    Turn",
                    "Shift    Slow        R / F    Collect / eject",
                    "Up    Ramp        Right    Intake",
                    "B + right    Nectar        X    Launch",
                    "Esc    End and save run",
                ]
            )
            for i, hint in enumerate(hints):
                self.text(708, 562 + i * 30, hint, 22)
        if self.replay:
            pg.draw.rect(win, "#35455b", self.px(28, 750, 984 + self.extra, 6))
            duration = max(0.001, rows[-1][0])
            for j, _ in self.meta.get("decisions", []):
                pg.draw.rect(
                    win, GOLD, self.px(28 + (984 + self.extra) * rows[j][0] / duration, 744, 2, 15)
                )
            for r in rows:
                if r[-1]:
                    pg.draw.rect(
                        win, RED, self.px(28 + (984 + self.extra) * r[0] / duration, 748, 3, 10)
                    )
            pg.draw.circle(
                win,
                TEAL,
                self.px(28 + (984 + self.extra) * t / duration, 753),
                round(8 * self.scale),
            )
        self.display.flip()

    def draw_plan(self, rows, index):
        self.text(708, 535, "PLANNER", 18, MUTED)
        events = [(i, msg) for i, msg in self.meta["decisions"] if i <= index]
        plan = next((msg for _, msg in reversed(events) if " at " in msg), "Starting")
        for j, line in enumerate(textwrap.wrap(plan, 42)[:4]):
            self.text(708, 560 + 20 * j, line, 18)
        if not rows[index][13]:
            parking = "Parked" if self.meta["parked"] else "Outside loading zone"
            self.text(
                708,
                650,
                self.meta.get("result", "ended").capitalize() + "    /    " + parking,
                18,
                TEAL if self.meta["parked"] else RED,
            )
        elif events and events[-1][1] != plan:
            self.text(708, 650, events[-1][1], 18, GOLD)
        if not self.replay:
            self.text(708, 722, "Esc    End auto and save run", 18, MUTED)
            return
        self.text(708, 694, "Space  Pause     Left / right  Step", 18, MUTED)
        self.text(708, 716, "Gold ticks mark decisions", 18, GOLD)

    def poll_close(self):
        for event in pg.event.get():
            self.camera_event(event)
            if event.type in (pg.QUIT, pg.WINDOWCLOSE) or (
                event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE
            ):
                return True
        return False


class MapSurface:
    """Render the existing field map without opening an SDL window."""

    def __init__(self, meta):
        self.meta = meta
        self.scale = 0

    def draw(self, rows, index, side):
        if self.scale != side / 648:
            self.scale = side / 648
            self.window = pg.Surface((side, side))
            pg.font.init()
            self.font = pg.font.Font(None, round(18 * self.scale))

        def screen(x, y):
            return self.px(x * 4.5, 648 - y * 4.5)

        win = self.window
        stroke = round(self.scale)
        x, y, a = rows[index][1:4]
        ox, oy, oa, contact = rows[index][-4:]
        win.fill(PANEL)
        for i in range(0, 145, 24):
            pg.draw.line(win, "#2c3c50", screen(i, 0), screen(i, 144), stroke)
            pg.draw.line(win, "#2c3c50", screen(0, i), screen(144, i), stroke)
        if "zone" in self.meta:
            x0, x1, y0, y1 = self.meta["zone"]
            pg.draw.rect(
                win,
                TEAL,
                pg.Rect(screen(x0, y1), self.px((x1 - x0) * 4.5, (y1 - y0) * 4.5)),
                2 * stroke,
            )
        for name, (cx, cy, w, h) in self.meta["boxes"].items():
            rect = pg.Rect(screen(cx - w / 2, cy + h / 2), self.px(w * 4.5, h * 4.5))
            color = RED if name in contact.split(",") else "#3c5066"
            pg.draw.rect(win, color, rect)
            if w == 45:
                win.blit(
                    self.font.render("HIVE ZONE", True, INK),
                    self.px(cx * 4.5 - 45, 648 - cy * 4.5 - 7),
                )
        if "game" in self.meta:
            positions = self.meta["game"][index][3:].reshape(-1, 3)
            colors = {"Pollen": GOLD, "Blue Nectar": "#508aff", "Red Nectar": RED}
            for (kind, _), (bx, by, bz) in zip(START, positions):
                if 0 <= by <= 144:
                    pg.draw.circle(
                        win,
                        colors[kind],
                        screen(bx, by),
                        round(self.scale * 2.25 * PIECES[kind][0]),
                    )
        if self.meta.get("via"):
            plan = [screen(rows[0][1], rows[0][2])]
            for tx, ty, _ in self.meta["via"]:
                plan.append(screen(tx, ty))
                pg.draw.circle(win, GOLD, plan[-1], 5 * stroke, 2 * stroke)
            pg.draw.lines(win, GOLD, False, plan, stroke)
        path = [screen(r[1], r[2]) for r in rows[: index + 1 : 3]]
        if len(path) > 1:
            pg.draw.lines(win, "#4cafa3", False, path, 3 * stroke)
        for r in rows[: index + 1]:
            if r[-1]:
                pg.draw.circle(win, RED, screen(r[1], r[2]), 4 * stroke)
        offset = self.meta.get("cad_yaw", 0)
        oa += offset
        c, sn = math.cos(a + offset), math.sin(a + offset)

        def point(u, v):
            return screen(x + c * u - sn * v, y + sn * u + c * v)

        body = [point(*p) for p in self.meta["hull"]]
        pg.draw.polygon(win, "#1b605f", body)
        pg.draw.polygon(win, RED if contact else TEAL, body, 3 * stroke)
        if "mechanism" in self.meta:
            for outline in outlines(self.meta["mechanism"][index]):
                pg.draw.polygon(win, GOLD, [point(*p) for p in outline], stroke)
        c, sn = math.cos(a), math.sin(a)
        pg.draw.polygon(win, INK, [point(5, 0), point(-2, 3), point(-1, 0), point(-2, -3)])
        if self.meta["delay_ms"] or self.meta["odom_scale"] != 1:
            ghost = [
                screen(
                    ox + math.cos(oa) * u - math.sin(oa) * v,
                    oy + math.sin(oa) * u + math.cos(oa) * v,
                )
                for u, v in self.meta["hull"]
            ]
            pg.draw.polygon(win, GOLD, ghost, 2 * stroke)
        return win

    def px(self, x, y):
        return round(x * self.scale), round(y * self.scale)

    def frame(self, rows, index, side):
        return pg.image.tobytes(self.draw(rows, index, side), "RGBA", True)


def watch_auto(meta, pipe):
    """Request the next batch only after drawing. Slow displays skip intermediate draws."""
    # Native CAD converters may print directly to stdout, which belongs to the JVM.
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    view = make_viewer(meta)
    print("Live auto view:", "3D" if view.scene else "map", file=sys.stderr)
    rows = []
    clock = pg.time.Clock()
    with pipe:
        try:
            while True:
                if view.poll_close():
                    pipe.send(False)
                    return
                pipe.send(True)
                batch, samples, status = pipe.recv()
                rows.extend(batch)
                for key, values in samples.items():
                    meta[key].extend(values)
                meta.update(status)
                view.draw(rows, len(rows) - 1)
                clock.tick(60)
        except (EOFError, BrokenPipeError, ConnectionResetError):
            return


def replay(path):
    meta = json.loads(path.with_suffix(".json").read_text())
    with path.open() as file:
        reader = csv.reader(file)
        next(reader)
        rows = [[*map(float, row[:-1]), row[-1]] for row in reader]
    if "game_version" in meta:
        with np.load(path.with_suffix(".game.npz")) as data:
            meta["game"] = data["frames"]
            if "mechanism" in data:
                meta["mechanism"] = data["mechanism"]
                if meta["mechanism"].shape != (len(rows), 3):
                    raise ValueError("Mismatched intake recording")
            if "rotors" in data:
                meta["rotors"] = data["rotors"]
                if meta["rotors"].shape != (len(rows), len(WHEELS)) or "outtake" not in data:
                    raise ValueError("Mismatched rotor recording")
            if "outtake" in data:
                meta["outtake"] = data["outtake"]
                if meta["outtake"].shape != (len(rows), 6):
                    raise ValueError("Mismatched outtake recording")
        if meta["game_version"] != 1 or meta["game"].shape != (len(rows), 3 + 3 * len(START)):
            raise ValueError("Incompatible game recording or mismatched replay files")
    times = [row[0] for row in rows]
    view = make_viewer(meta, replay=True)
    if not isinstance(view, Viewer):
        return view.play(rows, times)
    clock = pg.time.Clock()
    t, playing = 0, True
    while True:
        delta = clock.tick(60) / 1000
        for event in pg.event.get():
            view.camera_event(event)
            if event.type in (pg.QUIT, pg.WINDOWCLOSE) or (
                event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE
            ):
                return
            if event.type == pg.KEYDOWN:
                if event.key == pg.K_SPACE:
                    if t >= times[-1]:
                        t = 0
                    playing = not playing
                if event.key == pg.K_HOME:
                    t = 0
                if event.key in (pg.K_COMMA, pg.K_PERIOD):
                    playing = False
                    if event.key == pg.K_COMMA:
                        t = times[max(0, bisect.bisect_left(times, t) - 1)]
                    else:
                        t = times[min(len(times) - 1, bisect.bisect_right(times, t))]
                if event.key in (pg.K_LEFT, pg.K_RIGHT):
                    playing = False
                    t += 0.1 if event.key == pg.K_RIGHT else -0.1
            if event.type == pg.MOUSEBUTTONDOWN and event.button == 1 and event.pos[1] >= 730:
                playing = False
                t = times[-1] * (event.pos[0] - 28) / (984 + view.extra)
        t = max(0, min(times[-1], t + delta * playing))
        if t >= times[-1]:
            playing = False
        view.draw(rows, max(0, bisect.bisect_right(times, t) - 1))


if __name__ == "__main__":
    replay(Path(sys.argv[1]))
