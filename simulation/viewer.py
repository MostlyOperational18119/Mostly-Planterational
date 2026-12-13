"""Local live driver station and offline replay. No CAD files needed to replay."""

import bisect
import csv
import json
import math
import os
import sys
from pathlib import Path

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


def screen(x, y):
    return round(28 + x * 4.5), round(712 - y * 4.5)


class Viewer:
    def __init__(self, meta, replay=False):
        pg.display.init()
        pg.font.init()
        self.window = pg.display.set_mode((1040, 790))
        pg.display.set_caption("18119  /  Wall-E simulator")
        self.fonts = {s: pg.font.Font(None, s) for s in (18, 22, 26, 34)}
        self.meta = meta
        self.replay = replay
        self.pad = None
        if not replay:
            controller.init()
            for i in range(controller.get_count()):
                if controller.is_controller(i):
                    self.pad = controller.Controller(i)
                    break

    def controls(self):
        for event in pg.event.get():
            if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                return None
        keys = pg.key.get_pressed()
        speed = 0.35 if keys[pg.K_LSHIFT] else 0.75
        sticks = [
            speed * (keys[a] - keys[b])
            for a, b in [(pg.K_w, pg.K_s), (pg.K_a, pg.K_d), (pg.K_q, pg.K_e)]
        ]
        buttons = [keys[key] for key in (pg.K_r, pg.K_f, pg.K_UP, pg.K_RIGHT, pg.K_b)]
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
                )
            ):
                buttons[i] |= self.pad.get_button(button)
        return sticks, sum(1 << i for i, held in enumerate(buttons) if held)

    def text(self, x, y, content, size=22, color=INK):
        self.window.blit(self.fonts[size].render(content, True, color), (x, y))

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
            oa,
            contact,
        ) = rows[index]
        win = self.window
        win.fill(BG)
        self.text(28, 22, "18119    /    WALL-E", 26, TEAL)
        self.text(258, 24, self.meta["scenario"].upper() + "     /     " + self.meta["body"], 22)
        pg.draw.rect(win, PANEL, (28, 64, 648, 648))
        for i in range(0, 145, 24):
            pg.draw.line(win, "#2c3c50", screen(i, 0), screen(i, 144))
            pg.draw.line(win, "#2c3c50", screen(0, i), screen(144, i))
        for name, (cx, cy, w, h) in self.meta["boxes"].items():
            rect = pg.Rect(*screen(cx - w / 2, cy + h / 2), round(w * 4.5), round(h * 4.5))
            color = RED if name in contact.split(",") else "#3c5066"
            pg.draw.rect(win, color, rect)
            if w == 45:
                self.text(rect.centerx - 45, rect.centery - 7, "HIVE ZONE", 18)
        if self.meta.get("via"):
            plan = [screen(rows[0][1], rows[0][2])]
            for tx, ty, _ in self.meta["via"]:
                plan.append(screen(tx, ty))
                pg.draw.circle(win, GOLD, plan[-1], 5, 2)
            pg.draw.lines(win, GOLD, False, plan, 1)
        path = [screen(r[1], r[2]) for r in rows[: index + 1 : 3]]
        if len(path) > 1:
            pg.draw.lines(win, "#4cafa3", False, path, 3)
        for r in rows[: index + 1]:
            if r[-1]:
                pg.draw.circle(win, RED, screen(r[1], r[2]), 4)
        c, sn = math.cos(a), math.sin(a)

        def point(u, v):
            return screen(x + c * u - sn * v, y + sn * u + c * v)

        body = [point(*p) for p in self.meta["hull"]]
        pg.draw.polygon(win, "#1b605f", body)
        pg.draw.polygon(win, RED if contact else TEAL, body, 3)
        pg.draw.polygon(win, INK, [point(5, 0), point(-2, 3), point(-1, 0), point(-2, -3)])
        if self.meta["delay_ms"] or self.meta["odom_scale"] != 1:
            ghost = [
                screen(
                    ox + math.cos(oa) * u - math.sin(oa) * v,
                    oy + math.sin(oa) * u + math.cos(oa) * v,
                )
                for u, v in self.meta["hull"]
            ]
            pg.draw.polygon(win, GOLD, ghost, 2)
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
            pg.draw.rect(win, "#28384a", (802, top + 3, 140, 10))
            pg.draw.rect(
                win,
                TEAL if value >= 0 else GOLD,
                (872 + min(0, value * 70), top + 3, abs(value * 70), 10),
            )
            self.text(953, top, f"{value:+.2f}")
        self.text(708, 446, f"Intake servo   {servo:.2f}     Ramp   {ramp:.2f}")
        self.text(708, 509, "REPLAY CONTROLS" if self.replay else "DRIVER CONTROLS", 18, MUTED)
        hints = (
            [
                "Space    Play / pause",
                "Left / right    Step 0.1 s",
                "Click timeline to seek",
                "Home    Restart",
                "Esc    Close",
            ]
            if self.replay
            else [
                "WASD    Drive        Q / E    Turn",
                "Shift    Slow        R / F    Collect / eject",
                "Up    Ramp        Right    Intake",
                "B + right    Nectar",
                "Esc    End and save run",
            ]
        )
        for i, hint in enumerate(hints):
            self.text(708, 542 + i * 33, hint, 22)
        if self.replay:
            pg.draw.rect(win, "#35455b", (28, 750, 984, 6))
            duration = max(0.001, rows[-1][0])
            for r in rows:
                if r[-1]:
                    pg.draw.rect(win, RED, (28 + 984 * r[0] / duration, 748, 3, 10))
            pg.draw.circle(win, TEAL, (round(28 + 984 * t / duration), 753), 8)
        pg.display.flip()


def replay(path):
    meta = json.loads(path.with_suffix(".json").read_text())
    with path.open() as file:
        reader = csv.reader(file)
        next(reader)
        rows = [[*map(float, row[:-1]), row[-1]] for row in reader]
    times = [row[0] for row in rows]
    view = Viewer(meta, replay=True)
    clock = pg.time.Clock()
    t, playing = 0, True
    while True:
        delta = clock.tick(60) / 1000
        for event in pg.event.get():
            if event.type == pg.QUIT or (event.type == pg.KEYDOWN and event.key == pg.K_ESCAPE):
                return
            if event.type == pg.KEYDOWN:
                if event.key == pg.K_SPACE:
                    if t >= times[-1]:
                        t = 0
                    playing = not playing
                if event.key == pg.K_HOME:
                    t = 0
                if event.key in (pg.K_LEFT, pg.K_RIGHT):
                    playing = False
                    t += 0.1 if event.key == pg.K_RIGHT else -0.1
            if event.type == pg.MOUSEBUTTONDOWN and event.pos[1] >= 730:
                playing = False
                t = times[-1] * (event.pos[0] - 28) / 984
        t = max(0, min(times[-1], t + delta * playing))
        if t >= times[-1]:
            playing = False
        view.draw(rows, max(0, bisect.bisect_right(times, t) - 1))


if __name__ == "__main__":
    replay(Path(sys.argv[1]))
