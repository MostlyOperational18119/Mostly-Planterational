"""AppKit presentation for the shared simulator. Only imported on macOS."""

import bisect
import math
import os
import sys
import time

import AppKit as A
import objc
import Quartz as Q
from GameController import GCController

CAMERAS = ("field", "follow", "chase", "hive", "shot", "intake", "feed")
WIDTH, HEIGHT, PANEL = 1190, 728, 278


def rect(x, y, w, h):
    return A.NSMakeRect(x, y, w, h)


def label(parent, text, frame, size=13, *, secondary=False, bold=False, numeric=False):
    field = A.NSTextField.labelWithString_(text)
    field.setFrame_(frame)
    weight = A.NSFontWeightSemibold if bold else A.NSFontWeightRegular
    font = (
        A.NSFont.monospacedDigitSystemFontOfSize_weight_
        if numeric
        else A.NSFont.systemFontOfSize_weight_
    )
    field.setFont_(font(size, weight))
    if secondary:
        field.setTextColor_(A.NSColor.secondaryLabelColor())
    if numeric:
        field.setAlignment_(A.NSTextAlignmentRight)
    parent.addSubview_(field)
    return field


def symbol(name, title):
    return A.NSImage.imageWithSystemSymbolName_accessibilityDescription_(name, title)


def button(parent, target, action, icon, title, frame):
    control = A.NSButton.buttonWithImage_target_action_(symbol(icon, title), target, action)
    control.setBordered_(False)
    control.setFrame_(frame)
    control.setToolTip_(title)
    parent.addSubview_(control)
    return control


def segment(parent, values, target, action, frame):
    control = A.NSSegmentedControl.segmentedControlWithLabels_trackingMode_target_action_(
        values, A.NSSegmentSwitchTrackingSelectOne, target, action
    )
    control.setFrame_(frame)
    control.setSelectedSegment_(0)
    parent.addSubview_(control)
    return control


class Viewport(A.NSView):
    """Display bottom-up RGBA pixels at the backing store's native resolution."""

    def drawRect_(self, dirty):
        A.NSColor.colorWithWhite_alpha_(0.065, 1).setFill()
        A.NSRectFill(self.bounds())
        if self.image is None:
            return
        context = A.NSGraphicsContext.currentContext().CGContext()
        w, h = self.bounds().size
        Q.CGContextTranslateCTM(context, 0, h)
        Q.CGContextScaleCTM(context, 1, -1)
        target = self.bounds()
        if self.owner.map:
            side = min(w, h)
            target = rect((w - side) / 2, (h - side) / 2, side, side)
        Q.CGContextDrawImage(context, target, self.image)

    def mouseDragged_(self, event):
        if not self.owner.map:
            self.owner.scene.camera.orbit(event.deltaX(), event.deltaY())
            self.owner.dirty = True

    def scrollWheel_(self, event):
        if not self.owner.map:
            ticks = event.scrollingDeltaY() * (0.08 if event.hasPreciseScrollingDeltas() else 1)
            self.owner.scene.camera.zoom(max(-4, min(4, ticks)))
            self.owner.dirty = True

    def magnifyWithEvent_(self, event):
        if not self.owner.map:
            self.owner.scene.camera.zoom(event.magnification() * 8)
            self.owner.dirty = True


class Markers(A.NSView):
    """Planner decisions and obstacle contacts, aligned with the slider thumb."""

    def drawRect_(self, dirty):
        width = self.bounds().size.width
        for ticks, color in (
            (self.decisions, A.NSColor.systemOrangeColor()),
            (self.contacts, A.NSColor.systemRedColor()),
        ):
            color.setFill()
            for point in ticks:
                A.NSRectFill(rect(round(point * width) - 1, 0, 2, 5))


class Meter(A.NSView):
    def drawRect_(self, dirty):
        w, h = self.bounds().size
        A.NSColor.quaternaryLabelColor().setFill()
        A.NSBezierPath.bezierPathWithRoundedRect_xRadius_yRadius_(
            self.bounds(), h / 2, h / 2
        ).fill()
        (
            A.NSColor.controlAccentColor() if self.value >= 0 else A.NSColor.systemOrangeColor()
        ).setFill()
        extent = self.value * w / 2
        A.NSRectFill(rect(w / 2 + min(extent, 0), 0, abs(extent), h))
        A.NSColor.secondaryLabelColor().setFill()
        A.NSRectFill(rect(w / 2, 0, 1, h))


class Actions(A.NSObject):
    """Native controls send their actions here on the main thread."""

    def choose_(self, sender):
        self.owner.choose(sender.selectedSegment())

    def outlines_(self, sender):
        self.owner.scene.overlay = bool(sender.state())
        self.owner.dirty = True

    def stop_(self, sender):
        self.owner.closed = True

    def toggle_(self, sender):
        self.owner.toggle()

    def restart_(self, sender):
        self.owner.t = 0

    def previous_(self, sender):
        self.owner.step(-1)

    def next_(self, sender):
        self.owner.step(1)

    def seek_(self, sender):
        self.owner.t = sender.doubleValue()
        self.owner.playing = False
        self.owner.sync_play()
        # AppKit tracks the slider in a nested event loop until mouse-up.
        self.owner.draw(
            self.owner.rows, max(0, bisect.bisect_right(self.owner.times, self.owner.t) - 1)
        )

    def speed_(self, sender):
        self.owner.rate = (0.25, 0.5, 1, 2)[sender.selectedSegment()]

    def decision_(self, sender):
        index = sender.indexOfSelectedItem()
        if index:
            self.owner.t = self.owner.times[self.owner.meta["decisions"][index - 1][0]]
            self.owner.playing = False
            self.owner.sync_play()
            sender.selectItemAtIndex_(0)

    def hive_(self, sender):
        self.owner.hive = sender.selectedSegment()

    def drop_(self, sender):
        self.owner.feeds.append((self.owner.hive, bool(sender.tag())))


class CocoaViewer:
    def __init__(self, meta, replay, map_class):
        self.meta = meta
        self.replay = replay
        self.manual = not replay and "decisions" not in meta
        self.hive = int(meta.get("alliance") == "blue")
        self.feeds = []
        self.keys = set()
        self.pressed = set()
        self.closed = False
        self.dirty = True
        self.t, self.rate, self.playing = 0, 1, True
        self.app = A.NSApplication.sharedApplication()
        self.app.setActivationPolicy_(A.NSApplicationActivationPolicyRegular)
        self.actions = Actions.alloc().init()
        self.actions.owner = self
        self.install_menu()
        self.app.finishLaunching()
        style = (
            A.NSWindowStyleMaskTitled
            | A.NSWindowStyleMaskClosable
            | A.NSWindowStyleMaskMiniaturizable
            | A.NSWindowStyleMaskResizable
        )
        self.window = win = A.NSWindow.alloc().initWithContentRect_styleMask_backing_defer_(
            rect(0, 0, WIDTH, HEIGHT), style, A.NSBackingStoreBuffered, False
        )
        win.setReleasedWhenClosed_(False)
        win.setContentMinSize_((980, 660))
        title = meta["scenario"].title()
        if "placement" in meta:
            title = f"{meta['alliance'].title()} · {meta['placement'].title()} start"
        win.setTitle_(f"Wall-E   —   {title}   ·   {'Replay' if replay else 'Live'}")
        win.center()
        self.root = win.contentView()
        self.viewport = Viewport.alloc().initWithFrame_(rect(0, 0, 1, 1))
        self.viewport.owner = self
        self.viewport.image = None
        self.root.addSubview_(self.viewport)
        self.color_space = Q.CGColorSpaceCreateWithName(Q.kCGColorSpaceSRGB)
        self.map_surface = map_class(meta)
        self.scene = None
        self.layout()
        if os.environ.get("SIM_VIEW") != "2d":
            try:
                from scene import Scene

                self.scene = Scene(meta, self.pixel_size())
            except (ImportError, RuntimeError, ValueError, OSError) as exc:
                print(f"3D unavailable, using map: {exc}", file=sys.stderr)
        self.map = self.scene is None
        self.build_toolbar()
        self.build_inspector()
        self.build_transport()
        self.layout()
        win.makeKeyAndOrderFront_(None)
        self.app.activateIgnoringOtherApps_(True)
        self.previous = None

    def install_menu(self):
        menu = A.NSMenu.alloc().init()
        item = A.NSMenuItem.alloc().init()
        menu.addItem_(item)
        submenu = A.NSMenu.alloc().initWithTitle_("Wall-E")
        item.setSubmenu_(submenu)
        for title, action, key in (
            ("Hide Wall-E", "hide:", "h"),
            ("Close Window", "performClose:", "w"),
            ("Quit Wall-E", "stop:", "q"),
        ):
            entry = submenu.addItemWithTitle_action_keyEquivalent_(title, action, key)
            entry.setTarget_(self.actions if key == "q" else None)
        self.app.setMainMenu_(menu)

    def build_toolbar(self):
        self.modes = list(CAMERAS if "rotors" in self.meta else CAMERAS[:-1]) if self.scene else []
        self.modes.append("map")
        names = ["HIVE" if m == "hive" else m.title() for m in self.modes]
        self.camera = segment(self.root, names, self.actions, "choose:", rect(0, 0, 600, 28))
        self.camera.setSelectedSegment_(
            self.modes.index("map" if self.map else self.scene.camera.mode)
        )
        for i, name in enumerate(names):
            self.camera.setToolTip_forSegment_(f"{name}  ({'Tab' if name == 'Map' else i + 1})", i)
        self.outlines = A.NSButton.checkboxWithTitle_target_action_(
            "Collision outlines", self.actions, "outlines:"
        )
        self.outlines.setEnabled_(not self.map)
        self.root.addSubview_(self.outlines)

    def build_inspector(self):
        self.panel = A.NSVisualEffectView.alloc().initWithFrame_(rect(0, 0, PANEL, HEIGHT))
        self.panel.setMaterial_(A.NSVisualEffectMaterialSidebar)
        self.panel.setBlendingMode_(A.NSVisualEffectBlendingModeWithinWindow)
        self.root.addSubview_(self.panel)
        self.values = {}
        self.meters = {}
        y = HEIGHT - 32

        def group(title, icon):
            nonlocal y
            if self.values:
                y += 4
                line = A.NSBox.alloc().initWithFrame_(rect(18, y, PANEL - 36, 1))
                line.setBoxType_(A.NSBoxSeparator)
                self.panel.addSubview_(line)
                y -= 28
            image = A.NSImageView.imageViewWithImage_(symbol(icon, title))
            image.setContentTintColor_(A.NSColor.controlAccentColor())
            image.setFrame_(rect(17, y + 2, 18, 18))
            self.panel.addSubview_(image)
            label(self.panel, title, rect(42, y, PANEL - 60, 20), 14, bold=True)
            y -= 24

        def row(key, title):
            nonlocal y
            label(self.panel, title, rect(18, y, 109, 20), secondary=True)
            self.values[key] = label(self.panel, "—", rect(119, y, PANEL - 137, 20), numeric=True)
            if key in ("forward", "left", "turn", "intake"):
                meter = Meter.alloc().initWithFrame_(rect(117, y + 8, 86, 5))
                meter.value = 0
                self.panel.addSubview_(meter)
                self.meters[key] = meter
            y -= 21

        group("Position", "location")
        row("xy", "X / Y")
        row("heading", "Heading")
        row("speed", "Speed")
        row("contact", "Contact")
        if self.meta["delay_ms"] or self.meta["odom_scale"] != 1:
            row("error", "Odometry error")
        group("Drive", "steeringwheel")
        row("forward", "Forward")
        row("left", "Left")
        row("turn", "Turn")
        row("intake", "Intake power")
        group("Mechanisms", "gearshape")
        row("arm", "Intake")
        row("ramp", "Ramp")
        if "outtake" in self.meta:
            row("rpm", "Flywheel")
            row("gate", "Gate / Feed")
            row("shots", "Released")
        if "game" in self.meta:
            group("Game pieces", "circle.grid.2x2")
            row("held", "Held")
            row("red", "Red HIVE")
            row("blue", "Blue HIVE")
        if "decisions" in self.meta:
            group("Planner", "point.topleft.down.to.point.bottomright.curvepath")
        elif self.manual:
            group("Driver controls", "gamecontroller")
        else:
            group("Recording", "film")
        self.note = A.NSTextField.wrappingLabelWithString_("")
        self.note.setFont_(A.NSFont.systemFontOfSize_(12))
        self.panel.addSubview_(self.note)
        self.note_top = HEIGHT - y - 20
        for view in self.panel.subviews():
            view.setAutoresizingMask_(A.NSViewMinYMargin)

    def build_transport(self):
        root = self.root
        self.elapsed = label(root, "0:00.00", rect(0, 0, 72, 22), 14, bold=True, numeric=True)
        if self.replay:
            self.restart = button(
                root,
                self.actions,
                "restart:",
                "backward.end.fill",
                "Restart (Home)",
                rect(12, 17, 30, 30),
            )
            button(
                root,
                self.actions,
                "previous:",
                "backward.frame.fill",
                "Previous frame (,)",
                rect(44, 17, 30, 30),
            )
            self.play_button = button(
                root,
                self.actions,
                "toggle:",
                "pause.fill",
                "Play or pause (Space)",
                rect(78, 15, 34, 34),
            )
            button(
                root,
                self.actions,
                "next:",
                "forward.frame.fill",
                "Next frame (.)",
                rect(116, 17, 30, 30),
            )
            self.slider = A.NSSlider.sliderWithValue_minValue_maxValue_target_action_(
                0, 0, 1, self.actions, "seek:"
            )
            self.slider.setContinuous_(True)
            root.addSubview_(self.slider)
            self.markers = Markers.alloc().initWithFrame_(rect(0, 0, 1, 1))
            self.markers.decisions = []
            self.markers.contacts = []
            self.markers.setToolTip_("Orange marks decisions. Red marks contact.")
            root.addSubview_(self.markers)
            self.duration = label(root, "", rect(0, 0, 70, 22), secondary=True, numeric=True)
            self.speed = segment(
                root, ["¼×", "½×", "1×", "2×"], self.actions, "speed:", rect(0, 0, 158, 26)
            )
            self.speed.setSelectedSegment_(2)
            if self.meta.get("decisions"):
                self.chapters = A.NSPopUpButton.alloc().initWithFrame_pullsDown_(
                    rect(0, 0, 150, 26), False
                )
                self.chapters.addItemWithTitle_("Decisions")
                for j, (_, msg) in enumerate(self.meta["decisions"]):
                    self.chapters.addItemWithTitle_(f"{j + 1}. {msg[:65]}")
                self.chapters.setTarget_(self.actions)
                self.chapters.setAction_("decision:")
                root.addSubview_(self.chapters)
        else:
            self.end = A.NSButton.buttonWithTitle_target_action_(
                "Stop & Save", self.actions, "stop:"
            )
            root.addSubview_(self.end)
            if self.manual:
                self.target = segment(
                    root, ["Red", "Blue"], self.actions, "hive:", rect(114, 19, 106, 26)
                )
                self.target.setSelectedSegment_(self.hive)
                for i, name in enumerate(("Pollen", "Nectar")):
                    control = A.NSButton.buttonWithTitle_target_action_(
                        f"Drop {name}", self.actions, "drop:"
                    )
                    control.setTag_(i)
                    control.setFrame_(rect(228 + i * 109, 17, 108, 30))
                    root.addSubview_(control)
            else:
                label(root, "Autonomous run", rect(110, 22, 200, 20), secondary=True)

    def layout(self):
        w, h = self.root.bounds().size
        main = w - PANEL
        self.viewport.setFrame_(rect(0, 64, main, h - 114))
        if not hasattr(self, "panel"):
            return
        self.panel.setFrame_(rect(main, 0, PANEL, h))
        self.note.setFrame_(rect(18, 10, PANEL - 36, h - self.note_top - 10))
        self.camera.setFrame_(rect(14, h - 39, min(main - 184, 630) if self.scene else 70, 28))
        self.outlines.setFrame_(rect(main - 154, h - 36, 148, 22))
        self.elapsed.setFrame_(rect(148 if self.replay else 16, 21, 70, 22))
        if self.replay:
            end = main - 176
            self.speed.setFrame_(rect(end, 19, 158, 26))
            if hasattr(self, "chapters"):
                end -= 122
                self.chapters.setFrame_(rect(end, 18, 116, 28))
            self.duration.setFrame_(rect(end - 80, 21, 66, 22))
            self.slider.setFrame_(rect(230, 18, end - 315, 27))
            self.markers.setFrame_(rect(238, 12, end - 331, 5))
        else:
            self.end.setFrame_(rect(main - 132, 16, 116, 32))

    def pixel_size(self):
        return tuple(
            max(1, round(v))
            for v in self.viewport.convertRectToBacking_(self.viewport.bounds()).size
        )

    def choose(self, index):
        mode = self.modes[index]
        self.map = mode == "map"
        if not self.map:
            self.scene.camera.preset(mode)
        self.camera.setSelectedSegment_(index)
        self.outlines.setEnabled_(not self.map)
        self.dirty = True

    def sync_play(self):
        self.play_button.setImage_(
            symbol("pause.fill" if self.playing else "play.fill", "Play or pause")
        )

    def toggle(self):
        if self.t >= self.times[-1]:
            self.t = 0
        self.playing = not self.playing
        self.sync_play()

    def step(self, direction):
        self.playing = False
        self.sync_play()
        if direction < 0:
            self.t = self.times[max(0, bisect.bisect_left(self.times, self.t) - 1)]
        else:
            self.t = self.times[min(len(self.times) - 1, bisect.bisect_right(self.times, self.t))]

    def key(self, event):
        key = (event.charactersIgnoringModifiers() or "").lower()
        if event.type() == A.NSEventTypeKeyUp:
            self.keys.discard(key)
            return
        self.keys.add(key)
        if self.manual and not event.isARepeat():
            self.pressed.add(key)
        if key == "\x1b":
            self.closed = True
        elif key in tuple("1234567") and int(key) < len(self.modes):
            self.choose(int(key) - 1)
        elif key == "\t" and self.scene:
            self.choose(
                self.modes.index(self.scene.camera.mode) if self.map else len(self.modes) - 1
            )
        elif key == "c" and not self.map and not event.isARepeat():
            self.scene.overlay = not self.scene.overlay
            self.outlines.setState_(self.scene.overlay)
            self.dirty = True
        elif self.replay:
            if key == " " and not event.isARepeat():
                self.toggle()
            elif key in (",", "."):
                self.step(-1 if key == "," else 1)
            elif key in ("\uf702", "\uf703"):
                self.playing = False
                self.sync_play()
                self.t += -0.1 if key == "\uf702" else 0.1
            elif key == "\uf729":
                self.t = 0
        elif self.manual and not event.isARepeat():
            if key == "h":
                self.hive = 1 - self.hive
                self.target.setSelectedSegment_(self.hive)
            if key in ("p", "n"):
                self.feeds.append((self.hive, key == "n"))

    def poll_close(self):
        with objc.autorelease_pool():
            while not self.closed:
                event = self.app.nextEventMatchingMask_untilDate_inMode_dequeue_(
                    A.NSEventMaskAny, None, A.NSDefaultRunLoopMode, True
                )
                if event is None:
                    break
                if (
                    event.type() in (A.NSEventTypeKeyDown, A.NSEventTypeKeyUp)
                    and not event.modifierFlags() & A.NSEventModifierFlagCommand
                ):
                    self.key(event)
                else:
                    self.app.sendEvent_(event)
            if self.manual and not self.window.isKeyWindow():
                self.keys.clear()
                self.pressed.clear()
            hidden = self.window.isMiniaturized() or self.app.isHidden()
            if self.closed or (not self.window.isVisible() and not hidden):
                self.window.orderOut_(None)
                return True
            return False

    def controls(self):
        if self.poll_close():
            return None
        speed = 0.35 if A.NSEvent.modifierFlags() & A.NSEventModifierFlagShift else 0.75
        sticks = [speed * ((a in self.keys) - (b in self.keys)) for a, b in ("ws", "ad", "qe")]
        held = [
            k in self.keys or k in self.pressed for k in ("r", "f", "\uf700", "\uf703", "b", "x")
        ]
        self.pressed.clear()
        with objc.autorelease_pool():
            for device in GCController.controllers() if self.window.isKeyWindow() else ():
                pad = device.extendedGamepad()
                if pad is None:
                    continue
                for i, value in enumerate(
                    (
                        pad.leftThumbstick().yAxis().value(),
                        -pad.leftThumbstick().xAxis().value(),
                        -pad.rightThumbstick().xAxis().value(),
                    )
                ):
                    if abs(value) > 0.08:
                        sticks[i] = value
                for i, b in enumerate(
                    (
                        pad.rightShoulder(),
                        pad.leftShoulder(),
                        pad.dpad().up(),
                        pad.dpad().right(),
                        pad.buttonB(),
                        pad.buttonX(),
                    )
                ):
                    held[i] |= b.isPressed()
                break
        return sticks, sum(1 << i for i, value in enumerate(held) if value)

    def inspect(self, rows, index):
        t, x, y, a, vx, vy, _, f, s, turn, intake, servo, ramp, active, ox, oy, _, contact = rows[
            index
        ]
        meta = self.meta
        values = {
            "xy": f"{x:.1f} / {y:.1f} in",
            "heading": f"{math.degrees(a):z.1f}°",
            "speed": f"{math.hypot(vx, vy):.1f} in/s",
            "contact": contact or "Clear",
            "error": f"{math.hypot(x - ox, y - oy):.2f} in",
            "forward": f"{f:+.2f}",
            "left": f"{s:+.2f}",
            "turn": f"{turn:+.2f}",
            "intake": f"{intake:+.2f}",
            "arm": f"{servo:.2f}",
            "ramp": f"{ramp:.2f}",
        }
        if "mechanism" in meta:
            lift, fold, _ = meta["mechanism"][index]
            values.update(
                arm=f"{math.degrees(lift):.1f}°   /   {servo:.2f}",
                ramp=f"{math.degrees(fold):.1f}°   /   {ramp:.2f}",
            )
        if "outtake" in meta:
            rpm, target, _, feed, gate, shots = meta["outtake"][index]
            values.update(
                rpm=f"{rpm:.0f} / {target:.0f} rpm",
                gate=f"{gate:.2f} / {feed:.2f}",
                shots=str(int(shots)),
            )
        if "game" in meta:
            red, blue, held = meta["game"][index][:3]
            values.update(
                red=f"{math.degrees(red):+.1f}°",
                blue=f"{math.degrees(blue):+.1f}°",
                held=f"{int(held)} of 4",
            )
        for key, meter in self.meters.items():
            value = float(values[key])
            if meter.value != value:
                meter.value = value
                meter.setNeedsDisplay_(True)
        for key, field in self.values.items():
            if field.stringValue() != values[key]:
                field.setStringValue_(values[key])
        self.values["contact"].setTextColor_(
            A.NSColor.systemRedColor() if contact else A.NSColor.systemGreenColor()
        )
        if "decisions" in meta:
            events = [msg for i, msg in meta["decisions"] if i <= index]
            plan = next((msg for msg in reversed(events) if " at " in msg), "Starting")
            if not active:
                plan = (
                    meta.get("result", "ended").capitalize()
                    + " · "
                    + ("Parked" if meta["parked"] else "Outside loading zone")
                )
            elif events and events[-1] != plan:
                plan += "\n" + events[-1]
        elif self.manual and not self.window.isKeyWindow():
            plan = "Click the window to enable keyboard and controller input."
        elif self.manual:
            plan = "WASD   Drive     Q / E   Turn     ⇧   Slow\nR / F   Collect or eject     X   Launch\n↑   Ramp     →   Intake     B + →   Nectar"
        else:
            plan = f"{meta['body']} chassis\n{meta['delay_ms']:g} ms delay   ·   {meta['odom_scale']:g}× odometry"
        if self.note.stringValue() != plan:
            self.note.setStringValue_(plan)
            self.note.setToolTip_(plan)
        self.elapsed.setStringValue_(stamp(t))
        if self.replay:
            self.slider.setDoubleValue_(self.t)

    def draw(self, rows, index):
        with objc.autorelease_pool():
            size = tuple(self.root.bounds().size)
            if size != getattr(self, "size", None):
                self.layout()
                self.size = size
                self.dirty = True
            w, h = self.pixel_size()
            current = (index, w, h)
            if current == self.previous and not self.dirty:
                return
            self.previous = current
            self.dirty = False
            if self.map:
                w = h = min(w, h)
                pixels = self.map_surface.frame(rows, index, w)
            else:
                if self.scene.size != (w, h):
                    self.scene.resize((w, h))
                pixels = self.scene.draw(rows, index)
            provider = Q.CGDataProviderCreateWithCFData(pixels)
            self.viewport.image = Q.CGImageCreate(
                w,
                h,
                8,
                32,
                w * 4,
                self.color_space,
                Q.kCGImageAlphaNoneSkipLast,
                provider,
                None,
                False,
                Q.kCGRenderingIntentDefault,
            )
            self.viewport.setNeedsDisplay_(True)
            self.inspect(rows, index)
            self.window.displayIfNeeded()

    def play(self, rows, times):
        self.rows, self.times = rows, times
        duration = max(0.001, times[-1])
        self.markers.decisions = [times[i] / duration for i, _ in self.meta.get("decisions", [])]
        self.markers.contacts = [r[0] / duration for r in rows if r[-1]]
        self.slider.setMaxValue_(times[-1])
        self.duration.setStringValue_(stamp(times[-1]))
        last = time.monotonic()
        while not self.poll_close():
            now = time.monotonic()
            self.t = max(0, min(times[-1], self.t + (now - last) * self.playing * self.rate))
            last = now
            if self.playing and self.t >= times[-1]:
                self.playing = False
                self.sync_play()
            self.draw(rows, max(0, bisect.bisect_right(times, self.t) - 1))
            time.sleep(max(0, now + 1 / 60 - time.monotonic()))


def stamp(seconds):
    mins, secs = divmod(round(seconds, 2), 60)
    return f"{int(mins)}:{secs:05.2f}"
