//! AppKit runs on the main thread. No Objective-C host or Python bridge.
use crate::viewer::{Input, Transport};
use anyhow::{ensure, Result};
use objc2::{
    define_class, msg_send,
    rc::{autoreleasepool, Retained},
    sel, AnyThread, DefinedClass, MainThreadMarker, MainThreadOnly,
};
use objc2_app_kit::*;
use objc2_foundation::{
    NSArray, NSDefaultRunLoopMode, NSObject, NSPoint, NSRect, NSSize, NSString,
};
use objc2_game_controller::GCController;
use serde_json::Value;
use std::{
    cell::Cell,
    collections::HashSet,
    ffi::{c_void, CString},
    ptr,
};

type Id = *mut c_void;
extern "C" {
    fn CGLChoosePixelFormat(attrs: *const i32, fmt: *mut Id, count: *mut i32) -> i32;
    fn CGLCreateContext(fmt: Id, share: Id, ctx: *mut Id) -> i32;
    fn CGLSetCurrentContext(ctx: Id) -> i32;
    fn CGLReleasePixelFormat(fmt: Id);
    fn CGLReleaseContext(ctx: Id);
}
fn rect(x: f64, y: f64, w: f64, h: f64) -> NSRect {
    NSRect::new(NSPoint::new(x, y), NSSize::new(w, h))
}
fn ns(s: &str) -> Retained<NSString> {
    NSString::from_str(s)
}
define_class!(
 #[unsafe(super(NSObject))]
 #[thread_kind = MainThreadOnly]
 #[ivars = Cell<isize>]
 struct Actions;
 impl Actions{
 #[unsafe(method(clicked:))]
 fn clicked(&self,sender:&NSControl){self.ivars().set(sender.tag());}
 }
);
const PANEL: f64 = 264.;
pub struct Window {
    app: Retained<NSApplication>,
    window: Retained<NSWindow>,
    view: Retained<NSImageView>,
    panel: Retained<NSView>,
    camera: Retained<NSSegmentedControl>,
    outline: Retained<NSButton>,
    labels: Vec<(&'static str, Retained<NSTextField>)>,
    note: Retained<NSTextField>,
    elapsed: Retained<NSTextField>,
    slider: Retained<NSSlider>,
    play: Retained<NSButton>,
    rates: Retained<NSSegmentedControl>,
    chapters: Retained<NSPopUpButton>,
    times: Vec<f64>,
    marks: Vec<(f64, Retained<NSBox>)>,
    actions: Retained<Actions>,
    keys: HashSet<String>,
    mode: i32,
    blue: bool,
    previous: isize,
    feed: bool,
    ctx: GlContext,
}
struct GlContext(Id);
impl Drop for GlContext {
    fn drop(&mut self) {
        unsafe {
            if !self.0.is_null() {
                CGLSetCurrentContext(ptr::null_mut());
                CGLReleaseContext(self.0);
            }
        }
    }
}
impl GlContext {
    pub fn gl(&mut self) -> Result<glow::Context> {
        unsafe {
            // kCGLPFAOpenGLProfile, kCGLOGLPVersion_4_1_Core, kCGLPFAAccelerated.
            let attrs = [99, 0x4100, 73, 0];
            let mut fmt = ptr::null_mut();
            let mut count = 0;
            ensure!(
                CGLChoosePixelFormat(attrs.as_ptr(), &mut fmt, &mut count) == 0 && !fmt.is_null(),
                "OpenGL profile unavailable"
            );
            let result = CGLCreateContext(fmt, ptr::null_mut(), &mut self.0);
            CGLReleasePixelFormat(fmt);
            ensure!(
                result == 0 && CGLSetCurrentContext(self.0) == 0,
                "cannot create OpenGL context"
            );
            Ok(glow::Context::from_loader_function(|s| {
                libc::dlsym(libc::RTLD_DEFAULT, CString::new(s).unwrap().as_ptr()).cast()
            }))
        }
    }
}
impl Window {
    pub fn gl(&mut self) -> Result<glow::Context> {
        self.ctx.gl()
    }
    pub fn new(meta: &Value, mode: i32, cam: i32, feed: bool) -> Result<Self> {
        unsafe {
            let mtm = MainThreadMarker::new().unwrap();
            let app = NSApplication::sharedApplication(mtm);
            app.setActivationPolicy(NSApplicationActivationPolicy::Regular);
            app.finishLaunching();
            let actions: Retained<Actions> =
                msg_send![super(Actions::alloc(mtm).set_ivars(Cell::new(0))), init];
            let style = NSWindowStyleMask::Titled
                | NSWindowStyleMask::Closable
                | NSWindowStyleMask::Resizable
                | NSWindowStyleMask::Miniaturizable;
            let window = NSWindow::initWithContentRect_styleMask_backing_defer(
                NSWindow::alloc(mtm),
                rect(0., 0., 1190., 728.),
                style,
                NSBackingStoreType::Buffered,
                false,
            );
            window.setReleasedWhenClosed(false);
            window.setContentMinSize(NSSize::new(1030., 695.));
            let title = ["Drive", "Live auto", "Replay"][mode as usize];
            window.setTitle(&ns(&format!(
                "Wall-E   ·   {title}   —   {}   {}",
                meta["scenario"].as_str().unwrap_or(""),
                meta["alliance"].as_str().unwrap_or("")
            )));
            let root = window.contentView().unwrap();
            let view = NSImageView::new(mtm);
            view.setImageScaling(NSImageScaling::ScaleProportionallyUpOrDown);
            root.addSubview(&view);
            let panel = NSView::initWithFrame(NSView::alloc(mtm), rect(0., 0., PANEL, 680.));
            root.addSubview(&panel);
            let label = |parent: &NSView, text: &str, frame: NSRect, bold: bool| {
                let field = NSTextField::labelWithString(&ns(text), mtm);
                field.setFrame(frame);
                let font = if bold {
                    NSFont::boldSystemFontOfSize(13.)
                } else {
                    NSFont::monospacedDigitSystemFontOfSize_weight(12., 0.)
                };
                field.setFont(Some(&font));
                parent.addSubview(&field);
                field
            };
            let mut labels = vec![];
            let mut y = 664.;
            for (group, items) in [
                (
                    "Position",
                    &[
                        ("xy", "X / Y"),
                        ("heading", "Heading"),
                        ("speed", "Speed"),
                        ("contact", "Contact"),
                        ("error", "Odom error"),
                    ][..],
                ),
                (
                    "Drive",
                    &[
                        ("forward", "Forward"),
                        ("left", "Left"),
                        ("turn", "Turn"),
                        ("intake", "Intake power"),
                    ][..],
                ),
                (
                    "Mechanisms",
                    &[
                        ("arm", "Arm"),
                        ("ramp", "Ramp"),
                        ("rpm", "Flywheel"),
                        ("gate", "Gate / feed"),
                        ("shots", "Released"),
                        ("held", "Held"),
                    ][..],
                ),
                ("Field", &[("red", "Red HIVE"), ("blue", "Blue HIVE")][..]),
            ] {
                label(&panel, group, rect(18., y, 220., 20.), true);
                y -= 25.;
                for &(key, name) in items {
                    let l = label(&panel, name, rect(18., y, 100., 20.), false);
                    l.setTextColor(Some(&NSColor::secondaryLabelColor()));
                    let f = label(&panel, "—", rect(107., y, 139., 20.), false);
                    f.setAlignment(NSTextAlignment::Right);
                    labels.push((key, f));
                    y -= 23.;
                }
                y -= 14.;
            }
            let note = NSTextField::wrappingLabelWithString(&ns(""), mtm);
            note.setFrame(rect(18., 4., 228., y + 10.));
            panel.addSubview(&note);
            let segment = |names: &[&str], selected: isize| {
                let names =
                    NSArray::from_retained_slice(&names.iter().map(|s| ns(s)).collect::<Vec<_>>());
                let b = NSSegmentedControl::segmentedControlWithLabels_trackingMode_target_action(
                    &names,
                    NSSegmentSwitchTracking::SelectOne,
                    None,
                    None,
                    mtm,
                );
                b.setSelectedSegment(selected);
                root.addSubview(&b);
                b
            };
            let camera = segment(
                &[
                    "Field", "Follow", "Chase", "HIVE", "Shot", "Intake", "Feed", "Map",
                ],
                cam as isize,
            );
            camera.setEnabled_forSegment(feed, 6);
            let outline =
                NSButton::checkboxWithTitle_target_action(&ns("Outlines"), None, None, mtm);
            root.addSubview(&outline);
            let button = |text: &str, tag: isize, x: f64, w: f64| {
                let b = NSButton::buttonWithTitle_target_action(
                    &ns(text),
                    Some(&actions),
                    Some(sel!(clicked:)),
                    mtm,
                );
                b.setTag(tag);
                b.setFrame(rect(x, 14., w, 30.));
                root.addSubview(&b);
                b
            };
            let replay = mode == 2;
            let play = if replay {
                button("Pause", 1, 48., 74.)
            } else {
                button("Stop & Save", 9, 14., 118.)
            };
            let elapsed = label(&root, "0:00.00", rect(172., 18., 86., 20.), true);
            let slider = NSSlider::sliderWithValue_minValue_maxValue_target_action(
                0.,
                0.,
                1.,
                Some(&actions),
                Some(sel!(clicked:)),
                mtm,
            );
            slider.setTag(4);
            let rates = segment(&["¼×", "½×", "1×", "2×"], 2);
            rates.setHidden(!replay);
            let chapters = NSPopUpButton::initWithFrame_pullsDown(
                NSPopUpButton::alloc(mtm),
                rect(0., 0., 0., 0.),
                false,
            );
            let mut times = vec![];
            if replay {
                button("‹", 2, 12., 36.);
                button("›", 3, 122., 36.);
                root.addSubview(&slider);
                chapters.addItemWithTitle(&ns("Decisions"));
                chapters.setTag(7);
                chapters.setTarget(Some(&actions));
                chapters.setAction(Some(sel!(clicked:)));
                for entry in meta["chapters"].as_array().into_iter().flatten() {
                    times.push(entry[0].as_f64().unwrap());
                    chapters.addItemWithTitle(&ns(&format!(
                        "{}. {}",
                        times.len(),
                        entry[1].as_str().unwrap()
                    )));
                }
                if !times.is_empty() {
                    root.addSubview(&chapters);
                }
            } else if mode == 0 {
                for (i, name) in ["Switch HIVE", "Drop Pollen", "Drop Nectar"]
                    .iter()
                    .enumerate()
                {
                    button(name, 10 + i as isize, 274. + i as f64 * 126., 122.);
                }
            }
            let mut marks = vec![];
            if let Some(duration) = meta["duration"].as_f64().filter(|&d| d > 0.) {
                let hits = meta["contact_times"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(Value::as_f64);
                for (t, color) in times
                    .iter()
                    .map(|&t| (t, NSColor::systemOrangeColor()))
                    .chain(hits.map(|t| (t, NSColor::systemRedColor())))
                {
                    let tick = NSBox::new(mtm);
                    tick.setBoxType(NSBoxType::Custom);
                    tick.setBorderWidth(0.);
                    tick.setFillColor(&color);
                    root.addSubview(&tick);
                    marks.push((t / duration, tick));
                }
            }
            let ui = Self {
                marks,
                app,
                window,
                view,
                panel,
                camera,
                outline,
                labels,
                note,
                elapsed,
                slider,
                play,
                rates,
                chapters,
                times,
                actions,
                mode,
                blue: meta["alliance"] == "blue",
                previous: 1,
                keys: HashSet::new(),
                feed,
                ctx: GlContext(ptr::null_mut()),
            };
            ui.layout();
            ui.window.center();
            ui.window.makeKeyAndOrderFront(None);
            #[allow(deprecated)]
            ui.app.activateIgnoringOtherApps(true);
            Ok(ui)
        }
    }
    fn layout(&self) {
        let size = self.window.contentView().unwrap().bounds().size;
        let w = size.width - PANEL;
        let h = size.height;
        self.panel.setFrameOrigin(NSPoint::new(w, h - 698.));
        self.view.setFrame(rect(0., 56., w, h - 104.));
        self.camera
            .setFrame(rect(14., h - 38., (w - 135.).min(630.), 28.));
        self.outline.setFrame(rect(w - 104., h - 36., 100., 24.));
        let end = w - 174. - if self.times.is_empty() { 0. } else { 126. };
        self.slider.setFrame(rect(252., 16., end - 262., 26.));
        for (fraction, tick) in &self.marks {
            tick.setFrame(rect(260. + fraction * (end - 278.), 8., 2., 7.));
        }
        self.chapters.setFrame(rect(end, 14., 122., 30.));
        self.rates.setFrame(rect(w - 168., 14., 156., 30.));
    }
    pub fn poll(&mut self) -> Option<Input> {
        autoreleasepool(|_| self.events())
    }
    fn events(&mut self) -> Option<Input> {
        unsafe {
            let mut v = Input::default();
            let mut pressed = HashSet::new();
            let mut action = 0;
            while let Some(e) = self.app.nextEventMatchingMask_untilDate_inMode_dequeue(
                NSEventMask::Any,
                None,
                NSDefaultRunLoopMode,
                true,
            ) {
                let ty = e.r#type();
                if ty == NSEventType::KeyDown || ty == NSEventType::KeyUp {
                    let key = e
                        .charactersIgnoringModifiers()
                        .map(|s| s.to_string().to_lowercase())
                        .unwrap_or_default();
                    if ty == NSEventType::KeyUp {
                        self.keys.remove(&key);
                        continue;
                    }
                    if key == "\x1b"
                        || key == "q" && e.modifierFlags().contains(NSEventModifierFlags::Command)
                    {
                        return None;
                    }
                    if e.isARepeat() {
                        continue;
                    }
                    self.keys.insert(key.clone());
                    pressed.insert(key.clone());
                    if let Ok(i @ 1..=7) = key.parse::<isize>() {
                        if i != 7 || self.feed {
                            self.camera.setSelectedSegment(i - 1)
                        }
                    }
                    match key.as_str() {
                        "\t" => {
                            let old = self.camera.selectedSegment();
                            if old == 7 {
                                self.camera.setSelectedSegment(self.previous)
                            } else {
                                self.previous = old;
                                self.camera.setSelectedSegment(7)
                            }
                        }
                        "c" => self.outline.setState(1 - self.outline.state()),
                        " " => action = 1,
                        "," => action = 2,
                        "." => action = 3,
                        "\u{f702}" => action = 5,
                        "\u{f703}" => action = 6,
                        "\u{f729}" => action = 8,
                        "h" => action = 10,
                        "p" => action = 11,
                        "n" => action = 12,
                        _ => {}
                    }
                    continue;
                }
                let p = e.locationInWindow();
                let b = self.view.frame();
                if p.x >= 0.
                    && p.x < b.size.width
                    && p.y >= b.origin.y
                    && p.y < b.origin.y + b.size.height
                {
                    if ty == NSEventType::LeftMouseDragged {
                        v.orbit[0] += e.deltaX();
                        v.orbit[1] += e.deltaY();
                    }
                    if ty == NSEventType::ScrollWheel {
                        v.orbit[2] += e.scrollingDeltaY()
                            * if e.hasPreciseScrollingDeltas() {
                                0.05
                            } else {
                                1.
                            };
                    }
                    if ty == NSEventType::Magnify {
                        v.orbit[2] += e.magnification() * 8.;
                    }
                }
                self.app.sendEvent(&e);
            }
            self.app.updateWindows();
            if !self.window.isVisible() {
                return None;
            }
            self.layout();
            let size = self.view.convertRectToBacking(self.view.bounds()).size;
            v.width = size.width;
            v.height = size.height;
            v.camera = self.camera.selectedSegment() as usize;
            v.outlines = self.outline.state() != 0;
            let click = self.actions.ivars().replace(0);
            if click != 0 {
                action = click
            }
            if action == 9 {
                return None;
            }
            if self.mode == 2 {
                v.transport = match action {
                    1 => Transport::Toggle,
                    2 => Transport::Previous,
                    3 => Transport::Next,
                    4 => Transport::Seek(self.slider.doubleValue()),
                    5 => Transport::Skip(-0.1),
                    6 => Transport::Skip(0.1),
                    7 => {
                        let i = self.chapters.indexOfSelectedItem();
                        self.chapters.selectItemAtIndex(0);
                        if i > 0 {
                            Transport::Seek(self.times[i as usize - 1])
                        } else {
                            Transport::None
                        }
                    }
                    8 => Transport::Seek(0.),
                    _ => Transport::None,
                };
                v.speed = [0.25, 0.5, 1., 2.][self.rates.selectedSegment() as usize];
            } else if self.mode == 0 {
                if action == 10 {
                    self.blue = !self.blue
                }
                if action == 11 || action == 12 {
                    v.controls.drop = Some((self.blue, action == 12))
                }
            }
            if !self.window.isKeyWindow() {
                self.keys.clear();
                return Some(v);
            }
            let speed = if NSEvent::modifierFlags_class().contains(NSEventModifierFlags::Shift) {
                0.35
            } else {
                0.75
            };
            for (i, (a, b)) in [("w", "s"), ("a", "d"), ("q", "e")].into_iter().enumerate() {
                v.controls.sticks[i] =
                    speed * ((self.keys.contains(a) as i32 - self.keys.contains(b) as i32) as f64);
            }
            let mut mask = 0u32;
            for (j, k) in ["r", "f", "\u{f700}", "\u{f703}", "b", "x"]
                .into_iter()
                .enumerate()
            {
                if self.keys.contains(k) || pressed.contains(k) {
                    mask |= 1 << j
                }
            }
            for device in GCController::controllers().iter() {
                let Some(pad) = device.extendedGamepad() else {
                    continue;
                };
                for (i, x) in [
                    pad.leftThumbstick().yAxis().value(),
                    -pad.leftThumbstick().xAxis().value(),
                    -pad.rightThumbstick().xAxis().value(),
                ]
                .into_iter()
                .enumerate()
                {
                    if x.abs() > 0.08 {
                        v.controls.sticks[i] = x as f64
                    }
                }
                for (i, b) in [
                    pad.rightShoulder(),
                    pad.leftShoulder(),
                    pad.dpad().up(),
                    pad.dpad().right(),
                    pad.buttonB(),
                    pad.buttonX(),
                ]
                .iter()
                .enumerate()
                {
                    if b.isPressed() {
                        mask |= 1 << i
                    }
                }
                break;
            }
            v.controls.buttons = mask;
            Some(v)
        }
    }
    pub fn draw(
        &self,
        rgba: &[u8],
        [w, h]: [i32; 2],
        time: f64,
        duration: f64,
        playing: bool,
        info: &Value,
    ) {
        autoreleasepool(|_| unsafe {
            let row = w as usize * 4;
            let Some(rep)=NSBitmapImageRep::initWithBitmapDataPlanes_pixelsWide_pixelsHigh_bitsPerSample_samplesPerPixel_hasAlpha_isPlanar_colorSpaceName_bytesPerRow_bitsPerPixel(NSBitmapImageRep::alloc(),ptr::null_mut(),w as isize,h as isize,8,4,true,false,NSDeviceRGBColorSpace,row as isize,32)else{return};
            let dest = rep.bitmapData();
            if dest.is_null() {
                return;
            }
            for (i, src) in rgba.chunks_exact(row).rev().enumerate() {
                ptr::copy_nonoverlapping(src.as_ptr(), dest.add(i * row), row);
            }
            let image = NSImage::initWithSize(NSImage::alloc(), NSSize::new(w as f64, h as f64));
            image.addRepresentation(&rep);
            self.view.setImage(Some(&image));
            for (key, label) in &self.labels {
                label.setStringValue(&ns(info[key].as_str().unwrap_or("—")));
            }
            let note = if self.mode == 0 {
                format!("{} HIVE  ·  H to switch\nP / N  Drop Pollen / Nectar\nWASD  Drive     Q / E  Turn\nR / F  Collect / eject     X  Launch\n↑  Ramp     →  Intake     B + →  Nectar",if self.blue{"Blue"}else{"Red"})
            } else {
                info["note"].as_str().unwrap_or_default().to_owned()
            };
            self.note.setStringValue(&ns(&note));
            self.elapsed
                .setStringValue(&ns(&format!("{}:{:05.2}", time as i64 / 60, time % 60.)));
            if self.mode == 2 {
                self.play
                    .setTitle(&ns(if playing { "Pause" } else { "Play" }));
                self.slider.setMaxValue(duration);
                self.slider.setDoubleValue(time);
            }
            self.window.displayIfNeeded();
        })
    }
}

#[test]
fn offscreen_replay_cameras() -> Result<()> {
    use crate::{recording::Frame, scene::Scene};
    let mut ctx = GlContext(ptr::null_mut());
    let Ok(gl) = ctx.gl() else {
        eprintln!("OpenGL unavailable");
        return Ok(());
    };
    let mut scene = Scene::new(gl, &serde_json::json!({"cad_yaw":std::f64::consts::PI}))?;
    let mut frame = Frame {
        mechanism: Some([2., 2.1, 0.]),
        rotors: vec![0.; 13],
        outtake: Some([0., 0., 0., 0., 0.76, 0.]),
        ..Default::default()
    };
    frame.row[1] = 24.;
    frame.row[2] = 24.;
    let mut next = frame.clone();
    next.mechanism = Some([0., -0.235, 1.]);
    next.outtake.as_mut().unwrap()[4] = 0.5;
    next.rotors.fill(1.);
    let frames = [frame, next];
    for mode in 0..7 {
        let size = [160 + mode as i32 * 8, 120];
        let pixels = scene.draw(&frames, 0, size, mode, [0.; 3], &[])?;
        assert_eq!(pixels.len(), (size[0] * size[1] * 4) as usize);
        assert!(pixels.as_chunks::<4>().0.iter().any(|p| p[0] > 100));
        if mode >= 5 {
            assert_ne!(pixels, scene.draw(&frames, 1, size, mode, [0.; 3], &[])?);
            assert_eq!(pixels, scene.draw(&frames, 0, size, mode, [0.; 3], &[])?);
        }
    }
    let legacy = [
        scene.draw(&frames, 0, [208, 120], 6, [0.; 3], &[])?,
        scene.draw(&frames, 1, [208, 120], 6, [0.; 3], &[])?,
    ];
    drop(scene);
    drop(ctx);
    let mut ctx2 = GlContext(ptr::null_mut());
    let mut current = Scene::new(
        ctx2.gl()?,
        &serde_json::json!({"cad_yaw":std::f64::consts::PI,"gate":[0.74,0.90]}),
    )?;
    let mut updated = frames.clone();
    updated[0].outtake.as_mut().unwrap()[4] = 0.74;
    updated[1].outtake.as_mut().unwrap()[4] = 0.90;
    for (i, expected) in legacy.iter().enumerate() {
        assert_eq!(
            *expected,
            current.draw(&updated, i, [208, 120], 6, [0.; 3], &[])?
        );
    }
    Ok(())
}
