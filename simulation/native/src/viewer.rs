use super::*;
#[cfg(all(target_os = "macos", not(feature = "portable")))]
use crate::cocoa::Window;
#[cfg(any(not(target_os = "macos"), feature = "portable"))]
use crate::desktop::Window;
use crate::scene::Scene;
use glam::Vec2;
use tiny_skia::{Paint, PathBuilder, Pixmap, Stroke, Transform};

#[derive(Default, Clone, Copy)]
pub enum Transport {
    #[default]
    None,
    Toggle,
    Previous,
    Next,
    Seek(f64),
    Skip(f64),
}
#[derive(Default)]
pub struct Input {
    pub width: f64,
    pub height: f64,
    pub camera: usize,
    pub outlines: bool,
    pub orbit: [f64; 3],
    pub controls: Controls,
    pub transport: Transport,
    pub speed: f64,
}

pub struct Line {
    pub points: Vec<[f32; 2]>,
    pub color: [f32; 3],
    pub overlay: bool,
}
const GREEN: [f32; 3] = [0.2, 1., 0.81];
const AMBER: [f32; 3] = [1., 0.75, 0.2];
const RED: [f32; 3] = [1., 0.2, 0.1];
fn rect(x: f32, y: f32, w: f32, h: f32) -> Vec<[f32; 2]> {
    [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.], [-1., -1.]]
        .map(|[u, v]| [x + u * w / 2., y + v * h / 2.])
        .to_vec()
}
fn paths(meta: &Value, frames: &[Frame], overlay: bool) -> Vec<Line> {
    let f = frames.last().unwrap();
    let r = f.row;
    let mut lines = vec![];
    let mut add = |points, color, overlay| {
        lines.push(Line {
            points,
            color,
            overlay,
        })
    };
    if let Ok([a, b, c, d]) = serde_json::from_value::<[f32; 4]>(meta["zone"].clone()) {
        add(rect((a + b) / 2., (c + d) / 2., b - a, d - c), GREEN, false)
    }
    if let Some(words) = f.mirror {
        // Repeated samples still belong to the original shutter pose.
        let r = frames
            .iter()
            .rev()
            .take_while(|sample| sample.mirror.is_some_and(|m| m[2] == words[2]))
            .last()
            .unwrap()
            .row;
        for &word in &words[5..13] {
            let b = word as u32;
            if b == 0 {
                continue;
            }
            let angle = r[3] + (b >> 14) as f64 * std::f64::consts::TAU / 1024.
                - std::f64::consts::FRAC_PI_2;
            let z = if b & 3 == 1 { 1.4 } else { 1.8 };
            let d = (10. + (((b >> 2) & 4095) as f64 / 4. - 150.) * 0.4) * (17. - z) / 17.;
            add(
                rect(
                    (r[1] + d * angle.cos()) as f32,
                    (r[2] + d * angle.sin()) as f32,
                    5.,
                    5.,
                ),
                GREEN,
                true,
            );
        }
    }
    let xy = |f: &Frame| [f.row[1] as f32, f.row[2] as f32];
    if let Some(v) = meta["via"].as_array() {
        let mut p = vec![xy(&frames[0])];
        for point in v {
            if let Ok([x, y, _]) = serde_json::from_value::<[f32; 3]>(point.clone()) {
                p.push([x, y]);
            }
        }
        add(p, AMBER, false)
    }
    add(frames.iter().step_by(4).map(xy).collect(), GREEN, false);
    let local = |points: &[[f32; 2]], i: usize| {
        let rot =
            Vec2::from_angle((r[i + 2] + meta["cad_yaw"].as_f64().unwrap_or_default()) as f32);
        let center = Vec2::new(r[i] as f32, r[i + 1] as f32);
        points
            .iter()
            .map(|&p| (center + rot.rotate(p.into())).to_array())
            .collect()
    };
    if let Ok(mut hull) = serde_json::from_value::<Vec<[f32; 2]>>(meta["hull"].clone()) {
        if let Some(&first) = hull.first() {
            hull.push(first);
        }
        add(
            local(&hull, 1),
            if f.contact.is_empty() { GREEN } else { RED },
            overlay,
        );
        if (r[1] - r[14]).hypot(r[2] - r[15]) > 1e-6 || (r[3] - r[16]).abs() > 1e-6 {
            add(local(&hull, 14), AMBER, overlay)
        }
    }
    if overlay {
        let heading = Vec2::from_angle(r[3] as f32);
        let center = Vec2::from_array(xy(f));
        add(
            [[0., 0.], [7., 0.], [5., 1.5], [7., 0.], [5., -1.5]]
                .map(|p| (center + heading.rotate(p.into())).to_array())
                .to_vec(),
            GREEN,
            true,
        );
        if let Some([a, ramp, _]) = f.mechanism {
            for (x, y, z, w, h) in [
                (-8.81, 0., 4.40, 3.84, 9.1),
                (-11.07, 0., 4.03, 0.76, 9.44),
                (-11.50, -0.22, 1.72, 1.38, 14.88),
            ] {
                let angle = if y == 0. { a } else { ramp };
                let (s, c) = angle.sin_cos();
                let width = if x == -8.81 {
                    w
                } else {
                    c.abs() * w + s.abs() * if y == 0. { 1.94 } else { 0.49 }
                };
                add(
                    local(
                        &rect(-6.02 + (x + 6.02) * c + (z - 4.84) * s, y, width, h),
                        1,
                    ),
                    AMBER,
                    true,
                );
            }
        }
        if let Some(boxes) = meta["boxes"].as_object() {
            for (name, b) in boxes {
                if let Ok([x, y, w, h]) = serde_json::from_value::<[f32; 4]>(b.clone()) {
                    add(
                        rect(x, y, w, h),
                        if f.contact.split(',').any(|k| k == name) {
                            RED
                        } else {
                            AMBER
                        },
                        true,
                    )
                }
            }
        }
    }
    lines
}
fn map(size: i32, f: &Frame, lines: &[Line]) -> Vec<u8> {
    let mut image = Pixmap::new(size as u32, size as u32).unwrap();
    image.fill(tiny_skia::Color::from_rgba8(18, 28, 42, 255));
    let s = size as f32 / 150.;
    let tr = Transform::from_row(s, 0., 0., s, 3. * s, 3. * s);
    let mut paint = Paint::default();
    for i in 0..=6 {
        let u = i as f32 * 24.;
        let mut p = PathBuilder::new();
        p.move_to(u, 0.);
        p.line_to(u, 144.);
        p.move_to(0., u);
        p.line_to(144., u);
        paint.set_color_rgba8(55, 73, 91, 255);
        image.stroke_path(
            &p.finish().unwrap(),
            &paint,
            &Stroke {
                width: 0.2,
                ..Default::default()
            },
            tr,
            None,
        );
    }
    for (i, pos) in f
        .game
        .get(3..)
        .unwrap_or_default()
        .as_chunks::<3>()
        .0
        .iter()
        .enumerate()
    {
        let k = physics::kind(i);
        let [r, g, b] = [[250, 212, 60], [255, 78, 89], [81, 153, 255]][k];
        paint.set_color_rgba8(r, g, b, 255);
        if let Some(p) = PathBuilder::from_circle(pos[0], pos[1], if k == 0 { 1.4 } else { 1.8 }) {
            image.fill_path(&p, &paint, tiny_skia::FillRule::Winding, tr, None);
        }
    }
    for l in lines {
        let mut p = PathBuilder::new();
        for (j, &[x, y]) in l.points.iter().enumerate() {
            if j == 0 {
                p.move_to(x, y)
            } else {
                p.line_to(x, y)
            }
        }
        let [r, g, b] = l.color.map(|x| (255. * x) as u8);
        paint.set_color_rgba8(r, g, b, 255);
        if let Some(p) = p.finish() {
            image.stroke_path(
                &p,
                &paint,
                &Stroke {
                    width: 0.4,
                    ..Default::default()
                },
                tr,
                None,
            );
        }
    }
    image.take()
}

pub struct Viewer {
    window: Window,
    scene: Option<Scene>,
    meta: Value,
    note: String,
}
impl Viewer {
    pub fn new(meta: &Value, mode: i32, feed: bool) -> Result<Self> {
        let camera = match meta["scenario"].as_str() {
            Some("auto") => 0,
            Some("hive") => 3,
            Some("shoot") => 4,
            Some("intake") => 5,
            _ => 1,
        };
        let simple = std::env::var("SIM_VIEW").as_deref() == Ok("2d");
        let mut window = Window::new(meta, mode, if simple { 7 } else { camera }, feed)?;
        let scene = if simple {
            None
        } else {
            match window.gl().and_then(|g| Scene::new(g, meta)) {
                Ok(s) => Some(s),
                Err(e) => {
                    eprintln!("Using map: {e:#}");
                    None
                }
            }
        };
        Ok(Self {
            window,
            scene,
            meta: meta.clone(),
            note: String::new(),
        })
    }
    fn draw(
        &mut self,
        frames: &[Frame],
        index: usize,
        v: Input,
        duration: f64,
        playing: bool,
    ) -> Result<()> {
        let f = &frames[index];
        let r = f.row;
        let mut size = [v.width, v.height].map(|n| (n as i32).clamp(1, 8192));
        let mode = v.camera;
        let lines = paths(
            &self.meta,
            &frames[..=index],
            mode == 7 || self.scene.is_none() || v.outlines,
        );
        let pixels = if let Some(scene) = self.scene.as_mut().filter(|_| mode != 7) {
            scene.draw(frames, index, size, mode, v.orbit.map(|x| x as f32), &lines)?
        } else {
            size = [size[0].min(size[1]); 2];
            map(size[0], f, &lines)
        };
        let mut info = json!({
            "xy": format!("{:.2} / {:.2} in",r[1],r[2]),
            "heading": format!("{:.1}°",r[3].to_degrees()),
            "speed": format!("{:.1} in/s",r[4].hypot(r[5])),
            "contact": if f.contact.is_empty(){"Clear"}else{&f.contact},
            "error": format!("{:.2} in",(r[1]-r[14]).hypot(r[2]-r[15])),
            "note": self.note,
            "arm": format!("{:.2}",r[11]),
            "ramp": format!("{:.2}",r[12]),
        });
        for (j, k) in ["forward", "left", "turn", "intake"].iter().enumerate() {
            info[k] = json!(format!("{:+.2}", r[7 + j]))
        }
        if let Some([a, b, _]) = f.mechanism {
            info["arm"] = json!(format!("{:.2} / {:.1}°", r[11], a.to_degrees()));
            info["ramp"] = json!(format!("{:.2} / {:.1}°", r[12], b.to_degrees()));
        }
        if let Some([rpm, target, _, transfer, gate, shots]) = f.outtake {
            info["rpm"] = json!(format!("{rpm:.0} / {target:.0} rpm"));
            info["gate"] = json!(format!("{gate:.2} / {transfer:.2}"));
            info["shots"] = json!(shots.to_string());
        }
        if let [red, blue, n, ..] = f.game.as_slice() {
            info["red"] = json!(format!("{:+.1}°", red.to_degrees()));
            info["blue"] = json!(format!("{:+.1}°", blue.to_degrees()));
            info["held"] = json!(format!("{n} / 4"));
        }
        self.window
            .draw(&pixels, size, r[0], duration, playing, &info);
        Ok(())
    }
    pub fn live(
        &mut self,
        rx: mpsc::Receiver<(Frame, String)>,
        tx: mpsc::Sender<Controls>,
    ) -> Result<()> {
        let mut frames = vec![];
        while let Ok(first) = rx.recv() {
            for (f, event) in std::iter::once(first).chain(rx.try_iter()) {
                frames.push(f);
                if !event.is_empty() {
                    self.note = event;
                }
            }
            let Some(v) = self.window.poll() else { break };
            if tx.send(v.controls).is_err() {
                break;
            }
            self.draw(&frames, frames.len() - 1, v, 0., true)?;
        }
        Ok(())
    }
}
pub fn replay(mut rec: Recording) -> Result<()> {
    let frames = &rec.frames;
    let duration = frames.last().context("empty replay")?.row[0];
    let chapters: Vec<(f64, String)> = rec.meta["decisions"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|a| {
            Some((
                frames.get(a[0].as_u64()? as usize)?.row[0],
                a[1].as_str()?.to_owned(),
            ))
        })
        .collect();
    rec.meta["chapters"] = json!(chapters);
    rec.meta["contact_times"] = json!(frames
        .windows(2)
        .filter(|p| p[0].contact.is_empty() && !p[1].contact.is_empty())
        .map(|p| p[1].row[0])
        .collect::<Vec<_>>());
    rec.meta["duration"] = json!(duration);
    let mut viewer = Viewer::new(&rec.meta, 2, !frames[0].rotors.is_empty())?;
    let mut playing = true;
    let mut t = 0.;
    let mut index: usize = 0;
    let mut last = Instant::now();
    while let Some(v) = viewer.window.poll() {
        let now = Instant::now();
        let dt = (now - last).as_secs_f64();
        last = now;
        match v.transport {
            Transport::None => {}
            Transport::Toggle => {
                if t >= duration {
                    t = 0.
                }
                playing = !playing;
            }
            action => {
                playing = false;
                t = match action {
                    Transport::Previous => frames[index.saturating_sub(1)].row[0],
                    Transport::Next => frames[(index + 1).min(frames.len() - 1)].row[0],
                    Transport::Seek(value) => value,
                    Transport::Skip(delta) => t + delta,
                    _ => unreachable!(),
                };
            }
        }
        if playing {
            t += dt * v.speed;
            if t >= duration {
                playing = false
            }
        }
        t = t.clamp(0., duration);
        index = frames.partition_point(|f| f.row[0] <= t).saturating_sub(1);
        viewer.note = chapters
            .iter()
            .rev()
            .find(|c| c.0 <= t)
            .map(|c| c.1.clone())
            .unwrap_or_default();
        if t >= duration && rec.meta["parked"].is_boolean() {
            viewer.note = format!(
                "{} · {}\n{}",
                rec.meta["result"].as_str().unwrap_or("Ended"),
                if rec.meta["parked"] == true {
                    "Parked"
                } else {
                    "Missed park"
                },
                viewer.note
            );
        }
        viewer.draw(frames, index, v, duration, playing)?;
        thread::sleep(Duration::from_millis(16).saturating_sub(now.elapsed()));
    }
    Ok(())
}

#[test]
fn map_retains_heading_and_contact_without_cad() {
    let mut f = Frame::default();
    f.row[1] = 24.;
    f.row[2] = 24.;
    f.row[3] = std::f64::consts::FRAC_PI_2;
    f.contact = "back".into();
    let meta = json!({"boxes":physics::boxes(),"hull":[[-7.,-7.],[7.,-7.],[7.,7.],[-7.,7.]],"delay_ms":0.0,"odom_scale":1.0});
    let lines = paths(&meta, std::slice::from_ref(&f), true);
    assert!(lines.iter().any(|l| l.color == RED && l.points[0][0] < 0.));
    assert!(lines
        .iter()
        .any(|l| l.color == GREEN && l.points.get(1) == Some(&[24., 31.])));
    assert_eq!(map(240, &f, &lines).len(), 240 * 240 * 4);
}
