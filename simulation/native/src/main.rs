#[cfg(all(target_os = "macos", not(feature = "portable")))]
mod cocoa;
#[cfg(any(not(target_os = "macos"), feature = "portable"))]
mod desktop;
mod physics;
mod recording;
mod scene;
mod viewer;
use anyhow::{ensure, Context, Result};
use clap::Parser;
use recording::{Frame, Recording};
use serde_json::{json, Value};
use std::{
    collections::{BTreeSet, VecDeque},
    fs, io,
    path::Path,
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

#[derive(Parser)]
struct Args {
    #[arg(default_value="out-back",value_parser=["live","auto","shoot","intake","hive","route","wall","drive","turn","corner","out-back"])]
    scenario: String,
    /// Enable v3 dome mirror frames in auto.
    #[arg(long)]
    mirror: bool,
    /// Minimum time between mirror captures, in milliseconds.
    #[arg(long, requires = "mirror", default_value_t = 25)]
    mirror_ms: u64,
    /// Mirror processing latency, in milliseconds.
    #[arg(long, requires = "mirror", default_value_t = 20)]
    mirror_delay_ms: u64,
    /// Replace the match with two planner-directed loose-ball pickups.
    #[arg(long, requires = "mirror")]
    loose: bool,
    #[arg(long,default_value="measured",value_parser=["measured","Assembly","Drivetrain"])]
    body: String,
    #[arg(long,default_value="red",value_parser=["red","blue"])]
    alliance: String,
    #[arg(long)]
    live: bool,
    #[arg(long)]
    preload: Option<usize>,
    #[arg(long, default_value_t = 0.)]
    rpm: f64,
    #[arg(long, allow_negative_numbers = true)]
    heading: Option<f64>,
    #[arg(long,num_args=1..=2)]
    start: Vec<String>,
    #[arg(long,num_args=3,allow_negative_numbers=true,default_values=["0.4","0","0"])]
    sticks: Vec<f64>,
    #[arg(long, num_args = 3, allow_negative_numbers = true)]
    via: Vec<f64>,
    #[arg(long)]
    label: Option<String>,
    #[arg(long)]
    fail_on_contact: bool,
    /// Fail after saving if the back-wall sweep did not add any Pollen.
    #[arg(long)]
    require_tape_pickup: bool,
    #[arg(long, default_value_t = 290.)]
    damper: f64,
    #[arg(long)]
    seconds: Option<f64>,
    #[arg(long, default_value_t = 0.)]
    delay_ms: f64,
    #[arg(long, default_value_t = 1.)]
    odom_scale: f64,
    /// Minimum time between robot cycles, including the JVM exchange.
    #[arg(long, default_value_t = 5)]
    loop_ms: u64,
    /// Delay from sampling to applying the drive command.
    #[arg(long, default_value_t = 0)]
    drive_delay_ms: u64,
    /// Actual minus configured pod positions in inches (forward, left).
    #[arg(long, num_args = 2, allow_negative_numbers = true, default_values=["0","0"])]
    pod_error: Vec<f64>,
    /// Auto placement offset from the expected pose, alliance X/Y inches and CCW degrees.
    #[arg(long,num_args=3,allow_negative_numbers=true,default_values=["0","0","0"])]
    start_error: Vec<f64>,
    /// Estimate odometry velocity over this many ms (0 uses instantaneous velocity).
    #[arg(long, default_value_t = 0)]
    velocity_ms: u64,
    /// Starting power at 12 V, in forward, left and yaw order.
    #[arg(long, num_args = 3)]
    breakaway: Vec<f64>,
    /// Relative motor strengths FL FR BL BR after the hub write cache.
    #[arg(long,num_args=4,default_values=["1","1","1","1"])]
    wheel_scale: Vec<f64>,
    /// Voltage drop at equivalent four-drive-motor stall (disabled by default).
    #[arg(long, default_value_t = 0.)]
    sag: f64,
    /// Camera sample interval and pipeline delay, independent of odometry.
    #[arg(long, default_value_t = 10)]
    camera_ms: u64,
    #[arg(long, default_value_t = 0)]
    vision_delay_ms: u64,
    /// Battery voltage before load.
    #[arg(long, default_value_t = 12.)]
    volts: f64,
}
#[derive(Default, Clone, Copy)]
struct Controls {
    sticks: [f64; 3],
    buttons: u32,
    drop: Option<(bool, bool)>,
}
fn input() -> Result<String> {
    let mut s = String::new();
    ensure!(
        io::stdin().read_line(&mut s)? > 0,
        "controller disconnected"
    );
    Ok(s.trim_end_matches(['\r', '\n']).to_owned())
}
fn numbers(s: &str) -> Result<Vec<f64>> {
    let v = s
        .split_whitespace()
        .map(str::parse)
        .collect::<Result<Vec<f64>, _>>()?;
    ensure!(v.iter().all(|x| x.is_finite()), "nonfinite controller data");
    Ok(v)
}
fn main() -> Result<()> {
    if std::env::args().nth(1).as_deref() == Some("replay") {
        let path = std::env::args().nth(2).context("missing replay path")?;
        return viewer::replay(Recording::load(Path::new(&path))?);
    }
    let a = Args::try_parse().unwrap_or_else(|e| {
        eprint!("{e}");
        std::process::exit(e.exit_code())
    });
    let name = a.scenario.as_str();
    let auto = name == "auto";
    ensure!(
        !a.mirror || (auto && (1..=1000).contains(&a.mirror_ms) && a.mirror_delay_ms <= 1000),
        "mirror requires auto and valid timing"
    );
    ensure!(!a.loose || a.start.is_empty(), "--loose has a fixed start");
    let blue = a.alliance == "blue";
    let scenario = match name {
        "hive" | "shoot" | "intake" | "live" | "wall" | "drive" => "manual",
        "corner" => "turn",
        other => other,
    };
    let duration = a.seconds.unwrap_or(match name {
        "auto" => 30.,
        "live" => 120.,
        "intake" => 5.5,
        "route" => 15.,
        "wall" => 2.7,
        "drive" | "turn" | "corner" => 3.,
        _ => 8.,
    });
    let mut preload = a.preload.unwrap_or(if name == "shoot" { 3 } else { 0 });
    let via = a.via.as_chunks::<3>().0.to_vec();
    ensure!(
        duration.is_finite() && duration > 0. && a.damper.is_finite() && a.damper >= 0.,
        "invalid duration or damper"
    );
    ensure!(
        (0.0..=1000.).contains(&a.delay_ms) && a.odom_scale > 0. && a.odom_scale <= 10.,
        "invalid odometry"
    );
    ensure!(
        a.sticks.iter().all(|v| v.abs() <= 1.) && preload <= 4 && (0.0..=4350.).contains(&a.rpm),
        "invalid sticks, preload or RPM"
    );
    ensure!(
        !a.require_tape_pickup || auto,
        "--require-tape-pickup requires auto"
    );
    ensure!(!a.live || auto, "--live requires auto");
    ensure!(
        !auto || (a.rpm == 0. && a.preload.is_none()),
        "auto uses planner RPM and preload"
    );
    ensure!(
        a.heading
            .is_none_or(|v| v.is_finite() && matches!(name, "live" | "shoot")),
        "heading requires live or shoot"
    );
    ensure!(
        (1..=50).contains(&a.loop_ms)
            && a.drive_delay_ms <= 1000
            && a.velocity_ms <= 1000
            && a.pod_error.len() == 2
            && a.pod_error.iter().all(|v| v.abs() <= 16.),
        "invalid timing or pod error"
    );
    let [dx, dy, degrees]: [f64; 3] = a
        .start_error
        .as_slice()
        .try_into()
        .context("expected X Y degrees")?;
    ensure!(
        (auto || a.start_error == [0.; 3])
            && dx.abs() <= 12.
            && dy.abs() <= 12.
            && degrees.abs() <= 45.,
        "invalid placement error (auto only)"
    );
    let mut drive = physics::Drive {
        volts: a.volts,
        ..Default::default()
    };
    if !a.breakaway.is_empty() {
        drive.breakaway = a
            .breakaway
            .as_slice()
            .try_into()
            .context("expected three breakaway powers")?;
    }
    ensure!(
        (7.0..=15.).contains(&drive.volts) && drive.breakaway.iter().all(|v| (0.0..1.).contains(v)),
        "invalid volts or breakaway power"
    );
    ensure!(
        a.wheel_scale.len() == 4
            && a.wheel_scale.iter().all(|v| (0.0..=1.5).contains(v))
            && (0.0..=4.).contains(&a.sag),
        "invalid wheel scale or sag"
    );
    ensure!(
        (1..=1000).contains(&a.camera_ms)
            && a.vision_delay_ms <= 1000
            && (auto || (a.camera_ms == 10 && a.vision_delay_ms == 0)),
        "invalid camera timing (auto only)"
    );
    let on_field = |v: &f64| (0.0..=144.).contains(v);
    ensure!(
        (name == "route") != via.is_empty()
            && via
                .iter()
                .all(|[x, y, h]| on_field(x) && on_field(y) && h.is_finite()),
        "route requires on-field --via X Y DEGREES"
    );
    let placement = if auto {
        ensure!(a.start.len() <= 1, "expected audience or scoring");
        a.start.first().map(String::as_str).unwrap_or("audience")
    } else {
        ""
    };
    ensure!(
        !auto || matches!(placement, "audience" | "scoring"),
        "invalid auto start"
    );
    let label = a.label.clone().unwrap_or_else(|| {
        if auto {
            format!("auto-{}-{placement}", a.alliance)
        } else {
            name.to_owned()
        }
    });
    ensure!(
        !label.is_empty()
            && label
                .chars()
                .all(|c| c.is_alphanumeric() || c == '-' || c == '_'),
        "invalid label"
    );
    let hull: Vec<[f64; 2]> = if a.body == "measured" {
        vec![[-7.7, -7.125], [7.7, -7.125], [7.7, 7.125], [-7.7, 7.125]]
    } else {
        let map: Value = serde_json::from_slice(
            &fs::read("cad/hulls.json").context("Run assets3d.py to prepare CAD hulls")?,
        )?;
        serde_json::from_value(map[&a.body].clone())?
    };
    let mut meta = json!({
        "scenario": name, "damper": a.damper, "alliance": a.alliance,
        "body": a.body, "boxes": physics::boxes(), "via": via,
        // The model's intake is CAD -X. The controller drives toward +X.
        "cad_yaw": std::f64::consts::PI, "hull": hull,
        "gate": [physics::GATE_CLOSED, physics::GATE_OPEN],
        "wheel_scale": a.wheel_scale, "sag": a.sag, "camera_ms": a.camera_ms, "vision_delay_ms": a.vision_delay_ms,
        "start_error": a.start_error, "velocity_ms": a.velocity_ms,
        "breakaway": drive.breakaway, "volts": drive.volts,
        "delay_ms": a.delay_ms, "odom_scale": a.odom_scale,
        "loop_ms": a.loop_ms, "drive_delay_ms": a.drive_delay_ms, "pod_error": a.pod_error
    });
    if a.mirror {
        meta["mirror_ms"] = json!(a.mirror_ms);
        meta["mirror_delay_ms"] = json!(a.mirror_delay_ms);
        meta["loose"] = json!(a.loose);
    }
    println!("{scenario}");
    let (start, angle) = if auto {
        println!(
            "{} {} {} {}{}",
            a.alliance.to_uppercase(),
            placement.to_uppercase(),
            a.camera_ms,
            a.vision_delay_ms,
            if a.mirror {
                format!(" {} {}", a.mirror_delay_ms, a.loose)
            } else {
                String::new()
            }
        );
        let setup = numbers(&input()?)?;
        ensure!(setup.len() == 8, "invalid planner setup");
        meta["zone"] = json!(setup[4..]);
        meta["placement"] = json!(placement);
        meta["decisions"] = json!([]);
        preload = setup[3] as usize;
        let inward = |v: f64| v + 0.01f64.copysign(72. - v);
        (
            [
                inward(setup[0]),
                if placement == "scoring" {
                    inward(setup[1])
                } else {
                    setup[1]
                },
            ],
            setup[2],
        )
    } else {
        let pos = match a.start.as_slice() {
            [] => match name {
                "wall" => [32., 24.],
                "corner" => [9., 24.],
                "shoot" if blue => [128., 59.25],
                "shoot" => [16., 84.75],
                "intake" => [21., 48.6],
                _ => [24., 24.],
            },
            [x, y] => [x.parse()?, y.parse()?],
            _ => anyhow::bail!("--start expects X Y"),
        };
        ensure!(pos.iter().all(on_field), "start outside field");
        (
            pos,
            a.heading
                .unwrap_or(if name == "intake" || name == "shoot" && blue {
                    180.
                } else {
                    0.
                })
                .to_radians(),
        )
    };
    let expected = start;
    let sign = if blue { -1. } else { 1. };
    let start = [start[0] + sign * dx, start[1] + sign * dy];
    let yaw_error = degrees.to_radians();
    let angle = angle + yaw_error;
    if name == "route" {
        println!("{}", via.len());
        for [x, y, h] in &via {
            println!("{} {} {}", x - start[0], y - start[1], h.to_radians());
        }
    }
    ensure!(input()? == "ready", "missing JVM handshake");
    let live = a.live || name == "live";
    let (tx, rx) = mpsc::channel();
    let (controls, keys) = mpsc::channel();
    let mut view = if live {
        Some(viewer::Viewer::new(&meta, auto as i32, true)?)
    } else {
        None
    };
    let run = move || -> Result<()> {
        let mut field = physics::Field::new(&hull, start, angle, blue, preload, a.damper)?;
        if a.loose {
            field.loose_lane();
        }
        let mut next_capture = 0.;
        let mut mirror = None;
        let mut sequence = 0;
        field.drive = drive;
        let mut rec = Recording {
            meta,
            frames: vec![],
        };
        let mut output = [0.; 11];
        output[9] = physics::GATE_CLOSED;
        let mut samples = VecDeque::from([(0., field.state())]);
        let mut velocity = VecDeque::from([(0., field.state())]);
        let mut motors = VecDeque::new();
        let mut applied = ([0.; 4], true);
        let mut epoch = Instant::now();
        let mut t = 0.;
        let mut finish = None;
        let mut drops = 0;
        let mut hits = BTreeSet::new();
        let mut closed = false;
        let mut tape_start = None;
        let mut picked_up = false;
        let mut cmd = Controls::default();
        loop {
            let now = Instant::now();
            let elapsed = (now - epoch).as_secs_f64();
            if elapsed - t > 0.05 {
                epoch += Duration::from_secs_f64(elapsed - t - 0.05)
            }
            let mut contacts = BTreeSet::new();
            while t + physics::STEP <= (now - epoch).as_secs_f64() {
                if name == "hive" && drops < 3 && t >= 0.3 + 0.6 * drops as f64 {
                    ensure!(field.feed(blue, false), "HIVE feed failed");
                    drops += 1;
                }
                while motors.front().is_some_and(|&(when, _)| when <= t + 1e-9) {
                    applied = motors.pop_front().unwrap().1;
                }
                let mut actuators = output;
                let wheels = std::array::from_fn(|i| applied.0[i] * a.wheel_scale[i]);
                actuators[..3].copy_from_slice(&physics::chassis(wheels));
                let load = physics::load(applied.0, field.local_velocity(), field.rpm(), &output);
                field.drive.volts = (a.volts - a.sag * load).max(6.);
                field.drive.brake = applied.1;
                contacts.extend(field.step(&actuators));
                t += physics::STEP;
                samples.push_back((t, field.state()));
            }
            let state = samples.back().unwrap().1;
            while samples.len() > 1 && samples[1].0 <= t - a.delay_ms / 1000. + 1e-9 {
                samples.pop_front();
                if a.velocity_ms > 0 {
                    velocity.push_back(samples[0]);
                }
            }
            let reading = |state| pod_reading(state, angle, a.pod_error[0], a.pod_error[1]);
            let mut sensor = reading(samples[0].1);
            if a.velocity_ms > 0 {
                let (time, old) = window_start(&mut velocity, a.velocity_ms);
                let dt = samples[0].0 - time;
                if dt > 0. {
                    let prev = reading(old);
                    for i in 0..3 {
                        sensor[i + 3] = (sensor[i] - prev[i]) / dt;
                    }
                }
            }
            let [ox, oy, h, vx, vy, w] = relative_pose(sensor, start, yaw_error, a.odom_scale);
            if live {
                while let Ok(c) = keys.try_recv() {
                    cmd = c;
                    if let Some((blue, nectar)) = cmd.drop {
                        field.feed(blue, nectar);
                    }
                }
            } else {
                cmd = scripted(name, t, &a.sticks);
            }
            let [u, v, r] = cmd.sticks;
            print!(
                "{ox} {oy} {h} {} {} {w} {u} {v} {r} {} {} {}",
                vx,
                vy,
                cmd.buttons,
                field.rpm(),
                a.rpm
            );
            if auto {
                print!(
                    " {} {} {} {}",
                    state[0],
                    state[1],
                    state[2],
                    field.hive_angle(blue)
                )
            }
            print!(" {}", field.drive.volts);
            if a.mirror && t + 1e-9 >= next_capture {
                sequence += 1;
                let words = field.mirror(sequence);
                for word in words {
                    print!(" {word}");
                }
                mirror = Some(words.map(|w| w as f32));
                next_capture = t + a.mirror_ms as f64 / 1000.;
            }
            println!();
            let reply = input()?;
            let mut parts = reply.splitn(4, '\t');
            let powers = numbers(parts.next().unwrap())?;
            ensure!(powers.len() == 16, "invalid actuator frame");
            output.copy_from_slice(&powers[..11]);
            motors.push_back((
                t + a.drive_delay_ms as f64 / 1000.,
                (
                    [powers[12], powers[13], powers[14], powers[15]],
                    powers[11] != 0.,
                ),
            ));
            let mut event = String::new();
            if auto {
                rec.meta["parked"] = json!(parts.next() == Some("1"));
                rec.meta["result"] = json!(parts.next().context("missing result")?);
                event = parts.next().context("missing planner event")?.to_owned();
                if !event.is_empty() {
                    rec.meta["decisions"]
                        .as_array_mut()
                        .unwrap()
                        .push(json!([rec.frames.len(), event]));
                    eprintln!("{t:.2}s  {event}");
                    if let Some(first) = tape_start.take() {
                        picked_up |= tape_report(&rec.frames[first..]);
                    }
                    if event.contains("COLLECT at back-wall line") {
                        tape_start = Some(rec.frames.len());
                    }
                }
            }
            hits.extend(contacts.iter().copied());
            let mut frame = Frame {
                contact: contacts.into_iter().collect::<Vec<_>>().join(","),
                ..Frame::default()
            };
            frame.mirror = mirror;
            frame.row[0] = t;
            frame.row[1..7].copy_from_slice(&state);
            frame.row[7..14].copy_from_slice(&output[..7]);
            frame.row[14..].copy_from_slice(&[ox + expected[0], oy + expected[1], h]);
            field.snapshot(&output, &mut frame);
            frame.drive = Some([
                field.drive.volts as f32,
                applied.1 as u8 as f32,
                applied.0[0] as f32,
                applied.0[1] as f32,
                applied.0[2] as f32,
                applied.0[3] as f32,
            ]);
            if live && tx.send((frame.clone(), event)).is_err() {
                closed = true;
                if auto {
                    rec.meta["result"] = json!("stopped");
                }
            }
            rec.frames.push(frame);
            if output[6] == 0. {
                finish.get_or_insert(t + 0.35);
            }
            if closed || t >= duration || finish.is_some_and(|end| t >= end) {
                break;
            }
            thread::sleep(Duration::from_millis(a.loop_ms).saturating_sub(now.elapsed()));
        }
        println!("stop");
        drop(tx);
        let mut suffix = if a.delay_ms != 0. || a.odom_scale != 1. {
            format!("-{}ms-{}x", a.delay_ms, a.odom_scale)
        } else {
            String::new()
        };
        if a.loop_ms != 5 || a.drive_delay_ms != 0 || a.pod_error != [0., 0.] {
            suffix += &format!(
                "-loop{}-drive{}-pods{}_{}",
                a.loop_ms, a.drive_delay_ms, a.pod_error[0], a.pod_error[1]
            );
        }
        if a.start_error != [0.; 3] {
            suffix += &format!("-start{dx}_{dy}_{degrees}");
        }
        if a.velocity_ms > 0 {
            suffix += &format!("-vel{}", a.velocity_ms);
        }
        if !a.breakaway.is_empty() {
            let [f, l, r] = drive.breakaway;
            suffix += &format!("-friction{f}_{l}_{r}");
        }
        if a.volts != 12. {
            suffix += &format!("-{}V", a.volts);
        }
        if a.sag != 0. {
            suffix += &format!("-sag{}", a.sag);
        }
        if a.wheel_scale != [1.; 4] {
            suffix += &format!(
                "-w{}_{}_{}_{}",
                a.wheel_scale[0], a.wheel_scale[1], a.wheel_scale[2], a.wheel_scale[3]
            );
        }
        if a.camera_ms != 10 || a.vision_delay_ms != 0 {
            suffix += &format!("-cam{}-lag{}", a.camera_ms, a.vision_delay_ms);
        }
        if a.mirror {
            suffix += if a.loose { "-loose" } else { "-mirror" };
            rec.meta["inventory"] = json!(field.inventory());
        }
        let path = format!("runs/{label}-{}{suffix}.csv", a.body);
        fs::create_dir_all("runs")?;
        rec.save(Path::new(&path))?;
        let [x, y, h, ..] = field.state();
        let last = rec.frames.last().unwrap();
        eprintln!(
            "{path}: {t:.2}s, {} frames, final ({x:.2}, {y:.2}) in, {:.1} deg, contacts {hits:?}",
            rec.frames.len(),
            h.to_degrees()
        );
        if auto || name == "shoot" {
            eprintln!(
                "{} released, {} held, HIVE {:.1}°",
                last.outtake.unwrap()[5],
                last.game[2],
                field.hive_angle(blue).to_degrees()
            );
        }
        if auto {
            eprintln!(
                "{} {placement} {} parked={}",
                a.alliance, rec.meta["result"], rec.meta["parked"]
            );
        }
        if let Some([gx, gy, ga]) = via.last() {
            eprintln!(
                "Goal error {:.2} in, {:+.1} deg",
                (gx - x).hypot(gy - y),
                (h.to_degrees() - ga + 180.).rem_euclid(360.) - 180.
            );
        }
        ensure!(
            !a.require_tape_pickup || picked_up,
            "No confirmed back-wall pickup"
        );
        ensure!(
            !a.fail_on_contact || hits.is_empty(),
            "Contact detected: {}",
            hits.into_iter().collect::<Vec<_>>().join(", ")
        );
        ensure!(
            scenario == "manual" || finish.is_some() || closed,
            "Controller did not finish within the scenario deadline"
        );
        Ok(())
    };
    if let Some(view) = view.as_mut() {
        thread::scope(|scope| {
            let job = scope.spawn(run);
            let result = view.live(rx, controls);
            job.join().unwrap()?;
            result
        })
    } else {
        run()
    }
}
// Model startup at the configured pose even when the actual chassis is
// misplaced. Rotate both displacement and velocity into the assumed frame.
fn relative_pose(
    [x, y, h, vx, vy, w]: [f64; 6],
    start: [f64; 2],
    yaw: f64,
    scale: f64,
) -> [f64; 6] {
    let (s, c) = yaw.sin_cos();
    let rotate = |x: f64, y: f64| ((c * x + s * y) * scale, (c * y - s * x) * scale);
    let (x, y) = rotate(x - start[0], y - start[1]);
    let (vx, vy) = rotate(vx, vy);
    [x, y, h - yaw, vx, vy, w]
}

fn window_start(samples: &mut VecDeque<(f64, [f64; 6])>, ms: u64) -> (f64, [f64; 6]) {
    let cutoff = samples.back().unwrap().0 - ms as f64 / 1000.;
    while samples.len() > 1 && samples[1].0 <= cutoff + 1e-9 {
        samples.pop_front();
    }
    samples[0]
}

fn scripted(name: &str, t: f64, sticks: &[f64]) -> Controls {
    let mut c = Controls::default();
    match name {
        "drive" => c.sticks.copy_from_slice(sticks),
        "wall" => {
            c.sticks[0] = if t < 1.45 {
                -0.55
            } else if t < 2.15 {
                0.45
            } else {
                0.
            }
        }
        "shoot" if (0.2..0.3).contains(&t) || (2.8..2.9).contains(&t) => c.buttons = 32,
        "intake" => {
            if t < 0.1 || (2.85..2.95).contains(&t) {
                c.buttons |= 4
            }
            if (0.5..2.).contains(&t) {
                c.buttons |= 1
            }
            if (0.6..0.95).contains(&t) {
                // Approach at about 9 in/s after rolling losses.
                c.sticks[0] = 0.18
            }
            // Leave a clear ejection path for all four pieces.
            if (2.0..2.75).contains(&t) {
                c.sticks[0] = -0.3
            }
            if (3.2..3.3).contains(&t) {
                c.buttons |= 8
            }
            if (3.8..5.).contains(&t) {
                c.buttons |= 2
            }
        }
        _ => {}
    }
    c
}

// An uncompensated pod lever arm measures a point displaced from the centre.
// Zero it at initialization and include the same angular motion in velocity.
fn pod_reading(state: [f64; 6], initial: f64, forward: f64, left: f64) -> [f64; 6] {
    let [x, y, h, vx, vy, w] = state;
    let offset = |a: f64| {
        let (s, c) = a.sin_cos();
        (c * forward - s * left, s * forward + c * left)
    };
    let (x0, y0) = offset(initial);
    let (dx, dy) = offset(h);
    [x + (dx - x0), y + (dy - y0), h, vx - w * dy, vy + w * dx, w]
}

// Count physical reversals before the rollers start, ignoring small rate noise.
// A planner decision alone cannot establish that the robot collected anything.
fn tape_report(frames: &[Frame]) -> bool {
    let (Some(first), Some(last)) = (frames.first(), frames.last()) else {
        return false;
    };
    let mut direction = 0.;
    let mut reversals = 0;
    let mut intake = false;
    for frame in frames {
        if frame.row[10] > 0. {
            intake = true;
            break;
        }
        let rate = frame.row[6].to_degrees();
        if rate.abs() >= 5. {
            if direction * rate < 0. {
                reversals += 1;
            }
            direction = rate.signum();
        }
    }
    let gained = last.game[2] - first.game[2];
    eprintln!("Back-wall approach: {reversals} yaw reversals, intake started={intake}, inventory change {gained:+}");
    intake && gained > 0.
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn placement_error_rotates_both_odometry_and_velocity() {
        let yaw = std::f64::consts::FRAC_PI_2;
        let reading = relative_pose([15., 23., yaw, 0., 4., 0.5], [15., 20.], yaw, 1.1);
        for (actual, expected) in reading.into_iter().zip([3.3, 0., 0., 4.4, 0., 0.5]) {
            assert!((actual - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn velocity_history_is_bounded_and_rounds_up_to_a_physics_tick() {
        let mut history = VecDeque::from([(0., [0.; 6])]);
        assert_eq!(window_start(&mut history, 5).0, 0.);
        for i in 1..=20 {
            history.push_back((i as f64 * physics::STEP, [0.; 6]));
        }
        assert_eq!(window_start(&mut history, 5).0, 17. * physics::STEP);
        assert_eq!(history.len(), 4);
    }

    #[test]
    fn pod_motion_includes_velocity_and_initial_heading() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let initial = [10., 20., PI, 0., 0., 0.];
        assert_eq!(pod_reading(initial, PI, 2., 1.), initial);
        let state = [10., 20., FRAC_PI_2, 3., 4., 2.];
        assert_eq!(pod_reading(state, 0., 0., 0.), state);
        for (actual, expected) in pod_reading(state, 0., 2., 1.)
            .into_iter()
            .zip([7., 21., FRAC_PI_2, -1., 2., 2.])
        {
            assert!((actual - expected).abs() < 1e-9);
        }
    }

    #[test]
    fn pickup_requires_both_intake_and_inventory_gain() {
        let mut frames = vec![
            Frame {
                game: vec![0.; 3],
                ..Frame::default()
            };
            2
        ];
        assert!(!tape_report(&frames));
        frames[1].game[2] = 1.;
        assert!(!tape_report(&frames));
        frames[1].row[10] = 0.8;
        assert!(tape_report(&frames));
        frames[0].game[2] = 1.;
        assert!(!tape_report(&frames));
    }
}
