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
            && a.pod_error.iter().all(|v| v.abs() <= 16.),
        "invalid timing or pod error"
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
        "delay_ms": a.delay_ms, "odom_scale": a.odom_scale,
        "loop_ms": a.loop_ms, "drive_delay_ms": a.drive_delay_ms, "pod_error": a.pod_error
    });
    println!("{scenario}");
    let (start, angle) = if auto {
        println!("{} {}", a.alliance.to_uppercase(), placement.to_uppercase());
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
        let mut rec = Recording {
            meta,
            frames: vec![],
        };
        let mut output = [0.; 11];
        output[9] = 0.76;
        let mut samples = VecDeque::from([(0., field.state())]);
        let mut motors = VecDeque::new();
        let mut applied = [0.; 3];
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
                actuators[..3].copy_from_slice(&applied);
                contacts.extend(field.step(&actuators));
                t += physics::STEP;
                samples.push_back((t, field.state()));
            }
            let state = samples.back().unwrap().1;
            while samples.len() > 1 && samples[1].0 <= t - a.delay_ms / 1000. + 1e-9 {
                samples.pop_front();
            }
            let [x, y, h, vx, vy, w] =
                pod_reading(samples[0].1, angle, a.pod_error[0], a.pod_error[1]);
            let scale = a.odom_scale;
            let ox = (x - start[0]) * scale;
            let oy = (y - start[1]) * scale;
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
                vx * scale,
                vy * scale,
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
            println!();
            let reply = input()?;
            let mut parts = reply.splitn(4, '\t');
            output = numbers(parts.next().unwrap())?
                .try_into()
                .map_err(|_| anyhow::anyhow!("invalid actuator frame"))?;
            motors.push_back((
                t + a.drive_delay_ms as f64 / 1000.,
                [output[0], output[1], output[2]],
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
            frame.row[0] = t;
            frame.row[1..7].copy_from_slice(&state);
            frame.row[7..14].copy_from_slice(&output[..7]);
            frame.row[14..].copy_from_slice(&[ox + start[0], oy + start[1], h]);
            field.snapshot(&output, &mut frame);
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
            if t < 0.1 || (2.6..2.7).contains(&t) {
                c.buttons |= 4
            }
            if (0.5..2.).contains(&t) {
                c.buttons |= 1
            }
            if (0.6..0.95).contains(&t) {
                c.sticks[0] = 0.12
            }
            if (2.0..2.5).contains(&t) {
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
