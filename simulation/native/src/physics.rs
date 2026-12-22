//! Field coordinates are inches, MuJoCo coordinates are metres.
mod drive;
mod mirror;
use crate::recording::Frame;
use anyhow::{ensure, Context, Result};
pub use drive::{chassis, load, Drive};
use glam::{DVec2, DVec3};
use serde_json::{json, Value};
use std::{
    collections::BTreeSet,
    f64::consts::{PI, TAU},
    ffi::{c_char, c_void, CStr, CString},
};
pub const STEP: f64 = 0.002;
// Match the controller’s configured turn limit exactly.
#[allow(clippy::approx_constant)]
const TURN_LIMIT: f64 = 6.28;
const IN: f64 = 0.0254;
const N: usize = 56;
const BALL: i32 = 22; // scalar joints first, then 56 free joints in field.xml
pub const GATE_CLOSED: f64 = 0.74;
pub const GATE_OPEN: f64 = 0.90;
pub const INTAKE_UP: f64 = 0.15;
pub const INTAKE_NECTAR: f64 = 0.67;
pub const INTAKE_POLLEN: f64 = 0.76;
pub const RAMP_UP: f64 = 0.08;
pub const RAMP_DOWN: f64 = 0.76;
type Sim = *mut c_void;
extern "C" {
    fn sim_new(xml: *const c_char, error: *mut c_char, cap: i32) -> Sim;
    fn sim_free(s: Sim);
    fn sim_count(s: Sim) -> i32;
    fn sim_geom(s: Sim, n: *const c_char) -> i32;
    fn sim_joint(s: Sim, n: *const c_char) -> i32;
    fn sim_q(s: Sim, i: i32) -> f64;
    fn sim_v(s: Sim, i: i32) -> f64;
    fn sim_setq(s: Sim, i: i32, x: f64);
    fn sim_setv(s: Sim, i: i32, x: f64);
    fn sim_ctrl(s: Sim, i: i32, x: f64);
    fn sim_force(s: Sim, i: i32, x: f64);
    fn sim_forward(s: Sim);
    fn sim_step(s: Sim, dt: f64);
    fn sim_contacts(s: Sim, out: *mut i32, cap: i32) -> i32;
    fn sim_pos(s: Sim, id: i32, out: *mut f64);
}
struct Model(Sim);
impl Drop for Model {
    fn drop(&mut self) {
        unsafe { sim_free(self.0) }
    }
}
const BOXES: [(&str, [f64; 4]); 10] = [
    ("back", [-1., 72., 2., 148.]),
    ("far", [145., 72., 2., 148.]),
    ("right", [72., -1., 144., 2.]),
    ("alliance", [72., 145., 144., 2.]),
    ("hive", [74.5, 84.5, 45., 25.]),
    ("opposite", [69.5, 59.5, 45., 25.]),
    ("flower", [48.605, 140.095, 6.07, 5.13]),
    ("opposite-flower", [95.395, 3.905, 6.07, 5.13]),
    ("back-flower", [3.905, 48.605, 5.13, 6.07]),
    ("far-flower", [140.095, 95.395, 5.13, 6.07]),
];
// Each flower is a low front plate and a full-height rear support (field.xml);
// BOXES keeps its whole footprint for maps and route checks.
const FLOWER_PARTS: [&str; 2] = ["plate", "support"];
fn geom_names(name: &'static str) -> Vec<String> {
    if name.ends_with("flower") {
        FLOWER_PARTS.iter().map(|p| format!("{name}-{p}")).collect()
    } else {
        vec![name.into()]
    }
}
pub fn boxes() -> Value {
    let mut m = serde_json::Map::new();
    for (n, b) in BOXES {
        m.insert(n.into(), json!(b));
    }
    Value::Object(m)
}
const FLOWERS: [[f64; 2]; 4] = [
    [48.60, 140.04],
    [95.40, 3.96],
    [3.96, 48.60],
    [140.04, 95.40],
];
const PIVOTS: [[f64; 3]; 2] = [[72., 84.75, 43.95], [72., 59.25, 43.95]];
pub fn kind(i: usize) -> usize {
    match i {
        24..=26 | 35..=39 => 1,
        40..=42 | 51..=55 => 2,
        _ => 0,
    }
}
const SLOTS: [(f64, f64); 4] = [(-2.25, 5.54), (-0.12, 3.48), (2.72, 3.48), (5.56, 3.48)];
pub struct Field {
    pub drive: Drive,
    model: Model,
    obstacles: Vec<(i32, &'static str)>,
    rubber: i32,
    lip: i32,
    pieces: Vec<i32>,
    contacts: Vec<[i32; 2]>,
    blue: bool,
    damper: f64,
    ctrl: [f64; 2],
    stroke: f64,
    time: f64,
    next: f64,
    supply: BTreeSet<usize>,
    held: Vec<usize>,
    airborne: BTreeSet<usize>,
    shots: usize,
}
impl Field {
    pub fn new(
        hull: &[[f64; 2]],
        start: [f64; 2],
        heading: f64,
        blue: bool,
        preload: usize,
        damper: f64,
    ) -> Result<Self> {
        let vertices = [-0.05, 0.05]
            .into_iter()
            .flat_map(|z| {
                hull.iter()
                    .map(move |[x, y]| format!("{} {} {z}", x * IN, y * IN))
            })
            .collect::<Vec<_>>()
            .join(" ");
        let xml = CString::new(include_str!("field.xml").replace("HULL", &vertices))?;
        let mut err = [0 as c_char; 2048];
        let s = unsafe { sim_new(xml.as_ptr(), err.as_mut_ptr(), 2048) };
        ensure!(!s.is_null(), "MuJoCo: {:?}", unsafe {
            CStr::from_ptr(err.as_ptr())
        });
        let model = Model(s);
        ensure!(
            unsafe { sim_count(s) } == BALL + 7 * N as i32,
            "unexpected field layout"
        );
        for (id, name) in [
            (3, "lift"),
            (4, "spin"),
            (5, "fold"),
            (6, "feed0"),
            (14, "feed8"),
            (15, "gate"),
            (16, "flywheel"),
            (19, "counter2"),
        ] {
            ensure!(
                unsafe { sim_joint(s, CString::new(name)?.as_ptr()) } == id,
                "unexpected {name} joint"
            );
        }
        let geom = |name: &str| -> Result<i32> {
            let i = unsafe { sim_geom(s, CString::new(name)?.as_ptr()) };
            ensure!(i >= 0, "missing {name}");
            Ok(i)
        };
        let mut f = Self {
            drive: Drive::default(),
            model,
            obstacles: BOXES
                .iter()
                .flat_map(|&(n, _)| geom_names(n).into_iter().map(move |g| (g, n)))
                .map(|(g, n)| Ok((geom(&g)?, n)))
                .collect::<Result<_>>()?,
            rubber: geom("rubber")?,
            lip: geom("lip")?,
            pieces: (0..N)
                .map(|i| geom(&format!("ball{i}")))
                .collect::<Result<_>>()?,
            contacts: vec![],
            blue,
            damper,
            ctrl: [2., 2.1],
            stroke: 0.,
            time: 0.,
            next: 0.,
            supply: (27..40).chain(43..56).collect(),
            held: vec![],
            airborne: BTreeSet::new(),
            shots: 0,
        };
        for (i, x) in [
            (0, start[0] * IN),
            (1, start[1] * IN),
            (2, heading),
            (3, 2.),
            (5, 2.1),
            (20, PI / 6.),
            (21, -PI / 6.),
        ] {
            unsafe { sim_setq(s, i, x) }
        }
        unsafe {
            sim_ctrl(s, 0, 2.);
            sim_ctrl(s, 1, 2.1);
            sim_forward(s)
        }
        f.refresh();
        ensure!(
            f.hits().next().is_none(),
            "Start intersects an obstacle. Move the start or change footprint."
        );
        for _ in 0..preload {
            let i = f.supply_id(blue, false).context("missing preload")?;
            f.supply.remove(&i);
            ensure!(f.store(i, true), "preload blocked");
        }
        Ok(f)
    }
    fn refresh(&mut self) {
        loop {
            self.contacts
                .resize(self.contacts.capacity().max(128), [0; 2]);
            let n = unsafe {
                sim_contacts(
                    self.model.0,
                    self.contacts.as_mut_ptr().cast(),
                    self.contacts.len() as i32,
                )
            } as usize;
            if n <= self.contacts.len() {
                self.contacts.truncate(n);
                break;
            }
            self.contacts.resize(n, [0; 2]);
        }
    }
    fn hits(&self) -> impl Iterator<Item = &'static str> + '_ {
        self.contacts
            .iter()
            .flatten()
            .filter_map(|g| self.obstacles.iter().find(|(o, _)| o == g).map(|&(_, n)| n))
    }
    fn q(&self, i: i32) -> f64 {
        unsafe { sim_q(self.model.0, i) }
    }
    fn v(&self, i: i32) -> f64 {
        unsafe { sim_v(self.model.0, i) }
    }
    fn force(&mut self, i: i32, x: f64) {
        unsafe { sim_force(self.model.0, i, x) }
    }
    fn geom(&self, id: i32) -> DVec2 {
        let mut p = [0.; 3];
        unsafe { sim_pos(self.model.0, id, p.as_mut_ptr()) };
        DVec2::new(p[0], p[1]) / IN
    }
    fn ball(&self, i: usize) -> DVec3 {
        let j = BALL + 7 * i as i32;
        DVec3::new(self.q(j), self.q(j + 1), self.q(j + 2)) / IN
    }
    fn place(&mut self, i: usize, p: DVec3, v: DVec2) {
        let s = self.model.0;
        for (k, x) in [p.x * IN, p.y * IN, p.z * IN, 1., 0., 0., 0.]
            .into_iter()
            .enumerate()
        {
            unsafe { sim_setq(s, BALL + 7 * i as i32 + k as i32, x) }
        }
        for (k, x) in [v.x, v.y, 0., 0., 0., 0.].into_iter().enumerate() {
            unsafe { sim_setv(s, BALL + 6 * i as i32 + k as i32, x) }
        }
    }
    pub fn state(&self) -> [f64; 6] {
        [
            self.q(0) / IN,
            self.q(1) / IN,
            self.q(2),
            self.v(0) / IN,
            self.v(1) / IN,
            self.v(2),
        ]
    }
    pub fn rpm(&self) -> f64 {
        self.v(16) * 60. / TAU
    }
    pub fn hive_angle(&self, blue: bool) -> f64 {
        self.q(20 + blue as i32)
    }
    fn supply_id(&self, blue: bool, nectar: bool) -> Option<usize> {
        self.supply
            .iter()
            .copied()
            .find(|&i| (i >= 40) == blue && (kind(i) != 0) == nectar)
    }
    fn clearance(&self, p: DVec3) -> f64 {
        (0..N)
            .map(|i| self.ball(i).distance(p))
            .fold(f64::INFINITY, f64::min)
    }
    pub fn feed(&mut self, blue: bool, nectar: bool) -> bool {
        let a = self.hive_angle(blue);
        if a.abs() < 25f64.to_radians() {
            return false;
        }
        let Some(i) = self.supply_id(blue, nectar) else {
            return false;
        };
        let [x, y, z] = PIVOTS[blue as usize];
        let (n, d) = if nectar { (2, 3.62) } else { (3, 2.82) };
        let mut best = 3.7;
        let mut target = None;
        for j in -n..=n {
            let p = DVec3::new(x - 13f64.copysign(a), y + j as f64 * d, z + 9.5);
            let c = self.clearance(p);
            if c > best {
                best = c;
                target = Some(p)
            }
        }
        if let Some(p) = target {
            self.place(i, p, DVec2::ZERO);
            self.supply.remove(&i);
            true
        } else {
            false
        }
    }
    fn origin(&self) -> DVec2 {
        DVec2::new(self.q(0), self.q(1)) / IN
    }
    fn velocity(&self) -> DVec2 {
        DVec2::new(self.v(0), self.v(1))
    }
    fn store(&mut self, i: usize, preload: bool) -> bool {
        if kind(i) != 0 {
            self.place(i, DVec3::new(5. * i as f64, -20., 1.8), DVec2::ZERO);
        } else {
            if self.held.iter().any(|&j| kind(j) != 0) {
                return false;
            }
            let (u, z) = SLOTS[if preload { self.held.len() } else { 3 }];
            let offset = DVec2::from_angle(self.q(2)) * u;
            let p = (self.origin() + offset).extend(z);
            if self.held.iter().any(|&j| self.ball(j).distance(p) < 2.8) {
                return false;
            }
            self.place(i, p, self.velocity() + offset.perp() * self.v(2) * IN);
        }
        self.held.push(i);
        true
    }
    fn pickup(&self, target: f64) -> Option<usize> {
        if self.v(4) > -2. {
            return None;
        }
        if self.q(3) > 1.88 && self.q(5) < -0.12 {
            let forward = DVec2::from_angle(self.q(2));
            let lip = self.geom(self.lip);
            for flower in FLOWERS.map(DVec2::from_array) {
                let d = flower - lip;
                let u = forward.dot(d);
                if u > -0.8 && u < 4.15 && forward.perp().dot(d).abs() < 4.5 {
                    if let Some(i) = (0..N).find(|&i| {
                        kind(i) == 0
                            && !self.supply.contains(&i)
                            && !self.held.contains(&i)
                            && self.ball(i).z < 2.8
                            && self.ball(i).truncate().distance(flower) < 1.2
                    }) {
                        return Some(i);
                    }
                }
            }
            return None;
        }
        for &[a, b] in &self.contacts {
            let other = if a == self.rubber {
                b
            } else if b == self.rubber {
                a
            } else {
                continue;
            };
            let Some(i) = self.pieces.iter().position(|&g| g == other) else {
                continue;
            };
            let preset = if kind(i) == 0 {
                0.
            } else if kind(i) == 1 + self.blue as usize {
                0.27
            } else {
                continue;
            };
            if !self.held.contains(&i)
                && (self.q(3) - preset).abs() < 0.09
                && (target - preset).abs() < 0.04
                && self.ball(i).z < 2.5
            {
                return Some(i);
            }
        }
        None
    }
    fn transfer(&mut self, power: f64, target: f64) {
        if power > 0. && self.held.len() < 4 {
            let Some(i) = self.pickup(target) else { return };
            if !self.store(i, false) {
                return;
            }
        } else if power < 0. && !self.held.is_empty() {
            let i = *self.held.last().unwrap();
            let o = self.origin();
            let f = DVec2::from_angle(self.q(2));
            let reach = 11f64
                .max(o.distance(self.geom(self.rubber)) + 3.9)
                .max(o.distance(self.geom(self.lip)) + 2.6);
            let dest = o + reach * f;
            let p = dest.extend(if kind(i) == 0 { 1.4 } else { 1.8 });
            if dest.min_element() < 2.
                || dest.max_element() > 142.
                || FLOWERS.iter().any(|&v| dest.distance(v.into()) < 5.)
                || self.clearance(p) < 3.65
            {
                return;
            }
            self.held.pop();
            self.place(i, p, self.velocity() + 0.85 * f);
        } else {
            return;
        }
        self.next = self.time + 0.18;
    }
    // Resolve the pinch at a shorter timestep while a ball passes the flywheel.
    fn launch(&mut self, dt: f64, o: &[f64; 11]) {
        let omega = self.v(16);
        let mut torque =
            (4350. * o[7] * TAU / 60. - omega) * 0.00028 / if o[7] == 0. { 0.9 } else { 0.28 };
        for j in 17..20 {
            let drive = ((-1.5 * omega - self.v(j)) * 0.002).clamp(-0.05, 0.05);
            self.force(j, drive);
            torque += 1.5 * drive
        }
        self.force(16, torque);
        for j in 6..15 {
            let mut speed = o[8] * 42.;
            if j > 6 && j < 14 && o[3] > 0. && o[8] >= 0. {
                speed = speed.max(o[3] * 65.)
            }
            self.force(j, ((speed - self.v(j)) * 0.003).clamp(-0.065, 0.065));
        }
        let goal = 0.06 * ((o[9] - GATE_CLOSED) / (GATE_OPEN - GATE_CLOSED)).clamp(0., 1.);
        self.stroke += (goal - self.stroke).clamp(-dt * 0.5, dt * 0.5);
        self.force(15, 3000. * (self.stroke - self.q(15)) - 16. * self.v(15));
        for j in (0..self.held.len()).rev() {
            let i = self.held[j];
            if self.ball(i).z > 12. && self.v(BALL + 6 * i as i32 + 2) > 0. {
                self.held.remove(j);
                self.shots += 1;
                self.airborne.insert(i);
            }
        }
        for i in self.airborne.clone() {
            let j = BALL + 6 * i as i32;
            let force = if self.ball(i).z < 1.5 {
                self.airborne.remove(&i);
                DVec3::ZERO
            } else {
                let v = DVec3::new(self.v(j), self.v(j + 1), self.v(j + 2));
                -0.5 * 1.2 * 0.47 * PI * (1.4 * IN).powi(2) * v.length() * v
            };
            for (k, x) in force.to_array().into_iter().enumerate() {
                self.force(j + k as i32, x)
            }
        }
    }
    pub fn local_velocity(&self) -> [f64; 3] {
        let (s, c) = self.q(2).sin_cos();
        [
            c * self.v(0) + s * self.v(1),
            -s * self.v(0) + c * self.v(1),
            self.v(2),
        ]
    }
    pub fn step(&mut self, o: &[f64; 11]) -> BTreeSet<&'static str> {
        let mut powered = *o;
        for i in [3, 7, 8] {
            powered[i] *= self.drive.volts / 12.;
        }
        let o = &powered;
        let arm = if o[4] < INTAKE_NECTAR {
            2. - 1.73 * ((o[4] - INTAKE_UP) / (INTAKE_NECTAR - INTAKE_UP)).clamp(0., 1.)
        } else {
            0.27 * (1. - ((o[4] - INTAKE_NECTAR) / (INTAKE_POLLEN - INTAKE_NECTAR)).clamp(0., 1.))
        };
        let ramp = 2.1 - 2.335 * ((o[5] - RAMP_UP) / (RAMP_DOWN - RAMP_UP)).clamp(0., 1.);
        for (i, x) in [arm, ramp].into_iter().enumerate() {
            self.ctrl[i] += (x - self.ctrl[i]).clamp(-6. * STEP, 6. * STEP);
            unsafe { sim_ctrl(self.model.0, i as i32, self.ctrl[i]) }
        }
        unsafe { sim_ctrl(self.model.0, 2, -34. * o[3]) }
        if o[3] != 0. && self.time >= self.next {
            self.transfer(o[3], arm)
        }
        for j in 20..22 {
            let a = self.q(j);
            let v = self.v(j);
            let engage = 19f64.to_radians();
            self.force(
                j,
                if a * v <= 0. || a.abs() <= engage {
                    0.
                } else {
                    -self.damper * (3.54 * IN * (a.abs() - engage).cos()).powi(2) * v
                },
            );
        }
        let n = if self.held.iter().any(|&i| self.ball(i).z > 7.) {
            4
        } else {
            1
        };
        let dt = STEP / n as f64;
        let mut hits = BTreeSet::new();
        for _ in 0..n {
            let (s, c) = self.q(2).sin_cos();
            let local = self.local_velocity();
            let [ax, ay, yaw] = self.drive.acceleration([o[0], o[1], o[2]], local, dt);
            self.force(0, 12. * (c * ax - s * ay));
            self.force(1, 12. * (s * ax + c * ay));
            self.force(2, 0.32 * yaw);
            self.launch(dt, o);
            unsafe { sim_step(self.model.0, dt) }
            self.refresh();
            hits.extend(self.hits());
            self.time += dt;
        }
        hits
    }
    pub fn snapshot(&self, o: &[f64; 11], f: &mut Frame) {
        f.mechanism = Some([3, 5, 4].map(|i| self.q(i) as f32));
        f.outtake = Some(
            [
                self.rpm(),
                o[10],
                o[7],
                o[8],
                GATE_CLOSED + (GATE_OPEN - GATE_CLOSED) * self.q(15) / 0.06,
                self.shots as f64,
            ]
            .map(|x| x as f32),
        );
        f.rotors = (16..20).chain(6..15).map(|i| self.q(i) as f32).collect();
        f.game = vec![self.q(20) as f32, self.q(21) as f32, self.held.len() as f32];
        for i in 0..N {
            let mut p = self.ball(i);
            if kind(i) != 0 {
                if let Some(j) = self.held.iter().position(|&k| k == i) {
                    let offset = DVec2::new((j % 2) as f64 * 4. - 3., (j / 2) as f64 * 4. - 2.);
                    p = (self.origin() + DVec2::from_angle(self.q(2)).rotate(offset)).extend(6.)
                }
            }
            f.game.extend(p.as_vec3().to_array());
        }
    }
}

#[cfg(test)]
mod tests;
