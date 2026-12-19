//! Ideal floor segmentation for mirror_pipeline.py v3. Image up is robot forward.
use super::{kind, Field, BOXES, N};
use glam::{DVec2, DVec3};
use std::f64::consts::{FRAC_PI_2, TAU};

const ROWS: usize = 720;
const ROW: f64 = TAU / ROWS as f64;
const MAST: std::ops::Range<usize> = 530..550; // 265–275 degrees behind the robot
const DOME: f64 = 17.;

impl Field {
    pub fn mirror(&self, frame: u32) -> [u32; 32] {
        let balls = (0..N)
            .filter(|i| {
                !self.supply.contains(i) && !self.held.contains(i) && !self.airborne.contains(i)
            })
            .map(|i| (kind(i), self.ball(i)));
        encode(frame, self.origin(), self.q(2), balls)
    }

    // A clear lane on the alliance side. Use real reserve pieces, including a
    // visible opponent nectar closer than either intended target.
    pub fn loose_lane(&mut self) {
        for (blue, nectar, x, y) in [
            (self.blue, false, 48., 112.),
            (self.blue, true, 74., 112.),
            (!self.blue, true, 36., 128.),
        ] {
            let i = self.supply_id(blue, nectar).unwrap();
            self.supply.remove(&i);
            let p = DVec2::new(x, y);
            let p = if self.blue { DVec2::splat(144.) - p } else { p };
            self.place(i, p.extend(height(kind(i))), DVec2::ZERO);
        }
    }

    pub fn inventory(&self) -> [usize; 3] {
        let mut counts = [0; 3];
        for &i in &self.held {
            counts[kind(i)] += 1;
        }
        counts
    }
}

fn height(k: usize) -> f64 {
    if k == 0 {
        1.4
    } else {
        1.8
    }
}
fn radius(distance: f64) -> f64 {
    150. + (distance - 10.) / 0.4
}

// First entry into any wall, HIVE or flower footprint. Row centres avoid
// sampling the exact discontinuity between two neighbouring sectors.
fn cast(origin: DVec2, direction: DVec2) -> f64 {
    let inv = direction.recip();
    let mut best = f64::INFINITY;
    for (_, [x, y, w, h]) in BOXES {
        let delta = DVec2::new(x, y) - origin;
        let half = DVec2::new(w, h) * 0.5;
        let a = (delta - half) * inv;
        let b = (delta + half) * inv;
        let enter = a.min(b).max_element();
        if enter > 0. && enter <= a.max(b).min_element() {
            best = best.min(enter);
        }
    }
    best
}

fn encode(
    frame: u32,
    origin: DVec2,
    heading: f64,
    balls: impl Iterator<Item = (usize, DVec3)>,
) -> [u32; 32] {
    let hit: [f64; ROWS] = std::array::from_fn(|i| {
        if MAST.contains(&i) {
            return f64::INFINITY;
        }
        let dir = DVec2::from_angle(heading + (i as f64 + 0.5) * ROW - FRAC_PI_2);
        let r = radius(cast(origin, dir));
        if r > 470. {
            f64::INFINITY
        } else {
            r.max(150.)
        }
    });
    let mut seen = vec![];
    for (k, p) in balls {
        let z = height(k);
        if (p.z - z).abs() > 0.15 {
            continue;
        }
        let d = p.truncate() - origin;
        let r = radius(d.length() * DOME / (DOME - z));
        let angle = (d.to_angle() - heading + FRAC_PI_2).rem_euclid(TAU);
        let row = (angle / ROW) as usize % ROWS;
        if !(150.0..=470.0).contains(&r) || MAST.contains(&row) || r >= hit[row] {
            continue;
        }
        let a = (angle / TAU * 1024.).round() as u32 % 1024;
        seen.push((r, a << 14 | ((r * 4.).round() as u32) << 2 | (k as u32 + 1)));
    }
    seen.sort_by(|a, b| a.0.total_cmp(&b.0));
    let objects = sectors(&hit);
    let mut out = [0; 32];
    out[0] = 0xb10320 | u32::from(seen.len() > 8) | (u32::from(objects.len() > 7) << 4);
    out[1] = 0xa5c3e7;
    out[2] = frame & 0xffffff;
    out[3] = (seen.len().min(255) as u32) << 16;
    out[4] = 150 << 12 | 470;
    for (slot, (_, word)) in out[5..13].iter_mut().zip(seen) {
        *slot = word;
    }
    let q = |i: usize, top: f64| ((hit[i] - 150.) / 320. * top).round() as u32;
    for (slot, &[start, end, near]) in out[17..31].as_chunks_mut::<2>().0.iter_mut().zip(&objects) {
        let offset = |i: usize| ((i + ROWS - start) % ROWS) as f64;
        let at = (offset(near) * 15. / offset(end).max(1.)).round() as u32;
        slot[0] = (start as u32) << 14 | (end as u32) << 4 | at;
        slot[1] = q(near, 255.) << 16 | q(start, 127.) << 9 | q(end, 127.) << 2 | 1;
    }
    out[31] = (objects.len().min(15) as u32) << 20 | (MAST.start as u32) << 10 | MAST.end as u32;
    out
}

// Start after the mast so a sector crossing row zero stays intact. As in
// MirrorWorld, a large radial step is continuous if either neighbour follows it.
fn sectors(hit: &[f64; ROWS]) -> Vec<[usize; 3]> {
    let mut objects = vec![];
    let mut start = None;
    let mut near = 0;
    for j in MAST.end..ROWS + MAST.start {
        let i = j % ROWS;
        if !hit[i].is_finite() {
            continue;
        }
        if start.is_none() {
            start = Some(i);
            near = i;
        }
        if hit[i] < hit[near] {
            near = i;
        }
        let next = hit[(j + 1) % ROWS];
        let step = next - hit[i];
        if step.abs() <= 4.
            || (step - (hit[i] - hit[(j - 1) % ROWS])).abs() <= 4.
            || (step - (hit[(j + 2) % ROWS] - next)).abs() <= 4.
        {
            continue;
        }
        objects.push([start.take().unwrap(), i, near]);
    }
    objects.sort_by(|a, b| hit[a[2]].total_cmp(&hit[b[2]]));
    objects
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(balls: impl Iterator<Item = (usize, DVec3)>) -> [u32; 32] {
        // Auto nudges the start 0.01 in off the wall.
        encode(0x1000001, DVec2::new(24.01, 112.), 0., balls)
    }

    #[test]
    fn v3_forward_pollen_matches_java_decoder_fixture() {
        let f = frame([(0, DVec3::new(48., 112., 1.4))].into_iter());
        assert_eq!(f[0] & !16, 0xb10320);
        assert_eq!(&f[1..6], &[0xa5c3e7, 1, 1 << 16, 150 << 12 | 470, 4197349]);
        assert_eq!(f[31] & 0xfffff, 530 << 10 | 550);
        assert!(f[31] >> 20 > 0);
        assert!(f.iter().all(|&w| w < 1 << 24));
        // Same range, higher centre projects farther out on the floor.
        let nectar = frame([(1, DVec3::new(48., 112., 1.8))].into_iter());
        assert!((nectar[5] >> 2) > (f[5] >> 2));
    }

    #[test]
    fn blind_ring_mast_air_and_hive_are_hidden() {
        let f = frame(
            [
                DVec3::new(28., 112., 1.4),
                DVec3::new(10., 112., 1.4),
                DVec3::new(44., 112., 4.),
                DVec3::new(110., 60., 1.4),
                DVec3::new(155., 112., 1.4),
            ]
            .into_iter()
            .map(|p| (0, p)),
        );
        assert_eq!(f[3], 0);
        let hive = cast(DVec2::new(24., 85.), DVec2::X);
        assert_eq!(hive, 28.);
        assert_eq!(cast(DVec2::new(24., 112.), DVec2::X), 120.);
    }

    #[test]
    fn nearest_eight_and_count_before_truncation() {
        let f = frame(
            (0..10)
                .rev()
                .map(|i| (0, DVec3::new(40. + 4. * i as f64, 112., 1.4))),
        );
        assert_eq!(f[3], 10 << 16);
        assert_eq!(f[0] & 1, 1);
        assert!(f[5..13].windows(2).all(|w| w[0] < w[1]));
        assert_eq!(
            f[12],
            frame([(0, DVec3::new(68., 112., 1.4))].into_iter())[5]
        );
        assert_eq!(f[13], 0);
    }
}
