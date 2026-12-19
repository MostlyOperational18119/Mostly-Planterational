//! Planar drivetrain in robot axes. MuJoCo integrates the resulting forces,
//! including wall reactions, payload mass, and mechanism reaction torques.
use super::{IN, TURN_LIMIT};

#[derive(Clone, Copy)]
pub struct Drive {
    /// Fraction of 12 V needed to start from rest, forward/left/yaw.
    pub breakaway: [f64; 3],
    pub brake: bool,
    pub volts: f64,
}

impl Default for Drive {
    fn default() -> Self {
        Self {
            breakaway: [0.10, 0.20, 0.06],
            brake: true,
            volts: 12.,
        }
    }
}

// Full-power speed and zero-power FLOAT deceleration from Foresight AutoTune.
// Yaw and powered response times still need measurement.
const SPEED: [f64; 3] = [74.087 * IN, 58.215 * IN, TURN_LIMIT];
const COAST: [f64; 3] = [51.199 * IN, 62.151 * IN, 3.0];
const TAU: [f64; 3] = [0.10, 0.08, 0.085];
// AutoTune fits stopping distance d = b|v| + q v², in inches or radians.
// Convert the quadratic coefficient for linear axes to SI units.
const BRAKE: [(f64, f64); 3] = [
    (0.070184, 0.001574 / IN),
    (0.044682, 0.002094 / IN),
    (0.042396, 0.007376),
];

// Same FL/FR/BL/BR order as Pedro Mecanum.
fn wheels([f, l, r]: [f64; 3]) -> [f64; 4] {
    [f - l - r, f + l + r, f + l - r, f - l + r]
}

pub fn chassis([fl, fr, bl, br]: [f64; 4]) -> [f64; 3] {
    [
        (fl + fr + bl + br) / 4.,
        (-fl + fr + bl - br) / 4.,
        (-fl + fr - bl + br) / 4.,
    ]
}

/// Approximate *battery* load from PWM duty and back EMF. The user supplies
/// voltage drop under a four-motor stall, avoiding a guessed pack resistance.
/// Mechanism weights are estimates relative to one stalled drive motor.
pub fn load(duty: [f64; 4], velocity: [f64; 3], rpm: f64, o: &[f64; 11]) -> f64 {
    let emf = wheels(std::array::from_fn(|i| velocity[i] / SPEED[i]));
    let current = |d: f64, e: f64| (d * (d - e).clamp(-1., 1.)).max(0.);
    let drive = duty
        .into_iter()
        .zip(emf)
        .map(|(d, e)| current(d, e))
        .sum::<f64>();
    (drive + current(o[7], rpm / 4350.) + 0.25 * (o[3].abs() + o[8].abs())) / 4.
}

impl Drive {
    pub fn acceleration(&self, power: [f64; 3], velocity: [f64; 3], dt: f64) -> [f64; 3] {
        // The wheels also roll during a turn. Release stiction across the
        // chassis as it starts moving, so small steering corrections still work.
        let speed = (0..3)
            .map(|i| (velocity[i] / SPEED[i]).powi(2))
            .sum::<f64>()
            .sqrt();
        let rest = (1. - speed / 0.025).clamp(0., 1.);
        let neutral = power == [0.; 3];
        let mut a = [0.; 3];
        for i in 0..3 {
            let v = velocity[i];
            let gain = SPEED[i] / TAU[i] + COAST[i];
            let motor = power[i] * self.volts / 12. * gain - v / TAU[i];
            // Sliding resistance opposes travel. A moving mecanum chassis
            // shares rolling drag between axes. At zero speed friction can
            // oppose the full applied effort, up to the breakaway limit.
            let rolling = COAST[i] * (v / SPEED[i]).abs() / speed.max(1e-9);
            let capacity = rest * self.breakaway[i] * gain + (1. - rest) * rolling;
            if neutral {
                // BRAKE distance already includes rolling losses. FLOAT follows
                // the independently measured natural deceleration.
                let (b, q) = BRAKE[i];
                let braking = if self.brake {
                    v.abs() / (b + 2. * q * v.abs())
                } else {
                    0.
                };
                a[i] = -v.signum() * capacity.max(braking).min(v.abs() / dt);
                continue;
            }
            // Cap the friction impulse at rest. It must never drive through
            // zero or suppress a deliberate reversal above breakaway.
            let stop = -v / dt;
            a[i] = motor + (stop - motor).clamp(-capacity, capacity);
        }
        let scale = (a[0].hypot(a[1]) / 6.).max(1.);
        [a[0] / scale, a[1] / scale, a[2].clamp(-30., 30.)]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn speed_coast_and_voltage() {
        let mut drive = Drive {
            brake: false,
            ..Default::default()
        };
        for i in 0..3 {
            let mut power = [0.; 3];
            let mut velocity = [0.; 3];
            power[i] = 1.;
            velocity[i] = SPEED[i];
            assert!(drive.acceleration(power, velocity, 0.002)[i].abs() < 1e-8);
            assert!((drive.acceleration([0.; 3], velocity, 0.002)[i] + COAST[i]).abs() < 1e-8);
            power[i] = drive.breakaway[i] * 1.05;
            drive.volts = 10.;
            assert_eq!(drive.acceleration(power, [0.; 3], 0.002)[i], 0.);
            drive.volts = 12.;
            assert!(drive.acceleration(power, [0.; 3], 0.002)[i] > 0.);
        }
    }

    #[test]
    fn wheel_signs_and_back_emf() {
        let power = [0.5, -0.25, 0.125];
        assert_eq!(chassis(wheels(power)), power);
        assert_eq!(chassis([0., 1., 1., 1.]), [0.75, 0.25, 0.25]);
        let o = [0.; 11];
        assert_eq!(load([1.; 4], [0.; 3], 0., &o), 1.);
        assert_eq!(load([1.; 4], [SPEED[0], 0., 0.], 0., &o), 0.);
        assert_eq!(load([-1.; 4], [0.; 3], 0., &o), 1.);
    }
}
