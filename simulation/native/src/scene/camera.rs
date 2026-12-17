//! Camera presets and orbit controls for field, robot and mechanism views.
use glam::{Mat4, Vec3};
use std::f32::consts::PI;

const FOCAL: f32 = 2.246_036_8; // 1 / tan(24 degrees)

pub struct Camera {
    mode: usize,
    yaw: f32,
    pitch: f32,
    distance: f32,
    blue: bool,
}

impl Camera {
    pub fn new(blue: bool) -> Self {
        let mut camera = Self {
            mode: 1,
            yaw: 0.0,
            pitch: 0.0,
            distance: 0.0,
            blue,
        };
        camera.preset(1);
        camera
    }

    pub fn preset(&mut self, mode: usize) {
        self.mode = mode.min(6);
        let (yaw, pitch, distance) = match self.mode {
            0 => (-1.57, 1.10, 203.0),
            1 => (-2.26, 0.64, 44.0),
            2 => (PI, 0.62, 50.0),
            3 => (2.45 + if self.blue { PI } else { 0.0 }, 0.95, 82.0),
            4 => (1.85 + if self.blue { PI } else { 0.0 }, 0.17, 96.0),
            5 => (1.8, 0.44, 32.0),
            _ => (-1.48, 0.14, 17.5),
        };
        self.yaw = yaw;
        self.pitch = pitch;
        self.distance = distance;
    }

    pub fn update(&mut self, mode: usize, orbit: [f32; 3]) {
        if self.mode != mode.min(6) {
            self.preset(mode);
        }
        self.yaw -= orbit[0] * 0.008;
        self.pitch = (self.pitch + orbit[1] * 0.008).clamp(0.10, 1.55);
        let minimum = if self.mode == 6 { 8.0 } else { 22.0 };
        self.distance = (self.distance * 0.88_f32.powf(orbit[2])).clamp(minimum, 350.0);
    }

    pub fn transform(&self, x: f32, y: f32, heading: f32, aspect: f32) -> (Vec3, Mat4) {
        let forward = Vec3::new(heading.cos(), heading.sin(), 0.0);
        let target = match self.mode {
            0 => Vec3::new(72.0, 67.0, 6.0),
            3 => Vec3::new(72.0, 72.0, 44.0),
            4 => Vec3::new(x, y, 33.0) + 24.0 * forward,
            5 => Vec3::new(x, y, 5.0) - 5.0 * forward,
            6 => Vec3::new(x, y, 7.0) + forward,
            _ => Vec3::new(x, y, 5.0),
        };
        let yaw = self.yaw
            + if matches!(self.mode, 2 | 5 | 6) {
                heading
            } else {
                0.0
            };
        let r = self.pitch.cos();
        let eye =
            target + self.distance * Vec3::new(r * yaw.cos(), r * yaw.sin(), self.pitch.sin());
        let projection = Mat4::perspective_rh_gl(2.0 * (1.0 / FOCAL).atan(), aspect, 1.0, 620.0);
        (eye, projection * Mat4::look_at_rh(eye, target, Vec3::Z))
    }
}

#[test]
fn chase_rotates_and_keeps_camera_above_floor() {
    let mut camera = Camera::new(false);
    camera.preset(2);
    let (eye, view) = camera.transform(23., 47., PI / 2., 1.);
    assert!((eye.x - 23.).abs() < 0.001 && eye.y < 47.);
    let target = view.project_point3(Vec3::new(23., 47., 5.));
    assert!(target.truncate().length() < 0.001);
    camera.update(2, [0., -10000., 0.]);
    assert!(camera.transform(0., 0., 0., 1.).0.z > 5.);
}

#[test]
fn shot_camera_stays_on_alliance_side() {
    for blue in [false, true] {
        let mut camera = Camera::new(blue);
        camera.preset(4);
        let y = if blue { 59.25 } else { 84.75 };
        for (x, a) in [(14., 0.), (124., PI)] {
            let eye = camera.transform(x, y, a, 1.).0;
            assert_eq!(eye.y < y, blue);
        }
    }
}
