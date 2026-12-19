mod camera;
mod gpu;
use crate::{physics::kind, recording::Frame};
use anyhow::{ensure, Result};
use glam::{Mat4, Vec3};
use glow::{self as gl, HasContext};
use gpu::*;
use ndarray::Array2;
use ndarray_npy::NpzReader;
use serde_json::Value;
use std::{
    collections::HashMap,
    fs::File,
    io::{Cursor, Read, Seek},
    path::Path,
};
type Models = Vec<(String, Mat4)>;
type Data = HashMap<String, Array2<f32>>;
fn arrays(r: impl Read + Seek) -> Result<Data> {
    let mut z = NpzReader::new(r)?;
    let mut data = Data::new();
    for k in z.names()? {
        if !k.ends_with(" starts") {
            data.insert(k.clone(), z.by_name(&k)?);
        }
    }
    Ok(data)
}
fn points(data: &mut Data, k: &str) -> Result<Vec<Vec3>> {
    let a = data.remove(k).unwrap_or_default();
    ensure!(a.is_empty() || a.ncols() == 3, "invalid {k}");
    Ok(a.rows()
        .into_iter()
        .map(|r| Vec3::new(r[0], r[1], r[2]))
        .collect())
}
fn translate(p: Vec3) -> Mat4 {
    Mat4::from_translation(p)
}
fn pivot(p: Vec3, a: f32) -> Mat4 {
    translate(p) * Mat4::from_rotation_y(a) * translate(-p)
}
pub struct Scene {
    g: gl::Context,
    main: gl::Program,
    cast: gl::Program,
    plastic: gl::Program,
    contact: gl::Program,
    line: gl::Program,
    meshes: HashMap<String, Mesh>,
    lines: Mesh,
    shadow: Target,
    targets: Vec<Target>,
    size: [i32; 2],
    light: Mat4,
    cam: camera::Camera,
    centres: Vec<Vec3>,
    spins: Vec<Vec<f32>>,
    axles: Vec<Vec3>,
    starts: Vec<Vec3>,
    cad: bool,
    yaw: f32,
    gate: [f32; 2],
}
impl Scene {
    pub fn new(g: gl::Context, meta: &Value) -> Result<Self> {
        unsafe {
            let mut data = arrays(Cursor::new(include_bytes!("scene/simple.npz")))?;
            let mut cad = false;
            for (file, key) in [
                ("cad/Wall-E.render.npz", "robot"),
                ("cad/field-cad-step.render.npz", "field"),
            ] {
                if Path::new(file).exists() && std::env::var_os("SIM_SIMPLE").is_none() {
                    let mut a = arrays(File::open(file)?)?;
                    if let Some(body) = a.remove("body") {
                        data.insert(key.into(), body);
                        data.extend(a);
                        cad |= key == "field";
                    }
                }
            }
            let starts = points(&mut data, "starts")?;
            let centres = points(&mut data, "centres")?;
            let axles = points(&mut data, "axles")?;
            let mut meshes = HashMap::new();
            for (k, a) in data {
                ensure!(a.ncols() == 6, "bad mesh {k}");
                meshes.insert(
                    k,
                    Mesh::new(&g, a.as_standard_layout().as_slice().unwrap())?,
                );
            }
            let lines = Mesh::new(&g, &[0.; 6])?;
            let v = include_str!("scene/vertex.glsl");
            let main = program(&g, v, include_str!("scene/fragment.glsl"))?;
            let cast = program(&g, v, "#version 330\nvoid main(){}")?;
            let plastic = program(&g, v, include_str!("scene/plastic.glsl"))?;
            let contact = program(
                &g,
                include_str!("scene/screen.glsl"),
                include_str!("scene/contact.glsl"),
            )?;
            let line=program(&g,"#version 330\nuniform mat4 camera;in vec3 position;void main(){gl_Position=camera*vec4(position,1);}","#version 330\nuniform vec3 tint;out vec4 frag;void main(){frag=vec4(tint,1);}")?;
            g.use_program(Some(contact));
            g.uniform_1_i32(g.get_uniform_location(contact, "cameraDepth").as_ref(), 1);
            g.uniform_2_f32(g.get_uniform_location(contact, "planes").as_ref(), 1., 620.);
            g.uniform_1_f32(g.get_uniform_location(contact, "focal").as_ref(), 2.2460368);
            let sun = Vec3::new(0.69, -0.32, 1.).normalize();
            let center = Vec3::new(72., 72., 8.);
            let light = Mat4::orthographic_rh_gl(-141., 141., -141., 141., -5., 325.)
                * Mat4::look_at_rh(center + sun * 160., center, Vec3::Z);
            g.use_program(Some(main));
            matrix(&g, main, "light", light);
            vector(&g, main, "sun", sun);
            let shadow = Target::new(&g, 2048, 2048, true, false)?;
            g.blend_func(gl::SRC_ALPHA, gl::ONE_MINUS_SRC_ALPHA);
            let spins = vec![vec![0.; centres.len()]];
            Ok(Self {
                g,
                main,
                cast,
                plastic,
                contact,
                line,
                meshes,
                lines,
                shadow,
                targets: vec![],
                size: [0, 0],
                light,
                cam: camera::Camera::new(meta["alliance"] == "blue"),
                centres,
                spins,
                axles,
                starts,
                cad,
                yaw: meta["cad_yaw"].as_f64().unwrap_or_default() as f32,
                gate: meta["gate"]
                    .as_array()
                    .and_then(|a| {
                        let [closed, open] = a.as_slice() else {
                            return None;
                        };
                        Some([closed.as_f64()? as f32, open.as_f64()? as f32])
                    })
                    .filter(|[closed, open]| (open - closed).abs() > 1e-6)
                    .unwrap_or([0.76, 0.50]),
            })
        }
    }
    fn models(&mut self, frames: &[Frame], index: usize, cut: bool) -> (Models, Models) {
        let f = &frames[index];
        let [x, y, a] = [1, 2, 3].map(|i| f.row[i] as f32);
        let robot = translate(Vec3::new(x, y, 0.)) * Mat4::from_rotation_z(a);
        let body = robot * Mat4::from_rotation_z(self.yaw);
        let mut m = vec![
            ("field".into(), Mat4::IDENTITY),
            ("floor".into(), Mat4::IDENTITY),
        ];
        if cut && !f.rotors.is_empty() {
            m.push(("feed0".into(), robot));
            let gate = f.outtake.unwrap()[4];
            let [closed, open] = self.gate;
            let slide = (gate - closed) / (open - closed);
            m.push((
                "feed1".into(),
                robot * translate(Vec3::X * (-slide * 0.06 / 0.0254)),
            ));
            for (j, (&p, &spin)) in self.axles.iter().zip(&f.rotors).enumerate() {
                m.push((
                    format!("feed{}", j + 2),
                    robot * translate(p) * Mat4::from_rotation_y(spin),
                ))
            }
        } else {
            m.push(("robot".into(), body));
            while self.spins.len() <= index {
                let j = self.spins.len();
                let prev = frames[j - 1].row;
                let next = frames[j].row;
                let [dx, dy, da] = [1, 2, 3].map(|k| (next[k] - prev[k]) as f32);
                let (s, c) = (prev[3] as f32 + da / 2. + self.yaw).sin_cos();
                self.spins.push(
                    self.centres
                        .iter()
                        .zip(&self.spins[j - 1])
                        .map(|(p, spin)| {
                            spin + (c * dx + s * dy
                                - p.y * da
                                - (p.x * p.y).signum() * (-s * dx + c * dy + p.x * da))
                                / (52. / 25.4)
                        })
                        .collect(),
                );
            }
            for (j, &p) in self.centres.iter().enumerate() {
                m.push((
                    format!("wheel{j}"),
                    body * translate(p) * Mat4::from_rotation_y(self.spins[index][j]),
                ))
            }
            let [arm, ramp, spin] = f.mechanism.unwrap_or_default();
            let p = Vec3::new(-6.02, 0., 4.84);
            let lift = body * pivot(p, arm);
            m.push(("arm".into(), lift));
            m.push((
                "roller".into(),
                lift * pivot(Vec3::new(-8.81, 0., 4.40), spin),
            ));
            m.push(("ramp".into(), body * pivot(p, ramp)));
        }
        let mut skins = vec![];
        for (i, key) in ["red", "blue"].iter().enumerate() {
            let sign = if i == 0 { 1. } else { -1. };
            let p = Vec3::new(72., 72. + 12.75 * sign, 43.95);
            let rest = sign * std::f32::consts::FRAC_PI_6;
            let angle = f.game.get(i).copied().unwrap_or(rest);
            let model = if self.cad {
                pivot(p, angle - rest)
            } else {
                translate(p) * Mat4::from_rotation_y(angle)
            };
            m.push((key.to_string(), model));
            skins.push((format!("{key} skins"), model));
        }
        for (i, &start) in self.starts.iter().enumerate() {
            let p = f
                .game
                .get(3 + i * 3..6 + i * 3)
                .map(Vec3::from_slice)
                .unwrap_or(start);
            m.push((
                ["Pollen", "Red Nectar", "Blue Nectar"][kind(i)].into(),
                translate(p),
            ))
        }
        (m, skins)
    }
    pub fn draw(
        &mut self,
        frames: &[Frame],
        index: usize,
        [w, h]: [i32; 2],
        mode: usize,
        orbit: [f32; 3],
        paths: &[super::viewer::Line],
    ) -> Result<Vec<u8>> {
        unsafe {
            self.cam.update(mode, orbit);
            let (models, skins) = self.models(frames, index, mode == 6);
            let r = frames[index].row;
            let (eye, view) = self.cam.transform(
                r[1] as f32,
                r[2] as f32,
                r[3] as f32 + if mode == 5 { self.yaw } else { 0. },
                w as f32 / h as f32,
            );
            let g = &self.g;
            if self.size != [w, h] {
                for t in self.targets.drain(..) {
                    t.delete(g)
                }
                for multi in [true, false, false] {
                    self.targets.push(Target::new(g, w, h, false, multi)?)
                }
                self.size = [w, h];
            }
            g.enable(gl::DEPTH_TEST);
            g.active_texture(gl::TEXTURE0);
            for (p, target, mat, width, height) in [
                (self.cast, self.shadow.id, self.light, 2048, 2048),
                (self.main, self.targets[0].id, view, w, h),
            ] {
                g.bind_framebuffer(gl::FRAMEBUFFER, Some(target));
                g.viewport(0, 0, width, height);
                g.clear_color(0.048, 0.077, 0.123, 1.);
                g.clear(gl::COLOR_BUFFER_BIT | gl::DEPTH_BUFFER_BIT);
                g.use_program(Some(p));
                matrix(g, p, "camera", mat);
                if p == self.main {
                    vector(g, p, "eye", eye);
                    g.bind_texture(gl::TEXTURE_2D, Some(self.shadow.textures[0]));
                }
                for (k, m) in &models {
                    if let Some(mesh) = self.meshes.get(k) {
                        mesh.draw(g, p, *m)
                    }
                }
            }
            g.depth_mask(false);
            g.enable(gl::BLEND);
            g.use_program(Some(self.plastic));
            matrix(g, self.plastic, "camera", view);
            vector(g, self.plastic, "eye", eye);
            for (k, m) in skins {
                if let Some(mesh) = self.meshes.get(&k) {
                    mesh.draw(g, self.plastic, m)
                }
            }
            g.disable(gl::BLEND);
            g.depth_mask(true);
            g.use_program(Some(self.line));
            matrix(g, self.line, "camera", view);
            g.bind_vertex_array(Some(self.lines.vao));
            g.bind_buffer(gl::ARRAY_BUFFER, Some(self.lines.buf));
            for path in paths {
                if path.overlay {
                    g.disable(gl::DEPTH_TEST)
                } else {
                    g.enable(gl::DEPTH_TEST)
                }
                let data: Vec<_> = path
                    .points
                    .iter()
                    .flat_map(|p| [p[0], p[1], 0.3, 0., 0., 0.])
                    .collect();
                g.buffer_data_u8_slice(
                    gl::ARRAY_BUFFER,
                    bytemuck::cast_slice(&data),
                    gl::STREAM_DRAW,
                );
                vector(g, self.line, "tint", path.color.into());
                g.draw_arrays(gl::LINE_STRIP, 0, path.points.len() as i32);
            }
            g.bind_framebuffer(gl::DRAW_FRAMEBUFFER, Some(self.targets[1].id));
            g.blit_framebuffer(
                0,
                0,
                w,
                h,
                0,
                0,
                w,
                h,
                gl::COLOR_BUFFER_BIT | gl::DEPTH_BUFFER_BIT,
                gl::NEAREST,
            );
            g.bind_framebuffer(gl::FRAMEBUFFER, Some(self.targets[2].id));
            g.disable(gl::DEPTH_TEST);
            g.use_program(Some(self.contact));
            for i in 0..2 {
                g.active_texture(gl::TEXTURE0 + i as u32);
                g.bind_texture(gl::TEXTURE_2D, Some(self.targets[1].textures[1 - i]));
            }
            g.draw_arrays(gl::TRIANGLES, 0, 3);
            let mut pixels = vec![0; (w * h * 4) as usize];
            g.read_pixels(
                0,
                0,
                w,
                h,
                gl::RGBA,
                gl::UNSIGNED_BYTE,
                gl::PixelPackData::Slice(Some(&mut pixels)),
            );
            let err = g.get_error();
            ensure!(err == 0, "GL error {err:#x}");
            Ok(pixels)
        }
    }
}
