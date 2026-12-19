//! SDL2 frontend. A private GL context renders offscreen, leaving the window
//! surface available for the software map even without an OpenGL driver.
use crate::viewer::{Input, Transport};
use anyhow::{Error, Result};
use font8x8::{UnicodeFonts, BASIC_FONTS};
use sdl2::{
    controller::{Axis, Button, GameController},
    event::{Event, WindowEvent},
    keyboard::Scancode as K,
    mouse::MouseButton,
    pixels::{Color, PixelFormatEnum},
    rect::Rect,
    surface::Surface,
    video::{GLContext, GLProfile},
};
use serde_json::Value;
pub struct Window {
    window: sdl2::video::Window,
    gl: Option<(GLContext, sdl2::video::Window)>,
    events: sdl2::EventPump,
    pad: Option<GameController>,
    camera: usize,
    prev: usize,
    mode: i32,
    blue: bool,
    feed: bool,
    overlay: bool,
    speed: f64,
    duration: f64,
    focused: bool,
}
fn label(surface: &mut sdl2::surface::SurfaceRef, x: i32, y: i32, s: &str) {
    for (i, c) in s.chars().enumerate() {
        if let Some(glyph) = BASIC_FONTS.get(c) {
            for (j, bits) in glyph.iter().enumerate() {
                for k in 0..8 {
                    if bits & (1 << k) != 0 {
                        let _ = surface.fill_rect(
                            Rect::new(x + i as i32 * 9 + k, y + j as i32, 1, 1),
                            Color::RGB(220, 232, 244),
                        );
                    }
                }
            }
        }
    }
}
impl Window {
    pub fn new(meta: &Value, mode: i32, cam: i32, feed: bool) -> Result<Self> {
        let s = sdl2::init().map_err(Error::msg)?;
        let video = s.video().map_err(Error::msg)?;
        let mut window = video
            .window("Wall-E simulator", 1120, 720)
            .position_centered()
            .resizable()
            .allow_highdpi()
            .build()?;
        window.set_minimum_size(800, 570)?;
        let pad = s
            .game_controller()
            .ok()
            .and_then(|gc| (0..gc.num_joysticks().ok()?).find_map(|i| gc.open(i).ok()));
        Ok(Self {
            window,
            gl: None,
            events: s.event_pump().map_err(Error::msg)?,
            pad,
            camera: cam as usize,
            prev: 1,
            mode,
            blue: meta["alliance"] == "blue",
            feed,
            overlay: false,
            speed: 1.,
            duration: 0.,
            focused: true,
        })
    }
    pub fn gl(&mut self) -> Result<glow::Context> {
        let video = self.window.subsystem();
        let attr = video.gl_attr();
        attr.set_context_profile(GLProfile::Core);
        attr.set_context_version(3, 3);
        let hidden = video.window("GL", 16, 16).hidden().opengl().build()?;
        let context = hidden.gl_create_context().map_err(Error::msg)?;
        self.gl = Some((context, hidden));
        Ok(unsafe {
            glow::Context::from_loader_function(|name| video.gl_get_proc_address(name).cast())
        })
    }
    pub fn poll(&mut self) -> Option<Input> {
        let mut v = Input::default();
        let mut pressed = vec![];
        let (w, h) = self.window.size();
        for e in self.events.poll_iter() {
            match e {
                Event::Quit { .. }
                | Event::Window {
                    win_event: WindowEvent::Close,
                    ..
                } => return None,
                Event::Window {
                    win_event: WindowEvent::FocusLost,
                    ..
                } => self.focused = false,
                Event::Window {
                    win_event: WindowEvent::FocusGained,
                    ..
                } => self.focused = true,
                Event::MouseMotion {
                    mousestate,
                    xrel,
                    yrel,
                    y,
                    ..
                } if mousestate.left() && y < h as i32 - 40 => {
                    v.orbit[0] += xrel as f64;
                    v.orbit[1] += yrel as f64;
                }
                Event::MouseWheel { y, .. } => v.orbit[2] += y as f64,
                Event::MouseButtonDown {
                    mouse_btn: MouseButton::Left,
                    x,
                    y,
                    ..
                } if self.mode == 2 && y >= h as i32 - 40 => {
                    v.transport = Transport::Seek(self.duration * x as f64 / w as f64);
                }
                Event::KeyDown {
                    scancode: Some(k),
                    repeat: false,
                    ..
                } => {
                    pressed.push(k);
                    if let Some(i) = [
                        K::Num1,
                        K::Num2,
                        K::Num3,
                        K::Num4,
                        K::Num5,
                        K::Num6,
                        K::Num7,
                    ]
                    .iter()
                    .position(|&key| key == k)
                    {
                        if i != 6 || self.feed {
                            self.camera = i
                        }
                    }
                    match k {
                        K::Escape => return None,
                        K::Tab => {
                            if self.camera == 7 {
                                self.camera = self.prev
                            } else {
                                self.prev = self.camera;
                                self.camera = 7
                            }
                        }
                        K::C => self.overlay = !self.overlay,
                        K::H => self.blue = !self.blue,
                        K::P | K::N if self.mode == 0 => {
                            v.controls.drop = Some((self.blue, k == K::N))
                        }
                        K::Space => v.transport = Transport::Toggle,
                        K::Comma => v.transport = Transport::Previous,
                        K::Period => v.transport = Transport::Next,
                        K::Home => v.transport = Transport::Seek(0.),
                        K::Left => v.transport = Transport::Skip(-0.1),
                        K::Right => v.transport = Transport::Skip(0.1),
                        K::Minus => self.speed = (self.speed / 2.).max(0.25),
                        K::Equals => self.speed = (self.speed * 2.).min(2.),
                        _ => {}
                    }
                }
                _ => {}
            }
        }
        let (w, h) = self.window.surface(&self.events).ok()?.size();
        v.width = w.saturating_sub(250) as f64;
        v.height = h.saturating_sub(40) as f64;
        v.camera = self.camera;
        v.outlines = self.overlay;
        v.speed = self.speed;
        if self.focused {
            let keys = self.events.keyboard_state();
            let down = |k| keys.is_scancode_pressed(k) || pressed.contains(&k);
            let speed = if down(K::LShift) { 0.35 } else { 0.75 };
            for (j, (a, b)) in [(K::W, K::S), (K::A, K::D), (K::Q, K::E)]
                .into_iter()
                .enumerate()
            {
                v.controls.sticks[j] = speed * (down(a) as i32 - down(b) as i32) as f64;
            }
            let pad = self.pad.as_ref();
            if let Some(p) = pad {
                for (j, a) in [Axis::LeftY, Axis::LeftX, Axis::RightX]
                    .into_iter()
                    .enumerate()
                {
                    let x = -(p.axis(a) as f64) / 32768.;
                    if x.abs() > 0.08 {
                        v.controls.sticks[j] = x
                    }
                }
            }
            for (j, (k, b)) in [
                (K::R, Button::RightShoulder),
                (K::F, Button::LeftShoulder),
                (K::Up, Button::DPadUp),
                (K::Right, Button::DPadRight),
                (K::B, Button::B),
                (K::X, Button::X),
            ]
            .into_iter()
            .enumerate()
            {
                if down(k) || pad.is_some_and(|p| p.button(b)) {
                    v.controls.buttons |= 1 << j;
                }
            }
        }
        Some(v)
    }
    pub fn draw(
        &mut self,
        pixels: &[u8],
        [w, h]: [i32; 2],
        t: f64,
        duration: f64,
        playing: bool,
        info: &Value,
    ) {
        self.duration = duration;
        let Ok(mut screen) = self.window.surface(&self.events) else {
            return;
        };
        let (sw, sh) = screen.size();
        let _ = screen.fill_rect(None, Color::RGB(17, 26, 39));
        let mut bytes = Vec::with_capacity(pixels.len());
        for row in pixels.chunks_exact(4 * w as usize).rev() {
            bytes.extend_from_slice(row)
        }
        if let Ok(image) = Surface::from_data(
            &mut bytes,
            w as u32,
            h as u32,
            w as u32 * 4,
            PixelFormatEnum::RGBA32,
        ) {
            let _ = image.blit(
                None,
                &mut screen,
                Rect::new(
                    (sw as i32 - 250 - w) / 2,
                    (sh as i32 - 40 - h) / 2,
                    w as u32,
                    h as u32,
                ),
            );
        }
        let x = sw as i32 - 236;
        label(
            &mut screen,
            x,
            19,
            &format!(
                "{t:.2}s   {}  {:.2}x",
                if playing { "Playing" } else { "Paused" },
                self.speed
            ),
        );
        for (j, k) in [
            "xy", "heading", "speed", "contact", "error", "forward", "left", "turn", "intake",
            "arm", "ramp", "rpm", "gate", "shots", "held", "red", "blue",
        ]
        .iter()
        .enumerate()
        {
            label(
                &mut screen,
                x,
                50 + j as i32 * 20,
                &format!("{k:<9}{}", info[k].as_str().unwrap_or("-")),
            );
        }
        for (i, chunk) in info["note"]
            .as_str()
            .unwrap_or("")
            .chars()
            .collect::<Vec<_>>()
            .chunks(25)
            .enumerate()
        {
            label(
                &mut screen,
                x,
                404 + i as i32 * 14,
                &chunk.iter().collect::<String>(),
            )
        }
        label(&mut screen, x, 490, "1-7 Camera   Tab Map");
        label(
            &mut screen,
            x,
            510,
            if self.mode == 2 {
                "Space Play  +/- Speed"
            } else if self.blue {
                "Blue HIVE   H / P / N"
            } else {
                "Red HIVE    H / P / N"
            },
        );
        if duration > 0. {
            let _ = screen.fill_rect(
                Rect::new(0, sh as i32 - 23, (sw as f64 * t / duration) as u32, 6),
                Color::RGB(49, 220, 187),
            );
        }
        let _ = screen.update_window();
    }
}
