// All GL objects live for the lifetime of the viewer's private context.
use anyhow::{ensure, Result};
use glam::{Mat4, Vec3};
use glow::{
    self as gl, Buffer, Context as Gl, Framebuffer, HasContext, Program, Texture, VertexArray,
};

pub unsafe fn program(g: &Gl, v: &str, f: &str) -> Result<Program> {
    let p = g.create_program().map_err(anyhow::Error::msg)?;
    for (ty, src) in [(gl::VERTEX_SHADER, v), (gl::FRAGMENT_SHADER, f)] {
        let sh = g.create_shader(ty).map_err(anyhow::Error::msg)?;
        g.shader_source(sh, src);
        g.compile_shader(sh);
        ensure!(
            g.get_shader_compile_status(sh),
            "{}",
            g.get_shader_info_log(sh)
        );
        g.attach_shader(p, sh);
        g.delete_shader(sh);
    }
    g.bind_attrib_location(p, 0, "position");
    g.bind_attrib_location(p, 1, "color");
    g.link_program(p);
    ensure!(
        g.get_program_link_status(p),
        "{}",
        g.get_program_info_log(p)
    );
    Ok(p)
}
pub unsafe fn matrix(g: &Gl, p: Program, n: &str, m: Mat4) {
    g.uniform_matrix_4_f32_slice(
        g.get_uniform_location(p, n).as_ref(),
        false,
        &m.to_cols_array(),
    )
}
pub unsafe fn vector(g: &Gl, p: Program, n: &str, v: Vec3) {
    g.uniform_3_f32(g.get_uniform_location(p, n).as_ref(), v.x, v.y, v.z)
}
pub struct Mesh {
    pub vao: VertexArray,
    pub buf: Buffer,
    pub count: i32,
}
impl Mesh {
    pub unsafe fn new(g: &Gl, data: &[f32]) -> Result<Self> {
        let vao = g.create_vertex_array().map_err(anyhow::Error::msg)?;
        let buf = g.create_buffer().map_err(anyhow::Error::msg)?;
        g.bind_vertex_array(Some(vao));
        g.bind_buffer(gl::ARRAY_BUFFER, Some(buf));
        g.buffer_data_u8_slice(
            gl::ARRAY_BUFFER,
            bytemuck::cast_slice(data),
            gl::STATIC_DRAW,
        );
        for i in 0..2 {
            g.enable_vertex_attrib_array(i);
            g.vertex_attrib_pointer_f32(i, 3, gl::FLOAT, false, 24, i as i32 * 12);
        }
        Ok(Self {
            vao,
            buf,
            count: (data.len() / 6) as i32,
        })
    }
    pub unsafe fn draw(&self, g: &Gl, p: Program, m: Mat4) {
        matrix(g, p, "model", m);
        g.bind_vertex_array(Some(self.vao));
        g.draw_arrays(gl::TRIANGLES, 0, self.count)
    }
}
pub struct Target {
    pub id: Framebuffer,
    pub textures: Vec<Texture>,
    buffers: Vec<gl::Renderbuffer>,
}
impl Target {
    pub unsafe fn new(g: &Gl, w: i32, h: i32, shadow: bool, msaa: bool) -> Result<Self> {
        let id = g.create_framebuffer().map_err(anyhow::Error::msg)?;
        g.bind_framebuffer(gl::FRAMEBUFFER, Some(id));
        let mut t = Self {
            id,
            textures: vec![],
            buffers: vec![],
        };
        if shadow {
            g.draw_buffer(gl::NONE);
            g.read_buffer(gl::NONE);
        }
        for (attachment, internal, fmt) in [
            (
                gl::DEPTH_ATTACHMENT,
                gl::DEPTH_COMPONENT24,
                gl::DEPTH_COMPONENT,
            ),
            (gl::COLOR_ATTACHMENT0, gl::RGBA8, gl::RGBA),
        ] {
            if shadow && fmt == gl::RGBA {
                continue;
            }
            if msaa {
                let b = g.create_renderbuffer().map_err(anyhow::Error::msg)?;
                t.buffers.push(b);
                g.bind_renderbuffer(gl::RENDERBUFFER, Some(b));
                g.renderbuffer_storage_multisample(gl::RENDERBUFFER, 4, internal, w, h);
                g.framebuffer_renderbuffer(gl::FRAMEBUFFER, attachment, gl::RENDERBUFFER, Some(b));
            } else {
                let tex = g.create_texture().map_err(anyhow::Error::msg)?;
                t.textures.push(tex);
                g.bind_texture(gl::TEXTURE_2D, Some(tex));
                g.tex_image_2d(
                    gl::TEXTURE_2D,
                    0,
                    internal as i32,
                    w,
                    h,
                    0,
                    fmt,
                    if fmt == gl::RGBA {
                        gl::UNSIGNED_BYTE
                    } else {
                        gl::UNSIGNED_INT
                    },
                    gl::PixelUnpackData::Slice(None),
                );
                for k in [gl::TEXTURE_MIN_FILTER, gl::TEXTURE_MAG_FILTER] {
                    g.tex_parameter_i32(
                        gl::TEXTURE_2D,
                        k,
                        if shadow { gl::LINEAR } else { gl::NEAREST } as i32,
                    )
                }
                for k in [gl::TEXTURE_WRAP_S, gl::TEXTURE_WRAP_T] {
                    g.tex_parameter_i32(gl::TEXTURE_2D, k, gl::CLAMP_TO_EDGE as i32)
                }
                if shadow {
                    g.tex_parameter_i32(
                        gl::TEXTURE_2D,
                        gl::TEXTURE_COMPARE_MODE,
                        gl::COMPARE_REF_TO_TEXTURE as i32,
                    )
                }
                g.framebuffer_texture_2d(gl::FRAMEBUFFER, attachment, gl::TEXTURE_2D, Some(tex), 0);
            }
        }
        ensure!(
            g.check_framebuffer_status(gl::FRAMEBUFFER) == gl::FRAMEBUFFER_COMPLETE,
            "incomplete framebuffer"
        );
        Ok(t)
    }
    pub unsafe fn delete(self, g: &Gl) {
        g.delete_framebuffer(self.id);
        for t in self.textures {
            g.delete_texture(t)
        }
        for b in self.buffers {
            g.delete_renderbuffer(b)
        }
    }
}
