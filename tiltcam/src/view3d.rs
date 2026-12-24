//! Minimal OpenGL 3D viewer drawn inside an egui paint callback.

use eframe::glow::{self, HasContext};
use glam::{Mat4, Vec3, Vec4};
use std::collections::HashMap;

/// Orbit camera, Z up.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub dist: f32,
    pub fov_y: f32,
}

impl Default for Camera {
    fn default() -> Self {
        Camera { target: Vec3::ZERO, yaw: -0.9, pitch: 0.6, dist: 250.0, fov_y: 35f32.to_radians() }
    }
}

impl Camera {
    pub fn eye(&self) -> Vec3 {
        let (cp, sp) = (self.pitch.cos(), self.pitch.sin());
        self.target + self.dist * Vec3::new(cp * self.yaw.cos(), cp * self.yaw.sin(), sp)
    }
    pub fn view(&self) -> Mat4 {
        let up = if self.pitch.abs() > 1.55 { Vec3::new(-self.yaw.cos(), -self.yaw.sin(), 0.0) * self.pitch.signum() } else { Vec3::Z };
        glam::camera::rh::view::look_at_mat4(self.eye(), self.target, up)
    }
    pub fn proj(&self, aspect: f32) -> Mat4 {
        let near = (self.dist * 0.01).max(0.01);
        glam::camera::rh::proj::opengl::perspective(self.fov_y, aspect.max(1e-3), near, self.dist * 20.0 + 1000.0)
    }
    /// Look straight down `dir` (from the side the vector points to).
    pub fn look_along(&mut self, dir: Vec3) {
        let d = dir.normalize();
        self.pitch = d.z.clamp(-1.0, 1.0).asin().clamp(-1.5705, 1.5705);
        if d.x.abs() > 1e-6 || d.y.abs() > 1e-6 {
            self.yaw = d.y.atan2(d.x);
        }
    }
    pub fn fit(&mut self, lo: Vec3, hi: Vec3) {
        self.target = (lo + hi) * 0.5;
        let r = ((hi - lo).length() * 0.5).max(1.0);
        self.dist = r / (self.fov_y * 0.5).sin() * 1.1;
    }
    /// World-space ray through a point in normalised device coordinates.
    pub fn ray(&self, ndc_x: f32, ndc_y: f32, aspect: f32) -> (Vec3, Vec3) {
        let inv = (self.proj(aspect) * self.view()).inverse();
        let a = inv * Vec4::new(ndc_x, ndc_y, -1.0, 1.0);
        let b = inv * Vec4::new(ndc_x, ndc_y, 1.0, 1.0);
        let a = a.truncate() / a.w;
        let b = b.truncate() / b.w;
        (a, (b - a).normalize())
    }
}

struct Gpu {
    vao: glow::VertexArray,
    vbo: glow::Buffer,
    count: i32,
}

pub struct Renderer {
    mesh_prog: glow::Program,
    line_prog: glow::Program,
    mesh: Option<Gpu>,
    lines: Option<Gpu>,
    overlay: Option<Gpu>,
    pending_mesh: Option<Vec<f32>>,
    pending_lines: Option<Vec<f32>>,
    pending_overlay: Option<Vec<f32>>,
    /// Simulated stock, one mesh per voxel chunk, plus the tool.
    sim: HashMap<usize, Gpu>,
    pending_sim: Vec<(usize, Vec<f32>)>,
    clear_sim: bool,
    tool: Option<Gpu>,
    pending_tool: Option<Vec<f32>>,
}

#[derive(Clone, Copy)]
pub struct PaintParams {
    pub mvp: Mat4,
    pub model: Mat4,
    pub light: Vec3,
    pub lines_on_top: bool,
    pub background: [f32; 3],
    /// Draw the part mesh (off while simulating).
    pub show_mesh: bool,
}

const MESH_VS: &str = r#"
in vec3 a_pos;
in vec3 a_nrm;
in vec3 a_col;
uniform mat4 u_mvp;
uniform mat4 u_model;
out vec3 v_n;
out vec3 v_c;
void main() {
    gl_Position = u_mvp * vec4(a_pos, 1.0);
    v_n = mat3(u_model) * a_nrm;
    v_c = a_col;
}
"#;
const MESH_FS: &str = r#"
in vec3 v_n;
in vec3 v_c;
uniform vec3 u_light;
out vec4 o_col;
void main() {
    float d = abs(dot(normalize(v_n), u_light));
    o_col = vec4(v_c * (0.28 + 0.72 * d), 1.0);
}
"#;
const LINE_VS: &str = r#"
in vec3 a_pos;
in vec3 a_col;
uniform mat4 u_mvp;
out vec3 v_c;
void main() {
    gl_Position = u_mvp * vec4(a_pos, 1.0);
    v_c = a_col;
}
"#;
const LINE_FS: &str = r#"
in vec3 v_c;
out vec4 o_col;
void main() { o_col = vec4(v_c, 1.0); }
"#;

unsafe fn program(gl: &glow::Context, vs: &str, fs: &str, attrs: &[&str]) -> Result<glow::Program, String> {
    let version = "#version 330\n";
    unsafe {
        let p = gl.create_program()?;
        let mut shaders = Vec::new();
        for (kind, src) in [(glow::VERTEX_SHADER, vs), (glow::FRAGMENT_SHADER, fs)] {
            let sh = gl.create_shader(kind)?;
            gl.shader_source(sh, &format!("{version}{src}"));
            gl.compile_shader(sh);
            if !gl.get_shader_compile_status(sh) {
                return Err(gl.get_shader_info_log(sh));
            }
            gl.attach_shader(p, sh);
            shaders.push(sh);
        }
        for (i, a) in attrs.iter().enumerate() {
            gl.bind_attrib_location(p, i as u32, a);
        }
        gl.link_program(p);
        if !gl.get_program_link_status(p) {
            return Err(gl.get_program_info_log(p));
        }
        for sh in shaders {
            gl.detach_shader(p, sh);
            gl.delete_shader(sh);
        }
        Ok(p)
    }
}

unsafe fn upload(gl: &glow::Context, old: Option<Gpu>, data: &[f32], comps: &[i32]) -> Option<Gpu> {
    unsafe {
        if let Some(o) = old {
            gl.delete_vertex_array(o.vao);
            gl.delete_buffer(o.vbo);
        }
        if data.is_empty() {
            return None;
        }
        let stride: i32 = comps.iter().sum();
        let vao = gl.create_vertex_array().ok()?;
        let vbo = gl.create_buffer().ok()?;
        gl.bind_vertex_array(Some(vao));
        gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
        let bytes = std::slice::from_raw_parts(data.as_ptr() as *const u8, std::mem::size_of_val(data));
        gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, bytes, glow::STATIC_DRAW);
        let mut off = 0;
        for (i, c) in comps.iter().enumerate() {
            gl.enable_vertex_attrib_array(i as u32);
            gl.vertex_attrib_pointer_f32(i as u32, *c, glow::FLOAT, false, stride * 4, off * 4);
            off += c;
        }
        gl.bind_vertex_array(None);
        gl.bind_buffer(glow::ARRAY_BUFFER, None);
        Some(Gpu { vao, vbo, count: data.len() as i32 / stride })
    }
}

impl Renderer {
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        unsafe {
            Ok(Renderer {
                mesh_prog: program(gl, MESH_VS, MESH_FS, &["a_pos", "a_nrm", "a_col"])?,
                line_prog: program(gl, LINE_VS, LINE_FS, &["a_pos", "a_col"])?,
                mesh: None,
                lines: None,
                overlay: None,
                pending_mesh: None,
                pending_lines: None,
                pending_overlay: None,
                sim: HashMap::new(),
                pending_sim: Vec::new(),
                clear_sim: false,
                tool: None,
                pending_tool: None,
            })
        }
    }

    /// Triangles: per vertex pos(3) normal(3) colour(3).
    pub fn set_mesh(&mut self, v: Vec<f32>) {
        self.pending_mesh = Some(v);
    }
    /// Line segments (depth-tested): per vertex pos(3) colour(3).
    pub fn set_lines(&mut self, v: Vec<f32>) {
        self.pending_lines = Some(v);
    }
    /// Line segments drawn on top of everything.
    pub fn set_overlay(&mut self, v: Vec<f32>) {
        self.pending_overlay = Some(v);
    }

    /// Replace one simulated-stock chunk's triangles (mesh format).
    pub fn set_sim_chunk(&mut self, id: usize, v: Vec<f32>) {
        self.pending_sim.push((id, v));
    }
    /// Drop every simulated-stock chunk.
    pub fn clear_sim(&mut self) {
        self.pending_sim.clear();
        self.clear_sim = true;
    }
    /// The simulated tool's triangles (mesh format); empty hides it.
    pub fn set_tool(&mut self, v: Vec<f32>) {
        self.pending_tool = Some(v);
    }

    pub fn paint(&mut self, gl: &glow::Context, p: PaintParams) {
        unsafe {
            if self.clear_sim {
                self.clear_sim = false;
                for (_, g) in self.sim.drain() {
                    gl.delete_vertex_array(g.vao);
                    gl.delete_buffer(g.vbo);
                }
            }
            for (id, v) in std::mem::take(&mut self.pending_sim) {
                let old = self.sim.remove(&id);
                if let Some(g) = upload(gl, old, &v, &[3, 3, 3]) {
                    self.sim.insert(id, g);
                }
            }
            if let Some(v) = self.pending_tool.take() {
                self.tool = upload(gl, self.tool.take(), &v, &[3, 3, 3]);
            }
            if let Some(v) = self.pending_mesh.take() {
                self.mesh = upload(gl, self.mesh.take(), &v, &[3, 3, 3]);
            }
            if let Some(v) = self.pending_lines.take() {
                self.lines = upload(gl, self.lines.take(), &v, &[3, 3]);
            }
            if let Some(v) = self.pending_overlay.take() {
                self.overlay = upload(gl, self.overlay.take(), &v, &[3, 3]);
            }
            gl.clear_color(p.background[0], p.background[1], p.background[2], 1.0);
            gl.clear_depth_f32(1.0);
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_func(glow::LEQUAL);
            gl.depth_mask(true);
            gl.disable(glow::BLEND);
            gl.disable(glow::CULL_FACE);

            let meshes: Vec<&Gpu> = self
                .mesh
                .iter()
                .filter(|_| p.show_mesh)
                .chain(self.sim.values())
                .chain(self.tool.iter())
                .collect();
            if !meshes.is_empty() {
                gl.use_program(Some(self.mesh_prog));
                gl.uniform_matrix_4_f32_slice(gl.get_uniform_location(self.mesh_prog, "u_mvp").as_ref(), false, &p.mvp.to_cols_array());
                gl.uniform_matrix_4_f32_slice(gl.get_uniform_location(self.mesh_prog, "u_model").as_ref(), false, &p.model.to_cols_array());
                gl.uniform_3_f32(gl.get_uniform_location(self.mesh_prog, "u_light").as_ref(), p.light.x, p.light.y, p.light.z);
                // Push the surface back a little so toolpaths lying on it stay visible.
                gl.enable(glow::POLYGON_OFFSET_FILL);
                gl.polygon_offset(1.5, 2.0);
                for m in meshes {
                    gl.bind_vertex_array(Some(m.vao));
                    gl.draw_arrays(glow::TRIANGLES, 0, m.count);
                }
                gl.disable(glow::POLYGON_OFFSET_FILL);
            }
            gl.use_program(Some(self.line_prog));
            gl.uniform_matrix_4_f32_slice(gl.get_uniform_location(self.line_prog, "u_mvp").as_ref(), false, &p.mvp.to_cols_array());
            if let Some(l) = &self.lines {
                if p.lines_on_top {
                    gl.disable(glow::DEPTH_TEST);
                }
                gl.bind_vertex_array(Some(l.vao));
                gl.draw_arrays(glow::LINES, 0, l.count);
                gl.enable(glow::DEPTH_TEST);
            }
            if let Some(o) = &self.overlay {
                gl.disable(glow::DEPTH_TEST);
                gl.bind_vertex_array(Some(o.vao));
                gl.draw_arrays(glow::LINES, 0, o.count);
            }
            gl.bind_vertex_array(None);
            gl.use_program(None);
            gl.disable(glow::DEPTH_TEST);
            gl.enable(glow::BLEND);
        }
    }

    pub fn destroy(&mut self, gl: &glow::Context) {
        unsafe {
            let sim: Vec<Gpu> = self.sim.drain().map(|(_, g)| g).collect();
            for g in [self.mesh.take(), self.lines.take(), self.overlay.take(), self.tool.take()].into_iter().flatten().chain(sim) {
                gl.delete_vertex_array(g.vao);
                gl.delete_buffer(g.vbo);
            }
            gl.delete_program(self.mesh_prog);
            gl.delete_program(self.line_prog);
        }
    }
}

/// Helpers to build vertex data.
pub fn push_line(v: &mut Vec<f32>, a: Vec3, b: Vec3, c: [f32; 3]) {
    v.extend_from_slice(&[a.x, a.y, a.z, c[0], c[1], c[2], b.x, b.y, b.z, c[0], c[1], c[2]]);
}

pub fn push_box(v: &mut Vec<f32>, lo: Vec3, hi: Vec3, c: [f32; 3]) {
    let p = |i: usize| Vec3::new(if i & 1 == 0 { lo.x } else { hi.x }, if i & 2 == 0 { lo.y } else { hi.y }, if i & 4 == 0 { lo.z } else { hi.z });
    for (a, b) in [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)] {
        push_line(v, p(a), p(b), c);
    }
}
