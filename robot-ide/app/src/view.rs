//! 3D view: geometry is rebuilt every frame in world coordinates (mm) and drawn with one shader.
use eframe::egui::{self, Color32, Pos2, Rect};
use eframe::egui_glow::{self, glow};
use glow::HasContext as _;
use robot_core::kin::{Joints, RobotCfg};
use robot_core::world::Item;
use std::sync::Arc;

pub type V3 = [f32; 3];
fn add(a: V3, b: V3) -> V3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
fn sub(a: V3, b: V3) -> V3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn mul(a: V3, k: f32) -> V3 { a.map(|x| x * k) }
fn dot(a: V3, b: V3) -> f32 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: V3, b: V3) -> V3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn norm(a: V3) -> V3 { let l = dot(a, a).sqrt(); if l < 1e-9 { [0.0, 0.0, 1.0] } else { mul(a, 1.0 / l) } }
pub fn f3(p: [f64; 3]) -> V3 { p.map(|x| x as f32) }

#[derive(Default)]
pub struct Scene { tris: Vec<f32>, ghost: Vec<f32>, lines: Vec<f32>, alpha: bool }

fn rgba(c: Color32) -> [f32; 4] { [c.r(), c.g(), c.b(), c.a()].map(|x| x as f32 / 255.0) }

impl Scene {
    fn vert(v: &mut Vec<f32>, p: V3, n: V3, c: [f32; 4]) { v.extend(p); v.extend(n); v.extend(c); }
    fn tri(&mut self, p: [V3; 3], n: [V3; 3], c: Color32) {
        let mut col = rgba(c);
        if self.alpha { col[3] = 0.3; }
        let v = if self.alpha { &mut self.ghost } else { &mut self.tris };
        for i in 0..3 { Self::vert(v, p[i], n[i], col); }
    }
    pub fn line(&mut self, a: V3, b: V3, c: Color32) {
        for p in [a, b] { Self::vert(&mut self.lines, p, [0.0; 3], rgba(c)); }
    }
    /// Box with half extents along three axes.
    fn brick(&mut self, c: V3, ax: [V3; 3], h: V3, col: Color32) {
        for i in 0..3 {
            for s in [-1.0, 1.0] {
                let n = mul(ax[i], s);
                let (u, v) = (mul(ax[(i + 1) % 3], h[(i + 1) % 3]), mul(ax[(i + 2) % 3], h[(i + 2) % 3]));
                let m = add(c, mul(n, h[i]));
                let p = [sub(sub(m, u), v), sub(add(m, u), v), add(add(m, u), v), add(sub(m, u), v)];
                self.tri([p[0], p[1], p[2]], [n; 3], col);
                self.tri([p[0], p[2], p[3]], [n; 3], col);
            }
        }
    }
    fn cone(&mut self, a: V3, b: V3, ra: f32, rb: f32, col: Color32) {
        let d = norm(sub(b, a));
        let u = norm(cross(d, if d[2].abs() > 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 0.0, 1.0] }));
        let v = cross(d, u);
        const N: usize = 28;
        let dir = |i: usize| { let (s, c) = (i as f32 / N as f32 * std::f32::consts::TAU).sin_cos(); add(mul(u, c), mul(v, s)) };
        for i in 0..N {
            let (n0, n1) = (dir(i), dir(i + 1));
            let (a0, a1, b0, b1) = (add(a, mul(n0, ra)), add(a, mul(n1, ra)), add(b, mul(n0, rb)), add(b, mul(n1, rb)));
            self.tri([a0, a1, b1], [n0, n1, n1], col);
            self.tri([a0, b1, b0], [n0, n1, n0], col);
            self.tri([a, a1, a0], [mul(d, -1.0); 3], col);
            self.tri([b, b0, b1], [d; 3], col);
        }
    }

    pub fn triad(&mut self, o: V3, ax: [V3; 3], len: f32) {
        for (a, c) in ax.into_iter().zip([Color32::from_rgb(235, 80, 80), Color32::from_rgb(90, 200, 90), Color32::from_rgb(90, 140, 255)]) {
            self.line(o, add(o, mul(a, len)), c);
        }
    }

    pub fn floor(&mut self) {
        for i in -10..=10 {
            let k = i as f32 * 50.0;
            let c = if i == 0 { Color32::from_gray(110) } else { Color32::from_gray(62) };
            self.line([k, -500.0, 0.0], [k, 500.0, 0.0], c);
            self.line([-500.0, k, 0.0], [500.0, k, 0.0], c);
        }
        self.brick([0.0, 0.0, -7.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [520.0, 520.0, 6.0], Color32::from_rgb(38, 42, 50));
        self.triad([0.0, 0.0, 1.0], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], 110.0);
    }

    pub fn item(&mut self, it: &Item, selected: bool) {
        let c = if selected { Color32::from_rgb(255, 215, 90) } else if it.part { Color32::from_rgb(70, 160, 235) } else { Color32::from_rgb(120, 126, 138) };
        self.brick(f3(it.pos), [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], it.size.map(|s| s as f32 / 2.0), c);
    }

    pub fn robot(&mut self, cfg: &RobotCfg, q: &Joints, tool: f64, ghost: bool) {
        self.alpha = ghost;
        let orange = if ghost { Color32::from_rgb(90, 220, 255) } else { Color32::from_rgb(232, 84, 28) };
        let dark = if ghost { orange } else { Color32::from_rgb(34, 35, 40) };
        let ivory = if ghost { orange } else { Color32::from_rgb(236, 230, 205) };
        let p = cfg.chain(q, tool).map(f3);
        let b = (q[0] as f32 - 90.0).to_radians();
        let side = [-b.sin(), b.cos(), 0.0];
        let l0 = p[0][2];
        self.cone([0.0; 3], [0.0, 0.0, 8.0], 70.0, 66.0, dark);
        self.cone([0.0, 0.0, 8.0], [0.0, 0.0, l0 * 0.55], 60.0, 54.0, orange);
        self.cone([0.0, 0.0, l0 * 0.55], [0.0, 0.0, l0 * 0.9], 54.0, 30.0, orange);
        for (i, w) in [(0, 34.0), (1, 29.0)] {
            let (a, c) = (p[i], p[i + 1]);
            let d = norm(sub(c, a));
            let n = cross(side, d);
            let len = dot(sub(c, a), d);
            for s in [-1.0, 1.0] {
                self.brick(add(add(a, mul(d, len / 2.0)), mul(side, s * w * 0.72)), [d, side, n], [len / 2.0, 5.0, 15.0], orange);
            }
            self.brick(add(a, mul(d, len * 0.5)), [d, side, n], [len * 0.24, w * 0.72, 13.0], orange);
            self.brick(add(a, mul(d, len * 0.8)), [d, side, n], [14.0, w * 0.55, 10.0], dark);
        }
        for (i, (rad, w)) in [(26.0, 36.0), (24.0, 32.0), (22.0, 28.0)].into_iter().enumerate() {
            let s = mul(side, w);
            self.cone(sub(p[i], s), add(p[i], s), rad, rad, orange);
            let e = mul(side, w + 3.0);
            self.cone(sub(p[i], e), add(p[i], e), 6.0, 6.0, Color32::from_gray(190));
        }
        // Gripper: rotates about its own axis with the wrist roll.
        let d = norm(sub(p[3], p[2]));
        let n = cross(side, d);
        let (s, c) = (q[4] as f32 - 90.0).to_radians().sin_cos();
        let g = add(mul(side, c), mul(n, s));
        let h = cross(g, d);
        let len = dot(sub(p[3], p[2]), d);
        let at = |x: f32, y: f32| add(add(p[2], mul(d, x)), mul(g, y));
        self.brick(at(38.0, 0.0), [d, side, n], [26.0, 21.0, 17.0], orange);
        self.cone(at(62.0, 0.0), at(72.0, 0.0), 14.0, 14.0, dark);
        self.brick(at(86.0, 0.0), [d, g, h], [16.0, 19.0, 9.0], ivory);
        let open = ((73.0 - q[5]) / 63.0).clamp(0.0, 1.0) as f32;
        for k in [-1.0, 1.0] {
            let gap = 2.0 + open * 26.0;
            let (a, m, t) = (at(92.0, k * 16.0), at(128.0, k * (16.0 + gap * 0.75)), at(len, k * gap));
            for (u, v, w) in [(a, m, 6.0), (m, t, 4.5)] {
                let e = norm(sub(v, u));
                let l = dot(sub(v, u), e);
                self.brick(add(u, mul(e, l / 2.0)), [e, h, cross(e, h)], [l / 2.0, 7.0, w], ivory);
            }
            let e = norm(sub(t, m));
            self.brick(sub(sub(t, mul(e, 20.0)), mul(g, k * 4.0)), [e, h, cross(e, h)], [20.0, 7.5, 1.5], dark);
        }
        self.alpha = false;
        if !ghost { self.triad(p[3], [g, h, d], 45.0); }
    }
}

#[derive(Clone)]
pub struct Camera { pub yaw: f32, pub pitch: f32, pub dist: f32, pub target: V3 }

impl Default for Camera {
    fn default() -> Self { Self { yaw: 0.75, pitch: 0.42, dist: 1050.0, target: [60.0, 0.0, 190.0] } }
}

impl Camera {
    fn basis(&self) -> (V3, V3, V3, V3) {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        let back = [cp * cy, cp * sy, sp];
        let right = [-sy, cy, 0.0];
        (add(self.target, mul(back, self.dist)), right, cross(back, right), back)
    }
    pub fn input(&mut self, ui: &egui::Ui, r: &egui::Response) {
        let d = r.drag_delta();
        if r.dragged_by(egui::PointerButton::Primary) {
            self.yaw -= d.x * 0.008;
            self.pitch = (self.pitch + d.y * 0.008).clamp(-0.05, 1.55);
        } else if r.dragged() {
            let (_, right, up, _) = self.basis();
            let k = self.dist * 0.0012;
            self.target = add(self.target, add(mul(right, -d.x * k), mul(up, d.y * k)));
        }
        if r.hovered() { self.dist = (self.dist * (-ui.input(|i| i.smooth_scroll_delta.y) * 0.0015).exp()).clamp(200.0, 4000.0); }
    }
    /// Column-major view-projection matrix.
    fn matrix(&self, aspect: f32) -> [f32; 16] {
        let (eye, r, u, b) = self.basis();
        let (n, f) = (10.0, 8000.0);
        let k = 1.0 / (20.0f32.to_radians()).tan();
        let row = |a: V3| [a[0], a[1], a[2], -dot(a, eye)];
        let (x, y, z) = (row(r), row(u), row(b));
        let (pa, pb) = ((f + n) / (n - f), 2.0 * f * n / (n - f));
        let mut m = [0.0; 16];
        for c in 0..4 {
            m[c * 4] = x[c] * k / aspect;
            m[c * 4 + 1] = y[c] * k;
            m[c * 4 + 2] = z[c] * pa + if c == 3 { pb } else { 0.0 };
            m[c * 4 + 3] = -z[c];
        }
        m
    }
    pub fn project(&self, p: V3, rect: Rect) -> Option<Pos2> {
        let m = self.matrix(rect.aspect_ratio());
        let v: [f32; 4] = std::array::from_fn(|i| m[i] * p[0] + m[4 + i] * p[1] + m[8 + i] * p[2] + m[12 + i]);
        (v[3] > 1.0).then(|| rect.center() + egui::vec2(v[0] / v[3] * rect.width() / 2.0, -v[1] / v[3] * rect.height() / 2.0))
    }
}

pub struct Renderer { program: glow::Program, vao: glow::VertexArray, vbo: glow::Buffer }

impl Renderer {
    pub fn new(gl: &glow::Context) -> Result<Self, String> {
        const VS: &str = "
            layout(location=0) in vec3 p; layout(location=1) in vec3 n; layout(location=2) in vec4 c;
            uniform mat4 m; out vec3 vn; out vec4 vc;
            void main(){ gl_Position = m * vec4(p, 1.0); vn = n; vc = c; }";
        const FS: &str = "
            precision mediump float; in vec3 vn; in vec4 vc; uniform vec3 eye; out vec4 o;
            void main(){
                float l = 1.0;
                if (dot(vn, vn) > 0.01) {
                    vec3 n = normalize(vn);
                    l = 0.38 + 0.5 * max(dot(n, normalize(vec3(0.4, -0.5, 0.9))), 0.0) + 0.24 * max(dot(n, eye), 0.0);
                }
                o = vec4(vc.rgb * l * vc.a, vc.a);
            }";
        // SAFETY: plain WebGL calls on the context eframe created.
        unsafe {
            let program = gl.create_program()?;
            for (kind, src) in [(glow::VERTEX_SHADER, VS), (glow::FRAGMENT_SHADER, FS)] {
                let s = gl.create_shader(kind)?;
                gl.shader_source(s, &format!("{}\n{src}", if cfg!(target_arch = "wasm32") { "#version 300 es" } else { "#version 330" }));
                gl.compile_shader(s);
                if !gl.get_shader_compile_status(s) { return Err(gl.get_shader_info_log(s)); }
                gl.attach_shader(program, s);
            }
            gl.link_program(program);
            if !gl.get_program_link_status(program) { return Err(gl.get_program_info_log(program)); }
            let (vao, vbo) = (gl.create_vertex_array()?, gl.create_buffer()?);
            gl.bind_vertex_array(Some(vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            for (i, n, off) in [(0, 3, 0), (1, 3, 12), (2, 4, 24)] {
                gl.enable_vertex_attrib_array(i);
                gl.vertex_attrib_pointer_f32(i, n, glow::FLOAT, false, 40, off);
            }
            gl.bind_vertex_array(None);
            Ok(Self { program, vao, vbo })
        }
    }

    fn paint(&self, gl: &glow::Context, s: &Scene, cam: &Camera, info: &egui::PaintCallbackInfo) {
        let vp = info.viewport_in_pixels();
        let data: Vec<u8> = [&s.tris, &s.lines, &s.ghost].into_iter().flatten().flat_map(|f| f.to_ne_bytes()).collect();
        let (t, l, g) = ((s.tris.len() / 10) as i32, (s.lines.len() / 10) as i32, (s.ghost.len() / 10) as i32);
        // SAFETY: as above; egui restores its own state after a paint callback.
        unsafe {
            gl.viewport(vp.left_px, vp.from_bottom_px, vp.width_px, vp.height_px);
            gl.enable(glow::DEPTH_TEST);
            gl.depth_mask(true);
            gl.depth_func(glow::LEQUAL);
            gl.clear(glow::DEPTH_BUFFER_BIT);
            gl.disable(glow::CULL_FACE);
            gl.enable(glow::BLEND);
            gl.blend_func(glow::ONE, glow::ONE_MINUS_SRC_ALPHA);
            gl.use_program(Some(self.program));
            let m = cam.matrix(vp.width_px as f32 / vp.height_px.max(1) as f32);
            gl.uniform_matrix_4_f32_slice(gl.get_uniform_location(self.program, "m").as_ref(), false, &m);
            let e = cam.basis().3;
            gl.uniform_3_f32(gl.get_uniform_location(self.program, "eye").as_ref(), e[0], e[1], e[2]);
            gl.bind_vertex_array(Some(self.vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            gl.buffer_data_u8_slice(glow::ARRAY_BUFFER, &data, glow::STREAM_DRAW);
            gl.draw_arrays(glow::TRIANGLES, 0, t);
            gl.draw_arrays(glow::LINES, t, l);
            gl.depth_mask(false);
            gl.draw_arrays(glow::TRIANGLES, t + l, g);
            gl.depth_mask(true);
            gl.disable(glow::DEPTH_TEST);
            gl.bind_vertex_array(None);
        }
    }

    pub fn show(self: &Arc<Self>, ui: &egui::Ui, rect: Rect, scene: Scene, cam: &Camera) {
        let (me, cam) = (self.clone(), cam.clone());
        ui.painter().add(egui::PaintCallback {
            rect,
            callback: Arc::new(egui_glow::CallbackFn::new(move |info, p| me.paint(p.gl(), &scene, &cam, &info))),
        });
    }
}
