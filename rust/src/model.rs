//! Geometry to draw: robot links, tool, mapped objects, floor, and the orbit camera. No OpenGL here.
use crate::common::INCH;
use crate::kinematics::{SPIKES_IN, world_origin, world_to_base};
use crate::objects::Object;
use nalgebra::{Matrix4, Vector3};

type V3 = Vector3<f64>;

/// Position, normal, colour (0..1).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub nrm: [f32; 3],
    pub col: [f32; 3],
}

const YELLOW: [u8; 3] = [0xf5, 0xc9, 0x00];
const METAL: [u8; 3] = [0xae, 0xb4, 0xb7];
const TIP: [u8; 3] = [0xd9, 0xd2, 0xb0];
const RED: [u8; 3] = [0xb8, 0x32, 0x32];
const SEG: usize = 24;

static LINKS: [&[u8]; 7] = [
    include_bytes!("../../robot_files/meshes/link0_base.ply"),
    include_bytes!("../../robot_files/meshes/link1.ply"),
    include_bytes!("../../robot_files/meshes/link2.ply"),
    include_bytes!("../../robot_files/meshes/link3.ply"),
    include_bytes!("../../robot_files/meshes/link4.ply"),
    include_bytes!("../../robot_files/meshes/link5.ply"),
    include_bytes!("../../robot_files/meshes/link6.ply"),
];

/// Triangles for each joint frame (0 = base .. 6 = flange), in that frame's coordinates.
pub fn robot_parts() -> [Vec<Vertex>; 7] {
    let mut parts = LINKS.map(|b| parse_ply(b).expect("bundled meshes are valid"));
    cylinder(&mut parts[0], V3::new(0.0, 0.0, 0.002), V3::new(0.0, 0.0, 0.012), 0.028, 0.028, RED);
    tool(&mut parts[6]);
    parts
}

/// Binary little-endian PLY with float xyz + uchar rgb vertices and triangle faces; millimetres.
fn parse_ply(b: &[u8]) -> Option<Vec<Vertex>> {
    let marker = b"end_header\n";
    let start = b.windows(marker.len()).position(|w| w == marker)? + marker.len();
    let header = std::str::from_utf8(&b[..start]).ok()?;
    let count = |name: &str| header.lines().find_map(|l| l.strip_prefix(name)?.trim().parse::<usize>().ok());
    let (nv, nf) = (count("element vertex ")?, count("element face ")?);
    if !header.contains("format binary_little_endian 1.0") {
        return None;
    }
    let (verts, faces) = b[start..].split_at_checked(nv * 15)?;
    let vertex = |i: usize| {
        let v = verts.get(i * 15..i * 15 + 15)?;
        let f = |k: usize| f32::from_le_bytes(v[k * 4..k * 4 + 4].try_into().unwrap()) as f64 * 0.001;
        Some((V3::new(f(0), f(1), f(2)), [v[12], v[13], v[14]]))
    };
    let mut out = Vec::with_capacity(nf * 3);
    for face in faces.get(..nf * 13)?.chunks_exact(13) {
        if face[0] != 3 {
            return None;
        }
        let i = |k: usize| u32::from_le_bytes(face[1 + k * 4..5 + k * 4].try_into().unwrap()) as usize;
        let (a, b, c) = (vertex(i(0))?, vertex(i(1))?, vertex(i(2))?);
        triangle(&mut out, [a.0, b.0, c.0], a.1);
    }
    Some(out)
}

fn triangle(out: &mut Vec<Vertex>, p: [V3; 3], col: [u8; 3]) {
    let n = (p[1] - p[0]).cross(&(p[2] - p[0])).try_normalize(1e-15).unwrap_or_else(V3::z);
    let col = col.map(|c| c as f32 / 255.0);
    let f = |v: V3| [v.x as f32, v.y as f32, v.z as f32];
    out.extend(p.map(|p| Vertex { pos: f(p), nrm: f(n), col }));
}

fn quad(out: &mut Vec<Vertex>, p: [V3; 4], col: [u8; 3]) {
    triangle(out, [p[0], p[1], p[2]], col);
    triangle(out, [p[0], p[2], p[3]], col);
}

/// Box between two rectangles given by their corners in the same order.
fn prism(out: &mut Vec<Vertex>, a: [V3; 4], b: [V3; 4], col: [u8; 3]) {
    quad(out, a, col);
    quad(out, b, col);
    for i in 0..4 {
        let j = (i + 1) % 4;
        quad(out, [a[i], a[j], b[j], b[i]], col);
    }
}

fn ring(center: V3, axis: V3, r: f64) -> [V3; SEG] {
    let helper = if axis.z.abs() < 0.92 { V3::z() } else { V3::y() };
    let side = axis.cross(&helper).normalize();
    let up = side.cross(&axis);
    std::array::from_fn(|i| {
        let (s, c) = (i as f64 / SEG as f64 * std::f64::consts::TAU).sin_cos();
        center + (side * c + up * s) * r
    })
}

fn cylinder(out: &mut Vec<Vertex>, p1: V3, p2: V3, r1: f64, r2: f64, col: [u8; 3]) {
    let axis = (p2 - p1).normalize();
    let (a, b) = (ring(p1, axis, r1), ring(p2, axis, r2));
    for i in 0..SEG {
        let j = (i + 1) % SEG;
        quad(out, [a[i], a[j], b[j], b[i]], col);
        triangle(out, [p1, a[i], a[j]], col);
        triangle(out, [p2, b[i], b[j]], col);
    }
}

/// Plate with three spikes, in the flange frame: spikes along Z, the row along X.
fn tool(out: &mut Vec<Vertex>) {
    let rect = |x: f64, z: f64, w: f64, h: f64| {
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(a, b)| V3::new(x + a * w / 2.0, b * h / 2.0, z))
    };
    prism(out, rect(0.0, -0.012, 0.24, 0.05), rect(0.0, 0.016, 0.24, 0.05), YELLOW);
    for (length, offset) in SPIKES_IN {
        let (end, x) = (length * INCH, offset * INCH);
        let at = |z: f64| V3::new(x, 0.0, z);
        let sleeve = 0.016 + 0.095f64.min(end - 0.025);
        prism(out, rect(x, 0.016, 0.028, 0.036), rect(x, sleeve, 0.022, 0.028), YELLOW);
        cylinder(out, at(sleeve), at(end - 0.055), 0.0043, 0.0036, METAL);
        cylinder(out, at(end - 0.055), at(end), 0.0036, 0.0015, TIP);
    }
}

/// Mapped object in the base frame. Draws nothing while its points do not form a shape.
pub fn object_mesh(o: &Object, selected: bool, out: &mut Vec<Vertex>) {
    if o.size().is_none() {
        return;
    }
    let p: Vec<V3> = o.points().iter().map(|p| world_to_base(*p)).collect();
    let u = p[1] - p[0];
    match o {
        Object::Plate { thickness, .. } => {
            let dir = u.normalize();
            let w = p[2] - p[0];
            let w = w - dir * w.dot(&dir);
            let n = dir.cross(&w).normalize();
            let down = if n.z < 0.0 { n } else { -n } * (thickness * INCH);
            let top = [p[0], p[0] + u, p[0] + u + w, p[0] + w];
            prism(out, top, top.map(|v| v + down), if selected { [150, 160, 175] } else { [118, 126, 138] });
        }
        Object::Pipe { outer, inner, .. } => {
            let dir = u.normalize();
            let up = (V3::z() - dir * dir.z).try_normalize(1e-6).unwrap_or_else(V3::x);
            let (ro, ri) = (outer * INCH / 2.0, (inner * INCH / 2.0).min(outer * INCH / 2.0 - 1e-4));
            let (a, b) = (p[0] - up * ro, p[1] - up * ro);
            let col = if selected { [190, 175, 150] } else { [150, 138, 120] };
            if ri <= 0.0 {
                return cylinder(out, a, b, ro, ro, col);
            }
            let (ao, bo, ai, bi) = (ring(a, dir, ro), ring(b, dir, ro), ring(a, dir, ri), ring(b, dir, ri));
            for i in 0..SEG {
                let j = (i + 1) % SEG;
                quad(out, [ao[i], ao[j], bo[j], bo[i]], col);
                quad(out, [ai[j], ai[i], bi[i], bi[j]], col);
                quad(out, [ao[i], ai[i], ai[j], ao[j]], col);
                quad(out, [bo[i], bo[j], bi[j], bi[i]], col);
            }
        }
    }
}

/// Ground grid as pairs of line ends.
pub fn floor_lines() -> Vec<Vertex> {
    let (extent, n) = (6.0f32, 12);
    let mut out = Vec::new();
    for i in -n..=n {
        let s = i as f32 * 0.5;
        let col = if i % 2 == 0 { [46, 52, 66] } else { [29, 33, 41] }.map(|c: u8| c as f32 / 255.0);
        for pos in [[s, -extent, 0.0], [s, extent, 0.0], [-extent, s, 0.0], [extent, s, 0.0]] {
            out.push(Vertex { pos, nrm: [0.0, 0.0, 1.0], col });
        }
    }
    out
}

pub const AXIS_COLORS: [[u8; 3]; 3] = [[235, 90, 90], [90, 205, 120], [100, 160, 255]];

/// Axes at the robot base and at the panel's WORLD origin.
pub fn axis_lines() -> Vec<Vertex> {
    let mut out = Vec::new();
    for (origin, len) in [(V3::zeros(), 0.55), (world_origin(), 0.30)] {
        for k in 0..3 {
            let mut end = origin;
            end[k] += len;
            let col = AXIS_COLORS[k].map(|c| c as f32 / 255.0);
            for p in [origin, end] {
                out.push(Vertex { pos: [p.x as f32, p.y as f32, p.z as f32], nrm: [0.0, 0.0, 1.0], col });
            }
        }
    }
    out
}

// ------------------------------------------------------------------ camera

#[derive(Clone, Debug)]
pub struct Camera {
    pub azim: f64,
    pub elev: f64,
    pub dist: f64,
    pub target: V3,
}

impl Default for Camera {
    fn default() -> Self {
        Self { azim: -58.0, elev: 18.0, dist: 6.0, target: V3::new(0.75, 0.0, 1.15) }
    }
}

const FOV_DEG: f64 = 38.0;

impl Camera {
    pub const PRESETS: [(&str, f64, f64); 4] =
        [("Iso", -52.0, 22.0), ("Front", -90.0, 6.0), ("Side", 0.0, 6.0), ("Top", -90.0, 88.0)];

    pub fn orbit(&mut self, dx: f64, dy: f64) {
        self.azim -= dx * 0.4;
        self.elev = (self.elev + dy * 0.4).clamp(-8.0, 89.0);
    }
    pub fn pan(&mut self, dx: f64, dy: f64, height: f64) {
        let v = self.view(1.0, height);
        let k = 2.0 * self.dist * (FOV_DEG.to_radians() / 2.0).tan() / height.max(1.0);
        self.target += v.up * (dy * k) - v.right * (dx * k);
    }
    pub fn zoom(&mut self, notches: f64) {
        self.dist = (self.dist * 0.88f64.powf(notches)).clamp(1.2, 30.0);
    }

    pub fn view(&self, w: f64, h: f64) -> View {
        let (sa, ca) = self.azim.to_radians().sin_cos();
        let (se, ce) = self.elev.to_radians().sin_cos();
        let forward = -V3::new(ce * ca, ce * sa, se);
        let right = forward.cross(&V3::z()).normalize();
        View { eye: self.target - forward * self.dist, forward, right, up: right.cross(&forward), w, h }
    }
}

/// Camera for one picture of `w` × `h`.
#[derive(Clone, Debug)]
pub struct View {
    pub eye: V3,
    forward: V3,
    right: V3,
    up: V3,
    w: f64,
    h: f64,
}

impl View {
    /// Pixel position, or `None` behind the camera.
    pub fn project(&self, p: &V3) -> Option<[f32; 2]> {
        let c = p - self.eye;
        let depth = c.dot(&self.forward);
        let f = self.h / 2.0 / (FOV_DEG.to_radians() / 2.0).tan() / depth;
        (depth > 0.12)
            .then(|| [(self.w / 2.0 + c.dot(&self.right) * f) as f32, (self.h / 2.0 - c.dot(&self.up) * f) as f32])
    }

    pub fn light(&self) -> V3 {
        (self.up * 0.65 - self.forward * 0.65 - self.right * 0.40).normalize()
    }

    pub fn mvp(&self) -> Matrix4<f64> {
        let (r, u, f, e) = (self.right, self.up, self.forward, self.eye);
        #[rustfmt::skip]
        let view = Matrix4::new(
            r.x, r.y, r.z, -r.dot(&e),
            u.x, u.y, u.z, -u.dot(&e),
            -f.x, -f.y, -f.z, f.dot(&e),
            0.0, 0.0, 0.0, 1.0,
        );
        Matrix4::new_perspective(self.w / self.h, FOV_DEG.to_radians(), 0.1, 80.0) * view
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundled_meshes_load() {
        let parts = robot_parts();
        assert!(parts[1].len() >= 6156 * 3);
        assert!(parts.iter().flatten().all(|v| v.pos.iter().all(|c| c.abs() < 3.0)));
    }

    #[test]
    fn overlay_projection_agrees_with_opengl() {
        let v = Camera::default().view(800.0, 600.0);
        for p in [V3::new(0.5, 0.3, 1.0), V3::new(1.5, -0.8, 0.2)] {
            let px = v.project(&p).unwrap();
            let c = v.mvp() * p.push(1.0);
            let gl = [(c.x / c.w + 1.0) * 400.0, (1.0 - c.y / c.w) * 300.0];
            assert!((px[0] as f64 - gl[0]).abs() < 1e-2 && (px[1] as f64 - gl[1]).abs() < 1e-2);
        }
    }
}
