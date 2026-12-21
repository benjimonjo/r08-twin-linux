//! Geometry to draw: robot links, tool, mapped objects, floor, and the orbit camera. No OpenGL here.
use crate::common::INCH;
use crate::kinematics::{Fk, SPIKES_IN, TOOL_TURN_DEG, world_to_base};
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

/// The robot's paint, taken from pictures of the stream.
const YELLOW: [u8; 3] = [0xde, 0xba, 0x18];
/// What the mesh files have in its place.
const MESH_YELLOW: [u8; 3] = [0xff, 0xff, 0x00];
const STEEL: [u8; 3] = [0xa8, 0xa0, 0x8e];
const RED: [u8; 3] = [0xb8, 0x32, 0x32];
/// The faceplate's colour in the robot file.
const FACEPLATE: [u8; 3] = [29, 29, 29];
const SEG: usize = 24;

/// Joint frames, then the cylinder that balances the upper arm's weight, and its rod.
pub const PARTS: usize = 9;

static MESHES: [&[u8]; PARTS] = [
    include_bytes!("../../robot_files/meshes/link0_base.ply"),
    include_bytes!("../../robot_files/meshes/link1.ply"),
    include_bytes!("../../robot_files/meshes/link2.ply"),
    include_bytes!("../../robot_files/meshes/link3.ply"),
    include_bytes!("../../robot_files/meshes/link4.ply"),
    include_bytes!("../../robot_files/meshes/link5.ply"),
    include_bytes!("../../robot_files/meshes/link6.ply"),
    include_bytes!("../../robot_files/meshes/balancer_cylinder.ply"),
    include_bytes!("../../robot_files/meshes/balancer_rod.ply"),
];

/// Decals and covers with the number of their part, made by `assets/robot/make.py` from photos of the robot.
static EXTRAS: [(usize, &[u8]); 2] =
    [(2, include_bytes!("../../assets/robot/link2.ply")), (3, include_bytes!("../../assets/robot/link3.ply"))];

/// The pins that the balancing cylinder and its rod turn on: behind joint 2 in frame 1, and on the upper arm in frame 2.
/// Both are measured from the meshes, and the parts' own origins are on them.
const CYLINDER_PIN: V3 = V3::new(-0.308, 0.0, 0.0);
const ROD_PIN: V3 = V3::new(-0.0038, -0.215, 0.0);

/// Where the parts from [`robot_parts`] are: 0 = base .. 6 = flange, then the balancing cylinder and its rod.
pub fn part_frames(fk: &Fk) -> [Matrix4<f64>; PARTS] {
    let f = &fk.frames;
    let turntable = f[1].try_inverse().expect("a frame can be inverted");
    let pin = (turntable * f[2] * ROD_PIN.push(1.0)).xyz();
    // Both lie along the line between the pins, which are parallel to Y.
    let x = V3::new(pin.x - CYLINDER_PIN.x, 0.0, pin.z - CYLINDER_PIN.z).normalize();
    let along = |at: V3| {
        let columns = [x.push(0.0), V3::y().push(0.0), x.cross(&V3::y()).push(0.0), V3::new(at.x, 0.0, at.z).push(1.0)];
        f[1] * Matrix4::from_columns(&columns)
    };
    [f[0], f[1], f[2], f[3], f[4], f[5], f[6], along(CYLINDER_PIN), along(pin)]
}

/// Triangles of each part, in the coordinates of its frame from [`part_frames`].
pub fn robot_parts() -> [Vec<Vertex>; PARTS] {
    let mut parts = MESHES.map(|b| parse_ply(b, false).expect("bundled meshes are valid"));
    cylinder(&mut parts[0], V3::new(0.0, 0.0, 0.002), V3::new(0.0, 0.0, 0.012), 0.028, 0.028, RED);
    for (part, extra) in EXTRAS {
        parts[part].extend(parse_ply(extra, true).expect("bundled meshes are valid"));
    }
    // The robot file leaves 10 mm of air between the wrist and the faceplate, which turns inside the ring at the
    // wrist's end: fill it with the faceplate's hub. The flange face, and so the tool, stays where it is.
    cylinder(&mut parts[6], V3::new(0.0, 0.0, -0.042), V3::new(0.0, 0.0, -0.030), 0.080, 0.080, FACEPLATE);
    tool(&mut parts[6]);
    parts
}

/// The robot's castings, base to flange, as the robot file has them: without covers, decals, tool and balancer. Corners of
/// their triangles in the coordinates of each one's frame from [`part_frames`].
pub fn castings() -> Vec<Vec<V3>> {
    let part = |b| parse_ply(b, false).expect("bundled meshes are valid");
    let corner = |v: &Vertex| V3::from(v.pos.map(f64::from));
    MESHES[..7].iter().map(|b| part(b).iter().map(corner).collect()).collect()
}

/// Binary little-endian PLY with float xyz + uchar rgb vertices and triangle faces; millimetres.
/// `smooth` shades faces that share a corner as one surface.
fn parse_ply(b: &[u8], smooth: bool) -> Option<Vec<Vertex>> {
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
        let col = [v[12], v[13], v[14]];
        Some((V3::new(f(0), f(1), f(2)), if col == MESH_YELLOW { YELLOW } else { col }))
    };
    let mut out = Vec::with_capacity(nf * 3);
    let mut corners = Vec::with_capacity(if smooth { nf * 3 } else { 0 });
    let mut normals = vec![V3::zeros(); if smooth { nv } else { 0 }];
    for face in faces.get(..nf * 13)?.chunks_exact(13) {
        if face[0] != 3 {
            return None;
        }
        let i = |k: usize| u32::from_le_bytes(face[1 + k * 4..5 + k * 4].try_into().unwrap()) as usize;
        let (a, b, c) = (vertex(i(0))?, vertex(i(1))?, vertex(i(2))?);
        triangle(&mut out, [a.0, b.0, c.0], a.1);
        if smooth {
            for k in 0..3 {
                normals[i(k)] += (b.0 - a.0).cross(&(c.0 - a.0));
                corners.push(i(k));
            }
        }
    }
    for (v, i) in out.iter_mut().zip(corners) {
        if let Some(n) = normals[i].try_normalize(1e-15) {
            v.nrm = [n.x as f32, n.y as f32, n.z as f32];
        }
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

/// A bar along Z from the plate to `end`, where it tapers to a point of about `tip` metres.
/// `size` is half its width along the row and half its depth.
fn bar(out: &mut Vec<Vertex>, y: f64, start: f64, end: f64, size: [f64; 2], tip: f64) {
    const SIDES: usize = 28;
    const TAPER: f64 = 0.05;
    const ROWS: usize = 8;
    // `left` is how much of the pointed part is still to come.
    let section = |z: f64, left: f64| -> [V3; SIDES] {
        let point = left.powf(0.8);
        std::array::from_fn(|i| {
            let (s, c) = ((i as f64 + 0.5) / SIDES as f64 * std::f64::consts::TAU).sin_cos();
            // Between a circle and a square.
            let square = 1.0 / (c.powi(4) + s.powi(4)).powf(0.25);
            let r = size.map(|half| tip + (half - tip) * point);
            V3::new(-s * square * r[1], y + c * square * r[0], z)
        })
    };
    let mut above = section(start, 1.0);
    for row in 0..=ROWS {
        let left = 1.0 - row as f64 / ROWS as f64;
        let below = section(end - TAPER * left, left);
        for i in 0..SIDES {
            let j = (i + 1) % SIDES;
            quad(out, [above[i], above[j], below[j], below[i]], YELLOW);
        }
        above = below;
    }
    let point = V3::new(0.0, y, end);
    for i in 0..SIDES {
        triangle(out, [point, above[i], above[(i + 1) % SIDES]], YELLOW);
    }
}

/// Round steel plate with three spikes close together, in the flange frame: spikes along Z, the row along the tool's
/// Y, which is the flange's turned by [`TOOL_TURN_DEG`] about Z.
fn tool(out: &mut Vec<Vertex>) {
    const PLATE: f64 = 0.016;
    let mut t = Vec::new();
    cylinder(&mut t, V3::zeros(), V3::new(0.0, 0.0, PLATE), 0.132, 0.132, STEEL);
    for (length, offset) in SPIKES_IN {
        bar(&mut t, offset * INCH, PLATE, length * INCH, [0.0165, 0.016], 0.0015);
    }
    // Thinner pieces fill the gaps between them for most of the short spike's length.
    let half = SPIKES_IN[0].1 / 2.0;
    for (offset, length) in [(half, 5.4), (-half, 6.5)] {
        bar(&mut t, offset * INCH, PLATE, length * INCH, [0.007, 0.0115], 0.003);
    }
    let (s, c) = (TOOL_TURN_DEG.to_radians().sin() as f32, TOOL_TURN_DEG.to_radians().cos() as f32);
    let turn = |[x, y, z]: [f32; 3]| [c * x - s * y, s * x + c * y, z];
    out.extend(t.into_iter().map(|v| Vertex { pos: turn(v.pos), nrm: turn(v.nrm), col: v.col }));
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

/// The steel plate the robot is bolted to, its top at the base's underside, in the base frame.
pub fn steel_plate() -> Vec<Vertex> {
    let top = crate::camera::plate::corners();
    let mut out = Vec::new();
    prism(&mut out, top, top.map(|v| v - V3::z() * INCH), [122, 112, 96]);
    out
}

/// How high the ground round the plate is, in the base frame (m): at the plate's underside.
pub const GROUND: f64 = -INCH;

/// The ground a camera's picture is laid on: as far as the grid goes.
pub fn ground() -> Vec<Vertex> {
    let (e, z) = (6.0, GROUND as f32);
    [[-e, -e], [e, -e], [e, e], [e, e], [-e, e], [-e, -e]]
        .map(|[x, y]| Vertex { pos: [x, y, z], nrm: [0.0, 0.0, 1.0], col: [0.0; 3] })
        .to_vec()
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

/// Length of each axis drawn at the spike's tip, metres.
pub const AXIS_LENGTH: f64 = 0.25;
pub const AXIS_COLORS: [[u8; 3]; 3] = [[235, 90, 90], [90, 205, 120], [100, 160, 255]];

/// The panel's X, Y and Z, from the origin: drawn at the spike's tip, they show which way each jogs it. The WORLD
/// frame is parallel to the base frame.
pub fn axis_lines() -> Vec<Vertex> {
    let mut out = Vec::new();
    for k in 0..3 {
        let mut end = V3::zeros();
        end[k] = AXIS_LENGTH;
        let col = AXIS_COLORS[k].map(|c| c as f32 / 255.0);
        for p in [V3::zeros(), end] {
            out.push(Vertex { pos: [p.x as f32, p.y as f32, p.z as f32], nrm: [0.0, 0.0, 1.0], col });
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
        View {
            eye: self.target - forward * self.dist,
            forward,
            right,
            up: right.cross(&forward),
            fov: FOV_DEG.to_radians(),
            w,
            h,
            stretch: 1.0,
        }
    }
}

/// Camera for one picture of `w` × `h`.
#[derive(Clone, Debug)]
pub struct View {
    pub eye: V3,
    forward: V3,
    right: V3,
    up: V3,
    /// How much it sees from top to bottom (radians).
    fov: f64,
    w: f64,
    h: f64,
    /// How much wider it shows things than they are: 1, but for the stream's own stretched picture.
    stretch: f64,
}

impl View {
    /// From a real camera: where it is, which way its picture's right, up and middle point, and how much it sees.
    pub fn looking(eye: V3, right: V3, up: V3, forward: V3, fov: f64, w: f64, h: f64) -> Self {
        Self { eye, forward, right, up, fov, w, h, stretch: 1.0 }
    }

    /// The same view, shown `by` times as wide as it is.
    pub fn stretched(self, by: f64) -> Self {
        Self { stretch: by, ..self }
    }

    /// Pixel position, or `None` behind the camera.
    pub fn project(&self, p: &V3) -> Option<[f32; 2]> {
        let c = p - self.eye;
        let depth = c.dot(&self.forward);
        let f = self.h / 2.0 / (self.fov / 2.0).tan() / depth;
        (depth > 0.12).then(|| {
            [(self.w / 2.0 + c.dot(&self.right) * f * self.stretch) as f32, (self.h / 2.0 - c.dot(&self.up) * f) as f32]
        })
    }

    /// How far (m) one pixel is across, at the depth of `at`.
    pub fn metres_per_pixel(&self, at: &V3) -> f64 {
        let depth = (at - self.eye).dot(&self.forward).max(0.12);
        depth * 2.0 * (self.fov / 2.0).tan() / self.h
    }

    /// The line of sight through pixel (`x`, `y`): from the eye, which way.
    pub fn ray(&self, x: f64, y: f64) -> (V3, V3) {
        let f = self.h / 2.0 / (self.fov / 2.0).tan();
        let d =
            self.forward + self.right * ((x - self.w / 2.0) / f / self.stretch) + self.up * ((self.h / 2.0 - y) / f);
        (self.eye, d.normalize())
    }

    /// Where the line of sight through pixel (`x`, `y`) meets the plane through `at` square to `normal`, if in front.
    pub fn on_plane(&self, x: f64, y: f64, at: &V3, normal: &V3) -> Option<V3> {
        let (o, d) = self.ray(x, y);
        let along = d.dot(normal);
        if along.abs() < 1e-3 {
            return None;
        }
        let t = (at - o).dot(normal) / along;
        (t > 0.0).then(|| o + d * t)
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
        Matrix4::new_perspective(self.w / self.h / self.stretch, self.fov, 0.1, 80.0) * view
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pixel_looks_back_at_the_point_it_shows() {
        let view = Camera::default().view(800.0, 500.0);
        let p = V3::new(1.2, -0.4, 0.9);
        let [x, y] = view.project(&p).unwrap();
        let hit = view.on_plane(x as f64, y as f64, &p, &V3::z()).unwrap();
        assert!((hit - p).norm() < 1e-4, "{hit:?}");
    }

    #[test]
    fn bundled_meshes_load() {
        let parts = robot_parts();
        assert!(parts[1].len() >= 6156 * 3);
        assert!(parts.iter().flatten().all(|v| v.pos.iter().all(|c| c.abs() < 3.0)));
        assert!(parts.iter().flatten().all(|v| v.col != [1.0, 1.0, 0.0]), "all yellow is the robot's paint");
    }

    #[test]
    fn the_faceplate_meets_the_wrist() {
        let parts = robot_parts();
        let fk = crate::kinematics::forward(&[0.3, 0.2, -0.1, 0.5, 0.4, 0.6]);
        let at = part_frames(&fk);
        // Along the tool axis, how far out each part goes, measured from the flange face.
        let axis = fk.frames[6].fixed_view::<3, 1>(0, 2).into_owned();
        let face = fk.frames[6].fixed_view::<3, 1>(0, 3).into_owned();
        let along = |part: usize| {
            parts[part]
                .iter()
                .map(move |v| (at[part] * V3::from(v.pos.map(f64::from)).push(1.0)).xyz() - face)
                .map(move |d| d.dot(&axis))
        };
        let wrist_ends = along(5).fold(f64::MIN, f64::max);
        let plate_starts = along(6).fold(f64::MAX, f64::min);
        assert!(plate_starts <= wrist_ends, "a gap of {:.1} mm", (plate_starts - wrist_ends) * 1000.0);
        assert!(wrist_ends - plate_starts < 0.003, "it reaches no more than a little way into the wrist");
    }

    #[test]
    fn the_tool_ends_at_the_tool_tip() {
        let parts = robot_parts();
        let lowest = parts[6].iter().max_by(|a, b| a.pos[2].total_cmp(&b.pos[2])).unwrap();
        let fk = crate::kinematics::forward(&[0.0; 6]);
        let p = fk.frames[6] * V3::from(lowest.pos.map(|v| v as f64)).push(1.0);
        assert!((p.xyz() - fk.tip).norm() < 0.002);
    }

    #[test]
    fn the_balancing_rod_stays_on_its_pin_and_in_the_cylinder() {
        let (lo, hi) = crate::kinematics::joint_limits_deg();
        let ends = |part: &[Vertex]| {
            let x = part.iter().map(|v| v.pos[0] as f64);
            (x.clone().fold(f64::MAX, f64::min), x.fold(f64::MIN, f64::max))
        };
        let parts = robot_parts();
        let (cylinder, rod) = (ends(&parts[7]), ends(&parts[8]));
        for j2 in lo[1] as i32..=hi[1] as i32 {
            let fk = crate::kinematics::forward(&[0.7, (j2 as f64).to_radians(), 0.3, 0.0, 0.0, 0.0]);
            let at = part_frames(&fk);
            let on_arm = fk.frames[2] * ROD_PIN.push(1.0);
            let eye = at[8] * V3::zeros().push(1.0);
            let off = eye - on_arm;
            assert!(off.norm() < 1e-9, "J2 {j2}: {off}");
            assert!((at[7].fixed_view::<3, 3>(0, 0).determinant() - 1.0).abs() < 1e-9);
            let seen = at[7].try_inverse().unwrap() * eye;
            assert!(seen.y.abs() < 1e-9 && seen.z.abs() < 1e-9, "the rod is not in line at J2 {j2}");
            let tip = seen.x + rod.0;
            assert!(
                tip > cylinder.0 && tip < cylinder.1,
                "J2 {j2}: the rod ends at {tip}, the cylinder is {cylinder:?}"
            );
        }
    }

    #[test]
    fn overlay_projection_agrees_with_opengl() {
        for (v, p) in [1.0, 4.0 / 3.0].into_iter().flat_map(|by| {
            let v = Camera::default().view(800.0, 600.0).stretched(by);
            [V3::new(0.5, 0.3, 1.0), V3::new(1.5, -0.8, 0.2)].map(|p| (v.clone(), p))
        }) {
            let px = v.project(&p).unwrap();
            let c = v.mvp() * p.push(1.0);
            let gl = [(c.x / c.w + 1.0) * 400.0, (1.0 - c.y / c.w) * 300.0];
            assert!((px[0] as f64 - gl[0]).abs() < 1e-2 && (px[1] as f64 - gl[1]).abs() < 1e-2);
        }
    }
}
