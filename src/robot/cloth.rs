//! The sheet that lies over the back of the robot, as a small cloth simulation.
//!
//! It hangs over the turntable on the right and the balancing cylinder on the left, and collides with their real shapes and the
//! upper arm. Everything is in the turntable's frame (metres), so turning the robot does not disturb the sheet; only joint 2
//! does. The simulation stops as soon as the sheet has come to rest, and costs nothing then.
use crate::kinematics::{Fk, forward};
use crate::model::{Vertex, part_frames};
use nalgebra::{Matrix3, Matrix4, Vector3};

type V = Vector3<f32>;

/// Distance between neighbouring points of the sheet.
const GRID: f32 = 0.035;
/// The sheet while it is flat: front to back along X, right to left along Y.
const FRONT: f32 = 0.43;
const BACK: f32 = -1.02;
const RIGHT: f32 = -0.72;
const LEFT: f32 = 0.70;
/// Radius of the corners behind, which would hang down to the ground otherwise.
const CORNER: f32 = 0.40;
/// The arm stands in front on the left, so the sheet is cut out there.
const CUT: [f32; 2] = [-0.10, -0.015];

const STEP: f32 = 1.0 / 60.0;
const SUBSTEPS: usize = 10;
const GRAVITY: f32 = 9.81;
/// Share of the speed that is left after a second in the air.
const DRAG: f32 = 0.04;
const THICKNESS: f32 = 0.016;
const FRICTION: f32 = 0.7;
/// The base does not turn with the robot, so the sheet stays out of the circle that its corners reach: radius and height.
const BASE: [f32; 2] = [0.545, -0.32];
/// How easily the sheet stretches, shears, and bends over two and over four squares (m/N, with points of unit mass). It is a
/// stiff tarp, so it lies in few, wide folds.
const COMPLIANCE: [f32; 4] = [0.0, 1e-5, 4e-5, 1e-4];
/// Joint 2 follows at most this fast (rad per step), so that a jump of the robot does not tear the sheet off.
const MAX_TURN: f64 = 0.02;
/// Asleep once no point moves faster than this (m/s) for a while, or after a longer while in any case.
const REST: f32 = 0.012;
const REST_STEPS: u32 = 20;
const REST_AT_LAST: u32 = 360;

/// Distances to the surface of one part on a grid, made by `assets/robot/make.py`.
struct Solid {
    lo: V,
    step: f32,
    n: [usize; 3],
    d: &'static [u8],
}

impl Solid {
    fn new(b: &'static [u8]) -> Self {
        let word = |i: usize| <[u8; 4]>::try_from(&b[i * 4..i * 4 + 4]).expect("four bytes");
        let mm = |i: usize| f32::from_le_bytes(word(i)) * 0.001;
        let n = [4, 5, 6].map(|i| u32::from_le_bytes(word(i)) as usize);
        assert_eq!(b.len(), 28 + n[0] * n[1] * n[2], "bundled shapes are valid");
        Self { lo: V::new(mm(0), mm(1), mm(2)), step: mm(3), n, d: &b[28..] }
    }

    /// Distance and the direction away from the surface. `None` far away.
    fn at(&self, p: &V) -> Option<(f32, V)> {
        let g = (p - self.lo) / self.step;
        let inside = |k: usize| g[k] >= 0.0 && g[k] < (self.n[k] - 1) as f32;
        if !(inside(0) && inside(1) && inside(2)) {
            return None;
        }
        let i = [g.x as usize, g.y as usize, g.z as usize];
        let f = [g.x - i[0] as f32, g.y - i[1] as f32, g.z - i[2] as f32];
        let base = (i[0] * self.n[1] + i[1]) * self.n[2] + i[2];
        let (dx, dy) = (self.n[1] * self.n[2], self.n[2]);
        let v = |x: usize, y: usize, z: usize| self.d[base + x * dx + y * dy + z] as i8 as f32 * 0.001;
        let c = [v(0, 0, 0), v(0, 0, 1), v(0, 1, 0), v(0, 1, 1), v(1, 0, 0), v(1, 0, 1), v(1, 1, 0), v(1, 1, 1)];
        let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let (a, b) = (mix(c[0], c[1], f[2]), mix(c[2], c[3], f[2]));
        let (e, h) = (mix(c[4], c[5], f[2]), mix(c[6], c[7], f[2]));
        let (near, far) = (mix(a, b, f[1]), mix(e, h, f[1]));
        let distance = mix(near, far, f[0]);
        if distance > THICKNESS {
            return None;
        }
        let z = |x: usize, y: usize| c[x * 4 + y * 2 + 1] - c[x * 4 + y * 2];
        let away = V::new(
            far - near,
            mix(b - a, h - e, f[0]),
            mix(mix(z(0, 0), z(0, 1), f[1]), mix(z(1, 0), z(1, 1), f[1]), f[0]),
        );
        Some((distance, away.try_normalize(1e-6)?))
    }
}

struct Link {
    a: u32,
    b: u32,
    length: f32,
    compliance: f32,
}

/// A point that is tied down: to the turntable, or to the balancing cylinder.
struct Tie {
    point: usize,
    solid: usize,
    /// In that part's own frame.
    at: V,
    /// Free to fall, but not to move sideways. Only while the sheet is dropped onto the robot.
    falls: bool,
}

const TURNTABLE: usize = 0;
const BALANCER: usize = 2;

pub struct Cloth {
    solids: [Solid; 3],
    x: Vec<V>,
    /// Where the points were while the sheet was flat.
    flat: Vec<[f32; 2]>,
    before: Vec<V>,
    links: Vec<Link>,
    ties: Vec<Tie>,
    triangles: Vec<[u32; 3]>,
    colors: Vec<[f32; 3]>,
    /// Joint 2 as the sheet knows it, and where the solids are then.
    j2: f64,
    frames: [Place; 3],
    rested: u32,
    steady: u32,
    left_over: f32,
    /// Goes up whenever the sheet changes.
    pub version: u64,
}

/// Position and direction of a solid in the turntable's frame.
#[derive(Clone, Copy)]
struct Place {
    turn: Matrix3<f32>,
    at: V,
}

impl Place {
    fn put(&self, p: &V) -> V {
        self.turn * p + self.at
    }
    fn take(&self, p: &V) -> V {
        self.turn.tr_mul(&(p - self.at))
    }
}

/// Where the solids are in the turntable's frame.
fn frames(j2: f64) -> [Place; 3] {
    let fk: Fk = forward(&[0.0, j2, 0.0, 0.0, 0.0, 0.0]);
    let parts = part_frames(&fk);
    let turntable = parts[1].try_inverse().expect("a frame can be inverted");
    let rigid = |m: Matrix4<f64>| {
        let m = m.cast::<f32>();
        Place { turn: m.fixed_view::<3, 3>(0, 0).into_owned(), at: m.fixed_view::<3, 1>(0, 3).into_owned() }
    };
    [rigid(Matrix4::identity()), rigid(turntable * parts[2]), rigid(turntable * parts[7])]
}

/// Smooth random numbers between 0 and 1 for a place on the sheet.
fn noise(x: f32, y: f32) -> f32 {
    let dot = |i: i32, j: i32| {
        let h = (i.wrapping_mul(374_761_393) ^ j.wrapping_mul(668_265_263)).wrapping_mul(1_274_126_177);
        ((h ^ (h >> 15)) & 0xffff) as f32 / 65535.0
    };
    let (i, j) = (x.floor(), y.floor());
    let s = |t: f32| t * t * (3.0 - 2.0 * t);
    let (u, v, i, j) = (s(x - i), s(y - j), i as i32, j as i32);
    let row = |j: i32| dot(i, j) * (1.0 - u) + dot(i + 1, j) * u;
    row(j) * (1.0 - v) + row(j + 1) * v
}

impl Cloth {
    /// The sheet as it lies on the robot while joint 2 is at zero.
    pub fn new() -> Self {
        let mut c = Self::flat();
        let rest = include_bytes!("../../assets/robot/sheet.bin").chunks_exact(6);
        assert_eq!(rest.len(), c.x.len(), "the bundled sheet is valid");
        for (x, b) in c.x.iter_mut().zip(rest) {
            *x = V::from_fn(|k, _| i16::from_le_bytes([b[k * 2], b[k * 2 + 1]]) as f32 * 1e-4);
        }
        c.before = c.x.clone();
        c.tie(false);
        (c.rested, c.steady) = (REST_STEPS, REST_AT_LAST);
        c
    }

    /// Spread out above the robot.
    fn flat() -> Self {
        let (nx, ny) = (((FRONT - BACK) / GRID) as usize + 1, ((LEFT - RIGHT) / GRID) as usize + 1);
        let place = |i: usize, j: usize| (FRONT - i as f32 * GRID, RIGHT + j as f32 * GRID);
        let mut ids = vec![None; nx * ny];
        let (mut x, mut colors, mut flat) = (vec![], vec![], vec![]);
        for i in 0..nx {
            for j in 0..ny {
                let (mut px, mut py) = place(i, j);
                if px > CUT[0] && py > CUT[1] {
                    continue;
                }
                // Distance from the middle of a corner's curve. The outermost points are moved onto it.
                let behind = (BACK + CORNER - px).max(0.0);
                let beside = if py < 0.0 { (RIGHT + CORNER - py).max(0.0) } else { (LEFT - CORNER - py).min(0.0) };
                let far = behind.hypot(beside);
                if behind > 0.0 && beside != 0.0 && far > CORNER - 0.4 * GRID {
                    if far > CORNER + 0.6 * GRID {
                        continue;
                    }
                    let back = 1.0 - CORNER / far;
                    (px, py) = (px + behind * back, py + beside * back);
                }
                flat.push([px, py]);
                ids[i * ny + j] = Some(x.len() as u32);
                // Not quite flat, so that it does not fold the same way everywhere.
                x.push(V::new(px, py, 0.32 + 0.02 * noise(px * 9.0 + 50.0, py * 9.0 + 50.0)));
                let rust = ((noise(px * 5.0 + 20.0, py * 5.0 + 30.0) - 0.62) * 2.2).clamp(0.0, 0.5);
                let shade = 18.0 * (noise(px * 11.0 + 90.0, py * 11.0 + 70.0) - 0.5);
                let mix = |tarp: f32, stain: f32| ((tarp + shade) * (1.0 - rust) + stain * rust) / 255.0;
                colors.push([mix(62.0, 98.0), mix(70.0, 78.0), mix(80.0, 70.0)]);
            }
        }
        let id = |i: usize, j: usize| if i < nx && j < ny { ids[i * ny + j] } else { None };
        let (mut links, mut triangles) = (vec![], vec![]);
        for i in 0..nx {
            for j in 0..ny {
                let mut link = |a: Option<u32>, b: Option<u32>, kind: usize| {
                    if let (Some(a), Some(b)) = (a, b) {
                        let ([ax, ay], [bx, by]) = (flat[a as usize], flat[b as usize]);
                        links.push(Link { a, b, length: (ax - bx).hypot(ay - by), compliance: COMPLIANCE[kind] });
                    }
                };
                link(id(i, j), id(i + 1, j), 0);
                link(id(i, j), id(i, j + 1), 0);
                link(id(i, j), id(i + 1, j + 1), 1);
                link(id(i + 1, j), id(i, j + 1), 1);
                for (reach, kind) in [(2, 2), (4, 3)] {
                    if (1..reach).all(|k| id(i + k, j).is_some()) {
                        link(id(i, j), id(i + reach, j), kind);
                    }
                    if (1..reach).all(|k| id(i, j + k).is_some()) {
                        link(id(i, j), id(i, j + reach), kind);
                    }
                }
                let around: Vec<u32> =
                    [id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)].into_iter().flatten().collect();
                match around[..] {
                    [a, b, c, d] => triangles.extend([[a, b, c], [a, c, d]]),
                    [a, b, c] => triangles.push([a, b, c]),
                    _ => {}
                }
            }
        }
        Self {
            solids: [
                Solid::new(include_bytes!("../../assets/robot/turntable.sdf")),
                Solid::new(include_bytes!("../../assets/robot/arm.sdf")),
                Solid::new(include_bytes!("../../assets/robot/balancer.sdf")),
            ],
            before: x.clone(),
            x,
            flat,
            links,
            ties: vec![],
            triangles,
            colors,
            j2: 0.0,
            frames: frames(0.0),
            rested: 0,
            steady: 0,
            left_over: 0.0,
            version: 0,
        }
    }

    /// Tie the sheet down where it lies now, at a few places on top, or it would slide off a little with every move.
    fn tie(&mut self, falls: bool) {
        let tie =
            |(point, solid): (usize, usize)| Tie { point, solid, at: self.frames[solid].take(&self.x[point]), falls };
        self.ties = self.tied().map(tie).collect();
    }

    /// The points for that, and what they are tied to: near the pin that the cylinder turns on, where it hardly moves, and along
    /// the edge beside the arm.
    fn tied(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
        self.flat.iter().enumerate().filter_map(|(point, [x, y])| {
            if (x + 0.308).abs() < 0.05 && (y - 0.19).abs() < 0.07 {
                Some((point, BALANCER))
            } else {
                (*x > 0.0 && *x < 0.36 && (y - CUT[1]).abs() < GRID).then_some((point, TURNTABLE))
            }
        })
    }

    pub fn asleep(&self) -> bool {
        self.rested >= REST_STEPS || self.steady >= REST_AT_LAST
    }

    /// Let `dt` seconds pass with joint 2 at `j2`. Returns true while the sheet moves.
    pub fn update(&mut self, j2: f64, dt: f64) -> bool {
        if (j2 - self.j2).abs() > 1e-5 {
            (self.rested, self.steady) = (0, 0);
        }
        if self.asleep() {
            self.left_over = 0.0;
            return false;
        }
        // On a slow computer the sheet falls behind instead of making it slower still.
        self.left_over = (self.left_over + dt as f32).min(2.0 * STEP);
        while self.left_over >= STEP {
            self.left_over -= STEP;
            self.step(j2);
        }
        true
    }

    fn step(&mut self, goal: f64) {
        let turn = (goal - self.j2).clamp(-MAX_TURN, MAX_TURN);
        let start = self.j2;
        let h = STEP / SUBSTEPS as f32;
        let keep = DRAG.powf(h);
        let fall = V::new(0.0, 0.0, -GRAVITY * h * h);
        let mut fastest = 0.0f32;
        for k in 1..=SUBSTEPS {
            let old = self.frames;
            if turn != 0.0 {
                self.j2 = if k == SUBSTEPS { start + turn } else { start + turn * k as f64 / SUBSTEPS as f64 };
                self.frames = frames(self.j2);
            }
            for (x, before) in self.x.iter_mut().zip(&mut self.before) {
                let v = (*x - *before) * keep + fall;
                *before = *x;
                *x += v;
            }
            for l in &self.links {
                let (a, b) = (l.a as usize, l.b as usize);
                let d = self.x[b] - self.x[a];
                let length = d.norm();
                if length > 1e-6 {
                    let push = d * ((length - l.length) / (length * (2.0 + l.compliance / (h * h))));
                    self.x[a] += push;
                    self.x[b] -= push;
                }
            }
            for t in &self.ties {
                let at = self.frames[t.solid].put(&t.at);
                let x = &mut self.x[t.point];
                *x = if t.falls { V::new(at.x, at.y, x.z) } else { at };
            }
            for ((solid, now), old) in self.solids.iter().zip(&self.frames).zip(&old) {
                for (x, before) in self.x.iter_mut().zip(&self.before) {
                    let Some((distance, away)) = solid.at(&now.take(x)) else { continue };
                    let depth = THICKNESS - distance;
                    let away = now.turn * away;
                    *x += away * depth;
                    // Friction: hold on to the place on the solid where the point was.
                    let carried = now.put(&old.take(before));
                    let slip = *x - carried;
                    let slip = slip - away * slip.dot(&away);
                    let size = slip.norm();
                    if size > 1e-9 {
                        *x -= slip * (FRICTION * depth / size).min(1.0);
                    }
                }
            }
            for x in &mut self.x {
                let (r, under) = (x.x.hypot(x.y), BASE[1] - x.z);
                if under > 0.0 && r < BASE[0] && r > 1e-3 {
                    if under < BASE[0] - r {
                        x.z = BASE[1];
                    } else {
                        (x.x, x.y) = (x.x * BASE[0] / r, x.y * BASE[0] / r);
                    }
                }
            }
            if k == SUBSTEPS {
                let moved = self.x.iter().zip(&self.before).map(|(x, b)| (x - b).norm_squared());
                fastest = moved.fold(0.0, f32::max).sqrt() / h;
            }
        }
        self.version += 1;
        if (goal - self.j2).abs() < 1e-5 {
            self.steady += 1;
            self.rested = if fastest < REST { self.rested + 1 } else { 0 };
        }
        if self.asleep() {
            self.before.clone_from(&self.x);
        }
    }

    /// Triangles in the turntable's frame, shaded as one smooth surface.
    pub fn vertices(&self) -> Vec<Vertex> {
        let mut normals = vec![V::zeros(); self.x.len()];
        for t in &self.triangles {
            let [a, b, c] = t.map(|i| self.x[i as usize]);
            let n = (b - a).cross(&(c - a));
            t.iter().for_each(|i| normals[*i as usize] += n);
        }
        let vertex = |i: u32| {
            let i = i as usize;
            let nrm = normals[i].try_normalize(1e-12).unwrap_or_else(V::z);
            Vertex { pos: self.x[i].into(), nrm: nrm.into(), col: self.colors[i] }
        };
        self.triangles.iter().flatten().map(|i| vertex(*i)).collect()
    }
}

impl Default for Cloth {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    /// Deepest point inside a solid, and the longest link compared to what it should be.
    fn faults(c: &Cloth) -> (f32, f32) {
        let mut deepest = f32::MAX;
        for (solid, frame) in c.solids.iter().zip(&c.frames) {
            for x in &c.x {
                if let Some((d, _)) = solid.at(&frame.take(x)) {
                    deepest = deepest.min(d);
                }
            }
        }
        let stretch = |l: &Link| (c.x[l.a as usize] - c.x[l.b as usize]).norm() / l.length;
        (deepest, c.links.iter().filter(|l| l.compliance == 0.0).map(stretch).fold(0.0, f32::max))
    }

    /// Run this after changing the sheet or the shapes: `cargo test --release drop_the_sheet -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn drop_the_sheet() {
        let mut c = Cloth::flat();
        let t = Instant::now();
        c.tie(true);
        for i in 0..1200 {
            c.step(0.0);
            if i == 300 {
                c.tie(false);
            }
        }
        println!("{} points, {} ties, {:?} per step, {:?}", c.x.len(), c.ties.len(), t.elapsed() / 1200, faults(&c));
        let bytes = c.x.iter().flat_map(|x| [x.x, x.y, x.z]).flat_map(|v| ((v * 1e4).round() as i16).to_le_bytes());
        std::fs::write("assets/robot/sheet.bin", bytes.collect::<Vec<u8>>()).unwrap();
    }

    #[test]
    fn the_sheet_follows_the_arm_and_goes_to_sleep() {
        let mut c = Cloth::new();
        assert!(!c.update(0.0, 0.016) && c.version == 0, "starts at rest");
        for goal in [70f64, -55.0, 0.0, 30.0] {
            let goal = goal.to_radians();
            let mut steps = 0;
            let t = Instant::now();
            // As fast as the drawn arm moves by default.
            let mut j2 = c.j2;
            loop {
                j2 += (goal - j2).clamp(-0.0073, 0.0073);
                if !c.update(j2, STEP as f64 * 1.0001) {
                    break;
                }
                steps += 1;
                assert!(steps < 1200, "never comes to rest");
            }
            let (deepest, stretch) = faults(&c);
            println!(
                "{:.0}°: {steps} steps, {:?} each, {deepest} m, {stretch}",
                goal.to_degrees(),
                t.elapsed() / steps
            );
            assert!((c.j2 - goal).abs() < 1e-5);
            assert!(c.x.iter().all(|x| x.norm() < 1.5), "flew away");
            assert!(deepest > 0.01 && stretch < 1.4, "{deepest} {stretch}");
        }
    }
}
