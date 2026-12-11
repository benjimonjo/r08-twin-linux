//! Where the robot can reach, to draw as a wireframe: the volume the spike's tip can reach pointing straight down
//! within the joint limits, and the box the controller keeps the tip in. In the base frame, metres. No OpenGL here.
use crate::common::wrap180;
use crate::kinematics::{forward, joint_limits_deg, world_to_base};
use crate::limits::REACH_BOX;
use crate::model::Vertex;

/// The side of a cell of the profile, metres.
const CELL: f64 = 0.02;
/// The profile's extent: out from the J1 axis, and up from the floor, metres.
const R_RANGE: (f64, f64) = (-1.5, 3.5);
const Z_RANGE: (f64, f64) = (-2.0, 3.6);
/// How finely J2 and J3 are swept, degrees: fine enough that the tip moves less than a cell between samples.
const SWEEP_DEG: f64 = 0.4;
/// Degrees round J1 between the profiles drawn, and along the circles between them.
const PROFILE_EVERY_DEG: f64 = 10.0;
const ARC_STEP_DEG: f64 = 5.0;
/// Rows of the profile between circles round J1.
const ARC_EVERY_CELLS: usize = 10;

/// The base and turntable, as a round column about the J1 axis: radius and top, metres, measured from their meshes
/// (0.50 and 0.55 across, the turntable's top at 0.90), with a little room. The tip and the flange cannot be inside it,
/// though the joint limits would let the arm fold back under itself there.
const BODY: (f64, f64) = (0.58, 0.92);

const ENVELOPE: [f32; 3] = [0.30, 0.78, 0.62];
const CONTROLLER_BOX: [f32; 3] = [0.95, 0.60, 0.20];

/// Which cells of the half-plane through the J1 axis the tip reaches, pointing straight down: `rows` of `cols`,
/// from the lowest row up, cell `(i, j)` at out `R_RANGE.0 + (i + 0.5) * CELL` and up `Z_RANGE.0 + (j + 0.5) * CELL`.
pub struct Profile {
    pub cols: usize,
    pub rows: usize,
    pub filled: Vec<bool>,
}

impl Profile {
    pub fn get(&self, i: isize, j: isize) -> bool {
        i >= 0
            && j >= 0
            && (i as usize) < self.cols
            && (j as usize) < self.rows
            && self.filled[j as usize * self.cols + i as usize]
    }

    fn at(&self, i: f64, j: f64) -> (f64, f64) {
        (R_RANGE.0 + (i + 0.5) * CELL, Z_RANGE.0 + (j + 0.5) * CELL)
    }
}

/// J5's angle that points the tool straight down with J2 and J3 at `q2`, `q3` and J1, J4 at 0.
fn j5_down(q2: f64, q3: f64) -> f64 {
    let pitch = |q5: f64| {
        let d = forward(&[0.0, q2, q3, 0.0, q5, 0.0]).frames[6].fixed_view::<3, 1>(0, 2).into_owned();
        d.z.atan2(d.x)
    };
    let p0 = pitch(0.0);
    // Which way J5 turns the tool: the same for every pose, as J4 is at 0.
    let way = wrap180((pitch(0.1) - p0).to_degrees()).signum();
    (wrap180(-90.0 - p0.to_degrees()) * way).to_radians()
}

/// The profile of the reach, from J2 and J3 swept over their limits, the tool pointing down where J5's limits allow.
pub fn profile() -> Profile {
    let (lo, hi) = joint_limits_deg();
    let cols = ((R_RANGE.1 - R_RANGE.0) / CELL).ceil() as usize;
    let rows = ((Z_RANGE.1 - Z_RANGE.0) / CELL).ceil() as usize;
    let mut filled = vec![false; cols * rows];
    let steps = |k: usize| ((hi[k] - lo[k]) / SWEEP_DEG).ceil() as usize;
    for a in 0..=steps(1) {
        let q2 = (lo[1] + a as f64 * SWEEP_DEG).min(hi[1]).to_radians();
        for b in 0..=steps(2) {
            let q3 = (lo[2] + b as f64 * SWEEP_DEG).min(hi[2]).to_radians();
            let q5 = j5_down(q2, q3);
            if !(lo[4].to_radians()..=hi[4].to_radians()).contains(&q5) {
                continue;
            }
            let fk = forward(&[0.0, q2, q3, 0.0, q5, 0.0]);
            let flange = fk.frames[6].fixed_view::<3, 1>(0, 3).into_owned();
            let inside = |p: &nalgebra::Vector3<f64>| p.x.hypot(p.y) < BODY.0 && p.z < BODY.1;
            if inside(&fk.tip) || inside(&flange) {
                continue;
            }
            let tip = fk.tip;
            let (i, j) = (((tip.x - R_RANGE.0) / CELL).floor(), ((tip.z - Z_RANGE.0) / CELL).floor());
            if i >= 0.0 && j >= 0.0 && (i as usize) < cols && (j as usize) < rows {
                filled[j as usize * cols + i as usize] = true;
            }
        }
    }
    // Closed, so that a cell the sweep stepped over is not a hole.
    let p = Profile { cols, rows, filled };
    let grow = |p: &Profile, on: bool| {
        let filled = (0..rows * cols)
            .map(|n| {
                let (i, j) = ((n % cols) as isize, (n / cols) as isize);
                let near = (-1..=1).flat_map(|di| (-1..=1).map(move |dj| (di, dj)));
                if on {
                    near.into_iter().any(|(di, dj)| p.get(i + di, j + dj))
                } else {
                    near.into_iter().all(|(di, dj)| p.get(i + di, j + dj))
                }
            })
            .collect();
        Profile { cols, rows, filled }
    };
    grow(&grow(&p, true), false)
}

/// The profile's outline, as line segments in (out, up), metres: marching squares over the cells' middles.
pub fn outline(p: &Profile) -> Vec<[(f64, f64); 2]> {
    let mut out = Vec::new();
    for j in -1..p.rows as isize {
        for i in -1..p.cols as isize {
            // Corners: bottom left, bottom right, top right, top left.
            let c = [p.get(i, j), p.get(i + 1, j), p.get(i + 1, j + 1), p.get(i, j + 1)];
            let case = c.iter().enumerate().fold(0, |k, (n, &on)| k | (on as usize) << n);
            let (x, y) = (i as f64, j as f64);
            let mid = |e: usize| match e {
                0 => p.at(x + 0.5, y),
                1 => p.at(x + 1.0, y + 0.5),
                2 => p.at(x + 0.5, y + 1.0),
                _ => p.at(x, y + 0.5),
            };
            let edges: &[(usize, usize)] = match case {
                1 | 14 => &[(3, 0)],
                2 | 13 => &[(0, 1)],
                3 | 12 => &[(3, 1)],
                4 | 11 => &[(1, 2)],
                6 | 9 => &[(0, 2)],
                7 | 8 => &[(3, 2)],
                5 => &[(3, 0), (1, 2)],
                10 => &[(0, 1), (2, 3)],
                _ => &[],
            };
            out.extend(edges.iter().map(|&(a, b)| [mid(a), mid(b)]));
        }
    }
    out
}

/// Where each row of the profile, every few, goes in and out of the reach: (out, up) of the edges of its runs.
fn row_edges(p: &Profile) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for j in (0..p.rows).step_by(ARC_EVERY_CELLS) {
        for i in 0..=p.cols as isize {
            let (was, is) = (p.get(i - 1, j as isize), p.get(i, j as isize));
            if was != is {
                out.push(p.at(i as f64 - 0.5, j as f64));
            }
        }
    }
    out
}

/// Lines to draw: the reach's outline at every few degrees round J1 over its limits, circles round J1 joining them, and
/// the controller's box. Base frame, metres.
pub fn lines() -> Vec<Vertex> {
    let p = profile();
    let (lo, hi) = joint_limits_deg();
    let mut out = Vec::new();
    let mut line = |a: [f64; 3], b: [f64; 3], col: [f32; 3]| {
        for v in [a, b] {
            out.push(Vertex { pos: v.map(|c| c as f32), nrm: [0.0, 0.0, 1.0], col });
        }
    };
    let round = |(r, z): (f64, f64), deg: f64| {
        let (s, c) = deg.to_radians().sin_cos();
        [r * c, r * s, z]
    };
    let mut turns: Vec<f64> = (0..).map(|k| lo[0] + k as f64 * PROFILE_EVERY_DEG).take_while(|d| *d < hi[0]).collect();
    turns.push(hi[0]);
    let segments = outline(&p);
    for &deg in &turns {
        for [a, b] in &segments {
            line(round(*a, deg), round(*b, deg), ENVELOPE);
        }
    }
    let arc_steps = ((hi[0] - lo[0]) / ARC_STEP_DEG).ceil() as usize;
    for at in row_edges(&p) {
        for k in 0..arc_steps {
            let (a, b) = (lo[0] + k as f64 * ARC_STEP_DEG, (lo[0] + (k + 1) as f64 * ARC_STEP_DEG).min(hi[0]));
            line(round(at, a), round(at, b), ENVELOPE);
        }
    }
    // The controller's box, in the panel's inches.
    let corner = |n: usize| {
        let pick = |k: usize| if n >> k & 1 == 1 { REACH_BOX[k].1 } else { REACH_BOX[k].0 };
        let v = world_to_base([pick(0), pick(1), pick(2)]);
        [v.x, v.y, v.z]
    };
    for n in 0..8 {
        for k in 0..3 {
            if n >> k & 1 == 0 {
                line(corner(n), corner(n | 1 << k), CONTROLLER_BOX);
            }
        }
    }
    out
}

/// Whether the tip, pointing straight down, is inside the reach at (`out`, `up`) metres in the half-plane through J1.
pub fn reaches(p: &Profile, out: f64, up: f64) -> bool {
    let (i, j) = (((out - R_RANGE.0) / CELL).floor() as isize, ((up - Z_RANGE.0) / CELL).floor() as isize);
    p.get(i, j)
}

/// The joints that point the tool down at `q2`, `q3`; for tests.
#[cfg(test)]
fn down(q2: f64, q3: f64) -> crate::kinematics::Joints {
    [0.0, q2, q3, 0.0, j5_down(q2, q3), 0.0]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tool_points_down_with_the_j5_found() {
        for (q2, q3) in [(0.0, 0.0), (0.4, -0.3), (-0.5, 0.8)] {
            let d = forward(&down(q2, q3)).frames[6].fixed_view::<3, 1>(0, 2).into_owned();
            assert!((d.z + 1.0).abs() < 1e-9, "{d:?} at {q2}, {q3}");
        }
    }

    #[test]
    fn the_reach_holds_the_poses_the_robot_works_at_and_not_far_away() {
        let p = profile();
        let at = |pose: [f64; 3]| {
            let v = world_to_base(pose);
            reaches(&p, v.x.hypot(v.y), v.z)
        };
        // Poses it has been at, tool down, in the panel's inches.
        for pose in [[55.0, -10.0, 0.0], [60.0, 0.0, 16.0], [64.2, 9.1, 11.7], [50.2, 9.1, 23.7]] {
            assert!(at(pose), "{pose:?} should be in reach");
        }
        assert!(!at([150.0, 0.0, 0.0]), "12 ft out is too far");
        assert!(!at([10.0, 0.0, 100.0]), "straight up over the base, too high");
        // Folded back under the arm, the tip would be in the base or the turntable.
        for (out, up) in [(0.3, 0.5), (0.0, 0.2), (0.45, -0.3)] {
            assert!(!reaches(&p, out, up), "({out}, {up}) m is inside the robot's own base");
        }
        let lines = lines();
        assert!(lines.len() > 1000 && lines.len().is_multiple_of(2), "{} ends", lines.len());
        assert!(!outline(&p).is_empty());
    }
}
