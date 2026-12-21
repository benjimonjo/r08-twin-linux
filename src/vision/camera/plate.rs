//! A camera's aim from the steel plate the robot stands on. No I/O.
//!
//! The plate never moves and the stream's camera only turns, so both are surveyed once ([`survey`]): where the plate's
//! edges are in the base frame, and where the camera is. From then on three edges of the plate in the picture give the
//! camera's turn ([`aim`]), the only thing that changes when it is aimed again.
//!
//! The plate alone cannot tell a camera that was moved or zoomed: turning makes up for it and the edges still fit. So an
//! aim is only good when the arm's outline fits as well. The arm is not used to work the aim out, only to choose between
//! the few that fit the plate.
use super::{ARM_ROWS, ArmPicture, FIT_VERSION, Fit, UNIT_H, V3, focal_of, fov_of_zoom, lens_bend, project_params};
use nalgebra::{DMatrix, DVector, Rotation3};
use serde::{Deserialize, Serialize};
use std::sync::LazyLock;

/// An aim is kept when the plate's edges are within this of where they should be (px of a picture 360 high, median).
/// Camera 1: right ones came to 0.25-0.4, wrong ones, caught on clutter, to 0.66 and more.
const MOST_PLATE_PX: f64 = 0.5;
/// Camera 2 looks along the ground from 22 m away, where gravel lies over the edges: right ones came to 0.72-0.82.
const MOST_PLATE_PX_LEFT: f64 = 0.95;
/// Likewise the arm's outline: right ones came to 1.7-2.2 px, cameras moved 10 cm or zoomed 3 % to 2.3-6.7.
pub const MOST_ARM_PX: f64 = 2.6;
/// How far from where it should be the arm's outline is looked for (px).
const ARM_REACH: i64 = 12;
/// Points on the arm's outline needed to go by it.
const LEAST_ARM_POINTS: usize = 40;
/// Spots needed on an edge of the plate for it to count, and on the far one and one of the sides.
const LEAST_ON_EDGE: usize = 6;
const LEAST_ON_TWO: usize = 10;
/// Spots along the plate's edges are this far apart, and the sides are used this far in front of the far edge (m):
/// nearer the camera the plate is under gravel.
const SPACING: f64 = 0.04;
const SIDE_LENGTH: f64 = 1.5;
/// The base casting hides the far edge this far each way from the robot's middle (m).
const BEHIND_BASE: f64 = 0.4;
/// An edge's contrast, over colour and roughness together, must be this strong.
const LEAST_STEP: f32 = 7.0;
/// What the stream draws over the picture: left, top, right, bottom as fractions.
pub const OVERLAYS: [[f64; 4]; 4] = [
    [0.0, 0.0, 232.0 / 640.0, 104.0 / 360.0],
    [412.0 / 640.0, 0.0, 1.0, 104.0 / 360.0],
    [8.0 / 640.0, 268.0 / 360.0, 158.0 / 640.0, 350.0 / 360.0],
    [590.0 / 640.0, 340.0 / 360.0, 1.0, 1.0],
];
/// Camera 2's lens as it is zoomed in (degrees high).
const CAMERA_2_FOV: f64 = 9.5777;
/// The castings whose outline is compared: the upper arm and the wrist. Covers and hoses hide the others'.
const OUTLINED: [usize; 2] = [2, 5];

/// The plate and the camera that looks at it, in the base frame: metres, z = 0 on the plate's top.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Survey {
    /// The plate's edges, before its turn: behind the robot, and its sides left and right as camera 1 sees them.
    pub x_far: f64,
    pub y_left: f64,
    pub y_right: f64,
    /// The edge in front of the robot.
    #[serde(default = "x_near")]
    pub x_near: f64,
    /// How high its top is: below the base frame's zero, which is in the robot's foot.
    #[serde(default)]
    pub z: f64,
    /// Which way the camera looks at the plate, so which edges it goes by.
    #[serde(default)]
    pub side: Side,
    /// How far the plate is turned against the base (radians).
    pub turn: f64,
    /// Where the camera is.
    pub at: [f64; 3],
    /// Its lens, as in [`Fit`].
    pub focal: f64,
    pub bend: f64,
}

/// Where a camera looks at the plate from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Side {
    /// In front of the robot, as camera 1: by the edge behind the robot and both sides.
    #[default]
    Front,
    /// Beside the robot, as camera 2: by the side nearest it, the edge behind the robot and the one in front.
    Left,
}

impl Side {
    fn most_plate_px(self) -> f64 {
        match self {
            Self::Front => MOST_PLATE_PX,
            Self::Left => MOST_PLATE_PX_LEFT,
        }
    }

    /// How far round the start the plate is looked for (px). From far away the arm alone already gives the turn to about
    /// 3 px, and other lines as straight as the plate's lie 10 px from it.
    fn search(self) -> i32 {
        match self {
            Self::Front => 16,
            Self::Left => 6,
        }
    }
}

fn x_near() -> f64 {
    1.4167
}

/// The corners of the steel plate's top in the base frame, in order round it. The robot is bolted straight to it, so it is
/// at the base's underside, z = 0; its edges are where both cameras' pictures together then have them. In camera 1's they
/// are within 2 px of the edges it sees, in camera 2's within 9 px (of 360 high). Left free, the height came out 9 cm
/// lower: looking this low, the pictures hardly tell the plate's height from where its edges are.
pub fn corners() -> [V3; 4] {
    let s = Survey {
        x_far: -0.3743,
        x_near: 1.5660,
        y_left: -1.3415,
        y_right: 1.2956,
        turn: -0.0307,
        z: 0.0,
        ..Survey::camera_1()
    };
    [(s.x_far, s.y_left), (s.x_near, s.y_left), (s.x_near, s.y_right), (s.x_far, s.y_right)].map(|(x, y)| s.place(x, y))
}

impl Survey {
    /// Camera 1 zoomed out, surveyed on 2026-12-17 from six sets of pictures of 11 and 17 December 2026, and from where
    /// the tip of the longest spike is seen in 36 pictures of three of them. The upper arm alone leaves the camera about
    /// 8 cm off, with the tool drawn up to 8 px beside the real one at one end of its reach.
    pub fn camera_1() -> Self {
        let focal = focal_of(fov_of_zoom(1.0));
        Self {
            x_far: -0.3240,
            y_left: -1.3353,
            y_right: 1.2982,
            x_near: x_near(),
            z: 0.0,
            side: Side::Front,
            turn: -0.0339,
            at: [4.7166, 0.2810, 1.7155],
            focal,
            bend: lens_bend(focal),
        }
    }

    /// Camera 2 as it is zoomed in, surveyed on 2026-12-17 from one set of 13 pictures, and from where the tip of the
    /// longest spike is seen in ten of them. These are lines that this camera's picture has, not quite the plate's edges:
    /// towards the front they lie up to 10 px inside them. Aims by them repeat within 1 px, though, and put the tip where it
    /// is seen; by the outer edges they slipped by 8 px from one half of the pictures to the other.
    pub fn camera_2() -> Self {
        let focal = focal_of(CAMERA_2_FOV);
        Self {
            x_far: -0.5283,
            y_left: -1.4155,
            y_right: 1.3360,
            x_near: 1.4068,
            z: -0.0638,
            side: Side::Left,
            turn: 0.0123,
            at: [7.9572, -20.7118, 4.7304],
            focal,
            bend: lens_bend(focal),
        }
    }

    /// What the app knows of the stream's camera of this number.
    pub fn of_camera(number: u32) -> Option<Self> {
        match number {
            1 => Some(Self::camera_1()),
            2 => Some(Self::camera_2()),
            _ => None,
        }
    }

    /// Whether it is for a lens like this one (degrees high); a lens not known is taken to be.
    pub fn suits(&self, fov: Option<f64>) -> bool {
        fov.is_none_or(|fov| (focal_of(fov) / self.focal - 1.0).abs() < 0.01)
    }

    fn params(&self, turn: V3) -> [f64; 8] {
        [turn.x, turn.y, turn.z, self.at[0], self.at[1], self.at[2], self.focal, self.bend]
    }

    fn place(&self, x: f64, y: f64) -> V3 {
        let (s, c) = self.turn.sin_cos();
        V3::new(c * x - s * y, s * x + c * y, self.z)
    }

    /// The three edges gone by, each from where to where before the plate's turn: the main one, left to right in the
    /// picture, and those at its left and right end, from there.
    fn edges(&self) -> [[[f64; 2]; 2]; 3] {
        let (far, near, left, right) = (self.x_far, self.x_near, self.y_left, self.y_right);
        match self.side {
            Side::Front => {
                let to = far + SIDE_LENGTH;
                [[[far, left], [far, right]], [[far, left], [to, left]], [[far, right], [to, right]]]
            }
            Side::Left => [[[far, left], [near, left]], [[far, left], [far, right]], [[near, left], [near, right]]],
        }
    }

    /// The ends of the main edge, left then right in the picture.
    pub fn corners(&self) -> [V3; 2] {
        self.edges()[0].map(|[x, y]| self.place(x, y))
    }

    /// The edges gone by, to draw them.
    pub fn outline(&self) -> [[V3; 2]; 3] {
        self.edges().map(|e| e.map(|[x, y]| self.place(x, y)))
    }

    /// Spots along the three edges, each with its edge and how far along it.
    fn spots(&self) -> Vec<(usize, f64)> {
        let mut out = Vec::new();
        for (i, [a, b]) in self.edges().into_iter().enumerate() {
            let long = (b[0] - a[0]).hypot(b[1] - a[1]);
            // Where it is seen: not under gravel, what lies on the plate, or the robot's base.
            let (from, to) = match (self.side, i) {
                (Side::Front, 0) => (0.05, long - 0.05),
                (Side::Front, _) => (0.05, long),
                (Side::Left, 0) => (0.05, 0.7 * long),
                (Side::Left, 1) => (0.05, 0.8),
                (Side::Left, _) => (0.75, long - 0.05),
            };
            let n = ((to - from) / SPACING).clamp(0.0, 500.0) as usize;
            let along = (0..n).map(|k| from + k as f64 * SPACING);
            let hidden = |d: &f64| (self.side, i) == (Side::Front, 0) && (a[1] + d).abs() <= BEHIND_BASE;
            out.extend(along.filter(|d| !hidden(d)).map(|d| (i, d)));
        }
        out
    }

    fn spot(&self, (edge, along): (usize, f64)) -> V3 {
        let [a, b] = self.edges()[edge];
        let t = along / (b[0] - a[0]).hypot(b[1] - a[1]);
        self.place(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
    }

    fn sane(&self) -> bool {
        let width = self.y_right - self.y_left;
        (0.5..10.0).contains(&width) && self.x_far.abs() < 10.0 && self.turn.abs() < 0.5
    }
}

/// What [`aim`] found.
#[derive(Clone, Debug)]
pub struct Aim {
    pub fit: Fit,
    /// How far the plate's edges, and the arm's outline, are from where the camera puts them (px of a picture 360 high,
    /// median).
    pub plate_px: f64,
    pub arm_px: f64,
    pub arm_points: usize,
    /// Spots found on the main edge and the two others.
    pub edges: [usize; 3],
    side: Side,
}

impl Aim {
    pub fn plate_fits(&self) -> bool {
        self.plate_px <= self.side.most_plate_px()
            && self.edges[0].min(self.edges[1].max(self.edges[2])) >= LEAST_ON_TWO
    }

    pub fn arm_fits(&self) -> bool {
        self.arm_px <= MOST_ARM_PX && self.arm_points >= LEAST_ARM_POINTS
    }

    pub fn good(&self) -> bool {
        self.plate_fits() && self.arm_fits()
    }

    /// Why it is not to be used, or how good it is.
    pub fn describe(&self) -> String {
        let sizes = format!("plate {:.2} px, arm outline {:.1} px off", self.plate_px, self.arm_px);
        if self.good() {
            format!("The plate and the arm agree ({sizes}).")
        } else if !self.plate_fits() {
            format!("The plate's edges were not found well enough ({sizes}): something may be lying on them.")
        } else if self.arm_points < LEAST_ARM_POINTS {
            format!("The plate fits, but too little of the arm's outline is seen to check it ({sizes}).")
        } else {
            format!(
                "The plate fits but the arm does not ({sizes}): the camera was moved or zoomed since the plate was \
                 surveyed, or things were moved on the ground round it."
            )
        }
    }
}

/// Pictures of one view put together: what stands still in them, as measures that change at the plate's edges.
struct Still {
    cols: usize,
    rows: usize,
    /// Lightness, two colours, and how rough the surface is: the plate is smooth, the gravel round it is not.
    channels: Vec<[f32; 4]>,
    valid: Vec<bool>,
}

impl Still {
    fn new(pictures: &[ArmPicture]) -> Option<Self> {
        let first = pictures.first()?;
        let (cols, rows) = (first.cols, first.rows);
        if rows != ARM_ROWS || pictures.iter().any(|p| (p.cols, p.rows) != (cols, rows)) {
            return None;
        }
        let valid: Vec<bool> =
            (0..cols * rows).map(|i| !overlaid(i % cols, i / cols, cols, rows) && first.valid[i]).collect();
        let median: Vec<[u8; 3]> = (0..cols * rows)
            .map(|i| {
                std::array::from_fn(|k| {
                    let mut v: Vec<u8> = pictures.iter().map(|p| p.rgb[i][k]).collect();
                    v.sort_unstable();
                    let n = v.len();
                    ((v[(n - 1) / 2] as u16 + v[n / 2] as u16) / 2) as u8
                })
            })
            .collect();
        let grey: Vec<f32> =
            median.iter().map(|c| 0.299 * c[0] as f32 + 0.587 * c[1] as f32 + 0.114 * c[2] as f32).collect();
        let flat = |v: Vec<f32>, weights: &[f32]| blur(&v, cols, rows, weights);
        let fifth = [0.2; 5];
        let mean = flat(grey.clone(), &fifth);
        let square = flat(grey.iter().map(|g| g * g).collect(), &fifth);
        let rough = square.iter().zip(&mean).map(|(s, m)| (s - m * m).max(0.0).sqrt());
        let lab: Vec<[f32; 3]> = median.iter().map(|&c| lab(c)).collect();
        let bell: Vec<f32> = (-4..=4).map(|i| (-(i * i) as f32 / 2.0).exp()).collect();
        let sum: f32 = bell.iter().sum();
        let bell: Vec<f32> = bell.iter().map(|b| b / sum).collect();
        let [l, a, b] = std::array::from_fn(|k| flat(lab.iter().map(|c| c[k]).collect(), &bell));
        let channels = rough.enumerate().map(|(i, r)| [l[i] * 0.5, a[i], b[i], r]).collect();
        Some(Self { cols, rows, channels, valid })
    }

    /// The channels at a spot (px, pixel centres at whole numbers), and whether nothing is drawn over it; none near the
    /// picture's border.
    fn at(&self, x: f64, y: f64) -> Option<[f32; 4]> {
        if !(x >= 1.0 && y >= 1.0 && x <= (self.cols - 2) as f64 && y <= (self.rows - 2) as f64) {
            return None;
        }
        let (i, j) = (x as usize, y as usize);
        let at = j * self.cols + i;
        if !self.valid[at] {
            return None;
        }
        let (fx, fy) = ((x - i as f64) as f32, (y - j as f64) as f32);
        let c = &self.channels;
        Some(std::array::from_fn(|k| {
            (c[at][k] * (1.0 - fx) + c[at + 1][k] * fx) * (1.0 - fy)
                + (c[at + self.cols][k] * (1.0 - fx) + c[at + self.cols + 1][k] * fx) * fy
        }))
    }
}

fn overlaid(x: usize, y: usize, cols: usize, rows: usize) -> bool {
    let (u, v) = ((x as f64 + 0.5) / cols as f64, (y as f64 + 0.5) / rows as f64);
    OVERLAYS.iter().any(|&[l, t, r, b]| u >= l && u < r && v >= t && v < b)
}

/// Blurred by the same weights across and down, the border mirrored.
fn blur(v: &[f32], cols: usize, rows: usize, weights: &[f32]) -> Vec<f32> {
    let reach = (weights.len() / 2) as i64;
    let mirror = |i: i64, n: usize| {
        let last = n as i64 - 1;
        let i = i.abs();
        (if i > last { 2 * last - i } else { i }) as usize
    };
    let pass = |v: &[f32], along: bool| -> Vec<f32> {
        (0..cols * rows)
            .map(|at| {
                let (x, y) = ((at % cols) as i64, (at / cols) as i64);
                (-reach..=reach)
                    .zip(weights)
                    .map(|(d, w)| {
                        let (x, y) =
                            if along { (mirror(x + d, cols), y as usize) } else { (x as usize, mirror(y + d, rows)) };
                        w * v[y * cols + x]
                    })
                    .sum()
            })
            .collect()
    };
    pass(&pass(v, true), false)
}

/// sRGB to CIE L*a*b*, L stretched to 0..255.
fn lab([r, g, b]: [u8; 3]) -> [f32; 3] {
    static LINEAR: LazyLock<[f32; 256]> = LazyLock::new(|| {
        std::array::from_fn(|i| {
            let c = i as f32 / 255.0;
            if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
        })
    });
    let [r, g, b] = [r, g, b].map(|c| LINEAR[c as usize]);
    let f = |t: f32| if t > 0.008856 { t.cbrt() } else { 7.787 * t + 16.0 / 116.0 };
    let x = f((0.412453 * r + 0.357580 * g + 0.180423 * b) / 0.950456);
    let y = f(0.212671 * r + 0.715160 * g + 0.072169 * b);
    let z = f((0.019334 * r + 0.119193 * g + 0.950227 * b) / 1.088754);
    [(116.0 * y - 16.0) * 2.55, 500.0 * (x - y), 200.0 * (y - z)]
}

/// Where a camera puts a point, in pixels (centres at whole numbers) of a picture `cols` × `rows`; none behind it.
fn pixel(p: &[f64; 8], x: V3, aspect: f64, cols: usize, rows: usize) -> Option<[f64; 2]> {
    let [u, v] = project_params(p, x, aspect, true)?;
    Some([u / (UNIT_H * aspect) * cols as f64 - 0.5, v / UNIT_H * rows as f64 - 0.5])
}

/// One thing measured in a picture: a point of the robot or the plate, where it was predicted, which way across its edge,
/// and how far along that the edge really is (px).
#[derive(Clone, Copy)]
struct Seen<X> {
    what: X,
    from: [f64; 2],
    across: [f64; 2],
    off: f64,
}

impl<X> Seen<X> {
    fn miss(&self, now: Option<[f64; 2]>) -> f64 {
        now.map_or(1e3, |q| (q[0] - self.from[0]) * self.across[0] + (q[1] - self.from[1]) * self.across[1] - self.off)
    }
}

type Spot = (usize, f64);

/// The plate's spots as a camera sees them, with which way is along the edge there.
fn seen_spots(s: &Survey, p: &[f64; 8], aspect: f64, still: &Still) -> Vec<(Spot, [f64; 2], [f64; 2])> {
    s.spots()
        .into_iter()
        .filter_map(|spot| {
            let a = pixel(p, s.spot(spot), aspect, still.cols, still.rows)?;
            let b = pixel(p, s.spot((spot.0, spot.1 + 0.01)), aspect, still.cols, still.rows)?;
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let len = dx.hypot(dy);
            (len > 1e-6).then_some((spot, a, [dx / len, dy / len]))
        })
        .collect()
}

/// The plate's edges found in the picture within `reach` px of where the camera puts them.
fn snap(s: &Survey, p: &[f64; 8], aspect: f64, still: &Still, reach: usize) -> Vec<Seen<Spot>> {
    /// Half pixels on each side that are compared.
    const SIDE: usize = 7;
    let half = 2 * (reach + 4);
    seen_spots(s, p, aspect, still)
        .into_iter()
        .filter_map(|(what, at, along)| {
            let across = [-along[1], along[0]];
            // Averaged a little along the edge, every half pixel across it, summed up as it goes.
            let mut sums = vec![[0f32; 4]];
            for i in 0..=2 * half {
                let o = (i as f64 - half as f64) / 2.0;
                let mut sum = *sums.last().expect("starts with one");
                for t in -4..=4 {
                    let t = t as f64;
                    let x = at[0] + o * across[0] + t * along[0];
                    let y = at[1] + o * across[1] + t * along[1];
                    let c = still.at(x, y)?;
                    (0..4).for_each(|k| sum[k] += c[k] / 9.0);
                }
                sums.push(sum);
            }
            let steps: Vec<f32> = (SIDE..sums.len() - SIDE)
                .map(|i| {
                    (0..4).map(|k| (sums[i + SIDE][k] - 2.0 * sums[i][k] + sums[i - SIDE][k]).abs()).sum::<f32>()
                        / SIDE as f32
                })
                .collect();
            let (best, &step) = steps.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1))?;
            if step < LEAST_STEP || best == 0 || best + 1 == steps.len() {
                return None;
            }
            let off = ((best + SIDE) as f64 - 0.5 - half as f64) / 2.0;
            Some(Seen { what, from: at, across, off })
        })
        .collect()
}

/// How strong the picture's own edges are right where the camera puts the plate's, each edge counting the same. Taken
/// together along an edge before its strength, so that clutter cancels and a real edge adds up.
fn strength(s: &Survey, p: &[f64; 8], aspect: f64, still: &Still) -> f32 {
    let spots = seen_spots(s, p, aspect, still);
    let (mut total, mut edges) = (0.0, 0);
    for edge in 0..3 {
        let steps: Vec<[f32; 4]> = spots
            .iter()
            .filter(|(what, ..)| what.0 == edge)
            .filter_map(|(_, at, along)| {
                let side = |s: f64| {
                    let mut sum = [0f32; 4];
                    for o in 1..=3 {
                        let o = s * o as f64;
                        let c = still.at(at[0] - o * along[1], at[1] + o * along[0])?;
                        (0..4).for_each(|k| sum[k] += c[k] / 3.0);
                    }
                    Some(sum)
                };
                let (a, b) = (side(-1.0)?, side(1.0)?);
                Some(std::array::from_fn(|k| b[k] - a[k]))
            })
            .collect();
        if steps.len() < LEAST_ON_EDGE {
            continue;
        }
        let parts: Vec<f32> = steps
            .chunks(8)
            .filter(|c| c.len() >= 4 || steps.len() < 8)
            .map(|c| (0..4).map(|k| (c.iter().map(|d| d[k]).sum::<f32>() / c.len() as f32).abs()).sum())
            .collect();
        total += parts.iter().sum::<f32>() / parts.len() as f32;
        edges += 1;
    }
    if edges >= 2 { total / edges as f32 } else { -1.0 }
}

/// The robot's castings without covers, hoses and tool: corners of their triangles, each in its part's frame.
static CASTINGS: LazyLock<Vec<Vec<V3>>> = LazyLock::new(crate::model::castings);

/// Whether a colour is the arm's paint, from lit at night to orange in snow: wider than [`super::is_yellow`].
fn painted([r, g, b]: [u8; 3]) -> bool {
    let (mx, mn) = (r.max(g).max(b) as f32, r.min(g).min(b) as f32);
    if mx <= 85.0 || (mx - mn) * 255.0 <= 110.0 * mx || b > r.min(g) {
        return false;
    }
    let (r, g, b, d) = (r as f32, g as f32, b as f32, mx - mn);
    let hue = if mx == r { 60.0 * (g - b) / d } else { 60.0 * (2.0 + (b - r) / d) };
    (27.0..=73.0).contains(&hue)
}

/// The pixels a casting covers.
fn cover(corners: &[Option<[f64; 2]>], cols: usize, rows: usize) -> Vec<bool> {
    let mut mask = vec![false; cols * rows];
    for t in corners.chunks_exact(3) {
        let (Some(a), Some(b), Some(c)) = (t[0], t[1], t[2]) else { continue };
        let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
        let (b, c) = if area < 0.0 { (c, b) } else { (b, c) };
        let span = |k: usize, most: usize| {
            let lo = a[k].min(b[k]).min(c[k]) - 0.5;
            let hi = a[k].max(b[k]).max(c[k]) + 0.5;
            (lo.ceil().max(0.0) as usize, (hi.floor().min(most as f64 - 1.0) + 1.0).max(0.0) as usize)
        };
        let ((x0, x1), (y0, y1)) = (span(0, cols), span(1, rows));
        let sides = [(a, b), (b, c), (c, a)].map(|(p, q)| {
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            let len = dx.hypot(dy).max(1e-9);
            (p, dx / len, dy / len)
        });
        for y in y0..y1 {
            for x in x0..x1 {
                // Its sides included: no gaps between triangles.
                let inside = sides.iter().all(|(p, dx, dy)| dx * (y as f64 - p[1]) - dy * (x as f64 - p[0]) >= -1e-6);
                mask[y * cols + x] |= inside;
            }
        }
    }
    mask
}

/// Where the outline of the upper arm and the wrist, as the camera puts them, meets the edge of the paint in a picture,
/// within `reach` px. Parts of the outline in front of or behind the rest of the robot are left out.
fn arm_outline(pic: &ArmPicture, p: &[f64; 8], aspect: f64, reach: i64) -> Vec<Seen<V3>> {
    let (cols, rows) = (pic.cols, pic.rows);
    let frames = crate::model::part_frames(&crate::kinematics::forward(&pic.q));
    let placed: Vec<Vec<V3>> = CASTINGS
        .iter()
        .zip(&frames)
        .map(|(part, frame)| part.iter().map(|v| (frame * v.push(1.0)).xyz()).collect())
        .collect();
    let px: Vec<Vec<Option<[f64; 2]>>> =
        placed.iter().map(|part| part.iter().map(|&x| pixel(p, x, aspect, cols, rows)).collect()).collect();
    let masks: Vec<Vec<bool>> = px.iter().map(|part| cover(part, cols, rows)).collect();
    let paint: Vec<bool> = pic.rgb.iter().map(|&c| painted(c)).collect();
    let usable = |x: i64, y: i64| {
        let i = y as usize * cols + x as usize;
        pic.valid[i] && !overlaid(x as usize, y as usize, cols, rows)
    };
    // Without lone pixels: what most of the nine round it are.
    let is_paint = |x: i64, y: i64| {
        let mut n = 0;
        for dy in -1..=1 {
            for dx in -1..=1 {
                n += paint[(y + dy) as usize * cols + (x + dx) as usize] as usize;
            }
        }
        n >= 5
    };
    let border = reach + 2;
    let mut out = Vec::new();
    for part in OUTLINED {
        let mask = &masks[part];
        let outside = outside(mask, cols, rows);
        let is = |x: i64, y: i64| {
            x >= 0 && y >= 0 && x < cols as i64 && y < rows as i64 && mask[y as usize * cols + x as usize]
        };
        let edge = (0..cols * rows).filter(|&i| {
            let (x, y) = ((i % cols) as i64, (i / cols) as i64);
            mask[i]
                && x >= border
                && y >= border
                && x < cols as i64 - border
                && y < rows as i64 - border
                && [i - 1, i + 1, i - cols, i + cols].into_iter().any(|j| outside[j])
        });
        for i in edge.step_by(4) {
            let (x, y) = ((i % cols) as i64, (i / cols) as i64);
            let hidden = (-2..=2).any(|dy| {
                (-2..=2).any(|dx| {
                    let j = (y + dy) as usize * cols + (x + dx) as usize;
                    masks.iter().enumerate().any(|(k, m)| k != part && m[j])
                })
            });
            if hidden {
                continue;
            }
            // Outward: away from where more of the casting is, weighted by a bell 2 px wide.
            let (mut gx, mut gy) = (0.0, 0.0);
            for dy in -7..=7i64 {
                for dx in -7..=7i64 {
                    if is(x + dx, y + dy) {
                        let w = (-((dx * dx + dy * dy) as f64) / 8.0).exp();
                        (gx, gy) = (gx - w * dx as f64, gy - w * dy as f64);
                    }
                }
            }
            let len = gx.hypot(gy);
            if len < 1e-3 {
                continue;
            }
            let n = [gx / len, gy / len];
            let spot =
                |t: i64| ((x as f64 + t as f64 * n[0]).round() as i64, (y as f64 + t as f64 * n[1]).round() as i64);
            if (-reach..=reach).any(|t| {
                let (x, y) = spot(t);
                !usable(x, y)
            }) {
                continue;
            }
            // Paint inside, none outside: the split that agrees with the most of them.
            let line: Vec<bool> = (-reach..=reach)
                .map(|t| {
                    let (x, y) = spot(t);
                    is_paint(x, y)
                })
                .collect();
            let count = line.len();
            let total = line.iter().filter(|&&v| v).count();
            let mut inside = 0;
            let (mut best, mut split) = (0, 0);
            for (k, &v) in line.iter().enumerate() {
                inside += v as usize;
                let agree = inside + (count - 1 - k) - (total - inside);
                if agree > best {
                    (best, split) = (agree, k);
                }
            }
            if (best as f64) < 0.85 * count as f64 || split < 2 || split > count - 4 {
                continue;
            }
            let near = px[part]
                .iter()
                .enumerate()
                .filter_map(|(k, q)| q.map(|q| ((q[0] - x as f64).hypot(q[1] - y as f64), k, q)))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let Some((_, k, q)) = near.filter(|n| n.0 <= 4.0) else { continue };
            // How far the paint's edge is from the casting's; the mesh's corner only carries that when the camera turns.
            let off = split as f64 - reach as f64;
            out.push(Seen { what: placed[part][k], from: q, across: n, off });
        }
    }
    out
}

/// What is outside a casting's outline, not in a hole through it.
fn outside(mask: &[bool], cols: usize, rows: usize) -> Vec<bool> {
    let mut out = vec![false; cols * rows];
    let mut todo: Vec<usize> = (0..cols)
        .flat_map(|x| [x, (rows - 1) * cols + x])
        .chain((0..rows).flat_map(|y| [y * cols, y * cols + cols - 1]))
        .collect();
    while let Some(i) = todo.pop() {
        if out[i] || mask[i] {
            continue;
        }
        out[i] = true;
        let (x, y) = (i % cols, i / cols);
        todo.extend((x > 0).then(|| i - 1));
        todo.extend((x + 1 < cols).then(|| i + 1));
        todo.extend((y > 0).then(|| i - cols));
        todo.extend((y + 1 < rows).then(|| i + cols));
    }
    out
}

/// A miss with far-off ones counting hardly more than near ones.
fn soft(miss: f64, scale: f64) -> f64 {
    miss.signum() * (1.0 + (miss / scale).powi(2)).ln().sqrt() * scale
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::INFINITY;
    }
    v.sort_by(f64::total_cmp);
    (v[(v.len() - 1) / 2] + v[v.len() / 2]) / 2.0
}

/// Levenberg–Marquardt.
fn least(mut x: DVector<f64>, misses: &dyn Fn(&DVector<f64>) -> Vec<f64>, rounds: usize) -> DVector<f64> {
    let eval = |x: &DVector<f64>| DVector::from_vec(misses(x));
    let mut r = eval(&x);
    let mut cost = r.norm_squared();
    let mut lambda = 1e-3;
    for _ in 0..rounds {
        let mut j = DMatrix::zeros(r.len(), x.len());
        for k in 0..x.len() {
            let mut q = x.clone();
            q[k] += 1e-6;
            j.set_column(k, &((eval(&q) - &r) / 1e-6));
        }
        let (jtj, g) = (j.tr_mul(&j), j.tr_mul(&r));
        let mut better = false;
        while lambda < 1e9 {
            let mut a = jtj.clone();
            (0..x.len()).for_each(|k| a[(k, k)] += lambda * jtj[(k, k)].max(1e-9));
            let Some(step) = a.lu().solve(&-&g) else { break };
            let q = &x + step;
            let rq = eval(&q);
            let cq = rq.norm_squared();
            if cq < cost {
                better = cost - cq > 1e-9 * cost;
                (x, r, cost) = (q, rq, cq);
                lambda = (lambda / 5.0).max(1e-9);
                break;
            }
            lambda *= 5.0;
        }
        if !better {
            break;
        }
    }
    x
}

fn turn3(x: &DVector<f64>, at: usize) -> V3 {
    V3::new(x[at], x[at + 1], x[at + 2])
}

/// The surveyed camera's turn, from the plate in pictures of one view, the arm at different poses in them. `guesses` are
/// cameras from elsewhere that see the arm about right, such as from its pictures; they only say where to start. `corners`
/// are those corners as marked in the picture (0..1 across, down), if they are.
pub fn aim(
    s: &Survey,
    pictures: &[ArmPicture],
    aspect: f64,
    guesses: &[&Fit],
    corners: Option<[[f64; 2]; 2]>,
) -> Result<Aim, String> {
    let still = Still::new(pictures).ok_or("The pictures are too small or not all of one size.")?;
    let far = s.corners();
    let mut seeds: Vec<(V3, [[f64; 2]; 2])> = Vec::new();
    for turn in turns_by_arm(s, pictures, aspect, guesses) {
        let here = fit_of(s, turn);
        if let (Some(a), Some(b)) = (here.project(far[0], aspect), here.project(far[1], aspect)) {
            seeds.push((turn, [a, b]));
        }
    }
    if let Some(c) = corners {
        // Any camera the right way up and looking at the robot will do to start from.
        seeds.push((guesses.first().map_or_else(|| looking_at_base(s), |g| V3::from(g.turn)), c));
    }
    let units = |uv: [f64; 2]| [uv[0] * UNIT_H * aspect, uv[1] * UNIT_H];
    let mut tries: Vec<(f32, V3)> = Vec::new();
    for (turn, seen) in seeds {
        // The surveyed camera turned to put the corners where the guess does.
        let start = least(
            DVector::from_column_slice(turn.as_slice()),
            &|x| {
                let p = s.params(turn3(x, 0));
                (0..2)
                    .flat_map(|i| {
                        let want = units(seen[i]);
                        project_params(&p, far[i], aspect, true).map_or([1e4; 2], |q| [q[0] - want[0], q[1] - want[1]])
                    })
                    .collect()
            },
            40,
        );
        // Guesses are rough and clutter can look like an edge: many aims round it, by how strong the edges are there.
        let start = Rotation3::new(turn3(&start, 0));
        let px = s.focal * still.rows as f64 / UNIT_H;
        let wide = still.cols as f64 / (aspect * still.rows as f64);
        let reach = s.side.search();
        for dx in (-reach..=reach).step_by(2) {
            for dy in (-reach..=reach).step_by(2) {
                for roll in -2..=2 {
                    let nudge = Rotation3::new(V3::y() * (dx as f64 / (px * wide)))
                        * Rotation3::new(V3::x() * (-dy as f64 / px))
                        * Rotation3::new(V3::z() * (roll as f64).to_radians());
                    let turn = (nudge * start).scaled_axis();
                    tries.push((strength(s, &s.params(turn), aspect, &still), turn));
                }
            }
        }
    }
    tries.sort_by(|a, b| b.0.total_cmp(&a.0));
    // The strongest, but not several of the same: the right one can be a lone weaker one among many round clutter.
    let apart = 4.0 * UNIT_H / (s.focal * still.rows as f64);
    let mut picked: Vec<(f32, V3)> = Vec::new();
    for t in tries {
        let turn = Rotation3::new(t.1);
        if picked.iter().all(|p| turn.angle_to(&Rotation3::new(p.1)) > apart) {
            picked.push(t);
        }
        if picked.len() == 40 {
            break;
        }
    }
    let found: Vec<(f32, V3, f64, [usize; 3])> = picked
        .into_iter()
        .filter_map(|(_, turn)| {
            let (turn, off, edges) = settle(s, turn, aspect, &still)?;
            Some((strength(s, &s.params(turn), aspect, &still), turn, off, edges))
        })
        .collect();
    // Clutter, such as a snowy plank, can be stronger than the plate and nearly as straight. Where more than one aim fits
    // the plate, the arm tells which is right: it is several pixels off in the others.
    let top = found.iter().map(|f| f.0).fold(f32::NEG_INFINITY, f32::max);
    let mut aims: Vec<Aim> = Vec::new();
    for (_, turn, plate_px, edges) in found.into_iter().filter(|f| f.0 > 0.75 * top) {
        // Those that ended up in the same place count once, as the one that fits best.
        let same = |a: &Aim| Rotation3::new(V3::from(a.fit.turn)).angle_to(&Rotation3::new(turn)) < apart / 2.0;
        let fit = Fit { plate: Some(plate_px), ..fit_of(s, turn) };
        let aim = Aim { fit, plate_px, arm_px: f64::INFINITY, arm_points: 0, edges, side: s.side };
        match aims.iter_mut().find(|a| same(a)) {
            Some(a) if a.plate_px > plate_px => *a = aim,
            Some(_) => {}
            None => aims.push(aim),
        }
    }
    for a in &mut aims {
        (a.arm_px, a.arm_points) = arm_off(&s.params(V3::from(a.fit.turn)), pictures, aspect);
    }
    let rank = |a: &Aim| {
        (!a.plate_fits(), a.arm_points < LEAST_ARM_POINTS, if a.plate_fits() { a.arm_px } else { a.plate_px })
    };
    aims.into_iter()
        .min_by(|a, b| {
            let (a, b) = (rank(a), rank(b));
            (a.0, a.1).cmp(&(b.0, b.1)).then(a.2.total_cmp(&b.2))
        })
        .ok_or_else(|| "The plate's edges were not found in the pictures.".into())
}

fn fit_of(s: &Survey, turn: V3) -> Fit {
    Fit {
        turn: turn.into(),
        at: s.at,
        focal: s.focal,
        bend: s.bend,
        misses: vec![],
        rms: 0.0,
        version: FIT_VERSION,
        arm: None,
        plate: None,
    }
}

/// How far off the arm's outline is for a camera (px, median), and at how many points.
fn arm_off(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64) -> (f64, usize) {
    let all = super::on_all_cores(pictures, |pic| arm_outline(pic, p, aspect, ARM_REACH), &|_| {});
    let mut counts = [0usize; ARM_REACH as usize + 1];
    all.iter().flatten().for_each(|e| counts[(e.off.abs().round() as usize).min(ARM_REACH as usize)] += 1);
    let n: usize = counts.iter().sum();
    // Edges are found to whole pixels: the median as if each were spread evenly over its own.
    let half = n as f64 / 2.0;
    let mut below = 0.0;
    for (k, &count) in counts.iter().enumerate().filter(|(_, c)| **c > 0) {
        let count = count as f64;
        if below + count >= half {
            let (from, wide) = if k == 0 { (0.0, 0.5) } else { (k as f64 - 0.5, 1.0) };
            return (from + wide * (half - below) / count, n);
        }
        below += count;
    }
    (f64::INFINITY, n)
}

/// The surveyed camera turned to see the arm about where another camera does, which may be in another place.
fn turn_like(s: &Survey, guess: &Fit, pictures: &[ArmPicture], aspect: f64) -> V3 {
    let seen: Vec<(V3, [f64; 2])> = pictures
        .iter()
        .flat_map(|p| p.arm.iter().step_by(15))
        .filter_map(|&x| {
            let [u, v] = guess.project(x, aspect)?;
            Some((x, [u * UNIT_H * aspect, v * UNIT_H]))
        })
        .collect();
    let misses = |x: &DVector<f64>| -> Vec<f64> {
        let p = s.params(turn3(x, 0));
        let miss = |&(x, want): &(V3, [f64; 2])| {
            project_params(&p, x, aspect, true).map_or([1e4; 2], |q| [q[0] - want[0], q[1] - want[1]])
        };
        seen.iter().flat_map(miss).collect()
    };
    turn3(&least(DVector::from_column_slice(&guess.turn), &misses, 30), 0)
}

/// The surveyed camera aimed by the arm's outline alone, its place and lens kept. For when the plate does not bear the aim
/// out, as after things were moved on the ground round it: the place is still known, which the arm alone can get wrong.
pub struct ArmAim {
    pub fit: Fit,
    /// How far off the arm's outline is (px, median), and at how many points.
    pub arm_px: f64,
    pub arm_points: usize,
}

impl ArmAim {
    /// Nothing else bears this aim out, so it takes more of the outline than beside the plate.
    pub fn good(&self) -> bool {
        self.arm_px <= MOST_ARM_PX && self.arm_points >= 3 * LEAST_ARM_POINTS && super::believable(&self.fit)
    }

    pub fn describe(&self) -> String {
        format!("arm outline {:.1} px off at {} points", self.arm_px, self.arm_points)
    }
}

/// The best aim of the surveyed camera by the arm's outline; `guesses` as for [`aim`]. None when the arm is not seen.
pub fn aim_by_arm(s: &Survey, pictures: &[ArmPicture], aspect: f64, guesses: &[&Fit]) -> Option<ArmAim> {
    turns_by_arm(s, pictures, aspect, guesses)
        .into_iter()
        .map(|turn| {
            let (arm_px, arm_points) = arm_off(&s.params(turn), pictures, aspect);
            ArmAim { fit: fit_of(s, turn), arm_px, arm_points }
        })
        .min_by(|a, b| (!a.good()).cmp(&!b.good()).then(a.arm_px.total_cmp(&b.arm_px)))
}

/// How far off the arm's outline is for any camera (px, median).
pub fn outline_off(fit: &Fit, pictures: &[ArmPicture], aspect: f64) -> f64 {
    arm_off(&super::params(fit), pictures, aspect).0
}

/// Which ways the surveyed camera may look, by the arm's outline: from each guess, and from the arm's yellow. The place is
/// known, so the yellow only has to say which way the camera looks from there. That holds where the arm alone cannot place
/// the camera, or places it wrong, as with covers over much of it: then there is no guess, or a poor one.
fn turns_by_arm(s: &Survey, pictures: &[ArmPicture], aspect: f64, guesses: &[&Fit]) -> Vec<V3> {
    guesses
        .iter()
        .map(|g| turn_like(s, g, pictures, aspect))
        .chain(turn_by_yellow(s, pictures, aspect))
        .map(|turn| turn_by_arm(s, turn, pictures, aspect))
        .collect()
}

/// Which way the surveyed camera looks, from where the arm's yellow is in the pictures: looked for all round the robot's
/// base, then fitted. None when the pictures show no arm.
fn turn_by_yellow(s: &Survey, pictures: &[ArmPicture], aspect: f64) -> Option<V3> {
    /// How far round the base it is looked for, and in what steps, as shares of the picture's height.
    const ROUND: i32 = 8;
    const STEP: f64 = 0.06;
    let covering = super::with_cover(pictures, aspect);
    if covering.iter().all(|p| p.arm.is_empty() || p.cover.is_empty()) {
        return None;
    }
    let misses = |turn: V3, reach: f32| -> Vec<f64> {
        let p = s.params(turn);
        let mut out = Vec::new();
        for pic in &covering {
            pic.misses(&p, aspect, reach, &mut out);
            pic.uncovered(&p, aspect, reach, &mut out);
        }
        out
    };
    let cost = |turn: V3, reach: f32| misses(turn, reach).iter().map(|m| m * m).sum::<f64>();
    let ahead = Rotation3::new(looking_at_base(s));
    let angle = STEP * UNIT_H / s.focal;
    let around: Vec<V3> = (-ROUND..=ROUND)
        .flat_map(|x| (-ROUND..=ROUND).map(move |y| (x as f64 * angle, y as f64 * angle)))
        .map(|(x, y)| (Rotation3::new(V3::y() * x) * Rotation3::new(V3::x() * y) * ahead).scaled_axis())
        .collect();
    let mut tried: Vec<(V3, f64)> = super::on_all_cores(&around, |&t| (t, cost(t, super::FAR_MOST)), &|_| {});
    tried.sort_by(|a, b| a.1.total_cmp(&b.1));
    tried.truncate(6);
    let fitted = super::on_all_cores(
        &tried,
        |&(turn, _)| {
            let mut x = DVector::from_column_slice(turn.as_slice());
            for reach in [super::FAR_MOST, super::ARM_FAR] {
                x = least(x, &|x| misses(turn3(x, 0), reach), 20);
            }
            let turn = turn3(&x, 0);
            (turn, cost(turn, super::ARM_FAR))
        },
        &|_| {},
    );
    fitted.into_iter().filter(|f| f.1.is_finite()).min_by(|a, b| a.1.total_cmp(&b.1)).map(|f| f.0)
}

/// From a turn that is about right, the one that fits the arm's outline best: a start for the plate.
fn turn_by_arm(s: &Survey, mut turn: V3, pictures: &[ArmPicture], aspect: f64) -> V3 {
    for round in 0..8 {
        let reach = if round < 5 { 14 } else { 7 };
        let seen = super::on_all_cores(pictures, |pic| arm_outline(pic, &s.params(turn), aspect, reach), &|_| {});
        let misses = |x: &DVector<f64>| -> Vec<f64> {
            let p = s.params(turn3(x, 0));
            let miss = |pic: &ArmPicture, e: &Seen<V3>| e.miss(pixel(&p, e.what, aspect, pic.cols, pic.rows));
            pictures.iter().zip(&seen).flat_map(|(pic, es)| es.iter().map(move |e| soft(miss(pic, e), 1.5))).collect()
        };
        if seen.iter().map(Vec::len).sum::<usize>() < LEAST_ARM_POINTS / 2 {
            break;
        }
        turn = turn3(&least(DVector::from_column_slice(turn.as_slice()), &misses, 15), 0);
    }
    turn
}

/// The turn that looks from the camera to the robot's base, upright.
fn looking_at_base(s: &Survey) -> V3 {
    let ahead = (V3::new(0.0, 0.0, 0.67) - V3::from(s.at)).normalize();
    let right = ahead.cross(&V3::z()).normalize();
    let down = ahead.cross(&right);
    super::turn_of(&nalgebra::Matrix3::from_rows(&[right.transpose(), down.transpose(), ahead.transpose()]))
}

/// From a turn that is nearly right, the one that puts the plate's edges where the picture has them; how far off they
/// still are, and how many spots were found on each.
fn settle(s: &Survey, mut turn: V3, aspect: f64, still: &Still) -> Option<(V3, f64, [usize; 3])> {
    let mut last = None;
    for round in 0..6 {
        let seen = snap(s, &s.params(turn), aspect, still, if round < 2 { 5 } else { 3 });
        let mut edges = [0usize; 3];
        seen.iter().for_each(|e| edges[e.what.0] += 1);
        if edges.iter().filter(|&&n| n >= LEAST_ON_EDGE).count() < 2 {
            return None;
        }
        // Each edge counts the same, however many spots are seen on it.
        let weight = edges.map(|n| (30.0 / n.max(1) as f64).sqrt());
        let misses = |x: &DVector<f64>| -> Vec<f64> {
            let p = s.params(turn3(x, 0));
            seen.iter().map(|e| e.miss(pixel(&p, s.spot(e.what), aspect, still.cols, still.rows))).collect()
        };
        let x = least(
            DVector::from_column_slice(turn.as_slice()),
            &|x| misses(x).iter().zip(&seen).map(|(m, e)| soft(weight[e.what.0] * m, 1.0)).collect(),
            15,
        );
        turn = turn3(&x, 0);
        last = Some((turn, median(misses(&x).into_iter().map(f64::abs).collect()), edges));
    }
    last
}

/// Pictures of one view for [`survey`], and a camera that is about right for them, such as from the arm alone.
pub struct View<'a> {
    pub pictures: &'a [ArmPicture],
    pub guess: Fit,
}

/// What [`survey`] found, and each view as it is seen by that.
pub struct Surveyed {
    pub survey: Survey,
    pub views: Vec<Result<Aim, String>>,
}

impl Surveyed {
    /// How many views the plate and the arm agree in.
    pub fn good(&self) -> usize {
        self.views.iter().flatten().filter(|a| a.good()).count()
    }
}

/// Where the plate and the camera are, from views that differ only by the camera's turn. `start` gives about where the
/// plate is, and the lens, which is kept: the pictures alone would trade it for the distance.
pub fn survey(start: &Survey, views: &[View], aspect: f64) -> Result<Surveyed, String> {
    const ROUNDS: usize = 18;
    /// How well the plate is known (m; half as many radians).
    const PLATE_KNOWN: f64 = 0.02;
    let n = views.len();
    if n == 0 {
        return Err("No pictures to survey the plate from.".into());
    }
    let stills: Vec<Still> = views
        .iter()
        .map(|v| Still::new(v.pictures))
        .collect::<Option<_>>()
        .ok_or("The pictures are too small or not all of one size.")?;
    let mut s = start.clone();
    s.at = std::array::from_fn(|k| median(views.iter().map(|v| v.guess.at[k]).collect()));
    // One place for all the cameras, each turned to look at the arm where its own guess saw it.
    let mut turns: Vec<V3> = views.iter().map(|v| turn_like(&s, &v.guess, v.pictures, aspect)).collect();
    let pack = |s: &Survey, turns: &[V3]| {
        let mut x = vec![s.at[0], s.at[1], s.at[2], s.x_far, s.y_left, s.y_right, s.turn, s.x_near];
        turns.iter().for_each(|t| x.extend(t.iter()));
        DVector::from_vec(x)
    };
    let unpack = |x: &DVector<f64>| {
        let s = Survey {
            at: [x[0], x[1], x[2]],
            x_far: x[3],
            y_left: x[4],
            y_right: x[5],
            turn: x[6],
            x_near: x[7],
            ..start.clone()
        };
        (s, (0..n).map(|i| turn3(x, 8 + 3 * i)).collect::<Vec<_>>())
    };
    let mut used = vec![true; n];
    for round in 0..ROUNDS {
        let early = round < 6;
        // A view can catch on clutter near an edge: look again from afresh once the plate and the camera are nearly right.
        if round == 8 || round == 12 {
            for i in 0..n {
                let here = fit_of(&s, turns[i]);
                let found = aim(&s, views[i].pictures, aspect, &[&here, &views[i].guess], None);
                // One that still does not fit says nothing about the plate, and would only pull it away.
                used[i] = false;
                if let Ok(a) = found
                    && a.plate_fits()
                {
                    turns[i] = V3::from(a.fit.turn);
                    used[i] = true;
                }
            }
            if !used.contains(&true) {
                return Err("The plate's edges were not found in any of the views.".into());
            }
        }
        let jobs: Vec<(usize, &ArmPicture)> = views
            .iter()
            .enumerate()
            .filter(|(i, _)| used[*i])
            .flat_map(|(i, v)| v.pictures.iter().map(move |p| (i, p)))
            .collect();
        let reach = if early { 12 } else { 6 };
        let found = super::on_all_cores(&jobs, |(i, p)| arm_outline(p, &s.params(turns[*i]), aspect, reach), &|_| {});
        let mut arm: Vec<Vec<Seen<V3>>> = (0..n).map(|_| Vec::new()).collect();
        jobs.iter().zip(found).for_each(|((i, _), e)| arm[*i].extend(e));
        // The arm first, so that the plate is about where it is looked for.
        let plate: Vec<Vec<Seen<Spot>>> = (0..n)
            .map(|i| {
                if round < 4 || !used[i] {
                    return Vec::new();
                }
                snap(&s, &s.params(turns[i]), aspect, &stills[i], if early { 8 } else { 4 })
            })
            .collect();
        let x = least(
            pack(&s, &turns),
            &|x| {
                let (s, turns) = unpack(x);
                let mut out = Vec::new();
                for i in 0..n {
                    let p = s.params(turns[i]);
                    let (cols, rows) = (stills[i].cols, stills[i].rows);
                    // A view's outlines share their errors, so they count as about 60 points together.
                    let w = (60.0 / arm[i].len().max(1) as f64).sqrt();
                    out.extend(arm[i].iter().map(|e| w * soft(e.miss(pixel(&p, e.what, aspect, cols, rows)), 1.5)));
                    out.extend(
                        plate[i].iter().map(|e| 0.7 * soft(e.miss(pixel(&p, s.spot(e.what), aspect, cols, rows)), 1.5)),
                    );
                }
                // About where it is known to be: the plate does not move, and left free it drifts together with the camera,
                // which the tool then shows by several pixels.
                out.extend([
                    (s.x_far - start.x_far) / PLATE_KNOWN,
                    (s.y_left - start.y_left) / PLATE_KNOWN,
                    (s.y_right - start.y_right) / PLATE_KNOWN,
                    (s.x_near - start.x_near) / PLATE_KNOWN,
                    (s.turn - start.turn) / (PLATE_KNOWN / 2.0),
                ]);
                out
            },
            15,
        );
        (s, turns) = unpack(&x);
        if !s.sane() {
            return Err("The plate could not be told apart from its surroundings.".into());
        }
    }
    let views =
        (0..n).map(|i| aim(&s, views[i].pictures, aspect, &[&fit_of(&s, turns[i]), &views[i].guess], None)).collect();
    Ok(Surveyed { survey: s, views })
}

/// Views needed for a survey to be trusted: from one alone the camera came out up to 24 cm off with nothing showing it.
pub const LEAST_VIEWS: usize = 3;

/// [`survey`] from sets of pictures of one camera, newest first, each from another calibration. Only a survey that the
/// plate and the arm agree with in every view is taken, so older sets, perhaps from before the camera was moved, are left
/// out until they do. Gives the survey and how many sets it is from.
pub fn survey_again(
    start: &Survey,
    sets: &[(Vec<ArmPicture>, f64)],
    tell: &(dyn Fn(f32) + Sync),
) -> Result<(Survey, usize), String> {
    let Some(&(_, aspect)) = sets.first() else { return Err("There are no pictures of this camera.".into()) };
    let sets: Vec<&Vec<ArmPicture>> = sets.iter().filter(|s| (s.1 - aspect).abs() < 0.01).map(|s| &s.0).collect();
    if sets.len() < LEAST_VIEWS {
        return Err(format!(
            "There are {} saved calibrations of this camera with this lens, and {LEAST_VIEWS} are needed.",
            sets.len()
        ));
    }
    let count = sets.len() as f32;
    let fov = Some(2.0 * (UNIT_H / 2.0 / start.focal).atan().to_degrees());
    let mut views = Vec::new();
    for (i, pictures) in sets.into_iter().enumerate() {
        let found = super::solve_from_pictures(pictures, aspect, fov, &|f| tell((i as f32 + f) / count * 0.8));
        if let Some(guess) = found.fit {
            views.push(View { pictures, guess });
        }
    }
    let mut why = "The arm was not found well enough in the saved pictures.".to_owned();
    for n in (LEAST_VIEWS..=views.len()).rev() {
        let found = match survey(start, &views[..n], aspect) {
            Ok(f) => f,
            Err(e) => {
                why = e;
                continue;
            }
        };
        if found.good() < n {
            why = format!("The plate and the arm agree in only {} of the newest {n} calibrations.", found.good());
            continue;
        }
        tell(1.0);
        return Ok((found.survey, n));
    }
    Err(why)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::{Joints, forward};
    use crate::reader::Frame;

    const ASPECT: f64 = 4.0 / 3.0;
    const POSES: [Joints; 6] = [
        [0.70, -0.2, 0.4, 0.0, 1.3, 0.7],
        [0.45, 0.1, 0.3, 0.0, 1.1, 0.4],
        [0.20, 0.3, 0.2, 0.0, 1.0, 0.2],
        [-0.05, -0.2, 0.6, 0.0, 0.9, 0.0],
        [-0.30, 0.2, 0.4, 0.0, 1.2, -0.3],
        [-0.55, 0.0, 0.5, 0.0, 1.1, -0.5],
    ];

    /// The surveyed camera turned a little away from looking at the base.
    fn turned(s: &Survey, right: f64, down: f64) -> Fit {
        let nudge = Rotation3::new(V3::y() * -right.to_radians()) * Rotation3::new(V3::x() * down.to_radians());
        fit_of(s, (nudge * Rotation3::new(looking_at_base(s))).scaled_axis())
    }

    /// Gravel with the plate on it, and the painted arm at joints `q`, as `fit` sees them.
    fn picture(s: &Survey, fit: &Fit, q: Joints) -> ArmPicture {
        let (cols, rows) = (640, 360);
        let mut dice = 12345u32;
        let mut frame = Frame { w: cols, h: rows, bgra: Vec::with_capacity(cols * rows * 4) };
        for i in 0..cols * rows {
            dice = dice.wrapping_mul(1664525).wrapping_add(1013904223);
            let noise = (dice >> 24) as f64 / 255.0;
            let (u, v) = (((i % cols) as f64 + 0.5) / cols as f64, ((i / cols) as f64 + 0.5) / rows as f64);
            let (from, dir) = fit.ray([u, v], ASPECT);
            let hit = from - dir * ((from.z - s.z) / dir.z);
            let (sin, cos) = s.turn.sin_cos();
            let (x, y) = (cos * hit.x + sin * hit.y, cos * hit.y - sin * hit.x);
            let on = dir.z < 0.0 && (s.x_far..s.x_near).contains(&x) && (s.y_left..s.y_right).contains(&y);
            let c = if on { [140.0 + 6.0 * noise, 130.0, 120.0] } else { [30.0 + 110.0 * noise; 3] };
            frame.bgra.extend([c[2] as u8, c[1] as u8, c[0] as u8, 255]);
        }
        let frames = crate::model::part_frames(&forward(&q));
        let p = super::super::params(fit);
        for (k, part) in CASTINGS.iter().enumerate() {
            let corners: Vec<_> =
                part.iter().map(|v| pixel(&p, (frames[k] * v.push(1.0)).xyz(), ASPECT, cols, rows)).collect();
            for (i, _) in cover(&corners, cols, rows).iter().enumerate().filter(|(_, on)| **on) {
                let c = if k == 0 || k == 6 { [60, 60, 60, 255] } else { [24, 186, 222, 255] };
                frame.bgra[i * 4..i * 4 + 4].copy_from_slice(&c);
            }
        }
        ArmPicture::new(&frame, q).expect("the arm is in view")
    }

    fn flange_off(a: &Fit, b: &Fit) -> f64 {
        let off = POSES.iter().map(|q| {
            let x = forward(q).frames[6].fixed_view::<3, 1>(0, 3).into_owned();
            let (a, b) = (a.project(x, ASPECT).expect("seen"), b.project(x, ASPECT).expect("seen"));
            ((a[0] - b[0]) * 640.0).hypot((a[1] - b[1]) * 360.0)
        });
        median(off.collect())
    }

    #[test]
    fn the_plate_gives_the_cameras_turn() {
        let s = Survey::camera_1();
        let truth = turned(&s, 2.0, 3.0);
        let pictures: Vec<_> = POSES.iter().map(|q| picture(&s, &truth, *q)).collect();
        // From a camera that is off in both its place and its turn.
        let mut guess = turned(&s, 3.5, 2.0);
        guess.at[2] -= 0.2;
        let a = aim(&s, &pictures, ASPECT, &[&guess], None).expect("found");
        assert!(a.good(), "{}", a.describe());
        assert!(flange_off(&a.fit, &truth) < 1.5, "{:.2} px", flange_off(&a.fit, &truth));
        assert!(super::super::believable(&a.fit));
        // And from its far corners clicked, without any camera.
        let clicked = s.corners().map(|x| {
            let [u, v] = truth.project(x, ASPECT).expect("in view");
            [u + 5.0 / 640.0, v - 4.0 / 360.0]
        });
        let a = aim(&s, &pictures, ASPECT, &[], Some(clicked)).expect("found");
        assert!(a.good() && flange_off(&a.fit, &truth) < 1.5, "{}", a.describe());
    }

    /// As when the ground round the plate changed: the arm's outline alone aims the camera from its known place, and does not
    /// take a camera that stands elsewhere.
    #[test]
    fn the_arm_aims_a_camera_whose_place_is_known() {
        for (s, right, down) in [(Survey::camera_1(), 2.0, 3.0), (Survey::camera_2(), 0.9, -0.6)] {
            let truth = turned(&s, right, down);
            let pictures: Vec<_> = POSES.iter().map(|q| picture(&s, &truth, *q)).collect();
            let a = aim_by_arm(&s, &pictures, ASPECT, &[]).expect("the arm is seen");
            assert!(a.good() && flange_off(&a.fit, &truth) < 1.5, "{}", a.describe());
            assert!(a.fit.plate.is_none());
            let away = (V3::from(s.at) - V3::new(0.0, 0.0, 0.67)) * 0.15;
            let moved = Survey { at: (V3::from(s.at) + away).into(), ..s.clone() };
            let a = aim_by_arm(&moved, &pictures, ASPECT, &[]).expect("the arm is seen");
            assert!(!a.good(), "{}", a.describe());
        }
    }

    /// As when the arm's pictures gave no camera: the place is known, so the way it looks is found from there.
    #[test]
    fn the_plate_is_found_without_a_camera_to_start_from() {
        // Camera 2's made-up gravel puts it off by more, as in its own test below.
        for (s, right, down, most) in [(Survey::camera_1(), 2.0, 3.0, 1.5), (Survey::camera_2(), 0.9, -0.6, 3.0)] {
            let truth = turned(&s, right, down);
            let pictures: Vec<_> = POSES.iter().map(|q| picture(&s, &truth, *q)).collect();
            let a = aim(&s, &pictures, ASPECT, &[], None).expect("found");
            let off = flange_off(&a.fit, &truth);
            assert!(a.good() && off < most, "{:?}: {off:.2} px. {}", s.side, a.describe());
        }
    }

    #[test]
    fn the_plate_gives_camera_2s_turn() {
        let s = Survey::camera_2();
        let truth = turned(&s, 0.3, 0.2);
        let pictures: Vec<_> = POSES.iter().map(|q| picture(&s, &truth, *q)).collect();
        let mut guess = turned(&s, 0.0, 0.0);
        guess.at[2] += 0.5;
        let a = aim(&s, &pictures, ASPECT, &[&guess], None).expect("found");
        assert!(a.good(), "{}", a.describe());
        // Made-up gravel bleeds about 1 px over the edges, and this camera sees none that would cancel it. The real
        // survey was made with edges found the same way, so it has that in it.
        assert!(flange_off(&a.fit, &truth) < 3.0, "{:.2} px", flange_off(&a.fit, &truth));
        assert!(super::super::believable(&a.fit));
    }

    /// The robot is bolted to the plate, so the plate drawn is right under its base, and what each camera knows of the
    /// plate must lie about on it in that camera's picture.
    #[test]
    fn the_plate_is_under_the_base_where_the_cameras_have_it() {
        let drawn = corners();
        assert!(drawn.iter().all(|c| c.z == 0.0), "{drawn:?}");
        for (s, most) in [(Survey::camera_1(), 3.0), (Survey::camera_2(), 9.0)] {
            let eye = V3::from(s.at);
            // The middle of each edge the camera goes by, against the nearest drawn edge, as they look from there.
            for [a, b] in s.outline() {
                let to = ((a + b) / 2.0 - eye).normalize();
                let angle = (0..4)
                    .map(|i| (drawn[i] - eye).cross(&(drawn[(i + 1) % 4] - eye)).normalize().dot(&to).abs().asin())
                    .fold(f64::INFINITY, f64::min);
                let off = angle * s.focal * 360.0 / super::super::UNIT_H;
                assert!(off < most, "{:?}: the edge {a:?} to {b:?} is {off:.1} px off", s.side);
            }
        }
    }

    #[test]
    fn a_camera_that_was_moved_is_not_taken() {
        let s = Survey::camera_1();
        for by in [[0.3, 0.0, 0.0], [0.0, 0.3, 0.0], [0.0, 0.0, 0.3]] {
            let mut moved = s.clone();
            (0..3).for_each(|k| moved.at[k] += by[k]);
            let truth = turned(&moved, 1.0, 3.0);
            let pictures: Vec<_> = POSES.iter().map(|q| picture(&s, &truth, *q)).collect();
            if let Ok(a) = aim(&s, &pictures, ASPECT, &[&truth], None) {
                assert!(!a.good(), "moved by {by:?}: {}", a.describe());
            }
        }
    }

    #[test]
    fn a_survey_finds_the_plate_and_the_camera() {
        let s = Survey::camera_1();
        let sets: Vec<(Fit, Vec<ArmPicture>)> = [(0.0, 2.0), (3.0, 4.0), (-2.0, 3.0)]
            .map(|(right, down)| {
                let truth = turned(&s, right, down);
                let pictures = POSES.iter().map(|q| picture(&s, &truth, *q)).collect();
                (truth, pictures)
            })
            .into();
        let start =
            Survey { x_far: s.x_far + 0.05, y_left: s.y_left - 0.06, y_right: s.y_right + 0.04, turn: 0.0, ..s };
        let views: Vec<View> = sets
            .iter()
            .map(|(truth, pictures)| {
                let mut guess = truth.clone();
                guess.at[0] += 0.15;
                guess.at[2] -= 0.15;
                View { pictures, guess }
            })
            .collect();
        let found = survey(&start, &views, ASPECT).expect("surveyed");
        let (got, want) = (&found.survey, Survey::camera_1());
        assert_eq!(found.good(), 3);
        for ((truth, _), view) in sets.iter().zip(&found.views) {
            let view = view.as_ref().expect("found");
            let off = flange_off(&view.fit, truth);
            assert!(off < 0.5, "the flange is {off:.2} px off; {}", view.describe());
        }
        let off = (V3::from(got.at) - V3::from(want.at)).norm();
        assert!(off < 0.05, "the camera is {off:.3} m off: {got:?}");
        for (a, b) in [(got.x_far, want.x_far), (got.y_left, want.y_left), (got.y_right, want.y_right)] {
            // Looking this low, 1 cm of the camera's height is as much as 3 cm of where the plate lies: the pictures fix
            // the two together, which is all that aiming needs.
            assert!((a - b).abs() < 0.05, "an edge is at {a:.3}, not {b:.3}");
        }
    }

    /// Which of the calibrations are enough for a survey, judged by the flange in all of them. R08_SETS as below.
    #[test]
    #[ignore = "needs real pictures"]
    fn real_calibrations_survey_the_plate() {
        let folder = std::env::var("R08_SETS").expect("R08_SETS");
        let mut dirs: Vec<_> = std::fs::read_dir(folder).unwrap().map(|d| d.unwrap().path()).collect();
        dirs.sort();
        let sets: Vec<_> = dirs.iter().map(|d| super::super::load_pictures(d).unwrap()).collect();
        let aspect = sets[0].1;
        let guesses: Vec<Fit> = sets
            .iter()
            .map(|(p, aspect, fov)| super::super::solve_from_pictures(p, *aspect, *fov, &|_| {}).fit.expect("a camera"))
            .collect();
        let s = Survey::camera_1();
        let known: Vec<Aim> =
            sets.iter().zip(&guesses).map(|(p, g)| aim(&s, &p.0, aspect, &[g], None).expect("found")).collect();
        for picked in (0u32..1 << sets.len()).filter(|b| b.count_ones() as usize >= LEAST_VIEWS) {
            let which: Vec<usize> = (0..sets.len()).filter(|i| picked >> i & 1 == 1).collect();
            let views: Vec<_> =
                which.iter().map(|&i| View { pictures: &sets[i].0, guess: guesses[i].clone() }).collect();
            let found = match survey(&s, &views, aspect) {
                Ok(f) => f,
                Err(e) => {
                    println!("{which:?}: {e}");
                    continue;
                }
            };
            let off = (V3::from(found.survey.at) - V3::from(s.at)).norm();
            let worst = sets.iter().zip(&guesses).zip(&known).map(|((p, g), k)| {
                aim(&found.survey, &p.0, aspect, &[g], None).map_or(f64::INFINITY, |a| flange_off(&a.fit, &k.fit))
            });
            let worst = worst.fold(0.0, f64::max);
            let taken = found.good() == which.len();
            println!("{which:?}: taken {taken}, {off:.3} m off, flange at most {worst:.1} px off");
            assert!(!taken || worst < 6.0);
        }
    }

    /// On real pictures: R08_SETS is a folder of picture sets, each named after its camera, with its `pictures.json`.
    #[test]
    #[ignore = "needs real pictures"]
    fn real_cameras_moved_or_zoomed() {
        let folder = std::env::var("R08_SETS").expect("R08_SETS");
        let mut dirs: Vec<_> = std::fs::read_dir(folder).unwrap().map(|d| d.unwrap().path()).collect();
        dirs.sort();
        let (mut taken, mut tried) = (0, 0);
        for dir in dirs {
            let second = dir.to_string_lossy().ends_with("Camera-2");
            let s = if second { Survey::camera_2() } else { Survey::camera_1() };
            let (pictures, aspect, fov) = super::super::load_pictures(&dir).unwrap();
            let guess = super::super::solve_from_pictures(&pictures, aspect, fov, &|_| {}).fit.expect("a first camera");
            let right = aim(&s, &pictures, aspect, &[&guess], None).unwrap();
            println!("{}: {}", dir.display(), right.describe());
            assert!(right.good());
            for (by, zoom) in [
                ([0.1, 0.0, 0.0], 1.0),
                ([0.0, 0.1, 0.0], 1.0),
                ([0.0, 0.0, 0.1], 1.0),
                ([0.3, 0.0, 0.0], 1.0),
                ([0.0, 0.3, 0.0], 1.0),
                ([0.0, 0.0, 0.3], 1.0),
                ([0.0; 3], 1.03),
                ([0.0; 3], 1.1),
            ] {
                let mut other = s.clone();
                (0..3).for_each(|k| other.at[k] += by[k]);
                other.focal *= zoom;
                let a = aim(&other, &pictures, aspect, &[&guess], None);
                tried += 1;
                taken += a.as_ref().is_ok_and(Aim::good) as usize;
                println!(
                    "  {by:?} zoom {zoom}: {}",
                    a.map_or_else(|e| e, |a| format!("{} {}", a.good(), a.describe()))
                );
            }
            let alone = survey(&s, &[View { pictures: &pictures, guess }], aspect);
            match alone {
                Ok(f) => println!(
                    "  surveyed alone: {} good, {:.3} m off, {:?}",
                    f.good(),
                    (V3::from(f.survey.at) - V3::from(s.at)).norm(),
                    f.survey
                ),
                Err(e) => println!("  surveyed alone: {e}"),
            }
        }
        println!("{taken} of {tried} wrong cameras taken");
    }
}
