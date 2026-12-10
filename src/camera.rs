//! The stream's cameras: where each one is and how it sees, worked out from the spike's tip clicked in its picture at
//! poses the panel reads out. Then the twin can be drawn on the picture. No I/O.
//!
//! A camera is a pinhole with square pixels, its centre in the middle of the picture, and one term of radial lens
//! bending. Points are in the base frame (metres); a spot in the picture is a fraction of its width and height, so a
//! stream that changes quality keeps its calibration.
use crate::kinematics::{Joints, forward, pose_of, world_to_base};
use crate::reader::Frame;
use nalgebra::{DMatrix, DVector, Matrix3, Matrix3x4, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, LazyLock};

type V3 = Vector3<f64>;

/// Clicks needed before a camera can be worked out: this many at the tip, and this many numbers in all (two for a click
/// at the tip, one for a joint). Its lens bending needs more.
pub const MIN_TIPS: usize = 4;
const MIN_NUMBERS: usize = 12;
const BEND_NUMBERS: usize = 16;
/// Fits made in an older way are worked out again.
const FIT_VERSION: u32 = 2;
/// How far along a joint's axis its line in the picture is taken, each way (m).
const AXIS_REACH: f64 = 0.4;
/// Pictures of the arm standing still: how many clicks each counts as, how far off a point of the arm counts at most
/// (cells: a cell is 1/[`CELL_ROWS`] of the picture's height, whatever the picture's own size), and the small picture's
/// height.
const PICTURE_WEIGHT: f64 = 6.0;
const ARM_FAR: f32 = 6.0;
/// How far from yellow is measured at all (cells): finding a camera from the pictures alone starts with this much
/// reach, so that a first guess well off still feels the arm, then narrows to ARM_FAR.
const FAR_MOST: f32 = 40.0;
/// Pictures needed to find a camera from them alone, and the share of the arm it must then put near yellow: within
/// NEAR_CELLS of it. Not all of it can be: the real arm has dark motors and covers where the model is yellow, and things
/// hang on it.
pub const AUTO_PICTURES: usize = 6;
const AUTO_NEAR_YELLOW: f64 = 0.5;
pub const NEAR_CELLS: f32 = 2.0;
/// Pictures of the arm are kept this many rows high: half of a 720p stream, fine enough to tell a few pixels apart.
const ARM_ROWS: usize = 360;
/// How far off things are measured in: cells of a picture this high, which is how high they were kept at first.
const CELL_ROWS: usize = 144;
/// A point of the model that lands off the yellow in at least this share of the pictures that show it is taken to be
/// hidden on the real robot: under a cover, a black motor or a cable. At most this share of the arm's points is.
const HIDDEN_OFF: f64 = 0.7;
const MOST_HIDDEN: f64 = 0.4;
/// Height of the picture in the units the fit works in.
const UNIT_H: f64 = 1000.0;
/// Side of the small picture that recognises a camera's view.
const THUMB: (usize, usize) = (32, 18);
/// How alike a picture must be to a camera's own to be taken as that camera's view.
pub const SAME_VIEW: f64 = 0.8;
/// How strongly the fit keeps the camera upright: pixels per unit of sideways tilt (1° is about 1 px).
const UPRIGHT: f64 = 55.0;
/// The stream's cameras (a 1/2.8" sensor, 5.6 × 3.15 mm for a 16:9 picture, behind a 4.7–94 mm zoom lens) see at
/// most 37° high, fully zoomed out. A little more is allowed for the lens's tolerance. A camera that sees more or less
/// than this high, or is closer than this to the robot's base, is not believed.
const FOV_DEG: (f64, f64) = (5.0, 38.5);
const NEAREST_M: f64 = 1.5;
/// A camera is above the floor, which is the base frame's z = 0, by at least this much (m).
const LOWEST_M: f64 = 0.3;
/// Nor further than this from the robot's base, or higher than this (m): the stream's cameras are on poles and buildings
/// round the yard.
const FURTHEST_M: f64 = 60.0;
const HIGHEST_M: f64 = 25.0;
/// A camera is mounted near level: tipped sideways no more than this, and looking no more than this up or down (°).
const MOST_ROLL_DEG: f64 = 25.0;
const LOOK_DEG: (f64, f64) = (-30.0, 80.0);
/// The robot's base is in its picture, give or take this much of the picture's size beyond its edges: every camera
/// that is worked out is one that shows the robot.
const BASE_BEYOND: f64 = 0.5;
/// The stream's cameras, a little zoomed in, see about 30° high. A few points cannot tell a wide camera close by from a
/// narrow one far away, so the fit leans towards this, by this many pixels per factor e of focal length; more points
/// outweigh it.
const USUAL_FOCAL: f64 = 1866.0;
const USUAL_PULL: f64 = 12.0;

/// What was clicked: the spike's tip, or the round cover in the middle of a joint, which lies on its axis.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Mark {
    #[default]
    Tip,
    Shoulder,
    Elbow,
    Wrist,
}

impl Mark {
    pub const ALL: [Mark; 4] = [Mark::Tip, Mark::Shoulder, Mark::Elbow, Mark::Wrist];

    pub fn name(self) -> &'static str {
        match self {
            Mark::Tip => "Spike tip",
            Mark::Shoulder => "Shoulder (J2)",
            Mark::Elbow => "Elbow (J3)",
            Mark::Wrist => "Wrist (J5)",
        }
    }

    /// The joint, counted from 0.
    fn joint(self) -> Option<usize> {
        match self {
            Mark::Tip => None,
            Mark::Shoulder => Some(1),
            Mark::Elbow => Some(2),
            Mark::Wrist => Some(4),
        }
    }
}

/// A click: where in the picture (0..1 across, down), on what, with the spike's tip as the panel read it (WORLD,
/// inches) and, for a joint, the arm's joints then.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Point {
    pub tip: [f64; 3],
    pub at: [f64; 2],
    #[serde(default)]
    pub mark: Mark,
    #[serde(default)]
    pub q: Option<Joints>,
}

/// Where the camera must see a click: at a point, or somewhere on a line (a point on it, its direction).
#[derive(Clone, Copy, Debug)]
enum Seen {
    At(V3),
    OnAxis(V3, V3),
}

impl Point {
    fn seen(&self) -> Option<Seen> {
        match self.mark.joint() {
            None => Some(Seen::At(world_to_base(self.tip))),
            Some(j) => {
                let fk = forward(&self.q?);
                Some(Seen::OnAxis(fk.joint_pos[j], fk.joint_axis[j]))
            }
        }
    }

    /// Where this click is drawn by a camera: the point, or the stretch of the joint's axis.
    pub fn expected(&self, fit: &Fit, aspect: f64) -> Option<([f64; 2], Option<[f64; 2]>)> {
        match self.seen()? {
            Seen::At(x) => Some((fit.project(x, aspect)?, None)),
            Seen::OnAxis(x, a) => {
                Some((fit.project(x - a * AXIS_REACH, aspect)?, Some(fit.project(x + a * AXIS_REACH, aspect)?)))
            }
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Camera {
    pub name: String,
    /// Width over height of its picture.
    pub aspect: f64,
    pub points: Vec<Point>,
    /// The view, small and grey, to know it again.
    pub thumb: Vec<u8>,
    /// Worked out from the points; none with too few or ones that do not fit any camera.
    pub fit: Option<Fit>,
    /// How high its lens sees (degrees), when measured: the fit keeps to it.
    #[serde(default)]
    pub fov: Option<f64>,
    /// The camera number the jog panel shows while this camera's view is on the stream.
    #[serde(default)]
    pub number: Option<u32>,
    /// The folder its pictures of the arm were saved in when it was last calibrated, to work it out again from them.
    #[serde(default)]
    pub pictures: Option<std::path::PathBuf>,
    /// The corners of the robot's base where it stands that the camera sees, as marked in the picture (0..1 across,
    /// down), 2 to 4 of them in order along the base: it never moves, so it pins the camera whatever the arm does.
    #[serde(default)]
    pub base: Option<Vec<[f64; 2]>>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Fit {
    /// Turn from the base frame to the camera's (x right, y down, z ahead), as an axis times its angle.
    pub turn: [f64; 3],
    /// Where the camera is, base frame, metres.
    pub at: [f64; 3],
    /// Focal length in units of the picture's height / 1000.
    pub focal: f64,
    pub bend: f64,
    /// How far each point's click is from where the fit puts it, in pixels of a picture 1000 high, and their RMS.
    pub misses: Vec<f64>,
    pub rms: f64,
    #[serde(default)]
    pub version: u32,
    /// With pictures of the arm: the share of the arm's points the camera puts on yellow in them.
    #[serde(default)]
    pub arm: Option<f64>,
}

impl Camera {
    pub fn new(name: String, frame: &Frame) -> Self {
        Self { name, aspect: frame.w as f64 / frame.h as f64, thumb: thumb(frame), ..Default::default() }
    }

    /// Work the camera out again from its points.
    /// Without clicks, a camera worked out from pictures of the arm is kept: calibrate again for those.
    pub fn refit(&mut self) {
        if !self.points.is_empty() {
            self.fit = solve_with_base(&self.points, self.aspect, self.fov, self.base.as_deref());
        }
    }

    /// Worked out in an older way, or not at all.
    pub fn stale(&self) -> bool {
        self.fit.as_ref().is_none_or(|f| f.version != FIT_VERSION)
    }
}

impl Fit {
    fn rotation(&self) -> Rotation3<f64> {
        Rotation3::new(V3::from(self.turn))
    }

    /// Where a point of the base frame is in the picture, as fractions of its width and height; none if it is behind
    /// the camera.
    pub fn project(&self, p: V3, aspect: f64) -> Option<[f64; 2]> {
        let [u, v] = project_params(&params(self), p, aspect, true)?;
        Some([u / (UNIT_H * aspect), v / UNIT_H])
    }

    /// The 3D view from this camera, for a picture of `w` × `h`. Without the lens bending.
    pub fn view(&self, w: f64, h: f64) -> crate::model::View {
        let r = self.rotation();
        let m = r.matrix();
        let (right, down, ahead) = (m.row(0).transpose(), m.row(1).transpose(), m.row(2).transpose());
        let fov = 2.0 * (UNIT_H / 2.0 / self.focal).atan();
        crate::model::View::looking(V3::from(self.at), right, -down, ahead, fov, w, h)
    }

    /// Where the camera is and which way it looks, in WORLD inches and degrees from straight ahead along X.
    /// How high the lens sees, in degrees.
    pub fn fov_deg(&self) -> f64 {
        2.0 * (UNIT_H / 2.0 / self.focal).atan().to_degrees()
    }

    pub fn describe(&self) -> String {
        let at = (V3::from(self.at) - world_to_base([0.0; 3])) / crate::common::INCH;
        let ahead = self.rotation().inverse() * V3::z();
        let heading = ahead.y.atan2(ahead.x).to_degrees();
        let down = (-ahead.z).asin().to_degrees();
        let fov = self.fov_deg();
        format!(
            "at X {:.0} Y {:.0} Z {:.0} in, looking {heading:.0}° round and {down:.0}° down, {fov:.0}° high",
            at.x, at.y, at.z
        )
    }
}

/// The parameters the fit varies: turn (3), position (3), focal length, bending.
fn params(f: &Fit) -> [f64; 8] {
    [f.turn[0], f.turn[1], f.turn[2], f.at[0], f.at[1], f.at[2], f.focal, f.bend]
}

/// In the fit's units: across 0..1000·aspect, down 0..1000.
fn project_params(p: &[f64; 8], x: V3, aspect: f64, in_front: bool) -> Option<[f64; 2]> {
    let c = Rotation3::new(V3::new(p[0], p[1], p[2])) * (x - V3::new(p[3], p[4], p[5]));
    if in_front && c.z <= 1e-6 {
        return None;
    }
    let (a, b) = (c.x / c.z, c.y / c.z);
    let d = 1.0 + p[7] * (a * a + b * b);
    Some([UNIT_H * aspect / 2.0 + p[6] * a * d, UNIT_H / 2.0 + p[6] * b * d])
}

/// What is missing before a camera can be worked out from these clicks, if anything.
pub fn missing(points: &[Point]) -> Option<String> {
    let usable: Vec<&Point> = points.iter().filter(|p| p.seen().is_some()).collect();
    let tips = usable.iter().filter(|p| p.mark == Mark::Tip).count();
    let numbers = usable.iter().map(|p| if p.mark == Mark::Tip { 2 } else { 1 }).sum::<usize>();
    if tips < MIN_TIPS {
        Some(format!("{} more at the spike's tip", MIN_TIPS - tips))
    } else if numbers < MIN_NUMBERS {
        let more = MIN_NUMBERS - numbers;
        Some(format!("{} more at the tip, or {more} at joints", more.div_ceil(2)))
    } else {
        None
    }
}

/// The clicks, and the arm's pictures, that a camera has to explain.
struct Problem<'a> {
    clicks: Vec<(Seen, [f64; 2])>,
    pictures: &'a [ArmPicture],
    aspect: f64,
    /// The focal length, in the fit's units, when the lens is measured.
    focal: Option<f64>,
    /// How far off from yellow a point of the arm counts at most (cells).
    reach: f32,
    /// The base's corners as marked, in the fit's units; none if it is not.
    base: Vec<[f64; 2]>,
}

impl Problem<'_> {
    fn new<'a>(
        points: &[Point],
        pictures: &'a [ArmPicture],
        aspect: f64,
        fov: Option<f64>,
        base: Option<&[[f64; 2]]>,
    ) -> Problem<'a> {
        let clicks =
            points.iter().filter_map(|p| Some((p.seen()?, [p.at[0] * UNIT_H * aspect, p.at[1] * UNIT_H]))).collect();
        let focal = fov.map(focal_of);
        Problem { clicks, pictures, aspect, focal, reach: ARM_FAR, base: in_units(base.unwrap_or_default(), aspect) }
    }

    fn numbers(&self) -> usize {
        self.clicks.iter().map(|(s, _)| if matches!(s, Seen::At(_)) { 2 } else { 1 }).sum()
    }

    /// How far each click is from where this camera sees it, in the fit's units: two numbers for a point, one for an
    /// axis. Behind the camera counts as far off, without breaking the sums.
    fn click_misses(&self, p: &[f64; 8], out: &mut Vec<f64>) {
        let turn = Rotation3::new(V3::new(p[0], p[1], p[2]));
        let at = V3::new(p[3], p[4], p[5]);
        let depth = |x: V3| (turn * (x - at)).z;
        let seen = |x: V3| {
            project_params(p, x, self.aspect, false).filter(|q| depth(x) > 0.05 && q[0].is_finite() && q[1].is_finite())
        };
        for &(s, t) in &self.clicks {
            match s {
                Seen::At(x) => match seen(x) {
                    Some(q) => out.extend([q[0] - t[0], q[1] - t[1]]),
                    None => out.extend([1e4 * (1.0 + (0.05 - depth(x)).max(0.0)), 1e4]),
                },
                Seen::OnAxis(x, axis) => match (seen(x - axis * AXIS_REACH), seen(x + axis * AXIS_REACH), seen(x)) {
                    (Some(a), Some(b), Some(c)) => {
                        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                        let len = dx.hypot(dy);
                        // Seen end on, the whole axis is about one spot.
                        out.push(if len < 20.0 {
                            (c[0] - t[0]).hypot(c[1] - t[1])
                        } else {
                            ((t[0] - a[0]) * dy - (t[1] - a[1]) * dx) / len
                        });
                    }
                    _ => out.push(1e4),
                },
            }
        }
    }

    fn residuals(&self, p: &[f64; 8]) -> DVector<f64> {
        let mut r = Vec::with_capacity(2 * self.clicks.len() + 2);
        self.click_misses(p, &mut r);
        // The camera's right, in the base frame, should be level.
        r.push(UPRIGHT * Rotation3::new(V3::new(p[0], p[1], p[2])).matrix().row(0)[2]);
        r.push(USUAL_PULL * (p[6].max(1.0) / USUAL_FOCAL).ln());
        if !self.base.is_empty() {
            base_misses(p, &self.base, self.aspect, &mut r);
        }
        for pic in self.pictures {
            pic.misses(p, self.aspect, self.reach, &mut r);
            pic.uncovered(p, self.aspect, self.reach, &mut r);
        }
        DVector::from_vec(r)
    }

    fn fit(&self, p: [f64; 8]) -> Option<Fit> {
        let mut flat = Vec::new();
        self.click_misses(&p, &mut flat);
        let mut misses = Vec::with_capacity(self.clicks.len());
        let mut k = 0;
        for (s, _) in &self.clicks {
            misses.push(match s {
                Seen::At(_) => flat[k].hypot(flat[k + 1]),
                Seen::OnAxis(..) => flat[k].abs(),
            });
            k += if matches!(s, Seen::At(_)) { 2 } else { 1 };
        }
        let rms = (misses.iter().map(|m| m * m).sum::<f64>() / misses.len().max(1) as f64).sqrt();
        if !rms.is_finite() || rms >= 1e3 || p[6] <= 0.0 {
            return None;
        }
        let arm = (!self.pictures.is_empty()).then(|| on_yellow(&p, self.pictures, self.aspect));
        Some(Fit {
            turn: [p[0], p[1], p[2]],
            at: [p[3], p[4], p[5]],
            focal: p[6],
            bend: p[7],
            misses,
            rms,
            version: FIT_VERSION,
            arm,
        })
    }
}

/// The corners of the robot's base where it stands on its plate, in the base frame (m), going round. Measured from the
/// base's mesh: 691 mm front to back and 605 mm across, with its corners cut off a little.
const BASE_CORNERS: [[f64; 2]; 4] = [[0.348, 0.302], [-0.343, 0.302], [-0.343, -0.302], [0.348, -0.302]];
/// How much each drawn corner counts against a click: the corners are drawn by eye, and the back ones guessed.
const BASE_WEIGHT: f64 = 1.0;

/// The base's corners, in the WORLD frame the fit uses.
fn base_corners() -> [V3; 4] {
    let frame = crate::model::part_frames(&forward(&[0.0; 6]))[0];
    BASE_CORNERS.map(|[x, y]| (frame * V3::new(x, y, 0.0).push(1.0)).xyz())
}

/// Corners marked in the picture (0..1 across, down) in the fit's units.
fn in_units(b: &[[f64; 2]], aspect: f64) -> Vec<[f64; 2]> {
    b.iter().map(|&[x, y]| [x * UNIT_H * aspect, y * UNIT_H]).collect()
}

/// How far the base's corners are from those marked, two numbers each. The marked ones are next to each other along the
/// base, as a camera sees one or two of its sides: they are matched to as many corners next to each other, from
/// whichever corner and either way round, the one of the eight ways that fits best. Behind the camera counts as far off.
fn base_misses(p: &[f64; 8], marked: &[[f64; 2]], aspect: f64, out: &mut Vec<f64>) {
    let turn = Rotation3::new(V3::new(p[0], p[1], p[2]));
    let at = V3::new(p[3], p[4], p[5]);
    let seen: Option<Vec<[f64; 2]>> = base_corners()
        .iter()
        .map(|&x| {
            project_params(p, x, aspect, false)
                .filter(|q| (turn * (x - at)).z > 0.05 && q.iter().all(|v| v.is_finite()))
        })
        .collect();
    let Some(seen) = seen else {
        out.extend(std::iter::repeat_n(1e4, 2 * marked.len()));
        return;
    };
    let way = |start: usize, step: usize| -> Vec<[f64; 2]> {
        (0..marked.len())
            .map(|i| {
                let j = (start + step * i) % 4;
                [seen[j][0] - marked[i][0], seen[j][1] - marked[i][1]]
            })
            .collect()
    };
    let cost = |d: &[[f64; 2]]| d.iter().map(|d| d[0] * d[0] + d[1] * d[1]).sum::<f64>();
    let best =
        (0..4).flat_map(|s| [way(s, 1), way(s, 3)]).min_by(|a, b| cost(a).total_cmp(&cost(b))).expect("eight ways");
    out.extend(best.iter().flat_map(|d| [d[0] * BASE_WEIGHT, d[1] * BASE_WEIGHT]));
}

/// Where camera `fit` sees the base's corners (0..1 across, down), going round, to draw them.
pub fn base_seen(fit: &Fit, aspect: f64) -> Option<[[f64; 2]; 4]> {
    let c = base_corners();
    Some([
        fit.project(c[0], aspect)?,
        fit.project(c[1], aspect)?,
        fit.project(c[2], aspect)?,
        fit.project(c[3], aspect)?,
    ])
}

/// The stream's cameras: the sensor's height for a 16:9 picture, and the lens's focal length zoomed out (mm).
const SENSOR_H_MM: f64 = 3.15;
const WIDEST_MM: f64 = 4.7;

/// How high a stream camera sees, in degrees, at this zoom (1 is zoomed out).
pub fn fov_of_zoom(zoom: f64) -> f64 {
    2.0 * (SENSOR_H_MM / 2.0 / (WIDEST_MM * zoom)).atan().to_degrees()
}

/// The zoom at which a stream camera sees `fov` degrees high.
pub fn zoom_of_fov(fov: f64) -> f64 {
    SENSOR_H_MM / 2.0 / (fov.to_radians() / 2.0).tan() / WIDEST_MM
}

/// The focal length, in the fit's units, of a lens that sees `fov` degrees high.
pub fn focal_of(fov: f64) -> f64 {
    UNIT_H / 2.0 / (fov.to_radians() / 2.0).tan()
}

/// The camera that sees the clicks where they were made, if there are enough and some camera does.
pub fn solve(points: &[Point], aspect: f64) -> Option<Fit> {
    solve_with(points, aspect, None)
}

/// Likewise, with a lens that sees `fov` degrees high when that is known.
pub fn solve_with(points: &[Point], aspect: f64, fov: Option<f64>) -> Option<Fit> {
    solve_with_base(points, aspect, fov, None)
}

/// Likewise, with the base drawn round in the picture too, if it is.
pub fn solve_with_base(points: &[Point], aspect: f64, fov: Option<f64>, base: Option<&[[f64; 2]]>) -> Option<Fit> {
    if missing(points).is_some() {
        return None;
    }
    let problem = Problem::new(points, &[], aspect, fov, base);
    let bend = problem.numbers() >= BEND_NUMBERS;
    // A few points can be fitted by cameras that cannot be: try from many places, keep the best, then finish it.
    // Cameras that cannot be real come first only when no real one fits.
    let real = |p: &[f64; 8]| believable_params(p);
    let mut tried: Vec<([f64; 8], f64)> =
        starts(&problem).into_iter().map(|s| refine(s, &problem, false, 40)).collect();
    // A try that ran into numbers that are not numbers would sort first on some systems; it is no camera.
    tried.retain(|(p, cost)| cost.is_finite() && p.iter().all(|v| v.is_finite()));
    tried.sort_by(|a, b| real(&b.0).cmp(&real(&a.0)).then(a.1.total_cmp(&b.1)));
    let best = tried.first()?.0;
    let (done, _) = refine(best, &problem, bend, 300);
    // Finishing may wander off into a camera that cannot be; keep the believable one then.
    problem.fit(if real(&done) || !real(&best) { done } else { best })
}

/// What a try at making a camera better by the arm's pictures came to: the better camera, if it is; and before and
/// after, the share of the arm on yellow and how far off it is on average (cells of the small picture).
#[derive(Clone, Debug)]
pub struct ArmTry {
    pub fit: Option<Fit>,
    pub before: (f64, f64),
    pub after: (f64, f64),
}

/// Make a camera better by pictures of the arm standing still, starting from `start`. It is better when the arm is
/// nearer the yellow on average, which is what the fit brings down, and the camera can be real.
pub fn refine_with_arm(
    points: &[Point],
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    start: &Fit,
) -> ArmTry {
    refine_with_arm_and_base(points, pictures, aspect, fov, None, start)
}

/// Likewise, with the base drawn round in the picture too, if it is.
pub fn refine_with_arm_and_base(
    points: &[Point],
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    base: Option<&[[f64; 2]]>,
    start: &Fit,
) -> ArmTry {
    let p0 = params(start);
    let before = (on_yellow(&p0, pictures, aspect), arm_off(&p0, pictures, aspect));
    if pictures.is_empty() {
        return ArmTry { fit: None, before, after: before };
    }
    // Near the camera already, all the yellow helps; the spots to cover keep the arm from shrinking onto some of it.
    let whole = whole_with_cover(pictures, &with_cover(pictures, aspect));
    let problem = Problem::new(points, &whole, aspect, fov, base);
    // Without the lens bending: the pictures say little about it, and with a narrow lens it runs away.
    let (p, _) = refine(p0, &problem, false, 60);
    let (p, _) = without_hidden(p, &problem, &|_| {});
    let after = (on_yellow(&p, pictures, aspect), arm_off(&p, pictures, aspect));
    let fit = problem.fit(p).filter(|f| believable(f) && after.1 < before.1 * 0.98);
    ArmTry { fit, before, after }
}

/// Find a camera from pictures of the arm standing still alone, with no clicks: from at least [`AUTO_PICTURES`], at
/// poses spread around. The fit's `arm` tells how much of the arm it puts on yellow; none if no believable camera puts
/// enough of it there.
///
/// Where the yellow is in each picture, on average, is about where the camera sees the middle of the arm: as many
/// clicks as pictures, which the solver for clicks turns into first guesses. Yellow that is in nearly every picture is
/// not the arm moving but something standing there, and is left out of that, as are the parts of the arm that hardly
/// move. Then the best few guesses are fitted to the pictures themselves, first reaching far for the yellow, then near.
/// `progress` is told how far along it is, from 0 to 1.
pub fn solve_from_pictures(pictures: &[ArmPicture], aspect: f64, fov: Option<f64>, progress: &dyn Fn(f32)) -> ArmTry {
    solve_from_pictures_and_base(pictures, aspect, fov, None, progress)
}

/// Likewise, with the base drawn round in the picture too, if it is.
pub fn solve_from_pictures_and_base(
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    base: Option<&[[f64; 2]]>,
    progress: &dyn Fn(f32),
) -> ArmTry {
    let none = ArmTry { fit: None, before: (0.0, ARM_FAR as f64), after: (0.0, ARM_FAR as f64) };
    let Some(first) = pictures.first() else { return none };
    if pictures.len() < AUTO_PICTURES || pictures.iter().any(|p| (p.cols, p.rows) != (first.cols, first.rows)) {
        return none;
    }
    let still = still_yellow(pictures);
    let moving = moving_points(pictures);
    let clicks: Vec<(Seen, [f64; 2])> = pictures
        .iter()
        .filter_map(|p| {
            let at = p.middle(&still, aspect)?;
            let pts: Vec<V3> = p.arm.iter().zip(&moving).filter(|(_, m)| **m).map(|(x, _)| *x).collect();
            (!pts.is_empty()).then(|| (Seen::At(pts.iter().sum::<V3>() / pts.len() as f64), at))
        })
        .collect();
    if clicks.len() < MIN_TIPS.max(MIN_NUMBERS / 2) {
        return none;
    }
    let focal = fov.map(focal_of);
    let base = in_units(base.unwrap_or_default(), aspect);
    let guess = Problem { clicks, pictures: &[], aspect, focal, reach: ARM_FAR, base: base.clone() };
    // The first guesses are about a fifth of the work, fitting the best of them to the pictures the rest.
    let first_guesses = starts(&guess);
    let mut tried: Vec<([f64; 8], f64)> =
        on_all_cores(&first_guesses, |s| refine(*s, &guess, false, 30), &|f| progress(0.2 * f))
            .into_iter()
            .filter(|(p, cost)| cost.is_finite() && p.iter().all(|v| v.is_finite()) && believable_params(p))
            .collect();
    tried.sort_by(|a, b| a.1.total_cmp(&b.1));
    // A few different ones: the middles are only about right, so the best of them need not be the camera.
    let mut picked: Vec<[f64; 8]> = Vec::new();
    for (p, _) in tried {
        if picked.len() >= 8 {
            break;
        }
        if picked.iter().all(|q| (V3::new(p[3], p[4], p[5]) - V3::new(q[3], q[4], q[5])).norm() > 0.3) {
            picked.push(p);
        }
    }
    let covering = with_cover(pictures, aspect);
    let wide = Problem { clicks: vec![], pictures: &covering, aspect, focal, reach: FAR_MOST, base: base.clone() };
    let near = Problem { clicks: vec![], pictures: &covering, aspect, focal, reach: ARM_FAR, base: base.clone() };
    // Which camera is best is told by the moving yellow; how good it is, by all the yellow, as the arm also stands
    // where it was in most pictures.
    let score = |p: &[f64; 8]| (near_yellow(p, pictures, aspect, NEAR_CELLS), arm_off(p, &covering, aspect));
    // Also cameras all around, judged by the pictures straight away: the middles can mislead, as when much of the
    // arm stays put or is hidden. With a narrower lens too, for a camera zoomed in.
    let mut around: Vec<([f64; 8], f64)> = starts(&guess)
        .into_iter()
        .flat_map(|p| {
            let narrow = [p[0], p[1], p[2], p[3], p[4], p[5], focal.unwrap_or(focal_of(15.0)), p[7]];
            [p, narrow]
        })
        .filter(believable_params)
        .map(|p| (p, wide.residuals(&p).norm_squared()))
        .filter(|(_, c)| c.is_finite())
        .collect();
    around.sort_by(|a, b| a.1.total_cmp(&b.1));
    progress(0.25);
    for (p, _) in around {
        if picked.len() >= 16 {
            break;
        }
        if picked.iter().all(|q| (V3::new(p[3], p[4], p[5]) - V3::new(q[3], q[4], q[5])).norm() > 0.3) {
            picked.push(p);
        }
    }
    let refined = on_all_cores(
        &picked,
        |&start| {
            let fitted = |wide: &Problem, near: &Problem| refine(refine(start, wide, false, 40).0, near, false, 60).0;
            let p = fitted(&wide, &near);
            // A lens left free can slide to a narrow one far away, which fits about as well for nothing: then the
            // start's lens, held.
            if focal.is_some() || believable_params(&p) {
                return p;
            }
            let held = Some(start[6]);
            fitted(
                &Problem {
                    clicks: vec![],
                    pictures: &covering,
                    aspect,
                    focal: held,
                    reach: FAR_MOST,
                    base: base.clone(),
                },
                &Problem {
                    clicks: vec![],
                    pictures: &covering,
                    aspect,
                    focal: held,
                    reach: ARM_FAR,
                    base: base.clone(),
                },
            )
        },
        &|f| progress(0.25 + 0.75 * f),
    );
    let best = refined
        .into_iter()
        .filter(|p| p.iter().all(|v| v.is_finite()) && believable_params(p))
        .min_by(|a, b| score(a).1.total_cmp(&score(b).1));
    let before = picked.first().map_or(none.before, score);
    let Some(p) = best else { return ArmTry { before, ..none } };
    // Last, all the yellow and the whole arm, from where the moving yellow put it: the parts that hardly move can tell
    // distance from zoom. Kept only when the arm is then clearly nearer the yellow: a far, narrow camera can slide a
    // long way along its line of sight for nothing, and the first answer is as good then.
    let whole = whole_with_cover(pictures, &covering);
    let all = Problem { clicks: vec![], pictures: &whole, aspect, focal, reach: ARM_FAR, base: base.clone() };
    let (polished, _) = refine(p, &all, false, 60);
    let kept = polished.iter().all(|v| v.is_finite())
        && believable_params(&polished)
        && arm_off(&polished, &whole, aspect) <= arm_off(&p, &whole, aspect) * 0.97;
    let p = if kept { polished } else { p };
    let (p, _) = without_hidden(p, &all, &|f| progress(0.97 + 0.03 * f));
    progress(1.0);
    let after = score(&p);
    let fit = near.fit(p).filter(|_| after.0 >= AUTO_NEAR_YELLOW).map(|f| Fit { arm: Some(after.0), ..f });
    ArmTry { fit, before, after }
}

/// Which of [`ARM`]'s points camera `p` puts off the yellow in most of the pictures that show them: parts of the real
/// robot that are not yellow, such as a cover over it, its black motors, or cables and tools hanging on it. None when
/// too many would be, which is a camera that is off, not an arm that is hidden.
fn hidden_points(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64) -> Option<Vec<bool>> {
    let (mut off, mut seen) = (vec![0usize; ARM.len()], vec![0usize; ARM.len()]);
    for pic in pictures {
        for (&x, &w) in pic.arm.iter().zip(&pic.which) {
            if let Some(far) = project_params(p, x, aspect, true).and_then(|q| pic.far_at(q, aspect)) {
                seen[w] += 1;
                off[w] += (far > NEAR_CELLS) as usize;
            }
        }
    }
    let hidden: Vec<bool> =
        (0..ARM.len()).map(|w| seen[w] >= 3 && off[w] as f64 >= HIDDEN_OFF * seen[w] as f64).collect();
    let count = hidden.iter().filter(|&&h| h).count();
    (count > 0 && (count as f64) <= MOST_HIDDEN * ARM.len() as f64).then_some(hidden)
}

/// Camera `p` fitted again to `problem`'s pictures without the arm's points that are hidden on the real robot, which
/// otherwise pull it towards yellow they cannot reach; twice, as a better camera shows better what is hidden. Kept
/// only when it stays believable and the arm that shows lands nearer the yellow. Also the points left out.
fn without_hidden(mut p: [f64; 8], problem: &Problem, progress: &dyn Fn(f32)) -> ([f64; 8], Option<Vec<bool>>) {
    let mut left_out = None;
    for round in 0..2 {
        let Some(hidden) = hidden_points(&p, problem.pictures, problem.aspect) else { break };
        let keep: Vec<bool> = hidden.iter().map(|h| !h).collect();
        let shown: Vec<ArmPicture> = problem.pictures.iter().map(|pic| pic.keeping(&keep)).collect();
        let fewer = Problem {
            clicks: problem.clicks.clone(),
            pictures: &shown,
            aspect: problem.aspect,
            focal: problem.focal,
            reach: problem.reach,
            base: problem.base.clone(),
        };
        let (q, _) = refine(p, &fewer, false, 40);
        progress((round + 1) as f32 / 2.0);
        if !(q.iter().all(|v| v.is_finite()) && believable_params(&q))
            || arm_off(&q, &shown, problem.aspect) >= arm_off(&p, &shown, problem.aspect)
        {
            break;
        }
        (p, left_out) = (q, Some(hidden));
    }
    (p, left_out)
}

thread_local! {
    /// This thread is one of [`on_all_cores`]'s: the others are busy too, so it does its own work alone.
    static ON_A_CORE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// `work` done on each of `items` on all the computer's cores at once, the answers in the same order. `progress` hears
/// how much is done, 0 to 1, on the calling thread.
fn on_all_cores<T: Sync, R: Send>(items: &[T], work: impl Fn(&T) -> R + Sync, progress: &dyn Fn(f32)) -> Vec<R> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    let n = items.len();
    let cores = std::thread::available_parallelism().map_or(1, |c| c.get()).min(n.max(1));
    let (next, done) = (AtomicUsize::new(0), AtomicUsize::new(0));
    let answers: Vec<std::sync::Mutex<Option<R>>> = (0..n).map(|_| std::sync::Mutex::new(None)).collect();
    let take = |report: Option<&dyn Fn(f32)>| {
        loop {
            let i = next.fetch_add(1, Ordering::Relaxed);
            let Some(item) = items.get(i) else { break };
            *answers[i].lock().unwrap() = Some(work(item));
            let d = done.fetch_add(1, Ordering::Relaxed) + 1;
            if let Some(report) = report {
                report(d as f32 / n as f32);
            }
        }
    };
    std::thread::scope(|scope| {
        // The others, and this thread too, which tells how far along it is as it goes.
        for _ in 1..cores {
            scope.spawn(|| {
                ON_A_CORE.with(|c| c.set(true));
                take(None);
            });
        }
        let was = ON_A_CORE.with(|c| c.replace(true));
        take(Some(progress));
        ON_A_CORE.with(|c| c.set(was));
    });
    progress(1.0);
    answers.into_iter().map(|a| a.into_inner().unwrap().expect("every item was worked on")).collect()
}

/// What is saved of a camera's pictures: enough to work the camera out from them again.
#[derive(Serialize, Deserialize)]
struct Saved {
    aspect: f64,
    fov: Option<f64>,
    /// The arm's joints in each picture, `picture-N.png` counting from 1.
    joints: Vec<Joints>,
    /// The panel's reported tip position in each picture, in WORLD inches.
    #[serde(default)]
    tips: Vec<[f64; 3]>,
}

/// Save pictures of the arm in `dir`, small, with the arm's joints in each, to look at and to work the camera out from
/// them again with [`load_pictures`].
pub fn save_pictures(
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    dir: &std::path::Path,
) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    for (i, p) in pictures.iter().enumerate() {
        let raw = p.rgb.iter().flatten().copied().collect();
        let img = image::RgbImage::from_raw(p.cols as u32, p.rows as u32, raw).ok_or("the picture is damaged")?;
        img.save(dir.join(format!("picture-{}.png", i + 1))).map_err(|e| e.to_string())?;
    }
    let saved = Saved {
        aspect,
        fov,
        joints: pictures.iter().map(|p| p.q).collect(),
        tips: pictures.iter().map(|p| p.tip).collect(),
    };
    let json = serde_json::to_string_pretty(&saved).map_err(|e| e.to_string())?;
    std::fs::write(dir.join("pictures.json"), json).map_err(|e| e.to_string())
}

/// Pictures saved with [`save_pictures`], their aspect and the lens, if it was known.
pub fn load_pictures(dir: &std::path::Path) -> Result<(Vec<ArmPicture>, f64, Option<f64>), String> {
    let text = std::fs::read_to_string(dir.join("pictures.json")).map_err(|e| e.to_string())?;
    let saved: Saved = serde_json::from_str(&text).map_err(|e| e.to_string())?;
    let mut out = Vec::new();
    for (i, q) in saved.joints.iter().enumerate() {
        let img = image::open(dir.join(format!("picture-{}.png", i + 1))).map_err(|e| e.to_string())?.to_rgb8();
        let (w, h) = (img.width() as usize, img.height() as usize);
        let bgra = img.pixels().flat_map(|p| [p[2], p[1], p[0], 255]).collect();
        let tip = saved.tips.get(i).copied().unwrap_or_else(|| {
            let pose = pose_of(q);
            [pose[0], pose[1], pose[2]]
        });
        // Too little yellow is left out, as when it was taken.
        out.extend(ArmPicture::new_with_tip(&Frame { w, h, bgra }, *q, tip));
    }
    Ok((out, saved.aspect, saved.fov))
}

/// Which cells are yellow in nearly every picture: something standing there, not the arm moving.
fn still_yellow(pictures: &[ArmPicture]) -> Vec<bool> {
    let n = pictures.len();
    (0..pictures.first().map_or(0, |p| p.yellow.len()))
        .map(|i| pictures.iter().filter(|p| p.yellow.get(i) == Some(&true)).count() * 4 >= n * 3)
        .collect()
}

/// The pictures as they are, all their yellow and the whole arm, with the spots to cover of `covering`.
fn whole_with_cover(pictures: &[ArmPicture], covering: &[ArmPicture]) -> Vec<ArmPicture> {
    pictures.iter().zip(covering).map(|(p, c)| ArmPicture { cover: c.cover.clone(), ..p.clone() }).collect()
}

/// The arm's points that move between the poses of these pictures, by how far they stray from where they are on average.
/// Where the others are, the yellow stands still too, and is left out.
fn moving_points(pictures: &[ArmPicture]) -> Vec<bool> {
    let n = pictures.len().max(1) as f64;
    (0..pictures.first().map_or(0, |p| p.arm.len()))
        .map(|j| {
            let mean = pictures.iter().map(|p| p.arm[j]).sum::<V3>() / n;
            pictures.iter().map(|p| (p.arm[j] - mean).norm()).sum::<f64>() / n > 0.08
        })
        .collect()
}

/// The pictures with the spots the arm must cover, when there are enough of them, all alike, to tell the moving arm
/// from what stands still.
fn with_cover(pictures: &[ArmPicture], aspect: f64) -> Vec<ArmPicture> {
    let alike = pictures.windows(2).all(|w| (w[0].cols, w[0].rows) == (w[1].cols, w[1].rows));
    if pictures.len() < 4 || !alike {
        return pictures.to_vec();
    }
    let (still, moving) = (still_yellow(pictures), moving_points(pictures));
    pictures.iter().map(|p| p.covering(&still, &moving, aspect)).collect()
}

/// First guesses: upright cameras all around the points, near and far, high and low, looking at them; and the direct
/// linear transform's.
fn starts(problem: &Problem) -> Vec<[f64; 8]> {
    let all: Vec<V3> = problem
        .clicks
        .iter()
        .map(|(s, _)| match *s {
            Seen::At(x) | Seen::OnAxis(x, _) => x,
        })
        .collect();
    let centre = all.iter().sum::<V3>() / all.len() as f64;
    let (xs, uv): (Vec<V3>, Vec<[f64; 2]>) =
        problem.clicks.iter().filter_map(|&(s, t)| if let Seen::At(x) = s { Some((x, t)) } else { None }).unzip();
    let mut out: Vec<[f64; 8]> = if xs.len() >= 6 { dlt(&xs, &uv).into_iter().collect() } else { vec![] };
    let focals = match problem.focal {
        Some(f) => {
            out.iter_mut().for_each(|p| p[6] = f);
            vec![f]
        }
        None => vec![focal_of(36.0), focal_of(24.0)],
    };
    for heading in (0..360).step_by(30) {
        let h = (heading as f64).to_radians();
        for distance in [2.5, 4.5, 7.0, 11.0] {
            for height in [0.3, 1.5, 3.5] {
                let at = centre + V3::new(distance * h.cos(), distance * h.sin(), height);
                let look = (centre - at).normalize();
                let right = look.cross(&V3::z()).normalize();
                let down = look.cross(&right);
                let r = Matrix3::from_rows(&[right.transpose(), down.transpose(), look.transpose()]);
                let turn = turn_of(&r);
                for &focal in &focals {
                    out.push([turn.x, turn.y, turn.z, at.x, at.y, at.z, focal, 0.0]);
                }
            }
        }
    }
    out
}

/// The turn of a rotation matrix as an axis scaled by its angle. Through a quaternion, which stays a number for a half
/// turn: the rotation's own conversion gives NaN there on some systems.
fn turn_of(r: &Matrix3<f64>) -> Vector3<f64> {
    UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix(r)).scaled_axis()
}

/// Whether a camera like this can be real: not seeing wider or narrower than cameras do, not on top of the robot nor
/// far off, above the floor and not too high, near level and the right way up, and with the robot's base in view.
pub fn believable(f: &Fit) -> bool {
    believable_params(&params(f))
}

fn believable_params(p: &[f64; 8]) -> bool {
    let fov = 2.0 * (UNIT_H / 2.0 / p[6]).atan().to_degrees();
    let away = (V3::new(p[3], p[4], p[5]) - crate::kinematics::world_origin()).norm();
    let r = Rotation3::new(V3::new(p[0], p[1], p[2]));
    // Up is up in the picture: a camera upside down, behind the arm, can see much the same outline of it.
    let up = r * V3::z();
    // Which way the picture's across and ahead are, in the base frame.
    let (across, ahead) = (r.inverse() * V3::x(), r.inverse() * V3::z());
    let roll = across.z.clamp(-1.0, 1.0).asin().to_degrees();
    let down = (-ahead.z).clamp(-1.0, 1.0).asin().to_degrees();
    // The base, as the camera sees it: in front, and in the picture or not far outside it.
    let base = r * (crate::kinematics::world_origin() - V3::new(p[3], p[4], p[5]));
    let half_h = UNIT_H / 2.0 / p[6].max(1e-9);
    let shown = base.z > 0.0
        && (base.y / base.z).abs() <= half_h * (1.0 + 2.0 * BASE_BEYOND)
        && (base.x / base.z).abs() <= half_h * 16.0 / 9.0 * (1.0 + 2.0 * BASE_BEYOND);
    p[6] > 0.0
        && (FOV_DEG.0..=FOV_DEG.1).contains(&fov)
        && (NEAREST_M..=FURTHEST_M).contains(&away)
        && p[7].abs() < 0.5
        && (LOWEST_M..=HIGHEST_M).contains(&p[5])
        && up.y < 0.0
        && roll.abs() <= MOST_ROLL_DEG
        && (LOOK_DEG.0..=LOOK_DEG.1).contains(&down)
        && shown
}

/// A first guess from the direct linear transform, taken apart into a pinhole camera.
fn dlt(xs: &[V3], uv: &[[f64; 2]]) -> Option<[f64; 8]> {
    let n = xs.len();
    // Centred and scaled, so the sums are well conditioned.
    let c3 = xs.iter().sum::<V3>() / n as f64;
    let s3 = 3f64.sqrt() / (xs.iter().map(|x| (x - c3).norm()).sum::<f64>() / n as f64);
    let c2 = uv.iter().fold([0.0, 0.0], |a, p| [a[0] + p[0] / n as f64, a[1] + p[1] / n as f64]);
    let s2 = 2f64.sqrt() / (uv.iter().map(|p| (p[0] - c2[0]).hypot(p[1] - c2[1])).sum::<f64>() / n as f64);
    let mut a = DMatrix::<f64>::zeros(2 * n, 12);
    for (i, (x, p)) in xs.iter().zip(uv).enumerate() {
        let x = (x - c3) * s3;
        let h = [x.x, x.y, x.z, 1.0];
        let (u, v) = ((p[0] - c2[0]) * s2, (p[1] - c2[1]) * s2);
        for k in 0..4 {
            a[(2 * i, k)] = h[k];
            a[(2 * i, 8 + k)] = -u * h[k];
            a[(2 * i + 1, 4 + k)] = h[k];
            a[(2 * i + 1, 8 + k)] = -v * h[k];
        }
    }
    let svd = a.svd(false, true);
    let vt = svd.v_t?;
    let (k, _) = svd.singular_values.iter().enumerate().min_by(|a, b| a.1.total_cmp(b.1))?;
    let row = vt.row(k);
    let pn = Matrix3x4::from_fn(|r, c| row[r * 4 + c]);
    let t2 = Matrix3::new(s2, 0.0, -s2 * c2[0], 0.0, s2, -s2 * c2[1], 0.0, 0.0, 1.0);
    let mut t3 = nalgebra::Matrix4::<f64>::identity() * s3;
    t3.fixed_view_mut::<3, 1>(0, 3).copy_from(&(-c3 * s3));
    t3[(3, 3)] = 1.0;
    let mut p = t2.try_inverse()? * pn * t3;
    let mut m: Matrix3<f64> = p.fixed_view::<3, 3>(0, 0).into();
    if m.determinant() < 0.0 {
        p = -p;
        m = -m;
    }
    // M = K R: from the QR of its inverse, R⁻¹·K⁻¹ = Q·U.
    let qr = m.try_inverse()?.qr();
    let (q, u) = (qr.q(), qr.r());
    let mut kk = u.try_inverse()?;
    let mut r = q.transpose();
    for i in 0..3 {
        if kk[(i, i)] < 0.0 {
            kk.column_mut(i).neg_mut();
            r.row_mut(i).neg_mut();
        }
    }
    if r.determinant() < 0.0 {
        return None;
    }
    let kk = kk / kk[(2, 2)];
    let centre = -m.try_inverse()? * p.column(3);
    let turn = turn_of(&r);
    let focal = (kk[(0, 0)] + kk[(1, 1)]) / 2.0;
    let ahead = xs.iter().filter(|x| (r * (*x - centre)).z > 0.0).count();
    (focal > 0.0 && ahead * 2 > n).then_some([turn.x, turn.y, turn.z, centre.x, centre.y, centre.z, focal, 0.0])
}

/// Levenberg–Marquardt on how far the clicks, and the arm in its pictures, are from where the camera sees them. Also
/// returns its cost.
fn refine(mut p: [f64; 8], problem: &Problem, bend: bool, rounds: usize) -> ([f64; 8], f64) {
    // A measured lens stays as it is.
    if let Some(f) = problem.focal {
        p[6] = f;
    }
    let free: Vec<usize> = (0..8).filter(|&k| k < 6 || k == 6 && problem.focal.is_none() || k == 7 && bend).collect();
    let used = free.len();
    let residuals = |p: &[f64; 8]| problem.residuals(p);
    let mut r = residuals(&p);
    let mut cost = r.norm_squared();
    let mut lambda = 1e-3;
    for _ in 0..rounds {
        let mut j = DMatrix::zeros(r.len(), used);
        let column = |k: usize| {
            let h = 1e-6 * p[k].abs().max(1.0);
            let mut q = p;
            q[k] += h;
            (residuals(&q) - &r) / h
        };
        // With pictures each column is a lot of work: then on all the cores, unless they are busy with other guesses.
        if !problem.pictures.is_empty() && !ON_A_CORE.with(|c| c.get()) {
            let columns = on_all_cores(&free, |&k| column(k), &|_| {});
            for (c, col) in columns.iter().enumerate() {
                j.set_column(c, col);
            }
        } else {
            for (c, &k) in free.iter().enumerate() {
                j.set_column(c, &column(k));
            }
        }
        let jt = j.transpose();
        let jtj = &jt * &j;
        let g = &jt * &r;
        let mut a = jtj.clone();
        for c in 0..used {
            a[(c, c)] += lambda * jtj[(c, c)].max(1e-9);
        }
        let Some(step) = a.lu().solve(&(-g)) else { break };
        let mut q = p;
        for (c, &k) in free.iter().enumerate() {
            q[k] += step[c];
        }
        // Never wider than the lens goes.
        q[6] = q[6].max(focal_of(FOV_DEG.1));
        let rq = residuals(&q);
        let cq = rq.norm_squared();
        if cq < cost {
            let done = (cost - cq) < 1e-12 * cost.max(1e-12);
            (p, r, cost) = (q, rq, cq);
            lambda = (lambda / 3.0).max(1e-12);
            if done {
                break;
            }
        } else {
            lambda *= 4.0;
            if lambda > 1e12 {
                break;
            }
        }
    }
    (p, cost)
}

/// Points on the yellow parts of the arm (upper arm, forearm, wrist), each in its part's frame, about 4 cm apart.
static ARM: LazyLock<Vec<(usize, V3)>> = LazyLock::new(|| {
    let parts = crate::model::robot_parts();
    let yellow = |c: [f32; 3]| c[0] > 0.8 && c[1] > 0.6 && c[1] < 0.8 && c[2] < 0.2;
    let mut out = Vec::new();
    for (k, part) in parts.iter().enumerate().take(6).skip(2) {
        let mut taken = std::collections::HashSet::new();
        for v in part.iter().filter(|v| yellow(v.col)) {
            let x = V3::new(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64);
            if taken.insert((x / 0.04).map(|c| c.round() as i32)) {
                out.push((k, x));
            }
        }
    }
    out
});

/// Whether a colour is the robot's yellow paint, which is about hue 49°, strong and bright on the stream.
fn is_yellow([r, g, b]: [u8; 3]) -> bool {
    let (mx, mn) = (r.max(g).max(b) as f32, r.min(g).min(b) as f32);
    if mx <= 90.0 || mx - mn < 0.4 * mx {
        return false;
    }
    let (r, g, b, d) = (r as f32, g as f32, b as f32, mx - mn);
    let hue = if mx == r {
        60.0 * ((g - b) / d)
    } else if mx == g {
        60.0 * (2.0 + (b - r) / d)
    } else {
        240.0
    };
    (38.0..=70.0).contains(&hue)
}

/// A picture of the arm standing still at known joints, kept small: how far each cell is from yellow in it, and where
/// the arm's yellow points were.
#[derive(Clone, Debug)]
pub struct ArmPicture {
    pub q: Joints,
    /// The spike's position from the panel's WORLD read-out, in inches.
    pub tip: [f64; 3],
    cols: usize,
    rows: usize,
    /// The small picture's colours, to save it, and which cells are yellow. Shared between copies: they are large.
    rgb: Arc<Vec<[u8; 3]>>,
    yellow: Arc<Vec<bool>>,
    /// How far each cell is from yellow, in this picture's own cells.
    far: Arc<Vec<f32>>,
    arm: Vec<V3>,
    /// Which of [`ARM`]'s points `arm` holds: some are left out as standing still, or hidden on the real robot.
    which: Vec<usize>,
    /// Spots of the picture, in the fit's units, that only the moving arm can explain, so the camera must put some of
    /// the arm on each. Without them, a camera far away that shrinks the whole arm onto one patch of yellow would do.
    cover: Vec<[f64; 2]>,
}

/// How far each cell is from the nearest yellow one, in two sweeps, at most FAR_MOST of [`CELL_ROWS`]' cells.
fn distances(yellow: &[bool], cols: usize, rows: usize) -> Vec<f32> {
    let most = FAR_MOST * rows as f32 / CELL_ROWS as f32;
    let mut far: Vec<f32> = yellow.iter().map(|&y| if y { 0.0 } else { most }).collect();
    const D: f32 = std::f32::consts::SQRT_2;
    let near = |far: &mut Vec<f32>, i: usize, j: usize, d: f32| far[i] = far[i].min(far[j] + d);
    for y in 0..rows {
        for x in 0..cols {
            let i = y * cols + x;
            if x > 0 {
                near(&mut far, i, i - 1, 1.0)
            }
            if y > 0 {
                near(&mut far, i, i - cols, 1.0);
                if x > 0 {
                    near(&mut far, i, i - cols - 1, D)
                }
                if x + 1 < cols {
                    near(&mut far, i, i - cols + 1, D)
                }
            }
        }
    }
    for y in (0..rows).rev() {
        for x in (0..cols).rev() {
            let i = y * cols + x;
            if x + 1 < cols {
                near(&mut far, i, i + 1, 1.0)
            }
            if y + 1 < rows {
                near(&mut far, i, i + cols, 1.0);
                if x + 1 < cols {
                    near(&mut far, i, i + cols + 1, D)
                }
                if x > 0 {
                    near(&mut far, i, i + cols - 1, D)
                }
            }
        }
    }
    far
}

impl ArmPicture {
    /// None if there is too little yellow in the picture to go by.
    pub fn new(frame: &Frame, q: Joints) -> Option<ArmPicture> {
        let pose = pose_of(&q);
        Self::new_with_tip(frame, q, [pose[0], pose[1], pose[2]])
    }

    /// As [`ArmPicture::new`], keeping the panel's measured tip position instead of deriving it from the joint model.
    pub fn new_with_tip(frame: &Frame, q: Joints, tip: [f64; 3]) -> Option<ArmPicture> {
        let rows = ARM_ROWS.min(frame.h);
        let cols = (rows * frame.w / frame.h.max(1)).max(1);
        let mut rgb = Vec::with_capacity(cols * rows);
        for y in 0..rows {
            for x in 0..cols {
                let px = ((2 * x + 1) * frame.w / (2 * cols)).min(frame.w - 1);
                let py = ((2 * y + 1) * frame.h / (2 * rows)).min(frame.h - 1);
                rgb.push(frame.pixel(px, py));
            }
        }
        let yellow: Vec<bool> = rgb.iter().map(|&c| is_yellow(c)).collect();
        if yellow.iter().filter(|&&y| y).count() * 500 < cols * rows {
            return None;
        }
        let far = Arc::new(distances(&yellow, cols, rows));
        let frames = crate::model::part_frames(&forward(&q));
        let arm = ARM.iter().map(|&(k, x)| (frames[k] * x.push(1.0)).xyz()).collect();
        let (rgb, yellow, which) = (Arc::new(rgb), Arc::new(yellow), (0..ARM.len()).collect());
        Some(ArmPicture { q, tip, cols, rows, rgb, yellow, far, arm, which, cover: vec![] })
    }

    /// The reduced RGB image used by calibration, as a frame for vision models.
    pub fn frame(&self) -> Frame {
        let bgra = self.rgb.iter().flat_map(|[r, g, b]| [*b, *g, *r, 255]).collect();
        Frame { w: self.cols, h: self.rows, bgra }
    }

    /// This picture's cells per [`CELL_ROWS`]' cell.
    fn fine(&self) -> f32 {
        self.rows as f32 / CELL_ROWS as f32
    }

    /// This picture with only the arm's points that `keep` keeps, by their place in [`ARM`].
    fn keeping(&self, keep: &[bool]) -> ArmPicture {
        let (arm, which) = self.arm.iter().zip(&self.which).filter(|(_, w)| keep[**w]).map(|(x, w)| (*x, *w)).unzip();
        ArmPicture { arm, which, ..self.clone() }
    }

    /// This picture with the spots the arm must cover: some of its yellow cells that are not in `still`.
    /// Only its yellow that moves counts then, when there is enough of it: yellow standing still, such as a lit sign
    /// or the robot's base, must not pull the arm onto it.
    fn covering(&self, still: &[bool], moving_points: &[bool], aspect: f64) -> ArmPicture {
        const MOST: usize = 60;
        let (cols, rows) = (self.cols, self.rows);
        let around = |i: usize, f: &dyn Fn(usize) -> bool| {
            let (x, y) = ((i % cols) as i64, (i / cols) as i64);
            let mut n = 0;
            for (dx, dy) in [(-1, -1), (0, -1), (1, -1), (-1, 0), (1, 0), (-1, 1), (0, 1), (1, 1)] {
                let (u, v) = (x + dx, y + dy);
                if u >= 0 && v >= 0 && u < cols as i64 && v < rows as i64 && f(v as usize * cols + u as usize) {
                    n += 1;
                }
            }
            n
        };
        // Next to yellow standing still is still too: lights and edges wobble by a cell, or more in a finer picture.
        let mut near_still = still.to_vec();
        for _ in 0..(self.fine().round() as usize).max(1) {
            near_still = (0..near_still.len()).map(|i| near_still[i] || around(i, &|j| near_still[j]) > 0).collect();
        }
        let loose: Vec<bool> = self.yellow.iter().zip(&near_still).map(|(y, s)| *y && !s).collect();
        // The arm is solid; a lone yellow cell is a twinkling light or noise.
        let moving: Vec<bool> = (0..loose.len()).map(|i| loose[i] && around(i, &|j| loose[j]) >= 3).collect();
        let cells: Vec<usize> = (0..moving.len()).filter(|&i| moving[i]).collect();
        let every = cells.len().div_ceil(MOST).max(1);
        let cover = cells.iter().step_by(every).map(|&i| self.spot(i, aspect)).collect();
        if cells.len() * 2000 < self.cols * self.rows {
            return ArmPicture { cover, ..self.clone() };
        }
        let far = Arc::new(distances(&moving, self.cols, self.rows));
        // The arm's points that stay put are where yellow stands still, which is left out: they are left out too.
        let kept = ArmPicture { cover, far, yellow: Arc::new(moving), ..self.clone() };
        kept.keeping(moving_points)
    }

    /// The middle of cell `i`, in the fit's units.
    fn spot(&self, i: usize, aspect: f64) -> [f64; 2] {
        let (x, y) = ((i % self.cols) as f64 + 0.5, (i / self.cols) as f64 + 0.5);
        [x / self.cols as f64 * UNIT_H * aspect, y / self.rows as f64 * UNIT_H]
    }

    /// How far each spot to cover is from the nearest of the arm's points as this camera sees them, in the fit's
    /// units, weighted as [`ArmPicture::misses`]. Within a cell and a half counts as covered, as the points are some
    /// way apart.
    fn uncovered(&self, p: &[f64; 8], aspect: f64, reach: f32, out: &mut Vec<f64>) {
        if self.cover.is_empty() {
            return;
        }
        let cell = UNIT_H / CELL_ROWS as f64;
        let scale = (2.0 * PICTURE_WEIGHT / self.cover.len() as f64).sqrt();
        let seen: Vec<[f64; 2]> = self.arm.iter().filter_map(|&x| project_params(p, x, aspect, true)).collect();
        for c in &self.cover {
            let near = seen.iter().map(|q| (q[0] - c[0]).hypot(q[1] - c[1])).fold(f64::INFINITY, f64::min);
            let cells = (near / cell - 1.5).clamp(0.0, reach as f64);
            out.push(cells * cell * scale);
        }
    }

    /// Where the yellow cells that are not in `still` are, on average, in the fit's units; none if there are too few.
    fn middle(&self, still: &[bool], aspect: f64) -> Option<[f64; 2]> {
        let (mut sx, mut sy, mut n) = (0.0, 0.0, 0usize);
        for (i, _) in self.yellow.iter().zip(still).enumerate().filter(|(_, (y, s))| **y && !**s) {
            sx += (i % self.cols) as f64 + 0.5;
            sy += (i / self.cols) as f64 + 0.5;
            n += 1;
        }
        (n * 2000 >= self.cols * self.rows)
            .then(|| [sx / n as f64 / self.cols as f64 * UNIT_H * aspect, sy / n as f64 / self.rows as f64 * UNIT_H])
    }

    /// How far from yellow a spot of the fit's units is, in [`CELL_ROWS`]' cells, smoothly between this picture's own
    /// cells; none outside the picture.
    fn far_at(&self, q: [f64; 2], aspect: f64) -> Option<f32> {
        let gx = q[0] / (UNIT_H * aspect) * self.cols as f64 - 0.5;
        let gy = q[1] / UNIT_H * self.rows as f64 - 0.5;
        if !(gx >= 0.0 && gy >= 0.0 && gx < (self.cols - 1) as f64 && gy < (self.rows - 1) as f64) {
            return None;
        }
        let (x, y) = (gx as usize, gy as usize);
        let (fx, fy) = ((gx - x as f64) as f32, (gy - y as f64) as f32);
        let at = |x: usize, y: usize| self.far[y * self.cols + x];
        let top = at(x, y) * (1.0 - fx) + at(x + 1, y) * fx;
        let bottom = at(x, y + 1) * (1.0 - fx) + at(x + 1, y + 1) * fx;
        Some((top * (1.0 - fy) + bottom * fy) / self.fine())
    }

    /// How far each of the arm's points lands from yellow, in the fit's units, weighted so that the whole picture
    /// counts as much as PICTURE_WEIGHT clicks. Outside the picture and behind the camera count as far as can be.
    fn misses(&self, p: &[f64; 8], aspect: f64, reach: f32, out: &mut Vec<f64>) {
        let scale = UNIT_H / CELL_ROWS as f64 * (2.0 * PICTURE_WEIGHT / self.arm.len().max(1) as f64).sqrt();
        let turn = Rotation3::new(V3::new(p[0], p[1], p[2]));
        let at = V3::new(p[3], p[4], p[5]);
        for &x in &self.arm {
            let far = if (turn * (x - at)).z <= 0.05 {
                reach
            } else {
                project_params(p, x, aspect, true).and_then(|q| self.far_at(q, aspect)).map_or(reach, |f| f.min(reach))
            };
            out.push(far as f64 * scale);
        }
    }
}

/// The share of the arm's points, in the picture, that a camera puts on yellow.
fn on_yellow(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64) -> f64 {
    let (mut on, mut all) = (0usize, 0usize);
    for pic in pictures {
        for &x in &pic.arm {
            if let Some(far) = project_params(p, x, aspect, true).and_then(|q| pic.far_at(q, aspect)) {
                all += 1;
                on += (far < 0.5) as usize;
            }
        }
    }
    if all == 0 { 0.0 } else { on as f64 / all as f64 }
}

/// The share of the arm's points, in the picture, that a camera puts within `cells` of yellow.
fn near_yellow(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64, cells: f32) -> f64 {
    let (mut on, mut all) = (0usize, 0usize);
    for pic in pictures {
        for &x in &pic.arm {
            if let Some(far) = project_params(p, x, aspect, true).and_then(|q| pic.far_at(q, aspect)) {
                all += 1;
                on += (far <= cells) as usize;
            }
        }
    }
    if all == 0 { 0.0 } else { on as f64 / all as f64 }
}

/// How far from yellow, on average, a camera puts the arm's points that are in the pictures (cells, at most ARM_FAR).
fn arm_off(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64) -> f64 {
    let (mut sum, mut all) = (0.0, 0usize);
    for pic in pictures {
        for &x in &pic.arm {
            if let Some(far) = project_params(p, x, aspect, true).and_then(|q| pic.far_at(q, aspect)) {
                sum += far.min(ARM_FAR) as f64;
                all += 1;
            }
        }
    }
    if all == 0 { ARM_FAR as f64 } else { sum / all as f64 }
}

/// The share of the arm's points that this camera puts near yellow, within [`NEAR_CELLS`], in these pictures.
pub fn near_yellow_share(fit: &Fit, pictures: &[ArmPicture], aspect: f64) -> f64 {
    near_yellow(&params(fit), pictures, aspect, NEAR_CELLS)
}

/// The share of the arm's points that this camera puts on yellow in these pictures.
pub fn arm_score(fit: &Fit, pictures: &[ArmPicture], aspect: f64) -> f64 {
    on_yellow(&params(fit), pictures, aspect)
}

/// How far the camera puts the model's arm from yellow on average, in the pictures' cells.
pub fn arm_off_score(fit: &Fit, pictures: &[ArmPicture], aspect: f64) -> f64 {
    arm_off(&params(fit), pictures, aspect)
}

/// The view, small and grey.
pub fn thumb(frame: &Frame) -> Vec<u8> {
    let (tw, th) = THUMB;
    let mut out = Vec::with_capacity(tw * th);
    for ty in 0..th {
        for tx in 0..tw {
            // A few pixels spread over each cell.
            let mut sum = 0u32;
            for sy in 0..3 {
                for sx in 0..3 {
                    let x = ((tx * 3 + sx) * 2 + 1) * frame.w / (tw * 6);
                    let y = ((ty * 3 + sy) * 2 + 1) * frame.h / (th * 6);
                    let [r, g, b] = frame.pixel(x.min(frame.w - 1), y.min(frame.h - 1));
                    sum += (r as u32 * 3 + g as u32 * 6 + b as u32) / 10;
                }
            }
            out.push((sum / 9) as u8);
        }
    }
    out
}

/// How alike these pictures of the arm are to the view `view`, a camera's [`thumb`], on average, −1..1. The light
/// changes over the day, so this tells one camera's view from another's, not whether it is the same at all.
pub fn view_likeness(pictures: &[ArmPicture], view: &[u8]) -> f64 {
    let sum: f64 = pictures
        .iter()
        .map(|p| {
            let bgra = p.rgb.iter().flat_map(|c| [c[2], c[1], c[0], 255]).collect();
            alike(&thumb(&Frame { w: p.cols, h: p.rows, bgra }), view)
        })
        .sum();
    if pictures.is_empty() { -1.0 } else { sum / pictures.len() as f64 }
}

/// How alike two views are, −1..1: the correlation of their small grey pictures.
pub fn alike(a: &[u8], b: &[u8]) -> f64 {
    if a.len() != b.len() || a.is_empty() {
        return -1.0;
    }
    let n = a.len() as f64;
    let (ma, mb) = (a.iter().map(|&v| v as f64).sum::<f64>() / n, b.iter().map(|&v| v as f64).sum::<f64>() / n);
    let (mut ab, mut aa, mut bb) = (0.0, 0.0, 0.0);
    for (&x, &y) in a.iter().zip(b) {
        let (x, y) = (x as f64 - ma, y as f64 - mb);
        (ab, aa, bb) = (ab + x * y, aa + x * x, bb + y * y);
    }
    if aa * bb <= 0.0 { 0.0 } else { ab / (aa * bb).sqrt() }
}

/// The camera on the stream: by the number the panel shows, once cameras are linked to numbers. The view can change with
/// the time of day and the weather, so it only tells while the panel's number cannot be read or no camera has one yet.
pub fn shown(cameras: &[Camera], panel: Option<u32>, view: &[u8]) -> Option<usize> {
    match panel {
        Some(n) if cameras.iter().any(|c| c.number.is_some()) => cameras.iter().position(|c| c.number == Some(n)),
        _ => which(cameras, view),
    }
}

/// The camera whose view this is, if any.
pub fn which(cameras: &[Camera], view: &[u8]) -> Option<usize> {
    cameras
        .iter()
        .enumerate()
        .map(|(i, c)| (i, alike(&c.thumb, view)))
        .filter(|&(_, s)| s >= SAME_VIEW)
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, _)| i)
}

/// A point of the base frame from a homogeneous one; for tests.
#[cfg(test)]
fn h(v: nalgebra::Vector4<f64>) -> V3 {
    v.xyz() / v.w
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A camera 9 m out, looking back at the robot and a little down, about 31° high, like the stream's.
    fn true_fit() -> Fit {
        let at = V3::new(7.0, -5.5, 3.5);
        let look = (V3::new(1.5, 0.0, 0.3) - at).normalize();
        let right = look.cross(&V3::z()).normalize();
        let down = look.cross(&right);
        let r = Matrix3::from_rows(&[right.transpose(), down.transpose(), look.transpose()]);
        let turn = turn_of(&r);
        Fit {
            turn: turn.into(),
            at: at.into(),
            focal: 1800.0,
            bend: -0.08,
            misses: vec![],
            rms: 0.0,
            version: FIT_VERSION,
            arm: None,
        }
    }

    fn points(fit: &Fit, aspect: f64, noise_px: f64) -> Vec<Point> {
        let tips = [
            [60.0, 0.0, -18.0],
            [75.0, 30.0, -25.0],
            [50.0, -40.0, 10.0],
            [80.0, -20.0, 30.0],
            [40.0, 35.0, -5.0],
            [65.0, 10.0, 45.0],
            [90.0, 5.0, -10.0],
            [55.0, -25.0, -30.0],
            [70.0, 40.0, 20.0],
        ];
        tips.iter()
            .enumerate()
            .map(|(i, &tip)| {
                let at = fit.project(world_to_base(tip), aspect).unwrap();
                // A fixed wobble, as clicks are never exact.
                let wob = noise_px / UNIT_H * if i % 2 == 0 { 1.0 } else { -1.0 };
                Point { tip, at: [at[0] + wob / aspect, at[1] - wob], mark: Mark::Tip, q: None }
            })
            .collect()
    }

    #[test]
    fn a_camera_is_found_from_clicked_tips() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let fit = solve(&points(&truth, aspect, 0.0), aspect).expect("solved");
        // The lean towards a usual camera moves it a little: 9 m away, a few centimetres.
        assert!(fit.rms < 0.1, "{}", fit.rms);
        assert!((V3::from(fit.at) - V3::from(truth.at)).norm() < 0.1, "{:?}", fit.at);
        assert!(
            (fit.focal - truth.focal).abs() < truth.focal * 0.015 && (fit.bend - truth.bend).abs() < 0.01,
            "{fit:?}"
        );
        // Somewhere else is drawn where this camera sees it.
        let p = world_to_base([20.0, -60.0, 0.0]);
        let (a, b) = (fit.project(p, aspect).unwrap(), truth.project(p, aspect).unwrap());
        assert!((a[0] - b[0]).abs() < 1e-3 && (a[1] - b[1]).abs() < 1e-3);
        assert!(fit.describe().contains("looking"), "{}", fit.describe());
    }

    #[test]
    fn the_base_fits_however_its_corners_were_marked() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let seen = base_seen(&truth, aspect).expect("in view");
        let zero = |marked: &[[f64; 2]]| {
            let mut r = Vec::new();
            base_misses(&params(&truth), &in_units(marked, aspect), aspect, &mut r);
            assert_eq!(r.len(), 2 * marked.len());
            r.iter().all(|m| m.abs() < 1e-6)
        };
        // All four, from any corner either way round; or two or three next to each other, either way along.
        for marked in [
            vec![seen[0], seen[1], seen[2], seen[3]],
            vec![seen[2], seen[3], seen[0], seen[1]],
            vec![seen[3], seen[2], seen[1], seen[0]],
            vec![seen[1], seen[2], seen[3]],
            vec![seen[0], seen[3], seen[2]],
            vec![seen[3], seen[0]],
            vec![seen[1], seen[2]],
        ] {
            assert!(zero(&marked), "{marked:?}");
        }
        // Moved, or two corners that are across the base from each other, they are off.
        assert!(!zero(&seen.map(|[x, y]| [x + 0.02, y])));
        assert!(!zero(&[seen[0], seen[2]]));
    }

    #[test]
    fn a_base_marked_brings_clicks_that_are_off_nearer() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let clicks: Vec<Point> = points(&truth, aspect, 6.0).into_iter().take(6).collect();
        let seen = base_seen(&truth, aspect).expect("in view");
        let off = |fit: &Fit| {
            let at = base_seen(fit, aspect).expect("in view");
            (0..4).map(|i| (at[i][0] - seen[i][0]).hypot(at[i][1] - seen[i][1])).sum::<f64>() * UNIT_H / 4.0
        };
        let alone = solve_with(&clicks, aspect, None).expect("solved");
        // Only the three corners of the two sides that face the camera.
        for marked in [&seen[..], &seen[..3]] {
            let with = solve_with_base(&clicks, aspect, None, Some(marked)).expect("solved");
            assert!(
                off(&with) < off(&alone) * 0.6,
                "{} corners: the base is {:.1} off with them, {:.1} without",
                marked.len(),
                off(&with),
                off(&alone)
            );
        }
    }

    #[test]
    fn clicks_that_are_a_little_off_still_give_the_camera() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let fit = solve(&points(&truth, aspect, 3.0), aspect).expect("solved");
        assert!(fit.rms < 5.0, "{}", fit.rms);
        // Far away, distance and zoom trade off against each other; what counts is where things are drawn.
        for tip in [[20.0, -60.0, 0.0], [70.0, 0.0, 15.0], [45.0, 20.0, -28.0]] {
            let p = world_to_base(tip);
            let (a, b) = (fit.project(p, aspect).unwrap(), truth.project(p, aspect).unwrap());
            let off = ((a[0] - b[0]) * aspect).hypot(a[1] - b[1]) * UNIT_H;
            assert!(off < 8.0, "{tip:?} is drawn {off:.1} px off");
        }
        // Six points are enough without the lens bending.
        let six = &points(&Fit { bend: 0.0, ..truth.clone() }, aspect, 0.0)[..6];
        let fit = solve(six, aspect).expect("six points");
        assert!(fit.rms < 0.1 && fit.bend == 0.0, "{fit:?}");
        assert!(solve(&six[..5], aspect).is_none());
    }

    #[test]
    fn six_points_at_two_heights_give_a_real_camera() {
        // The first try on the stream: these tips, clicked a few pixels off, once gave a camera 1.2 m from the base
        // that saw 120° high.
        let at = world_to_base([440.0, -350.0, 120.0]);
        let look = (world_to_base([45.0, -10.0, 5.0]) - at).normalize();
        let right = look.cross(&V3::z()).normalize();
        let r = Matrix3::from_rows(&[right.transpose(), look.cross(&right).transpose(), look.transpose()]);
        let truth = Fit {
            turn: turn_of(&r).into(),
            at: at.into(),
            focal: 1700.0,
            bend: 0.0,
            misses: vec![],
            rms: 0.0,
            version: FIT_VERSION,
            arm: None,
        };
        let aspect = 16.0 / 9.0;
        let tips = [
            [61.6, -0.5, 26.8],
            [50.6, -21.5, 3.8],
            [38.6, -35.9, 3.8],
            [57.0, 0.0, 26.0],
            [34.4, 0.0, 25.9],
            [39.4, -15.0, 19.9],
        ];
        let wobble = [[4.0, -3.0], [-5.0, 2.0], [3.0, 4.0], [-2.0, -5.0], [5.0, 3.0], [-4.0, -2.0]];
        let points: Vec<Point> = tips
            .iter()
            .zip(wobble)
            .map(|(&tip, w)| {
                let p = truth.project(world_to_base(tip), aspect).unwrap();
                Point { tip, at: [p[0] + w[0] / UNIT_H / aspect, p[1] + w[1] / UNIT_H], mark: Mark::Tip, q: None }
            })
            .collect();
        let fit = solve(&points, aspect).expect("solved");
        assert!(believable(&fit), "{}", fit.describe());
        for tip in [[45.0, -10.0, 10.0], [55.0, -25.0, 20.0], [40.0, 5.0, 5.0]] {
            let p = world_to_base(tip);
            let (a, b) = (fit.project(p, aspect).unwrap(), truth.project(p, aspect).unwrap());
            let off = ((a[0] - b[0]) * aspect).hypot(a[1] - b[1]) * UNIT_H;
            assert!(off < 15.0, "{tip:?} is drawn {off:.1} px off by a camera {}", fit.describe());
        }
    }

    #[test]
    fn the_3d_view_from_a_camera_draws_where_the_camera_sees() {
        let fit = Fit { bend: 0.0, ..true_fit() };
        let (w, h) = (1280.0, 720.0);
        let view = fit.view(w, h);
        for tip in [[60.0, 0.0, -18.0], [20.0, -60.0, 0.0], [80.0, 30.0, 40.0]] {
            let p = world_to_base(tip);
            let [u, v] = fit.project(p, w / h).unwrap();
            let [x, y] = view.project(&p).unwrap();
            assert!((u * w - x as f64).abs() < 0.5 && (v * h - y as f64).abs() < 0.5, "{tip:?}: {u},{v} {x},{y}");
        }
    }

    #[test]
    fn behind_the_camera_is_not_drawn() {
        let truth = true_fit();
        let behind = h(nalgebra::Vector4::new(8.0, -6.0, 4.0, 1.0));
        assert!(truth.project(behind, 1.0).is_none());
    }

    #[test]
    fn a_view_is_known_again() {
        let frame = |shift: u8| {
            let (w, h) = (320, 180);
            let bgra = (0..w * h)
                .flat_map(|i| {
                    let (x, y) = (i % w, i / w);
                    let v = ((x / 40 + y / 30) % 2 * 150) as u8 + shift;
                    [v, v, v, 255]
                })
                .collect();
            Frame { w, h, bgra }
        };
        let a = Camera::new("front".into(), &frame(20));
        // Brighter, but the same view.
        assert!(alike(&a.thumb, &thumb(&frame(60))) > 0.99);
        let other = Frame { w: 320, h: 180, bgra: (0..320 * 180).flat_map(|i| [(i % 251) as u8; 4]).collect() };
        assert!(alike(&a.thumb, &thumb(&other)) < SAME_VIEW);
        assert_eq!(which(std::slice::from_ref(&a), &thumb(&frame(0))), Some(0));
        assert_eq!(which(&[a], &thumb(&other)), None);
    }

    #[test]
    fn the_panels_camera_number_tells_once_cameras_have_one() {
        let frame =
            |v: u8| Frame { w: 320, h: 180, bgra: (0..320 * 180).flat_map(|i| [(i % 199) as u8 ^ v; 4]).collect() };
        let mut cams = vec![Camera::new("front".into(), &frame(0)), Camera::new("side".into(), &frame(90))];
        // No numbers yet: the view tells.
        assert_eq!(shown(&cams, Some(2), &thumb(&frame(90))), Some(1));
        (cams[0].number, cams[1].number) = (Some(1), Some(2));
        // The number tells, whatever the view looks like now.
        let night = Frame { w: 320, h: 180, bgra: vec![10; 320 * 180 * 4] };
        assert_eq!(shown(&cams, Some(1), &thumb(&night)), Some(0));
        assert_eq!(shown(&cams, Some(2), &thumb(&frame(0))), Some(1));
        assert_eq!(shown(&cams, Some(3), &thumb(&frame(0))), None, "a camera that is not set up");
        // Without the panel's number, the view.
        assert_eq!(shown(&cams, None, &thumb(&frame(0))), Some(0));
    }

    const POSES: [Joints; 6] = [
        [0.0, 0.1, -0.1, 0.0, -0.6, 0.0],
        [0.5, 0.3, 0.1, 0.3, -0.4, 0.0],
        [-0.5, -0.2, -0.3, -0.4, -0.9, 0.0],
        [0.3, 0.5, 0.4, 0.0, -0.2, 0.5],
        [-0.3, 0.0, 0.2, 0.6, -1.2, 0.0],
        [0.8, 0.2, -0.2, -0.2, -0.7, 0.0],
    ];

    #[test]
    fn clicks_on_the_joints_help_find_the_camera() {
        let (truth, aspect) = (Fit { bend: 0.0, ..true_fit() }, 16.0 / 9.0);
        let mut pts = points(&truth, aspect, 0.0)[..4].to_vec();
        assert!(missing(&pts).is_some() && solve(&pts, aspect).is_none(), "four tips are not enough");
        // A spot on each joint's cover, somewhere along its axis as the camera sees it.
        for (i, q) in POSES.iter().enumerate() {
            for mark in [Mark::Shoulder, Mark::Elbow, Mark::Wrist] {
                let probe = Point { tip: [0.0; 3], at: [0.0; 2], mark, q: Some(*q) };
                let (a, b) = probe.expected(&truth, aspect).unwrap();
                let (b, t) = (b.unwrap(), 0.3 + 0.1 * i as f64);
                pts.push(Point { at: [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], ..probe });
            }
        }
        assert!(missing(&pts).is_none());
        let fit = solve(&pts, aspect).expect("solved");
        // A joint seen end on is measured to its middle, which the click is only near.
        assert!(fit.rms < 1.0 && believable(&fit), "{fit:?}");
        for tip in [[20.0, -60.0, 0.0], [70.0, 0.0, 15.0], [45.0, 20.0, -28.0]] {
            let p = world_to_base(tip);
            let (a, b) = (fit.project(p, aspect).unwrap(), truth.project(p, aspect).unwrap());
            let off = ((a[0] - b[0]) * aspect).hypot(a[1] - b[1]) * UNIT_H;
            assert!(off < 3.0, "{tip:?} is drawn {off:.1} px off");
        }
        // Saved before joints could be clicked, a point is at the tip.
        let old: Point = serde_json::from_str(r#"{"tip":[1,2,3],"at":[0.5,0.5]}"#).unwrap();
        assert_eq!((old.mark, old.q), (Mark::Tip, None));
    }

    /// The camera's picture of the arm at these joints: grey, with the yellow arm drawn in.
    fn picture_of_arm(fit: &Fit, q: &Joints) -> Frame {
        let (w, h) = (640usize, 360usize);
        let mut bgra = vec![90u8; w * h * 4];
        let frames = crate::model::part_frames(&forward(q));
        for &(k, x) in ARM.iter() {
            let Some(at) = fit.project((frames[k] * x.push(1.0)).xyz(), w as f64 / h as f64) else { continue };
            let (cx, cy) = (at[0] * w as f64, at[1] * h as f64);
            for y in (cy - 6.0).max(0.0) as usize..((cy + 6.0) as usize).min(h) {
                for x in (cx - 6.0).max(0.0) as usize..((cx + 6.0) as usize).min(w) {
                    if (x as f64 - cx).hypot(y as f64 - cy) <= 6.0 {
                        bgra[(y * w + x) * 4..][..3].copy_from_slice(&[0x18, 0xba, 0xde]);
                    }
                }
            }
        }
        Frame { w, h, bgra }
    }

    #[test]
    fn pictures_of_the_arm_make_the_camera_better() {
        assert!(is_yellow([0xde, 0xba, 0x18]) && !is_yellow([0xb8, 0x32, 0x32]) && !is_yellow([90, 90, 90]));
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        // Clicked carelessly: the camera from them alone is some pixels off.
        let pts = points(&truth, aspect, 14.0);
        let rough = solve(&pts, aspect).expect("solved");
        let pics: Vec<ArmPicture> =
            POSES.iter().map(|q| ArmPicture::new(&picture_of_arm(&truth, q), *q).expect("yellow")).collect();
        let off = |f: &Fit| {
            let tips = [[20.0, -60.0, 0.0], [70.0, 0.0, 15.0], [45.0, 20.0, -28.0], [90.0, 30.0, 40.0]];
            tips.iter()
                .map(|&tip| {
                    let p = world_to_base(tip);
                    let (a, b) = (f.project(p, aspect).unwrap(), truth.project(p, aspect).unwrap());
                    ((a[0] - b[0]) * aspect).hypot(a[1] - b[1]) * UNIT_H
                })
                .fold(0.0, f64::max)
        };
        let tried = refine_with_arm(&pts, &pics, aspect, None, &rough);
        assert!(tried.after.1 < tried.before.1, "{tried:?}");
        let better = tried.fit.clone().unwrap_or_else(|| panic!("better: {tried:?}"));
        // The pictures alone bring a camera that puts the arm well off back onto it.
        let mut off_start = rough.clone();
        // About a sixth of the view across.
        off_start.turn[2] += 0.08;
        let found_try = refine_with_arm(&[], &pics, aspect, None, &off_start);
        let found = found_try.fit.clone().unwrap_or_else(|| panic!("found: {found_try:?}"));
        assert!(found.arm.unwrap() > 0.9, "{:?} -> {:?}", arm_score(&off_start, &pics, aspect), found.arm);
        let (before, after) = (arm_score(&rough, &pics, aspect), better.arm.unwrap());
        assert!(after >= before && after > 0.95, "{before} -> {after}");
        // With a narrow lens far away, the pictures cannot tell distance from zoom, so away from the arm the camera
        // gets little better; it must not get much worse.
        assert!(off(&better) < off(&rough) + 1.5, "{:.1} px -> {:.1} px", off(&rough), off(&better));
        // Without yellow, there is nothing to go by.
        let grey = Frame { w: 64, h: 36, bgra: vec![90; 64 * 36 * 4] };
        assert!(ArmPicture::new(&grey, POSES[0]).is_none());
    }

    #[test]
    fn a_measured_lens_is_kept_and_pins_the_camera_down() {
        // The first try on the stream again: six tips close together, clicked a few pixels off.
        let at = world_to_base([440.0, -350.0, 120.0]);
        let look = (world_to_base([45.0, -10.0, 5.0]) - at).normalize();
        let right = look.cross(&V3::z()).normalize();
        let r = Matrix3::from_rows(&[right.transpose(), look.cross(&right).transpose(), look.transpose()]);
        // Fully zoomed out, further from the usual camera than the fit leans to.
        let fov = 2.0 * (UNIT_H / 2.0 / 1500.0f64).atan().to_degrees();
        let truth = Fit {
            turn: turn_of(&r).into(),
            at: at.into(),
            focal: 1500.0,
            bend: 0.0,
            misses: vec![],
            rms: 0.0,
            version: FIT_VERSION,
            arm: None,
        };
        let aspect = 16.0 / 9.0;
        let tips = [[61.6, -0.5, 26.8], [50.6, -21.5, 3.8], [38.6, -35.9, 3.8], [57.0, 0.0, 26.0], [34.4, 0.0, 25.9]];
        let wobble = [[4.0, -3.0], [-5.0, 2.0], [3.0, 4.0], [-2.0, -5.0], [5.0, 3.0], [-4.0, -2.0]];
        let points: Vec<Point> = tips
            .iter()
            .chain([&[39.4, -15.0, 19.9]])
            .zip(wobble)
            .map(|(&tip, w)| {
                let p = truth.project(world_to_base(tip), aspect).unwrap();
                Point { tip, at: [p[0] + w[0] / UNIT_H / aspect, p[1] + w[1] / UNIT_H], mark: Mark::Tip, q: None }
            })
            .collect();
        let fit = solve_with(&points, aspect, Some(fov)).expect("solved");
        assert!((fit.focal - 1500.0).abs() < 1e-9, "the lens is kept: {}", fit.focal);
        // Six bunched clicks a few pixels off leave some doubt, but much less than without the lens.
        let off = (V3::from(fit.at) - at).norm();
        let unmeasured = solve(&points, aspect).expect("solved");
        let off_unmeasured = (V3::from(unmeasured.at) - at).norm();
        // 14 m away, along the line of sight.
        assert!(off < 1.6 && off * 1.8 < off_unmeasured, "{off:.2} m off, without the lens {off_unmeasured:.2} m");
    }

    #[test]
    fn a_camera_is_found_from_pictures_of_the_arm_alone() {
        // The stream's camera as first worked out from clicks: 14 m away, narrow.
        let at = world_to_base([440.0, -350.0, 120.0]);
        let look = (world_to_base([45.0, -10.0, 5.0]) - at).normalize();
        let right = look.cross(&V3::z()).normalize();
        let r = Matrix3::from_rows(&[right.transpose(), look.cross(&right).transpose(), look.transpose()]);
        let stream = Fit { turn: turn_of(&r).into(), at: at.into(), focal: 1700.0, ..Fit { bend: 0.0, ..true_fit() } };
        for truth in [Fit { bend: 0.0, ..true_fit() }, stream] {
            found_from_pictures(truth);
        }
    }

    fn found_from_pictures(truth: Fit) {
        let aspect = 16.0 / 9.0;
        // A yellow sign and a big yellow machine standing in the view, in every picture: on the stream, a camera far
        // away once shrank the whole arm onto such yellow.
        let picture = |q: &Joints| {
            let mut f = picture_of_arm(&truth, q);
            for (xs, ys) in [(40..120, 300..340), (520..640, 120..360)] {
                for y in ys {
                    for x in xs.clone() {
                        f.bgra[(y * f.w + x) * 4..][..3].copy_from_slice(&[0x18, 0xba, 0xde]);
                    }
                }
            }
            f
        };
        let pics: Vec<ArmPicture> = POSES.iter().map(|q| ArmPicture::new(&picture(q), *q).expect("yellow")).collect();
        let tried = solve_from_pictures(&pics, aspect, None, &|_| {});
        let fit = tried.fit.clone().unwrap_or_else(|| panic!("found: {tried:?}"));
        assert!(believable(&fit) && fit.arm.unwrap() > 0.9, "{tried:?}");
        // Where it draws things near the arm is what counts. Far away and narrow, distance and zoom trade off against
        // each other, which shows a little above the arm.
        for tip in [[60.0, 0.0, -18.0], [45.0, 20.0, 10.0], [70.0, -20.0, 30.0]] {
            let p = world_to_base(tip);
            let (a, b) = (fit.project(p, aspect).unwrap(), truth.project(p, aspect).unwrap());
            let off = ((a[0] - b[0]) * aspect).hypot(a[1] - b[1]) * UNIT_H;
            assert!(off < 20.0, "{tip:?} is drawn {off:.1} px off by a camera {}", fit.describe());
        }
        // Too few pictures to go by.
        assert!(solve_from_pictures(&pics[..AUTO_PICTURES - 1], aspect, None, &|_| {}).fit.is_none());
    }

    #[test]
    fn arm_points_outside_the_image_are_not_free_matches() {
        let pic = ArmPicture {
            q: [0.0; 6],
            tip: [0.0; 3],
            cols: 2,
            rows: 2,
            rgb: Arc::new(vec![[0; 3]; 4]),
            yellow: Arc::new(vec![false; 4]),
            far: Arc::new(vec![FAR_MOST; 4]),
            arm: vec![V3::new(10.0, 0.0, 1.0)],
            which: vec![0],
            cover: vec![],
        };
        let mut misses = Vec::new();
        pic.misses(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1000.0, 0.0], 1.0, ARM_FAR, &mut misses);
        assert_eq!(misses.len(), 1);
        assert!(misses[0] > 0.0);
    }

    #[test]
    fn work_on_all_cores_comes_back_in_order() {
        let items: Vec<u64> = (0..50).collect();
        let seen = std::sync::Mutex::new(Vec::new());
        let out = on_all_cores(&items, |&i| i * i, &|f| seen.lock().unwrap().push(f));
        assert_eq!(out, items.iter().map(|i| i * i).collect::<Vec<_>>());
        assert_eq!(seen.lock().unwrap().last(), Some(&1.0));
        assert!(on_all_cores(&[] as &[u64], |&i| i, &|_| {}).is_empty());
    }

    #[test]
    fn saved_pictures_are_known_by_their_view() {
        let frame = |shade: u8| {
            let (w, h) = (320, 180);
            let bgra = (0..w * h)
                .flat_map(|n| {
                    let (x, y) = (n % w, n / w);
                    // Yellow in the middle, for the arm; a gradient one way or the other round it.
                    if (120..200).contains(&x) && (40..140).contains(&y) {
                        [0, 200, 230, 255]
                    } else {
                        let v = if shade == 0 { x * 255 / w } else { 255 - y * 255 / h } as u8;
                        [v, v, v, 255]
                    }
                })
                .collect();
            Frame { w, h, bgra }
        };
        let pics: Vec<ArmPicture> = (0..3).filter_map(|i| ArmPicture::new(&frame(0), [0.1 * i as f64; 6])).collect();
        assert!(!pics.is_empty());
        assert!(view_likeness(&pics, &thumb(&frame(0))) > view_likeness(&pics, &thumb(&frame(1))) + 0.3);
    }

    #[test]
    fn a_camera_that_cannot_be_real_is_not_believed() {
        let f = true_fit();
        assert!(believable(&f));
        // The same camera rolled half a turn about the way it looks.
        let rolled = Rotation3::from_axis_angle(&V3::z_axis(), std::f64::consts::PI) * f.rotation();
        let upside_down = Fit { turn: turn_of(rolled.matrix()).into(), ..f.clone() };
        assert!(!believable(&upside_down));
        // Tipped well over sideways.
        let tipped = Rotation3::from_axis_angle(&V3::z_axis(), 40f64.to_radians()) * f.rotation();
        assert!(!believable(&Fit { turn: turn_of(tipped.matrix()).into(), ..f.clone() }));
        // Turned away from the robot.
        let away = Rotation3::from_axis_angle(&V3::y_axis(), 90f64.to_radians()) * f.rotation();
        assert!(!believable(&Fit { turn: turn_of(away.matrix()).into(), ..f.clone() }));
        // Far off, or high up.
        assert!(!believable(&Fit { at: [70.0, 0.0, 3.0], ..f.clone() }));
        assert!(!believable(&Fit { at: [7.0, -5.5, 30.0], ..f.clone() }));
    }

    #[test]
    fn zoom_is_how_high_the_lens_sees() {
        assert!((fov_of_zoom(1.0) - 37.05).abs() < 0.01 && (fov_of_zoom(4.0) - 9.58).abs() < 0.01);
        for z in [1.0, 2.0, 4.0, 12.5] {
            assert!((zoom_of_fov(fov_of_zoom(z)) - z).abs() < 1e-9);
        }
        // Fully zoomed out is within what a camera is believed to see.
        assert!(fov_of_zoom(1.0) <= FOV_DEG.1);
    }

    #[test]
    fn saved_pictures_come_back_the_same() {
        let truth = true_fit();
        let pics: Vec<ArmPicture> = POSES
            .iter()
            .enumerate()
            .map(|(i, q)| {
                ArmPicture::new_with_tip(&picture_of_arm(&truth, q), *q, [i as f64, -2.0, 3.0]).expect("yellow")
            })
            .collect();
        let dir = std::env::temp_dir().join(format!("r08-saved-pictures-{}", std::process::id()));
        save_pictures(&pics, 16.0 / 9.0, Some(30.0), &dir).unwrap();
        let (back, aspect, fov) = load_pictures(&dir).unwrap();
        assert_eq!((back.len(), aspect, fov), (pics.len(), 16.0 / 9.0, Some(30.0)));
        for (a, b) in pics.iter().zip(&back) {
            assert_eq!(
                (a.q, a.tip, a.cols, a.rows, &a.yellow, &a.far),
                (b.q, b.tip, b.cols, b.rows, &b.yellow, &b.far)
            );
        }
        let saved_path = dir.join("pictures.json");
        let mut saved: serde_json::Value = serde_json::from_slice(&std::fs::read(&saved_path).unwrap()).unwrap();
        saved.as_object_mut().unwrap().remove("tips");
        std::fs::write(&saved_path, serde_json::to_vec(&saved).unwrap()).unwrap();
        let (legacy, _, _) = load_pictures(&dir).unwrap();
        let pose = pose_of(&pics[0].q);
        assert_eq!(legacy[0].tip, [pose[0], pose[1], pose[2]]);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Works a camera out again from pictures the app saved: `R08_PICTURES=<folder> cargo test --release --lib
    /// replay_saved -- --ignored --nocapture`.
    #[test]
    #[ignore]
    fn replay_saved_pictures() {
        let dir = std::env::var("R08_PICTURES").expect("R08_PICTURES names the folder");
        let (pics, aspect, fov) = load_pictures(std::path::Path::new(&dir)).unwrap();
        let tried = solve_from_pictures(&pics, aspect, fov, &|_| {});
        eprintln!("{} pictures: before {:?}, after {:?}", pics.len(), tried.before, tried.after);
        if let Some(f) = &tried.fit {
            eprintln!("camera {}", f.describe());
        }
    }

    /// Draws what the solver sees in pictures the app saved, into R08_OUT: yellow standing still (dim), yellow that
    /// moves (bright), the spots to cover (red), and the arm where the found camera puts it (blue).
    #[test]
    #[ignore]
    fn draw_saved_pictures() {
        let dir = std::env::var("R08_PICTURES").expect("R08_PICTURES names the folder");
        let out = std::path::PathBuf::from(std::env::var("R08_OUT").expect("R08_OUT names a folder to draw in"));
        std::fs::create_dir_all(&out).unwrap();
        let (pics, aspect, fov) = load_pictures(std::path::Path::new(&dir)).unwrap();
        // R08_FOV: the lens to keep to, degrees high, instead of the saved one.
        let fov = std::env::var("R08_FOV").ok().and_then(|f| f.parse().ok()).or(fov);
        let tried = solve_from_pictures(&pics, aspect, fov, &|_| {});
        eprintln!("before {:?} after {:?}", tried.before, tried.after);
        if let Some(f) = &tried.fit {
            let p = params(f);
            for cells in [0.5, 1.0, 2.0, 3.0] {
                eprintln!(
                    "within {cells} cells of any yellow: {:.2}, of moving yellow: {:.2}",
                    near_yellow(&p, &pics, aspect, cells),
                    near_yellow(&p, &with_cover(&pics, aspect), aspect, cells)
                );
            }
            eprintln!("camera {}", f.describe());
        }
        let covering = with_cover(&pics, aspect);
        let still = still_yellow(&pics);
        for (n, p) in covering.iter().enumerate() {
            let mut img = image::RgbImage::new(p.cols as u32, p.rows as u32);
            for i in 0..p.yellow.len() {
                let c = p.rgb[i];
                let grey = ((c[0] as u32 + c[1] as u32 + c[2] as u32) / 9) as u8;
                let px = if p.yellow[i] && still[i] {
                    [120, 110, 0]
                } else if p.yellow[i] {
                    [255, 230, 0]
                } else {
                    [grey; 3]
                };
                img.put_pixel((i % p.cols) as u32, (i / p.cols) as u32, image::Rgb(px));
            }
            let mut dot = |u: f64, v: f64, c: [u8; 3]| {
                let (x, y) = (u / (UNIT_H * aspect) * p.cols as f64, v / UNIT_H * p.rows as f64);
                if x >= 0.0 && y >= 0.0 && (x as u32) < p.cols as u32 && (y as u32) < p.rows as u32 {
                    img.put_pixel(x as u32, y as u32, image::Rgb(c));
                }
            };
            if let Some(f) = &tried.fit {
                for &x in &p.arm {
                    if let Some([u, v]) = project_params(&params(f), x, aspect, true) {
                        dot(u, v, [40, 120, 255]);
                    }
                }
            }
            for c in &p.cover {
                dot(c[0], c[1], [255, 0, 0]);
            }
            let big = image::imageops::resize(
                &img,
                p.cols as u32 * 4,
                p.rows as u32 * 4,
                image::imageops::FilterType::Nearest,
            );
            big.save(out.join(format!("seen-{}.png", n + 1))).unwrap();
        }
    }
}
