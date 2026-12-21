//! The stream's cameras: where each one is and how it sees, worked out from the spike's tip clicked in its picture at
//! poses the panel reads out. Then the twin can be drawn on the picture. No I/O.
//!
//! A camera is a pinhole, its centre in the middle of the picture, with one term of radial lens bending. The stream is a
//! 4:3 picture stretched to 16:9, so its pixels are wider than tall: see [`scene_aspect`]. Points are in the base frame (metres); a spot in the picture is a fraction of its width and height, so a
//! stream that changes quality keeps its calibration.
use crate::kinematics::{Joints, forward, pose_of, world_to_base};
use crate::reader::{Frame, Region};
use nalgebra::{DMatrix, DVector, Matrix3, Matrix3x4, Matrix4, Rotation3, UnitQuaternion, Vector3};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::sync::{Arc, LazyLock};

#[path = "camera/plate.rs"]
pub mod plate;

type V3 = Vector3<f64>;

/// Clicks needed before a camera can be worked out: this many at the tip, and this many numbers in all (two for a click
/// at the tip, one for a joint). Its lens bending needs more.
pub const MIN_TIPS: usize = 4;
const MIN_NUMBERS: usize = 12;
const BEND_NUMBERS: usize = 16;
/// Fits made in an older way are worked out again.
const FIT_VERSION: u32 = 6;
/// How much wider the stream shows everything than it is: its cameras' 4:3 pictures fill a 16:9 one. Measured from the
/// arm (4/3.00) and from the background alone (4/3.06 ± 0.07).
pub const STRETCH: f64 = 4.0 / 3.0;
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
/// Full-resolution pictures kept for the flange-bolt landmarks during calibration.
pub const BOLT_PICTURE_LIMIT: usize = 12;
const AUTO_NEAR_YELLOW: f64 = 0.5;
/// The marked base and plate use their normal residual weight in the final refinement.
const MARKS_WEIGHT: f64 = 1.0;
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
    /// A bolt on the tool plate, found in the picture: a point like the tip, at the bolt (see [`crate::flange`]).
    Bolt,
    /// The middle of the tool plate's face, found from its rim in the picture (see [`crate::flange`]).
    Plate,
}

impl Mark {
    pub const ALL: [Mark; 4] = [Mark::Tip, Mark::Shoulder, Mark::Elbow, Mark::Wrist];

    pub fn name(self) -> &'static str {
        match self {
            Mark::Tip => "Spike tip",
            Mark::Shoulder => "Shoulder (J2)",
            Mark::Elbow => "Elbow (J3)",
            Mark::Wrist => "Wrist (J5)",
            Mark::Bolt => "Bolt on the tool plate",
            Mark::Plate => "Middle of the tool plate",
        }
    }

    /// The joint, counted from 0.
    fn joint(self) -> Option<usize> {
        match self {
            Mark::Tip | Mark::Bolt | Mark::Plate => None,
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
    /// Width over height of what it sees, without the stream's stretching: [`scene_aspect`] of its picture.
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
    /// Marks in the picture (0..1 across, down): 2 to 4 base footprint corners, or more points tracing an edge on the
    /// base mesh. The base never moves, so the marks pin the camera whatever the arm does.
    #[serde(default)]
    pub base: Option<Vec<[f64; 2]>>,
    /// The view in which `base` was marked; calibration updates `thumb`, so the outline needs its own reference.
    #[serde(default)]
    pub base_thumb: Vec<u8>,
    /// Four corners, in order, of a fixed rectangular plate whose edges follow the robot's base axes.
    #[serde(default)]
    pub plate: Option<[[f64; 2]; 4]>,
    /// The view in which `plate` was marked.
    #[serde(default)]
    pub plate_thumb: Vec<u8>,
    /// Where the plate's edges and the camera are, when surveyed on this computer; see [`Camera::surveyed`].
    #[serde(default)]
    pub survey: Option<plate::Survey>,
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
    /// From the plate the robot stands on ([`plate::aim`]): how far off its edges are (px of a picture 360 high).
    #[serde(default)]
    pub plate: Option<f64>,
}

impl Camera {
    pub fn new(name: String, frame: &Frame) -> Self {
        Self { name, aspect: scene_aspect(frame.w, frame.h), thumb: thumb(frame), ..Default::default() }
    }

    /// Work the camera out again from its points.
    /// Without clicks, a camera worked out from pictures of the arm is kept: calibrate again for those.
    pub fn refit(&mut self) {
        if !self.points.is_empty() {
            let base = self.base.as_deref().filter(|_| same_view(&self.thumb, &self.base_thumb));
            let plate = self.plate.as_ref().filter(|_| same_view(&self.thumb, &self.plate_thumb));
            self.fit = solve_with_base_and_plate(&self.points, self.aspect, self.fov, base, plate);
        }
    }

    /// Which of the stream's cameras it is: by the number the panel showed, or else by its name.
    fn which(&self) -> Option<u32> {
        self.number.or_else(|| {
            let name: String = self.name.to_lowercase().chars().filter(|c| c.is_alphanumeric()).collect();
            name.strip_prefix("camera")?.parse().ok()
        })
    }

    /// The plate as surveyed for this camera, here or by the app's makers, when that was with its lens.
    pub fn surveyed(&self) -> Option<plate::Survey> {
        let own = self.survey.clone().or_else(|| self.which().and_then(plate::Survey::of_camera));
        own.filter(|s| s.suits(self.fov))
    }

    /// Aimed by the plate: surer than by the arm alone.
    pub fn by_plate(&self) -> bool {
        !self.stale() && self.fit.as_ref().is_some_and(|f| f.plate.is_some())
    }

    /// Aimed from the place it was surveyed at, by the plate or the arm: fitting it freely could only move it from there.
    pub fn at_known_place(&self) -> bool {
        !self.stale() && self.fit.as_ref().zip(self.surveyed()).is_some_and(|(f, s)| f.at == s.at)
    }

    /// Worked out in an older way, or not at all.
    pub fn stale(&self) -> bool {
        self.fit.as_ref().is_none_or(|f| f.version != FIT_VERSION)
    }
}

/// How much more than its picture a [`Projector`]'s depth takes in, each way.
const DEPTH_MARGIN: f64 = 1.25;

/// A camera as the 3D view's shader uses it, to lay its picture on the models.
pub struct Projector {
    /// From the base frame to the camera's: right, down and ahead.
    pub turn: Matrix3<f64>,
    pub at: V3,
    /// A spot's share of the picture's width and height per unit of sideways or down over ahead.
    pub scale: [f64; 2],
    pub bend: f64,
    /// The base frame to OpenGL's clip space, for the depth of what the camera sees first.
    pub depth: Matrix4<f64>,
    /// The nearest and furthest depth (m) that holds.
    pub range: [f64; 2],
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

    /// The 3D view from this camera, for a picture of `w` × `h` showing a scene of `aspect`, stretched as the stream is.
    /// Without the lens bending.
    pub fn view(&self, aspect: f64, w: f64, h: f64) -> crate::model::View {
        let r = self.rotation();
        let m = r.matrix();
        let (right, down, ahead) = (m.row(0).transpose(), m.row(1).transpose(), m.row(2).transpose());
        let fov = 2.0 * (UNIT_H / 2.0 / self.focal).atan();
        crate::model::View::looking(V3::from(self.at), right, -down, ahead, fov, w, h).stretched(w / h / aspect)
    }

    /// What the 3D view needs to lay this camera's picture, of a scene of `aspect`, on the models.
    pub fn projector(&self, aspect: f64) -> Projector {
        const NEAR: f64 = 0.2;
        const FAR: f64 = 120.0;
        let turn = self.rotation();
        // Straight lines stay straight for what hides what, so the lens's bending is left out there, and a little more
        // is taken in all round, as a bent picture shows more than a straight one as large.
        let tall = UNIT_H / 2.0 / self.focal * DEPTH_MARGIN;
        let (a, b) = ((FAR + NEAR) / (FAR - NEAR), -2.0 * FAR * NEAR / (FAR - NEAR));
        #[rustfmt::skip]
        let lens = Matrix4::new(
            1.0 / (tall * aspect), 0.0, 0.0, 0.0,
            0.0, 1.0 / tall, 0.0, 0.0,
            0.0, 0.0, a, b,
            0.0, 0.0, 1.0, 0.0,
        );
        let depth = lens * turn.to_homogeneous() * Matrix4::new_translation(&-V3::from(self.at));
        Projector {
            turn: *turn.matrix(),
            at: V3::from(self.at),
            scale: [self.focal / (UNIT_H * aspect), self.focal / UNIT_H],
            bend: self.bend,
            depth,
            range: [NEAR, FAR],
        }
    }

    /// How high the lens sees, in degrees.
    pub fn fov_deg(&self) -> f64 {
        2.0 * (UNIT_H / 2.0 / self.focal).atan().to_degrees()
    }

    /// Whether this fit uses a known lens, if one is set.
    pub fn matches_fov(&self, fov: Option<f64>) -> bool {
        fov.is_none_or(|fov| (self.fov_deg() - fov).abs() < 0.1)
    }

    /// The line of sight through a spot of the picture (fractions across and down): where it starts, at the camera,
    /// and which way it goes, in the base frame.
    pub fn ray(&self, uv: [f64; 2], aspect: f64) -> (V3, V3) {
        // Bent: as far from the middle as the picture shows it. Unbent by Newton's method on r (1 + k r²).
        let x = (uv[0] * UNIT_H * aspect - UNIT_H * aspect / 2.0) / self.focal;
        let y = (uv[1] * UNIT_H - UNIT_H / 2.0) / self.focal;
        let (seen, k) = (x.hypot(y), self.bend);
        let mut r = seen;
        for _ in 0..30 {
            let slope = 1.0 + 3.0 * k * r * r;
            if slope.abs() < 1e-9 {
                break;
            }
            r -= (r * (1.0 + k * r * r) - seen) / slope;
        }
        let scale = if seen > 1e-12 && r.is_finite() && r > 0.0 { r / seen } else { 1.0 };
        let dir = self.rotation().inverse() * V3::new(x * scale, y * scale, 1.0);
        (V3::from(self.at), dir.normalize())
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

/// The point nearest to all these lines of sight (start, unit direction), and how far they pass from it on average;
/// none for fewer than two, or lines too near parallel to cross anywhere certain.
pub fn triangulate(rays: &[(V3, V3)]) -> Option<(V3, f64)> {
    if rays.len() < 2 {
        return None;
    }
    let (mut m, mut b) = (Matrix3::zeros(), V3::zeros());
    for (o, d) in rays {
        let across = Matrix3::identity() - d * d.transpose();
        m += across;
        b += across * o;
    }
    // Two lines crossing at a small angle leave one direction badly pinned: its eigenvalue is near nothing.
    let least = m.symmetric_eigenvalues().min();
    if least < 1e-4 * rays.len() as f64 {
        return None;
    }
    let p = m.try_inverse()? * b;
    let gap = rays.iter().map(|(o, d)| (p - o - d * d.dot(&(p - o))).norm()).sum::<f64>() / rays.len() as f64;
    Some((p, gap))
}

/// The spike's tip seen by two cameras at the same place, against where the panel says it is: how well the cameras
/// agree with each other and with the robot. Distances in millimetres; offsets along WORLD X, Y and Z.
#[derive(Clone, Debug, PartialEq)]
pub struct TipCheck {
    /// Places seen by two cameras.
    pub places: usize,
    /// How far the cameras put the tip from the panel's, as the root of the mean square, and the most.
    pub off_mm: f64,
    pub worst_mm: f64,
    /// The average of those, along each axis: what they all share, such as a camera or the model being off as a whole.
    pub bias_mm: [f64; 3],
    /// How far the two lines of sight pass from where they nearly cross, on average.
    pub gap_mm: f64,
}

/// A click on the spike's tip in a camera's picture (fractions), and where the panel said the tip was (WORLD inches).
pub type TipSighting = (usize, [f64; 2], [f64; 3]);

/// Check the cameras against each other with the spike's tip: each place clicked in two cameras' pictures, the clicks'
/// lines of sight crossed. From the clicks the cameras were worked out from, at the tip, and `more` clicked for this.
pub fn tip_check(cameras: &[Camera], more: &[TipSighting]) -> Option<TipCheck> {
    const SAME_IN: f64 = 0.05;
    let mut seen: Vec<TipSighting> = more.to_vec();
    for (i, c) in cameras.iter().enumerate() {
        seen.extend(c.points.iter().filter(|p| p.mark == Mark::Tip).map(|p| (i, p.at, p.tip)));
    }
    let fit = |i: usize| cameras.get(i).and_then(|c| c.fit.as_ref().filter(|f| believable(f)).map(|f| (f, c.aspect)));
    let mut offs: Vec<(V3, f64)> = Vec::new();
    let mut used = vec![false; seen.len()];
    for a in 0..seen.len() {
        if used[a] {
            continue;
        }
        let tip = seen[a].2;
        let near = |s: &TipSighting| (0..3).all(|k| (s.2[k] - tip[k]).abs() < SAME_IN);
        // One sighting from each camera at this place: the newest, as clicks later on one camera take over.
        let mut by_cam: Vec<(usize, [f64; 2])> = Vec::new();
        for b in a..seen.len() {
            if near(&seen[b]) {
                used[b] = true;
                let (cb, uv, _) = seen[b];
                match by_cam.iter_mut().find(|(c, _)| *c == cb) {
                    Some(e) => e.1 = uv,
                    None => by_cam.push((cb, uv)),
                }
            }
        }
        let rays: Vec<(V3, V3)> =
            by_cam.iter().filter_map(|&(c, uv)| fit(c).map(|(f, aspect)| f.ray(uv, aspect))).collect();
        if let Some((p, gap)) = triangulate(&rays) {
            offs.push((p - world_to_base(tip), gap));
        }
    }
    if offs.is_empty() {
        return None;
    }
    let n = offs.len() as f64;
    let mm = |v: f64| v * 1000.0;
    let bias = offs.iter().map(|(d, _)| *d).sum::<V3>() / n;
    Some(TipCheck {
        places: offs.len(),
        off_mm: mm((offs.iter().map(|(d, _)| d.norm_squared()).sum::<f64>() / n).sqrt()),
        worst_mm: mm(offs.iter().map(|(d, _)| d.norm()).fold(0.0, f64::max)),
        bias_mm: [mm(bias.x), mm(bias.y), mm(bias.z)],
        gap_mm: mm(offs.iter().map(|(_, g)| g).sum::<f64>() / n),
    })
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
    // A bolt or the plate's middle, found in the picture, is a point as good as the tip.
    let tips = usable.iter().filter(|p| p.mark.joint().is_none()).count();
    let numbers = usable.iter().map(|p| if p.mark.joint().is_none() { 2 } else { 1 }).sum::<usize>();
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
    /// A fixed plate's four corners, in the fit's units; its dimensions need not be known.
    plate: Vec<[f64; 2]>,
    /// Weight for base and plate marks relative to their normal residuals.
    marks: f64,
}

impl Problem<'_> {
    fn new_with_plate<'a>(
        points: &[Point],
        pictures: &'a [ArmPicture],
        aspect: f64,
        fov: Option<f64>,
        base: Option<&[[f64; 2]]>,
        plate: Option<&[[f64; 2]; 4]>,
    ) -> Problem<'a> {
        let clicks =
            points.iter().filter_map(|p| Some((p.seen()?, [p.at[0] * UNIT_H * aspect, p.at[1] * UNIT_H]))).collect();
        let focal = fov.map(focal_of);
        Problem {
            clicks,
            pictures,
            aspect,
            focal,
            reach: ARM_FAR,
            base: in_units(base.unwrap_or_default(), aspect),
            plate: in_units(plate.map_or(&[][..], |p| &p[..]), aspect),
            marks: 1.0,
        }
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
        let marked = r.len();
        if !self.base.is_empty() {
            base_misses(p, &self.base, self.aspect, &mut r);
        }
        if !self.plate.is_empty() {
            plate_misses(p, &self.plate, self.aspect, &mut r);
        }
        r[marked..].iter_mut().for_each(|v| *v *= self.marks);
        for pic in self.pictures {
            pic.misses(p, self.aspect, self.reach, &mut r);
            pic.uncovered(p, self.aspect, self.reach, &mut r);
        }
        DVector::from_vec(r)
    }

    fn fit_cost(&self, p: &[f64; 8]) -> f64 {
        if self.base.is_empty() && self.plate.is_empty() {
            arm_off(p, self.pictures, self.aspect)
        } else {
            self.residuals(p).norm_squared()
        }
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
            plate: None,
        })
    }
}

/// The corners of the robot's base where it stands on its plate, in the base frame (m), going round. Measured from the
/// base's mesh: 691 mm front to back and 605 mm across, with its corners cut off a little.
const BASE_CORNERS: [[f64; 2]; 4] = [[0.348, 0.302], [-0.343, 0.302], [-0.343, -0.302], [0.348, -0.302]];
/// A fixed base corner must stay influential alongside many pictures of the moving arm.
const BASE_WEIGHT: f64 = 4.0;
const BASE_OUTLINE_WEIGHT: f64 = 12.0;
const PLATE_AXIS_WEIGHT: f64 = 3.0;

/// The base's corners, in the WORLD frame the fit uses.
fn base_corners() -> [V3; 4] {
    let frame = crate::model::part_frames(&forward(&[0.0; 6]))[0];
    BASE_CORNERS.map(|[x, y]| (frame * V3::new(x, y, 0.0).push(1.0)).xyz())
}

struct BaseFeatureEdge {
    a: V3,
    b: V3,
    normals: Vec<V3>,
}

#[derive(Clone, Copy)]
struct ProjectedBaseEdge {
    index: usize,
    segment: [[f64; 2]; 2],
}

/// An edge of the base mesh by its two ends' exact coordinates, to find the triangles that share it.
type EdgeKey = ([u32; 3], [u32; 3]);

fn base_feature_edges() -> &'static [BaseFeatureEdge] {
    static EDGES: LazyLock<Vec<BaseFeatureEdge>> = LazyLock::new(|| {
        let vertices = crate::model::robot_parts()[0].clone();
        let centre = vertices.iter().map(|v| V3::new(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64)).sum::<V3>()
            / vertices.len().max(1) as f64;
        let key = |p: [f32; 3]| p.map(|x| if x == 0.0 { 0 } else { x.to_bits() });
        let mut edges: HashMap<EdgeKey, ([V3; 2], Vec<V3>)> = HashMap::new();
        for triangle in vertices.chunks_exact(3) {
            let points: [V3; 3] = std::array::from_fn(|i| {
                V3::new(triangle[i].pos[0] as f64, triangle[i].pos[1] as f64, triangle[i].pos[2] as f64)
            });
            let Some(mut normal) = (points[1] - points[0]).cross(&(points[2] - points[0])).try_normalize(1e-12) else {
                continue;
            };
            if normal.dot(&(points.iter().sum::<V3>() / 3.0 - centre)) < 0.0 {
                normal = -normal;
            }
            for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                let (ka, kb) = (key(triangle[i].pos), key(triangle[j].pos));
                let (id, ends) =
                    if ka <= kb { ((ka, kb), [points[i], points[j]]) } else { ((kb, ka), [points[j], points[i]]) };
                edges.entry(id).or_insert_with(|| (ends, Vec::new())).1.push(normal);
            }
        }
        let crease = 15_f64.to_radians().cos();
        let mut edges: Vec<_> = edges
            .into_values()
            .filter_map(|(ends, normals)| {
                let long_enough = (ends[1] - ends[0]).norm() >= 0.05;
                let sharp = normals.len() == 1
                    || normals.iter().enumerate().any(|(i, a)| normals.iter().skip(i + 1).any(|b| a.dot(b) < crease));
                (long_enough && sharp).then_some(BaseFeatureEdge { a: ends[0], b: ends[1], normals })
            })
            .collect();
        edges.sort_by(|a, b| {
            a.a.x
                .total_cmp(&b.a.x)
                .then(a.a.y.total_cmp(&b.a.y))
                .then(a.a.z.total_cmp(&b.a.z))
                .then(a.b.x.total_cmp(&b.b.x))
                .then(a.b.y.total_cmp(&b.b.y))
                .then(a.b.z.total_cmp(&b.b.z))
        });
        edges
    });
    &EDGES
}

fn base_feature_neighbors() -> &'static [Vec<usize>] {
    static NEIGHBORS: LazyLock<Vec<Vec<usize>>> = LazyLock::new(|| {
        let edges = base_feature_edges();
        let key = |v: V3| {
            [v.x, v.y, v.z].map(|x| {
                let x = x as f32;
                if x == 0.0 { 0 } else { x.to_bits() }
            })
        };
        let mut touching: HashMap<[u32; 3], Vec<usize>> = HashMap::new();
        for (i, edge) in edges.iter().enumerate() {
            touching.entry(key(edge.a)).or_default().push(i);
            touching.entry(key(edge.b)).or_default().push(i);
        }
        let mut neighbors = vec![Vec::new(); edges.len()];
        for touching in touching.values() {
            for &i in touching {
                neighbors[i].extend(touching.iter().copied().filter(|&j| j != i));
            }
        }
        for adjacent in &mut neighbors {
            adjacent.sort_unstable();
            adjacent.dedup();
        }
        neighbors
    });
    &NEIGHBORS
}

fn base_feature_components() -> &'static [Vec<usize>] {
    static COMPONENTS: LazyLock<Vec<Vec<usize>>> = LazyLock::new(|| {
        let edges = base_feature_edges();
        let key = |v: V3| {
            [v.x, v.y, v.z].map(|x| {
                let x = x as f32;
                if x == 0.0 { 0 } else { x.to_bits() }
            })
        };
        let mut touching: HashMap<[u32; 3], Vec<usize>> = HashMap::new();
        for (i, edge) in edges.iter().enumerate() {
            touching.entry(key(edge.a)).or_default().push(i);
            touching.entry(key(edge.b)).or_default().push(i);
        }
        let mut seen = vec![false; edges.len()];
        let mut components = Vec::new();
        for start in 0..edges.len() {
            if seen[start] {
                continue;
            }
            let mut pending = vec![start];
            let mut component = Vec::new();
            seen[start] = true;
            while let Some(i) = pending.pop() {
                component.push(i);
                for point in [edges[i].a, edges[i].b] {
                    if let Some(neighbors) = touching.get(&key(point)) {
                        for &j in neighbors {
                            if !seen[j] {
                                seen[j] = true;
                                pending.push(j);
                            }
                        }
                    }
                }
            }
            components.push(component);
        }
        components
    });
    &COMPONENTS
}

fn project_base_edge(
    p: &[f64; 8],
    aspect: f64,
    turn: &Rotation3<f64>,
    at: V3,
    edge: &BaseFeatureEdge,
) -> Option<[[f64; 2]; 2]> {
    let toward_camera = (at - (edge.a + edge.b) / 2.0).try_normalize(1e-12)?;
    if !edge.normals.iter().any(|normal| normal.dot(&toward_camera) > 0.0) {
        return None;
    }
    let in_front = |v: V3| (turn * (v - at)).z > 0.05;
    if !in_front(edge.a) || !in_front(edge.b) {
        return None;
    }
    Some([project_params(p, edge.a, aspect, false)?, project_params(p, edge.b, aspect, false)?])
}

fn projected_base_edge_components(p: &[f64; 8], aspect: f64) -> Vec<Vec<ProjectedBaseEdge>> {
    let (edges, turn, at) =
        (base_feature_edges(), Rotation3::new(V3::new(p[0], p[1], p[2])), V3::new(p[3], p[4], p[5]));
    base_feature_components()
        .iter()
        .filter_map(|component| {
            let projected: Vec<_> = component
                .iter()
                .filter_map(|&i| {
                    project_base_edge(p, aspect, &turn, at, &edges[i])
                        .map(|segment| ProjectedBaseEdge { index: i, segment })
                })
                .collect();
            (projected.len() >= 3).then_some(projected)
        })
        .collect()
}

/// Corners marked in the picture (0..1 across, down) in the fit's units.
fn in_units(b: &[[f64; 2]], aspect: f64) -> Vec<[f64; 2]> {
    b.iter().map(|&[x, y]| [x * UNIT_H * aspect, y * UNIT_H]).collect()
}

fn sample_outline(outline: &[[f64; 2]], count: usize) -> Vec<[f64; 2]> {
    let lengths: Vec<f64> = (0..outline.len())
        .map(|i| {
            let a = outline[i];
            let b = outline[(i + 1) % outline.len()];
            (b[0] - a[0]).hypot(b[1] - a[1])
        })
        .collect();
    let perimeter = lengths.iter().sum::<f64>();
    (0..count)
        .map(|k| {
            let mut distance = perimeter * k as f64 / count as f64;
            for (i, &length) in lengths.iter().enumerate() {
                if distance <= length || i + 1 == lengths.len() {
                    let a = outline[i];
                    let b = outline[(i + 1) % outline.len()];
                    let t = if length > 1e-12 { distance / length } else { 0.0 };
                    return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
                }
                distance -= length;
            }
            outline[0]
        })
        .collect()
}

fn nearest_on_segment(point: [f64; 2], [a, b]: [[f64; 2]; 2]) -> [f64; 2] {
    let edge = [b[0] - a[0], b[1] - a[1]];
    let length2 = edge[0] * edge[0] + edge[1] * edge[1];
    let along = if length2 > 1e-12 {
        (((point[0] - a[0]) * edge[0] + (point[1] - a[1]) * edge[1]) / length2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    [a[0] + along * edge[0], a[1] + along * edge[1]]
}

const OUTLINE_SAMPLES: usize = 32;
const OUTLINE_CONTINUITY: f64 = 0.5;
const OUTLINE_STARTS: usize = 8;

fn ordered_outline_match(
    samples: &[[f64; 2]],
    edges: &[ProjectedBaseEdge],
    neighbors: &[Vec<usize>],
) -> Option<(f64, Vec<usize>, Vec<[f64; 2]>)> {
    if samples.len() < 3 || edges.is_empty() {
        return None;
    }
    let local_by_id: HashMap<usize, usize> = edges.iter().enumerate().map(|(i, edge)| (edge.index, i)).collect();
    let adjacent: Vec<Vec<usize>> = edges
        .iter()
        .enumerate()
        .map(|(i, edge)| {
            std::iter::once(i)
                .chain(neighbors.get(edge.index).into_iter().flatten().filter_map(|id| local_by_id.get(id).copied()))
                .collect()
        })
        .collect();
    let projected: Vec<Vec<[f64; 2]>> = samples
        .iter()
        .map(|&point| edges.iter().map(|edge| nearest_on_segment(point, edge.segment)).collect())
        .collect();
    let point_cost = |i: usize, j: usize| {
        (samples[i][0] - projected[i][j][0]).powi(2) + (samples[i][1] - projected[i][j][1]).powi(2)
    };
    let continuity_cost = |i: usize, before: usize, after: usize| {
        let dx = projected[i][after][0] - projected[i - 1][before][0] - (samples[i][0] - samples[i - 1][0]);
        let dy = projected[i][after][1] - projected[i - 1][before][1] - (samples[i][1] - samples[i - 1][1]);
        OUTLINE_CONTINUITY * (dx * dx + dy * dy)
    };
    let mut starts: Vec<usize> = (0..edges.len()).collect();
    starts.sort_by(|&a, &b| point_cost(0, a).total_cmp(&point_cost(0, b)));
    starts.truncate(OUTLINE_STARTS);
    let mut best: Option<(f64, Vec<usize>, Vec<[f64; 2]>)> = None;
    for start in starts {
        let mut costs = vec![f64::INFINITY; edges.len()];
        costs[start] = point_cost(0, start);
        let mut parent = vec![vec![usize::MAX; edges.len()]; samples.len()];
        for i in 1..samples.len() {
            let mut next = vec![f64::INFINITY; edges.len()];
            for after in 0..edges.len() {
                for &before in &adjacent[after] {
                    let cost = costs[before] + point_cost(i, after) + continuity_cost(i, before, after);
                    if cost < next[after] {
                        next[after] = cost;
                        parent[i][after] = before;
                    }
                }
            }
            costs = next;
        }
        for &end in &adjacent[start] {
            let closure_dx = projected[0][start][0]
                - projected[samples.len() - 1][end][0]
                - (samples[0][0] - samples[samples.len() - 1][0]);
            let closure_dy = projected[0][start][1]
                - projected[samples.len() - 1][end][1]
                - (samples[0][1] - samples[samples.len() - 1][1]);
            let cost = costs[end] + OUTLINE_CONTINUITY * (closure_dx * closure_dx + closure_dy * closure_dy);
            if best.as_ref().is_some_and(|(best_cost, _, _)| cost >= *best_cost) {
                continue;
            }
            let mut path = vec![usize::MAX; samples.len()];
            path[samples.len() - 1] = end;
            for i in (1..samples.len()).rev() {
                path[i - 1] = parent[i][path[i]];
            }
            if path[0] != start {
                continue;
            }
            let matches = path.iter().enumerate().map(|(i, &j)| projected[i][j]).collect();
            best = Some((cost, path.into_iter().map(|i| edges[i].index).collect(), matches));
        }
    }
    best
}

/// Points along a trace, and the matching points on the base mesh's outline, in the fit's units.
type OutlineMatches = (Vec<[f64; 2]>, Vec<[f64; 2]>);

fn best_outline_matches(p: &[f64; 8], marked: &[[f64; 2]], aspect: f64) -> Option<OutlineMatches> {
    if marked.len() <= 4 {
        return None;
    }
    let samples = sample_outline(marked, OUTLINE_SAMPLES);
    let mut best: Option<(f64, Vec<[f64; 2]>)> = None;
    for edges in projected_base_edge_components(p, aspect) {
        let Some((cost, _, matches)) = ordered_outline_match(&samples, &edges, base_feature_neighbors()) else {
            continue;
        };
        if best.as_ref().is_none_or(|(best_cost, _)| cost < *best_cost) {
            best = Some((cost, matches));
        }
    }
    best.map(|(_, matches)| (samples, matches))
}

/// Each trace sample and its match on one closed path through connected projected mesh edges, in picture fractions.
pub fn base_outline_matches(fit: &Fit, aspect: f64, outline: &[[f64; 2]]) -> Option<Vec<[[f64; 2]; 2]>> {
    let (samples, matches) = best_outline_matches(&params(fit), &in_units(outline, aspect), aspect)?;
    Some(
        samples
            .into_iter()
            .zip(matches)
            .map(|(point, nearest)| {
                [
                    [point[0] / (UNIT_H * aspect), point[1] / UNIT_H],
                    [nearest[0] / (UNIT_H * aspect), nearest[1] / UNIT_H],
                ]
            })
            .collect(),
    )
}

/// How far the base's corners are from those marked, two numbers each. Two marked corners may be any pair; three or
/// four must follow the base perimeter. More than four marks are fitted to prominent edges on the projected base mesh.
/// Behind the camera counts as far off.
fn base_misses(p: &[f64; 8], marked: &[[f64; 2]], aspect: f64, out: &mut Vec<f64>) {
    if marked.len() > 4 {
        let Some((samples, matches)) = best_outline_matches(p, marked, aspect) else {
            out.extend(std::iter::repeat_n(1e4, 4 * OUTLINE_SAMPLES));
            return;
        };
        let scale = BASE_OUTLINE_WEIGHT / (OUTLINE_SAMPLES as f64).sqrt();
        let continuity_scale = scale * OUTLINE_CONTINUITY.sqrt();
        for i in 0..OUTLINE_SAMPLES {
            let point = samples[i];
            let q = matches[i];
            out.extend([(point[0] - q[0]) * scale, (point[1] - q[1]) * scale]);
            let previous = (i + OUTLINE_SAMPLES - 1) % OUTLINE_SAMPLES;
            let dx = q[0] - matches[previous][0] - (point[0] - samples[previous][0]);
            let dy = q[1] - matches[previous][1] - (point[1] - samples[previous][1]);
            out.extend([dx * continuity_scale, dy * continuity_scale]);
        }
        return;
    }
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
        let count = if marked.len() > 4 { 64 } else { marked.len() };
        out.extend(std::iter::repeat_n(1e4, 2 * count));
        return;
    };
    let mut ways = Vec::new();
    if marked.len() == 2 {
        for i in 0..4 {
            for j in i + 1..4 {
                ways.push(vec![i, j]);
                ways.push(vec![j, i]);
            }
        }
    } else {
        for start in 0..4 {
            for step in [1, 3] {
                ways.push((0..marked.len()).map(|i| (start + step * i) % 4).collect());
            }
        }
    }
    let cost = |d: &[[f64; 2]]| d.iter().map(|d| d[0] * d[0] + d[1] * d[1]).sum::<f64>();
    let best = ways
        .into_iter()
        .map(|way| {
            way.iter()
                .enumerate()
                .map(|(i, &j)| [seen[j][0] - marked[i][0], seen[j][1] - marked[i][1]])
                .collect::<Vec<_>>()
        })
        .min_by(|a, b| cost(a).total_cmp(&cost(b)))
        .expect("at least one way");
    out.extend(best.iter().flat_map(|d| [d[0] * BASE_WEIGHT, d[1] * BASE_WEIGHT]));
}

fn undistort_mark(mark: [f64; 2], p: &[f64; 8], aspect: f64) -> Option<[f64; 2]> {
    let distorted = [(mark[0] - UNIT_H * aspect / 2.0) / p[6], (mark[1] - UNIT_H / 2.0) / p[6]];
    let rd = distorted[0].hypot(distorted[1]);
    let mut ru = rd;
    for _ in 0..10 {
        let r2 = ru * ru;
        let slope = 1.0 + 3.0 * p[7] * r2;
        if !slope.is_finite() || slope.abs() < 1e-8 {
            return None;
        }
        ru = (ru - (ru * (1.0 + p[7] * r2) - rd) / slope).max(0.0);
    }
    let scale = if rd > 1e-12 { ru / rd } else { 1.0 };
    Some([distorted[0] * scale, distorted[1] * scale])
}

/// Plate edges parallel to each base axis must pass through that axis's vanishing point. This constrains camera
/// orientation without needing the plate's size or where it sits around the robot's base.
fn plate_misses(p: &[f64; 8], marked: &[[f64; 2]], aspect: f64, out: &mut Vec<f64>) {
    if marked.len() != 4 {
        return;
    }
    let Some(points): Option<Vec<[f64; 2]>> = marked.iter().map(|&m| undistort_mark(m, p, aspect)).collect() else {
        out.extend([1e4; 4]);
        return;
    };
    let line = |a: [f64; 2], b: [f64; 2]| {
        let mut l = [a[1] - b[1], b[0] - a[0], a[0] * b[1] - b[0] * a[1]];
        let norm = l[0].hypot(l[1]).max(1e-12);
        l.iter_mut().for_each(|v| *v /= norm);
        l
    };
    let lines = [
        line(points[0], points[1]),
        line(points[1], points[2]),
        line(points[2], points[3]),
        line(points[3], points[0]),
    ];
    let frame = crate::model::part_frames(&forward(&[0.0; 6]))[0];
    let axes = [frame.column(0).xyz(), frame.column(1).xyz()];
    let turn = Rotation3::new(V3::new(p[0], p[1], p[2]));
    let directions = axes.map(|axis| turn * axis);
    let spans = [
        (points[1][0] - points[0][0]).hypot(points[1][1] - points[0][1]),
        (points[2][0] - points[1][0]).hypot(points[2][1] - points[1][1]),
        (points[3][0] - points[2][0]).hypot(points[3][1] - points[2][1]),
        (points[0][0] - points[3][0]).hypot(points[0][1] - points[3][1]),
    ];
    let residuals = |x_axis: usize| {
        std::array::from_fn::<_, 4, _>(|i| {
            let d = directions[if i % 2 == 0 { x_axis } else { 1 - x_axis }];
            let incidence = lines[i][0] * d.x + lines[i][1] * d.y + lines[i][2] * d.z;
            incidence * p[6] * spans[i] * PLATE_AXIS_WEIGHT
        })
    };
    let x_first = residuals(0);
    let y_first = residuals(1);
    let cost = |r: &[f64; 4]| r.iter().map(|v| v * v).sum::<f64>();
    let best = if cost(&x_first) <= cost(&y_first) { x_first } else { y_first };
    out.extend(best);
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

/// Zoom used by Reset Camera for the standard front and side views.
pub fn reset_zoom_for_camera(number: u32) -> Option<f64> {
    match number {
        1 => Some(1.0),
        2 => Some(4.0),
        _ => None,
    }
}

/// Width over height of the scene in a stream picture of `w` × `h` pixels, undoing the stream's stretching.
pub fn scene_aspect(w: usize, h: usize) -> f64 {
    w as f64 / h as f64 / STRETCH
}

/// An aspect saved before the stretching was known is the picture's own, 16:9 or about; it is made the scene's.
pub fn upgraded_aspect(saved: f64) -> f64 {
    if saved > 1.55 { saved / STRETCH } else { saved }
}

/// The bending of a stream camera's lens zoomed out (barrel), measured from the background as the camera turned.
pub const WIDE_BEND: f64 = -0.1835;

/// The lens's bending at this focal length, where it was measured: zoomed out only. Zoomed in, the picture is the middle
/// of the lens's, which hardly bends.
pub fn lens_bend(focal: f64) -> f64 {
    let wide = focal_of(fov_of_zoom(1.0));
    if (focal / wide - 1.0).abs() < 0.02 { WIDE_BEND } else { 0.0 }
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
    solve_with_base_and_plate(points, aspect, fov, base, None)
}

/// Likewise, with the fixed plate's four corners in order; its dimensions need not be known.
pub fn solve_with_base_and_plate(
    points: &[Point],
    aspect: f64,
    fov: Option<f64>,
    base: Option<&[[f64; 2]]>,
    plate: Option<&[[f64; 2]; 4]>,
) -> Option<Fit> {
    if missing(points).is_some() {
        return None;
    }
    let problem = Problem::new_with_plate(points, &[], aspect, fov, base, plate);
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
    refine_with_arm_and_base_and_plate(points, pictures, aspect, fov, base, None, start)
}

/// Likewise, including a fixed rectangular plate whose edges follow the robot's base axes.
pub fn refine_with_arm_and_base_and_plate(
    points: &[Point],
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    base: Option<&[[f64; 2]]>,
    plate: Option<&[[f64; 2]; 4]>,
    start: &Fit,
) -> ArmTry {
    let p0 = params(start);
    let before = (on_yellow(&p0, pictures, aspect), arm_off(&p0, pictures, aspect));
    if pictures.is_empty() {
        return ArmTry { fit: None, before, after: before };
    }
    // Near the camera already, all the yellow helps; the spots to cover keep the arm from shrinking onto some of it.
    let whole = whole_with_cover(pictures, &with_cover(pictures, aspect));
    let problem = Problem::new_with_plate(points, &whole, aspect, fov, base, plate);
    // Without the lens bending: the pictures say little about it, and with a narrow lens it runs away.
    let (p, _) = refine(p0, &problem, false, 60);
    let (p, _) = without_hidden(p, &problem, &|_| {});
    // Refine once more with the marked base and plate, at their normal residual weight.
    let problem = Problem { marks: MARKS_WEIGHT, ..problem };
    let p = if problem.base.is_empty() && problem.plate.is_empty() {
        p
    } else {
        let (q, _) = refine(p, &problem, false, 60);
        if q.iter().all(|v| v.is_finite()) && believable_params(&q) { q } else { p }
    };
    let after = (on_yellow(&p, pictures, aspect), arm_off(&p, pictures, aspect));
    // With the base marked the fit weighs it against the arm, so it is better when the two together are nearer.
    let nearer = if problem.base.is_empty() && problem.plate.is_empty() {
        after.1 < before.1 * 0.98
    } else {
        problem.residuals(&p).norm_squared() < problem.residuals(&p0).norm_squared() * 0.98
    };
    let fit = problem.fit(p).filter(|f| believable(f) && nearer);
    ArmTry { fit, before, after }
}

/// How far a camera puts the arm from the yellow and the base from its marked corners, weighed together as the fit
/// weighs them: to choose between cameras when the base is marked. Smaller is better.
pub fn arm_and_base_off(
    fit: &Fit,
    points: &[Point],
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    base: &[[f64; 2]],
) -> f64 {
    arm_and_base_and_plate_off(fit, points, pictures, aspect, fov, Some(base), None)
}

/// How far a camera puts the arm, base and fixed plate from their marks, using the final refinement's residual weights.
pub fn arm_and_base_and_plate_off(
    fit: &Fit,
    points: &[Point],
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    base: Option<&[[f64; 2]]>,
    plate: Option<&[[f64; 2]; 4]>,
) -> f64 {
    let whole = whole_with_cover(pictures, &with_cover(pictures, aspect));
    let problem = Problem { marks: MARKS_WEIGHT, ..Problem::new_with_plate(points, &whole, aspect, fov, base, plate) };
    problem.residuals(&params(fit)).norm_squared()
}

/// How far a camera misses what was marked by hand, each kind as the root mean square in pixels of a picture 1000
/// high: the base (its corners, or its traced outline), the plate's edges from the base's axes, and clicked points.
/// None for a kind not marked.
pub fn marks_missed(
    fit: &Fit,
    points: &[Point],
    aspect: f64,
    base: Option<&[[f64; 2]]>,
    plate: Option<&[[f64; 2]; 4]>,
) -> [Option<f64>; 3] {
    let p = params(fit);
    // Over pairs (across, down) of a point's miss, or over single distances from a line.
    let rms = |v: &[f64], per: usize| {
        (!v.is_empty()).then(|| (v.iter().map(|x| x * x).sum::<f64>() / (v.len() / per) as f64).sqrt())
    };
    let base = base.filter(|b| !b.is_empty()).and_then(|b| {
        let mut out = Vec::new();
        base_misses(&p, &in_units(b, aspect), aspect, &mut out);
        if b.len() > 4 {
            // Each sample's miss then its continuity with the one before, scaled up alike.
            let scale = BASE_OUTLINE_WEIGHT / (OUTLINE_SAMPLES as f64).sqrt();
            let misses: Vec<f64> = out.chunks(4).flat_map(|c| [c[0] / scale, c[1] / scale]).collect();
            rms(&misses, 2)
        } else {
            rms(&out.iter().map(|v| v / BASE_WEIGHT).collect::<Vec<_>>(), 2)
        }
    });
    let plate = plate.and_then(|c| {
        let mut out = Vec::new();
        plate_misses(&p, &in_units(&c[..], aspect), aspect, &mut out);
        // One number per edge: how far it misses its axis's vanishing point, times its length.
        rms(&out.iter().map(|v| v / PLATE_AXIS_WEIGHT).collect::<Vec<_>>(), 1)
    });
    let clicked = (!points.is_empty()).then(|| Problem::new_with_plate(points, &[], aspect, None, None, None));
    let points = clicked.and_then(|c| c.fit(p)).map(|f| f.rms);
    [base, plate, points]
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
    solve_from_pictures_and_base_and_plate(pictures, aspect, fov, base, None, progress)
}

/// Likewise, with the fixed plate's four corners in order; its dimensions need not be known.
pub fn solve_from_pictures_and_base_and_plate(
    pictures: &[ArmPicture],
    aspect: f64,
    fov: Option<f64>,
    base: Option<&[[f64; 2]]>,
    plate: Option<&[[f64; 2]; 4]>,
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
    let plate = in_units(plate.map_or(&[][..], |p| &p[..]), aspect);
    let guess = Problem {
        clicks,
        pictures: &[],
        aspect,
        focal,
        reach: ARM_FAR,
        base: base.clone(),
        plate: plate.clone(),
        marks: 1.0,
    };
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
    let wide = Problem {
        clicks: vec![],
        pictures: &covering,
        aspect,
        focal,
        reach: FAR_MOST,
        base: base.clone(),
        plate: plate.clone(),
        marks: 1.0,
    };
    let near = Problem {
        clicks: vec![],
        pictures: &covering,
        aspect,
        focal,
        reach: ARM_FAR,
        base: base.clone(),
        plate: plate.clone(),
        marks: 1.0,
    };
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
                    plate: plate.clone(),
                    marks: 1.0,
                },
                &Problem {
                    clicks: vec![],
                    pictures: &covering,
                    aspect,
                    focal: held,
                    reach: ARM_FAR,
                    base: base.clone(),
                    plate: plate.clone(),
                    marks: 1.0,
                },
            )
        },
        &|f| progress(0.25 + 0.75 * f),
    );
    let best = refined
        .into_iter()
        .filter(|p| p.iter().all(|v| v.is_finite()) && believable_params(p))
        .min_by(|a, b| near.fit_cost(a).total_cmp(&near.fit_cost(b)));
    let before = picked.first().map_or(none.before, score);
    let Some(p) = best else { return ArmTry { before, ..none } };
    // Last, all the yellow and the whole arm, from where the moving yellow put it: the parts that hardly move can tell
    // distance from zoom. Keep the polish only when it clearly improves the fit objective.
    let whole = whole_with_cover(pictures, &covering);
    let all = Problem {
        clicks: vec![],
        pictures: &whole,
        aspect,
        focal,
        reach: ARM_FAR,
        base: base.clone(),
        plate: plate.clone(),
        marks: 1.0,
    };
    let (polished, _) = refine(p, &all, false, 60);
    let kept = polished.iter().all(|v| v.is_finite())
        && believable_params(&polished)
        && all.fit_cost(&polished) <= all.fit_cost(&p) * 0.97;
    let p = if kept { polished } else { p };
    let (p, _) = without_hidden(p, &all, &|f| progress(0.97 + 0.03 * f));
    // The arm said which camera it is, and is enough of it on the yellow. What was marked by hand is what the user
    // sees from the camera: last, it counts first, so the camera goes where the marks put it, near there. Not before:
    // the base is nearly square and the plate's edges do not say which axis is which, so the marks alone fit a camera
    // turned a quarter round about as well.
    if score(&p).0 < AUTO_NEAR_YELLOW {
        progress(1.0);
        return ArmTry { before, after: score(&p), ..none };
    }
    let p = if base.is_empty() && plate.is_empty() {
        p
    } else {
        let marked = Problem { base: base.clone(), plate: plate.clone(), clicks: vec![], marks: MARKS_WEIGHT, ..all };
        let (q, _) = refine(p, &marked, false, 60);
        if q.iter().all(|v| v.is_finite()) && believable_params(&q) { q } else { p }
    };
    progress(1.0);
    let after = score(&p);
    let fit = near.fit(p).map(|f| Fit { arm: Some(after.0), ..f });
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
/// only when it stays believable and improves the fit objective. Also the points left out.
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
            plate: problem.plate.clone(),
            marks: problem.marks,
        };
        let (q, _) = refine(p, &fewer, false, 40);
        progress((round + 1) as f32 / 2.0);
        if !(q.iter().all(|v| v.is_finite()) && believable_params(&q)) || fewer.fit_cost(&q) >= fewer.fit_cost(&p) {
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
    /// Known stream overlays in the reduced picture coordinate system.
    #[serde(default)]
    excluded: Vec<Vec<Region>>,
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
        excluded: pictures.iter().map(|p| p.excluded.clone()).collect(),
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
        let excluded = saved.excluded.get(i).map_or(&[][..], Vec::as_slice);
        if let Some(mut pic) = ArmPicture::new_with_tip_excluding(&Frame { w, h, bgra }, *q, tip, excluded) {
            pic.forget_source();
            out.push(pic);
        }
    }
    Ok((out, upgraded_aspect(saved.aspect), saved.fov))
}

/// Which cells are yellow in nearly every picture: something standing there, not the arm moving.
fn still_yellow(pictures: &[ArmPicture]) -> Vec<bool> {
    (0..pictures.first().map_or(0, |p| p.yellow.len()))
        .map(|i| {
            let (yellow, valid) = pictures.iter().fold((0, 0), |(yellow, valid), p| {
                let seen = p.valid.get(i) == Some(&true);
                (yellow + (seen && p.yellow.get(i) == Some(&true)) as usize, valid + seen as usize)
            });
            valid > 0 && yellow * 4 >= valid * 3
        })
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
        && (base.x / base.z).abs() <= half_h * 4.0 / 3.0 * (1.0 + 2.0 * BASE_BEYOND);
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
        if !bend {
            p[7] = lens_bend(f);
        }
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
#[derive(Clone)]
pub struct ArmPicture {
    pub q: Joints,
    /// The spike's position from the panel's WORLD read-out, in inches.
    pub tip: [f64; 3],
    cols: usize,
    rows: usize,
    /// The small picture's colours, to save it, and which cells are yellow. Shared between copies: they are large.
    rgb: Arc<Vec<[u8; 3]>>,
    /// Cells hidden by stream UI overlays; they cannot be used as evidence for or against the fit.
    valid: Arc<Vec<bool>>,
    /// The excluded rectangles in this reduced picture's pixel coordinates, for saving and refitting later.
    excluded: Vec<Region>,
    /// Full-resolution source, kept only for recent live pictures so flange bolts can be found accurately.
    source: Option<Arc<Frame>>,
    source_excluded: Vec<Region>,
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

impl std::fmt::Debug for ArmPicture {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ArmPicture")
            .field("q", &self.q)
            .field("tip", &self.tip)
            .field("cols", &self.cols)
            .field("rows", &self.rows)
            .field("source", &self.source.is_some())
            .field("excluded", &self.excluded)
            .finish_non_exhaustive()
    }
}

/// How far each cell is from the nearest yellow one, in two sweeps, at most FAR_MOST of [`CELL_ROWS`]' cells.
fn distances(yellow: &[bool], valid: &[bool], cols: usize, rows: usize) -> Vec<f32> {
    let most = FAR_MOST * rows as f32 / CELL_ROWS as f32;
    let mut far: Vec<f32> = yellow.iter().map(|&y| if y { 0.0 } else { most }).collect();
    const D: f32 = std::f32::consts::SQRT_2;
    let near = |far: &mut Vec<f32>, i: usize, j: usize, d: f32| {
        if valid[i] && valid[j] {
            far[i] = far[i].min(far[j] + d);
        }
    };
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

fn reduced_regions(frame: &Frame, cols: usize, rows: usize, regions: &[Region]) -> Vec<Region> {
    let span = |start: i64, end: i64, source: usize, output: usize| {
        let sample = |i: usize| ((2 * i + 1) * source / (2 * output)).min(source.saturating_sub(1)) as i64;
        let first = (0..output).find(|&i| sample(i) >= start).unwrap_or(output);
        let past = (0..output).find(|&i| sample(i) >= end).unwrap_or(output);
        (first, past)
    };
    regions
        .iter()
        .filter_map(|r| {
            let (left, right) = span(r.left as i64, r.left as i64 + r.width as i64, frame.w, cols);
            let (top, bottom) = span(r.top as i64, r.top as i64 + r.height as i64, frame.h, rows);
            (right > left && bottom > top).then_some(Region {
                left: left as i32,
                top: top as i32,
                width: (right - left) as u32,
                height: (bottom - top) as u32,
            })
        })
        .collect()
}

impl ArmPicture {
    /// None if there is too little yellow in the picture to go by.
    pub fn new(frame: &Frame, q: Joints) -> Option<ArmPicture> {
        let pose = pose_of(&q);
        Self::new_with_tip(frame, q, [pose[0], pose[1], pose[2]])
    }

    /// As [`ArmPicture::new`], keeping the panel's measured tip position instead of deriving it from the joint model.
    pub fn new_with_tip(frame: &Frame, q: Joints, tip: [f64; 3]) -> Option<ArmPicture> {
        Self::new_with_tip_excluding(frame, q, tip, &[])
    }

    /// As [`ArmPicture::new_with_tip`], ignoring known stream overlays in source-frame pixel coordinates.
    pub fn new_with_tip_excluding(frame: &Frame, q: Joints, tip: [f64; 3], excluded: &[Region]) -> Option<ArmPicture> {
        let rows = ARM_ROWS.min(frame.h);
        let cols = (rows * frame.w / frame.h.max(1)).max(1);
        let (mut rgb, mut valid) = (Vec::with_capacity(cols * rows), Vec::with_capacity(cols * rows));
        for y in 0..rows {
            for x in 0..cols {
                let px = ((2 * x + 1) * frame.w / (2 * cols)).min(frame.w - 1);
                let py = ((2 * y + 1) * frame.h / (2 * rows)).min(frame.h - 1);
                let excluded = excluded.iter().any(|r| {
                    let (px, py) = (px as i64, py as i64);
                    let (left, top) = (r.left as i64, r.top as i64);
                    px >= left && py >= top && px < left + r.width as i64 && py < top + r.height as i64
                });
                valid.push(!excluded);
                rgb.push(if excluded { [0, 0, 0] } else { frame.pixel(px, py) });
            }
        }
        let valid_count = valid.iter().filter(|&&v| v).count();
        if valid_count == 0 {
            return None;
        }
        let reduced_excluded = reduced_regions(frame, cols, rows, excluded);
        let yellow: Vec<bool> = rgb.iter().map(|&c| is_yellow(c)).collect();
        if yellow.iter().zip(&valid).filter(|(y, v)| **y && **v).count() * 500 < valid_count {
            return None;
        }
        let far = Arc::new(distances(&yellow, &valid, cols, rows));
        let frames = crate::model::part_frames(&forward(&q));
        let arm = ARM.iter().map(|&(k, x)| (frames[k] * x.push(1.0)).xyz()).collect();
        let (rgb, valid, yellow, which) = (Arc::new(rgb), Arc::new(valid), Arc::new(yellow), (0..ARM.len()).collect());
        Some(ArmPicture {
            q,
            tip,
            cols,
            rows,
            rgb,
            valid,
            excluded: reduced_excluded,
            source: Some(Arc::new(frame.clone())),
            source_excluded: excluded.to_vec(),
            yellow,
            far,
            arm,
            which,
            cover: vec![],
        })
    }

    /// The reduced RGB image used by calibration, as a frame for vision models.
    pub fn frame(&self) -> Frame {
        let bgra = self.rgb.iter().flat_map(|[r, g, b]| [*b, *g, *r, 255]).collect();
        Frame { w: self.cols, h: self.rows, bgra }
    }

    /// The original picture, if this is a recent live calibration picture.
    pub fn source_frame(&self) -> Option<&Frame> {
        self.source.as_deref()
    }

    /// Stream overlays in the original picture's pixel coordinates.
    pub fn source_excluded(&self) -> &[Region] {
        &self.source_excluded
    }

    /// Drop the full-resolution image once it is no longer needed for bolt detection.
    pub fn forget_source(&mut self) {
        self.source = None;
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
        let loose: Vec<bool> =
            self.yellow.iter().zip(&near_still).zip(self.valid.iter()).map(|((y, s), v)| *y && !s && *v).collect();
        // The arm is solid; a lone yellow cell is a twinkling light or noise.
        let moving: Vec<bool> = (0..loose.len()).map(|i| loose[i] && around(i, &|j| loose[j]) >= 3).collect();
        let cells: Vec<usize> = (0..moving.len()).filter(|&i| moving[i]).collect();
        let every = cells.len().div_ceil(MOST).max(1);
        let cover = cells.iter().step_by(every).map(|&i| self.spot(i, aspect)).collect();
        if cells.len() * 2000 < self.valid.iter().filter(|&&v| v).count() {
            return ArmPicture { cover, ..self.clone() };
        }
        let far = Arc::new(distances(&moving, &self.valid, self.cols, self.rows));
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
        (n * 2000 >= self.valid.iter().filter(|&&v| v).count())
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
        if !self.valid[y * self.cols + x]
            || !self.valid[y * self.cols + x + 1]
            || !self.valid[(y + 1) * self.cols + x]
            || !self.valid[(y + 1) * self.cols + x + 1]
        {
            return None;
        }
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

/// How far the arm's points land from yellow, where they are visible in the picture.
fn arm_distances<'a>(p: &'a [f64; 8], pictures: &'a [ArmPicture], aspect: f64) -> impl Iterator<Item = f32> + 'a {
    pictures.iter().flat_map(move |pic| {
        pic.arm.iter().filter_map(move |&x| project_params(p, x, aspect, true).and_then(|q| pic.far_at(q, aspect)))
    })
}

fn arm_share(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64, mut is_near: impl FnMut(f32) -> bool) -> f64 {
    let (mut near, mut all) = (0usize, 0usize);
    for far in arm_distances(p, pictures, aspect) {
        all += 1;
        near += is_near(far) as usize;
    }
    if all == 0 { 0.0 } else { near as f64 / all as f64 }
}

/// The share of the arm's points, in the picture, that a camera puts on yellow.
fn on_yellow(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64) -> f64 {
    arm_share(p, pictures, aspect, |far| far < 0.5)
}

/// The share of the arm's points, in the picture, that a camera puts within `cells` of yellow.
fn near_yellow(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64, cells: f32) -> f64 {
    arm_share(p, pictures, aspect, |far| far <= cells)
}

/// How far from yellow, on average, a camera puts the arm's points that are in the pictures (cells, at most ARM_FAR).
fn arm_off(p: &[f64; 8], pictures: &[ArmPicture], aspect: f64) -> f64 {
    let (mut total, mut all) = (0.0, 0usize);
    for far in arm_distances(p, pictures, aspect) {
        total += far.min(ARM_FAR) as f64;
        all += 1;
    }
    if all == 0 { ARM_FAR as f64 } else { total / all as f64 }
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

/// Likewise, but by the one picture most like the view. The arm stands elsewhere in each picture and, near and large, makes
/// the others of the very same view look different; one with the arm about where it is in `view` tells.
pub fn best_view_likeness(pictures: &[ArmPicture], view: &[u8]) -> f64 {
    pictures.iter().map(|p| view_likeness(std::slice::from_ref(p), view)).fold(-1.0, f64::max)
}

/// Whether two saved camera views are alike enough to share image-coordinate marks.
pub fn same_view(a: &[u8], b: &[u8]) -> bool {
    !a.is_empty() && !b.is_empty() && alike(a, b) >= SAME_VIEW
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
            plate: None,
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

    /// The shader in `render.rs` works spots out as here.
    #[test]
    fn the_projector_puts_points_where_the_camera_sees_them() {
        for bend in [0.0, -0.18] {
            let (fit, aspect) = (Fit { bend, ..true_fit() }, 4.0 / 3.0);
            let p = fit.projector(aspect);
            for x in [V3::new(0.0, 0.0, 0.0), V3::new(1.5, -0.7, 0.4), V3::new(0.3, 0.9, 1.8)] {
                let want = fit.project(x, aspect).expect("in front of the camera");
                let c = p.turn * (x - p.at);
                let (a, b) = (c.x / c.z, c.y / c.z);
                let d = 1.0 + p.bend * (a * a + b * b);
                let got = [0.5 + p.scale[0] * a * d, 0.5 + p.scale[1] * b * d];
                assert!((got[0] - want[0]).abs() < 1e-9 && (got[1] - want[1]).abs() < 1e-9, "{got:?} for {want:?}");
                // And its depth: the same spot when the lens does not bend, and how far ahead it is.
                let clip = p.depth * x.push(1.0);
                let ndc = clip.xyz() / clip.w;
                let straight = [ndc.x * DEPTH_MARGIN / 2.0, ndc.y * DEPTH_MARGIN / 2.0];
                assert!((straight[0] - p.scale[0] * a).abs() < 1e-9 && (straight[1] - p.scale[1] * b).abs() < 1e-9);
                let [near, far] = p.range;
                assert!((2.0 * near * far / (far + near - ndc.z * (far - near)) - c.z).abs() < 1e-6);
            }
        }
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
        // All four from any corner either way round, any pair, or three consecutive corners either way along.
        for marked in [
            vec![seen[0], seen[1], seen[2], seen[3]],
            vec![seen[2], seen[3], seen[0], seen[1]],
            vec![seen[3], seen[2], seen[1], seen[0]],
            vec![seen[1], seen[2], seen[3]],
            vec![seen[0], seen[3], seen[2]],
        ] {
            assert!(zero(&marked), "{marked:?}");
        }
        for i in 0..4 {
            for j in i + 1..4 {
                assert!(zero(&[seen[i], seen[j]]), "{i}, {j}");
            }
        }
        // A moved corner is still off.
        assert!(!zero(&seen.map(|[x, y]| [x + 0.02, y])));
    }

    #[test]
    fn a_traced_base_outline_shows_only_its_mesh_matches() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let edge = projected_base_edge_components(&params(&truth), aspect)
            .into_iter()
            .flatten()
            .next()
            .expect("visible base edges");
        let outline: Vec<[f64; 2]> = (0..5)
            .map(|k| {
                let t = k as f64 / 4.0;
                let [a, b] = edge.segment;
                [(a[0] + (b[0] - a[0]) * t) / (UNIT_H * aspect), (a[1] + (b[1] - a[1]) * t) / UNIT_H]
            })
            .collect();
        let mut exact = Vec::new();
        base_misses(&params(&truth), &in_units(&outline, aspect), aspect, &mut exact);
        assert_eq!(exact.len(), 4 * OUTLINE_SAMPLES);
        assert!(exact.iter().all(|m| m.abs() < 1e-6));
        let preview = base_outline_matches(&truth, aspect, &outline).expect("a connected feature is visible");
        let project_to_picture = |[a, b]: [[f64; 2]; 2]| {
            [[a[0] / (UNIT_H * aspect), a[1] / UNIT_H], [b[0] / (UNIT_H * aspect), b[1] / UNIT_H]]
        };
        let components: Vec<Vec<_>> = projected_base_edge_components(&params(&truth), aspect)
            .into_iter()
            .map(|c| c.into_iter().map(|edge| project_to_picture(edge.segment)).collect())
            .collect();
        let samples = sample_outline(&in_units(&outline, aspect), 32);
        assert_eq!(preview.len(), samples.len());
        for (pair, sample) in preview.iter().zip(samples) {
            let marked = [sample[0] / (UNIT_H * aspect), sample[1] / UNIT_H];
            assert!((pair[0][0] - marked[0]).abs() < 1e-12 && (pair[0][1] - marked[1]).abs() < 1e-12);
            assert!(
                components.iter().flatten().any(|&[a, b]| {
                    let nearest = nearest_on_segment(pair[1], [a, b]);
                    (nearest[0] - pair[1][0]).hypot(nearest[1] - pair[1][1]) < 1e-9
                }),
                "each preview match must land on a projected mesh edge"
            );
            assert!(
                (pair[0][0] - pair[1][0]).hypot(pair[0][1] - pair[1][1]) < 1e-6,
                "the trace lies on this edge, so its mesh match should coincide"
            );
        }

        let shifted: Vec<[f64; 2]> = outline.iter().map(|[x, y]| [x + 0.01, *y]).collect();
        let mut off = Vec::new();
        base_misses(&params(&truth), &in_units(&shifted, aspect), aspect, &mut off);
        assert!(off.iter().any(|m| m.abs() > 1.0));
    }

    #[test]
    fn an_outline_match_cannot_jump_between_unconnected_edges() {
        let samples = sample_outline(&[[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]], 32);
        let edges = [
            ProjectedBaseEdge { index: 0, segment: [[0.0, 0.0], [1.0, 0.0]] },
            ProjectedBaseEdge { index: 1, segment: [[1.0, 0.0], [1.0, 1.0]] },
            ProjectedBaseEdge { index: 2, segment: [[1.0, 1.0], [0.0, 1.0]] },
            ProjectedBaseEdge { index: 3, segment: [[0.0, 1.0], [0.0, 0.0]] },
            ProjectedBaseEdge { index: 4, segment: [[0.0, 0.0], [1.0, 1.0]] },
        ];
        let neighbors = vec![vec![1, 3], vec![0, 2], vec![1, 3], vec![0, 2], vec![]];
        let (cost, path, matches) = ordered_outline_match(&samples, &edges, &neighbors).expect("closed edge path");
        assert!(cost < 1e-12, "a connected square fits exactly: {cost}");
        assert_eq!(matches.len(), samples.len());
        assert!(!path.contains(&4), "the tempting disconnected diagonal cannot form the outline");
        assert!(
            path.iter().enumerate().all(|(i, &edge)| {
                let next = path[(i + 1) % path.len()];
                edge == next || neighbors[edge].contains(&next)
            }),
            "each successive match, including closure, must touch in the mesh"
        );
    }

    #[test]
    fn a_marked_base_counts_when_scoring_camera_fits() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let seen = base_seen(&truth, aspect).expect("in view");
        let problem = Problem::new_with_plate(&[], &[], aspect, None, Some(&seen[..2]), None);
        let moved = Fit { at: [truth.at[0] + 0.5, truth.at[1], truth.at[2]], ..truth.clone() };
        let (right, wrong) = (params(&truth), params(&moved));

        assert_eq!(arm_off(&right, &[], aspect), arm_off(&wrong, &[], aspect));
        assert!(problem.fit_cost(&right) < problem.fit_cost(&wrong));
    }

    #[test]
    fn a_plate_mark_scores_its_axis_directions_and_undoes_lens_bend() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let frame = crate::model::part_frames(&forward(&[0.0; 6]))[0];
        let corners = [[-0.6, -0.5, 0.0], [0.6, -0.5, 0.0], [0.6, 0.5, 0.0], [-0.6, 0.5, 0.0]];
        let seen = corners.map(|[x, y, z]| {
            truth.project((frame * V3::new(x, y, z).push(1.0)).xyz(), aspect).expect("plate corner in view")
        });
        let problem = Problem::new_with_plate(&[], &[], aspect, None, None, Some(&seen));
        let plate_cost = |fit: &Fit| problem.residuals(&params(fit)).rows(2, 4).norm_squared();
        let right = plate_cost(&truth);
        let wrong_fit = Fit { turn: [truth.turn[0], truth.turn[1], truth.turn[2] + 0.05], ..truth.clone() };
        let wrong = plate_cost(&wrong_fit);

        assert!(right < 1e-8, "known camera should fit its plate edges: {right}");
        assert!(wrong > right + 1e-5, "a changed orientation should miss the plate edges: {wrong}");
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
    fn a_line_of_sight_goes_back_through_what_the_camera_sees() {
        let (fit, aspect) = (true_fit(), 16.0 / 9.0);
        for x in [V3::new(1.5, 0.0, 0.3), V3::new(1.2, 0.6, 1.1), V3::new(2.0, -0.7, 0.0)] {
            let uv = fit.project(x, aspect).expect("in front");
            let (o, d) = fit.ray(uv, aspect);
            let off = (x - o - d * d.dot(&(x - o))).norm();
            assert!(off < 1e-6, "{x:?} is {off} m off its line of sight");
        }
    }

    #[test]
    fn two_cameras_find_the_tip_and_say_how_far_the_panel_is() {
        let aspect = 16.0 / 9.0;
        let front = true_fit();
        // A second camera off to the side, looking at the same spot.
        let at = V3::new(1.0, -6.0, 2.5);
        let look = (V3::new(1.5, 0.0, 0.3) - at).normalize();
        let right = look.cross(&V3::z()).normalize();
        let down = look.cross(&right);
        let side = Fit {
            turn: turn_of(&Matrix3::from_rows(&[right.transpose(), down.transpose(), look.transpose()])).into(),
            at: at.into(),
            bend: 0.0,
            ..front.clone()
        };
        let cams: Vec<Camera> =
            [front, side].into_iter().map(|f| Camera { aspect, fit: Some(f), ..Default::default() }).collect();
        let inches = |x: V3| -> [f64; 3] { ((x - world_to_base([0.0; 3])) / crate::common::INCH).into() };
        let places = [V3::new(1.5, 0.0, 0.3), V3::new(1.2, 0.4, 0.9), V3::new(1.8, -0.3, 0.5)];
        // The panel says the tip is 10 mm higher than where both cameras see it.
        let mut seen = Vec::new();
        for x in places {
            let said = inches(x + V3::new(0.0, 0.0, 0.010));
            for (i, c) in cams.iter().enumerate() {
                seen.push((i, c.fit.as_ref().unwrap().project(x, aspect).unwrap(), said));
            }
        }
        let check = tip_check(&cams, &seen).expect("seen twice");
        assert_eq!(check.places, 3);
        assert!((check.off_mm - 10.0).abs() < 0.01 && check.gap_mm < 0.01, "{check:?}");
        assert!(check.bias_mm[2] + 10.0 < 0.01 && check.bias_mm[0].abs() < 0.01, "{check:?}");
        // Seen by one camera only, a place says nothing.
        assert_eq!(tip_check(&cams, &seen[..1]), None);
    }

    #[test]
    fn a_camera_that_puts_the_base_where_it_was_marked_scores_better() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let clicks: Vec<Point> = points(&truth, aspect, 0.0).into_iter().take(6).collect();
        let seen = base_seen(&truth, aspect).expect("in view");
        let moved = Fit { at: [truth.at[0] + 4.0, truth.at[1] - 3.0, truth.at[2] + 2.0], ..truth.clone() };
        for marked in [&seen[..], &seen[1..3]] {
            let (right, wrong) = (
                arm_and_base_off(&truth, &clicks, &[], aspect, None, marked),
                arm_and_base_off(&moved, &clicks, &[], aspect, None, marked),
            );
            assert!(right * 100.0 < wrong, "{} corners: {right} against {wrong}", marked.len());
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
            plate: None,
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
        let view = fit.view(w / h, w, h);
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
        assert!(same_view(&a.thumb, &thumb(&frame(60))));
        let other = Frame { w: 320, h: 180, bgra: (0..320 * 180).flat_map(|i| [(i % 251) as u8; 4]).collect() };
        assert!(alike(&a.thumb, &thumb(&other)) < SAME_VIEW);
        assert!(!same_view(&a.thumb, &thumb(&other)));
        assert!(!same_view(&a.thumb, &[]));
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
    fn two_clicked_plate_corner_landmarks_refine_the_arm_image_fit() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let pictures: Vec<_> =
            POSES.iter().map(|q| ArmPicture::new(&picture_of_arm(&truth, q), *q).expect("yellow arm")).collect();
        let frame = crate::model::part_frames(&forward(&[0.0; 6]))[0];
        let corners = [[-0.8, -0.5], [0.8, -0.5], [0.8, 0.5], [-0.8, 0.5]];
        let world: Vec<_> = corners.iter().map(|[x, y]| (frame * V3::new(*x, *y, 0.0).push(1.0)).xyz()).collect();
        let plate = world.iter().map(|&p| truth.project(p, aspect).expect("plate corner in view")).collect::<Vec<_>>();
        let inches = |p: V3| -> [f64; 3] { ((p - world_to_base([0.0; 3])) / crate::common::INCH).into() };
        let points: Vec<_> = [0, 1]
            .into_iter()
            .map(|i| Point { tip: inches(world[i]), at: plate[i], mark: Mark::Tip, q: None })
            .collect();
        let plate: [[f64; 2]; 4] = plate.try_into().expect("four plate corners");
        let rough = Fit {
            turn: [truth.turn[0] + 0.01, truth.turn[1] - 0.008, truth.turn[2] + 0.015],
            at: [truth.at[0] + 0.18, truth.at[1] - 0.12, truth.at[2] + 0.08],
            focal: truth.focal * 1.04,
            ..truth.clone()
        };
        let cost = |fit: &Fit| arm_and_base_and_plate_off(fit, &points, &pictures, aspect, None, None, Some(&plate));
        let before = cost(&rough);

        let tried = refine_with_arm_and_base_and_plate(&points, &pictures, aspect, None, None, Some(&plate), &rough);

        let fit = tried.fit.expect("two clicked points plus the arm images and plate constrain the fit");
        assert!(cost(&fit) < before * 0.98, "fit cost did not improve: {before} -> {}", cost(&fit));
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
            plate: None,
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
            valid: Arc::new(vec![true; 4]),
            excluded: vec![],
            source: None,
            source_excluded: vec![],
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
    fn stream_overlays_are_excluded_from_arm_pixels_and_tip_images() {
        let yellow = [0, 220, 255, 255];
        let frame = Frame { w: 32, h: 18, bgra: yellow.repeat(32 * 18) };
        let overlay = [Region { left: 0, top: 0, width: 16, height: 18 }];
        let pic = ArmPicture::new_with_tip_excluding(&frame, [0.0; 6], [0.0; 3], &overlay).expect("visible yellow");
        let aspect = frame.w as f64 / frame.h as f64;

        assert_eq!(pic.source_frame().expect("full-resolution source").pixel(24, 4), [255, 220, 0]);
        assert_eq!(pic.source_excluded(), overlay.as_slice());
        assert_eq!(pic.frame().pixel(4, 4), [0, 0, 0], "the AI must not see overlay pixels");
        assert_eq!(pic.frame().pixel(24, 4), [255, 220, 0]);
        assert_eq!(pic.far_at([0.1 * UNIT_H * aspect, 0.5 * UNIT_H], aspect), None);
        assert_eq!(pic.far_at([0.75 * UNIT_H * aspect, 0.5 * UNIT_H], aspect), Some(0.0));

        let mut overlay_only = frame.clone();
        for y in 0..overlay_only.h {
            for x in 16..overlay_only.w {
                let i = (y * overlay_only.w + x) * 4;
                overlay_only.bgra[i..i + 4].copy_from_slice(&[0, 0, 0, 255]);
            }
        }
        assert!(
            ArmPicture::new_with_tip_excluding(&overlay_only, [0.0; 6], [0.0; 3], &overlay).is_none(),
            "yellow found only in the overlay cannot qualify as an arm picture"
        );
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
        assert!(true_fit().matches_fov(None));
        assert!(Fit { focal: focal_of(fov_of_zoom(1.0)), ..true_fit() }.matches_fov(Some(fov_of_zoom(1.0))));
        assert!(!true_fit().matches_fov(Some(fov_of_zoom(1.0))));
        assert_eq!(
            (reset_zoom_for_camera(1), reset_zoom_for_camera(2), reset_zoom_for_camera(3)),
            (Some(1.0), Some(4.0), None)
        );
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
                ArmPicture::new_with_tip_excluding(
                    &picture_of_arm(&truth, q),
                    *q,
                    [i as f64, -2.0, 3.0],
                    &[Region { left: 0, top: 0, width: 24, height: 24 }],
                )
                .expect("yellow")
            })
            .collect();
        let dir = std::env::temp_dir().join(format!("r08-saved-pictures-{}", std::process::id()));
        // As saved before the stretching was known.
        save_pictures(&pics, 16.0 / 9.0, Some(30.0), &dir).unwrap();
        let (back, aspect, fov) = load_pictures(&dir).unwrap();
        assert_eq!((back.len(), aspect, fov), (pics.len(), 4.0 / 3.0, Some(30.0)));
        for (a, b) in pics.iter().zip(&back) {
            assert_eq!(
                (a.q, a.tip, a.cols, a.rows, &a.valid, &a.excluded, &a.yellow, &a.far),
                (b.q, b.tip, b.cols, b.rows, &b.valid, &b.excluded, &b.yellow, &b.far)
            );
        }
        let saved_path = dir.join("pictures.json");
        let mut saved: serde_json::Value = serde_json::from_slice(&std::fs::read(&saved_path).unwrap()).unwrap();
        saved.as_object_mut().unwrap().remove("tips");
        saved.as_object_mut().unwrap().remove("excluded");
        std::fs::write(&saved_path, serde_json::to_vec(&saved).unwrap()).unwrap();
        let (legacy, _, _) = load_pictures(&dir).unwrap();
        let pose = pose_of(&pics[0].q);
        assert_eq!(legacy[0].tip, [pose[0], pose[1], pose[2]]);
        assert!(legacy[0].excluded.is_empty(), "old saved pictures have no overlay mask");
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
