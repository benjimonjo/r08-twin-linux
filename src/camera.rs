//! The stream's cameras: where each one is and how it sees, worked out from the spike's tip clicked in its picture at
//! poses the panel reads out. Then the twin can be drawn on the picture. No I/O.
//!
//! A camera is a pinhole with square pixels, its centre in the middle of the picture, and one term of radial lens
//! bending. Points are in the base frame (metres); a spot in the picture is a fraction of its width and height, so a
//! stream that changes quality keeps its calibration.
use crate::kinematics::world_to_base;
use crate::reader::Frame;
use nalgebra::{DMatrix, DVector, Matrix3, Matrix3x4, Rotation3, Vector3};
use serde::{Deserialize, Serialize};

type V3 = Vector3<f64>;

/// Points needed before a camera can be worked out, and before its lens bending is.
pub const MIN_POINTS: usize = 6;
const BEND_POINTS: usize = 8;
/// Height of the picture in the units the fit works in.
const UNIT_H: f64 = 1000.0;
/// Side of the small picture that recognises a camera's view.
const THUMB: (usize, usize) = (32, 18);
/// How alike a picture must be to a camera's own to be taken as that camera's view.
pub const SAME_VIEW: f64 = 0.8;
/// How strongly the fit keeps the camera upright: pixels per unit of sideways tilt (1° is about 1 px).
const UPRIGHT: f64 = 55.0;
/// A camera that sees more or less than this high, or is closer than this to the robot's base, is not believed.
const FOV_DEG: (f64, f64) = (15.0, 110.0);
const NEAREST_M: f64 = 1.5;
/// A camera like the stream's sees about 60° high. A few points cannot tell a wide camera close by from a narrow one
/// far away, so the fit leans towards this, by this many pixels per factor e of focal length; more points outweigh it.
const USUAL_FOCAL: f64 = 866.0;
const USUAL_PULL: f64 = 12.0;

/// The spike's tip as the panel read it (WORLD, inches), and where it was clicked in the picture (0..1 across, down).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Point {
    pub tip: [f64; 3],
    pub at: [f64; 2],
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
}

impl Camera {
    pub fn new(name: String, frame: &Frame) -> Self {
        Self { name, aspect: frame.w as f64 / frame.h as f64, thumb: thumb(frame), ..Default::default() }
    }

    /// Work the camera out again from its points.
    pub fn refit(&mut self) {
        self.fit = solve(&self.points, self.aspect);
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

    /// Where the camera is and which way it looks, in WORLD inches and degrees from straight ahead along X.
    pub fn describe(&self) -> String {
        let at = (V3::from(self.at) - world_to_base([0.0; 3])) / crate::common::INCH;
        let ahead = self.rotation().inverse() * V3::z();
        let heading = ahead.y.atan2(ahead.x).to_degrees();
        let down = (-ahead.z).asin().to_degrees();
        let fov = 2.0 * (UNIT_H / 2.0 / self.focal).atan().to_degrees();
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

fn base_points(points: &[Point]) -> Vec<V3> {
    points.iter().map(|p| world_to_base(p.tip)).collect()
}

/// The camera that puts the tips where they were clicked, if there are enough points and some camera does.
pub fn solve(points: &[Point], aspect: f64) -> Option<Fit> {
    if points.len() < MIN_POINTS {
        return None;
    }
    let xs = base_points(points);
    let uv: Vec<[f64; 2]> = points.iter().map(|p| [p.at[0] * UNIT_H * aspect, p.at[1] * UNIT_H]).collect();
    let bend = points.len() >= BEND_POINTS;
    // A few points can be fitted by cameras that cannot be: try from many places, keep the best, then finish it.
    // Cameras that cannot be real come first only when no real one fits.
    let real = |p: &[f64; 8]| believable_params(p);
    let mut tried: Vec<([f64; 8], f64)> =
        starts(&xs, &uv).into_iter().map(|s| refine(s, &xs, &uv, aspect, false, 40)).collect();
    tried.sort_by(|a, b| real(&b.0).cmp(&real(&a.0)).then(a.1.total_cmp(&b.1)));
    let best = tried.first()?.0;
    let (done, _) = refine(best, &xs, &uv, aspect, bend, 300);
    // Finishing may wander off into a camera that cannot be; keep the believable one then.
    let p = if real(&done) || !real(&best) { done } else { best };
    let misses: Vec<f64> = xs
        .iter()
        .zip(&uv)
        .map(|(x, t)| project_params(&p, *x, aspect, true).map_or(f64::INFINITY, |q| (q[0] - t[0]).hypot(q[1] - t[1])))
        .collect();
    let rms = (misses.iter().map(|m| m * m).sum::<f64>() / misses.len() as f64).sqrt();
    if !rms.is_finite() || p[6] <= 0.0 {
        return None;
    }
    Some(Fit { turn: [p[0], p[1], p[2]], at: [p[3], p[4], p[5]], focal: p[6], bend: p[7], misses, rms })
}

/// First guesses: upright cameras all around the points, near and far, high and low, looking at them; and the direct
/// linear transform's.
fn starts(xs: &[V3], uv: &[[f64; 2]]) -> Vec<[f64; 8]> {
    let centre = xs.iter().sum::<V3>() / xs.len() as f64;
    let mut out: Vec<[f64; 8]> = dlt(xs, uv).into_iter().collect();
    for heading in (0..360).step_by(30) {
        let h = (heading as f64).to_radians();
        for distance in [2.5, 4.5, 7.0, 11.0] {
            for height in [0.3, 1.5, 3.5] {
                let at = centre + V3::new(distance * h.cos(), distance * h.sin(), height);
                let look = (centre - at).normalize();
                let right = look.cross(&V3::z()).normalize();
                let down = look.cross(&right);
                let r = Matrix3::from_rows(&[right.transpose(), down.transpose(), look.transpose()]);
                let turn = Rotation3::from_matrix(&r).scaled_axis();
                for focal in [500.0, 900.0] {
                    out.push([turn.x, turn.y, turn.z, at.x, at.y, at.z, focal, 0.0]);
                }
            }
        }
    }
    out
}

/// Whether a camera like this can be real: not seeing wider or narrower than cameras do, and not on top of the robot.
pub fn believable(f: &Fit) -> bool {
    believable_params(&params(f))
}

fn believable_params(p: &[f64; 8]) -> bool {
    let fov = 2.0 * (UNIT_H / 2.0 / p[6]).atan().to_degrees();
    let away = (V3::new(p[3], p[4], p[5]) - crate::kinematics::world_origin()).norm();
    p[6] > 0.0 && (FOV_DEG.0..=FOV_DEG.1).contains(&fov) && away >= NEAREST_M && p[7].abs() < 0.5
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
    let turn = Rotation3::from_matrix(&r).scaled_axis();
    let focal = (kk[(0, 0)] + kk[(1, 1)]) / 2.0;
    let ahead = xs.iter().filter(|x| (r * (*x - centre)).z > 0.0).count();
    (focal > 0.0 && ahead * 2 > n).then_some([turn.x, turn.y, turn.z, centre.x, centre.y, centre.z, focal, 0.0])
}

/// Levenberg–Marquardt on how far the clicks are from where the camera puts the tips.
/// Also returns its cost. The camera leans towards upright, and a point behind it counts as far off.
fn refine(mut p: [f64; 8], xs: &[V3], uv: &[[f64; 2]], aspect: f64, bend: bool, rounds: usize) -> ([f64; 8], f64) {
    let used = if bend { 8 } else { 7 };
    let residuals = |p: &[f64; 8]| -> DVector<f64> {
        let mut r = DVector::zeros(2 * xs.len() + 2);
        let turn = Rotation3::new(V3::new(p[0], p[1], p[2]));
        let at = V3::new(p[3], p[4], p[5]);
        for (i, (x, t)) in xs.iter().zip(uv).enumerate() {
            let depth = (turn * (x - at)).z;
            let q =
                project_params(p, *x, aspect, false).filter(|q| depth > 0.05 && q[0].is_finite() && q[1].is_finite());
            let [du, dv] = match q {
                Some(q) => [q[0] - t[0], q[1] - t[1]],
                None => [1e4 * (1.0 + (0.05 - depth).max(0.0)), 1e4],
            };
            r[2 * i] = du;
            r[2 * i + 1] = dv;
        }
        // The camera's right, in the base frame, should be level.
        r[2 * xs.len()] = UPRIGHT * turn.matrix().row(0)[2];
        r[2 * xs.len() + 1] = USUAL_PULL * (p[6].max(1.0) / USUAL_FOCAL).ln();
        r
    };
    let mut r = residuals(&p);
    let mut cost = r.norm_squared();
    let mut lambda = 1e-3;
    for _ in 0..rounds {
        let mut j = DMatrix::zeros(r.len(), used);
        for k in 0..used {
            let h = 1e-6 * p[k].abs().max(1.0);
            let mut q = p;
            q[k] += h;
            j.set_column(k, &((residuals(&q) - &r) / h));
        }
        let jt = j.transpose();
        let jtj = &jt * &j;
        let g = &jt * &r;
        let mut a = jtj.clone();
        for k in 0..used {
            a[(k, k)] += lambda * jtj[(k, k)].max(1e-9);
        }
        let Some(step) = a.lu().solve(&(-g)) else { break };
        let mut q = p;
        for k in 0..used {
            q[k] += step[k];
        }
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

    /// A camera 5 m out, looking back at the robot and a little down, like the stream's.
    fn true_fit() -> Fit {
        let at = V3::new(4.0, -3.0, 2.2);
        let look = (V3::new(1.5, 0.0, 0.3) - at).normalize();
        let right = look.cross(&V3::z()).normalize();
        let down = look.cross(&right);
        let r = Matrix3::from_rows(&[right.transpose(), down.transpose(), look.transpose()]);
        let turn = Rotation3::from_matrix(&r).scaled_axis();
        Fit { turn: turn.into(), at: at.into(), focal: 900.0, bend: -0.08, misses: vec![], rms: 0.0 }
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
                Point { tip, at: [at[0] + wob / aspect, at[1] - wob] }
            })
            .collect()
    }

    #[test]
    fn a_camera_is_found_from_clicked_tips() {
        let (truth, aspect) = (true_fit(), 16.0 / 9.0);
        let fit = solve(&points(&truth, aspect, 0.0), aspect).expect("solved");
        // The lean towards a usual camera moves it a hair.
        assert!(fit.rms < 0.1, "{}", fit.rms);
        assert!((V3::from(fit.at) - V3::from(truth.at)).norm() < 0.02, "{:?}", fit.at);
        assert!((fit.focal - truth.focal).abs() < 6.0 && (fit.bend - truth.bend).abs() < 0.01, "{fit:?}");
        // Somewhere else is drawn where this camera sees it.
        let p = world_to_base([20.0, -60.0, 0.0]);
        let (a, b) = (fit.project(p, aspect).unwrap(), truth.project(p, aspect).unwrap());
        assert!((a[0] - b[0]).abs() < 1e-3 && (a[1] - b[1]).abs() < 1e-3);
        assert!(fit.describe().contains("looking"), "{}", fit.describe());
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
        let at = world_to_base([260.0, -210.0, 70.0]);
        let look = (world_to_base([45.0, -10.0, 5.0]) - at).normalize();
        let right = look.cross(&V3::z()).normalize();
        let r = Matrix3::from_rows(&[right.transpose(), look.cross(&right).transpose(), look.transpose()]);
        let truth = Fit {
            turn: Rotation3::from_matrix(&r).scaled_axis().into(),
            at: at.into(),
            focal: 700.0,
            bend: 0.0,
            misses: vec![],
            rms: 0.0,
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
                Point { tip, at: [p[0] + w[0] / UNIT_H / aspect, p[1] + w[1] / UNIT_H] }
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
}
