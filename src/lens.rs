//! A camera's field of view, from two pictures with the camera turned on the spot between them. No I/O.
//!
//! When a camera turns about itself, the scene moves across its picture without parallax, but not evenly: towards
//! the edges it moves further and is stretched, by an amount that depends only on how wide the lens sees. So the
//! turn and the lens are found together by making one picture, turned and seen through the lens, look like the other.
//! The stream's own boxes (read-out, items, votes) do not move with the camera and are left out.
use crate::reader::Frame;
use nalgebra::{DMatrix, DVector, Rotation3, Vector3};

type V3 = Vector3<f64>;

/// Rows of the largest picture compared; the smaller ones are halves of it.
const ROWS: usize = 180;
const LEVELS: usize = 3;
/// Differences larger than this (in standard deviations of brightness) count less: things that moved or blinked.
const HUBER: f64 = 0.5;
/// Pixels compared at most, on each level.
const SAMPLES: usize = 6000;
/// The widths a lens is first guessed to see (degrees high), and what is believed at all.
const GUESSES: [f64; 5] = [30.0, 45.0, 60.0, 75.0, 90.0];
const FOV_RANGE: (f64, f64) = (3.0, 150.0);

/// A small grey picture, brightness scaled to mean 0 and spread 1.
#[derive(Clone, Debug)]
pub struct Grey {
    pub w: usize,
    pub h: usize,
    px: Vec<f32>,
}

impl Grey {
    pub fn new(frame: &Frame) -> Grey {
        Self::from_fn(frame.w, frame.h, ROWS, |x, y| {
            let [r, g, b] = frame.pixel(x, y);
            (r as f32 * 0.3 + g as f32 * 0.59 + b as f32 * 0.11) / 255.0
        })
    }

    /// `rows` high, each cell the average of the source pixels in it.
    fn from_fn(sw: usize, sh: usize, rows: usize, f: impl Fn(usize, usize) -> f32) -> Grey {
        let h = rows.min(sh).max(1);
        let w = (h * sw / sh.max(1)).max(1);
        let mut px = Vec::with_capacity(w * h);
        for y in 0..h {
            let (y0, y1) = (y * sh / h, ((y + 1) * sh / h).max(y * sh / h + 1));
            for x in 0..w {
                let (x0, x1) = (x * sw / w, ((x + 1) * sw / w).max(x * sw / w + 1));
                // A few source pixels per cell is plenty.
                let (sy, sx) = ((y1 - y0).div_ceil(3), (x1 - x0).div_ceil(3));
                let (mut sum, mut n) = (0.0, 0);
                for yy in (y0..y1).step_by(sy) {
                    for xx in (x0..x1).step_by(sx) {
                        sum += f(xx, yy);
                        n += 1;
                    }
                }
                px.push(sum / n as f32);
            }
        }
        let mut g = Grey { w, h, px };
        g.normalise();
        g
    }

    fn normalise(&mut self) {
        let n = self.px.len() as f32;
        let mean = self.px.iter().sum::<f32>() / n;
        let sd = (self.px.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / n).sqrt().max(1e-4);
        self.px.iter_mut().for_each(|v| *v = (*v - mean) / sd);
    }

    fn half(&self) -> Grey {
        let (w, h) = ((self.w / 2).max(1), (self.h / 2).max(1));
        let at = |x: usize, y: usize| self.px[y.min(self.h - 1) * self.w + x.min(self.w - 1)];
        let px = (0..w * h)
            .map(|i| {
                let (x, y) = (2 * (i % w), 2 * (i / w));
                (at(x, y) + at(x + 1, y) + at(x, y + 1) + at(x + 1, y + 1)) / 4.0
            })
            .collect();
        Grey { w, h, px }
    }

    fn at(&self, x: usize, y: usize) -> f32 {
        self.px[y * self.w + x]
    }

    /// Smoothly between pixels; none outside.
    fn sample(&self, x: f64, y: f64) -> Option<f64> {
        if !(x >= 0.0 && y >= 0.0 && x < (self.w - 1) as f64 && y < (self.h - 1) as f64) {
            return None;
        }
        let (xi, yi) = (x as usize, y as usize);
        let (fx, fy) = ((x - xi as f64) as f32, (y - yi as f64) as f32);
        let top = self.at(xi, yi) * (1.0 - fx) + self.at(xi + 1, yi) * fx;
        let bottom = self.at(xi, yi + 1) * (1.0 - fx) + self.at(xi + 1, yi + 1) * fx;
        Some((top * (1.0 - fy) + bottom * fy) as f64)
    }

    fn gradient(&self, x: usize, y: usize) -> f32 {
        let gx = self.at(x + 1, y) - self.at(x - 1, y);
        let gy = self.at(x, y + 1) - self.at(x, y - 1);
        gx.hypot(gy)
    }
}

/// What two pictures say about the lens.
#[derive(Clone, Debug, PartialEq)]
pub struct Measured {
    /// How high the lens sees, in degrees.
    pub fov_deg: f64,
    /// How far the camera turned between them, in degrees.
    pub turn_deg: f64,
    /// How well the pictures match afterwards: the typical difference left, in standard deviations of brightness.
    pub misfit: f64,
    /// The share of the second picture that was in the first.
    pub overlap: f64,
}

/// Turn (rotation vector) and the log of the focal length, in picture heights.
type Params = [f64; 4];

#[derive(Clone)]
struct Level<'a> {
    a: &'a Grey,
    /// Where the first picture is the same as the second: the stream's boxes.
    still: Vec<bool>,
    /// Where in the second picture to compare (from the centre, in picture heights), and its brightness there.
    samples: Vec<(f64, f64, f64)>,
}

impl<'a> Level<'a> {
    /// Without the samples that this turn lays on the stream's boxes in the first picture.
    fn off_boxes(&self, p: &Params) -> Level<'a> {
        let r = Rotation3::new(V3::new(p[0], p[1], p[2]));
        let f = p[3].exp();
        let (w, h) = (self.a.w as f64, self.a.h as f64);
        let samples = self
            .samples
            .iter()
            .copied()
            .filter(|&(u, v, _)| {
                let e = r * V3::new(u, v, f);
                let (x, y) = ((f * e.x / e.z * h + w / 2.0).round(), (f * e.y / e.z * h + h / 2.0).round());
                e.z <= 1e-3 || x < 0.0 || y < 0.0 || x >= w || y >= h || !self.still[y as usize * self.a.w + x as usize]
            })
            .collect();
        Level { a: self.a, still: vec![], samples }
    }

    /// The difference at each sample, counted less when large. A sample that leaves the first picture is compared with
    /// its edge, so that neither leaving nor staying pays by itself.
    fn residuals(&self, p: &Params) -> (DVector<f64>, usize) {
        let r = Rotation3::new(V3::new(p[0], p[1], p[2]));
        let f = p[3].exp();
        let (w, h) = (self.a.w as f64, self.a.h as f64);
        let mut inside = 0;
        let out = self.samples.iter().map(|&(u, v, b)| {
            let e = r * V3::new(u, v, f);
            if e.z <= 1e-3 {
                return HUBER;
            }
            let (x, y) = (f * e.x / e.z * h + w / 2.0 - 0.5, f * e.y / e.z * h + h / 2.0 - 0.5);
            let edge = |v: f64, n: f64| v.clamp(0.0, n - 1.001);
            let a = match self.a.sample(x, y) {
                Some(a) => {
                    inside += 1;
                    a
                }
                None => self.a.sample(edge(x, w), edge(y, h)).unwrap_or(0.0),
            };
            let d = b - a;
            // Huber, as a weighted square.
            if d.abs() <= HUBER { d } else { d.signum() * (HUBER * (2.0 * d.abs() - HUBER)).sqrt() }
        });
        (DVector::from_iterator(self.samples.len(), out), inside)
    }

    fn refine(&self, mut p: Params, rounds: usize) -> (Params, f64) {
        let lnf = |fov: f64| (0.5 / (fov.to_radians() / 2.0).tan()).ln();
        let (lo, hi) = (lnf(FOV_RANGE.1), lnf(FOV_RANGE.0));
        let (mut r, _) = self.residuals(&p);
        let mut cost = r.norm_squared();
        let mut lambda = 1e-2;
        for _ in 0..rounds {
            let mut j = DMatrix::zeros(r.len(), 4);
            for k in 0..4 {
                let mut q = p;
                q[k] += 1e-4;
                j.set_column(k, &((self.residuals(&q).0 - &r) / 1e-4));
            }
            let jtj = j.transpose() * &j;
            let g = j.transpose() * &r;
            let mut a = jtj.clone();
            for k in 0..4 {
                a[(k, k)] += lambda * jtj[(k, k)].max(1e-9);
            }
            let Some(step) = a.lu().solve(&(-g)) else { break };
            let mut q = p;
            for k in 0..4 {
                q[k] += step[k];
            }
            q[3] = q[3].clamp(lo, hi);
            let (rq, _) = self.residuals(&q);
            let cq = rq.norm_squared();
            if cq < cost {
                let done = cost - cq < 1e-9 * cost;
                (p, r, cost) = (q, rq, cq);
                lambda = (lambda / 3.0).max(1e-9);
                if done {
                    break;
                }
            } else {
                lambda *= 4.0;
                if lambda > 1e9 {
                    break;
                }
            }
        }
        (p, cost)
    }
}

/// Pixels that are the same in both pictures, all round: the stream's boxes, which do not move with the camera (and
/// plain patches of sky, which tell nothing anyway).
fn still(a: &Grey, b: &Grey) -> Vec<bool> {
    let mut out = vec![false; b.w * b.h];
    if a.w != b.w || a.h != b.h {
        return out;
    }
    for y in 1..b.h - 1 {
        for x in 1..b.w - 1 {
            out[y * b.w + x] = (-1..=1).all(|dy: i64| {
                (-1..=1).all(|dx: i64| {
                    let (xx, yy) = ((x as i64 + dx) as usize, (y as i64 + dy) as usize);
                    (a.at(xx, yy) - b.at(xx, yy)).abs() < 0.08
                })
            });
        }
    }
    // A little round them too.
    let grown: Vec<bool> = (0..out.len())
        .map(|i| {
            let (x, y) = (i % b.w, i / b.w);
            (y.saturating_sub(2)..(y + 3).min(b.h))
                .any(|yy| (x.saturating_sub(2)..(x + 3).min(b.w)).any(|xx| out[yy * b.w + xx]))
        })
        .collect();
    grown
}

/// The sideways and up-down shift (pixels) that best lays `b` on `a`, tried everywhere with enough overlap.
fn shift(a: &Grey, b: &Grey, still: &[bool]) -> Option<(f64, f64)> {
    let (w, h) = (b.w as i64, b.h as i64);
    let mut best: Option<(f64, i64, i64)> = None;
    for ty in -(h * 3 / 5)..=(h * 3 / 5) {
        for tx in -(w * 3 / 5)..=(w * 3 / 5) {
            let (mut sum, mut n) = (0.0, 0usize);
            for y in 0.max(-ty)..h.min(h - ty) {
                for x in 0.max(-tx)..w.min(w - tx) {
                    if still[(y * w + x) as usize] {
                        continue;
                    }
                    sum += (b.at(x as usize, y as usize) - a.at((x + tx) as usize, (y + ty) as usize)).abs() as f64;
                    n += 1;
                }
            }
            if n * 4 < (w * h) as usize {
                continue;
            }
            let cost = sum / n as f64;
            if best.is_none_or(|b| cost < b.0) {
                best = Some((cost, tx, ty));
            }
        }
    }
    best.map(|(_, tx, ty)| (tx as f64, ty as f64))
}

/// The lens, from a picture before the camera turned (`a`) and one after (`b`). None if they cannot be laid on each
/// other at all.
pub fn measure(a: &Grey, b: &Grey) -> Option<Measured> {
    if a.w != b.w || a.h != b.h || a.h < 20 {
        return None;
    }
    let mut pyramid = vec![(a.clone(), b.clone())];
    for _ in 1..LEVELS {
        let (pa, pb) = pyramid.last().expect("one at least");
        pyramid.push((pa.half(), pb.half()));
    }
    let levels: Vec<Level> = pyramid
        .iter()
        .map(|(a, b)| {
            let still = still(a, b);
            let mut grad: Vec<(f32, usize, usize)> = Vec::new();
            for y in 2..b.h - 2 {
                for x in 2..b.w - 2 {
                    if !still[y * b.w + x] {
                        grad.push((b.gradient(x, y), x, y));
                    }
                }
            }
            // The half with most to see, spread evenly when there are too many.
            grad.sort_by(|p, q| q.0.total_cmp(&p.0));
            grad.truncate(grad.len() / 2);
            let every = grad.len().div_ceil(SAMPLES).max(1);
            let (w, h) = (b.w as f64, b.h as f64);
            let samples = grad
                .iter()
                .step_by(every)
                .map(|&(_, x, y)| ((x as f64 + 0.5 - w / 2.0) / h, (y as f64 + 0.5 - h / 2.0) / h, b.at(x, y) as f64))
                .collect();
            Level { a, still, samples }
        })
        .collect();
    let (ta, tb) = pyramid.last()?;
    let (tx, ty) = shift(ta, tb, &still(ta, tb))?;
    let mut best: Option<(Params, f64)> = None;
    for fov in GUESSES {
        let f = 0.5 / (fov.to_radians() / 2.0).tan();
        let (sx, sy) = (tx / ta.h as f64, ty / ta.h as f64);
        // Small turns: about Y moves things sideways, about X up and down.
        let mut p: Params = [-sy.atan2(f), sx.atan2(f), 0.0, f.ln()];
        for level in levels.iter().rev() {
            p = level.off_boxes(&p).refine(p, 25).0;
        }
        let finest = levels[0].off_boxes(&p);
        let cost = finest.refine(p, 40);
        let cost = (cost.0, cost.1 / finest.samples.len().max(1) as f64);
        if best.is_none_or(|b| cost.1 < b.1) {
            best = Some(cost);
        }
    }
    let (p, cost) = best?;
    let finest = levels[0].off_boxes(&p);
    let (_, inside) = finest.residuals(&p);
    let n = finest.samples.len().max(1);
    let f = p[3].exp();
    Some(Measured {
        fov_deg: 2.0 * (0.5 / f).atan().to_degrees(),
        turn_deg: V3::new(p[0], p[1], p[2]).norm().to_degrees(),
        misfit: cost.sqrt(),
        overlap: inside as f64 / n as f64,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Brightness of the world in a direction: smooth noise of a few sizes, like gravel, posts and sky.
    fn world(d: V3) -> f32 {
        let hash = |x: i64, y: i64, z: i64| {
            let mut h = (x.wrapping_mul(73856093) ^ y.wrapping_mul(19349663) ^ z.wrapping_mul(83492791)) as u64;
            h ^= h >> 13;
            h = h.wrapping_mul(0x5bd1e995);
            h ^= h >> 15;
            (h % 1000) as f32 / 1000.0
        };
        let noise = |p: V3| {
            let (x, y, z) = (p.x.floor(), p.y.floor(), p.z.floor());
            let (fx, fy, fz) = ((p.x - x) as f32, (p.y - y) as f32, (p.z - z) as f32);
            let (x, y, z) = (x as i64, y as i64, z as i64);
            let mut v = 0.0;
            for (dx, wx) in [(0, 1.0 - fx), (1, fx)] {
                for (dy, wy) in [(0, 1.0 - fy), (1, fy)] {
                    for (dz, wz) in [(0, 1.0 - fz), (1, fz)] {
                        v += hash(x + dx, y + dy, z + dz) * wx * wy * wz;
                    }
                }
            }
            v
        };
        let d = d.normalize();
        noise(d * 8.0) + 0.5 * noise(d * 20.0) + 0.25 * noise(d * 45.0)
    }

    /// What a camera seeing `fov` degrees high, turned by `turn`, sees: 320 × 180, with a box drawn over it that does
    /// not turn with the camera, like the stream's read-out.
    fn picture(fov: f64, turn: Rotation3<f64>) -> Grey {
        let (w, h) = (320usize, 180usize);
        let f = 0.5 / (fov.to_radians() / 2.0).tan();
        let mut g = Grey::from_fn(w, h, h, |x, y| {
            if (20..110).contains(&x) && (10..50).contains(&y) {
                // The box: dark, with bright lettering.
                return if (x / 6 + y / 8) % 3 == 0 { 0.95 } else { 0.1 };
            }
            let (u, v) = ((x as f64 + 0.5 - w as f64 / 2.0) / h as f64, (y as f64 + 0.5 - h as f64 / 2.0) / h as f64);
            world(turn.inverse() * V3::new(u, v, f))
        });
        g.normalise();
        g
    }

    #[test]
    fn a_turn_tells_how_wide_the_lens_sees() {
        for (fov, yaw, pitch) in [(60.0, 8.0, 0.0), (40.0, 0.0, 5.0), (85.0, -12.0, 2.0)] {
            let a = picture(fov, Rotation3::identity());
            let turn = Rotation3::new(V3::new(f64::to_radians(pitch), f64::to_radians(yaw), 0.0));
            let b = picture(fov, turn);
            let m = measure(&a, &b).expect("measured");
            eprintln!("{fov} {yaw} {pitch}: {m:?}");
            assert!((m.fov_deg - fov).abs() < 1.0, "{fov}°: {m:?}");
            assert!((m.turn_deg - yaw.hypot(pitch)).abs() < 0.5, "{fov}°: {m:?}");
            assert!(m.misfit < 0.4 && m.overlap > 0.6, "{m:?}");
        }
    }

    #[test]
    fn a_picture_that_only_slid_sees_no_lens() {
        // A camera that pans by cropping a larger picture: everything moves the same, as if the lens saw nothing wide.
        let a = picture(60.0, Rotation3::identity());
        let mut b = a.clone();
        for y in 0..b.h {
            for x in 0..b.w {
                b.px[y * b.w + x] = a.px[y * a.w + (x + 25).min(a.w - 1)];
            }
        }
        let m = measure(&a, &b).expect("measured");
        assert!(m.fov_deg < 15.0, "{m:?}");
    }
}
