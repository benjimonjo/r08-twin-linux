//! The bolts that hold the tool plate to the wrist's flange, found in a camera's picture. Their places are known from
//! FANUC's drawing of the flange, so each one found is a point of the arm the camera must see where it is: as good as
//! a click at the spike's tip, and found without one. No I/O.
//!
//! The flange (R-2000iA/200F, as FANUC draws the 200R/210F/250F wrist): 10 M10 tapped holes and 2 Ø10 dowel holes,
//! 30° apart on a Ø125 circle, the dowels across from each other on the flange's X. The tool plate's bolts sit in the
//! tapped holes; which of them hold a bolt is found, not assumed.
use crate::camera::{Fit, Mark, Point};
use crate::common::INCH;
use crate::kinematics::{Joints, forward, world_origin};
use crate::reader::{Frame, Region};
use nalgebra::{Matrix4, Vector3};

type V3 = Vector3<f64>;

/// Radius of the circle the holes are on, metres.
pub const BOLT_CIRCLE: f64 = 0.0625;
/// The holes are this far apart round the circle.
pub const STEP_DEG: f64 = 30.0;
/// The dowel holes, counted round from the flange's X in steps: they hold no bolt.
pub const DOWELS: [usize; 2] = [0, 6];
/// How thick the tool plate is, as the twin draws it: the bolts' heads sit on it.
pub const PLATE: f64 = 0.016;
/// An M10 socket head: its radius and how high it stands on the plate.
pub const HEAD_RADIUS: f64 = 0.008;
pub const HEAD_HEIGHT: f64 = 0.010;

/// Heads smaller than this in the picture (radius, pixels) cannot be told from the plate's marks.
const LEAST_RADIUS_PX: f64 = 3.0;
/// A head turned further than this from the camera (cosine of the angle off its line of sight) is not looked for.
const LEAST_FACING: f64 = 0.3;
/// How far the whole pattern is looked for round where the camera puts it, and each bolt round where the pattern
/// puts it, in head radii.
const PATTERN_REACH: f64 = 4.0;
/// ... and at least this far, in pixels, for a camera a degree or so out.
const PATTERN_REACH_PX: f64 = 40.0;
const BOLT_REACH: f64 = 1.5;
/// A head counts when the plate round it is this much brighter than it, in grey levels and as a share of the plate.
const LEAST_CONTRAST: f64 = 15.0;
const LEAST_SHARE: f64 = 0.12;
/// A bolt further than this from where the others put it (head radii) is not one.
const MOST_OFF: f64 = 0.6;
/// Bolts needed before what was found is believed.
pub const LEAST_BOLTS: usize = 4;

/// The tapped holes, as steps round from the flange's X.
pub fn holes() -> impl Iterator<Item = usize> {
    (0..12).filter(|k| !DOWELS.contains(k))
}

/// The flange's frame for these joints, in the base frame.
fn flange(q: &Joints) -> Matrix4<f64> {
    forward(q).frames[6]
}

/// The middle of each bolt's head top, with its hole, and which way the plate faces, in the base frame (metres).
pub fn places(q: &Joints) -> (Vec<(usize, V3)>, V3) {
    let f = flange(q);
    let up = PLATE + HEAD_HEIGHT;
    let at = holes()
        .map(|k| {
            let a = (k as f64 * STEP_DEG).to_radians();
            (k, (f * V3::new(BOLT_CIRCLE * a.cos(), BOLT_CIRCLE * a.sin(), up).push(1.0)).xyz())
        })
        .collect();
    (at, f.fixed_view::<3, 1>(0, 2).into_owned().normalize())
}

/// One bolt looked for: where the camera puts it and how big, in pixels, and where it was found.
#[derive(Clone, Debug, PartialEq)]
pub struct Bolt {
    pub hole: usize,
    /// The head's top, base frame, metres.
    pub place: V3,
    pub expected: [f64; 2],
    pub radius: f64,
    pub found: Option<[f64; 2]>,
    /// How much darker than the plate round it the head is, in grey levels.
    pub contrast: f64,
}

/// What a look for the bolts found.
#[derive(Clone, Debug, PartialEq)]
pub struct Finding {
    pub bolts: Vec<Bolt>,
    /// How far the camera's guess was out, over the whole pattern, in pixels.
    pub shift: [f64; 2],
    /// How far the bolts found are from where the others put them, RMS, in pixels.
    pub rms: f64,
    pub q: Joints,
}

impl Finding {
    pub fn found(&self) -> usize {
        self.bolts.iter().filter(|b| b.found.is_some()).count()
    }

    /// Enough bolts, agreeing with each other.
    pub fn believable(&self) -> bool {
        self.found() >= LEAST_BOLTS
    }

    /// The bolts found as a camera's points, at fractions of a picture `w` × `h`.
    pub fn points(&self, w: usize, h: usize) -> Vec<Point> {
        self.bolts
            .iter()
            .filter_map(|b| {
                let [x, y] = b.found?;
                let tip = (b.place - world_origin()) / INCH;
                Some(Point {
                    tip: [tip.x, tip.y, tip.z],
                    at: [x / w as f64, y / h as f64],
                    mark: Mark::Bolt,
                    q: Some(self.q),
                })
            })
            .collect()
    }

    pub fn describe(&self) -> String {
        let looked = self.bolts.len();
        if !self.believable() {
            return format!("Found {} of the {looked} bolts the camera should see: not enough to go on.", self.found());
        }
        format!(
            "Found {} of the {looked} bolts, {:.0} px from where the camera put them, agreeing within {:.1} px.",
            self.found(),
            self.shift[0].hypot(self.shift[1]),
            self.rms
        )
    }
}

/// Where the camera puts the bolts it should see at these joints, in pixels of a picture `w` × `h`, with their heads'
/// radii; none if they are too small or turned away.
pub fn expected(fit: &Fit, w: usize, h: usize, q: &Joints) -> Vec<Bolt> {
    let aspect = crate::camera::scene_aspect(w, h);
    let (at, up) = places(q);
    let eye = V3::from(fit.at);
    let px = |p: V3| fit.project(p, aspect).map(|[u, v]| [u * w as f64, v * h as f64]);
    at.into_iter()
        .filter_map(|(hole, place)| {
            let look = (eye - place).normalize();
            if look.dot(&up) < LEAST_FACING {
                return None;
            }
            // Across the line of sight, in the plate, a head shows its full width.
            let across = up.cross(&look);
            let across = if across.norm() > 1e-6 { across.normalize() } else { up.cross(&V3::x()).normalize() };
            let mid = px(place)?;
            let side = px(place + across * HEAD_RADIUS)?;
            let radius = (side[0] - mid[0]).hypot(side[1] - mid[1]);
            let inside = mid[0] >= 0.0 && mid[1] >= 0.0 && mid[0] < w as f64 && mid[1] < h as f64;
            (radius >= LEAST_RADIUS_PX && inside).then_some(Bolt {
                hole,
                place,
                expected: mid,
                radius,
                found: None,
                contrast: 0.0,
            })
        })
        .collect()
}

/// Sums of grey over a part of the picture, for the mean of any box in it at once.
struct Sums {
    x0: i64,
    y0: i64,
    w: i64,
    h: i64,
    sum: Vec<f64>,
    count: Vec<f64>,
    grey: Vec<f32>,
    valid: Vec<bool>,
}

impl Sums {
    fn new(frame: &Frame, x0: i64, y0: i64, x1: i64, y1: i64, excluded: &[Region]) -> Sums {
        let (x0, y0) = (x0.clamp(0, frame.w as i64), y0.clamp(0, frame.h as i64));
        let (x1, y1) = (x1.clamp(x0, frame.w as i64), y1.clamp(y0, frame.h as i64));
        let (w, h) = (x1 - x0, y1 - y0);
        let mut grey = Vec::with_capacity((w * h) as usize);
        let mut valid = Vec::with_capacity((w * h) as usize);
        for y in y0..y1 {
            for x in x0..x1 {
                let excluded = excluded.iter().any(|r| {
                    x >= r.left as i64
                        && y >= r.top as i64
                        && x < r.left as i64 + r.width as i64
                        && y < r.top as i64 + r.height as i64
                });
                let [r, g, b] = frame.pixel(x as usize, y as usize);
                valid.push(!excluded);
                grey.push(if excluded { 0.0 } else { r as f32 * 0.299 + g as f32 * 0.587 + b as f32 * 0.114 });
            }
        }
        let mut sum = vec![0.0; ((w + 1) * (h + 1)) as usize];
        let mut count = vec![0.0; ((w + 1) * (h + 1)) as usize];
        for y in 0..h {
            let mut row = 0.0;
            let mut row_count = 0.0;
            for x in 0..w {
                let i = (y * w + x) as usize;
                row += grey[i] as f64;
                row_count += valid[i] as u8 as f64;
                sum[((y + 1) * (w + 1) + x + 1) as usize] = sum[(y * (w + 1) + x + 1) as usize] + row;
                count[((y + 1) * (w + 1) + x + 1) as usize] = count[(y * (w + 1) + x + 1) as usize] + row_count;
            }
        }
        Sums { x0, y0, w, h, sum, count, grey, valid }
    }

    /// Total and count over the box from (x0, y0) up to (x1, y1), in the picture's pixels, cut to what is held.
    fn boxed(&self, x0: f64, y0: f64, x1: f64, y1: f64) -> (f64, f64) {
        let cut = |v: f64, o: i64, n: i64| ((v.round() as i64) - o).clamp(0, n);
        let (a, b) = (cut(x0, self.x0, self.w), cut(x1, self.x0, self.w));
        let (c, d) = (cut(y0, self.y0, self.h), cut(y1, self.y0, self.h));
        let at = |x: i64, y: i64| self.sum[(y * (self.w + 1) + x) as usize];
        let count = |x: i64, y: i64| self.count[(y * (self.w + 1) + x) as usize];
        (at(b, d) - at(a, d) - at(b, c) + at(a, c), count(b, d) - count(a, d) - count(b, c) + count(a, c))
    }

    /// The mean over a box, if little of it is cut off by the edge of what is held.
    fn mean(&self, x: f64, y: f64, half: f64) -> Option<f64> {
        let (s, n) = self.boxed(x - half, y - half, x + half, y + half);
        let side = |a: f64| ((a + half).round() - (a - half).round()).max(0.0);
        let full = side(x) * side(y);
        (full > 0.0 && n >= full * 0.9).then(|| s / n)
    }

    /// How much darker a head of radius `r` at (x, y) is than the plate round it, and the plate's grey there.
    fn dark(&self, x: f64, y: f64, r: f64) -> Option<(f64, f64)> {
        let inner = self.mean(x, y, 0.6 * r)?;
        let (near, n_near) = self.boxed(x - 1.3 * r, y - 1.3 * r, x + 1.3 * r, y + 1.3 * r);
        let (far, n_far) = self.boxed(x - 1.9 * r, y - 1.9 * r, x + 1.9 * r, y + 1.9 * r);
        let ring = n_far - n_near;
        if ring < 1.0 {
            return None;
        }
        let plate = (far - near) / ring;
        Some((plate - inner, plate))
    }

    fn grey(&self, x: i64, y: i64) -> Option<f64> {
        let (x, y) = (x - self.x0, y - self.y0);
        if x < 0 || y < 0 || x >= self.w || y >= self.h {
            return None;
        }
        let i = (y * self.w + x) as usize;
        self.valid[i].then(|| self.grey[i] as f64)
    }

    /// The middle of the dark round (x, y), to a fraction of a pixel: the mean of where it is darker than the plate,
    /// weighed by how much.
    fn middle(&self, x: f64, y: f64, r: f64, plate: f64) -> [f64; 2] {
        // Wide enough to hold all of the head wherever the search left off; the plate round it weighs nothing.
        let reach = 1.3 * r + 1.0;
        let mut at = [x, y];
        for _ in 0..3 {
            let (cx, cy) = (at[0].round() as i64, at[1].round() as i64);
            let n = reach.ceil() as i64;
            let (mut sx, mut sy, mut sw) = (0.0, 0.0, 0.0);
            for dy in -n..=n {
                for dx in -n..=n {
                    if ((dx * dx + dy * dy) as f64) > reach * reach {
                        continue;
                    }
                    if let Some(g) = self.grey(cx + dx, cy + dy) {
                        let wgt = (plate - g).max(0.0);
                        sx += wgt * (cx + dx) as f64;
                        sy += wgt * (cy + dy) as f64;
                        sw += wgt;
                    }
                }
            }
            if sw <= 0.0 {
                break;
            }
            // A pixel's middle is half a pixel in from its corner.
            at = [sx / sw + 0.5, sy / sw + 0.5];
        }
        at
    }
}

/// Look for the bolts in the picture, round where the camera puts them at these joints.
pub fn find(frame: &Frame, fit: &Fit, q: &Joints) -> Finding {
    find_excluding(frame, fit, q, &[])
}

/// Likewise, ignoring known stream overlays in source-frame pixel coordinates.
pub fn find_excluding(frame: &Frame, fit: &Fit, q: &Joints, excluded: &[Region]) -> Finding {
    let mut bolts = expected(fit, frame.w, frame.h, q);
    let nothing = |bolts| Finding { bolts, shift: [0.0; 2], rms: 0.0, q: *q };
    if bolts.len() < LEAST_BOLTS {
        return nothing(bolts);
    }
    let r = bolts.iter().map(|b| b.radius).sum::<f64>() / bolts.len() as f64;
    let reach = (PATTERN_REACH * r).max(PATTERN_REACH_PX);
    let margin = reach + BOLT_REACH * r + 2.0 * r + 2.0;
    let (lo_x, hi_x) =
        bolts.iter().fold((f64::MAX, f64::MIN), |(a, b), t| (a.min(t.expected[0]), b.max(t.expected[0])));
    let (lo_y, hi_y) =
        bolts.iter().fold((f64::MAX, f64::MIN), |(a, b), t| (a.min(t.expected[1]), b.max(t.expected[1])));
    let sums = Sums::new(
        frame,
        (lo_x - margin).floor() as i64,
        (lo_y - margin).floor() as i64,
        (hi_x + margin).ceil() as i64,
        (hi_y + margin).ceil() as i64,
        excluded,
    );
    let score = |b: &Bolt, dx: f64, dy: f64| -> f64 {
        sums.dark(b.expected[0] + dx, b.expected[1] + dy, b.radius).map_or(0.0, |(d, _)| d.max(0.0))
    };

    // The whole pattern first: one shift that puts the most heads on dark.
    let step = (r / 3.0).max(1.0);
    let n = (reach / step).ceil() as i64;
    let mut best = (f64::MIN, 0.0, 0.0);
    for j in -n..=n {
        for i in -n..=n {
            let (dx, dy) = (i as f64 * step, j as f64 * step);
            let s: f64 = bolts.iter().map(|b| score(b, dx, dy)).sum();
            if s > best.0 {
                best = (s, dx, dy);
            }
        }
    }
    let (_, sx, sy) = best;

    // Then each bolt on its own, near there.
    let near = (BOLT_REACH * r).ceil() as i64;
    for b in &mut bolts {
        let mut top: Option<(f64, f64, f64, f64)> = None;
        for j in -near..=near {
            for i in -near..=near {
                let (x, y) = (b.expected[0] + sx + i as f64, b.expected[1] + sy + j as f64);
                if let Some((d, plate)) = sums.dark(x, y, b.radius)
                    && top.is_none_or(|t| d > t.0)
                {
                    top = Some((d, plate, x, y));
                }
            }
        }
        if let Some((d, plate, x, y)) = top {
            b.contrast = d;
            if d >= LEAST_CONTRAST && d >= LEAST_SHARE * plate {
                b.found = Some(sums.middle(x, y, b.radius, plate));
            }
        }
    }

    // What was found must agree: one affine map takes where the camera put them to where they were found.
    let rms = loop {
        let pairs: Vec<(usize, [f64; 2], [f64; 2])> =
            bolts.iter().enumerate().filter_map(|(i, b)| Some((i, b.expected, b.found?))).collect();
        if pairs.len() < LEAST_BOLTS {
            for b in &mut bolts {
                b.found = None;
            }
            return nothing(bolts);
        }
        let Some(map) = affine(&pairs.iter().map(|&(_, a, b)| (a, b)).collect::<Vec<_>>()) else {
            return nothing(bolts);
        };
        let offs: Vec<(usize, f64)> = pairs
            .iter()
            .map(|&(i, a, b)| {
                let m = apply(&map, a);
                (i, (m[0] - b[0]).hypot(m[1] - b[1]))
            })
            .collect();
        let (worst, off) = offs.iter().copied().fold((0, 0.0), |w, o| if o.1 > w.1 { o } else { w });
        if off > MOST_OFF * bolts[worst].radius {
            bolts[worst].found = None;
            continue;
        }
        break (offs.iter().map(|o| o.1 * o.1).sum::<f64>() / offs.len() as f64).sqrt();
    };
    let (mut dx, mut dy, mut k) = (0.0, 0.0, 0.0);
    for b in &bolts {
        if let Some(f) = b.found {
            dx += f[0] - b.expected[0];
            dy += f[1] - b.expected[1];
            k += 1.0;
        }
    }
    Finding { bolts, shift: [dx / k, dy / k], rms, q: *q }
}

/// The affine map that takes each first spot nearest its second, by least squares.
fn affine(pairs: &[([f64; 2], [f64; 2])]) -> Option<[[f64; 3]; 2]> {
    let a = nalgebra::DMatrix::from_fn(pairs.len(), 3, |i, j| [pairs[i].0[0], pairs[i].0[1], 1.0][j]);
    let svd = a.svd(true, true);
    let mut out = [[0.0; 3]; 2];
    for (c, row) in out.iter_mut().enumerate() {
        let b = nalgebra::DVector::from_fn(pairs.len(), |i, _| pairs[i].1[c]);
        let x = svd.solve(&b, 1e-9).ok()?;
        *row = [x[0], x[1], x[2]];
    }
    Some(out)
}

fn apply(m: &[[f64; 3]; 2], p: [f64; 2]) -> [f64; 2] {
    [m[0][0] * p[0] + m[0][1] * p[1] + m[0][2], m[1][0] * p[0] + m[1][1] * p[1] + m[1][2]]
}

/// The plate is looked for at sizes from this radius to that (m): the twin draws it 264 mm across, but pictures of it
/// look smaller, so its size is found too.
const RIM_RADII: (f64, f64) = (0.080, 0.150);
const RIM_RADIUS_STEP: f64 = 0.0025;
/// Spots round the rim that are looked at.
const RIM_SAMPLES: usize = 96;
/// How far across the rim its edge is looked for once the plate is roughly found, in pixels.
const RIM_REACH_PX: f64 = 5.0;
/// How sharp the edge must be at a spot of the rim, in grey levels per pixel.
const LEAST_EDGE: f64 = 6.0;
/// The share of the rim that must show its edge.
const LEAST_RIM_SHARE: f64 = 0.5;

/// What a look for the tool plate's rim found.
#[derive(Clone, Debug, PartialEq)]
pub struct Rim {
    /// The middle of the plate's face, base frame, metres.
    pub place: V3,
    /// Where the camera puts that, and where the rim says it is, in pixels.
    pub expected: [f64; 2],
    pub found: Option<[f64; 2]>,
    /// How big the plate is, as its radius in metres, as far as the camera can tell.
    pub radius: f64,
    /// The rim as the camera puts it at that size where it was found, and the spots of its edge found, in pixels.
    pub outline: Vec<[f64; 2]>,
    pub edge: Vec<[f64; 2]>,
    /// How far the edge's spots are from the rim, RMS, in pixels.
    pub rms: f64,
    pub q: Joints,
}

impl Rim {
    /// The plate's middle as a camera's point, at fractions of a picture `w` × `h`.
    pub fn point(&self, w: usize, h: usize) -> Option<Point> {
        let [x, y] = self.found?;
        let tip = (self.place - world_origin()) / INCH;
        Some(Point { tip: [tip.x, tip.y, tip.z], at: [x / w as f64, y / h as f64], mark: Mark::Plate, q: Some(self.q) })
    }

    pub fn describe(&self) -> String {
        match self.found {
            Some(f) => format!(
                "Found the plate's rim, {:.0} of {RIM_SAMPLES} spots of it, its middle {:.0} px from where the camera \
                 put it; it looks {:.0} mm across.",
                self.edge.len(),
                (f[0] - self.expected[0]).hypot(f[1] - self.expected[1]),
                self.radius * 2000.0
            ),
            None => "Could not find the plate's rim.".to_owned(),
        }
    }
}

/// The plate's rim of radius `r` (m) at these joints, as the camera puts it in pixels; none if any of it is behind
/// the camera.
fn rim_outline(fit: &Fit, w: usize, h: usize, q: &Joints, r: f64) -> Option<Vec<[f64; 2]>> {
    let f = flange(q);
    let aspect = crate::camera::scene_aspect(w, h);
    (0..RIM_SAMPLES)
        .map(|i| {
            let a = i as f64 / RIM_SAMPLES as f64 * std::f64::consts::TAU;
            let p = (f * V3::new(r * a.cos(), r * a.sin(), PLATE).push(1.0)).xyz();
            fit.project(p, aspect).map(|[u, v]| [u * w as f64, v * h as f64])
        })
        .collect()
}

/// Across an outline at each of its spots, pointing out from `mid`.
fn outward(outline: &[[f64; 2]], mid: [f64; 2]) -> Vec<[f64; 2]> {
    let n = outline.len();
    (0..n)
        .map(|i| {
            let (a, b) = (outline[(i + n - 1) % n], outline[(i + 1) % n]);
            let (tx, ty) = (b[0] - a[0], b[1] - a[1]);
            let len = tx.hypot(ty).max(1e-9);
            let (nx, ny) = (ty / len, -tx / len);
            let out = (outline[i][0] - mid[0]) * nx + (outline[i][1] - mid[1]) * ny;
            if out >= 0.0 { [nx, ny] } else { [-nx, -ny] }
        })
        .collect()
}

/// Grey of a part of the picture, softened over 3 × 3 so an edge shows over a few pixels.
struct Soft {
    x0: i64,
    y0: i64,
    w: i64,
    h: i64,
    grey: Vec<f64>,
}

impl Soft {
    fn new(frame: &Frame, x0: i64, y0: i64, x1: i64, y1: i64) -> Soft {
        let sums = Sums::new(frame, x0 - 1, y0 - 1, x1 + 1, y1 + 1, &[]);
        let (x0, y0) = (x0.clamp(0, frame.w as i64), y0.clamp(0, frame.h as i64));
        let (x1, y1) = (x1.clamp(x0, frame.w as i64), y1.clamp(y0, frame.h as i64));
        let (w, h) = (x1 - x0, y1 - y0);
        let mut grey = Vec::with_capacity((w * h) as usize);
        for y in y0..y1 {
            for x in x0..x1 {
                let (s, n) = sums.boxed(x as f64 - 1.0, y as f64 - 1.0, x as f64 + 2.0, y as f64 + 2.0);
                grey.push(if n > 0.0 { s / n } else { 0.0 });
            }
        }
        Soft { x0, y0, w, h, grey }
    }

    /// The grey at a spot, between pixels too; a pixel's middle is half a pixel in from its corner.
    fn at(&self, x: f64, y: f64) -> Option<f64> {
        let (x, y) = (x - 0.5 - self.x0 as f64, y - 0.5 - self.y0 as f64);
        let (i, j) = (x.floor() as i64, y.floor() as i64);
        if i < 0 || j < 0 || i + 1 >= self.w || j + 1 >= self.h {
            return None;
        }
        let (fx, fy) = (x - i as f64, y - j as f64);
        let g = |a: i64, b: i64| self.grey[(b * self.w + a) as usize];
        let top = g(i, j) * (1.0 - fx) + g(i + 1, j) * fx;
        let bottom = g(i, j + 1) * (1.0 - fx) + g(i + 1, j + 1) * fx;
        Some(top * (1.0 - fy) + bottom * fy)
    }

    /// How fast the grey changes going `d` from a spot, per pixel.
    fn slope(&self, p: [f64; 2], d: [f64; 2]) -> Option<f64> {
        let ahead = self.at(p[0] + d[0], p[1] + d[1])?;
        let behind = self.at(p[0] - d[0], p[1] - d[1])?;
        Some((ahead - behind) / 2.0)
    }
}

/// A size the rim is looked for at: its radius (m), and the rim and the way out across it at each spot, in pixels.
type Size = (f64, Vec<[f64; 2]>, Vec<[f64; 2]>);

/// Look for the tool plate's rim in the picture, round where the camera puts it at these joints, at any size it may be.
pub fn find_rim(frame: &Frame, fit: &Fit, q: &Joints) -> Rim {
    let (w, h) = (frame.w, frame.h);
    let f = flange(q);
    let place = (f * V3::new(0.0, 0.0, PLATE).push(1.0)).xyz();
    let up = f.fixed_view::<3, 1>(0, 2).into_owned().normalize();
    let aspect = crate::camera::scene_aspect(w, h);
    let expected = fit.project(place, aspect).map_or([f64::NAN; 2], |[u, v]| [u * w as f64, v * h as f64]);
    let nothing = |radius| Rim { place, expected, found: None, radius, outline: vec![], edge: vec![], rms: 0.0, q: *q };
    if !expected[0].is_finite() || (V3::from(fit.at) - place).normalize().dot(&up) < LEAST_FACING {
        return nothing(0.0);
    }
    let steps = ((RIM_RADII.1 - RIM_RADII.0) / RIM_RADIUS_STEP).round() as usize;
    let sizes: Vec<Size> = (0..=steps)
        .filter_map(|k| {
            let r = RIM_RADII.0 + k as f64 * RIM_RADIUS_STEP;
            let outline = rim_outline(fit, w, h, q, r)?;
            let across = outward(&outline, expected);
            Some((r, outline, across))
        })
        .collect();
    let Some(widest) = sizes.last() else { return nothing(0.0) };
    let reach = PATTERN_REACH_PX;
    let margin = reach + RIM_REACH_PX + 3.0;
    let (lo_x, hi_x) = widest.1.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p[0]), b.max(p[0])));
    let (lo_y, hi_y) = widest.1.iter().fold((f64::MAX, f64::MIN), |(a, b), p| (a.min(p[1]), b.max(p[1])));
    let soft = Soft::new(
        frame,
        (lo_x - margin).floor() as i64,
        (lo_y - margin).floor() as i64,
        (hi_x + margin).ceil() as i64,
        (hi_y + margin).ceil() as i64,
    );

    // Roughly: the size and shift that put the most of the rim on an edge. An edge either way counts, as what is
    // behind the plate may be darker or lighter.
    let step = 2.0;
    let n = (reach / step).ceil() as i64;
    let mut best = (0.0, 0usize, 0.0, 0.0);
    for (k, (_, outline, across)) in sizes.iter().enumerate() {
        for j in -n..=n {
            for i in -n..=n {
                let (dx, dy) = (i as f64 * step, j as f64 * step);
                let score: f64 = outline
                    .iter()
                    .zip(across)
                    .filter_map(|(p, d)| soft.slope([p[0] + dx, p[1] + dy], [d[0] * 1.5, d[1] * 1.5]))
                    .map(|g| g.abs() / 1.5)
                    .sum::<f64>()
                    / RIM_SAMPLES as f64;
                if score > best.0 {
                    best = (score, k, dx, dy);
                }
            }
        }
    }
    let (_, k, sx, sy) = best;
    let (radius, outline, across) = &sizes[k];
    let mid = [expected[0] + sx, expected[1] + sy];

    // Then the edge across the rim at each spot, to a fraction of a pixel.
    let mut spots: Vec<([f64; 2], [f64; 2], f64)> = Vec::new();
    for (p, d) in outline.iter().zip(across) {
        let p = [p[0] + sx, p[1] + sy];
        let at =
            |t: f64| soft.slope([p[0] + d[0] * t, p[1] + d[1] * t], [d[0] * 0.5, d[1] * 0.5]).map(|g| g.abs() * 2.0);
        let ts: Vec<f64> =
            (-(RIM_REACH_PX * 4.0) as i64..=(RIM_REACH_PX * 4.0) as i64).map(|i| i as f64 / 4.0).collect();
        let Some((t, g)) = ts.iter().filter_map(|&t| Some((t, at(t)?))).max_by(|a, b| a.1.total_cmp(&b.1)) else {
            continue;
        };
        if g < LEAST_EDGE {
            continue;
        }
        // The top of a parabola through the steepest spot and its neighbours.
        let (Some(a), Some(c)) = (at(t - 0.25), at(t + 0.25)) else { continue };
        let bend = a - 2.0 * g + c;
        let t = if bend < 0.0 { t + 0.25 * (a - c) / (2.0 * bend) } else { t };
        spots.push((p, *d, t));
    }

    // One shift and one change of size that take the rim onto its edge, leaving out spots far from the rest.
    let least = (LEAST_RIM_SHARE * RIM_SAMPLES as f64).ceil() as usize;
    let mut used: Vec<usize> = (0..spots.len()).collect();
    let mut solved = None;
    for _ in 0..4 {
        if used.len() < least {
            return nothing(*radius);
        }
        let a = nalgebra::DMatrix::from_fn(used.len(), 3, |r, c| {
            let (p, d, _) = spots[used[r]];
            [d[0], d[1], d[0] * (p[0] - mid[0]) + d[1] * (p[1] - mid[1])][c]
        });
        let b = nalgebra::DVector::from_fn(used.len(), |r, _| spots[used[r]].2);
        let Ok(x) = a.clone().svd(true, true).solve(&b, 1e-9) else { return nothing(*radius) };
        let res = &a * &x - &b;
        let mut abs: Vec<f64> = res.iter().map(|v| v.abs()).collect();
        abs.sort_by(f64::total_cmp);
        let cut = (3.0 * abs[abs.len() / 2]).max(1.0);
        let kept: Vec<usize> = used.iter().zip(res.iter()).filter(|(_, r)| r.abs() <= cut).map(|(&i, _)| i).collect();
        let rms = (res.iter().map(|v| v * v).sum::<f64>() / res.len() as f64).sqrt();
        solved = Some((x, rms));
        if kept.len() == used.len() {
            break;
        }
        used = kept;
    }
    let Some((x, rms)) = solved else { return nothing(*radius) };
    if used.len() < least {
        return nothing(*radius);
    }
    let (dx, dy, grow) = (x[0], x[1], x[2]);
    let found = [mid[0] + dx, mid[1] + dy];
    let edge = used
        .iter()
        .map(|&i| {
            let (p, d, t) = spots[i];
            [p[0] + d[0] * t, p[1] + d[1] * t]
        })
        .collect();
    let outline = outline
        .iter()
        .map(|p| {
            let (ox, oy) = (p[0] + sx - mid[0], p[1] + sy - mid[1]);
            [found[0] + ox * (1.0 + grow), found[1] + oy * (1.0 + grow)]
        })
        .collect();
    Rim { place, expected, found: Some(found), radius: radius * (1.0 + grow), outline, edge, rms, q: *q }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::{Matrix3, Rotation3};

    const W: usize = 1280;
    const H: usize = 720;

    /// A camera `back` metres from the flange at these joints, off its axis by `aside`, looking at it.
    fn camera_at(q: &Joints, back: f64, aside: V3) -> Fit {
        let f = flange(q);
        let mid = (f * V3::new(0.0, 0.0, PLATE).push(1.0)).xyz();
        let up = f.fixed_view::<3, 1>(0, 2).into_owned();
        let eye = mid + (up * back + aside);
        let ahead = (mid - eye).normalize();
        let right = ahead.cross(&V3::z()).normalize();
        let down = ahead.cross(&right);
        let turn = Rotation3::from_matrix_unchecked(Matrix3::from_rows(&[
            right.transpose(),
            down.transpose(),
            ahead.transpose(),
        ]));
        Fit {
            turn: turn.scaled_axis().into(),
            at: eye.into(),
            focal: crate::camera::focal_of(30.0),
            bend: -0.05,
            misses: vec![],
            rms: 0.0,
            version: 0,
            arm: None,
            plate: None,
        }
    }

    /// A yellow plate filling the picture, the heads `fit` sees in the holes `with`, dark and round, and paint chips
    /// as dark as a head here and there.
    fn picture(fit: &Fit, q: &Joints, with: &[usize], chips: &[[f64; 2]]) -> Frame {
        let mut bgra = vec![0u8; W * H * 4];
        for px in bgra.chunks_mut(4) {
            px.copy_from_slice(&[20, 190, 230, 255]);
        }
        let mut dot = |c: [f64; 2], r: f64| {
            // Drawn 4 × 4 finer than the pixels, so the middle lands between them.
            for y in (c[1] - r - 1.0).max(0.0) as usize..((c[1] + r + 2.0) as usize).min(H) {
                for x in (c[0] - r - 1.0).max(0.0) as usize..((c[0] + r + 2.0) as usize).min(W) {
                    let mut inside = 0;
                    for s in 0..16 {
                        let (fx, fy) =
                            (x as f64 + (s % 4) as f64 / 4.0 + 0.125, y as f64 + (s / 4) as f64 / 4.0 + 0.125);
                        inside += ((fx - c[0]).hypot(fy - c[1]) <= r) as u32;
                    }
                    let t = inside as f64 / 16.0;
                    let i = (y * W + x) * 4;
                    for (ch, dark) in [(0usize, 25.0), (1, 25.0), (2, 30.0)] {
                        bgra[i + ch] = (bgra[i + ch] as f64 * (1.0 - t) + dark * t).round() as u8;
                    }
                }
            }
        };
        for b in expected(fit, W, H, q) {
            if with.contains(&b.hole) {
                dot(b.expected, b.radius);
            }
        }
        for &c in chips {
            dot(c, 5.0);
        }
        Frame { w: W, h: H, bgra }
    }

    /// The same camera, a little out: turned 1° and moved 2 cm.
    fn rough(fit: &Fit) -> Fit {
        let turn = Rotation3::new(V3::new(0.004, -0.015, 0.008)) * Rotation3::new(V3::from(fit.turn));
        let at = V3::from(fit.at) + V3::new(0.02, -0.01, 0.01);
        Fit { turn: turn.scaled_axis().into(), at: at.into(), ..fit.clone() }
    }

    /// Joints given in degrees, as radians.
    fn deg(q: [f64; 6]) -> Joints {
        q.map(f64::to_radians)
    }

    fn pose() -> Joints {
        deg([10.0, 5.0, -10.0, 20.0, -60.0, 15.0])
    }

    #[test]
    fn the_holes_are_where_fanuc_draws_them() {
        let (at, _) = places(&[0.0; 6]);
        assert_eq!(at.len(), 10);
        assert!(at.iter().all(|&(k, _)| k != 0 && k != 6));
        let mid = at.iter().map(|a| a.1).sum::<V3>() / at.len() as f64;
        let f = flange(&[0.0; 6]);
        let centre = (f * V3::new(0.0, 0.0, PLATE + HEAD_HEIGHT).push(1.0)).xyz();
        assert!((mid - centre).norm() < 1e-9, "the ten tapped holes balance round the middle");
        for (_, p) in &at {
            assert!(((p - centre).norm() - 0.0625).abs() < 1e-9, "on the Ø125 circle");
        }
        let (a, b) = (at[0].1, at[1].1);
        assert!(((a - b).norm() - 2.0 * 0.0625 * 15f64.to_radians().sin()).abs() < 1e-9, "30° apart");
    }

    #[test]
    fn the_bolts_are_found_to_a_fraction_of_a_pixel_and_chips_are_not() {
        let truth = camera_at(&pose(), 0.9, V3::new(0.25, 0.1, 0.15));
        let seen = expected(&truth, W, H, &pose());
        assert!(seen.len() >= 8, "the camera sees most of the plate: {}", seen.len());
        let with = [1, 2, 4, 5, 7, 9];
        // A chip near an empty hole, near enough to be looked at but off the pattern, and another further out.
        let empty = seen.iter().find(|b| b.hole == 3).expect("hole 3 is seen");
        let mid = seen.iter().fold([0.0; 2], |m, b| [m[0] + b.expected[0], m[1] + b.expected[1]]);
        let mid = [mid[0] / seen.len() as f64, mid[1] / seen.len() as f64];
        let (ox, oy) = (empty.expected[0] - mid[0], empty.expected[1] - mid[1]);
        let out = 1.2 * empty.radius / ox.hypot(oy);
        let chips = [
            [empty.expected[0] + ox * out, empty.expected[1] + oy * out],
            [seen[0].expected[0] + 70.0, seen[0].expected[1] + 50.0],
        ];
        let frame = picture(&truth, &pose(), &with, &chips);
        let found = find(&frame, &rough(&truth), &pose());
        assert!(found.believable(), "{}", found.describe());
        let truth_at: std::collections::HashMap<usize, [f64; 2]> = seen.iter().map(|b| (b.hole, b.expected)).collect();
        for b in &found.bolts {
            match (with.contains(&b.hole), b.found) {
                (true, Some(f)) => {
                    let t = truth_at[&b.hole];
                    let off = (f[0] - t[0]).hypot(f[1] - t[1]);
                    assert!(off < 0.6, "bolt {} found {off:.2} px out", b.hole);
                }
                (true, None) => panic!("bolt {} missed: {}", b.hole, found.describe()),
                (false, Some(f)) => panic!("hole {} has no bolt, but one was found at {f:?}", b.hole),
                (false, None) => {}
            }
        }
        let shift = found.shift[0].hypot(found.shift[1]);
        assert!(shift > 5.0, "the rough camera was well out: {shift:.1} px");
    }

    #[test]
    fn a_plain_plate_shows_no_bolts() {
        let truth = camera_at(&pose(), 0.9, V3::new(0.25, 0.1, 0.15));
        let frame = picture(&truth, &pose(), &[], &[[600.0, 300.0], [650.0, 420.0]]);
        let found = find(&frame, &truth, &pose());
        assert!(!found.believable(), "{}", found.describe());
    }

    #[test]
    fn stream_overlays_cannot_be_found_as_bolts() {
        let truth = camera_at(&pose(), 0.9, V3::new(0.25, 0.1, 0.15));
        let expected = expected(&truth, W, H, &pose());
        let hidden = expected.iter().find(|b| b.hole == 1).expect("hole 1 is seen");
        let all: Vec<usize> = holes().collect();
        let frame = picture(&truth, &pose(), &all, &[]);
        let radius = (3.0 * hidden.radius).ceil() as i32;
        let overlay = [Region {
            left: (hidden.expected[0].round() as i32 - radius).max(0),
            top: (hidden.expected[1].round() as i32 - radius).max(0),
            width: (2 * radius) as u32,
            height: (2 * radius) as u32,
        }];

        let found = find_excluding(&frame, &truth, &pose(), &overlay);
        assert!(found.believable(), "{}", found.describe());
        assert!(
            found.bolts.iter().find(|b| b.hole == hidden.hole).is_none_or(|b| b.found.is_none()),
            "an obscured bolt must not become a calibration point"
        );
    }

    #[test]
    fn bolts_at_a_few_poses_find_the_camera() {
        let truth = camera_at(&pose(), 1.6, V3::new(0.3, 0.2, 0.2));
        // Spread out, so the bolts are seen nearer and further, and across the picture.
        let poses: [Joints; 5] = [
            pose(),
            deg([16.0, 12.0, -16.0, 24.0, -55.0, 10.0]),
            deg([4.0, -4.0, -2.0, 15.0, -65.0, 30.0]),
            deg([13.0, -2.0, -18.0, 18.0, -52.0, 0.0]),
            deg([6.0, 14.0, -4.0, 22.0, -62.0, 20.0]),
        ];
        let start = rough(&truth);
        let mut points = Vec::new();
        for q in &poses {
            let all: Vec<usize> = holes().collect();
            let frame = picture(&truth, q, &all, &[]);
            let found = find(&frame, &start, q);
            assert!(found.believable(), "at {q:?}: {}", found.describe());
            points.extend(found.points(W, H));
        }
        assert!(crate::camera::missing(&points).is_none());
        let fit = crate::camera::solve_with(&points, crate::camera::scene_aspect(W, H), Some(30.0))
            .expect("the bolts find the camera");
        let off = (V3::from(fit.at) - V3::from(truth.at)).norm();
        assert!(off < 0.005, "the camera is {:.1} mm from where it is: {}", off * 1000.0, fit.describe());
    }
    /// A plate of radius `r` (m), yellow, at these joints, on dark grey.
    fn plate_picture(fit: &Fit, q: &Joints, r: f64) -> Frame {
        let mut bgra = vec![0u8; W * H * 4];
        let f = flange(q);
        let mid = (f * V3::new(0.0, 0.0, PLATE).push(1.0)).xyz();
        let up = f.fixed_view::<3, 1>(0, 2).into_owned().normalize();
        let aspect = crate::camera::scene_aspect(W, H);
        for y in 0..H {
            for x in 0..W {
                let mut inside = 0;
                for s in 0..16 {
                    let (fx, fy) = (x as f64 + (s % 4) as f64 / 4.0 + 0.125, y as f64 + (s / 4) as f64 / 4.0 + 0.125);
                    let (from, dir) = fit.ray([fx / W as f64, fy / H as f64], aspect);
                    let t = (mid - from).dot(&up) / dir.dot(&up);
                    inside += (t > 0.0 && (from + dir * t - mid).norm() <= r) as u32;
                }
                let t = inside as f64 / 16.0;
                let i = (y * W + x) * 4;
                for (ch, (back, front)) in [(60.0, 20.0), (60.0, 190.0), (60.0, 230.0)].into_iter().enumerate() {
                    bgra[i + ch] = (back * (1.0 - t) + front * t).round() as u8;
                }
                bgra[i + 3] = 255;
            }
        }
        Frame { w: W, h: H, bgra }
    }

    #[test]
    fn the_plates_rim_finds_its_middle_and_its_size() {
        let truth = camera_at(&pose(), 1.4, V3::new(0.4, 0.2, 0.3));
        let frame = plate_picture(&truth, &pose(), 0.100);
        let rim = find_rim(&frame, &rough(&truth), &pose());
        let found = rim.found.unwrap_or_else(|| panic!("{}", rim.describe()));
        let aspect = crate::camera::scene_aspect(W, H);
        let [u, v] = truth.project(rim.place, aspect).expect("the camera sees the plate");
        let off = (found[0] - u * W as f64).hypot(found[1] - v * H as f64);
        assert!(off < 1.0, "the middle is {off:.2} px out: {}", rim.describe());
        // The rough camera is nearer or further, so the size it sees is out by as much: 2 cm in 1.4 m or so.
        assert!((rim.radius - 0.100).abs() < 0.004, "{}", rim.describe());
        let exact = find_rim(&frame, &truth, &pose());
        assert!((exact.radius - 0.100).abs() < 0.001, "{}", exact.describe());
        assert!(rim.point(W, H).is_some_and(|p| p.mark == Mark::Plate));
    }

    #[test]
    fn no_plate_no_rim() {
        let truth = camera_at(&pose(), 1.4, V3::new(0.4, 0.2, 0.3));
        let frame = plate_picture(&truth, &pose(), 0.0);
        let rim = find_rim(&frame, &truth, &pose());
        assert!(rim.found.is_none(), "{}", rim.describe());
    }
}
