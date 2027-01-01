//! Finding what is new in the yard, by comparing a live picture with a stored reference of the empty yard.
//!
//! The old detector boxed every bright patch: it named steel plates "pipes", its count jumped between pictures of the
//! same yard, and nothing was placed anywhere. This one subtracts the reference (which holds the robot and everything
//! else that is always there), skips the on-screen panels, groups what is left into connected regions, and places each
//! region with a calibrated camera's ray: onto the ground in Plane mode, onto the steel plate in Survey mode, or where
//! two calibrated cameras' rays cross in Triangulation mode. Regions keep an id between pictures so the same thing
//! keeps its identity and the count stays steady.

use std::collections::BTreeMap;

use base64::Engine;
type V3 = nalgebra::Vector3<f64>;
use serde::{Deserialize, Serialize};

use crate::camera::plate::{OVERLAYS, Survey};
use crate::camera::{self, Camera, Fit};
use crate::common::INCH;
use crate::imgproc::{Component, Gray, Mask, connected_components, dilate3};

/// How far a pixel must differ from the reference to count as new (grey levels), either way.
pub const DIFF: u8 = 26;
/// The smallest region that counts as something (px of a picture 360 high).
pub const MIN_AREA: usize = 90;
/// A region's sides must be at least this many px, before the difference is grown.
pub const MIN_SIDE: usize = 5;
/// How far a new region may sit from an older one to take its id (px).
pub const TRACK_SLACK: usize = 140;

/// One thing found in the yard: a picture box, where it was placed, and how sure that placement is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Found {
    /// Stable id, kept between pictures while the thing is still there.
    pub id: u32,
    /// Box in the picture: left, top, right, bottom, px.
    pub bbox: [u32; 4],
    /// Where it was placed, panel inches (WORLD frame): x, y, z on its top face.
    pub at: [f64; 3],
    /// Whether two cameras crossed their rays for the place and height, or one camera put it on a known plane.
    pub exact: bool,
    /// How sure the placement is, 0 to 1.
    pub confidence: f64,
}

/// Where the ray through the middle of a region meets the steel plate's plane (base frame, metres), and how steeply.
fn place_on_plate(fit: &Fit, uv: [f64; 2], aspect: f64, survey: &Survey) -> Option<(V3, f64)> {
    let (origin, dir) = fit.ray(uv, aspect);
    if dir.z.abs() < 1e-6 {
        return None;
    }
    let t = (survey.z - origin.z) / dir.z;
    if t <= 0.0 {
        return None;
    }
    Some((origin + dir * t, dir.z.abs()))
}

/// Whether a point on the plate's plane lies within its surveyed edges, with a little slack for the far edge hidden
/// under the base casting and gravel.
fn on_plate(p: V3, survey: &Survey) -> bool {
    let (s, c) = survey.turn.sin_cos();
    // Back into the plate's own frame: unturn about z.
    let x = c * p.x + s * p.y;
    let y = -s * p.x + c * p.y;
    let slack = 0.15;
    x > survey.x_far - slack && x < survey.x_near + slack && y > survey.y_left - slack && y < survey.y_right + slack
}

/// Where a camera's ray through the middle of a region meets a plane at height `z` (base frame, metres).
fn place_on_plane(fit: &Fit, uv: [f64; 2], aspect: f64, z: f64) -> Option<(V3, f64)> {
    let (origin, dir) = fit.ray(uv, aspect);
    if dir.z.abs() < 1e-6 {
        return None;
    }
    let t = (z - origin.z) / dir.z;
    if t <= 0.0 {
        return None;
    }
    Some((origin + dir * t, dir.z.abs()))
}

/// Base metres to panel inches: x and y as they are, height above the ground (the world frame's zero).
fn base_to_panel(p: V3) -> [f64; 3] {
    let ground = crate::kinematics::world_origin().z;
    [(p.x / INCH), (p.y / INCH), ((p.z - ground) / INCH)]
}

/// How sure a placement is, from how steeply the line of sight meets its plane: nearly straight down is best.
fn confidence_of(dot_z: f64) -> f64 {
    dot_z.clamp(0.0, 1.0).sqrt()
}

/// The empty yard, one reference picture per camera number, as grey levels. Kept in the config so it saves with it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Reference {
    pics: BTreeMap<u32, RefPic>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct RefPic {
    w: usize,
    h: usize,
    /// Grey levels, row by row. Base64 so the config stays plain text.
    gray: String,
}

impl Reference {
    /// The stored reference for a camera number, if it has one of the same size as this picture.
    pub fn get(&self, number: u32, w: usize, h: usize) -> Option<Gray> {
        let pic = self.pics.get(&number)?;
        if pic.w != w || pic.h != h {
            return None;
        }
        let bytes = base64::engine::general_purpose::STANDARD.decode(&pic.gray).ok()?;
        if bytes.len() != w * h {
            return None;
        }
        Some(Gray::from_fn(w, h, |x, y| bytes[y * w + x]))
    }

    /// Store this picture as the reference for a camera number.
    pub fn set(&mut self, number: u32, gray: &Gray) {
        let encoded = base64::engine::general_purpose::STANDARD.encode(&gray.data);
        self.pics.insert(number, RefPic { w: gray.w, h: gray.h, gray: encoded });
    }

    /// Whether any reference is stored at all.
    pub fn empty(&self) -> bool {
        self.pics.is_empty()
    }

    /// Build a reference from several pictures of the same scene by taking the median grey level of each pixel.
    /// Moving things wash out; what stays in every picture becomes the background.
    pub fn learn(&mut self, number: u32, pics: &[&Gray]) {
        let Some(first) = pics.first() else { return };
        let (w, h) = (first.w, first.h);
        let mut col: Vec<u8> = Vec::with_capacity(pics.len());
        let gray = Gray::from_fn(w, h, |x, y| {
            col.clear();
            for p in pics {
                col.push(p.at(x, y));
            }
            col.sort_unstable();
            col[col.len() / 2]
        });
        self.set(number, &gray);
    }
}

/// Whether the stream draws an on-screen panel over this pixel (fractions across and down). The panels are part of
/// both pictures, but a moving one would read as new, so they are skipped.
fn overlaid(x: usize, y: usize, cols: usize, rows: usize) -> bool {
    let (u, v) = ((x as f64 + 0.5) / cols as f64, (y as f64 + 0.5) / rows as f64);
    OVERLAYS.iter().any(|&[l, t, r, b]| u >= l && u < r && v >= t && v < b)
}

/// What differs from the reference: panels skipped, and anything bright or dark enough to be new.
fn diff_mask(gray: &Gray, reference: &Gray) -> Mask {
    let (w, h) = (gray.w, gray.h);
    Mask::from_fn(w, h, |x, y| {
        if overlaid(x, y, w, h) {
            return false;
        }
        let (a, b) = (gray.at(x, y), reference.at(x, y));
        a.abs_diff(b) >= DIFF
    })
}

/// The regions worth looking at: the difference grown a little so noise does not break things apart, then grouped.
fn candidates(mask: &Mask) -> Vec<Component> {
    let grown = dilate3(&dilate3(mask));
    let (_, comps) = connected_components(&grown);
    comps.into_iter().filter(|c| c.area >= MIN_AREA && c.w >= MIN_SIDE && c.h >= MIN_SIDE).collect()
}

/// Fraction coordinates of the middle of a component.
fn center_uv(c: &Component, w: usize, h: usize) -> [f64; 2] {
    [((c.x as f64 + c.w as f64 / 2.0) / w as f64), ((c.y as f64 + c.h as f64 / 2.0) / h as f64)]
}

/// Find what is new in the yard against the stored reference of the empty yard, and place it.
///
/// `mode` picks where things are placed: [`MappingMode::Plane`] puts them on the ground plane (height assumed),
/// [`MappingMode::Survey`] on the steel plate's surveyed plane (off-plate points dropped), and
/// [`MappingMode::Triangulation`] crosses two calibrated cameras' rays for a place and height both certain — a
/// single camera alone places nothing in that mode. Regions keep their ids between pictures while they stay near
/// where they were; call [`track`] with the previous picture's results to hold them steady.
pub fn detect(gray: &Gray, reference: &Gray, cam: &Camera, others: &[&Camera], mode: MappingMode) -> Vec<Found> {
    let Some(fit) = &cam.fit else { return Vec::new() };
    let comps = candidates(&diff_mask(gray, reference));

    let survey = cam.surveyed();
    let mut found: Vec<Found> = Vec::new();
    for c in &comps {
        let uv = center_uv(c, gray.w, gray.h);
        match mode {
            MappingMode::Plane => {
                let ground_z = crate::kinematics::world_origin().z;
                if let Some((p, dot_z)) = place_on_plane(fit, uv, cam.aspect, ground_z) {
                    found.push(Found {
                        id: c.id,
                        bbox: [c.x as u32, c.y as u32, (c.x + c.w) as u32, (c.y + c.h) as u32],
                        at: base_to_panel(p),
                        exact: false,
                        confidence: confidence_of(dot_z),
                    });
                }
            }
            MappingMode::Survey => {
                if let Some(survey) = &survey
                    && let Some((p, dot_z)) = place_on_plate(fit, uv, cam.aspect, survey)
                    && on_plate(p, survey)
                {
                    found.push(Found {
                        id: c.id,
                        bbox: [c.x as u32, c.y as u32, (c.x + c.w) as u32, (c.y + c.h) as u32],
                        at: base_to_panel(p),
                        exact: false,
                        confidence: confidence_of(dot_z),
                    });
                }
            }
            MappingMode::Triangulation => {
                // One camera alone cannot give a height: nothing is placed without a second calibrated view.
                let mut rays = vec![fit.ray(uv, cam.aspect)];
                for other in others {
                    if let Some(fit) = &other.fit
                        && let Some(p) = guess_place(&rays[0])
                        && let Some(uv2) = fit.project(p, other.aspect)
                    {
                        rays.push(fit.ray(clamp_uv(uv2), other.aspect));
                    }
                }
                if rays.len() >= 2
                    && let Some((p, gap)) = camera::triangulate(&rays)
                {
                    found.push(Found {
                        id: c.id,
                        bbox: [c.x as u32, c.y as u32, (c.x + c.w) as u32, (c.y + c.h) as u32],
                        at: base_to_panel(p),
                        exact: true,
                        confidence: (1.0 - gap.clamp(0.0, 0.05) / 0.05).clamp(0.0, 1.0),
                    });
                }
            }
        }
    }
    found
}

/// A first guess of a new thing's place, to line up the second camera's ray: on the ground near where the first
/// camera's ray meets it. Only used for triangulation; the crossing itself gives the true place.
fn guess_place(ray: &(V3, V3)) -> Option<V3> {
    let (origin, dir) = *ray;
    if dir.z.abs() < 1e-6 {
        return None;
    }
    let t = -origin.z / dir.z;
    if t <= 0.0 {
        return None;
    }
    Some(origin + dir * t)
}

fn clamp_uv(uv: [f64; 2]) -> [f64; 2] {
    uv.map(|v| v.clamp(0.0, 1.0))
}

/// Keep ids steady between pictures: a new region that sits near where an older one was takes its id, and ids that
/// no longer have a region are not carried over.
pub fn track(prev: &[Found], now: &mut [Found]) {
    for f in now.iter_mut() {
        let best = prev.iter().filter(|p| overlaps(p.bbox, f.bbox)).min_by_key(|p| centre_dist(p.bbox, f.bbox));
        if let Some(p) = best {
            f.id = p.id;
        }
    }
}

fn overlaps(a: [u32; 4], b: [u32; 4]) -> bool {
    let slack = TRACK_SLACK as i64;
    let (al, at_, ar, ab) = grow(a, slack);
    let (bl, bt, br, bb) = grow(b, slack);
    al < br && bl < ar && at_ < bb && bt < ab
}

/// Left, top, right, bottom with slack added on every side.
fn grow(box_: [u32; 4], slack: i64) -> (i64, i64, i64, i64) {
    let [l, t, r, b] = box_.map(|v| v as i64);
    (l - slack, t - slack, r + slack, b + slack)
}

fn centre_dist(a: [u32; 4], b: [u32; 4]) -> i64 {
    let ca = ((a[0] as i64 + a[2] as i64) / 2, (a[1] as i64 + a[3] as i64) / 2);
    let cb = ((b[0] as i64 + b[2] as i64) / 2, (b[1] as i64 + b[3] as i64) / 2);
    (ca.0 - cb.0).abs() + (ca.1 - cb.1).abs()
}

/// How the picture is mapped into 3D space: where a detected thing is placed. Chosen in the Mapping tab.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum MappingMode {
    /// One camera: a ray onto the ground plane. Height is assumed; two cameras or a tip touch gives it truly.
    #[default]
    Plane,
    /// Two calibrated cameras: rays crossed for a place and height both certain.
    Triangulation,
    /// The surveyed steel plate: a ray onto the plate's plane, off-plate points dropped.
    Survey,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Fit;
    use nalgebra::{Matrix3, Rotation3};

    fn fit_at(at: [f64; 3], look: [f64; 3]) -> Fit {
        let at = V3::from(at);
        let look = (V3::from(look) - at).normalize();
        let mut right = look.cross(&V3::z());
        if right.norm() < 1e-9 {
            right = V3::x();
        }
        let right = right.normalize();
        let down = look.cross(&right);
        let r = Matrix3::from_rows(&[right.transpose(), down.transpose(), look.transpose()]);
        // The rotation's own axis-angle form, which stays a number through a half turn where the direct conversion
        // gives NaN on some systems.
        let rot = Rotation3::from_matrix(&r);
        let turn = match rot.axis_angle() {
            Some((axis, angle)) => V3::from(axis.fixed_rows::<3>(0)) * angle,
            None => V3::zeros(),
        };
        Fit {
            turn: turn.into(),
            at: at.into(),
            focal: 1800.0,
            bend: 0.0,
            misses: vec![],
            rms: 0.0,
            version: 6,
            arm: None,
            plate: None,
        }
    }

    fn camera(fit: Option<Fit>, number: u32) -> Camera {
        Camera { name: format!("Camera {number}"), number: Some(number), aspect: 16.0 / 9.0, fit, ..Default::default() }
    }

    #[test]
    fn learn_takes_median() {
        let a = Gray::from_fn(2, 1, |x, _| if x == 0 { 10 } else { 200 });
        let b = Gray::from_fn(2, 1, |x, _| if x == 0 { 200 } else { 10 });
        let c = Gray::from_fn(2, 1, |_, _| 100);
        let mut r = Reference::default();
        r.learn(1, &[&a, &b, &c]);
        let got = r.get(1, 2, 1).unwrap();
        assert_eq!(got.data, vec![100, 100]);
    }

    #[test]
    fn reference_round_trips() {
        let mut gray = Gray::new(8, 6, 0);
        for i in 0..48 {
            gray.data[i] = (i as u8).wrapping_mul(3);
        }
        let mut reference = Reference::default();
        assert!(reference.empty());
        reference.set(2, &gray);
        assert!(!reference.empty());
        let got = reference.get(2, 8, 6).expect("same size");
        assert_eq!(got.data, gray.data);
        assert!(reference.get(2, 9, 6).is_none());
        assert!(reference.get(3, 8, 6).is_none());
    }

    #[test]
    fn diff_skips_panels_and_similar_pixels() {
        let mut reference = Gray::new(10, 10, 100);
        let mut gray = Gray::new(10, 10, 100);
        // A bright patch away from any overlay: new.
        for y in 5..8 {
            for x in 5..8 {
                gray.data[y * 10 + x] = 240;
            }
        }
        // A change inside the first overlay region: skipped even though it differs.
        let (ox, oy) = overlay_pixel(10, 10);
        reference.data[oy * 10 + ox] = 10;
        gray.data[oy * 10 + ox] = 250;
        let mask = diff_mask(&gray, &reference);
        assert!(mask.at(6, 6));
        assert!(!mask.at(0, 0));
        assert!(!mask.at(ox, oy));
    }

    /// A pixel inside the first overlay region of a picture of this size.
    fn overlay_pixel(cols: usize, rows: usize) -> (usize, usize) {
        let [l, t, r, b] = OVERLAYS[0];
        let x = (((l + r) / 2.0 * cols as f64) as usize).min(cols - 1);
        let y = (((t + b) / 2.0 * rows as f64) as usize).min(rows - 1);
        (x, y)
    }

    #[test]
    fn candidates_need_area_and_side() {
        let mut mask = Mask::new(40, 40, false);
        // A big blob: kept.
        for y in 10..20 {
            for x in 10..20 {
                mask.data[y * 40 + x] = true;
            }
        }
        // A lone pixel: grown to 3x3, under MIN_AREA.
        mask.data[5 * 40 + 30] = true;
        let comps = candidates(&mask);
        assert_eq!(comps.len(), 1);
        assert_eq!((comps[0].w, comps[0].h), (14, 14));
    }

    #[test]
    fn plane_mode_places_on_the_ground() {
        // Camera behind the origin, looking forward: things land on the ground in front.
        let fit = fit_at([0.0, -3.0, 1.0], [0.0, 0.0, 0.0]);
        let (_origin, _dir) = fit.ray([0.5, 0.5], 16.0 / 9.0);
        // Check what center_uv gives for the patch
        let mut gray_for_patch = Gray::new(64, 36, 128);
        for y in 15..21 {
            for x in 29..35 {
                gray_for_patch.data[y * 64 + x] = 250;
            }
        }
        let comps = candidates(&diff_mask(&gray_for_patch, &Gray::new(64, 36, 128)));
        if !comps.is_empty() {
            let uv = center_uv(&comps[0], 64, 36);
            let (_o2, _d2) = fit.ray(uv, 16.0 / 9.0);
        }
        let cam = camera(Some(fit), 1);
        let mut gray = Gray::new(64, 36, 128);
        for y in 15..21 {
            for x in 29..35 {
                gray.data[y * 64 + x] = 250;
            }
        }
        let reference = Gray::new(64, 36, 128);
        let found = detect(&gray, &reference, &cam, &[], MappingMode::Plane);
        assert_eq!(found.len(), 1);
        let at = found[0].at;
        assert!(at[0].abs() < 80.0 && at[1].abs() < 80.0 && at[2].abs() < 2.0);
        assert!(!found[0].exact);
        assert!(found[0].confidence > 0.5);
    }

    #[test]
    fn survey_mode_drops_off_plate_points() {
        // Looking away from the robot: the centre ray meets the ground far beyond the plate's edges.
        let fit = fit_at([20.0, 0.0, 1.7], [30.0, 20.0, 0.0]);
        let mut cam = camera(Some(fit), 1);
        cam.survey = Some(Survey::camera_1());
        let mut gray = Gray::new(64, 36, 128);
        for y in 15..21 {
            for x in 29..35 {
                gray.data[y * 64 + x] = 250;
            }
        }
        let reference = Gray::new(64, 36, 128);
        assert!(detect(&gray, &reference, &cam, &[], MappingMode::Survey).is_empty());
    }

    #[test]
    fn triangulation_needs_two_cameras_and_crossing_rays() {
        // Camera 1 looks down at a spot; camera 2 from elsewhere. Both calibrated: the crossing gives a place.
        let fit1 = fit_at([0.0, -3.0, 4.0], [0.5, 0.0, 0.0]);
        let cam1 = camera(Some(fit1), 1);
        let fit2 = fit_at([3.0, -1.0, 4.0], [0.5, 0.0, 0.0]);
        let cam2 = camera(Some(fit2), 2);
        let mut gray = Gray::new(64, 36, 128);
        for y in 15..21 {
            for x in 29..35 {
                gray.data[y * 64 + x] = 250;
            }
        }
        let reference = Gray::new(64, 36, 128);
        // One camera alone: nothing placed.
        assert!(detect(&gray, &reference, &cam1, &[], MappingMode::Triangulation).is_empty());
        // A second camera without a fit: still nothing.
        let blank = camera(None, 2);
        assert!(detect(&gray, &reference, &cam1, &[&blank], MappingMode::Triangulation).is_empty());
        // Two calibrated cameras: something placed, marked exact.
        let found = detect(&gray, &reference, &cam1, &[&cam2], MappingMode::Triangulation);
        assert_eq!(found.len(), 1);
        assert!(found[0].exact);
    }

    #[test]
    fn tracking_keeps_ids_when_regions_move_a_little() {
        let before = vec![Found { id: 7, bbox: [10, 10, 30, 30], at: [0.0, 0.0, 0.0], exact: false, confidence: 0.5 }];
        let mut now =
            vec![Found { id: 99, bbox: [16, 14, 32, 32], at: [0.0, 0.0, 0.0], exact: false, confidence: 0.5 }];
        track(&before, &mut now);
        assert_eq!(now[0].id, 7);

        let mut far =
            vec![Found { id: 98, bbox: [400, 300, 420, 320], at: [0.0, 0.0, 0.0], exact: false, confidence: 0.5 }];
        track(&before, &mut far);
        assert_eq!(far[0].id, 98);
    }

    #[test]
    fn uncalibrated_camera_finds_nothing() {
        let cam = camera(None, 1);
        let mut gray = Gray::new(64, 36, 128);
        for y in 0..36 {
            for x in 0..64 {
                gray.data[y * 64 + x] = if (x + y) % 2 == 0 { 250 } else { 0 };
            }
        }
        let reference = Gray::new(64, 36, 128);
        for mode in [MappingMode::Plane, MappingMode::Survey, MappingMode::Triangulation] {
            assert!(detect(&gray, &reference, &cam, &[], mode).is_empty());
        }
    }

    #[test]
    fn on_plate_accepts_inside_and_rejects_outside() {
        let survey = Survey::camera_1();
        // A point at the plate's middle: inside.
        let mid_x = (survey.x_far + survey.x_near) / 2.0;
        let mid_y = (survey.y_left + survey.y_right) / 2.0;
        let (s, c) = survey.turn.sin_cos();
        let p = V3::new(c * mid_x - s * mid_y, s * mid_x + c * mid_y, survey.z);
        assert!(on_plate(p, &survey));
        // Far outside: rejected.
        assert!(!on_plate(V3::new(50.0, 0.0, 0.0), &survey));
    }
}
