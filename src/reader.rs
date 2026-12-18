//! Turns captured frames of the number table into an accepted robot pose.
//!
//! Three filters keep bad reads out: the cell layout rules in [`crate::digits`], "same new value on two scans in a
//! row" per cell ([`CellState`]), and a speed gate that ignores jumps the real robot cannot make ([`SpeedGate`]).
use crate::common::{AXES, Pose, axis_delta, wrap180};
use crate::digits::{self, DigitBank};
use crate::imgproc::{Gray, Image, Mask, otsu_mask};
use serde::{Deserialize, Serialize};

const GATE_POS: (f64, f64) = (1.5, 10.0); // inches, inches / second
const GATE_ANG: (f64, f64) = (6.0, 80.0); // degrees, degrees / second
const GATE_CONFIRM: u32 = 3;
/// Fraction of changed pixels that makes a cell worth re-reading.
const CHANGED_FRACTION: f64 = 0.012;
const FORCE_REREAD_S: f64 = 3.0;
const MAX_FAILS: u32 = 4;
/// A number that is still not confirmed after this long (s) is shown as doubtful.
const DOUBT_AFTER: f64 = 1.5;
/// Two readings in a row this close (inches, degrees) can be a number that is changing.
const NEAR: (f64, f64) = (2.5, 8.0);

/// Rectangle in frame pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Region {
    pub left: i32,
    pub top: i32,
    pub width: u32,
    pub height: u32,
}

/// One captured picture, BGRA, tightly packed.
#[derive(Clone)]
pub struct Frame {
    pub w: usize,
    pub h: usize,
    pub bgra: Vec<u8>,
}

impl Frame {
    pub fn pixel(&self, x: usize, y: usize) -> [u8; 3] {
        let i = (y * self.w + x) * 4;
        [self.bgra[i + 2], self.bgra[i + 1], self.bgra[i]]
    }

    /// The part of `r` that lies inside the frame, as RGB.
    pub fn crop(&self, r: &Region) -> Option<Image<[u8; 3]>> {
        let x0 = r.left.max(0) as usize;
        let y0 = r.top.max(0) as usize;
        let x1 = (r.left as i64 + r.width as i64).clamp(0, self.w as i64) as usize;
        let y1 = (r.top as i64 + r.height as i64).clamp(0, self.h as i64) as usize;
        (x1 > x0 && y1 > y0).then(|| Image::from_fn(x1 - x0, y1 - y0, |x, y| self.pixel(x0 + x, y0 + y)))
    }
}

pub fn to_gray(img: &Image<[u8; 3]>) -> Gray {
    img.map(|[r, g, b]| (r as f32 * 0.299 + g as f32 * 0.587 + b as f32 * 0.114).round() as u8)
}

/// Table region to its six cells: X Y Z / Xa Ya Za.
pub fn split_cells(g: &Gray) -> [Gray; 6] {
    std::array::from_fn(|i| {
        let (r, c) = (i / 3, i % 3);
        let (x0, x1, y0, y1) = (c * g.w / 3, (c + 1) * g.w / 3, r * g.h / 2, (r + 1) * g.h / 2);
        let (px, py) = (((x1 - x0) as f64 * 0.02) as usize, ((y1 - y0) as f64 * 0.08) as usize);
        g.crop(x0 + px, y0 + py, x1 - px, y1 - py)
    })
}

/// Status banner colour: amber means moving (`true`), green means idle (`false`).
pub fn classify_banner(img: &Image<[u8; 3]>) -> Option<bool> {
    match banner_hue(img)? {
        h if (72.0..=190.0).contains(&h) => Some(false),
        h if (10.0..72.0).contains(&h) => Some(true),
        _ => None,
    }
}

/// What the status banner shows when it is neither idle nor moving.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OtherState {
    /// Blue.
    Locked,
    /// Red.
    PowerOff,
    /// Strongly coloured, but in no colour known here.
    Unknown,
}

impl OtherState {
    /// From the banner's hue (degrees); `None` for idle and moving, see [`classify_banner`].
    pub fn of(hue: f64) -> Option<Self> {
        match hue {
            h if (10.0..=190.0).contains(&h) => None,
            h if !(10.0..340.0).contains(&h) => Some(Self::PowerOff),
            h if h <= 260.0 => Some(Self::Locked),
            _ => Some(Self::Unknown),
        }
    }

    /// After "the robot is".
    pub fn words(self) -> &'static str {
        match self {
            Self::Locked => "locked",
            Self::PowerOff => "powered off",
            Self::Unknown => "in another state",
        }
    }

    /// Why the robot cannot be moved in this state, if it cannot.
    pub fn blocks(self) -> Option<&'static str> {
        match self {
            Self::Locked => Some("The robot is locked (its panel's banner is blue)."),
            Self::PowerOff => Some("The robot's power is off (its panel's banner is red)."),
            Self::Unknown => None,
        }
    }

    pub fn detail(self) -> &'static str {
        match self {
            Self::Locked => "The panel's banner is blue: the robot is locked",
            Self::PowerOff => "The panel's banner is red: the robot's power is off",
            Self::Unknown => "The panel's banner is not in a colour the app knows",
        }
    }
}

/// The banner's colour as a hue (degrees), if it is strongly coloured at all.
pub fn banner_hue(img: &Image<[u8; 3]>) -> Option<f64> {
    let mut hues: Vec<f64> = img
        .data
        .iter()
        .filter_map(|&[r, g, b]| {
            let (r, g, b) = (r as f64, g as f64, b as f64);
            let (max, min) = (r.max(g).max(b), r.min(g).min(b));
            let d = max - min;
            if max <= 90.0 || d / max * 255.0 <= 90.0 {
                return None;
            }
            let h = if max == r {
                (g - b) / d
            } else if max == g {
                2.0 + (b - r) / d
            } else {
                4.0 + (r - g) / d
            };
            Some((h * 60.0).rem_euclid(360.0))
        })
        .collect();
    if (hues.len() as f64) < 0.12 * img.data.len() as f64 || hues.is_empty() {
        return None;
    }
    hues.sort_by(f64::total_cmp);
    Some(hues[hues.len() / 2])
}

#[derive(Default, Clone)]
pub struct CellState {
    seen: Option<Mask>,
    value: Option<f64>,
    candidate: Option<f64>,
    fails: u32,
    last_read: f64,
    /// Since when a reading has waited to be confirmed.
    unconfirmed_since: Option<f64>,
    pub text: String,
}

impl CellState {
    /// No number, numbers that keep failing, or readings that do not settle on one value.
    pub fn doubtful(&self, now: f64) -> bool {
        self.value.is_none() || self.fails >= 2 || self.unconfirmed_since.is_some_and(|t| now - t > DOUBT_AFTER)
    }

    /// Feed one picture of cell `i`. Digits are only read when the picture changed or something is unconfirmed.
    pub fn update(&mut self, i: usize, gray: &Gray, now: f64, bank: &mut DigitBank, self_learn: bool) {
        let mask = otsu_mask(gray);
        let changed = self.seen.as_ref().is_none_or(|s| {
            (s.w, s.h) != (mask.w, mask.h)
                || s.data.iter().zip(&mask.data).filter(|(a, b)| a != b).count() as f64
                    > CHANGED_FRACTION * mask.data.len() as f64
        });
        if changed {
            self.seen = Some(mask);
        }
        if !changed && self.value.is_some() && self.candidate.is_none() && now - self.last_read <= FORCE_REREAD_S {
            return;
        }
        self.last_read = now;
        let Some(r) = digits::read_cell(gray, i / 3, bank) else {
            self.fails += 1;
            if self.fails >= MAX_FAILS {
                (self.value, self.candidate) = (None, None);
            }
            return;
        };
        self.fails = 0;
        let mut v = r.value;
        if r.sign_missing {
            // Pick the sign nearest the last value, if one is plausible.
            let Some(last) = self.value else { return };
            let off = |c: f64| axis_delta(i, last, c).abs();
            v = if off(v) <= off(-v) { v } else { -v };
            if off(v) > if i < 3 { NEAR.0 } else { NEAR.1 } {
                return;
            }
        }
        self.text = r.text.clone();
        if self.accept(i, v) && self_learn {
            bank.learn_from(&r);
        }
    }

    /// Take in a reading. True if it confirmed a new value.
    fn accept(&mut self, i: usize, v: f64) -> bool {
        let same = |a: Option<f64>| a.is_some_and(|a| (a - v).abs() < 1e-6);
        let near = if i < 3 { NEAR.0 } else { NEAR.1 };
        if same(self.value) {
            self.candidate = None;
        } else if same(self.candidate) {
            (self.value, self.candidate, self.unconfirmed_since) = (Some(v), None, None);
            return true;
        } else if self.value.is_none() && self.candidate.is_some_and(|c| axis_delta(i, c, v).abs() <= near) {
            // Lost while the robot moves: no number would come twice until it stops.
            (self.value, self.candidate) = (Some(v), None);
        } else {
            self.candidate = Some(v);
            self.unconfirmed_since.get_or_insert(self.last_read);
            return false;
        }
        self.unconfirmed_since = None;
        false
    }
}

/// Accepts a pose unless it jumped further than the robot could have moved; a jump seen several times is believed.
#[derive(Default)]
pub struct SpeedGate {
    accepted: Option<(Pose, f64)>,
    candidate: Option<(Pose, u32)>,
    pub rejected: u32,
}

fn pose_distance(a: &Pose, b: &Pose) -> (f64, f64) {
    let pos = (0..3).map(|i| (a[i] - b[i]).abs()).fold(0.0, f64::max);
    let ang = (3..6).map(|i| wrap180(a[i] - b[i]).abs()).fold(0.0, f64::max);
    (pos, ang)
}

impl SpeedGate {
    pub fn offer(&mut self, pose: Pose, now: f64) -> bool {
        if let Some((old, t)) = &self.accepted {
            let dt = (now - t).max(0.0);
            let (dp, da) = pose_distance(&pose, old);
            if dp > GATE_POS.0 + GATE_POS.1 * dt || da > GATE_ANG.0 + GATE_ANG.1 * dt {
                let seen = match &self.candidate {
                    Some((c, n))
                        if {
                            let (p, a) = pose_distance(&pose, c);
                            p < 0.35 && a < 2.5
                        } =>
                    {
                        n + 1
                    }
                    _ => 1,
                };
                if seen < GATE_CONFIRM {
                    self.candidate = Some((pose, seen));
                    self.rejected += 1;
                    return false;
                }
            }
        }
        self.candidate = None;
        if self.accepted.as_ref().is_none_or(|(old, _)| *old != pose) {
            self.accepted = Some((pose, now));
        }
        true
    }
}

/// What the rest of the app knows about the robot.
#[derive(Clone, Debug, Default)]
pub struct Observation {
    pub pose: Option<Pose>,
    /// Goes up every time the pose changes.
    pub seq: u64,
    pub t_change: f64,
    /// Last time the whole table was readable.
    pub t_read: f64,
    /// Status banner: moving, idle, or unknown.
    pub busy: Option<bool>,
    /// The banner is strongly coloured, but neither as idle nor as moving. See also [`Observation::other_state`].
    pub banner_other: Option<OtherState>,
    pub has_banner: bool,
    pub last_moving: f64,
    /// Step size shown on the panel and when it was seen.
    pub step: Option<(usize, f64)>,
    pub raw: String,
    /// Axes whose number the reader is not sure of.
    pub doubtful: [bool; 6],
    /// Poses held back because they jumped further than the robot can move, and when the last one was.
    pub held: u32,
    pub held_at: f64,
    /// When the last new picture of the stream was read, and which numbers it had none for.
    pub t_frame: f64,
    pub unread: [bool; 6],
}

impl Observation {
    pub fn set_pose(&mut self, pose: Pose, now: f64) {
        if self.pose != Some(pose) {
            self.pose = Some(pose);
            self.seq += 1;
            self.t_change = now;
        }
        self.t_read = now;
    }

    pub fn fresh(&self, now: f64) -> bool {
        self.pose.is_some() && now - self.t_read < 3.0
    }

    /// Locked, powered off or some other state, if the banner shows it now. Locked and powered off count without the
    /// numbers too, which the panel may not show then.
    pub fn other_state(&self, now: f64) -> Option<OtherState> {
        let recent = now - self.t_frame < 3.0;
        self.banner_other.filter(|o| self.fresh(now) || recent && *o != OtherState::Unknown)
    }

    /// Why the numbers are not read now, in a few words: no new picture, numbers that cannot be read, or ones held
    /// back as jumps.
    pub fn why_lost(&self, now: f64) -> String {
        let unread: Vec<&str> = (0..6).filter(|&i| self.unread[i]).map(|i| AXES[i]).collect();
        if now - self.t_frame > 1.5 {
            format!("no new picture of the stream for {:.0} s", now - self.t_frame)
        } else if !unread.is_empty() {
            format!("{} cannot be read in the picture", unread.join(", "))
        } else if now - self.held_at < 2.0 {
            "the numbers jumped further than the robot can move, so they are held back until they settle".into()
        } else {
            "the numbers were not read".into()
        }
    }
}

/// Reads successive frames. Owns the per-cell state and the speed gate.
#[derive(Default)]
pub struct TableReader {
    cells: [CellState; 6],
    gate: SpeedGate,
    regions: Option<Region>,
}

impl TableReader {
    pub fn scan(
        &mut self,
        frame: &Frame,
        table: &Region,
        banner: Option<&Region>,
        now: f64,
        bank: &mut DigitBank,
        self_learn: bool,
        obs: &mut Observation,
    ) {
        if self.regions != Some(*table) {
            *self = Self { regions: Some(*table), ..Default::default() };
        }
        obs.t_frame = now;
        obs.has_banner = banner.is_some();
        let hue = banner.and_then(|b| frame.crop(b)).and_then(|img| banner_hue(&img));
        obs.busy = banner.and_then(|b| frame.crop(b)).and_then(|img| classify_banner(&img));
        obs.banner_other = hue.and_then(OtherState::of);
        if obs.busy == Some(true) {
            obs.last_moving = now;
        }
        let Some(img) = frame.crop(table) else { return };
        for (i, cell) in split_cells(&to_gray(&img)).iter().enumerate() {
            self.cells[i].update(i, cell, now, bank, self_learn);
        }
        obs.raw = self.cells.each_ref().map(|c| c.text.as_str()).join(" | ");
        obs.doubtful = self.cells.each_ref().map(|c| c.doubtful(now));
        obs.unread = self.cells.each_ref().map(|c| c.value.is_none());
        let values: Vec<f64> = self.cells.iter().filter_map(|c| c.value).collect();
        if let Ok(pose) = Pose::try_from(values) {
            if self.gate.offer(pose, now) {
                obs.set_pose(pose, now);
            } else {
                obs.held += 1;
                obs.held_at = now;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gate_rejects_impossible_jumps_until_confirmed() {
        let mut g = SpeedGate::default();
        let a = [10.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let b = [40.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!(g.offer(a, 0.0));
        assert!(!g.offer(b, 0.1));
        assert!(g.offer(a, 0.2), "going back to the old value is always fine");
        assert!(!g.offer(b, 0.3));
        assert!(!g.offer(b, 0.4));
        assert!(g.offer(b, 0.5), "third identical reading is believed");
    }

    #[test]
    fn gate_takes_the_short_way_round_for_angles() {
        let mut g = SpeedGate::default();
        assert!(g.offer([0.0, 0.0, 0.0, 179.0, 0.0, 0.0], 0.0));
        assert!(g.offer([0.0, 0.0, 0.0, -179.0, 0.0, 0.0], 0.1));
    }

    #[test]
    fn banner_colours() {
        let solid = |c| Image::new(20, 8, c);
        assert_eq!(classify_banner(&solid([240, 160, 32])), Some(true));
        assert_eq!(classify_banner(&solid([60, 190, 100])), Some(false));
        assert_eq!(classify_banner(&solid([40, 42, 45])), None);
        // The others are neither idle nor moving.
        let other = |c| {
            let img = solid(c);
            assert_eq!(classify_banner(&img), None, "{c:?}");
            banner_hue(&img).and_then(OtherState::of)
        };
        for red in [[210, 40, 40], [237, 66, 69], [231, 76, 60]] {
            assert_eq!(other(red), Some(OtherState::PowerOff), "{red:?}");
        }
        for blue in [[52, 152, 219], [40, 90, 220], [88, 101, 242]] {
            assert_eq!(other(blue), Some(OtherState::Locked), "{blue:?}");
        }
        assert_eq!(other([200, 40, 200]), Some(OtherState::Unknown));
        assert_eq!(other([40, 42, 45]), None);
        for known in [[240, 160, 32], [60, 190, 100]] {
            assert_eq!(banner_hue(&solid(known)).and_then(OtherState::of), None);
        }
    }

    #[test]
    fn locked_and_powered_off_show_without_the_numbers() {
        let mut obs = Observation { t_frame: 10.0, banner_other: Some(OtherState::PowerOff), ..Default::default() };
        assert_eq!(obs.other_state(11.0), Some(OtherState::PowerOff));
        assert_eq!(obs.other_state(14.0), None, "the picture is old");
        obs.banner_other = Some(OtherState::Unknown);
        assert_eq!(obs.other_state(11.0), None, "any colour may be something else in front of the panel");
        obs.set_pose([0.0; 6], 10.0);
        assert_eq!(obs.other_state(11.0), Some(OtherState::Unknown));
    }

    #[test]
    fn reads_a_captured_table_after_two_scans() {
        let img = image::open(concat!(env!("CARGO_MANIFEST_DIR"), "/tests/fixtures/region.png")).unwrap().to_rgb8();
        let (w, h) = (img.width() as usize, img.height() as usize);
        let frame = Frame { w, h, bgra: img.pixels().flat_map(|p| [p[2], p[1], p[0], 255]).collect() };
        let table = Region { left: 0, top: 0, width: w as u32, height: h as u32 };
        let (mut reader, mut bank, mut obs) = (TableReader::default(), DigitBank::open(None), Observation::default());
        reader.scan(&frame, &table, None, 0.0, &mut bank, false, &mut obs);
        assert_eq!(obs.pose, None, "one scan is not enough");
        reader.scan(&frame, &table, None, 0.1, &mut bank, false, &mut obs);
        assert_eq!(obs.pose, Some([80.7, 27.0, -29.3, -158.0, -29.0, 64.0]));
        // Why it is lost, when it is.
        assert!(obs.why_lost(5.0).starts_with("no new picture of the stream for 5 s"), "{}", obs.why_lost(5.0));
        obs.unread[1] = true;
        assert!(obs.why_lost(0.5).starts_with("Y cannot be read"), "{}", obs.why_lost(0.5));
        obs.unread[1] = false;
        obs.held_at = 0.4;
        assert!(obs.why_lost(0.5).contains("held back"));
    }

    #[test]
    fn a_number_that_does_not_settle_is_doubtful() {
        let mut c = CellState::default();
        assert!(c.doubtful(0.0), "nothing read yet");
        c.last_read = 0.0;
        c.accept(0, 10.0);
        c.accept(0, 10.0);
        assert!(!c.doubtful(0.1));
        // A misread that flickers between two numbers is never confirmed.
        for (i, v) in [18.0, 19.0, 18.5, 19.5].into_iter().enumerate() {
            c.last_read = 0.5 * (i + 1) as f64;
            c.accept(0, v);
        }
        assert_eq!(c.value, Some(10.0));
        assert!(c.doubtful(2.2));
        c.accept(0, 10.0);
        assert!(!c.doubtful(2.3), "back to the confirmed number");
    }

    #[test]
    fn a_number_lost_during_a_turn_comes_back_before_it_ends() {
        let mut c = CellState::default();
        c.accept(5, 20.0);
        assert_eq!(c.value, None, "one reading is not enough");
        c.accept(5, 90.0);
        assert_eq!(c.value, None, "nor are two that have nothing to do with each other");
        c.accept(5, 94.0);
        assert_eq!(c.value, Some(94.0));
        // From then on a new number has to come twice again.
        c.accept(5, 98.0);
        assert_eq!(c.value, Some(94.0));
        c.accept(5, 98.0);
        assert_eq!(c.value, Some(98.0));
    }
}
