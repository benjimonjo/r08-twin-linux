//! Reads the `+65.3` / `+170` style numbers off the stream without a general OCR engine.
//!
//! The overlay always uses one font, so a small template matcher trained on that font is fast and reliable:
//! [`segment`] splits a cell into glyphs, [`DigitBank`] names the digits, and [`read_cell`] only accepts text that
//! fits the table (row 0: sign, digits, one decimal; row 1: sign, whole degrees).
use crate::imgproc::*;
use ab_glyph::{Font, FontVec, ScaleFont};
use anyhow::{Context, Result, bail};
use std::io::{Cursor, Read, Write};
use std::path::{Path, PathBuf};

const GW: usize = 16;
const GH: usize = 24;
/// Text must be at least this much brighter than the cell background.
const MIN_CONTRAST: f32 = 55.0;
const ACCEPT_SCORE: f32 = 0.45;
const POS_MAX: f64 = 150.0;
const ANG_MAX: f64 = 360.0;
/// Learned samples kept per digit.
const LEARN_CAP: usize = 40;
/// Real samples win ties against rendered ones.
const LEARNED_BONUS: f32 = 0.03;

#[derive(Clone, Debug, PartialEq)]
pub struct Features {
    /// Unit vector of `GW * GH` values.
    pub v: Vec<f32>,
    /// Width / height of the glyph.
    pub aspect: f32,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Glyph {
    Plus,
    Minus,
    Dot,
    Digit(Option<Features>),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Match {
    pub digit: u8,
    pub score: f32,
    /// Lead over the second-best digit.
    pub margin: f32,
}

#[derive(Clone, Debug)]
pub struct Reading {
    pub value: f64,
    pub text: String,
    /// The sign glyph was lost, so `value` is a magnitude.
    pub sign_missing: bool,
    pub score: f32,
    digits: Vec<(Features, Match)>,
}

fn glyph_features(gn: &GrayF, core: &Mask) -> Option<Features> {
    let grown = dilate3(core);
    let keep = |x, y| grown.at(x, y) && gn.at(x, y) > 0.15;
    let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0, 0);
    for y in 0..gn.h {
        for x in (0..gn.w).filter(|&x| keep(x, y)) {
            (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
        }
    }
    if x0 == usize::MAX || y1 == y0 {
        return None;
    }
    let (w, h) = (x1 - x0 + 1, y1 - y0 + 1);
    let crop = Image::from_fn(w, h, |x, y| if keep(x0 + x, y0 + y) { gn.at(x0 + x, y0 + y) } else { 0.0 });
    let mut v = gaussian_blur(&resize_area(&crop, GW, GH), 3, 0.8).data;
    let mean = v.iter().sum::<f32>() / v.len() as f32;
    v.iter_mut().for_each(|a| *a -= mean);
    let norm = v.iter().map(|a| a * a).sum::<f32>().sqrt();
    if norm < 1e-6 {
        return None;
    }
    v.iter_mut().for_each(|a| *a /= norm);
    Some(Features { v, aspect: w as f32 / h as f32 })
}

// ------------------------------------------------------------------ template bank

struct Template {
    digit: u8,
    f: Features,
}

pub struct DigitBank {
    path: Option<PathBuf>,
    seeds: Vec<Template>,
    learned: Vec<Template>,
    dirty: bool,
}

impl DigitBank {
    /// Templates rendered from fonts plus whatever was learned earlier in `path` (same `.npz` as the Python app).
    pub fn open(path: Option<PathBuf>) -> Self {
        let learned = path.as_deref().and_then(|p| load_npz(p).ok()).unwrap_or_default();
        Self { path, seeds: render_seeds(), learned, dirty: false }
    }

    /// Add samples from another bank file. Returns how many were read.
    pub fn import(&mut self, path: &Path) -> Result<usize> {
        let samples = load_npz(path)?;
        let n = samples.len();
        self.learned.extend(samples);
        self.dirty = true;
        Ok(n)
    }

    pub fn learned_counts(&self) -> [usize; 10] {
        let mut c = [0; 10];
        self.learned.iter().for_each(|t| c[t.digit as usize] += 1);
        c
    }

    pub fn classify(&self, f: &Features) -> Match {
        let mut best = [-9.0f32; 10];
        let all = self.seeds.iter().map(|t| (t, 0.0)).chain(self.learned.iter().map(|t| (t, LEARNED_BONUS)));
        for (t, bonus) in all {
            let score = dot(&t.f.v, &f.v) - 0.4 * (t.f.aspect - f.aspect).abs() + bonus;
            best[t.digit as usize] = best[t.digit as usize].max(score);
        }
        let digit = (0..10).max_by(|&a, &b| best[a].total_cmp(&best[b])).unwrap();
        let second = (0..10).filter(|&d| d != digit).map(|d| best[d]).fold(f32::MIN, f32::max);
        Match { digit: digit as u8, score: best[digit], margin: best[digit] - second }
    }

    fn learn(&mut self, digit: u8, f: &Features, force: bool) -> bool {
        let same = || self.learned.iter().filter(|t| t.digit == digit);
        if !force && same().any(|t| dot(&t.f.v, &f.v) > 0.985) {
            return false; // already covered
        }
        if same().count() >= LEARN_CAP {
            let oldest = self.learned.iter().position(|t| t.digit == digit).unwrap();
            self.learned.remove(oldest);
        }
        self.learned.push(Template { digit, f: f.clone() });
        self.dirty = true;
        true
    }

    /// Learn from a cell that was read with high confidence.
    pub fn learn_from(&mut self, r: &Reading) {
        for (f, m) in &r.digits {
            if m.score >= 0.92 && m.margin >= 0.15 {
                self.learn(m.digit, f, false);
            }
        }
    }

    /// Learn from a cell whose true text the user typed, e.g. `+65.3`. Returns the number of samples added.
    pub fn teach(&mut self, cell: &Gray, truth: &str) -> Result<usize> {
        let glyphs = segment(cell).context("no text found in the cell")?;
        let truth = truth.trim().replace('−', "-").replace(' ', "");
        let fits = glyphs.len() == truth.chars().count()
            && glyphs.iter().zip(truth.chars()).all(|(g, ch)| match g {
                Glyph::Plus => ch == '+',
                Glyph::Minus => ch == '-',
                Glyph::Dot => ch == '.',
                Glyph::Digit(_) => ch.is_ascii_digit(),
            });
        if !fits {
            bail!("found {} but you typed {truth}", describe(&glyphs));
        }
        let mut n = 0;
        for (g, ch) in glyphs.iter().zip(truth.chars()) {
            if let Glyph::Digit(Some(f)) = g {
                self.learn(ch as u8 - b'0', f, true);
                n += 1;
            }
        }
        Ok(n)
    }

    pub fn save(&mut self) -> Result<()> {
        if let (true, Some(path)) = (self.dirty, &self.path) {
            let tmp = path.with_extension("npz.tmp");
            std::fs::write(&tmp, to_npz(&self.learned)?)?;
            std::fs::rename(&tmp, path)?;
            self.dirty = false;
        }
        Ok(())
    }
}

fn dot(a: &[f32], b: &[f32]) -> f32 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Digits drawn from whatever common sans fonts are installed. Only used until real samples are learned.
fn render_seeds() -> Vec<Template> {
    const FONTS: [&str; 7] = [
        "/usr/share/fonts/TTF/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/DejaVuSans.ttf",
        "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf",
        "/usr/share/fonts/liberation/LiberationSans-Regular.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        "/usr/share/fonts/liberation-sans/LiberationSans-Regular.ttf",
    ];
    let load = |p: &str| FontVec::try_from_vec(std::fs::read(p).ok()?).ok();
    let mut fonts: Vec<FontVec> = FONTS.iter().filter_map(|p| load(p)).collect();
    if fonts.is_empty() {
        // An AppImage brings its own copy of DejaVu Sans, for systems that have neither font.
        let bundled = std::env::var_os("APPDIR").map(|d| format!("{}{}", d.to_string_lossy(), FONTS[1]));
        fonts.extend(bundled.and_then(|p| load(&p)));
    }
    if fonts.is_empty() {
        // Windows and macOS have Arial, which is drawn like Liberation Sans.
        let windows = std::env::var("WINDIR").unwrap_or_else(|_| r"C:\Windows".into());
        let others = [
            format!(r"{windows}\Fonts\arial.ttf"),
            format!(r"{windows}\Fonts\segoeui.ttf"),
            "/System/Library/Fonts/Supplemental/Arial.ttf".into(),
            "/Library/Fonts/Arial.ttf".into(),
        ];
        fonts.extend(others.iter().filter_map(|p| load(p)));
    }
    if fonts.is_empty() {
        // The GUI toolkit always ships Hack, a relative of DejaVu Sans Mono.
        let defs = eframe::egui::FontDefinitions::default();
        fonts.extend(defs.font_data.get("Hack").and_then(|d| FontVec::try_from_vec((*d.font).as_ref().to_vec()).ok()));
    }
    let mut out = Vec::new();
    for font in &fonts {
        for size in [32usize, 52] {
            for digit in 0..10u8 {
                let sharp = render_digit(font, digit, size);
                for img in [sharp.clone(), gaussian_blur(&sharp, 11, 1.3)] {
                    let max = img.data.iter().copied().fold(0.0, f32::max);
                    if max < 0.2 {
                        continue;
                    }
                    let img = img.map(|v| v / max);
                    if let Some(f) = glyph_features(&img, &img.map(|v| v > 0.5)) {
                        out.push(Template { digit, f });
                    }
                }
            }
        }
    }
    out
}

fn render_digit(font: &FontVec, digit: u8, size: usize) -> GrayF {
    let mut img = Image::new(size * 2, size * 2, 0.0f32);
    let scale = font.pt_to_px_scale(size as f32 * 0.75).unwrap_or((size as f32).into());
    let ascent = font.as_scaled(scale).ascent();
    let at = ab_glyph::point(size as f32 / 2.0, size as f32 / 4.0 + ascent);
    let glyph = font.glyph_id((b'0' + digit) as char).with_scale_and_position(scale, at);
    if let Some(o) = font.outline_glyph(glyph) {
        let b = o.px_bounds();
        o.draw(|x, y, c| {
            let (x, y) = (x as i64 + b.min.x as i64, y as i64 + b.min.y as i64);
            if (0..img.w as i64).contains(&x) && (0..img.h as i64).contains(&y) {
                img.data[y as usize * img.w + x as usize] = c.min(1.0);
            }
        });
    }
    img
}

// ------------------------------------------------------------------ .npz files: v (n, 384) f4, a (n) f4, l (n) i8

fn load_npz(path: &Path) -> Result<Vec<Template>> {
    let mut zip = zip::ZipArchive::new(std::fs::File::open(path)?)?;
    let mut array = |name: &str, descr: &str| -> Result<Vec<u8>> {
        let mut raw = Vec::new();
        zip.by_name(&format!("{name}.npy"))?.read_to_end(&mut raw)?;
        if raw.len() < 12 || &raw[..6] != b"\x93NUMPY" {
            bail!("{name} is not a numpy array");
        }
        let (start, len) = match raw[6] {
            1 => (10, u16::from_le_bytes([raw[8], raw[9]]) as usize),
            _ => (12, u32::from_le_bytes([raw[8], raw[9], raw[10], raw[11]]) as usize),
        };
        let header = String::from_utf8_lossy(raw.get(start..start + len).context("truncated numpy header")?);
        if !header.contains(descr) || header.contains("'fortran_order': True") {
            bail!("{name} has an unexpected numpy layout");
        }
        Ok(raw[start + len..].to_vec())
    };
    let floats = |b: Vec<u8>| b.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect::<Vec<_>>();
    let v = floats(array("v", "<f4")?);
    let a = floats(array("a", "<f4")?);
    let l: Vec<i64> = array("l", "<i8")?.chunks_exact(8).map(|c| i64::from_le_bytes(c.try_into().unwrap())).collect();
    if a.len() != l.len() || v.len() != l.len() * GW * GH || l.iter().any(|d| !(0..10).contains(d)) {
        bail!("digit bank arrays do not fit together");
    }
    Ok(v.chunks_exact(GW * GH)
        .zip(a)
        .zip(l)
        .map(|((v, aspect), d)| Template { digit: d as u8, f: Features { v: v.to_vec(), aspect } })
        .collect())
}

fn to_npz(t: &[Template]) -> Result<Vec<u8>> {
    let mut zip = zip::ZipWriter::new(Cursor::new(Vec::new()));
    let opts = zip::write::SimpleFileOptions::default().compression_method(zip::CompressionMethod::Stored);
    let mut put = |name: &str, descr: &str, shape: String, body: Vec<u8>| -> Result<()> {
        let mut header = format!("{{'descr': '{descr}', 'fortran_order': False, 'shape': {shape}, }}");
        while (10 + header.len() + 1) % 64 != 0 {
            header.push(' ');
        }
        header.push('\n');
        zip.start_file(format!("{name}.npy"), opts)?;
        zip.write_all(b"\x93NUMPY\x01\x00")?;
        zip.write_all(&(header.len() as u16).to_le_bytes())?;
        zip.write_all(header.as_bytes())?;
        zip.write_all(&body)?;
        Ok(())
    };
    let n = t.len();
    put(
        "v",
        "<f4",
        format!("({n}, {})", GW * GH),
        t.iter().flat_map(|t| &t.f.v).flat_map(|f| f.to_le_bytes()).collect(),
    )?;
    put("a", "<f4", format!("({n},)"), t.iter().flat_map(|t| t.f.aspect.to_le_bytes()).collect())?;
    put("l", "<i8", format!("({n},)"), t.iter().flat_map(|t| (t.digit as i64).to_le_bytes()).collect())?;
    Ok(zip.finish()?.into_inner())
}

// ------------------------------------------------------------------ segmentation

#[derive(Clone)]
struct Blob {
    x: usize,
    y: usize,
    w: usize,
    h: usize,
    ids: Vec<u32>,
}

/// Split a table cell into glyphs, left to right.
pub fn segment(gray: &Gray) -> Option<Vec<Glyph>> {
    if gray.h < 10 || gray.w < 24 {
        return None;
    }
    let s = if gray.h < 80 {
        3
    } else if gray.h < 140 {
        2
    } else {
        1
    };
    let g = if s > 1 { upscale_cubic(gray, s) } else { gray.clone() };
    let (lo, hi) = (percentile(&g, 50.0), percentile(&g, 99.5));
    if hi - lo < MIN_CONTRAST {
        return None;
    }
    let gn = g.map(|v| ((v as f32 - lo) / (hi - lo)).clamp(0.0, 1.0));
    let mut ink = gn.map(|v| v > 0.5);
    let (w, h) = (g.w as f32, g.h as f32);

    let lines = long_lines(&ink, ((0.6 * w) as usize).max(3), ((0.8 * h) as usize).max(3));
    for (p, line) in ink.data.iter_mut().zip(dilate3(&lines).data) {
        *p &= !line;
    }

    let (labels, comps) = connected_components(&ink);
    let min_area = (2 * s * s).max(3);
    let mut blobs: Vec<Blob> = comps
        .into_iter()
        .filter(|c| {
            let (cx, cw, ch) = (c.x as f32, c.w as f32, c.h as f32);
            // A leftover piece of the cell border must not set the glyph height.
            let at_edge = cx <= 0.05 * w || cx + cw >= 0.95 * w;
            let border = at_edge && cw <= 0.08 * w && ch > 0.4 * h;
            c.area >= min_area && cw <= 0.9 * w && ch <= 0.97 * h && !border
        })
        .map(|c| Blob { x: c.x, y: c.y, w: c.w, h: c.h, ids: vec![c.id] })
        .collect();
    let tall = blobs.iter().map(|b| b.h).max()? as f32;
    if tall < 0.2 * h {
        return None;
    }
    let big = || blobs.iter().filter(|b| b.h as f32 >= 0.6 * tall);
    let top = big().map(|b| b.y).min()? as f32;
    let bottom = big().map(|b| b.y + b.h).max()? as f32;
    blobs.retain(|b| {
        let mid = b.y as f32 + b.h as f32 / 2.0;
        (top - 0.15 * tall..=bottom + 0.15 * tall).contains(&mid)
    });
    blobs.sort_by_key(|b| b.x);

    // Re-join glyphs that video compression broke in two.
    let mut merged: Vec<Blob> = Vec::new();
    for c in blobs {
        if let Some(p) = merged.last_mut() {
            let overlap = (p.x + p.w).min(c.x + c.w) as f32 - p.x.max(c.x) as f32;
            let (y0, y1) = (p.y.min(c.y), (p.y + p.h).max(c.y + c.h));
            if overlap > 0.6 * p.w.min(c.w) as f32 && p.h.min(c.h) as f32 > 0.3 * tall && (y1 - y0) as f32 <= 1.2 * tall
            {
                let (x0, x1) = (p.x.min(c.x), (p.x + p.w).max(c.x + c.w));
                (p.x, p.y, p.w, p.h) = (x0, y0, x1 - x0, y1 - y0);
                p.ids.extend(c.ids);
                continue;
            }
        }
        merged.push(c);
    }

    let mut glyphs = Vec::new();
    for b in &merged {
        let (bw, bh) = (b.w as f32, b.h as f32);
        let rel = bh / tall;
        if rel < 0.3 {
            if bw >= 1.5 * bh && bw >= 0.2 * tall {
                glyphs.push(Glyph::Minus);
            } else if (b.y + b.h) as f32 >= bottom - 0.25 * tall && bw <= 0.4 * tall {
                glyphs.push(Glyph::Dot);
            }
        } else if is_plus(b, &labels) {
            glyphs.push(Glyph::Plus);
        } else if rel < 0.92 {
            if (0.8..=1.4).contains(&(bw / bh)) {
                glyphs.push(Glyph::Plus);
            }
        } else {
            for (x0, x1) in split_glued(b, &labels) {
                let pad = 2;
                let (xa, xb) = (b.x.saturating_sub(pad), (b.x + b.w + pad).min(g.w));
                let (ya, yb) = (b.y.saturating_sub(pad), (b.y + b.h + pad).min(g.h));
                let core = Image::from_fn(xb - xa, yb - ya, |x, y| {
                    (x0..x1).contains(&(xa + x)) && b.ids.contains(&labels.at(xa + x, ya + y))
                });
                glyphs.push(Glyph::Digit(glyph_features(&gn.crop(xa, ya, xb, yb), &core)));
            }
        }
    }
    (!glyphs.is_empty()).then_some(glyphs)
}

/// A cross: about as wide as tall, with nothing in its four corners. Height alone is not enough, because in some
/// sizes the sign is as tall as a digit.
fn is_plus(b: &Blob, labels: &Image<u32>) -> bool {
    if !(0.8..=1.4).contains(&(b.w as f32 / b.h as f32)) {
        return false;
    }
    let outer = |i: usize, n: usize| i < n / 4 || i >= n - n / 4;
    let corner_ink = (0..b.h)
        .filter(|&y| outer(y, b.h))
        .flat_map(|y| (0..b.w).filter(|&x| outer(x, b.w)).map(move |x| (x, y)))
        .filter(|&(x, y)| b.ids.contains(&labels.at(b.x + x, b.y + y)))
        .count();
    corner_ink * 20 < (b.w / 4) * (b.h / 4) * 4
}

/// Column ranges of the digits in a blob; more than one when neighbours are glued together.
fn split_glued(b: &Blob, labels: &Image<u32>) -> Vec<(usize, usize)> {
    let aspect = b.w as f32 / b.h as f32;
    if aspect <= 1.05 {
        return vec![(b.x, b.x + b.w)];
    }
    let n = ((aspect / 0.62).round() as usize).max(2);
    let ink = |x: usize| (b.y..b.y + b.h).filter(|&y| b.ids.contains(&labels.at(b.x + x, y))).count();
    let reach = ((0.15 * b.w as f32) as usize).max(1);
    let mut cuts = vec![b.x];
    for j in 1..n {
        // Cut at the thinnest column near the expected boundary.
        let expected = b.w * j / n;
        let (lo, hi) = (expected.saturating_sub(reach).max(1), (expected + reach).min(b.w - 1));
        cuts.push(b.x + (lo..hi).min_by_key(|&x| ink(x)).unwrap_or(expected));
    }
    cuts.push(b.x + b.w);
    cuts.windows(2).map(|w| (w[0], w[1])).collect()
}

pub fn describe(glyphs: &[Glyph]) -> String {
    glyphs
        .iter()
        .map(|g| match g {
            Glyph::Plus => '+',
            Glyph::Minus => '-',
            Glyph::Dot => '.',
            Glyph::Digit(_) => '#',
        })
        .collect()
}

// ------------------------------------------------------------------ reading

/// Read one table cell. `row` 0 holds positions (one decimal), `row` 1 angles (whole degrees).
/// Anything that does not fit that layout is `None`, and the caller keeps its last good value.
pub fn read_cell(gray: &Gray, row: usize, bank: &DigitBank) -> Option<Reading> {
    let glyphs = segment(gray)?;
    let (sign, rest) = match glyphs[0] {
        Glyph::Plus => (Some('+'), &glyphs[1..]),
        Glyph::Minus => (Some('-'), &glyphs[1..]),
        _ => (None, &glyphs[..]),
    };
    let mut text = String::new();
    let mut digits = Vec::new();
    for g in rest {
        match g {
            Glyph::Digit(f) => {
                let f = f.clone()?;
                let m = bank.classify(&f);
                text.push((b'0' + m.digit) as char);
                digits.push((f, m));
            }
            Glyph::Dot => text.push('.'),
            Glyph::Plus | Glyph::Minus => return None,
        }
    }
    let score = digits.iter().map(|(_, m)| m.score).fold(f32::INFINITY, f32::min);
    if digits.is_empty() || score < ACCEPT_SCORE {
        return None;
    }
    match text.find('.') {
        // Exactly one dot, with digits before it and exactly one after.
        Some(i) if i == 0 || i + 2 != text.len() || text.ends_with('.') => return None,
        Some(_) => {}
        None if row == 0 => {
            // The tiny dot was lost in compression; positions always have one decimal.
            if text.len() < 2 {
                return None;
            }
            text.insert(text.len() - 1, '.');
        }
        None => {}
    }
    if row == 1 && text.split('.').next().is_some_and(|whole| whole.len() > 3) {
        return None;
    }
    let magnitude: f64 = text.parse().ok()?;
    if magnitude > if row == 0 { POS_MAX } else { ANG_MAX } {
        return None;
    }
    let value = if sign == Some('-') && magnitude != 0.0 { -magnitude } else { magnitude };
    Some(Reading { value, text: format!("{}{text}", sign.unwrap_or('?')), sign_missing: sign.is_none(), score, digits })
}
