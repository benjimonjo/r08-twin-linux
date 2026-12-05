//! The few image operations the digit reader needs.
//!
//! They follow OpenCV's conventions (pixel centres, border handling, kernel sizes) so digit templates learned by
//! the Python version keep matching.

/// Single-channel image, row-major.
#[derive(Clone, Debug, PartialEq)]
pub struct Image<T> {
    pub w: usize,
    pub h: usize,
    pub data: Vec<T>,
}

pub type Gray = Image<u8>;
pub type GrayF = Image<f32>;
pub type Mask = Image<bool>;

impl<T: Copy> Image<T> {
    pub fn new(w: usize, h: usize, fill: T) -> Self {
        Self { w, h, data: vec![fill; w * h] }
    }
    pub fn from_fn(w: usize, h: usize, mut f: impl FnMut(usize, usize) -> T) -> Self {
        let mut data = Vec::with_capacity(w * h);
        for y in 0..h {
            for x in 0..w {
                data.push(f(x, y));
            }
        }
        Self { w, h, data }
    }
    #[inline]
    pub fn at(&self, x: usize, y: usize) -> T {
        self.data[y * self.w + x]
    }
    pub fn map<U>(&self, f: impl FnMut(T) -> U) -> Image<U> {
        Image { w: self.w, h: self.h, data: self.data.iter().copied().map(f).collect() }
    }
    /// Copy of the rectangle `[x0, x1) × [y0, y1)`, clipped to the image.
    pub fn crop(&self, x0: usize, y0: usize, x1: usize, y1: usize) -> Self {
        let (x1, y1) = (x1.min(self.w), y1.min(self.h));
        let (x0, y0) = (x0.min(x1), y0.min(y1));
        Self::from_fn(x1 - x0, y1 - y0, |x, y| self.at(x0 + x, y0 + y))
    }
}

/// For each output pixel, the (input index, weight) pairs that make it up.
type Taps = Vec<Vec<(usize, f32)>>;

fn resample(src: &GrayF, xt: &Taps, yt: &Taps) -> GrayF {
    let rows: GrayF = Image::from_fn(xt.len(), src.h, |x, y| xt[x].iter().map(|&(i, w)| src.at(i, y) * w).sum());
    Image::from_fn(xt.len(), yt.len(), |x, y| yt[y].iter().map(|&(i, w)| rows.at(x, i) * w).sum())
}

/// Bicubic enlargement by a whole factor (OpenCV `INTER_CUBIC`, a = -0.75).
pub fn upscale_cubic(src: &Gray, factor: usize) -> Gray {
    let taps = |n: usize| -> Taps {
        (0..n * factor)
            .map(|d| {
                let pos = (d as f32 + 0.5) / factor as f32 - 0.5;
                let (base, t) = (pos.floor(), pos - pos.floor());
                let a = -0.75f32;
                let near = |t: f32| ((a + 2.0) * t - (a + 3.0)) * t * t + 1.0;
                let far = |t: f32| ((a * t - 5.0 * a) * t + 8.0 * a) * t - 4.0 * a;
                [far(t + 1.0), near(t), near(1.0 - t), far(2.0 - t)]
                    .into_iter()
                    .enumerate()
                    .map(|(k, w)| ((base as i64 - 1 + k as i64).clamp(0, n as i64 - 1) as usize, w))
                    .collect()
            })
            .collect()
    };
    resample(&src.map(f32::from), &taps(src.w), &taps(src.h)).map(|v| v.round().clamp(0.0, 255.0) as u8)
}

/// Resize as OpenCV `INTER_AREA` does: box averaging when both sides shrink, otherwise a sharp linear filter.
pub fn resize_area(src: &GrayF, w: usize, h: usize) -> GrayF {
    let shrink = src.w >= w && src.h >= h;
    let taps = |n: usize, out: usize| -> Taps {
        let scale = n as f64 / out as f64;
        (0..out)
            .map(|d| {
                if shrink {
                    let (a, b) = (d as f64 * scale, ((d + 1) as f64 * scale).min(n as f64));
                    (a.floor() as usize..(b.ceil() as usize).min(n))
                        .map(|i| (i, ((b.min(i as f64 + 1.0) - a.max(i as f64)) / (b - a)) as f32))
                        .filter(|&(_, w)| w > 1e-4)
                        .collect()
                } else {
                    let s = (d as f64 * scale).floor();
                    let f = (d as f64 + 1.0) - (s + 1.0) / scale;
                    let f = if f <= 0.0 { 0.0 } else { (f - f.floor()) as f32 };
                    let s = s as usize;
                    if s + 1 >= n { vec![(n - 1, 1.0)] } else { vec![(s, 1.0 - f), (s + 1, f)] }
                }
            })
            .collect()
    };
    resample(src, &taps(src.w, w), &taps(src.h, h))
}

/// Gaussian blur with a `size`-wide kernel and mirrored borders.
pub fn gaussian_blur(src: &GrayF, size: usize, sigma: f32) -> GrayF {
    let r = (size / 2) as i64;
    let kernel: Vec<f32> = (-r..=r).map(|i| (-(i * i) as f32 / (2.0 * sigma * sigma)).exp()).collect();
    let total: f32 = kernel.iter().sum();
    let taps = |n: usize| -> Taps {
        let n = n as i64;
        (0..n)
            .map(|d| {
                (-r..=r)
                    .zip(&kernel)
                    .map(|(o, k)| {
                        let mut i = d + o;
                        while n > 1 && (i < 0 || i >= n) {
                            i = if i < 0 { -i } else { 2 * (n - 1) - i };
                        }
                        (if n > 1 { i as usize } else { 0 }, k / total)
                    })
                    .collect()
            })
            .collect()
    };
    resample(src, &taps(src.w), &taps(src.h))
}

/// Grow a mask by one pixel in all eight directions.
pub fn dilate3(m: &Mask) -> Mask {
    Image::from_fn(m.w, m.h, |x, y| {
        (y.saturating_sub(1)..(y + 2).min(m.h)).any(|yy| (x.saturating_sub(1)..(x + 2).min(m.w)).any(|xx| m.at(xx, yy)))
    })
}

/// Pixels that belong to a horizontal run of at least `min_w` or a vertical run of at least `min_h`: table lines.
pub fn long_lines(m: &Mask, min_w: usize, min_h: usize) -> Mask {
    let mut out = Image::new(m.w, m.h, false);
    // `stride` walks along a line starting at `start`.
    let mut mark = |start: usize, stride: usize, len: usize, min: usize| {
        let mut i = 0;
        while i < len {
            let from = i;
            while i < len && m.data[start + i * stride] {
                i += 1;
            }
            if i - from >= min {
                (from..i).for_each(|k| out.data[start + k * stride] = true);
            }
            i += 1;
        }
    };
    (0..m.h).for_each(|y| mark(y * m.w, 1, m.w, min_w));
    (0..m.w).for_each(|x| mark(x, m.w, m.h, min_h));
    out
}

#[derive(Clone, Copy, Debug)]
pub struct Component {
    /// Value in the label image.
    pub id: u32,
    pub x: usize,
    pub y: usize,
    pub w: usize,
    pub h: usize,
    pub area: usize,
}

/// 8-connected components. Label 0 is background.
pub fn connected_components(m: &Mask) -> (Image<u32>, Vec<Component>) {
    let mut labels = Image::new(m.w, m.h, 0u32);
    let mut comps = Vec::new();
    let mut stack = Vec::new();
    for start in 0..m.data.len() {
        if !m.data[start] || labels.data[start] != 0 {
            continue;
        }
        let id = comps.len() as u32 + 1;
        let (mut x0, mut y0, mut x1, mut y1, mut area) = (m.w, m.h, 0, 0, 0);
        labels.data[start] = id;
        stack.push(start);
        while let Some(p) = stack.pop() {
            let (x, y) = (p % m.w, p / m.w);
            (x0, y0, x1, y1, area) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y), area + 1);
            for yy in y.saturating_sub(1)..(y + 2).min(m.h) {
                for xx in x.saturating_sub(1)..(x + 2).min(m.w) {
                    let n = yy * m.w + xx;
                    if m.data[n] && labels.data[n] == 0 {
                        labels.data[n] = id;
                        stack.push(n);
                    }
                }
            }
        }
        comps.push(Component { id, x: x0, y: y0, w: x1 - x0 + 1, h: y1 - y0 + 1, area });
    }
    (labels, comps)
}

fn histogram(g: &Gray) -> [usize; 256] {
    let mut h = [0; 256];
    g.data.iter().for_each(|&v| h[v as usize] += 1);
    h
}

/// Percentile (0..=100) with linear interpolation between neighbouring samples.
pub fn percentile(g: &Gray, p: f64) -> f32 {
    let hist = histogram(g);
    let nth = |n: usize| {
        let mut seen = 0;
        hist.iter()
            .position(|c| {
                seen += c;
                seen > n
            })
            .unwrap_or(255) as f64
    };
    let pos = p / 100.0 * (g.data.len() as f64 - 1.0);
    let (lo, hi) = (nth(pos.floor() as usize), nth(pos.ceil() as usize));
    (lo + (hi - lo) * pos.fract()) as f32
}

/// Black/white split at Otsu's threshold.
pub fn otsu_mask(g: &Gray) -> Mask {
    let hist = histogram(g);
    let n = g.data.len() as f64;
    let total: f64 = hist.iter().enumerate().map(|(i, &c)| i as f64 * c as f64).sum();
    let (mut w0, mut sum0, mut best, mut threshold) = (0.0, 0.0, -1.0, 0);
    for (t, &c) in hist.iter().enumerate() {
        w0 += c as f64;
        sum0 += t as f64 * c as f64;
        let w1 = n - w0;
        if w0 == 0.0 || w1 == 0.0 {
            continue;
        }
        let between = w0 * w1 * (sum0 / w0 - (total - sum0) / w1).powi(2);
        if between > best {
            (best, threshold) = (between, t);
        }
    }
    g.map(|v| v as usize > threshold)
}
