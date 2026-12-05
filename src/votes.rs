//! The stream's "Votes" box in the bottom left corner: is anybody in it?
//!
//! The box is dark, with a white "Votes" heading and one orange line per voter. Its place is kept as fractions of the
//! picture, so that it does not matter how big Discord sends it.
use crate::reader::Frame;

/// The robot's Discord server. Its streams have the box; the plugin votes nowhere else.
pub const ROBOT_GUILD: &str = "990738288765698169";

/// Does this stream key, e.g. `guild:1:2:3`, belong to the robot's server?
pub fn on_robot_server(key: &str) -> bool {
    key.strip_prefix("guild:").and_then(|k| k.split(':').next()) == Some(ROBOT_GUILD)
}

/// The box with its heading: left, top, right, bottom, as fractions of the picture.
const BOX: [f64; 4] = [0.02, 0.755, 0.235, 0.885];
/// Where the heading ends and the voters begin.
const HEADING_END: f64 = 0.80;

/// The box in pixels of a picture this big: `[left, top, width, height]`.
pub fn region(w: u32, h: u32) -> [i64; 4] {
    let (w, h) = (w as f64, h as f64);
    let [x0, y0, x1, y1] = [BOX[0] * w, BOX[1] * h, BOX[2] * w, BOX[3] * h].map(|v| v.round() as i64);
    [x0, y0, (x1 - x0).max(1), (y1 - y0).max(1)]
}

/// `Some(true)`: somebody has votes. `Some(false)`: the box is there and empty. `None`: there is no such box.
pub fn anybody(frame: &Frame) -> Option<bool> {
    let (w, h) = (frame.w as f64, frame.h as f64);
    let part = |y0: f64, y1: f64| {
        let (r0, r1) = ((y0 * h) as usize, ((y1 * h) as usize).min(frame.h));
        let (c0, c1) = ((BOX[0] * w) as usize, ((BOX[2] * w) as usize).min(frame.w));
        (r0..r1).flat_map(move |y| (c0..c1).map(move |x| (y * frame.w + x) * 4))
    };
    let px = |i: usize| {
        let p = &frame.bgra[i..i + 4];
        (p[2] as i32, p[1] as i32, p[0] as i32)
    };
    let share = |y0, y1, test: &dyn Fn((i32, i32, i32)) -> bool| {
        let (mut hits, mut all) = (0usize, 0usize);
        for i in part(y0, y1) {
            all += 1;
            hits += test(px(i)) as usize;
        }
        hits as f64 / all.max(1) as f64
    };
    let white = share(BOX[1], HEADING_END, &|(r, g, b)| r > 190 && g > 190 && b > 190);
    let dark = share(HEADING_END, BOX[3], &|(r, g, b)| r.max(g).max(b) < 90);
    let orange = share(HEADING_END, BOX[3], &|(r, g, b)| r > 170 && (80..200).contains(&g) && b < 90 && r - g > 40);
    (white >= 0.015 && dark + orange >= 0.7).then_some(orange >= 0.003)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A picture with the box drawn the way the stream draws it.
    fn picture(voters: usize, with_box: bool) -> Frame {
        let (w, h) = (866, 488);
        let mut f = Frame { w, h, bgra: vec![0; w * h * 4] };
        let mut paint = |x0: usize, y0: usize, x1: usize, y1: usize, rgb: [u8; 3]| {
            for y in y0..y1 {
                for x in x0..x1 {
                    f.bgra[(y * w + x) * 4..][..4].copy_from_slice(&[rgb[2], rgb[1], rgb[0], 255]);
                }
            }
        };
        // Bright gravel all around.
        paint(0, 0, w, h, [150, 140, 120]);
        if with_box {
            paint(15, 365, 208, 435, [30, 32, 35]);
            // "Votes": a few strokes of white.
            for x in (85..140).step_by(6) {
                paint(x, 374, x + 3, 388, [255, 255, 255]);
            }
            for v in 0..voters {
                let y = 398 + v * 14;
                for x in (28..140).step_by(5) {
                    paint(x, y, x + 2, y + 9, [240, 150, 40]);
                }
                paint(180, y, 186, y + 9, [240, 150, 40]);
            }
        }
        f
    }

    #[test]
    fn tells_an_empty_box_from_one_with_voters() {
        assert_eq!(anybody(&picture(0, true)), Some(false));
        assert_eq!(anybody(&picture(1, true)), Some(true));
        assert_eq!(anybody(&picture(2, true)), Some(true));
        assert_eq!(anybody(&picture(0, false)), None, "no box, no answer");
    }

    #[test]
    fn region_scales_with_the_picture() {
        assert_eq!(region(866, 488), [17, 368, 187, 64]);
        assert_eq!(region(1920, 1080), [38, 815, 413, 141]);
    }

    /// The real stream: `R08_VOTES=empty.png,one-voter.png cargo test -- --ignored votes_on_real`.
    #[test]
    #[ignore]
    fn votes_on_real_pictures() {
        let paths = std::env::var("R08_VOTES").expect("R08_VOTES=empty.png,voter.png");
        let (empty, voter) = paths.split_once(',').unwrap();
        let load = |p: &str| crate::capture::load_still(std::path::Path::new(p)).unwrap();
        assert_eq!(anybody(&load(empty)), Some(false));
        assert_eq!(anybody(&load(voter)), Some(true));
    }
}
