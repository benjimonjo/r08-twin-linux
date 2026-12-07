//! Checks the port against numbers produced by the Python original (`rust/tests/gen_golden.py` in the history).
use r08_twin::common::Pose;
use r08_twin::digits::{self, DigitBank, Glyph};
use r08_twin::imgproc::{Gray, Image};
use r08_twin::kinematics as k;
use serde_json::Value;
use std::path::{Path, PathBuf};

fn fixture(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures").join(name)
}
fn json(name: &str) -> Value {
    serde_json::from_slice(&std::fs::read(fixture(name)).unwrap()).unwrap()
}
fn gray(name: &str) -> Gray {
    let img = image::open(fixture(name)).unwrap().to_rgb8();
    let lum = |p: &image::Rgb<u8>| (p[0] as f32 * 0.299 + p[1] as f32 * 0.587 + p[2] as f32 * 0.114).round() as u8;
    Image { w: img.width() as usize, h: img.height() as usize, data: img.pixels().map(lum).collect() }
}
fn get<T: serde::de::DeserializeOwned>(v: &Value) -> T {
    serde_json::from_value(v.clone()).unwrap()
}

#[test]
fn forward_kinematics_matches() {
    for c in json("core.json")["fk"].as_array().unwrap() {
        let fk = k::forward(&get(&c["q"]));
        let rot: [f64; 9] = get(&c["rot"]);
        let tip: [f64; 3] = get(&c["tip"]);
        let (jp, ja): ([[f64; 3]; 6], [[f64; 3]; 6]) = (get(&c["jp"]), get(&c["ja"]));
        // The tip is the robot controller's tool now, not the original's: 0.38 m out along the flange's Z and
        // 0.025 m to the side, along the row of spikes (the flange's −Y). The arm itself is unchanged.
        let _ = tip;
        let r = fk.flange_rotation();
        let flange = fk.frames[6].fixed_view::<3, 1>(0, 3).into_owned();
        let expected = flange + r * nalgebra::Vector3::new(0.0, -0.025, 0.38);
        assert!((fk.tip - expected).norm() < 1e-9, "{:?} vs {expected:?}", fk.tip);
        for i in 0..3 {
            for j in 0..3 {
                assert!((fk.flange_rotation()[(i, j)] - rot[i * 3 + j]).abs() < 1e-9);
            }
            for j in 0..6 {
                assert!((fk.joint_pos[j][i] - jp[j][i]).abs() < 1e-9);
                assert!((fk.joint_axis[j][i] - ja[j][i]).abs() < 1e-9);
            }
        }
    }
}

#[test]
fn inverse_kinematics_matches() {
    let data = json("core.json");
    let cases = data["ik"].as_array().unwrap();
    let mut same = 0;
    // The original's answers that the robot controller's limits allow, moved to its tool: the pose that those joints
    // give is solved again, and nearly always to the same joints.
    let (lo, hi) = k::joint_limits_deg();
    let mut tried = 0;
    for c in cases {
        let q: k::Joints = get(&c["q"]);
        let prev: Option<k::Joints> = get(&c["prev"]);
        let (pe, re) = (c["pe"].as_f64().unwrap(), c["re"].as_f64().unwrap());
        let inside = (0..6).all(|i| (lo[i]..=hi[i]).contains(&q[i].to_degrees()));
        if !inside || pe > 0.008 || re.to_degrees() > 3.0 {
            continue;
        }
        tried += 1;
        let fk = k::forward(&q);
        let (w, p, r) = nalgebra::Rotation3::from_matrix_unchecked(fk.flange_rotation()).euler_angles();
        let tip = (fk.tip - k::world_origin()) / r08_twin::common::INCH;
        let pose: Pose = [tip.x, tip.y, tip.z, w.to_degrees(), p.to_degrees(), r.to_degrees()];
        let s = k::solve_ik(&k::pose_to_target(&pose), prev.as_ref());
        assert!(s.reachable(), "{pose:?}: {s:?}");
        same += (0..6).all(|i| (s.q[i] - q[i]).abs() < 1e-3) as usize;
    }
    assert!(tried >= 10, "only {tried} cases within the limits");
    // Narrower limits can make another of the arm's ways of reaching a pose the better one now and then.
    assert!(same * 10 >= tried * 8, "only {same}/{tried} joint solutions agree");
}

#[test]
fn digit_reader_matches() {
    let sheet = gray("cells.png");
    let cells = json("cells.json");
    let cells = cells.as_array().unwrap();
    let h = sheet.h / cells.len();
    let bank = DigitBank::open(Some(fixture("bank.npz")));
    let (mut correct, mut python_correct) = (0, 0);
    for (i, c) in cells.iter().enumerate() {
        let cell = sheet.crop(0, i * h, sheet.w, (i + 1) * h);
        let glyphs = digits::segment(&cell);
        let shape = glyphs.as_ref().map(|g| digits::describe(g));
        // Where Python gives up it took the '+' for a digit, which this version fixes.
        if !c["read"].is_null() {
            assert_eq!(
                shape.as_deref(),
                c["glyphs"].as_str().map(|s| s.replace(|c: char| c.is_ascii_digit(), "#")).as_deref(),
                "cell {i}"
            );
        }
        if let (Some(want), false) = (c["feat"].as_array(), c["read"].is_null()) {
            let f = glyphs
                .iter()
                .flatten()
                .find_map(|g| if let Glyph::Digit(Some(f)) = g { Some(f) } else { None })
                .unwrap();
            let cos: f64 = want.iter().zip(&f.v).map(|(a, b)| a.as_f64().unwrap() * *b as f64).sum();
            assert!(cos > 0.998, "cell {i}: features drifted from OpenCV's, cosine {cos}");
            assert!((c["aspect"].as_f64().unwrap() - f.aspect as f64).abs() < 0.03, "cell {i}");
        }
        let read = digits::read_cell(&cell, get(&c["row"]), &bank).map(|r| r.text);
        python_correct += (c["read"] == c["text"]) as usize;
        if let Some(t) = &read {
            assert_eq!(t, c["text"].as_str().unwrap(), "cell {i} misread");
            correct += 1;
        }
    }
    assert!(correct > python_correct, "read {correct}, Python read {python_correct}");
    assert_eq!(correct, cells.len());
}

#[test]
fn reads_a_real_capture_with_font_seeds_only() {
    let region = gray("region.png");
    let bank = DigitBank::open(None);
    let (cw, ch) = (region.w / 3, region.h / 2);
    let want = ["+80.7", "+27.0", "-29.3", "-158", "-29", "+64"];
    for (i, want) in want.iter().enumerate() {
        let (r, c) = (i / 3, i % 3);
        let cell = region.crop(c * cw + 1, r * ch + 3, (c + 1) * cw - 1, (r + 1) * ch - 3);
        assert_eq!(digits::read_cell(&cell, r, &bank).map(|r| r.text).as_deref(), Some(*want), "cell {i}");
    }
}

#[test]
fn bank_survives_a_round_trip() {
    let path = std::env::temp_dir().join(format!("r08-bank-{}.npz", std::process::id()));
    let mut bank = DigitBank::open(Some(path.clone()));
    let n = bank.import(&fixture("bank.npz")).unwrap();
    bank.save().unwrap();
    let again = DigitBank::open(Some(path.clone()));
    std::fs::remove_file(&path).unwrap();
    assert_eq!(again.learned_counts().iter().sum::<usize>(), n);
    assert_eq!(again.learned_counts(), bank.learned_counts());
}
