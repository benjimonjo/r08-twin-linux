//! Checks the port against numbers produced by the Python original (see `gen_golden.py`).
use r08_twin::common::{Pose, Settings, Target};
use r08_twin::digits::{self, DigitBank, Glyph};
use r08_twin::imgproc::{Gray, Image};
use r08_twin::{kinematics as k, planner};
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
        for i in 0..3 {
            assert!((fk.tip[i] - tip[i]).abs() < 1e-9);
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
    for c in cases {
        let pose: Pose = get(&c["pose"]);
        let prev: Option<k::Joints> = get(&c["prev"]);
        let s = k::solve_ik(&k::pose_to_target(&pose), prev.as_ref());
        let q: k::Joints = get(&c["q"]);
        let (pe, re) = (c["pe"].as_f64().unwrap(), c["re"].as_f64().unwrap());
        // Never a worse answer than the original's, and nearly always the same one.
        let cost = |p: f64, r: f64| p * 1000.0 + r.to_degrees() * 2.0;
        assert!(cost(s.pos_err_m, s.rot_err_rad) <= cost(pe, re) + 1.0, "{pose:?}: {s:?} vs {pe} {re}");
        same += (0..6).all(|i| (s.q[i] - q[i]).abs() < 1e-3) as usize;
    }
    assert!(same * 10 >= cases.len() * 9, "only {same}/{} joint solutions agree", cases.len());
}

#[test]
fn plans_match() {
    for c in json("core.json")["plans"].as_array().unwrap() {
        let (cur, tgt): (Pose, Target) = (get(&c["cur"]), get(&c["tgt"]));
        let s = Settings { step_plus_larger: get(&c["plus"]), ..Default::default() };
        let plan = planner::plan_presses(&cur, &tgt, get(&c["level"]), &s);
        let got: Vec<(String, usize)> = plan
            .iter()
            .map(|p| match *p {
                planner::Press::Jog { level, .. } | planner::Press::Step { level, .. } => (p.button(), level),
            })
            .collect();
        assert_eq!(got, get::<Vec<(String, usize)>>(&c["presses"]), "{cur:?} -> {tgt:?}");
        assert_eq!(planner::describe_plan(&plan), c["text"].as_str().unwrap());
    }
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
