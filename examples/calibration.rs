//! A bench for camera calibration: works every saved set of calibration pictures out again with the code as it is now,
//! says how well each camera fits and how it differs from the last run, and draws the model on each picture.
//!
//! ```sh
//! cargo run --release --example calibration                 # every set in the app's cache folder
//! cargo run --release --example calibration -- <folder>...  # only these sets
//! ```
//!
//! Like the app, each set is fitted with its camera's base marks, plate trace and clicked points from the app's
//! settings, which are only read. Marks are used only when their saved view matches the pictures; otherwise the
//! report says why they were left out. Each set says how far its camera misses the marks it used. The app's other
//! steps need the live stream (the flange bolts, local vision) or its camera from before, and are left out.
//!
//! With its camera's usual lens, each set is then aimed by the plate the robot stands on, as the app does, starting from the fit
//! from the arm alone; that fit is the one drawn and kept when the plate and the arm agree. `--survey` surveys the plate
//! and the camera's place again from all the sets given, which must differ only by the camera's turn, and prints them;
//! `--leave-one-out` also surveys without each set in turn, and aims that set by the result.
//!
//! Options: `--arm-only` leaves the marks out; `--fov <degrees>` keeps every fit to that lens (how high the camera
//! sees) instead of the saved one; `--no-draw` skips the pictures; `--out <folder>` is where results go (default
//! `target/calibration-bench`).
//!
//! Each run writes `<out>/last.json`, the cameras found, and the next run compares against it: run once before a
//! change to the calibration code and once after. The pictures go to `<out>/<set>/picture-N.png`: the model's yellow
//! points where the found camera puts them (blue), its joints (white line) and the spike's tip (red); the base marks
//! and the plate (green), with a traced base outline's matches on the base's mesh (orange); and each clicked point
//! (magenta) with a line to where the camera puts it.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use nalgebra::{Rotation3, Vector3};
use r08_twin::camera::{self, ArmPicture, Fit, Point, plate};
use r08_twin::kinematics::forward;
use r08_twin::model::{part_frames, robot_parts};
use serde::{Deserialize, Serialize};

/// What one set came to, kept in `last.json` for the next run.
#[derive(Serialize, Deserialize, Clone)]
struct Outcome {
    pictures: usize,
    /// The share of the model's yellow points within 2 cells of yellow, and how far off they are on average (cells),
    /// before (the solver's first guess) and after.
    before: (f64, f64),
    after: (f64, f64),
    seconds: f64,
    fit: Option<Fit>,
    believable: bool,
    /// Which of the camera's marks the fit used, as the table shows them.
    #[serde(default)]
    marks: String,
}

/// A camera's marks from the app's settings that belong to this set's view.
#[derive(Default)]
struct Marks {
    base: Option<Vec<[f64; 2]>>,
    plate: Option<[[f64; 2]; 4]>,
    points: Vec<Point>,
    /// Marks made in a view that looks different from the pictures', and how alike.
    notes: Vec<String>,
}

impl Marks {
    /// The marks of the camera these pictures were saved for: the set's folder ends with its name, as the app names
    /// it.
    fn of(set: &str, pics: &[ArmPicture], cameras: &[camera::Camera]) -> Self {
        let folder_name = |n: &str| n.chars().map(|c| if c.is_alphanumeric() { c } else { '-' }).collect::<String>();
        let Some(cam) = cameras.iter().find(|c| set.ends_with(&format!("-{}", folder_name(&c.name)))) else {
            return Self { notes: vec!["no such camera in the settings".into()], ..Self::default() };
        };
        let alike = |thumb: &[u8]| {
            if thumb.is_empty() { -1.0 } else { camera::view_likeness(pics, thumb) }
        };
        let mut m = Self::default();
        if let Some(base) = &cam.base {
            let view = alike(&cam.base_thumb);
            if view >= camera::SAME_VIEW {
                m.base = Some(base.clone());
            } else {
                m.notes.push(view_note("base", view));
            }
        }
        if let Some(plate) = cam.plate {
            let view = alike(&cam.plate_thumb);
            if view >= camera::SAME_VIEW {
                m.plate = Some(plate);
            } else {
                m.notes.push(view_note("plate", view));
            }
        }
        if !cam.points.is_empty() {
            let view = alike(&cam.thumb);
            if view >= camera::SAME_VIEW {
                m.points = cam.points.clone();
            } else {
                m.notes.push(view_note("clicked points", view));
            }
        }
        m
    }

    fn describe(&self) -> String {
        let mut used = Vec::new();
        if let Some(b) = &self.base {
            used.push(format!("base {}", b.len()));
        }
        if self.plate.is_some() {
            used.push("plate".into());
        }
        if !self.points.is_empty() {
            used.push(format!("{} clicks", self.points.len()));
        }
        let used = if used.is_empty() { "arm only".to_owned() } else { used.join(", ") };
        if self.notes.is_empty() { used } else { format!("{used} ({})", self.notes.join(", ")) }
    }
}

fn view_note(what: &str, alike: f64) -> String {
    if alike < 0.0 {
        format!("{what} ignored: saved view unknown")
    } else {
        format!("{what} ignored: {alike:.2} alike")
    }
}

/// Fits as the app does from saved pictures: from the pictures with the base and plate, then made better by the
/// clicked points when that brings everything nearer, as the app scores it.
fn fit(pics: &[ArmPicture], aspect: f64, fov: Option<f64>, m: &Marks) -> camera::ArmTry {
    let (base, plate) = (m.base.as_deref(), m.plate.as_ref());
    let found = camera::solve_from_pictures_and_base_and_plate(pics, aspect, fov, base, plate, &|_| {});
    let Some(seed) = found.fit.clone().filter(|_| !m.points.is_empty()) else { return found };
    let score = |f: &Fit| camera::arm_and_base_and_plate_off(f, &m.points, pics, aspect, fov, base, plate);
    let anchored = camera::refine_with_arm_and_base_and_plate(&m.points, pics, aspect, fov, base, plate, &seed);
    match anchored.fit {
        Some(f) if score(&f) < score(&seed) => {
            let near = camera::near_yellow_share(&f, pics, aspect);
            let off = camera::arm_off_score(&f, pics, aspect);
            camera::ArmTry { fit: Some(Fit { arm: Some(near), ..f }), before: found.before, after: (near, off) }
        }
        _ => found,
    }
}

fn main() {
    let mut args = std::env::args().skip(1);
    let (mut sets, mut fov, mut draw, mut out) = (Vec::new(), None, true, PathBuf::from("target/calibration-bench"));
    let (mut arm_only, mut no_clicks) = (false, false);
    let (mut survey, mut leave_one_out) = (false, false);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--fov" => fov = Some(args.next().and_then(|f| f.parse::<f64>().ok()).expect("--fov <degrees>")),
            "--no-draw" => draw = false,
            "--arm-only" => arm_only = true,
            "--survey" => survey = true,
            "--leave-one-out" => (survey, leave_one_out) = (true, true),
            "--no-clicks" => no_clicks = true,
            "--out" => out = PathBuf::from(args.next().expect("--out <folder>")),
            "-h" | "--help" => {
                println!(
                    "{}",
                    include_str!("calibration.rs")
                        .lines()
                        .take(22)
                        .map(|l| l.trim_start_matches("//!"))
                        .collect::<Vec<_>>()
                        .join("\n")
                );
                return;
            }
            _ => sets.push(PathBuf::from(a)),
        }
    }
    if sets.is_empty() {
        let saved = r08_twin::update::cache_dir().join("calibration");
        sets = std::fs::read_dir(&saved)
            .map(|d| d.flatten().map(|e| e.path()).filter(|p| p.join("pictures.json").is_file()).collect())
            .unwrap_or_default();
        sets.sort();
        if sets.is_empty() {
            eprintln!("No saved calibration pictures in {}: calibrate a camera in the app first.", saved.display());
            std::process::exit(1);
        }
    }
    // Only read: the bench never writes the app's settings.
    let cameras = if arm_only {
        Vec::new()
    } else {
        match r08_twin::config::Config::load(&r08_twin::config::dir()) {
            Ok(c) => c.map(|c| c.cameras).unwrap_or_default(),
            Err(e) => {
                eprintln!("The app's settings could not be read ({e:#}); fitting from the arm alone.");
                Vec::new()
            }
        }
    };
    std::fs::create_dir_all(&out).expect("the results folder");
    let last_path = out.join("last.json");
    let last: BTreeMap<String, Outcome> =
        std::fs::read(&last_path).ok().and_then(|b| serde_json::from_slice(&b).ok()).unwrap_or_default();
    let mut now = BTreeMap::new();
    let mut surveyed = Vec::new();

    println!("{:<28} {:>4} {:>9} {:>8} {:>6}  camera", "set", "pics", "on yellow", "off", "time");
    for dir in &sets {
        let name = dir.file_name().map_or_else(|| dir.display().to_string(), |n| n.to_string_lossy().into_owned());
        let (pics, aspect, saved_fov) = match camera::load_pictures(dir) {
            Ok(p) => p,
            Err(e) => {
                println!("{name:<28} could not be read: {e}");
                continue;
            }
        };
        let started = Instant::now();
        let mut marks = if arm_only { Marks::default() } else { Marks::of(&name, &pics, &cameras) };
        if no_clicks {
            marks.points.clear();
        }
        let tried = fit(&pics, aspect, fov.or(saved_fov), &marks);
        let from_arm = tried.fit.clone();
        let known = known_for(&name).filter(|s| s.suits(fov.or(saved_fov)));
        let suits = known.is_some() && name.ends_with("Camera-1");
        let guesses: Vec<&Fit> = from_arm.iter().collect();
        let aimed = known.as_ref().map(|known| plate::aim(known, &pics, aspect, &guesses, None));
        let by_arm = match (&aimed, &known) {
            (Some(Ok(a)), _) if a.good() => None,
            (_, Some(known)) => plate::aim_by_arm(known, &pics, aspect, &guesses),
            _ => None,
        };
        let own = from_arm.as_ref().map(|f| plate::outline_off(f, &pics, aspect));
        let tried = match &aimed {
            Some(Ok(a)) if a.good() => camera::ArmTry {
                fit: Some(a.fit.clone()),
                after: (camera::near_yellow_share(&a.fit, &pics, aspect), camera::arm_off_score(&a.fit, &pics, aspect)),
                ..tried
            },
            _ if let Some(a) = by_arm.as_ref().filter(|a| a.good() && own.is_none_or(|own| a.arm_px <= own)) => {
                camera::ArmTry {
                    fit: Some(a.fit.clone()),
                    after: (
                        camera::near_yellow_share(&a.fit, &pics, aspect),
                        camera::arm_off_score(&a.fit, &pics, aspect),
                    ),
                    ..tried
                }
            }
            _ => tried,
        };
        let outcome = Outcome {
            pictures: pics.len(),
            before: tried.before,
            after: tried.after,
            seconds: started.elapsed().as_secs_f64(),
            believable: tried.fit.as_ref().is_some_and(camera::believable),
            fit: tried.fit.clone(),
            marks: marks.describe(),
        };
        let camera = match &outcome.fit {
            Some(f) if outcome.believable => f.describe(),
            Some(f) => format!("NOT BELIEVABLE: {}", f.describe()),
            None => "none found".into(),
        };
        println!(
            "{name:<28} {:>4} {:>8.1}% {:>8.2} {:>5.0}s  {camera}",
            outcome.pictures,
            outcome.after.0 * 100.0,
            outcome.after.1,
            outcome.seconds
        );
        println!("{:<28} marks: {}", "", outcome.marks);
        match &aimed {
            Some(Ok(a)) => {
                println!("{:<28} plate: {} Edges {:?}, {} arm points", "", a.describe(), a.edges, a.arm_points)
            }
            Some(Err(e)) => println!("{:<28} plate: {e}", ""),
            None => {}
        }
        if let Some(a) = &by_arm {
            let own = own.map_or("none".to_owned(), |o| format!("{o:.1} px"));
            let good = if a.good() { "good" } else { "not good enough" };
            println!(
                "{:<28} by the arm from its known place: {good}, {}; the arm's own camera: {own}",
                "",
                a.describe()
            );
        }
        if let Some(f) = &outcome.fit {
            let [b, p, c] = camera::marks_missed(f, &marks.points, aspect, marks.base.as_deref(), marks.plate.as_ref());
            let missed: Vec<String> = [("base", b), ("plate", p), ("clicks", c)]
                .into_iter()
                .filter_map(|(what, m)| m.map(|m| format!("{what} {m:.1} px")))
                .collect();
            if !missed.is_empty() {
                println!("{:<28} missed by: {} (of 1000 high)", "", missed.join(", "));
            }
        }
        if let Some(before) = last.get(&name) {
            println!("{:<28} {}", "", compare(before, &outcome));
        }
        if draw && let Some(f) = &outcome.fit {
            let folder = out.join(&name);
            match draw_set(&pics, f, aspect, &marks, &folder) {
                Ok(()) => {}
                Err(e) => println!("{:<28} pictures not drawn: {e}", ""),
            }
        }
        now.insert(name.clone(), outcome);
        if let Some(f) = from_arm.filter(|_| suits && survey) {
            surveyed.push((name, pics, aspect, f));
        }
    }
    if survey {
        survey_again(&plate::Survey::camera_1(), &surveyed, leave_one_out);
    }
    let mut kept = last;
    kept.extend(now);
    std::fs::write(&last_path, serde_json::to_vec_pretty(&kept).expect("results")).expect("last.json");
    println!("\nResults in {}{}", out.display(), if draw { ", with each set's pictures drawn" } else { "" });
}

type Set = (String, Vec<ArmPicture>, f64, Fit);

/// What the app knows of the camera a set is from, by the folder's name.
fn known_for(name: &str) -> Option<plate::Survey> {
    plate::Survey::of_camera(name.rsplit_once("Camera-")?.1.parse().ok()?)
}

/// Survey the plate from these sets, and without each in turn, aiming that one by the plate only.
fn survey_again(known: &plate::Survey, sets: &[Set], leave_one_out: bool) {
    let run = |sets: &[&Set]| {
        let views: Vec<_> = sets.iter().map(|(_, pictures, _, f)| plate::View { pictures, guess: f.clone() }).collect();
        plate::survey(known, &views, sets.first().map_or(4.0 / 3.0, |s| s.2))
    };
    let all: Vec<&Set> = sets.iter().collect();
    let started = Instant::now();
    let full = match run(&all) {
        Ok(s) => s,
        Err(e) => return println!("\nSurvey: {e}"),
    };
    println!("\nSurvey of {} sets, {:.0} s: {:#?}", sets.len(), started.elapsed().as_secs_f64(), full.survey);
    for ((name, ..), view) in sets.iter().zip(&full.views) {
        println!("{name:<28} {}", view.as_ref().map_or_else(Clone::clone, plate::Aim::describe));
    }
    for (i, (name, pics, aspect, f)) in sets.iter().enumerate().filter(|_| leave_one_out) {
        let others: Vec<&Set> = all.iter().enumerate().filter(|(j, _)| *j != i).map(|(_, s)| *s).collect();
        let aim = |s: &plate::Survey| plate::aim(s, pics, *aspect, &[f], None);
        let (part, whole) = match (run(&others).and_then(|s| aim(&s.survey)), aim(&full.survey)) {
            (Ok(a), Ok(b)) => (a, b),
            (a, b) => {
                println!("{name:<28} left out: {:?}", a.err().or(b.err()));
                continue;
            }
        };
        // How far apart the two put the flange (px of a picture 360 high, as wide as the stream shows it).
        let mut off: Vec<f64> = pics
            .iter()
            .filter_map(|p| {
                let x = forward(&p.q).frames[6].fixed_view::<3, 1>(0, 3).into_owned();
                let (a, b) = (part.fit.project(x, *aspect)?, whole.fit.project(x, *aspect)?);
                Some(((a[0] - b[0]) * 640.0).hypot((a[1] - b[1]) * 360.0))
            })
            .collect();
        off.sort_by(f64::total_cmp);
        println!(
            "{name:<28} left out: flange {:.1} px from the full survey's. {}",
            off[off.len() / 2],
            part.describe()
        );
    }
}

/// How this run's camera differs from the last run's for the same set.
fn compare(was: &Outcome, now: &Outcome) -> String {
    let mut share = format!("vs last run: on yellow {:+.1} points", (now.after.0 - was.after.0) * 100.0);
    if was.marks != now.marks {
        share = format!("{share} (that run used {})", if was.marks.is_empty() { "arm only" } else { &was.marks });
    }
    match (&was.fit, &now.fit) {
        (Some(a), Some(b)) => {
            let moved = (Vector3::from(a.at) - Vector3::from(b.at)).norm();
            // From the trace, clamped: rounding can take it just past 1 for the same turn, where acos gives NaN.
            let between = rotation(a).inverse() * rotation(b);
            let turned = ((between.matrix().trace() - 1.0) / 2.0).clamp(-1.0, 1.0).acos().to_degrees();
            let lens = b.fov_deg() - a.fov_deg();
            if moved < 0.001 && turned < 0.01 && lens.abs() < 0.01 {
                format!("{share}, the same camera")
            } else {
                format!("{share}, camera moved {:.2} m, turned {turned:.2}°, lens {lens:+.2}° high", moved)
            }
        }
        (None, Some(_)) => format!("{share}, found where the last run found none"),
        (Some(_), None) => format!("{share}, NONE FOUND where the last run found one"),
        (None, None) => format!("{share}, none found again"),
    }
}

fn rotation(f: &Fit) -> Rotation3<f64> {
    Rotation3::new(Vector3::from(f.turn))
}

/// Draws each picture twice as large, with the model where this camera puts it.
fn draw_set(pics: &[ArmPicture], fit: &Fit, aspect: f64, marks: &Marks, folder: &Path) -> Result<(), String> {
    std::fs::create_dir_all(folder).map_err(|e| e.to_string())?;
    // The model's yellow points, about 4 cm apart, in each part's frame; as the app's calibration uses.
    let parts = robot_parts();
    let yellow = |c: [f32; 3]| c[0] > 0.8 && c[1] > 0.6 && c[1] < 0.8 && c[2] < 0.2;
    let mut points = Vec::new();
    for (k, part) in parts.iter().enumerate().take(6).skip(2) {
        let mut taken = std::collections::HashSet::new();
        for v in part.iter().filter(|v| yellow(v.col)) {
            let x = Vector3::new(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64);
            if taken.insert((x / 0.04).map(|c| c.round() as i32)) {
                points.push((k, x));
            }
        }
    }
    for (n, p) in pics.iter().enumerate() {
        let frame = p.frame();
        let (w, h) = (frame.w as u32 * 2, frame.h as u32 * 2);
        let mut img = image::RgbImage::from_fn(w, h, |x, y| {
            let [r, g, b] = frame.pixel((x / 2) as usize, (y / 2) as usize);
            image::Rgb([r, g, b])
        });
        let place = |x: Vector3<f64>| fit.project(x, aspect).map(|[u, v]| (u * w as f64, v * h as f64));
        let dot = |img: &mut image::RgbImage, (x, y): (f64, f64), r: i32, c: [u8; 3]| {
            for dy in -r..=r {
                for dx in -r..=r {
                    let (px, py) = (x as i32 + dx, y as i32 + dy);
                    if px >= 0 && py >= 0 && (px as u32) < w && (py as u32) < h {
                        img.put_pixel(px as u32, py as u32, image::Rgb(c));
                    }
                }
            }
        };
        let fk = forward(&p.q);
        let frames = part_frames(&fk);
        for &(k, x) in &points {
            if let Some(at) = place((frames[k] * x.push(1.0)).xyz()) {
                dot(&mut img, at, 1, [40, 120, 255]);
            }
        }
        let name = folder.file_name().map(|n| n.to_string_lossy()).unwrap_or_default();
        if let Some(known) = fit.plate.and_then(|_| known_for(&name)) {
            for pair in known.outline() {
                for x in (0..=400).filter_map(|i| place(pair[0].lerp(&pair[1], i as f64 / 400.0))) {
                    dot(&mut img, x, 0, [255, 40, 200]);
                }
            }
        }
        let joints: Vec<_> = fk.joint_pos.iter().chain([&fk.tip]).filter_map(|&j| place(j)).collect();
        for pair in joints.windows(2) {
            let ((x0, y0), (x1, y1)) = (pair[0], pair[1]);
            let steps = ((x1 - x0).abs().max((y1 - y0).abs()) as usize).max(1);
            for s in 0..=steps {
                let t = s as f64 / steps as f64;
                dot(&mut img, (x0 + (x1 - x0) * t, y0 + (y1 - y0) * t), 1, [255, 255, 255]);
            }
        }
        if let Some(tip) = place(fk.tip) {
            dot(&mut img, tip, 4, [255, 40, 40]);
        }
        let line = |img: &mut image::RgbImage, (x0, y0): (f64, f64), (x1, y1): (f64, f64), c: [u8; 3]| {
            let steps = ((x1 - x0).abs().max((y1 - y0).abs()) as usize).max(1);
            for s in 0..=steps {
                let t = s as f64 / steps as f64;
                dot(img, (x0 + (x1 - x0) * t, y0 + (y1 - y0) * t), 0, c);
            }
        };
        let at = |[u, v]: [f64; 2]| (u * w as f64, v * h as f64);
        for &b in marks.base.iter().flatten() {
            dot(&mut img, at(b), 3, [40, 220, 80]);
        }
        // A traced outline: where on the base's mesh each stretch of it is matched (orange).
        let outline = marks.base.as_deref().filter(|b| b.len() > 4);
        for [traced, on_mesh] in outline.and_then(|b| camera::base_outline_matches(fit, aspect, b)).unwrap_or_default()
        {
            line(&mut img, at(traced), at(on_mesh), [255, 150, 0]);
            dot(&mut img, at(on_mesh), 1, [255, 150, 0]);
        }
        if let Some(plate) = marks.plate {
            for k in 0..4 {
                line(&mut img, at(plate[k]), at(plate[(k + 1) % 4]), [40, 220, 80]);
            }
        }
        for point in &marks.points {
            if let Some((expected, _)) = point.expected(fit, aspect) {
                line(&mut img, at(point.at), at(expected), [255, 60, 220]);
            }
            dot(&mut img, at(point.at), 3, [255, 60, 220]);
        }
        img.save(folder.join(format!("picture-{}.png", n + 1))).map_err(|e| e.to_string())?;
    }
    Ok(())
}
