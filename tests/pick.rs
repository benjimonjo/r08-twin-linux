//! A whole pick-up with the pretend robot: each step the user starts, the push steps that follow by themselves, and
//! where the spike ends up.
use r08_twin::common::{Settings, clock};
use r08_twin::core::Core;
use r08_twin::guide::Mode;
use r08_twin::items::{Item, PickSettings, Taught, plan};
use r08_twin::sequence::{Next, Run};
use r08_twin::sim::Sim;
use std::time::{Duration, Instant};

#[test]
fn the_pretend_robot_picks_up_a_tilted_item() {
    let start = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];
    let mut core = Core::new(Settings::default(), 3);
    core.sim = Some(Sim::new(start, 3));
    // The spike is in the item 1 in further down from where the robot is, tilted 3° as the robot is now.
    let tip = [60.0, 0.0, -19.0, 180.0, -3.0, 0.0];
    let item = Item { name: "log".into(), taught: Taught::Spike { pose: tip }, depth: 0.4 };
    let steps = plan(&item, &PickSettings { clearance: 0.4, lift: 1.0 }, None, 5.0).expect("reachable").steps;
    let pushes = steps.iter().filter(|s| s.label.starts_with("spike in")).count();
    assert!(pushes >= 2, "a tilted spike goes in more than one step");

    // As in the window: nothing is started before the pose has been read.
    let t = Instant::now();
    while !core.obs.fresh(clock()) {
        assert!(t.elapsed() < Duration::from_secs(10), "the pretend robot shows no pose");
        core.tick(clock());
        std::thread::sleep(Duration::from_millis(5));
    }
    let mut run = Run::new(item.name.clone(), true, steps);
    let mut next = Some(run.step(0, false));
    let (mut by_user, mut by_itself) = (0, 0);
    let t = Instant::now();
    loop {
        assert!(t.elapsed() < Duration::from_secs(240), "timed out at step {}: {:?}", run.at, core.guide.banner);
        let now = clock();
        match next.take() {
            Some(Next::Target(pose, _)) => {
                // What the user does: Press for me on the target that was filled in.
                by_user += 1;
                core.go(pose.map(Some), now);
                assert!(core.guide.active(), "{:?}", core.guide.banner);
            }
            Some(Next::Start(pose, mode)) => {
                by_itself += 1;
                assert_eq!(mode, Mode::Auto);
                core.go(pose.map(Some), now);
            }
            Some(Next::Done(note)) => {
                assert!(note.contains("on the spike"));
                break;
            }
            None => {}
        }
        core.tick(now);
        let active = core.guide.active().then(|| core.guide.mode());
        next = run.tick(active, &core.guide.banner.0);
        assert!(core.guide.banner.0 != "Needs attention", "{:?}", core.guide.banner);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!((by_user, by_itself), (4, pushes - 1), "above, in line, first push and lift wait for the user");
    let p = core.obs.pose.unwrap();
    let s = Settings::default();
    assert!((p[2] - (tip[2] + 1.0)).abs() <= s.pos_tol + 1e-9, "lifted 1 in from the item: {p:?}");
    assert!((p[0] - tip[0]).abs() <= s.pos_tol + 1e-9 && (p[1] - tip[1]).abs() <= s.pos_tol + 1e-9);
}
