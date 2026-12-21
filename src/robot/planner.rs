//! Fewest jog-panel presses to move the read-out from one pose to another. Pure logic.
//!
//! Large steps come first, and with each step size the axis that has the furthest to go. A plan ends within the tolerance
//! instead of exactly on the target, so it needs few different step sizes.
//!
//! Positions live on a 0.05 in lattice and angles on a 0.1° lattice; every panel step is a "coin" on it.
use crate::common::{AXES, Pose, STEP_LEVELS, Settings, Target, UNITS, jogged, to_go};

const N_LEVELS: usize = STEP_LEVELS.len();

pub fn step_value(level: usize, axis: usize) -> f64 {
    if axis < 3 { STEP_LEVELS[level].0 } else { STEP_LEVELS[level].1 }
}

/// Resolution of the panel read-out.
pub fn read_res(axis: usize) -> f64 {
    if axis < 3 { 0.1 } else { 1.0 }
}

/// Does the read-out show that one step of this size worked?
pub fn shows(level: usize, axis: usize) -> bool {
    step_value(level, axis) >= 2.0 * read_res(axis)
}

/// Finest step size worth using for an axis. Turns are only shown in whole degrees, so they stop at the first step that
/// gets within the tolerance: 2° for a tolerance of 1°. Smaller ones cost presses without a visible result.
/// The smallest step size (as a level) an axis is planned with: turns use none the read-out cannot show.
pub fn finest(axis: usize, tol: f64) -> usize {
    if axis < 3 {
        return N_LEVELS - 1;
    }
    (0..N_LEVELS).find(|&l| step_value(l, axis) <= 2.0 * tol).unwrap_or(N_LEVELS - 1).clamp(3, 4)
}

fn lattice(axis: usize) -> f64 {
    if axis < 3 { 0.05 } else { 0.1 }
}

pub fn fmt_step(level: usize) -> String {
    let (p, a) = STEP_LEVELS[level];
    format!("{p} in / {a}°")
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Press {
    /// Move `axis` by one step. The panel must be at `level`.
    Jog { axis: usize, positive: bool, level: usize },
    /// Change the step size by one; the panel is at `level` afterwards.
    Step { plus: bool, level: usize },
}

impl Press {
    /// Panel button name, e.g. `X+` or `Step-`.
    pub fn button(&self) -> String {
        match *self {
            Press::Jog { axis, positive, .. } => format!("{}{}", AXES[axis], if positive { '+' } else { '-' }),
            Press::Step { plus, .. } => format!("Step{}", if plus { '+' } else { '-' }),
        }
    }

    pub fn label(&self) -> String {
        match *self {
            Press::Jog { axis, positive, level } => {
                let sign = if positive { '+' } else { '−' };
                format!("{} {sign}{}{}", AXES[axis], step_value(level, axis), UNITS[axis])
            }
            Press::Step { level, .. } => format!("step size → {}", fmt_step(level)),
        }
    }
}

/// Share of the position tolerance that a plan may be off. The rest is for the rounding of the read-out.
const USE_OF_TOLERANCE: f64 = 0.6;
/// Moves of this size (inches, degrees) count as equally far.
const EQUALLY_FAR: (f64, f64) = (36.0, 90.0);

/// Signed press count per coin for getting within `slack` of `distance` with the fewest presses (breadth-first search).
/// Without `overshoot` every press goes towards the target.
fn min_press_counts(distance: i64, slack: i64, coins: &[i64], overshoot: bool) -> Option<Vec<i64>> {
    let limit = distance.abs() + coins.iter().max()?;
    // For each reached value: the coin that led there and its sign. Index `limit` is zero.
    let mut came: Vec<Option<(usize, i64)>> = vec![None; 2 * limit as usize + 1];
    let at = |v: i64| (v + limit) as usize;
    let mut layer = vec![0i64];
    while !layer.is_empty() {
        // Of all that take this many presses, the closest one.
        if let Some(&end) =
            layer.iter().filter(|v| (*v - distance).abs() <= slack).min_by_key(|v| (*v - distance).abs())
        {
            let (mut counts, mut v) = (vec![0; coins.len()], end);
            while v != 0 {
                let (coin, sign) = came[at(v)]?;
                counts[coin] += sign;
                v -= sign * coins[coin];
            }
            return Some(counts);
        }
        let mut next = vec![];
        for v in layer {
            for (i, c) in coins.iter().enumerate() {
                for sign in if overshoot { [1, -1] } else { [distance.signum(); 2] } {
                    let w = v + sign * c;
                    if w != 0 && w.abs() <= limit && came[at(w)].is_none() {
                        came[at(w)] = Some((i, sign));
                        next.push(w);
                    }
                }
            }
        }
        layer = next;
    }
    None
}

fn step_presses(from: usize, to: usize, plus_larger: bool, out: &mut Vec<Press>) {
    let mut level = from;
    while level != to {
        let finer = to > level;
        level = if finer { level + 1 } else { level - 1 };
        out.push(Press::Step { plus: finer != plus_larger, level });
    }
}

/// Another way to carry out the same move, for when the usual one gets in trouble on the way.
#[derive(Clone, Copy, Debug)]
pub struct Variant {
    /// Place of each axis in the order of the presses with the same step size, instead of the furthest first.
    /// Z ignores both: up is first, down is last.
    order: Option<[usize; 6]>,
    /// May a large step go past the target, if a smaller one back saves presses?
    overshoot: bool,
    /// The largest step size (as a level) each axis may use. Higher levels are smaller steps.
    coarsest: [usize; 6],
}

impl Variant {
    pub const USUAL: Self = Self { order: None, overshoot: true, coarsest: [0; 6] };

    /// The same, with steps no larger than `coarsest` allows.
    pub fn limited(self, coarsest: [usize; 6]) -> Self {
        Self { coarsest, ..self }
    }

    /// All ways but the usual one.
    pub fn others() -> impl Iterator<Item = Self> {
        // As usual, X first, turns first, Y before X, turns first in reverse.
        let fixed = [[0, 1, 2, 3, 4, 5], [3, 4, 5, 0, 1, 2], [1, 0, 2, 3, 4, 5], [4, 3, 5, 2, 1, 0]];
        let orders = [None, Some(fixed[0]), Some(fixed[1]), Some(fixed[2]), Some(fixed[3])];
        [true, false]
            .into_iter()
            .flat_map(move |overshoot| orders.map(|order| Self { order, overshoot, coarsest: [0; 6] }))
            .skip(1)
    }
}

/// Presses taking the read-out from `cur` to `target`, starting with the panel at `panel_level`.
/// The steps only ever get smaller, even if the other way round would save a few step-size changes.
pub fn plan_presses(cur: &Pose, target: &Target, panel_level: usize, s: &Settings) -> Vec<Press> {
    plan_variant(cur, target, panel_level, s, Variant::USUAL)
}

pub fn plan_variant(cur: &Pose, target: &Target, panel_level: usize, s: &Settings, v: Variant) -> Vec<Press> {
    /// Corrections of the turns' aim.
    const AIMS: usize = 3;
    let target = target.map(|t| t.filter(|t| t.is_finite()));
    // Turns are about the WORLD's axes, as the panel turns.
    let Some(mut c) = choose(&to_go(cur, &target), panel_level, s, &v) else { return Vec::new() };
    let mut plan = build(&c, panel_level, s, &v);
    // Turns about different axes do not add up the same in another order, and the plan presses them by step size, not
    // one axis after the other. So see where its turns end, and make up the difference with the smallest turns.
    for _ in 0..AIMS {
        let left = to_go(&end_of(cur, &plan), &target);
        let mut changed = false;
        for a in 3..6 {
            let level = finest(a, s.ang_tol).max(v.coarsest[a]);
            // What is within the tolerance is left, as when there are no turns to aim.
            let left = left[a].filter(|l| l.abs() > s.ang_tol + 1e-6).unwrap_or(0.0);
            let n = (left / step_value(level, a)).round_ties_even() as i64;
            if n == 0 {
                continue;
            }
            if !c.counts.iter().any(|(ax, _)| *ax == a) {
                c.counts.push((a, [0; N_LEVELS]));
            }
            c.counts.iter_mut().find(|(ax, _)| *ax == a).expect("just added").1[level] += n;
            changed = true;
        }
        if !changed {
            break;
        }
        c.levels = (0..N_LEVELS).filter(|&l| c.counts.iter().any(|(_, n)| n[l] != 0)).collect();
        plan = build(&c, panel_level, s, &v);
    }
    plan
}

/// Where the tool is after the presses of `plan`, from `cur`.
pub fn end_of(cur: &Pose, plan: &[Press]) -> Pose {
    plan.iter().fold(*cur, |at, p| match *p {
        Press::Jog { axis, positive, level } => {
            jogged(&at, axis, step_value(level, axis) * if positive { 1.0 } else { -1.0 })
        }
        Press::Step { .. } => at,
    })
}

/// How many presses of each step size, per axis.
struct Choice {
    /// (axis, presses per level)
    counts: Vec<(usize, [i64; N_LEVELS])>,
    /// The step sizes in use, as levels.
    levels: Vec<usize>,
    /// (axis, lattice steps to go, slack)
    deltas: Vec<(usize, i64, i64)>,
}

/// The fewest presses and step-size changes that go `go` along each press axis (see [`to_go`]).
fn choose(go: &[Option<f64>; 6], panel_level: usize, s: &Settings, v: &Variant) -> Option<Choice> {
    let tol = |ax: usize| if ax < 3 { s.pos_tol } else { s.ang_tol };
    let deltas: Vec<(usize, i64, i64)> = (0..6)
        .filter_map(|ax| {
            let d = go[ax]?;
            // For turns in whole degrees, like the read-out: half a degree too far can look like a whole one.
            let (n, slack) = if ax < 3 {
                ((d / lattice(ax)).round_ties_even(), tol(ax) * USE_OF_TOLERANCE / lattice(ax))
            } else {
                (d.round_ties_even() / lattice(ax), tol(ax).floor() / lattice(ax))
            };
            let (n, slack) = (n.round() as i64, (slack + 1e-9) as i64);
            (d.abs() > tol(ax) && n.abs() > slack).then_some((ax, n, slack))
        })
        .collect();
    if deltas.is_empty() {
        return None;
    }

    // Try every range of step sizes; count step-size changes as presses too.
    struct Candidate {
        cost: i64,
        /// (axis, presses per level)
        counts: Vec<(usize, [i64; N_LEVELS])>,
        levels: Vec<usize>,
    }
    let mut best: Option<Candidate> = None;
    let ranges = (0..N_LEVELS).flat_map(|coarse| (coarse..N_LEVELS).map(move |fine| (coarse, fine)));
    'range: for (coarse, fine) in ranges {
        let changes = (panel_level.abs_diff(coarse) + (fine - coarse)) as i64;
        if best.as_ref().is_some_and(|b| changes >= b.cost) {
            continue;
        }
        let mut counts = Vec::new();
        for &(ax, d, slack) in &deltas {
            let fine = fine.min(finest(ax, tol(ax)));
            let coarse = coarse.max(v.coarsest[ax]);
            if coarse > fine {
                continue 'range;
            }
            let coins: Vec<i64> = (coarse..=fine).map(|l| (step_value(l, ax) / lattice(ax)).round() as i64).collect();
            let Some(c) = min_press_counts(d, slack, &coins, v.overshoot) else { continue 'range };
            let mut per_level = [0; N_LEVELS];
            per_level[coarse..=fine].copy_from_slice(&c);
            counts.push((ax, per_level));
        }
        let levels: Vec<usize> = (0..N_LEVELS).filter(|&l| counts.iter().any(|(_, c)| c[l] != 0)).collect();
        let presses: i64 = counts.iter().flat_map(|(_, c)| c).map(|n| n.abs()).sum();
        let (coarse, fine) = (levels[0], levels[levels.len() - 1]);
        let cost = presses + (panel_level.abs_diff(coarse) + (fine - coarse)) as i64;
        if best.as_ref().is_none_or(|b| cost < b.cost) {
            best = Some(Candidate { cost, counts, levels });
        }
    }
    best.map(|b| Choice { counts: b.counts, levels: b.levels, deltas })
}

/// The presses of `c`, by step size from large to small.
fn build(c: &Choice, panel_level: usize, s: &Settings, v: &Variant) -> Vec<Press> {
    let far = |&(ax, n, _): &(usize, i64, i64)| {
        (n as f64 * lattice(ax)).abs() / if ax < 3 { EQUALLY_FAR.0 } else { EQUALLY_FAR.1 }
    };
    let of = |axis: usize| c.deltas.iter().find(|d| d.0 == axis).expect("only axes that move have presses");

    let (mut plan, mut at) = (Vec::new(), panel_level);
    for &level in &c.levels {
        step_presses(at, level, s.step_plus_larger, &mut plan);
        at = level;
        let mut jogs: Vec<(usize, i64)> =
            c.counts.iter().map(|(ax, c)| (*ax, c[level])).filter(|(_, n)| *n != 0).collect();
        // Lift before moving sideways, lower afterwards. Otherwise the furthest first, with the turns together where the
        // furthest of them goes, Xa, Ya, then Za, so that their aim (see `plan_variant`) holds.
        let rank = |ax: usize| c.deltas.iter().filter(|o| far(o) > far(of(ax))).count();
        let turns = c.deltas.iter().filter(|d| d.0 >= 3).map(|d| rank(d.0)).min().unwrap_or(0);
        jogs.sort_by_key(|&(ax, n)| {
            (
                if ax != 2 {
                    1
                } else if n > 0 {
                    0
                } else {
                    2
                },
                v.order.map_or_else(|| if ax < 3 { rank(ax) } else { turns }, |o| o[ax]),
                ax,
            )
        });
        for (axis, n) in jogs {
            let press = Press::Jog { axis, positive: n > 0, level };
            plan.extend(std::iter::repeat_n(press, n.unsigned_abs() as usize));
        }
    }
    plan
}

/// Compact text such as `X+ ×3 @5  ›  Step-  ›  Z- @1`.
pub fn describe_plan(plan: &[Press]) -> String {
    plan.chunk_by(|a, b| match (a, b) {
        (Press::Step { plus: p, .. }, Press::Step { plus: q, .. }) => p == q,
        _ => a == b,
    })
    .map(|g| {
        let mut s = g[0].button().replace('-', "−");
        if g.len() > 1 {
            s += &format!(" ×{}", g.len());
        }
        if let Press::Jog { axis, level, .. } = g[0] {
            s += &format!(" @{}", step_value(level, axis));
        }
        s
    })
    .collect::<Vec<_>>()
    .join("  ›  ")
}

/// Where the spike's tip goes, pressing these from `from` (WORLD, inches): its first place and where each press that
/// moves it leaves it, one axis at a time as the presses go. Turns leave the tip where it is. Also the panel's step size
/// (a level) after them, starting at `level`.
pub fn tip_path(from: &crate::common::Pose, presses: &[Press], level: usize) -> (Vec<[f64; 3]>, usize) {
    let mut at = [from[0], from[1], from[2]];
    let (mut out, mut level) = (vec![at], level);
    for p in presses {
        match *p {
            Press::Step { level: l, .. } => level = l,
            Press::Jog { axis, positive, level: l } => {
                level = l;
                if axis < 3 {
                    at[axis] += step_value(l, axis) * if positive { 1.0 } else { -1.0 };
                    out.push(at);
                }
            }
        }
    }
    (out, level)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::axis_delta;

    #[test]
    fn the_tip_path_follows_the_presses() {
        let presses = [
            Press::Step { plus: true, level: 1 },
            Press::Jog { axis: 0, positive: true, level: 1 },
            Press::Jog { axis: 4, positive: false, level: 1 },
            Press::Jog { axis: 2, positive: false, level: 1 },
        ];
        let (path, level) = tip_path(&[10.0, 0.0, 5.0, 180.0, 0.0, 0.0], &presses, 2);
        let s = step_value(1, 0);
        assert_eq!(path, vec![[10.0, 0.0, 5.0], [10.0 + s, 0.0, 5.0], [10.0 + s, 0.0, 5.0 - s]]);
        assert_eq!(level, 1);
    }

    #[test]
    fn steps_only_get_smaller() {
        let cur = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];
        let targets: [Target; 3] = [
            [Some(48.3), Some(7.2), Some(-10.0), None, Some(20.0), Some(-35.0)],
            [Some(61.3), None, None, None, None, None],
            [Some(20.05), Some(-30.4), None, Some(90.0), None, Some(1.5)],
        ];
        for target in targets {
            for panel_level in 0..N_LEVELS {
                let plan = plan_presses(&cur, &target, panel_level, &Settings::default());
                let jogs: Vec<usize> = plan
                    .iter()
                    .filter_map(|p| if let Press::Jog { level, .. } = p { Some(*level) } else { None })
                    .collect();
                assert!(!jogs.is_empty() && jogs.is_sorted(), "panel at {panel_level}: {}", describe_plan(&plan));
                // It still gets there, turning about the world's axes. Turns in other orders do not quite add up, so
                // like the guide it plans again from where it ends, at most twice.
                let mut at = cur;
                let mut plan = plan;
                for _ in 0..3 {
                    for p in &plan {
                        if let Press::Jog { axis, positive, level } = *p {
                            at = jogged(&at, axis, step_value(level, axis) * if positive { 1.0 } else { -1.0 });
                        }
                    }
                    // The read-out shows whole degrees.
                    at[3..].iter_mut().for_each(|a| *a = a.round());
                    plan = plan_presses(&at, &target, fine_level(&plan, panel_level), &Settings::default());
                }
                for axis in 0..6 {
                    let off = target[axis].map_or(0.0, |t| axis_delta(axis, at[axis], t));
                    let tol = if axis < 3 { 0.15 * USE_OF_TOLERANCE } else { 1.0 };
                    assert!(off.abs() <= tol + 1e-9, "{} is {off} off", AXES[axis]);
                }
            }
        }
    }

    /// The panel's step size after `plan`.
    fn fine_level(plan: &[Press], level: usize) -> usize {
        plan.last().map_or(level, |p| match *p {
            Press::Step { level, .. } | Press::Jog { level, .. } => level,
        })
    }

    fn text(target: Target, panel_level: usize) -> String {
        let cur = [60.0, 0.0, -18.0, 180.0, 0.0, 0.0];
        describe_plan(&plan_presses(&cur, &target, panel_level, &Settings::default()))
    }

    #[test]
    fn the_furthest_axis_goes_first() {
        // Y has further to go than X, and the turn is the longest of all.
        assert_eq!(
            text([Some(72.0), Some(24.0), None, None, None, Some(90.0)], 1),
            "Za+ ×2 @45  ›  Y+ ×2 @12  ›  X+ @12"
        );
        assert_eq!(text([Some(84.0), Some(12.0), None, None, None, None], 1), "X+ ×2 @12  ›  Y+ @12");
        // But with the same step size, the tool is lifted first and lowered last.
        assert_eq!(text([Some(72.0), None, Some(6.0), None, None, None], 1), "Z+ ×2 @12  ›  X+ @12");
        assert_eq!(text([Some(72.0), None, Some(-42.0), None, None, None], 1), "X+ @12  ›  Z− ×2 @12");
    }

    #[test]
    fn only_the_step_sizes_that_are_needed() {
        // 47.95 is close enough to 48.0, so there is no need for 0.05 in steps.
        assert_eq!(text([Some(47.95), None, None, None, None, None], 1), "X− @12");
        assert_eq!(text([None, None, None, None, Some(45.0), None], 1), "Ya+ @45");
        assert_eq!(text([Some(60.1), None, None, None, None, None], 1), "", "within the tolerance already");
        // One more press of a size in use is better than two changes of the size.
        assert_eq!(text([Some(63.0), None, None, None, None, None], 3), "X+ ×3 @1");
    }

    #[test]
    fn planning_is_quick() {
        let t = std::time::Instant::now();
        let n = text([Some(-87.35), Some(93.65), Some(88.85), Some(1.0), Some(87.0), Some(-133.0)], 5).len();
        eprintln!("{:?}", t.elapsed());
        assert!(n > 0 && t.elapsed().as_millis() < 100);
    }

    #[test]
    fn turns_use_no_steps_that_the_read_out_cannot_show() {
        for (tol, finest) in [(1.0, 3), (3.0, 3), (0.5, 4)] {
            let s = Settings { ang_tol: tol, ..Settings::default() };
            for (d, level) in (-179..=180).flat_map(|d| (0..N_LEVELS).map(move |l| (d, l))) {
                // The fine X move makes small steps available.
                for x in [None, Some(60.35)] {
                    let target = [x, None, None, None, None, Some(d as f64)];
                    let plan = plan_presses(&[60.0, 0.0, -18.0, 180.0, 0.0, 0.0], &target, level, &s);
                    let mut end = 0.0;
                    for p in &plan {
                        if let Press::Jog { axis: 5, positive, level } = *p {
                            assert!(level <= finest, "{d}° with tolerance {tol}: {}", describe_plan(&plan));
                            end += step_value(level, 5) * if positive { 1.0 } else { -1.0 };
                        }
                    }
                    // The numbers must be within the tolerance wherever in its degree the robot started.
                    for start in [-0.49, 0.0, 0.49] {
                        let off = axis_delta(5, (start + end).round(), d as f64);
                        assert!(off.abs() <= tol, "{d}° ends {off}° off: {}", describe_plan(&plan));
                    }
                }
            }
        }
    }
}
