//! Fewest jog-panel presses to move the read-out from one pose to another, large steps first. Pure logic.
//!
//! Positions live on a 0.05 in lattice and angles on a 0.1° lattice; every panel step is a "coin" on it.
use crate::common::{AXES, Pose, STEP_LEVELS, Settings, Target, UNITS, axis_delta};
use std::collections::{HashMap, VecDeque};

const N_LEVELS: usize = STEP_LEVELS.len();

pub fn step_value(level: usize, axis: usize) -> f64 {
    if axis < 3 { STEP_LEVELS[level].0 } else { STEP_LEVELS[level].1 }
}

/// Resolution of the panel read-out.
pub fn read_res(axis: usize) -> f64 {
    if axis < 3 { 0.1 } else { 1.0 }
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

/// Signed press count per coin reaching `distance` with the fewest presses (breadth-first search).
fn min_press_counts(distance: i64, coins: &[i64]) -> Option<Vec<i64>> {
    let limit = distance.abs() + coins.iter().max()?;
    let mut prev: HashMap<i64, (i64, usize, i64)> = HashMap::new();
    let mut queue = VecDeque::from([0i64]);
    while let Some(v) = queue.pop_front() {
        if v == distance {
            let (mut counts, mut at) = (vec![0; coins.len()], v);
            while at != 0 {
                let (from, coin, sign) = prev[&at];
                counts[coin] += sign;
                at = from;
            }
            return Some(counts);
        }
        for (i, c) in coins.iter().enumerate() {
            for sign in [1, -1] {
                let w = v + sign * c;
                if w != 0 && w.abs() <= limit && !prev.contains_key(&w) {
                    prev.insert(w, (v, i, sign));
                    queue.push_back(w);
                }
            }
        }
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

/// Presses taking the read-out from `cur` to `target`, starting with the panel at `panel_level`.
/// The steps only ever get smaller, even if the other way round would save a few step-size changes.
pub fn plan_presses(cur: &Pose, target: &Target, panel_level: usize, s: &Settings) -> Vec<Press> {
    let deltas: Vec<(usize, i64)> = (0..6)
        .filter_map(|ax| {
            let d = axis_delta(ax, cur[ax], target[ax].filter(|t| t.is_finite())?);
            let tol = if ax < 3 { s.pos_tol } else { s.ang_tol };
            let n = (d / lattice(ax)).round_ties_even() as i64;
            (d.abs() > tol && n != 0).then_some((ax, n))
        })
        .collect();
    if deltas.is_empty() {
        return Vec::new();
    }

    // Try "use no step coarser than `cutoff`" for every cutoff; count step-size changes as presses too.
    struct Candidate {
        cost: i64,
        /// (axis, presses per level)
        counts: Vec<(usize, [i64; N_LEVELS])>,
        levels: Vec<usize>,
    }
    let mut best: Option<Candidate> = None;
    'cutoff: for cutoff in 0..N_LEVELS {
        let mut counts = Vec::new();
        for &(ax, d) in &deltas {
            let coins: Vec<i64> =
                (cutoff..N_LEVELS).map(|l| (step_value(l, ax) / lattice(ax)).round() as i64).collect();
            let Some(c) = min_press_counts(d, &coins) else { continue 'cutoff };
            let mut per_level = [0; N_LEVELS];
            per_level[cutoff..].copy_from_slice(&c);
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
    let Some(best) = best else { return Vec::new() };

    let (mut plan, mut at) = (Vec::new(), panel_level);
    for &level in &best.levels {
        step_presses(at, level, s.step_plus_larger, &mut plan);
        at = level;
        let mut jogs: Vec<(usize, i64)> =
            best.counts.iter().map(|(ax, c)| (*ax, c[level])).filter(|(_, n)| *n != 0).collect();
        // Lift before moving sideways, lower afterwards.
        jogs.sort_by_key(|&(ax, n)| {
            (
                if ax != 2 {
                    1
                } else if n > 0 {
                    0
                } else {
                    2
                },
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

#[cfg(test)]
mod tests {
    use super::*;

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
                // It still gets there.
                let mut at = cur;
                for p in &plan {
                    if let Press::Jog { axis, positive, level } = *p {
                        at[axis] += step_value(level, axis) * if positive { 1.0 } else { -1.0 };
                    }
                }
                for axis in 0..6 {
                    let off = target[axis].map_or(0.0, |t| axis_delta(axis, at[axis], t));
                    assert!(off.abs() < 0.06, "{} is {off} off", AXES[axis]);
                }
            }
        }
    }
}
