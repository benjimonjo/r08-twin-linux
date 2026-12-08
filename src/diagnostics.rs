//! A text about the app's state to paste into a message when something does not work.
use crate::capture::{Capture, CaptureState};
use crate::common::{AXES, clock, fmt_axis};
use crate::core::Core;
use crate::guide::Level;
use std::fmt::Write;

/// How many of the newest log lines go in.
const LOG_LINES: usize = 40;

#[cfg(not(target_os = "linux"))]
fn os_name() -> String {
    format!("{} {}", std::env::consts::OS, std::env::consts::ARCH)
}

#[cfg(target_os = "linux")]
fn os_name() -> String {
    let text = std::fs::read_to_string("/etc/os-release").unwrap_or_default();
    let field = |key: &str| {
        text.lines().find_map(|l| l.strip_prefix(key)?.strip_prefix('=').map(|v| v.trim_matches('"').to_owned()))
    };
    field("PRETTY_NAME").or_else(|| field("NAME")).unwrap_or_else(|| "unknown Linux".into())
}

fn env(key: &str) -> String {
    std::env::var(key).ok().filter(|v| !v.is_empty()).unwrap_or_else(|| "?".into())
}

fn yes(b: bool) -> &'static str {
    if b { "yes" } else { "no" }
}

/// Everything that helps to find out why something does not work. It names the Discord account, but has no tokens.
pub fn report(core: &Core, install: &str) -> String {
    let now = clock();
    let mut r = String::new();
    let s = &core.settings;
    _ = writeln!(r, "R08 Twin {} ({install})", crate::update::VERSION);
    let kernel = std::fs::read_to_string("/proc/sys/kernel/osrelease").unwrap_or_default();
    _ = writeln!(
        r,
        "System: {}, kernel {}, {} on {}",
        os_name(),
        kernel.trim(),
        env("XDG_CURRENT_DESKTOP"),
        env("XDG_SESSION_TYPE")
    );
    if core.sim.is_some() {
        _ = writeln!(r, "Simulation: yes");
    }

    match &core.plugin {
        Some(p) => {
            let who = if p.account.is_empty() { String::new() } else { format!(" as {}", p.account) };
            _ = writeln!(r, "Plugin: connected{who} on port {}", s.bridge_port);
            _ = writeln!(
                r,
                "  jog panel {}, opens it {}, safe panel {}, role {}, pressing allowed {}",
                yes(p.main),
                yes(p.opens),
                yes(p.safe),
                p.role,
                yes(p.can_press)
            );
            if !p.note.is_empty() {
                _ = writeln!(r, "  note: {}", p.note);
            }
            if !p.video_note.is_empty() {
                _ = writeln!(r, "  picture: {}", p.video_note);
            }
            for st in &p.streams {
                let watching = if st.watching { "open" } else { "not open" };
                _ = writeln!(
                    r,
                    "  stream: {} in {} ({watching}, {} controllers)",
                    st.name,
                    st.channel,
                    st.controllers.len()
                );
            }
        }
        None if core.bridge.is_some() => _ = writeln!(r, "Plugin: waiting on port {}", s.bridge_port),
        None => _ = writeln!(r, "Plugin: not listening on port {} (see the log)", s.bridge_port),
    }
    _ = writeln!(
        r,
        "Vote: {}; vote for myself {}, ask when others control {}",
        core.vote_state(now),
        yes(s.vote_on_go),
        yes(s.warn_controllers)
    );
    let go = core.go_blocker().unwrap_or("nothing");
    _ = writeln!(r, "Press for me is blocked by: {go}");

    let picture = match core.capture.as_ref().map(Capture::state) {
        None | Some(CaptureState::Off) => "none".to_owned(),
        Some(CaptureState::Failed(e)) => format!("failed: {e}"),
        Some(state) => format!("{state:?}").to_lowercase(),
    };
    _ = writeln!(
        r,
        "Picture: {picture}; table marked {}, banner marked {}",
        yes(core.table.is_some()),
        yes(core.banner.is_some())
    );
    let o = &core.obs;
    match o.pose {
        Some(p) => {
            let at: Vec<String> = (0..6).map(|i| format!("{} {}", AXES[i], fmt_axis(i, p[i]))).collect();
            let age = now - o.t_read;
            _ = writeln!(r, "Pose: {} (read {age:.1} s ago)", at.join(" "));
        }
        None => _ = writeln!(r, "Pose: none"),
    }
    let doubtful: Vec<&str> = (0..6).filter(|&i| o.doubtful[i]).map(|i| AXES[i]).collect();
    _ = writeln!(
        r,
        "Reading: “{}”; unsure of {}; jumps held back {}",
        o.raw,
        if doubtful.is_empty() { "nothing".into() } else { doubtful.join(", ") },
        o.held
    );
    let (title, detail) = &core.guide.banner;
    _ = writeln!(r, "Job: {title}{}{detail}", if detail.is_empty() { "" } else { ": " });
    _ = writeln!(
        r,
        "Limits: keep away {}, stop at {}°, warn at {}°; panel step level {}",
        yes(s.limit_stop),
        s.limit_margin,
        s.limit_warn,
        core.guide.panel.level
    );
    let pad = match (&core.pad.error, &core.pad.state) {
        (Some(e), _) => format!("error: {e}"),
        (None, Some(st)) => format!("{} connected", st.name),
        (None, None) => format!("not connected ({} seen)", core.pad.names.len()),
    };
    _ = writeln!(r, "Controller: {pad}; used {}", yes(core.pad_cfg.enabled));

    _ = writeln!(r, "Log, newest last:");
    let skip = core.log.len().saturating_sub(LOG_LINES);
    for l in core.log.iter().skip(skip) {
        let mark = match l.level {
            Level::Info => " ",
            Level::Good => "+",
            Level::Warn => "!",
            Level::Bad => "X",
        };
        _ = writeln!(r, "  {:>3}:{:02} {mark} {}", l.t as u64 / 60, l.t as u64 % 60, l.text);
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::Settings;

    #[test]
    fn the_report_says_what_matters() {
        let mut core = Core::new(Settings::default(), 2);
        core.log(Level::Bad, "Something broke");
        let r = report(&core, "built from source");
        assert!(r.starts_with(&format!("R08 Twin {} (built from source)", crate::update::VERSION)), "{r}");
        for part in ["System: ", "Plugin: not listening on port 42808", "Vote: none", "Pose: none", "X Something broke"]
        {
            assert!(r.contains(part), "{part} missing in\n{r}");
        }
    }
}
