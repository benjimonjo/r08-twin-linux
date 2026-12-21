//! An MCP server, so that an AI can watch and move the robot through the app.
//!
//! `r08-twin --mcp` speaks MCP over stdin and stdout, the way AI clients start local servers. It passes each tool call
//! to the open app over `control.sock` in the settings folder, one connection per call, and the app carries it out on
//! the robot's core: the same planning, joint-limit checks and pressing as "Press for me". Moves are refused until the
//! user allows them in the app's settings; stop and abort always work.

use crate::common::*;
use crate::config::Waypoint;
use crate::core::{Core, SharedCore};
use crate::guide::{Level, Mode};
use crate::ipc::{UnixListener, UnixStream};
use crate::limits;
use crate::planner::describe_plan;
use crate::reader::{Frame, OtherState};
use serde_json::{Value, json};
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The MCP version this server speaks, if the client asks for one it does not know.
const PROTOCOL: &str = "2025-06-18";
/// The longest a move may be waited for.
const MOST_WAIT_S: f64 = 600.0;
/// Axis names in tool arguments, in the panel's order.
const KEYS: [&str; 6] = ["x", "y", "z", "xa", "ya", "za"];

/// Where the open app listens for tool calls.
pub fn socket(dir: &Path) -> PathBuf {
    dir.join("control.sock")
}

fn axes_schema(extra: Value) -> Value {
    let mut props = serde_json::Map::new();
    for (i, k) in KEYS.iter().enumerate() {
        let what = if i < 3 { "inches" } else { "degrees" };
        props.insert(
            (*k).into(),
            json!({"type": "number", "description": format!("{} in {what}, as the panel shows it", AXES[i])}),
        );
    }
    props.insert(
        "relative".into(),
        json!({"type": "boolean", "description": "The numbers are changes from the pose now, not the pose to reach"}),
    );
    props.insert(
        "waypoint".into(),
        json!({"type": "string", "description": "Go to this saved waypoint instead of giving numbers"}),
    );
    if let Value::Object(more) = extra {
        props.extend(more);
    }
    json!({"type": "object", "properties": props})
}

/// The tools, as tools/list gives them.
pub fn tools() -> Value {
    json!([
        {
            "name": "get_status",
            "description": "What the robot and the app are doing: the pose read from the stream, the model's joint \
                angles, whether the robot is moving, the panel's step, the running move, whether a move can start now \
                and why not, and whether moves by AI tools are allowed.",
            "inputSchema": {"type": "object", "properties": {}},
            "annotations": {"readOnlyHint": true}
        },
        {
            "name": "check_move",
            "description": "Plan a move without making it: the panel presses it takes and how close the joints come \
                to their limits. Give any of x, y, z (inches) and xa, ya, za (degrees); axes left out stay as they \
                are. Or give a waypoint's name.",
            "inputSchema": axes_schema(json!({})),
            "annotations": {"readOnlyHint": true}
        },
        {
            "name": "move_to",
            "description": "Move the robot by pressing the jog panel's buttons, as the app's Press for me does. Give \
                any of x, y, z (inches) and xa, ya, za (degrees), absolute or relative; axes left out stay as they \
                are. Or give a waypoint's name. The move is planned and checked against the robot's joint limits and \
                reach box first, and refused if it comes too close. It is a real industrial robot outdoors: move in \
                small, checked steps and look at get_status between moves. Only works when the user has allowed \
                moves by AI tools in the app's settings.",
            "inputSchema": axes_schema(json!({
                "wait": {"type": "boolean", "description": "Wait until the move ends (default true)"},
                "timeout_s": {"type": "number", "description": "How long to wait at most, in seconds (default 180, at most 600)"},
                "allow_others": {"type": "boolean", "description": "Move even though others in the stream's voice channel have the controller role too. Only when the user said so."}
            })),
            "annotations": {"destructiveHint": true}
        },
        {
            "name": "list_waypoints",
            "description": "The waypoints saved in the app, with their poses.",
            "inputSchema": {"type": "object", "properties": {}},
            "annotations": {"readOnlyHint": true}
        },
        {
            "name": "stop",
            "description": "Stop the running move after the press it is on. The robot stays where it gets to.",
            "inputSchema": {"type": "object", "properties": {}}
        },
        {
            "name": "abort",
            "description": "Stop the running move and press the panel's Abort button, which stops the robot at once.",
            "inputSchema": {"type": "object", "properties": {}}
        },
        {
            "name": "get_log",
            "description": "The app's latest log lines: what moves did, refusals, warnings.",
            "inputSchema": {"type": "object", "properties": {
                "lines": {"type": "integer", "description": "How many, newest last (default 20, at most 200)"}
            }},
            "annotations": {"readOnlyHint": true}
        },
        {
            "name": "get_snapshot",
            "description": "A picture of the robot's stream as the app sees it now, with the pose read at that moment. \
                The stream's numbers panel can be newer than the rest of the picture.",
            "inputSchema": {"type": "object", "properties": picture_schema(json!({}))},
            "annotations": {"readOnlyHint": true}
        },
        {
            "name": "watch_video",
            "description": "Pictures of the robot's stream over a few seconds, each with its time and the pose read \
                then. Call it while a move runs (move_to waits, so start the move from another call) to see the arm \
                move. At most 24 pictures.",
            "inputSchema": {"type": "object", "properties": picture_schema(json!({
                "seconds": {"type": "number", "description": "How long to watch (default 4, at most 20)"},
                "fps": {"type": "number", "description": "Pictures a second (default 2, at most 5)"}
            }))},
            "annotations": {"readOnlyHint": true}
        }
    ])
}

/// The arguments the picture tools share, and `extra`.
fn picture_schema(mut extra: Value) -> Value {
    extra["width"] = json!({"type": "integer", "description":
        "Width of each picture in pixels (default 1280 for a snapshot and 640 for video, at most 1920)"});
    extra["crop"] = json!({"type": "array", "items": {"type": "number"}, "minItems": 4, "maxItems": 4, "description":
        "Only this part of the picture: [x, y, width, height] as shares of the whole, 0 to 1; [0, 0, 1, 1] is all"});
    extra
}

const INSTRUCTIONS: &str = "Controls a FANUC R-2000iA robot arm outdoors, which is shared with others over a Discord \
stream, through the R08 Twin app. Positions are the jog panel's: X, Y, Z in inches and Xa, Ya, Za in degrees. Look at \
get_status first, plan with check_move, then move_to in small steps. Use abort at once if anything looks wrong. \
get_snapshot and watch_video show the stream's picture.";

// ---------------------------------------------------------------------------------------------------------------------
// The stdio side, in `r08-twin --mcp`.

/// Serve MCP on stdin and stdout until stdin closes. Tool calls go to the app whose settings are in `dir`; each runs
/// on its own thread, so that stop and abort get through while a move is waited for.
pub fn serve_stdio(dir: &Path) -> anyhow::Result<()> {
    let out = Arc::new(Mutex::new(std::io::stdout()));
    let send = |out: &Mutex<std::io::Stdout>, msg: Value| {
        let mut o = out.lock().unwrap();
        let _ = writeln!(o, "{msg}");
        let _ = o.flush();
    };
    for line in std::io::stdin().lock().lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let msg: Value = match serde_json::from_str(&line) {
            Ok(v) => v,
            Err(e) => {
                let err = json!({"code": -32700, "message": format!("not JSON: {e}")});
                send(&out, json!({"jsonrpc": "2.0", "id": null, "error": err}));
                continue;
            }
        };
        // Notifications and answers to requests of ours need no answer.
        let (Some(id), Some(method)) = (msg.get("id").cloned(), msg["method"].as_str()) else { continue };
        let reply = |result: Value| json!({"jsonrpc": "2.0", "id": id, "result": result});
        match method {
            "initialize" => {
                let asked = msg["params"]["protocolVersion"].as_str().unwrap_or(PROTOCOL);
                let version =
                    if ["2024-11-05", "2025-03-26", "2025-06-18"].contains(&asked) { asked } else { PROTOCOL };
                send(
                    &out,
                    reply(json!({
                        "protocolVersion": version,
                        "capabilities": {"tools": {}},
                        "serverInfo": {"name": "r08-twin", "version": env!("CARGO_PKG_VERSION")},
                        "instructions": INSTRUCTIONS
                    })),
                );
            }
            "ping" => send(&out, reply(json!({}))),
            "tools/list" => send(&out, reply(json!({"tools": tools()}))),
            "tools/call" => {
                let (out, dir) = (out.clone(), dir.to_owned());
                let name = msg["params"]["name"].as_str().unwrap_or("").to_owned();
                let args = msg["params"]["arguments"].clone();
                std::thread::spawn(move || {
                    let (content, error) = match call_app_content(&dir, &name, &args) {
                        Ok(c) => (c, false),
                        Err(t) => (vec![json!({"type": "text", "text": t})], true),
                    };
                    let result = json!({"content": content, "isError": error});
                    send(&out, json!({"jsonrpc": "2.0", "id": id, "result": result}));
                });
            }
            _ => {
                let err = json!({"code": -32601, "message": format!("no method {method}")});
                send(&out, json!({"jsonrpc": "2.0", "id": id, "error": err}));
            }
        }
    }
    Ok(())
}

/// Pass one tool call to the open app; its answer as text.
pub fn call_app(dir: &Path, tool: &str, args: &Value) -> Result<String, String> {
    let content = call_app_content(dir, tool, args)?;
    Ok(content.iter().filter_map(|c| c["text"].as_str()).collect::<Vec<_>>().join("\n"))
}

/// Pass one tool call to the open app; its answer as MCP content: text, and pictures.
pub fn call_app_content(dir: &Path, tool: &str, args: &Value) -> Result<Vec<Value>, String> {
    let mut s = UnixStream::connect(socket(dir))
        .map_err(|_| "R08 Twin is not open (or is too old to take AI tools). Ask the user to open it.".to_owned())?;
    let _ = s.set_write_timeout(Some(Duration::from_secs(5)));
    let _ = s.set_read_timeout(Some(Duration::from_secs_f64(MOST_WAIT_S + 30.0)));
    let ask = json!({"tool": tool, "args": args});
    writeln!(s, "{ask}").map_err(|e| format!("could not reach R08 Twin: {e}"))?;
    let mut line = String::new();
    BufReader::new(&s).read_line(&mut line).map_err(|e| format!("R08 Twin did not answer: {e}"))?;
    let answer: Value = serde_json::from_str(&line).map_err(|_| "R08 Twin closed while answering".to_owned())?;
    let text = answer["text"].as_str().unwrap_or("").to_owned();
    if answer["error"].as_bool().unwrap_or(true) {
        return Err(text);
    }
    // An app from before pictures answers with text only.
    Ok(match answer["content"].as_array() {
        Some(c) => c.clone(),
        None => vec![json!({"type": "text", "text": text})],
    })
}

// ---------------------------------------------------------------------------------------------------------------------
// The app's side.

/// Take tool calls on `control.sock` in `dir`. Only the copy holding the settings' lock does this, so a socket left
/// behind by one that crashed is its own to replace. `waypoints` is kept up to date by the window.
pub fn listen(dir: &Path, core: SharedCore, waypoints: Arc<Mutex<Vec<Waypoint>>>) -> std::io::Result<()> {
    let path = socket(dir);
    let _ = std::fs::remove_file(&path);
    let listener = UnixListener::bind(&path)?;
    // Only this user may move the robot.
    crate::ipc::owner_only(&path)?;
    std::thread::Builder::new().name("mcp".into()).spawn(move || {
        for s in listener.incoming().flatten() {
            let (core, waypoints) = (core.clone(), waypoints.clone());
            std::thread::spawn(move || {
                let mut line = String::new();
                let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
                if BufReader::new(&s).read_line(&mut line).is_err() {
                    return;
                }
                let ask: Value = serde_json::from_str(&line).unwrap_or_default();
                let wps = waypoints.lock().unwrap().clone();
                let answer = match handle_content(&core, &wps, ask["tool"].as_str().unwrap_or(""), &ask["args"]) {
                    Ok(content) => json!({"content": content, "error": false}),
                    Err(text) => json!({"text": text, "error": true}),
                };
                let _ = writeln!(&s, "{answer}");
            });
        }
    })?;
    Ok(())
}

/// Carry out one tool call, for an answer that can hold pictures as well as text.
pub fn handle_content(
    core: &SharedCore,
    waypoints: &[Waypoint],
    tool: &str,
    args: &Value,
) -> Result<Vec<Value>, String> {
    match tool {
        "get_snapshot" => snapshot(core, args),
        "watch_video" => watch_video(core, args),
        _ => handle(core, waypoints, tool, args).map(|text| vec![json!({"type": "text", "text": text})]),
    }
}

/// Carry out one tool call. Err is a refusal or failure, said for the AI.
pub fn handle(core: &SharedCore, waypoints: &[Waypoint], tool: &str, args: &Value) -> Result<String, String> {
    match tool {
        "get_status" => Ok(status(&core.lock().unwrap())),
        "check_move" => {
            let c = core.lock().unwrap();
            let (pose, target) = target_of(&c, waypoints, args)?;
            let plan = plan_for(&c, &pose, &target);
            Ok(describe(&plan, &target))
        }
        "move_to" => move_to(core, waypoints, args),
        "list_waypoints" => Ok(if waypoints.is_empty() {
            "No waypoints are saved.".into()
        } else {
            waypoints.iter().map(|w| format!("“{}”: {}", w.name, pose_text(&w.pose))).collect::<Vec<_>>().join("\n")
        }),
        "stop" => {
            let mut c = core.lock().unwrap();
            if !c.guide.active() {
                return Ok("Nothing is running.".into());
            }
            c.log(Level::Info, "AI tool: stop.");
            c.stop_job();
            Ok("Stopped. The robot ends the press it is on and stays there.".into())
        }
        "abort" => {
            let mut c = core.lock().unwrap();
            c.log(Level::Warn, "AI tool: abort.");
            c.abort();
            Ok("Abort pressed on the panel, and the running move stopped.".into())
        }
        "get_log" => {
            let n = args["lines"].as_u64().unwrap_or(20).clamp(1, 200) as usize;
            let c = core.lock().unwrap();
            let lines: Vec<String> =
                c.log.iter().rev().take(n).rev().map(|l| format!("{:.0} s  {:?}: {}", l.t, l.level, l.text)).collect();
            Ok(if lines.is_empty() { "The log is empty.".into() } else { lines.join("\n") })
        }
        _ => Err(format!("There is no tool “{tool}”.")),
    }
}

fn axis_text(i: usize, v: f64) -> String {
    let gap = if i < 3 { " " } else { "" };
    format!("{} {}{gap}{}", AXES[i], fmt_axis(i, v), UNITS[i])
}

fn pose_text(p: &Pose) -> String {
    (0..6).map(|i| axis_text(i, p[i])).collect::<Vec<_>>().join(", ")
}

fn status(c: &Core) -> String {
    let now = clock();
    let mut out = Vec::new();
    if c.sim.is_some() {
        out.push("Simulated robot: nothing is sent to the real one.".to_owned());
    }
    out.push(match c.obs.pose {
        Some(p) if c.obs.fresh(now) => format!("Pose: {}", pose_text(&p)),
        Some(p) => format!("Pose (not read for {:.0} s): {}", now - c.obs.t_read, pose_text(&p)),
        None => "Pose: not read from the stream.".into(),
    });
    if let Some(l) = c.live.as_ref().filter(|l| l.reachable()) {
        let j: Vec<String> = (0..6).map(|i| format!("J{} {:+.1}°", i + 1, l.q[i].to_degrees())).collect();
        out.push(format!("Joints, from the model: {}", j.join(", ")));
    }
    if let Some(n) = &c.near_limit {
        out.push(format!("Near a limit: {}", n.text()));
    }
    out.push(
        match (c.obs.busy, c.obs.banner_other) {
            (_, Some(OtherState::Locked)) => "Robot: locked",
            (_, Some(OtherState::PowerOff)) => "Robot: powered off",
            (_, Some(OtherState::Unknown)) => "Robot: in another state (see the stream)",
            (Some(true), _) => "Robot: moving",
            (Some(false), _) => "Robot: idle",
            (None, _) => "Robot: state not read",
        }
        .into(),
    );
    let (inches, degrees) = STEP_LEVELS[c.guide.panel.level.min(STEP_LEVELS.len() - 1)];
    out.push(format!("Panel step: {inches} in / {degrees}°"));
    let (title, detail) = &c.guide.banner;
    if c.guide.active() {
        let (i, n) = c.guide.progress();
        let paused = if c.guide.paused() { ", paused" } else { "" };
        out.push(format!("Move: running, press {} of {n}{paused}. {title}: {detail}", (i + 1).min(n)));
    } else {
        out.push("Move: none running.".into());
        if !detail.is_empty() {
            out.push(format!("Last: {title}: {detail}"));
        }
    }
    out.push(match c.move_blocker() {
        Some(why) => format!("A move cannot start now: {why}"),
        None => "A move can start now.".into(),
    });
    let others = c.other_controllers();
    if !others.is_empty() {
        out.push(format!("Others with the controller role in the voice chat: {}", others.join(", ")));
    }
    out.push(if c.settings.mcp_moves {
        "Moves by AI tools: allowed.".into()
    } else {
        "Moves by AI tools: off. The user can allow them in R08 Twin's settings.".into()
    });
    out.join("\n")
}

/// The pose now and the target the arguments give.
fn target_of(c: &Core, waypoints: &[Waypoint], args: &Value) -> Result<(Pose, Target), String> {
    let pose = c.obs.pose.filter(|_| c.obs.fresh(clock())).ok_or(
        "The robot's pose is not being read from the stream, so no move can be planned. See get_status.".to_owned(),
    )?;
    let given: Vec<(usize, f64)> =
        KEYS.iter().enumerate().filter_map(|(i, k)| args[*k].as_f64().map(|v| (i, v))).collect();
    if let Some(name) = args["waypoint"].as_str() {
        if !given.is_empty() {
            return Err("Give a waypoint or numbers, not both.".into());
        }
        let w = waypoints.iter().find(|w| w.name == name).ok_or(format!("There is no waypoint “{name}”."))?;
        return Ok((pose, w.pose.map(Some)));
    }
    if given.is_empty() {
        return Err("Give at least one of x, y, z, xa, ya, za, or a waypoint.".into());
    }
    if given.iter().any(|(_, v)| !v.is_finite()) {
        return Err("The numbers must be finite.".into());
    }
    let relative = args["relative"].as_bool().unwrap_or(false);
    let mut target: Target = [None; 6];
    for (i, v) in given {
        target[i] = Some(if relative { pose[i] + v } else { v });
    }
    Ok((pose, target))
}

fn plan_for(c: &Core, pose: &Pose, target: &Target) -> limits::Plan {
    let near = c.live.as_ref().filter(|l| l.reachable()).map(|l| l.q);
    limits::plan(pose, target, c.guide.panel.level, &c.settings, near.as_ref())
}

fn target_text(t: &Target) -> String {
    let parts: Vec<String> = (0..6).filter_map(|i| t[i].map(|v| axis_text(i, v))).collect();
    parts.join(", ")
}

fn describe(plan: &limits::Plan, target: &Target) -> String {
    if plan.presses.is_empty() {
        return format!("Already at {}.", target_text(target));
    }
    let mut out =
        format!("To {}: {} presses ({}).", target_text(target), plan.presses.len(), describe_plan(&plan.presses));
    out += &match &plan.check {
        None => " The joints cannot be checked: the model cannot reach the pose the robot is in.".into(),
        Some(c) => match &c.stop {
            Some(why) => format!(" Refused: {}.", why.trim_end_matches('.')),
            None => format!(" Closest to a limit: {}.", c.nearest.text()),
        },
    };
    out
}

fn move_to(core: &SharedCore, waypoints: &[Waypoint], args: &Value) -> Result<String, String> {
    let started = {
        let mut c = core.lock().unwrap();
        if !c.settings.mcp_moves {
            return Err("Moves by AI tools are off. The user can allow them in R08 Twin's settings (the cog), under \
                        AI tools."
                .into());
        }
        if c.guide.active() {
            return Err("A move is already running. Wait for it (get_status), or stop it first.".into());
        }
        if let Some(why) = c.move_blocker() {
            return Err(format!("A move cannot start: {why}"));
        }
        let others = c.other_controllers();
        if !others.is_empty() && !args["allow_others"].as_bool().unwrap_or(false) {
            return Err(format!(
                "Not moving: {} in the stream's voice channel {} the controller role too and may be moving the robot. \
                 Ask the user first.",
                others.join(", "),
                if others.len() == 1 { "has" } else { "have" }
            ));
        }
        let (pose, target) = target_of(&c, waypoints, args)?;
        let plan = plan_for(&c, &pose, &target);
        if plan.presses.is_empty() {
            return Ok(format!("Already at {}.", target_text(&target)));
        }
        // Moves by AI tools keep to the limits even where the user turned that off for their own.
        match &plan.check {
            None => {
                return Err("Not moving: the model cannot reach the pose the robot is in, so the joint limits cannot \
                            be checked."
                    .into());
            }
            Some(check) => {
                if let Some(why) = &check.stop {
                    return Err(format!("Not moving: {}.", why.trim_end_matches('.')));
                }
            }
        }
        let what = target_text(&target);
        c.log(Level::Info, format!("AI tool: moving to {what}."));
        c.next_by = Some("an AI tool");
        c.start_job(target, Mode::Auto);
        if !c.guide.active() {
            let (title, detail) = &c.guide.banner;
            return Err(format!("The move did not start. {title}: {detail}"));
        }
        format!("Started the move to {what}: {} presses.", plan.presses.len())
    };
    if !args["wait"].as_bool().unwrap_or(true) {
        return Ok(format!("{started} Look at get_status for how it goes."));
    }
    let wait = args["timeout_s"].as_f64().unwrap_or(180.0).clamp(1.0, MOST_WAIT_S);
    let since = Instant::now();
    while since.elapsed().as_secs_f64() < wait {
        std::thread::sleep(Duration::from_millis(200));
        let c = core.lock().unwrap();
        let (title, detail) = c.guide.banner.clone();
        if !c.guide.active() {
            let pose = c.obs.pose.map_or("not read".into(), |p| pose_text(&p));
            return if title == "Target reached" {
                Ok(format!("{title}: {detail}. Pose: {pose}."))
            } else {
                Err(format!("The move ended without reaching the target. {title}: {detail}. Pose: {pose}."))
            };
        }
        if c.guide.paused() && title == "Needs attention" {
            return Err(format!(
                "The move needs attention and is paused: {detail}. Use stop to end it, or ask the user."
            ));
        }
    }
    Ok(format!("{started} Still moving after {wait:.0} s; look at get_status."))
}

// ---------------------------------------------------------------------------------------------------------------------
// Pictures of the stream.

/// How long the whole picture keeps coming from Discord after a picture tool asked for it, and how long a tool waits
/// for one.
const WHOLE_FOR: Duration = Duration::from_secs(5);
const PICTURE_WAIT: Duration = Duration::from_secs(5);
/// The most pictures one watch_video call gives.
const MOST_PICTURES: usize = 24;

/// A whole picture of the stream, when it came, and what was read at that moment.
struct Shot {
    frame: Arc<Frame>,
    at: Instant,
    pose: Option<Pose>,
    busy: Option<bool>,
    other: Option<OtherState>,
}

/// The first whole picture that came at `since` or later, waiting up to `wait` for it.
fn next_picture(core: &SharedCore, since: Instant, wait: Duration) -> Result<Shot, String> {
    let until = Instant::now() + wait;
    loop {
        {
            let mut c = core.lock().unwrap();
            // From Discord, only the numbers come unless the whole picture is asked for.
            c.tool_whole_until = Some(Instant::now() + WHOLE_FOR);
            let Some(cap) = c.capture.as_ref().filter(|_| c.sim.is_none()) else {
                return Err("R08 Twin is not watching the robot's stream, so there is no picture. Ask the user to \
                            start reading the stream in the app."
                    .into());
            };
            if let Some(frame) = cap.whole_frame(since) {
                let at = cap.whole_at().unwrap_or_else(Instant::now);
                let pose = c.obs.pose.filter(|_| c.obs.fresh(clock()));
                return Ok(Shot { frame, at, pose, busy: c.obs.busy, other: c.obs.banner_other });
            }
        }
        if Instant::now() >= until {
            return Err(format!(
                "No whole picture of the stream came in {:.0} s. The stream may be stalled; see get_status.",
                wait.as_secs_f64()
            ));
        }
        std::thread::sleep(Duration::from_millis(20));
    }
}

/// The part of the picture `crop` names, as [x, y, width, height] in pixels.
fn crop_of(args: &Value, w: usize, h: usize) -> Result<[u32; 4], String> {
    let Some(c) = args.get("crop").filter(|c| !c.is_null()) else { return Ok([0, 0, w as u32, h as u32]) };
    let v: Vec<f64> = c.as_array().map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
    let [x, y, cw, ch] = v[..] else { return Err("crop is four numbers: [x, y, width, height], from 0 to 1.".into()) };
    if !(0.0..1.0).contains(&x)
        || !(0.0..1.0).contains(&y)
        || cw <= 0.0
        || ch <= 0.0
        || x + cw > 1.0001
        || y + ch > 1.0001
    {
        return Err("crop must lie inside the picture: x and y from 0, width and height above 0, and x + width and \
                    y + height at most 1."
            .into());
    }
    let px = |f: f64, n: usize| ((f * n as f64).round() as u32).min(n as u32);
    let (left, top) = (px(x, w), px(y, h));
    Ok([left, top, px(x + cw, w).saturating_sub(left).max(1), px(y + ch, h).saturating_sub(top).max(1)])
}

/// The picture as MCP image content: cropped, scaled down to `width` when wider, as PNG.
fn picture_content(frame: &Frame, [x, y, w, h]: [u32; 4], width: u32) -> Result<(Value, [u32; 2]), String> {
    use base64::Engine;
    let rgb = frame.bgra.chunks_exact(4).flat_map(|p| [p[2], p[1], p[0]]).collect();
    let img = image::RgbImage::from_raw(frame.w as u32, frame.h as u32, rgb).ok_or("the picture is damaged")?;
    let mut img = image::DynamicImage::from(img).crop_imm(x, y, w, h);
    if img.width() > width {
        let height = ((img.height() as f64 * width as f64 / img.width() as f64).round() as u32).max(1);
        img = img.resize_exact(width, height, image::imageops::FilterType::Triangle);
    }
    let size = [img.width(), img.height()];
    let mut png = std::io::Cursor::new(Vec::new());
    img.write_to(&mut png, image::ImageFormat::Png).map_err(|e| format!("could not make the picture: {e}"))?;
    let data = base64::engine::general_purpose::STANDARD.encode(png.into_inner());
    Ok((json!({"type": "image", "data": data, "mimeType": "image/png"}), size))
}

/// What was read when a picture came.
fn shot_text(s: &Shot) -> String {
    let pose = s.pose.map_or("pose not read".to_owned(), |p| pose_text(&p));
    let state = match s.busy {
        Some(true) => "moving",
        Some(false) => "idle",
        None => s.other.map_or("state not read", OtherState::words),
    };
    format!("{pose}; robot {state}")
}

fn width_arg(args: &Value, default: u32) -> u32 {
    args["width"].as_u64().map_or(default, |w| w.clamp(64, 1920) as u32)
}

fn snapshot(core: &SharedCore, args: &Value) -> Result<Vec<Value>, String> {
    // One that came after the call: an older whole picture would have newer numbers pasted into it.
    let shot = next_picture(core, Instant::now(), PICTURE_WAIT)?;
    let crop = crop_of(args, shot.frame.w, shot.frame.h)?;
    let (image, [w, h]) = picture_content(&shot.frame, crop, width_arg(args, 1280))?;
    let text = format!(
        "The stream's picture, {}×{} of the whole {}×{}, {:.1} s old. Read then: {}.",
        w,
        h,
        shot.frame.w,
        shot.frame.h,
        shot.at.elapsed().as_secs_f64(),
        shot_text(&shot)
    );
    Ok(vec![json!({"type": "text", "text": text}), image])
}

fn watch_video(core: &SharedCore, args: &Value) -> Result<Vec<Value>, String> {
    let seconds = args["seconds"].as_f64().unwrap_or(4.0).clamp(0.5, 20.0);
    let mut fps = args["fps"].as_f64().unwrap_or(2.0).clamp(0.2, 5.0);
    if seconds * fps > MOST_PICTURES as f64 {
        fps = MOST_PICTURES as f64 / seconds;
    }
    let count = ((seconds * fps).floor() as usize).clamp(1, MOST_PICTURES);
    let width = width_arg(args, 640);
    let start = Instant::now();
    let mut shots: Vec<Shot> = Vec::new();
    let mut missed = 0;
    for i in 0..count {
        let due = start + Duration::from_secs_f64(i as f64 / fps);
        if let Some(wait) = due.checked_duration_since(Instant::now()) {
            std::thread::sleep(wait);
        }
        // A newer picture than the one before, so that none is given twice.
        let early = due - Duration::from_secs_f64(0.5 / fps);
        let since = shots.last().map_or(early, |s| (s.at + Duration::from_millis(1)).max(early));
        match next_picture(core, since, Duration::from_secs_f64((1.0 / fps).max(1.0))) {
            Ok(s) => shots.push(s),
            Err(e) if shots.is_empty() && i + 1 == count => return Err(e),
            Err(_) => missed += 1,
        }
    }
    if shots.is_empty() {
        return Err(
            "No whole picture of the stream came while watching. The stream may be stalled; see get_status.".into()
        );
    }
    let first = shots[0].at;
    let mut lines = vec![format!(
        "{} pictures of the stream over {:.1} s{}. Each is labelled with when it came, from the first, and what was \
         read then; the numbers panel in the picture can be newer than the rest of it.",
        shots.len(),
        shots.last().unwrap().at.duration_since(first).as_secs_f64(),
        if missed > 0 { format!(" ({missed} came too late and were left out)") } else { String::new() }
    )];
    let mut content = Vec::new();
    for (n, s) in shots.iter().enumerate() {
        let crop = crop_of(args, s.frame.w, s.frame.h)?;
        let (image, _) = picture_content(&s.frame, crop, width)?;
        let label =
            format!("Picture {} at +{:.2} s: {}.", n + 1, s.at.duration_since(first).as_secs_f64(), shot_text(s));
        lines.push(label.clone());
        content.push(json!({"type": "text", "text": label}));
        content.push(image);
    }
    content.insert(0, json!({"type": "text", "text": lines[0].clone()}));
    Ok(content)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::{pose_to_target, solve_seen};
    use crate::sim::Sim;

    const START: Pose = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];

    fn rig(moves: bool) -> SharedCore {
        let mut s = Settings { mcp_moves: moves, measure_delay: false, motion_wait: 1.0, ..Settings::default() };
        s.settle = 0.2;
        let mut c = Core::new(s, 2);
        c.sim = Some(Sim::new(START, 2));
        let core = Arc::new(Mutex::new(c));
        let c = core.clone();
        std::thread::spawn(move || {
            let mut solved = None;
            loop {
                {
                    let mut c = c.lock().unwrap();
                    c.tick(clock());
                    // As the app's own thread does: the joints for the pose read.
                    if let Some(p) = c.obs.pose.filter(|p| solved != Some(*p)) {
                        solved = Some(p);
                        c.set_live(solve_seen(&pose_to_target(&p), None));
                    }
                }
                std::thread::sleep(Duration::from_millis(20));
            }
        });
        // The simulated robot's pose is read after its first tick.
        while core.lock().unwrap().live.is_none() {
            std::thread::sleep(Duration::from_millis(20));
        }
        core
    }

    #[test]
    fn the_tools_are_listed_with_schemas() {
        let tools = tools();
        let names: Vec<&str> = tools.as_array().unwrap().iter().map(|t| t["name"].as_str().unwrap()).collect();
        assert_eq!(
            names,
            [
                "get_status",
                "check_move",
                "move_to",
                "list_waypoints",
                "stop",
                "abort",
                "get_log",
                "get_snapshot",
                "watch_video"
            ]
        );
        assert!(tools.as_array().unwrap().iter().all(|t| t["inputSchema"]["type"] == "object"));
    }

    #[test]
    fn moves_are_refused_until_the_user_allows_them() {
        let core = rig(false);
        let status = handle(&core, &[], "get_status", &json!({})).unwrap();
        assert!(status.contains("Moves by AI tools: off"), "{status}");
        let err = handle(&core, &[], "move_to", &json!({"x": 1.0, "relative": true})).unwrap_err();
        assert!(err.contains("off"), "{err}");
        // Planning is still allowed.
        let plan = handle(&core, &[], "check_move", &json!({"x": 1.0, "relative": true})).unwrap();
        assert!(plan.contains("presses"), "{plan}");
    }

    #[test]
    fn a_move_goes_to_its_target_and_one_past_the_limits_is_refused() {
        let core = rig(true);
        let done = handle(&core, &[], "move_to", &json!({"x": 1.0, "relative": true, "timeout_s": 60})).unwrap();
        assert!(done.starts_with("Target reached"), "{done}");
        let x = core.lock().unwrap().obs.pose.unwrap()[0];
        assert!((x - (START[0] + 1.0)).abs() < 0.2, "at X {x}");
        // Far beyond the reach box and the joint limits.
        let err = handle(&core, &[], "move_to", &json!({"x": 400.0})).unwrap_err();
        assert!(err.starts_with("Not moving"), "{err}");
        let wps = [Waypoint { name: "home".into(), pose: START }];
        let back = handle(&core, &wps, "move_to", &json!({"waypoint": "home", "timeout_s": 60})).unwrap();
        assert!(back.starts_with("Target reached"), "{back}");
        assert!(handle(&core, &wps, "list_waypoints", &json!({})).unwrap().contains("“home”"));
    }

    /// A core watching a still picture: a red left half and a blue right half, 200 × 100.
    fn watching() -> SharedCore {
        let bgra =
            (0..100 * 200).flat_map(|i| if i % 200 < 100 { [0, 0, 255, 255] } else { [255, 0, 0, 255] }).collect();
        let mut c = Core::new(Settings::default(), 2);
        c.capture = Some(crate::capture::Capture::still(Frame { w: 200, h: 100, bgra }));
        Arc::new(Mutex::new(c))
    }

    fn image_of(content: &Value) -> image::RgbImage {
        use base64::Engine;
        assert_eq!(content["type"], "image");
        assert_eq!(content["mimeType"], "image/png");
        let png = base64::engine::general_purpose::STANDARD.decode(content["data"].as_str().unwrap()).unwrap();
        image::load_from_memory(&png).unwrap().to_rgb8()
    }

    #[test]
    fn a_snapshot_is_the_streams_picture_cropped_and_scaled() {
        let core = watching();
        let all = handle_content(&core, &[], "get_snapshot", &json!({})).unwrap();
        assert!(all[0]["text"].as_str().unwrap().contains("200×100"), "{}", all[0]);
        let img = image_of(&all[1]);
        assert_eq!(img.dimensions(), (200, 100));
        assert_eq!(img.get_pixel(10, 50).0, [255, 0, 0]);
        // The right half only, half as wide.
        let right =
            handle_content(&core, &[], "get_snapshot", &json!({"crop": [0.5, 0, 0.5, 1], "width": 64})).unwrap();
        let img = image_of(&right[1]);
        assert_eq!(img.dimensions(), (64, 64));
        assert_eq!(img.get_pixel(32, 32).0, [0, 0, 255]);
        let bad = handle_content(&core, &[], "get_snapshot", &json!({"crop": [0.5, 0, 0.8, 1]})).unwrap_err();
        assert!(bad.contains("inside"), "{bad}");
    }

    #[test]
    fn a_video_is_pictures_in_time_and_none_without_a_stream() {
        let core = watching();
        let video = handle_content(&core, &[], "watch_video", &json!({"seconds": 1, "fps": 4, "width": 100})).unwrap();
        let images = video.iter().filter(|c| c["type"] == "image").count();
        assert_eq!(images, 4);
        assert!(video[0]["text"].as_str().unwrap().starts_with("4 pictures"), "{}", video[0]);
        assert!(video.iter().any(|c| c["text"].as_str().is_some_and(|t| t.starts_with("Picture 4 at +"))));
        // Asking for more than the most pictures gives fewer a second instead.
        assert!(watch_video(&core, &json!({"seconds": 0.5, "fps": 5})).is_ok());
        let none = Arc::new(Mutex::new(Core::new(Settings::default(), 2)));
        let err = handle_content(&none, &[], "get_snapshot", &json!({})).unwrap_err();
        assert!(err.contains("not watching"), "{err}");
    }

    #[test]
    fn a_call_reaches_the_app_over_its_socket() {
        let dir = std::env::temp_dir().join(format!("r08-twin-mcp-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        assert!(call_app(&dir, "get_status", &json!({})).unwrap_err().contains("not open"));
        listen(&dir, rig(false), Arc::default()).unwrap();
        let status = call_app(&dir, "get_status", &json!({})).unwrap();
        assert!(status.contains("Simulated robot"), "{status}");
        assert!(call_app(&dir, "nonsense", &json!({})).is_err());
        // Pictures come over the socket too, once the app watches a stream.
        listen(&dir, watching(), Arc::default()).unwrap();
        let content = call_app_content(&dir, "get_snapshot", &json!({"width": 100})).unwrap();
        assert_eq!(image_of(&content[1]).dimensions(), (100, 50));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
