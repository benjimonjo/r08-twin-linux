//! The part that keeps running when the window is hidden: reads the table, talks to the plugin, drives the guide.
use crate::bridge::{Bridge, BridgeEvent, Status, Watch, parse_camera_number, parse_step_level};
use crate::capture::{Capture, Feed};
use crate::chat::Chat;
use crate::common::{Pose, Settings, Target, clock};
use crate::config::DiscordStream;
use crate::digits::DigitBank;
use crate::gamepad::{Pad, PadConfig, PadLogic, PadOutput, PadState};
use crate::gap::GapTest;
use crate::guide::{Action, Event, Guide, Level, Mode};
use crate::kinematics::{IkSolution, Joints, pose_to_target, solve_seen};
use crate::latency::{self, Latency};
use crate::limits::{self, Near};
use crate::panel::moves_robot;
use crate::planner::Press;
use crate::reader::{Observation, Region, TableReader};
use crate::sim::Sim;
use crate::timing::{estimate, joint_moves};
use crate::votes;
use std::collections::VecDeque;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const LOG_LINES: usize = 400;
/// The numbers must stand still this long before the controller presses again.
const PAD_SETTLE: f64 = 0.4;
/// Stop waiting for the plugin's answer to a press.
const PRESS_REPLY_TIMEOUT: f64 = 5.0;
/// Give the camera controller time to finish one movement before the next panel command.
const CAMERA_RESET_GAP: f64 = 2.0;
/// Let the camera settle after the final reset before taking calibration pictures.
const CAMERA_RESET_SETTLE: f64 = 3.0;
const CALIBRATION_CAMERA_RESET: [&str; 4] = ["Reset Camera", "Cam Left", "Cam Up", "Reset Camera"];
/// The second Go, that confirms a vote, must come within this time.
const VOTE_CONFIRM: f64 = 10.0;
/// Give up waiting for the plugin's answer to a vote.
const VOTE_REPLY_TIMEOUT: f64 = 15.0;
/// Time for the bot to count the vote before the first press.
const VOTE_SETTLE: f64 = 2.0;
/// After voting without the Stream Controller role, how long to wait for the bot to give it.
const VOTE_ROLE_TIMEOUT: f64 = 60.0;

pub struct LogLine {
    pub t: f64,
    pub level: Level,
    pub text: String,
}

struct CameraReset {
    next: usize,
    awaiting: Option<&'static str>,
    sent_at: f64,
    next_at: f64,
    result: Option<Result<(), String>>,
}

#[derive(Clone, Copy)]
struct RoleVote {
    sent_at: f64,
    acknowledged: bool,
}

pub struct Core {
    pub settings: Settings,
    pub table: Option<Region>,
    pub banner: Option<Region>,
    pub obs: Observation,
    pub guide: Guide,
    pub latency: Latency,
    pub capture: Option<Capture>,
    pub bridge: Option<Bridge>,
    /// The port last tried for the plugin, so that a busy one is not tried again every frame.
    listen_port: Option<u16>,
    pub plugin: Option<Status>,
    pub chat: Chat,
    /// The file where refusals are kept, set by the window; none in tests. And the newest of them, oldest first.
    pub refusal_file: Option<std::path::PathBuf>,
    /// Who asked for the move that runs, or ran last: "you", "the controller" or "an AI tool".
    pub job_by: &'static str,
    /// Who asked for the next move to start, while it waits for a vote; you when none.
    pub next_by: Option<&'static str>,
    pub refusals: Vec<String>,
    /// The last press taken as refused, in case its move still shows up late.
    late: Option<crate::refusals::LateWatch>,
    /// A chat message sent to the plugin and not answered yet: the channel's name, the text, and when it was sent.
    pub say_pending: Option<(String, String, f64)>,
    /// The stream to read through the plugin, and where its pictures go.
    discord: Option<(DiscordStream, Feed)>,
    /// Get the whole picture, not only the parts that are read.
    pub whole_picture: bool,
    /// An AI tool wants the whole picture until then, to look at it.
    pub tool_whole_until: Option<Instant>,
    pub sim: Option<Sim>,
    pub log: VecDeque<LogLine>,
    /// Joint angles for the current pose.
    pub live: Option<IkSolution>,
    /// The joint that is close to its limit now.
    pub near_limit: Option<Near>,
    /// Times the robot was seen past the model's limits.
    pub beyond: crate::beyond::Watch,
    pub pad: Pad,
    pub pad_cfg: PadConfig,
    /// The controller's jog inputs must be let go before they count again.
    pad_stop: bool,
    /// When the robot should be done with the controller's last press on each axis.
    pub pad_free: [f64; 6],
    /// Is the app's window in the foreground? Set by the window. The controller moves nothing while it is not.
    pub window_focused: bool,
    /// Keeps when the numbers were lost.
    losses: crate::losses::Watch,
    /// The red state that was last notified, so that each is notified once.
    red_notified: Option<String>,
    /// Measuring the time the bot needs between presses.
    pub gap_test: Option<GapTest>,
    /// A time between presses that was measured, for the window to keep in the settings.
    pub measured_gap: Option<f64>,
    last_press: f64,
    /// When the press that the plugin has not answered yet was sent.
    unanswered: Option<f64>,
    camera_reset: Option<CameraReset>,
    events: Vec<Event>,
    last_step_text: Option<usize>,
    /// The camera number the jog panel shows, if it can be read.
    pub panel_camera: Option<u32>,
    /// When a Go was answered with "press again to vote".
    vote_ask: Option<f64>,
    /// A vote was sent then; this move starts once it went through.
    vote_pending: Option<(Target, f64)>,
    /// The vote went through; the move starts at this time.
    vote_start: Option<(Target, f64)>,
    /// Voted for lack of the role: the move starts when the role comes, or not after the time given.
    role_wait: Option<(Target, f64)>,
    /// A standalone vote from the window bar, awaiting the plugin or the role update.
    role_vote: Option<RoleVote>,
    /// Since when the robot has been locked or powered off.
    blocked_since: Option<f64>,
}

/// How long the banner must show locked or power off before a running job stops (s): one bad picture does not end it.
const STATE_STOPS: f64 = 0.5;

pub type SharedCore = Arc<Mutex<Core>>;

impl Core {
    pub fn new(settings: Settings, level: usize) -> Self {
        Self {
            settings,
            table: None,
            banner: None,
            obs: Observation::default(),
            guide: Guide::new(level),
            latency: Latency::default(),
            capture: None,
            bridge: None,
            listen_port: None,
            plugin: None,
            chat: Chat::default(),
            discord: None,
            whole_picture: false,
            tool_whole_until: None,
            sim: None,
            log: VecDeque::new(),
            live: None,
            near_limit: None,
            beyond: Default::default(),
            pad: Pad::default(),
            pad_cfg: PadConfig::default(),
            pad_stop: false,
            pad_free: [f64::NEG_INFINITY; 6],
            window_focused: true,
            losses: Default::default(),
            red_notified: None,
            gap_test: None,
            measured_gap: None,
            last_press: f64::NEG_INFINITY,
            unanswered: None,
            camera_reset: None,
            events: Vec::new(),
            last_step_text: None,
            panel_camera: None,
            vote_ask: None,
            vote_pending: None,
            say_pending: None,
            refusal_file: None,
            refusals: Vec::new(),
            job_by: "you",
            next_by: None,
            late: None,
            vote_start: None,
            role_wait: None,
            role_vote: None,
            blocked_since: None,
        }
    }

    pub fn log(&mut self, level: Level, text: impl Into<String>) {
        self.log.push_back(LogLine { t: clock(), level, text: text.into() });
        if self.log.len() > LOG_LINES {
            self.log.pop_front();
        }
    }

    /// Read this stream through the plugin. Also call this when its regions change.
    pub fn use_discord(&mut self, stream: &DiscordStream) {
        (self.table, self.banner) = (stream.table, stream.banner);
        let feed = match &self.discord {
            Some((s, feed)) if s.key == stream.key => feed.clone(),
            _ => {
                let (capture, feed) = Capture::discord();
                self.latency = Latency::default();
                self.capture = Some(capture);
                feed
            }
        };
        self.discord = Some((stream.clone(), feed));
    }

    /// Take the picture from a screen share instead, or from nowhere.
    pub fn use_share(&mut self, capture: Option<Capture>, table: Option<Region>, banner: Option<Region>) {
        self.discord = None;
        self.latency = Latency::default();
        self.capture = capture;
        (self.table, self.banner) = (table, banner);
    }

    /// How long to wait for the robot to start moving after a press (s).
    pub fn motion_wait(&self) -> f64 {
        if self.settings.measure_delay { self.latency.wait() } else { self.settings.motion_wait }
    }

    /// A panel button was pressed just now, by the app or by the user.
    fn was_pressed(&mut self, button: &str, now: f64) {
        // A move from now on may be this press's, not a late one of a press taken as refused.
        if moves_robot(button) {
            self.late = None;
        }
        if button.ends_with("Abort") {
            self.latency.cancel();
        } else if self.obs.fresh(now) && moves_robot(button) {
            let wait = self.motion_wait();
            // Pressed ahead, the robot is busy with earlier presses that the stream does not show yet, so the first sign
            // of movement is not this press's.
            let ahead = self.guide.pressing_ahead() || self.gap_test.is_some();
            if latency::visible(button, self.guide.panel.level, self.obs.has_banner) && !ahead {
                self.latency.pressed(now, &self.obs, wait);
            } else {
                self.latency.pressed_unseen(now, wait);
            }
        }
    }

    /// New joint angles for the current pose.
    pub fn set_live(&mut self, s: IkSolution) {
        self.live = Some(s);
        let near = s.reachable().then(|| limits::nearest(&s.q));
        // Once warned, a little more distance is needed before the warning ends, so that it does not flicker.
        let warned = self.near_limit.map(|n| n.joint);
        let near =
            near.filter(|n| n.margin < self.settings.limit_warn + if warned == Some(n.joint) { 1.0 } else { 0.0 });
        // Past a limit, the beyond watch says so.
        if let Some(n) = near.filter(|n| warned != Some(n.joint) && n.margin >= 0.0) {
            self.log(Level::Warn, format!("{}.", n.text()));
        }
        self.near_limit = near;
        if let Some(pose) = self.obs.pose.filter(|_| s.reachable()) {
            self.look_beyond(&pose, &s.q);
        }
    }

    /// Keep where the robot goes past the model's limits.
    fn look_beyond(&mut self, pose: &crate::common::Pose, q: &Joints) {
        use crate::beyond::Seen;
        let wall = wall_clock();
        match self.beyond.look(wall, pose, q) {
            Seen::Within | Seen::Going => {}
            Seen::Began(what) => self.log(
                Level::Warn,
                format!(
                    "The robot is past the model's limits: {what}. The twin follows it there; the furthest place is kept."
                ),
            ),
            Seen::Ended(e) => {
                let file = self.refusal_file.as_ref().and_then(|p| p.parent()).map(|d| d.join(crate::beyond::FILE));
                let kept = match file.as_ref().map(|f| crate::beyond::append(f, &e)) {
                    Some(Ok(())) => format!(" Kept in {}.", file.expect("matched").display()),
                    Some(Err(err)) => format!(" Could not keep it: {err}."),
                    None => String::new(),
                };
                self.log(Level::Info, format!("Back within the model's limits. Furthest: {}.{kept}", e.what));
            }
        }
    }

    fn watch(&self) -> Option<(Watch, Feed)> {
        /// The most whole pictures a second.
        const WHOLE_FPS: f64 = 30.0;
        let (s, feed) = self.discord.as_ref()?;
        let tool = self.tool_whole_until.is_some_and(|t| Instant::now() < t);
        let whole = self.whole_picture || tool || s.table.is_none();
        let parts = s.table.iter().chain(&s.banner);
        let fps = if whole { self.settings.ocr_fps.max(self.settings.camera_fps) } else { self.settings.ocr_fps };
        let watch = Watch {
            stream: s.key.clone(),
            // The whole picture comes uncompressed, about 3.7 MB at 720p, and is copied out inside Discord.
            fps: fps.clamp(1.0, if whole { WHOLE_FPS } else { 30.0 }),
            size: s.size,
            regions: parts
                .filter(|_| !whole)
                .map(|r| [r.left as i64, r.top as i64, r.width as i64, r.height as i64])
                .collect(),
        };
        Some((watch, feed.clone()))
    }

    /// The plugin says that this account does not have the Stream Controller role. It comes from the vote.
    pub fn role_missing(&self) -> bool {
        self.sim.is_none() && self.plugin.as_ref().is_some_and(|p| p.role == "no")
    }

    /// Where Go would vote to get the role: the stream being read, or else a stream on the robot's server.
    fn robot_vote_stream(&self) -> Option<String> {
        let reading = self.discord.as_ref().map(|(s, _)| s.key.clone()).filter(|k| votes::on_robot_server(k));
        let any = || self.plugin.as_ref()?.streams.iter().map(|s| s.key.clone()).find(|k| votes::on_robot_server(k));
        reading.or_else(any)
    }

    fn vote_stream(&self) -> Option<String> {
        (self.settings.vote_on_go && self.sim.is_none()).then(|| self.robot_vote_stream()).flatten()
    }

    /// Why the window-bar vote cannot be sent.
    pub fn role_vote_blocker(&self) -> Option<&'static str> {
        if !self.role_missing() {
            return Some("Your Discord account does not currently lack the Stream Controller role.");
        }
        if let Some(vote) = self.role_vote {
            return Some(if vote.acknowledged {
                "The vote was sent; waiting for the Stream Controller role update."
            } else {
                "Waiting for the Discord plugin to answer the vote."
            });
        }
        if self.vote_pending.is_some() || self.role_wait.is_some() {
            return Some("A vote for a move is already in progress.");
        }
        if self.bridge.is_none() {
            return Some("The Discord plugin is not connected.");
        }
        if self.robot_vote_stream().is_none() {
            return Some("No voice channel on the robot's server is available to vote in.");
        }
        None
    }

    /// Vote for the logged-in Discord account to get the Stream Controller role, without starting a move.
    pub fn vote_for_role(&mut self, now: f64) {
        if let Some(why) = self.role_vote_blocker() {
            self.log(Level::Warn, why);
            return;
        }
        let Some(stream) = self.robot_vote_stream() else {
            self.log(Level::Warn, "The vote was not sent: no voice channel on the robot's server is available.");
            return;
        };
        let sent = self.bridge.as_ref().ok_or("the Discord plugin is not connected").and_then(|b| b.vote(&stream));
        match sent {
            Ok(()) => {
                self.role_vote = Some(RoleVote { sent_at: now, acknowledged: false });
                self.vote_ask = None;
                self.guide.banner = ("Voting…".into(), "sending /vote for the Stream Controller role".into());
                self.log(Level::Info, "Voting for yourself with /vote to get the Stream Controller role.");
            }
            Err(why) => self.role_vote_failed(why),
        }
    }

    fn role_vote_failed(&mut self, why: &str) {
        self.role_vote = None;
        self.guide.banner = ("Vote not sent".into(), format!("The vote was not sent: {why}"));
        self.log(Level::Warn, format!("The vote was not sent: {why}"));
    }

    /// Why "Press for me" and the controller's Go cannot start a move. Without the role, Go may still vote for it.
    pub fn go_blocker(&self) -> Option<&'static str> {
        if let Some(why) = self.state_blocker() {
            return Some(why);
        }
        if self.role_vote.is_some() {
            return Some("A vote for the Stream Controller role is already in progress.");
        }
        if self.role_missing() {
            if self.vote_stream().is_none() {
                return Some(if self.settings.vote_on_go {
                    "Your Discord account does not have the Stream Controller role. It comes from the stream's vote, \
                     but there is no stream on the robot's server to vote in."
                } else {
                    "Your Discord account does not have the Stream Controller role. It comes from the stream's vote: \
                     /vote for yourself, or turn on “Vote for myself” in the settings."
                });
            }
            return match &self.plugin {
                Some(p) if !p.can_press => Some("Turn on “allow press” in the plugin's settings."),
                Some(p) if !p.main && !p.opens => {
                    Some("Open the robot's channel in Discord so the panel is on screen.")
                }
                _ => None,
            };
        }
        self.press_blocker()
    }

    /// Others in the voice channel of the stream who could move the robot too.
    pub fn other_controllers(&self) -> Vec<String> {
        let (Some((s, _)), Some(p)) = (&self.discord, &self.plugin) else { return vec![] };
        if !self.settings.warn_controllers || self.sim.is_some() {
            return vec![];
        }
        p.streams.iter().find(|i| i.key == s.key).map(|i| i.controllers.clone()).unwrap_or_default()
    }

    /// Where a vote that Go started has got to, for the diagnostics.
    pub fn vote_state(&self, now: f64) -> &'static str {
        if self.role_wait.is_some() {
            "voted; waiting for the Stream Controller role"
        } else if self.vote_start.is_some() {
            "the vote went through; the move starts shortly"
        } else if self.vote_pending.is_some() {
            "sent /vote; waiting for the answer"
        } else if self.vote_asked(now) {
            "asked for a second Go to vote"
        } else {
            "none"
        }
    }

    /// Waiting for the second Go that confirms a vote.
    pub fn vote_asked(&self, now: f64) -> bool {
        self.vote_ask.is_some_and(|t| now - t <= VOTE_CONFIRM)
    }

    /// "Press for me" and the controller's Go. Without the Stream Controller role, the first one only asks; the second
    /// one votes for you, and the move starts once you have the role. With the role, it never votes.
    pub fn go(&mut self, target: Target, now: f64) {
        if self.vote_pending.is_some()
            || self.vote_start.is_some()
            || self.role_wait.is_some()
            || self.role_vote.is_some()
        {
            return self.log(Level::Warn, "Already voting; the move starts in a moment.");
        }
        if let Some(why) = self.go_blocker() {
            self.vote_ask = None;
            self.guide.banner = ("Not started".into(), why.into());
            return self.log(Level::Warn, why);
        }
        let no_role = self.role_missing();
        // Only an account that the plugin has seen to lack the role votes.
        let vote = if no_role { self.vote_stream() } else { None };
        let others = self.other_controllers();
        if vote.is_none() && others.is_empty() {
            self.vote_ask = None;
            return self.start_job(target, Mode::Auto);
        }
        if !self.vote_asked(now) {
            self.vote_ask = Some(now);
            let mut why = String::new();
            if !others.is_empty() {
                let verb = if others.len() == 1 { "has" } else { "have" };
                why += &format!("{} in the voice chat {verb} the Stream Controller role too. ", others.join(", "));
            }
            if no_role {
                why += "You do not have the Stream Controller role; it comes from the vote. Press Go again within 10 s \
                        to vote for yourself with /vote. The move starts once you have the role.";
            } else {
                why += "Press Go again within 10 s to start anyway.";
            }
            self.guide.banner = ("Press Go again".into(), why.clone());
            return self.log(Level::Warn, why);
        }
        self.vote_ask = None;
        let Some(stream) = vote else { return self.start_job(target, Mode::Auto) };
        let sent = self.bridge.as_ref().ok_or("the Discord plugin is not connected").and_then(|b| b.vote(&stream));
        match sent {
            Ok(()) => {
                self.vote_pending = Some((target, now));
                self.guide.banner = ("Voting…".into(), "sending /vote for you".into());
                self.log(Level::Info, "Voting for yourself with /vote.");
            }
            Err(e) => self.vote_failed(e),
        }
    }

    fn vote_failed(&mut self, why: &str) {
        self.guide.banner = ("Not started".into(), format!("The vote was not sent: {why}"));
        self.log(Level::Warn, format!("Not started: the vote was not sent: {why}"));
    }

    /// Why the user may not move the robot, if the plugin is there to tell. Anything but a clear yes counts as no.
    pub fn role_blocker(&self) -> Option<&'static str> {
        let p = self.plugin.as_ref().filter(|_| self.sim.is_none())?;
        match p.role.as_str() {
            "yes" => None,
            "no" => Some("Your Discord account does not have the Stream Controller role, which the robot needs."),
            "unknown" => {
                Some("Could not check for the Stream Controller role. See the plugin's “controllerRole” setting.")
            }
            _ => Some("The plugin has not checked for the Stream Controller role. If this stays, update the plugin."),
        }
    }

    /// Why the robot itself cannot move now: locked or powered off, as its banner shows.
    pub fn state_blocker(&self) -> Option<&'static str> {
        self.obs.other_state(clock())?.blocks()
    }

    /// Why the app cannot move the robot by pressing buttons itself right now, if it cannot.
    pub fn move_blocker(&self) -> Option<&'static str> {
        self.state_blocker().or_else(|| self.press_blocker())
    }

    /// Why the app cannot press this button. Those that do not move the robot, such as the camera's, go while it is
    /// locked or powered off.
    pub fn button_blocker(&self, button: &str) -> Option<&'static str> {
        if moves_robot(button) { self.move_blocker() } else { self.press_blocker() }
    }

    /// Why the app cannot press panel buttons itself right now, if it cannot, whatever the robot's own state.
    pub fn press_blocker(&self) -> Option<&'static str> {
        if self.camera_reset_running() {
            return Some("The camera is being reset for calibration.");
        }
        if self.gap_test.is_some() {
            return Some("The time between presses is being measured. Stop that first.");
        }
        if self.sim.is_some() {
            return None;
        }
        if let Some(why) = self.role_blocker() {
            return Some(why);
        }
        match &self.plugin {
            None => Some("The Discord plugin is not connected."),
            Some(p) if !p.can_press => Some("Turn on “allow press” in the plugin's settings."),
            Some(p) if !p.main && !p.opens => Some("Open the robot's channel in Discord so the panel is on screen."),
            _ => None,
        }
    }

    pub fn start_job(&mut self, target: Target, mode: Mode) {
        // Asked for this move, whether it starts or not.
        let by = self.next_by.take().unwrap_or("you");
        if let Some(why) = self.state_blocker() {
            self.guide.banner = ("Not started".into(), why.into());
            return self.log(Level::Warn, format!("Not started: {why}"));
        }
        let why = if mode == Mode::Auto { self.press_blocker() } else { self.role_blocker() };
        if let Some(why) = why {
            return self.log(Level::Warn, why);
        }
        self.job_by = by;
        let actions = self.guide.start(target, mode, &self.obs, &self.settings, clock());
        self.run(actions);
    }

    pub fn stop_job(&mut self) {
        self.forget_vote();
        let actions = self.guide.cancel("Stopped by you");
        self.run(actions);
    }

    /// Pause the running job, or go on with it.
    pub fn toggle_pause(&mut self) {
        let actions = if self.guide.paused() { self.guide.resume(clock()) } else { self.guide.pause() };
        self.run(actions);
    }

    /// Stop the job and press the panel's Abort button.
    pub fn abort(&mut self) {
        if let Some(reset) = self.camera_reset.as_mut().filter(|reset| reset.result.is_none()) {
            reset.awaiting = None;
            reset.result = Some(Err("the camera reset was interrupted by Abort".into()));
        }
        self.forget_vote();
        if let Some(t) = &mut self.gap_test {
            t.cancel("Abort");
        }
        let actions = self.guide.cancel("Abort");
        self.run(actions);
        self.send("Abort");
    }

    /// A move that waits for its vote does not start.
    fn forget_vote(&mut self) {
        if self.vote_pending.take().is_some() | self.vote_start.take().is_some() | self.role_wait.take().is_some() {
            self.guide.banner = ("Stopped".into(), "the move that waited for the vote does not start".into());
        }
        self.vote_ask = None;
    }

    /// A press the user asked for in this window.
    pub fn manual_press(&mut self, button: &str) {
        if button.ends_with("Abort") {
            return self.abort();
        }
        if self.guide.active() {
            // The simulated panel has no Discord to click in.
            if self.sim.is_some() && self.guide.mode() == Mode::Assist {
                self.sim.iter_mut().for_each(|s| s.press(button));
                self.events.push(Event::UserClick(button.into()));
            } else {
                self.log(Level::Warn, "Stop the running job first.");
            }
        } else if let Some(why) = self.button_blocker(button) {
            self.log(Level::Warn, why);
        } else {
            self.send(button);
        }
    }

    /// Begin the repeatable camera reset used before automatic calibration.
    pub fn start_camera_reset_sequence(&mut self, now: f64) -> Result<(), &'static str> {
        if self.camera_reset.is_some() {
            return Err("a camera reset sequence is already running");
        }
        if self.guide.active() {
            return Err("a move is already running");
        }
        if let Some(why) = self.press_blocker() {
            return Err(why);
        }
        if self.unanswered.is_some_and(|t| now - t <= PRESS_REPLY_TIMEOUT) {
            return Err("waiting for the last panel press to finish");
        }
        self.camera_reset = Some(CameraReset { next: 0, awaiting: None, sent_at: 0.0, next_at: now, result: None });
        self.log(Level::Info, "Resetting the camera for calibration: reset, move left and up, then reset again.");
        Ok(())
    }

    pub fn camera_reset_running(&self) -> bool {
        self.camera_reset.as_ref().is_some_and(|reset| reset.result.is_none())
    }

    pub fn take_camera_reset_result(&mut self) -> Option<Result<(), String>> {
        let result = self.camera_reset.as_mut()?.result.take()?;
        self.camera_reset = None;
        Some(result)
    }

    pub fn cancel_camera_reset_sequence(&mut self) {
        self.camera_reset = None;
    }

    pub fn set_pad_config(&mut self, cfg: &PadConfig) {
        if self.pad_cfg != *cfg {
            self.pad_cfg = cfg.clone();
            self.pad_stop = true;
        }
    }

    /// Is the robot moving, or a press that it did not show yet on its way?
    fn moving(&self, now: f64) -> bool {
        self.latency.waiting(now)
            || self.obs.fresh(now) && (self.obs.busy == Some(true) || now - self.obs.t_change < PAD_SETTLE)
    }

    /// The controller's "Go": like "Press for me", with the reason on screen if it does not start.
    pub fn pad_go(&mut self, target: &Result<Target, String>, now: f64) {
        if self.guide.paused() {
            return self.log(Level::Warn, "Controller: a move is paused. Resume or cancel it first.");
        } else if self.guide.active() {
            return self.log(Level::Warn, "Controller: a move is already running.");
        }
        let unanswered = self.unanswered.is_some_and(|t| now - t <= PRESS_REPLY_TIMEOUT);
        let why = match target {
            Err(e) => e.as_str(),
            Ok(t) if t.iter().all(Option::is_none) => "There is no target.",
            Ok(_) if !self.obs.fresh(now) => "The number table is not readable right now.",
            Ok(_) if unanswered || self.moving(now) => "The robot is still moving.",
            Ok(t) => match self.go_blocker() {
                Some(why) => why,
                None => {
                    self.pad_stop = true;
                    self.next_by = Some("the controller");
                    self.go(*t, now);
                    // Not started and not waiting for a vote: the next move is somebody else's to name.
                    if !self.guide.active()
                        && self.vote_pending.is_none()
                        && self.vote_start.is_none()
                        && self.role_wait.is_none()
                    {
                        self.next_by = None;
                    }
                    return;
                }
            },
        };
        self.guide.banner = ("Not started".into(), why.into());
        self.log(Level::Warn, format!("Controller: move not started. {why}"));
    }

    /// The axis that a jog button moves, and how long the robot should take for it from where it is (s).
    pub fn press_time(&self, button: &str) -> Option<(usize, f64)> {
        let (name, sign) = button.split_at(button.len().checked_sub(1)?);
        let axis = crate::common::AXES.iter().position(|a| *a == name)?;
        let press = Press::Jog { axis, positive: sign == "+", level: self.guide.panel.level };
        let moved = self.obs.pose.and_then(|p| joint_moves(&p, self.guide.joints.as_ref(), &[press])[0]);
        Some((axis, estimate(&press, moved.as_ref())))
    }

    /// May the controller press a panel button now?
    fn pad_ready(&self, now: f64) -> bool {
        let answered = self.unanswered.is_none_or(|t| now - t > PRESS_REPLY_TIMEOUT);
        // The plugin refuses presses less than a second apart. Each axis also waits for its last move: `pad_free`.
        let interval = self.pad_cfg.repeat.max(self.settings.press_gap);
        answered && now - self.last_press >= interval && !(self.pad_cfg.wait_idle && self.moving(now))
    }

    /// One look at the controller. `None`: there is none.
    pub fn pad_tick(&mut self, logic: &mut PadLogic, state: Option<PadState>, now: f64) {
        self.pad.out = PadOutput::default();
        if let Some(s) = state.as_ref().filter(|_| self.pad_cfg.enabled) {
            if std::mem::take(&mut self.pad_stop) {
                logic.disarm();
            }
            let mut out = logic.update_timed(s, &self.pad_cfg, self.pad_ready(now), &self.pad_free, now);
            // Abort always goes. Anything else waits until the user can see the window.
            if !self.window_focused && !out.abort && (out.press.is_some() || out.go) {
                (out.press, out.go) = (None, false);
                self.pad_stop = true;
                let why = "Bring R08 Twin's window to the front to move the robot with the controller.";
                self.log(Level::Warn, format!("Controller: nothing sent, the window is in the background. {why}"));
                crate::notify::send("The controller was blocked", why, false);
            }
            if out.abort {
                (self.pad.clear, self.pad.go) = (None, None);
                self.pad_free = [f64::NEG_INFINITY; 6];
                self.abort();
            } else if out.pause && self.guide.active() {
                self.toggle_pause();
            } else if let Some(b) = &out.press {
                let why =
                    if self.guide.active() { Some("Stop the running job first.") } else { self.button_blocker(b) };
                match why {
                    Some(why) => {
                        self.log(Level::Warn, format!("Controller: {why}"));
                        self.pad_stop = true;
                    }
                    None => {
                        if let Some((axis, took)) = self.press_time(b) {
                            self.pad_free[axis] = now + took;
                        }
                        self.send(b);
                    }
                }
            }
            if out.clear {
                (self.pad.clear, self.pad.go) = (Some(now), None);
            }
            if out.go {
                self.pad.go = Some(now);
            }
            self.pad.out = out;
        } else {
            *logic = PadLogic::default();
        }
        self.pad.state = state;
    }

    /// The user says they pressed the button the guide asked for (when no plugin can tell us).
    pub fn confirm_expected(&mut self) {
        if let Some(b) = self.guide.expected() {
            self.events.push(Event::UserClick(b));
        }
    }

    fn send(&mut self, button: &str) {
        self.last_press = clock();
        let error = if let Some(sim) = &mut self.sim {
            sim.press(button);
            self.was_pressed(button, self.last_press);
            self.events.push(Event::PressResult { button: button.into(), error: None });
            self.camera_reset_press_result(button, None, self.last_press);
            None
        } else if let Some(b) = &self.bridge {
            let error = b.press(button).err();
            self.unanswered = error.is_none().then_some(self.last_press);
            error
        } else {
            Some("the Discord connection is not running")
        };
        if let Some(e) = error {
            self.camera_reset_press_result(button, Some(e), self.last_press);
            self.press_failed(button, e);
            self.events.push(Event::PressResult { button: button.into(), error: Some(e.into()) });
        }
    }

    fn camera_reset_press_result(&mut self, button: &str, error: Option<&str>, now: f64) {
        let Some(reset) = self.camera_reset.as_mut().filter(|reset| reset.awaiting == Some(button)) else { return };
        reset.awaiting = None;
        if let Some(error) = error {
            reset.result = Some(Err(format!("{button} was not accepted: {error}")));
        } else {
            reset.next += 1;
            reset.next_at =
                now + if reset.next == CALIBRATION_CAMERA_RESET.len() { CAMERA_RESET_SETTLE } else { CAMERA_RESET_GAP };
        }
    }

    fn camera_reset_tick(&mut self, now: f64) {
        let (action, complete_now) = {
            let Some(reset) = self.camera_reset.as_mut().filter(|reset| reset.result.is_none()) else { return };
            if let Some(button) = reset.awaiting
                && now - reset.sent_at > PRESS_REPLY_TIMEOUT
            {
                reset.awaiting = None;
                reset.result = Some(Err(format!("the Discord plugin did not answer the {button} press")));
                (None, false)
            } else if reset.awaiting.is_some() || now < reset.next_at {
                (None, false)
            } else if reset.next == CALIBRATION_CAMERA_RESET.len() {
                reset.result = Some(Ok(()));
                (None, true)
            } else {
                let button = CALIBRATION_CAMERA_RESET[reset.next];
                reset.awaiting = Some(button);
                reset.sent_at = now;
                (Some(button), false)
            }
        };
        if let Some(button) = action {
            self.send(button);
        } else if complete_now {
            self.log(Level::Good, "The camera has settled in its reset position.");
        }
    }

    fn press_failed(&mut self, button: &str, why: &str) {
        self.pad_stop = true;
        if button.ends_with("Abort") {
            self.log(Level::Bad, format!("ABORT WAS NOT SENT: {why}. Press Abort in Discord yourself."));
        } else if !self.guide.active() {
            self.log(Level::Bad, format!("{button} was not pressed: {why}"));
        }
    }

    /// Send a chat message that the user typed in the app, to a channel of the robot's server. Only ever what the user
    /// typed and sent themselves: nothing in the app writes to the chat by itself.
    pub fn say(&mut self, channel_id: &str, channel: &str, text: &str, now: f64) {
        let text = text.trim();
        if text.is_empty() || self.say_pending.is_some() {
            return;
        }
        match self.bridge.as_ref().map(|b| b.say(channel_id, text)) {
            Some(Ok(())) => self.say_pending = Some((channel.to_owned(), text.to_owned(), now)),
            Some(Err(e)) => self.log(Level::Warn, format!("Not sent to #{channel}: {e}")),
            None => self.log(Level::Warn, format!("Not sent to #{channel}: the Discord plugin is not connected")),
        }
    }

    /// Keep where the robot refused, in its file when there is one.
    fn refused(&mut self, r: crate::refusals::Refusal) {
        const SHOWN: usize = 200;
        if let Some(path) = &self.refusal_file
            && let Err(e) = crate::refusals::append(path, &r)
        {
            self.log(Level::Warn, format!("Could not add to {}: {e}", path.display()));
        }
        self.refusals.push(r.line());
        self.late = crate::refusals::LateWatch::new(&r, self.obs.seq, clock());
        if self.refusals.len() > SHOWN {
            self.refusals.remove(0);
        }
    }

    /// A press taken as refused whose move showed up after all: its line no longer says refused.
    fn check_late(&mut self, now: f64) {
        use crate::refusals::{Late, mark_late};
        let Some(w) = &self.late else { return };
        let Some(pose) = self.obs.pose.filter(|_| self.obs.fresh(now)) else { return };
        let after = match w.check(now, self.obs.seq, &pose) {
            Late::Wait => return,
            Late::Over => return self.late = None,
            Late::Moved(after) => after,
        };
        let r = self.late.take().expect("checked above").refusal;
        let old = r.line();
        if let Some(line) = self.refusals.iter_mut().rev().find(|l| **l == old) {
            *line = r.late_line(after);
        }
        if let Some(path) = &self.refusal_file
            && let Err(e) = mark_late(path, &r, after)
        {
            self.log(Level::Warn, format!("Could not change {}: {e}", path.display()));
        }
        self.log(
            Level::Info,
            format!(
                "{} was not refused after all: its move showed {after:.1} s late. The stream may be lagging.",
                r.button
            ),
        );
    }

    /// Keep refusals in `path`, and show the newest of those already there.
    pub fn keep_refusals_in(&mut self, path: std::path::PathBuf) {
        self.refusals = crate::refusals::recent(&path, 200);
        if let Some(dir) = path.parent() {
            self.beyond.lines = crate::refusals::recent(&dir.join(crate::beyond::FILE), 100);
            self.losses.file = Some(dir.join(crate::losses::FILE));
        }
        self.refusal_file = Some(path);
    }

    fn run(&mut self, actions: Vec<Action>) {
        for a in actions {
            match a {
                Action::Press(b) => self.send(&b),
                Action::Highlight(b) => self.bridge.iter().for_each(|x| x.highlight(Some(&b))),
                Action::ClearHighlight => self.bridge.iter().for_each(|x| x.highlight(None)),
                Action::Log(level, text) => self.log(level, text),
                Action::Refused(r) => self.refused(r),
            }
        }
    }

    /// Listen for the plugin on another port, e.g. to switch between Discord accounts whose plugins use different
    /// ports. The plugin on the old port is let go.
    pub fn listen(&mut self, port: u16, now: f64) {
        if self.sim.is_some() || self.listen_port == Some(port) {
            return;
        }
        let first = self.listen_port.replace(port).is_none();
        if self.bridge.take().is_some() && self.plugin.is_some() {
            self.bridge_event(BridgeEvent::Disconnected, now);
        }
        match Bridge::start(port) {
            Ok(b) => {
                self.bridge = Some(b);
                if !first {
                    self.log(Level::Info, format!("Waiting for the Discord plugin on port {port}."));
                }
            }
            Err(e) => self.log(Level::Bad, format!("The Discord plugin cannot connect: {e:#}")),
        }
    }

    fn bridge_event(&mut self, e: BridgeEvent, now: f64) {
        match e {
            BridgeEvent::Connected => {
                self.plugin = Some(Status::default());
                self.log(Level::Good, "The Discord plugin connected.");
                if let (Some(b), Some(link)) = (self.guide.expected(), &self.bridge) {
                    link.highlight(Some(&b));
                }
            }
            BridgeEvent::Disconnected => {
                self.plugin = None;
                self.unanswered = None;
                if self.role_vote.is_some() {
                    self.role_vote_failed("the Discord plugin disconnected");
                }
                if self.camera_reset_running()
                    && let Some(reset) = &mut self.camera_reset
                {
                    reset.awaiting = None;
                    reset.result = Some(Err("the Discord plugin disconnected during the camera reset".into()));
                }
                self.pad_stop = true;
                self.obs.step = None;
                self.last_step_text = None;
                self.panel_camera = None;
                self.log(Level::Warn, "The Discord plugin disconnected.");
                if self.guide.active() && self.guide.mode() == Mode::Auto {
                    let a = self.guide.cancel("The Discord plugin disconnected");
                    self.run(a);
                }
            }
            BridgeEvent::Status(s) => {
                let level = parse_step_level(&s.text);
                self.panel_camera = parse_camera_number(&s.text);
                self.last_step_text = level;
                // Between jobs the panel text is what counts. A job checks it itself.
                if let Some(l) = level.filter(|_| !self.guide.active()) {
                    self.guide.panel.level = l;
                }
                self.obs.step = level.map(|l| (l, now));
                self.plugin = Some(s);
                if self.role_vote.is_some() && self.plugin.as_ref().is_some_and(|p| p.role == "yes") {
                    self.role_vote = None;
                    self.log(Level::Good, "You have the Stream Controller role now.");
                    self.guide.banner = ("Role found".into(), "the Stream Controller role is available now".into());
                }
                // The role can be taken away in the middle of a job.
                if let Some(why) = self.role_blocker().filter(|_| self.guide.active()) {
                    let a = self.guide.cancel(why);
                    self.run(a);
                }
            }
            BridgeEvent::VoteResult(error) => {
                if let Some((target, _)) = self.vote_pending.take() {
                    match error {
                        None if self.role_missing() => {
                            self.log(Level::Good, "Voted for yourself. Waiting for the Stream Controller role.");
                            self.guide.banner = ("Voted".into(), "the move starts when you have the role".into());
                            self.role_wait = Some((target, now + VOTE_ROLE_TIMEOUT));
                        }
                        None => {
                            self.log(Level::Good, "Voted for yourself.");
                            self.guide.banner = ("Voted".into(), "the move starts in a moment".into());
                            self.vote_start = Some((target, now + VOTE_SETTLE));
                        }
                        Some(e) => self.vote_failed(&e),
                    }
                } else if let Some(mut vote) = self.role_vote.take() {
                    match error {
                        None if !self.plugin.as_ref().is_some_and(|p| p.role == "yes") => {
                            vote.sent_at = now;
                            vote.acknowledged = true;
                            self.role_vote = Some(vote);
                            self.log(Level::Good, "Voted for yourself. Waiting for the Stream Controller role.");
                            self.guide.banner =
                                ("Voted".into(), "waiting for the Stream Controller role; no move was started".into());
                        }
                        None => {
                            self.log(Level::Good, "You have the Stream Controller role now.");
                            self.guide.banner =
                                ("Role found".into(), "the Stream Controller role is available now".into());
                        }
                        Some(e) => self.role_vote_failed(&e),
                    }
                }
            }
            BridgeEvent::SayResult(error) => {
                if let Some((channel, text, _)) = self.say_pending.take() {
                    match error {
                        None => self.log(Level::Info, format!("You wrote in #{channel}: {text}")),
                        Some(e) => self.log(Level::Warn, format!("Not sent to #{channel}: {e}")),
                    }
                }
            }
            BridgeEvent::Chat(list) => list.into_iter().for_each(|m| self.chat.add(m)),
            BridgeEvent::ChatDeleted(id) => self.chat.remove(&id),
            BridgeEvent::Clicked(b) => {
                self.was_pressed(&b, now);
                self.events.push(Event::UserClick(b));
            }
            BridgeEvent::PressResult { button, error } => {
                self.unanswered = None;
                self.camera_reset_press_result(&button, error.as_deref(), now);
                if let Some(e) = &error {
                    self.press_failed(&button, e);
                } else {
                    self.was_pressed(&button, now);
                    if !self.guide.active() {
                        self.log(Level::Info, format!("Pressed {button}"));
                    }
                }
                // With no job running this only keeps the step size up to date. The time measurement tells its own
                // presses from the user's.
                self.events.push(if error.is_none() && !self.guide.active() && self.gap_test.is_none() {
                    Event::UserClick(button)
                } else {
                    Event::PressResult { button, error }
                });
            }
            BridgeEvent::Snapshot { channel, image } => {
                // For now just log that we received it. The calibration UI will use this later.
                self.log(Level::Info, format!("Received snapshot for channel {channel} ({} bytes)", image.len()));
            }
        }
    }

    pub fn tick(&mut self, now: f64) {
        for e in self.bridge.as_ref().map(Bridge::poll).unwrap_or_default() {
            self.bridge_event(e, now);
        }
        self.camera_reset_tick(now);
        if let Some((channel, _, _)) = self.say_pending.take_if(|(_, _, t)| now - *t > VOTE_REPLY_TIMEOUT) {
            let why = "the Discord plugin did not answer. Update the plugin, and turn on sending chat in its settings";
            self.log(Level::Warn, format!("Not sent to #{channel}: {why}"));
        }
        if self.vote_pending.is_some_and(|(_, t)| now - t > VOTE_REPLY_TIMEOUT) {
            self.vote_pending = None;
            self.vote_failed("the Discord plugin did not answer. If this stays, update the plugin");
        }
        if let Some(vote) = self.role_vote {
            if !vote.acknowledged && now - vote.sent_at > VOTE_REPLY_TIMEOUT {
                self.role_vote_failed("the Discord plugin did not answer");
            } else if vote.acknowledged && now - vote.sent_at > VOTE_ROLE_TIMEOUT {
                self.role_vote = None;
                let why = "The vote finished, but the Stream Controller role has not been granted. You can try again.";
                self.guide.banner = ("Role not granted".into(), why.into());
                self.log(Level::Warn, why);
            }
        }
        if let Some((target, _)) = self.vote_start.filter(|(_, t)| now >= *t) {
            self.vote_start = None;
            self.start_job(target, Mode::Auto);
        }
        if let Some((target, until)) = self.role_wait {
            if self.plugin.as_ref().is_some_and(|p| p.role == "yes") {
                self.role_wait = None;
                self.log(Level::Good, "You have the Stream Controller role now.");
                self.start_job(target, Mode::Auto);
            } else if now > until || self.plugin.is_none() {
                self.role_wait = None;
                let why = "You voted, but did not get the Stream Controller role in time. Somebody else may have more \
                           votes, or the vote is still running.";
                self.guide.banner = ("Not started".into(), why.into());
                self.log(Level::Warn, why);
            }
        }
        if let Some(b) = &self.bridge {
            b.watch(self.watch());
        }
        if let Some(sim) = &mut self.sim {
            sim.tick(now, &mut self.obs);
            if !self.guide.active() {
                self.guide.panel.level = sim.level;
            }
        }
        self.check_late(now);
        let first = self.latency.measured().is_none();
        if let Some(delay) = self.latency.tick(now, &self.obs).filter(|_| first && self.settings.measure_delay) {
            self.log(Level::Info, format!("Moves show up on the stream after {delay:.1} s."));
        }
        if self.settings.measure_delay {
            self.guide.motion_wait = self.latency.wait();
        } else {
            self.guide.set_manual_wait(self.settings.motion_wait);
        }
        self.stop_when_blocked(now);
        self.guide.joints = self.live.filter(IkSolution::reachable).map(|s| s.q);
        self.guide.press_gap = self.settings.press_gap;
        let events = std::mem::take(&mut self.events);
        if let Some(t) = &mut self.gap_test {
            t.motion_wait = self.latency.wait().max(self.guide.motion_wait);
            let actions = t.tick(now, &self.obs, &events, &self.settings);
            let (done, level) = (t.done.clone(), t.level);
            self.run(actions);
            if let Some(done) = done {
                self.gap_test = None;
                self.measured_gap = done.ok();
            }
            // Its step presses do not reach the guide as clicks.
            self.guide.panel.level = level;
        }
        let actions = self.guide.tick(now, &self.obs, &events, &self.settings);
        self.run(actions);
        self.notify_red(now);
        if self.sim.is_none() {
            let line = self.losses.look(&self.obs, now, wall_clock(), self.whole_picture);
            self.keep_loss(line);
        }
    }

    fn keep_loss(&mut self, line: Option<String>) {
        if let Some(line) = line
            && let Err(e) = self.losses.keep(&line)
        {
            self.log(Level::Warn, format!("The lost read-out was not kept in {}: {e}", crate::losses::FILE));
        }
    }

    /// The app is closing: if the numbers are lost now, that is kept too.
    pub fn close_losses(&mut self, now: f64) {
        let line = self.losses.close(now, wall_clock());
        self.keep_loss(line);
    }

    /// A running job ends when the robot is locked or loses its power: its presses would do nothing.
    fn stop_when_blocked(&mut self, now: f64) {
        let Some(why) = self.state_blocker() else { return self.blocked_since = None };
        if now - *self.blocked_since.get_or_insert(now) < STATE_STOPS {
            return;
        }
        if self.gap_test.as_ref().is_some_and(|t| t.done.is_none()) {
            self.gap_test.iter_mut().for_each(|t| t.cancel(why));
        }
        let actions = self.guide.cancel(why);
        self.run(actions);
    }

    /// Measure the time the bot needs between presses: see [`crate::gap`].
    pub fn start_gap_test(&mut self, now: f64) {
        let why = if self.guide.active() {
            Some("Finish the running move first.")
        } else if !self.obs.fresh(now) {
            Some("The number table is not readable right now.")
        } else {
            self.move_blocker()
        };
        if let Some(why) = why {
            return self.log(Level::Warn, format!("Not measured: {why}"));
        }
        self.gap_test = Some(GapTest::start(self.guide.panel.level, self.settings.step_plus_larger));
        self.log(Level::Info, "Measuring the time between presses: X+ and Y+, then back, closer each time.");
    }

    pub fn stop_gap_test(&mut self) {
        if let Some(t) = &mut self.gap_test {
            t.cancel("stopped by you");
        }
    }

    /// The red state the app is in, if any, or that the robot is locked (blue): as the window bar shows it. (title, detail)
    fn red_state(&self, now: f64) -> Option<(String, String)> {
        let (title, detail) = &self.guide.banner;
        if title == "Needs attention" {
            Some((title.clone(), detail.clone()))
        } else if let Some(other) = self.obs.other_state(now) {
            Some((format!("The robot is {}", other.words()), other.detail().into()))
        } else if self.sim.is_none() && !self.obs.fresh(now) && self.obs.pose.is_some() {
            let why = self.obs.why_lost(now);
            Some((
                "The read-out was lost".into(),
                format!("The robot's numbers cannot be read ({why}); the ones shown are old"),
            ))
        } else {
            None
        }
    }

    /// A desktop notification whenever the app turns red, once for each time.
    fn notify_red(&mut self, now: f64) {
        let red = self.red_state(now);
        let title = red.as_ref().map(|(t, _)| t.clone());
        if title != self.red_notified {
            if let Some((t, d)) = &red {
                crate::notify::alarm(t, d, self.settings.alarm_sound);
                // A move logs it itself.
                if t == "The read-out was lost" && !self.guide.active() {
                    self.log(
                        Level::Warn,
                        format!("{t}: {}", d.trim_start_matches("The robot's numbers cannot be read ")),
                    );
                }
            }
            if self.red_notified.as_deref() == Some("The read-out was lost") && !self.guide.active() && red.is_none() {
                self.log(Level::Info, "The numbers are readable again.");
            }
            self.red_notified = title;
        }
    }
}

/// Start the background threads. They end with the process.
pub fn spawn(core: &SharedCore, bank: &Arc<Mutex<DigitBank>>, repaint: impl Fn() + Send + Clone + 'static) {
    let c = core.clone();
    std::thread::spawn(move || {
        loop {
            c.lock().unwrap().tick(clock());
            std::thread::sleep(Duration::from_millis(40));
        }
    });

    let (c, bank, redraw) = (core.clone(), bank.clone(), repaint.clone());
    std::thread::spawn(move || {
        let mut reader = TableReader::default();
        let mut last_frame = None;
        loop {
            let t0 = clock();
            let (frame, table, banner, settings, mut obs) = {
                let c = c.lock().unwrap();
                let frame = c.capture.as_ref().and_then(Capture::frame).filter(|_| c.sim.is_none());
                let once = c.capture.as_ref().is_some_and(Capture::is_discord);
                // A number counts after two readings, which must not be of the same picture.
                let seen = once && frame.as_ref().zip(last_frame.as_ref()).is_some_and(|(a, b)| Arc::ptr_eq(a, b));
                (frame.filter(|_| !seen), c.table, c.banner, c.settings.clone(), c.obs.clone())
            };
            if frame.is_some() {
                last_frame = frame.clone();
            }
            if let (Some(frame), Some(table)) = (frame, table) {
                let seq = obs.seq;
                reader.scan(
                    &frame,
                    &table,
                    banner.as_ref(),
                    t0,
                    &mut bank.lock().unwrap(),
                    settings.self_learn,
                    &mut obs,
                );
                let changed = obs.seq != seq;
                let mut c = c.lock().unwrap();
                obs.step = c.obs.step; // comes from the plugin, not from the picture
                if c.sim.is_none() {
                    c.obs = obs;
                }
                if changed {
                    redraw();
                }
            }
            let left = 1.0 / settings.ocr_fps.clamp(1.0, 60.0) - (clock() - t0);
            std::thread::sleep(Duration::from_secs_f64(left.max(0.005)));
        }
    });

    let c = core.clone();
    std::thread::spawn(move || {
        let (mut solved, mut previous): (Option<Pose>, Option<Joints>) = (None, None);
        loop {
            let pose = c.lock().unwrap().obs.pose;
            if let Some(p) = pose.filter(|_| pose != solved) {
                let s = solve_seen(&pose_to_target(&p), previous.as_ref());
                (solved, previous) = (pose, Some(s.q));
                c.lock().unwrap().set_live(s);
                repaint();
            } else {
                std::thread::sleep(Duration::from_millis(15));
            }
        }
    });
}

/// Seconds since 1970.
fn wall_clock() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reader::OtherState;

    #[test]
    fn whole_picture_watch_can_request_thirty_fps() {
        let mut core = Core::new(Settings::default(), 3);
        core.settings.ocr_fps = 30.0;
        core.whole_picture = true;
        let (_, feed) = Capture::discord();
        core.discord = Some((
            crate::config::DiscordStream {
                table: Some(Region { left: 0, top: 0, width: 1, height: 1 }),
                ..Default::default()
            },
            feed,
        ));

        assert_eq!(core.watch().expect("Discord stream is watched").0.fps, 30.0);
    }

    #[test]
    fn whole_picture_watch_uses_the_higher_camera_or_ocr_rate() {
        let mut core = Core::new(Settings { camera_fps: 24.0, ocr_fps: 10.0, ..Settings::default() }, 3);
        core.whole_picture = true;
        let (_, feed) = Capture::discord();
        core.discord = Some((crate::config::DiscordStream::default(), feed));

        assert_eq!(core.watch().expect("Discord stream is watched").0.fps, 24.0);
    }

    #[test]
    fn camera_reset_sequence_moves_before_calibration_can_continue() {
        assert_eq!(CALIBRATION_CAMERA_RESET, ["Reset Camera", "Cam Left", "Cam Up", "Reset Camera"]);
        let mut core = Core::new(Settings::default(), 3);
        core.sim = Some(Sim::new([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], 3));
        let mut now = clock();
        core.start_camera_reset_sequence(now).expect("simulation can press the camera controls");

        for expected in 1..=CALIBRATION_CAMERA_RESET.len() {
            core.tick(now);
            let reset = core.camera_reset.as_ref().expect("sequence still active");
            assert_eq!(reset.next, expected);
            assert!(reset.result.is_none());
            now = reset.next_at + 0.01;
        }

        core.tick(now);
        assert_eq!(core.take_camera_reset_result(), Some(Ok(())));
        assert!(!core.camera_reset_running());
    }

    #[test]
    fn a_failed_camera_reset_press_stops_the_sequence() {
        let mut core = Core::new(Settings::default(), 3);
        core.sim = Some(Sim::new([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], 3));
        let now = clock();
        core.start_camera_reset_sequence(now).expect("simulation can press the camera controls");
        core.camera_reset.as_mut().unwrap().awaiting = Some("Cam Left");

        core.camera_reset_press_result("Cam Left", Some("button not accepted"), now);

        assert_eq!(core.take_camera_reset_result(), Some(Err("Cam Left was not accepted: button not accepted".into())));
    }

    #[test]
    fn abort_stops_remaining_camera_reset_commands() {
        let mut core = Core::new(Settings::default(), 3);
        core.sim = Some(Sim::new([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], 3));
        core.start_camera_reset_sequence(clock()).expect("simulation can press the camera controls");
        core.tick(clock());

        core.abort();

        assert_eq!(core.take_camera_reset_result(), Some(Err("the camera reset was interrupted by Abort".into())));
    }

    #[test]
    fn a_missing_role_can_find_a_robot_server_stream_without_auto_vote() {
        let mut core = Core::new(Settings::default(), 3);
        let stream = format!("guild:{}:voice:stream", votes::ROBOT_GUILD);
        core.plugin = Some(Status {
            role: "no".into(),
            can_press: true,
            streams: vec![crate::bridge::StreamInfo { key: stream.clone(), ..Default::default() }],
            ..Default::default()
        });
        assert!(core.role_missing());
        assert_eq!(core.robot_vote_stream(), Some(stream));
        assert_eq!(core.role_vote_blocker(), Some("The Discord plugin is not connected."));
        assert!(core.go_blocker().is_some(), "automatic Go voting remains independently disabled");
    }

    #[test]
    fn a_standalone_vote_waits_for_the_role_without_starting_a_move() {
        let mut core = Core::new(Settings::default(), 3);
        core.plugin = Some(Status { role: "no".into(), ..Default::default() });
        core.role_vote = Some(RoleVote { sent_at: 1.0, acknowledged: false });

        core.bridge_event(BridgeEvent::VoteResult(None), 2.0);

        assert!(core.role_vote.is_some_and(|vote| vote.acknowledged));
        assert!(core.vote_pending.is_none());
        assert!(core.role_wait.is_none());
        assert_eq!(core.guide.banner.0, "Voted");
    }

    /// A core whose plugin may press, with the numbers read and the banner in this state.
    fn core_showing(state: Option<OtherState>) -> Core {
        let mut core = Core::new(Settings::default(), 3);
        core.plugin = Some(Status { role: "yes".into(), can_press: true, main: true, ..Default::default() });
        core.obs.set_pose([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], clock());
        (core.obs.t_frame, core.obs.banner_other) = (clock(), state);
        core
    }

    const ELSEWHERE: Target = [Some(62.0), None, None, None, None, None];

    #[test]
    fn no_move_starts_while_locked_or_powered_off() {
        for state in [OtherState::Locked, OtherState::PowerOff] {
            let mut core = core_showing(Some(state));
            assert!(core.go_blocker().is_some() && core.move_blocker().is_some());
            assert!(core.button_blocker("X+").is_some() && core.button_blocker("Cam Up").is_none());
            for mode in [Mode::Assist, Mode::Auto] {
                core.start_job(ELSEWHERE, mode);
                assert!(!core.guide.active(), "{state:?} {mode:?}");
                assert_eq!(core.guide.banner, ("Not started".into(), state.blocks().unwrap().into()));
            }
            core.go(ELSEWHERE, clock());
            assert!(!core.guide.active());
            core.obs.banner_other = None;
            core.start_job(ELSEWHERE, Mode::Assist);
            assert!(core.guide.active(), "unlocked: it goes");
        }
        assert!(core_showing(Some(OtherState::Unknown)).move_blocker().is_none());
    }

    #[test]
    fn a_running_move_stops_when_the_robot_is_locked() {
        let mut core = core_showing(None);
        core.start_job(ELSEWHERE, Mode::Assist);
        let now = clock();
        core.obs.banner_other = Some(OtherState::Locked);
        core.tick(now);
        assert!(core.guide.active(), "one picture is not enough");
        core.obs.banner_other = None;
        core.tick(now + 0.4);
        core.obs.banner_other = Some(OtherState::Locked);
        core.tick(now + 0.6);
        assert!(core.guide.active(), "counted from when it last turned locked");
        core.tick(now + 1.2);
        assert!(!core.guide.active());
        assert_eq!(core.guide.banner, ("Stopped".into(), OtherState::Locked.blocks().unwrap().into()));
    }

    /// With no job running, the app's own presses count as clicks, which keeps the step size up to date. Not while the
    /// time between presses is measured: that would stop it, as if the user had pressed.
    #[test]
    fn the_time_measurement_knows_its_own_presses() {
        let mut core = Core::new(Settings::default(), 3);
        let answer = || BridgeEvent::PressResult { button: "X+".into(), error: None };
        core.bridge_event(answer(), 1.0);
        assert_eq!(core.events, [Event::UserClick("X+".into())]);
        core.events.clear();
        core.gap_test = Some(GapTest::start(3, true));
        core.bridge_event(answer(), 2.0);
        assert_eq!(core.events, [Event::PressResult { button: "X+".into(), error: None }]);
    }
}
