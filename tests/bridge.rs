//! The local socket, driven by a stand-in for the Discord plugin.
use r08_twin::bridge::{Bridge, BridgeEvent};
use r08_twin::common::Settings;
use r08_twin::config::DiscordStream;
use r08_twin::core::Core;
use r08_twin::guide::Mode;
use r08_twin::reader::Region;
use serde_json::{Value, json};
use std::collections::BTreeSet;
use std::net::TcpStream;
use std::time::{Duration, Instant};
use tungstenite::{Message, WebSocket, client::IntoClientRequest};

type Ws = WebSocket<TcpStream>;

fn connect(port: u16, origin: Option<&str>) -> Result<Ws, String> {
    let mut req = format!("ws://127.0.0.1:{port}").into_client_request().unwrap();
    if let Some(o) = origin {
        req.headers_mut().insert("origin", o.parse().unwrap());
    }
    let s = TcpStream::connect(("127.0.0.1", port)).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    tungstenite::client(req, s).map(|(ws, _)| ws).map_err(|e| e.to_string())
}
fn discord(port: u16) -> Ws {
    connect(port, Some("https://discord.com")).unwrap()
}
fn say(ws: &mut Ws, v: Value) {
    ws.send(Message::text(v.to_string())).unwrap();
}
fn hear(ws: &mut Ws) -> Value {
    serde_json::from_str(ws.read().unwrap().to_text().unwrap()).unwrap()
}
fn wait(b: &Bridge, want: usize) -> Vec<BridgeEvent> {
    let (t, mut out) = (Instant::now(), vec![]);
    while out.len() < want && t.elapsed() < Duration::from_secs(5) {
        out.extend(b.poll());
        std::thread::sleep(Duration::from_millis(5));
    }
    out
}

#[test]
fn only_discord_may_connect() {
    let b = Bridge::start(0).unwrap();
    for origin in
        [None, Some("https://evil.example"), Some("http://discord.com"), Some("https://discord.com.evil.example")]
    {
        assert!(connect(b.port, origin).is_err(), "{origin:?}");
    }
    let _ws = discord(b.port);
    assert_eq!(wait(&b, 1), [BridgeEvent::Connected]);
    assert!(discord(b.port).read().unwrap().is_close(), "second client is turned away");
}

#[test]
fn a_window_with_the_panel_takes_over_from_one_without() {
    let b = Bridge::start(0).unwrap();
    let with_panel = || {
        let mut req = format!("ws://127.0.0.1:{}/?panel=1", b.port).into_client_request().unwrap();
        req.headers_mut().insert("origin", "https://discord.com".parse().unwrap());
        let s = TcpStream::connect(("127.0.0.1", b.port)).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        tungstenite::client(req, s).unwrap().0
    };
    let mut plain = discord(b.port);
    assert_eq!(wait(&b, 1), [BridgeEvent::Connected]);
    let mut shows = with_panel();
    assert_eq!(wait(&b, 2), [BridgeEvent::Disconnected, BridgeEvent::Connected]);
    assert!(plain.read().unwrap().is_close());
    // It keeps the connection against both kinds.
    assert!(with_panel().read().unwrap().is_close());
    assert!(discord(b.port).read().unwrap().is_close());
    b.press("X+").unwrap();
    assert_eq!(hear(&mut shows)["custom_id"], "move:x_plus");
    // Until its panel is gone.
    say(&mut shows, json!({"type": "status", "main": false, "note": "not on screen"}));
    let [BridgeEvent::Status(s)] = &wait(&b, 1)[..] else { panic!() };
    assert_eq!((s.main, s.note.as_str()), (false, "not on screen"));
    let _next = with_panel();
    assert_eq!(wait(&b, 2), [BridgeEvent::Disconnected, BridgeEvent::Connected]);
}

#[test]
fn presses_highlights_and_clicks() {
    let b = Bridge::start(0).unwrap();
    assert!(b.press("X+").is_err(), "nobody connected");
    let mut ws = discord(b.port);
    wait(&b, 1);
    b.highlight(Some("Step-"));
    assert_eq!(hear(&mut ws), json!({"type": "highlight", "custom_id": "robot_step:minus"}));
    b.press("X+").unwrap();
    let m = hear(&mut ws);
    assert_eq!(m["custom_id"], "move:x_plus");
    say(&mut ws, json!({"type": "press_result", "id": 999, "error": null})); // unknown id: ignored
    say(&mut ws, json!({"type": "press_result", "id": m["id"], "error": "nope"}));
    say(&mut ws, json!({"type": "clicked", "custom_id": "robot:abort"}));
    say(&mut ws, json!({"type": "clicked", "custom_id": "something:else"}));
    drop(ws);
    assert_eq!(
        wait(&b, 3),
        [
            BridgeEvent::PressResult { button: "X+".into(), error: Some("nope".into()) },
            BridgeEvent::Clicked("Abort".into()),
            BridgeEvent::Disconnected,
        ]
    );
}

/// Tick the core until `done`, with a steady reading.
fn until(core: &mut Core, done: impl Fn(&Core) -> bool) {
    let t = Instant::now();
    while !done(core) {
        assert!(t.elapsed() < Duration::from_secs(5), "timed out; plugin {:?}", core.plugin);
        let now = r08_twin::common::clock();
        core.obs.set_pose([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], now);
        core.tick(now);
        std::thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn automatic_job_needs_permission_and_stops_on_disconnect() {
    let mut core = Core::new(Settings::default(), 2);
    let b = Bridge::start(0).unwrap();
    let mut ws = discord(b.port);
    core.bridge = Some(b);
    let status = |can: bool| json!({"type": "status", "main": true, "safe": true, "can_press": can, "role": "yes", "text": "Step: 1 in / 2"});
    let target = [Some(62.0), None, None, None, None, None];

    say(&mut ws, status(false));
    until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.main));
    assert_eq!(core.guide.panel.level, 3, "step size comes from the panel text");
    core.start_job(target, Mode::Auto);
    assert!(!core.guide.active(), "not allowed in the plugin");

    say(&mut ws, status(true));
    until(&mut core, |c| c.press_blocker().is_none());
    core.start_job(target, Mode::Auto);
    until(&mut core, |c| c.guide.banner.0.starts_with("Pressing"));
    let press = loop {
        let m = hear(&mut ws);
        if m["type"] == "press" {
            break m;
        }
        core.tick(r08_twin::common::clock());
    };
    assert_eq!(press["custom_id"], "move:x_plus");
    drop(ws);
    until(&mut core, |c| !c.guide.active());
    assert!(core.guide.banner.1.contains("disconnected"));
    core.abort();
    assert!(core.log.iter().any(|l| l.text.contains("ABORT WAS NOT SENT")));
}

#[test]
fn plugin_and_app_agree_on_button_ids() {
    let ts = include_str!("../equicord-plugin/r08Twin/panel.ts");
    assert!(ts.contains(&format!("ROBOT_GUILD = \"{}\"", r08_twin::votes::ROBOT_GUILD)), "same server");
    let ts = include_str!("../equicord-plugin/r08Twin/panel.ts");
    let list = ts.split("BUTTON_IDS: ReadonlySet<string> = new Set([").nth(1).unwrap().split("]);").next().unwrap();
    let plugin: BTreeSet<&str> = list.split('"').skip(1).step_by(2).collect();
    let app: BTreeSet<&str> = r08_twin::panel::BUTTONS.iter().map(|(_, id)| *id).collect();
    assert_eq!(plugin, app);
}

#[test]
fn reads_a_stream_and_chat_through_the_plugin() {
    let mut core = Core::new(Settings::default(), 2);
    core.bridge = Some(Bridge::start(0).unwrap());
    let table = Region { left: 2, top: 1, width: 2, height: 1 };
    let stream =
        DiscordStream { key: "guild:1:2:3".into(), size: Some([6, 4]), table: Some(table), ..Default::default() };
    core.use_discord(&stream);
    let mut ws = discord(core.bridge.as_ref().unwrap().port);
    let until = |core: &mut Core, done: &dyn Fn(&Core) -> bool| {
        let t = Instant::now();
        while !done(core) {
            assert!(t.elapsed() < Duration::from_secs(5));
            core.tick(0.0);
            std::thread::sleep(Duration::from_millis(5));
        }
    };
    until(&mut core, &|c| c.plugin.is_some());
    let wish = hear(&mut ws);
    assert_eq!(
        (&wish["type"], &wish["stream"], &wish["size"], &wish["regions"]),
        (&json!("watch"), &json!("guild:1:2:3"), &json!([6, 4]), &json!([[2, 1, 2, 1]]))
    );

    let picture = |numbers: &[u32], pixels: &[u8]| {
        let head = numbers.iter().flat_map(|n| n.to_le_bytes());
        Message::binary(head.chain(pixels.iter().copied()).collect::<Vec<u8>>())
    };
    // Damaged ones are left out.
    for (numbers, len) in [(&[6, 4, 1, 5, 1, 2, 1][..], 8), (&[6, 4, 1, 2, 1, 2, 1], 7), (&[6], 0), (&[6, 4, 9], 0)] {
        ws.send(picture(numbers, &vec![9; len])).unwrap();
    }
    ws.send(picture(&[6, 4, 1, 2, 1, 2, 1], &[1, 2, 3, 0, 4, 5, 6, 0])).unwrap();
    until(&mut core, &|c| c.capture.as_ref().unwrap().frame().is_some());
    let frame = core.capture.as_ref().unwrap().frame().unwrap();
    assert_eq!((frame.w, frame.h), (6, 4));
    assert_eq!([frame.pixel(2, 1), frame.pixel(3, 1), frame.pixel(4, 1)], [[1, 2, 3], [4, 5, 6], [0, 0, 0]]);
    // Without new pictures there must soon be no reading.
    std::thread::sleep(Duration::from_millis(2100));
    assert!(core.capture.as_ref().unwrap().frame().is_none());

    core.whole_picture = true;
    core.tick(0.0);
    assert_eq!(hear(&mut ws)["regions"], json!([]));
    core.use_share(None, None, None);
    core.tick(0.0);
    assert_eq!(hear(&mut ws)["stream"], Value::Null);

    say(
        &mut ws,
        json!({"type": "chat", "messages": [{"id": "5", "author": "A", "text": "X 1 Y 2"}, {"id": "6", "text": "hi"}]}),
    );
    say(&mut ws, json!({"type": "chat_deleted", "id": "6"}));
    say(
        &mut ws,
        json!({"type": "status", "main": true, "streams": [{"key": "guild:1:2:3", "name": "S", "viewers": 7}]}),
    );
    until(&mut core, &|c| c.plugin.as_ref().unwrap().main);
    let chat: Vec<_> = core.chat.newest_first().collect();
    assert_eq!((chat.len(), chat[0].author.as_str(), chat[0].poses.len()), (1, "A", 1));
    assert_eq!(core.plugin.as_ref().unwrap().streams[0].viewers, 7);
}

#[test]
fn the_panel_may_be_off_screen_if_the_plugin_opens_it() {
    use r08_twin::bridge::Status;
    let mut core = Core::new(Settings::default(), 2);
    let status = |main, opens| Some(Status { can_press: true, role: "yes".into(), main, opens, ..Default::default() });
    for (main, opens, ok) in [(true, false, true), (false, true, true), (false, false, false)] {
        core.plugin = status(main, opens);
        assert_eq!(core.press_blocker().is_none(), ok);
    }
}

#[test]
fn without_the_role_nothing_moves() {
    let mut core = Core::new(Settings::default(), 2);
    let b = Bridge::start(0).unwrap();
    let mut ws = discord(b.port);
    core.bridge = Some(b);
    core.obs.set_pose([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], r08_twin::common::clock());
    let target = [Some(62.0), None, None, None, None, None];
    let status = |role: &str| json!({"type": "status", "main": true, "can_press": true, "role": role, "text": role});
    for (role, ok) in [("no", false), ("unknown", false), ("", false), ("yes", true)] {
        say(&mut ws, status(role));
        until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.main && p.text == role));
        assert_eq!(core.press_blocker().is_none(), ok, "{role}");
        for mode in [Mode::Assist, Mode::Auto] {
            core.start_job(target, mode);
            assert_eq!(core.guide.active(), ok, "{role}");
            core.stop_job();
        }
    }
    // Losing it stops a job, also one where the user does the clicking.
    core.start_job(target, Mode::Assist);
    say(&mut ws, status("no"));
    until(&mut core, |c| !c.guide.active());
}

#[test]
fn the_controller_starts_a_move_only_when_it_can() {
    use r08_twin::sim::Sim;
    let mut core = Core::new(Settings::default(), 2);
    let target = Ok([Some(62.0), None, None, None, None, None]);
    let now = r08_twin::common::clock;
    core.pad_go(&target, now());
    assert!(!core.guide.active() && core.guide.banner.1.contains("not readable"));

    core.sim = Some(Sim::new([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], 3));
    core.tick(now());
    std::thread::sleep(std::time::Duration::from_millis(500));
    core.tick(now());
    core.pad_go(&Ok([None; 6]), now());
    assert!(!core.guide.active() && core.guide.banner.1.contains("no target"));
    core.pad_go(&Err("abc is not a number".into()), now());
    assert!(!core.guide.active() && core.guide.banner.1.contains("abc"));
    core.pad_go(&target, now());
    assert!(core.guide.active() && core.guide.mode() == Mode::Auto);

    // Not while the robot still moves.
    until(&mut core, |c| c.obs.busy == Some(true));
    core.stop_job();
    core.pad_go(&target, now());
    assert!(!core.guide.active() && core.guide.banner.1.contains("still moving"));
}

#[test]
fn with_the_role_go_never_votes() {
    assert!(!Settings::default().vote_on_go, "off unless turned on");
    let mut core = Core::new(Settings { vote_on_go: true, ..Default::default() }, 2);
    core.bridge = Some(Bridge::start(0).unwrap());
    let table = Region { left: 30, top: 30, width: 200, height: 60 };
    let stream = DiscordStream {
        key: "guild:990738288765698169:2:3".into(),
        size: Some([866, 488]),
        table: Some(table),
        ..Default::default()
    };
    core.use_discord(&stream);
    let mut ws = discord(core.bridge.as_ref().unwrap().port);
    let status = |role: &str, controllers: Value| {
        json!({"type": "status", "main": true, "can_press": true, "role": role, "text": "Step: 1 in / 2",
            "streams": [{"key": "guild:990738288765698169:2:3", "controllers": controllers}]})
    };
    say(&mut ws, status("yes", json!([])));
    until(&mut core, |c| c.press_blocker().is_none());
    let watch = loop {
        let m = hear(&mut ws);
        if m["type"] == "watch" {
            break m;
        }
    };
    assert_eq!(watch["regions"], json!([[30, 30, 200, 60]]), "the Votes box is not read");
    let target = [Some(62.0), None, None, None, None, None];
    let now = r08_twin::common::clock;

    // With the role, Go starts at once.
    core.go(target, now());
    assert!(core.guide.active() && core.vote_state(now()) == "none");
    core.stop_job();

    // Somebody else who can move the robot is in the voice chat: ask first, then start, still without a vote.
    say(&mut ws, status("yes", json!(["alice"])));
    until(&mut core, |c| c.plugin.as_ref().unwrap().streams[0].controllers.len() == 1);
    core.go(target, now());
    assert!(
        !core.guide.active() && core.guide.banner.1.starts_with("alice in the voice chat has the Stream Controller")
    );
    assert!(core.guide.banner.1.ends_with("start anyway.") && !core.guide.banner.1.contains("vote"));
    core.go(target, now());
    assert!(core.guide.active() && core.vote_state(now()) == "none", "no vote with the role");
    core.stop_job();

    // A role that cannot be checked is not taken as missing: nothing starts, and nothing votes.
    say(&mut ws, status("unknown", json!([])));
    until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.role == "unknown"));
    core.go(target, now());
    core.go(target, now());
    assert!(!core.guide.active() && core.vote_state(now()) == "none");
    assert!(core.guide.banner.1.contains("Could not check"), "{}", core.guide.banner.1);
}

/// A port the system says is free now. Never the real 42808.
fn free_port() -> u16 {
    let b = Bridge::start(0).unwrap();
    let p = b.port;
    drop(b);
    // Dropping the bridge frees the port at once.
    std::net::TcpListener::bind(("127.0.0.1", p)).expect("the dropped bridge let its port go");
    p
}

#[test]
fn switching_the_port_switches_the_account() {
    let (main_port, alt_port) = (free_port(), free_port());
    let mut core = Core::new(Settings::default(), 2);
    core.listen(main_port, 0.0);
    let status =
        |who: &str| json!({"type": "status", "main": true, "role": "yes", "text": "Step: 1 in", "account": who});

    let mut main = discord(main_port);
    say(&mut main, status("mymain"));
    until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.account == "mymain"));

    core.listen(alt_port, 0.0);
    assert!(core.plugin.is_none(), "the main account is let go");
    assert!(main.read().map_or(true, |m| m.is_close()), "and its connection ends");
    assert!(TcpStream::connect(("127.0.0.1", main_port)).is_err(), "nobody listens on the old port");

    let mut alt = discord(alt_port);
    say(&mut alt, status("myalt"));
    until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.account == "myalt"));
}

#[test]
fn without_the_role_go_votes_for_it_and_starts_when_it_comes() {
    let mut core = Core::new(Settings { vote_on_go: true, ..Default::default() }, 2);
    core.bridge = Some(Bridge::start(0).unwrap());
    let mut ws = discord(core.bridge.as_ref().unwrap().port);
    let status = |role: &str| {
        json!({"type": "status", "main": true, "can_press": true, "role": role, "text": "Step: 1 in / 2",
            "streams": [{"key": "guild:990738288765698169:2:3", "controllers": []}]})
    };
    say(&mut ws, status("no"));
    until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.role == "no"));
    assert!(core.press_blocker().is_some() && core.go_blocker().is_none(), "Go may vote for the role");
    let target = [Some(62.0), None, None, None, None, None];
    let now = r08_twin::common::clock;

    core.go(target, now());
    assert_eq!(core.guide.banner.0, "Press Go again");
    assert!(core.guide.banner.1.contains("Stream Controller role"), "{}", core.guide.banner.1);
    core.go(target, now());
    let vote = loop {
        let m = hear(&mut ws);
        if m["type"] == "vote" {
            break m;
        }
    };
    assert_eq!(vote["stream"], "guild:990738288765698169:2:3", "votes in the stream on the robot's server");
    say(&mut ws, json!({"type": "vote_result", "error": null}));
    until(&mut core, |c| c.guide.banner.0 == "Voted");
    for _ in 0..20 {
        until(&mut core, |_| true);
    }
    assert!(!core.guide.active(), "waits for the role");
    say(&mut ws, status("yes"));
    until(&mut core, |c| c.guide.active());
    assert_eq!(core.guide.mode(), Mode::Auto);
    core.stop_job();
    let next_vote = |ws: &mut Ws| loop {
        if hear(ws)["type"] == "vote" {
            break;
        }
    };

    // A refused vote starts nothing.
    say(&mut ws, status("no"));
    until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.role == "no"));
    core.go(target, now());
    core.go(target, now());
    next_vote(&mut ws);
    say(&mut ws, json!({"type": "vote_result", "error": "too soon after the last vote"}));
    until(&mut core, |c| c.guide.banner.0 == "Not started");
    assert!(core.guide.banner.1.contains("too soon") && !core.guide.active());

    // Abort forgets a vote that is on its way, and its move.
    core.go(target, now());
    core.go(target, now());
    next_vote(&mut ws);
    core.abort();
    say(&mut ws, json!({"type": "vote_result", "error": null}));
    say(&mut ws, status("yes"));
    let t = Instant::now();
    while t.elapsed() < Duration::from_millis(1500) {
        until(&mut core, |_| true);
        assert!(!core.guide.active());
    }

    // With voting turned off, it says where the role comes from.
    say(&mut ws, status("no"));
    until(&mut core, |c| c.plugin.as_ref().is_some_and(|p| p.role == "no"));
    core.settings.vote_on_go = false;
    core.go(target, now());
    assert!(!core.guide.active() && core.guide.banner.0 == "Not started");
    assert!(core.guide.banner.1.contains("comes from the stream's vote"), "{}", core.guide.banner.1);
}

/// One ask as the Sunbird plugin makes it: status and body of the answer.
fn ask(port: u16, headers: &[(&str, &str)], body: Value) -> (u16, Value) {
    use std::io::{Read, Write};
    let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let body = body.to_string();
    let mut req = format!("POST /sunbird HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: {}\r\n", body.len());
    for (k, v) in headers {
        req += &format!("{k}: {v}\r\n");
    }
    req += "\r\n";
    s.write_all(req.as_bytes()).unwrap();
    s.write_all(body.as_bytes()).unwrap();
    let mut out = String::new();
    s.read_to_string(&mut out).unwrap();
    let status = out[9..12].parse().unwrap();
    let json = out.split_once("\r\n\r\n").map_or(Value::Null, |(_, b)| serde_json::from_str(b).unwrap_or(Value::Null));
    (status, json)
}
const SUNBIRD: &[(&str, &str)] = &[("X-R08-Twin", "1"), ("Content-Type", "application/json")];

#[test]
fn the_sunbird_plugin_asks_over_http() {
    let b = Bridge::start(0).unwrap();
    // Web pages say where they are from, and cannot send the header without asking first.
    let page = [("X-R08-Twin", "1"), ("Origin", "https://evil.example")];
    assert_eq!(ask(b.port, &page, json!({"session": "a"})).0, 403);
    assert_eq!(ask(b.port, &[], json!({"session": "a"})).0, 403);
    assert!(b.poll().is_empty());

    let hello = json!({"session": "a", "panel": true, "messages": [{"type": "hello", "protocol": 1}]});
    let (status, answer) = ask(b.port, SUNBIRD, hello);
    assert_eq!((status, answer["messages"].clone()), (200, json!([])));
    assert_eq!(wait(&b, 1), [BridgeEvent::Connected]);

    // What the app has for it comes with the next ask.
    b.press("X+").unwrap();
    let (_, answer) = ask(b.port, SUNBIRD, json!({"session": "a", "messages": []}));
    let press = &answer["messages"][0];
    assert_eq!(press["custom_id"], "move:x_plus");
    let id = press["id"].clone();
    let done = json!({"session": "a", "messages": [{"type": "press_result", "id": id, "error": null}, {"type": "clicked", "custom_id": "move:y_plus"}]});
    assert_eq!(ask(b.port, SUNBIRD, done).0, 200);
    assert_eq!(
        wait(&b, 2),
        [BridgeEvent::PressResult { button: "X+".into(), error: None }, BridgeEvent::Clicked("Y+".into())]
    );

    // Another Discord without the panel is turned away; the one that is there stays.
    assert_eq!(ask(b.port, SUNBIRD, json!({"session": "b", "messages": []})).0, 409);
    let t = Instant::now();
    assert_eq!(ask(b.port, SUNBIRD, json!({"session": "a", "messages": []})).0, 200);
    assert!(t.elapsed() >= Duration::from_millis(300), "an ask with nothing to answer waits a little");

    // Asks that stop end it.
    std::thread::sleep(Duration::from_secs(4));
    assert_eq!(wait(&b, 1), [BridgeEvent::Disconnected]);
    // And the Equicord plugin can connect as before.
    let _ws = discord(b.port);
    assert_eq!(wait(&b, 1), [BridgeEvent::Connected]);
}

/// Posts like the Sunbird capture library (`sunbird-plugin/native`): a packed picture, and a note in a header.
fn post_picture(port: u16, headers: &[(&str, &str)], picture: &[u8]) -> (u16, Value) {
    use std::io::{Read, Write};
    let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
    s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    let mut req = format!("POST /sunbird/picture HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Length: {}\r\n", picture.len());
    for (k, v) in headers {
        req += &format!("{k}: {v}\r\n");
    }
    req += "\r\n";
    s.write_all(req.as_bytes()).unwrap();
    s.write_all(picture).unwrap();
    let mut out = String::new();
    s.read_to_string(&mut out).unwrap();
    let json = out.split_once("\r\n\r\n").map_or(Value::Null, |(_, b)| serde_json::from_str(b).unwrap_or(Value::Null));
    (out[9..12].parse().unwrap(), json)
}

#[test]
fn the_sunbird_capture_library_posts_pictures() {
    use r08_twin::bridge::Watch;
    use r08_twin::capture::Capture;
    let b = Bridge::start(0).unwrap();
    let page = [("X-R08-Twin", "1"), ("Origin", "https://evil.example")];
    assert_eq!(post_picture(b.port, &page, &[]).0, 403);

    // Until the app wants a stream, it is told so, and says why it has nothing.
    let quiet = [("X-R08-Twin", "1"), ("X-R08-Note", "Discord shows no video at the moment")];
    let (status, answer) = post_picture(b.port, &quiet, &[]);
    assert_eq!((status, answer), (200, json!({"type": "watch", "stream": null})));

    // Its word stands in for the plugin's, which cannot see the picture.
    let hello = json!({"session": "a", "panel": true, "messages": [{"type": "hello", "protocol": 1},
        {"type": "status", "video_note": "Sunbird plugins cannot pass on the stream's picture"}]});
    assert_eq!(ask(b.port, SUNBIRD, hello).0, 200);
    let events = wait(&b, 2);
    let BridgeEvent::Status(s) = &events[1] else { panic!("{events:?}") };
    assert_eq!(s.video_note, "Discord shows no video at the moment");

    let (capture, feed) = Capture::discord();
    let watch = Watch { stream: "guild:1:2:3".into(), fps: 5.0, size: Some([2, 1]), regions: vec![] };
    b.watch(Some((watch, feed)));
    let mut picture: Vec<u8> = [2u32, 1, 1, 0, 0, 2, 1].iter().flat_map(|n| n.to_le_bytes()).collect();
    picture.extend([255, 0, 0, 255, 0, 0, 255, 255]);
    let going = [("X-R08-Twin", "1"), ("X-R08-Note", "")];
    let (status, answer) = post_picture(b.port, &going, &picture);
    assert_eq!(status, 200);
    assert_eq!(answer["stream"], "guild:1:2:3");
    assert_eq!(answer["size"], json!([2, 1]));
    let frame = capture.frame().expect("the picture arrived");
    assert_eq!((frame.w, frame.h, &frame.bgra[..8]), (2, 1, &[0, 0, 255, 255, 255, 0, 0, 255][..]));

    // A picture that isn't one is refused.
    assert_eq!(post_picture(b.port, &going, &[1, 2, 3]).0, 400);
    // Once it has pictures, nothing is wrong.
    assert_eq!(
        ask(b.port, SUNBIRD, json!({"session": "a", "messages": [{"type": "status", "video_note": "x"}]})).0,
        200
    );
    let events = wait(&b, 1);
    let BridgeEvent::Status(s) = &events[0] else { panic!("{events:?}") };
    assert_eq!(s.video_note, "");
}
