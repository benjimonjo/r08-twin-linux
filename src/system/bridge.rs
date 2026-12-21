//! Local server that the Discord plugin connects to: the Equicord plugin over a WebSocket, and the Sunbird plugin for
//! Discord Phoenix, which has no WebSocket, by asking over plain HTTP again and again (see [`serve_http`]).
//!
//! Listens on 127.0.0.1 only and turns away anything that is not Discord's own page or Phoenix, so another website
//! open in a browser cannot talk to it. One client at a time: several Discord windows may each run the plugin, so one
//! that shows the panel takes over from one that does not. Messages are small JSON objects, the same both ways; see
//! `equicord-plugin/README.md`.
use crate::capture::Feed;
use crate::chat;
use crate::common::STEP_LEVELS;
use crate::panel;
use anyhow::{Context, Result};
use base64::Engine;
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use tungstenite::handshake::server::{ErrorResponse, Request, Response};
use tungstenite::protocol::WebSocketConfig;
use tungstenite::{Message, WebSocket, accept_hdr_with_config};

const PROTOCOL: u64 = 1;
/// A whole picture of a 4K stream.
const MAX_MESSAGE: usize = 40 << 20;
const ORIGINS: [&str; 3] = ["https://discord.com", "https://ptb.discord.com", "https://canary.discord.com"];

/// A stream on the robot's Discord server.
#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct StreamInfo {
    pub key: String,
    /// Who is streaming.
    pub name: String,
    pub channel: String,
    /// The voice channel's status text.
    pub topic: String,
    /// Open in Discord, so that its picture can be read.
    pub watching: bool,
    /// Discord's word for how the connection is doing, e.g. `ACTIVE` or `PAUSED`.
    pub state: String,
    pub viewers: u32,
    /// Other people in its voice channel who have the Stream Controller role.
    pub controllers: Vec<String>,
}

/// What the app wants to see of a stream.
#[derive(Clone, Debug, PartialEq)]
pub struct Watch {
    pub stream: String,
    pub fps: f64,
    /// Scale the picture to this size.
    pub size: Option<[u32; 2]>,
    /// Parts of the picture as x, y, width and height. None: all of it.
    pub regions: Vec<[i64; 4]>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Status {
    /// The jog panel is on screen in Discord.
    pub main: bool,
    /// The safe-position panel is on screen.
    pub safe: bool,
    /// The user allowed pressing in the plugin settings.
    pub can_press: bool,
    /// Whether the Discord account has the role that the robot needs: `yes`, `no` or `unknown`.
    pub role: String,
    /// The plugin brings the panel on screen by itself when a button is pressed.
    pub opens: bool,
    /// Text of the jog panel message.
    pub text: String,
    /// Why the jog panel cannot be used, if it cannot.
    pub note: String,
    pub streams: Vec<StreamInfo>,
    /// Why there is no picture of the wanted stream, if there is none.
    pub video_note: String,
    /// The Discord account the plugin runs in.
    pub account: String,
}

#[derive(Clone, Debug, PartialEq)]
pub enum BridgeEvent {
    Connected,
    Disconnected,
    Status(Status),
    Clicked(String),
    Chat(Vec<chat::Message>),
    ChatDeleted(String),
    PressResult {
        button: String,
        error: Option<String>,
    },
    /// The answer to [`Bridge::vote`]: `None` if it was sent.
    VoteResult(Option<String>),
    /// The answer to [`Bridge::say`]: `None` if it was sent.
    SayResult(Option<String>),
    /// A full uncropped frame of a stream, the answer to [`Bridge::snapshot`].
    Snapshot {
        channel: String,
        image: Vec<u8>,
    },
}

/// The Sunbird plugin, which asks over HTTP for what the app has for it.
struct Asker {
    /// Changes each time the plugin starts.
    session: String,
    /// The connection it is, as counted by [`Link::current`].
    me: u64,
    from_app: Receiver<Value>,
    last: Instant,
}

#[derive(Default)]
struct Link {
    to_plugin: Option<Sender<Value>>,
    asker: Option<Asker>,
    /// Counts connections, so that one that was replaced can tell.
    current: u64,
    /// The connected window shows the jog panel.
    has_panel: bool,
    next_id: u64,
    pending: HashMap<u64, String>,
    watch: Option<(Watch, Feed)>,
    /// What the Sunbird capture library last said about the picture, and when: it stands in for the plugin's word.
    capture: Option<(String, Instant)>,
    /// The bridge was dropped: stop listening and let the connection go.
    stopped: bool,
}

pub struct Bridge {
    link: Arc<Mutex<Link>>,
    events: Receiver<BridgeEvent>,
    pub port: u16,
    listener: Option<std::thread::JoinHandle<()>>,
}

impl Bridge {
    /// Start listening. Port 0 picks a free one (for tests).
    pub fn start(port: u16) -> Result<Self> {
        let listener =
            TcpListener::bind(("127.0.0.1", port)).with_context(|| format!("port {port} is not available"))?;
        let port = listener.local_addr()?.port();
        let link = Arc::new(Mutex::new(Link::default()));
        let (tx, events) = channel();
        let shared = link.clone();
        let listener = std::thread::Builder::new().name("bridge".into()).spawn(move || {
            for stream in listener.incoming().flatten() {
                if shared.lock().unwrap().stopped {
                    break;
                }
                let (shared, tx) = (shared.clone(), tx.clone());
                std::thread::spawn(move || {
                    if asks_over_http(&stream) {
                        serve_http(stream, &shared, &tx);
                    } else if let Some((ws, panel)) = handshake(stream) {
                        serve(ws, panel, &shared, &tx);
                    }
                });
            }
        })?;
        Ok(Self { link, events, port, listener: Some(listener) })
    }

    pub fn poll(&self) -> Vec<BridgeEvent> {
        self.events.try_iter().collect()
    }

    /// Ask the plugin to press a panel button. Answered by [`BridgeEvent::PressResult`].
    pub fn press(&self, button: &str) -> Result<(), &'static str> {
        let id = panel::id_of(button).ok_or("unknown button")?;
        let mut link = self.link.lock().unwrap();
        let link = &mut *link;
        let tx = link.to_plugin.as_ref().ok_or("the Discord plugin is not connected")?;
        link.next_id += 1;
        link.pending.insert(link.next_id, button.to_owned());
        tx.send(json!({"type": "press", "id": link.next_id, "custom_id": id}))
            .map_err(|_| "the Discord plugin is not connected")
    }

    /// Ask the plugin to send `/vote` for the logged-in account in the voice channel of this stream.
    pub fn vote(&self, stream: &str) -> Result<(), &'static str> {
        let link = self.link.lock().unwrap();
        let tx = link.to_plugin.as_ref().ok_or("the Discord plugin is not connected")?;
        tx.send(json!({"type": "vote", "stream": stream})).map_err(|_| "the Discord plugin is not connected")
    }

    /// Send a chat message the user typed in the app to one of the robot's channels, as if typed in Discord.
    pub fn say(&self, channel_id: &str, text: &str) -> Result<(), &'static str> {
        let link = self.link.lock().unwrap();
        let tx = link.to_plugin.as_ref().ok_or("the Discord plugin is not connected")?;
        tx.send(json!({"type": "say", "channel_id": channel_id, "text": text}))
            .map_err(|_| "the Discord plugin is not connected")
    }

    /// Read a stream's picture, or none. Cheap to call again with the same wishes.
    pub fn watch(&self, watch: Option<(Watch, Feed)>) {
        let mut link = self.link.lock().unwrap();
        let changed = link.watch.as_ref().map(|w| &w.0) != watch.as_ref().map(|w| &w.0);
        link.watch = watch;
        if changed && let Some(tx) = &link.to_plugin {
            let _ = tx.send(watch_message(&link.watch));
        }
    }

    /// Outline a button in Discord, or none.
    pub fn highlight(&self, button: Option<&str>) {
        if let Some(tx) = &self.link.lock().unwrap().to_plugin {
            let _ = tx.send(json!({"type": "highlight", "custom_id": button.and_then(panel::id_of)}));
        }
    }

    /// Ask the plugin for a full uncropped frame of a stream. Returns when the snapshot arrives via BridgeEvent.
    pub fn snapshot(&self, channel: &str) -> Result<(), &'static str> {
        let link = self.link.lock().unwrap();
        let tx = link.to_plugin.as_ref().ok_or("the Discord plugin is not connected")?;
        tx.send(json!({"type": "snapshot", "channel_id": channel})).map_err(|_| "the Discord plugin is not connected")
    }
}

/// Stop listening, so that the port is free again, and let the plugin go.
impl Drop for Bridge {
    fn drop(&mut self) {
        {
            let mut l = self.link.lock().unwrap();
            l.stopped = true;
            l.current += 1;
            l.to_plugin = None;
        }
        // Wakes the listener, which then sees that it is stopped and closes the port.
        if TcpStream::connect(("127.0.0.1", self.port)).is_ok()
            && let Some(t) = self.listener.take()
        {
            let _ = t.join();
        }
    }
}

fn watch_message(watch: &Option<(Watch, Feed)>) -> Value {
    match watch {
        Some((w, _)) => {
            json!({"type": "watch", "stream": w.stream, "fps": w.fps, "size": w.size, "regions": w.regions})
        }
        None => json!({"type": "watch", "stream": null}),
    }
}

#[allow(clippy::result_large_err)] // type fixed by tungstenite
fn check_origin(req: &Request, resp: Response) -> Result<Response, ErrorResponse> {
    let origin = req.headers().get("origin").and_then(|o| o.to_str().ok()).unwrap_or("");
    if ORIGINS.contains(&origin) {
        return Ok(resp);
    }
    let mut no = ErrorResponse::new(Some("only the Discord client may connect".into()));
    *no.status_mut() = tungstenite::http::StatusCode::FORBIDDEN;
    Err(no)
}

/// Also tells whether the window says that it shows the jog panel.
fn handshake(stream: TcpStream) -> Option<(WebSocket<TcpStream>, bool)> {
    stream.set_read_timeout(Some(Duration::from_secs(3))).ok()?;
    let mut panel = false;
    #[allow(clippy::result_large_err)] // type fixed by tungstenite
    let check = |req: &Request, resp: Response| {
        panel = req.uri().query() == Some("panel=1");
        check_origin(req, resp)
    };
    let config = WebSocketConfig::default().max_message_size(Some(MAX_MESSAGE)).max_frame_size(Some(MAX_MESSAGE));
    let ws = accept_hdr_with_config(stream, check, Some(config)).ok()?;
    // Short reads so outgoing messages never wait long.
    ws.get_ref().set_read_timeout(Some(Duration::from_millis(20))).ok()?;
    ws.get_ref().set_nodelay(true).ok()?;
    Some((ws, panel))
}

/// A new connection from the plugin: it takes over from the one there is, if any, when it shows the panel and that one
/// does not. Returns what it is counted as, and where the app's messages for it go; none if it is turned away.
fn connect(l: &mut Link, panel: bool, events: &Sender<BridgeEvent>) -> Option<(u64, Receiver<Value>)> {
    if l.to_plugin.is_some() {
        if !panel || l.has_panel {
            return None;
        }
        let _ = events.send(BridgeEvent::Disconnected);
    }
    let (tx, rx) = channel::<Value>();
    if l.watch.is_some() {
        let _ = tx.send(watch_message(&l.watch));
    }
    l.to_plugin = Some(tx);
    l.asker = None;
    l.has_panel = panel;
    l.pending.clear();
    l.current += 1;
    let _ = events.send(BridgeEvent::Connected);
    Some((l.current, rx))
}

/// The connection counted as `me` is over, if it is still the one there is.
fn disconnect(l: &mut Link, me: u64, events: &Sender<BridgeEvent>) {
    if l.current == me {
        l.to_plugin = None;
        l.asker = None;
        l.has_panel = false;
        l.pending.clear();
        let _ = events.send(BridgeEvent::Disconnected);
    }
}

fn serve(mut ws: WebSocket<TcpStream>, panel: bool, link: &Mutex<Link>, events: &Sender<BridgeEvent>) {
    let Some((me, rx)) = connect(&mut link.lock().unwrap(), panel, events) else {
        let _ = ws.close(None);
        let _ = ws.flush();
        return;
    };
    'run: loop {
        if link.lock().unwrap().current != me {
            break;
        }
        for msg in rx.try_iter() {
            if ws.send(Message::text(msg.to_string())).is_err() {
                break 'run;
            }
        }
        match ws.read() {
            Ok(Message::Text(t)) => {
                let Ok(v) = serde_json::from_str::<Value>(&t) else { continue };
                if v["type"] == "hello" && v["protocol"] != PROTOCOL {
                    break;
                }
                let mut l = link.lock().unwrap();
                if l.current != me {
                    break;
                }
                if let Some(e) = parse(&v, &mut l) {
                    let _ = events.send(e);
                }
            }
            Ok(Message::Binary(picture)) => {
                let feed = {
                    let l = link.lock().unwrap();
                    l.watch.as_ref().filter(|_| l.current == me).map(|w| w.1.clone())
                };
                feed.and_then(|f| f.put(&picture));
            }
            Ok(Message::Close(_)) => break,
            Ok(_) => {}
            Err(tungstenite::Error::Io(e))
                if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(_) => break,
        }
    }
    disconnect(&mut link.lock().unwrap(), me, events);
    let _ = ws.close(None);
    let _ = ws.flush();
}

/// The path the Sunbird plugin asks at.
const HTTP_PATH: &str = "/sunbird";
/// The header it sends, which a web page cannot send to another site without asking first.
const HTTP_HEADER: &str = "x-r08-twin";
/// How long an ask waits for something to answer with, and how long without asks before the plugin counts as gone.
const HTTP_WAIT: Duration = Duration::from_millis(400);
const HTTP_GONE: Duration = Duration::from_secs(3);
const HTTP_MOST: usize = 4 << 20;
/// Where the Sunbird capture library posts pictures, which are as large as the WebSocket's.
const PICTURE_PATH: &str = "/sunbird/picture";
/// The header with which it says why it has no picture, if it has none.
const NOTE_HEADER: &str = "x-r08-note";

/// Whether the connection starts with the Sunbird plugin's HTTP ask, rather than a WebSocket's.
fn asks_over_http(stream: &TcpStream) -> bool {
    let start = format!("POST {HTTP_PATH}");
    let mut buf = [0u8; 16];
    let _ = stream.set_read_timeout(Some(Duration::from_secs(3)));
    let deadline = Instant::now() + Duration::from_secs(3);
    while Instant::now() < deadline {
        match stream.peek(&mut buf) {
            Ok(0) | Err(_) => return false,
            Ok(n) if n >= start.len() || !start.as_bytes().starts_with(&buf[..n]) => {
                return buf[..n].starts_with(start.as_bytes());
            }
            Ok(_) => std::thread::sleep(Duration::from_millis(5)),
        }
    }
    false
}

/// One HTTP request: its first line, its headers (names in lower case) and its body.
fn read_request(stream: &mut TcpStream) -> Option<(String, HashMap<String, String>, Vec<u8>)> {
    let mut data = Vec::new();
    let mut buf = [0u8; 8192];
    let end = loop {
        if let Some(i) = data.windows(4).position(|w| w == b"\r\n\r\n") {
            break i;
        }
        if data.len() > 64 << 10 {
            return None;
        }
        let n = stream.read(&mut buf).ok().filter(|&n| n > 0)?;
        data.extend_from_slice(&buf[..n]);
    };
    let head = std::str::from_utf8(&data[..end]).ok()?;
    let mut lines = head.split("\r\n");
    let first = lines.next()?.to_owned();
    let headers: HashMap<String, String> = lines
        .filter_map(|l| l.split_once(':'))
        .map(|(k, v)| (k.trim().to_ascii_lowercase(), v.trim().to_owned()))
        .collect();
    let length: usize = headers.get("content-length").and_then(|l| l.parse().ok()).unwrap_or(0);
    let most = if first.starts_with(&format!("POST {PICTURE_PATH} ")) { MAX_MESSAGE } else { HTTP_MOST };
    if length > most {
        return None;
    }
    let mut body = data[end + 4..].to_vec();
    while body.len() < length {
        let n = stream.read(&mut buf).ok().filter(|&n| n > 0)?;
        body.extend_from_slice(&buf[..n]);
    }
    body.truncate(length);
    Some((first, headers, body))
}

fn respond(stream: &mut TcpStream, status: &str, body: &Value) {
    let body = body.to_string();
    let _ = write!(
        stream,
        "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    let _ = stream.flush();
}

/// One ask from the Sunbird plugin: `POST /sunbird` with `{"session", "panel", "messages"}`, the plugin's messages
/// since its last ask. Answered with `{"messages"}`, the app's for it, waiting a little for some when there are none.
/// A new session is a new connection; asks that stop for a few seconds end it.
fn serve_http(mut stream: TcpStream, link: &Arc<Mutex<Link>>, events: &Sender<BridgeEvent>) {
    let Some((first, headers, body)) = read_request(&mut stream) else { return };
    let picture = first.starts_with(&format!("POST {PICTURE_PATH} "));
    if !picture
        && !first.starts_with(&format!("POST {HTTP_PATH} "))
        && !first.starts_with(&format!("POST {HTTP_PATH}?"))
    {
        return respond(&mut stream, "404 Not Found", &json!({"error": "not here"}));
    }
    // A web page sends where it is from, and cannot send this header without asking first, which is never answered.
    if headers.contains_key("origin") || headers.get(HTTP_HEADER).map(String::as_str) != Some("1") {
        return respond(&mut stream, "403 Forbidden", &json!({"error": "only the Discord plugin may connect"}));
    }
    if picture {
        return serve_picture(&mut stream, link, &headers, &body);
    }
    let Ok(ask) = serde_json::from_slice::<Value>(&body) else {
        return respond(&mut stream, "400 Bad Request", &json!({"error": "not JSON"}));
    };
    let session = ask["session"].as_str().unwrap_or("").to_owned();
    let panel = ask["panel"].as_bool().unwrap_or(false);
    let messages = ask["messages"].as_array().cloned().unwrap_or_default();
    if session.is_empty() {
        return respond(&mut stream, "400 Bad Request", &json!({"error": "no session"}));
    }
    if messages.iter().any(|m| m["type"] == "hello" && m["protocol"] != PROTOCOL) {
        return respond(
            &mut stream,
            "409 Conflict",
            &json!({"error": "the app and the plugin are of different versions"}),
        );
    }
    let me = {
        let mut l = link.lock().unwrap();
        let known = l.asker.as_ref().filter(|a| a.session == session && a.me == l.current).map(|a| a.me);
        match known {
            Some(me) => me,
            None => {
                let Some((me, from_app)) = connect(&mut l, panel, events) else {
                    drop(l);
                    return respond(
                        &mut stream,
                        "409 Conflict",
                        &json!({"error": "another Discord window is connected"}),
                    );
                };
                l.asker = Some(Asker { session: session.clone(), me, from_app, last: Instant::now() });
                watch_asker(link.clone(), me, events.clone());
                me
            }
        }
    };
    let mut answer = Vec::new();
    let deadline = Instant::now() + HTTP_WAIT;
    {
        let mut l = link.lock().unwrap();
        for v in &messages {
            if let Some(e) = parse(v, &mut l) {
                let _ = events.send(e);
            }
        }
    }
    loop {
        {
            let mut l = link.lock().unwrap();
            let Some(asker) = l.asker.as_mut().filter(|a| a.me == me && a.session == session) else {
                drop(l);
                return respond(&mut stream, "409 Conflict", &json!({"error": "another Discord window took over"}));
            };
            asker.last = Instant::now();
            answer.extend(asker.from_app.try_iter());
        }
        if !answer.is_empty() || !messages.is_empty() || Instant::now() >= deadline {
            break;
        }
        std::thread::sleep(Duration::from_millis(20));
    }
    respond(&mut stream, "200 OK", &json!({"messages": answer}));
}

/// One post from the Sunbird capture library (`sunbird-plugin/native`): a picture packed as the WebSocket's are, or
/// nothing, with why there is none in a header. Answered with what the app wants of the stream, as the plugin's
/// `watch` message, whichever plugin is connected.
fn serve_picture(stream: &mut TcpStream, link: &Mutex<Link>, headers: &HashMap<String, String>, picture: &[u8]) {
    let (watch, feed) = {
        let mut l = link.lock().unwrap();
        let note = headers.get(NOTE_HEADER).cloned().unwrap_or_default();
        l.capture = Some((note, Instant::now()));
        (watch_message(&l.watch), l.watch.as_ref().map(|w| w.1.clone()))
    };
    // A picture that comes just after the app stopped wanting one is dropped; the answer says so.
    if !picture.is_empty()
        && let Some(feed) = feed
        && feed.put(picture).is_none()
    {
        return respond(stream, "400 Bad Request", &json!({"error": "the picture could not be read"}));
    }
    respond(stream, "200 OK", &watch);
}

/// Ends the Sunbird plugin's connection once it stops asking.
fn watch_asker(link: Arc<Mutex<Link>>, me: u64, events: Sender<BridgeEvent>) {
    std::thread::spawn(move || {
        loop {
            std::thread::sleep(Duration::from_millis(250));
            let mut l = link.lock().unwrap();
            match l.asker.as_ref() {
                Some(a) if a.me == me && l.current == me => {
                    if a.last.elapsed() > HTTP_GONE {
                        disconnect(&mut l, me, &events);
                        return;
                    }
                }
                _ => return,
            }
        }
    });
}

fn parse(v: &Value, link: &mut Link) -> Option<BridgeEvent> {
    let flag = |k: &str| v[k].as_bool().unwrap_or(false);
    match v["type"].as_str()? {
        "status" => {
            link.has_panel = flag("main");
            Some(BridgeEvent::Status(Status {
                main: flag("main"),
                role: v["role"].as_str().unwrap_or("").to_owned(),
                opens: flag("opens"),
                safe: flag("safe"),
                can_press: flag("can_press"),
                text: v["text"].as_str().unwrap_or("").to_owned(),
                note: v["note"].as_str().unwrap_or("").to_owned(),
                account: v["account"].as_str().unwrap_or("").to_owned(),
                streams: Vec::deserialize(&v["streams"]).unwrap_or_default(),
                video_note: match &link.capture {
                    Some((note, at)) if at.elapsed() < HTTP_GONE => note.clone(),
                    _ => v["video_note"].as_str().unwrap_or("").to_owned(),
                },
            }))
        }
        "clicked" => Some(BridgeEvent::Clicked(panel::name_of(v["custom_id"].as_str()?)?.to_owned())),
        "chat" => Some(BridgeEvent::Chat(Vec::deserialize(&v["messages"]).ok()?)),
        "chat_deleted" => Some(BridgeEvent::ChatDeleted(v["id"].as_str()?.to_owned())),
        "vote_result" => Some(BridgeEvent::VoteResult(v["error"].as_str().map(str::to_owned))),
        "say_result" => Some(BridgeEvent::SayResult(v["error"].as_str().map(str::to_owned))),
        "press_result" => {
            let button = link.pending.remove(&v["id"].as_u64()?)?;
            Some(BridgeEvent::PressResult { button, error: v["error"].as_str().map(str::to_owned) })
        }
        "snapshot" => {
            let channel = v["channel_id"].as_str()?.to_owned();
            // The image is sent as base64 in the JSON message.
            if let Some(data) = v["image"].as_str()
                && let Ok(bytes) = base64::engine::general_purpose::STANDARD.decode(data)
            {
                return Some(BridgeEvent::Snapshot { channel, image: bytes });
            }
            None
        }
        _ => None,
    }
}

/// Find the robot's step size in the panel text, e.g. `Step size: 5 in / 22.5°`.
pub fn parse_step_level(text: &str) -> Option<usize> {
    let lines: Vec<&str> = text.lines().collect();
    (0..lines.len()).find_map(|i| {
        let l = lines[i].to_lowercase();
        if !l.contains("step") || l.contains("cam") {
            return None;
        }
        // The value may be on the line below its heading.
        level_of(lines[i]).or_else(|| level_of(lines.get(i + 1).filter(|n| !n.to_lowercase().contains("cam"))?))
    })
}

/// Find the camera the panel shows, e.g. `Camera: 2` or `Camera` with `2` on the line below. Not the camera's step or
/// zoom.
pub fn parse_camera_number(text: &str) -> Option<u32> {
    let first =
        |line: &str| -> Option<u32> { line.split(|c: char| !c.is_ascii_digit()).find(|s| !s.is_empty())?.parse().ok() };
    let lines: Vec<&str> = text.lines().collect();
    (0..lines.len()).find_map(|i| {
        let l = lines[i].to_lowercase();
        let at = l.find("cam")?;
        if l.contains("step") || l.contains("zoom") {
            return None;
        }
        // The value may be on the line below its heading.
        first(&l[at..]).or_else(|| {
            let next = lines.get(i + 1)?.to_lowercase();
            if next.contains("step") || next.contains("zoom") || next.contains("cam") { None } else { first(&next) }
        })
    })
}

fn level_of(line: &str) -> Option<usize> {
    let line = line.replace(',', ".");
    let numbers: Vec<f64> = line
        .split(|c: char| !c.is_ascii_digit() && c != '.')
        .filter_map(|s| s.trim_matches('.').parse().ok())
        .collect();
    let has = |x: f64| numbers.iter().any(|n| (n - x).abs() < 1e-6);
    let unique = |test: &dyn Fn((f64, f64)) -> bool| {
        let mut hits = (0..STEP_LEVELS.len()).filter(|&i| test(STEP_LEVELS[i]));
        hits.next().filter(|_| hits.next().is_none())
    };
    unique(&|(p, a)| has(p) && has(a)).or_else(|| unique(&|(p, a)| has(p) || has(a)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_the_camera_number_from_the_real_panel() {
        // As the panel shows it, under the robot's own controls.
        let text = "Robot Jog controls\nStep size: **5 in / 22.5°**\nCamera controls — Camera 2\nCamera Jog controls\n\
                    Step size: **2**";
        assert_eq!(parse_camera_number(text), Some(2));
        assert_eq!(parse_step_level(text), Some(2), "the robot's step, not the camera's");
        assert_eq!(parse_camera_number("**Camera controls — Camera 1**"), Some(1));
    }

    #[test]
    fn reads_the_camera_number_from_panel_text() {
        assert_eq!(parse_camera_number("Camera: 2\nCamera step: 5\nStep size: 5 in / 22.5°"), Some(2));
        assert_eq!(parse_camera_number("Camera step: 5\nCurrent camera: 1"), Some(1));
        assert_eq!(parse_camera_number("📷 Camera\n**3**\nRobot step\n**0.25 in, 0.5 deg**"), Some(3));
        assert_eq!(parse_camera_number("Cam 2 of 3"), Some(2));
        assert_eq!(parse_camera_number("Camera step: 5\nZoom: 4"), None);
        assert_eq!(parse_camera_number("Robot\nStep size: 5 in / 22.5°"), None);
        assert_eq!(parse_camera_number("Camera\nCamera step: 5"), None);
        assert_eq!(parse_camera_number(""), None);
    }

    #[test]
    fn reads_the_step_size_from_panel_text() {
        assert_eq!(parse_step_level("Robot\nStep size: 5 in / 22.5°"), Some(2));
        assert_eq!(parse_step_level("Camera step: 5\nRobot step\n**0.25 in, 0.5 deg**"), Some(4));
        assert_eq!(parse_step_level("Step: 36in"), Some(0));
        assert_eq!(parse_step_level("Camera step: 5"), None);
        assert_eq!(parse_step_level("Step: 7"), None);
        assert_eq!(parse_step_level("Position 5 in"), None);
        assert_eq!(parse_step_level(""), None);
    }
}
