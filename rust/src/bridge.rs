//! Local WebSocket server that the Equicord plugin connects to.
//!
//! Listens on 127.0.0.1 only and turns away anything that is not Discord's own page, so another website open in a
//! browser cannot talk to it. One client at a time. Messages are small JSON objects; see `equicord-plugin/README.md`.
use crate::common::STEP_LEVELS;
use crate::panel;
use anyhow::{Context, Result};
use serde_json::{Value, json};
use std::collections::HashMap;
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use tungstenite::handshake::server::{ErrorResponse, Request, Response};
use tungstenite::{Message, WebSocket, accept_hdr};

const PROTOCOL: u64 = 1;
const ORIGINS: [&str; 3] = ["https://discord.com", "https://ptb.discord.com", "https://canary.discord.com"];

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Status {
    /// The jog panel is on screen in Discord.
    pub main: bool,
    /// The safe-position panel is on screen.
    pub safe: bool,
    /// The user allowed pressing in the plugin settings.
    pub can_press: bool,
    /// Text of the jog panel message.
    pub text: String,
}

#[derive(Clone, Debug, PartialEq)]
pub enum BridgeEvent {
    Connected,
    Disconnected,
    Status(Status),
    Clicked(String),
    PressResult { button: String, error: Option<String> },
}

#[derive(Default)]
struct Link {
    to_plugin: Option<Sender<Value>>,
    next_id: u64,
    pending: HashMap<u64, String>,
}

pub struct Bridge {
    link: Arc<Mutex<Link>>,
    events: Receiver<BridgeEvent>,
    pub port: u16,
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
        std::thread::Builder::new().name("bridge".into()).spawn(move || {
            for stream in listener.incoming().flatten() {
                let (shared, tx) = (shared.clone(), tx.clone());
                std::thread::spawn(move || {
                    if let Some(ws) = handshake(stream) {
                        serve(ws, &shared, &tx);
                    }
                });
            }
        })?;
        Ok(Self { link, events, port })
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

    /// Outline a button in Discord, or none.
    pub fn highlight(&self, button: Option<&str>) {
        if let Some(tx) = &self.link.lock().unwrap().to_plugin {
            let _ = tx.send(json!({"type": "highlight", "custom_id": button.and_then(panel::id_of)}));
        }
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

fn handshake(stream: TcpStream) -> Option<WebSocket<TcpStream>> {
    stream.set_read_timeout(Some(Duration::from_secs(3))).ok()?;
    let ws = accept_hdr(stream, check_origin).ok()?;
    // Short reads so outgoing messages never wait long.
    ws.get_ref().set_read_timeout(Some(Duration::from_millis(20))).ok()?;
    ws.get_ref().set_nodelay(true).ok()?;
    Some(ws)
}

fn serve(mut ws: WebSocket<TcpStream>, link: &Mutex<Link>, events: &Sender<BridgeEvent>) {
    let (tx, rx) = channel::<Value>();
    {
        let mut l = link.lock().unwrap();
        if l.to_plugin.is_some() {
            let _ = ws.close(None);
            let _ = ws.flush();
            return;
        }
        l.to_plugin = Some(tx);
    }
    let _ = events.send(BridgeEvent::Connected);
    'run: loop {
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
                if let Some(e) = parse(&v, link) {
                    let _ = events.send(e);
                }
            }
            Ok(Message::Close(_)) => break,
            Ok(_) => {}
            Err(tungstenite::Error::Io(e))
                if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
            Err(_) => break,
        }
    }
    {
        let mut l = link.lock().unwrap();
        l.to_plugin = None;
        l.pending.clear();
    }
    let _ = events.send(BridgeEvent::Disconnected);
}

fn parse(v: &Value, link: &Mutex<Link>) -> Option<BridgeEvent> {
    let flag = |k: &str| v[k].as_bool().unwrap_or(false);
    match v["type"].as_str()? {
        "status" => Some(BridgeEvent::Status(Status {
            main: flag("main"),
            safe: flag("safe"),
            can_press: flag("can_press"),
            text: v["text"].as_str().unwrap_or("").to_owned(),
        })),
        "clicked" => Some(BridgeEvent::Clicked(panel::name_of(v["custom_id"].as_str()?)?.to_owned())),
        "press_result" => {
            let button = link.lock().unwrap().pending.remove(&v["id"].as_u64()?)?;
            Some(BridgeEvent::PressResult { button, error: v["error"].as_str().map(str::to_owned) })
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
