//! Optional pose suggestions from a local Ollama-compatible model.
//!
//! The model only fills in pose numbers. It never sees or chooses panel buttons, and nothing moves until the user
//! starts the job.
use crate::common::{AXES, Pose, Target};
use anyhow::{Context, Result, bail};
use serde_json::{Value, json};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const START_TIMEOUT: Duration = Duration::from_secs(20);

/// The Ollama server that this app started, if any.
static SERVER: Mutex<Option<Child>> = Mutex::new(None);

/// Where Ollama should be listening, if the address is one on this computer.
fn local_address(url: &str) -> Option<SocketAddr> {
    let uri: ureq::http::Uri = url.parse().ok()?;
    if uri.scheme_str() != Some("http") || !uri.path().starts_with("/api/") {
        return None;
    }
    let host = uri.host()?.trim_matches(['[', ']']);
    let mut found: Vec<_> = (host, uri.port_u16().unwrap_or(80)).to_socket_addrs().ok()?.collect();
    found.sort_by_key(SocketAddr::is_ipv6);
    found.into_iter().find(|a| a.ip().is_loopback())
}

/// Start Ollama if it should run on this computer but does not, and wait until it answers.
fn ensure_running(url: &str, program: &str) -> Result<()> {
    let Some(address) = local_address(url) else { return Ok(()) };
    let up = || TcpStream::connect_timeout(&address, Duration::from_millis(500)).is_ok();
    if up() {
        return Ok(());
    }
    let mut server = SERVER.lock().unwrap();
    stop_child(&mut server);
    let child = Command::new(program)
        .arg("serve")
        .env("OLLAMA_HOST", address.to_string())
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .context("Ollama is not running and could not be started (is it installed?)")?;
    let child = server.insert(child);
    let started = Instant::now();
    while !up() {
        if let Some(status) = child.try_wait()? {
            *server = None;
            bail!("Ollama stopped right after it was started ({status}); try “ollama serve” in a terminal");
        }
        if started.elapsed() > START_TIMEOUT {
            stop_child(&mut server);
            bail!("Ollama was started but does not answer");
        }
        std::thread::sleep(Duration::from_millis(100));
    }
    Ok(())
}

fn stop_child(server: &mut Option<Child>) {
    if let Some(mut child) = server.take() {
        // Ask nicely, so that it also ends the process that holds the model.
        let asked = Command::new("kill").arg(child.id().to_string()).status().is_ok_and(|s| s.success());
        let t = Instant::now();
        while asked && t.elapsed() < Duration::from_secs(3) {
            if !matches!(child.try_wait(), Ok(None)) {
                return;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        let _ = child.kill();
        let _ = child.wait();
    }
}

/// Stop Ollama if this app started it. One that was already running is left alone.
pub fn shut_down() {
    // Busy only while it is being started; do not hold up closing the window for that.
    if let Ok(mut server) = SERVER.try_lock() {
        stop_child(&mut server);
    }
}

const SYSTEM: &str = "You are a robot pose assistant. Return JSON only, in the form \
{\"pose\":{\"X\":number,\"Y\":number,\"Z\":number,\"Xa\":number,\"Ya\":number,\"Za\":number}}. \
Use FANUC WORLD coordinates: X/Y/Z are inches and Xa/Ya/Za are degrees. Only include axes you can determine. \
Never return buttons, joint angles, code, or explanations.";

pub fn suggest(prompt: &str, current: Option<Pose>, url: &str, model: &str) -> Result<Target> {
    ensure_running(url, "ollama")?;
    let pose: serde_json::Map<String, Value> =
        current.iter().flat_map(|p| AXES.iter().zip(p)).map(|(a, v)| (a.to_string(), json!(v))).collect();
    let body = json!({
        "model": model, "stream": false, "format": "json",
        "messages": [
            {"role": "system", "content": SYSTEM},
            {"role": "user", "content": json!({"request": prompt, "current_pose": pose}).to_string()},
        ],
    });
    let agent: ureq::Agent =
        ureq::Agent::config_builder().timeout_global(Some(Duration::from_secs(180))).build().into();
    let reply = agent
        .post(url)
        .header("Content-Type", "application/json")
        .send(body.to_string())
        .map_err(|e| match e {
            ureq::Error::StatusCode(404) => {
                anyhow::anyhow!("the model {model} is not installed; get it with “ollama pull {model}”")
            }
            e => anyhow::Error::new(e).context("the AI server did not answer properly"),
        })?
        .body_mut()
        .read_to_string()?;
    let reply: Value = serde_json::from_str(&reply).context("the AI server sent an invalid response")?;
    parse(reply["message"]["content"].as_str().context("the AI server's response has no text")?)
}

/// Pull a partial pose out of the model's text, refusing anything that is not a sensible number.
pub fn parse(text: &str) -> Result<Target> {
    let inner = || Some(&text[text.find('{')?..=text.rfind('}')?]);
    let data: Value = serde_json::from_str(text)
        .or_else(|_| serde_json::from_str(inner().unwrap_or("")))
        .context("the model did not return JSON")?;
    let pose = data.get("pose").unwrap_or(&data);
    let mut out: Target = [None; 6];
    for (i, axis) in AXES.iter().enumerate() {
        let v = match pose {
            Value::Array(a) if a.len() == 6 => &a[i],
            Value::Object(o) => o.get(*axis).unwrap_or(&Value::Null),
            _ => bail!("the model did not return a pose"),
        };
        if v.is_null() {
            continue;
        }
        let n = v
            .as_f64()
            .or_else(|| v.as_str()?.trim().parse().ok())
            .with_context(|| format!("{axis} is not a number"))?;
        // The read-out cannot show more than this, so nothing beyond it can be a real target.
        if !n.is_finite() || n.abs() > if i < 3 { 150.0 } else { 360.0 } {
            bail!("{axis} = {n} is out of range");
        }
        out[i] = Some(n);
    }
    if out.iter().all(Option::is_none) {
        bail!("the model gave no pose values");
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_ollama_only_on_this_computer() {
        let port = |url: &str| local_address(url).map(|a| a.to_string());
        assert_eq!(port("http://127.0.0.1:11434/api/chat").as_deref(), Some("127.0.0.1:11434"));
        assert_eq!(port("http://localhost:99/api/chat").as_deref(), Some("127.0.0.1:99"));
        for other in
            ["http://192.0.2.1:11434/api/chat", "https://127.0.0.1/api/chat", "http://127.0.0.1:1234/v1", "", "x"]
        {
            assert_eq!(port(other), None, "{other}");
        }
        // Nothing listens on port 1.
        let start = |program| ensure_running("http://127.0.0.1:1/api/chat", program).unwrap_err().to_string();
        assert!(start("no-such-program").contains("installed"));
        assert!(start("false").contains("stopped right after"));
    }

    /// Needs Ollama and the model in R08_AI_MODEL.
    #[test]
    #[ignore]
    fn starts_and_stops_real_ollama() {
        let url = "http://127.0.0.1:11999/api/chat";
        let model = std::env::var("R08_AI_MODEL").unwrap_or("qwen2.5:7b-instruct".into());
        let pose = suggest("raise the tool 10 inches", Some([60.0, 0.0, -20.0, 180.0, 0.0, 0.0]), url, &model);
        println!("{pose:?}");
        let missing = suggest("x", None, url, "no-such-model").unwrap_err().to_string();
        assert!(missing.contains("ollama pull"), "{missing}");
        shut_down();
        assert!(TcpStream::connect("127.0.0.1:11999").is_err());
        pose.unwrap();
    }

    #[test]
    fn accepts_only_sane_poses() {
        assert_eq!(
            parse(r#"{"pose":{"X":10,"Za":"-5.5"}}"#).unwrap(),
            [Some(10.0), None, None, None, None, Some(-5.5)]
        );
        assert_eq!(parse("Sure! {\"Z\": 3} ok").unwrap()[2], Some(3.0));
        assert_eq!(parse("[1,2,3,4,5,6]").unwrap()[5], Some(6.0));
        for bad in ["", "hello", "{}", r#"{"press":"X+"}"#, r#"{"X":true}"#, r#"{"X":9999}"#, r#"{"pose":[1,2]}"#] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }
}
