//! Optional pose suggestions from a local Ollama-compatible model.
//!
//! The model only fills in pose numbers. It never sees or chooses panel buttons, and nothing moves until the user
//! starts the job.
use crate::common::{AXES, Pose, Target};
use anyhow::{Context, Result, bail};
use serde_json::{Value, json};
use std::time::Duration;

const SYSTEM: &str = "You are a robot pose assistant. Return JSON only, in the form \
{\"pose\":{\"X\":number,\"Y\":number,\"Z\":number,\"Xa\":number,\"Ya\":number,\"Za\":number}}. \
Use FANUC WORLD coordinates: X/Y/Z are inches and Xa/Ya/Za are degrees. Only include axes you can determine. \
Never return buttons, joint angles, code, or explanations.";

pub fn suggest(prompt: &str, current: Option<Pose>, url: &str, model: &str) -> Result<Target> {
    let pose: serde_json::Map<String, Value> =
        current.iter().flat_map(|p| AXES.iter().zip(p)).map(|(a, v)| (a.to_string(), json!(v))).collect();
    let body = json!({
        "model": model, "stream": false, "format": "json",
        "messages": [
            {"role": "system", "content": SYSTEM},
            {"role": "user", "content": json!({"request": prompt, "current_pose": pose}).to_string()},
        ],
    });
    let agent: ureq::Agent = ureq::Agent::config_builder().timeout_global(Some(Duration::from_secs(60))).build().into();
    let reply = agent
        .post(url)
        .header("Content-Type", "application/json")
        .send(body.to_string())
        .context("could not reach the local AI server (is Ollama running?)")?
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
