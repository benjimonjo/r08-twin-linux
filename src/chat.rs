//! What the plugin passes on from Discord's chat: recent messages, and robot positions that people wrote in them.
//!
//! Chat is written by strangers. It is only shown; a position from it fills in the target fields when the user clicks it.
use crate::common::{AXES, Target, wrap180};
use serde::Deserialize;
use std::collections::BTreeMap;

const KEEP: usize = 400;

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Message {
    pub id: String,
    pub channel: String,
    /// The channel's id, to write back to it.
    pub channel_id: String,
    pub author: String,
    pub bot: bool,
    /// Written by somebody who is streaming.
    pub streamer: bool,
    /// Milliseconds since 1970.
    pub time: u64,
    pub text: String,
    #[serde(skip)]
    pub poses: Vec<Target>,
}

/// The newest messages, oldest first.
#[derive(Default)]
pub struct Chat(BTreeMap<u64, Message>);

impl Chat {
    pub fn add(&mut self, mut m: Message) {
        // Discord's ids grow with time.
        let Ok(id) = m.id.parse() else { return };
        m.poses = find_poses(&m.text);
        self.0.insert(id, m);
        while self.0.len() > KEEP {
            self.0.pop_first();
        }
    }
    pub fn remove(&mut self, id: &str) {
        if let Ok(id) = id.parse::<u64>() {
            self.0.remove(&id);
        }
    }
    pub fn newest_first(&self) -> impl Iterator<Item = &Message> {
        self.0.values().rev()
    }
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

/// Positions such as `X 12.5, Y: -3, Za=90`, one per line, or one spread over several lines.
pub fn find_poses(text: &str) -> Vec<Target> {
    let lines: Vec<Target> = text.lines().filter_map(find_pose).collect();
    if lines.is_empty() { find_pose(text).into_iter().collect() } else { lines }
}

fn find_pose(text: &str) -> Option<Target> {
    let chars: Vec<char> = text.chars().map(|c| if c == '−' { '-' } else { c.to_ascii_lowercase() }).collect();
    let mut out: Target = [None; 6];
    let mut i = 0;
    while i < chars.len() {
        let word_start = i == 0 || !chars[i - 1].is_alphanumeric();
        match axis_value(&chars[i..]).filter(|_| word_start) {
            Some((axis, v, used)) => {
                let limit = if axis < 3 { 150.0 } else { 360.0 };
                // Two values for one axis, or one the robot cannot have: this is about something else.
                if out[axis].is_some() || v.abs() > limit {
                    return None;
                }
                out[axis] = Some(if axis < 3 { v } else { wrap180(v) });
                i += used;
            }
            None => i += 1,
        }
    }
    // A single one is too easily something else ("x 2").
    (out.iter().flatten().count() >= 2).then_some(out)
}

/// An axis name and its number at the start of `c`: which axis, the value, and the length.
fn axis_value(c: &[char]) -> Option<(usize, f64, usize)> {
    let angle = c.get(1) == Some(&'a');
    let name: String = c.iter().take(1 + angle as usize).collect();
    let axis = AXES.iter().position(|a| a.to_lowercase() == name)?;
    let mut i = name.len();
    while c.get(i).is_some_and(|x| matches!(x, ' ' | ':' | '=' | '*' | '`' | '\n')) {
        i += 1;
    }
    let start = i;
    while c.get(i).is_some_and(|x| x.is_ascii_digit() || (i == start && matches!(x, '+' | '-')) || *x == '.') {
        i += 1;
    }
    let number: String = c[start..i].iter().collect();
    Some((axis, number.trim_end_matches('.').parse().ok()?, i))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_positions_in_chat() {
        let one = |s: &str| match find_poses(s)[..] {
            [p] => Some(p),
            _ => None,
        };
        assert_eq!(one("try X 12.5, Y: -3, Za=90."), Some([Some(12.5), Some(-3.0), None, None, None, Some(90.0)]));
        assert_eq!(one("**X:** +65.3\n**Y:** −2"), Some([Some(65.3), Some(-2.0), None, None, None, None]));
        assert_eq!(one("xa170 ya-3 za 0").unwrap()[3..], [Some(170.0), Some(-3.0), Some(0.0)]);
        assert_eq!(find_poses("1) x1 y2 z3\n2) x4 y5 z6").len(), 2);
        for other in ["", "x 2", "1920x1080 y 3", "max 5 ray 6", "x 9999 y 2", "x 1 y 2 x 3", "x+ y-", "X Y Z", "é x"]
        {
            assert_eq!(find_poses(other), Vec::<Target>::new(), "{other}");
        }
    }

    #[test]
    fn keeps_the_newest_messages_in_order() {
        let mut chat = Chat::default();
        let m = |id: usize, text: &str| Message { id: id.to_string(), text: text.into(), ..Default::default() };
        for i in (0..KEEP + 5).rev() {
            chat.add(m(i, ""));
        }
        chat.add(m(KEEP, "edited"));
        chat.remove(&(KEEP + 4).to_string());
        chat.add(m(0, "too old"));
        let ids: Vec<_> = chat.newest_first().map(|m| m.id.parse::<usize>().unwrap()).collect();
        assert_eq!((ids[0], ids.len()), (KEEP + 3, KEEP));
        assert!(chat.newest_first().any(|m| m.text == "edited"));
    }
}
