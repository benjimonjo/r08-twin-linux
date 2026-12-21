//! Named sets of controller bindings, and files with one set for other people or computers.
use crate::files;
use crate::gamepad::{Does, Drives, Input, PadConfig, Stick};
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

/// Name of the built-in set.
pub const DEFAULT: &str = "Default";
const FORMAT: &str = "r08-twin-bindings";
const MAX_FILE: u64 = 64 * 1024;
const MAX_NAME: usize = 40;

/// What every button and stick does. Says nothing about which controller is used, or whether.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Bindings {
    pub name: String,
    /// Has every input, so that a button without a function keeps none when the app gets new default bindings.
    buttons: BTreeMap<Input, Does>,
    sticks: [[Stick; 4]; 3],
}

#[derive(Serialize, Deserialize)]
struct File {
    format: String,
    version: u32,
    #[serde(flatten)]
    bindings: Bindings,
}

impl Bindings {
    pub fn of(c: &PadConfig, name: &str) -> Self {
        let buttons = Input::ALL.iter().map(|i| (*i, c.button(*i))).collect();
        Self { name: clean_name(name), buttons, sticks: c.sticks }
    }

    pub fn apply(&self, c: &mut PadConfig) {
        (c.buttons, c.sticks) = (self.buttons.clone(), self.sticks);
    }

    pub fn named(self, name: String) -> Self {
        Self { name, ..self }
    }

    /// Does the controller work like this now?
    pub fn matches(&self, c: &PadConfig) -> bool {
        self.sticks == c.sticks && Input::ALL.iter().all(|i| self.does(*i) == c.button(*i))
    }

    pub fn can_abort(&self) -> bool {
        self.buttons.values().any(|d| *d == Does::Abort)
    }

    fn does(&self, i: Input) -> Does {
        self.buttons.get(&i).copied().unwrap_or(Does::Nothing)
    }

    pub fn to_json(&self) -> String {
        let file = File { format: FORMAT.into(), version: 1, bindings: self.clone() };
        serde_json::to_string_pretty(&file).expect("bindings can always be written") + "\n"
    }

    pub fn from_json(text: &str) -> Result<Self> {
        let v: serde_json::Value = serde_json::from_str(text).context("this is not a bindings file")?;
        ensure!(v["format"] == FORMAT, "this is not a bindings file");
        ensure!(v["version"] == 1, "this file is from a newer version of the app");
        let mut b = serde_json::from_value::<File>(v).context("the file is damaged")?.bindings;
        let axes = b.buttons.values().filter_map(|d| if let Does::Jog(a, _) = d { Some(*a) } else { None });
        let stick_axes =
            b.sticks.iter().flatten().filter_map(|s| if let Drives::Axis(a) = s.to { Some(a) } else { None });
        ensure!(axes.chain(stick_axes).all(|a| a < 6), "the file is damaged: there is no such axis");
        b.name = clean_name(&b.name);
        Input::ALL.iter().for_each(|i| _ = b.buttons.entry(*i).or_insert(Does::Nothing));
        Ok(b)
    }
}

/// One line of reasonable length.
pub fn clean_name(name: &str) -> String {
    let name: String = name.chars().filter(|c| !c.is_control()).collect();
    name.trim().chars().take(MAX_NAME).collect::<String>().trim_end().to_owned()
}

/// Keep this set, in place of one with the same name.
pub fn keep(sets: &mut Vec<Bindings>, b: Bindings) {
    match sets.iter_mut().find(|s| s.name == b.name) {
        Some(s) => *s = b,
        None => sets.push(b),
    }
}

/// Keep a set from a file without replacing another one. Returns its name, which may have got a number.
pub fn add(sets: &mut Vec<Bindings>, mut b: Bindings) -> String {
    if b.name.is_empty() || b.name == DEFAULT {
        b.name = "Imported".into();
    }
    let wanted = b.name.clone();
    for n in 2.. {
        match sets.iter().find(|s| s.name == b.name) {
            Some(s) if *s == b => return b.name,
            Some(_) => b.name = format!("{wanted} ({n})"),
            None => break,
        }
    }
    sets.push(b.clone());
    b.name
}

// ------------------------------------------------------------------ files

pub type Done = files::Done<Bindings>;

const KIND: files::Kind = files::Kind { what: "Controller bindings", fallback_name: "bindings", ext: "json" };

/// Ask where to save the set. Without a file dialog it goes into `fallback`. Blocks until the user has answered.
pub fn export(b: &Bindings, fallback: &Path) -> Result<Done> {
    files::save(&KIND, &b.name, b.to_json().as_bytes(), fallback)
}

/// Ask for a file and read it. Blocks until the user has answered.
pub fn import() -> Result<Done> {
    match files::open(&KIND)? {
        Some(path) => read(&path).map(|b| Done::Opened(b.into())),
        None => Ok(Done::Cancelled),
    }
}

pub fn read(path: &Path) -> Result<Bindings> {
    let text = files::read_small(path, MAX_FILE, "a bindings file")?;
    let mut b = Bindings::from_json(&text)?;
    if b.name.is_empty() {
        b.name = clean_name(&path.file_stem().unwrap_or_default().to_string_lossy());
    }
    Ok(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mine() -> PadConfig {
        let mut c = PadConfig::default();
        c.buttons.remove(&Input::Select);
        c.buttons.insert(Input::L3, Does::Jog(2, false));
        c.sticks[1][2] = Stick { to: Drives::Axis(2), invert: true };
        c
    }

    #[test]
    fn a_set_survives_the_file_and_later_upgrades() {
        let c = mine();
        let b = Bindings::from_json(&Bindings::of(&c, " My\npad ").to_json()).unwrap();
        assert_eq!(b, Bindings::of(&c, "Mypad"));
        let mut other = PadConfig { repeat: 3.0, enabled: true, ..Default::default() };
        assert!(!b.matches(&other));
        b.apply(&mut other);
        assert!(b.matches(&other) && b.matches(&c) && other.repeat == 3.0 && other.enabled);
        other.upgrade();
        assert!(b.matches(&other), "a button left empty stays empty");
        assert!(b.can_abort());
    }

    #[test]
    fn bad_files_are_refused() {
        let good = Bindings::of(&mine(), "x").to_json();
        for (from, to) in [
            (FORMAT, "something-else"),
            ("\"version\": 1", "\"version\": 2"),
            ("\"L3\"", "\"L9\""),
            ("\"Abort\"", "\"LaunchMissiles\""),
            ("\"Axis\": 2", "\"Axis\": 6"),
            ("\"sticks\"", "\"stick\""),
        ] {
            assert!(good.contains(from), "{from}");
            assert!(Bindings::from_json(&good.replace(from, to)).is_err(), "{from}");
        }
        assert!(Bindings::from_json("").is_err() && Bindings::from_json("[1]").is_err());
    }

    #[test]
    fn importing_replaces_nothing() {
        let (a, b) = (Bindings::of(&mine(), "Pad"), Bindings::of(&PadConfig::default(), "Pad"));
        let mut sets = vec![];
        assert_eq!(add(&mut sets, a.clone()), "Pad");
        assert_eq!(add(&mut sets, a.clone()), "Pad");
        assert_eq!(add(&mut sets, b.clone()), "Pad (2)");
        assert_eq!(add(&mut sets, b.clone()), "Pad (2)");
        assert_eq!(add(&mut sets, Bindings { name: DEFAULT.into(), ..b.clone() }), "Imported");
        assert_eq!(sets.len(), 3);
        keep(&mut sets, b.clone());
        assert!(sets.len() == 3 && sets[0] == b, "saving under the same name does replace");
    }

    #[test]
    fn a_set_survives_its_file() {
        let dir = std::env::temp_dir().join(format!("r08-bindings-{}", std::process::id()));
        let b = Bindings::of(&mine(), "Pad");
        let path = files::save_in(&KIND, &b.name, b.to_json().as_bytes(), &dir).unwrap();
        assert_eq!(read(&path).unwrap(), b);
        std::fs::write(dir.join("big.json"), vec![b' '; 100_000]).unwrap();
        assert!(read(&dir.join("big.json")).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
