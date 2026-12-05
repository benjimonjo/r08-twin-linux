//! Named sets of controller bindings, and files with one set for other people or computers.
use crate::gamepad::{Does, Drives, Input, PadConfig, Stick};
use anyhow::{Context, Result, bail, ensure};
use ashpd::desktop::ResponseError;
use ashpd::desktop::file_chooser::{FileFilter, SelectedFiles};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ffi::OsString;
use std::io::{Read, Write};
use std::os::unix::ffi::OsStringExt;
use std::path::{Path, PathBuf};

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

pub enum Done {
    Saved(PathBuf),
    Opened(Box<Bindings>),
    Cancelled,
}

fn file_name(name: &str) -> String {
    let safe: String = name.chars().map(|c| if c.is_alphanumeric() || " -_()".contains(c) { c } else { '_' }).collect();
    format!("{}.json", if safe.is_empty() { "bindings" } else { &safe })
}

/// The local file behind a `file://` address.
fn local_path(uri: &str) -> Option<PathBuf> {
    let rest = uri.strip_prefix("file://")?;
    let raw = &rest.as_bytes()[rest.find('/')?..];
    let (mut out, mut i) = (Vec::with_capacity(raw.len()), 0);
    while i < raw.len() {
        if raw[i] == b'%' {
            let hex = std::str::from_utf8(raw.get(i + 1..i + 3)?).ok()?;
            out.push(u8::from_str_radix(hex, 16).ok()?);
            i += 3;
        } else {
            out.push(raw[i]);
            i += 1;
        }
    }
    Some(OsString::from_vec(out).into())
}

/// The chosen file; `None` if the user cancelled.
fn chosen(answer: ashpd::Result<SelectedFiles>) -> Result<Option<PathBuf>> {
    match answer {
        Ok(files) => {
            let uri = files.uris().first().context("no file was chosen")?;
            Ok(Some(local_path(uri.as_str()).context("only files on this computer can be used")?))
        }
        Err(ashpd::Error::Response(ResponseError::Cancelled)) => Ok(None),
        Err(e) => Err(e).context("the desktop's file dialog did not work"),
    }
}

fn filter() -> FileFilter {
    FileFilter::new("Controller bindings").glob("*.json")
}

/// Ask where to save the set. Without a file dialog it goes into `fallback`. Blocks until the user has answered.
pub fn export(b: &Bindings, fallback: &Path) -> Result<Done> {
    let name = file_name(&b.name);
    let answer = pollster::block_on(async {
        let ask = SelectedFiles::save_file().title("Export controller bindings").current_name(name.as_str());
        ask.filter(filter()).send().await?.response()
    });
    let path = match chosen(answer) {
        Ok(Some(path)) => path,
        Ok(None) => return Ok(Done::Cancelled),
        Err(_) => return export_to(b, fallback),
    };
    std::fs::write(&path, b.to_json()).with_context(|| format!("could not write {}", path.display()))?;
    Ok(Done::Saved(path))
}

/// Write a new file into this folder.
fn export_to(b: &Bindings, dir: &Path) -> Result<Done> {
    std::fs::create_dir_all(dir).with_context(|| format!("could not create {}", dir.display()))?;
    for n in 1..1000 {
        let name = if n == 1 { b.name.clone() } else { format!("{} ({n})", b.name) };
        let path = dir.join(file_name(&name));
        match std::fs::File::create_new(&path) {
            Ok(mut f) => {
                f.write_all(b.to_json().as_bytes())?;
                return Ok(Done::Saved(path));
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e).with_context(|| format!("could not write {}", path.display())),
        }
    }
    bail!("there are too many files in {}", dir.display())
}

/// Ask for a file and read it. Blocks until the user has answered.
pub fn import() -> Result<Done> {
    let answer = pollster::block_on(async {
        let ask = SelectedFiles::open_file().title("Import controller bindings").multiple(false);
        ask.filter(filter()).send().await?.response()
    });
    match chosen(answer).context("drop the file onto this window instead")? {
        Some(path) => read(&path).map(|b| Done::Opened(b.into())),
        None => Ok(Done::Cancelled),
    }
}

pub fn read(path: &Path) -> Result<Bindings> {
    let mut text = String::new();
    let file = std::fs::File::open(path).with_context(|| format!("could not open {}", path.display()))?;
    file.take(MAX_FILE).read_to_string(&mut text).context("this is not a bindings file")?;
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
    fn files_and_addresses() {
        assert_eq!(local_path("file:///home/a/My%20pad%C3%A9.json"), Some("/home/a/My padé.json".into()));
        assert_eq!(local_path("file://host/x"), Some("/x".into()));
        assert!(local_path("https://example.com/x").is_none() && local_path("file:///x%2").is_none());
        assert_eq!(file_name("../a/b"), "___a_b.json");
        let dir = std::env::temp_dir().join(format!("r08-bindings-{}", std::process::id()));
        let b = Bindings::of(&mine(), "Pad");
        for name in ["Pad.json", "Pad (2).json"] {
            assert!(matches!(export_to(&b, &dir).unwrap(), Done::Saved(p) if p == dir.join(name)));
        }
        assert_eq!(read(&dir.join("Pad.json")).unwrap(), b);
        std::fs::write(dir.join("big.json"), vec![b' '; 100_000]).unwrap();
        assert!(read(&dir.join("big.json")).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
