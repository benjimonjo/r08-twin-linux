//! Files that the user chooses in the desktop's file dialog: controller bindings, and waypoints with objects.
use anyhow::{Context, Result, bail};
use ashpd::desktop::ResponseError;
use ashpd::desktop::file_chooser::{FileFilter, SelectedFiles};
use std::ffi::OsString;
use std::io::{Read, Write};
use std::os::unix::ffi::OsStringExt;
use std::path::{Path, PathBuf};

/// What kind of file, as the dialog names it.
pub struct Kind {
    /// "Controller bindings"
    pub what: &'static str,
    /// Name of a file when there is no better one.
    pub fallback_name: &'static str,
    /// Extension, without the dot.
    pub ext: &'static str,
}

pub enum Done<T> {
    Saved(PathBuf),
    Opened(Box<T>),
    Cancelled,
}

/// A file name made from what the user called something.
pub fn file_name(name: &str, fallback: &str, ext: &str) -> String {
    let safe: String = name.chars().map(|c| if c.is_alphanumeric() || " -_()".contains(c) { c } else { '_' }).collect();
    format!("{}.{ext}", if safe.is_empty() { fallback } else { &safe })
}

/// The local file behind a `file://` address.
pub fn local_path(uri: &str) -> Option<PathBuf> {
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

fn filter(kind: &Kind) -> FileFilter {
    FileFilter::new(kind.what).glob(&format!("*.{}", kind.ext))
}

/// Ask where to save `data`, offering `name`. Without a file dialog it goes into a new file in `fallback`. Blocks
/// until the user has answered.
pub fn save<T>(kind: &Kind, name: &str, data: &[u8], fallback: &Path) -> Result<Done<T>> {
    let offered = file_name(name, kind.fallback_name, kind.ext);
    let answer = pollster::block_on(async {
        let ask = SelectedFiles::save_file().title(format!("Export {}", kind.what.to_lowercase()).as_str());
        ask.current_name(offered.as_str()).filter(filter(kind)).send().await?.response()
    });
    let path = match chosen(answer) {
        Ok(Some(path)) => path,
        Ok(None) => return Ok(Done::Cancelled),
        Err(_) => return save_in(kind, name, data, fallback).map(Done::Saved),
    };
    std::fs::write(&path, data).with_context(|| format!("could not write {}", path.display()))?;
    Ok(Done::Saved(path))
}

/// Write a new file into this folder, numbered if the name is taken.
pub fn save_in(kind: &Kind, name: &str, data: &[u8], dir: &Path) -> Result<PathBuf> {
    std::fs::create_dir_all(dir).with_context(|| format!("could not create {}", dir.display()))?;
    for n in 1..1000 {
        let numbered = if n == 1 { name.to_owned() } else { format!("{name} ({n})") };
        let path = dir.join(file_name(&numbered, kind.fallback_name, kind.ext));
        match std::fs::File::create_new(&path) {
            Ok(mut f) => {
                f.write_all(data)?;
                return Ok(path);
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e).with_context(|| format!("could not write {}", path.display())),
        }
    }
    bail!("there are too many files in {}", dir.display())
}

/// Ask for a file to open. `None` if the user cancelled. Blocks until the user has answered.
pub fn open(kind: &Kind) -> Result<Option<PathBuf>> {
    let answer = pollster::block_on(async {
        let ask = SelectedFiles::open_file().title(format!("Import {}", kind.what.to_lowercase()).as_str());
        ask.multiple(false).filter(filter(kind)).send().await?.response()
    });
    chosen(answer).context("drop the file onto this window instead")
}

/// The bytes of a file that should be small. A larger one is refused rather than read whole.
pub fn read_bytes(path: &Path, max: u64, what: &str) -> Result<Vec<u8>> {
    let mut data = Vec::new();
    let file = std::fs::File::open(path).with_context(|| format!("could not open {}", path.display()))?;
    file.take(max + 1).read_to_end(&mut data)?;
    if data.len() as u64 > max {
        bail!("this is not {what}: it is too large");
    }
    Ok(data)
}

/// The text of a file that should be small.
pub fn read_small(path: &Path, max: u64, what: &str) -> Result<String> {
    String::from_utf8(read_bytes(path, max, what)?).with_context(|| format!("this is not {what}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_and_addresses() {
        assert_eq!(local_path("file:///home/a/My%20pad%C3%A9.json"), Some("/home/a/My padé.json".into()));
        assert_eq!(local_path("file://host/x"), Some("/x".into()));
        assert!(local_path("https://example.com/x").is_none() && local_path("file:///x%2").is_none());
        assert_eq!(file_name("../a/b", "x", "json"), "___a_b.json");
        assert_eq!(file_name("", "backup", "zip"), "backup.zip");
    }

    #[test]
    fn saving_into_a_folder_never_replaces_a_file() {
        let dir = std::env::temp_dir().join(format!("r08-files-{}", std::process::id()));
        let kind = Kind { what: "Test", fallback_name: "x", ext: "json" };
        for name in ["Pad.json", "Pad (2).json"] {
            assert_eq!(save_in(&kind, "Pad", b"{}", &dir).unwrap(), dir.join(name));
        }
        assert_eq!(read_small(&dir.join("Pad.json"), 10, "a file").unwrap(), "{}");
        std::fs::write(dir.join("big.json"), vec![b' '; 100]).unwrap();
        assert!(read_small(&dir.join("big.json"), 99, "a file").is_err());
        assert!(read_small(&dir.join("big.json"), 100, "a file").is_ok());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
