//! A backup of everything the user set up, in one file: the settings with waypoints, routes, objects and controller
//! bindings, and the learned digits.
//!
//! The screen-share token is left out: it belongs to this desktop and would reopen a screen share. Restoring keeps a
//! backup of what was there before, so that a restore can be undone.
use crate::config::Config;
use crate::files;
use anyhow::{Context, Result, ensure};
use serde::{Deserialize, Serialize};
use std::io::{Cursor, Read, Write};
use std::path::{Path, PathBuf};

const FORMAT: &str = "r08-twin-backup";
const MAX_FILE: u64 = 64 * 1024 * 1024;
const KIND: files::Kind = files::Kind { what: "R08 Twin backup", fallback_name: "r08-twin-backup", ext: "zip" };
const CONFIG: &str = "config.json";
const DIGITS: &str = "digits.npz";
const ABOUT: &str = "backup.json";

#[derive(Serialize, Deserialize)]
struct About {
    format: String,
    version: u32,
    /// The app version that made it.
    app: String,
    /// Unix time.
    made: u64,
}

pub struct Backup {
    pub config: Config,
    pub digits: Option<Vec<u8>>,
    pub app: String,
    pub made: u64,
}

fn now() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

/// The backup file of `config` and the digits file in `dir`, if there is one.
pub fn make(config: &Config, dir: &Path) -> Result<Vec<u8>> {
    let config = Config { capture_token: None, ..config.clone() };
    let about = About { format: FORMAT.into(), version: 1, app: crate::update::VERSION.into(), made: now() };
    let mut zip = zip::ZipWriter::new(Cursor::new(Vec::new()));
    let opts = zip::write::SimpleFileOptions::default().compression_method(zip::CompressionMethod::Deflated);
    zip.start_file(ABOUT, opts)?;
    zip.write_all(&serde_json::to_vec_pretty(&about)?)?;
    zip.start_file(CONFIG, opts)?;
    zip.write_all(&serde_json::to_vec_pretty(&config)?)?;
    match std::fs::read(dir.join(DIGITS)) {
        Ok(digits) => {
            zip.start_file(DIGITS, opts)?;
            zip.write_all(&digits)?;
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(e).context("could not read the learned digits"),
    }
    Ok(zip.finish()?.into_inner())
}

pub fn read(data: &[u8]) -> Result<Backup> {
    let mut zip = zip::ZipArchive::new(Cursor::new(data)).context("this is not an R08 Twin backup")?;
    let mut take = |name: &str| -> Result<Option<Vec<u8>>> {
        let mut out = Vec::new();
        match zip.by_name(name) {
            Ok(f) => f.take(MAX_FILE).read_to_end(&mut out).map(|_| Some(out)).context("the backup is damaged"),
            Err(zip::result::ZipError::FileNotFound) => Ok(None),
            Err(e) => Err(e).context("the backup is damaged"),
        }
    };
    let about = take(ABOUT)?.context("this is not an R08 Twin backup")?;
    let about: About = serde_json::from_slice(&about).context("this is not an R08 Twin backup")?;
    ensure!(about.format == FORMAT, "this is not an R08 Twin backup");
    ensure!(about.version == 1, "this backup is from a newer version of R08 Twin");
    let config = take(CONFIG)?.context("the backup has no settings")?;
    let config = Config::from_json(&config).context("the backup's settings are damaged")?;
    let digits = take(DIGITS)?;
    if let Some(d) = &digits {
        zip::ZipArchive::new(Cursor::new(d)).context("the backup's learned digits are damaged")?;
    }
    Ok(Backup { config, digits, app: about.app, made: about.made })
}

/// Put the backup in place of the settings and digits in `dir`. What was there is kept in a backup first, whose path
/// is returned. The screen-share token of this desktop stays.
pub fn restore(b: &Backup, current: &Config, dir: &Path) -> Result<PathBuf> {
    let before = make(current, dir)?;
    let safety = files::save_in(&KIND, &format!("before restore {}", now()), &before, &dir.join("backups"))?;
    let config = Config { capture_token: current.capture_token.clone(), ..b.config.clone() };
    config.save(dir)?;
    let digits = dir.join(DIGITS);
    match &b.digits {
        Some(d) => {
            let tmp = digits.with_extension("npz.tmp");
            std::fs::write(&tmp, d)?;
            std::fs::rename(&tmp, &digits)?;
        }
        None => match std::fs::remove_file(&digits) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => return Err(e.into()),
            _ => {}
        },
    }
    Ok(safety)
}

/// Ask where to save the backup. Without a file dialog it goes into `fallback`. Blocks until the user has answered.
pub fn export(data: Vec<u8>, fallback: &Path) -> Result<files::Done<Backup>> {
    files::save(&KIND, "R08 Twin backup", &data, fallback)
}

/// Ask for a backup and read it. Blocks until the user has answered.
pub fn import() -> Result<files::Done<Backup>> {
    match files::open(&KIND)? {
        Some(path) => read_file(&path).map(|b| files::Done::Opened(b.into())),
        None => Ok(files::Done::Cancelled),
    }
}

pub fn read_file(path: &Path) -> Result<Backup> {
    read(&files::read_bytes(path, MAX_FILE, "an R08 Twin backup")?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Waypoint;

    #[test]
    fn a_backup_brings_everything_back_and_keeps_what_was_there() {
        let dir = std::env::temp_dir().join(format!("r08-backup-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut mine = Config::default();
        mine.settings.bridge_port = 42999;
        mine.waypoints.push(Waypoint { name: "home".into(), pose: [60.0, 0.0, -18.0, 180.0, -3.0, 0.0] });
        mine.capture_token = Some("secret".into());
        std::fs::write(dir.join(DIGITS), make(&Config::default(), &dir).unwrap()).unwrap(); // any zip will do
        let data = make(&mine, &dir).unwrap();
        let b = read(&data).unwrap();
        assert_eq!(b.config.capture_token, None, "the screen-share token stays out");
        assert_eq!(b.config, Config { capture_token: None, ..mine.clone() });
        assert_eq!(b.digits.as_deref(), Some(std::fs::read(dir.join(DIGITS)).unwrap().as_slice()));

        // Restore into a setup that has changed since.
        let now = Config { capture_token: Some("this desktop".into()), ..Config::default() };
        now.save(&dir).unwrap();
        std::fs::remove_file(dir.join(DIGITS)).unwrap();
        let safety = restore(&b, &now, &dir).unwrap();
        let restored = Config::load(&dir).unwrap().unwrap();
        assert_eq!(restored.waypoints, mine.waypoints);
        assert_eq!(restored.capture_token.as_deref(), Some("this desktop"));
        assert!(dir.join(DIGITS).is_file());
        let undo = read_file(&safety).unwrap();
        assert!(undo.config.waypoints.is_empty() && undo.digits.is_none(), "the backup from before has the old state");

        assert!(read(b"not a zip").is_err());
        assert!(read(&make(&mine, &dir).unwrap()[..100]).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
