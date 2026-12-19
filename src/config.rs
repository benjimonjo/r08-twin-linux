//! Everything the user set up, in `~/.config/r08-twin/config.json`.
use crate::bindings::Bindings;
use crate::camera::Camera;
use crate::common::{Pose, Settings};
use crate::gamepad::PadConfig;
use crate::items::{Item, PickSettings};
use crate::objects::Object;
use crate::reader::Region;
use crate::routes::Route;
use crate::screens;
use anyhow::{Context, Result};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::path::{Path, PathBuf};

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
pub struct Waypoint {
    pub name: String,
    pub pose: Pose,
}

fn setup_wizard_done_for_existing_config() -> bool {
    true
}

/// A stream that is read through the Discord plugin. Its regions are separate from those of a screen share.
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct DiscordStream {
    pub key: String,
    pub name: String,
    /// Size of the picture when the regions were marked. Discord changes the quality now and then.
    pub size: Option<[u32; 2]>,
    pub table: Option<Region>,
    pub banner: Option<Region>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Config {
    pub settings: Settings,
    /// False until the first-run setup wizard is finished or skipped.
    #[serde(default = "setup_wizard_done_for_existing_config")]
    pub setup_wizard_done: bool,
    /// Number table and status banner, in pixels of the captured picture.
    pub table: Option<Region>,
    pub banner: Option<Region>,
    /// Panel step level last used.
    pub level: usize,
    pub objects: Vec<Object>,
    pub waypoints: Vec<Waypoint>,
    /// Routes through the waypoints.
    pub routes: Vec<Route>,
    /// Items taught with the spike, and how they are picked up.
    pub items: Vec<Item>,
    pub pick: PickSettings,
    /// The stream's cameras, worked out from clicked tips, and whether to draw the twin on the picture.
    pub cameras: Vec<Camera>,
    pub twin_on_picture: bool,
    /// The main window shows the stream's picture with the twin over it, as the camera sees it.
    pub camera_view: bool,
    /// With `camera_view`: the picture is laid on the models in the free 3D view, instead of the view being the camera's.
    pub camera_projection: bool,
    /// Lets the desktop reopen the same screen share without asking.
    pub capture_token: Option<String>,
    /// What was last captured in an X11 session.
    /// The screen or window chosen in the app's own menu. Named for X11, where it began.
    pub x11_target: Option<screens::Target>,
    /// The stream last read through Discord.
    pub discord: Option<DiscordStream>,
    /// Read that one instead of the shared screen.
    pub use_discord: bool,
    /// Game controller.
    pub pad: PadConfig,
    /// Bindings saved under a name.
    pub pad_sets: Vec<Bindings>,
    /// The empty yard each camera's picture is compared against when detecting objects; see [`crate::detect`].
    #[serde(default)]
    pub reference: crate::detect::Reference,
    /// Settings this version does not know, such as those of a newer or experimental one, kept as they are.
    #[serde(flatten)]
    pub other: serde_json::Map<String, serde_json::Value>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            settings: Settings::default(),
            setup_wizard_done: false,
            table: None,
            banner: None,
            level: 2,
            objects: vec![],
            waypoints: vec![],
            routes: vec![],
            items: vec![],
            pick: PickSettings::default(),
            cameras: vec![],
            twin_on_picture: true,
            camera_view: false,
            camera_projection: false,
            capture_token: None,
            x11_target: None,
            discord: None,
            use_discord: false,
            pad: PadConfig::default(),
            pad_sets: vec![],
            reference: crate::detect::Reference::default(),
            other: Default::default(),
        }
    }
}

/// Where the settings live: `~/.config/r08-twin` on Linux, `~/Library/Application Support/r08-twin` on macOS,
/// `%APPDATA%\r08-twin` on Windows.
#[cfg(not(target_os = "linux"))]
pub fn dir() -> PathBuf {
    dirs::config_dir().unwrap_or_default().join("r08-twin")
}

#[cfg(target_os = "linux")]
pub fn dir() -> PathBuf {
    let home = || PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".config");
    std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .filter(|p| p.is_absolute())
        .unwrap_or_else(home)
        .join("r08-twin")
}

impl Config {
    /// `None` if there is no config yet. A broken file is an error, so it is never silently overwritten.
    pub fn load(dir: &Path) -> Result<Option<Self>> {
        let path = dir.join("config.json");
        match std::fs::read(&path) {
            Ok(b) => Self::from_json(&b).with_context(|| format!("{} is damaged", path.display())).map(Some),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
            Err(e) => Err(e).with_context(|| format!("could not read {}", path.display())),
        }
    }

    /// A config as `save` writes it, brought up to date.
    pub fn from_json(data: &[u8]) -> Result<Self> {
        let mut value: Value = serde_json::from_slice(data)?;
        if let Some(settings) = value.get_mut("settings").and_then(Value::as_object_mut)
            && !settings.contains_key("camera_fps")
        {
            let fps =
                settings.get("ocr_fps").and_then(Value::as_f64).unwrap_or(crate::common::Settings::default().ocr_fps);
            settings.insert("camera_fps".into(), Value::from(fps));
        }
        let mut c: Self = serde_json::from_value(value)?;
        c.pad.upgrade();
        c.level = c.level.min(crate::common::STEP_LEVELS.len() - 1);
        // A fit made better by the arm's pictures is kept; one worked out in an older way is worked out again.
        for cam in &mut c.cameras {
            cam.aspect = crate::camera::upgraded_aspect(cam.aspect);
        }
        c.cameras.iter_mut().filter(|c| c.stale()).for_each(Camera::refit);
        Ok(c)
    }

    pub fn save(&self, dir: &Path) -> Result<()> {
        std::fs::create_dir_all(dir)?;
        let tmp = dir.join("config.json.tmp");
        let mut open = std::fs::OpenOptions::new();
        open.write(true).create(true).truncate(true);
        // Owner-only: the capture token reopens a screen share. On Windows the user's own folder already is.
        #[cfg(unix)]
        std::os::unix::fs::OpenOptionsExt::mode(&mut open, 0o600);
        let file = open.open(&tmp)?;
        serde_json::to_writer_pretty(file, self)?;
        std::fs::rename(tmp, dir.join("config.json"))?;
        Ok(())
    }

    /// Take over what makes sense from the Python app's `r08_config.json`. That file is only read.
    ///
    /// Screen-share tokens are left out: they belong to the other app.
    pub fn import_python(path: &Path) -> Result<Self> {
        let v: Value = serde_json::from_slice(&std::fs::read(path)?)?;
        // Start from the defaults and keep every old setting that still exists with the same type.
        let mut settings = serde_json::to_value(Settings::default())?;
        for (k, new) in settings.as_object_mut().expect("settings are an object") {
            let old = &v["settings"][k];
            let same_kind = (old.is_number() && new.is_number())
                || (old.is_boolean() && new.is_boolean())
                || (old.is_string() && new.is_string());
            if same_kind {
                *new = old.clone();
            }
        }
        let list = |k: &str| v[k].as_array().cloned().unwrap_or_default();
        let mut settings: Settings = serde_json::from_value(settings)?;
        settings.camera_fps = settings.ocr_fps;
        Ok(Self {
            settings,
            setup_wizard_done: false,
            table: serde_json::from_value(v["region"].clone()).ok(),
            banner: serde_json::from_value(v["status"].clone()).ok(),
            level: v["level"].as_u64().unwrap_or(2).min(5) as usize,
            objects: list("objects").into_iter().filter_map(|o| serde_json::from_value(o).ok()).collect(),
            waypoints: list("waypoints").into_iter().filter_map(|o| serde_json::from_value(o).ok()).collect(),
            routes: vec![],
            items: vec![],
            pick: PickSettings::default(),
            cameras: vec![],
            twin_on_picture: true,
            camera_view: false,
            camera_projection: false,
            capture_token: None,
            x11_target: None,
            discord: None,
            use_discord: false,
            reference: crate::detect::Reference::default(),
            // The old mapping uses raw button numbers, which mean something else on every controller.
            pad: PadConfig::default(),
            pad_sets: vec![],
            other: Default::default(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_of_other_versions_are_kept() {
        let text = br#"{"level": 1, "later": [{"name": "x", "depth": 2.0}], "pick": {"lift": 7.0}}"#;
        let c = Config::from_json(text).unwrap();
        assert_eq!((c.level, c.pick.lift), (1, 7.0));
        let back: serde_json::Value = serde_json::to_value(&c).unwrap();
        assert_eq!(back["later"][0]["name"], "x");
        assert_eq!(Config::from_json(serde_json::to_string(&c).unwrap().as_bytes()).unwrap(), c);
    }

    #[test]
    fn setup_wizard_is_pending_only_for_new_or_explicitly_pending_configs() {
        assert!(!Config::default().setup_wizard_done);
        assert!(Config::from_json(b"{}").unwrap().setup_wizard_done);

        let pending = Config { setup_wizard_done: false, ..Config::default() };
        let json = serde_json::to_vec(&pending).unwrap();
        assert!(!Config::from_json(&json).unwrap().setup_wizard_done);
    }

    #[test]
    fn a_missing_camera_fps_defaults_to_the_saved_ocr_fps() {
        let config = Config::from_json(br#"{"settings":{"ocr_fps":24}}"#).unwrap();
        assert_eq!(config.settings.camera_fps, 24.0);
    }

    #[test]
    fn imports_python_config_and_round_trips() {
        let dir = std::env::temp_dir().join(format!("r08-config-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let old = dir.join("r08_config.json");
        std::fs::write(
            &old,
            r#"{"settings": {"settle": 1.5, "gpu": true, "ocr_fps": 10, "ai_model": 3},
            "region": {"left": 168, "top": 114, "width": 289, "height": 81}, "status": null, "level": 4,
            "waypoints": [{"name": "a", "pose": [1,2,3,4,5,6]}, {"bad": 1}],
            "pipewire_restore_tokens": {"main": "secret"}}"#,
        )
        .unwrap();
        let mut c = Config::import_python(&old).unwrap();
        assert_eq!((c.settings.settle, c.settings.ocr_fps, c.settings.camera_fps, c.level), (1.5, 10.0, 10.0, 4));
        assert_eq!(c.settings.ai_model, Settings::default().ai_model);
        assert_eq!(c.table.unwrap().width, 289);
        assert_eq!((c.banner, c.waypoints.len()), (None, 1));
        c.pad_sets = vec![Bindings::of(&c.pad, "Mine")];
        c.save(&dir).unwrap();
        assert_eq!(Config::load(&dir).unwrap(), Some(c));
        std::fs::write(dir.join("config.json"), "{").unwrap();
        assert!(Config::load(&dir).is_err());
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(Config::load(&dir).unwrap(), None);
    }
}
