//! The app's icon and its entry in the desktop's menu.
//!
//! On Wayland a window has no icon of its own: the desktop looks for a menu entry named like the window's [`APP_ID`] and
//! shows the Wayland logo if there is none. X11 and Windows get the icon from the window, and on Windows `--install` adds a
//! Start menu shortcut. On macOS the icon and the menu entry come from the app bundle.
use anyhow::{Context, Result};
use std::path::{Path, PathBuf};

/// Not `r08-twin`: the Python app's installer uses that name.
pub const APP_ID: &str = "r08-twin-rust";
const SVG: &[u8] = include_bytes!("../assets/logo/r08-twin.svg");
const PNG: &[u8] = include_bytes!("../assets/logo/r08-twin.png");

pub fn icon() -> std::sync::Arc<eframe::egui::IconData> {
    static ICON: std::sync::LazyLock<std::sync::Arc<eframe::egui::IconData>> = std::sync::LazyLock::new(|| {
        let img = image::load_from_memory(PNG).expect("the bundled icon is valid").to_rgba8();
        std::sync::Arc::new(eframe::egui::IconData { width: img.width(), height: img.height(), rgba: img.into_raw() })
    });
    ICON.clone()
}

/// `~/Library/Application Support` on macOS, `%APPDATA%` on Windows.
#[cfg(not(target_os = "linux"))]
pub fn data_dir() -> PathBuf {
    dirs::data_dir().unwrap_or_default()
}

#[cfg(target_os = "linux")]
pub fn data_dir() -> PathBuf {
    let home = || PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".local/share");
    std::env::var_os("XDG_DATA_HOME").map(PathBuf::from).filter(|p| p.is_absolute()).unwrap_or_else(home)
}

/// A program path for the `Exec` line: quoted, and with the signs escaped that mean something there.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
fn exec(program: &Path) -> Result<String> {
    let path = program.to_str().context("the program's path is not valid text")?;
    let mut out = String::from("\"");
    for c in path.chars() {
        match c {
            // Escaped once for the quotes, and the backslash once more for the file.
            '"' | '`' | '$' => out.extend(["\\\\", c.encode_utf8(&mut [0; 4])]),
            '\\' => out.push_str("\\\\\\\\"),
            '%' => out.push_str("%%"),
            _ => out.push(c),
        }
    }
    Ok(out + "\"")
}

#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
fn install_to(data: &Path, program: &Path) -> Result<Vec<PathBuf>> {
    let entry = format!(
        "[Desktop Entry]\nType=Application\nName=R08 Twin\nComment=Live 3D twin and jog-panel guide for the R08 robot stream\n\
         Exec={}\nIcon={APP_ID}\nTerminal=false\nCategories=Utility;\nStartupWMClass={APP_ID}\n",
        exec(program)?
    );
    let icons = data.join("icons/hicolor");
    let files = [
        (icons.join(format!("scalable/apps/{APP_ID}.svg")), SVG),
        (icons.join(format!("256x256/apps/{APP_ID}.png")), PNG),
        (data.join(format!("applications/{APP_ID}.desktop")), entry.as_bytes()),
    ];
    for (path, content) in &files {
        std::fs::create_dir_all(path.parent().unwrap())?;
        std::fs::write(path, content).with_context(|| format!("could not write {}", path.display()))?;
    }
    // Tells the desktop that its list of icons is out of date.
    _ = std::fs::File::open(&icons).and_then(|f| f.set_modified(std::time::SystemTime::now()));
    Ok(files.map(|(path, _)| path).into())
}

/// Add this program to the desktop's menu, for this user only. Returns the files it wrote.
#[cfg(target_os = "linux")]
pub fn install() -> Result<Vec<PathBuf>> {
    install_to(&data_dir(), &program()?)
}

/// Add this program to the Start menu, for this user only. Returns the shortcut.
#[cfg(windows)]
pub fn install() -> Result<Vec<PathBuf>> {
    let menu = dirs::data_dir().context("there is no AppData folder")?.join(r"Microsoft\Windows\Start Menu\Programs");
    let link = menu.join("R08 Twin.lnk");
    let program = program()?;
    let quote = |p: &Path| format!("'{}'", p.display().to_string().replace('\'', "''"));
    let script = format!(
        "$s = (New-Object -ComObject WScript.Shell).CreateShortcut({}); $s.TargetPath = {}; \
         $s.WorkingDirectory = {}; $s.Description = 'Live 3D twin and jog-panel guide'; $s.Save()",
        quote(&link),
        quote(&program),
        quote(program.parent().unwrap_or(Path::new("."))),
    );
    let out = std::process::Command::new("powershell")
        .args(["-NoProfile", "-NonInteractive", "-Command", &script])
        .output()
        .context("could not run PowerShell")?;
    anyhow::ensure!(
        out.status.success(),
        "could not make the shortcut: {}",
        String::from_utf8_lossy(&out.stderr).trim()
    );
    Ok(vec![link])
}

/// On macOS the app bundle is the menu entry: drag R08 Twin.app into Applications.
#[cfg(target_os = "macos")]
pub fn install() -> Result<Vec<PathBuf>> {
    anyhow::bail!("on macOS, drag R08 Twin.app into the Applications folder instead")
}

/// The file to start. In an AppImage that is the AppImage itself: the running program is inside a mount that goes
/// away when it ends.
#[cfg_attr(target_os = "macos", allow(dead_code))]
fn program() -> Result<PathBuf> {
    let appimage = std::env::var_os("APPIMAGE").map(PathBuf::from).filter(|p| p.is_absolute() && p.is_file());
    Ok(match appimage {
        Some(p) => p,
        None => std::env::current_exe()?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn installs_an_entry_that_belongs_to_the_window() {
        let dir = std::env::temp_dir().join(format!("r08-desktop-{}", std::process::id()));
        let files = install_to(&dir, Path::new("/opt/my apps/r08")).unwrap();
        assert!(files.iter().all(|f| f.is_file() && f.file_stem().unwrap() == APP_ID));
        let entry = std::fs::read_to_string(&files[2]).unwrap();
        assert!(entry.contains("\nExec=\"/opt/my apps/r08\"\n") && entry.contains(&format!("\nIcon={APP_ID}\n")));
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(exec(Path::new("/a$b%c")).unwrap(), r#""/a\\$b%%c""#);
        assert_eq!(icon().rgba.len(), 256 * 256 * 4);
    }
}
