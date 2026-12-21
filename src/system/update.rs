//! New releases: finding them on GitHub, downloading the right file, and installing it the way the app was installed.
//!
//! * An AppImage is replaced by the new one, next to it.
//! * A per-user install from `install.sh` gets the new tarball unpacked in its place.
//! * A distribution package is installed with the distribution's own tool, through `pkexec`, which asks for the
//!   password. A package of the same name from anywhere else is left alone.
//! * A program built from source is only told about.
//! * On Windows and macOS the new version is only told about, with a link to download it.
//!
//! Every download is checked against the release's `SHA256SUMS` before it is used. Nothing restarts by itself: the new
//! version runs from the next start, or when the user presses Restart.
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, channel};
use std::sync::{Arc, Mutex};
use std::time::Duration;

pub const VERSION: &str = env!("CARGO_PKG_VERSION");
const LATEST: &str = "https://api.github.com/repos/benjimonjo/r08-twin-linux/releases/latest";
pub const RELEASES: &str = "https://github.com/benjimonjo/r08-twin-linux/releases";
/// How often a running app looks again (s).
const CHECK_EVERY: f64 = 6.0 * 3600.0;
/// After a failed check, how long until the next try (s).
const RETRY_AFTER: f64 = 15.0 * 60.0;
const MAX_DOWNLOAD: u64 = 300 * 1024 * 1024;
/// Where a package installs the program.
const SYSTEM_PROGRAM: &str = "/usr/bin/r08-twin";
/// The folder that install.sh puts the program in, below the data folder.
const USER_FOLDER: &str = "r08-twin-rust";

// ------------------------------------------------------------------ how the app was installed

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Manager {
    Pacman,
    Apt,
    Dnf,
    Zypper,
}

impl Manager {
    fn command(self, file: &Path) -> Vec<String> {
        let file = file.display().to_string();
        let args: &[&str] = match self {
            Manager::Pacman => &["pacman", "-U", "--noconfirm"],
            Manager::Apt => &["apt-get", "install", "-y", "--allow-downgrades"],
            Manager::Dnf => &["dnf", "install", "-y"],
            Manager::Zypper => &["zypper", "--non-interactive", "install", "--allow-unsigned-rpm"],
        };
        args.iter().map(|a| a.to_string()).chain([file]).collect()
    }

    /// The end of the release file's name that this manager installs.
    fn suffix(self) -> &'static str {
        match self {
            Manager::Pacman => "-x86_64.pkg.tar.zst",
            Manager::Apt => "_amd64.deb",
            Manager::Dnf | Manager::Zypper => ".x86_64.rpm",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Install {
    /// The AppImage file.
    AppImage(PathBuf),
    /// The folder that install.sh unpacked the program into.
    User(PathBuf),
    /// A distribution package, and its name.
    Package(Manager, String),
    /// Built from source, or somewhere this does not know.
    Other(PathBuf),
    /// Windows or macOS: the user downloads new versions.
    Manual(PathBuf),
}

impl Install {
    #[cfg(not(target_os = "linux"))]
    pub fn detect() -> Self {
        Install::Manual(std::env::current_exe().unwrap_or_default())
    }

    #[cfg(target_os = "linux")]
    pub fn detect() -> Self {
        let appimage = std::env::var_os("APPIMAGE").map(PathBuf::from);
        let exe = std::env::current_exe().unwrap_or_default();
        Self::detect_from(appimage, &exe, &crate::desktop::data_dir(), package_of)
    }

    #[cfg_attr(not(target_os = "linux"), allow(dead_code))]
    fn detect_from(
        appimage: Option<PathBuf>,
        exe: &Path,
        data: &Path,
        owner: impl Fn(&Path) -> Option<(Manager, String)>,
    ) -> Self {
        if let Some(a) = appimage.filter(|a| a.is_absolute() && a.is_file()) {
            return Install::AppImage(a);
        }
        let folder = data.join(USER_FOLDER);
        if exe.parent() == Some(folder.as_path()) {
            return Install::User(folder);
        }
        if exe == Path::new(SYSTEM_PROGRAM)
            && let Some((m, name)) = owner(exe)
        {
            return Install::Package(m, name);
        }
        Install::Other(exe.to_path_buf())
    }

    pub fn describe(&self) -> String {
        match self {
            Install::AppImage(p) => format!("AppImage {}", p.display()),
            Install::User(p) => format!("installed for this user in {}", p.display()),
            Install::Package(m, name) => format!("{m:?} package {name}").to_lowercase(),
            Install::Other(p) => format!("built from source, {}", p.display()),
            Install::Manual(p) => format!("{} app, {}", std::env::consts::OS, p.display()),
        }
    }

    /// Why the app cannot update itself, if it cannot.
    pub fn cannot(&self) -> Option<String> {
        match self {
            Install::Package(_, name) if name != "r08-twin" => Some(format!(
                "The program comes from the package {name}, which is not from R08 Twin's releases. Update it the way \
                 you installed it."
            )),
            Install::Package(..) if which("pkexec").is_none() => Some(
                "Installing a package needs pkexec, which is missing. Download the package from the releases page \
                 and install it with your package manager."
                    .into(),
            ),
            Install::Other(_) => {
                Some("This copy was built from source: pull the new version and build it again.".into())
            }
            Install::Manual(_) => Some(
                "Download the new version from the releases page and put it in place of this one, with the app \
                 closed."
                    .into(),
            ),
            _ => None,
        }
    }

    /// Installs without asking for a password.
    pub fn quiet(&self) -> bool {
        matches!(self, Install::AppImage(_) | Install::User(_))
    }

    fn suffix(&self) -> Option<&'static str> {
        match self {
            Install::AppImage(_) => Some("-x86_64.AppImage"),
            Install::User(_) => Some("-x86_64.tar.gz"),
            Install::Package(m, _) => Some(m.suffix()),
            Install::Other(_) | Install::Manual(_) => None,
        }
    }

    /// The program to start after an update.
    pub fn program(&self) -> PathBuf {
        match self {
            Install::AppImage(p) | Install::Other(p) | Install::Manual(p) => p.clone(),
            Install::User(dir) => dir.join("r08-twin"),
            Install::Package(..) => SYSTEM_PROGRAM.into(),
        }
    }

    /// Where downloads go: next to the AppImage or the program folder, so that moving them in place is one step.
    fn download_dir(&self) -> PathBuf {
        match self {
            Install::AppImage(p) => p.parent().unwrap_or(Path::new("/")).to_path_buf(),
            Install::User(dir) => dir.parent().unwrap_or(Path::new("/")).to_path_buf(),
            _ => cache_dir().join("updates"),
        }
    }
}

#[cfg(not(target_os = "linux"))]
pub fn cache_dir() -> PathBuf {
    dirs::cache_dir().unwrap_or_else(std::env::temp_dir).join("r08-twin")
}

#[cfg(target_os = "linux")]
pub fn cache_dir() -> PathBuf {
    let home = || PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".cache");
    std::env::var_os("XDG_CACHE_HOME")
        .map(PathBuf::from)
        .filter(|p| p.is_absolute())
        .unwrap_or_else(home)
        .join("r08-twin")
}

#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
fn which(program: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    std::env::split_paths(&path).map(|d| d.join(program)).find(|p| p.is_file())
}

/// The package that owns `file`, asking each package manager that is there.
#[cfg_attr(not(target_os = "linux"), allow(dead_code))]
fn package_of(file: &Path) -> Option<(Manager, String)> {
    let ask = |program: &str, args: &[&str]| {
        which(program)?;
        let out = Command::new(program).args(args).arg(file).output().ok()?;
        let text = String::from_utf8_lossy(&out.stdout).trim().to_owned();
        (out.status.success() && !text.is_empty()).then_some(text)
    };
    if let Some(name) = ask("pacman", &["-Qoq"]) {
        return Some((Manager::Pacman, name));
    }
    if let Some(line) = ask("dpkg-query", &["-S"]) {
        return Some((Manager::Apt, line.split(':').next()?.trim().to_owned()));
    }
    if let Some(name) = ask("rpm", &["-qf", "--qf", "%{NAME}"]) {
        let m = if which("dnf").is_some() { Manager::Dnf } else { Manager::Zypper };
        return Some((m, name));
    }
    None
}

// ------------------------------------------------------------------ releases

#[derive(Clone, Debug, PartialEq)]
pub struct Asset {
    pub name: String,
    pub url: String,
    pub size: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Release {
    pub tag: String,
    pub version: [u64; 3],
    /// The release's page on GitHub.
    pub page: String,
    pub assets: Vec<Asset>,
}

pub fn parse_version(text: &str) -> Option<[u64; 3]> {
    let mut parts = text.trim().trim_start_matches('v').split(['.', '-', '+']);
    let mut v = [0; 3];
    for x in &mut v {
        *x = parts.next()?.parse().ok()?;
    }
    Some(v)
}

pub fn parse_release(json: &str) -> Result<Release> {
    let v: Value = serde_json::from_str(json).context("GitHub's answer is not JSON")?;
    let tag = v["tag_name"].as_str().context("the release has no tag")?.to_owned();
    let version = parse_version(&tag).with_context(|| format!("{tag} is not a version"))?;
    let assets = v["assets"].as_array().map(Vec::as_slice).unwrap_or_default();
    let assets = assets
        .iter()
        .filter_map(|a| {
            Some(Asset {
                name: a["name"].as_str()?.to_owned(),
                url: a["browser_download_url"].as_str()?.to_owned(),
                size: a["size"].as_u64().unwrap_or(0),
            })
        })
        .collect();
    let page = v["html_url"].as_str().map_or_else(|| format!("{RELEASES}/tag/{tag}"), str::to_owned);
    Ok(Release { tag, version, page, assets })
}

impl Release {
    pub fn newer(&self) -> bool {
        parse_version(VERSION).is_some_and(|mine| self.version > mine)
    }

    pub fn file_for(&self, install: &Install) -> Option<&Asset> {
        let suffix = install.suffix()?;
        self.assets.iter().find(|a| a.name.ends_with(suffix) && a.name.contains(&self.label()))
    }

    pub fn label(&self) -> String {
        self.tag.trim_start_matches('v').to_owned()
    }
}

fn agent(seconds: u64) -> ureq::Agent {
    ureq::Agent::config_builder().timeout_global(Some(Duration::from_secs(seconds))).build().into()
}

fn user_agent() -> String {
    format!("r08-twin/{VERSION}")
}

/// The latest release. Its address can be changed with `R08_UPDATE_URL`, for testing.
pub fn latest() -> Result<Release> {
    let url = std::env::var("R08_UPDATE_URL").unwrap_or_else(|_| LATEST.into());
    let mut answer = agent(20)
        .get(&url)
        .header("User-Agent", user_agent())
        .header("Accept", "application/vnd.github+json")
        .call()
        .map_err(|e| anyhow::anyhow!("could not ask GitHub for the latest release: {e}"))?;
    parse_release(&answer.body_mut().read_to_string()?)
}

/// The checksum that `SHA256SUMS` gives for `name`.
fn sum_for(sums: &str, name: &str) -> Option<String> {
    sums.lines().find_map(|l| {
        let (sum, file) = l.split_once(char::is_whitespace)?;
        (file.trim_start().trim_start_matches('*') == name).then(|| sum.to_lowercase())
    })
}

/// Download the release's file for this kind of install into its download folder and check it. `done` counts the
/// bytes so far.
pub fn download(release: &Release, install: &Install, done: &AtomicU64) -> Result<PathBuf> {
    let asset = release.file_for(install).context("the release has no file for this kind of install")?;
    let sums = release.assets.iter().find(|a| a.name == "SHA256SUMS").context("the release has no SHA256SUMS")?;
    let sums = agent(30).get(&sums.url).header("User-Agent", user_agent()).call()?.body_mut().read_to_string()?;
    let want = sum_for(&sums, &asset.name).with_context(|| format!("SHA256SUMS does not list {}", asset.name))?;

    let dir = install.download_dir();
    std::fs::create_dir_all(&dir).with_context(|| format!("could not create {}", dir.display()))?;
    let part = dir.join(format!(".{}.part", asset.name));
    let result = (|| {
        let answer = agent(30 * 60).get(&asset.url).header("User-Agent", user_agent()).call()?;
        let mut body = answer.into_body().into_reader().take(MAX_DOWNLOAD);
        let mut file = std::fs::File::create(&part).with_context(|| format!("could not write {}", part.display()))?;
        let (mut hash, mut buf) = (Sha256::new(), vec![0; 64 * 1024]);
        loop {
            let n = body.read(&mut buf)?;
            if n == 0 {
                break;
            }
            hash.update(&buf[..n]);
            file.write_all(&buf[..n])?;
            done.fetch_add(n as u64, Ordering::Relaxed);
        }
        file.sync_all()?;
        let got: String = hash.finalize().iter().map(|b| format!("{b:02x}")).collect();
        ensure!(got == want, "the download of {} is damaged; nothing was changed", asset.name);
        let path = dir.join(format!(".{}", asset.name));
        std::fs::rename(&part, &path)?;
        Ok(path)
    })();
    if result.is_err() {
        _ = std::fs::remove_file(&part);
    }
    result
}

// ------------------------------------------------------------------ installing

/// Put the downloaded `file` in place of the running version.
pub fn install(install: &Install, file: &Path) -> Result<()> {
    let result = match install {
        Install::AppImage(path) => replace_appimage(file, path),
        Install::User(dir) => replace_folder(file, dir),
        Install::Package(m, _) => install_package(*m, file),
        Install::Other(_) => bail!("this copy was built from source"),
        Install::Manual(_) => bail!("download the new version from the releases page"),
    };
    _ = std::fs::remove_file(file);
    result
}

fn replace_appimage(file: &Path, path: &Path) -> Result<()> {
    #[cfg(unix)]
    std::fs::set_permissions(file, std::os::unix::fs::PermissionsExt::from_mode(0o755))?;
    // Running copies keep the old file: it stays until they end.
    std::fs::rename(file, path).with_context(|| format!("could not replace {}", path.display()))
}

fn replace_folder(tarball: &Path, dir: &Path) -> Result<()> {
    let parent = dir.parent().context("the program folder has no parent")?;
    let new = parent.join(format!(".{USER_FOLDER}.new"));
    let old = parent.join(format!(".{USER_FOLDER}.old"));
    for d in [&new, &old] {
        if d.exists() {
            std::fs::remove_dir_all(d)?;
        }
    }
    std::fs::create_dir(&new)?;
    let out = Command::new("tar")
        .arg("-xzf")
        .arg(tarball)
        .arg("-C")
        .arg(&new)
        .args(["--strip-components=1", "--no-same-owner"])
        .output()
        .context("could not run tar")?;
    if !out.status.success() || !new.join("r08-twin").is_file() {
        _ = std::fs::remove_dir_all(&new);
        bail!("could not unpack the new version: {}", String::from_utf8_lossy(&out.stderr).trim());
    }
    std::fs::rename(dir, &old).with_context(|| format!("could not move {}", dir.display()))?;
    if let Err(e) = std::fs::rename(&new, dir) {
        _ = std::fs::rename(&old, dir);
        return Err(e).with_context(|| format!("could not write {}", dir.display()));
    }
    _ = std::fs::remove_dir_all(&old);
    // The menu entry points at the same place, but may have changed.
    _ = Command::new(dir.join("r08-twin")).arg("--install").output();
    Ok(())
}

fn install_package(m: Manager, file: &Path) -> Result<()> {
    let args = m.command(file);
    let out = Command::new("pkexec").args(&args).output().context("could not run pkexec")?;
    match out.status.code() {
        Some(0) => Ok(()),
        // Dismissed or refused.
        Some(126 | 127) => bail!("the password was not given, so nothing was installed"),
        _ => {
            let err = String::from_utf8_lossy(&out.stderr);
            let last: Vec<&str> = err.lines().rev().take(3).collect();
            bail!("{} did not work: {}", args[0], last.into_iter().rev().collect::<Vec<_>>().join(" "))
        }
    }
}

// ------------------------------------------------------------------ restarting

static RESTART: Mutex<Option<PathBuf>> = Mutex::new(None);

/// Start `program` once the window has closed.
pub fn restart_after_exit(program: PathBuf) {
    *RESTART.lock().unwrap() = Some(program);
}

/// If a restart was asked for, become the new program, with the same options. Returns only if that failed.
#[cfg(unix)]
pub fn restart_if_asked() -> Result<()> {
    use std::os::unix::process::CommandExt;
    let Some(program) = RESTART.lock().unwrap().take() else { return Ok(()) };
    let err = Command::new(&program).args(std::env::args_os().skip(1)).exec();
    Err(err).with_context(|| format!("could not start {}", program.display()))
}

/// If a restart was asked for, start the new program, with the same options, and let this one end.
#[cfg(not(unix))]
pub fn restart_if_asked() -> Result<()> {
    let Some(program) = RESTART.lock().unwrap().take() else { return Ok(()) };
    Command::new(&program).args(std::env::args_os().skip(1)).spawn()?;
    Ok(())
}

// ------------------------------------------------------------------ in the background

#[derive(Clone, Debug)]
pub enum Stage {
    Idle,
    Checking,
    /// The latest release is not newer.
    UpToDate,
    Available(Release),
    Downloading(Release, Arc<AtomicU64>),
    /// Downloaded; installing it needs the user, as it asks for a password.
    Ready(Release, PathBuf),
    Installing(Release),
    /// Runs from the next start.
    Installed(Release),
    Failed(String),
}

pub struct Updater {
    pub install: Install,
    pub stage: Stage,
    /// When to look next (app clock).
    next_check: f64,
    job: Option<Receiver<Stage>>,
}

impl Updater {
    pub fn new(install: Install) -> Self {
        Self { install, stage: Stage::Idle, next_check: 0.0, job: None }
    }

    pub fn busy(&self) -> bool {
        self.job.is_some()
    }

    /// Take in what the background job found, look for a release when it is time, and with `auto` go on with it.
    pub fn tick(&mut self, now: f64, check: bool, auto: bool, repaint: impl Fn() + Send + Clone + 'static) {
        let mut finished = false;
        if let Some(rx) = &self.job {
            loop {
                match rx.try_recv() {
                    Ok(stage) => self.stage = stage,
                    Err(std::sync::mpsc::TryRecvError::Empty) => break,
                    Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                        finished = true;
                        break;
                    }
                }
            }
        }
        if finished {
            self.job = None;
            self.next_check = now + if matches!(self.stage, Stage::Failed(_)) { RETRY_AFTER } else { CHECK_EVERY };
        }
        if self.job.is_some() {
            return;
        }
        // Nothing to look for once a newer one is waiting.
        let waiting = matches!(self.stage, Stage::Ready(..) | Stage::Installed(_));
        if check && now >= self.next_check && !waiting {
            self.check(repaint.clone());
        } else if auto && self.install.cannot().is_none() && matches!(self.stage, Stage::Available(_)) {
            self.update(repaint);
        }
    }

    pub fn check(&mut self, repaint: impl Fn() + Send + 'static) {
        if self.job.is_some() {
            return;
        }
        self.run(repaint, |send| {
            send(Stage::Checking);
            send(match latest() {
                Ok(r) if r.newer() => Stage::Available(r),
                Ok(_) => Stage::UpToDate,
                Err(e) => Stage::Failed(format!("{e:#}")),
            });
        });
    }

    /// Download the release that is available and install it. A package that needs the password is installed only
    /// when the user asked for it: with `auto` it waits as [`Stage::Ready`].
    pub fn update(&mut self, repaint: impl Fn() + Send + 'static) {
        self.go_on(repaint, false);
    }

    /// The same, at the user's request: a package is installed too.
    pub fn update_now(&mut self, repaint: impl Fn() + Send + 'static) {
        self.go_on(repaint, true);
    }

    fn go_on(&mut self, repaint: impl Fn() + Send + 'static, asked: bool) {
        if self.job.is_some() || self.install.cannot().is_some() {
            return;
        }
        let install = self.install.clone();
        let quiet = install.quiet() || asked;
        match self.stage.clone() {
            Stage::Available(r) => self.run(repaint, move |send| {
                let done = Arc::new(AtomicU64::new(0));
                send(Stage::Downloading(r.clone(), done.clone()));
                match download(&r, &install, &done) {
                    Ok(file) if quiet => {
                        send(Stage::Installing(r.clone()));
                        send(match self::install(&install, &file) {
                            Ok(()) => Stage::Installed(r),
                            Err(e) => Stage::Failed(format!("{e:#}")),
                        });
                    }
                    Ok(file) => send(Stage::Ready(r, file)),
                    Err(e) => send(Stage::Failed(format!("{e:#}"))),
                }
            }),
            Stage::Ready(r, file) if asked => self.run(repaint, move |send| {
                send(Stage::Installing(r.clone()));
                send(match self::install(&install, &file) {
                    Ok(()) => Stage::Installed(r),
                    Err(e) => Stage::Failed(format!("{e:#}")),
                });
            }),
            _ => {}
        }
    }

    fn run(&mut self, repaint: impl Fn() + Send + 'static, job: impl FnOnce(&dyn Fn(Stage)) + Send + 'static) {
        let (tx, rx) = channel();
        self.job = Some(rx);
        std::thread::spawn(move || {
            job(&|s| {
                _ = tx.send(s);
                repaint();
            });
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::BufRead;
    use std::net::TcpListener;

    #[test]
    fn versions_and_releases() {
        assert_eq!(parse_version("v0.1.10"), Some([0, 1, 10]));
        assert_eq!(parse_version("1.2.3+git5"), Some([1, 2, 3]));
        assert_eq!(parse_version("v1.2"), None);
        let json = r#"{"tag_name": "v99.0.0", "html_url": "https://x/tag/v99.0.0", "assets": [
            {"name": "R08_Twin-v99.0.0-x86_64.AppImage", "browser_download_url": "https://x/a", "size": 5},
            {"name": "r08-twin-v99.0.0-x86_64.tar.gz", "browser_download_url": "https://x/t", "size": 4},
            {"name": "r08-twin-v99.0.0-x86_64.tar.gz.sha256", "browser_download_url": "https://x/s", "size": 1},
            {"name": "r08-twin-99.0.0-1-x86_64.pkg.tar.zst", "browser_download_url": "https://x/p", "size": 3},
            {"name": "r08-twin_99.0.0_amd64.deb", "browser_download_url": "https://x/d", "size": 2},
            {"name": "r08-twin-99.0.0-1.x86_64.rpm", "browser_download_url": "https://x/r", "size": 1}]}"#;
        let r = parse_release(json).unwrap();
        assert!(r.newer() && r.label() == "99.0.0");
        let url = |i: Install| r.file_for(&i).map(|a| a.url.clone());
        assert_eq!(url(Install::AppImage("/a".into())).unwrap(), "https://x/a");
        assert_eq!(url(Install::User("/u".into())).unwrap(), "https://x/t");
        assert_eq!(url(Install::Package(Manager::Pacman, "r08-twin".into())).unwrap(), "https://x/p");
        assert_eq!(url(Install::Package(Manager::Apt, "r08-twin".into())).unwrap(), "https://x/d");
        assert_eq!(url(Install::Package(Manager::Zypper, "r08-twin".into())).unwrap(), "https://x/r");
        assert_eq!(url(Install::Other("/o".into())), None);
        let old = parse_release(&json.replace("v99.0.0", "v0.0.1")).unwrap();
        assert!(!old.newer());
        let sums = "abc  r08-twin_99.0.0_amd64.deb\nDEF *R08_Twin-v99.0.0-x86_64.AppImage\n";
        assert_eq!(sum_for(sums, "R08_Twin-v99.0.0-x86_64.AppImage").as_deref(), Some("def"));
        assert_eq!(sum_for(sums, "r08-twin_99.0.0_amd64.deb").as_deref(), Some("abc"));
        assert_eq!(sum_for(sums, "nothing"), None);
    }

    #[test]
    fn knows_how_it_was_installed() {
        let data = Path::new("/home/me/.local/share");
        let tmp = std::env::temp_dir().join(format!("r08-appimage-{}", std::process::id()));
        std::fs::write(&tmp, b"x").unwrap();
        let none = |_: &Path| None;
        let pacman = |_: &Path| Some((Manager::Pacman, "someone-elses-r08".to_owned()));
        let exe = Path::new("/home/me/.local/share/r08-twin-rust/r08-twin");
        assert_eq!(Install::detect_from(Some(tmp.clone()), exe, data, none), Install::AppImage(tmp.clone()));
        assert_eq!(Install::detect_from(None, exe, data, none), Install::User(data.join("r08-twin-rust")));
        let system = Path::new(SYSTEM_PROGRAM);
        let other = Install::detect_from(None, system, data, pacman);
        assert_eq!(other, Install::Package(Manager::Pacman, "someone-elses-r08".into()));
        assert!(other.cannot().unwrap().contains("not from R08 Twin's releases"));
        assert_eq!(Install::detect_from(None, system, data, none), Install::Other(system.into()));
        let built = Path::new("/src/target/release/r08-twin");
        assert!(Install::detect_from(None, built, data, none).cannot().is_some());
        std::fs::remove_file(tmp).unwrap();
    }

    #[test]
    fn package_commands() {
        let f = Path::new("/c/x.deb");
        assert_eq!(Manager::Apt.command(f), ["apt-get", "install", "-y", "--allow-downgrades", "/c/x.deb"]);
        assert_eq!(Manager::Pacman.command(f)[..2], ["pacman", "-U"]);
    }

    /// Serves `files` by path, and the release that lists them, on a local port.
    fn serve(files: Vec<(&'static str, Vec<u8>)>) -> String {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let base = format!("http://{}", listener.local_addr().unwrap());
        std::thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                let mut reader = std::io::BufReader::new(&stream);
                let mut line = String::new();
                reader.read_line(&mut line).unwrap();
                let path = line.split(' ').nth(1).unwrap_or("").trim_start_matches('/').to_owned();
                while reader.read_line(&mut line).is_ok_and(|n| n > 2) {
                    line.clear();
                }
                let body = files.iter().find(|(n, _)| *n == path).map(|(_, b)| b.clone());
                let mut s = &stream;
                match body {
                    Some(b) => {
                        write!(s, "HTTP/1.1 200 OK\r\nContent-Length: {}\r\nConnection: close\r\n\r\n", b.len())
                            .unwrap();
                        s.write_all(&b).unwrap();
                    }
                    None => {
                        write!(s, "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n").unwrap()
                    }
                }
            }
        });
        base
    }

    fn sha(b: &[u8]) -> String {
        Sha256::digest(b).iter().map(|b| format!("{b:02x}")).collect()
    }

    fn release(base: &str, name: &str) -> Release {
        let asset = |n: &str| Asset { name: n.into(), url: format!("{base}/{n}"), size: 0 };
        Release {
            tag: "v99.0.0".into(),
            version: [99, 0, 0],
            page: base.into(),
            assets: vec![asset(name), asset("SHA256SUMS")],
        }
    }

    #[test]
    fn an_appimage_is_replaced_by_a_checked_download() {
        let dir = std::env::temp_dir().join(format!("r08-update-a-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let app = dir.join("R08_Twin-v0.1.4-x86_64.AppImage");
        std::fs::write(&app, b"old").unwrap();
        let name = "R08_Twin-v99.0.0-x86_64.AppImage";
        let new = b"new version".to_vec();
        let sums = format!("{}  {name}\n", sha(&new)).into_bytes();
        let base = serve(vec![(name, new.clone()), ("SHA256SUMS", sums)]);
        let i = Install::AppImage(app.clone());
        let done = AtomicU64::new(0);
        let file = download(&release(&base, name), &i, &done).unwrap();
        assert_eq!(done.load(Ordering::Relaxed), new.len() as u64);
        install(&i, &file).unwrap();
        assert_eq!(std::fs::read(&app).unwrap(), new);
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(std::fs::metadata(&app).unwrap().permissions().mode() & 0o777, 0o755);
        }
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1, "nothing left behind");

        // A download that does not match its checksum changes nothing.
        let base =
            serve(vec![(name, b"tampered".to_vec()), ("SHA256SUMS", format!("{}  {name}\n", sha(&new)).into_bytes())]);
        let err = download(&release(&base, name), &i, &done).unwrap_err();
        assert!(format!("{err:#}").contains("damaged"));
        assert_eq!(std::fs::read(&app).unwrap(), new);
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    #[cfg(target_os = "linux")]
    fn a_user_install_gets_the_new_folder() {
        let root = std::env::temp_dir().join(format!("r08-update-u-{}", std::process::id()));
        let dir = root.join("data/r08-twin-rust");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("r08-twin"), b"old").unwrap();
        std::fs::write(dir.join("gone.txt"), b"only in the old version").unwrap();
        // A tarball like the release's, with a program that ignores --install.
        let src = root.join("src/r08-twin-v99.0.0-x86_64");
        std::fs::create_dir_all(&src).unwrap();
        std::fs::write(src.join("r08-twin"), b"#!/bin/sh\nexit 0\n").unwrap();
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(src.join("r08-twin"), std::fs::Permissions::from_mode(0o755)).unwrap();
        let tarball = root.join("new.tar.gz");
        let ok = Command::new("tar")
            .arg("-czf")
            .arg(&tarball)
            .arg("-C")
            .arg(root.join("src"))
            .arg("r08-twin-v99.0.0-x86_64")
            .status()
            .unwrap();
        assert!(ok.success());
        install(&Install::User(dir.clone()), &tarball).unwrap();
        assert_eq!(std::fs::read(dir.join("r08-twin")).unwrap(), b"#!/bin/sh\nexit 0\n");
        assert!(!dir.join("gone.txt").exists());
        let left: Vec<_> = std::fs::read_dir(root.join("data")).unwrap().flatten().map(|e| e.file_name()).collect();
        assert_eq!(left, ["r08-twin-rust"]);
        assert!(!tarball.exists(), "the download is removed");

        // A broken download leaves the old version as it was.
        std::fs::write(&tarball, b"not a tarball").unwrap();
        assert!(install(&Install::User(dir.clone()), &tarball).is_err());
        assert!(dir.join("r08-twin").is_file());
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn the_updater_finds_a_newer_release() {
        let json = br#"{"tag_name": "v99.0.0", "assets": []}"#.to_vec();
        let base = serve(vec![("latest", json)]);
        // SAFETY: no other test reads this variable.
        unsafe { std::env::set_var("R08_UPDATE_URL", format!("{base}/latest")) };
        let mut u = Updater::new(Install::Other("/src/r08-twin".into()));
        u.tick(0.0, true, true, || {});
        let start = std::time::Instant::now();
        while u.busy() && start.elapsed() < Duration::from_secs(10) {
            std::thread::sleep(Duration::from_millis(20));
            u.tick(1.0, true, true, || {});
        }
        assert!(matches!(&u.stage, Stage::Available(r) if r.tag == "v99.0.0"), "{:?}", u.stage);
        u.tick(2.0, true, true, || {});
        assert!(!u.busy(), "built from source: nothing is downloaded, and the next look is hours away");
    }
}
