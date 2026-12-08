// A release build on Windows opens no console window next to its own. `--mcp` still talks over the pipes its client
// gives it.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]
use r08_twin::{app, desktop, mcp, update};
use std::path::PathBuf;

const HELP: &str = "R08 Twin: live 3D twin and jog-panel guide for the R08 robot stream

Usage: r08-twin [OPTIONS]

  --sim            Use a pretend robot; nothing is sent anywhere
  --image FILE     Read the number table from a picture instead of the screen
  --config DIR     Keep settings in DIR (default: ~/.config/r08-twin; on macOS
                   ~/Library/Application Support/r08-twin, on Windows %APPDATA%\\r08-twin)
  --install        Add the app and its icon to your desktop's menu (Windows: the Start menu), then quit
  --mcp            Be an MCP server on stdin and stdout, for an AI client, passing tool calls to the
                   open app (with the same --config, if given)
  -h, --help       Show this help";

fn main() -> anyhow::Result<()> {
    let mut opts = app::default_options();
    let mut serve_mcp = false;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut path = || args.next().map(PathBuf::from).ok_or_else(|| anyhow::anyhow!("{a} needs a path"));
        match a.as_str() {
            "--sim" => opts.sim = true,
            "--mcp" => serve_mcp = true,
            "--image" => opts.image = Some(path()?),
            "--config" => opts.config_dir = path()?,
            "--install" => {
                for file in desktop::install()? {
                    println!("{}", file.display());
                }
                println!("Installed. Run this again if you move the program.");
                return Ok(());
            }
            "-h" | "--help" => {
                println!("{HELP}");
                return Ok(());
            }
            _ => anyhow::bail!("unknown option {a}\n\n{HELP}"),
        }
    }
    if serve_mcp {
        return mcp::serve_stdio(&opts.config_dir);
    }
    app::run(opts)?;
    // After an update, when the user asked for the new version now.
    update::restart_if_asked()
}
