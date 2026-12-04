use r08_twin::app;
use std::path::PathBuf;

const HELP: &str = "R08 Twin: live 3D twin and jog-panel guide for the R08 robot stream

Usage: r08-twin [OPTIONS]

  --sim            Use a pretend robot; nothing is sent anywhere
  --image FILE     Read the number table from a picture instead of the screen
  --config DIR     Keep settings in DIR (default: ~/.config/r08-twin)
  -h, --help       Show this help";

fn main() -> anyhow::Result<()> {
    let mut opts = app::default_options();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut path = || args.next().map(PathBuf::from).ok_or_else(|| anyhow::anyhow!("{a} needs a path"));
        match a.as_str() {
            "--sim" => opts.sim = true,
            "--image" => opts.image = Some(path()?),
            "--config" => opts.config_dir = path()?,
            "-h" | "--help" => {
                println!("{HELP}");
                return Ok(());
            }
            _ => anyhow::bail!("unknown option {a}\n\n{HELP}"),
        }
    }
    app::run(opts)
}
