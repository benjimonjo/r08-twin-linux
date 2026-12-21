//! Prepare bundled Discord client plugins for the first-run setup guide.
use anyhow::{Context, Result, bail, ensure};
use std::path::{Path, PathBuf};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Client {
    Equicord,
    Sunbird,
}

impl Client {
    pub fn label(self) -> &'static str {
        match self {
            Self::Equicord => "Equicord",
            Self::Sunbird => "Sunbird (Discord Phoenix)",
        }
    }

    fn folder(self) -> &'static str {
        match self {
            Self::Equicord => "equicord-plugin",
            Self::Sunbird => "sunbird-plugin",
        }
    }

    fn slug(self) -> &'static str {
        match self {
            Self::Equicord => "equicord",
            Self::Sunbird => "sunbird",
        }
    }
}

/// Copy the selected plugin to a private, versioned directory for the user to install.
pub fn stage(client: Client, config_dir: &Path) -> Result<PathBuf> {
    let source = bundled_dir(client)?;
    let root = config_dir.join("plugin-setup").join(format!("{}-{}", client.slug(), env!("CARGO_PKG_VERSION")));
    match client {
        Client::Equicord => {
            let source = source.join("r08Twin");
            let target = root.join("r08Twin");
            copy_tree(&source, &target)?;
            Ok(target)
        }
        Client::Sunbird => {
            let target = root.join("r08-twin.js");
            copy_file(&source.join("r08-twin.js"), &target)?;
            Ok(target)
        }
    }
}

fn bundled_dir(client: Client) -> Result<PathBuf> {
    let exe = std::env::current_exe().context("could not find the running program to locate its plugin files")?;
    let executable_dir = exe.parent().unwrap_or_else(|| Path::new("."));
    let mut candidates = vec![executable_dir.join(client.folder())];
    if let Some(parent) = executable_dir.parent() {
        candidates.push(parent.join("share").join("r08-twin").join(client.folder()));
        candidates.push(parent.join("Resources").join(client.folder()));
    }
    candidates.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(client.folder()));
    candidates
        .into_iter()
        .find(|path| match client {
            Client::Equicord => path.join("r08Twin").is_dir(),
            Client::Sunbird => path.join("r08-twin.js").is_file(),
        })
        .with_context(|| format!("the bundled {} plugin files could not be found", client.label()))
}

fn copy_tree(source: &Path, target: &Path) -> Result<()> {
    std::fs::create_dir_all(target).with_context(|| format!("could not create {}", target.display()))?;
    for entry in std::fs::read_dir(source).with_context(|| format!("could not read {}", source.display()))? {
        let entry = entry?;
        let source = entry.path();
        let target = target.join(entry.file_name());
        let kind = entry.file_type()?;
        if kind.is_dir() {
            copy_tree(&source, &target)?;
        } else if kind.is_file() {
            copy_file(&source, &target)?;
        } else {
            bail!("unsupported plugin file type at {}", source.display());
        }
    }
    Ok(())
}

fn copy_file(source: &Path, target: &Path) -> Result<()> {
    if target.exists() {
        ensure!(
            std::fs::read(source).with_context(|| format!("could not read {}", source.display()))?
                == std::fs::read(target).with_context(|| format!("could not read {}", target.display()))?,
            "not overwriting a different staged plugin file at {}",
            target.display()
        );
        return Ok(());
    }
    let parent = target.parent().context("the staged plugin file has no parent folder")?;
    std::fs::create_dir_all(parent).with_context(|| format!("could not create {}", parent.display()))?;
    std::fs::copy(source, target).with_context(|| format!("could not stage {}", source.display()))?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stages_equicord_plugin_source_folder() {
        let dir = std::env::temp_dir().join(format!("r08-plugin-setup-equicord-{}", std::process::id()));
        let staged = stage(Client::Equicord, &dir).unwrap();
        assert!(staged.join("index.ts").is_file());
        assert!(staged.join("style.css").is_file());
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn stages_sunbird_plugin_for_import_from_file() {
        let dir = std::env::temp_dir().join(format!("r08-plugin-setup-{}", std::process::id()));
        let staged = stage(Client::Sunbird, &dir).unwrap();
        assert_eq!(staged.file_name().unwrap(), "r08-twin.js");
        assert!(std::fs::read_to_string(staged).unwrap().contains("@permissions gateway discord http"));
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn does_not_overwrite_a_different_staged_file() {
        let dir = std::env::temp_dir().join(format!("r08-plugin-setup-conflict-{}", std::process::id()));
        let target =
            dir.join("plugin-setup").join(format!("sunbird-{}", env!("CARGO_PKG_VERSION"))).join("r08-twin.js");
        std::fs::create_dir_all(target.parent().unwrap()).unwrap();
        std::fs::write(&target, b"user changes").unwrap();

        assert!(stage(Client::Sunbird, &dir).is_err());
        assert_eq!(std::fs::read(&target).unwrap(), b"user changes");
        std::fs::remove_dir_all(dir).unwrap();
    }
}
