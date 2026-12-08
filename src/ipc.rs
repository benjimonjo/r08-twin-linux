//! Local sockets between copies of the app, and from the MCP server to the open app. Windows has Unix sockets too,
//! but Rust's standard library only offers them on Unix.
#[cfg(unix)]
pub use std::os::unix::net::{UnixListener, UnixStream};
#[cfg(windows)]
pub use uds_windows::{UnixListener, UnixStream};

/// Only this user may connect. On Windows the socket lies in the user's own folder, which others cannot open.
pub fn owner_only(path: &std::path::Path) -> std::io::Result<()> {
    #[cfg(unix)]
    std::fs::set_permissions(path, std::os::unix::fs::PermissionsExt::from_mode(0o600))?;
    #[cfg(not(unix))]
    let _ = path;
    Ok(())
}
