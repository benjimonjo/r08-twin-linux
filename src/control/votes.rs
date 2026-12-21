//! Which streams are on the robot's Discord server, where Go may vote for the Stream Controller role.

/// The robot's Discord server. The plugin votes nowhere else.
pub const ROBOT_GUILD: &str = "990738288765698169";

/// Does this stream key, e.g. `guild:1:2:3`, belong to the robot's server?
pub fn on_robot_server(key: &str) -> bool {
    key.strip_prefix("guild:").and_then(|k| k.split(':').next()) == Some(ROBOT_GUILD)
}

#[cfg(test)]
mod tests {
    #[test]
    fn only_the_robot_servers_streams() {
        assert!(super::on_robot_server("guild:990738288765698169:1:2"));
        assert!(!super::on_robot_server("guild:1:990738288765698169:2") && !super::on_robot_server("call:1:2"));
    }
}
