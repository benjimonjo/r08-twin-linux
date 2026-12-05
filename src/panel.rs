//! The robot's Discord button panels: button names and the component ids behind them.
//!
//! The Equicord plugin keeps its own copy of these ids and refuses anything else, so the two lists must match
//! (`tests/bridge.rs` checks that).

/// (name, component id)
pub const BUTTONS: [(&str, &str); 29] = [
    ("X+", "move:x_plus"),
    ("X-", "move:x_minus"),
    ("Y+", "move:y_plus"),
    ("Y-", "move:y_minus"),
    ("Z+", "move:z_plus"),
    ("Z-", "move:z_minus"),
    ("Xa+", "angle:xa_plus"),
    ("Xa-", "angle:xa_minus"),
    ("Ya+", "angle:ya_plus"),
    ("Ya-", "angle:ya_minus"),
    ("Za+", "angle:za_plus"),
    ("Za-", "angle:za_minus"),
    ("Step+", "robot_step:plus"),
    ("Step-", "robot_step:minus"),
    ("Abort", "robot:abort"),
    ("Cam Up", "move:up"),
    ("Cam Down", "move:down"),
    ("Cam Left", "move:left"),
    ("Cam Right", "move:right"),
    ("Zoom+", "zoom:in"),
    ("Zoom-", "zoom:out"),
    ("Reset Camera", "reset_camera"),
    ("Switch Camera", "switch_camera"),
    ("Safe Abort", "robot_panel:abort"),
    ("Back Up", "robot_panel:collision_backup"),
    ("Safe J23", "robot_panel:go_to_safe_j23"),
    ("Safe J1456", "robot_panel:go_to_safe_j1456"),
    // The bot's camera step ids are swapped relative to their labels.
    ("Cam Step+", "cam_step:minus"),
    ("Cam Step-", "cam_step:plus"),
];

pub fn id_of(name: &str) -> Option<&'static str> {
    BUTTONS.iter().find(|(n, _)| *n == name).map(|(_, id)| *id)
}

pub fn name_of(id: &str) -> Option<&'static str> {
    BUTTONS.iter().find(|(_, i)| *i == id).map(|(n, _)| *n)
}

/// Does this button move the robot arm (as opposed to the camera or the step size)?
pub fn moves_robot(name: &str) -> bool {
    id_of(name).is_some_and(|id| {
        id.starts_with("angle:")
            || id.ends_with("_plus")
            || id.ends_with("_minus")
            || id == "robot_panel:collision_backup"
            || id.starts_with("robot_panel:go_to")
    })
}
