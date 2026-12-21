//! Desktop notifications, on a thread of their own so that a slow or missing service holds nothing up. The same
//! notification is not repeated within [`REPEAT_AFTER`].
//!
//! - Linux: the desktop's notification service on the session bus.
//! - macOS: Notification Center, through `osascript`.
//! - Windows: a toast, through Windows PowerShell's WinRT access.
//!
//! The texts are passed as arguments or in the environment, never as part of a script, so they cannot run anything.
use std::sync::Mutex;

/// Seconds before the same notification is shown again.
const REPEAT_AFTER: f64 = 30.0;

/// Show a notification. `urgent` ones stay until they are seen, where the desktop does that.
pub fn send(summary: &str, body: &str, urgent: bool) {
    send_with(summary, body, urgent, false);
}

/// Show an urgent notification that the app turned red, with a warning sound if `sound`, or silent.
pub fn alarm(summary: &str, body: &str, sound: bool) {
    send_with(summary, body, true, sound);
}

fn send_with(summary: &str, body: &str, urgent: bool, sound: bool) {
    // Tests must not pop real notifications at the desktop; the one that wants to does it through `show` directly.
    if cfg!(test) {
        return;
    }
    static LAST: Mutex<Vec<(String, f64)>> = Mutex::new(Vec::new());
    let now = crate::common::clock();
    {
        let mut last = LAST.lock().unwrap();
        last.retain(|(_, t)| now - t < REPEAT_AFTER);
        if last.iter().any(|(s, _)| s == summary) {
            return;
        }
        last.push((summary.to_owned(), now));
    }
    let (summary, body) = (summary.to_owned(), body.to_owned());
    let _ = std::thread::Builder::new().name("notify".into()).spawn(move || {
        if let Err(e) = show(&summary, &body, urgent, sound) {
            eprintln!("Could not show a notification: {e}");
        }
    });
}

#[cfg(target_os = "linux")]
fn show(summary: &str, body: &str, urgent: bool, sound: bool) -> Result<(), String> {
    use ashpd::zbus::{self, Variant};
    use std::collections::HashMap;
    let call = async {
        let bus = zbus::Connection::session().await?;
        let mut hints: HashMap<&str, Variant> = HashMap::new();
        hints.insert("urgency", Variant::U8(if urgent { 2 } else { 1 }));
        hints.insert("desktop-entry", Variant::from(crate::desktop::APP_ID));
        // The sound theme's warning, where the desktop plays notification sounds; none otherwise.
        if sound {
            hints.insert("sound-name", Variant::from("dialog-warning"));
        } else {
            hints.insert("suppress-sound", Variant::Bool(true));
        }
        let actions: Vec<&str> = Vec::new();
        bus.call_method(
            Some("org.freedesktop.Notifications"),
            "/org/freedesktop/Notifications",
            Some("org.freedesktop.Notifications"),
            "Notify",
            &("R08 Twin", 0u32, crate::desktop::APP_ID, summary, body, actions, hints, -1i32),
        )
        .await?;
        zbus::Result::Ok(())
    };
    pollster::block_on(call).map_err(|e| e.to_string())
}

#[cfg(target_os = "macos")]
fn show(summary: &str, body: &str, _urgent: bool, sound: bool) -> Result<(), String> {
    let script = if sound {
        "on run argv\ndisplay notification (item 2 of argv) with title \"R08 Twin\" subtitle (item 1 of argv) \
         sound name \"Basso\"\nend run"
    } else {
        "on run argv\ndisplay notification (item 2 of argv) with title \"R08 Twin\" subtitle (item 1 of argv)\nend run"
    };
    let status = std::process::Command::new("/usr/bin/osascript")
        .args(["-e", script, summary, body])
        .status()
        .map_err(|e| e.to_string())?;
    status.success().then_some(()).ok_or_else(|| format!("osascript ended with {status}"))
}

#[cfg(windows)]
fn show(summary: &str, body: &str, _urgent: bool, sound: bool) -> Result<(), String> {
    use std::os::windows::process::CommandExt;
    /// No console window flashes up.
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    // Windows PowerShell's own app id, so that the toast needs no app registered for it.
    const SCRIPT: &str = "$m = [Windows.UI.Notifications.ToastNotificationManager, Windows.UI.Notifications, \
        ContentType = WindowsRuntime]; \
        $x = $m::GetTemplateContent([Windows.UI.Notifications.ToastTemplateType]::ToastText02); \
        $t = $x.GetElementsByTagName('text'); \
        [void]$t.Item(0).AppendChild($x.CreateTextNode('R08 Twin: ' + $env:R08_NOTE_SUMMARY)); \
        [void]$t.Item(1).AppendChild($x.CreateTextNode($env:R08_NOTE_BODY)); \
        $a = $x.CreateElement('audio'); \
        if ($env:R08_NOTE_SOUND -eq '1') { $a.SetAttribute('src', 'ms-winsoundevent:Notification.Looping.Alarm') } \
        else { $a.SetAttribute('silent', 'true') }; \
        [void]$x.DocumentElement.AppendChild($a); \
        $id = '{1AC14E77-02E7-4E5D-B744-2EB1AE5198B7}\\WindowsPowerShell\\v1.0\\powershell.exe'; \
        $m::CreateToastNotifier($id).Show([Windows.UI.Notifications.ToastNotification]::new($x))";
    let status = std::process::Command::new("powershell.exe")
        .args(["-NoProfile", "-NonInteractive", "-ExecutionPolicy", "Bypass", "-Command", SCRIPT])
        .env("R08_NOTE_SUMMARY", summary)
        .env("R08_NOTE_BODY", body)
        .env("R08_NOTE_SOUND", if sound { "1" } else { "0" })
        .creation_flags(CREATE_NO_WINDOW)
        .status()
        .map_err(|e| e.to_string())?;
    status.success().then_some(()).ok_or_else(|| format!("PowerShell ended with {status}"))
}

#[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
fn show(_summary: &str, _body: &str, _urgent: bool, _sound: bool) -> Result<(), String> {
    Err("no notifications on this system".into())
}

#[cfg(test)]
mod tests {
    /// Shows a real notification: `cargo test --lib notify -- --ignored`.
    #[test]
    #[ignore]
    fn shows_a_notification() {
        super::show("test", "Notifications work.", false, true).unwrap();
    }
}
