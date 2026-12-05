# R08 Twin

Reads the Position/Angle table off the robot stream, shows a live 3D twin, works out the fewest jog-panel presses to a
target pose, and checks every move against the read-out. A small Equicord plugin connects it to the robot's button panels in Discord.

> **Warning:** it only works with the **Excessive Overkill robot stream**.

This is the tested version. New features that are still being tried out are on the
[`features` branch](https://github.com/benjimonjo/r08-twin-linux/tree/features), the work-in-progress branch; they come here
once they have been tested.

## Install

It runs on x86-64 Linux from Debian 13 and Ubuntu 24.04 on, and on Fedora, openSUSE, Arch and the like. Each
[release](https://github.com/benjimonjo/r08-twin-linux/releases/latest) has a package for your distribution:

| Distribution | Download | Install with |
|---|---|---|
| Debian, Ubuntu, Mint, Pop!_OS | `r08-twin_VERSION_amd64.deb` | `sudo apt install ./r08-twin_*.deb` |
| Fedora | `r08-twin-VERSION.x86_64.rpm` | `sudo dnf install ./r08-twin-*.rpm` |
| openSUSE | the same `.rpm` | `sudo zypper install --allow-unsigned-rpm ./r08-twin-*.rpm` |
| Arch, CachyOS, Manjaro | `r08-twin-VERSION-x86_64.pkg.tar.zst` | `sudo pacman -U ./r08-twin-*.pkg.tar.zst` |
| Anything else | `R08_Twin-VERSION-x86_64.AppImage` | `chmod +x R08_Twin-*.AppImage`, then start it |

A package installs `r08-twin` for everybody, with its menu entry, and brings PipeWire and a font with it. From version 0.1.5
on, the app tells you when a new release is out and can install it itself (see [Updates](#updates)); you can also install the
next release's package the same way. The packages are not signed and come from no distribution's repository.

The AppImage needs PipeWire, which every current desktop has, and FUSE to start by double-click; without FUSE, start it with
`--appimage-extract-and-run`. `./R08_Twin-*.AppImage --install` adds it to the menu; do that again after moving the file.

Or install it for yourself only, without root, into `~/.local/share/r08-twin-rust` with the command `r08-twin-rust`:

```bash
curl -fsSL https://github.com/benjimonjo/r08-twin-linux/releases/latest/download/install.sh | sh
```

If PipeWire or the font is missing, it installs them, which asks for your password. The app updates itself, or run the command
again to update. To remove it but
keep the settings, put `-s -- --uninstall` after `sh`; `-s -- v0.1.1` installs that version.

The Discord plugin is built separately, see `equicord-plugin/README.md`. The packages put a copy of it into
`/usr/share/r08-twin/equicord-plugin`.

### Windows and macOS

The same code builds for Windows 10/11 and macOS 11 or newer. The target you compile for chooses the platform's parts, so
there's no separate branch or switch. Each release has:

| System | Download | Install |
|---|---|---|
| Windows (x86-64) | `R08_Twin-VERSION-windows-x86_64.zip` | Unpack it anywhere and start `r08-twin.exe`; `r08-twin.exe --install` adds it to the Start menu |
| macOS (Apple silicon and Intel) | `R08_Twin-VERSION-macos.zip` | Unpack it and drag `R08 Twin.app` into Applications |

What is different there:

* **Screen capture.** "Share a window…" opens the app's own list of monitors and windows, as on X11. On macOS, allow R08
  Twin under System Settings › Privacy & Security › Screen & System Audio Recording the first time, then open it again.
  Pictures from the Discord plugin work as on Linux.
* **Settings** are in `%APPDATA%\r08-twin` on Windows and in `~/Library/Application Support/r08-twin` on macOS.
* **Updates.** The app tells you when a new release is out and links to it, but does not install it itself.
* The macOS app is signed ad hoc only, so the first start needs a right-click › Open, or an allow in Privacy & Security.

To build it yourself on either system, with SDL 3 built into the program (needs cmake and a C compiler):

```bash
cargo build --release --features bundled-sdl
```

## Try it without installing

```bash
cargo run --release -- --sim
```

`--sim` uses a pretend robot and sends nothing anywhere.

## Use it with the stream

Works on Wayland and X11 desktops. To build it you need Rust 1.95 or newer (from [rustup](https://rustup.rs) if your
distribution's is too old) and:

| Distribution | Packages |
|---|---|
| Arch, CachyOS, Manjaro | `sudo pacman -S --needed base-devel clang pipewire sdl3` |
| Fedora | `sudo dnf install gcc clang pkgconf pipewire-devel SDL3-devel` |
| Debian 13, recent Ubuntu | `sudo apt install build-essential clang pkg-config libpipewire-0.3-dev libsdl3-dev` |
| openSUSE | `sudo zypper install gcc clang pkgconf pipewire-devel SDL3-devel` |

Without an SDL 3 package (Ubuntu 24.04 and older), build SDL 3 into the program instead, which needs `cmake`
and `libudev-dev` in place of the SDL 3 package: `cargo build --release --features static-sdl`. The release packages are built
that way. To *run* the program, only the PipeWire library is needed then, and the DejaVu Sans or Liberation Sans font, which
the digit reader starts from; GStreamer is not.

### Finished builds

GitHub builds the program on Ubuntu 24.04, so that it runs on every newer distribution, and makes all the packages above
from it (`packaging/package.sh`, and `packaging/arch/PKGBUILD` for Arch). Each package is then installed and started on a
fresh Debian 13, Ubuntu 24.04 and 26.04, Fedora, openSUSE Tumbleweed and Arch (`.github/workflows/build.yml`). The
packages of every push are on the run's page under **Actions**; `sh install.sh --file PACKAGE.tar.gz` installs the tarball.

To publish a release, set the version in `Cargo.toml`, build once so that `Cargo.lock` follows, commit, and push a tag with the
same version, such as `v0.1.0`.

The picture comes from one of these:

- **Discord**, through the plugin: no screen sharing, and the stream may be covered by other windows.
- **Wayland**: the desktop's own share dialog, then PipeWire. Needs the portal that belongs to your desktop
  (`xdg-desktop-portal-kde`, `-gnome`, `-wlr`, `-hyprland`, …), which most desktops install by themselves.
- **X11**: the X server itself, without a portal. **Share a window…** lists the desktop, the monitors and the open windows. A
  window may be covered by others, but not minimised.

```bash
cargo run --release
```

`cargo run --release -- --install` adds the app and its icon to your desktop's menu. Wayland desktops need this to show the app's
icon on its window; without it they show a Wayland logo. Run it again if you move the program. It prints the three files it
writes; delete those to undo it.

1. Install the plugin: see [equicord-plugin/README.md](equicord-plugin/README.md).
2. Watch the stream in Discord, then choose it in **Setup**. Or use **Share a window…** there, which also works without the
   plugin.
3. Drag a box around the number table, and optionally around the IDLE/MOVING banner.
4. On **Move**, type a target and choose:
   - **Guide me**: the next button is outlined in Discord and you press it.
   - **Press for me**: the app presses the buttons. It stops if a press has no effect, a move goes the wrong way, the
     numbers become unreadable, Discord disconnects, or you press a jog button yourself.

While a job runs, **Pause** (Space) presses nothing more until **Resume**; a move that was already sent still finishes. Resume
plans again from where the robot is, so you may jog it by hand while paused. **Cancel** ends the job. A controller button can be
bound to "Pause / resume". When something goes wrong the job does not end but pauses with the reason in red, so that you can
check the robot and then Resume, Cancel or ABORT.

The Stream Controller role, which moving the robot needs, comes from the stream's vote. If the plugin sees that your account
does not have it, **Press for me** and the controller's **Go** do not start at once: the Progress card asks you to press again
within 10 s. The second press sends `/vote` for your own Discord account in the stream's voice channel, and the move starts as
soon as the plugin sees that you have the role. If the role has not come after 60 s, perhaps because somebody else has more
votes, the move does not start. With the role, or when the role cannot be checked, no vote is ever sent. It is off unless you
tick **Vote for myself when I lack the Stream Controller role** in the settings. Voting needs the plugin's **allowPress**
setting and works only for streams on the robot's server. It votes in the stream the app reads, or else in a stream on the
robot's server.

The same second press is asked for when somebody else in the stream's voice channel has the Stream Controller role (bots
do not count); the message names them. Then the second press only starts the move. Turn
this off with **Ask first when another Stream Controller is in the voice chat**.

The robot refuses some turns depending on where the arm is. Its banner then shows MOVING for about a second and IDLE again,
and the numbers stay the same; the app takes that as a refusal at once, without waiting for the error timeout. Without the
banner, or if a press simply had no effect, the app waits once more in case the move was only late, and then tries the same
press once more, as it may have got lost. If the turn is still refused, the app moves
the other axes first, if they still have to move, and tries the turn from there. Then it looks, with the model and the
controller's limits, for a place up to 12 in sideways and 18 in up where the arm has the most room to its joint limits
before and after the turn, away from where it was refused: it goes there, turns, and goes on to the target. Smaller steps
are not tried, as it is where the arm is that counts. Each refusal is logged with where it was and the model's joint
angles, to compare with the controller's limits. Only when the turn is refused in three such places, or turns are refused
six times in one job, does the job stop. In **Guide me** you are first asked to press the button
again, in case the click was missed. Refused moves of X, Y or Z still stop the job.

The window has the app's own title bar instead of the desktop's: **ABORT** is always at the top right, next to the cog for
the settings and the buttons to minimise, maximise and close. Drag the bar to move the window, double-click it to maximise,
and drag an edge to resize. The settings open in a window of their own.

Next to the name, the bar says what the robot and the app are doing, and the whole bar takes its colour. It shows the
most pressing of these: a move that needs attention (red); the robot's panel in some other state than IDLE or MOVING
(red); a paused move (amber); a move going on, with the route and which press of how many (yellow); a vote or a second
press of Go (amber); the robot moving without a move of the app's (yellow); a route waiting for its next move (green);
the robot idle (green); the read-out lost (red); nothing read yet (grey). Hover to see all that apply, in that order.
Without the banner marked, moving is told from the numbers changing. The desktop's window title says the same, so it
shows in the taskbar. **Colour the window bar** in the settings turns the colour off, leaving the dot and the words.

To switch between Discord accounts, e.g. your main and an alt, give each account's R08Twin plugin its own port (42808 and
42809, say) and type the port of the one you want under **Discord plugin** in the settings, then press Enter or **Use**. The app
lets the other plugin go and waits on the new port; the settings show which account is connected. If both accounts run in
the same Discord, they share the plugin's settings: put the alt in **accountPorts** instead, e.g. `myalt: 42809`.

The step size is read from the panel's text before every press, so a change made by somebody else is followed. A step press
counts once the text shows it. If the panel is slow and that takes more than 3.5 s, the job stops with an error, unless
**Ignore step size errors** is ticked in the settings: then it goes on as if the press worked, and if it did not, the next move
has the wrong size and the job plans again from it. That move may be bigger than planned, so only tick it while the panel is
slow.

The app measures how late the stream is: the time from a press to the first sign of movement, for every press on a robot at
rest. From the slowest of the last six it works out how long to wait before it decides that a press had no effect. Until the first
measurement it waits 10 s. **Error timeout** in the settings shows both; choose **Manual** there to set the time yourself, from 1 to
60 s. It also applies to a press that is already being waited for. Measuring needs the
plugin, because the app has to know when a button was pressed.

The app works out the joint angles along every planned press and compares them with the robot's limits. If the usual order of the
presses brings a joint within 5° of a limit, it looks for another order; if there is none, or the arm does not reach that far, the
move does not start and the Move tab says which press is the problem. Moves away from a limit are always allowed. Within 15° you get
a warning, also while somebody else moves the robot. Both distances are in the settings. This covers **Guide me**, **Press for me** and the
controller's **Go**, but not single presses on the panel or with the controller. The angles are estimates from the model, and the
real robot may stop for other reasons. The limits are the robot controller's own: J1 ±50°, J2 −60° to 75°, J3 −70° to 85°
(against the upper arm) and J5 ±120°; J4 and J6 turn without end. The controller also keeps the spike's tip in a box, X 31.5
to 102.4 in, Y −59.1 to 59.1 in and Z −31.5 to 98.4 in, and a move that would leave it does not start either. The spike's tip
is the controller's tool: 0.38 m out from the flange and 0.025 m to the side.

Moving the robot needs the **Stream Controller** role on its Discord server. The plugin checks this all the time; without the
role, "Guide me", the panel buttons and a running job stop; "Press for me" and the controller's Go can only vote for it, as
described above. Without the plugin
the app cannot check, and cannot press anything either.

If the numbers cannot be read for a moment, the job pauses without pressing anything and goes on when they are back. **Press for
me** gives up after 30 s. Turns use no steps below 2° (0.5° if the angle tolerance is under 1°), as the stream shows whole degrees.

**ABORT** (Esc while a job runs) stops the job and presses Abort on the panel. If that could not be sent, the Log tab says so in red. It goes
through Discord, so do not treat it as a safety device.

Without the plugin, "Guide me" still works: confirm each press with **I pressed it** and set the panel step size by hand.

**By joints**, under **Go to pose**, takes the target as joint angles instead, J1 to J6 within the joint limits, starting
from the model's joints now (**From the model now** goes back to them). The tool pose they give is worked out and filled
in as the target, and the robot goes there as to any target, with its X–Za buttons: it moves its tip, not its joints.
So a line under them says where the tip would be, and when the model, from where the arm is, would get there with other
joints (where several ways of holding the arm reach the same pose), or when the tip would be outside the box the
controller keeps it in.

With **By joints** on (or **Joints** above the 3D view), each joint of the typed arm has a ring round it in the 3D view, with its angle: drag a ring
round to turn that joint, half a degree at a time, within its limits. A ring seen edge on turns as the mouse goes
across. **Drag tip**, above the 3D view, puts a handle on the target's tip: drag it across
the floor, or with Shift held, up and down. The target fields follow as you drag, and the move starts as usual. The
handles do nothing while a move runs.

## Waypoints and routes

**Save current pose** under **Waypoints** keeps the robot's pose under a name; **Load** fills it in as the target.

A route goes through waypoints in order. Type a name under **Route** and press **Make**, then add stops with the **+** next
to each waypoint; **▲** moves a stop earlier and **×** removes it. Every leg is checked against the joint limits as Go
would check it, the first one from where the robot is now: a green dot is clear, amber comes close to a limit or could not be
checked, and red is too close, which keeps the route from starting. Hover over a dot for the reason.

**Start route** fills in the first stop as the target. You start each move yourself with **Guide me** or **Press for me**, and
it is checked again then. When a move reaches its target, the next stop is filled in; a move that stops or is cancelled stays
at its stop, to try again or **Skip this stop**. **End the route** stops following it. A route names its waypoints, so a
waypoint that is deleted has to be removed from the route too.

**Export…** saves all waypoints, routes and mapped objects in one file. **Import…**, or dropping such a file on the window
while the Move tab is open, reads one. If it has routes, choose which one (when there are several) and where it goes:
**Add its stops to** the route chosen next to **Route**, after the stops it has, or **Make a new route** under the name
you type. The file's waypoints and objects that are not here yet are added as well. Nothing is replaced: something whose
name is taken gets a number, and the route's stops follow it.

## Updates

The app asks GitHub for the latest release when it starts and every 6 hours. When there is a newer one, the window bar says
so; the **Updates** card at the bottom of the settings has the **Update** button, a link to what is new, and **Check now**. It
updates the way it was installed:

| Installed as | Update |
|---|---|
| AppImage | the new AppImage replaces the file |
| `install.sh`, for one user | the new version replaces `~/.local/share/r08-twin-rust` |
| `.deb`, `.rpm` or the Arch package | the new package is installed with apt, dnf, zypper or pacman, which asks for your password |
| built from source | pull and build again |

Every download is checked against the release's `SHA256SUMS` first; a damaged one changes nothing. The new version runs from
the next start, or press **Restart now** (not while a move runs). **Update automatically** downloads and installs new
releases without asking, but never restarts the app; a package still waits for your password. It is off until you turn it
on. Untick **Look for new versions** to keep the app from contacting GitHub at all.

## When something does not work

**Copy diagnostics**, on the Log tab and in the settings' **Updates** card, copies a report to paste into a message: the
version and how it was installed, the system, the plugin's connection, role and vote, the picture and the reading, the
controller and the latest log lines. It names your Discord account but has no tokens or settings files.

If the app is opened while it is already open, of any version, only a small window opens to say so: only one copy can
reach the Discord plugin (the other gets "port 42809 is not available"), and both would save over each other's
settings. **Close** leaves the open copy alone; **Open anyway** opens a second copy all the same.

## Stream tab

Shows what the plugin knows about the streams on the robot's server (who, where, channel status, viewers, picture size), the
control panel's text, and chat from the robot's channel and the streams' channels. If a message names a position, such as
`X 62.5 Y -10 Z -20`, a button puts it into the target fields. Chat never moves the robot, and it is not saved.

## Local AI

**Ask local AI for a pose** on the Move tab uses [Ollama](https://ollama.com), which is optional. If it is not running, the app
starts it when you press **Suggest**, and stops it again when you close the app. An Ollama that was already running is left
alone. The model and address are in the settings; get a model with `ollama pull qwen2.5:7b-instruct`.

The AI gets your question, the current pose and everything on the Map tab, so "5 inches above Plate 1" works. With **Show it the
camera** it also gets one picture of the robot stream. That needs a model that can see, such as `ollama pull qwen3.5:4b`. If the
model in the settings cannot, the smallest installed one that can answers instead, and the Log tab says so. The picture goes to the AI
address in the settings, which is your own computer unless you change it.

It only fills in the target fields. The app does the sums, and lifts a target that is below the top of a mapped object. It also
checks the target the way Go does: if the arm cannot reach it, or would come too close to a joint limit on the way, the model
is told why and asked again, up to twice. If its answer is still beyond the limits, the app takes the farthest pose towards it
that is within them, and says so under the suggestion. The model
can still be wrong, above all about things that are only in the picture, as the camera is not calibrated. Check the numbers and the
3D view before you start.

## Game controller

Open the **Controller** tab and turn on **Use controller**. The picture matches your controller (DualSense, DualShock 4,
Xbox, Switch Pro) and lights up what you press; click the box next to an input to choose what it does. **Automatic**
follows the controller you are using.

- **Moves the target only** (default): the sticks move the target pose in the window. Press the right stick to start the move.
- **Presses the panel**: the sticks move the robot, one panel press at a time while you hold them, at most one every
  1.1 s. If several directions are held, the strongest one counts. Nothing is queued: let go and no more presses are sent,
  but a press that was already sent still finishes unless you abort.

By default the left stick moves X and Y, and the right stick moves Z (↕) and turns Za (↔). The shape buttons (A, B, X and Y on
other controllers) turn Xa and Ya. L1 makes the sticks move the 3D view and R1 makes them turn the tool. The triggers zoom, D-pad up/down changes
the step size, D-pad left/right turns Za, and Options/Menu is ABORT.

Create/View/− clears the target, and pressing the right stick (R3) starts the move to it, as **Press for me** does. It starts
only while no stick or button is moving anything, the robot stands still and the app's window is not hidden; the Move tab says
why if it does not start. Both are called **Clear** and **Go** in the list, so you can put them on other buttons.

After changing between these, or after a press was refused, return the stick to the middle
before it jogs again. The controller also works while Discord has the focus.

The **Bindings** row keeps different sets of bindings. Type a name and press **Save**; the list switches between the saved sets
and **Default**. **Export…** writes the current bindings to a file that others can **Import…**. An import is added to the list and
used at once, and never replaces a saved set. **Undo** takes back the last switch, save, delete or import. A set holds what the
buttons and sticks do, not the threshold or the other settings. The file dialog comes from the desktop's portal. Without one,
exports go to `~/.config/r08-twin/bindings/`, and a file can be dropped onto the Controller tab where the desktop supports that.

Touchpad and Mute need SDL's direct access to the controller, which needs the udev rules that come with Steam
(`steam-devices` or `game-devices-udev`).

## Settings

**Back up…** under **Backup** in the settings saves everything in one `.zip` file: the settings, waypoints, routes, mapped
objects, controller bindings and learned digits. Take it to another computer, or keep it before trying something. **Restore…**
opens such a file, says when it was made, and after **Restore and restart** replaces all of that and restarts the app (not
while a move runs). What was there before is kept as a backup in `~/.config/r08-twin/backups`, so a restore can be undone the
same way. The screen-share permission belongs to the desktop, so it is neither backed up nor replaced.

Settings are in `~/.config/r08-twin/`. Regions
are pixels of the shared picture, so mark them again if you share something else than before. A stream read through Discord
has its own regions, which stay valid when Discord changes the quality.

## Code

| File | Job |
|---|---|
| `kinematics.rs` | Forward and inverse kinematics |
| `planner.rs` | Fewest presses to a target, large steps and the furthest axis first |
| `imgproc.rs`, `digits.rs` | Digit reader |
| `reader.rs` | Frames to an accepted pose: cell confirmation and speed gate |
| `limits.rs` | Joint limits: warnings, and plans that stay away from them |
| `latency.rs` | Measures the stream's delay, and how long to wait because of it |
| `guide.rs` | Carries out a plan and verifies it. No I/O |
| `panel.rs`, `bridge.rs` | Panel buttons, and the local socket for the plugin |
| `chat.rs` | Chat from Discord, and positions named in it |
| `core.rs` | Background threads that tie these together |
| `capture.rs`, `x11.rs` | Screen share through the portal and PipeWire, or from the X server |
| `cloth.rs` | The tarp over the turntable, as a cloth simulation that sleeps while the arm stands still |
| `model.rs`, `render.rs`, `app.rs` | 3D geometry, OpenGL drawing, window |
| `bindings.rs` | Saved sets of controller bindings, and their files |
| `gamepad.rs`, `pad_view.rs` | Game controller, and the page with its picture |
| `desktop.rs` | The app's icon and menu entry |
| `sequence.rs` | Routes run stop by stop |
| `backup.rs` | Backups of all settings and learned digits, and restoring them |
| `routes.rs`, `files.rs` | Routes through waypoints, and the files that carry waypoints, routes, objects and bindings |
| `update.rs` | Finds, downloads, checks and installs new releases |
| `diagnostics.rs` | The report that **Copy diagnostics** copies |
| `sim.rs` | Pretend robot for `--sim` and tests |

```bash
cargo test
cargo test --lib -- --ignored   # live capture; needs PipeWire, an X server and gst-launch-1.0
```

```bash
node --test equicord-plugin/test/
```

`tests/golden.rs` compares kinematics and digit reading with numbers from the original Python app, kept in
`tests/fixtures`. The app is on the `python-original` branch; the script that made the numbers, `rust/tests/gen_golden.py`,
went with it and is in the history before the Python code was removed.

The decals and covers on the model are the meshes in `assets/robot`, traced and estimated from photos of the robot. If the
covers change, edit `assets/robot/make.py` and run `python3 assets/robot/make.py` (needs
numpy, scipy and opencv-python), then build again. The tarp is simulated in `src/cloth.rs`, where its size and stiffness are; after
changing them, run `cargo test --release drop_the_sheet -- --ignored` to drape it anew.

## License

R08 Twin is free software under the [GNU General Public License, version 3 or later](LICENSE): you may use, change and
share it, and versions you share must stay under the same license. The controller pictures in `assets/controllers` are
under the [MIT license](assets/controllers/LICENSE) of their author. The robot model in `robot_files` and
`Fanuc-R-2000iA-200F.robot` comes from its own source and keeps its own terms.
