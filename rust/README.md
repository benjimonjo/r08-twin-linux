# R08 Twin (Rust)

A Rust reimplementation inspired by the Python app in this repository. It reads the Position/Angle table off the robot
stream, shows a live 3D twin, works out the fewest jog-panel presses to a target pose, and checks every move against
the read-out. A small Equicord plugin connects it to the robot's button panels in Discord.

## Try it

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

Debian 12 has no SDL 3 package. To *run* the finished program, only the PipeWire and SDL 3 libraries are needed; GStreamer is not.

The picture comes from one of these:

- **Discord**, through the plugin: no screen sharing, and the stream may be covered by other windows.
- **Wayland**: the desktop's own share dialog, then PipeWire. Needs the portal that belongs to your desktop
  (`xdg-desktop-portal-kde`, `-gnome`, `-wlr`, `-hyprland`, …), which most desktops install by themselves.
- **X11**: the X server itself, without a portal. **Share a window…** lists the desktop, the monitors and the open windows. A
  window may be covered by others, but not minimised.

```bash
cargo run --release
```

1. Install the plugin: see [equicord-plugin/README.md](equicord-plugin/README.md).
2. Watch the stream in Discord, then choose it in **Setup**. Or use **Share a window…** there, which also works without the
   plugin.
3. Drag a box around the number table, and optionally around the IDLE/MOVING banner.
4. On **Move**, type a target and choose:
   - **Guide me**: the next button is outlined in Discord and you press it.
   - **Press for me**: the app presses the buttons. It stops if a press has no effect, a move goes the wrong way, the
     numbers become unreadable, Discord disconnects, or you press a jog button yourself.

**ABORT** stops the job and presses Abort on the panel. If that could not be sent, the Log tab says so in red. It goes
through Discord, so do not treat it as a safety device.

Without the plugin, "Guide me" still works: confirm each press with **I pressed it** and set the panel step size by hand.

## Stream tab

Shows what the plugin knows about the streams on the robot's server (who, where, channel status, viewers, picture size), the
control panel's text, and chat from the robot's channel and the streams' channels. If a message names a position, such as
`X 62.5 Y -10 Z -20`, a button puts it into the target fields. Chat never moves the robot, and it is not saved.

## Game controller

Open the **Controller** tab and turn on **Use controller**. The picture matches your controller (DualSense, DualShock 4,
Xbox, Switch Pro) and lights up what you press; click the box next to an input to choose what it does. **Automatic**
follows the controller you are using.

- **Moves the target only** (default): the sticks move the target pose in the window. Start the move yourself.
- **Presses the panel**: the sticks move the robot, one panel press at a time while you hold them, at most one every
  1.1 s. If several directions are held, the strongest one counts. Nothing is queued: let go and no more presses are sent,
  but a press that was already sent still finishes unless you abort.

By default L1 makes the sticks move the 3D view and R1 makes them turn the tool. The triggers zoom, D-pad up/down changes
the step size and Options/Menu is ABORT. After changing between these, or after a press was refused, return the stick to the middle
before it jogs again. The controller also works while Discord has the focus.

Touchpad and Mute need SDL's direct access to the controller, which needs the udev rules that come with Steam
(`steam-devices` or `game-devices-udev`).

## Settings

Settings are in `~/.config/r08-twin/`. If you first start the app from this folder or the repository root, it takes over
waypoints, objects, regions, settings and learned digits from the Python app. The Python files are only read. Regions
are pixels of the shared picture, so mark them again if you share something else than before. A stream read through Discord
has its own regions, which stay valid when Discord changes the quality.

## Code

| File | Job |
|---|---|
| `kinematics.rs` | Forward and inverse kinematics |
| `planner.rs` | Fewest presses to a target |
| `imgproc.rs`, `digits.rs` | Digit reader |
| `reader.rs` | Frames to an accepted pose: cell confirmation and speed gate |
| `guide.rs` | Carries out a plan and verifies it. No I/O |
| `panel.rs`, `bridge.rs` | Panel buttons, and the local socket for the plugin |
| `chat.rs` | Chat from Discord, and positions named in it |
| `core.rs` | Background threads that tie these together |
| `capture.rs`, `x11.rs` | Screen share through the portal and PipeWire, or from the X server |
| `model.rs`, `render.rs`, `app.rs` | 3D geometry, OpenGL drawing, window |
| `gamepad.rs`, `pad_view.rs` | Game controller, and the page with its picture |
| `sim.rs` | Pretend robot for `--sim` and tests |

```bash
cargo test
cargo test --lib -- --ignored   # live capture; needs PipeWire, an X server and gst-launch-1.0
```

```bash
node --test equicord-plugin/test/
```

`tests/golden.rs` compares kinematics, planning and digit reading with the Python code. Regenerate its data with
`python3 rust/tests/gen_golden.py` from the repository root.

## Not carried over

The Python app's controller mapping (its button numbers differ per controller), camera calibration and overlays, the splat view, the CPU renderer, pointer automation, the
Playwright browser, Tesseract (the step size comes from the panel text instead), and the self-updater.
