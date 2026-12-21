# R08 Twin

Reads the Position/Angle table off the robot stream, shows a live 3D twin, works out the fewest jog-panel presses to a
target pose, and checks every move against the read-out. A small Equicord plugin connects it to the robot's button panels in Discord, or a Sunbird plugin in Discord Phoenix.

> **Warning:** it only works with the **Excessive Overkill robot stream**.

> **Experimental:** this is the `features` branch, the work-in-progress branch. It has features that are not tested yet
> and may change or not work: picking up items with the spike, routes through waypoints, export and import of waypoints and objects, warnings about numbers
> the reader is unsure of, copy diagnostics, backup and restore, and copy and paste. Do not rely on it to move the robot. The
> tested version is on [`main`](https://github.com/benjimonjo/r08-twin-linux) and in the
> [releases](https://github.com/benjimonjo/r08-twin-linux/releases); features move there once they have been tested.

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
`/usr/share/r08-twin/equicord-plugin`. For Discord Phoenix with Sunbird, install `sunbird-plugin/r08-twin.js` instead,
see `sunbird-plugin/README.md`.

On first start, a setup wizard asks which client you use, prepares the plugin files in R08 Twin's settings folder, and
guides you through the client-specific install. It does not build or change an Equicord checkout; Equicord still needs
you to build and, if needed, inject it. Sunbird still asks you to import the file and approve its permissions. The
wizard also offers camera AI detection, role voting, appearance and stream-source choices; you can change the settings
later. Reopen the guide any time from Setup → Discord plugin → Plugin setup guide.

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

1. Install the plugin: see [equicord-plugin/README.md](equicord-plugin/README.md), or for Discord Phoenix,
   [sunbird-plugin/README.md](sunbird-plugin/README.md). In Phoenix the stream's picture comes through the
   optional capture plugin (native code, Linux) where Phoenix keeps the video readable; otherwise use **Share a window…**.
2. Watch the stream in Discord, then choose it in **Setup**. Or use **Share a window…** there, which also works without the
   plugin.
3. Drag a box around the number table, and optionally around the status banner (IDLE, MOVING, locked or power off).
4. On **Move**, type a target and choose:
   - **Guide me**: the next button is outlined in Discord and you press it.
   - **Press for me**: the app presses the buttons. It stops if a press has no effect, a move goes the wrong way, the
     numbers become unreadable, Discord disconnects, or you press a jog button yourself.

The robot moves several axes at once, so **Press for me** does not wait to see each press of its first plan on the stream. It
sends them as fast as the bot takes presses, and a press on an axis only once the robot should be done with the last one on that
axis. How long that is comes from the robot controller's limits (`r08 limits.txt`): the joints the press turns, each at its
top speed and acceleration (J1 3.6°/s, J2 2.8°/s, J3 3°/s, J4 and J5 13.75°/s, J6 15.5°/s), and the tool at 0.3 m/s and
15°/s. The slowest of these is the time. The Log gives the time the robot should be moving for the
whole plan. Once the stream has caught up, the pose is checked, and whatever is left is put right one checked press at a time.
Near a joint limit, and with **Press ahead** turned off in the settings, every press is checked before the next.

The bot leaves out a press that comes too soon after the last one. The app keeps presses at least **Least time between
presses** apart, 1.1 s unless measured. **Measure**, next to it on the Setup tab, finds the real time from what the robot does:
it presses X+, then Y+ a set time later, waits for the stream to show both, and takes the robot back with X− and Y−. Each try
has less time between the two presses (3 s down to 0.3 s), until the bot leaves the second one out. The shortest time that
worked becomes the setting. It sets the panel's step size to 1 in first (0.25 in if it is that or smaller) and back to what
it was at the end, needs room for one step in +X and +Y, and stops if you press a panel button or ABORT. The Discord plugin only refuses presses less than 0.25 s apart, so update it to measure
below 1 s.

Xa, Ya and Za only give the tool's direction together: turning one on the panel changes the read-out of the others too. The
panel turns the tool about the world's X, Y and Z axes, not about its own, so with Za near ±180° Xa+ makes the read-out's Xa go
down. The app plans turns that way, and works out where the turns of a plan end, since turns about different axes add up
differently in another order. So
when a target gives some of the angles, the ones left empty are filled in with what they are when the move starts, and stay
that. The read-out keeps Ya between −90° and +90°, so a target beyond that, such as Ya −96°, is written the way the read-out
will show the same direction (Xa and Za half a turn round, Ya −84°).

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

When the plugin explicitly reports that your account lacks the role, the window bar turns yellow and offers **Vote for me**.
That button sends `/vote` without starting a robot move. It also requires the plugin's **allowPress** setting and a
voice channel on the robot's server.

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
are not tried, as it is where the arm is that counts. A turn refused with 2° or less still to go (or twice the angle tolerance, if that is
more) is left as it is instead: the move ends there and the Log says how far off. Each refusal is logged with where it was and the model's joint
angles, to compare with the controller's limits. Only when the turn is refused in three such places, or turns are refused
six times in one job, does the job stop. In **Guide me** you are first asked to press the button
again, in case the click was missed. Refused moves of X, Y or Z still stop the job.

The window has the app's own title bar instead of the desktop's: **ABORT** is always at the top right, next to the cog for
the settings and the buttons to minimise, maximise and close. Drag the bar to move the window, double-click it to maximise,
and drag an edge to resize. The settings open in a window of their own.

Next to the name, the bar says what the robot and the app are doing, and the whole bar takes its colour. It shows the
most pressing of these (and, for anything that takes a while, a progress bar: calibrating a camera and working it out, a
picture or click tour, a route, a pick-up, the presses of a move, measuring the time between presses): a move that needs
attention (red); the robot locked (blue), powered off (red) or in some other state than IDLE or MOVING (red), as the
panel's banner shows; a paused move (amber); a move going on, with the route or tour and which press of how many (yellow); a vote or a second press of Go (amber); calibrating a
camera, taking the tour's pictures or making a camera better (yellow); the robot moving without a move of the app's
(yellow); a route waiting for its next move (green); the robot idle (green); the read-out lost (red); nothing read yet
(grey). Hover to see all that apply, in that order. Without the banner marked, moving is told from the numbers changing.
The desktop's window title says the same, so it shows in the taskbar. **Colour the window bar** in the settings turns
the colour off, leaving the dot and the words.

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

While the panel's banner shows the robot locked (blue) or powered off (red), no move starts, the panel's buttons that move the
robot are off, and a running job stops. ABORT and the camera's buttons still work. This needs the banner marked in **Setup**.

If the numbers cannot be read for a moment, the job pauses without pressing anything and goes on when they are back. **Press for
me** gives up after 30 s. Turns use no steps below 2° (0.5° if the angle tolerance is under 1°), as the stream shows whole degrees.

**ABORT** (Esc while a job runs) stops the job and presses Abort on the panel. If that could not be sent, the Log tab says so in red. It goes
through Discord, so do not treat it as a safety device.

Without the plugin, "Guide me" still works: confirm each press with **I pressed it** and set the panel step size by hand.

A number in the pose panel turns amber when the reader is not sure of it: nothing could be read, or the readings keep changing
without settling for more than 1.5 s. Hover over it to see what the stream reads. If one stays amber, teach the digits in
**Setup**. A reading that jumps further than the robot could have moved is ignored until it has been seen three times in a row;
a line under the numbers says when that happens.

When the numbers are lost, the Log, the window bar and the notification say why: no new picture of the stream for a
while (Discord sent none), a number that cannot be read in the picture, or numbers held back as jumps.

**By joints**, under **Go to pose**, takes the target as joint angles instead, J1 to J6 within the joint limits, starting
from the model's joints now (**From the model now** goes back to them). The tool pose they give is worked out and filled
in as the target, and the robot goes there as to any target, with its X–Za buttons: it moves its tip, not its joints.
So a line under them says where the tip would be, and when the model, from where the arm is, would get there with other
joints (where several ways of holding the arm reach the same pose), or when the tip would be outside the box the
controller keeps it in.

With **By joints** on (or **Joints** above the 3D view), each joint of the typed arm has a ring round it in the 3D view, with its angle: drag a ring
round to turn that joint, half a degree at a time, within its limits. A ring seen edge on turns as the mouse goes
across. **Drag tip**, above the 3D view (on the camera's picture too), puts a handle on the target's tip: drag it across
the floor, or with Shift held, up and down. The target fields follow as you drag, and the move starts as usual. The
handles do nothing while a move runs; a small box in the corner says how to use them.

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

**Preview** plays the chosen route on the twin first, as a blue arm, press by press as it would be pressed from where the
robot is now: **Play** or **Pause**, drag the slider to any moment, and play it 1 to 64 times as fast. It says about how
long the route takes at the robot controller's speeds (without the stream's delay or votes), and lists what to look out
for on the way, each with its moment: a leg too close to a joint limit, a pose the model cannot follow, and places near
where the robot refused a press before (from `refusals.txt`).

**Undo** and **Redo** next to the route, or **Ctrl Z** and **Ctrl Shift Z** (or **Ctrl Y**), take back changes to the
waypoints, routes, mapped objects and items: typing a name or dragging something is one step. Not while a route or move runs.

**Reach**, above the 3D view, draws where the robot can reach as a wireframe. Green is where the spike's tip can go
pointing straight down within the joint limits: its outline every 10° round J1, from one limit to the other, joined by
circles round J1. Orange is the box the robot's controller keeps the tip in. The tip can go where it is inside both. It
is off at first, and is worked out the first time it is shown.

The route picked under **Route** is drawn in the 3D view, and on the picture with **On camera**: a numbered dot at the
spike's tip for each stop, joined by the path the planner would take between them, one axis at a time as it presses, in
the target arm's colour (green, or amber when the model cannot reach the target). While a route, a picture tour or a
pick-up runs, its own stops are drawn, with a ring round the one it is going to. The move to the target is drawn the same
way, from a small ring where it starts: from the robot to the target fields, or, while a move runs, its plan from where
the robot was when it was made. The paths are worked out away from the window, so a new one shows a moment later.

**Export…** saves all waypoints, routes, mapped objects and items in one file. **Import…**, or dropping such a file on
the window while the Move tab is open, reads one. If it has routes, choose which one (when there are several) and where
it goes: **Add its stops to** the route chosen next to **Route**, after the stops it has, or **Make a new route** under
the name you type. The file's waypoints, objects and items that are not here yet are added as well. Nothing is replaced:
something whose name is taken gets a number, and the route's stops follow it.

## Items for the spike

The robot carries things on its spike: wedged into them, or through the hole drilled through a log's centre. Logs may lie
on their sides or at odd angles, so an item is taught where it lies, on the **Map** tab under **Items for the spike**. Type a
name and how far the spike goes in to carry it, then either:

- **Hole:** put the spike's tip at the centre of the hole on one side and press **Touch one end**, then on the other side and
  press **Touch the other end**, then **Save**. Only the tip's position counts, so the spike may be at any angle while you do
  this. A through-hole can then be entered from either end.
- **With the spike in it:** jog the spike into the item and press **Save** next to "Or with the spike in it". That pose
  keeps the angle you found.

Items show in the 3D view as a thick line along the hole (or the spike in the item), with a circle where the spike can enter.

**Pick up** first works out how to come in. It tries both ends of a hole and turns of the spike about itself every 15°, and
takes the one that the arm reaches with its joints furthest from their limits, without the wrist turning over during the
push; an angle taught with the spike is kept unless it comes within the warning distance of a limit. Then it fills in the
moves one at a time, on the Move tab:

1. above the item, by **Come from and lift** (6 in),
2. in line with the hole, **Start the push** (3 in) short of it,
3. the spike in, along the hole,
4. lifted by the same 6 in, with the item on the spike.

The angle changes on the way to the first move, high above the item; after that it stays. You start each of these moves
with **Guide me** or **Press for me**, and each is checked against the joint limits as usual. If the hole runs straight along
X, Y or Z, the push is one move; if it is tilted, the push goes in 0.4 in steps along it, and after the first one the rest
follow by themselves, the same way. A move that does not reach its target stays at its step, to try again or **Skip this
step**; **End** stops following the pick-up. If neither end can be reached at any turn of the spike, the Log says so. Nothing
checks for collisions with other things yet, and an item that has moved has to be taught again.

## Cameras

The app can work out where each of the stream's cameras is, and then draw the twin on the picture: dots on the arm's
surface, its joints as a blue line, the panel's X, Y and Z at the spike's tip, and taught items. It shows how well the
model and the tool fit the real robot.

On the **Setup** tab, with the picture shared and the arm somewhere the camera sees it well, press **Calibrate camera**
under **4. Cameras**, and leave the camera still until it is done. Do this once for each camera. It goes by itself:

1. It makes an entry for the camera on the stream if there is none yet, linked to the panel's camera number. Then it presses
   **Reset Camera**, **Cam Left**, **Cam Up** and **Reset Camera** again, waiting after each for the view to settle, and
   calibrates in that view: cameras 1 and 2 at the zoom the reset gives them, 1× and 4×, any other at the zoom set for it.
   If the view is not the one it had before, the old fit and the points clicked in the old view are dropped.
2. It moves the arm by itself, pressing for you, to up to 14 poses swung round the base to 42° each side (as far as
   J1's limits allow with room to spare) and in and out of where it is now, never lower, so the camera is worked out
   over the whole of where the arm goes. Only the joint limits are checked, not other things in the cell, so start it
   where the arm has room all round.
3. At each pose it waits for the arm to stand still and keeps where the robot's yellow paint is in the picture.
4. From at least 6 such pictures it works the camera out. Only yellow that moves between the pictures counts at first:
   yellow that stays put, such as a lit sign, the robot's base or a machine, and lone dots of twinkling lights, are left
   out, and so are the parts of the model's arm that hardly move. Where that yellow is in each picture gives first
   guesses, as do cameras all around, judged by the pictures; the best are moved until the model's arm lands on the
   moving yellow, and covers it, in all the pictures. Last, all the yellow is used to settle it, when that clearly fits
   better. Then the points of the model's arm that land off the yellow in most pictures, such as parts the real robot
   has covered or painted black, are left out and the camera is fitted again, when that brings the rest nearer the
   yellow. When the J6 tool plate's bolts are visible, their known flange positions are also found in the full-resolution
   pictures and used as camera landmarks. If the camera was worked out before, the better of the old and the new is
   kept. This takes a minute or two; the window bar shows how far along it is.
5. Cameras 1 and 2, zoomed as they usually are, are then aimed by the steel plate the robot stands on, which is surer
   than the arm alone; see below.

**The plate.** The stream's cameras stand still and only turn, and the plate never moves. Where they are was surveyed once:
Camera 1 from six calibrations, Camera 2 from one, and both from where the tool's tip is seen in them. So three edges of the
plate in the picture give the one thing left: which way the camera looks. Camera 1 goes by the edge behind the robot and
both sides, Camera 2 by the side nearest it, the edge behind the robot and the one in front.
The camera from the arm only says where to start, so nothing has to be clicked. The answer is taken when the plate's edges
are within 0.5 px (0.95 px for Camera 2, which sees them from 22 m away with gravel over them), and the outline of the upper
arm and the wrist within 2.6 px, of where they should be (of a picture 360 high). The second check matters: a camera that
was moved or zoomed can still be turned to fit the plate. If either fails, the Log and a notification say so, and the camera
from the arm is used, which can be off by much more. A camera aimed by the plate is not changed by later pictures of the arm.

On those calibrations Camera 1 draws the tool's tip within about 3.5 px of the real one, and Camera 2 within about 5 px (1.3 px in most
pictures), where the arm alone left it 10 px off or more. Of 40 tries with Camera 1's place 10 or 30 cm off or its zoom 3 or 10 % off, 38 were refused; the two taken were 10 cm off.
Camera 2 was tried on only one good calibration, looking one way, and is too far away to tell: places 30 cm off and a zoom 3 % off were taken, and only a zoom 10 % off was refused.

After a calibration of Camera 1, when three or more are saved, the app surveys the plate and the camera's place again from
them, which takes a few minutes. It is only taken when the plate and the arm agree in all of them. It uses the plate and the
arm's outline, not the tool's tip, and moved the arm's end by up to 3 px in tests. The × under the camera goes back to the
app's own survey. Camera 2 always goes by the app's own: from that far away a new one can be a metre off with nothing showing it.

The 3D view shows the plate right under the robot's base, which is bolted to it: 2.64 m wide and 1.94 m deep, with its edges
where both cameras' pictures together have them. That is within 2 pixels of the edges Camera 1 sees. Its thickness is a guess.

The marked number-table and status-banner regions are excluded from the calibration pictures, including the local vision
model's input, flange-bolt detection and later refits from saved pictures.

The reset sequence needs the Discord plugin to be connected and allowed to press. If a camera command is refused or
times out, calibration stops before moving the arm.

The pictures are kept 360 rows high, half a 720p stream, so the fit can tell a few pixels apart. The Log and a
notification say how much of the model's arm lands within 2 cells (a cell is 1/144 of the picture's height, so 2 cells
are about 1.4% of it) of yellow. Not all of it can: the real arm has dark motors and covers where the model is yellow, and things may
hang on the spikes. Under 50% the camera is not taken: move the arm where the camera sees more of it, make sure it is
lit, and try again. **Stop** ends it at any time. Only a camera that could be real is taken, from pictures or clicks:
right way up and tipped no more than 25° sideways, looking between 30° up and 80° down, 1.5–60 m from the robot's base
and 0.3–25 m above the floor, seeing 5–38.5° high, with the robot's base in its picture or not far outside it. A camera
upside down behind the robot can see much the same outline of the arm, so without this it can be picked. A camera far away and zoomed in looks much like one nearer and wider,
so its distance may be some way off; what it draws near the arm is what counts.

Its pictures, 360 rows high, are saved with the arm's joints in each, in `calibration` in the app's cache folder (on Linux
`~/.cache/r08-twin/calibration`), the newest 5 calibrations. The Log names the folder. They show what the camera was worked
out from, and a developer can work it out again from them with the ignored test `replay_saved_pictures`. To compare
calibration changes against saved pictures, run `cargo run --release --example calibration` before and after: it prints
how much of the arm lands on yellow, whether saved marks match each picture set's view, and how the camera differs from
the previous run. It draws the model on each picture in `target/calibration-bench`. With `--leave-one-out` it also surveys
the plate from all of Camera 1's sets, and from all but each in turn.

**From earlier pictures**, next to **Calibrate camera**, works the camera on the stream out again from pictures taken
before, without moving the arm: those taken since the app was opened, if there are 6, or else the newest saved ones of
its view. It needs neither the plugin nor the robot's numbers.

Calibration uses the yellow arm by default. Turn on **Use local AI to find the spike tip during calibration**, under
**Local AI (optional)**, to try local vision landmarks instead; the fit checks still apply and it falls back to the normal method
if the AI is unavailable or its marks do not fit. Only a loopback Ollama address is used; calibration pictures are
never sent to a remote AI server.

**Mark base** pins the camera by the robot's base, which never moves, whatever the arm does. The calibration from the
yellow arm cannot see the base well, as it is grey and half under its cover, so a camera from it can stand the robot a
little too high or low in the picture. Click **Mark base** and mark any two or more visible corners where the base meets
the plate; leave out hidden corners rather than guess. Or click **Trace outline** and drag around a visible edge or face
boundary on the base body, following a sharp seam represented in the reference model (not its shadow), or click outline
points in order. The trace is fitted to a closed, connected path through projected base-mesh edges. Pink points show the
exact mesh locations matched to the trace; the links show their distance from it. Drag a corner or traced point to
move it, **Undo** removes the last point, and **Done** takes the marks: the camera is then worked out again from its
pictures or fitted to its clicks. The model's footprint is approximately 691 mm front to back and 605 mm across. The
marks are green on the picture, and the matched mesh locations are pink; × next to **base marked** forgets them.
Marks made by hand are image coordinates, so they are used only when the saved pictures match the view they were marked
in. If the view changes, the marks are kept in settings but left out of the fit until you mark them again in the current
view; the Log says when this happens. Set the camera's pan, tilt and zoom before tracing.

If the rectangular metal plate under the robot is easier to see than its base, **Trace plate** and click its four visible
corners in order around the edge. Its opposite straight edges constrain the camera's orientation because they are
parallel to the robot's base axes; the plate's dimensions do not need to be known. The robot model and arm pictures still
provide scale and position, so the plate is a reference for alignment rather than a complete calibration by itself.
Plate marks follow the same view-matching rule.

To mark or click exactly, scroll on the picture to zoom in about the pointer, up to 12×; drag with the right button to
move it, and click the middle button to see all of it again.

Clicking points by hand still works, for a camera that sees too little of the arm: open **By hand: click points on the
picture** under the camera. Type a name and press **New camera** first for a camera that is not in the list. Then, again
and again: jog the spike somewhere, wait until it stands still, and click the tip of the
longest spike in the picture. Spread the points out, near and far, left and right, high and low. After 6 points the
camera is worked out; from 8 on, its lens bending is too. Each point says how many pixels its click is from where the
camera puts the tip, and the picture shows that as a red line. Remove a point that is far off, or click again at the same
pose to move it. With a plate marked, **Capture plate corner points** is a separate two-click action beside the plate
controls. Put the spike tip on each of the plate's front corners, zoom in if needed, and click the physical corner
itself in the camera picture. The nearest traced corner identifies which corner you are capturing; the robot's
measured position is paired with your precise, zoomed click location. Then choose **From earlier pictures**: those
correspondences refine the fit together with the plate edges and saved arm pictures. Do the same for the other camera.

**Lens** is the camera's zoom, which is how high it sees. The stream's cameras have a 1/2.8" sensor (3.15 mm high for a
16:9 picture) behind a 4.7–94 mm zoom lens: at 1× they see 37° high, at 2× 19°, at 4× 9.6°. After Reset Camera, the
front camera is at 1× and the side camera at 4×. Set it next to **Calibrate camera** for the camera on the stream (for
one that is not set up yet, tick **known** and type it), or under the camera; the fit then keeps to it, and × forgets it.
**Calibrate camera** sets it itself for cameras 1 and 2, as it resets the view first.
It matters: a camera far away and zoomed in looks much like one nearer and wider, so without the zoom the camera's
distance comes from small differences and may be some way off. Unknown, it is worked out, never wider than 1×; where a lens left free
slides to a narrow one far beyond where any stream camera stands, the fit keeps the lens it started from instead. When the zoom of a
camera worked out from pictures is set, changed or forgotten, it is worked out again from its pictures: those taken
since the app was opened, or else the newest saved under its name: those it was last calibrated from, or others that
look more like its view than any other camera's. With none, the Log and a notification ask
for **Calibrate camera** again. A camera from clicks is fitted to them again at once.

Clicks can also go on the round cover in the middle of the shoulder (J2), elbow (J3) or wrist (J5): pick which above the
points before clicking. Such a click only says that the joint's axis passes there, so it counts for half a tip; at least
4 tips are always needed. Once the camera is worked out, the axis of the joint picked is drawn as a blue line, and a red
line shows where the camera puts each joint point's axis.

Once a camera is worked out, it gets better by itself. Whenever the arm stands still for 2 seconds in its view, with the
whole picture coming (on the Setup tab, with On camera, or for the AI), the app keeps where the yellow arm is in the
picture, at up to 40 poses at least 8° apart. Every 3 new ones, it moves the camera so the model's arm lands on the
yellow, along with the clicks. Under the camera, the card says how much of the arm lands on yellow, and the Log says what
changed. The pictures are kept only while the app runs; the better camera is saved. A camera aimed by the plate is left
as it is.

To give it a picture yourself, stand the arm still and press **Take arm picture** under the camera. It is kept even near a
pose it already has (pressed again at the same pose, it replaces that picture), and from 3 pictures the camera is made
better straight away. The Log says why when no picture could be taken.

**Move and take pictures** does the moving too. Pick where the poses come from: **Around the arm now** (up to 14 poses
swung 42° each side of the base and in and out, never lower, some with the wrist tipped, all clear of the joint limits) or one
of your routes. The app switches to the Move tab with the first pose as the target; start that move as usual, and the
rest follow by themselves. At each stop it waits for the arm to stand still, takes a picture, then goes on; a stop where
no picture comes within 12 s is passed. When a move of the tour stops short (refused, stopped or gone wrong),
the heights of its stops from there on are counted again from the arm's Z as read then, and that stop is the target
again: start it to go on. At the end the camera is made better. Only the joint limits are checked, not
things in the cell, so where something is close to the arm, use a route of your own. **Stop the tour** (Setup tab) or
**End** (Move tab) stops it; after a move is stopped or aborted, the tour waits at that stop until you start it again or
end it.

**Move and click** tours the same way for the clicks, for the camera picked above. Around the arm now, its poses are wider
apart: up to 13, up to 18 in sideways and 18 in up, never lower, each reached from the one before with every leg clear of
the joint limits, so that the clicks come near and far from the camera. Once the camera is worked out, only poses where
it sees the tip are used. At each stop the app shows the Setup tab and waits for you to click the spike's tip in the
picture; **Skip this stop** goes on without a click, for instance where the tip is hidden. The camera is worked out again
with every click, as usual.

The app knows which camera is on the stream by the camera number on the jog panel: a new camera is linked to the number
shown when it is made, and the list under **4. Cameras** can link each one to another number. The picture is not used
for this, as the robot is outside and its views change with the time of day and the weather. Only while the panel's
number cannot be read, or no camera is linked yet, is the camera known by comparing the picture with its view. The
number does not say whether the camera was zoomed or turned, so after doing that, press **Reset camera** again before
trusting the twin on the picture.

**On camera**, above the 3D view, shows the stream's picture there instead, with the 3D twin see-through over it as that
camera sees it: the arm, the target's arm when a target is filled in, mapped objects, items and the axes. Use it to check
a move on the real picture before starting it. While it is on, the reader gets the whole picture from Discord, requested
at the higher of **Camera image FPS** and **Scans per second**, up to 30 times a second. The preview refreshes at
**Camera image FPS**, which defaults to the same rate as **Scans per second**. Whole pictures are uncompressed, so
Discord or a backed-up local transfer may deliver fewer.

**3D Project**, next to it, keeps the 3D view free to turn and zoom, with the camera's picture laid on the models: the
robot, the steel plate, the ground round it and mapped objects, to show where things are. What the camera cannot see, such
as the far side of the arm and the ground behind it, keeps its own colour, and the grid shows through the ground. Things
that are not modelled lie flat on the ground, stretched away from the camera: they stand where they touch the ground
nearest to it.

**Overlay**, next to it and on the Setup tab, sets what is drawn over the picture: how see-through the twin is (lower it to
see the real robot through it), the robot, the objects and items, the base's outline (where the camera puts the base and
corners marked for it; for a traced outline, pink points show matched mesh locations and links show the fit error), the
tip's axes, each with its letter, and the trail.
**Colour-blind-safe colours** draws the base's outline in orange and blue instead of pink and green.

**How well they line up**, under **4. Cameras**: each time the arm stands still in view of a camera that is worked out,
the app looks at how much of the arm the twin covers there, and shows it, also on the camera's picture in the 3D view. A
camera that lines up badly at three poses in a row has likely moved or zoomed: the log and a notification say so.

**Check with two cameras** crosses two cameras' lines of sight to the spike's tip, where the arm was at the same place in
both, and compares where they meet with where the panel says the tip is: how far off, the most, the offset all the places
share along X, Y and Z, and how far apart the lines of sight pass. The tip clicks the cameras were worked out from count;
**Click the tip to check** adds clicks for this alone, which do not change the cameras. Click the tip in one camera's
picture, show the other camera on the stream with the arm still there, and click it again. Much the same offset everywhere
points at the model or the panel's numbers; offsets that vary, or lines of sight far apart, at a camera that is off.

**Find the plate** looks for the tool plate in the picture now: its bolts and its rim. The bolts sit in the flange's
holes, 30° apart on a 125 mm circle as FANUC draws the flange (ten tapped holes; the two dowel holes, across from each
other, hold none), so where each one is follows from the joints. The whole pattern is looked for round where the camera
puts it, then each bolt on its own; a dark spot that does not fit with the rest, such as a chip in the paint, is left out.
The rim is looked for at any size from 160 to 300 mm across, as an edge either way, and gives the plate's middle and how
big the plate looks. Four bolts or more, and the middle, are kept as the camera's points, each as good as a click at the
tip, and the camera is worked out again. Over the picture, dashed rings are where the camera put the bolts and the rim,
crosses where they were found, and dots the rim's edge. Face the plate to the camera, near enough that the bolts show,
and look at a few poses; **Forget plate points** takes them away.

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

Only one copy of the app runs at a time: only one can reach the Discord plugin (the other gets "port 42809 is not
available"), and both would save over each other's settings. Opening the app again brings the open copy forward
instead, and its Log says so; where the desktop does not let a window take the focus, its taskbar entry asks for
attention. When the open copy is from before 0.1.8 or keeps its settings elsewhere, only a small window opens to say
that it is open: **Close** leaves it alone; **Open anyway** opens a second copy all the same.

## Where the robot refuses

When the robot refuses a press, or a press has no effect, while the app moves it, a line is added to `refusals.txt` in
the settings' folder (on Linux `~/.config/r08-twin/refusals.txt`). It has the time (UTC), the button, the panel's step
size, the whole position (X, Y and Z in inches, Xa, Ya and Za in degrees), the model's joint angles there, and whether the
robot showed MOVING and stopped (a refusal) or nothing happened at all (which may also be a lost press). The file is only
ever added to. The Log tab shows the newest 200 under **Where the robot refused**, with **Copy them all**.

## What the robot did

Every move the robot makes, seen on the stream, is kept: when it began, how long it took, where from and to, and who asked
for it: you, the controller, an AI tool, a route, or somebody else on the stream (or the panel by hand) when no move of
this app's was going on. The Log tab lists this session's newest 50 under **What the robot did**; **Replay** plays one
again on the twin, in blue, from the joints seen on the way. Each move is also added to `moves.txt` in the settings'
folder, one line each.

The robot has been seen past the limits this model has for it, such as J1 beyond ±50°. The twin then follows it there,
up to 45° past a joint's limit, instead of stopping at the limit, and the window says how far past it is. Moves are still
planned within the limits. Each time it goes past them, a joint by half a degree or more, or the tip half an inch or
more outside the box the controller is taken to keep it in, the furthest place is kept: the log says so, the Log tab
lists them under **Seen past the model's limits**, and `beyond.txt` in the settings' folder keeps them, one line each,
with the pose and joints, so the limits can be put right.

When the robot's numbers cannot be read for 3 seconds, a line is added to `readout-losses.txt` in the settings' folder at
once: when they were last read (UTC), why (no new picture of the stream, which numbers could not be read, or numbers held
back as jumps), whether the whole picture was being fetched, and the last position. Another line says when they came back
and after how long, or that the app was closed before that.

## Stream tab

Shows what the plugin knows about the streams on the robot's server (who, where, channel status, viewers, picture size), the
control panel's text, and chat from the robot's channel and the streams' channels. If a message names a position, such as
`X 62.5 Y -10 Z -20`, a button puts it into the target fields. Chat never moves the robot, and it is not saved.

To write back, pick the channel above the chat, type, and press **Send** or Enter. The message goes out from your Discord
account the way Discord sends what you type there, and the Log says whether it was sent. It only works with **Let R08 Twin
send chat** turned on in the plugin's settings, which is off at first, and only to the channels whose chat the app shows.
Only what you type and send goes: the app, its AI tools and its moves never write to the chat by themselves.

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

## AI tools (MCP)

An AI client such as Claude Code or Claude Desktop can watch and move the robot through the app, as an
[MCP](https://modelcontextprotocol.io) server. Add `r08-twin --mcp` to the client as a local (stdio) server; the settings'
**AI tools** card shows the whole command with the program's path, ready to copy, for example:

```bash
claude mcp add r08-twin -- r08-twin --mcp
```

The server passes each call to the open app, so the app must be open; with `--config DIR`, it reaches the copy that uses
that folder. Its tools:

| Tool | Does |
|---|---|
| `get_status` | The pose read from the stream, the model's joint angles, whether the robot moves, the panel's step, the running move, and whether a move can start now |
| `check_move` | Plans a move without making it: its presses, and how close the joints come to their limits |
| `move_to` | Moves to a pose, absolute or relative (X, Y, Z in inches; Xa, Ya, Za in degrees), or to a waypoint, and waits until it ends |
| `list_waypoints` | The saved waypoints |
| `stop` | Stops the running move after the press it is on |
| `abort` | Stops it and presses the panel's Abort |
| `get_log` | The latest log lines |
| `get_snapshot` | A picture of the stream as the app sees it, with the pose read at that moment; optionally cropped and scaled |
| `watch_video` | Up to 24 pictures of the stream over a few seconds (up to 20), each with its time and the pose read then |

Moves are off until you tick **Let AI tools move the robot** in the settings; reading, planning, stop and abort always
work. A move is made as **Press for me** makes it, refusals and all, and the Log says that an AI tool started it. Moves by
AI tools always keep to the joint limits and the reach box, even with **Keep planned moves away from the joint limits**
turned off; they never vote for you, and do not start while others in the voice channel have the controller role unless
the call says the user allowed it. **ABORT** in the window works as always.

The picture tools take the stream's picture as the app reads it. From the Discord plugin, which usually sends only the
numbers, they ask for the whole picture for a few seconds; its numbers panel can be newer than the rest of the picture.
To see a move, start it with `move_to` and call `watch_video` while it runs.

The app takes the calls on `control.sock` in its settings folder, which only your user can open.

## Game controller

Open the **Controller** tab and turn on **Use controller**. The picture matches your controller (DualSense, DualShock 4,
Xbox, Switch Pro) and lights up what you press; click the box next to an input to choose what it does. **Automatic**
follows the controller you are using.

- **Moves the target only** (default): the sticks move the target pose in the window. Press the right stick to start the move.
- **Presses the panel**: the sticks move the robot with panel presses while you hold them, one at a time and no closer
  together than the least time between presses (see **Press for me**) or the time set. An axis is pressed again only once
  the robot should be done with its last press: the app works that out from the joints the press turns, at the robot
  controller's joint speeds, as **Press for me** does. If several
  axes are held, they take turns in between: whichever axis has been free the longest goes next. Nothing is queued: let go
  and no more presses are sent, but a press that was already sent still finishes unless you abort.

By default the left stick moves X and Y, and the right stick moves Z (↕) and turns Za (↔). The shape buttons (A, B, X and Y on
other controllers) turn Xa and Ya. L1 makes the sticks move the 3D view and R1 makes them turn the tool. The triggers zoom, D-pad up/down changes
the step size, D-pad left/right turns Za, and Options/Menu is ABORT.

Create/View/− clears the target, and pressing the right stick (R3) starts the move to it, as **Press for me** does. It starts
only while no stick or button is moving anything, the robot stands still and the app's window is not hidden; the Move tab says
why if it does not start. Both are called **Clear** and **Go** in the list, so you can put them on other buttons.

After changing between these, or after a press was refused, return the stick to the middle
before it jogs again. While another window, Discord too, is in front of the app's, the controller sends nothing that moves the
robot: the Log says so and a desktop notification asks you to bring the app's window to the front. Abort always goes.

The **Bindings** row keeps different sets of bindings. Type a name and press **Save**; the list switches between the saved sets
and **Default**. **Export…** writes the current bindings to a file that others can **Import…**. An import is added to the list and
used at once, and never replaces a saved set. **Undo** takes back the last switch, save, delete or import. A set holds what the
buttons and sticks do, not the threshold or the other settings. The file dialog comes from the desktop's portal. Without one,
exports go to `~/.config/r08-twin/bindings/`, and a file can be dropped onto the Controller tab where the desktop supports that.

Touchpad and Mute need SDL's direct access to the controller, which needs the udev rules that come with Steam
(`steam-devices` or `game-devices-udev`).

## Settings

When the app turns red (a move that needs attention, the robot powered off or in another state, or the read-out lost) or
the robot is locked (blue), a desktop notification says so, once each time, also while the window is minimised, and the
window bar says why. **Play a sound when the app turns red**, under **Window**, gives that notification a warning sound, where the desktop plays notification sounds.

**Size of text and controls**, under **Window**, makes everything bigger or smaller; **Ctrl +** and **Ctrl −** do too, and
**Ctrl 0** sets it back. The size is kept for the next start.

The state in the window bar has a shape as well as a colour: a tick when idle, a dot while moving, a pause sign while the
app waits for you, a padlock when the robot is locked, and a warning triangle when red.
**?** in the window bar, or **F1**, lists every key and mouse action.
With **Tab** and **Shift Tab** the keyboard goes from control to control, the one it is on outlined in yellow, and
**Enter** or **Space** presses it. The app can be used with a screen reader: its buttons and controls have names, and the
drawn ones say what they do.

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
| `mcp.rs` | The MCP server for AI clients, and the app's side of it |
| `latency.rs` | Measures the stream's delay, and how long to wait because of it |
| `timing.rs` | How long the robot takes for a press, from the joints it turns at the controller's speeds |
| `guide.rs` | Carries out a plan and verifies it. No I/O |
| `panel.rs`, `bridge.rs` | Panel buttons, and the local socket for the plugin |
| `chat.rs` | Chat from Discord, and positions named in it |
| `reach.rs` | Where the robot can reach, drawn as a wireframe |
| `refusals.rs` | Where the robot refused to move, kept in a file with the whole position |
| `core.rs` | Background threads that tie these together |
| `capture.rs`, `x11.rs` | Screen share through the portal and PipeWire, or from the X server |
| `cloth.rs` | The tarp over the turntable, as a cloth simulation that sleeps while the arm stands still |
| `model.rs`, `render.rs`, `app.rs` | 3D geometry, OpenGL drawing, window |
| `bindings.rs` | Saved sets of controller bindings, and their files |
| `camera.rs` | Where the stream's cameras are, from pictures of the yellow arm or from clicks on the picture |
| `items.rs`, `sequence.rs` | Items taught with the spike and the moves that pick them up; routes and pick-ups run step by step |
| `backup.rs` | Backups of all settings and learned digits, and restoring them |
| `routes.rs`, `files.rs` | Routes through waypoints, and the files that carry waypoints, routes, objects and bindings |
| `update.rs` | Finds, downloads, checks and installs new releases |
| `diagnostics.rs` | The report that **Copy diagnostics** copies |
| `gamepad.rs`, `pad_view.rs` | Game controller, and the page with its picture |
| `desktop.rs` | The app's icon and menu entry |
| `sim.rs` | Pretend robot for `--sim` and tests |

```bash
cargo test
cargo test --lib -- --ignored   # live capture; needs PipeWire, an X server and gst-launch-1.0
```

```bash
node --test equicord-plugin/test/
node --test sunbird-plugin/test/
```

`tests/golden.rs` compares kinematics and digit reading with numbers from the original Python app, kept in
`tests/fixtures`. The app is on the `python-original` branch; the script that made the numbers, `rust/tests/gen_golden.py`,
went with it and is in the history before the Python code was removed.

CI stops at Rust code that is not formatted. To be stopped before committing instead, turn on the repository's hook once:
`git config core.hooksPath .githooks`. It runs `cargo fmt --check` when a commit has Rust files.

The decals and covers on the model are the meshes in `assets/robot`, traced and estimated from photos of the robot. If the
covers change, edit `assets/robot/make.py` and run `python3 assets/robot/make.py` (needs
numpy, scipy and opencv-python), then build again. The tarp is simulated in `src/cloth.rs`, where its size and stiffness are; after
changing them, run `cargo test --release drop_the_sheet -- --ignored` to drape it anew.

## License

R08 Twin is free software under the [GNU General Public License, version 3 or later](LICENSE): you may use, change and
share it, and versions you share must stay under the same license. The controller pictures in `assets/controllers` are
under the [MIT license](assets/controllers/LICENSE) of their author. The robot model in `robot_files`, including
`Fanuc-R-2000iA-200F.robot`, comes from its own source and keeps its own terms.
