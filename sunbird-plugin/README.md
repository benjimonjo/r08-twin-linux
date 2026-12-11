# R08 Twin plugin for Discord Phoenix (Sunbird)

The Equicord plugin ([`equicord-plugin`](../equicord-plugin/README.md)), ported to Sunbird, the plugin manager for
Discord Phoenix, Discord's new desktop client. It connects the robot's button panels to the R08 Twin app on the same
computer: it

- tells the app what the jog panel says, and which panel buttons you click,
- shows the button to press next, as a line under the panel,
- shows the app the streams on the robot's server and who in their voice channels has the Stream Controller role, and
  the chat around them,
- presses buttons for the app, if you allow it in the plugin's settings (off by default; Abort always works),
- sends `/vote` for you when the app asks, with the same setting, and only if your account does not have the Stream
  Controller role.

## Installing

In Discord Phoenix, open **Settings → Sunbird**, install a plugin **from a file**, and pick `r08-twin.js` from this
folder. Sunbird asks to allow what the plugin uses:

- `gateway`: the panel and chat messages as Discord receives them, and who is in the voice channels,
- `discord`: Discord requests made as you: reading the panel channel, your roles and the server's commands, and sending
  a press, a `/vote` or a chat message you typed in the app,
- `http`: asking the app, at `http://127.0.0.1` only.

The app needs nothing new: it listens on the same port (42808 unless changed under **Discord plugin** in its
settings), and takes the Equicord plugin or this one, whichever connects.

## How it differs from the Equicord plugin

Phoenix is not a web page, so a few things work differently:

- **The stream's picture cannot be passed on by this plugin.** Sunbird gives plugins no access to video. Add the
  optional capture plugin (below), or share the window or screen that shows the stream in the app's Setup tab.
- **A press is a request, not a click.** Phoenix draws its buttons itself and plugins cannot click them, so the plugin
  sends the request Discord sends when you click the button, with the same fields. The request needs the session of
  your Discord connection, which the plugin learns when Discord connects, or else from your next click: if the app says
  so, **click any button of the panel once** yourself. The panel need not be on screen to be pressed.
- **The next button is shown as a line under the panel** ("▶ R08 Twin: press X+ next"), as Phoenix's own buttons cannot
  be outlined.
- **The panel is found from the messages Discord receives.** If the plugin starts after the panel was posted, it reads
  the panel's channel once, as Discord does when you open it; open the robot's channel once if the app says the panel
  was not found. The panel follows the bot to another channel by itself.
- **Your role is read from Discord** when the plugin connects, and again every few minutes.

The settings are the same, without those for opening the channel and for InstantButtons, which have no meaning here.

It talks only to `127.0.0.1`, and never reads your token: Discord requests go through Phoenix's own client. It asks
the app at `POST /sunbird` a few times a second with a header that a web page cannot send without asking first, which
the app never answers, so another website open in a browser cannot talk to the app this way either.

> Client mods are against Discord's terms of service, and so is automating a user account. Having the app press
> buttons may count as that. "Guide me", where you do the clicking, is the more careful choice. Phoenix is an alpha and
> Sunbird hooks into it: a new Discord build can break the plugin until Sunbird catches up.

## The stream's picture: the optional capture plugin

`r08-twin-capture.js` lets the app read the stream inside Phoenix, as the Equicord plugin does in the web client, so
nothing has to be on your screen. Plugins cannot do that, so it loads a small native library
([`native`](native/src/lib.rs)) that runs inside Discord. It is optional, separate from the main plugin (which you
still need, for the list of streams), and for Linux on x86-64 only.

The library hooks the function through which Phoenix gives every video picture to its renderer
(`gpui::Nv12Image::set_frame`). Only while the app asks for a stream does it copy a picture, from the largest video
Discord shows, as often as the app asks, and post it to the app at `POST http://127.0.0.1:<port>/sunbird/picture`. It
reads nothing else, sends nothing anywhere else, and needs nothing from Discord's session. Keep the stream open in
Discord, larger than any other video.

It cannot read every video: Phoenix hands some to the graphics card directly (for example, when the graphics card
decodes them, without Phoenix ever copying them back). The app's Setup tab then says "Discord draws this video on the GPU
only", and sharing the window is the way. Phoenix is not documented: the library finds the function by the text it
logs, then checks, before hooking anything, that every offset it reads in a picture is the one Phoenix's own code
reads. On a Phoenix build laid out differently it does nothing and says why (in the app, and in Sunbird's log).

### Installing it

Install `r08-twin-capture.js` from a file, as above, from a release or from your installation's `sunbird-plugin`
folder. Sunbird warns that the plugin runs native code, and asks you to allow it; it then downloads the library from
the release named in the plugin, and runs it only if its SHA-256 is the one the plugin names. Turning the plugin off
unloads it.

The copy of `r08-twin-capture.js` in the source has no library named and does nothing. To build both:

```sh
sunbird-plugin/native/build.sh
```

That writes `target/native/out/r08-twin-capture.js` and the library, and prints the one `cp` that gives Sunbird its copy of
the library, for a build that is not released, which Sunbird would otherwise try to download.

## Testing

```sh
node --test sunbird-plugin/test/
```

runs both plugins in a stand-in for Sunbird's `phoenix` object, talking to a stand-in for the app or the library, and

```sh
CARGO_TARGET_DIR=target/native cargo test --manifest-path sunbird-plugin/native/Cargo.toml
```

tests the library: reading each kind of picture, packing it as the app reads it, and, where Phoenix is installed,
finding and checking `set_frame` in its program file.
