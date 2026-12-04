# R08Twin plugin for Equicord

Connects the robot's Discord button panels to the R08 Twin app on the same computer. It

- outlines the button you should press next,
- tells the app which panel buttons you pressed and what the panel text says,
- lets the app read the picture of a stream you are watching, without screen sharing,
- shows the app the streams on the robot's server and the chat around them,
- presses buttons for the app, if you allow it in the plugin's settings (off by default; Abort always works).

It talks only to `127.0.0.1`. It does not use your token or send requests to Discord itself: a press is a click on the
real button, and only the buttons listed in `r08Twin/panel.ts` can be pressed.

Presses do not use the mouse. The pointer stays where it is, and Discord can be behind other windows. The robot's channel
has to be the one open in Discord, though, with the panel loaded.

The plugin finds that channel by itself: open the channel with the control panel once, also after the controls have moved.
Only the robot's own server counts.

> Client mods are against Discord's terms of service, and so is automating a user account. Having the app press buttons
> may count as that. "Guide me", where you do the clicking, is the more careful choice.

## Stream and chat

The picture is the video that Discord has already decoded. The app gets only the parts it reads (the number table and the
banner), and the whole picture while its Setup tab is open. You have to be watching the stream, but its window may be
covered. Discord may lower the quality of a small tile, so pop the stream out or enlarge it if numbers become unreadable.

Chat comes from the robot's channel and the voice channels with streams on the same server, never from other channels or
private messages. It is what Discord has loaded, plus new messages as they arrive; open a channel once to get its older
messages. Turn it off with **shareChat**.

## Install

Custom plugins need Equicord built from source; the normal installer cannot add them. You need Git, Node.js and pnpm.

1. Follow Equicord's instructions for building from source.
2. Run `./install.sh [EQUICORD_FOLDER]` (default `~/Equicord`). It copies `r08Twin` into `src/userplugins/` and runs
   `pnpm build`. Run it again to update the plugin.
3. If Discord does not use that folder yet, run `pnpm inject` there. With Equibop, choose the built `dist` folder in its
   settings instead.
4. Quit Discord completely, start it again, enable **R08Twin** under Equicord → Plugins, and open the robot's control channel.

The app's Setup tab shows whether the plugin is connected, which panels it found and what is wrong if one is missing. A panel has to be on screen for its
buttons to work. If it is missing, post it with the bot's `/controls` or `/robotpanel` command.

With several Discord windows or tabs open, the app talks to one that shows the panel.

## Messages

JSON over a WebSocket; the app is the server (port 42808) and only accepts connections with Discord's origin. The
connection is made by `native.ts` in Discord's main process, because Chromium blocks pages from connecting to programs on
the same computer. A window that shows the jog panel connects to `/?panel=1` and takes over from one that does not.

| From | Message |
|---|---|
| plugin | `{"type":"hello","protocol":1}` |
| plugin | `{"type":"status","main":bool,"safe":bool,"can_press":bool,"text":string,"note":string,"streams":[…],"video_note":string}`; the notes say why the jog panel or the picture cannot be used |
| plugin | `{"type":"chat","messages":[{"id","channel","author","bot","streamer","time","text"}]}`; new or edited |
| plugin | `{"type":"chat_deleted","id":string}` |
| plugin | binary: parts of the picture, see `picture.ts` |
| plugin | `{"type":"clicked","custom_id":string}` |
| plugin | `{"type":"press_result","id":number,"error":string or null}` |
| app | `{"type":"press","id":number,"custom_id":string}` |
| app | `{"type":"highlight","custom_id":string or null}` |
| app | `{"type":"watch","stream":string or null,"fps":number,"size":[w,h] or null,"regions":[[x,y,w,h]]}`; no regions: everything |
