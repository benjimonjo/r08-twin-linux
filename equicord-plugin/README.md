# R08Twin plugin for Equicord

Connects the robot's Discord button panels to the R08 Twin app on the same computer. It

- outlines the button you should press next,
- tells the app which panel buttons you pressed and what the panel text says,
- lets the app read the picture of a stream you are watching, without screen sharing,
- shows the app the streams on the robot's server, who else in their voice channels has the Stream Controller role,
  and the chat around them,
- presses buttons for the app, if you allow it in the plugin's settings (off by default; Abort always works),
- sends `/vote` for you when the app asks, with the same setting, and only if your account does not have the Stream
  Controller role.

It talks only to `127.0.0.1` and does not use your token. A press is a click on the real button, and only the buttons
listed in `r08Twin/panel.ts` can be pressed. The one request it sends to Discord itself is `/vote target:@you`, for the
account that is logged in, in the voice channel of the stream on the robot's server, at most every 10 s, and only when it
has checked that the account lacks the Stream Controller role. It is sent the
way Discord sends a command you type (`r08Twin/vote.ts`), and the app asks for it only after you pressed Go twice.

Presses do not use the mouse. The pointer stays where it is, and Discord can be behind other windows. The controls have to
be open in Discord, though, with the panel loaded: in the main chat, or next to it with Equicord's SidebarChat plugin
(right-click the channel, then **Open Sidebar Chat** or **Popout chat**).

Moving the robot needs the **Stream Controller** role on its server. Without it, or if it cannot be checked, the plugin presses
nothing but Abort and the app starts no moves, not even with "Guide me". If the role is renamed, change **controllerRole**.

After a click, Discord shows a button as busy until the bot answers, and the plugin does not press a busy button.
**instantButtons** (on by default) leaves the robot panel's own buttons out of that wait, like the separate InstantButtons
plugin but only for those buttons; other bots' buttons wait as before. The bot itself still leaves out presses that come too
soon after the last one, so this does not make moves faster: it keeps presses from being refused, and Abort from waiting. The
app keeps presses as far apart as the bot needs, a time it can measure; the plugin itself only refuses presses less than
0.25 s apart.

Turn on **openChannel** to let the plugin open the controls when the app presses a button. It uses the sidebar if SidebarChat
is enabled, otherwise the main chat. Abort always opens them, and takes over the main chat if the sidebar cannot be shown.

The plugin finds that channel by itself when the bot posts or updates the panel, also after the controls have moved. If
Discord does not pass that on, open the channel once. Only the robot's own server counts.

> Client mods are against Discord's terms of service, and so is automating a user account. Having the app press buttons
> may count as that. "Guide me", where you do the clicking, is the more careful choice.

## Several accounts

The app listens on one port at a time, 42808 unless you change it under **Discord plugin** in its settings. Give each
account's plugin its own **port** and switch accounts in the app, without turning the plugin off and on. Accounts in the
same Discord share these settings, so give such accounts their own port in **accountPorts**: `name: port` pairs with the
Discord user name, separated by commas, e.g. `myalt: 42809`. Every other account uses **port**.

## Stream and chat

The picture is the video that Discord has already decoded. The app gets only the parts it reads (the number table, the
banner and the Votes box), and the whole picture while its Setup tab is open. You have to be watching the stream, but its window may be
covered. Discord may lower the quality of a small tile, so pop the stream out or enlarge it if numbers become unreadable.
On Discord's own app the picture comes from its direct video; on clients without it, such as Equibop or Vesktop, it
comes from the browser voice engine, as Discord itself does there, and the plugin counts as one more viewer so that the
video keeps coming.

Chat comes from the robot's channel and the voice channels with streams on the same server, never from other channels or
private messages. It is what Discord has loaded, plus new messages as they arrive; open a channel once to get its older
messages. Turn it off with **shareChat**.

With **allowChat** ("Let R08 Twin send chat messages that you type in it"), off at first, a message you type and send in
the app's Stream tab is sent to one of those channels with Equicord's `sendMessage`, the way Discord sends what you type.
Only to the robot's channel and the streams' channels on the robot's server, at most 2000 characters, at most one every
2 seconds. The app never writes one by itself.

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

JSON over a WebSocket; the app is the server (port 42808, or the one set in its settings) and only accepts connections with Discord's origin. The
connection is made by `native.ts` in Discord's main process, because Chromium blocks pages from connecting to programs on
the same computer. A window that shows the jog panel connects to `/?panel=1` and takes over from one that does not.

| From | Message |
|---|---|
| plugin | `{"type":"hello","protocol":1}` |
| plugin | `{"type":"status","main":bool,"safe":bool,"can_press":bool,"role":"yes", "no" or "unknown","opens":bool,"text":string,"note":string,"streams":[…],"video_note":string}`; the notes say why the jog panel or the picture cannot be used |
| plugin | `{"type":"chat","messages":[{"id","channel","channel_id","author","bot","streamer","time","text"}]}`; new or edited |
| plugin | `{"type":"chat_deleted","id":string}` |
| plugin | binary: parts of the picture, see `picture.ts` |
| plugin | `{"type":"clicked","custom_id":string}` |
| plugin | `{"type":"press_result","id":number,"error":string or null}` |
| plugin | `{"type":"vote_result","error":string or null}` |
| plugin | `{"type":"say_result","error":string or null}` |
| app | `{"type":"press","id":number,"custom_id":string}` |
| app | `{"type":"highlight","custom_id":string or null}` |
| app | `{"type":"vote","stream":string}`: `/vote` for yourself in that stream's voice channel |
| app | `{"type":"say","channel_id":string,"text":string}`: a chat message the user typed in the app |
| app | `{"type":"watch","stream":string or null,"fps":number,"size":[w,h] or null,"regions":[[x,y,w,h]]}`; no regions: everything |
