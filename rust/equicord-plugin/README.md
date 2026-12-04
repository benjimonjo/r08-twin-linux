# R08Twin plugin for Equicord

Connects the robot's Discord button panels to the R08 Twin app on the same computer. It

- outlines the button you should press next,
- tells the app which panel buttons you pressed and what the panel text says,
- presses buttons for the app, if you allow it in the plugin's settings (off by default; Abort always works).

It talks only to `127.0.0.1`. It does not use your token or send requests to Discord itself: a press is a click on the
real button, and only the buttons listed in `r08Twin/panel.ts` can be pressed.

> Client mods are against Discord's terms of service, and so is automating a user account. Having the app press buttons
> may count as that. "Guide me", where you do the clicking, is the more careful choice.

## Install

Custom plugins need Equicord built from source; the normal installer cannot add them. You need Git, Node.js and pnpm.

1. Follow Equicord's instructions for building from source.
2. Copy the `r08Twin` folder into `src/userplugins/` in the Equicord folder.
3. Run `pnpm build` there, then `pnpm inject`. With Equibop, choose the built `dist` folder in its settings instead.
4. Restart Discord, enable **R08Twin** under Equicord → Plugins, and open the robot's control channel.

The app's Setup tab shows whether the plugin is connected and which panels it found. A panel has to be on screen for its
buttons to work. If it is missing, post it with the bot's `/controls` or `/robotpanel` command.

## Messages

JSON over a WebSocket; the app is the server (port 42808) and only accepts Discord's own page.

| From | Message |
|---|---|
| plugin | `{"type":"hello","protocol":1}` |
| plugin | `{"type":"status","main":bool,"safe":bool,"can_press":bool,"text":string}` |
| plugin | `{"type":"clicked","custom_id":string}` |
| plugin | `{"type":"press_result","id":number,"error":string or null}` |
| app | `{"type":"press","id":number,"custom_id":string}` |
| app | `{"type":"highlight","custom_id":string or null}` |
