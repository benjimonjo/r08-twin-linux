/*
 * R08 Twin: connects the robot's Discord button panels to the R08 Twin desktop app.
 *
 * It talks only to 127.0.0.1. It never reads or sends your token and makes no Discord requests of its own; a press is
 * a click on the real button, and only buttons listed in panel.ts can be pressed.
 */
import "./style.css";

import { definePluginSettings } from "@api/Settings";
import definePlugin, { OptionType } from "@utils/types";
import { ChannelRouter, MessageStore } from "@webpack/common";

import { ABORT_IDS, BUTTON_IDS, findElement, findMessage, identify, messageText, PANEL_PROBES } from "./panel";

const PROTOCOL = 1;
const RECONNECT_MS = 3000;
const STATUS_MS = 500;
/** The bot ignores faster presses. */
const COOLDOWN_MS = 1000;

const settings = definePluginSettings({
    allowPress: {
        type: OptionType.BOOLEAN,
        description: "Let R08 Twin press panel buttons. Off: it can only highlight the next button. Abort always works.",
        default: false,
    },
    port: {
        type: OptionType.NUMBER,
        description: "Port of the R08 Twin app on this computer",
        default: 42808,
        restartNeeded: true,
    },
    channelId: {
        type: OptionType.STRING,
        description: "Channel with the robot control panels",
        default: "1191491623159332976",
    },
});

let running = false;
let socket: WebSocket | undefined;
let reconnectTimer: ReturnType<typeof setTimeout> | undefined;
let statusTimer: ReturnType<typeof setInterval> | undefined;
let highlighted: string | undefined;
let lastPress = 0;

const messages = (): any[] => (MessageStore.getMessages(settings.store.channelId) as any)?.toArray?.() ?? [];

function send(data: object) {
    if (socket?.readyState === WebSocket.OPEN) socket.send(JSON.stringify(data));
}

function locate(customId: string): HTMLButtonElement | string {
    const message = findMessage(messages(), customId);
    return message
        ? findElement(document, message, customId)
        : "the panel was not found; open the robot's channel in Discord";
}

function sendStatus() {
    const all = messages();
    const main = findMessage(all, PANEL_PROBES.main);
    send({
        type: "status",
        main: typeof locate(PANEL_PROBES.main) !== "string",
        safe: typeof locate(PANEL_PROBES.safe) !== "string",
        can_press: settings.store.allowPress,
        text: main ? messageText(main) : "",
    });
    drawHighlight(); // Discord redraws the panel whenever the bot edits it.
}

function drawHighlight() {
    const wanted = highlighted ? locate(highlighted) : undefined;
    document.querySelectorAll(".r08-next").forEach(e => e !== wanted && e.classList.remove("r08-next"));
    if (wanted instanceof HTMLElement) wanted.classList.add("r08-next");
}

async function press(customId: string): Promise<string | undefined> {
    if (!BUTTON_IDS.has(customId)) return "that is not a robot panel button";
    const abort = ABORT_IDS.has(customId);
    if (!abort) {
        if (!settings.store.allowPress) return "pressing is turned off in the R08 Twin plugin settings";
        if (Date.now() - lastPress < COOLDOWN_MS) return "too soon after the last press";
    }
    let button = locate(customId);
    if (abort && typeof button === "string") {
        // Abort matters enough to bring the channel up for it.
        ChannelRouter.transitionToChannel(settings.store.channelId);
        for (let i = 0; i < 30 && typeof button === "string"; i++) {
            await new Promise(r => setTimeout(r, 100));
            button = locate(customId);
        }
    }
    if (typeof button === "string") return button;
    if (button.disabled || button.getAttribute("aria-disabled") === "true") return "the button is disabled";
    lastPress = Date.now();
    button.click();
}

async function onMessage(event: MessageEvent) {
    let data: any;
    try {
        data = JSON.parse(event.data);
    } catch {
        return;
    }
    if (data.type === "press") {
        const error = await press(String(data.custom_id));
        send({ type: "press_result", id: data.id, error: error ?? null });
    } else if (data.type === "highlight") {
        highlighted = BUTTON_IDS.has(data.custom_id) ? data.custom_id : undefined;
        drawHighlight();
    }
}

function connect() {
    const ws = new WebSocket(`ws://127.0.0.1:${settings.store.port}`);
    socket = ws;
    ws.onopen = () => {
        send({ type: "hello", protocol: PROTOCOL });
        sendStatus();
    };
    ws.onmessage = onMessage;
    ws.onclose = () => {
        if (socket !== ws) return;
        highlighted = undefined;
        drawHighlight();
        if (running) reconnectTimer = setTimeout(connect, RECONNECT_MS);
    };
}

/** Tell the app what *you* press. Clicks made by this plugin are not "trusted" and are skipped. */
function onClick(event: MouseEvent) {
    if (!event.isTrusted || !(event.target instanceof Element) || socket?.readyState !== WebSocket.OPEN) return;
    const customId = identify(document, messages(), event.target);
    if (customId) send({ type: "clicked", custom_id: customId });
}

export default definePlugin({
    name: "R08Twin",
    description: "Connects the R08 robot's button panels to the R08 Twin desktop app on this computer",
    authors: [{ name: "R08 Twin", id: 0n }],
    settings,

    start() {
        running = true;
        document.addEventListener("click", onClick, true);
        statusTimer = setInterval(() => socket?.readyState === WebSocket.OPEN && sendStatus(), STATUS_MS);
        connect();
    },

    stop() {
        running = false;
        document.removeEventListener("click", onClick, true);
        clearInterval(statusTimer);
        clearTimeout(reconnectTimer);
        highlighted = undefined;
        drawHighlight();
        socket?.close();
        socket = undefined;
    },
});
