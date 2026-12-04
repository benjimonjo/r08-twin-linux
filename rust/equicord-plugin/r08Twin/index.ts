/*
 * R08 Twin: connects the robot's Discord button panels to the R08 Twin desktop app.
 *
 * It talks only to 127.0.0.1. It never reads or sends your token and makes no Discord requests of its own; a press is
 * a click on the real button, and only buttons listed in panel.ts can be pressed. The stream's picture and the chat are
 * what Discord already has on this computer.
 */
import "./style.css";

import { definePluginSettings } from "@api/Settings";
import definePlugin, { OptionType, type PluginNative } from "@utils/types";
import {
    ApplicationStreamingStore, ChannelRouter, ChannelStatusStore, ChannelStore, GuildMemberStore, GuildStore, MessageStore,
    SelectedChannelStore, UserStore
} from "@webpack/common";

import { ChatLog, type Names } from "./chat";
import {
    ABORT_IDS, BUTTON_IDS, findElement, findMessage, identify, isNewerPanel, messageText, PANEL_PROBES, ROBOT_GUILD,
    showsLabel
} from "./panel";
import * as stream from "./stream";

const Native = VencordNative.pluginHelpers.R08Twin as PluginNative<typeof import("./native")>;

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
    },
    channelId: {
        type: OptionType.STRING,
        description: "Channel with the robot control panels. Filled in by itself when you open that channel.",
        default: "",
    },
    panelId: {
        type: OptionType.STRING,
        description: "The jog panel's message",
        default: "",
        hidden: true,
    },
    shareChat: {
        type: OptionType.BOOLEAN,
        description: "Show chat from the robot's channel and the streams' channels in R08 Twin. It stays on this computer.",
        default: true,
    },
});

/** Changes with every start, so that a loop from before a stop can tell. */
let running: object | undefined;
let connected = false;
let statusTimer: ReturnType<typeof setInterval> | undefined;
let highlighted: string | undefined;
let lastPress = 0;
let chat = new ChatLog();

const messages = (channelId = settings.store.channelId): any[] =>
    (MessageStore.getMessages(channelId) as any)?.toArray?.() ?? [];
const sendPicture = (data: Uint8Array) => Native.picture(data as Uint8Array<ArrayBuffer>);

/** The controls move to another channel now and then. Use the one you have open if it shows a jog panel. */
function followPanel() {
    const { channelId, panelId } = settings.store;
    const open = SelectedChannelStore.getChannelId();
    if (!open || ChannelStore.getChannel(open)?.guild_id !== ROBOT_GUILD) return;
    const found = findMessage(messages(open), PANEL_PROBES.main)?.id;
    if (!found || (open === channelId && found === panelId)) return;
    const old = messages(channelId);
    const gone = open === channelId || !ChannelStore.getChannel(channelId)
        || (old.length > 0 && !findMessage(old, PANEL_PROBES.main));
    if (!isNewerPanel(found, panelId, gone)) return;
    settings.store.channelId = open;
    settings.store.panelId = found;
}

/** Streams on the robot's server, watched or not. */
function streams() {
    return ApplicationStreamingStore.getAllApplicationStreams().filter(s => s.guildId === ROBOT_GUILD);
}
const names: Names = {
    channel: id => ChannelStore.getChannel(id)?.name ?? "",
    user: id => {
        const user = UserStore.getUser(id);
        return GuildMemberStore.getNick(ROBOT_GUILD, id) || (user as any)?.globalName || user?.username;
    },
    streaming: id => streams().some(s => s.ownerId === id),
};

function streamList() {
    return streams().map(s => {
        const key = `guild:${s.guildId}:${s.channelId}:${s.ownerId}`;
        return {
            key,
            name: names.user(s.ownerId) ?? "",
            channel: names.channel(s.channelId),
            topic: ChannelStatusStore.getChannelStatus(ChannelStore.getChannel(s.channelId)) ?? "",
            watching: !!stream.videoId(key),
            state: ApplicationStreamingStore.getActiveStreamForStreamKey(key)?.["state"] ?? "",
            viewers: ApplicationStreamingStore.getViewerIds(key)?.length ?? 0,
        };
    });
}

/** Channels whose chat the app may see. */
const chatChannels = () => settings.store.shareChat
    ? new Set([settings.store.channelId, ...streams().map(s => s.channelId)].filter(
        id => ChannelStore.getChannel(id)?.guild_id === ROBOT_GUILD))
    : new Set<string>();

function sendChat(list: any[]) {
    if (!connected) return;
    const news = chat.news(list, names);
    if (news.length) send({ type: "chat", messages: news });
}

function send(data: object) {
    if (connected) Native.send(JSON.stringify(data));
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
    const found = locate(PANEL_PROBES.main);
    send({
        type: "status",
        main: typeof found !== "string",
        safe: typeof locate(PANEL_PROBES.safe) !== "string",
        can_press: settings.store.allowPress,
        text: main ? messageText(main) : "",
        note: typeof found === "string" ? found : "",
        streams: streamList(),
        video_note: stream.problem,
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
    followPanel();
    let button = locate(customId);
    if (abort && typeof button === "string" && settings.store.channelId) {
        // Abort matters enough to bring the channel up for it.
        ChannelRouter.transitionToChannel(settings.store.channelId);
        for (let i = 0; i < 30 && typeof button === "string"; i++) {
            await sleep(100);
            button = locate(customId);
        }
    }
    if (typeof button === "string") return button;
    if (button.disabled || button.getAttribute("aria-disabled") === "true") return "the button is disabled";
    const message = findMessage(messages(), customId);
    if (!abort && message && !showsLabel(message, customId, button)) return "the button is still waiting for the bot";
    lastPress = Date.now();
    button.click();
}

const sleep = (ms: number) => new Promise(r => setTimeout(r, ms));

async function onMessage(text: string) {
    let data: any;
    try {
        data = JSON.parse(text);
    } catch {
        return;
    }
    if (data.type === "press") {
        const error = await press(String(data.custom_id));
        send({ type: "press_result", id: data.id, error: error ?? null });
    } else if (data.type === "highlight") {
        highlighted = BUTTON_IDS.has(data.custom_id) ? data.custom_id : undefined;
        drawHighlight();
    } else if (data.type === "watch") {
        stream.watch(data.stream ? data : undefined, sendPicture);
    }
}

/** Everything that has to be looked at regularly. */
function update() {
    if (!connected) return;
    followPanel();
    stream.check(sendPicture);
    sendStatus();
    for (const id of chatChannels()) sendChat(messages(id));
}

async function stayConnected(me: object) {
    while (running === me) {
        // With several accounts open in tabs, each one runs this plugin. Those that are not on the
        // robot's server stay out of it.
        // The app lets a window that shows the panel take over from one that does not.
        followPanel();
        const panel = typeof locate(PANEL_PROBES.main) !== "string";
        if (GuildStore.getGuild(ROBOT_GUILD) && (await Native.open(settings.store.port, panel)) && running === me) {
            connected = true;
            send({ type: "hello", protocol: PROTOCOL });
            chat = new ChatLog();
            update();
            for (let texts; (texts = await Native.receive()) && running === me;) texts.forEach(onMessage);
            if (running !== me) return;
            connected = false;
            highlighted = undefined;
            drawHighlight();
            stream.watch(undefined, sendPicture);
        }
        await sleep(RECONNECT_MS);
    }
}

/** Tell the app what *you* press. Clicks made by this plugin are not "trusted" and are skipped. */
function onClick(event: MouseEvent) {
    if (!event.isTrusted || !(event.target instanceof Element) || !connected) return;
    const customId = identify(document, messages(), event.target);
    if (customId) send({ type: "clicked", custom_id: customId });
}

export default definePlugin({
    name: "R08Twin",
    description: "Connects the R08 robot's button panels to the R08 Twin desktop app on this computer",
    authors: [{ name: "R08 Twin", id: 0n }],
    settings,

    flux: {
        // Discord only keeps messages of channels you have opened; these arrive for the others, too.
        MESSAGE_CREATE({ message, optimistic }: any) {
            if (!optimistic && connected && chatChannels().has(message?.channel_id)) sendChat([message]);
        },
        MESSAGE_DELETE({ id, channelId }: any) {
            if (connected && chatChannels().has(channelId)) send({ type: "chat_deleted", id });
        },
    },

    start() {
        running = {};
        document.addEventListener("click", onClick, true);
        statusTimer = setInterval(update, STATUS_MS);
        stayConnected(running);
    },

    stop() {
        running = undefined;
        connected = false;
        document.removeEventListener("click", onClick, true);
        clearInterval(statusTimer);
        highlighted = undefined;
        drawHighlight();
        stream.watch(undefined, sendPicture);
        Native.close();
    },
});
