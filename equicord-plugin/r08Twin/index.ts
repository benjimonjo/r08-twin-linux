/*
 * R08 Twin: connects the robot's Discord button panels to the R08 Twin desktop app.
 *
 * It talks only to 127.0.0.1. It never reads or sends your token. A press is a click on the real button, and only
 * buttons listed in panel.ts can be pressed. The one Discord request of its own is `/vote` for yourself (vote.ts), sent
 * like a command you type, and only after you confirmed it in the app. With "Let R08 Twin send chat" on, a message
 * you typed and sent in the app is sent to one of the robot's channels the way Discord sends what you type; the app
 * never writes one by itself. The stream's picture and the chat are what Discord already has on this computer.
 */
import "./style.css";

import { isPluginEnabled } from "@api/PluginManager";
import { definePluginSettings } from "@api/Settings";
import { sendMessage } from "@utils/discord";
import definePlugin, { OptionType, type PluginNative } from "@utils/types";
import {
    ApplicationStreamingStore, AuthenticationStore, ChannelRouter, ChannelStatusStore, ChannelStore, FluxDispatcher, GuildMemberStore, GuildRoleStore,
    GuildStore, MessageStore, PopoutWindowStore, RestAPI, SelectedChannelStore, SnowflakeUtils, UserStore, VoiceStateStore
} from "@webpack/common";

import { ChatLog, type Names } from "./chat";
import {
    ABORT_IDS, BUTTON_IDS, findInPages, findMessage, hasRole, identify, isNewerPanel, isPanelClick, messageText, PANEL_PROBES,
    ROBOT_GUILD, shownChannels, showsLabel
} from "./panel";
import * as stream from "./stream";
import { portFor } from "./ports";
import { findVote, streamChannel, VOTE_COOLDOWN_MS, voteRequest } from "./vote";

const Native = VencordNative.pluginHelpers.R08Twin as PluginNative<typeof import("./native")>;

const PROTOCOL = 1;
const RECONNECT_MS = 3000;
const STATUS_MS = 500;
/** A floor against runaway presses. The app keeps the time the bot needs, which it can measure. */
const COOLDOWN_MS = 250;
/** Chat messages from the app come at most this often, and are at most this long, as in Discord. */
const SAY_COOLDOWN_MS = 2000;
const SAY_MOST = 2000;

const settings = definePluginSettings({
    allowPress: {
        type: OptionType.BOOLEAN,
        description: "Let R08 Twin press panel buttons. Off: it can only highlight the next button. Abort always works.",
        default: false,
    },
    instantButtons: {
        type: OptionType.BOOLEAN,
        description: "Keep the robot's panel buttons usable while Discord waits for the bot to answer a click, like the InstantButtons plugin but only for these buttons. The bot still ignores presses that come too fast.",
        default: true,
    },
    controllerRole: {
        type: OptionType.STRING,
        description: "Role on the robot's server that is needed to move the robot",
        default: "Stream Controller",
    },
    openChannel: {
        type: OptionType.BOOLEAN,
        description: "Open the controls when R08 Twin presses a button: in the sidebar with the SidebarChat plugin, otherwise in the main chat. Off: only Abort does that.",
        default: false,
    },
    port: {
        type: OptionType.NUMBER,
        description: "Port of the R08 Twin app on this computer",
        default: 42808,
    },
    accountPorts: {
        type: OptionType.STRING,
        description: "Other ports for some accounts, e.g. \"myalt: 42809\". The app's Settings then switch between your accounts by port.",
        default: "",
    },
    channelId: {
        type: OptionType.STRING,
        description: "Channel with the robot control panels. Filled in by itself when the panel is posted, updated or opened.",
        default: "",
    },
    panelId: {
        type: OptionType.STRING,
        description: "The jog panel's message",
        default: "",
        hidden: true,
    },
    allowChat: {
        type: OptionType.BOOLEAN,
        description: "Let R08 Twin send chat messages that you type in it, to the robot's channel and the streams' channels. The app never writes one by itself.",
        default: false,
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
let lastVote = 0;
let lastSay = 0;
/** Counts Aborts, so that a press that is still waiting for its button can tell. */
let aborts = 0;
let chat = new ChatLog();

const messages = (channelId = settings.store.channelId): any[] =>
    (MessageStore.getMessages(channelId) as any)?.toArray?.() ?? [];
const sendPicture = (data: Uint8Array) => Native.picture(data as Uint8Array<ArrayBuffer>);

/** May this account use the robot? */
const roleCheck = (userId = UserStore.getCurrentUser()?.id) => hasRole(
    settings.store.controllerRole,
    GuildRoleStore.getSortedRoles(ROBOT_GUILD) ?? [],
    GuildMemberStore.getMember(ROBOT_GUILD, userId)?.roles
);

/** Other people in a voice channel who have the role that moves the robot. Bots do not count. */
function otherControllers(channelId: string): string[] {
    const me = UserStore.getCurrentUser()?.id;
    return Object.keys(VoiceStateStore.getVoiceStatesForChannel(channelId) ?? {})
        .filter(id => id !== me && !UserStore.getUser(id)?.bot && roleCheck(id) === "yes")
        .map(id => names.user(id) ?? id);
}

/** Discord's main page and its popped out windows. */
const pages = (): Document[] => [
    document,
    ...PopoutWindowStore.getWindowKeys().filter(k => PopoutWindowStore.getWindowOpen(k))
        .map(k => PopoutWindowStore.getWindow(k)?.document).filter(d => d !== undefined),
];

/** Look for the panel in every chat that is on screen. */
function lookForPanel() {
    const shown = new Set(pages().flatMap(p => [...shownChannels(p)]));
    const main = SelectedChannelStore.getChannelId();
    if (main) shown.add(main);
    shown.forEach(id => followPanel(id, messages(id)));
}

/** The controls move to another channel now and then. Use this one if there is a jog panel among the messages. */
function followPanel(open: string, list: any[]) {
    const { channelId, panelId } = settings.store;
    if (ChannelStore.getChannel(open)?.guild_id !== ROBOT_GUILD) return;
    const found = findMessage(list, PANEL_PROBES.main)?.id;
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
            controllers: otherControllers(s.channelId),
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
        ? findInPages(pages(), message, customId)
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
        role: roleCheck(),
        opens: settings.store.openChannel && !!ChannelStore.getChannel(settings.store.channelId),
        text: main ? messageText(main) : "",
        note: typeof found === "string" ? found : "",
        streams: streamList(),
        video_note: stream.problem,
        account: UserStore.getCurrentUser()?.username ?? "",
    });
    drawHighlight(); // Discord redraws the panel whenever the bot edits it.
}

function drawHighlight() {
    const wanted = highlighted ? locate(highlighted) : undefined;
    for (const page of pages()) {
        page.querySelectorAll<HTMLElement>(".r08-next").forEach(e => {
            if (e === wanted) return;
            e.classList.remove("r08-next");
            e.style.outline = "";
        });
    }
    if (!wanted || typeof wanted === "string") return;
    wanted.classList.add("r08-next");
    // Popped out windows may not have the plugin's style sheet.
    wanted.style.outline = "3px solid #f2c230";
}

/** Open the controls and wait for a button. */
async function bringUp(customId: string, abort: boolean) {
    const { channelId } = settings.store;
    const appears = async (ms: number) => {
        let button = locate(customId);
        for (let t = 0; t < ms && typeof button === "string"; t += 100) {
            await sleep(100);
            button = locate(customId);
        }
        return button;
    };
    if (isPluginEnabled("SidebarChat")) {
        try {
            FluxDispatcher.dispatch({ type: "VC_SIDEBAR_CHAT_NEW", guildId: ROBOT_GUILD, id: channelId } as any);
        } catch { }
        // The sidebar is hidden while a thread is open, for example. Abort matters enough to take over the main chat then.
        const button = await appears(abort ? 1500 : 3000);
        if (!abort || typeof button !== "string") return button;
    }
    ChannelRouter.transitionToChannel(channelId);
    return appears(3000);
}

/** Leaves panel clicks out of Discord's queue of clicks waiting for a bot (see isPanelClick). True drops the action. */
const instantButtons = (action: any) => Boolean(settings.store.instantButtons) && isPanelClick(action);

async function press(customId: string): Promise<string | undefined> {
    if (!BUTTON_IDS.has(customId)) return "that is not a robot panel button";
    const abort = ABORT_IDS.has(customId);
    if (abort) aborts++;
    const abortsBefore = aborts;
    const refusal = () => {
        if (abort) return;
        if (!settings.store.allowPress) return "pressing is turned off in the R08 Twin plugin settings";
        const role = roleCheck();
        if (role === "no") return `your account does not have the "${settings.store.controllerRole}" role`;
        if (role === "unknown") return `the "${settings.store.controllerRole}" role could not be checked`;
        if (aborts !== abortsBefore || !connected) return "stopped before the button was found";
        if (Date.now() - lastPress < COOLDOWN_MS) return "too soon after the last press";
    };
    const early = refusal();
    if (early) return early;
    lookForPanel();
    let button = locate(customId);
    if (typeof button === "string" && settings.store.channelId && (abort || settings.store.openChannel)) {
        button = await bringUp(customId, abort);
        // Things may have changed during the wait.
        const late = refusal();
        if (late) return late;
    }
    if (typeof button === "string") return button;
    if (button.disabled || button.getAttribute("aria-disabled") === "true") return "the button is disabled";
    const message = findMessage(messages(), customId);
    if (!abort && message && !showsLabel(message, customId, button)) return "the button is still waiting for the bot";
    lastPress = Date.now();
    button.click();
}

/** `/vote target:@you` in the voice channel of `streamKey`. */
async function vote(streamKey: string): Promise<string | undefined> {
    if (!settings.store.allowPress) return "pressing is turned off in the R08 Twin plugin settings";
    // Only an account that is seen to lack the role votes; one that has it, or cannot be checked, never does.
    const role = roleCheck();
    if (role === "yes") return `your account already has the "${settings.store.controllerRole}" role`;
    if (role !== "no") return `the "${settings.store.controllerRole}" role could not be checked`;
    const channel = streamChannel(streamKey, ROBOT_GUILD);
    if (!channel) return "the stream is not on the robot's server";
    const me = UserStore.getCurrentUser();
    if (!me) return "not logged in";
    if (Date.now() - lastVote < VOTE_COOLDOWN_MS) return "too soon after the last vote";
    lastVote = Date.now();
    try {
        const index = await RestAPI.get({ url: `/guilds/${ROBOT_GUILD}/application-command-index` });
        const found = findVote(index?.body?.application_commands, index?.body?.applications);
        if (typeof found === "string") return found;
        const body = voteRequest(found.command, found.option, me, {
            guild: ROBOT_GUILD, channel, session: AuthenticationStore.getSessionId(),
            nonce: SnowflakeUtils.fromTimestamp(Date.now()),
        });
        await RestAPI.post({ url: "/interactions", body });
    } catch (e: any) {
        return `Discord refused the vote: ${e?.body?.message ?? e?.message ?? e?.status ?? "unknown error"}`;
    }
}

/** A message the user typed in the app, to one of the channels whose chat the app is shown. */
async function say(channelId: string, text: string): Promise<string | undefined> {
    if (!settings.store.allowChat) return "sending chat is turned off in the R08 Twin plugin settings";
    if (!chatChannels().has(channelId)) return "that is not one of the robot's channels";
    const content = text.trim();
    if (!content) return "the message is empty";
    if (content.length > SAY_MOST) return `the message is longer than ${SAY_MOST} characters`;
    if (Date.now() - lastSay < SAY_COOLDOWN_MS) return "too soon after the last message";
    lastSay = Date.now();
    try {
        await sendMessage(channelId, { content });
    } catch (e: any) {
        return `Discord refused the message: ${e?.body?.message ?? e?.message ?? e?.status ?? "unknown error"}`;
    }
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
    } else if (data.type === "vote") {
        const error = await vote(String(data.stream ?? ""));
        send({ type: "vote_result", error: error ?? null });
    } else if (data.type === "say") {
        const error = await say(String(data.channel_id ?? ""), String(data.text ?? ""));
        send({ type: "say_result", error: error ?? null });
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
    pages().forEach(p => p.addEventListener("click", onClick, true)); // adding it again does nothing
    lookForPanel();
    stream.check(sendPicture);
    sendStatus();
    for (const id of chatChannels()) sendChat(messages(id));
}

async function stayConnected(me: object) {
    while (running === me) {
        // With several accounts open in tabs, each one runs this plugin. Those that are not on the
        // robot's server stay out of it.
        // The app lets a window that shows the panel take over from one that does not.
        lookForPanel();
        const panel = typeof locate(PANEL_PROBES.main) !== "string";
        if (GuildStore.getGuild(ROBOT_GUILD) && (await Native.open(portFor(UserStore.getCurrentUser()?.username, settings.store.accountPorts, settings.store.port), panel)) && running === me) {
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
    // Popped out windows have an Element class of their own.
    const target = event.target as Element | null;
    if (!event.isTrusted || !target?.closest || !connected) return;
    const customId = identify(messages(), target);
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
            if (message?.author?.bot) followPanel(message.channel_id, [message]);
            if (!optimistic && connected && chatChannels().has(message?.channel_id)) sendChat([message]);
        },
        MESSAGE_UPDATE({ message }: any) {
            if (message?.author?.bot) followPanel(message.channel_id, [message]);
        },
        MESSAGE_DELETE({ id, channelId }: any) {
            if (connected && chatChannels().has(channelId)) send({ type: "chat_deleted", id });
        },
    },

    start() {
        (FluxDispatcher as any).addInterceptor?.(instantButtons);
        running = {};
        statusTimer = setInterval(update, STATUS_MS);
        stayConnected(running);
    },

    stop() {
        const interceptors: unknown[] | undefined = (FluxDispatcher as any)._interceptors;
        const i = interceptors?.indexOf(instantButtons) ?? -1;
        if (i !== -1) interceptors!.splice(i, 1);
        running = undefined;
        connected = false;
        pages().forEach(p => p.removeEventListener("click", onClick, true));
        clearInterval(statusTimer);
        highlighted = undefined;
        drawHighlight();
        stream.watch(undefined, sendPicture);
        Native.close();
    },
});
