// @description Connects the R08 robot's button panels to the R08 Twin desktop app on this computer
// @version 1.0.0
// @author R08 Twin
// @permissions gateway discord http
// @platform desktop
/*
 * R08 Twin for Discord Phoenix with Sunbird: the port of the Equicord plugin (equicord-plugin/r08Twin).
 *
 * It talks to the app at 127.0.0.1 only, asking over HTTP again and again, as Sunbird plugins have no WebSocket. It
 * never reads your token: Discord requests go through Phoenix's own client. Phoenix draws its buttons natively, so
 * a press is not a click on the button but the request Discord sends when you click one, with the same fields, for
 * buttons listed in BUTTON_IDS only. `/vote` for yourself is sent the same way, as in the Equicord plugin. The stream's
 * picture cannot be had here: the optional capture plugin (r08-twin-capture.js) reads it with native code, or the app
 * shares the Discord window instead.
 *
 * Plain JavaScript in one file, without imports, as Sunbird installs it. QuickJS is not a browser: no DOM, no
 * setTimeout (phoenix.sleep instead). Tested with node: sunbird-plugin/test/.
 */

/** Every button this plugin will ever press or report. Keep in step with src/panel.rs and equicord-plugin/r08Twin/panel.ts. */
const BUTTON_IDS = new Set([
    "move:x_plus", "move:x_minus", "move:y_plus", "move:y_minus", "move:z_plus", "move:z_minus",
    "angle:xa_plus", "angle:xa_minus", "angle:ya_plus", "angle:ya_minus", "angle:za_plus", "angle:za_minus",
    "robot_step:plus", "robot_step:minus", "robot:abort",
    "move:up", "move:down", "move:left", "move:right", "zoom:in", "zoom:out",
    "reset_camera", "switch_camera", "cam_step:minus", "cam_step:plus",
    "robot_panel:abort", "robot_panel:collision_backup",
    "robot_panel:go_to_safe_j23", "robot_panel:go_to_safe_j1456",
]);
const ABORT_IDS = new Set(["robot:abort", "robot_panel:abort"]);
/** The robot's Discord server. Panels anywhere else are ignored. */
const ROBOT_GUILD = "990738288765698169";
/** One button that tells each panel apart. */
const PANEL_PROBES = { main: "move:x_plus", safe: "robot_panel:go_to_safe_j23" };

const PROTOCOL = 1;
const RECONNECT_MS = 3000;
const STATUS_MS = 500;
/** A floor against runaway presses. The app keeps the time the bot needs, which it can measure. */
const COOLDOWN_MS = 250;
const VOTE_COOLDOWN_MS = 10_000;
const SAY_COOLDOWN_MS = 2000;
const SAY_MOST = 2000;
/** How often the account's roles are asked for again. */
const ROLES_MS = 5 * 60_000;
/** Discord's numbers. */
const BUTTON = 2, LINK_STYLE = 5, MESSAGE_COMPONENT = 3, APPLICATION_COMMAND = 2;
const USER_OPTION = 6, STRING_OPTION = 3, MENTIONABLE_OPTION = 9;
const DISCORD_EPOCH = 1420070400000n;

const settings = phoenix.settings.define({
    allowPress: {
        type: "switch",
        title: "Let R08 Twin press panel buttons",
        description: "Off: it can only show the next button to press. Abort always works.",
        default: false,
    },
    controllerRole: {
        type: "text",
        title: "Role needed to move the robot",
        default: "Stream Controller",
    },
    port: {
        type: "number",
        title: "Port of the R08 Twin app on this computer",
        default: 42808,
    },
    accountPorts: {
        type: "text",
        title: "Other ports for some accounts",
        description: "e.g. \"myalt: 42809\". The app's Settings then switch between your accounts by port.",
        default: "",
    },
    allowChat: {
        type: "switch",
        title: "Let R08 Twin send chat",
        description: "Messages that you type in the app, to the robot's channel and the streams' channels. The app never writes one by itself.",
        default: false,
    },
    shareChat: {
        type: "switch",
        title: "Show chat in R08 Twin",
        description: "From the robot's channel and the streams' channels. It stays on this computer.",
        default: true,
    },
    picture: {
        type: "notice",
        title: "The stream's picture",
        description: "This plugin cannot pass on the picture of a stream. Add the optional R08 Twin capture plugin (r08-twin-capture.js, native code, Linux), or share the Discord window that shows it in R08 Twin's Setup tab.",
    },
});

// ---- Pure parts: the same as equicord-plugin/r08Twin/panel.ts, chat.ts, vote.ts and ports.ts. ----

/** Does the member have the role with this name? Capitals, spaces and symbols in names do not matter. */
function hasRole(wanted, roles, mine) {
    const plain = s => String(s ?? "").toLowerCase().replace(/[^\p{L}\p{N}]/gu, "");
    const ids = roles.filter(r => plain(wanted) && plain(r.name) === plain(wanted)).map(r => r.id);
    if (!ids.length || !mine) return "unknown";
    return ids.some(id => mine.includes(id)) ? "yes" : "no";
}

/** All buttons of a message in the order Discord draws them. Link buttons are kept (as "") to hold their place. */
function listButtons(components) {
    const out = [];
    for (const c of components ?? []) {
        if (c?.type === BUTTON) {
            out.push({
                customId: c.style === LINK_STYLE ? "" : c.custom_id ?? c.customId ?? "",
                label: c.label ?? "",
                disabled: !!c.disabled,
            });
        } else if (c) {
            out.push(...listButtons(c.components));
            if (c.accessory) out.push(...listButtons([c.accessory]));
        }
    }
    return out;
}

/** Newest bot message that contains `customId`. `messages` is oldest first. */
function findMessage(messages, customId) {
    for (let i = messages.length - 1; i >= 0; i--) {
        const m = messages[i];
        if (m?.author?.bot && listButtons(m.components).some(b => b.customId === customId)) return m;
    }
}

/** Visible text of a panel message: content, embeds and text components. The step size is in there. */
function messageText(message) {
    const parts = [message?.content];
    for (const e of message?.embeds ?? []) {
        parts.push(e.title, e.description);
        for (const f of e.fields ?? []) parts.push(`${f.name}: ${f.value}`);
        parts.push(e.footer?.text);
    }
    const walk = cs => {
        for (const c of cs ?? []) {
            if (typeof c?.content === "string") parts.push(c.content);
            walk(c?.components);
        }
    };
    walk(message?.components);
    return parts.filter(p => typeof p === "string" && p).join("\n").slice(0, 4000);
}

/** The port for this account: its own from "name: port" pairs, or the usual one. */
function portFor(account, pairs, usual) {
    for (const pair of String(pairs ?? "").split(/[,;\n]/)) {
        const [name, port] = pair.split(":").map(s => s.trim());
        const n = Number(port);
        if (name && account && name.toLowerCase() === account.toLowerCase() && Number.isInteger(n) && n > 0 && n < 65536)
            return n;
    }
    return usual;
}

/** Discord's message ids contain the time. */
const timeOf = id => Number((BigInt(id) >> 22n) + DISCORD_EPOCH);
/** A nonce as Discord makes them: an id for now. */
const nonceNow = () => ((BigInt(Date.now()) - DISCORD_EPOCH) << 22n).toString();

/** A message as the app's chat shows it; undefined if there is nothing to read. */
function toChat(message, names) {
    const { id, author } = message ?? {};
    if (!/^\d+$/.test(id ?? "") || !author?.id) return;
    const text = messageText(message)
        .replace(/<@!?(\d+)>/g, (_, user) => `@${names.user(user) ?? "someone"}`)
        .replace(/<#(\d+)>/g, (_, channel) => `#${names.channel(channel)}`)
        .replace(/<a?(:\w+:)\d+>/g, "$1");
    if (!text) return;
    return {
        id,
        channel: names.channel(message.channel_id),
        channel_id: String(message.channel_id ?? ""),
        author: names.user(author.id) ?? author.global_name ?? author.username ?? "",
        bot: !!author.bot,
        streamer: names.streaming(author.id),
        time: timeOf(id),
        text,
    };
}

/** The option of one `/vote` command that takes whom to vote for: `target`, or else one that takes a person. */
function whoOption(c) {
    const usable = (c.options ?? []).filter(o => [USER_OPTION, MENTIONABLE_OPTION, STRING_OPTION].includes(o.type));
    return usable.find(o => o.name === "target") ?? usable.find(o => o.type !== STRING_OPTION);
}

/** The robot's `/vote` among a server's commands (InviteLogger has one too), and its option for whom. */
function findVote(commands, apps = []) {
    const robots = apps.filter(a => /r08/i.test(a.name)).map(a => a.id);
    const votes = (commands?.filter(c => c.name === "vote" && (c.type ?? 1) === 1) ?? [])
        .sort((a, b) => Number(robots.includes(b.application_id)) - Number(robots.includes(a.application_id)));
    if (!votes.length) return "the server has no /vote command";
    for (const command of votes) {
        const option = whoOption(command);
        if (option) return { command, option };
    }
    const bare = votes.find(c => !c.options);
    if (bare) return { command: bare, option: { type: USER_OPTION, name: "target" } };
    return "/vote has no option for whom to vote for";
}

// ---- What the plugin knows. ----

const state = {
    /** Bot messages with panel buttons on the robot's server, by id. */
    panels: new Map(),
    /** Channels of the robot's server: id to name. */
    channels: new Map(),
    /** People seen: id to display name. */
    names: new Map(),
    /** Voice states on the robot's server: user id to { channel, streaming, roles, bot }. */
    voice: new Map(),
    /** The server's roles, and this account's. */
    roles: [],
    myRoles: undefined,
    rolesAt: 0,
    /** Gateway session of each signed-in account, for the requests a click makes. */
    sessions: new Map(),
    me: undefined,
    highlighted: undefined,
    highlightedIn: undefined,
    /** Nonces of this plugin's own presses, so they are not taken for yours. */
    ownNonces: new Set(),
    lastPress: 0,
    lastVote: 0,
    lastSay: 0,
    aborts: 0,
    connected: false,
    /** For the app, sent with the next ask. */
    outbox: [],
    /** Chat already sent: id to text. */
    chatSent: new Map(),
};

const remember = (key, value) => phoenix.storage.set(key, value);
const channelId = () => phoenix.storage.get("channelId") ?? "";

const names = {
    channel: id => state.channels.get(id) ?? "",
    user: id => state.names.get(id),
    streaming: id => state.voice.get(id)?.streaming === true,
};

function learnName(user, member) {
    if (!user?.id) return;
    // Without the member, a nickname on the server already known is kept.
    if (!member?.nick && state.names.has(user.id)) return;
    const name = member?.nick || user.global_name || user.username;
    if (name) state.names.set(user.id, name);
}

function learnChannels(channels) {
    for (const c of channels ?? []) if (c?.id) state.channels.set(c.id, c.name ?? "");
}

function learnVoice(v) {
    if (!v?.user_id || (v.guild_id && v.guild_id !== ROBOT_GUILD)) return;
    if (!v.channel_id) {
        state.voice.delete(v.user_id);
        return;
    }
    if (v.member) learnName(v.member.user, v.member);
    state.voice.set(v.user_id, {
        channel: v.channel_id,
        streaming: !!v.self_stream,
        roles: v.member?.roles,
        bot: !!v.member?.user?.bot,
    });
}

const onRobotServer = message =>
    message?.guild_id ? message.guild_id === ROBOT_GUILD : state.channels.has(message?.channel_id);

/** A bot message on the robot's server: keep it if it holds panel buttons. */
function learnMessage(message) {
    if (!message?.id || !message.author?.bot || !onRobotServer(message)) return;
    if (!listButtons(message.components).some(b => BUTTON_IDS.has(b.customId))) {
        state.panels.delete(message.id);
        return;
    }
    state.panels.set(message.id, message);
    // The controls move to another channel now and then: follow the newest jog panel.
    const main = findMessage(panelList(), PANEL_PROBES.main);
    if (main && main.channel_id !== channelId()) remember("channelId", main.channel_id);
    if (state.highlightedIn === message.id) accessory.update?.(message.id);
}

/** Panels, oldest first. */
const panelList = () => [...state.panels.values()].sort((a, b) => (BigInt(a.id) < BigInt(b.id) ? -1 : 1));

/** May this account use the robot? */
const roleCheck = () => hasRole(settings.controllerRole, state.roles, state.myRoles);

/** Others in a voice channel who have the role that moves the robot. Bots do not count. */
function otherControllers(channel) {
    const out = [];
    for (const [id, v] of state.voice) {
        if (v.channel !== channel || id === state.me?.id || v.bot) continue;
        if (hasRole(settings.controllerRole, state.roles, v.roles) === "yes") out.push(names.user(id) ?? id);
    }
    return out;
}

function streamList() {
    const out = [];
    for (const [owner, v] of state.voice) {
        if (!v.streaming) continue;
        out.push({
            key: `guild:${ROBOT_GUILD}:${v.channel}:${owner}`,
            name: names.user(owner) ?? "",
            channel: names.channel(v.channel),
            topic: "",
            watching: false,
            state: "",
            viewers: 0,
            controllers: otherControllers(v.channel),
        });
    }
    return out;
}

/** Channels whose chat the app may see. */
function chatChannels() {
    if (!settings.shareChat) return new Set();
    const ids = new Set([channelId()]);
    for (const v of state.voice.values()) if (v.streaming) ids.add(v.channel);
    ids.delete("");
    return ids;
}

const send = data => {
    if (state.connected) state.outbox.push(data);
};

function sendChat(message) {
    if (!state.connected || !chatChannels().has(message?.channel_id)) return;
    const chat = toChat(message, names);
    if (!chat || state.chatSent.get(chat.id) === chat.text) return;
    state.chatSent.delete(chat.id);
    state.chatSent.set(chat.id, chat.text);
    if (state.chatSent.size > 1000) state.chatSent.delete(state.chatSent.keys().next().value);
    send({ type: "chat", messages: [chat] });
}

function status() {
    const all = panelList();
    const main = findMessage(all, PANEL_PROBES.main);
    const session = state.me && state.sessions.get(state.me.id);
    let note = "";
    if (!main) note = "the panel was not found; open the robot's channel in Discord once";
    else if (settings.allowPress && !session) note = "click any button of the panel in Discord once, so that the plugin can press";
    return {
        type: "status",
        main: !!main,
        safe: !!findMessage(all, PANEL_PROBES.safe),
        can_press: !!settings.allowPress,
        role: roleCheck(),
        // A press is a request, so the panel need not be on screen; but where it is must be known.
        opens: false,
        text: main ? messageText(main) : "",
        note,
        streams: streamList(),
        video_note: "the Sunbird plugin cannot pass on the stream's picture; add the R08 Twin capture plugin, or share the Discord window in the app instead",
        account: state.me?.username ?? "",
    };
}

// ---- Discord. ----

const why = e => e?.message ?? String(e);

async function refreshRoles(force) {
    if (!force && Date.now() - state.rolesAt < ROLES_MS) return;
    state.rolesAt = Date.now();
    try {
        const roles = await phoenix.discord.get(`/guilds/${ROBOT_GUILD}/roles`);
        if (roles.ok) state.roles = roles.json();
        // Whichever of these a user's session may use: the last is what a profile shows.
        const me = state.me?.id;
        const asks = [`/users/@me/guilds/${ROBOT_GUILD}/member`];
        if (me) asks.push(`/guilds/${ROBOT_GUILD}/members/${me}`, `/users/${me}/profile?guild_id=${ROBOT_GUILD}`);
        for (const path of asks) {
            const r = await phoenix.discord.get(path);
            const body = r.ok ? r.json() : null;
            const roles = body?.roles ?? body?.guild_member?.roles;
            if (Array.isArray(roles)) {
                state.myRoles = roles;
                break;
            }
        }
    } catch (e) {
        phoenix.log.warn("R08 Twin: roles not read:", why(e));
    }
}

async function refreshChannels() {
    try {
        const r = await phoenix.discord.get(`/guilds/${ROBOT_GUILD}/channels`);
        if (r.ok) learnChannels(r.json());
    } catch (e) {
        phoenix.log.warn("R08 Twin: channels not read:", why(e));
    }
}

/** The panel channel's messages, once, when no panel is known: as Discord reads them when you open the channel. */
async function readPanelChannel() {
    const channel = channelId();
    if (!channel || findMessage(panelList(), PANEL_PROBES.main)) return;
    try {
        const r = await phoenix.discord.get(`/channels/${channel}/messages?limit=50`);
        if (r.ok) for (const m of r.json()) learnMessage(m);
    } catch (e) {
        phoenix.log.warn("R08 Twin: panel channel not read:", why(e));
    }
}

/** The body of a request Discord sent: JSON, or JSON in a form's `payload_json`. */
function requestBody(req) {
    const json = req.json();
    if (json) return json;
    const m = /name="payload_json"\r?\n(?:[^\r\n]*\r?\n)*?\r?\n([\s\S]*?)\r?\n--/.exec(req.body ?? "");
    try {
        return m ? JSON.parse(m[1]) : null;
    } catch {
        return null;
    }
}

/** A request Discord sends for an interaction: a click on a panel button by you is told to the app. */
function onInteraction(req) {
    const body = requestBody(req);
    if (!body) return;
    if (body.session_id && state.me) state.sessions.set(state.me.id, body.session_id);
    const customId = body.data?.custom_id;
    if (body.type !== MESSAGE_COMPONENT || !BUTTON_IDS.has(customId)) return;
    if (state.ownNonces.delete(String(body.nonce))) return;
    send({ type: "clicked", custom_id: customId });
}

/** The request a click on `button` of `message` makes. */
function clickRequest(message, customId, session, nonce) {
    return {
        type: MESSAGE_COMPONENT,
        nonce,
        guild_id: ROBOT_GUILD,
        channel_id: message.channel_id,
        message_flags: message.flags ?? 0,
        message_id: message.id,
        application_id: message.application_id ?? message.author.id,
        session_id: session,
        data: { component_type: BUTTON, custom_id: customId },
    };
}

async function press(customId) {
    if (!BUTTON_IDS.has(customId)) return "that is not a robot panel button";
    const abort = ABORT_IDS.has(customId);
    if (!abort) {
        if (!settings.allowPress) return "pressing is turned off in the R08 Twin plugin settings";
        const role = roleCheck();
        if (role === "no") return `your account does not have the "${settings.controllerRole}" role`;
        if (role === "unknown") return `the "${settings.controllerRole}" role could not be checked`;
    }
    const message = findMessage(panelList(), customId);
    if (!message) return "the panel was not found; open the robot's channel in Discord once";
    if (listButtons(message.components).find(b => b.customId === customId)?.disabled) return "the button is disabled";
    if (!abort && Date.now() - state.lastPress < COOLDOWN_MS) return "too soon after the last press";
    const session = state.me && state.sessions.get(state.me.id);
    if (!session) return "click any button of the panel in Discord once, so that the plugin can press";
    const nonce = nonceNow();
    state.ownNonces.add(nonce);
    state.lastPress = Date.now();
    try {
        const r = await phoenix.discord.post("/interactions", clickRequest(message, customId, session, nonce));
        if (!r.ok) return `Discord refused the press (${r.status})`;
    } catch (e) {
        return `Discord refused the press: ${why(e)}`;
    }
}

/** `/vote target:@you` in the voice channel of `streamKey`. */
async function vote(streamKey) {
    if (!settings.allowPress) return "pressing is turned off in the R08 Twin plugin settings";
    const role = roleCheck();
    if (role === "yes") return `your account already has the "${settings.controllerRole}" role`;
    if (role !== "no") return `the "${settings.controllerRole}" role could not be checked`;
    const [kind, guild, channel] = String(streamKey).split(":");
    if (kind !== "guild" || guild !== ROBOT_GUILD || !channel) return "the stream is not on the robot's server";
    const me = state.me;
    if (!me) return "not logged in";
    const session = state.sessions.get(me.id);
    if (!session) return "click any button of the panel in Discord once, so that the plugin can send /vote";
    if (Date.now() - state.lastVote < VOTE_COOLDOWN_MS) return "too soon after the last vote";
    state.lastVote = Date.now();
    try {
        const index = await phoenix.discord.get(`/guilds/${ROBOT_GUILD}/application-command-index`);
        const body = index.ok ? index.json() : {};
        const found = findVote(body.application_commands, body.applications);
        if (typeof found === "string") return found;
        const { command, option } = found;
        const r = await phoenix.discord.post("/interactions", {
            type: APPLICATION_COMMAND,
            application_id: command.application_id,
            guild_id: ROBOT_GUILD,
            channel_id: channel,
            session_id: session,
            nonce: nonceNow(),
            data: {
                version: command.version, id: command.id, name: command.name, type: 1,
                options: [{ type: option.type, name: option.name, value: option.type === STRING_OPTION ? `<@${me.id}>` : me.id }],
                application_command: command,
                attachments: [],
            },
        });
        if (!r.ok) return `Discord refused the vote (${r.status})`;
    } catch (e) {
        return `Discord refused the vote: ${why(e)}`;
    }
}

/** A message the user typed in the app, to one of the channels whose chat the app is shown. */
async function say(channel, text) {
    if (!settings.allowChat) return "sending chat is turned off in the R08 Twin plugin settings";
    if (!chatChannels().has(channel)) return "that is not one of the robot's channels";
    const content = String(text).trim();
    if (!content) return "the message is empty";
    if (content.length > SAY_MOST) return `the message is longer than ${SAY_MOST} characters`;
    if (Date.now() - state.lastSay < SAY_COOLDOWN_MS) return "too soon after the last message";
    state.lastSay = Date.now();
    try {
        const r = await phoenix.discord.post(`/channels/${channel}/messages`, { content, nonce: nonceNow(), tts: false });
        if (!r.ok) return `Discord refused the message (${r.status})`;
    } catch (e) {
        return `Discord refused the message: ${why(e)}`;
    }
}

/** The next button to press, as a line under the panel, since Phoenix's own buttons cannot be outlined. */
function highlight(customId) {
    const before = state.highlightedIn;
    state.highlighted = BUTTON_IDS.has(customId) ? customId : undefined;
    state.highlightedIn = state.highlighted ? findMessage(panelList(), state.highlighted)?.id : undefined;
    for (const id of new Set([before, state.highlightedIn])) if (id) accessory.update?.(id);
}

const accessory = phoenix.ui.addMessageAccessory({
    placement: "content",
    render(ctx) {
        if (!state.highlighted || ctx.messageId !== state.highlightedIn) return null;
        const label = listButtons(state.panels.get(ctx.messageId)?.components).find(b => b.customId === state.highlighted)?.label;
        return { text: `▶ R08 Twin: press ${label || state.highlighted} next`, color: 0xfff2c230 };
    },
});

async function onAppMessage(data) {
    if (data?.type === "press") {
        if (ABORT_IDS.has(data.custom_id)) state.aborts++;
        const error = await press(String(data.custom_id));
        send({ type: "press_result", id: data.id, error: error ?? null });
    } else if (data?.type === "vote") {
        const error = await vote(String(data.stream ?? ""));
        send({ type: "vote_result", error: error ?? null });
    } else if (data?.type === "say") {
        const error = await say(String(data.channel_id ?? ""), String(data.text ?? ""));
        send({ type: "say_result", error: error ?? null });
    } else if (data?.type === "highlight") {
        highlight(data.custom_id);
    }
    // "watch": the picture comes from the app's own screen capture.
}

// ---- Gateway. ----

const event = (...names) => {
    for (const n of names) {
        const sig = phoenix.gateway?.[n];
        if (sig) return sig;
    }
};
const listen = (sig, fn) => {
    if (sig) phoenix.on(sig, payload => {
        try {
            fn(payload);
        } catch (e) {
            phoenix.log.error("R08 Twin:", why(e));
        }
    });
};

listen(event("ready", "READY"), ready => {
    if (ready?.user?.id && ready.session_id) state.sessions.set(ready.user.id, ready.session_id);
    for (const g of ready?.guilds ?? []) if (g?.id === ROBOT_GUILD) learnGuild(g);
});
function learnGuild(guild) {
    if (guild?.id !== ROBOT_GUILD) return;
    learnChannels(guild.channels);
    if (Array.isArray(guild.roles)) state.roles = guild.roles;
    for (const m of guild.members ?? []) {
        learnName(m.user, m);
        if (m.user?.id === state.me?.id && m.roles) state.myRoles = m.roles;
    }
    for (const v of guild.voice_states ?? []) learnVoice({ ...v, guild_id: ROBOT_GUILD });
}
listen(event("guildCreate", "GUILD_CREATE"), learnGuild);
listen(event("messageCreate", "MESSAGE_CREATE"), m => {
    learnName(m?.author, m?.member);
    if (m?.author?.id === state.me?.id && m?.guild_id === ROBOT_GUILD && m.member?.roles) state.myRoles = m.member.roles;
    learnMessage(m);
    sendChat(m);
});
listen(event("messageUpdate", "MESSAGE_UPDATE"), m => {
    learnMessage(m);
    sendChat(m);
});
listen(event("messageDelete", "MESSAGE_DELETE"), d => {
    state.panels.delete(d?.id);
    if (chatChannels().has(d?.channel_id)) send({ type: "chat_deleted", id: d.id });
});
listen(event("voiceStateUpdate", "VOICE_STATE_UPDATE"), learnVoice);
listen(event("guildMemberUpdate", "GUILD_MEMBER_UPDATE"), m => {
    if (m?.guild_id !== ROBOT_GUILD) return;
    learnName(m.user, m);
    if (m.user?.id === state.me?.id) state.myRoles = m.roles;
});
listen(event("guildRoleUpdate", "GUILD_ROLE_UPDATE", "guildRoleCreate", "GUILD_ROLE_CREATE"), () => {
    state.rolesAt = 0;
});

phoenix.discord.onRequest({ method: "POST", pathPrefix: "/interactions" }, req => {
    try {
        onInteraction(req);
    } catch (e) {
        phoenix.log.error("R08 Twin:", why(e));
    }
});
// When you open a channel, Discord reads its messages: the panel is among them.
phoenix.discord.onResponse({ method: "GET", pathIncludes: "/messages" }, res => {
    try {
        const list = res.status === 200 ? res.json() : null;
        if (Array.isArray(list)) for (const m of list) learnMessage(m);
    } catch (e) {
        phoenix.log.error("R08 Twin:", why(e));
    }
});

// ---- The app. ----

let alive = {};
phoenix.onUnload(() => {
    alive = undefined;
});
phoenix.onAccountSwitch?.(() => {
    state.me = undefined;
    state.myRoles = undefined;
    state.rolesAt = 0;
});

function randomId() {
    let s = "";
    for (let i = 0; i < 4; i++) s += Math.floor(Math.random() * 0x100000000).toString(16);
    return s;
}

/** Asks the app again and again while it answers; then waits a little and starts again. */
async function stayConnected(me) {
    while (alive === me) {
        try {
            state.me = (await phoenix.discord.me()) ?? undefined;
        } catch {
            state.me = undefined;
        }
        const port = portFor(state.me?.username, settings.accountPorts, settings.port);
        const session = randomId();
        state.connected = true;
        state.outbox = [{ type: "hello", protocol: PROTOCOL }];
        state.chatSent = new Map();
        let first = true, statusAt = 0;
        while (alive === me && port === portFor(state.me?.username, settings.accountPorts, settings.port)) {
            if (Date.now() - statusAt >= STATUS_MS) {
                state.outbox.push(status());
                statusAt = Date.now();
            }
            const messages = state.outbox;
            state.outbox = [];
            let answer;
            try {
                const r = await phoenix.fetch(`http://127.0.0.1:${port}/sunbird`, {
                    method: "POST",
                    headers: { "X-R08-Twin": "1", "Content-Type": "application/json" },
                    body: { session, panel: !!findMessage(panelList(), PANEL_PROBES.main), messages },
                });
                if (!r.ok) {
                    if (r.status !== 409) phoenix.log.warn(`R08 Twin: the app answered ${r.status}: ${r.text()}`);
                    break;
                }
                answer = r.json();
            } catch {
                break;
            }
            if (first) {
                first = false;
                // Once connected: what the app needs that the gateway may have sent before the plugin started.
                await Promise.all([refreshChannels(), refreshRoles(true)]);
                await readPanelChannel();
            }
            refreshRoles(false);
            // Presses and the like wait for Discord; asking goes on meanwhile.
            for (const m of answer?.messages ?? []) onAppMessage(m);
        }
        state.connected = false;
        state.outbox = [];
        highlight(undefined);
        if (alive === me) await phoenix.sleep(RECONNECT_MS);
    }
}

stayConnected(alive);
