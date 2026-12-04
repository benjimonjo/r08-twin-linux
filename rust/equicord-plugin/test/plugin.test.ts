// Runs the real index.ts with stand-ins for Equicord, the page and the socket.
import assert from "node:assert/strict";
import { registerHooks } from "node:module";
import { test } from "node:test";

const g = globalThis as any;
const stubs: Record<string, string> = {
    "@api/Settings": `export const definePluginSettings = d => ({
        store: globalThis.store = Object.fromEntries(Object.entries(d).map(([k, v]) => [k, v.default])) });`,
    "@utils/types": "export default p => p; export const OptionType = {};",
    "@webpack/common": `export const MessageStore = { getMessages: id => ({ toArray: () => globalThis.messages[id] ?? [] }) };
        export const ChannelStore = { getChannel: id => globalThis.channels[id] };
        export const GuildStore = { getGuild: () => globalThis.guild };
        export const SelectedChannelStore = { getChannelId: () => globalThis.openId };
        export const ApplicationStreamingStore = {
            getAllApplicationStreams: () => globalThis.streams,
            getActiveStreamForStreamKey: () => ({ state: "ACTIVE" }),
            getViewerIds: () => ["1", "2"],
        };
        export const ChannelStatusStore = { getChannelStatus: () => "Robot time" };
        export const GuildMemberStore = { getNick: () => null };
        export const UserStore = { getUser: id => ({ username: "user" + id }) };
        export const ChannelRouter = { transitionToChannel: id => globalThis.openChannel(id) };`,
    "@webpack": `export const findStoreLazy = () => ({ getStreamId: (...a) => globalThis.videoId(...a) });
        export const findByCodeLazy = () => id => globalThis.openVideo(id);`,
    "./style.css": "",
};
registerHooks({
    resolve(name, context, next) {
        if (/^\.\/(panel|chat|stream|picture)$/.test(name)) return next(name + ".ts", context);
        return name in stubs ? { url: `stub:${name}`, shortCircuit: true } : next(name, context);
    },
    load(url, context, next) {
        return url.startsWith("stub:")
            ? { format: "module", source: stubs[url.slice(5)], shortCircuit: true }
            : next(url, context);
    },
});

const GUILD = "990738288765698169";
const IDS = ["move:x_plus", "robot:abort"];
const LABELS = ["X+", "Abort"];
let visible = true;
const clicks: string[] = [];
const box: any = { id: "message-accessories-10" };
class FakeElement {
    classes = new Set<string>();
    classList = { add: (c: string) => this.classes.add(c), remove: (c: string) => this.classes.delete(c) };
    disabled = false;
    textContent: string;
    constructor(label: string) { this.textContent = label; }
    getAttribute() { return null; }
    closest(s: string) { return s === "button" ? this : box; }
    click() { clicks.push(this.textContent); }
}
const buttons = LABELS.map(l => new FakeElement(l));
box.querySelectorAll = () => buttons;
let onClick: (e: any) => void;
Object.assign(g, {
    Element: FakeElement,
    HTMLElement: FakeElement,
    document: {
        getElementById: (id: string) => (visible && id === box.id ? box : null),
        querySelectorAll: () => buttons.filter(b => b.classes.has("r08-next")),
        addEventListener: (_: string, f: any) => (onClick = f),
        removeEventListener() {},
    },
    guild: {},
    openId: "5",
    channels: {
        5: { name: "robot", guild_id: GUILD }, 2: { name: "stream", guild_id: GUILD }, 6: { name: "new", guild_id: GUILD },
        99: { name: "other server", guild_id: "8" },
    },
    streams: [{ guildId: GUILD, channelId: "2", ownerId: "3" }, { guildId: "8", channelId: "2", ownerId: "4" }],
    videoId: (owner: string, guild: string, kind: string) => `${owner} ${guild} ${kind}`,
    window: g,
    messages: { 5: [{
        id: "10", channel_id: "5", author: { id: "9", bot: true }, content: "Step: 5 in",
        components: [{ type: 1, components: IDS.map((customId, i) => ({ type: 2, style: 1, customId, label: LABELS[i] })) }],
    }] },
    openChannel: () => (visible = true),
});
const sent: any[] = [];
const opened: any[] = [];
const pictures: Uint8Array[] = [];
let closed = 0;
let deliver: (texts: string[] | null) => void;
g.VencordNative = { pluginHelpers: { R08Twin: {
    open: async (...args: any[]) => !!opened.push(args),
    receive: () => new Promise(r => (deliver = r)),
    send: async (s: string) => void sent.push(JSON.parse(s)),
    picture: async (d: Uint8Array) => void pictures.push(d),
    close: async () => void closed++,
} } };
const tick = () => new Promise(r => setTimeout(r, 5));

const plugin: any = (await import("../r08Twin/index.ts")).default;

test("plugin behaviour", async t => {
    plugin.start();
    await tick();
    const ask = async (data: any) => {
        sent.length = 0;
        deliver([JSON.stringify(data)]);
        for (let i = 0; i < 300 && !sent.some(m => m.type === "press_result"); i++) {
            await tick();
            if (data.type !== "press") return;
        }
        return sent.find(m => m.type === "press_result")?.error;
    };
    const press = (custom_id: string) => ask({ type: "press", id: 1, custom_id });

    await t.test("connects and reports the panel", () => {
        assert.deepEqual(opened, [[42808, true]]);
        assert.deepEqual(sent, [
            { type: "hello", protocol: 1 },
            {
                type: "status", main: true, safe: false, can_press: false, text: "Step: 5 in", note: "", video_note: "",
                streams: [{
                    key: `guild:${GUILD}:2:3`, name: "user3", channel: "stream", topic: "Robot time", watching: true,
                    state: "ACTIVE", viewers: 2,
                }],
            },
            {
                type: "chat", messages: [{
                    id: "10", channel: "robot", author: "user9", bot: true, streamer: false, time: 1420070400000,
                    text: "Step: 5 in",
                }],
            },
        ]);
    });
    await t.test("does not press until allowed, except Abort", async () => {
        assert.match(await press("move:x_plus"), /turned off/);
        assert.deepEqual(clicks, []);
        assert.equal(await press("robot:abort"), null);
        assert.deepEqual(clicks.splice(0), ["Abort"]);
    });
    await t.test("keeps the bot's cooldown and never presses other buttons", async () => {
        g.store.allowPress = true;
        assert.match(await press("move:x_plus"), /too soon/);
        await new Promise(r => setTimeout(r, 1050));
        assert.equal(await press("move:x_plus"), null);
        assert.match(await press("delete:everything"), /not a robot/);
        assert.deepEqual(clicks.splice(0), ["X+"]);
    });
    await t.test("does not press a button that is still waiting, and says why a panel is missing", async () => {
        await new Promise(r => setTimeout(r, 1050));
        buttons[0].textContent = "";
        assert.match(await press("move:x_plus"), /waiting for the bot/);
        buttons[0].textContent = "X+";
        visible = false;
        assert.match(await press("move:x_plus"), /not on screen/);
        visible = true;
        assert.deepEqual(clicks, []);
    });
    await t.test("opens the channel for Abort", async () => {
        visible = false;
        assert.equal(await press("robot:abort"), null);
        assert.deepEqual(clicks.splice(0), ["Abort"]);
    });
    await t.test("highlights one button", async () => {
        await ask({ type: "highlight", custom_id: "move:x_plus" });
        assert.deepEqual(buttons.map(b => b.classes.has("r08-next")), [true, false]);
        await ask({ type: "highlight", custom_id: null });
        assert.deepEqual(buttons.map(b => b.classes.has("r08-next")), [false, false]);
    });
    await t.test("reports real clicks but not its own", () => {
        sent.length = 0;
        onClick({ isTrusted: false, target: buttons[0] });
        onClick({ isTrusted: true, target: buttons[0] });
        assert.deepEqual(sent, [{ type: "clicked", custom_id: "move:x_plus" }]);
    });
    await t.test("follows the panel to another channel", async () => {
        const look = async (id: string, panel: string) => {
            g.openId = id;
            g.messages[id] = [{ ...g.messages[5][0], id: panel, channel_id: id }];
            box.id = `message-accessories-${panel}`;
            await new Promise(r => setTimeout(r, 550));
            return [g.store.channelId, g.store.panelId];
        };
        assert.deepEqual([g.store.channelId, g.store.panelId], ["5", "10"]);
        assert.deepEqual(await look("99", "30"), ["5", "10"], "another server");
        assert.deepEqual(await look("6", "20"), ["6", "20"]);
        await new Promise(r => setTimeout(r, 1050));
        assert.equal(await press("move:x_plus"), null);
        assert.deepEqual(clicks.splice(0), ["X+"]);
        assert.deepEqual(await look("5", "10"), ["6", "20"], "the panel left behind in the old channel");
        g.messages[6] = [{ id: "21", author: { id: "3" }, content: "moved back" }];
        assert.deepEqual(await look("5", "10"), ["5", "10"], "the newer panel is gone");
    });
    await t.test("passes on chat from the robot's channels only, if allowed", () => {
        const create = (id: string, channel_id: string) => {
            sent.length = 0;
            plugin.flux.MESSAGE_CREATE({ message: { id, channel_id, content: "hi", author: { id: "3" } } });
            return sent.map(m => m.messages[0].id);
        };
        assert.deepEqual(create("20", "2"), ["20"]);
        assert.deepEqual(create("21", "99"), [], "a private chat");
        g.store.shareChat = false;
        assert.deepEqual(create("22", "2"), []);
        g.store.shareChat = true;
    });
    await t.test("reads the stream's video only while the app wants it", async () => {
        let give: (r: any) => void = () => { };
        let open = 0;
        g.openVideo = (id: string) => {
            assert.equal(id, `3 ${GUILD} stream`);
            open++;
            return { stream: { getVideoTracks: () => [{}] }, release: () => open-- };
        };
        g.MediaStreamTrackProcessor = class {
            readable = { getReader: () => ({
                read: () => new Promise(r => (give = r)),
                cancel: async () => give({ done: true }),
            }) };
        };
        g.OffscreenCanvas = class {
            w: number;
            h: number;
            constructor(w: number, h: number) { this.w = w; this.h = h; }
            getContext() { return { drawImage() { }, getImageData: () => ({ data: new Uint8Array(this.w * this.h * 4).fill(7) }) }; }
        };
        let closedFrames = 0;
        const frame = () => give({ value: { displayWidth: 8, displayHeight: 6, close: () => closedFrames++ } });
        await ask({ type: "watch", stream: `guild:${GUILD}:2:3`, fps: 5, size: null, regions: [[1, 2, 3, 1]] });
        assert.equal(open, 1);
        frame(); await tick();
        frame(); await tick(); // too soon for 5 per second
        assert.equal(closedFrames, 2);
        assert.equal(pictures.length, 1);
        assert.deepEqual([...new Uint32Array(pictures[0].buffer, 0, 7)], [8, 6, 1, 1, 2, 3, 1]);
        assert.equal(pictures[0].length, 7 * 4 + 3 * 4);
        await ask({ type: "watch", stream: null });
        await tick();
        assert.equal(open, 0);
    });
    plugin.stop();
    assert.equal(closed, 1);

    await t.test("does not connect from an account that is not on the server", () => {
        g.guild = undefined;
        plugin.start();
        assert.equal(opened.length, 1);
        plugin.stop();
    });
});
