// Run with: node --test sunbird-plugin/test/
// The plugin, run in a stand-in for Sunbird's `phoenix` object, talking to a stand-in for the app.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";
import vm from "node:vm";

const CODE = readFileSync(new URL("../r08-twin.js", import.meta.url), "utf8");
const GUILD = "990738288765698169";
const ME = { id: "111", username: "me" };

const btn = (custom_id, label, extra = {}) => ({ type: 2, style: 1, custom_id, label, ...extra });
const row = (...components) => ({ type: 1, components });
const panel = (id, channel_id, ...components) => ({
    id, channel_id, guild_id: GUILD, author: { id: "900", bot: true, username: "R08" }, application_id: "900",
    flags: 0, content: "Robot Jog controls\nStep size: **5 in / 22.5°**", embeds: [], components,
});
const MAIN = panel("1000", "50", row(btn("move:x_plus", "X+"), btn("move:y_plus", "Y+", { disabled: true })), row(btn("robot:abort", "Abort")));

/** Sunbird's `phoenix`, enough of it, and what the plugin did with it. */
function sunbird({ roles = [{ id: "r1", name: "Stream Controller" }], myRoles = ["r1"], allowPress = false } = {}) {
    const listeners = {}, gateway = {}, posts = [], asks = [], toApp = [], requests = [], responses = [];
    let accessory, unload;
    const storage = new Map();
    const reply = (status, body) => ({ status, ok: status < 300, json: () => body, text: () => JSON.stringify(body) });
    for (const n of ["ready", "guildCreate", "messageCreate", "messageUpdate", "messageDelete", "VOICE_STATE_UPDATE"])
        gateway[n] = { n };
    const phoenix = {
        gateway,
        on: (sig, fn) => (listeners[sig.n] = fn),
        settings: {
            define: schema => ({ ...Object.fromEntries(Object.entries(schema).map(([k, v]) => [k, v.default])), allowPress }),
        },
        storage: { get: k => storage.get(k), set: (k, v) => storage.set(k, v), delete: k => storage.delete(k), keys: () => [...storage.keys()] },
        log: { debug() { }, info() { }, warn() { }, error: (...a) => console.error(...a) },
        ui: { addMessageAccessory: o => (accessory = Object.assign(() => { }, { render: o.render, update() { } })) },
        onUnload: fn => (unload = fn),
        sleep: ms => new Promise(r => setTimeout(r, Math.min(ms, 20))),
        discord: {
            me: async () => ME,
            get: async path => {
                if (path.endsWith("/roles")) return reply(200, roles);
                if (path.includes("/member")) return reply(200, { roles: myRoles });
                if (path.endsWith("/channels")) return reply(200, [{ id: "50", name: "robot" }, { id: "60", name: "stream" }]);
                if (path.includes("/messages")) return reply(200, [MAIN]);
                if (path.includes("application-command-index"))
                    return reply(200, {
                        applications: [{ id: "900", name: "R08 bot" }, { id: "7", name: "InviteLogger" }],
                        application_commands: [
                            { id: "c7", application_id: "7", version: "1", name: "vote", options: [{ type: 6, name: "user" }] },
                            { id: "c9", application_id: "900", version: "2", name: "vote", options: [{ type: 6, name: "target" }] },
                        ],
                    });
                return reply(404, {});
            },
            post: async (path, body) => {
                // Copied out of the plugin's own realm, so that deep equality holds.
                posts.push(JSON.parse(JSON.stringify({ path, body })));
                return reply(204, null);
            },
            onRequest: (f, fn) => requests.push(fn),
            onResponse: (f, fn) => responses.push(fn),
        },
        async fetch(url, init) {
            asks.push(JSON.parse(JSON.stringify({ url, body: init.body, headers: init.headers })));
            await new Promise(r => setTimeout(r, 5));
            return reply(200, { messages: toApp.splice(0) });
        },
    };
    vm.runInNewContext(CODE, { phoenix, console, Date, Math, BigInt });
    const sent = () => asks.flatMap(a => a.body.messages);
    const until = async (what, ms = 2000) => {
        for (let t = 0; t < ms; t += 5) {
            if (what()) return;
            await new Promise(r => setTimeout(r, 5));
        }
        assert.fail("timed out");
    };
    return {
        phoenix, listeners, posts, asks, toApp, sent, until, storage,
        accessory: () => accessory,
        click: body => requests.forEach(fn => fn({ method: "POST", path: "/interactions", body: JSON.stringify(body), json: () => body })),
        stop: () => unload(),
    };
}

test("connects to the app, says hello and finds the panel by itself", async () => {
    const s = sunbird();
    s.storage.set("channelId", "50");
    await s.until(() => s.sent().some(m => m.type === "status" && m.main));
    const first = s.asks[0];
    assert.equal(first.url, "http://127.0.0.1:42808/sunbird");
    assert.equal(first.headers["X-R08-Twin"], "1");
    assert.deepEqual(first.body.messages[0], { type: "hello", protocol: 1 });
    const status = s.sent().filter(m => m.type === "status").at(-1);
    assert.equal(status.role, "yes");
    assert.match(status.text, /Step size/);
    assert.equal(status.can_press, false);
    assert.match(status.video_note, /share the Discord window/);
    s.stop();
});

test("a panel the bot posts anywhere on the server is followed", async () => {
    const s = sunbird();
    await s.until(() => s.asks.length > 2);
    s.listeners.messageCreate(panel("2000", "60", row(btn("move:x_plus", "X+"))));
    assert.equal(s.storage.get("channelId"), "60");
    // Not from another server.
    s.listeners.messageCreate({ ...panel("3000", "70", row(btn("move:x_plus", "X+"))), guild_id: "1" });
    assert.equal(s.storage.get("channelId"), "60");
    s.stop();
});

test("presses nothing while pressing is turned off", async () => {
    const s = sunbird();
    s.storage.set("channelId", "50");
    await s.until(() => s.sent().some(m => m.type === "status" && m.main));
    s.toApp.push({ type: "press", id: 1, custom_id: "move:x_plus" });
    await s.until(() => s.sent().some(m => m.type === "press_result"));
    assert.match(s.sent().find(m => m.type === "press_result").error, /turned off/);
    assert.equal(s.posts.length, 0);
    s.stop();
});

test("pressing, end to end", async () => {
    const s = sunbirdAllowing();
    s.storage.set("channelId", "50");
    await s.until(() => s.sent().some(m => m.type === "status" && m.main));
    // Without a session, it asks for one click first.
    s.toApp.push({ type: "press", id: 1, custom_id: "move:x_plus" });
    await s.until(() => s.sent().some(m => m.type === "press_result" && m.id === 1));
    assert.match(s.sent().find(m => m.id === 1).error, /click any button/);

    // Your click: told to the app, and its session kept.
    s.click({ type: 3, nonce: "5", session_id: "sess", data: { component_type: 2, custom_id: "move:y_plus" } });
    await s.until(() => s.sent().some(m => m.type === "clicked"));
    assert.equal(s.sent().find(m => m.type === "clicked").custom_id, "move:y_plus");

    s.toApp.push({ type: "press", id: 2, custom_id: "move:x_plus" });
    await s.until(() => s.sent().some(m => m.type === "press_result" && m.id === 2));
    assert.equal(s.sent().find(m => m.id === 2).error, null);
    const [{ path, body }] = s.posts;
    assert.equal(path, "/interactions");
    assert.equal(body.type, 3);
    assert.equal(body.session_id, "sess");
    assert.equal(body.message_id, "1000");
    assert.equal(body.channel_id, "50");
    assert.equal(body.application_id, "900");
    assert.deepEqual(body.data, { component_type: 2, custom_id: "move:x_plus" });
    // The press, seen going out, is not taken for yours.
    const clicked = s.sent().filter(m => m.type === "clicked").length;
    s.click(body);
    await new Promise(r => setTimeout(r, 30));
    assert.equal(s.sent().filter(m => m.type === "clicked").length, clicked);

    // A disabled button, and one that is not the robot's, are not pressed.
    s.toApp.push({ type: "press", id: 3, custom_id: "move:y_plus" }, { type: "press", id: 4, custom_id: "ban:everyone" });
    await s.until(() => s.sent().some(m => m.id === 4));
    assert.match(s.sent().find(m => m.id === 3).error, /disabled/);
    assert.match(s.sent().find(m => m.id === 4).error, /not a robot panel button/);
    assert.equal(s.posts.length, 1);
    s.stop();
});

test("without the role nothing but Abort is pressed", async () => {
    const s = sunbirdAllowing({ myRoles: [] });
    s.storage.set("channelId", "50");
    await s.until(() => s.sent().some(m => m.type === "status" && m.main));
    s.click({ type: 3, session_id: "sess", data: { custom_id: "move:x_plus" } });
    s.toApp.push({ type: "press", id: 1, custom_id: "move:x_plus" }, { type: "press", id: 2, custom_id: "robot:abort" });
    await s.until(() => s.sent().some(m => m.id === 2));
    assert.match(s.sent().find(m => m.id === 1).error, /does not have/);
    assert.equal(s.sent().find(m => m.id === 2).error, null);
    assert.deepEqual(s.posts.map(p => p.body.data.custom_id), ["robot:abort"]);
    s.stop();
});

test("the next button is shown under the panel", async () => {
    const s = sunbird();
    s.storage.set("channelId", "50");
    await s.until(() => s.sent().some(m => m.type === "status" && m.main));
    s.toApp.push({ type: "highlight", custom_id: "move:x_plus" });
    await s.until(() => s.accessory().render({ messageId: "1000" }));
    assert.match(s.accessory().render({ messageId: "1000" }).text, /press X\+ next/);
    assert.equal(s.accessory().render({ messageId: "999" }), null);
    s.toApp.push({ type: "highlight", custom_id: null });
    await s.until(() => !s.accessory().render({ messageId: "1000" }));
    s.stop();
});

test("votes for itself with the robot's /vote, not InviteLogger's", async () => {
    const s = sunbirdAllowing({ myRoles: [] });
    await s.until(() => s.asks.length > 2);
    s.listeners.ready({ user: ME, session_id: "sess" });
    s.toApp.push({ type: "vote", stream: `guild:${GUILD}:60:222` });
    await s.until(() => s.sent().some(m => m.type === "vote_result"));
    assert.equal(s.sent().find(m => m.type === "vote_result").error, null);
    const { body } = s.posts[0];
    assert.equal(body.type, 2);
    assert.equal(body.application_id, "900");
    assert.equal(body.channel_id, "60");
    assert.deepEqual(body.data.options, [{ type: 6, name: "target", value: "111" }]);
    s.stop();
});

test("streams and chat on the robot's server reach the app", async () => {
    const s = sunbird();
    s.storage.set("channelId", "50");
    await s.until(() => s.sent().some(m => m.type === "status" && m.main));
    s.listeners.VOICE_STATE_UPDATE({
        guild_id: GUILD, channel_id: "60", user_id: "222", self_stream: true,
        member: { nick: "Streamer", roles: [], user: { id: "222", username: "s" } },
    });
    s.listeners.VOICE_STATE_UPDATE({
        guild_id: GUILD, channel_id: "60", user_id: "333", self_stream: false,
        member: { nick: "Helper", roles: ["r1"], user: { id: "333", username: "h" } },
    });
    await s.until(() => s.sent().some(m => m.type === "status" && m.streams.length));
    const stream = s.sent().filter(m => m.type === "status").at(-1).streams[0];
    assert.deepEqual(
        { key: stream.key, name: stream.name, channel: stream.channel, controllers: stream.controllers },
        { key: `guild:${GUILD}:60:222`, name: "Streamer", channel: "stream", controllers: ["Helper"] }
    );
    s.listeners.messageCreate({ id: "4194304000", channel_id: "60", guild_id: GUILD, author: { id: "222", username: "s" }, content: "hi <@333>", embeds: [], components: [] });
    s.listeners.messageCreate({ id: "4194304001", channel_id: "99", guild_id: GUILD, author: { id: "222", username: "s" }, content: "elsewhere", embeds: [], components: [] });
    await s.until(() => s.sent().some(m => m.type === "chat"));
    const chats = s.sent().filter(m => m.type === "chat").flatMap(m => m.messages);
    assert.deepEqual(chats.map(c => [c.text, c.author, c.streamer, c.channel]), [["hi @Helper", "Streamer", true, "stream"]]);
    s.stop();
});

test("stops asking when turned off", async () => {
    const s = sunbird();
    await s.until(() => s.asks.length > 1);
    s.stop();
    await new Promise(r => setTimeout(r, 50));
    const n = s.asks.length;
    await new Promise(r => setTimeout(r, 100));
    assert.ok(s.asks.length <= n + 1);
});

test("keeps the same buttons as the Equicord plugin", () => {
    const ids = src => new Set([...src.matchAll(/"((?:move|angle|robot_step|robot|zoom|cam_step|robot_panel):[a-z0-9_]+|reset_camera|switch_camera)"/g)].map(m => m[1]));
    const equicord = readFileSync(new URL("../../equicord-plugin/r08Twin/panel.ts", import.meta.url), "utf8");
    const mine = CODE.slice(CODE.indexOf("const BUTTON_IDS"), CODE.indexOf("const ABORT_IDS"));
    const theirs = equicord.slice(equicord.indexOf("export const BUTTON_IDS"), equicord.indexOf("export const ABORT_IDS"));
    assert.deepEqual(ids(mine), ids(theirs));
    assert.equal(ids(mine).size, 29);
});

/** With "Let R08 Twin press panel buttons" on. */
const sunbirdAllowing = options => sunbird({ ...options, allowPress: true });
