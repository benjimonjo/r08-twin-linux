// Runs the real index.ts with stand-ins for Equicord, the page and the socket.
import assert from "node:assert/strict";
import { registerHooks } from "node:module";
import { test } from "node:test";

const g = globalThis as any;
const stubs: Record<string, string> = {
    "@api/Settings": `export const definePluginSettings = d => ({
        store: globalThis.store = Object.fromEntries(Object.entries(d).map(([k, v]) => [k, v.default])) });`,
    "@utils/types": "export default p => p; export const OptionType = {};",
    "@webpack/common": `export const MessageStore = { getMessages: () => ({ toArray: () => globalThis.messages }) };
        export const ChannelRouter = { transitionToChannel: id => globalThis.openChannel(id) };`,
    "./style.css": "",
    "./panel": "export * from './panel.ts';",
};
registerHooks({
    resolve(name, context, next) {
        if (name === "./panel") return next("./panel.ts", context);
        return name in stubs ? { url: `stub:${name}`, shortCircuit: true } : next(name, context);
    },
    load(url, context, next) {
        return url.startsWith("stub:")
            ? { format: "module", source: stubs[url.slice(5)], shortCircuit: true }
            : next(url, context);
    },
});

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
    messages: [{
        id: "10", author: { bot: true }, content: "Step: 5 in",
        components: [{ type: 1, components: IDS.map((customId, i) => ({ type: 2, style: 1, customId, label: LABELS[i] })) }],
    }],
    openChannel: () => (visible = true),
});
class FakeSocket {
    static OPEN = 1;
    static last: FakeSocket;
    readyState = 1;
    sent: any[] = [];
    url: string;
    onopen: any; onmessage: any; onclose: any;
    constructor(url: string) { this.url = url; FakeSocket.last = this; }
    send(s: string) { this.sent.push(JSON.parse(s)); }
    close() { this.readyState = 3; this.onclose?.(); }
}
g.WebSocket = FakeSocket;

const plugin: any = (await import("../r08Twin/index.ts")).default;

test("plugin behaviour", async t => {
    plugin.start();
    const ws = FakeSocket.last;
    ws.onopen();
    const ask = async (data: object) => {
        ws.sent.length = 0;
        await ws.onmessage({ data: JSON.stringify(data) });
        return ws.sent.find(m => m.type === "press_result")?.error;
    };
    const press = (custom_id: string) => ask({ type: "press", id: 1, custom_id });

    await t.test("only talks to this computer and reports the panel", () => {
        assert.equal(ws.url, "ws://127.0.0.1:42808");
        assert.deepEqual(ws.sent, [
            { type: "hello", protocol: 1 },
            { type: "status", main: true, safe: false, can_press: false, text: "Step: 5 in" },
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
        ws.sent.length = 0;
        onClick({ isTrusted: false, target: buttons[0] });
        onClick({ isTrusted: true, target: buttons[0] });
        assert.deepEqual(ws.sent, [{ type: "clicked", custom_id: "move:x_plus" }]);
    });
    plugin.stop();
    assert.equal(ws.readyState, 3);
});
