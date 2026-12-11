// Run with: node --test sunbird-plugin/test/
// The capture plugin, run in a stand-in for Sunbird's `phoenix` object with a stand-in for its native library.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { test } from "node:test";
import vm from "node:vm";

const SOURCE = readFileSync(new URL("../r08-twin-capture.js", import.meta.url), "utf8");
const URL_ = "https://github.com/benjimonjo/r08-twin-linux/releases/download/v1.0.0/r08-twin-capture-linux-x86_64.so";
const SHA = "ab".repeat(32);
/** The file as build.sh fills it in. */
const built = () =>
    SOURCE.replace(/^    url: "",$/m, `    url: "${URL_}",`).replace(/^    sha256: "",$/m, `    sha256: "${SHA}",`);

function sunbird(code, { native = true, port = 42999, status = {} } = {}) {
    const loads = [], calls = [], logs = [];
    let unload;
    const phoenix = {
        settings: { define: schema => ({ ...Object.fromEntries(Object.entries(schema).map(([k, v]) => [k, v.default])), port }) },
        log: Object.fromEntries(["debug", "info", "warn", "error"].map(l => [l, (...a) => logs.push([l, a.join(" ")])])),
        onUnload: fn => (unload = fn),
        sleep: ms => new Promise(r => setTimeout(r, Math.min(ms, 10))),
        native: native && {
            load: async (url, sha256) => {
                loads.push({ url, sha256 });
                return 7;
            },
            call: (library, name, arg) => {
                calls.push({ library, name, arg: arg && JSON.parse(arg) });
                return JSON.stringify(status);
            },
        },
    };
    vm.runInNewContext(code, { phoenix, console, JSON });
    const until = async what => {
        for (let t = 0; t < 2000; t += 5) {
            if (what()) return;
            await new Promise(r => setTimeout(r, 5));
        }
        assert.fail("timed out");
    };
    return { loads, calls, logs, until, unload: () => unload() };
}

test("the file in the repository has no library to load, and says so", async () => {
    const s = sunbird(SOURCE);
    await s.until(() => s.logs.length);
    assert.deepEqual(s.loads, []);
    assert.match(s.logs[0][1], /not built with its library/);
});

test("build.sh's lines are the ones it fills in", () => {
    assert.notEqual(built(), SOURCE);
    assert.match(built(), new RegExp(SHA));
});

test("without Sunbird's leave to run native code it does nothing", async () => {
    const s = sunbird(built(), { native: false });
    await s.until(() => s.logs.length);
    assert.match(s.logs[0][1], /not let this plugin run native code/);
});

test("it loads the pinned library and points it at the app's port", async () => {
    const s = sunbird(built(), { status: { note: "Discord shows no video at the moment" } });
    await s.until(() => s.calls.length >= 2);
    assert.deepEqual(s.loads, [{ url: URL_, sha256: SHA }]);
    assert.deepEqual(JSON.parse(JSON.stringify(s.calls[0])), { library: 7, name: "r08_start", arg: { port: 42999 } });
    // What the library says is logged once, not every time.
    assert.deepEqual(s.logs.filter(l => l[0] === "info").map(l => l[1]), ["R08 Twin capture: Discord shows no video at the moment"]);
    s.unload();
    assert.equal(s.calls.at(-1).name, "r08_stop");
    const n = s.calls.length;
    await new Promise(r => setTimeout(r, 50));
    assert.equal(s.calls.length, n, "it stops when unloaded");
});
