import assert from "node:assert/strict";
import { registerHooks } from "node:module";
import { test } from "node:test";

registerHooks({ resolve: (name, context, next) => next(name === "./panel" ? "./panel.ts" : name, context) });
const { ChatLog, toChat } = await import("../r08Twin/chat.ts");
const { clip } = await import("../r08Twin/picture.ts");

const names = {
    channel: (id: string) => (id === "7" ? "robot" : ""),
    user: (id: string) => ({ 1: "Ann" })[id],
    streaming: (id: string) => id === "1",
};
const message = (id: string, content: string, more = {}) => ({ id, channel_id: "7", author: { id: "1" }, content, ...more });

test("turns messages into plain text", () => {
    assert.deepEqual(toChat(message("175928847299117063", "<@1> go to <#7> <:ok:123> <@2>"), names), {
        id: "175928847299117063", channel: "robot", channel_id: "7", author: "Ann", bot: false, streamer: true,
        time: 1462015105796, text: "@Ann go to #robot :ok: @someone",
    });
    const raw = message("2", "", { author: { id: "9", global_name: "Bot", bot: true }, embeds: [{ title: "Queue", description: "3" }] });
    const chat = toChat(raw, names)!;
    assert.deepEqual([chat.author, chat.bot, chat.streamer, chat.text], ["Bot", true, false, "Queue\n3"]);
    for (const bad of [undefined, {}, message("2", ""), message("new", "x"), { id: "2", content: "x" }]) assert.equal(toChat(bad, names), undefined);
});

test("sends each message once, and again after an edit", () => {
    const log = new ChatLog();
    const a = message("2", "a");
    const sent = (...list: any[]) => log.news(list, names).map(m => m.text);
    assert.deepEqual(sent(a, message("3", "b")), ["a", "b"]);
    assert.deepEqual(sent(a, message("3", "b")), []);
    assert.deepEqual(sent(message("3", "c")), ["c"]);
});

test("keeps regions inside the picture", () => {
    assert.deepEqual(clip([-5, 2.4, 20, 5], 10, 6), [0, 2, 10, 4]);
    assert.deepEqual(clip([50, 1, 5, 5], 10, 6), [10, 1, 0, 5]);
});
