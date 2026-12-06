// Run with: node --test equicord-plugin/test/
import assert from "node:assert/strict";
import { test } from "node:test";

import { BUTTON_IDS, findElement, findInPages, findMessage, identify, isPanelClick, listButtons, messageText, shownChannels, showsLabel } from "../r08Twin/panel.ts";

const btn = (customId: string, label: string) => ({ type: 2, style: 1, customId, label });
const link = { type: 2, style: 5, url: "https://example.com", label: "Help" };
const row = (...components: any[]) => ({ type: 1, components });
const panel = (id: string, ...components: any[]) => ({ id, author: { bot: true }, components });

const MAIN = panel("10", row(btn("move:x_plus", "X+"), btn("move:y_plus", "Y+")), row(btn("robot:abort", "Abort")));

/** Just enough of a page: one message with these button labels. */
function page(messageId: string, labels: string[]) {
    const box: any = { id: `message-accessories-${messageId}` };
    const buttons: any[] = labels.map(textContent => ({
        textContent,
        closest(sel: string) { return sel === "button" ? this : box; },
    }));
    box.querySelectorAll = () => buttons;
    return { doc: { getElementById: (id: string) => (id === box.id ? box : null) } as any, buttons };
}

test("finds buttons through rows, containers and sections", () => {
    const nested = [{ type: 17, components: [row(btn("zoom:in", "+")), { type: 9, components: [], accessory: btn("zoom:out", "-") }] }];
    assert.deepEqual(listButtons(nested).map(b => b.customId), ["zoom:in", "zoom:out"]);
    assert.deepEqual(listButtons([row({ type: 2, custom_id: "a", label: "A" })])[0].customId, "a");
    assert.deepEqual(listButtons(undefined), []);
});

test("uses the newest panel and only trusts bots", () => {
    const newer = { ...MAIN, id: "20" };
    const fake = { ...MAIN, id: "30", author: { bot: false } };
    assert.equal(findMessage([MAIN, newer, fake], "move:x_plus").id, "20");
    assert.equal(findMessage([fake], "move:x_plus"), undefined);
});

test("maps ids to on-screen buttons by position", () => {
    const { doc, buttons } = page("10", ["X+", "Y+", " Abort "]);
    assert.equal(findElement(doc, MAIN, "move:y_plus"), buttons[1]);
    assert.equal(findElement(doc, MAIN, "robot:abort"), buttons[2]);
});

test("refuses to guess", () => {
    const why = (labels: string[], id = "move:x_plus") => findElement(page("10", labels).doc, MAIN, id);
    assert.match(why(["Y+", "X+", "Abort"]) as string, /not recognised/);
    assert.match(why(["X+", "Y+"]) as string, /expected 3, found 2/);
    assert.match(why(["", "", ""]) as string, /not recognised/);
    assert.match(why(["X+", "Y+", "Abort", "X+", "Y+", "Abort"]) as string, /not recognised/);
    assert.match(why([]) as string, /not on screen/);
    assert.match(why(["X+", "Y+", "Abort"], "zoom:in") as string, /no such/);
    assert.match(findElement(page("99", ["X+"]).doc, MAIN, "move:x_plus") as string, /not on screen/);
});

test("copes with other buttons around the panel and with spinners", () => {
    const { doc, buttons } = page("10", ["Open picture", "X+", "", "Abort", "Add reaction"]);
    assert.equal(findElement(doc, MAIN, "robot:abort"), buttons[3]);
    assert.equal(findElement(doc, MAIN, "move:y_plus"), buttons[2]);
    assert.equal(showsLabel(MAIN, "move:y_plus", buttons[2]), false);
    assert.equal(showsLabel(MAIN, "move:x_plus", buttons[1]), true);
});

test("link buttons do not shift the others", () => {
    // Links are drawn as <a>, not <button>.
    const m = panel("10", row(link, btn("move:x_plus", "X+")));
    const { doc, buttons } = page("10", ["X+"]);
    assert.equal(findElement(doc, m, "move:x_plus"), buttons[0]);
});

test("identifies a clicked button, but only known ones", () => {
    const other = panel("10", row(btn("move:x_plus", "X+"), btn("something:else", "Else")));
    const { doc, buttons } = page("10", ["X+", "Else"]);
    assert.equal(identify([other], buttons[0]), "move:x_plus");
    assert.equal(identify([other], buttons[1]), undefined);
    assert.equal(identify([], buttons[0]), undefined);
    assert.ok(!BUTTON_IDS.has("something:else"));
});

test("collects panel text", () => {
    const m = {
        content: "Panel",
        embeds: [{ rawTitle: "Robot", fields: [{ rawName: "Step size", rawValue: "5 in / 22.5 deg" }] }],
        components: [{ type: 17, components: [{ type: 10, content: "hello" }] }],
    };
    assert.equal(messageText(m), "Panel\nRobot\nStep size: 5 in / 22.5 deg\nhello");
});

test("looks in every window", () => {
    const empty = page("99", []).doc;
    const broken = page("10", ["X+"]).doc;
    const popout = page("10", ["X+", "Y+", "Abort"]);
    assert.equal(findInPages([empty, broken, popout.doc], MAIN, "move:y_plus"), popout.buttons[1]);
    assert.match(findInPages([empty, broken], MAIN, "move:x_plus") as string, /not recognised/);
    assert.match(findInPages([empty], MAIN, "move:x_plus") as string, /not on screen/);
    const list = ["chat-messages-5-1", "chat-messages-5-2", "chat-messages-7-3", "chat-messages-x"].map(id => ({ id }));
    assert.deepEqual([...shownChannels({ querySelectorAll: () => list } as any)], ["5", "7"]);
});

test("finds /vote and builds its request", async () => {
    const { findVote, streamChannel } = await import("../r08Twin/vote.ts");
    assert.equal(streamChannel("guild:1:2:3", "1"), "2");
    assert.equal(streamChannel("guild:9:2:3", "1"), undefined);
    assert.equal(streamChannel("call:2:3", "1"), undefined);
    assert.match(String(findVote([])), /no \/vote/);
    assert.match(String(findVote([{ id: "1", application_id: "2", version: "3", name: "vote", options: [] }])), /no option/);
    const found: any = findVote([{ id: "1", application_id: "2", version: "3", name: "vote", options: [{ type: 3, name: "target" }] }]);
    assert.equal(found.option.type, 3);
    const cmd = (id: string, options?: { type: number; name: string; }[]) =>
        ({ id, application_id: "2", version: "3", name: "vote", options });
    // Another bot's /vote comes first.
    const two: any = findVote([cmd("a", [{ type: 4, name: "days" }]), cmd("b", [{ type: 9, name: "target" }])]);
    assert.deepEqual([two.command.id, two.option.type], ["b", 9]);
    // The robot's bot first, even when the other one would fit too.
    const apps = [{ id: "7", name: "InviteLogger" }, { id: "8", name: "R08" }];
    const other = { ...cmd("x", [{ type: 6, name: "user" }]), application_id: "7" };
    const robot = { ...cmd("r", [{ type: 6, name: "target" }]), application_id: "8" };
    assert.equal((findVote([other, robot], apps) as any).command.id, "r");
    const bare: any = findVote([cmd("c")]);
    assert.deepEqual([bare.command.id, bare.option], ["c", { type: 6, name: "target" }]);
    assert.match(String(findVote([cmd("d", [{ type: 4, name: "days" }])])), /days \(type 4\)/);
    const { voteRequest } = await import("../r08Twin/vote.ts");
    const where = { guild: "1", channel: "2", session: "s", nonce: "n" };
    const value = (type: number) => voteRequest(cmd("e"), { type, name: "target" }, { id: "42", username: "me" }, where)
        .data.options[0].value;
    assert.deepEqual([value(6), value(9), value(3)], ["42", "42", "<@42>"]);
});

test("only clicks on the robot's panel buttons skip the wait for the bot", () => {
    const queued = (data: any) => ({ type: "INTERACTION_QUEUE", messageId: "10", data });
    assert.ok(isPanelClick(queued({ interactionType: 3, customId: "robot:abort" })));
    assert.ok(isPanelClick(queued({ type: 3, custom_id: "move:z_minus" })), "either spelling");
    assert.ok(!isPanelClick(queued({ interactionType: 3, customId: "shop:buy" })));
    assert.ok(!isPanelClick(queued({ interactionType: 2, customId: "move:x_plus" })), "a command is not a click");
    assert.ok(!isPanelClick({ type: "INTERACTION_SUCCESS", data: { interactionType: 3, customId: "move:x_plus" } }));
    assert.ok(!isPanelClick(queued({ interactionType: 3 })) && !isPanelClick(undefined));
});
