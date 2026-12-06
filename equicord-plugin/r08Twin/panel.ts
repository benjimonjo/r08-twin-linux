/*
 * Finding the robot's buttons in Discord. No Discord imports here, so it can be tested with plain Node.
 *
 * Discord does not put component ids in the page. The message data has them, in the same order as the rendered
 * buttons, so a button is found by position and then double-checked by its label.
 */

/** Every button this plugin will ever press or report. Keep in step with src/panel.rs. */
export const BUTTON_IDS: ReadonlySet<string> = new Set([
    "move:x_plus", "move:x_minus", "move:y_plus", "move:y_minus", "move:z_plus", "move:z_minus",
    "angle:xa_plus", "angle:xa_minus", "angle:ya_plus", "angle:ya_minus", "angle:za_plus", "angle:za_minus",
    "robot_step:plus", "robot_step:minus", "robot:abort",
    "move:up", "move:down", "move:left", "move:right", "zoom:in", "zoom:out",
    "reset_camera", "switch_camera", "cam_step:minus", "cam_step:plus",
    "robot_panel:abort", "robot_panel:collision_backup",
    "robot_panel:go_to_safe_j23", "robot_panel:go_to_safe_j1456",
]);

export const ABORT_IDS: ReadonlySet<string> = new Set(["robot:abort", "robot_panel:abort"]);

/** The robot's Discord server. Panels anywhere else are ignored. */
export const ROBOT_GUILD = "990738288765698169";

export type RoleCheck = "yes" | "no" | "unknown";

/** Does the member have the role with this name? Capitals, spaces and symbols in names do not matter. */
export function hasRole(wanted: string, roles: { id: string; name: string; }[], mine: string[] | undefined): RoleCheck {
    const plain = (s: string) => s.toLowerCase().replace(/[^\p{L}\p{N}]/gu, "");
    const ids = roles.filter(r => plain(wanted) && plain(r.name) === plain(wanted)).map(r => r.id);
    if (!ids.length || !mine) return "unknown";
    return ids.some(id => mine.includes(id)) ? "yes" : "no";
}

/** One button that tells each panel apart. */
export const PANEL_PROBES = { main: "move:x_plus", safe: "robot_panel:go_to_safe_j23" } as const;

const BUTTON = 2;
const LINK_STYLE = 5;
const MESSAGE_COMPONENT = 3;

/**
 * A click on a robot panel button, as Discord queues it to wait for the bot's answer. Meanwhile Discord shows the button
 * as busy, and the plugin will not press it; leaving this out keeps the button usable. Only the panel's own buttons count,
 * by their ids, so everything else in Discord waits as before.
 */
export function isPanelClick(action: any): boolean {
    if (action?.type !== "INTERACTION_QUEUE") return false;
    const d = action.data ?? action.interaction ?? {};
    const type = d.interactionType ?? d.type ?? action.interactionType;
    if (type != null && type !== MESSAGE_COMPONENT) return false;
    const customId = d.customId ?? d.custom_id ?? action.customId;
    return typeof customId === "string" && BUTTON_IDS.has(customId);
}

export interface PanelButton {
    customId: string;
    label: string;
}

/** All buttons of a message in the order Discord draws them. Link buttons are kept (as "") to hold their place. */
export function listButtons(components: any[] | undefined): PanelButton[] {
    const out: PanelButton[] = [];
    for (const c of components ?? []) {
        if (c?.type === BUTTON) {
            out.push({
                customId: c.style === LINK_STYLE ? "" : c.customId ?? c.custom_id ?? "",
                label: c.label ?? "",
            });
        } else if (c) {
            out.push(...listButtons(c.components));
            if (c.accessory) out.push(...listButtons([c.accessory]));
        }
    }
    return out;
}

/** Newest bot message that contains `customId`. `messages` is oldest first. */
export function findMessage(messages: any[], customId: string): any | undefined {
    return messages.findLast(m => m?.author?.bot && listButtons(m.components).some(b => b.customId === customId));
}

/**
 * The channel you are looking at shows a jog panel: is it the one to use from now on? `known` is the panel used so far,
 * `gone` that it is no longer there. An older panel, such as one left behind in a former channel, does not count.
 */
export const isNewerPanel = (found: string, known: string, gone: boolean) =>
    gone || !known || BigInt(found) >= BigInt(known);

/** Visible text of a panel message: content, embeds and text components. The step size is in there. */
export function messageText(message: any): string {
    const parts: string[] = [message?.content];
    for (const e of message?.embeds ?? []) {
        parts.push(e.rawTitle ?? e.title, e.rawDescription ?? e.description);
        for (const f of e.fields ?? []) parts.push(`${f.rawName ?? f.name}: ${f.rawValue ?? f.value}`);
        parts.push(e.footer?.text);
    }
    const walk = (cs: any[] | undefined) => {
        for (const c of cs ?? []) {
            if (typeof c?.content === "string") parts.push(c.content);
            walk(c?.components);
        }
    };
    walk(message?.components);
    return parts.filter(p => typeof p === "string" && p).join("\n").slice(0, 4000);
}

const squash = (s: string | null | undefined) => (s ?? "").replace(/\s+/g, "");

type Page = Pick<Document, "getElementById">;

function renderedButtons(page: Page, messageId: string): HTMLButtonElement[] {
    return Array.from(page.getElementById(`message-accessories-${messageId}`)?.querySelectorAll("button") ?? []);
}

/** The on-screen button for `customId`, or the reason there is none. */
export function findElement(page: Page, message: any, customId: string): HTMLButtonElement | string {
    const buttons = listButtons(message.components).filter(b => b.customId);
    const index = buttons.findIndex(b => b.customId === customId);
    const elements = renderedButtons(page, message.id);
    if (index < 0) return "the panel has no such button";
    if (!elements.length) return "the panel is not on screen; open the robot's channel in Discord";
    // Pictures and the like can add buttons of their own before or after the panel's, so look for where the labels fit.
    const fits: number[] = [];
    for (let start = 0; start + buttons.length <= elements.length; start++) {
        const shown = buttons.map((b, i) => [squash(elements[start + i].textContent), squash(b.label)]);
        // A button that is waiting for the bot may show a spinner instead of its label.
        if (shown.every(([text, label]) => !text || text.includes(label)) && shown.some(([text, label]) => text && label))
            fits.push(start);
    }
    if (fits.length !== 1)
        return `the panel's buttons were not recognised (expected ${buttons.length}, found ${elements.length})`;
    return elements[fits[0] + index];
}

/** Channels whose messages are on a page: the main chat, a sidebar, a popped out chat. */
export function shownChannels(page: Pick<Document, "querySelectorAll">): Set<string> {
    const ids = Array.from(page.querySelectorAll("[id^=chat-messages-]"), e => /^chat-messages-(\d+)-\d+$/.exec(e.id)?.[1]);
    return new Set(ids.filter(id => id !== undefined));
}

/** Does the button show its label? If not, it is still waiting for the bot. */
export function showsLabel(message: any, customId: string, element: HTMLButtonElement): boolean {
    const label = listButtons(message.components).find(b => b.customId === customId)?.label;
    return squash(element.textContent).includes(squash(label));
}

/** The button in the first of several windows that shows it, or the reason there is none. */
export function findInPages(pages: Page[], message: any, customId: string): HTMLButtonElement | string {
    const found = pages.map(p => findElement(p, message, customId));
    return found.find(f => typeof f !== "string") ?? found.find(f => !String(f).includes("not on screen")) ?? found[0];
}

/** Which panel button was clicked, if any. The same message may be shown more than once, so look only around the click. */
export function identify(messages: any[], target: Element): string | undefined {
    const button = target.closest("button");
    const box = button?.closest<HTMLElement>("[id^=message-accessories-]");
    const id = box?.id.slice("message-accessories-".length);
    const message = id && messages.find(m => m.id === id && m.author?.bot);
    if (!message) return;
    return listButtons(message.components)
        .map(b => b.customId)
        .find(c => BUTTON_IDS.has(c) && findElement({ getElementById: () => box! }, message, c) === button);
}
