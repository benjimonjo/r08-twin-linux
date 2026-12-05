/*
 * The connection to the R08 Twin app. This part runs in Discord's main process, because Chromium does not let pages
 * connect to programs on the same computer without asking. It can only ever connect to 127.0.0.1.
 */
import type { IpcMainInvokeEvent, WebContents } from "electron";

interface Link {
    socket: WebSocket;
    inbox: string[];
    closed: boolean;
    /** Ends the wait in `receive`. */
    wake?: () => void;
}

/** One per Discord window or tab. */
const links = new Map<WebContents, Link>();
const watched = new WeakSet<WebContents>();

function drop(sender: WebContents) {
    const link = links.get(sender);
    links.delete(sender);
    link?.socket.close();
}

/** Connect to the app; false if it is not running. Replaces an earlier connection, e.g. from before a reload. */
export function open({ sender }: IpcMainInvokeEvent, port: number, panel: boolean): Promise<boolean> {
    drop(sender);
    if (!Number.isInteger(port) || port < 1 || port > 65535) return Promise.resolve(false);
    if (!watched.has(sender)) {
        watched.add(sender);
        sender.once("destroyed", () => drop(sender));
    }
    return new Promise(resolve => {
        // The app only accepts Discord. Node takes headers here; the types only know the browser's version.
        const options: any = { headers: { Origin: "https://discord.com" } };
        const socket = new WebSocket(`ws://127.0.0.1:${port}/${panel ? "?panel=1" : ""}`, options);
        const link: Link = { socket, inbox: [], closed: false };
        links.set(sender, link);
        socket.onopen = () => resolve(true);
        socket.onmessage = e => {
            link.inbox.push(String(e.data));
            link.wake?.();
        };
        socket.onerror = socket.onclose = () => {
            link.closed = true;
            link.wake?.();
            resolve(false);
        };
    });
}

/** Wait for messages from the app; null once the connection is over. */
export async function receive({ sender }: IpcMainInvokeEvent): Promise<string[] | null> {
    const link = links.get(sender);
    if (!link) return null;
    if (!link.inbox.length && !link.closed) await new Promise<void>(resolve => (link.wake = resolve));
    return link.inbox.length ? link.inbox.splice(0) : null;
}

export function send({ sender }: IpcMainInvokeEvent, text: string) {
    const socket = links.get(sender)?.socket;
    if (socket?.readyState === WebSocket.OPEN) socket.send(text);
}

/** Send a picture. Skipped while earlier ones are still on their way. */
export function picture({ sender }: IpcMainInvokeEvent, data: Uint8Array<ArrayBuffer>) {
    const socket = links.get(sender)?.socket;
    if (socket?.readyState === WebSocket.OPEN && !socket.bufferedAmount) socket.send(data);
}

export function close({ sender }: IpcMainInvokeEvent) {
    drop(sender);
}
