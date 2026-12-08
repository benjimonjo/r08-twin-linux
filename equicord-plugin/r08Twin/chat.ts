/*
 * Chat around the robot: the panel channel and the channels with streams, all on the robot's own server.
 * Uses what Discord has already loaded and new messages as they arrive; never asks Discord for more.
 */
import { messageText } from "./panel";

export interface ChatMessage {
    id: string;
    channel: string;
    /** The channel's id, for the app to write back to it. */
    channel_id: string;
    author: string;
    bot: boolean;
    /** Written by somebody who is streaming. */
    streamer: boolean;
    /** Milliseconds since 1970. */
    time: number;
    text: string;
}

export interface Names {
    channel(id: string): string;
    /** Display name, if Discord knows the user. */
    user(id: string): string | undefined;
    streaming(userId: string): boolean;
}

/** Discord's message ids contain the time. */
const timeOf = (id: string) => Number(BigInt(id) >> 22n) + 1420070400000;

/** A message in the store's form or as it comes from the server; undefined if there is nothing to read. */
export function toChat(message: any, names: Names): ChatMessage | undefined {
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
        author: names.user(author.id) ?? author.globalName ?? author.global_name ?? author.username ?? "",
        bot: !!author.bot,
        streamer: names.streaming(author.id),
        time: timeOf(id),
        text,
    };
}

/** Remembers what was sent, so that only new and edited messages are. */
export class ChatLog {
    private seen = new WeakSet<object>();
    private texts = new Map<string, string>();

    /** Which of these does the app not know yet? */
    news(messages: any[], names: Names): ChatMessage[] {
        const out: ChatMessage[] = [];
        for (const m of messages) {
            // The store makes a new object for every change.
            if (this.seen.has(m)) continue;
            this.seen.add(m);
            const chat = toChat(m, names);
            if (!chat || this.texts.get(chat.id) === chat.text) continue;
            this.texts.delete(chat.id);
            this.texts.set(chat.id, chat.text);
            if (this.texts.size > 1000) this.texts.delete(this.texts.keys().next().value!);
            out.push(chat);
        }
        return out;
    }
}
