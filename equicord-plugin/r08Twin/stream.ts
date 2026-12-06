/*
 * The picture of a stream you are watching, straight from Discord's video, so nothing has to be visible on the desktop.
 * Only the parts the app asks for are sent.
 */
import { findByCodeLazy, findStoreLazy, mapMangledModuleLazy } from "@webpack";

import { packPicture, type Rect } from "./picture";

/** What the app wants to see. */
export interface Watch {
    /** Stream key, e.g. `guild:1:2:3`. */
    stream: string;
    fps: number;
    /** Scale the picture to this size first, so that regions stay valid when Discord changes the quality. */
    size: [number, number] | null;
    /** Parts of the picture. None: all of it. */
    regions: Rect[];
}

const VideoStreamStore = findStoreLazy("VideoStreamStore");
/** Discord's own shared access to a video; several users of the same one are counted. */
const openDirectVideo: (id: string) => { stream: MediaStream; release(): void; } = findByCodeLazy("addDirectVideoOutputSink(");

// Without Discord's own Electron (Equibop, Vesktop, a stock-Electron Discord) there is no direct video: Discord then
// takes the stream from its browser voice engine instead, and so does this. Same pieces Discord itself uses there.
const fn = (m: any, test: (code: string) => boolean) => typeof m === "function" && test(String(m));
/** Stream id to the MediaStream of the browser voice engine. */
const WebVideoStreams = mapMangledModuleLazy(/\i\(\)\("VideoStream"\)/, {
    get: m => fn(m, c => /return \w+\[\w+\]\}$/.test(c) && !c.includes("VideoStream") && !c.includes("delete"))
});
/** Counts who wants a stream's video, so the voice engine keeps receiving it. */
const WebVideoUsers = mapMangledModuleLazy(/0===\i&&\i\?\.\(\i,!0\),\i\[\i\]=\i\+1/, {
    add: m => fn(m, c => c.includes(",!0)") && c.includes("+1")),
    remove: m => fn(m, c => c.includes("--"))
});

function openVideo(id: string): { stream: MediaStream; release(): void; } {
    if ((window as any).createDiscordStream != null) return openDirectVideo(id);

    const stream: MediaStream | undefined = WebVideoStreams.get(id);
    if (!stream) throw new Error("Discord has no video for this stream yet");
    WebVideoUsers.add(id);
    let released = false;
    return { stream, release() { if (!released) { released = true; WebVideoUsers.remove(id); } } };
}

const RETRY_MS = 1000;

/** Discord's id for the video of a stream, if you are watching it. */
export function videoId(streamKey: string): string | undefined {
    const parts = streamKey.split(":");
    const owner = parts.at(-1);
    return VideoStreamStore.getStreamId(owner, parts[0] === "guild" ? parts[1] : null, "stream") ?? undefined;
}

let wanted: Watch | undefined;
/** The video that is being read. */
let reading: { key: string; id: string; stop(): void; } | undefined;
let retryAt = 0;
export let problem = "";

/** Change what is read. Takes effect with the next picture. */
export function watch(next: Watch | undefined, send: (picture: Uint8Array) => Promise<unknown>) {
    wanted = next;
    retryAt = 0;
    check(send);
}

/** Start, stop or switch the video if needed. Call this regularly: streams come and go. */
export function check(send: (picture: Uint8Array) => Promise<unknown>) {
    const id = wanted && videoId(wanted.stream);
    if (reading && (reading.id !== id || reading.key !== wanted?.stream)) {
        reading.stop();
        reading = undefined;
    }
    if (!wanted) problem = "";
    else if (!id) problem = "you are not watching the stream in Discord";
    else if (!reading && Date.now() >= retryAt) read(wanted.stream, id, send);
}

async function read(key: string, id: string, send: (picture: Uint8Array) => Promise<unknown>) {
    let video: ReturnType<typeof openVideo> | undefined;
    let frames: ReadableStreamDefaultReader<VideoFrame> | undefined;
    const me = { key, id, stop: () => void frames?.cancel().catch(() => { }) };
    reading = me;
    try {
        video = openVideo(id);
        const track = video.stream.getVideoTracks()[0];
        if (!track) throw new Error("Discord's video has no picture track");
        // Not in TypeScript's library yet.
        const { MediaStreamTrackProcessor } = window as any;
        frames = new MediaStreamTrackProcessor({ track, maxBufferSize: 1 }).readable.getReader();
        problem = "";
        let last = -Infinity;
        while (reading === me) {
            const { value: frame, done } = await frames!.read();
            if (done) break;
            let picture: Uint8Array | undefined;
            try {
                const now = performance.now();
                // A little early is fine; otherwise 10 per second out of 30 would become 7.5.
                if (wanted && reading === me && now - last >= 1000 / wanted.fps - 10) {
                    last = now;
                    picture = packPicture(frame, frame.displayWidth, frame.displayHeight, wanted.size, wanted.regions);
                }
            } finally {
                frame.close();
            }
            // Waiting here means that a slow app gets fewer pictures, not old ones.
            if (picture) await send(picture);
        }
    } catch (e) {
        problem = `the stream's video could not be read (${e instanceof Error ? e.message : e})`;
        retryAt = Date.now() + 5 * RETRY_MS;
    } finally {
        me.stop();
        video?.release();
        if (reading === me) {
            reading = undefined;
            retryAt = Math.max(retryAt, Date.now() + RETRY_MS);
        }
    }
}
