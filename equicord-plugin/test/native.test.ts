// Runs the real native.ts against a small WebSocket server.
import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import { EventEmitter, once } from "node:events";
import { createServer } from "node:http";
import { test } from "node:test";

import { close, open, picture, receive, send } from "../r08Twin/native.ts";

test("connects to this computer as Discord and passes messages both ways", async () => {
    const server = createServer();
    const requests: any[] = [];
    const heard: string[] = [];
    const pictures: number[][] = [];
    let peer: any;
    server.on("upgrade", (req, socket) => {
        requests.push([req.headers.origin, req.url]);
        const key = createHash("sha1").update(req.headers["sec-websocket-key"] + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
        socket.write("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n" +
            `Sec-WebSocket-Accept: ${key.digest("base64")}\r\n\r\n`);
        socket.on("data", (d: Buffer) => {
            // Short masked text frames only.
            const data = Buffer.from(d.subarray(6).map((b, i) => b ^ d[2 + (i % 4)]));
            if (d[0] === 0x81) heard.push(data.toString());
            if (d[0] === 0x82) pictures.push([...data]);
        });
        socket.on("error", () => { });
        peer = socket;
    });
    server.listen(0, "127.0.0.1");
    await once(server, "listening");
    const { port } = server.address() as any;
    const event: any = { sender: new EventEmitter() };
    const say = (text: string) => peer.write(Buffer.concat([Buffer.from([0x81, text.length]), Buffer.from(text)]));

    assert.equal(await open(event, port, true), true);
    assert.deepEqual(requests, [["https://discord.com", "/?panel=1"]]);
    const waiting = receive(event);
    say("one");
    assert.deepEqual(await waiting, ["one"]);
    send(event, "hi");
    while (!heard.length) await new Promise(r => setTimeout(r, 5));
    assert.deepEqual(heard, ["hi"]);
    picture(event, new Uint8Array([1, 2, 3]));
    while (!pictures.length) await new Promise(r => setTimeout(r, 5));
    assert.deepEqual(pictures, [[1, 2, 3]]);

    // The app going away ends the wait, and so does a window going away.
    const last = receive(event);
    peer.destroy();
    assert.equal(await last, null);
    assert.equal(await open(event, port, false), true);
    const gone = receive(event);
    event.sender.emit("destroyed");
    peer.destroy();
    assert.equal(await gone, null);
    assert.equal(await receive(event), null);

    close(event);
    server.close();
    assert.equal(await open(event, port, false), false, "app not running");
    assert.equal(await open(event, 0.5, false), false);
});
