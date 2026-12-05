/*
 * Pictures for the app: little-endian 32-bit numbers (width, height, count, then x, y, width, height of each part),
 * followed by the RGBA pixels of each part.
 */
export type Rect = [x: number, y: number, width: number, height: number];

/** Round to whole pixels and cut off what lies outside the picture. */
export function clip([x, y, w, h]: Rect, width: number, height: number): Rect {
    const left = Math.min(Math.max(Math.round(x), 0), width);
    const top = Math.min(Math.max(Math.round(y), 0), height);
    const right = Math.min(Math.max(Math.round(x + w), left), width);
    const bottom = Math.min(Math.max(Math.round(y + h), top), height);
    return [left, top, right - left, bottom - top];
}

export function packPicture(
    image: CanvasImageSource, width: number, height: number, size: [number, number] | null, regions: Rect[]
): Uint8Array {
    const [W, H] = size ?? [width, height];
    const rects = (regions.length ? regions : [[0, 0, W, H] as Rect])
        .map(r => clip(r, W, H)).filter(([, , w, h]) => w && h);
    const header = 4 * (3 + 4 * rects.length);
    const out = new Uint8Array(header + rects.reduce((n, [, , w, h]) => n + w * h * 4, 0));
    const view = new DataView(out.buffer);
    [W, H, rects.length, ...rects.flat()].forEach((n, i) => view.setUint32(i * 4, n, true));
    let at = header;
    for (const [x, y, w, h] of rects) {
        const ctx = new OffscreenCanvas(w, h).getContext("2d", { willReadFrequently: true, alpha: false })!;
        ctx.imageSmoothingQuality = "high";
        ctx.drawImage(image, -x, -y, W, H);
        out.set(ctx.getImageData(0, 0, w, h).data, at);
        at += w * h * 4;
    }
    return out;
}
