// @description Optional, for R08 Twin: reads the picture of the stream Discord shows and gives it to the app, with native code
// @version 1.0.0
// @author R08 Twin
// @permissions native
// @platform linux-x86_64
/*
 * R08 Twin capture for Discord Phoenix with Sunbird. Plugins cannot read a stream's picture, so this loads a small
 * native library (sunbird-plugin/native) that does: it hooks the function through which Phoenix hands every video
 * picture to its renderer, and, while the R08 Twin app asks for a stream, posts the largest video Discord shows to
 * the app at 127.0.0.1. It reads nothing else and talks to nothing else.
 *
 * Sunbird asks you before it lets a plugin run native code, and loads only the library whose SHA-256 is below. The
 * library and this copy of the file come from the same build: sunbird-plugin/native/build.sh fills in both lines, and
 * a copy without them says so and does nothing.
 *
 * It needs the main R08 Twin plugin too, for the list of streams. Tested with node: sunbird-plugin/test/.
 */

/** Filled in by sunbird-plugin/native/build.sh. */
const NATIVE = {
    url: "",
    sha256: "",
};

const settings = phoenix.settings.define({
    port: {
        type: "number",
        title: "Port of the R08 Twin app on this computer",
        description: "The same as in the R08 Twin plugin.",
        default: 42808,
    },
    about: {
        type: "notice",
        title: "What it reads",
        description: "While R08 Twin asks for a stream's picture, the largest video Discord shows, which should be that stream: keep it open. Videos that Discord keeps on the graphics card only cannot be read; the app then says so.",
    },
});

/** How often to tell the library the port and look at what it says. */
const LOOK_MS = 2000;

let alive = {};
let library;
phoenix.onUnload(() => {
    alive = undefined;
    // Sunbird unloads the library with the plugin; this only stops it sooner.
    if (library !== undefined) {
        try {
            phoenix.native.call(library, "r08_stop");
        } catch {
            // Already gone.
        }
    }
});

const why = e => (e instanceof Error ? e.message : String(e));

/** Loads the library, then keeps it pointed at the app, logging what it says when that changes. */
async function run(me) {
    if (!phoenix.native) {
        phoenix.log.warn("R08 Twin capture: Sunbird has not let this plugin run native code, so it does nothing.");
        return;
    }
    if (!NATIVE.url || !NATIVE.sha256) {
        phoenix.log.warn("R08 Twin capture: this copy was not built with its library (see sunbird-plugin/README.md), so it does nothing.");
        return;
    }
    try {
        library = await phoenix.native.load(NATIVE.url, NATIVE.sha256);
    } catch (e) {
        phoenix.log.error("R08 Twin capture: the library did not load:", why(e));
        return;
    }
    let said;
    while (alive === me) {
        let status;
        try {
            status = JSON.parse(phoenix.native.call(library, "r08_start", JSON.stringify({ port: settings.port })) ?? "{}");
        } catch (e) {
            status = { note: `the library did not answer: ${why(e)}` };
        }
        const now = status.app ? `R08 Twin app: ${status.app}` : status.note || (status.wanted ? `sending ${status.wanted}` : "");
        if (now !== said) {
            if (now) phoenix.log.info("R08 Twin capture:", now);
            said = now;
        }
        await phoenix.sleep(LOOK_MS);
    }
}

run(alive);
