//! R08 Twin's optional stream capture for Discord Phoenix: a Sunbird native library that reads the picture of the
//! video Discord shows, which plugins cannot, and posts it to the R08 Twin app on this computer.
//!
//! Every video picture Phoenix shows passes through `gpui::Nv12Image::set_frame`, which this hooks. Of the videos
//! seen in the last moments it reads the largest, as often as the app asks, and only while the app asks for a
//! stream's picture. It asks the app at `POST http://127.0.0.1:<port>/sunbird/picture`, sending the picture (or
//! nothing) and getting back what the app wants; see `src/bridge.rs`.
//!
//! The JavaScript side is `sunbird-plugin/r08-twin-capture.js`, which loads this and calls [`r08_start`] with the port.
//! Nothing here reaches anything but 127.0.0.1.

#![cfg(all(target_os = "linux", target_arch = "x86_64"))]

mod api;
pub mod frame;
pub mod h264;
pub mod locate;
mod nvdec;
pub mod pack;

use std::collections::HashMap;
use std::ffi::c_void;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, PoisonError};
use std::time::{Duration, Instant};

use api::{Api, ERROR, Host, INFO, Reply, WARN};
use frame::Nv12;
use locate::{Kind, Segment, View};
use pack::Watch;

/// `set_frame(&self, frame)`, with the frame passed by pointer.
type SetFrame = unsafe extern "C" fn(*mut u8, *mut u8);

/// The original `set_frame`, as Sunbird's hook keeps it.
static ORIGINAL: AtomicUsize = AtomicUsize::new(0);
/// Counts loads, so that a thread from an earlier one stops.
static GENERATION: AtomicU64 = AtomicU64::new(0);
/// The app's port; 0 until the plugin says.
static PORT: AtomicU16 = AtomicU16::new(0);
/// Whether the app wants a picture now, so that frames are only looked at then.
static WANTED: AtomicBool = AtomicBool::new(false);
static STATE: Mutex<State> = Mutex::new(State::new());
/// The newest picture read, for the thread that sends it.
static PICTURE: Mutex<Option<Nv12>> = Mutex::new(None);
static READ_ONE: Condvar = Condvar::new();

/// A video seen recently: by the image it is drawn into.
struct Seen {
    w: usize,
    h: usize,
    kind: Option<Kind>,
    at: Instant,
}

struct State {
    host: Option<Host>,
    /// Why there is no hook, if there is none.
    problem: Option<String>,
    hooked: bool,
    seen: Vec<(usize, Seen)>,
    watch: Option<Watch>,
    next_read: Option<Instant>,
    /// Why the last read gave nothing, if it did.
    read_problem: Option<String>,
    /// The app's answer to the last ask, or why there was none.
    app: Result<(), String>,
    sent: u64,
    nvdec: Decoding,
}

/// How the streams decoded here from NVIDIA's parser are going.
struct Decoding {
    /// Whether NVIDIA's parser is hooked; none while Phoenix hasn't loaded it.
    hooked: Option<Result<(), String>>,
    /// H.264 streams seen lately.
    streams: usize,
    /// Parsers whose packets arrived, of any codec.
    parsers: usize,
    /// Packets arrive from a parser made before the hook, whose codec isn't known yet.
    coded: bool,
    /// What OpenH264 made of the chosen stream: packets given, pictures out, failures, the last failure, and the
    /// unit types of the last packet given.
    fed: u64,
    got: u64,
    failed: u64,
    /// Packets OpenH264 decoded with trouble, such as a lost reference it concealed.
    concealed: u64,
    /// When the next decoded picture is due, apart from `set_frame`'s.
    next_picture: Option<Instant>,
    last_failure: Option<String>,
    last_types: String,
    active: bool,
    /// The size of the picture being decoded, if one is.
    decoding: Option<(usize, usize)>,
    waiting_key: bool,
    error: Option<String>,
    last_picture: Option<Instant>,
}

impl State {
    const fn new() -> Self {
        Self {
            host: None,
            problem: None,
            hooked: false,
            seen: Vec::new(),
            watch: None,
            next_read: None,
            read_problem: None,
            app: Ok(()),
            sent: 0,
            nvdec: Decoding {
                hooked: None,
                streams: 0,
                parsers: 0,
                coded: false,
                fed: 0,
                got: 0,
                failed: 0,
                concealed: 0,
                next_picture: None,
                last_failure: None,
                last_types: String::new(),
                active: false,
                decoding: None,
                waiting_key: false,
                error: None,
                last_picture: None,
            },
        }
    }

    /// The video to read: the largest seen lately.
    fn chosen(&self, now: Instant) -> Option<(usize, &Seen)> {
        self.seen
            .iter()
            .filter(|(_, s)| now.duration_since(s.at) < RECENT)
            .max_by_key(|(_, s)| s.w * s.h)
            .map(|(image, s)| (*image, s))
    }

    /// What to tell the app when there is no picture: empty when pictures are going.
    /// The counts behind the note, for whoever reads the app's requests.
    fn detail(&self) -> String {
        let n = &self.nvdec;
        let hooked = match &n.hooked {
            None => "no".to_owned(),
            Some(Ok(())) => "yes".to_owned(),
            Some(Err(e)) => e.clone(),
        };
        format!(
            "set_frame={} nvidia={hooked} parsed={} pictures={} dropped={} parsers={} streams={} decoding={} \
             active={} fed={} got={} concealed={} failed={} types=[{}] failure={}",
            self.hooked,
            nvdec::PARSED.load(Ordering::Relaxed),
            nvdec::PICTURES.load(Ordering::Relaxed),
            nvdec::DROPPED.load(Ordering::Relaxed),
            n.parsers,
            n.streams,
            n.decoding.is_some(),
            n.active,
            n.fed,
            n.got,
            n.concealed,
            n.failed,
            n.last_types,
            n.last_failure.as_deref().unwrap_or("none"),
        )
    }

    fn note(&self, now: Instant) -> String {
        let n = &self.nvdec;
        if n.last_picture.is_some_and(|t| now.duration_since(t) < Duration::from_secs(2)) {
            return String::new();
        }
        let nvidia = matches!(n.hooked, Some(Ok(())));
        if nvidia && n.streams > 0 {
            if let Some(e) = &n.error {
                return e.clone();
            }
            if n.waiting_key {
                return "waiting for a key frame of the stream, which Discord sends every so often".into();
            }
            if n.active || n.decoding.is_some() {
                return "decoding the stream".into();
            }
        }
        if nvidia && n.streams == 0 {
            if n.coded {
                // A parser made before the hook went in: its codec shows only in the stream's next sequence header.
                return "waiting for a key frame of the stream, which Discord sends every so often".into();
            }
            if nvdec::PARSED.load(Ordering::Relaxed) == 0 && nvdec::PICTURES.load(Ordering::Relaxed) > 0 {
                return "Discord decodes the stream on the NVIDIA card without whole frames, which the capture cannot \
                        read"
                    .into();
            }
        }
        if let Some(p) = &self.problem {
            return match &n.hooked {
                Some(Err(e)) => format!("the capture library could not start: {p}; and {e}"),
                Some(Ok(())) => "Discord shows no video at the moment; open the stream in Discord".into(),
                None => format!("the capture library could not start: {p}"),
            };
        }
        if !self.hooked {
            return "the capture library is still starting".into();
        }
        match self.chosen(now) {
            None => "Discord shows no video at the moment; open the stream in Discord".into(),
            Some((_, s)) if matches!(s.kind, Some(Kind::Gpu(_)) | None) => {
                format!(
                    "Discord draws this video ({}x{}) on the GPU only, which the capture cannot read{}",
                    s.w,
                    s.h,
                    s.kind.map_or(String::new(), |k| format!(" ({k:?})"))
                )
            }
            Some(_) => self.read_problem.clone().unwrap_or_default(),
        }
    }
}

/// How long a video counts as shown after its last frame.
const RECENT: Duration = Duration::from_millis(1500);
/// How often to ask the app when there is nothing to send.
const IDLE_ASK: Duration = Duration::from_millis(500);
const MOST_FPS: f64 = 30.0;

fn state() -> std::sync::MutexGuard<'static, State> {
    STATE.lock().unwrap_or_else(PoisonError::into_inner)
}

/// # Safety
/// Called by Sunbird with its `Api`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn sunbird_native_init(api: *const Api) -> i32 {
    catch_unwind(|| {
        // SAFETY: Sunbird passes a valid Api for the call.
        let api = unsafe { &*api };
        if api.version < 1 {
            return 1;
        }
        let host = Host { context: api.context, log: api.log, hook: api.hook };
        let generation = GENERATION.fetch_add(1, Ordering::SeqCst) + 1;
        {
            let mut s = state();
            *s = State::new();
            s.host = Some(host);
        }
        WANTED.store(false, Ordering::SeqCst);
        let decoding =
            std::thread::Builder::new().name("r08-twin-decode".into()).spawn(move || decode_streams(generation, host));
        let sending = std::thread::Builder::new().name("r08-twin-capture".into()).spawn(move || run(generation, host));
        if decoding.is_ok() && sending.is_ok() { 0 } else { 2 }
    })
    .unwrap_or(3)
}

#[unsafe(no_mangle)]
pub extern "C" fn sunbird_native_unload() {
    GENERATION.fetch_add(1, Ordering::SeqCst);
    WANTED.store(false, Ordering::SeqCst);
    nvdec::LISTENING.store(false, Ordering::SeqCst);
    READ_ONE.notify_all();
    nvdec::ARRIVED.notify_all();
}

/// `phoenix.native.call(lib, "r08_start", '{"port": 42808}')`: where the app is. Replies with [`r08_status`]'s.
///
/// # Safety
/// Called by Sunbird with `len` bytes at `arg`, and its reply function.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn r08_start(arg: *const u8, len: usize, reply: Reply, slot: *mut c_void) {
    // SAFETY: Sunbird passes `len` readable bytes.
    let arg = if arg.is_null() { &[][..] } else { unsafe { std::slice::from_raw_parts(arg, len) } };
    let port = serde_json::from_slice::<serde_json::Value>(arg).ok().and_then(|v| v["port"].as_u64());
    if let Some(port) = port.and_then(|p| u16::try_from(p).ok()).filter(|&p| p != 0) {
        PORT.store(port, Ordering::SeqCst);
    }
    // SAFETY: as above.
    unsafe { r08_status(std::ptr::null(), 0, reply, slot) }
}

/// Stops sending until started again.
///
/// # Safety
/// As [`r08_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn r08_stop(_arg: *const u8, _len: usize, reply: Reply, slot: *mut c_void) {
    PORT.store(0, Ordering::SeqCst);
    WANTED.store(false, Ordering::SeqCst);
    // SAFETY: as above.
    unsafe { r08_status(std::ptr::null(), 0, reply, slot) }
}

/// What the library is doing, as JSON.
///
/// # Safety
/// As [`r08_start`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn r08_status(_arg: *const u8, _len: usize, reply: Reply, slot: *mut c_void) {
    let text = catch_unwind(|| {
        let now = Instant::now();
        let s = state();
        let videos: Vec<_> = s
            .seen
            .iter()
            .filter(|(_, v)| now.duration_since(v.at) < RECENT)
            .map(|(_, v)| serde_json::json!({"w": v.w, "h": v.h, "kind": format!("{:?}", v.kind)}))
            .collect();
        serde_json::json!({
            "hooked": s.hooked,
            "port": PORT.load(Ordering::SeqCst),
            "wanted": s.watch.as_ref().map(|w| w.stream.clone()),
            "videos": videos,
            "nvidia": {
                "hooked": s.nvdec.hooked.as_ref().map(|h| h.as_ref().map_or_else(Clone::clone, |()| "yes".into())),
                "parsed": nvdec::PARSED.load(Ordering::Relaxed),
                "pictures": nvdec::PICTURES.load(Ordering::Relaxed),
                "dropped": nvdec::DROPPED.load(Ordering::Relaxed),
                "streams": s.nvdec.streams,
                "decoding": s.nvdec.decoding,
            },
            "sent": s.sent,
            "note": s.note(now),
            "app": s.app.as_ref().err(),
        })
        .to_string()
    })
    .unwrap_or_else(|_| r#"{"note":"the status could not be made"}"#.into());
    // SAFETY: Sunbird's reply copies the bytes.
    unsafe { reply(slot, text.as_ptr(), text.len()) }
}

/// Finds and hooks `set_frame`, then asks the app and sends pictures until unloaded.
fn run(generation: u64, host: Host) {
    let started = Instant::now();
    let hooked = catch_unwind(|| hook(host)).unwrap_or_else(|_| Err("finding set_frame panicked".into()));
    match &hooked {
        Ok(()) => host.log(INFO, &format!("hooked Nv12Image::set_frame in {:?}", started.elapsed())),
        Err(e) => host.log(ERROR, &format!("no capture: {e}")),
    }
    {
        let mut s = state();
        s.hooked = hooked.is_ok();
        s.problem = hooked.err();
    }
    while GENERATION.load(Ordering::SeqCst) == generation {
        let port = PORT.load(Ordering::SeqCst);
        if port == 0 {
            WANTED.store(false, Ordering::SeqCst);
            nvdec::LISTENING.store(false, Ordering::SeqCst);
            std::thread::sleep(IDLE_ASK);
            continue;
        }
        let picture = {
            let slot = PICTURE.lock().unwrap_or_else(PoisonError::into_inner);
            let (mut slot, _) = READ_ONE
                .wait_timeout_while(slot, IDLE_ASK, |p| p.is_none() && GENERATION.load(Ordering::SeqCst) == generation)
                .unwrap_or_else(PoisonError::into_inner);
            slot.take()
        };
        let (watch, note, detail) = {
            let s = state();
            (s.watch.clone(), s.note(Instant::now()), s.detail())
        };
        // Packed without the state, which `look` needs on Discord's drawing thread.
        let body = match (&picture, &watch) {
            (Some(p), Some(w)) => pack::pack(p, w),
            _ => Vec::new(),
        };
        let answer = catch_unwind(AssertUnwindSafe(|| ask(port, &note, &detail, &body)))
            .unwrap_or_else(|_| Err("asking the app panicked".into()));
        let mut s = state();
        match answer {
            Ok(watch) => {
                if !body.is_empty() {
                    s.sent += 1;
                }
                if watch.as_ref().map(|w| &w.stream) != s.watch.as_ref().map(|w| &w.stream) {
                    let what = watch.as_ref().map_or("no stream".into(), |w| format!("stream {}", w.stream));
                    if let Some(h) = s.host {
                        h.log(INFO, &format!("the app wants {what}"));
                    }
                }
                WANTED.store(watch.is_some() && s.hooked, Ordering::SeqCst);
                nvdec::LISTENING.store(true, Ordering::SeqCst);
                s.watch = watch;
                s.app = Ok(());
            }
            Err(e) => {
                WANTED.store(false, Ordering::SeqCst);
                nvdec::LISTENING.store(false, Ordering::SeqCst);
                s.watch = None;
                if s.app.as_ref().err() != Some(&e)
                    && let Some(h) = s.host
                {
                    h.log(WARN, &format!("R08 Twin app: {e}"));
                }
                s.app = Err(e);
                drop(s);
                std::thread::sleep(Duration::from_secs(2));
            }
        }
    }
}

/// Decodes after one error and before starting over from the key frame.
const MOST_ERRORS: u32 = 10;

/// Hooks NVIDIA's parser once Phoenix loads it, keeps every H.264 stream from its key frame, and while the app wants
/// a picture decodes the chosen stream and hands its pictures to [`run`].
fn decode_streams(generation: u64, host: Host) {
    let mut tried = None::<Instant>;
    let mut hooked = false;
    let mut streams: HashMap<usize, h264::Stream> = HashMap::new();
    let mut active: Option<(usize, h264::Decoder)> = None;
    let mut errors = 0;
    let mut error = None::<String>;
    let (mut fed, mut got, mut concealed, mut failed) = (0u64, 0u64, 0u64, 0u64);
    let mut last_failure = None::<String>;
    let mut last_types = String::new();
    while GENERATION.load(Ordering::SeqCst) == generation {
        let now = Instant::now();
        if !hooked && tried.is_none_or(|t| now.duration_since(t) > Duration::from_secs(2)) {
            tried = Some(now);
            match catch_unwind(|| nvdec::hook(host)).unwrap_or_else(|_| Err("hooking NVIDIA's parser panicked".into()))
            {
                Ok(false) => {}
                Ok(true) => {
                    hooked = true;
                    host.log(INFO, "hooked NVIDIA's video parser");
                    state().nvdec.hooked = Some(Ok(()));
                }
                Err(e) => {
                    hooked = true; // and not tried again
                    host.log(ERROR, &format!("NVIDIA's video parser: {e}"));
                    state().nvdec.hooked = Some(Err(e));
                }
            }
        }
        let packets: Vec<nvdec::Packet> = {
            let q = nvdec::QUEUE.lock().unwrap_or_else(PoisonError::into_inner);
            let (mut q, _) = nvdec::ARRIVED
                .wait_timeout_while(q, IDLE_ASK, |q| q.is_empty() && GENERATION.load(Ordering::SeqCst) == generation)
                .unwrap_or_else(PoisonError::into_inner);
            q.drain(..).collect()
        };
        let (fps, due) = {
            let s = state();
            (s.watch.as_ref().map(|w| w.fps.clamp(0.2, MOST_FPS)), s.nvdec.next_picture.is_none_or(|t| now >= t))
        };
        let mut newest = None;
        for p in packets {
            if p.end {
                streams.remove(&p.parser);
                active.take_if(|a| a.0 == p.parser);
                continue;
            }
            if let Some(codec) = p.codec {
                streams.insert(p.parser, h264::Stream::of(codec));
                active.take_if(|a| a.0 == p.parser);
                continue;
            }
            let (packet, _) = streams.entry(p.parser).or_default().take(p.data, now);
            if let Some((parser, decoder)) = active.as_mut()
                && *parser == p.parser
            {
                fed += 1;
                last_types = h264::nal_types(&packet).map(|t| t.to_string()).collect::<Vec<_>>().join(",");
                match decoder.decode(&packet, due) {
                    Ok(d) => {
                        errors = 0;
                        got += 1;
                        concealed += u64::from(d.trouble.is_some());
                        newest = d.picture.or(newest);
                    }
                    Err(e) => {
                        failed += 1;
                        last_failure = Some(e.clone());
                        errors += 1;
                        if errors >= MOST_ERRORS {
                            error = Some(e);
                            active = None;
                        }
                    }
                }
            }
        }
        streams.retain(|_, s| !s.gone(now));
        let chosen = fps.and(h264::chosen(&streams, now));
        if chosen != active.as_ref().map(|a| a.0) {
            active = None;
            errors = 0;
            if let Some(parser) = chosen
                && streams[&parser].has_key()
            {
                // Begins at the key frame: decodes what came since it to catch up.
                let started = h264::openh264_path()
                    .ok_or_else(|| {
                        "Discord's OpenH264 decoder is not downloaded (discord-phoenix/openh264)".to_string()
                    })
                    .and_then(|path| h264::Decoder::new(&path));
                match started {
                    Ok(mut decoder) => {
                        error = None;
                        let kept = &streams[&parser].kept;
                        for (i, packet) in kept.iter().enumerate() {
                            fed += 1;
                            match decoder.decode(packet, i + 1 == kept.len()) {
                                Ok(d) => {
                                    got += 1;
                                    concealed += u64::from(d.trouble.is_some());
                                    newest = d.picture.or(newest);
                                }
                                Err(e) => {
                                    failed += 1;
                                    last_failure = Some(e);
                                }
                            }
                        }
                        active = Some((parser, decoder));
                    }
                    Err(e) => error = Some(e),
                }
            }
        }
        let mut s = state();
        s.nvdec.streams = streams.values().filter(|st| st.is_h264() && st.shown(now)).count();
        s.nvdec.parsers = streams.len();
        s.nvdec.coded = streams.values().any(|st| st.codec.is_none() && st.shown(now));
        (s.nvdec.fed, s.nvdec.got, s.nvdec.concealed, s.nvdec.failed) = (fed, got, concealed, failed);
        s.nvdec.last_failure.clone_from(&last_failure);
        s.nvdec.last_types.clone_from(&last_types);
        s.nvdec.active = active.is_some();
        s.nvdec.waiting_key = chosen.is_some() && active.is_none() && error.is_none();
        s.nvdec.error = error.clone().filter(|_| chosen.is_some());
        if let (Some(picture), Some(fps)) = (newest, fps) {
            s.nvdec.decoding = Some((picture.w, picture.h));
            if s.nvdec.next_picture.is_none_or(|t| now >= t) {
                s.nvdec.next_picture = Some(now + Duration::from_secs_f64(1.0 / fps));
                s.nvdec.last_picture = Some(now);
                drop(s);
                *PICTURE.lock().unwrap_or_else(PoisonError::into_inner) = Some(picture);
                READ_ONE.notify_one();
            }
        } else if active.is_none() {
            s.nvdec.decoding = None;
        }
    }
}

fn hook(host: Host) -> Result<(), String> {
    let (segments, eh_frame_hdr) = locate::this_program().ok_or("Phoenix's program could not be found in memory")?;
    let segments: Vec<Segment> = segments
        .into_iter()
        // SAFETY: the loader mapped these readable for the life of the program.
        .map(|(addr, len, exec)| Segment {
            addr,
            bytes: unsafe { std::slice::from_raw_parts(addr as *const u8, len) },
            exec,
        })
        .collect();
    let ranges: Vec<(usize, usize)> = segments.iter().map(|s| (s.addr, s.addr + s.bytes.len())).collect();
    let in_memory = |at: usize| -> Option<usize> {
        ranges
            .iter()
            .any(|&(start, end)| at >= start && at + 8 <= end)
            // SAFETY: within a mapped segment.
            .then(|| unsafe { (at as *const usize).read_unaligned() })
    };
    let view = View { segments, eh_frame_hdr, pointer: &in_memory };
    let found = locate::locate(&view)?;
    // Sunbird fills ORIGINAL itself before the jump goes in, so a frame drawn while `hook` runs finds it there.
    // SAFETY: `set_frame` was checked to be the function this detour stands in for, with the same arguments; the
    // static slot is aligned and lives as long as the library.
    let status = unsafe {
        (host.hook)(
            host.context,
            found.set_frame as *mut c_void,
            detour as *mut c_void,
            ORIGINAL.as_ptr().cast::<*mut c_void>(),
        )
    };
    if status != 0 {
        return Err(format!("Sunbird could not hook set_frame ({status})"));
    }
    Ok(())
}

/// Stands in for `set_frame`: notes the video and, when a picture is due, copies it before Phoenix takes the frame.
unsafe extern "C" fn detour(image: *mut u8, frame: *mut u8) {
    if WANTED.load(Ordering::Relaxed) {
        let _ = catch_unwind(|| look(image as usize, frame));
    }
    let original = ORIGINAL.load(Ordering::SeqCst);
    // SAFETY: Sunbird filled `original` before the hook went in; it runs Phoenix's own set_frame.
    unsafe { std::mem::transmute::<usize, SetFrame>(original)(image, frame) }
}

fn look(image: usize, frame: *const u8) {
    let now = Instant::now();
    // Never hold up Discord's drawing: skip this frame if the sending thread has the state.
    let Ok(mut s) = STATE.try_lock() else { return };
    // SAFETY: Phoenix passes a live frame.
    let ((w, h), kind) = unsafe { (frame::size(frame), frame::kind(frame)) };
    s.seen.retain(|(_, v)| now.duration_since(v.at) < RECENT * 2);
    match s.seen.iter_mut().find(|(i, _)| *i == image) {
        Some((_, v)) => *v = Seen { w, h, kind, at: now },
        None => s.seen.push((image, Seen { w, h, kind, at: now })),
    }
    // While NVIDIA's stream decodes, its pictures are the ones sent.
    if s.nvdec.active || s.chosen(now).map(|c| c.0) != Some(image) || s.next_read.is_some_and(|t| now < t) {
        return;
    }
    let Some(fps) = s.watch.as_ref().map(|w| w.fps.clamp(0.2, MOST_FPS)) else { return };
    s.next_read = Some(now + Duration::from_secs_f64(1.0 / fps));
    // SAFETY: a live frame of the build `locate` accepted.
    match unsafe { frame::read(frame) } {
        Ok(p) => {
            s.read_problem = None;
            drop(s);
            *PICTURE.lock().unwrap_or_else(PoisonError::into_inner) = Some(p);
            READ_ONE.notify_one();
        }
        Err(e) => s.read_problem = Some(e),
    }
}

/// Sends a picture (or nothing), what is wrong (or nothing) and the counts behind it; returns what the app wants.
fn ask(port: u16, note: &str, detail: &str, body: &[u8]) -> Result<Option<Watch>, String> {
    let address = SocketAddr::from(([127, 0, 0, 1], port));
    let mut stream = TcpStream::connect_timeout(&address, Duration::from_secs(1))
        .map_err(|e| format!("not reachable at port {port} ({e}); is it running?"))?;
    stream.set_read_timeout(Some(Duration::from_secs(5))).map_err(|e| e.to_string())?;
    stream.set_write_timeout(Some(Duration::from_secs(5))).map_err(|e| e.to_string())?;
    let header = |text: &str| -> String {
        text.chars().map(|c| if c.is_ascii() && !c.is_ascii_control() { c } else { '?' }).take(400).collect()
    };
    let (note, detail) = (header(note), header(detail));
    let head = format!(
        "POST /sunbird/picture HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nx-r08-twin: 1\r\nx-r08-note: {note}\r\n\
         x-r08-capture: {detail}\r\nContent-Type: application/octet-stream\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    );
    stream.write_all(head.as_bytes()).and_then(|()| stream.write_all(body)).map_err(|e| e.to_string())?;
    let mut answer = Vec::new();
    stream.read_to_end(&mut answer).map_err(|e| e.to_string())?;
    let split = answer.windows(4).position(|w| w == b"\r\n\r\n").ok_or("an answer that isn't HTTP")?;
    let status = String::from_utf8_lossy(&answer[..split]).lines().next().unwrap_or("").to_owned();
    let json: serde_json::Value = serde_json::from_slice(&answer[split + 4..]).unwrap_or_default();
    if !status.contains(" 200 ") {
        return Err(json["error"].as_str().map_or(status, str::to_owned));
    }
    Ok(Watch::from_json(&json))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_largest_recent_video_is_chosen() {
        let now = Instant::now();
        let mut s = State::new();
        let seen = |w, h, ago| Seen { w, h, kind: Some(Kind::Planes), at: now - Duration::from_millis(ago) };
        s.seen = vec![(1, seen(640, 360, 0)), (2, seen(1920, 1080, 3000)), (3, seen(1280, 720, 100))];
        assert_eq!(s.chosen(now).map(|c| c.0), Some(3));
        s.hooked = true;
        assert_eq!(s.note(now), "");
        s.seen[2].1.kind = Some(Kind::Gpu(1));
        assert!(s.note(now).contains("GPU only"), "{}", s.note(now));
        s.seen.clear();
        assert!(s.note(now).contains("no video"));
    }

    /// The request as `src/bridge.rs` reads it (tested there in `the_sunbird_capture_library_posts_pictures`).
    #[test]
    fn asks_the_app_as_the_bridge_expects() {
        let listener = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let app = std::thread::spawn(move || {
            let mut got = Vec::new();
            for answer in [
                "HTTP/1.1 200 OK\r\nContent-Length: 64\r\n\r\n{\"type\":\"watch\",\"stream\":\"guild:1:2:3\",\"fps\":4,\"size\":null,\"regions\":[]}",
                "HTTP/1.1 409 Conflict\r\n\r\n{\"error\":\"no\"}",
            ] {
                let (mut s, _) = listener.accept().unwrap();
                // The whole request, as the bridge reads it: the head, then Content-Length bytes.
                let mut request = Vec::new();
                let mut buf = [0; 4096];
                loop {
                    let n = s.read(&mut buf).unwrap();
                    request.extend_from_slice(&buf[..n]);
                    let text = String::from_utf8_lossy(&request).into_owned();
                    if let Some((head, body)) = text.split_once("\r\n\r\n") {
                        let length = head
                            .lines()
                            .find_map(|l| l.strip_prefix("Content-Length: "))
                            .map_or(0, |l| l.parse::<usize>().unwrap());
                        if body.len() >= length || n == 0 {
                            break;
                        }
                    }
                }
                got.push(String::from_utf8_lossy(&request).into_owned());
                s.write_all(answer.as_bytes()).unwrap();
            }
            got
        });
        let watch = ask(port, "caf\u{e9}\nx", "nvidia", b"PIC").unwrap().unwrap();
        assert_eq!((watch.stream.as_str(), watch.fps), ("guild:1:2:3", 4.0));
        assert_eq!(ask(port, "", "", b""), Err("no".into()));
        let got = app.join().unwrap();
        assert!(got[0].starts_with("POST /sunbird/picture HTTP/1.1\r\n"), "{}", got[0]);
        assert!(got[0].contains("\r\nx-r08-twin: 1\r\n"));
        assert!(got[0].contains("\r\nx-r08-note: caf??x\r\n"), "{}", got[0]);
        assert!(got[0].contains("\r\nx-r08-capture: nvidia\r\n"), "{}", got[0]);
        assert!(got[0].contains("\r\nContent-Length: 3\r\n"));
        assert!(got[0].ends_with("\r\n\r\nPIC"));
        assert!(!got[0].to_lowercase().contains("origin"));
    }
}
