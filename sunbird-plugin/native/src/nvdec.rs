//! Hooks NVIDIA's video parser in `libnvcuvid.so.1`, through which Phoenix decodes streams on NVIDIA graphics cards,
//! to copy each stream's coded video before it is decoded. These are the documented functions of NVIDIA's Video Codec
//! SDK (`nvcuvid.h`), which keep their form from one Phoenix build to the next:
//!
//! - `CUresult cuvidCreateVideoParser(CUvideoparser *parser, CUVIDPARSERPARAMS *params)`, whose first field is the
//!   codec (`cudaVideoCodec`, 4 for H.264);
//! - `CUresult cuvidParseVideoData(CUvideoparser parser, CUVIDSOURCEDATAPACKET *packet)`, the packet being
//!   `{ unsigned long flags; unsigned long payload_size; const unsigned char *payload; long long timestamp; }`;
//! - `CUresult cuvidDestroyVideoParser(CUvideoparser parser)`;
//! - `CUresult cuvidDecodePicture(CUvideodecoder decoder, CUVIDPICPARAMS *params)`, only counted: a Phoenix that
//!   decodes without NVIDIA's parser passes it no whole frames, which the counts then show.

use std::collections::VecDeque;
use std::ffi::{CStr, c_void};
use std::panic::catch_unwind;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Condvar, Mutex, PoisonError};

use crate::api::Host;

/// What the hooks saw, for the decoding thread.
pub struct Packet {
    pub parser: usize,
    pub data: Vec<u8>,
    /// The codec of a new parser.
    pub codec: Option<u32>,
    /// The parser's stream ended.
    pub end: bool,
}

pub static QUEUE: Mutex<VecDeque<Packet>> = Mutex::new(VecDeque::new());
pub static ARRIVED: Condvar = Condvar::new();
/// Whether to copy packets: only while the app can be reached.
pub static LISTENING: AtomicBool = AtomicBool::new(false);
pub static PARSED: AtomicU64 = AtomicU64::new(0);
pub static PICTURES: AtomicU64 = AtomicU64::new(0);
/// Packets not copied because the decoding thread fell behind.
pub static DROPPED: AtomicU64 = AtomicU64::new(0);

/// About a second of a few streams.
const MOST_QUEUED: usize = 600;
/// `CUVID_PKT_ENDOFSTREAM`.
const END_OF_STREAM: u64 = 1;
const MOST_PACKET: u64 = 32 << 20;

static PARSE: AtomicUsize = AtomicUsize::new(0);
static CREATE: AtomicUsize = AtomicUsize::new(0);
static DESTROY: AtomicUsize = AtomicUsize::new(0);
static DECODE: AtomicUsize = AtomicUsize::new(0);

type ParseFn = unsafe extern "C" fn(usize, *const u8) -> i32;
type CreateFn = unsafe extern "C" fn(*mut usize, *const u8) -> i32;
type DestroyFn = unsafe extern "C" fn(usize) -> i32;
type DecodeFn = unsafe extern "C" fn(usize, *const u8) -> i32;

/// Hooks the parser's functions if Phoenix has loaded NVIDIA's library: `Ok(false)` while it hasn't.
pub fn hook(host: Host) -> Result<bool, String> {
    // SAFETY: only looks for a library already loaded.
    let lib = unsafe { libc::dlopen(c"libnvcuvid.so.1".as_ptr(), libc::RTLD_NOW | libc::RTLD_NOLOAD) };
    if lib.is_null() {
        return Ok(false);
    }
    let hooks: [(&CStr, usize, &AtomicUsize); 4] = [
        (c"cuvidCreateVideoParser", create as CreateFn as usize, &CREATE),
        (c"cuvidParseVideoData", parse as ParseFn as usize, &PARSE),
        (c"cuvidDestroyVideoParser", destroy as DestroyFn as usize, &DESTROY),
        (c"cuvidDecodePicture", decode as DecodeFn as usize, &DECODE),
    ];
    for (name, detour, original) in hooks {
        // SAFETY: `lib` is loaded; the name is a C string.
        let target = unsafe { libc::dlsym(lib, name.as_ptr()) };
        if target.is_null() {
            return Err(format!("NVIDIA's library has no {}", name.to_string_lossy()));
        }
        // Sunbird fills the static itself before the jump goes in: Phoenix's threads can reach the detour while
        // `hook` runs, and must find the original already there.
        // SAFETY: each detour has the documented signature of the function it stands in for, and the static slot
        // is aligned and lives as long as the library.
        let status = unsafe {
            (host.hook)(host.context, target, detour as *mut c_void, original.as_ptr().cast::<*mut c_void>())
        };
        if status != 0 {
            return Err(format!("Sunbird could not hook {} ({status})", name.to_string_lossy()));
        }
    }
    Ok(true)
}

fn push(p: Packet) {
    let mut q = QUEUE.lock().unwrap_or_else(PoisonError::into_inner);
    if q.len() >= MOST_QUEUED && !p.end && p.codec.is_none() {
        DROPPED.fetch_add(1, Ordering::Relaxed);
        return;
    }
    q.push_back(p);
    drop(q);
    ARRIVED.notify_one();
}

unsafe extern "C" fn parse(parser: usize, packet: *const u8) -> i32 {
    PARSED.fetch_add(1, Ordering::Relaxed);
    if LISTENING.load(Ordering::Relaxed) && !packet.is_null() {
        let _ = catch_unwind(|| {
            // SAFETY: the documented packet, which the caller passes valid for the call.
            let (flags, size, payload) = unsafe {
                (
                    packet.cast::<u64>().read(),
                    packet.add(8).cast::<u64>().read(),
                    packet.add(16).cast::<*const u8>().read(),
                )
            };
            let data = if payload.is_null() || size == 0 || size > MOST_PACKET {
                Vec::new()
            } else {
                // SAFETY: `payload_size` bytes at `payload`, as documented.
                unsafe { std::slice::from_raw_parts(payload, size as usize) }.to_vec()
            };
            let end = flags & END_OF_STREAM != 0;
            if end || !data.is_empty() {
                push(Packet { parser, data, codec: None, end });
            }
        });
    }
    // SAFETY: Sunbird kept the original before hooking.
    unsafe { std::mem::transmute::<usize, ParseFn>(PARSE.load(Ordering::SeqCst))(parser, packet) }
}

unsafe extern "C" fn create(out: *mut usize, params: *const u8) -> i32 {
    // SAFETY: as above.
    let status = unsafe { std::mem::transmute::<usize, CreateFn>(CREATE.load(Ordering::SeqCst))(out, params) };
    if status == 0 && !out.is_null() && !params.is_null() {
        let _ = catch_unwind(|| {
            // SAFETY: the parser was made, and the params begin with the codec.
            let (parser, codec) = unsafe { (out.read(), params.cast::<u32>().read()) };
            push(Packet { parser, data: Vec::new(), codec: Some(codec), end: false });
        });
    }
    status
}

unsafe extern "C" fn destroy(parser: usize) -> i32 {
    let _ = catch_unwind(|| push(Packet { parser, data: Vec::new(), codec: None, end: true }));
    // SAFETY: as above.
    unsafe { std::mem::transmute::<usize, DestroyFn>(DESTROY.load(Ordering::SeqCst))(parser) }
}

unsafe extern "C" fn decode(decoder: usize, params: *const u8) -> i32 {
    PICTURES.fetch_add(1, Ordering::Relaxed);
    // SAFETY: as above.
    unsafe { std::mem::transmute::<usize, DecodeFn>(DECODE.load(Ordering::SeqCst))(decoder, params) }
}
