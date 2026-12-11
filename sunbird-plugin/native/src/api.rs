//! What Sunbird gives a native library: the start of `Api` in Sunbird's `crates/runtime/src/native.rs`, ABI version 1.
//! Only the fields this library uses are declared; the struct goes on after them.

use std::ffi::c_void;

/// How a library answers a call: `reply(slot, bytes, len)` copies the bytes.
pub type Reply = unsafe extern "C" fn(slot: *mut c_void, bytes: *const u8, len: usize);

#[repr(C)]
pub struct Api {
    pub version: u32,
    pub context: usize,
    /// Logs as the plugin: 0 error, 1 warn, 2 info, 3 debug.
    pub log: unsafe extern "C" fn(context: usize, level: u32, text: *const u8, len: usize),
    /// Hooks `target` with Sunbird's ShadowHook. `original` is filled before the jump is written. 0 on success. Every
    /// hook comes off when the plugin unloads.
    pub hook: unsafe extern "C" fn(
        context: usize,
        target: *mut c_void,
        detour: *mut c_void,
        original: *mut *mut c_void,
    ) -> i32,
}

/// The parts of [`Api`] kept after `init` returns.
#[derive(Clone, Copy)]
pub struct Host {
    pub context: usize,
    pub log: unsafe extern "C" fn(usize, u32, *const u8, usize),
    pub hook: unsafe extern "C" fn(usize, *mut c_void, *mut c_void, *mut *mut c_void) -> i32,
}

pub const ERROR: u32 = 0;
pub const WARN: u32 = 1;
pub const INFO: u32 = 2;

impl Host {
    pub fn log(&self, level: u32, text: &str) {
        // SAFETY: Sunbird's log copies `len` bytes of UTF-8.
        unsafe { (self.log)(self.context, level, text.as_ptr(), text.len()) }
    }
}
