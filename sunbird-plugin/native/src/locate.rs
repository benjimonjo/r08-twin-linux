//! Finds `gpui::Nv12Image::set_frame` in Discord Phoenix's code, and checks that every offset this library reads in a
//! frame is the one Phoenix's own code reads, so a Phoenix build laid out differently is refused rather than misread.
//!
//! Found from Phoenix 2026-12 (x86-64 Linux) with readelf and objdump:
//!
//! - `set_frame(&self, frame: Frame)` takes the frame by pointer and logs `Nv12Image::set_frame: planes too short for
//!   {w}x{h}` when its plane check fails. Its prologue saves the frame in r15 and calls the check through a pointer.
//! - The check `fn(&Frame) -> bool` reads the width at +0x90 and height at +0x94, then switches on the kind, which is
//!   the first word: `kind = word - 2` from 2 up, and 3 for 0 and 1. Six kinds: see [`Kind`].

use std::fmt::Write as _;

/// A part of the program's memory.
pub struct Segment<'a> {
    pub addr: usize,
    pub bytes: &'a [u8],
    pub exec: bool,
}

/// The program's memory, as loaded or as read from its file.
pub struct View<'a> {
    pub segments: Vec<Segment<'a>>,
    /// Where `.eh_frame_hdr` is, which bounds every function.
    pub eh_frame_hdr: usize,
    /// The pointer kept at an address: read from memory in the process, from the relocations in a file.
    pub pointer: &'a dyn Fn(usize) -> Option<usize>,
}

/// The text `set_frame` logs; the code loads the byte before it, a length.
const NEEDLE: &[u8] = b"Nv12Image::set_frame: planes too short for ";

/// `push rbp; push r15; push r14; push r13; push r12; push rbx; sub rsp, imm32`
const PROLOGUE: [u8; 13] = [0x55, 0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x53, 0x48, 0x81, 0xec];
/// `mov r15, rsi; mov rbx, rdi; mov rdi, rsi; call [rip + rel32]`: the check on the frame.
const CALLS_CHECK: [u8; 11] = [0x49, 0x89, 0xf7, 0x48, 0x89, 0xfb, 0x48, 0x89, 0xf7, 0xff, 0x15];
/// `mov rdx, [rdi]; sub rdx, 2; mov esi, 3; cmovae rsi, rdx`: the kind.
const KIND_OF: [u8; 16] =
    [0x48, 0x8b, 0x17, 0x48, 0x83, 0xea, 0x02, 0xbe, 0x03, 0x00, 0x00, 0x00, 0x48, 0x0f, 0x43, 0xf2];
/// After `lea rax, [rip + table]`: `movsxd rcx, [rax + rsi*4]; add rcx, rax; jmp rcx`.
const JUMP: [u8; 9] = [0x48, 0x63, 0x0c, 0xb0, 0x48, 0x01, 0xc1, 0xff, 0xe1];

/// What the check reads, each of which this library reads too.
const CHECK_READS: [(&str, &[u8]); 12] = [
    ("width at +0x90", &[0x44, 0x8b, 0xa7, 0x90, 0, 0, 0]),
    ("height at +0x94", &[0x44, 0x8b, 0xbf, 0x94, 0, 0, 0]),
    ("Y plane's length at +0x20 of its Arc", &[0x48, 0x39, 0x4a, 0x20]),
    ("UV plane's length at +0x20 of its Arc", &[0x48, 0x39, 0x41, 0x20]),
    ("plane pointers at +0x8 and +0x10", &[0x48, 0x8b, 0x57, 0x08]),
    ("shared buffer's alignment and method in its vtable", &[0x48, 0x8b, 0x51, 0x10, 0x48, 0x8b, 0x49, 0x18]),
    ("shared buffer's Y offset at +0x18", &[0x48, 0x2b, 0x51, 0x18]),
    ("shared buffer's UV offset at +0x28", &[0x48, 0x2b, 0x53, 0x28]),
    ("shared buffer's UV stride at +0x30", &[0x48, 0x8b, 0x6f, 0x30]),
    ("DMA-BUF stride at +0x7c", &[0x8b, 0x4f, 0x7c]),
    ("DMA-BUF UV offset at +0x80", &[0x8b, 0x97, 0x80, 0, 0, 0]),
    ("DMA-BUF size at +0x68", &[0x48, 0x3b, 0x47, 0x68]),
];

/// How the six kinds' code starts in the check.
const KIND_STARTS: [(Kind, &[u8]); 6] = [
    // mov rcx, [rdi+0x18]: the Y stride.
    (Kind::Planes, &[0x48, 0x8b, 0x4f, 0x18]),
    // xor eax, eax; cmp r12d, [rdi+0x40]
    (Kind::Gpu(1), &[0x31, 0xc0, 0x44, 0x3b, 0x67, 0x40]),
    (Kind::Planes, &[0x48, 0x8b, 0x4f, 0x18]),
    // cmp dword [rdi+0x70], 0: the file descriptor.
    (Kind::DmaBuf, &[0x83, 0x7f, 0x70, 0x00]),
    // mov rbx, [rdi+0x20]: the Y stride.
    (Kind::Shared, &[0x48, 0x8b, 0x5f, 0x20]),
    // mov eax, [rdi+0x28]; mov ecx, [rdi+0x2c]
    (Kind::Gpu(5), &[0x8b, 0x47, 0x28, 0x8b, 0x4f, 0x2c]),
];

/// How a frame holds its picture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Two `Arc<Vec<u8>>` planes at +0x8 (Y) and +0x10 (UV), with strides at +0x18 and +0x20.
    Planes,
    /// An `Arc<dyn AsRef<[u8]>>` at +0x8 and its vtable at +0x10; Y offset and stride at +0x18 and +0x20, UV offset and
    /// stride at +0x28 and +0x30.
    Shared,
    /// A file descriptor at +0x70 (a DMA-BUF or shared memory), its size at +0x68, one stride for both planes at +0x7c,
    /// Y at 0 and UV at the offset at +0x80.
    DmaBuf,
    /// A picture on the GPU only, by its number in the check.
    Gpu(u8),
}

impl Kind {
    /// The kind of a frame whose first word is `word`.
    pub fn of(word: u64) -> Option<Self> {
        let index = if word >= 2 { word - 2 } else { 3 };
        KIND_STARTS.get(usize::try_from(index).ok()?).map(|k| k.0)
    }
}

#[derive(Debug, PartialEq, Eq)]
pub struct Found {
    pub set_frame: usize,
    pub check: usize,
}

impl View<'_> {
    pub fn read(&self, addr: usize, len: usize) -> Option<&[u8]> {
        self.segments.iter().find_map(|s| {
            let at = addr.checked_sub(s.addr)?;
            s.bytes.get(at..at.checked_add(len)?)
        })
    }
    fn u32(&self, addr: usize) -> Option<u32> {
        Some(u32::from_le_bytes(self.read(addr, 4)?.try_into().ok()?))
    }
    fn i32(&self, addr: usize) -> Option<i32> {
        Some(i32::from_le_bytes(self.read(addr, 4)?.try_into().ok()?))
    }
    fn rel(&self, after: usize, at: usize) -> Option<usize> {
        after.checked_add_signed(self.i32(at)? as isize)
    }

    /// The function around `addr`, from `.eh_frame_hdr`'s sorted table.
    pub fn function_at(&self, addr: usize) -> Option<(usize, usize)> {
        let hdr = self.eh_frame_hdr;
        // version 1; .eh_frame pointer pcrel sdata4; count udata4; table datarel sdata4
        if self.read(hdr, 4)? != [1, 0x1b, 0x03, 0x3b] {
            return None;
        }
        let count = self.u32(hdr + 8)? as usize;
        let entry = |i: usize| -> Option<(usize, usize)> {
            Some((self.rel(hdr, hdr + 12 + i * 8)?, self.rel(hdr, hdr + 16 + i * 8)?))
        };
        let (mut lo, mut hi) = (0, count.checked_sub(1)?);
        while lo < hi {
            let mid = (lo + hi).div_ceil(2);
            if entry(mid)?.0 <= addr { lo = mid } else { hi = mid - 1 }
        }
        let (start, fde) = entry(lo)?;
        // length (not the 64-bit form), CIE pointer, pc_begin, pc_range
        if self.u32(fde)? == u32::MAX {
            return None;
        }
        let end = start + usize::try_from(self.i32(fde + 12)?).ok()?;
        (start <= addr && addr < end).then_some((start, end))
    }
}

pub fn locate(view: &View) -> Result<Found, String> {
    let text = view
        .segments
        .iter()
        .filter(|s| !s.exec)
        .find_map(|s| memchr::memmem::find(s.bytes, NEEDLE).map(|i| s.addr + i))
        .ok_or("Phoenix has no Nv12Image::set_frame text")?;
    let mut functions = Vec::new();
    for s in view.segments.iter().filter(|s| s.exec) {
        // lea r64, [rip + rel32]
        for (i, w) in s.bytes.windows(7).enumerate() {
            if (w[0] == 0x48 || w[0] == 0x4c) && w[1] == 0x8d && w[2] & 0xc7 == 0x05 {
                let after = s.addr + i + 7;
                let target = after.checked_add_signed(i32::from_le_bytes([w[3], w[4], w[5], w[6]]) as isize);
                if target.is_some_and(|t| t == text || t + 1 == text) {
                    let f = view.function_at(after - 7).ok_or("the code loading set_frame's text is in no function")?;
                    if !functions.contains(&f) {
                        functions.push(f);
                    }
                }
            }
        }
    }
    let [(set_frame, end)] = functions[..] else {
        return Err(format!("{} functions load set_frame's text, not 1", functions.len()));
    };
    let start = view.read(set_frame, 28).ok_or("set_frame can't be read")?;
    if start[..13] != PROLOGUE || start[17..28] != CALLS_CHECK {
        return Err(format!("set_frame starts differently: {}", hex(start)));
    }
    let slot = view.rel(set_frame + 32, set_frame + 28).ok_or("set_frame's call can't be read")?;
    let check = (view.pointer)(slot).ok_or("set_frame's check can't be found")?;
    let (check_start, check_end) = view.function_at(check).ok_or("set_frame's check is in no function")?;
    if check_start != check || check_end - check > 0x1000 || end <= set_frame {
        return Err("set_frame's check is not a whole function".into());
    }
    let code = view.read(check, check_end - check).ok_or("set_frame's check can't be read")?;
    let missing: Vec<&str> =
        CHECK_READS.iter().filter(|(_, bytes)| memchr::memmem::find(code, bytes).is_none()).map(|r| r.0).collect();
    if !missing.is_empty() {
        return Err(format!("set_frame's check reads frames differently: no {}", missing.join(", no ")));
    }
    let kind_at = memchr::memmem::find(code, &KIND_OF).ok_or("set_frame's check finds the kind differently")?;
    let jump = (kind_at..code.len().saturating_sub(16))
        .find(|&i| code[i..i + 3] == [0x48, 0x8d, 0x05] && code[i + 7..i + 16] == JUMP)
        .ok_or("set_frame's check has no table of kinds")?;
    let table = view.rel(check + jump + 7, check + jump + 3).ok_or("the table of kinds can't be read")?;
    for (i, (kind, starts)) in KIND_STARTS.iter().enumerate() {
        let target = view.rel(table, table + i * 4).ok_or("the table of kinds can't be read")?;
        if !(check..check_end).contains(&target) || view.read(target, starts.len()) != Some(starts) {
            return Err(format!("set_frame's check handles kind {i} ({kind:?}) differently"));
        }
    }
    Ok(Found { set_frame, check })
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().fold(String::new(), |mut s, b| {
        let _ = write!(s, "{b:02x} ");
        s
    })
}

/// Readable segments (address, length, executable) and where `.eh_frame_hdr` is.
pub type Program = (Vec<(usize, usize, bool)>, usize);

/// The running program, as `dl_iterate_phdr` gives it.
#[cfg(target_os = "linux")]
pub fn this_program() -> Option<Program> {
    use libc::{PT_GNU_EH_FRAME, PT_LOAD, dl_iterate_phdr, dl_phdr_info};
    type Out = Option<Program>;
    unsafe extern "C" fn first(info: *mut dl_phdr_info, _size: usize, data: *mut libc::c_void) -> libc::c_int {
        // SAFETY: the loader passes a valid info, and `data` is the `Out` below.
        let (info, out) = unsafe { (&*info, &mut *data.cast::<Out>()) };
        let mut segments = Vec::new();
        let mut hdr = 0;
        for i in 0..usize::from(info.dlpi_phnum) {
            // SAFETY: `dlpi_phdr` has `dlpi_phnum` headers.
            let ph = unsafe { &*info.dlpi_phdr.add(i) };
            let at = info.dlpi_addr as usize + ph.p_vaddr as usize;
            match ph.p_type {
                PT_LOAD if ph.p_flags & libc::PF_R != 0 => {
                    segments.push((at, ph.p_memsz as usize, ph.p_flags & libc::PF_X != 0))
                }
                PT_GNU_EH_FRAME => hdr = at,
                _ => {}
            }
        }
        *out = (hdr != 0).then_some((segments, hdr));
        1 // the first is the program itself
    }
    let mut out: Out = None;
    // SAFETY: `first` matches the callback type and only writes `out`.
    unsafe { dl_iterate_phdr(Some(first), (&raw mut out).cast()) };
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    const PHOENIX: &str = "/opt/discord-phoenix/usr/bin/discord-phoenix";

    #[test]
    fn kinds_follow_the_check() {
        assert_eq!(Kind::of(0), Some(Kind::DmaBuf));
        assert_eq!(Kind::of(1), Some(Kind::DmaBuf));
        assert_eq!(Kind::of(2), Some(Kind::Planes));
        assert_eq!(Kind::of(3), Some(Kind::Gpu(1)));
        assert_eq!(Kind::of(4), Some(Kind::Planes));
        assert_eq!(Kind::of(5), Some(Kind::DmaBuf));
        assert_eq!(Kind::of(6), Some(Kind::Shared));
        assert_eq!(Kind::of(7), Some(Kind::Gpu(5)));
        assert_eq!(Kind::of(8), None);
    }

    /// Runs where Phoenix is installed; elsewhere it says so and passes.
    #[test]
    fn finds_set_frame_in_the_installed_phoenix() {
        let Ok(file) = std::fs::read(PHOENIX) else {
            eprintln!("{PHOENIX} is not here; skipped");
            return;
        };
        let elf = Elf(&file);
        let relocs: HashMap<usize, usize> = elf.relative_relocations().collect();
        let pointer = |at: usize| relocs.get(&at).copied();
        let view = View { segments: elf.segments(), eh_frame_hdr: elf.eh_frame_hdr(), pointer: &pointer };
        let found = locate(&view).unwrap();
        // The addresses objdump showed for the build this was written against.
        if file.len() == 414_224_112 {
            assert_eq!(found, Found { set_frame: 0x13a3dd20, check: 0x13a9acd0 });
        }
    }

    /// Just enough ELF64 reading for the test.
    struct Elf<'a>(&'a [u8]);

    impl<'a> Elf<'a> {
        fn u16(&self, at: usize) -> usize {
            u16::from_le_bytes(self.0[at..at + 2].try_into().unwrap()) as usize
        }
        fn u32(&self, at: usize) -> u32 {
            u32::from_le_bytes(self.0[at..at + 4].try_into().unwrap())
        }
        fn u64(&self, at: usize) -> usize {
            u64::from_le_bytes(self.0[at..at + 8].try_into().unwrap()) as usize
        }
        fn headers(&self) -> impl Iterator<Item = (u32, u32, usize, usize, usize)> + '_ {
            let (off, size, count) = (self.u64(0x20), self.u16(0x36), self.u16(0x38));
            (0..count).map(move |i| {
                let h = off + i * size;
                (self.u32(h), self.u32(h + 4), self.u64(h + 8), self.u64(h + 0x10), self.u64(h + 0x20))
            })
        }
        fn segments(&self) -> Vec<Segment<'a>> {
            let bytes = self.0;
            self.headers()
                .filter(|h| h.0 == 1)
                .map(|(_, flags, off, addr, filesz)| Segment {
                    addr,
                    bytes: &bytes[off..off + filesz],
                    exec: flags & 1 != 0,
                })
                .collect()
        }
        fn eh_frame_hdr(&self) -> usize {
            self.headers().find(|h| h.0 == 0x6474e550).unwrap().3
        }
        /// `R_X86_64_RELATIVE` relocations: where and what.
        fn relative_relocations(&self) -> impl Iterator<Item = (usize, usize)> + '_ {
            let (off, size, count) = (self.u64(0x28), self.u16(0x3a), self.u16(0x3c));
            let rela = (0..count)
                .map(|i| off + i * size)
                .find(|&s| self.u32(s + 4) == 4 && self.u64(s + 0x38) == 24)
                .expect("a RELA section");
            let (start, len) = (self.u64(rela + 0x18), self.u64(rela + 0x20));
            (start..start + len).step_by(24).filter(|&r| self.u64(r + 8) == 8).map(|r| (self.u64(r), self.u64(r + 16)))
        }
    }
}
