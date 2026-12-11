//! Copies the picture out of a Phoenix video frame, laid out as [`crate::locate`] found and checked.

use crate::locate::Kind;

/// A picture in NV12: full-size Y rows of `w` bytes, then half-height UV rows of `2 * ceil(w / 2)` bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct Nv12 {
    pub w: usize,
    pub h: usize,
    pub y: Vec<u8>,
    pub uv: Vec<u8>,
}

impl Nv12 {
    pub fn uv_row(&self) -> usize {
        self.w.div_ceil(2) * 2
    }
}

/// A frame's size: width at +0x90, height at +0x94.
///
/// # Safety
/// `frame` points to a live Phoenix frame.
pub unsafe fn size(frame: *const u8) -> (usize, usize) {
    // SAFETY: as the caller promised.
    unsafe {
        (
            frame.add(0x90).cast::<u32>().read_unaligned() as usize,
            frame.add(0x94).cast::<u32>().read_unaligned() as usize,
        )
    }
}

/// The kind of a frame, from its first word.
///
/// # Safety
/// `frame` points to a live Phoenix frame.
pub unsafe fn kind(frame: *const u8) -> Option<Kind> {
    // SAFETY: as the caller promised.
    Kind::of(unsafe { frame.cast::<u64>().read_unaligned() })
}

/// Copies the picture of a frame whose picture is on the CPU.
///
/// # Safety
/// `frame` points to a live Phoenix frame of a build that [`crate::locate::locate`] accepted.
pub unsafe fn read(frame: *const u8) -> Result<Nv12, String> {
    // SAFETY: as the caller promised, for every read below; the lengths are checked before any plane is read.
    unsafe {
        let (w, h) = size(frame);
        if w == 0 || h == 0 || w > 8192 || h > 8192 {
            return Err(format!("a frame of {w}x{h}"));
        }
        let word = |at: usize| frame.add(at).cast::<usize>().read_unaligned();
        let u32_at = |at: usize| frame.add(at).cast::<u32>().read_unaligned() as usize;
        match kind(frame) {
            Some(Kind::Planes) => {
                let (y, y_len) = vec_in_arc(word(0x8))?;
                let (uv, uv_len) = vec_in_arc(word(0x10))?;
                copy(w, h, (y, y_len, word(0x18)), (uv, uv_len, word(0x20)))
            }
            Some(Kind::Shared) => {
                let (data, vtable) = (word(0x8), word(0x10) as *const usize);
                let align = vtable.add(2).read();
                if align == 0 || !align.is_power_of_two() {
                    return Err("a shared frame's buffer has no alignment".into());
                }
                let as_ref: extern "C" fn(usize) -> Slice = std::mem::transmute(vtable.add(3).read());
                let all = as_ref(data + ((align - 1) & !0xf) + 0x10);
                let part = |offset: usize| (all.ptr.wrapping_add(offset), all.len.saturating_sub(offset));
                let ((y, y_len), (uv, uv_len)) = (part(word(0x18)), part(word(0x28)));
                if word(0x18) > all.len || word(0x28) > all.len {
                    return Err("a shared frame's planes start past its buffer".into());
                }
                copy(w, h, (y, y_len, word(0x20)), (uv, uv_len, word(0x30)))
            }
            Some(Kind::DmaBuf) => {
                let fd = frame.add(0x70).cast::<i32>().read_unaligned();
                let size = word(0x68);
                let (stride, uv_offset) = (u32_at(0x7c), u32_at(0x80));
                if h * stride > uv_offset || uv_offset > size {
                    return Err("a DMA-BUF frame's planes overlap".into());
                }
                let map = Mapped::new(fd, size)?;
                copy(w, h, (map.ptr, uv_offset, stride), (map.ptr.add(uv_offset), size - uv_offset, stride))
            }
            Some(Kind::Gpu(n)) => Err(format!("Discord keeps this video on the GPU only (kind {n})")),
            None => Err("a frame of a kind this library does not know".into()),
        }
    }
}

/// What `AsRef<[u8]>::as_ref` returns, in two registers.
#[repr(C)]
struct Slice {
    ptr: *const u8,
    len: usize,
}

/// The bytes of an `Arc<Vec<u8>>`: after the two counts, the capacity and pointer in either order, then the length.
/// The pointer is the one that is an address; a capacity never is.
unsafe fn vec_in_arc(arc: usize) -> Result<(*const u8, usize), String> {
    if arc == 0 {
        return Err("a frame without its plane".into());
    }
    // SAFETY: the caller's frame holds this Arc.
    let [a, b, len] = unsafe { [0x10, 0x18, 0x20].map(|at| (arc as *const u8).add(at).cast::<usize>().read()) };
    let address = |v: usize| v > u32::MAX as usize;
    let ptr = match (address(a), address(b)) {
        (false, true) => b,
        (true, false) => a,
        _ => return Err("a plane whose pointer can't be told from its capacity".into()),
    };
    Ok((ptr as *const u8, len))
}

/// Copies `rows` rows of `row` bytes `stride` apart from `len` readable bytes at `ptr`.
unsafe fn rows(ptr: *const u8, len: usize, stride: usize, rows: usize, row: usize) -> Result<Vec<u8>, String> {
    if stride < row || (rows - 1).checked_mul(stride).and_then(|n| n.checked_add(row)).is_none_or(|n| n > len) {
        return Err(format!("a plane of {len} bytes is too short for {rows} rows of {row} every {stride}"));
    }
    let mut out = Vec::with_capacity(rows * row);
    for r in 0..rows {
        // SAFETY: checked above that every row lies within `len` bytes.
        out.extend_from_slice(unsafe { std::slice::from_raw_parts(ptr.add(r * stride), row) });
    }
    Ok(out)
}

type Plane = (*const u8, usize, usize);

unsafe fn copy(
    w: usize,
    h: usize,
    (y, y_len, y_stride): Plane,
    (uv, uv_len, uv_stride): Plane,
) -> Result<Nv12, String> {
    let uv_row = w.div_ceil(2) * 2;
    // SAFETY: the caller's planes have the lengths given.
    unsafe {
        Ok(Nv12 { w, h, y: rows(y, y_len, y_stride, h, w)?, uv: rows(uv, uv_len, uv_stride, h.div_ceil(2), uv_row)? })
    }
}

/// A file descriptor's bytes, mapped for reading while a DMA-BUF read is open.
struct Mapped {
    ptr: *const u8,
    len: usize,
    fd: i32,
}

/// `DMA_BUF_IOCTL_SYNC`: `_IOW('b', 0, u64)`.
const DMA_BUF_SYNC: libc::c_ulong = 0x4008_6200;
const SYNC_READ: u64 = 1;
const SYNC_END: u64 = 4;

impl Mapped {
    fn new(fd: i32, len: usize) -> Result<Self, String> {
        if fd < 0 || len == 0 {
            return Err("a DMA-BUF frame without its file".into());
        }
        // Mapping past the end of a file would stop Discord at the first read there.
        // SAFETY: fstat writes into `st`.
        let mut st: libc::stat = unsafe { std::mem::zeroed() };
        let mut end = if unsafe { libc::fstat(fd, &mut st) } == 0 { st.st_size } else { -1 };
        if end <= 0 {
            // SAFETY: a DMA-BUF tells its size this way; its offset means nothing.
            end = unsafe { libc::lseek(fd, 0, libc::SEEK_END) };
        }
        if end < 0 || (end as usize) < len {
            return Err(format!("a DMA-BUF frame's file is {end} bytes, not {len}"));
        }
        // SAFETY: a read-only shared mapping of `len` bytes, which the file has.
        let ptr = unsafe { libc::mmap(std::ptr::null_mut(), len, libc::PROT_READ, libc::MAP_SHARED, fd, 0) };
        if ptr == libc::MAP_FAILED {
            return Err(format!("a DMA-BUF frame could not be mapped: {}", std::io::Error::last_os_error()));
        }
        // Waits for the GPU to finish writing; plain shared memory says no, which is fine.
        // SAFETY: the ioctl reads one u64.
        unsafe { libc::ioctl(fd, DMA_BUF_SYNC, &SYNC_READ) };
        Ok(Self { ptr: ptr.cast(), len, fd })
    }
}

impl Drop for Mapped {
    fn drop(&mut self) {
        // SAFETY: ends the read `new` started, and unmaps what it mapped.
        unsafe {
            libc::ioctl(self.fd, DMA_BUF_SYNC, &(SYNC_READ | SYNC_END));
            libc::munmap(self.ptr as *mut libc::c_void, self.len);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;

    /// A 5x3 picture: Y counts up from 10, UV from 100.
    fn picture() -> Nv12 {
        Nv12 { w: 5, h: 3, y: (10..25).collect(), uv: (100..112).collect() }
    }

    /// A frame of kind `word` with the size of [`picture`].
    fn frame(word: u64) -> [u8; 0xa0] {
        let mut f = [0u8; 0xa0];
        f[..8].copy_from_slice(&word.to_le_bytes());
        f[0x90..0x94].copy_from_slice(&5u32.to_le_bytes());
        f[0x94..0x98].copy_from_slice(&3u32.to_le_bytes());
        f
    }
    fn put(f: &mut [u8], at: usize, v: usize) {
        f[at..at + 8].copy_from_slice(&v.to_le_bytes());
    }
    /// Rows of `p` laid out `stride` apart with junk between.
    fn strided(p: &[u8], row: usize, stride: usize) -> Vec<u8> {
        p.chunks(row).flat_map(|r| r.iter().copied().chain(std::iter::repeat_n(0xee, stride - row))).collect()
    }

    #[test]
    fn planes_in_arcs_are_copied_whatever_order_the_vec_has() {
        let want = picture();
        let y = strided(&want.y, 5, 8);
        let uv = strided(&want.uv, 6, 7);
        for cap_first in [true, false] {
            // An ArcInner<Vec<u8>>: strong, weak, then the Vec's three words.
            let arc = |v: &Vec<u8>| -> Box<[usize; 5]> {
                let (p, c) = (v.as_ptr() as usize, v.capacity());
                Box::new(if cap_first { [1, 1, c, p, v.len()] } else { [1, 1, p, c, v.len()] })
            };
            let (ya, uva) = (arc(&y), arc(&uv));
            let mut f = frame(2);
            put(&mut f, 0x8, ya.as_ptr() as usize);
            put(&mut f, 0x10, uva.as_ptr() as usize);
            put(&mut f, 0x18, 8);
            put(&mut f, 0x20, 7);
            assert_eq!(unsafe { read(f.as_ptr()) }.unwrap(), want);
        }
    }

    #[test]
    fn a_short_plane_is_refused() {
        let want = picture();
        let y = want.y[..12].to_vec();
        let uv = want.uv.clone();
        let ya = Box::new([1, 1, y.capacity(), y.as_ptr() as usize, y.len()]);
        let uva = Box::new([1, 1, uv.capacity(), uv.as_ptr() as usize, uv.len()]);
        let mut f = frame(4);
        put(&mut f, 0x8, ya.as_ptr() as usize);
        put(&mut f, 0x10, uva.as_ptr() as usize);
        put(&mut f, 0x18, 5);
        put(&mut f, 0x20, 6);
        assert!(unsafe { read(f.as_ptr()) }.unwrap_err().contains("too short"));
    }

    #[test]
    fn a_shared_buffer_is_read_through_its_vtable() {
        let want = picture();
        let mut all = vec![0xee; 3];
        all.extend(strided(&want.y, 5, 6));
        let uv_at = all.len() + 2;
        all.extend([0xee; 2]);
        all.extend(want.uv.iter());
        let all: Arc<Vec<u8>> = Arc::new(all);
        // The data pointer as an `Arc<dyn>` holds it: the ArcInner, whose value is 16 bytes in for this alignment.
        static mut BYTES: (usize, usize) = (0, 0);
        unsafe { BYTES = (all.as_ptr() as usize, all.len()) };
        extern "C" fn as_ref(value: usize) -> Slice {
            assert_eq!(value, 0x1000 + 0x10);
            let (ptr, len) = unsafe { BYTES };
            Slice { ptr: ptr as *const u8, len }
        }
        let vtable: [usize; 4] = [0, 24, 8, as_ref as extern "C" fn(usize) -> Slice as usize];
        let mut f = frame(6);
        put(&mut f, 0x8, 0x1000);
        put(&mut f, 0x10, vtable.as_ptr() as usize);
        put(&mut f, 0x18, 3);
        put(&mut f, 0x20, 6);
        put(&mut f, 0x28, uv_at);
        put(&mut f, 0x30, 6);
        assert_eq!(unsafe { read(f.as_ptr()) }.unwrap(), want);
    }

    #[test]
    fn a_frame_in_a_file_is_mapped_and_read() {
        let want = picture();
        let stride = 8;
        let mut bytes = strided(&want.y, 5, stride);
        let uv_offset = bytes.len() + stride;
        bytes.resize(uv_offset, 0xee);
        bytes.extend(strided(&want.uv, 6, stride));
        let fd = unsafe { libc::memfd_create(c"frame".as_ptr(), 0) };
        assert!(fd >= 0);
        assert_eq!(unsafe { libc::write(fd, bytes.as_ptr().cast(), bytes.len()) }, bytes.len() as isize);
        let mut f = frame(5);
        put(&mut f, 0x68, bytes.len());
        f[0x70..0x74].copy_from_slice(&fd.to_le_bytes());
        f[0x7c..0x80].copy_from_slice(&(stride as u32).to_le_bytes());
        f[0x80..0x84].copy_from_slice(&(uv_offset as u32).to_le_bytes());
        assert_eq!(unsafe { read(f.as_ptr()) }.unwrap(), want);
        // A size past the file's end is refused rather than mapped.
        put(&mut f, 0x68, bytes.len() + 4096);
        assert!(unsafe { read(f.as_ptr()) }.unwrap_err().contains("bytes, not"));
        unsafe { libc::close(fd) };
    }

    #[test]
    fn a_gpu_frame_says_so() {
        assert!(unsafe { read(frame(3).as_ptr()) }.unwrap_err().contains("GPU only (kind 1)"));
        assert!(unsafe { read(frame(7).as_ptr()) }.unwrap_err().contains("GPU only (kind 5)"));
    }
}
