//! A zlib-format compressor over stock zlib, whose output the image writers must match.

use libz_sys as z;

unsafe extern "C" fn zalloc(_opaque: z::voidpf, items: z::uInt, size: z::uInt) -> z::voidpf {
    // SAFETY: calloc with any sizes is defined; zlib handles a null result.
    unsafe { libc::calloc(items as libc::size_t, size as libc::size_t) }
}

unsafe extern "C" fn zfree(_opaque: z::voidpf, address: z::voidpf) {
    // SAFETY: zlib frees only what zalloc returned.
    unsafe { libc::free(address) }
}

/// zlib compression strategies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Strategy {
    /// `Z_FILTERED`.
    Filtered,
}

/// A streaming zlib compressor.
pub struct Deflater {
    stream: Box<z::z_stream>,
}

impl Deflater {
    /// A compressor with the given level, window bits (zlib header and trailer included),
    /// memory level and strategy.
    ///
    /// # Panics
    /// Panics if zlib rejects the parameters.
    #[must_use]
    pub fn new(level: i32, window_bits: i32, mem_level: i32, strategy: Strategy) -> Self {
        let mut stream = Box::new(z::z_stream {
            next_in: std::ptr::null_mut(),
            avail_in: 0,
            total_in: 0,
            next_out: std::ptr::null_mut(),
            avail_out: 0,
            total_out: 0,
            msg: std::ptr::null_mut(),
            state: std::ptr::null_mut(),
            zalloc,
            zfree,
            opaque: std::ptr::null_mut(),
            data_type: 0,
            adler: 0,
            reserved: 0,
        });
        let strategy = match strategy {
            Strategy::Filtered => z::Z_FILTERED,
        };
        let size = i32::try_from(std::mem::size_of::<z::z_stream>()).unwrap_or(i32::MAX);
        // SAFETY: the stream carries valid allocator callbacks; zlib initialises the rest.
        let rc = unsafe {
            z::deflateInit2_(
                &mut *stream,
                level,
                z::Z_DEFLATED,
                window_bits,
                mem_level,
                strategy,
                z::zlibVersion(),
                size,
            )
        };
        assert_eq!(rc, z::Z_OK, "zlib rejected the compression parameters");
        Self { stream }
    }

    fn run(&mut self, input: &[u8], flush: i32, out: &mut Vec<u8>) {
        let mut buf = [0u8; 16384];
        self.stream.next_in = input.as_ptr().cast_mut();
        self.stream.avail_in = u32::try_from(input.len()).unwrap_or(u32::MAX);
        loop {
            self.stream.next_out = buf.as_mut_ptr();
            self.stream.avail_out = buf.len() as u32;
            // SAFETY: next_in/next_out point at live buffers of the stated sizes.
            let rc = unsafe { z::deflate(&mut *self.stream, flush) };
            let produced = buf.len() - self.stream.avail_out as usize;
            out.extend_from_slice(&buf[..produced]);
            if rc == z::Z_STREAM_END {
                break;
            }
            assert!(rc == z::Z_OK || rc == z::Z_BUF_ERROR, "zlib deflate failed");
            if self.stream.avail_in == 0 && self.stream.avail_out != 0 {
                break;
            }
        }
    }

    /// Compresses `input` without flushing, appending output to `out`.
    pub fn push(&mut self, input: &[u8], out: &mut Vec<u8>) {
        self.run(input, z::Z_NO_FLUSH, out);
    }

    /// Ends the stream, appending the rest of the output to `out`.
    pub fn finish(&mut self, out: &mut Vec<u8>) {
        self.run(&[], z::Z_FINISH, out);
    }
}

impl Drop for Deflater {
    fn drop(&mut self) {
        // SAFETY: the stream was initialised by deflateInit2_ and is ended once.
        unsafe {
            z::deflateEnd(&mut *self.stream);
        }
    }
}
