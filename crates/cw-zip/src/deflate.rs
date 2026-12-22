//! Raw deflate and inflate through the C zlib library.
//!
//! Fusion's deflated members are byte-identical to stock zlib's raw deflate at level 6 with a
//! 32 KiB window, memLevel 8 and the default strategy. Other deflate implementations (including
//! zlib-ng and the pure-Rust ports) emit different, equally valid bytes, so this crate builds the
//! reference zlib from source and links it statically. Setting `LIBZ_SYS_STATIC=0` in the build
//! environment would let a system zlib in, and with it possibly different output; the tests
//! detect that.

use std::ffi::CStr;

use flate2::{Compress, Compression, Decompress, FlushCompress, FlushDecompress, Status};

use crate::error::{Result, ZipError};

/// Deflate compression level (stock zlib level 6 recompresses the sample deflate members
/// byte-exactly).
pub const DEFLATE_LEVEL: u32 = 6;
/// Base-two logarithm of the deflate window size (raw deflate, no zlib wrapper).
pub const WINDOW_BITS: u8 = 15;
/// zlib memLevel: the size of the internal hash state (flate2 always initialises zlib with 8).
pub const MEM_LEVEL: u8 = 8;

/// Version string of the zlib library actually linked (for example `"1.3.1"`).
///
/// A zlib-ng build in compatibility mode reports a version containing `zlib-ng`.
#[must_use]
pub fn zlib_version() -> &'static str {
    // SAFETY: zlibVersion takes no arguments and returns a pointer to a static NUL-terminated
    // string owned by the library.
    let version = unsafe { CStr::from_ptr(libz_sys::zlibVersion()) };
    version.to_str().unwrap_or("")
}

/// Upper bound of the raw deflate output size for `len` input bytes at the default memLevel
/// (zlib's own bound without the stream wrapper).
#[must_use]
pub const fn deflate_bound(len: usize) -> usize {
    len + (len >> 12) + (len >> 14) + (len >> 25) + 7
}

/// Upper bound of the size `len` bytes of raw deflate data can expand to.
///
/// The densest deflate code spends two bits on a 258-byte match, so no stream expands by more
/// than 1032 times (plus a few bytes for the block headers). Sizes recorded in an archive are
/// untrusted; buffers are reserved up to this bound only, never beyond what the input can
/// produce.
#[must_use]
pub const fn inflate_bound(len: usize) -> usize {
    len.saturating_mul(1032).saturating_add(1024)
}

/// A reusable raw deflate compressor with Fusion's parameters.
///
/// Reusing one value across members avoids reallocating zlib's state for each member.
#[derive(Debug)]
pub struct Deflater {
    inner: Compress,
}

impl Default for Deflater {
    fn default() -> Self {
        Self::new()
    }
}

impl Deflater {
    /// A compressor at level [`DEFLATE_LEVEL`], window [`WINDOW_BITS`], memLevel
    /// [`MEM_LEVEL`], default strategy, without zlib header.
    #[must_use]
    pub fn new() -> Self {
        Self {
            inner: Compress::new_with_window_bits(
                Compression::new(DEFLATE_LEVEL),
                false,
                WINDOW_BITS,
            ),
        }
    }

    /// Compress `input` as one complete raw deflate stream and append it to `out`.
    ///
    /// # Errors
    ///
    /// [`ZipError::Corrupt`] if zlib reports an internal error (not expected in practice).
    pub fn compress_into(&mut self, input: &[u8], out: &mut Vec<u8>) -> Result<()> {
        self.inner.reset();
        out.reserve(deflate_bound(input.len()));
        loop {
            let consumed = usize::try_from(self.inner.total_in()).unwrap_or(usize::MAX);
            let status = self
                .inner
                .compress_vec(&input[consumed..], out, FlushCompress::Finish)
                .map_err(|_| ZipError::Corrupt("deflate failed"))?;
            match status {
                Status::StreamEnd => return Ok(()),
                Status::Ok | Status::BufError => out.reserve(out.capacity().max(64)),
            }
        }
    }
}

/// A reusable raw inflater for whole members.
#[derive(Debug)]
pub struct Inflater {
    inner: Decompress,
}

impl Default for Inflater {
    fn default() -> Self {
        Self::new()
    }
}

impl Inflater {
    /// Swap this inflater's context with `other`: lends it to a member decoder and takes it
    /// back.
    pub(crate) fn lend(&mut self, other: &mut Decompress) {
        std::mem::swap(&mut self.inner, other);
    }

    /// A raw (headerless) inflater.
    #[must_use]
    pub fn new() -> Self {
        Self {
            inner: Decompress::new_with_window_bits(false, WINDOW_BITS),
        }
    }

    /// Inflate the raw deflate stream `input`, which must expand to exactly `expected_len`
    /// bytes and end exactly at the end of `input`, and append the result to `out`. On error
    /// `out` is left as it was.
    ///
    /// `expected_len` may come from an untrusted header: at most [`inflate_bound`] of the
    /// input's length is reserved up front, and the output never grows past `expected_len + 1`.
    ///
    /// # Errors
    ///
    /// [`ZipError::Corrupt`] for malformed or truncated data or data after the end of the
    /// stream, [`ZipError::SizeMismatch`] when the stream expands to a different length.
    pub fn inflate_into(
        &mut self,
        input: &[u8],
        expected_len: usize,
        out: &mut Vec<u8>,
    ) -> Result<()> {
        let start = out.len();
        let result = self.inflate_inner(input, expected_len, start, out);
        if result.is_err() {
            out.truncate(start);
        }
        result
    }

    fn inflate_inner(
        &mut self,
        input: &[u8],
        expected_len: usize,
        start: usize,
        out: &mut Vec<u8>,
    ) -> Result<()> {
        self.inner.reset(false);
        // One spare byte so that a stream longer than recorded is detected, not truncated.
        out.reserve(
            expected_len
                .min(inflate_bound(input.len()))
                .saturating_add(1),
        );
        loop {
            let (before_in, before_out) = (self.inner.total_in(), self.inner.total_out());
            let consumed = usize::try_from(before_in).unwrap_or(usize::MAX);
            let status = self
                .inner
                .decompress_vec(&input[consumed..], out, FlushDecompress::Finish)
                .map_err(|_| ZipError::Corrupt("invalid deflate data"))?;
            let produced = out.len() - start;
            if produced > expected_len {
                return Err(ZipError::SizeMismatch {
                    expected: expected_len as u64,
                    actual: produced as u64,
                });
            }
            if status == Status::StreamEnd {
                if produced != expected_len {
                    return Err(ZipError::SizeMismatch {
                        expected: expected_len as u64,
                        actual: produced as u64,
                    });
                }
                if self.inner.total_in() != input.len() as u64 {
                    return Err(ZipError::Corrupt(
                        "data after the end of the deflate stream",
                    ));
                }
                return Ok(());
            }
            if out.len() == out.capacity() {
                // Grow geometrically, but never past one byte more than the recorded size.
                let room = (expected_len + 1).saturating_sub(produced);
                out.reserve(room.min(out.capacity().max(64)));
            } else if self.inner.total_in() == before_in && self.inner.total_out() == before_out {
                return Err(ZipError::Corrupt("deflate stream ends early"));
            }
        }
    }
}
