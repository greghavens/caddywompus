//! Zstandard (ZIP method 93) support: a reusable compressor with explicit options, and a
//! reusable inflater with a provable memory bound.
//!
//! Measured result: recompressing the decoded payload of every zstd member of the sample
//! archives with [`ZstdDeflater`]'s default settings gives the member's bytes exactly. Those
//! settings are ours: libzstd's streaming API (`ZSTD_compressStream2`) at level 3, frame
//! checksum on, no frame content size, no dictionary, `nbWorkers` 8 with the default job size,
//! and the level's default window (the level-3 preset declares a 2 MiB window whatever the
//! input size, which is the window every sample member declares). With libzstd's one-shot
//! API (`ZSTD_compress2`) the declared window shrinks to the input size, so small payloads do
//! not match; [`ZstdDeflater`] therefore uses the streaming API, re-initialising the context
//! per member the way [`crate::Deflater`] resets per member.
//!
//! The byte-exact match was measured against libzstd 1.5.7, built from source by `zstd-sys`
//! and pinned in `Cargo.lock`: libzstd 1.6.0 diverges on some members, and a different zstd
//! binding or library version is not guaranteed to emit the same bytes. See `UNCERTAIN.md`.

use std::io::{self, BufRead, Read, Write};

use zstd::stream::write::Encoder;
use zstd::zstd_safe::{CCtx, CParameter, DCtx, DParameter, InBuffer, OutBuffer, Strategy};

use crate::error::{Result, ZipError};

/// Default compression level (the level at which the sample members recompress byte-exactly).
pub const ZSTD_LEVEL: i32 = 3;

/// Largest window size (base-two logarithm) the inflater accepts.
///
/// A frame header can declare a window up to 2^31 bytes and libzstd would reserve that much
/// address space for it, so anything above this bound is rejected while the header is still
/// being read, before any window is allocated. 27 is libzstd's own default limit
/// (`ZSTD_WINDOWLOG_LIMIT_DEFAULT`) and covers every mainstream encoder (the zstd command
/// line's `--long` tops out at 27); the sample members declare 21. It is set explicitly on the
/// context so the bound does not depend on the linked library's defaults.
pub const ZSTD_WINDOW_LOG_MAX: u32 = 27;

/// Version string of the zstd library actually linked (for example `"1.5.7"`).
///
/// The byte-exact match with the sample members was measured against this library; a different
/// version may emit different, equally valid frames.
#[must_use]
pub fn zstd_version() -> &'static str {
    zstd::zstd_safe::version_string()
}

/// The frame magic number (RFC 8878 section 3.1.1).
const ZSTD_MAGIC: u32 = 0xFD2FB528;

/// The first of the sixteen skippable frame magic numbers (RFC 8878 section 3.1.2);
/// the variants run from this value up to `ZSTD_MAGIC_SKIPPABLE_START + 15`.
const ZSTD_MAGIC_SKIPPABLE_START: u32 = 0x184D2A50;

/// The mask isolating the four variant bits of a skippable frame magic number.
const ZSTD_MAGIC_SKIPPABLE_MASK: u32 = 0xFFFF_FFF0;

/// The length of a skippable frame's header: the magic number followed by the
/// little-endian content length (RFC 8878 section 3.1.2).
const ZSTD_SKIPPABLE_HEADER: usize = 8;

/// Classify the frame boundary at `inp.pos`, scanning past skippable frames, and
/// check the window every real frame declares before the decoder reads it.
///
/// Returns `false` when skippable frames have run to the end of the input, leaving
/// no frame to decode; `true` when the decoder should continue at `inp.pos`. A
/// truncated frame header, a skippable frame without its full content, or empty
/// input at the very start is left for the decoder to classify: it reports the
/// stall itself.
fn check_frame_boundary(input: &[u8], inp: &mut InBuffer<'_>) -> Result<bool> {
    loop {
        let rest = &input[inp.pos..];
        if rest.is_empty() {
            // Reached only by skipping skippable frames; empty input at the very
            // start falls through so the decoder reports the stream ending early.
            return Ok(inp.pos == 0);
        }
        let magic = if rest.len() >= 4 {
            u32::from_le_bytes(rest[..4].try_into().unwrap())
        } else {
            // Fewer than four bytes start no frame: after a completed frame that
            // is data following the frame; at the start it is a truncated stream,
            // left for the decoder's stall detection to report.
            if inp.pos == 0 {
                return Ok(true);
            }
            return Err(ZipError::Corrupt("data after the end of the zstd frame"));
        };
        if magic == ZSTD_MAGIC {
            // Check the window declared by the frame header before the decoder
            // reads it: the library's single-pass shortcut allocates it without
            // consulting the context's cap, so a frame declaring a window above
            // the bound would otherwise be accepted here and rejected on the
            // chunked path.
            if let Some(window) = frame_window_size(rest)?
                && window > 1u64 << ZSTD_WINDOW_LOG_MAX
            {
                return Err(ZipError::Corrupt("invalid zstd data"));
            }
            return Ok(true);
        }
        if magic & ZSTD_MAGIC_SKIPPABLE_MASK == ZSTD_MAGIC_SKIPPABLE_START {
            // A skippable frame is eight header bytes plus its declared content;
            // scan past it so the frame that follows gets the same check. A
            // truncated skippable frame is left for the decoder to stall on.
            if rest.len() >= ZSTD_SKIPPABLE_HEADER {
                let content = u32::from_le_bytes(rest[4..8].try_into().unwrap()) as usize;
                if content <= rest.len() - ZSTD_SKIPPABLE_HEADER {
                    inp.pos += ZSTD_SKIPPABLE_HEADER + content;
                    continue;
                }
            }
            return Ok(true);
        }
        // Unknown magic: after a completed frame this is data following the frame;
        // at the very start of the input the decoder classifies it.
        if inp.pos == 0 {
            return Ok(true);
        }
        return Err(ZipError::Corrupt("data after the end of the zstd frame"));
    }
}

/// The window size declared by the frame header at the start of `rest`, or `None` when
/// `rest` does not start with a complete zstd frame header: a non-zstd magic, a skippable
/// frame, or a truncated header is left for the decoder to classify.
///
/// The window is checked here because libzstd's single-pass shortcut inside
/// `ZSTD_decompressStream` allocates it straight from the frame header, without consulting
/// the context's `WindowLogMax`, so a frame that declares its content size can slip past
/// the cap set on the context.
fn frame_window_size(rest: &[u8]) -> Result<Option<u64>> {
    if rest.len() < 5 || u32::from_le_bytes(rest[..4].try_into().unwrap()) != ZSTD_MAGIC {
        return Ok(None);
    }
    let fhd = rest[4];
    // The reserved bit must be zero; libzstd rejects it while reading the header.
    if fhd & 0x08 != 0 {
        return Err(ZipError::Corrupt("invalid zstd data"));
    }
    let dict_id_size = [0usize, 1, 2, 4][usize::from(fhd & 3)];
    let single_segment = (fhd >> 5) & 1 != 0;
    let fcs_id = usize::from(fhd >> 6);
    let fcs_field = [0usize, 2, 4, 8][fcs_id];
    let header_len = 5
        + usize::from(!single_segment)
        + dict_id_size
        + fcs_field
        + usize::from(single_segment && fcs_id == 0);
    if rest.len() < header_len {
        return Ok(None);
    }
    let window_size = if single_segment {
        // The window is the frame content size, which a single-segment header always
        // carries: one byte for fcsID 0, otherwise 2, 4 or 8.
        let fcs = &rest[5..5 + [1usize, 2, 4, 8][fcs_id]];
        match fcs_id {
            0 => u64::from(fcs[0]),
            1 => u64::from(u16::from_le_bytes(fcs.try_into().unwrap())) + 256,
            2 => u64::from(u32::from_le_bytes(fcs.try_into().unwrap())),
            _ => u64::from_le_bytes(fcs.try_into().unwrap()),
        }
    } else {
        // Window descriptor: windowLog = 10 + (byte >> 3), plus an eighth-window
        // fraction in the low three bits.
        let wl = rest[5];
        let window_log = (wl >> 3) + 10;
        if window_log > 31 {
            return Err(ZipError::Corrupt("invalid zstd data"));
        }
        let window = 1u64 << window_log;
        window + (window >> 3) * u64::from(wl & 7)
    };
    Ok(Some(window_size))
}

/// Size of the initial output reservation for whole-member decompression.
///
/// `expected_len` comes from an untrusted header and the expansion bound is 32768:1 of
/// the input, so reserving the bound up front would let a forged size drive a huge
/// allocation; the buffer grows geometrically instead. Keep this small (the tests bound
/// the reservation below 4 KiB).
pub(crate) const INITIAL_RESERVE: usize = 1024;

/// Upper bound of the size `len` bytes of zstd data can expand to.
///
/// The densest zstd blocks are run-length blocks: a four-byte block header and repeat content
/// encodes a full 128 KiB block (`ZSTD_BLOCKSIZE_MAX`), so no stream expands by more than
/// 32768 times (plus slack for the frame and block headers). Sizes recorded in an archive are
/// untrusted; buffers are reserved up to this bound only, never beyond what the input can
/// produce.
#[must_use]
pub const fn zstd_inflate_bound(len: usize) -> usize {
    len.saturating_mul(32_768).saturating_add(1_024)
}

/// Compression parameters of zstd members.
///
/// The default is the parameter set the sample members recompress byte-exactly with: level
/// [`ZSTD_LEVEL`], frame checksum on, no frame content size, no dictionary, and no explicit
/// window or strategy (the level-3 preset declares a 2 MiB window, which every sample member
/// shows).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZstdOptions {
    /// Compression level.
    pub level: i32,
    /// Base-two logarithm of the window size; `None` uses the level's preset default.
    pub window_log: Option<u32>,
    /// Write the frame's XXH64 checksum. The sample members have it.
    pub checksum: bool,
    /// Write the frame content size. The sample members do not. The input length is pledged to
    /// the encoder when set, because libzstd omits the field for an unknown total size.
    pub content_size: bool,
    /// Compression strategy; `None` uses the level preset's default.
    pub strategy: Option<Strategy>,
}

impl Default for ZstdOptions {
    /// The parameters the sample members recompress byte-exactly with.
    fn default() -> Self {
        Self {
            level: ZSTD_LEVEL,
            window_log: None,
            checksum: true,
            content_size: false,
            strategy: None,
        }
    }
}

/// A reusable zstd compressor with explicit [`ZstdOptions`].
///
/// Each [`compress_into`](Self::compress_into) call emits one complete frame (one per member,
/// as in the sample archives): the context is re-initialised at the options' level and parameters before
/// every frame, so reusing one value gives the same bytes as a fresh compressor for every
/// member.
pub struct ZstdDeflater {
    options: ZstdOptions,
    cctx: CCtx<'static>,
}

impl Default for ZstdDeflater {
    fn default() -> Self {
        Self::new()
    }
}

impl std::fmt::Debug for ZstdDeflater {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ZstdDeflater")
            .field("options", &self.options)
            .finish_non_exhaustive()
    }
}

impl ZstdDeflater {
    /// A compressor at [`ZstdOptions::default`], the parameters the sample members recompress byte-exactly with.
    #[must_use]
    pub fn new() -> Self {
        Self::with_options(ZstdOptions::default())
    }

    /// A compressor at `options`.
    #[must_use]
    pub fn with_options(options: ZstdOptions) -> Self {
        Self {
            options,
            cctx: CCtx::create(),
        }
    }

    /// The options in use.
    #[must_use]
    pub const fn options(&self) -> &ZstdOptions {
        &self.options
    }

    /// Compress `input` as one complete zstd frame and append it to `out`.
    ///
    /// # Errors
    ///
    /// [`ZipError::Io`] with kind [`io::ErrorKind::InvalidInput`] if `options.window_log` is
    /// above [`ZSTD_WINDOW_LOG_MAX`], the largest window the inflater accepts: emitting such a
    /// frame would produce a member this crate's own reader rejects. [`ZipError::Corrupt`] if
    /// the compressor reports an internal error (not expected in practice) or the options are
    /// invalid for the linked library.
    pub fn compress_into(&mut self, input: &[u8], out: &mut Vec<u8>) -> Result<()> {
        if let Some(window_log) = self.options.window_log
            && window_log > ZSTD_WINDOW_LOG_MAX
        {
            return Err(ZipError::Io(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!(
                    "zstd window_log {window_log} exceeds the {}-bit window the reader accepts",
                    ZSTD_WINDOW_LOG_MAX
                ),
            )));
        }
        let corrupt = |_: zstd::zstd_safe::ErrorCode| ZipError::Corrupt("zstd compression failed");
        self.cctx
            .init(self.options.level)
            .map_err(|_| ZipError::Corrupt("zstd init failed"))?;
        let options = &self.options;
        self.cctx
            .set_parameter(CParameter::ChecksumFlag(options.checksum))
            .map_err(corrupt)?;
        self.cctx
            .set_parameter(CParameter::ContentSizeFlag(options.content_size))
            .map_err(corrupt)?;
        // No dictionary: the sample members carry none, and the writer has no dictionary support.
        self.cctx
            .set_parameter(CParameter::DictIdFlag(false))
            .map_err(corrupt)?;
        // Measured: with nbWorkers = 8 (jobSize at its default) every corpus member recompresses
        // byte-exactly; single-threaded, five members differ. The worker count is
        // fixed here, so the frame bytes stay machine-independent.
        self.cctx
            .set_parameter(CParameter::NbWorkers(8))
            .map_err(corrupt)?;
        if let Some(window_log) = options.window_log {
            self.cctx
                .set_parameter(CParameter::WindowLog(window_log))
                .map_err(corrupt)?;
        }
        if let Some(strategy) = options.strategy {
            self.cctx
                .set_parameter(CParameter::Strategy(strategy))
                .map_err(corrupt)?;
        }
        // `raw::Encoder::with_context` resets the session (which clears any pledged size), so
        // the pledge is set on the raw encoder afterwards. The streaming encoder only writes
        // the frame content size when the total input size is known: libzstd silently clears
        // the flag for an unknown size. (The default options never pledge, so the byte-exact
        // recompression of the sample members is unaffected.)
        let mut raw = zstd::stream::raw::Encoder::with_context(&mut self.cctx);
        if options.content_size {
            raw.set_pledged_src_size(Some(input.len() as u64))
                .map_err(io_of)?;
        }
        let mut encoder = Encoder::with_encoder(out, raw);
        encoder.write_all(input).map_err(io_of)?;
        encoder.finish().map_err(io_of)?;
        Ok(())
    }
}

fn io_of(_: io::Error) -> ZipError {
    // The destination of a compressor is a Vec, which cannot fail; every I/O error here came
    // from the compressor itself.
    ZipError::Corrupt("zstd compression failed")
}

/// A reusable zstd inflater for whole members.
///
/// The context rejects frames whose declared window is larger than [`ZSTD_WINDOW_LOG_MAX`]
/// while reading the frame header, before any window is allocated, so a forged header cannot
/// make the library reserve a huge window.
pub struct ZstdInflater {
    dctx: DCtx<'static>,
}

impl Default for ZstdInflater {
    fn default() -> Self {
        Self::new()
    }
}

impl std::fmt::Debug for ZstdInflater {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ZstdInflater").finish_non_exhaustive()
    }
}

impl ZstdInflater {
    /// An inflater with the window capped at [`ZSTD_WINDOW_LOG_MAX`].
    #[must_use]
    pub fn new() -> Self {
        let mut dctx = DCtx::create();
        dctx.set_parameter(DParameter::WindowLogMax(ZSTD_WINDOW_LOG_MAX))
            .expect("setting the window limit cannot fail");
        dctx.init()
            .expect("initialising a fresh context cannot fail");
        Self { dctx }
    }

    /// Decompress the zstd stream `input` — one or more concatenated frames, with any
    /// skippable frames scanned past — which must expand to exactly `expected_len` bytes
    /// and end exactly at the end of `input`, and append the result to `out`. On error `out`
    /// is left as it was.
    ///
    /// `expected_len` may come from an untrusted header: the output buffer starts with a
    /// small reservation and grows geometrically as the stream produces, so a forged size
    /// reserves nothing large, and the produced length is checked against `expected_len`
    /// after every decode step, with `out` restored on mismatch.
    ///
    /// # Errors
    ///
    /// [`ZipError::Corrupt`] for malformed or truncated data or data after the end of the
    /// frame, [`ZipError::SizeMismatch`] when the frames expand to a different length.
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
        self.dctx
            .init()
            .map_err(|_| ZipError::Corrupt("zstd init failed"))?;
        // Start from a small reservation and let the loop below grow geometrically: a
        // forged `expected_len` must not drive a large allocation before the data it
        // describes has even been read.
        out.reserve(INITIAL_RESERVE);
        let mut inp = InBuffer::around(input);
        // libzstd concatenates frames by itself and skips skippable frames, so the
        // member may hold more than one frame: classify the boundary before the
        // first frame (whose check cannot end the input, empty input included) and
        // again after every completed frame.
        let mut decoding = check_frame_boundary(input, &mut inp)?;
        loop {
            if !decoding {
                // Skippable frames ran to the end of the input without a frame
                // following: whatever the frames produced must fill the member.
                let produced = out.len() - start;
                if produced != expected_len {
                    return Err(ZipError::SizeMismatch {
                        expected: expected_len as u64,
                        actual: produced as u64,
                    });
                }
                return Ok(());
            }
            let (before_in, before_out) = (inp.pos, out.len());
            let pos = out.len();
            // A return of 0 means the frame ended; anything else is a hint for the next call.
            let hint = {
                let mut obuf = OutBuffer::around_pos(out, pos);
                self.dctx
                    .decompress_stream(&mut obuf, &mut inp)
                    .map_err(|_| ZipError::Corrupt("invalid zstd data"))?
            };
            let produced = out.len() - start;
            if produced > expected_len {
                return Err(ZipError::SizeMismatch {
                    expected: expected_len as u64,
                    actual: produced as u64,
                });
            }
            if hint == 0 {
                decoding = if inp.pos == input.len() {
                    false
                } else {
                    // The frame ended with input left: it must start the next frame
                    // or a skippable one.
                    check_frame_boundary(input, &mut inp)?
                };
                continue;
            }
            if out.len() == out.capacity() {
                // Grow geometrically, but never past one byte more than the recorded size.
                let room = (expected_len + 1).saturating_sub(produced);
                out.reserve(room.min(out.capacity().max(64)));
            } else if inp.pos == before_in && out.len() == before_out {
                return Err(ZipError::Corrupt("zstd stream ends early"));
            }
        }
    }
}

/// A reader that counts the bytes consumed from it, for the check that a zstd stream fills its
/// member exactly.
pub(crate) struct CountRead<R> {
    inner: R,
    pub(crate) consumed: u64,
}

impl<R> CountRead<R> {
    pub(crate) const fn new(inner: R) -> Self {
        Self { inner, consumed: 0 }
    }
}

impl<R: BufRead> BufRead for CountRead<R> {
    fn fill_buf(&mut self) -> io::Result<&[u8]> {
        self.inner.fill_buf()
    }

    fn consume(&mut self, amt: usize) {
        self.consumed += amt as u64;
        self.inner.consume(amt);
    }
}

impl<R: Read> Read for CountRead<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let n = self.inner.read(buf)?;
        self.consumed += n as u64;
        Ok(n)
    }
}
