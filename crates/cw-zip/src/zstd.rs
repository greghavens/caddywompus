//! Zstandard (ZIP method 93) support: a reusable compressor with explicit options, and a
//! single-frame decoder that reads members the way Fusion's reader does.
//!
//! Writing: Fusion compresses each member as one frame with libzstd's streaming API at level 3,
//! frame checksum on, no pledged size (so no frame content size), no dictionary and 8 worker
//! threads, feeding the input in 64 KiB pieces and then ending the frame. The level-3 preset
//! then declares a 2 MiB window whatever the input size. [`ZstdDeflater`]'s defaults do the
//! same, so its frames are Fusion's byte for byte. libzstd's one-shot API (`ZSTD_compress2`)
//! would shrink the declared window to the input size, so it is not used.
//!
//! The byte-exact match was measured against libzstd 1.5.7, built from source by `zstd-sys`
//! and pinned in `Cargo.lock`: libzstd 1.6.0 diverges on some members.
//!
//! Reading: a member holds exactly one frame. The decoder is fed the member in 128 KiB pieces
//! and decodes into a 64 KiB output buffer, with libzstd's default window limit
//! ([`ZSTD_WINDOW_LOG_MAX`]); it stops at the end of the first frame (a skippable frame ends
//! it too, having produced nothing), and whatever follows that frame in the member is never
//! looked at. The member's size and CRC-32 are then checked as for every method, so a member
//! whose first frame does not produce all of its data is rejected.

use std::io::{self, Read, Write};

use zstd::stream::write::Encoder;
use zstd::zstd_safe::{
    CCtx, CParameter, DCtx, DParameter, InBuffer, OutBuffer, ResetDirective, Strategy,
};

use crate::error::{Result, ZipError};

/// Default compression level, the level Fusion compresses its members at.
pub const ZSTD_LEVEL: i32 = 3;

/// Largest window size (base-two logarithm) the decoder accepts: libzstd's default limit,
/// which Fusion's reader keeps. A frame declaring a larger window is rejected when the decoder
/// has to allocate a window for it.
///
/// libzstd does not allocate a window for a frame it can decode in a single pass — one that
/// declares a content size no larger than the free output buffer (64 KiB here, as in Fusion's
/// reader) and lies entirely in the input piece at hand — so such a frame decodes whatever
/// window it declares, in Fusion's reader and here alike.
pub const ZSTD_WINDOW_LOG_MAX: u32 = 27;

/// Size of the pieces of a member fed to the decoder (128 KiB).
pub(crate) const INPUT_CHUNK: usize = 128 * 1024;

/// Size of the decoder's output buffer (64 KiB).
pub(crate) const OUTPUT_CHUNK: usize = 64 * 1024;

/// Size of the pieces of a member fed to the compressor (64 KiB).
pub(crate) const COMPRESS_CHUNK: usize = 64 * 1024;

/// Version string of the zstd library actually linked (for example `"1.5.7"`).
///
/// The byte-exact match with Fusion's members was measured against this library; a different
/// version may emit different, equally valid frames.
#[must_use]
pub fn zstd_version() -> &'static str {
    zstd::zstd_safe::version_string()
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
/// The default is the parameter set Fusion compresses its members with: level
/// [`ZSTD_LEVEL`], frame checksum on, no frame content size, no dictionary, and no explicit
/// window or strategy (the level-3 preset declares a 2 MiB window, which every Fusion member
/// shows).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ZstdOptions {
    /// Compression level.
    pub level: i32,
    /// Base-two logarithm of the window size; `None` uses the level's preset default.
    pub window_log: Option<u32>,
    /// Write the frame's XXH64 checksum. Fusion writes it.
    pub checksum: bool,
    /// Write the frame content size. Fusion does not. The input length is pledged to
    /// the encoder when set, because libzstd omits the field for an unknown total size.
    pub content_size: bool,
    /// Compression strategy; `None` uses the level preset's default.
    pub strategy: Option<Strategy>,
}

impl Default for ZstdOptions {
    /// The parameters Fusion compresses its members with.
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
/// as Fusion writes them): the context is re-initialised at the options' level and parameters before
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
    /// A compressor at [`ZstdOptions::default`], the parameters Fusion compresses its members with.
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
    /// above [`ZSTD_WINDOW_LOG_MAX`], the largest window the decoder accepts: emitting such a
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
        // No dictionary: Fusion uses none, and the writer has no dictionary support.
        self.cctx
            .set_parameter(CParameter::DictIdFlag(false))
            .map_err(corrupt)?;
        // Fusion runs 8 worker threads (job size at its default); single-threaded output
        // differs on some members. The worker count is fixed here, so the frame bytes stay
        // machine-independent.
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
        // match with Fusion's members is unaffected.)
        let mut raw = zstd::stream::raw::Encoder::with_context(&mut self.cctx);
        if options.content_size {
            raw.set_pledged_src_size(Some(input.len() as u64))
                .map_err(io_of)?;
        }
        let mut encoder = Encoder::with_encoder(out, raw);
        // Fed in 64 KiB pieces, as Fusion feeds its compressor, then ended once: one frame.
        for piece in input.chunks(COMPRESS_CHUNK) {
            encoder.write_all(piece).map_err(io_of)?;
        }
        encoder.finish().map_err(io_of)?;
        Ok(())
    }
}

fn io_of(_: io::Error) -> ZipError {
    // The destination of a compressor is a Vec, which cannot fail; every I/O error here came
    // from the compressor itself.
    ZipError::Corrupt("zstd compression failed")
}


/// Decodes the single frame of one member with Fusion's buffer geometry: callers feed it
/// pieces of at most [`INPUT_CHUNK`] bytes and it decodes into its own [`OUTPUT_CHUNK`]-byte
/// buffer, stopping for good at the end of the first frame.
pub(crate) struct FrameDecoder {
    dctx: DCtx<'static>,
    out: Box<[u8]>,
    finished: bool,
}

impl FrameDecoder {
    /// A decoder with the window capped at [`ZSTD_WINDOW_LOG_MAX`].
    pub(crate) fn new() -> Self {
        let mut dctx = DCtx::create();
        dctx.set_parameter(DParameter::WindowLogMax(ZSTD_WINDOW_LOG_MAX))
            .expect("setting the window limit cannot fail");
        Self {
            dctx,
            out: vec![0; OUTPUT_CHUNK].into_boxed_slice(),
            finished: false,
        }
    }

    /// Start a new member, keeping the window limit.
    fn reset(&mut self) -> Result<()> {
        self.dctx
            .reset(ResetDirective::SessionOnly)
            .map_err(|_| ZipError::Corrupt("zstd init failed"))?;
        self.finished = false;
        Ok(())
    }

    /// True once the first frame has ended.
    pub(crate) const fn finished(&self) -> bool {
        self.finished
    }

    /// One decoder call on `piece[*pos..]`: advances `pos` past the input consumed and returns
    /// the number of bytes produced at the start of [`Self::output`]. Fails on malformed data
    /// (a declared window above the limit included) and when the call makes no progress.
    pub(crate) fn step(&mut self, piece: &[u8], pos: &mut usize) -> Result<usize> {
        let mut inp = InBuffer::around(piece);
        inp.set_pos(*pos);
        let mut obuf = OutBuffer::around(&mut self.out[..]);
        let hint = self
            .dctx
            .decompress_stream(&mut obuf, &mut inp)
            .map_err(|_| ZipError::Corrupt("invalid zstd data"))?;
        let produced = obuf.pos();
        let consumed = inp.pos() - *pos;
        *pos = inp.pos();
        if hint == 0 {
            self.finished = true;
        } else if produced == 0 && consumed == 0 && *pos < piece.len() {
            // libzstd always moves when it has input and output room; guard anyway.
            return Err(ZipError::Corrupt("invalid zstd data"));
        }
        Ok(produced)
    }

    /// The decoder's output buffer; the last [`Self::step`] wrote to its start.
    pub(crate) fn output(&self) -> &[u8] {
        &self.out
    }
}

/// A reusable zstd inflater for whole members.
///
/// It decodes the first frame of a member exactly as the streaming reader does (see the module
/// docs), so both read paths accept and reject the same members.
pub struct ZstdInflater {
    frame: FrameDecoder,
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
        Self {
            frame: FrameDecoder::new(),
        }
    }

    /// Decode the first zstd frame of `input`, which must expand to exactly `expected_len`
    /// bytes, and append the result to `out`. Bytes after the end of that frame are ignored.
    /// On error `out` is left as it was.
    ///
    /// `expected_len` may come from an untrusted header: `out` starts with a small reservation
    /// and grows as the frame produces, and the produced length is checked against
    /// `expected_len` before anything is appended.
    ///
    /// # Errors
    ///
    /// [`ZipError::Corrupt`] for malformed data, a window above the limit or a frame cut short,
    /// [`ZipError::SizeMismatch`] when the frame expands to a different length.
    pub fn inflate_into(
        &mut self,
        input: &[u8],
        expected_len: usize,
        out: &mut Vec<u8>,
    ) -> Result<()> {
        self.inflate_member(input, expected_len, out).map(|_| ())
    }

    /// As [`Self::inflate_into`], returning how many bytes of `input` were loaded in
    /// [`INPUT_CHUNK`]-byte pieces by the time the frame ended (where Fusion's reader stands
    /// in the member afterwards).
    pub(crate) fn inflate_member(
        &mut self,
        input: &[u8],
        expected_len: usize,
        out: &mut Vec<u8>,
    ) -> Result<usize> {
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
    ) -> Result<usize> {
        self.frame.reset()?;
        out.reserve(INITIAL_RESERVE.min(expected_len));
        let mut offset = 0;
        let mut piece = &input[..input.len().min(INPUT_CHUNK)];
        let mut pos = 0;
        while !self.frame.finished() {
            if pos == piece.len() {
                offset += piece.len();
                if offset == input.len() {
                    return Err(ZipError::Corrupt("zstd stream ends early"));
                }
                piece = &input[offset..input.len().min(offset + INPUT_CHUNK)];
                pos = 0;
            }
            let n = self.frame.step(piece, &mut pos)?;
            let produced = out.len() - start + n;
            if produced > expected_len {
                return Err(ZipError::SizeMismatch {
                    expected: expected_len as u64,
                    actual: produced as u64,
                });
            }
            out.extend_from_slice(&self.frame.output()[..n]);
        }
        let produced = out.len() - start;
        if produced != expected_len {
            return Err(ZipError::SizeMismatch {
                expected: expected_len as u64,
                actual: produced as u64,
            });
        }
        Ok(offset + piece.len())
    }
}

/// The streaming form of [`ZstdInflater`]: reads the member from `raw` in pieces of at most
/// [`INPUT_CHUNK`] bytes and hands out the first frame's output.
pub(crate) struct ZstdSource<R> {
    raw: R,
    frame: FrameDecoder,
    piece: Vec<u8>,
    pos: usize,
    out_start: usize,
    out_end: usize,
    loaded: u64,
}

impl<R: Read> ZstdSource<R> {
    /// A reader of the member whose stored bytes `raw` yields.
    pub(crate) fn new(raw: R) -> Self {
        Self {
            raw,
            frame: FrameDecoder::new(),
            piece: Vec::new(),
            pos: 0,
            out_start: 0,
            out_end: 0,
            loaded: 0,
        }
    }

    /// Bytes of the member read so far, in pieces of at most [`INPUT_CHUNK`] bytes.
    pub(crate) const fn loaded(&self) -> u64 {
        self.loaded
    }

    /// The source of the member's stored bytes, positioned after the bytes loaded so far.
    pub(crate) fn raw_mut(&mut self) -> &mut R {
        &mut self.raw
    }
}

impl<R: Read> Read for ZstdSource<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        loop {
            if self.out_start < self.out_end {
                let n = buf.len().min(self.out_end - self.out_start);
                buf[..n].copy_from_slice(&self.frame.output()[self.out_start..self.out_start + n]);
                self.out_start += n;
                return Ok(n);
            }
            if self.frame.finished() {
                return Ok(0);
            }
            if self.pos == self.piece.len() {
                self.piece.clear();
                self.pos = 0;
                (&mut self.raw)
                    .take(INPUT_CHUNK as u64)
                    .read_to_end(&mut self.piece)?;
                self.loaded += self.piece.len() as u64;
                if self.piece.is_empty() {
                    return Err(ZipError::Corrupt("zstd stream ends early").into());
                }
            }
            let n = self.frame.step(&self.piece, &mut self.pos)?;
            self.out_start = 0;
            self.out_end = n;
        }
    }
}
