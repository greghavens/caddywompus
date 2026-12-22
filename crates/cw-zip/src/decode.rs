//! Decoding a member's stored bytes the way Fusion's reader does.
//!
//! The stored bytes are read in pieces of `min(128 KiB, bytes still unread)`; a piece is read
//! only once the one before it is used up, and a piece that runs past the end of the archive
//! cannot be read (the caller hands over only the readable pieces, see
//! [`Entry::readable_len`](crate::read::Entry)). Output is produced in steps of at most 64 KiB.
//!
//! * Stored: the pieces are the output; the compressed size must equal the uncompressed size.
//! * Deflate (raw, 32 KiB window) and bzip2 (libbzip2, normal mode): each call gets at most the
//!   bytes still owed as output room, so output never passes the recorded size. The member ends
//!   when the decoder reports the end of its stream — which it can do with no output room left,
//!   reading the end marker from the next piece. A call that neither consumes input nor
//!   produces output (more output needed than recorded, or no input left) rejects the member.
//!   Bytes after the end of the stream are ignored.
//! * Zstandard: one decoder call per step with the full 64 KiB of output room (see
//!   [`crate::zstd`]); the member ends with its first frame, and a call that produces nothing
//!   before the frame ends rejects it.
//!
//! The output must then be exactly the recorded uncompressed size.

use std::io::{self, Read};

use bzip2::{Decompress as BzDecompress, Status as BzStatus};
use flate2::{Decompress, FlushDecompress, Status};

use crate::deflate::{Inflater, WINDOW_BITS};
use crate::error::{Result, ZipError};
use crate::format::Method;
use crate::zstd::{FrameDecoder, INITIAL_RESERVE, INPUT_CHUNK, OUTPUT_CHUNK};

/// Size of the pieces Stored data is copied in.
const STORED_CHUNK: usize = 64 * 1024;

/// The decompression state of one member.
enum Codec {
    Stored,
    Deflate(Box<Decompress>),
    Bzip2(Box<BzDecompress>),
    Zstd(Box<FrameDecoder>),
}

/// A reader of one member's uncompressed data, decoding its stored bytes from `raw` (see the
/// module docs). It ends when the stream ends; the caller checks the size produced.
pub(crate) struct Source<R> {
    raw: R,
    codec: Codec,
    /// Compressed bytes not yet read from `raw`.
    unread: u64,
    /// Uncompressed size recorded for the member.
    size: u64,
    /// Uncompressed bytes the member still owes.
    owed: u64,
    piece: Vec<u8>,
    pos: usize,
    out: Box<[u8]>,
    out_start: usize,
    out_end: usize,
    ended: bool,
}

impl<R> std::fmt::Debug for Source<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let method = match self.codec {
            Codec::Stored => "Stored",
            Codec::Deflate(_) => "Deflated",
            Codec::Bzip2(_) => "Bzip2",
            Codec::Zstd(_) => "Zstd",
        };
        f.debug_struct("Source")
            .field("method", &method)
            .finish_non_exhaustive()
    }
}

impl<R: Read> Source<R> {
    /// A reader of a member of `method` whose `compressed_size` stored bytes `raw` yields (as
    /// far as they are readable), expanding to `size` bytes.
    pub(crate) fn new(raw: R, method: Method, compressed_size: u64, size: u64) -> Self {
        let codec = match method {
            Method::Stored => Codec::Stored,
            Method::Deflated => Codec::Deflate(Box::new(Decompress::new_with_window_bits(
                false,
                WINDOW_BITS,
            ))),
            Method::Bzip2 => Codec::Bzip2(Box::new(BzDecompress::new(false))),
            Method::Zstd => Codec::Zstd(Box::new(FrameDecoder::new())),
        };
        // A Stored member whose sizes differ produces nothing, and so fails the size check.
        let mismatch = method == Method::Stored && compressed_size != size;
        Self {
            raw,
            codec,
            unread: if mismatch { 0 } else { compressed_size },
            size,
            owed: size,
            piece: Vec::new(),
            pos: 0,
            out: vec![0; OUTPUT_CHUNK].into_boxed_slice(),
            out_start: 0,
            out_end: 0,
            ended: mismatch,
        }
    }

    /// Read the next piece of `len` bytes when the current one is used up and stored bytes
    /// remain. Fails when the piece cannot be read whole.
    fn refill(&mut self, len: usize) -> io::Result<()> {
        if self.pos < self.piece.len() || self.unread == 0 {
            return Ok(());
        }
        let len = len.min(usize::try_from(self.unread).unwrap_or(usize::MAX));
        self.piece.clear();
        self.pos = 0;
        (&mut self.raw)
            .take(len as u64)
            .read_to_end(&mut self.piece)?;
        if self.piece.len() != len {
            return Err(ZipError::Truncated("entry data").into());
        }
        self.unread -= len as u64;
        Ok(())
    }

    /// One decoding step: fills `self.out[..self.out_end]`, or ends the member.
    fn step(&mut self) -> io::Result<()> {
        self.out_start = 0;
        self.out_end = 0;
        if matches!(self.codec, Codec::Stored) {
            self.refill(STORED_CHUNK)?;
            let n = self.piece.len() - self.pos;
            if n == 0 {
                self.ended = true;
                return Ok(());
            }
            self.out[..n].copy_from_slice(&self.piece[self.pos..]);
            self.pos += n;
            self.out_end = n;
            return Ok(());
        }
        self.refill(INPUT_CHUNK)?;
        let input = &self.piece[self.pos..];
        let room = OUTPUT_CHUNK.min(usize::try_from(self.owed).unwrap_or(usize::MAX));
        let (consumed, produced) = match &mut self.codec {
            Codec::Stored => unreachable!("handled above"),
            Codec::Deflate(d) => {
                let (before_in, before_out) = (d.total_in(), d.total_out());
                let status = d
                    .decompress(input, &mut self.out[..room], FlushDecompress::None)
                    .map_err(|_| ZipError::Corrupt("invalid deflate data"))?;
                self.ended = status == Status::StreamEnd;
                (d.total_in() - before_in, d.total_out() - before_out)
            }
            Codec::Bzip2(d) => {
                let (before_in, before_out) = (d.total_in(), d.total_out());
                let status = d
                    .decompress(input, &mut self.out[..room])
                    .map_err(|_| ZipError::Corrupt("invalid bzip2 data"))?;
                self.ended = status == BzStatus::StreamEnd;
                (d.total_in() - before_in, d.total_out() - before_out)
            }
            Codec::Zstd(z) => {
                let mut pos = 0;
                let produced = z.step(input, &mut pos)?;
                self.out[..produced].copy_from_slice(&z.output()[..produced]);
                self.ended = z.finished();
                if produced == 0 && !self.ended {
                    let what = if pos == input.len() && self.unread == 0 {
                        "zstd stream ends early"
                    } else {
                        "zstd call produced nothing"
                    };
                    return Err(ZipError::Corrupt(what).into());
                }
                (pos as u64, produced as u64)
            }
        };
        self.pos += consumed as usize;
        self.out_end = produced as usize;
        if produced > self.owed {
            // Only zstd gets more room than it owes; the member is rejected either way.
            return Err(ZipError::SizeMismatch {
                expected: self.size,
                actual: self.size - self.owed + produced,
            }
            .into());
        }
        self.owed -= produced;
        if !self.ended && consumed == 0 && produced == 0 {
            return Err(ZipError::Corrupt("compressed data ends early or runs long").into());
        }
        Ok(())
    }
}

impl<R: Read> Read for Source<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        loop {
            if self.out_start < self.out_end {
                let n = buf.len().min(self.out_end - self.out_start);
                buf[..n].copy_from_slice(&self.out[self.out_start..self.out_start + n]);
                self.out_start += n;
                return Ok(n);
            }
            if self.ended || buf.is_empty() {
                return Ok(0);
            }
            self.step()?;
        }
    }
}

/// Decode a whole member of `method` whose readable stored bytes are `raw` (of a recorded
/// `compressed_size`) and append its data, which must be exactly `size` bytes, to `out`.
/// Deflate members reuse `inflater`'s context when one is given. On error `out` may hold partial data.
pub(crate) fn decode_member(
    method: Method,
    raw: &[u8],
    compressed_size: u64,
    size: u64,
    mut inflater: Option<&mut Inflater>,
    out: &mut Vec<u8>,
) -> Result<()> {
    let start = out.len();
    let mut source = Source::new(raw, method, compressed_size, size);
    if let (Codec::Deflate(d), Some(inflater)) = (&mut source.codec, inflater.as_deref_mut()) {
        inflater.lend(d);
        d.reset(false);
    }
    // The recorded size is untrusted: reserve no more than the stored data (or a small
    // minimum) and let the output grow from there.
    out.reserve(
        usize::try_from(size)
            .unwrap_or(usize::MAX)
            .min(raw.len().max(INITIAL_RESERVE)),
    );
    let result = source.read_to_end(out);
    if let (Codec::Deflate(d), Some(inflater)) = (&mut source.codec, inflater) {
        inflater.lend(d);
    }
    result?;
    let produced = (out.len() - start) as u64;
    if produced != size {
        return Err(ZipError::SizeMismatch {
            expected: size,
            actual: produced,
        });
    }
    Ok(())
}
