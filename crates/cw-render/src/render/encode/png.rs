//! PNG writer of the render process: 8-bit RGB or RGBA, no interlace, a physical-size chunk
//! of 72 dots per inch, adaptive per-row filtering and zlib at its best compression.
//!
//! Filtering picks, for every row, the filter whose output has the smallest sum of the
//! bytes read as signed magnitudes (`v < 128 ? v : 256 - v`), trying None, Sub and Paeth
//! (the only filters the writer enables) in that order and keeping the first strictly smaller sum; the sum of a
//! candidate stops growing once it exceeds the best so far. The first row filters against
//! a row of zeros. The filtered rows are deflated with level 9, a 32 KiB window, memory
//! level 8 and the filtered-data strategy, and the stream is cut into data chunks of at
//! most 8192 bytes.

use super::Dib;
use super::zlib::Deflater;

/// Pixels per metre of 72 dots per inch, rounded.
pub const PIXELS_PER_METRE_72_DPI: u32 = 2835;

/// Largest data chunk.
const IDAT_SIZE: usize = 8192;

const SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a];

fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    let len = u32::try_from(data.len()).unwrap_or(u32::MAX);
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let mut h = crc32fast::Hasher::new();
    h.update(kind);
    h.update(data);
    out.extend_from_slice(&h.finalize().to_be_bytes());
}

const fn magnitude(v: u8) -> usize {
    if v < 128 {
        v as usize
    } else {
        256 - v as usize
    }
}

fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let p = i16::from(a) + i16::from(b) - i16::from(c);
    let pa = (p - i16::from(a)).abs();
    let pb = (p - i16::from(b)).abs();
    let pc = (p - i16::from(c)).abs();
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

/// One filtered candidate: writes the filter type and the filtered bytes into `out`
/// (`row.len() + 1` bytes) and returns the running magnitude sum, stopping early once the
/// sum exceeds `limit`.
fn candidate(kind: u8, row: &[u8], prev: &[u8], bpp: usize, out: &mut [u8], limit: usize) -> usize {
    out[0] = kind;
    let mut sum = 0usize;
    for i in 0..row.len() {
        let left = if i >= bpp { row[i - bpp] } else { 0 };
        let up = prev[i];
        let up_left = if i >= bpp { prev[i - bpp] } else { 0 };
        let pred = match kind {
            1 => left,
            2 => up,
            3 => ((u16::from(left) + u16::from(up)) / 2) as u8,
            4 => paeth(left, up, up_left),
            _ => 0,
        };
        let v = row[i].wrapping_sub(pred);
        out[i + 1] = v;
        sum += magnitude(v);
        if sum > limit {
            break;
        }
    }
    sum
}

/// Filters one row adaptively; returns the chosen filtered row (filter byte first).
fn filter_row(row: &[u8], prev: &[u8], bpp: usize) -> Vec<u8> {
    let n = row.len() + 1;
    let mut best = vec![0u8; n];
    best[1..].copy_from_slice(row);
    let mut mins: usize = row.iter().map(|&v| magnitude(v)).sum();
    let mut trial = vec![0u8; n];
    for kind in [1u8, 4] {
        let sum = candidate(kind, row, prev, bpp, &mut trial, mins);
        if sum < mins {
            mins = sum;
            std::mem::swap(&mut best, &mut trial);
        }
    }
    best
}

/// Encodes a 24-bit (BGR) or 32-bit (BGRA) bottom-up image as PNG.
///
/// # Panics
/// Panics if zlib fails, which cannot happen for in-memory compression.
#[must_use]
pub fn encode(dib: &Dib) -> Vec<u8> {
    let channels = dib.channels();
    let mut out = Vec::new();
    out.extend_from_slice(&SIGNATURE);
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&dib.width.to_be_bytes());
    ihdr.extend_from_slice(&dib.height.to_be_bytes());
    ihdr.extend_from_slice(&[8, if channels == 4 { 6 } else { 2 }, 0, 0, 0]);
    chunk(&mut out, b"IHDR", &ihdr);
    let mut phys = Vec::with_capacity(9);
    phys.extend_from_slice(&PIXELS_PER_METRE_72_DPI.to_be_bytes());
    phys.extend_from_slice(&PIXELS_PER_METRE_72_DPI.to_be_bytes());
    phys.push(1);
    chunk(&mut out, b"pHYs", &phys);

    let width = dib.width as usize;
    let height = dib.height as usize;
    let row_bytes = width * channels;
    let mut deflater = Deflater::new(9, 15, 8, super::zlib::Strategy::Filtered);
    let mut stream = Vec::new();
    let mut prev = vec![0u8; row_bytes];
    // Top row first: the last stored (bottom-up) row; colour order RGB(A).
    for y in (0..height).rev() {
        let src = dib.row(y);
        let mut row = vec![0u8; row_bytes];
        for x in 0..width {
            let s = &src[x * channels..x * channels + channels];
            let d = &mut row[x * channels..x * channels + channels];
            d[0] = s[2];
            d[1] = s[1];
            d[2] = s[0];
            if channels == 4 {
                d[3] = s[3];
            }
        }
        let filtered = filter_row(&row, &prev, channels);
        deflater.push(&filtered, &mut stream);
        prev = row;
    }
    deflater.finish(&mut stream);
    for part in stream.chunks(IDAT_SIZE) {
        chunk(&mut out, b"IDAT", part);
    }
    if stream.is_empty() {
        chunk(&mut out, b"IDAT", &[]);
    }
    chunk(&mut out, b"IEND", &[]);
    out
}
