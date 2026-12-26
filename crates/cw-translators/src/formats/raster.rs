//! Raster image codecs: PNG and JPEG readers and a PNG writer.
//!
//! Textures, decals, canvases and thumbnails arrive as PNG or JPEG files; this module turns
//! either into an 8-bit RGBA [`Raster`] and writes rasters back out as PNG. The decoders treat
//! their input as untrusted: every length and index is checked, the decoded size is capped at
//! [`MAX_OUTPUT_BYTES`] and malformed data fails with a parse error instead of a panic.

use std::io::{Read, Write};

use crate::error::{Result, TranslatorError};

/// The largest decoded image accepted, in bytes of RGBA output (256 MiB).
pub const MAX_OUTPUT_BYTES: u64 = 1 << 28;

/// An 8-bit RGBA image, rows top first, four bytes per pixel.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Raster {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// `width * height` pixels of red, green, blue and alpha.
    pub rgba: Vec<u8>,
}

impl Raster {
    /// Whether any pixel is less than fully opaque.
    pub fn has_alpha(&self) -> bool {
        self.rgba.as_chunks::<4>().0.iter().any(|p| p[3] < 255)
    }

    /// The pixels with alpha dropped, three bytes per pixel.
    pub fn rgb(&self) -> Vec<u8> {
        self.rgba
            .as_chunks::<4>()
            .0
            .iter()
            .flat_map(|p| [p[0], p[1], p[2]])
            .collect()
    }

    /// The alpha channel, one byte per pixel.
    pub fn alpha(&self) -> Vec<u8> {
        self.rgba.as_chunks::<4>().0.iter().map(|p| p[3]).collect()
    }
}

/// Decodes a PNG or a JPEG, chosen by the file signature.
pub fn decode(data: &[u8]) -> Result<Raster> {
    if data.starts_with(&PNG_SIGNATURE) {
        decode_png(data)
    } else if data.starts_with(&[0xFF, 0xD8, 0xFF]) {
        decode_jpeg(data)
    } else {
        Err(TranslatorError::parse(
            "image: neither a PNG nor a JPEG signature",
        ))
    }
}

/// The pixel size recorded in a PNG `IHDR` or a JPEG frame header, without decoding.
pub fn image_size(data: &[u8]) -> Option<(u32, u32)> {
    if data.starts_with(&PNG_SIGNATURE) {
        if data.get(12..16)? != b"IHDR" {
            return None;
        }
        let w = be32(data.get(16..20)?);
        let h = be32(data.get(20..24)?);
        return (w > 0 && h > 0).then_some((w, h));
    }
    if !data.starts_with(&[0xFF, 0xD8]) {
        return None;
    }
    let mut pos = 2;
    loop {
        let marker = next_marker(data, &mut pos)?;
        if matches!(marker, 0xD0..=0xD8 | 0x01) {
            continue;
        }
        if marker == 0xD9 || marker == 0xDA {
            return None;
        }
        let len = usize::from(be16(data.get(pos..pos + 2)?));
        let seg = data.get(pos + 2..pos + len.max(2))?;
        pos += len.max(2);
        if is_sof(marker) {
            let h = u32::from(be16(seg.get(1..3)?));
            let w = u32::from(be16(seg.get(3..5)?));
            return (w > 0 && h > 0).then_some((w, h));
        }
    }
}

fn be16(b: &[u8]) -> u16 {
    u16::from_be_bytes([b[0], b[1]])
}

fn be32(b: &[u8]) -> u32 {
    u32::from_be_bytes([b[0], b[1], b[2], b[3]])
}

/// Refuses empty images and images whose RGBA output would exceed [`MAX_OUTPUT_BYTES`].
fn check_size(what: &str, width: u32, height: u32) -> Result<()> {
    if width == 0 || height == 0 {
        return Err(TranslatorError::parse(format!(
            "{what}: image has zero width or height"
        )));
    }
    if u64::from(width) * u64::from(height) * 4 > MAX_OUTPUT_BYTES {
        return Err(TranslatorError::unsupported(format!(
            "{what}: {width}x{height} image exceeds the decoded size limit"
        )));
    }
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// PNG
// ---------------------------------------------------------------------------------------------

const PNG_SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];

/// The Adam7 passes: first column, first row, column step, row step.
const ADAM7: [(usize, usize, usize, usize); 7] = [
    (0, 0, 8, 8),
    (4, 0, 8, 8),
    (0, 4, 4, 8),
    (2, 0, 4, 4),
    (0, 2, 2, 4),
    (1, 0, 2, 2),
    (0, 1, 1, 2),
];

/// The fields of `IHDR` this decoder needs.
struct PngHeader {
    width: usize,
    height: usize,
    depth: u8,
    colour: u8,
    interlaced: bool,
}

impl PngHeader {
    fn parse(body: &[u8]) -> Result<Self> {
        if body.len() != 13 {
            return Err(TranslatorError::parse("PNG: IHDR is not 13 bytes"));
        }
        let (w, h) = (be32(&body[0..4]), be32(&body[4..8]));
        if w > 0x7FFF_FFFF || h > 0x7FFF_FFFF {
            return Err(TranslatorError::parse("PNG: image size out of range"));
        }
        check_size("PNG", w, h)?;
        let (depth, colour) = (body[8], body[9]);
        let depth_ok = match colour {
            0 => matches!(depth, 1 | 2 | 4 | 8 | 16),
            3 => matches!(depth, 1 | 2 | 4 | 8),
            2 | 4 | 6 => matches!(depth, 8 | 16),
            _ => return Err(TranslatorError::parse("PNG: unknown colour type")),
        };
        if !depth_ok {
            return Err(TranslatorError::parse(
                "PNG: bit depth not allowed for the colour type",
            ));
        }
        if body[10] != 0 || body[11] != 0 {
            return Err(TranslatorError::unsupported(
                "PNG: unknown compression or filter method",
            ));
        }
        let interlaced = match body[12] {
            0 => false,
            1 => true,
            _ => {
                return Err(TranslatorError::unsupported(
                    "PNG: unknown interlace method",
                ));
            }
        };
        Ok(Self {
            width: w as usize,
            height: h as usize,
            depth,
            colour,
            interlaced,
        })
    }

    fn channels(&self) -> usize {
        match self.colour {
            2 => 3,
            4 => 2,
            6 => 4,
            _ => 1,
        }
    }

    fn bits_per_pixel(&self) -> usize {
        self.channels() * usize::from(self.depth)
    }

    /// Bytes in one unfiltered row of `width` pixels.
    fn row_bytes(&self, width: usize) -> usize {
        (width * self.bits_per_pixel()).div_ceil(8)
    }

    /// The passes of the image as (first column, first row, column step, row step, pass
    /// width, pass height), empty passes left out.
    fn passes(&self) -> Vec<(usize, usize, usize, usize, usize, usize)> {
        let all: &[(usize, usize, usize, usize)] = if self.interlaced {
            &ADAM7
        } else {
            &[(0, 0, 1, 1)]
        };
        all.iter()
            .filter_map(|&(x0, y0, dx, dy)| {
                let pw = self.width.saturating_sub(x0).div_ceil(dx);
                let ph = self.height.saturating_sub(y0).div_ceil(dy);
                (pw > 0 && ph > 0).then_some((x0, y0, dx, dy, pw, ph))
            })
            .collect()
    }
}

/// The predictor of filter type 4: whichever of left, up and upper-left is closest to
/// `left + up - upper_left`, ties preferring left, then up.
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

/// Reverses the per-row filters of `rows` filtered rows of `stride` bytes each.
fn unfilter(src: &[u8], rows: usize, stride: usize, bpp: usize) -> Result<Vec<u8>> {
    let mut out = vec![0u8; rows * stride];
    let zero = vec![0u8; stride];
    for r in 0..rows {
        let line = &src[r * (stride + 1)..(r + 1) * (stride + 1)];
        let (done, rest) = out.split_at_mut(r * stride);
        let prev = if r == 0 {
            &zero[..]
        } else {
            &done[(r - 1) * stride..]
        };
        let cur = &mut rest[..stride];
        let data = &line[1..];
        match line[0] {
            0 => cur.copy_from_slice(data),
            1 => {
                for i in 0..stride {
                    let left = if i >= bpp { cur[i - bpp] } else { 0 };
                    cur[i] = data[i].wrapping_add(left);
                }
            }
            2 => {
                for ((c, &d), &u) in cur.iter_mut().zip(data).zip(prev) {
                    *c = d.wrapping_add(u);
                }
            }
            3 => {
                for i in 0..stride {
                    let left = if i >= bpp { cur[i - bpp] } else { 0 };
                    let avg = (u16::from(left) + u16::from(prev[i])) / 2;
                    cur[i] = data[i].wrapping_add(avg as u8);
                }
            }
            4 => {
                for i in 0..stride {
                    let (left, upleft) = if i >= bpp {
                        (cur[i - bpp], prev[i - bpp])
                    } else {
                        (0, 0)
                    };
                    cur[i] = data[i].wrapping_add(paeth(left, prev[i], upleft));
                }
            }
            _ => return Err(TranslatorError::parse("PNG: unknown row filter type")),
        }
    }
    Ok(out)
}

/// The tables that turn samples into RGBA.
struct PngColours {
    palette: Vec<[u8; 4]>,
    /// The fully transparent grey or RGB sample values from `tRNS`.
    key: Option<[u16; 3]>,
}

/// Reads sample `i` of a packed row at bit depth `depth`.
fn sample(row: &[u8], i: usize, depth: u8) -> u16 {
    match depth {
        16 => u16::from_be_bytes([row[2 * i], row[2 * i + 1]]),
        8 => u16::from(row[i]),
        _ => {
            let d = usize::from(depth);
            let bit = i * d;
            let shift = 8 - d - bit % 8;
            u16::from(row[bit / 8] >> shift) & ((1 << d) - 1)
        }
    }
}

/// A sample at bit depth `depth` scaled to 8 bits (16-bit samples keep their high byte).
fn to8(v: u16, depth: u8) -> u8 {
    match depth {
        16 => (v >> 8) as u8,
        8 => v as u8,
        _ => (u32::from(v) * 255 / ((1 << depth) - 1)) as u8,
    }
}

/// Converts pixel `x` of an unfiltered row to RGBA.
fn png_pixel(hdr: &PngHeader, tables: &PngColours, row: &[u8], x: usize) -> [u8; 4] {
    let d = hdr.depth;
    match hdr.colour {
        0 => {
            let g = sample(row, x, d);
            let a = if tables.key.is_some_and(|k| k[0] == g) {
                0
            } else {
                255
            };
            let g = to8(g, d);
            [g, g, g, a]
        }
        2 => {
            let s = [
                sample(row, 3 * x, d),
                sample(row, 3 * x + 1, d),
                sample(row, 3 * x + 2, d),
            ];
            let a = if tables.key == Some(s) { 0 } else { 255 };
            [to8(s[0], d), to8(s[1], d), to8(s[2], d), a]
        }
        3 => {
            let i = usize::from(sample(row, x, d));
            tables.palette.get(i).copied().unwrap_or([0, 0, 0, 255])
        }
        4 => {
            let g = to8(sample(row, 2 * x, d), d);
            [g, g, g, to8(sample(row, 2 * x + 1, d), d)]
        }
        _ => [
            to8(sample(row, 4 * x, d), d),
            to8(sample(row, 4 * x + 1, d), d),
            to8(sample(row, 4 * x + 2, d), d),
            to8(sample(row, 4 * x + 3, d), d),
        ],
    }
}

/// Decodes a PNG of any standard colour type and bit depth, interlaced or not.
///
/// Every chunk's CRC is checked. Transparency from `tRNS` applies to grey, RGB and palette
/// images; 16-bit samples are reduced to their high byte. Unknown ancillary chunks are
/// skipped and unknown critical chunks refused.
pub fn decode_png(data: &[u8]) -> Result<Raster> {
    if !data.starts_with(&PNG_SIGNATURE) {
        return Err(TranslatorError::parse("PNG: missing signature"));
    }
    let mut pos = PNG_SIGNATURE.len();
    let mut header: Option<PngHeader> = None;
    let mut plte: Option<&[u8]> = None;
    let mut trns: Option<&[u8]> = None;
    let mut idat = Vec::new();
    while pos < data.len() {
        let rest = &data[pos..];
        if rest.len() < 12 {
            return Err(TranslatorError::parse("PNG: truncated chunk"));
        }
        let len = be32(&rest[0..4]) as usize;
        if len > 0x7FFF_FFFF || rest.len() - 12 < len {
            return Err(TranslatorError::parse(
                "PNG: chunk runs past the end of file",
            ));
        }
        let kind = &rest[4..8];
        let body = &rest[8..8 + len];
        let mut hasher = crc32fast::Hasher::new();
        hasher.update(&rest[4..8 + len]);
        if hasher.finalize() != be32(&rest[8 + len..12 + len]) {
            return Err(TranslatorError::parse(format!(
                "PNG: CRC mismatch in chunk {}",
                String::from_utf8_lossy(kind)
            )));
        }
        pos += 12 + len;
        if header.is_none() && kind != b"IHDR" {
            return Err(TranslatorError::parse("PNG: first chunk is not IHDR"));
        }
        match kind {
            b"IHDR" => {
                if header.is_some() {
                    return Err(TranslatorError::parse("PNG: repeated IHDR"));
                }
                header = Some(PngHeader::parse(body)?);
            }
            b"PLTE" => {
                if body.is_empty() || !body.len().is_multiple_of(3) || body.len() > 3 * 256 {
                    return Err(TranslatorError::parse("PNG: malformed PLTE"));
                }
                plte = Some(body);
            }
            b"tRNS" => trns = Some(body),
            b"IDAT" => idat.extend_from_slice(body),
            b"IEND" => break,
            _ if kind[0] & 0x20 == 0 => {
                return Err(TranslatorError::unsupported(format!(
                    "PNG: unknown critical chunk {}",
                    String::from_utf8_lossy(kind)
                )));
            }
            _ => {}
        }
    }
    let hdr = header.ok_or_else(|| TranslatorError::parse("PNG: no IHDR"))?;

    let mut tables = PngColours {
        palette: Vec::new(),
        key: None,
    };
    match hdr.colour {
        3 => {
            let p =
                plte.ok_or_else(|| TranslatorError::parse("PNG: palette image without PLTE"))?;
            let alpha = trns.unwrap_or(&[]);
            tables.palette = p
                .as_chunks::<3>()
                .0
                .iter()
                .enumerate()
                .map(|(i, c)| [c[0], c[1], c[2], alpha.get(i).copied().unwrap_or(255)])
                .collect();
        }
        0 => {
            if let Some(t) = trns.filter(|t| t.len() >= 2) {
                tables.key = Some([be16(t), 0, 0]);
            }
        }
        2 => {
            if let Some(t) = trns.filter(|t| t.len() >= 6) {
                tables.key = Some([be16(&t[0..2]), be16(&t[2..4]), be16(&t[4..6])]);
            }
        }
        _ => {}
    }

    let passes = hdr.passes();
    let expected: usize = passes.iter().map(|p| p.5 * (hdr.row_bytes(p.4) + 1)).sum();
    let mut raw = Vec::with_capacity(expected);
    flate2::read::ZlibDecoder::new(&idat[..])
        .take(expected as u64)
        .read_to_end(&mut raw)
        .map_err(|e| TranslatorError::parse(format!("PNG: bad image data stream: {e}")))?;
    if raw.len() < expected {
        return Err(TranslatorError::parse("PNG: image data is truncated"));
    }

    let bpp = hdr.bits_per_pixel().div_ceil(8);
    let mut rgba = vec![0u8; hdr.width * hdr.height * 4];
    let mut off = 0;
    for (x0, y0, dx, dy, pw, ph) in passes {
        let stride = hdr.row_bytes(pw);
        let len = ph * (stride + 1);
        let rows = unfilter(&raw[off..off + len], ph, stride, bpp)?;
        off += len;
        for (py, row) in rows.chunks_exact(stride).enumerate() {
            let y = y0 + py * dy;
            for px in 0..pw {
                let x = x0 + px * dx;
                let o = (y * hdr.width + x) * 4;
                rgba[o..o + 4].copy_from_slice(&png_pixel(&hdr, &tables, row, px));
            }
        }
    }
    Ok(Raster {
        width: hdr.width as u32,
        height: hdr.height as u32,
        rgba,
    })
}

/// Applies PNG filter `ft` to `cur` (previous row `prev`, `bpp` bytes per pixel) into `out`.
fn filter_row(ft: u8, cur: &[u8], prev: &[u8], bpp: usize, out: &mut [u8]) {
    for i in 0..cur.len() {
        let left = if i >= bpp { cur[i - bpp] } else { 0 };
        let upleft = if i >= bpp { prev[i - bpp] } else { 0 };
        let pred = match ft {
            0 => 0,
            1 => left,
            2 => prev[i],
            3 => ((u16::from(left) + u16::from(prev[i])) / 2) as u8,
            _ => paeth(left, prev[i], upleft),
        };
        out[i] = cur[i].wrapping_sub(pred);
    }
}

/// Encodes a raster as an 8-bit PNG: RGBA, or RGB when every pixel is opaque.
///
/// Each row takes the filter whose output has the smallest sum of absolute values (bytes
/// read as signed); the data is zlib-compressed at the default level. `rgba` is expected to
/// hold `width * height * 4` bytes: missing bytes are written as transparent black and extra
/// bytes are ignored. A zero width or height gives a file other readers will refuse.
pub fn encode_png(r: &Raster) -> Vec<u8> {
    let (w, h) = (r.width as usize, r.height as usize);
    let alpha = r.has_alpha() || r.rgba.len() < w * h * 4;
    let channels = if alpha { 4 } else { 3 };
    let stride = w * channels;

    let mut filtered = Vec::with_capacity(h * (stride + 1));
    let mut prev = vec![0u8; stride];
    let mut cur = vec![0u8; stride];
    let mut trial = vec![0u8; stride];
    let mut best = vec![0u8; stride];
    for y in 0..h {
        for x in 0..w {
            let src = (y * w + x) * 4;
            for c in 0..channels {
                cur[x * channels + c] = r.rgba.get(src + c).copied().unwrap_or(0);
            }
        }
        let mut best_score = u64::MAX;
        let mut best_ft = 0;
        for ft in 0..5u8 {
            filter_row(ft, &cur, &prev, channels, &mut trial);
            let score: u64 = trial
                .iter()
                .map(|&b| u64::from((b as i8).unsigned_abs()))
                .sum();
            if score < best_score {
                best_score = score;
                best_ft = ft;
                std::mem::swap(&mut best, &mut trial);
            }
        }
        filtered.push(best_ft);
        filtered.extend_from_slice(&best);
        std::mem::swap(&mut prev, &mut cur);
    }

    let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
    // Writing to and finishing an in-memory encoder cannot fail.
    let compressed = z
        .write_all(&filtered)
        .and_then(|()| z.finish())
        .unwrap_or_default();

    let mut out = PNG_SIGNATURE.to_vec();
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&r.width.to_be_bytes());
    ihdr.extend_from_slice(&r.height.to_be_bytes());
    ihdr.extend_from_slice(&[8, if alpha { 6 } else { 2 }, 0, 0, 0]);
    write_chunk(&mut out, b"IHDR", &ihdr);
    for part in compressed.chunks(1 << 20) {
        write_chunk(&mut out, b"IDAT", part);
    }
    write_chunk(&mut out, b"IEND", &[]);
    out
}

fn write_chunk(out: &mut Vec<u8>, kind: &[u8; 4], body: &[u8]) {
    out.extend_from_slice(&(body.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(body);
    let mut hasher = crc32fast::Hasher::new();
    hasher.update(kind);
    hasher.update(body);
    out.extend_from_slice(&hasher.finalize().to_be_bytes());
}

// ---------------------------------------------------------------------------------------------
// JPEG
// ---------------------------------------------------------------------------------------------

/// The largest coefficient store accepted, in coefficients (256 MiB of `i16`).
const MAX_COEFFICIENTS: usize = 1 << 27;

/// The most scans accepted in one image. Each scan walks the whole image, so a short file
/// repeating scan headers could otherwise cost unbounded time; real progressive files use
/// about ten.
const MAX_SCANS: usize = 256;

/// Natural (row-major) index of each position of the zig-zag scan order, built by walking
/// the anti-diagonals of the 8x8 block in alternating directions.
const ZIGZAG: [usize; 64] = {
    let mut t = [0usize; 64];
    let mut k = 0;
    let mut s: usize = 0;
    while s < 15 {
        let lo = s.saturating_sub(7);
        let hi = if s < 7 { s } else { 7 };
        let mut i = 0;
        while i <= hi - lo {
            // Even diagonals run upwards (row decreasing), odd ones downwards.
            let y = if s.is_multiple_of(2) { hi - i } else { lo + i };
            t[k] = y * 8 + (s - y);
            k += 1;
            i += 1;
        }
        s += 1;
    }
    t
};

fn is_sof(marker: u8) -> bool {
    matches!(marker, 0xC0..=0xCF) && !matches!(marker, 0xC4 | 0xC8 | 0xCC)
}

/// Moves `pos` past the next marker and returns its code, skipping any bytes before it and
/// fill bytes; `None` at the end of the data.
fn next_marker(data: &[u8], pos: &mut usize) -> Option<u8> {
    loop {
        while *pos < data.len() && data[*pos] != 0xFF {
            *pos += 1;
        }
        while *pos < data.len() && data[*pos] == 0xFF {
            *pos += 1;
        }
        let m = *data.get(*pos)?;
        *pos += 1;
        if m != 0 {
            return Some(m);
        }
    }
}

/// A Huffman decoding table: a 9-bit lookup for short codes and canonical code limits for
/// longer ones.
struct Huffman {
    /// Indexed by the next nine bits: `(length << 8) | value`, or 0 for a longer code.
    lut: Vec<u16>,
    /// Largest code of each length, -1 when there is none.
    maxcode: [i32; 17],
    /// Added to a code of each length to give its index in `values`.
    valoff: [i32; 17],
    values: Vec<u8>,
}

impl Huffman {
    fn build(counts: &[u8], values: &[u8]) -> Result<Self> {
        let mut t = Self {
            lut: vec![0; 512],
            maxcode: [-1; 17],
            valoff: [0; 17],
            values: values.to_vec(),
        };
        let mut code: u32 = 0;
        let mut k: usize = 0;
        for len in 1..=16usize {
            let n = usize::from(counts[len - 1]);
            t.valoff[len] = k as i32 - code as i32;
            for _ in 0..n {
                if code >= 1 << len {
                    return Err(TranslatorError::parse(
                        "JPEG: over-subscribed Huffman table",
                    ));
                }
                if len <= 9 {
                    let shift = 9 - len;
                    let base = (code as usize) << shift;
                    let entry = ((len as u16) << 8) | u16::from(values[k]);
                    t.lut[base..base + (1 << shift)].fill(entry);
                }
                code += 1;
                k += 1;
            }
            if n > 0 {
                t.maxcode[len] = code as i32 - 1;
            }
            code <<= 1;
        }
        Ok(t)
    }
}

/// Reads the entropy-coded data of one scan, removing stuffed zero bytes. At a marker or
/// the end of the data it supplies zero bits, so a truncated scan decodes as far as it goes.
struct BitReader<'a> {
    data: &'a [u8],
    pos: usize,
    buf: u64,
    /// Valid bits in the low end of `buf`.
    cnt: u32,
    at_marker: bool,
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8], pos: usize) -> Self {
        Self {
            data,
            pos,
            buf: 0,
            cnt: 0,
            at_marker: false,
        }
    }

    fn next_byte(&mut self) -> u8 {
        if self.at_marker {
            return 0;
        }
        match self.data.get(self.pos) {
            None => {
                self.at_marker = true;
                0
            }
            Some(&0xFF) => {
                if self.data.get(self.pos + 1) == Some(&0) {
                    self.pos += 2;
                    0xFF
                } else {
                    self.at_marker = true;
                    0
                }
            }
            Some(&b) => {
                self.pos += 1;
                b
            }
        }
    }

    /// Tops the buffer up to at least 57 bits.
    fn fill(&mut self) {
        while self.cnt <= 56 {
            let b = self.next_byte();
            self.buf = (self.buf << 8) | u64::from(b);
            self.cnt += 8;
        }
    }

    /// The next `n` (at most 16) bits as an unsigned number.
    fn bits(&mut self, n: u32) -> u32 {
        if n == 0 {
            return 0;
        }
        self.fill();
        self.cnt -= n;
        ((self.buf >> self.cnt) & ((1u64 << n) - 1)) as u32
    }

    fn bit(&mut self) -> bool {
        self.bits(1) == 1
    }

    /// The next `s`-bit magnitude category value as a signed number.
    fn signed(&mut self, s: u32) -> i32 {
        if s == 0 {
            return 0;
        }
        let v = self.bits(s) as i32;
        if v < 1 << (s - 1) {
            v - (1 << s) + 1
        } else {
            v
        }
    }

    fn decode(&mut self, t: &Huffman) -> Result<u8> {
        self.fill();
        let peek = ((self.buf >> (self.cnt - 16)) & 0xFFFF) as u32;
        let e = t.lut[(peek >> 7) as usize];
        if e != 0 {
            self.cnt -= u32::from(e >> 8);
            return Ok(e as u8);
        }
        for len in 10..=16u32 {
            let code = (peek >> (16 - len)) as i32;
            if code <= t.maxcode[len as usize] {
                let v = usize::try_from(code + t.valoff[len as usize])
                    .ok()
                    .and_then(|i| t.values.get(i))
                    .ok_or_else(|| TranslatorError::parse("JPEG: invalid Huffman code"))?;
                self.cnt -= len;
                return Ok(*v);
            }
        }
        Err(TranslatorError::parse("JPEG: invalid Huffman code"))
    }

    /// Drops buffered bits and moves past the next restart marker. If another marker comes
    /// first the reader stays at it and keeps supplying zero bits.
    fn restart(&mut self) {
        self.buf = 0;
        self.cnt = 0;
        let mut p = self.pos;
        while p + 1 < self.data.len() {
            if self.data[p] == 0xFF {
                let m = self.data[p + 1];
                if (0xD0..=0xD7).contains(&m) {
                    self.pos = p + 2;
                    self.at_marker = false;
                    return;
                }
                if m != 0 && m != 0xFF {
                    break;
                }
            }
            p += 1;
        }
        self.pos = p;
        self.at_marker = true;
    }

    /// The position of the marker that ends the scan (restart markers belong to the scan).
    fn end(&self) -> usize {
        let mut p = self.pos;
        while p + 1 < self.data.len() {
            if self.data[p] == 0xFF {
                let m = self.data[p + 1];
                if m != 0 && !(0xD0..=0xD7).contains(&m) {
                    return p;
                }
            }
            p += 1;
        }
        self.data.len()
    }
}

/// One frame component and its coefficients.
struct JpegComponent {
    id: u8,
    h: usize,
    v: usize,
    tq: usize,
    /// Blocks per row and per column of the coefficient store (whole MCUs).
    bw: usize,
    bh: usize,
    /// Samples per row and per column the component really has.
    cw: usize,
    ch: usize,
    /// `bw * bh` blocks of 64 coefficients in natural order, not yet dequantised.
    coefs: Vec<i16>,
    pred: i32,
}

struct JpegFrame {
    width: usize,
    height: usize,
    progressive: bool,
    hmax: usize,
    vmax: usize,
    mcux: usize,
    mcuy: usize,
    comps: Vec<JpegComponent>,
}

/// One scan: the components it codes with their DC and AC table selectors, and the
/// spectral band and successive-approximation bits.
struct JpegScan {
    comps: Vec<(usize, usize, usize)>,
    ss: usize,
    se: usize,
    ah: u8,
    al: u8,
}

#[derive(Default)]
struct JpegTables {
    quant: [Option<[u16; 64]>; 4],
    dc: [Option<Huffman>; 4],
    ac: [Option<Huffman>; 4],
}

fn parse_sof(seg: &[u8], progressive: bool) -> Result<JpegFrame> {
    if seg.len() < 6 {
        return Err(TranslatorError::parse("JPEG: truncated frame header"));
    }
    if seg[0] != 8 {
        return Err(TranslatorError::unsupported(format!(
            "JPEG: {}-bit sample precision",
            seg[0]
        )));
    }
    let height = u32::from(be16(&seg[1..3]));
    let width = u32::from(be16(&seg[3..5]));
    if height == 0 {
        return Err(TranslatorError::unsupported(
            "JPEG: image height given by a DNL marker",
        ));
    }
    check_size("JPEG", width, height)?;
    let n = usize::from(seg[5]);
    if seg.len() != 6 + 3 * n {
        return Err(TranslatorError::parse("JPEG: frame header length mismatch"));
    }
    if !matches!(n, 1 | 3 | 4) {
        return Err(TranslatorError::unsupported(format!(
            "JPEG: {n} colour components"
        )));
    }
    let mut comps = Vec::with_capacity(n);
    for c in seg[6..].as_chunks::<3>().0.iter() {
        let (h, v, tq) = (
            usize::from(c[1] >> 4),
            usize::from(c[1] & 15),
            usize::from(c[2]),
        );
        if !(1..=4).contains(&h) || !(1..=4).contains(&v) || tq > 3 {
            return Err(TranslatorError::parse(
                "JPEG: bad sampling factor or quantisation table",
            ));
        }
        if comps.iter().any(|k: &JpegComponent| k.id == c[0]) {
            return Err(TranslatorError::parse("JPEG: repeated component id"));
        }
        comps.push(JpegComponent {
            id: c[0],
            h,
            v,
            tq,
            bw: 0,
            bh: 0,
            cw: 0,
            ch: 0,
            coefs: Vec::new(),
            pred: 0,
        });
    }
    let (width, height) = (width as usize, height as usize);
    let hmax = comps.iter().map(|c| c.h).max().unwrap_or(1);
    let vmax = comps.iter().map(|c| c.v).max().unwrap_or(1);
    let mcux = width.div_ceil(8 * hmax);
    let mcuy = height.div_ceil(8 * vmax);
    let mut total = 0usize;
    for c in &mut comps {
        c.bw = mcux * c.h;
        c.bh = mcuy * c.v;
        c.cw = (width * c.h).div_ceil(hmax);
        c.ch = (height * c.v).div_ceil(vmax);
        total += c.bw * c.bh * 64;
    }
    if total > MAX_COEFFICIENTS {
        return Err(TranslatorError::unsupported(
            "JPEG: image exceeds the decoded size limit",
        ));
    }
    for c in &mut comps {
        c.coefs = vec![0; c.bw * c.bh * 64];
    }
    Ok(JpegFrame {
        width,
        height,
        progressive,
        hmax,
        vmax,
        mcux,
        mcuy,
        comps,
    })
}

fn parse_dqt(mut s: &[u8], tables: &mut JpegTables) -> Result<()> {
    while !s.is_empty() {
        let (pq, tq) = (s[0] >> 4, usize::from(s[0] & 15));
        let n = if pq == 0 { 64 } else { 128 };
        if pq > 1 || tq > 3 || s.len() < 1 + n {
            return Err(TranslatorError::parse("JPEG: malformed quantisation table"));
        }
        let mut q = [0u16; 64];
        for (k, &z) in ZIGZAG.iter().enumerate() {
            q[z] = if pq == 0 {
                u16::from(s[1 + k])
            } else {
                be16(&s[1 + 2 * k..])
            };
        }
        tables.quant[tq] = Some(q);
        s = &s[1 + n..];
    }
    Ok(())
}

fn parse_dht(mut s: &[u8], tables: &mut JpegTables) -> Result<()> {
    while !s.is_empty() {
        if s.len() < 17 {
            return Err(TranslatorError::parse("JPEG: truncated Huffman table"));
        }
        let (tc, th) = (s[0] >> 4, usize::from(s[0] & 15));
        let total: usize = s[1..17].iter().map(|&c| usize::from(c)).sum();
        if tc > 1 || th > 3 || total > 256 || s.len() < 17 + total {
            return Err(TranslatorError::parse("JPEG: malformed Huffman table"));
        }
        let table = Huffman::build(&s[1..17], &s[17..17 + total])?;
        if tc == 0 {
            tables.dc[th] = Some(table);
        } else {
            tables.ac[th] = Some(table);
        }
        s = &s[17 + total..];
    }
    Ok(())
}

fn parse_sos(seg: &[u8], frame: &JpegFrame) -> Result<JpegScan> {
    let n = usize::from(*seg.first().unwrap_or(&0));
    if n == 0 || n > 4 || seg.len() != 4 + 2 * n {
        return Err(TranslatorError::parse("JPEG: malformed scan header"));
    }
    let mut comps = Vec::with_capacity(n);
    for c in seg[1..1 + 2 * n].as_chunks::<2>().0.iter() {
        let idx = frame
            .comps
            .iter()
            .position(|k| k.id == c[0])
            .ok_or_else(|| TranslatorError::parse("JPEG: scan names an unknown component"))?;
        let (td, ta) = (usize::from(c[1] >> 4), usize::from(c[1] & 15));
        if td > 3 || ta > 3 || comps.iter().any(|&(i, _, _)| i == idx) {
            return Err(TranslatorError::parse("JPEG: malformed scan component"));
        }
        comps.push((idx, td, ta));
    }
    let t = &seg[1 + 2 * n..];
    let scan = JpegScan {
        comps,
        ss: usize::from(t[0]),
        se: usize::from(t[1]),
        ah: t[2] >> 4,
        al: t[2] & 15,
    };
    if frame.progressive {
        let band_ok = if scan.ss == 0 {
            scan.se == 0
        } else {
            scan.se >= scan.ss && scan.se <= 63 && n == 1
        };
        if !band_ok || scan.al > 13 || scan.ah > 13 {
            return Err(TranslatorError::parse(
                "JPEG: bad progressive scan parameters",
            ));
        }
    }
    Ok(scan)
}

/// How one scan codes its blocks.
#[derive(Clone, Copy, PartialEq, Eq)]
enum ScanKind {
    Sequential,
    DcFirst,
    DcRefine,
    AcFirst,
    AcRefine,
}

/// Decodes one scan whose entropy-coded data starts at `pos`; returns the position of the
/// marker that follows it.
fn decode_scan(
    data: &[u8],
    pos: usize,
    frame: &mut JpegFrame,
    tables: &JpegTables,
    scan: &JpegScan,
    restart_interval: usize,
) -> Result<usize> {
    let kind = match (frame.progressive, scan.ss == 0, scan.ah == 0) {
        (false, _, _) => ScanKind::Sequential,
        (true, true, true) => ScanKind::DcFirst,
        (true, true, false) => ScanKind::DcRefine,
        (true, false, true) => ScanKind::AcFirst,
        (true, false, false) => ScanKind::AcRefine,
    };
    let missing = || TranslatorError::parse("JPEG: scan uses an undefined Huffman table");
    let mut dcs = Vec::with_capacity(scan.comps.len());
    let mut acs = Vec::with_capacity(scan.comps.len());
    for &(_, td, ta) in &scan.comps {
        let need_dc = matches!(kind, ScanKind::Sequential | ScanKind::DcFirst);
        let need_ac = matches!(
            kind,
            ScanKind::Sequential | ScanKind::AcFirst | ScanKind::AcRefine
        );
        dcs.push(if need_dc {
            Some(tables.dc[td].as_ref().ok_or_else(missing)?)
        } else {
            None
        });
        acs.push(if need_ac {
            Some(tables.ac[ta].as_ref().ok_or_else(missing)?)
        } else {
            None
        });
    }

    let mut br = BitReader::new(data, pos);
    let mut eobrun = 0u32;
    for c in &mut frame.comps {
        c.pred = 0;
    }
    let interleaved = scan.comps.len() > 1;
    let (units, units_per_row) = if interleaved {
        (frame.mcux * frame.mcuy, frame.mcux)
    } else {
        let c = &frame.comps[scan.comps[0].0];
        let nbx = c.cw.div_ceil(8);
        (nbx * c.ch.div_ceil(8), nbx)
    };
    for unit in 0..units {
        if restart_interval > 0 && unit > 0 && unit % restart_interval == 0 {
            br.restart();
            eobrun = 0;
            for c in &mut frame.comps {
                c.pred = 0;
            }
        }
        let (ux, uy) = (unit % units_per_row, unit / units_per_row);
        for (si, &(ci, _, _)) in scan.comps.iter().enumerate() {
            let comp = &mut frame.comps[ci];
            let (nh, nv) = if interleaved {
                (comp.h, comp.v)
            } else {
                (1, 1)
            };
            for v in 0..nv {
                for h in 0..nh {
                    let (bx, by) = (ux * nh + h, uy * nv + v);
                    let off = (by * comp.bw + bx) * 64;
                    let block = &mut comp.coefs[off..off + 64];
                    match kind {
                        ScanKind::Sequential => decode_sequential(
                            &mut br,
                            block,
                            &mut comp.pred,
                            dcs[si].ok_or_else(missing)?,
                            acs[si].ok_or_else(missing)?,
                        )?,
                        ScanKind::DcFirst => {
                            let t = dcs[si].ok_or_else(missing)?;
                            let s = u32::from(br.decode(t)?);
                            if s > 16 {
                                return Err(TranslatorError::parse("JPEG: bad DC magnitude"));
                            }
                            comp.pred = comp.pred.wrapping_add(br.signed(s));
                            block[0] = comp.pred.wrapping_shl(u32::from(scan.al)) as i16;
                        }
                        ScanKind::DcRefine => {
                            if br.bit() {
                                block[0] |= 1 << scan.al;
                            }
                        }
                        ScanKind::AcFirst => decode_ac_first(
                            &mut br,
                            block,
                            scan,
                            acs[si].ok_or_else(missing)?,
                            &mut eobrun,
                        )?,
                        ScanKind::AcRefine => decode_ac_refine(
                            &mut br,
                            block,
                            scan,
                            acs[si].ok_or_else(missing)?,
                            &mut eobrun,
                        )?,
                    }
                }
            }
        }
    }
    Ok(br.end())
}

fn decode_sequential(
    br: &mut BitReader<'_>,
    block: &mut [i16],
    pred: &mut i32,
    dc: &Huffman,
    ac: &Huffman,
) -> Result<()> {
    block.fill(0);
    let s = u32::from(br.decode(dc)?);
    if s > 16 {
        return Err(TranslatorError::parse("JPEG: bad DC magnitude"));
    }
    *pred = pred.wrapping_add(br.signed(s));
    block[0] = *pred as i16;
    let mut k = 1;
    while k < 64 {
        let rs = br.decode(ac)?;
        let (r, s) = (usize::from(rs >> 4), u32::from(rs & 15));
        if s == 0 {
            if r != 15 {
                break;
            }
            k += 16;
            continue;
        }
        k += r;
        if k > 63 {
            return Err(TranslatorError::parse(
                "JPEG: coefficient run past the block",
            ));
        }
        block[ZIGZAG[k]] = br.signed(s) as i16;
        k += 1;
    }
    Ok(())
}

fn decode_ac_first(
    br: &mut BitReader<'_>,
    block: &mut [i16],
    scan: &JpegScan,
    ac: &Huffman,
    eobrun: &mut u32,
) -> Result<()> {
    if *eobrun > 0 {
        *eobrun -= 1;
        return Ok(());
    }
    let mut k = scan.ss;
    while k <= scan.se {
        let rs = br.decode(ac)?;
        let (r, s) = (u32::from(rs >> 4), u32::from(rs & 15));
        if s == 0 {
            if r < 15 {
                // An end-of-band run covering this block and the next `eobrun` blocks.
                *eobrun = (1 << r) - 1 + br.bits(r);
                break;
            }
            k += 16;
            continue;
        }
        k += r as usize;
        if k > 63 {
            return Err(TranslatorError::parse(
                "JPEG: coefficient run past the block",
            ));
        }
        block[ZIGZAG[k]] = br.signed(s).wrapping_shl(u32::from(scan.al)) as i16;
        k += 1;
    }
    Ok(())
}

/// Adds one refinement bit to a coefficient already known to be nonzero.
fn refine(br: &mut BitReader<'_>, coef: &mut i16, p1: i32) {
    if br.bit() && i32::from(*coef) & p1 == 0 {
        let step = if *coef >= 0 { p1 } else { -p1 };
        *coef = (i32::from(*coef) + step) as i16;
    }
}

fn decode_ac_refine(
    br: &mut BitReader<'_>,
    block: &mut [i16],
    scan: &JpegScan,
    ac: &Huffman,
    eobrun: &mut u32,
) -> Result<()> {
    let p1 = 1i32 << scan.al;
    let mut k = scan.ss;
    if *eobrun == 0 {
        while k <= scan.se {
            let rs = br.decode(ac)?;
            let (mut r, s) = (u32::from(rs >> 4), rs & 15);
            let mut newval = 0i32;
            if s == 0 {
                if r < 15 {
                    *eobrun = (1 << r) + br.bits(r);
                    break;
                }
                // r == 15: sixteen zero-history coefficients are skipped below.
            } else {
                // A newly nonzero coefficient of magnitude one at this bit position.
                newval = if br.bit() { p1 } else { -p1 };
            }
            // Walk the band: coefficients with history take a correction bit, zero ones
            // count down the run; the coefficient after the run receives `newval`.
            while k <= scan.se {
                let z = ZIGZAG[k];
                if block[z] != 0 {
                    refine(br, &mut block[z], p1);
                } else {
                    if r == 0 {
                        if newval != 0 {
                            block[z] = newval as i16;
                        }
                        break;
                    }
                    r -= 1;
                }
                k += 1;
            }
            k += 1;
        }
    }
    if *eobrun > 0 {
        // Inside an end-of-band run only coefficients with history are refined.
        while k <= scan.se {
            let z = ZIGZAG[k];
            if block[z] != 0 {
                refine(br, &mut block[z], p1);
            }
            k += 1;
        }
        *eobrun -= 1;
    }
    Ok(())
}

/// `cos((2x + 1) u pi / 16)` scaled by the DCT normalisation, indexed `[x][u]`.
fn idct_table() -> [[f32; 8]; 8] {
    let mut t = [[0f32; 8]; 8];
    for (x, row) in t.iter_mut().enumerate() {
        for (u, c) in row.iter_mut().enumerate() {
            let norm = if u == 0 {
                std::f32::consts::FRAC_1_SQRT_2
            } else {
                1.0
            };
            let angle = (2 * x + 1) as f32 * u as f32 * std::f32::consts::PI / 16.0;
            *c = 0.5 * norm * angle.cos();
        }
    }
    t
}

/// Dequantises and inverse-transforms one block into `out` (row stride `stride`), level
/// shifted and clamped to 0..=255.
fn idct_block(coefs: &[i16], q: &[u16; 64], t: &[[f32; 8]; 8], out: &mut [u8], stride: usize) {
    let mut f = [0f32; 64];
    for ((d, &c), &qv) in f.iter_mut().zip(coefs).zip(q) {
        *d = f32::from(c) * f32::from(qv);
    }
    // Rows: frequency u to sample x, for each vertical frequency v.
    let mut tmp = [0f32; 64];
    for v in 0..8 {
        let row = &f[v * 8..v * 8 + 8];
        if row.iter().all(|&a| a == 0.0) {
            continue;
        }
        for (x, tx) in t.iter().enumerate() {
            tmp[v * 8 + x] = row.iter().zip(tx).map(|(a, b)| a * b).sum();
        }
    }
    // Columns: frequency v to sample y.
    for (y, ty) in t.iter().enumerate() {
        for x in 0..8 {
            let s: f32 = (0..8).map(|v| tmp[v * 8 + x] * ty[v]).sum();
            out[y * stride + x] = (s + 128.0).round().clamp(0.0, 255.0) as u8;
        }
    }
}

/// The source index pair and weight for output position `o` when a plane of `n` samples
/// at `f / fmax` of full resolution is stretched, sample centres aligned.
fn taps(o: usize, f: usize, fmax: usize, n: usize) -> (usize, usize, f32) {
    let s = ((o as f32 + 0.5) * f as f32 / fmax as f32 - 0.5).max(0.0);
    let i0 = (s as usize).min(n - 1);
    let i1 = (i0 + 1).min(n - 1);
    (i0, i1, s - i0 as f32)
}

/// One component's samples at full image resolution, bilinearly interpolated when the
/// component is subsampled.
fn full_plane(c: &JpegComponent, plane: &[u8], frame: &JpegFrame) -> Vec<u8> {
    let stride = c.bw * 8;
    let (w, h) = (frame.width, frame.height);
    let mut out = Vec::with_capacity(w * h);
    if c.h == frame.hmax && c.v == frame.vmax {
        for row in plane.chunks_exact(stride).take(h) {
            out.extend_from_slice(&row[..w]);
        }
        return out;
    }
    let xs: Vec<_> = (0..w).map(|x| taps(x, c.h, frame.hmax, c.cw)).collect();
    for y in 0..h {
        let (y0, y1, fy) = taps(y, c.v, frame.vmax, c.ch);
        let (r0, r1) = (&plane[y0 * stride..], &plane[y1 * stride..]);
        for &(x0, x1, fx) in &xs {
            let top = f32::from(r0[x0]) + (f32::from(r0[x1]) - f32::from(r0[x0])) * fx;
            let bot = f32::from(r1[x0]) + (f32::from(r1[x1]) - f32::from(r1[x0])) * fx;
            out.push((top + (bot - top) * fy + 0.5) as u8);
        }
    }
    out
}

fn clamp8(v: f32) -> u8 {
    v.round().clamp(0.0, 255.0) as u8
}

/// BT.601 full-range YCbCr to RGB, as JFIF defines it.
fn ycc_to_rgb(y: u8, cb: u8, cr: u8) -> [u8; 3] {
    let y = f32::from(y);
    let cb = f32::from(cb) - 128.0;
    let cr = f32::from(cr) - 128.0;
    [
        clamp8(y + 1.402 * cr),
        clamp8(y - 0.344_136 * cb - 0.714_136 * cr),
        clamp8(y + 1.772 * cb),
    ]
}

/// `a * b / 255`, rounded.
fn mul255(a: u8, b: u8) -> u8 {
    ((u32::from(a) * u32::from(b) + 127) / 255) as u8
}

/// Turns decoded coefficients into an RGBA raster.
fn jpeg_output(frame: &JpegFrame, tables: &JpegTables, adobe: Option<u8>) -> Result<Raster> {
    let t = idct_table();
    let mut planes = Vec::with_capacity(frame.comps.len());
    for c in &frame.comps {
        let q = tables.quant[c.tq]
            .as_ref()
            .ok_or_else(|| TranslatorError::parse("JPEG: undefined quantisation table"))?;
        let stride = c.bw * 8;
        let mut plane = vec![0u8; stride * c.bh * 8];
        for by in 0..c.ch.div_ceil(8) {
            for bx in 0..c.cw.div_ceil(8) {
                let off = (by * c.bw + bx) * 64;
                let dst = by * 8 * stride + bx * 8;
                idct_block(&c.coefs[off..off + 64], q, &t, &mut plane[dst..], stride);
            }
        }
        planes.push(full_plane(c, &plane, frame));
    }

    let n = frame.width * frame.height;
    let mut rgba = vec![255u8; n * 4];
    let px = rgba.as_chunks_mut::<4>().0.iter_mut();
    match planes.as_slice() {
        [g] => {
            for (p, &g) in px.zip(g) {
                p[..3].fill(g);
            }
        }
        [a, b, c] => {
            let ids: Vec<u8> = frame.comps.iter().map(|c| c.id).collect();
            let rgb = match adobe {
                Some(transform) => transform == 0,
                None => ids == b"RGB",
            };
            for (i, p) in px.enumerate() {
                let v = if rgb {
                    [a[i], b[i], c[i]]
                } else {
                    ycc_to_rgb(a[i], b[i], c[i])
                };
                p[..3].copy_from_slice(&v);
            }
        }
        [a, b, c, k] => {
            let ycck = adobe == Some(2);
            for (i, p) in px.enumerate() {
                // Adobe files store CMYK inverted (255 is no ink), so ink-free channels
                // multiply straight into RGB; YCCK carries the inverted channels' complement
                // as YCbCr. Files without the Adobe marker store plain CMYK.
                let (cmy, kk) = if ycck {
                    let v = ycc_to_rgb(a[i], b[i], c[i]);
                    ([255 - v[0], 255 - v[1], 255 - v[2]], k[i])
                } else if adobe.is_some() {
                    ([a[i], b[i], c[i]], k[i])
                } else {
                    ([255 - a[i], 255 - b[i], 255 - c[i]], 255 - k[i])
                };
                for (d, s) in p.iter_mut().zip(cmy) {
                    *d = mul255(s, kk);
                }
            }
        }
        _ => {
            return Err(TranslatorError::unsupported(
                "JPEG: unsupported component count",
            ));
        }
    }
    Ok(Raster {
        width: frame.width as u32,
        height: frame.height as u32,
        rgba,
    })
}

/// Decodes a baseline, extended sequential or progressive Huffman-coded 8-bit JPEG.
///
/// One component decodes as grey, three as YCbCr (or RGB when the Adobe marker or the
/// component ids say so), four as CMYK or, with the Adobe transform flag 2, YCCK. Any
/// sampling factors are accepted; subsampled components are interpolated bilinearly.
/// Restart intervals are honoured. Arithmetic coding, lossless and hierarchical modes and
/// 12-bit samples are refused as unsupported. A scan cut short decodes as far as its data
/// goes.
pub fn decode_jpeg(data: &[u8]) -> Result<Raster> {
    if !data.starts_with(&[0xFF, 0xD8]) {
        return Err(TranslatorError::parse(
            "JPEG: missing start-of-image marker",
        ));
    }
    let mut pos = 2;
    let mut tables = JpegTables::default();
    let mut frame: Option<JpegFrame> = None;
    let mut adobe: Option<u8> = None;
    let mut restart_interval = 0usize;
    let mut scans = 0usize;
    while let Some(marker) = next_marker(data, &mut pos) {
        match marker {
            0xD9 => break,
            0xD0..=0xD8 | 0x01 => continue,
            _ => {}
        }
        let len = data
            .get(pos..pos + 2)
            .map(|b| usize::from(be16(b)))
            .filter(|&l| l >= 2 && pos + l <= data.len())
            .ok_or_else(|| TranslatorError::parse("JPEG: truncated marker segment"))?;
        let seg = &data[pos + 2..pos + len];
        pos += len;
        match marker {
            0xDB => parse_dqt(seg, &mut tables)?,
            0xC4 => parse_dht(seg, &mut tables)?,
            0xDD => {
                if seg.len() < 2 {
                    return Err(TranslatorError::parse("JPEG: truncated restart interval"));
                }
                restart_interval = usize::from(be16(seg));
            }
            0xEE => {
                if seg.len() >= 12 && seg.starts_with(b"Adobe") {
                    adobe = Some(seg[11]);
                }
            }
            0xC0..=0xC2 => {
                if frame.is_some() {
                    return Err(TranslatorError::parse("JPEG: more than one frame"));
                }
                frame = Some(parse_sof(seg, marker == 0xC2)?);
            }
            0xC3 | 0xC5..=0xC7 => {
                return Err(TranslatorError::unsupported(
                    "JPEG: lossless or hierarchical coding",
                ));
            }
            0xC9..=0xCB | 0xCD..=0xCF => {
                return Err(TranslatorError::unsupported("JPEG: arithmetic coding"));
            }
            0xDA => {
                let f = frame
                    .as_mut()
                    .ok_or_else(|| TranslatorError::parse("JPEG: scan before frame header"))?;
                if scans == MAX_SCANS {
                    return Err(TranslatorError::parse("JPEG: too many scans"));
                }
                let scan = parse_sos(seg, f)?;
                pos = decode_scan(data, pos, f, &tables, &scan, restart_interval)?;
                scans += 1;
            }
            _ => {}
        }
    }
    let frame = frame.ok_or_else(|| TranslatorError::parse("JPEG: no frame header"))?;
    if scans == 0 {
        return Err(TranslatorError::parse("JPEG: no image data"));
    }
    jpeg_output(&frame, &tables, adobe)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorKind;

    /// Standard base64 (padding optional) for the embedded fixtures.
    fn b64(s: &str) -> Vec<u8> {
        let mut out = Vec::new();
        let (mut acc, mut bits) = (0u32, 0);
        for c in s.bytes().take_while(|&c| c != b'=') {
            let v = match c {
                b'A'..=b'Z' => c - b'A',
                b'a'..=b'z' => c - b'a' + 26,
                b'0'..=b'9' => c - b'0' + 52,
                b'+' => 62,
                _ => 63,
            };
            acc = ((acc << 6) | u32::from(v)) & 0xFF_FFFF;
            bits += 6;
            if bits >= 8 {
                bits -= 8;
                out.push((acc >> bits) as u8);
            }
        }
        out
    }

    /// A small deterministic byte generator for garbage inputs.
    fn noise(seed: u32, n: usize) -> Vec<u8> {
        let mut s = seed;
        (0..n)
            .map(|_| {
                s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                (s >> 24) as u8
            })
            .collect()
    }

    // --- PNG builders, written independently of the encoder under test ---

    fn chunk(out: &mut Vec<u8>, kind: &[u8], body: &[u8]) {
        out.extend_from_slice(&(body.len() as u32).to_be_bytes());
        let start = out.len();
        out.extend_from_slice(kind);
        out.extend_from_slice(body);
        let crc = crc32fast::hash(&out[start..]);
        out.extend_from_slice(&crc.to_be_bytes());
    }

    /// Rewrites every chunk CRC so that edits inside chunk bodies reach the decoder.
    fn fix_crcs(png: &mut [u8]) {
        let mut pos = 8;
        while pos + 12 <= png.len() {
            let len = be32(&png[pos..pos + 4]) as usize;
            if pos + 12 + len > png.len() {
                break;
            }
            let crc = crc32fast::hash(&png[pos + 4..pos + 8 + len]);
            png[pos + 8 + len..pos + 12 + len].copy_from_slice(&crc.to_be_bytes());
            pos += 12 + len;
        }
    }

    fn pack(samples: &[u16], depth: u8) -> Vec<u8> {
        let mut out = Vec::new();
        let (mut acc, mut bits) = (0u32, 0u8);
        for &s in samples {
            match depth {
                16 => out.extend_from_slice(&s.to_be_bytes()),
                8 => out.push(s as u8),
                d => {
                    acc = (acc << d) | u32::from(s);
                    bits += d;
                    if bits == 8 {
                        out.push(acc as u8);
                        (acc, bits) = (0, 0);
                    }
                }
            }
        }
        if bits > 0 {
            out.push((acc << (8 - bits)) as u8);
        }
        out
    }

    fn apply_filter(ft: u8, cur: &[u8], prev: &[u8], bpp: usize) -> Vec<u8> {
        (0..cur.len())
            .map(|i| {
                let a = if i >= bpp { i32::from(cur[i - bpp]) } else { 0 };
                let b = i32::from(prev[i]);
                let c = if i >= bpp {
                    i32::from(prev[i - bpp])
                } else {
                    0
                };
                let pred = match ft {
                    0 => 0,
                    1 => a,
                    2 => b,
                    3 => (a + b) / 2,
                    _ => {
                        let p = a + b - c;
                        let (pa, pb, pc) = ((p - a).abs(), (p - b).abs(), (p - c).abs());
                        if pa <= pb && pa <= pc {
                            a
                        } else if pb <= pc {
                            b
                        } else {
                            c
                        }
                    }
                };
                cur[i].wrapping_sub(pred as u8)
            })
            .collect()
    }

    fn channels_of(colour: u8) -> usize {
        match colour {
            2 => 3,
            4 => 2,
            6 => 4,
            _ => 1,
        }
    }

    /// A PNG from per-pixel samples, rows filtered with types cycling 0..=4 and the
    /// compressed data split over three IDAT chunks.
    #[allow(clippy::too_many_arguments)]
    fn build_png(
        w: usize,
        h: usize,
        depth: u8,
        colour: u8,
        interlace: bool,
        samples: &[u16],
        extra: &[(&[u8], Vec<u8>)],
    ) -> Vec<u8> {
        let ch = channels_of(colour);
        let bpp = (ch * usize::from(depth)).div_ceil(8);
        let passes: Vec<(usize, usize, usize, usize)> = if interlace {
            ADAM7.to_vec()
        } else {
            vec![(0, 0, 1, 1)]
        };
        let mut raw = Vec::new();
        let mut row_no = 0u8;
        for (x0, y0, dx, dy) in passes {
            let xs: Vec<usize> = (x0..w).step_by(dx).collect();
            if xs.is_empty() {
                continue;
            }
            let mut prev: Option<Vec<u8>> = None;
            for y in (y0..h).step_by(dy) {
                let row: Vec<u16> = xs
                    .iter()
                    .flat_map(|&x| samples[(y * w + x) * ch..(y * w + x + 1) * ch].to_vec())
                    .collect();
                let packed = pack(&row, depth);
                let zero = vec![0u8; packed.len()];
                let ft = row_no % 5;
                raw.push(ft);
                raw.extend(apply_filter(
                    ft,
                    &packed,
                    prev.as_deref().unwrap_or(&zero),
                    bpp,
                ));
                prev = Some(packed);
                row_no += 1;
            }
        }
        let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::best());
        z.write_all(&raw).unwrap();
        let comp = z.finish().unwrap();
        let mut out = PNG_SIGNATURE.to_vec();
        let mut ihdr = Vec::new();
        ihdr.extend_from_slice(&(w as u32).to_be_bytes());
        ihdr.extend_from_slice(&(h as u32).to_be_bytes());
        ihdr.extend_from_slice(&[depth, colour, 0, 0, u8::from(interlace)]);
        chunk(&mut out, b"IHDR", &ihdr);
        for (kind, body) in extra {
            chunk(&mut out, kind, body);
        }
        chunk(&mut out, b"tEXt", b"Comment\0ancillary chunks are skipped");
        let third = comp.len().div_ceil(3);
        for part in comp.chunks(third.max(1)) {
            chunk(&mut out, b"IDAT", part);
        }
        chunk(&mut out, b"IEND", &[]);
        out
    }

    /// The RGBA a reader must produce, computed directly from the samples.
    fn expected_rgba(
        colour: u8,
        depth: u8,
        samples: &[u16],
        palette: &[u8],
        trns: &[u8],
    ) -> Vec<u8> {
        let scale = |v: u16| -> u8 {
            if depth == 16 {
                (v >> 8) as u8
            } else {
                (u32::from(v) * 255 / ((1u32 << depth) - 1)) as u8
            }
        };
        let key = |n: usize| -> Option<Vec<u16>> {
            (trns.len() == 2 * n).then(|| {
                trns.chunks(2)
                    .map(|c| u16::from_be_bytes([c[0], c[1]]))
                    .collect()
            })
        };
        let ch = channels_of(colour);
        samples
            .chunks(ch)
            .flat_map(|s| match colour {
                0 => {
                    let a = if key(1).as_deref() == Some(s) { 0 } else { 255 };
                    [scale(s[0]), scale(s[0]), scale(s[0]), a]
                }
                2 => {
                    let a = if key(3).as_deref() == Some(s) { 0 } else { 255 };
                    [scale(s[0]), scale(s[1]), scale(s[2]), a]
                }
                3 => {
                    let i = usize::from(s[0]);
                    let p = &palette[3 * i..3 * i + 3];
                    [p[0], p[1], p[2], trns.get(i).copied().unwrap_or(255)]
                }
                4 => [scale(s[0]), scale(s[0]), scale(s[0]), scale(s[1])],
                _ => [scale(s[0]), scale(s[1]), scale(s[2]), scale(s[3])],
            })
            .collect()
    }

    #[test]
    fn raster_channel_views() {
        let r = Raster {
            width: 2,
            height: 1,
            rgba: vec![1, 2, 3, 255, 4, 5, 6, 7],
        };
        assert!(r.has_alpha());
        assert_eq!(r.rgb(), vec![1, 2, 3, 4, 5, 6]);
        assert_eq!(r.alpha(), vec![255, 7]);
        let opaque = Raster {
            rgba: vec![1, 2, 3, 255, 4, 5, 6, 255],
            ..r
        };
        assert!(!opaque.has_alpha());
    }

    fn gradient(w: u32, h: u32, alpha: bool) -> Raster {
        let mut rgba = Vec::new();
        for y in 0..h {
            for x in 0..w {
                rgba.extend_from_slice(&[
                    (x * 7 + y) as u8,
                    (y * 13) as u8,
                    ((x ^ y) * 31) as u8,
                    if alpha { (x * y * 3) as u8 } else { 255 },
                ]);
            }
        }
        Raster {
            width: w,
            height: h,
            rgba,
        }
    }

    #[test]
    fn png_round_trip_with_alpha() {
        let r = gradient(37, 23, true);
        let png = encode_png(&r);
        assert_eq!(png[25], 6, "colour type RGBA");
        assert_eq!(image_size(&png), Some((37, 23)));
        assert_eq!(decode_png(&png).unwrap(), r);
        assert_eq!(decode(&png).unwrap(), r);
    }

    #[test]
    fn png_round_trip_without_alpha() {
        let r = gradient(64, 5, false);
        let png = encode_png(&r);
        assert_eq!(png[25], 2, "colour type RGB");
        assert_eq!(decode_png(&png).unwrap(), r);
        let one = gradient(1, 1, false);
        assert_eq!(decode_png(&encode_png(&one)).unwrap(), one);
    }

    #[test]
    fn png_encoder_pads_short_pixel_data() {
        let r = Raster {
            width: 2,
            height: 2,
            rgba: vec![9, 8, 7, 255],
        };
        let back = decode_png(&encode_png(&r)).unwrap();
        assert_eq!(back.rgba[..4], [9, 8, 7, 255]);
        assert_eq!(back.rgba[4..], [0; 12]);
    }

    /// Samples for every pixel of a `w` x `h` image with `ch` channels at `depth` bits.
    fn samples(w: usize, h: usize, ch: usize, depth: u8, limit: u16) -> Vec<u16> {
        let max = if depth == 16 {
            u32::from(u16::MAX)
        } else {
            (1u32 << depth) - 1
        };
        let max = max.min(u32::from(limit));
        (0..w * h * ch)
            .map(|i| {
                ((i as u32)
                    .wrapping_mul(2_654_435_761)
                    .wrapping_add(i as u32 * 97)
                    >> 7)
                    % (max + 1)
            })
            .map(|v| v as u16)
            .collect()
    }

    /// Builds and decodes one image both plain and Adam7-interlaced over several sizes.
    fn check_png_kind(colour: u8, depth: u8, palette: &[u8], trns_of: &dyn Fn(&[u16]) -> Vec<u8>) {
        for (w, h) in [(11usize, 9usize), (1, 1), (3, 2), (8, 8)] {
            let ch = channels_of(colour);
            let limit = if colour == 3 {
                (palette.len() / 3 - 1) as u16
            } else {
                u16::MAX
            };
            let s = samples(w, h, ch, depth, limit);
            let trns = trns_of(&s);
            let mut extra: Vec<(&[u8], Vec<u8>)> = Vec::new();
            if !palette.is_empty() {
                extra.push((b"PLTE", palette.to_vec()));
            }
            if !trns.is_empty() {
                extra.push((b"tRNS", trns.clone()));
            }
            let want = expected_rgba(colour, depth, &s, palette, &trns);
            for interlace in [false, true] {
                let png = build_png(w, h, depth, colour, interlace, &s, &extra);
                let r = decode_png(&png).unwrap_or_else(|e| {
                    panic!("colour {colour} depth {depth} {w}x{h} interlace {interlace}: {e}")
                });
                assert_eq!((r.width, r.height), (w as u32, h as u32));
                assert_eq!(
                    r.rgba, want,
                    "colour {colour} depth {depth} {w}x{h} interlace {interlace}"
                );
            }
        }
    }

    fn no_trns(_: &[u16]) -> Vec<u8> {
        Vec::new()
    }

    /// A tRNS key equal to the first pixel's samples, so at least one pixel turns clear.
    fn first_pixel_key(n: usize) -> impl Fn(&[u16]) -> Vec<u8> {
        move |s: &[u16]| s[..n].iter().flat_map(|v| v.to_be_bytes()).collect()
    }

    #[test]
    fn png_grey_every_depth() {
        for depth in [1, 2, 4, 8, 16] {
            check_png_kind(0, depth, &[], &no_trns);
            check_png_kind(0, depth, &[], &first_pixel_key(1));
        }
    }

    #[test]
    fn png_rgb_8_and_16_bit() {
        for depth in [8, 16] {
            check_png_kind(2, depth, &[], &no_trns);
            check_png_kind(2, depth, &[], &first_pixel_key(3));
        }
    }

    #[test]
    fn png_palette_every_depth_with_trns() {
        for depth in [1u8, 2, 4, 8] {
            let entries = if depth == 8 { 200 } else { 1usize << depth };
            let palette: Vec<u8> = (0..entries * 3).map(|i| (i * 37 + 11) as u8).collect();
            check_png_kind(3, depth, &palette, &no_trns);
            // Shorter than the palette: entries past its end stay opaque.
            let alphas: Vec<u8> = (0..entries.div_ceil(2)).map(|i| (i * 50) as u8).collect();
            check_png_kind(3, depth, &palette, &|_: &[u16]| alphas.clone());
        }
    }

    #[test]
    fn png_grey_alpha_and_rgba_8_and_16_bit() {
        for depth in [8, 16] {
            check_png_kind(4, depth, &[], &no_trns);
            check_png_kind(6, depth, &[], &no_trns);
        }
    }

    #[test]
    fn png_sixteen_bit_keeps_high_byte() {
        let s = [0x12AB, 0x34CD, 0x56EF, 0xFF01];
        let png = build_png(1, 1, 16, 6, false, &s, &[]);
        assert_eq!(decode_png(&png).unwrap().rgba, vec![0x12, 0x34, 0x56, 0xFF]);
    }

    /// The colour of pixel (x, y) in the PNG fixtures made by other encoders.
    fn fixture_pixel(x: u32, y: u32) -> [u8; 4] {
        [
            ((x * 37 + y * 11) % 256) as u8,
            ((x * x + y * 29) % 256) as u8,
            ((x * y * 5 + 60) % 256) as u8,
            ((x * 13 + y * 7) % 256) as u8,
        ]
    }

    #[test]
    fn png_fixtures_from_other_encoders() {
        let want: Vec<u8> = (0..13)
            .flat_map(|y| (0..17).flat_map(move |x| fixture_pixel(x, y)))
            .collect();
        for (name, data) in [
            ("8-bit RGBA, adaptive filters", PIL_RGBA_PNG),
            ("16-bit RGBA, Adam7", ADAM7_RGBA64_PNG),
        ] {
            let png = b64(data);
            assert_eq!(image_size(&png), Some((17, 13)), "{name}");
            let r = decode(&png).unwrap();
            assert_eq!(r.rgba, want, "{name}");
        }
    }

    #[test]
    fn png_integrity_checks() {
        let png = encode_png(&gradient(5, 4, true));
        let mut bad = png.clone();
        bad[40] ^= 1;
        let e = decode_png(&bad).unwrap_err();
        assert_eq!(
            e.kind,
            ErrorKind::File(crate::error::FileErrorCode::InvalidFile)
        );
        assert!(e.detail.contains("CRC"), "{e}");

        let mut critical = png[..33].to_vec();
        chunk(&mut critical, b"ZZZZ", b"x");
        critical.extend_from_slice(&png[33..]);
        assert_eq!(
            decode_png(&critical).unwrap_err().kind,
            ErrorKind::Unsupported
        );

        let mut huge = PNG_SIGNATURE.to_vec();
        chunk(&mut huge, b"IHDR", &[0, 1, 0, 0, 0, 1, 0, 0, 8, 6, 0, 0, 0]);
        chunk(&mut huge, b"IEND", &[]);
        assert_eq!(image_size(&huge), Some((65536, 65536)));
        assert_eq!(decode_png(&huge).unwrap_err().kind, ErrorKind::Unsupported);

        // Palette image without a palette, and a bad filter type.
        let s = [0u16; 4];
        assert!(decode_png(&build_png(2, 2, 8, 3, false, &s, &[])).is_err());
        let mut raw = vec![7u8, 0, 0];
        raw.extend_from_slice(&[0, 0, 0]);
        let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::fast());
        z.write_all(&raw).unwrap();
        let mut filt = PNG_SIGNATURE.to_vec();
        chunk(&mut filt, b"IHDR", &[0, 0, 0, 2, 0, 0, 0, 2, 8, 0, 0, 0, 0]);
        chunk(&mut filt, b"IDAT", &z.finish().unwrap());
        chunk(&mut filt, b"IEND", &[]);
        assert!(decode_png(&filt).unwrap_err().detail.contains("filter"));
    }

    #[test]
    fn png_hostile_inputs_fail_cleanly() {
        let s = samples(9, 7, 4, 16, u16::MAX);
        let png = build_png(9, 7, 16, 6, true, &s, &[]);
        assert!(decode_png(&png).is_ok());
        for n in 0..png.len() {
            let r = decode_png(&png[..n]);
            if n < 45 {
                assert!(r.is_err(), "prefix of {n} bytes decoded");
            }
        }
        for i in 8..png.len() {
            let mut m = png.clone();
            m[i] ^= 0xA5;
            fix_crcs(&mut m);
            let _ = decode_png(&m);
            let _ = decode(&m);
        }
        for seed in 0..200 {
            let mut g = PNG_SIGNATURE.to_vec();
            g.extend(noise(seed, (seed as usize * 7) % 300));
            assert!(decode_png(&g).is_err());
            let mut c = PNG_SIGNATURE.to_vec();
            let mut ihdr = noise(seed + 1000, 13);
            ihdr[0..3].fill(0);
            ihdr[4..7].fill(0);
            chunk(&mut c, b"IHDR", &ihdr);
            chunk(&mut c, b"IDAT", &noise(seed + 2000, 64));
            let _ = decode_png(&c);
        }
    }

    // --- JPEG ---
    //
    // The fixtures are 17x13 images (partial MCUs on both edges) written by cjpeg or by
    // ImageMagick and Pillow for the CMYK ones; the references are the same files decoded by
    // djpeg (Pillow for CMYK), which uses an integer IDCT and, for 2x subsampling, a
    // triangle-filter upsampler. The differences allowed below cover IDCT rounding and the
    // rounding of the two interpolators.

    /// Channel tolerances for images with no subsampled component.
    const FULL_MAX: u8 = 3;
    const FULL_MEAN: f64 = 0.25;
    /// Channel tolerances for 2x-subsampled chroma.
    const SUB_MAX: u8 = 4;
    const SUB_MEAN: f64 = 1.0;

    /// Decodes a fixture and compares it with the reference decoder's pixels: no channel
    /// may differ by more than `max_err` and the mean difference must stay within
    /// `mean_err`. Returns the decoded raster and the reference pixels.
    fn check_jpeg(
        name: &str,
        jpg: &str,
        reference: &str,
        grey: bool,
        max_err: u8,
        mean_err: f64,
    ) -> (Raster, Vec<u8>) {
        let data = b64(jpg);
        assert_eq!(image_size(&data), Some((17, 13)), "{name}");
        let r = decode(&data).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert_eq!((r.width, r.height), (17, 13), "{name}");
        assert!(!r.has_alpha(), "{name}");
        let got: Vec<u8> = if grey {
            r.rgba
                .as_chunks::<4>()
                .0
                .iter()
                .map(|p| {
                    assert!(p[0] == p[1] && p[1] == p[2], "{name}: grey pixel");
                    p[0]
                })
                .collect()
        } else {
            r.rgb()
        };
        let want = b64(reference);
        assert_eq!(got.len(), want.len(), "{name}");
        let errs: Vec<u8> = got.iter().zip(&want).map(|(a, b)| a.abs_diff(*b)).collect();
        let max = errs.iter().copied().max().unwrap_or(0);
        let mean = errs.iter().map(|&e| f64::from(e)).sum::<f64>() / errs.len() as f64;
        eprintln!("{name}: max {max} mean {mean:.3}");
        assert!(max <= max_err, "{name}: max error {max} > {max_err}");
        assert!(
            mean <= mean_err,
            "{name}: mean error {mean:.3} > {mean_err}"
        );
        (r, want)
    }

    /// Rec. 601 luma of an RGB triple, which does not depend on the chroma samples.
    fn luma(p: &[u8]) -> f64 {
        0.299 * f64::from(p[0]) + 0.587 * f64::from(p[1]) + 0.114 * f64::from(p[2])
    }

    #[test]
    fn jpeg_baseline_444() {
        check_jpeg("4:4:4", B444_JPG, B444_REF, false, FULL_MAX, FULL_MEAN);
    }

    #[test]
    fn jpeg_baseline_420() {
        check_jpeg("4:2:0", B420_JPG, B420_REF, false, SUB_MAX, SUB_MEAN);
    }

    #[test]
    fn jpeg_baseline_422() {
        check_jpeg("4:2:2", B422_JPG, B422_REF, false, SUB_MAX, SUB_MEAN);
    }

    #[test]
    fn jpeg_baseline_440() {
        check_jpeg("4:4:0", B440_JPG, B440_REF, false, SUB_MAX, SUB_MEAN);
    }

    #[test]
    fn jpeg_baseline_411() {
        // djpeg replicates 4x chroma while this decoder interpolates it, so the colours
        // differ by the gap between the two upsamplers (djpeg's own smooth and replicated
        // 4:2:0 outputs of the same source differ by a mean of 8.8). Luma, which does not
        // depend on chroma, must still agree closely.
        let (r, want) = check_jpeg("4:1:1", B411_JPG, B411_REF, false, 64, 9.0);
        let got = r.rgb();
        let luma_errs: Vec<f64> = got
            .as_chunks::<3>()
            .0
            .iter()
            .zip(want.as_chunks::<3>().0.iter())
            .map(|(a, b)| (luma(a) - luma(b)).abs())
            .collect();
        let max = luma_errs.iter().copied().fold(0.0, f64::max);
        let mean = luma_errs.iter().sum::<f64>() / luma_errs.len() as f64;
        eprintln!("4:1:1 luma: max {max:.2} mean {mean:.3}");
        assert!(
            max <= 6.0 && mean <= 1.0,
            "4:1:1 luma error max {max} mean {mean}"
        );
    }

    #[test]
    fn jpeg_greyscale() {
        check_jpeg("grey", GREY_JPG, GREY_REF, true, FULL_MAX, FULL_MEAN);
    }

    #[test]
    fn jpeg_progressive() {
        check_jpeg(
            "progressive 4:2:0",
            PROG_JPG,
            PROG_REF,
            false,
            SUB_MAX,
            SUB_MEAN,
        );
    }

    #[test]
    fn jpeg_restart_intervals() {
        check_jpeg(
            "restart every MCU",
            RST_JPG,
            RST_REF,
            false,
            SUB_MAX,
            SUB_MEAN,
        );
    }

    #[test]
    fn jpeg_progressive_with_restarts() {
        check_jpeg(
            "progressive 4:4:4 restarts",
            PROG_RST_JPG,
            PROG_RST_REF,
            false,
            FULL_MAX,
            FULL_MEAN,
        );
    }

    #[test]
    fn jpeg_adobe_ycck() {
        check_jpeg("Adobe YCCK", YCCK_JPG, YCCK_REF, false, FULL_MAX, FULL_MEAN);
    }

    #[test]
    fn jpeg_adobe_cmyk() {
        check_jpeg(
            "Adobe CMYK",
            ADOBE_CMYK_JPG,
            ADOBE_CMYK_REF,
            false,
            FULL_MAX,
            FULL_MEAN,
        );
    }

    /// The offset of the first frame header marker in a fixture.
    fn sof_offset(data: &[u8]) -> usize {
        data.windows(2).position(|w| w == [0xFF, 0xC0]).unwrap()
    }

    #[test]
    fn jpeg_unsupported_variants() {
        let base = b64(B444_JPG);
        let at = sof_offset(&base);
        let mut arith = base.clone();
        arith[at + 1] = 0xC9;
        assert_eq!(
            decode_jpeg(&arith).unwrap_err().kind,
            ErrorKind::Unsupported
        );
        let mut lossless = base.clone();
        lossless[at + 1] = 0xC3;
        assert_eq!(
            decode_jpeg(&lossless).unwrap_err().kind,
            ErrorKind::Unsupported
        );
        let mut twelve = base.clone();
        twelve[at + 4] = 12;
        assert_eq!(
            decode_jpeg(&twelve).unwrap_err().kind,
            ErrorKind::Unsupported
        );
        // A short file repeating one scan header without data hits the scan limit.
        let prog = b64(PROG_JPG);
        let sos = prog.windows(2).position(|w| w == [0xFF, 0xDA]).unwrap();
        let mut many = prog[..sos].to_vec();
        for _ in 0..=MAX_SCANS {
            many.extend_from_slice(&prog[sos..sos + 14]);
        }
        many.extend_from_slice(&[0xFF, 0xD9]);
        assert!(
            decode_jpeg(&many)
                .unwrap_err()
                .detail
                .contains("too many scans")
        );
        let mut dnl = base;
        dnl[at + 5] = 0;
        dnl[at + 6] = 0;
        assert_eq!(decode_jpeg(&dnl).unwrap_err().kind, ErrorKind::Unsupported);
    }

    #[test]
    fn jpeg_hostile_inputs_fail_cleanly() {
        for jpg in [
            B420_JPG,
            PROG_JPG,
            RST_JPG,
            PROG_RST_JPG,
            YCCK_JPG,
            GREY_JPG,
        ] {
            let data = b64(jpg);
            let sos = data.windows(2).position(|w| w == [0xFF, 0xDA]).unwrap();
            for n in 0..data.len() {
                let r = decode_jpeg(&data[..n]);
                if n <= sos + 2 {
                    assert!(r.is_err(), "prefix of {n} bytes decoded");
                }
                let _ = image_size(&data[..n]);
            }
            for i in 2..data.len() {
                for flip in [0x5A, 0xFF] {
                    let mut m = data.clone();
                    m[i] ^= flip;
                    let _ = decode_jpeg(&m);
                }
            }
        }
        for seed in 0..300 {
            let mut g = vec![0xFF, 0xD8, 0xFF];
            g.extend(noise(seed, (seed as usize * 13) % 600));
            let _ = decode_jpeg(&g);
            let _ = image_size(&g);
            // Garbage after valid headers exercises the entropy decoder.
            let base = b64(B420_JPG);
            let sos = base.windows(2).position(|w| w == [0xFF, 0xDA]).unwrap();
            let mut h = base[..sos + 14].to_vec();
            h.extend(noise(seed + 5000, 400));
            let _ = decode_jpeg(&h);
        }
    }

    #[test]
    fn dispatch_and_size_sniffing() {
        assert!(matches!(
            decode(b"GIF89a....").unwrap_err().kind,
            ErrorKind::File(crate::error::FileErrorCode::InvalidFile)
        ));
        assert!(decode(&[]).is_err());
        assert_eq!(image_size(b"not an image"), None);
        assert_eq!(image_size(&b64(PROG_JPG)), Some((17, 13)));
        assert_eq!(
            image_size(&encode_png(&gradient(3, 2, false))),
            Some((3, 2))
        );
        // A JPEG whose scan comes before any frame header has no size.
        assert_eq!(
            image_size(&[0xFF, 0xD8, 0xFF, 0xDA, 0, 2, 0xFF, 0xD9]),
            None
        );
    }

    const B444_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAMCAgMCAgMDAwMEAwMEBQgFBQQEBQoHBwYIDAoMDAsKCwsNDhIQDQ4RDgsLEBYQERMUFRUVDA8XGBYUGBIUFRT/2wBDAQMEBAUEBQkFBQkUDQsNFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBT/wAARCAANABEDAREAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwD5p8M/BP8AtTy2a28ry+2M5z/+qv1fM88/1r5a1Vey9lfS/Nfm/wDAbW5fPc+b4c4n9hZKV7nsnhn4J48tmtvoMV8/meecnLWqrvpc/pzhzifZKR3v/DPzf88v/HKX9n1v+f34f8E/Vf8AW5dz1Dwx4B0xvLYp+GK+fx2bTrWrTjt0v/wD/GLhzNsQrK569oXw8s7KFPJkCvIR85jBwB7Z96+E4mxmZ5Hhf+E+uo1Kr+JwUuVR3STbV5XSu07JPS7Tj/UPDOcVaso860Xmbf8Awh2m/wDPKv5o/wBda3/Pr/yb/wC1P23+0a/c/9k=";
    const B444_REF: &str = "BQDBDAHBGwDFMwC1OAA0TgEtWwA7YgJBdwCehAKYlgGbpwCUswB4wgB30gCE3wKF7gB6AxHKDRW+HRW6MxK5OhYkTxIxYBJCaRVHeRKfhRWVlxSUpxOLtBVyxBR31RKM4RWS8hR5AijTDSzEHi2+MSbCOCwuTCRGXiNbaiddeiephimcliibpSeStCp/wymH1Sei4Siq8Cd1Azi8DjjCHjbKLza4OUJLSkFCWz9YZz5mezuchTyWlDqcpDuasz2Jwz6R0zqk3jum7j58AVI/DFY1H1VILVNcPk6mTU2xXUy2aFCke1F/hVGBlk+VpU+atVKJxFKF1VGL3lGF8lDAAWI1DmJAHl5dK2VXQGO/S2mlWmipZmegeGSAhGWHlmKgpWKns2SRw2aF0mSB3mV08WTUAXpRD3lVIHZrKXhjPnnHSHuwWHixZnmkeHabhHqflXiypXizsnmZwXiJ0neG3np67XjgAItmDo5dIIxqKYppP4+ySoysXYutbYyee4qrh4ypl4y0pYuusY2NwoyC1IuE4Y588o3rAKG+DZ/EH5/CL6CyPKGdS6GUW6CbZ6Cnd5+ei6CjnaGKoZeiuKnIvqfV0KHn46Pf76F6ArPHDrPHH7PBLrOuPLOdTLSbXbOqabK5d7efiLWgmLOSnrGRtrjov7Pz0qv/5K7577J5AsrKDMrIHMu+LMuvOsuiSsulXcm5acnIesOoiMaTmseOqMmUvMbqw7rl0dUM4M0X8Mp3AdzIDN3IHN3ILN3BO9y6S9y9XNvIaNzTedeihdyOltmmqOSEuND2vu0AzNoA3dIW8dp8AvGWDfCfH/GqL/CvPu6tTe6oXu6mae+mfvTmh+/4le7yper/sfalwPCN1et87fNt8PEp";
    const B420_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAANABEDASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDyXRvBP2rYzQbNvtnOa7zRvBONjGD9K9U0XQLE7WK/pXc6Z4etoY18twGY9dgOMV6eaZ7OEKleTcnvKSSu/wCX3W0vJapdWeLwRxzUvBHi3/Cv2/55/wDjtFe8/wBjWX/POivhP+IkZX/z7f8A4FL/AORP2r/XHEdz/9k=";
    const B420_REF: &str = "AwTOBgHAGAa0JwmNKQRHOQgoTQ4pVQU6bwt7ewaSigWUlwaJpwV0twZwyAd+2AiC4wZ6CA/RDQ/GIRe4LhmSMxRQQhc1WB09YhdQeRmHhBSakxaYoRWPsBR/wBV/0hWN4ReP6heCDiHTFiXKKSy3NS2SOSZURiVAWyhRZyRnfCmTiSeelyqVpimNtyeJxyaQ2CSf5yee6ieDCzSyFDmrJj+ZND6DPzlpTDZlXjZ1azWDfDqUiTqWmT2SqD2PuDiNyDeS2Tea5Tqa7DqOAEluCk1qG1BeLVFpRE6MVkyjZUusck6me06PiFGImVGQqVCSuk2QyEyK2U+D5FCM8VOoAGBQB2RPFWZFKGVdRWSdV2C9Y13BcGG2eGGVhWWMl2WWp2SXt2KMxmGB1WR44GKH8We8AHlXC39YGIBNKH1gRHuZUnSzXG64a3K4d3WnhXiklXmppHqgtHmLxHl+03l73XWQ8HvMAIZuCpFzGJJtJ494QZGcT4utWYawa4y3dIurg4+plJGspJGns4yewoma0Yic3IWn8ZPICaKwD6OvHaOsKqGnOZ+hSZ6hWqCqZqGncaOagqiZi6OVnJ+muqDNyZre1pfe7KTW5Z2hB7HKELLJHLHFK7G6OrKoSbSkWbWqZremcryZgr+VjbySorqqv7raz7Xk2bLP67u557SHCcTNEMbJHsfALci2PcetTMisXMm2aMuvbsqXfMyPiciPncibt8mxwsWYyMZZ1MZJ7s1wC9bDE9nAItu5Mdu0QNuxUNu0Xtu7aty6d96vgt+qkd6qpd6pttyhwNl7yds709kt8eBcDOevFemvJOuwNOuyQ+q0Uui4YOm9bOjEfOzTierWne/YsPPKvO6lyOyI2O105/Bj7+tM";
    const B422_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAANABEDASEAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDyXRvBP2rYzQbNvtnOa7zRvBONjGD9K+rx+b+258Y1bns2u3Lotet/Q9ngnP7ckb7HSf8ACv2/55/+O0Vy/Uqn/Pz8P+CfsX+si7nYaLoFidrFf0rudM8PW0Ma+W4DMeuwHGK+ZzjHYj2FXE0Zcs4rR2vrL3U/lvro+p/G/A+ZVbwTND+xrL/nnRX4n/rVU/k/H/gH7l9eq9z/2Q==";
    const B422_REF: &str = "AgfFBwG9HgG7MgKUOQBFSwAlXQUvZQBGewKNhQCijgOUnQOHrgF0wAF10wCH4wCL6gGAAxW9ChK/IhLKMxGtPAtmTQ5FYhVJbBBdfRSUhxKhkxeToRiCsRZyxBR51hGV5hKb7hSEBifKECjKJSrMNCmsOSJoSCJJXChOaSVieymYhiarkymjoiqWsyqCxCqC1yeT5ymV6ih/BTTAEDi8Ij2wLz2WOjpsSTpXWj5VZz5eeEJ2g0CFk0CQoj6WsjqUxDib1Dil4zqf6T6EAFM5ClRDGVRSKlFwQE2bUku1X0q/bk24d06dhVGPlFWMpFOLtFCMxE6K0lKC4FGR8FG3AWE7C2VBFmVGKGRiP2eYUmWyXGO0a2apdGaHgml+lWmKpWaRtGGZwl+W0WKM3GGX7mfDB3RUEntaHHtbKHtrPn+RS3ufVHicZnqdc3mbhHmjlnewp3autHadwneLz3t513mJ7H3JCYJVGIxpIIt3K4mLQY6qTIyvVoqiapCndoqth4q3m4rAq4q1t4yVxYyD0Y5+2oqV7pLTBp3WDZ7NG6G+KqGpOaKUSqGQW6KaaaKbcaaMg6qNi6WKnJ+ktaDZxZnyz5fw6aPf6J6VB7etELW5HLDKLK7GPbCrT7GkXbGxbLG4eLO3iLexkbiZprmlwLzN0LXe2a/f7LbO6bCSBcm9Dsm+G8q7LMm4PcewT8azXsa9bMizcsqNgMuGjMaWoMKxucHWw8GsyMw51M4e69JeAd6zC+C0GeGyKt+yPNy2Ttq9XNrEatu9deGlguKbkeCepOCitt2ewNtyx+Eg0t8V6+NcAu6kDO+qGvCwLO+1PO23Tey0XO6vaey6eezbhujrnOr2r+/hu+6px+2G1e175PBm6+9C";
    const B440_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAANABEDARIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDyXRvBP2rYzQbNvtnOa+kNF0CxO1iv6V9Djc6liLPFT9pbZtctu+i3vp9x+bZHxzUVuW6PK9G8E42MYP0r6N0zw9bQxr5bgMx67AcYrxM34hq4SmqlZSv0sotvvu4pW03et9D9fyHjipJpJ/meLf8ACv2/55/+O17z/Y1l/wA86+R/4iRlf/Pt/wDgUv8A5E+6/wBccR3P/9k=";
    const B440_REF: &str = "AAvDAgS5GQW0KwC9LwobQwIsXAQ0ZgA1cgOdfwOXkQONnwN+qwZluwRszgKF3AKU5wV1ABbECBLBIhS/MQ+7NRkvSRM3YhdCbxJLeRSihBOflxOapROQsRZ0wRV71BOQ4hOf7hZ7BSnFESfLJirJNCiuNSpKQyg7WylOaSRjdymhhCikliilpCWqsSuCwSmO0yia4Sml7ih3BDufETqsJTuyMT2RNjtyRTxZVzxnZjl+eDyShTuclzqipjevsjyKwzqS1DuV4Tud7zqJAE9TCk1nG0x3KlNnPE2nS1WQW1WVaVShfFF8ilCNnFCQqkyit1CIxU2N1lGA5VCI8lCzAGM3C2NKGl5dKWZUP1/GT2etW2aoaGerfGR6iWOKnGOWqWGjtWKMw2GH1WN942J+8mLRBHlEE3xUIHhgLntXQ3HRTXezVnWjZnqfd3mShHualna3pHa0sHqSvnuCzXmJ2nmC8XbhAYRlFIt1I4l7L41pQ4fIT4utWYmga4+ldo2fg5CjlY2+o5Curoyvu42Xy4mk2Ime9I/RDaC0F560JZ+uMaKOPpyoSqCTXqCeap6rdKChg6SpjZ+jnKWItJ/ixKHL1JzN6qPf56COBrHPErDNIbDBLbOoPLSZSraUXbSka7G5e7akiLexlLaepsB/vrT7z7nQ3Laz7bm967Z0AMrGC8rFG8m/LMi6Oc2ZSculXce5a8TIe8SZhsGvk8Cfpcp8ur7kxsST0MZA3scs8sl6AN+6C9+3HN+3LdrGO+GhTNy4XtnEbNjIgdqsi9e9mta9q92eudPIxth10dku3doT9tpsAPCmDPClHvCpLuvFPu6wTenEYOm/bOu0fu7Kie3Jnevtr+/ht/KgxfF42ex56u5l9ulC";
    const B411_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAANABEDAUEAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/9oADAMBAAIRAxEAPwDyXRvBP2rYzQbNvtnOa7zRvBONjGD9K6T/AIV+3/PP/wAdor6bEVZY6q5J2+13+Jt26barzP0rgjiLlyyOp2Gi6BYnaxX9K7nTPD1tDGvluAzHrsBxitD+xrL/AJ50V+Pcb55WwmJp6XUk3bazvZ69b2XofkPAGYVZZYvkf//Z";
    const B411_REF: &str = "HACzGQCwIAG3IgO5PQBDQABGSghQSQdPjgCSkQCVlQCZmAGcwwB1yAB6zwKB1QiH6wCBHAuxHAuxJRS6JhW7QBBAQxNDTh5OUCBQkQuQlA6TmROYnBabxgp6yw9/0haG2ByM7hKNGyC8HiO/JivHJivHQCosQSstSzU3Tzk7jiCRkiSVlymamiydxhyZyyGe0Sek1y2q6St1Fi27GzLAIjnHIzrIQzhjRTplTEFsUUZxjDCbkDSfljqlmj6pxS6hyjOm0Dms1T6x6EF1DEtAEVBFF1ZLHl1SSkuMUVKTVleYW1ydjEp4kU99l1WDm1mHxU1zyFB2zlZ801uB7lG4CFxEDmJKEmZOGm5WTFm/U2DGVWLIWmfNiliTj12YlmSfmmijwmFyxWR1yml6zm1+7mXNC3FZE3lhFnxkG4FpS3ahTnmkTnmkVYCriWupj3GvlXe1mXu5wXWBxHiEyHyIy3+L7XrXCoFbFo1nGpFrHpVvT4uWUo6ZUo6ZXJijjH22koO8mYrDnY7HxIp8xox+ypCCzZOF8Yr3Epy5FJ67GKK/GqTBSZqUTZ6YVKWfWKmjgp6HiqaPiaWOjqqTwpnfxZzix57k1Kvx7qJuFa27GLC+G7PBHrbETammUq6rWLSxXbm2iaywj7K2kLO3mLu/zbHi0LTlz7Pk17vs8rNsE8K7FsW+GsnCHs3GTru+U8DDWcbJXcrNg8KNh8aRiciTkM+awtBuwM5su8lnvctp88h5ENesFNuwGeC1HeS5TdHDUtbIV9vNW9/RiNmei9yhj+Cllearv+s8vOg5uOQ1ueU28txsD+qWE+6aGfSgHvmlTuatUuqxV++2W/O6jdz7kN/+mej/n+7/xe+LxO6Kx/GNy/WR7+47";
    const GREY_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/wAALCAANABEBAREA/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/9oACAEBAAA/APJdG8E/atjNBs2+2c5rvNG8E42MYP0rpP8AhX7f88//AB2uw0XQLE7WK/pXc6Z4etoY18twGY9dgOMVof2NZf8APOv/2Q==";
    const GREY_REF: &str = "GxgfIRcaJCM2OT1AQkdOVFUjIywtJCcyNEJFSk1PVFthYjAzOzsxMjxATlJXWl1iaG5sNjtCQ0BCSU5YXGJmaG1zeHk3PEJJUlleY2NobnJ1eH6DjEBGSlJhaGpvbnN6foCDiIyaUFhbYG5xcXh7gYeLjZCUl6dZZWlten19h4iOlZmanKCjtXZ4fH6BhYyQk5uan62wsr+zgYSHio2SmJ2iqKmxv8LByb6NkJSYm6Cmqqmtr7bBv7q8zJeboKSorbK2ur3Bx8rHw8TWn6OprrK2u7/Iy9Ta19bZ3do=";
    const PROG_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wgARCAANABEDASIAAhEBAxEB/8QAFgABAQEAAAAAAAAAAAAAAAAABgAF/8QAFgEBAQEAAAAAAAAAAAAAAAAABAUG/9oADAMBAAIQAxAAAAElvKtxIhc8oW1//8QAGxAAAgMAAwAAAAAAAAAAAAAAAAMBAgQSExX/2gAIAQEAAQUCTi5CcR54lFBeesR00P/EABkRAAIDAQAAAAAAAAAAAAAAAAAFAgMVIf/aAAgBAwEBPwFI8lw2LD//xAAeEQABBAEFAAAAAAAAAAAAAAABAAIEIRZRUqGx0f/aAAgBAgEBPwGVOIDnm9T1SySLt5Pi/8QAFxABAQEBAAAAAAAAAAAAAAAAADEQIf/aAAgBAQAGPwKImcR//8QAGxAAAgIDAQAAAAAAAAAAAAAAAREAIRAxYfH/2gAIAQEAAT8hpkqppMt4lcqCTWeYH//aAAwDAQACAAMAAAAQGM//xAAXEQEAAwAAAAAAAAAAAAAAAAAAARFh/9oACAEDAQE/EL0Wz//EABsRAQABBQEAAAAAAAAAAAAAAAEAESExQWFx/9oACAECAQE/EF6VkAq+iHC4bZ0Qf//EABkQAQADAQEAAAAAAAAAAAAAABEAAaEQMf/aAAgBAQABPxDJMrCbPAtJiHDVnpsOb//Z";
    const PROG_REF: &str = "AwTOBgHAGAa0JwmNKQRHOQgoTQ4pVQU6bwt7ewaSigWUlwaJpwV0twZwyAd+2AiC4wZ6CA/RDQ/GIRe4LhmSMxRQQhc1WB09YhdQeRmHhBSakxaYoRWPsBR/wBV/0hWN4ReP6heCDiHTFiXKKSy3NS2SOSZURiVAWyhRZyRnfCmTiSeelyqVpimNtyeJxyaQ2CSf5yee6ieDCzSyFDmrJj+ZND6DPzlpTDZlXjZ1azWDfDqUiTqWmT2SqD2PuDiNyDeS2Tea5Tqa7DqOAEluCk1qG1BeLVFpRE6MVkyjZUusck6me06PiFGImVGQqVCSuk2QyEyK2U+D5FCM8VOoAGBQB2RPFWZFKGVdRWSdV2C9Y13BcGG2eGGVhWWMl2WWp2SXt2KMxmGB1WR44GKH8We8AHlXC39YGIBNKH1gRHuZUnSzXG64a3K4d3WnhXiklXmppHqgtHmLxHl+03l73XWQ8HvMAIZuCpFzGJJtJ494QZGcT4utWYawa4y3dIurg4+plJGspJGns4yewoma0Yic3IWn8ZPICaKwD6OvHaOsKqGnOZ+hSZ6hWqCqZqGncaOagqiZi6OVnJ+muqDNyZre1pfe7KTW5Z2hB7HKELLJHLHFK7G6OrKoSbSkWbWqZremcryZgr+VjbySorqqv7raz7Xk2bLP67u557SHCcTNEMbJHsfALci2PcetTMisXMm2aMuvbsqXfMyPiciPncibt8mxwsWYyMZZ1MZJ7s1wC9bDE9nAItu5Mdu0QNuxUNu0Xtu7aty6d96vgt+qkd6qpd6pttyhwNl7yds709kt8eBcDOevFemvJOuwNOuyQ+q0Uui4YOm9bOjEfOzTierWne/YsPPKvO6lyOyI2O105/Bj7+tM";
    const RST_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAUDBAQEAwUEBAQFBQUGBwwIBwcHBw8LCwkMEQ8SEhEPERETFhwXExQaFRERGCEYGh0dHx8fExciJCIeJBweHx7/2wBDAQUFBQcGBw4ICA4eFBEUHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh4eHh7/wAARCAANABEDASIAAhEBAxEB/8QAHwAAAQUBAQEBAQEAAAAAAAAAAAECAwQFBgcICQoL/8QAtRAAAgEDAwIEAwUFBAQAAAF9AQIDAAQRBRIhMUEGE1FhByJxFDKBkaEII0KxwRVS0fAkM2JyggkKFhcYGRolJicoKSo0NTY3ODk6Q0RFRkdISUpTVFVWV1hZWmNkZWZnaGlqc3R1dnd4eXqDhIWGh4iJipKTlJWWl5iZmqKjpKWmp6ipqrKztLW2t7i5usLDxMXGx8jJytLT1NXW19jZ2uHi4+Tl5ufo6erx8vP09fb3+Pn6/8QAHwEAAwEBAQEBAQEBAQAAAAAAAAECAwQFBgcICQoL/8QAtREAAgECBAQDBAcFBAQAAQJ3AAECAxEEBSExBhJBUQdhcRMiMoEIFEKRobHBCSMzUvAVYnLRChYkNOEl8RcYGRomJygpKjU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6goOEhYaHiImKkpOUlZaXmJmaoqOkpaanqKmqsrO0tba3uLm6wsPExcbHyMnK0tPU1dbX2Nna4uPk5ebn6Onq8vP09fb3+Pn6/90ABAAB/9oADAMBAAIRAxEAPwDyXRvBP2rYzQbNvtnOa7zRvBONjGD9K9U0XQLE7WK/pXc6Z4etoY18twGY9dgOMV6eaZ7OEKleTcnvKSSu/wCX3W0vJapdWeLwRxzUvBH/0Jv+Fft/zz/8dor3n+xrL/nnRXy//ESMr/59v/wKX/yJ+of644juf//Z";
    const RST_REF: &str = "AwTOBgHAGAa0JwmNKQRHOQgoTQ4pVQU6bwt7ewaSigWUlwaJpwV0twZwyAd+2AiC4wZ6CA/RDQ/GIRe4LhmSMxRQQhc1WB09YhdQeRmHhBSakxaYoRWPsBR/wBV/0hWN4ReP6heCDiHTFiXKKSy3NS2SOSZURiVAWyhRZyRnfCmTiSeelyqVpimNtyeJxyaQ2CSf5yee6ieDCzSyFDmrJj+ZND6DPzlpTDZlXjZ1azWDfDqUiTqWmT2SqD2PuDiNyDeS2Tea5Tqa7DqOAEluCk1qG1BeLVFpRE6MVkyjZUusck6me06PiFGImVGQqVCSuk2QyEyK2U+D5FCM8VOoAGBQB2RPFWZFKGVdRWSdV2C9Y13BcGG2eGGVhWWMl2WWp2SXt2KMxmGB1WR44GKH8We8AHlXC39YGIBNKH1gRHuZUnSzXG64a3K4d3WnhXiklXmppHqgtHmLxHl+03l73XWQ8HvMAIZuCpFzGJJtJ494QZGcT4utWYawa4y3dIurg4+plJGspJGns4yewoma0Yic3IWn8ZPICaKwD6OvHaOsKqGnOZ+hSZ6hWqCqZqGncaOagqiZi6OVnJ+muqDNyZre1pfe7KTW5Z2hB7HKELLJHLHFK7G6OrKoSbSkWbWqZremcryZgr+VjbySorqqv7raz7Xk2bLP67u557SHCcTNEMbJHsfALci2PcetTMisXMm2aMuvbsqXfMyPiciPncibt8mxwsWYyMZZ1MZJ7s1wC9bDE9nAItu5Mdu0QNuxUNu0Xtu7aty6d96vgt+qkd6qpd6pttyhwNl7yds709kt8eBcDOevFemvJOuwNOuyQ+q0Uui4YOm9bOjEfOzTierWne/YsPPKvO6lyOyI2O105/Bj7+tM";
    const PROG_RST_JPG: &str = "/9j/4AAQSkZJRgABAQAAAQABAAD/2wBDAAYEBQYFBAYGBQYHBwYIChAKCgkJChQODwwQFxQYGBcUFhYaHSUfGhsjHBYWICwgIyYnKSopGR8tMC0oMCUoKSj/2wBDAQcHBwoIChMKChMoGhYaKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCgoKCj/wgARCAANABEDAREAAhEBAxEB/8QAFwAAAwEAAAAAAAAAAAAAAAAAAgUGA//EABgBAAMBAQAAAAAAAAAAAAAAAAMEBgUH/90ABAAC/9oADAMBAAIQAxAAAAGZ0l3IKL//0CbrGgOTf//Rrl1d57X/AP/EABsQAAIDAAMAAAAAAAAAAAAAAAADAQIEEhMU/9oACAEBAAEFAl5eQvKf/9DxCk1P/9GiYg6qn//EABsRAAIDAAMAAAAAAAAAAAAAAAAEAQIDEhMU/9oACAEDAQE/AVW+Iq2f/9D2iu1j/9FTeZO2x//EAB8RAAEDBAMBAAAAAAAAAAAAAAEAAyECBBRRERMjQf/aAAgBAgEBPwF24y5McJ24+lf/0Os7TjxMr//Ru63WKfMyVnnS/8QAFxAAAwEAAAAAAAAAAAAAAAAAABAxIf/aAAgBAQAGPwKEP//QX//Rxf/EABoQAAEFAQAAAAAAAAAAAAAAAAABESExYXH/2gAIAQEAAT8hjUYrH//Q4IB//9FOR0rhgf/aAAwDAQACAAMAAAAQ2//Q3//Rj//EABoRAAICAwAAAAAAAAAAAAAAAAAhARExUWH/2gAIAQMBAT8QQZgZ/9CmxKD/0ZKLOh//xAAeEQACAgICAwAAAAAAAAAAAAABEQAhQVHh8DGRof/aAAgBAgEBPxCoP6N+tRSHP//Q7xzLWJ//0fCXKmgNA1bzjDsdR4n/xAAcEAACAgIDAAAAAAAAAAAAAAAAAREhEKExQfH/2gAIAQEAAT8QvHuHOZ//0JeRuTWj/9GFhdlow//Z";
    const PROG_RST_REF: &str = "AADWDgTHIwauLgCkNgkqQwAwWwAsbgMtegCghwCdmQCTpgJ/sANuvwRr0wJ34gGF7gB3ABHHDBLMIhHCMAy0Nxo4RhU1XRRBcRNReRKiiBCjmRCbpxGMsRR/wBN81BOK4w+V7xJ5AS+4ESvKJCbQMSW5OC9MRSxBWChQaSNseSqfhymjmSegpymXsiqOwiqO1SmZ5Cen7il5Az62ETvBIzq+LzqkOUFlRkNOWEBOZz5ceD+Qhj2WmD2cpz2Zsz6Pwj6R1jya5Dqk7kBxAFQ6CVRAHFJSLVFnO02VTE2pX0y1bUu5dlB/hU+JmU6Tp06Ss0+Lwk+G1E6J406S80rLAGJHCWJCG2RJLWhUO1+rTGSuXWanamiad2SAhmONmGKWp2GVs2OKwWR/1GR94mOA8mPPBX1NEHpUH3lgLn9ePHW8SXyrVnyjYXmfdnuRh3mdmXepqXilsnqTwXuD0nx74Xt57nrdBY1ND4ZmHoN/L45wPYfGTJOnWZGqYYuzeYqkh4mwm4e6qYi1tYuhwI2M0o1+34x67o3qAKHMDqHDIaCzMKCkO6CaR6GYV6GgZaKnfaGVh56mlZuzo6SUsJ3Uwp7o2Jv/56TZ8p55AbPREbHJJLC9M7GwPrKnSrKnXLOtabO0fbCnh7GdmLh5qcFtuq/0zLjT3av/6Knw8LJ3AMbJDsbGIca/McW1PcayScexXMe3ase9ese3hcuMlMajptGCt8PdxLf90NkO1tIA78tzANy4C9u3Hty4Ldy1OtyzSN2zW923ad26d+Kcgty2luKXpdjJsM/kvO0Yydwo09kD8Nx7AO6nDe6qIO6wLu6yO++ySu6xXu6xbO6yde/Ahuvjne7orej2tvl1w/B51+t85+WS8vAp";
    const YCCK_JPG: &str = "/9j/7gAOQWRvYmUAZAAAAAAC/9sAQwADAgIDAgIDAwMDBAMDBAUIBQUEBAUKBwcGCAwKDAwLCgsLDQ4SEA0OEQ4LCxAWEBETFBUVFQwPFxgWFBgSFBUU/9sAQwEDBAQFBAUJBQUJFA0LDRQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQUFBQU/8AAFAgADQARBAERAAIRAQMRAQQRAP/EABgAAQADAQAAAAAAAAAAAAAAAAYDBwgF/8QALxAAAAQEBAMGBwAAAAAAAAAAAQIDBAAFERIGBxMUITFBCBZRU2GhGCIycaLR8P/EABgBAAMBAQAAAAAAAAAAAAAAAAUGCAcJ/8QALhEAAQIEAwUHBQAAAAAAAAAAAQIRAAMEBgUSUQcTFRYhIiUxU2Gh4UFxgaLi/9oADgQBAAIRAxEEAAA/ADWYnabnuY0zFxuzYVSlFfkBTcg81PH6LLdP1rf0pxnqgtTkxZkyFb7et1bK2X8qd83ozQ57U9klJWrTnOYozMW1Z+jnQQgxRL3ufr9nMXzQcKjIr9NO/d7nWpXjRO23RDxrd0pxL4e7SrqZPFBcKC3FUbgKJ7vfhDjblr5AuTIOjlvv6xE9wWOZE5S1I8YuvJlFwWakWcICgKxrgLWvvCr4iS+b+cGuIyfJ9/iErk46e0agjPOOmhpgY+4WOqYOQm6Qcw7ApVODJQrxbq3zHcy56eUoK7MBHeUEqfHA7hQ6pg5CYocIqhNYsgM5WakAoqiFQ+1f3Gk2rR4TjtX3lTFcuSD2AspCivoCSkBTJyksCHJDlgQqQbswiUkKKCxP1aOvhzLthhJFRaXiUirgxamMmA2gWvIPW7+6T985n5sU7yNI839f6jCeG0+kJI//2Q==";
    const YCCK_REF: &str = "AALFDgK9HQC7KQGyOgAnSQEuWQA5agA+dwGdgwKYlAKWowCVsgFyvwNy0gJ74gCH8AB5ARHGEw/DJxK+NRa5PREySRM5WhZBZRRKeBOehRWWlhSVpRCUtRN0whZ80hWK3xKZ7RZ3AijGCiW5Fim2KS20PSg7SChFXypYbCZYfiijiCmblyqSpCeTsip7vSmH0CeV3yWg8Ch3AT7HED29HD++Kz28OzpISztRWjxfYjhgeDebgjiWkzqUozqdsj2Owjyf1T+o4z6u8Dt+AE42D1A8HlRHLUxONlapTVCrXFGqb1Soe1WDhlWFlVWLpVGXtVCDwU2Iz02D3k9+7lDAAGQ+EmJII2NaM2RfOWe3SWesVGWpY2WfdmCDgmKNlWSap2KotGSQwmKP02SH4GiB8GbSAHtRDnhOG3ljKHZoN3u0S3usW3arbXOde3iWhXqglnqqpXivsnuNvniF0Xh/3nl98HfgAIxjEoplI5FyK4t0RYm1SIeqWI6qaYyieoifhIurlY22p4u2tJCLwoyB042B4Y+G743qAKLHCqPAHKC+L6CxPaCYS5+UWp6fZqGjdZ6dhp2em6GWpJ+Ntp/QuqHWy6ba2qPu76F7BbPHELTEIbPBMLS0PbWeTbOgXLOwarW1erifiLSYl7SbnK+Hu7vsw7Lq1q3y6Kz28LJ5BsXIEsW/IMW8LsWyOcaiR8anWca6ZsbBesKXi8mjj76XosiTtsLvysDj0NEA5M8D8Mp2ANvMDdzFHtvIK9zFNt+0R926WtvLadzNe9mlidyXnOSspd16vdvyv+AI09sL3tQj8Nt5APCfCvCdHfCtK/CzOfCnSu+oXu+tbe+nde/mhO7yk+7krfP+re2OwO6D0Od85vB08PAp";
    const ADOBE_CMYK_JPG: &str = "/9j/7gAOQWRvYmUAZAAAAAAA/9sAQwADAgIDAgIDAwMDBAMDBAUIBQUEBAUKBwcGCAwKDAwLCgsLDQ4SEA0OEQ4LCxAWEBETFBUVFQwPFxgWFBgSFBUU/8AAFAgADQARBEMRAE0RAFkRAEsRAP/EAB8AAAEFAQEBAQEBAAAAAAAAAAABAgMEBQYHCAkKC//EALUQAAIBAwMCBAMFBQQEAAABfQECAwAEEQUSITFBBhNRYQcicRQygZGhCCNCscEVUtHwJDNicoIJChYXGBkaJSYnKCkqNDU2Nzg5OkNERUZHSElKU1RVVldYWVpjZGVmZ2hpanN0dXZ3eHl6g4SFhoeIiYqSk5SVlpeYmZqio6Slpqeoqaqys7S1tre4ubrCw8TFxsfIycrS09TV1tfY2drh4uPk5ebn6Onq8fLz9PX29/j5+v/aAA4EQwBNAFkASwAAPwD42/Z2/wCXX8K+ZP8Ahkn/AKcv/Hal122/4at+x6nqWn/8It/YO/y4vM+2ef5+3PO2Pbt8kdjnd2xz+qdfqB+zt/y6/hR/wyT/ANOX/jtdVrtt9k+x6nqWn792/wAuLzMf3c87fp2or60o/wCGSf8Apy/8dru/+GRtT/6DP/kl/wDbKK/Av9nb/l1/Cv2D/wCFJaD/AHf/ABwVsXd/a6x9n1O5st/l7tsXmeuM849vSiv1A/Z2/wCXX8KP+FJaD/d/8cFVfjVpHiz4HeDY/wDhCvFVvpeu+IZlYaxNpKXLWUVuQzpHFI5RmkMqjc4IVVcBdzKyFfWlH/CktB/u/wDjgr4M/wCGiv8AqX//ACd/+10V/9k=";
    const ADOBE_CMYK_REF: &str = "AADHDwDDHwC9LQC5PAAlSwAtWgA2aQA+eACfhwCalwCTpQCUtABqwwB20gB+4QCF8AB3ABPLDxPFHxO9LRO7PBMuSxM5WhNFaRNNeBOkhxOelxOVpROUtBN0wxOB0hOM4ROT8BN4ACnFDym/Hym9LSm6PCk/SylGWilSaSlWeCmbhymXlymSpSmUtCmFwymQ0imZ4Smg8Cl5ADzPDzzFHzy7LTy9PDxHSzxXWjxgaTxkeDyjhzydlzyWpTyVtDyPwzyc0jyo4Tyv8Dx3AFAvD1A7H1BHLVBOPFC2S1CuWlCoaVCmeFB7h1CCl1CMpVCWtFCNw1CJ0lCA4VB68FDGAGNDD2NMH2NRLWNdPGOyS2O0WmOqaWOpeGONh2OUl2ObpWOitGOMw2OJ0mOC4WN/8GPPAHhND3hXH3hhLXhsPHizS3iwWnimaXijeHiUh3iel3ippXiytHiMw3iH0nh/4Xh88HjfAIxcD4xlH4xtLYx4PIyxS4yxWoypaYyneIykh4ytl4y2pYy9tIyMw4yH0oyB4Yx/8IzrAJ/JD5/BH5++LZ+5PJ+NS5+UWp+gaZ+keJ+fh5+el5+ZpZ+MtJ/Tw5/k0p/j4Z/x8J94ALXJD7XCH7W8LbW4PLWVS7WfWrWsabWzeLWkh7WQl7WZpbWXtLXcw7Xp0rXw4bX98LV4AMfGD8fDH8e+Lce9PMeoS8exWse6acfCeMehh8eil8eRpceRtMftw8f50scA4ccP8Md4AN3ID93FH927Ld25PN2wS927Wt3Fad3PeN2fh92dl92Tpd2RtN3+w90I0t0N4d0O8N14APCbD/ClH/CuLfC4PPC2S/CyWvCoafClePDeh/Dwl/D6pfD9tPCNw/CC0vCC4fCC8PAs";
    const PIL_RGBA_PNG: &str = "iVBORw0KGgoAAAANSUhEUgAAABEAAAANCAYAAABPeYUaAAABcElEQVR4nI3PsYrjMBSFYQ2z4if6EcLYxggjT2EEbtKkSZNmmm222fd/mi2SHZYhM2xxkK4EH/e8hHAL/SXk/hpyjyF3Qu6nkLsh9xxyLyH3IeQ+htznkPsScq8h9zXk3kLubyH/sAV8ifgaMUYk4imiEXPEEnGIOEacIy4Ra8Q1YrvnHyRhTEjCU0IT5oQl4ZBwTDgnXBLWhGvClvAtfUYKUvBU0IK5YCk4FBwLzgWXgrXQ14LtnifIhKcJneh5wjLhMOE44TzhMmGbcP15P9v0FVLRirliqThUHC84V2wVa8X1cW/1O2TDvGE5cNhw3LBtuGxYN1wfc9u+Rrob5h3LjsOObcd5x2Wn1x3Xx1v7/d0mxx1pBw4HjgfOBy4H1ndcj/tfO75A2t86+6POGcczzmdcbljPuJ6xnbGd81Okny5PkAvOV/pywXrB9YLtgm/f1vmMXHG+4nLFesX1iu1Xtl3/F7l9bHKv847t9pE/Lk80/YcqKJIAAAAASUVORK5CYII=";
    const ADAM7_RGBA64_PNG: &str = "iVBORw0KGgoAAAANSUhEUgAAABEAAAANEAYAAAFo7mnPAAAC9klEQVQ4y43TIW/bQAAF4PPqKE3TO8eyfbYv58ZSGunAVbImS7VOBw4NGB2shgICAqZqwCCwKh60hvNTBvcDBgcGA/YDBgfeCjqt29CnJ9kvz2cnIIQQawlRyjlC9nulPn0iZL8P7+5OJ0K6TinnnOs6pU4n57ouGMfFwtq2VerhgZD9nnz//uPH16/v3qXp4SDlly+B1sNgrZTjuFh437bj2DTQe/j+vfdt++rpN+7uTqfjEToHv32DDw9dF/R9GForxDjWNSFtO47Owe2WkLYNtR4GpaTUuq69l3IcnfNeSq23W++lfHbB4SCl1s59/iyl1sNwPD67YBieX7DdFoWUAefGWMtY34dhmgrR95eXME2hlPD6GmoN2xZam6ZChFoPAyFSah2GSgmh9eWltUJonabWogj5+hpqDdtWayFwvC8UeY9Fu50QWkt5POIGZK21xqKiEEJra50TIthsgsBaSvv+/JwQIfp+sYBFAesaKgWbBnYdIUKEnBtzccEY5+fnacoY54sFLApY11Ap2DSw69KUsWcFV1coUAoFsK6hUrBplGKs741R6oWC169RYC0KoFL394w9vU3Ou87avxT0fVF4jwJoDGwa2HXe/7HAmKcFb96g4O1bLNjtGOv7pnl8RMFu949H+L3gcMACaMzHj4wF83lVWTudbjZBMJlQutmcncHJBE6ncDaD8zmkFEYRjGOYJDDLYJ7DsoTLJawquFpNJpSGnBtDCGOcB8HFBaWcn51FEaWcTyZwOoWzGZzPIaUwimAcwySBWQbzHJZlFGEIclVBY6LohSFpiiFliSFwNoPzeVniRJCjCMYxTBKYZTDPoTFwufzwAUOQV6uy/MeQqysMWa8xZL3Gq0GmFEaR9xiCnCTQGJjnuK8skZdLWFVwtVqv/3OIUhhyc4MTsRZDkI2BcQyTBGYZzHNYlo+PGIJcVXC1urn59bX/z5DNZja7vcUQSCmMIhjHMElglt3f42NFLku4XMKqur3Fv+Z4pPQncPz+DI5vcb8AAAAASUVORK5CYII=";
}
