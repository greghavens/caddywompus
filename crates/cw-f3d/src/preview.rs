//! Preview thumbnails: the stored `Previews/small.png` of a sub-asset, the rule that picks the
//! document thumbnail from the archive's member names, and PNG structure (chunk layout, the
//! `IDAT` split, encoding and decoding of 8-bit images).
//!
//! The pixels of a saved preview are a render of the design and are not a byte-parity target;
//! the parity requirement is structural: member name, 256 x 256 8-bit RGBA, non-interlaced,
//! chunks `IHDR`, the constant-payload `eXIf` and `oFFs` chunks Fusion writes, `IDAT` x n
//! (every one but the last exactly [`IDAT_CHUNK_SIZE`] bytes), `IEND`.

use cw_zip::{Deflater, Inflater};

use crate::error::{F3dError, Result};

/// Folder of the preview images in a sub-asset.
pub const PREVIEWS_FOLDER: &str = "Previews";
/// File name of the small preview.
pub const SMALL_PREVIEW: &str = "small.png";
/// File name of the big preview (1024 x 1024 in every 2707 document; not checked by
/// [`F3dDocument::check`](crate::F3dDocument::check), which verifies only the small preview).
pub const BIG_PREVIEW: &str = "big.png";
/// Width and height of the stored small preview.
pub const PREVIEW_SIZE: u32 = 256;
/// Width and height of the stored big preview (every 2707 document).
pub const BIG_PREVIEW_SIZE: u32 = 1024;
/// Data bytes per `IDAT` chunk (all but the last chunk have exactly this many).
pub const IDAT_CHUNK_SIZE: usize = 8192;
/// The `eXIf` chunk payload every preview of the 2707 corpus carries: a big-endian TIFF
/// header (`MM`, magic 42) pointing at an eight-byte offset whose directory is empty
/// (0 entries, no next directory). Identical in all 444 previews surveyed.
pub const PREVIEW_EXIF: [u8; 14] = [
    0x4D, 0x4D, 0x00, 0x2A, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
/// The `oFFs` chunk payload every preview of the 2707 corpus carries: zero x and y offsets
/// and unit specifier 0 (nine bytes). Identical in all 444 previews surveyed.
pub const PREVIEW_OFFSETS: [u8; 9] = [0; 9];
/// The PNG signature.
pub const PNG_SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1A, b'\n'];

const PNG: &str = "PNG";

/// The largest width or height a PNG image can have.
pub const PNG_MAX_DIMENSION: u32 = (1 << 31) - 1;

/// Which preview image to look for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PreviewSize {
    /// `small.png`.
    Small,
    /// `big.png`.
    Big,
}

impl PreviewSize {
    /// The size a thumbnail request of `width` pixels asks for: [`Self::Small`] up to
    /// [`PREVIEW_SIZE`] pixels, [`Self::Big`] above.
    #[must_use]
    pub const fn for_width(width: u32) -> Self {
        if width <= PREVIEW_SIZE {
            Self::Small
        } else {
            Self::Big
        }
    }
}

/// The two pattern sets that find a document's thumbnail by member name. Each set holds two
/// patterns (exact strings in [`preview_patterns`]): one naming the `Fusion` sub-asset folder,
/// one naming the `Active` one, tried in that order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PreviewPatterns {
    /// The desktop shell's set: a `*`-wildcard pattern around each folder word (`Fusion` /
    /// `Active`), with the file name appended.
    Shell,
    /// The in-application set: the same wildcard patterns, but each folder word is wrapped in
    /// a bracketed character class, so the pattern matches one character of the set, not the
    /// word. The application itself reads the design sub-asset's preview by exact name
    /// ([`crate::F3dDocument::preview`]); this set is kept for callers that match by pattern.
    InApp,
}

/// The two patterns, in selection precedence, for `set` and `size`.
#[must_use]
pub const fn preview_patterns(set: PreviewPatterns, size: PreviewSize) -> [&'static str; 2] {
    match (set, size) {
        (PreviewPatterns::Shell, PreviewSize::Small) => {
            ["*Fusion*Previews*small.png", "*Active*Previews*small.png"]
        }
        (PreviewPatterns::Shell, PreviewSize::Big) => {
            ["*Fusion*Previews*big.png", "*Active*Previews*big.png"]
        }
        (PreviewPatterns::InApp, PreviewSize::Small) => [
            "*[Fusion]*Previews*small.png",
            "*[Active]*Previews*small.png",
        ],
        (PreviewPatterns::InApp, PreviewSize::Big) => {
            ["*[Fusion]*Previews*big.png", "*[Active]*Previews*big.png"]
        }
    }
}

/// Whether member-name matching ignores letter case.
///
/// Both pattern sets match ignoring letter case: the member name and the pattern, including
/// the characters of bracketed classes, are compared case-insensitively.
#[must_use]
pub const fn preview_match_ignores_case() -> bool {
    true
}

/// Pick the thumbnail member among `names` (archive member names in archive order): the first
/// name that matches the first pattern of the set, otherwise the first that matches the second,
/// otherwise none. Returns the position in `names`.
#[must_use]
pub fn select_preview<'n>(
    names: impl IntoIterator<Item = &'n str> + Clone,
    set: PreviewPatterns,
    size: PreviewSize,
) -> Option<usize> {
    let ignore_case = preview_match_ignores_case();
    preview_patterns(set, size).into_iter().find_map(|pattern| {
        let pattern = Pattern::new(pattern).expect("built-in patterns are well formed");
        names
            .clone()
            .into_iter()
            .position(|name| pattern.matches(name, ignore_case))
    })
}

#[derive(Clone, Debug, PartialEq, Eq)]
enum Piece {
    Star,
    One,
    Literal(char),
    Class {
        negated: bool,
        ranges: Vec<(char, char)>,
    },
}

/// A full-path wildcard pattern: `*` matches any run of characters (`/` included), `?` one
/// character, `[...]` one character of a set (`a-b` ranges, `!` or `^` first to negate, `\` to
/// escape), and `\` outside a set escapes the next character.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Pattern {
    pieces: Vec<Piece>,
}

impl Pattern {
    /// Compile `pattern`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] for an unterminated set or a trailing escape.
    pub fn new(pattern: &str) -> Result<Self> {
        let bad = |detail: &str| {
            Err(F3dError::invalid(
                "wildcard pattern",
                None,
                format!("{pattern:?}: {detail}"),
            ))
        };
        let mut pieces = Vec::new();
        let mut chars = pattern.chars().peekable();
        while let Some(c) = chars.next() {
            match c {
                '*' => {
                    if pieces.last() != Some(&Piece::Star) {
                        pieces.push(Piece::Star);
                    }
                }
                '?' => pieces.push(Piece::One),
                '\\' => match chars.next() {
                    Some(c) => pieces.push(Piece::Literal(c)),
                    None => return bad("trailing escape"),
                },
                '[' => {
                    let negated = matches!(chars.peek(), Some('!' | '^'));
                    if negated {
                        chars.next();
                    }
                    let mut ranges = Vec::new();
                    let mut closed = false;
                    while let Some(c) = chars.next() {
                        let lo = match c {
                            ']' if !ranges.is_empty() => {
                                closed = true;
                                break;
                            }
                            '\\' => match chars.next() {
                                Some(c) => c,
                                None => return bad("trailing escape"),
                            },
                            c => c,
                        };
                        let mut hi = lo;
                        if chars.peek() == Some(&'-') {
                            let mut look = chars.clone();
                            look.next();
                            match look.peek() {
                                Some(']') | None => {}
                                Some(_) => {
                                    chars.next();
                                    hi = match chars.next() {
                                        Some('\\') => match chars.next() {
                                            Some(c) => c,
                                            None => return bad("trailing escape"),
                                        },
                                        Some(c) => c,
                                        None => return bad("unterminated set"),
                                    };
                                }
                            }
                        }
                        ranges.push((lo.min(hi), lo.max(hi)));
                    }
                    if !closed {
                        return bad("unterminated set");
                    }
                    pieces.push(Piece::Class { negated, ranges });
                }
                c => pieces.push(Piece::Literal(c)),
            }
        }
        Ok(Self { pieces })
    }

    /// Whether the whole of `text` matches.
    #[must_use]
    pub fn matches(&self, text: &str, ignore_case: bool) -> bool {
        let text: Vec<char> = text.chars().collect();
        let fold = |c: char| {
            if ignore_case {
                c.to_ascii_lowercase()
            } else {
                c
            }
        };
        let one = |piece: &Piece, c: char| match piece {
            Piece::One => true,
            Piece::Literal(l) => fold(*l) == fold(c),
            Piece::Class { negated, ranges } => {
                let hit = ranges.iter().any(|&(lo, hi)| {
                    (lo..=hi).contains(&c)
                        || (ignore_case
                            && ((lo..=hi).contains(&c.to_ascii_lowercase())
                                || (lo..=hi).contains(&c.to_ascii_uppercase())))
                });
                hit != *negated
            }
            Piece::Star => false,
        };
        // Classic backtracking over the last star.
        let (mut p, mut t) = (0, 0);
        let mut star: Option<(usize, usize)> = None;
        while t < text.len() {
            match self.pieces.get(p) {
                Some(Piece::Star) => {
                    star = Some((p, t));
                    p += 1;
                }
                Some(piece) if one(piece, text[t]) => {
                    p += 1;
                    t += 1;
                }
                _ => match star {
                    Some((sp, st)) => {
                        p = sp + 1;
                        t = st + 1;
                        star = Some((sp, st + 1));
                    }
                    None => return false,
                },
            }
        }
        self.pieces[p..].iter().all(|piece| *piece == Piece::Star)
    }
}

/// One chunk of a PNG stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PngChunk<'p> {
    /// Byte offset of the chunk (its length field) in the stream.
    pub offset: usize,
    /// Chunk type.
    pub kind: [u8; 4],
    /// Chunk data.
    pub data: &'p [u8],
    /// Stored CRC.
    pub crc: u32,
}

impl PngChunk<'_> {
    /// Whether the stored CRC matches the type and data.
    #[must_use]
    pub fn crc_ok(&self) -> bool {
        chunk_crc(self.kind, self.data) == self.crc
    }
}

fn chunk_crc(kind: [u8; 4], data: &[u8]) -> u32 {
    let mut h = crc32fast::Hasher::new();
    h.update(&kind);
    h.update(data);
    h.finalize()
}

/// The `IHDR` fields.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct ImageHeader {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// Bits per sample.
    pub bit_depth: u8,
    /// Colour type (6 = RGBA).
    pub color_type: u8,
    /// Compression method (0).
    pub compression: u8,
    /// Filter method (0).
    pub filter: u8,
    /// Interlace method (0 = none).
    pub interlace: u8,
}

impl ImageHeader {
    /// An 8-bit RGBA, non-interlaced header.
    #[must_use]
    pub const fn rgba8(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            bit_depth: 8,
            color_type: 6,
            compression: 0,
            filter: 0,
            interlace: 0,
        }
    }

    fn to_bytes(self) -> [u8; 13] {
        let mut b = [0; 13];
        b[..4].copy_from_slice(&self.width.to_be_bytes());
        b[4..8].copy_from_slice(&self.height.to_be_bytes());
        b[8..].copy_from_slice(&[
            self.bit_depth,
            self.color_type,
            self.compression,
            self.filter,
            self.interlace,
        ]);
        b
    }
}

/// A PNG stream split into chunks (zero-copy).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Png<'p> {
    chunks: Vec<PngChunk<'p>>,
    header: ImageHeader,
}

impl<'p> Png<'p> {
    /// Split `data` into chunks and decode `IHDR`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] for a missing signature, a bad CRC, a first chunk other than a
    /// 13-byte `IHDR`, a missing `IEND` or data after it; [`F3dError::Truncated`] for a cut
    /// chunk.
    pub fn parse(data: &'p [u8]) -> Result<Self> {
        if !data.starts_with(&PNG_SIGNATURE) {
            return Err(F3dError::invalid(PNG, Some(0), "no PNG signature"));
        }
        let mut chunks = Vec::new();
        let mut p = PNG_SIGNATURE.len();
        loop {
            if p + 12 > data.len() {
                return Err(F3dError::Truncated {
                    what: PNG,
                    offset: p,
                });
            }
            let len = u32::from_be_bytes(data[p..p + 4].try_into().expect("4 bytes")) as usize;
            let kind: [u8; 4] = data[p + 4..p + 8].try_into().expect("4 bytes");
            let end = (p + 8)
                .checked_add(len)
                .filter(|&e| {
                    e.checked_add(4)
                        .is_some_and(|crc_end| crc_end <= data.len())
                })
                .ok_or(F3dError::Truncated {
                    what: PNG,
                    offset: p,
                })?;
            let chunk = PngChunk {
                offset: p,
                kind,
                data: &data[p + 8..end],
                crc: u32::from_be_bytes(data[end..end + 4].try_into().expect("4 bytes")),
            };
            if !chunk.crc_ok() {
                return Err(F3dError::invalid(PNG, Some(p), "chunk CRC mismatch"));
            }
            chunks.push(chunk);
            p = end + 4;
            if &kind == b"IEND" {
                break;
            }
        }
        if p != data.len() {
            return Err(F3dError::TrailingData {
                what: PNG,
                offset: p,
            });
        }
        let ihdr = chunks[0];
        if &ihdr.kind != b"IHDR" || ihdr.data.len() != 13 {
            return Err(F3dError::invalid(
                PNG,
                Some(ihdr.offset),
                "first chunk is not IHDR",
            ));
        }
        let d = ihdr.data;
        let header = ImageHeader {
            width: u32::from_be_bytes(d[..4].try_into().expect("4 bytes")),
            height: u32::from_be_bytes(d[4..8].try_into().expect("4 bytes")),
            bit_depth: d[8],
            color_type: d[9],
            compression: d[10],
            filter: d[11],
            interlace: d[12],
        };
        Ok(Self { chunks, header })
    }

    /// The decoded `IHDR`.
    #[must_use]
    pub const fn header(&self) -> ImageHeader {
        self.header
    }

    /// Every chunk, in stream order.
    #[must_use]
    pub fn chunks(&self) -> &[PngChunk<'p>] {
        &self.chunks
    }

    /// The data sizes of the `IDAT` chunks.
    #[must_use]
    pub fn idat_sizes(&self) -> Vec<usize> {
        self.chunks
            .iter()
            .filter(|c| &c.kind == b"IDAT")
            .map(|c| c.data.len())
            .collect()
    }

    /// The concatenated `IDAT` data (a zlib stream).
    #[must_use]
    pub fn image_data(&self) -> Vec<u8> {
        let mut out = Vec::new();
        for c in self.chunks.iter().filter(|c| &c.kind == b"IDAT") {
            out.extend_from_slice(c.data);
        }
        out
    }

    /// The ways this image departs from the layout of a stored preview: 256 x 256, 8-bit
    /// RGBA, non-interlaced; chunks `IHDR`, the `eXIf` and `oFFs` chunks Fusion writes with
    /// the constant payloads [`PREVIEW_EXIF`] and [`PREVIEW_OFFSETS`], at least one `IDAT`
    /// (every one but the last exactly [`IDAT_CHUNK_SIZE`] bytes), `IEND`. An image without
    /// the `eXIf` and `oFFs` chunks is accepted too; they carry no image data. Empty when it
    /// conforms.
    #[must_use]
    pub fn preview_layout_issues(&self) -> Vec<String> {
        let mut issues = Vec::new();
        let h = self.header;
        if h != ImageHeader::rgba8(PREVIEW_SIZE, PREVIEW_SIZE) {
            issues.push(format!(
                "header {h:?} is not 256 x 256 8-bit RGBA, non-interlaced"
            ));
        }
        let chunks = &self.chunks;
        let n = chunks.len();
        if n < 3 || chunks[0].kind != *b"IHDR" || chunks[n - 1].kind != *b"IEND" {
            issues.push("chunks are not IHDR, IDAT..., IEND".to_owned());
        } else {
            let mid = &chunks[1..n - 1];
            let (exif, offs, rest) = match mid {
                [e, o, rest @ ..] if e.kind == *b"eXIf" && o.kind == *b"oFFs" => {
                    (Some(e), Some(o), rest)
                }
                _ => (None, None, mid),
            };
            if exif.is_some() && rest.is_empty() {
                issues.push("no IDAT chunk follows the eXIf and oFFs chunks".to_owned());
            }
            if let Some(c) = exif.filter(|c| c.data != PREVIEW_EXIF) {
                issues.push(format!(
                    "eXIf chunk carries {:?}, not the constant preview payload",
                    c.data
                ));
            }
            if let Some(c) = offs.filter(|c| c.data != PREVIEW_OFFSETS) {
                issues.push(format!(
                    "oFFs chunk carries {:?}, not the constant preview payload",
                    c.data
                ));
            }
            if let Some(c) = rest.iter().find(|c| c.kind != *b"IDAT") {
                issues.push(format!(
                    "chunk {} between IHDR and IEND is not IDAT",
                    String::from_utf8_lossy(&c.kind[..])
                ));
            }
        }
        if self.chunks.last().is_some_and(|c| !c.data.is_empty()) {
            issues.push("IEND chunk carries data".to_owned());
        }
        let sizes = self.idat_sizes();
        if let Some((last, rest)) = sizes.split_last()
            && (rest.iter().any(|&s| s != IDAT_CHUNK_SIZE) || *last > IDAT_CHUNK_SIZE || *last == 0)
        {
            issues.push(format!(
                "IDAT split {sizes:?} is not by {IDAT_CHUNK_SIZE} bytes"
            ));
        }
        issues
    }

    /// The stream rewritten in the stored preview layout: the same `IHDR`, the chunks in
    /// stream order that are not `IDAT` (the `eXIf` and `oFFs` of a stored preview, or any
    /// others), the image data in `IDAT` chunks of [`IDAT_CHUNK_SIZE`] bytes, and `IEND`.
    /// For a stored preview this reproduces the input.
    #[must_use]
    pub fn to_preview_layout(&self) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&PNG_SIGNATURE);
        let mut idat = false;
        for c in &self.chunks {
            if c.kind == *b"IDAT" {
                if idat {
                    continue;
                }
                idat = true;
                let z = self.image_data();
                let mut parts = z.chunks(IDAT_CHUNK_SIZE);
                match parts.next() {
                    Some(first) => {
                        put_chunk(&mut out, b"IDAT", first);
                        for part in parts {
                            put_chunk(&mut out, b"IDAT", part);
                        }
                    }
                    // An empty image still carries one (empty) IDAT chunk, as write_png
                    // writes it.
                    None => put_chunk(&mut out, b"IDAT", &[]),
                }
            } else {
                put_chunk(&mut out, &c.kind, c.data);
            }
        }
        out
    }

    /// The pixels as 8-bit RGBA rows, for 8-bit RGB or RGBA non-interlaced images (the format
    /// of every stored preview, which [`encode_rgba8`] writes).
    ///
    /// This is a helper for re-encoding and comparing stored previews, not part of reading a
    /// document: previews are kept as opaque bytes, and no load, check of readability or save
    /// decodes them.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] for other image formats or malformed image data.
    pub fn decode_rgba8(&self) -> Result<Vec<u8>> {
        let h = self.header;
        let channels = match (h.bit_depth, h.color_type, h.interlace) {
            (8, 6, 0) => 4,
            (8, 2, 0) => 3,
            _ => return Err(F3dError::invalid(PNG, None, format!("cannot decode {h:?}"))),
        };
        let z = self.image_data();
        let too_big = || F3dError::invalid(PNG, None, format!("image size {h:?} is not possible"));
        if h.width == 0 || h.height == 0 {
            return Err(too_big());
        }
        let (w, rows) = (h.width as usize, h.height as usize);
        let stride = w.checked_mul(channels).ok_or_else(too_big)?;
        let raw_len = stride
            .checked_add(1)
            .and_then(|line| line.checked_mul(rows))
            .ok_or_else(too_big)?;
        let out_len = w
            .checked_mul(rows)
            .and_then(|n| n.checked_mul(4))
            .ok_or_else(too_big)?;
        // Deflate expands at most 1032-fold, so a larger image cannot come from this data;
        // checking first keeps a forged header from causing a huge allocation.
        if raw_len / MAX_DEFLATE_RATIO > z.len() {
            return Err(F3dError::invalid(
                PNG,
                None,
                format!("{} bytes of image data cannot hold {h:?}", z.len()),
            ));
        }
        let deflated = zlib_payload(&z)?;
        let mut raw = Vec::new();
        Inflater::new().inflate_into(deflated, raw_len, &mut raw)?;
        let stored = u32::from_be_bytes(z[z.len() - 4..].try_into().expect("4 bytes"));
        if adler32(&raw) != stored {
            return Err(F3dError::invalid(PNG, None, "image data checksum mismatch"));
        }
        let mut out = vec![0u8; out_len];
        let mut prev = vec![0u8; stride];
        let mut cur = vec![0u8; stride];
        for (y, line) in raw.chunks_exact(stride + 1).enumerate() {
            cur.copy_from_slice(&line[1..]);
            unfilter(line[0], &mut cur, &prev, channels)?;
            let row = &mut out[y * w * 4..(y + 1) * w * 4];
            for (px, o) in cur.chunks_exact(channels).zip(row.as_chunks_mut::<4>().0) {
                o[..channels].copy_from_slice(px);
                if channels == 3 {
                    o[3] = 255;
                }
            }
            std::mem::swap(&mut prev, &mut cur);
        }
        Ok(out)
    }
}

/// The largest factor by which deflate can expand data.
const MAX_DEFLATE_RATIO: usize = 1032;

/// The deflate data inside a zlib stream, after checking its two-byte header (deflate method,
/// header checksum, no preset dictionary). The four-byte checksum trailer is excluded.
fn zlib_payload(z: &[u8]) -> Result<&[u8]> {
    if z.len() < 6 {
        return Err(F3dError::invalid(PNG, None, "image data too short"));
    }
    let (cmf, flg) = (z[0], z[1]);
    if cmf & 0x0F != 8 || cmf >> 4 > 7 || (u16::from(cmf) << 8 | u16::from(flg)) % 31 != 0 {
        return Err(F3dError::invalid(
            PNG,
            None,
            "image data is not a zlib stream",
        ));
    }
    if flg & 0x20 != 0 {
        return Err(F3dError::invalid(
            PNG,
            None,
            "image data uses a preset dictionary",
        ));
    }
    Ok(&z[2..z.len() - 4])
}

fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let p = i16::from(a) + i16::from(b) - i16::from(c);
    let (pa, pb, pc) = (
        (p - i16::from(a)).abs(),
        (p - i16::from(b)).abs(),
        (p - i16::from(c)).abs(),
    );
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

fn unfilter(kind: u8, cur: &mut [u8], prev: &[u8], bpp: usize) -> Result<()> {
    for i in 0..cur.len() {
        let a = if i >= bpp { cur[i - bpp] } else { 0 };
        let b = prev[i];
        let c = if i >= bpp { prev[i - bpp] } else { 0 };
        let pred = match kind {
            0 => 0,
            1 => a,
            2 => b,
            3 => ((u16::from(a) + u16::from(b)) / 2) as u8,
            4 => paeth(a, b, c),
            _ => return Err(F3dError::invalid(PNG, None, format!("filter type {kind}"))),
        };
        cur[i] = cur[i].wrapping_add(pred);
    }
    Ok(())
}

fn put_chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    out.extend_from_slice(&chunk_crc(*kind, data).to_be_bytes());
}

/// A PNG stream in the stored preview layout: `IHDR` from `header`, the constant `eXIf` and
/// `oFFs` chunks every stored preview carries, `zlib_data` split into `IDAT` chunks of
/// [`IDAT_CHUNK_SIZE`] bytes (the last one shorter), then `IEND`.
#[must_use]
pub fn write_png(header: ImageHeader, zlib_data: &[u8]) -> Vec<u8> {
    let n = zlib_data.len().div_ceil(IDAT_CHUNK_SIZE).max(1);
    let mut out = Vec::with_capacity(
        8 + 25
            + 12
            + PREVIEW_EXIF.len()
            + 12
            + PREVIEW_OFFSETS.len()
            + zlib_data.len()
            + 12 * n
            + 12,
    );
    out.extend_from_slice(&PNG_SIGNATURE);
    put_chunk(&mut out, b"IHDR", &header.to_bytes());
    // The two chunks every stored preview carries between the header and the image data.
    put_chunk(&mut out, b"eXIf", &PREVIEW_EXIF);
    put_chunk(&mut out, b"oFFs", &PREVIEW_OFFSETS);
    if zlib_data.is_empty() {
        put_chunk(&mut out, b"IDAT", &[]);
    }
    for part in zlib_data.chunks(IDAT_CHUNK_SIZE) {
        put_chunk(&mut out, b"IDAT", part);
    }
    put_chunk(&mut out, b"IEND", &[]);
    out
}

/// The filter applied to a row by [`encode_rgba8`], given the row under each filter (None, Sub,
/// Up, Average, Paeth): the one with the smallest sum of absolute signed-byte values, the
/// earlier filter on a tie, as the application's preview encoder chooses.
#[must_use]
pub fn choose_filter(rows: [&[u8]; 5]) -> u8 {
    let cost = |r: &[u8]| -> u64 { r.iter().map(|&b| u64::from((b as i8).unsigned_abs())).sum() };
    (0..5u8)
        .min_by_key(|&k| cost(rows[usize::from(k)]))
        .unwrap_or(0)
}

/// Encode 8-bit RGBA pixels (`width * height * 4` bytes, rows top to bottom) as a PNG in the
/// stored preview layout, compressed with zlib level 6.
///
/// # Errors
///
/// [`F3dError::Invalid`] when the pixel buffer has the wrong size.
pub fn encode_rgba8(width: u32, height: u32, rgba: &[u8]) -> Result<Vec<u8>> {
    let bad = |detail: &str| Err(F3dError::invalid(PNG, None, detail.to_owned()));
    if width == 0 || height == 0 || width > PNG_MAX_DIMENSION || height > PNG_MAX_DIMENSION {
        return bad("image width and height must be 1 to 2^31 - 1");
    }
    let Some(stride) = (width as usize).checked_mul(4) else {
        return bad("image too large");
    };
    if Some(rgba.len()) != stride.checked_mul(height as usize) {
        return bad("pixel buffer size does not match");
    }
    let mut raw = Vec::with_capacity(rgba.len() + height as usize);
    let zero = vec![0u8; stride];
    let mut candidates = vec![vec![0u8; stride]; 5];
    for y in 0..height as usize {
        let cur = &rgba[y * stride..(y + 1) * stride];
        let prev = if y == 0 {
            &zero[..]
        } else {
            &rgba[(y - 1) * stride..y * stride]
        };
        for (k, cand) in candidates.iter_mut().enumerate() {
            for i in 0..stride {
                let a = if i >= 4 { cur[i - 4] } else { 0 };
                let b = prev[i];
                let c = if i >= 4 { prev[i - 4] } else { 0 };
                let pred = match k {
                    0 => 0,
                    1 => a,
                    2 => b,
                    3 => ((u16::from(a) + u16::from(b)) / 2) as u8,
                    _ => paeth(a, b, c),
                };
                cand[i] = cur[i].wrapping_sub(pred);
            }
        }
        let k = choose_filter([
            &candidates[0],
            &candidates[1],
            &candidates[2],
            &candidates[3],
            &candidates[4],
        ]);
        raw.push(k);
        raw.extend_from_slice(&candidates[usize::from(k)]);
    }
    let mut z = vec![0x78, 0x9C];
    Deflater::new().compress_into(&raw, &mut z)?;
    z.extend_from_slice(&adler32(&raw).to_be_bytes());
    Ok(write_png(ImageHeader::rgba8(width, height), &z))
}

fn adler32(data: &[u8]) -> u32 {
    let (mut a, mut b) = (1u32, 0u32);
    for block in data.chunks(5552) {
        for &x in block {
            a += u32::from(x);
            b += a;
        }
        a %= 65_521;
        b %= 65_521;
    }
    (b << 16) | a
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn character_classes_match_one_character() {
        let patterns = preview_patterns(PreviewPatterns::InApp, PreviewSize::Small);
        let p = Pattern::new(patterns[0]).unwrap();
        assert!(p.matches("F/Previews/small.png", false));
        assert!(p.matches("FusionAssetName[Active]/Previews/small.png", false));
        assert!(!p.matches("X/Previews/small.png", false));
        let shell_patterns = preview_patterns(PreviewPatterns::Shell, PreviewSize::Small);
        let shell = Pattern::new(shell_patterns[0]).unwrap();
        assert!(!shell.matches("F/Previews/small.png", false));
        assert!(Pattern::new("[abc").is_err());
        assert!(Pattern::new("abc\\").is_err());
        let p = Pattern::new("[!a-c]x[\\]]").unwrap();
        assert!(p.matches("dx]", false));
        assert!(!p.matches("bx]", false));
        assert!(Pattern::new("a?c").unwrap().matches("abc", false));
        assert!(Pattern::new("ABC").unwrap().matches("abc", true));
        assert!(!Pattern::new("ABC").unwrap().matches("abc", false));
    }

    #[test]
    fn selection_prefers_the_first_pattern() {
        let names = [
            "xActivex/Previews/small.png",
            "FusionAssetName[Active]/Previews/small.png",
            "Other/Previews/small.png",
        ];
        let shell = select_preview(names, PreviewPatterns::Shell, PreviewSize::Small);
        assert_eq!(shell, Some(1));
        let names = ["xActivex/Previews/small.png", "F/Previews/small.png"];
        assert_eq!(
            select_preview(names, PreviewPatterns::Shell, PreviewSize::Small),
            Some(0)
        );
        assert_eq!(
            select_preview(names, PreviewPatterns::InApp, PreviewSize::Small),
            Some(0)
        );
        assert_eq!(
            select_preview(names, PreviewPatterns::InApp, PreviewSize::Big),
            None
        );
    }

    #[test]
    fn encode_decode_and_layout() {
        let (w, h) = (PREVIEW_SIZE, PREVIEW_SIZE);
        let pixels: Vec<u8> = (0..w * h * 4).map(|i| (i * 7 % 251) as u8).collect();
        let png = encode_rgba8(w, h, &pixels).unwrap();
        let parsed = Png::parse(&png).unwrap();
        assert!(
            parsed.preview_layout_issues().is_empty(),
            "{:?}",
            parsed.preview_layout_issues()
        );
        assert_eq!(parsed.decode_rgba8().unwrap(), pixels);
        assert_eq!(parsed.to_preview_layout(), png);
        assert!(Png::parse(&png[..png.len() - 1]).is_err());
        let mut bad = png.clone();
        // The first byte of the first IDAT's data: 8 signature + 25 IHDR + 26 eXIf + 21 oFFs
        // + 8 chunk header. The chunk CRC covers it, so the stream no longer parses.
        bad[88] ^= 1;
        assert!(Png::parse(&bad).is_err());
    }

    /// A freshly encoded preview carries the same chunk pair as a stored one: `IHDR`, the
    /// constant `eXIf` and `oFFs` chunks, `IDAT`, `IEND`. The encoder once omitted the two
    /// 2707 chunks, so its previews differed in layout from every stored preview.
    #[test]
    fn write_png_carries_the_pair() {
        let png = write_png(ImageHeader::rgba8(PREVIEW_SIZE, PREVIEW_SIZE), &[7; 16]);
        let parsed = Png::parse(&png).unwrap();
        let kinds: Vec<[u8; 4]> = parsed.chunks().iter().map(|c| c.kind).collect();
        assert_eq!(kinds, [*b"IHDR", *b"eXIf", *b"oFFs", *b"IDAT", *b"IEND"]);
        assert_eq!(parsed.chunks()[1].data, PREVIEW_EXIF);
        assert_eq!(parsed.chunks()[2].data, PREVIEW_OFFSETS);
    }

    /// A PNG with the given `IHDR` and image data, with valid chunk CRCs.
    fn png_with(header: ImageHeader, z: &[u8]) -> Vec<u8> {
        write_png(header, z)
    }

    /// `png` re-chunked in the layout Fusion writes: `IHDR`, the constant `eXIf` and `oFFs`
    /// chunks, the image data in `IDAT` chunks, `IEND`.
    fn fusion_preview(png: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&PNG_SIGNATURE);
        out.extend_from_slice(&png[8..33]); // the IHDR chunk
        put_chunk(&mut out, b"eXIf", &PREVIEW_EXIF);
        put_chunk(&mut out, b"oFFs", &PREVIEW_OFFSETS);
        let parsed = Png::parse(png).unwrap();
        for part in parsed.image_data().chunks(IDAT_CHUNK_SIZE) {
            put_chunk(&mut out, b"IDAT", part);
        }
        put_chunk(&mut out, b"IEND", &[]);
        out
    }

    #[test]
    fn fusion_layout_round_trips() {
        let png = encode_rgba8(PREVIEW_SIZE, PREVIEW_SIZE, &vec![9; 256 * 256 * 4]).unwrap();
        let fusion = fusion_preview(&png);
        let parsed = Png::parse(&fusion).unwrap();
        assert!(
            parsed.preview_layout_issues().is_empty(),
            "{:?}",
            parsed.preview_layout_issues()
        );
        assert_eq!(parsed.to_preview_layout(), fusion);
        assert_eq!(parsed.image_data(), Png::parse(&png).unwrap().image_data());
    }

    #[test]
    fn odd_chunks_and_payloads_are_layout_issues() {
        let png = encode_rgba8(PREVIEW_SIZE, PREVIEW_SIZE, &vec![9; 256 * 256 * 4]).unwrap();
        let idats = |out: &mut Vec<u8>| {
            let parsed = Png::parse(&png).unwrap();
            for part in parsed.image_data().chunks(IDAT_CHUNK_SIZE) {
                put_chunk(out, b"IDAT", part);
            }
            put_chunk(out, b"IEND", &[]);
        };
        // A wrong eXIf payload (the chunk CRC stays valid).
        let mut odd = Vec::new();
        odd.extend_from_slice(&PNG_SIGNATURE);
        odd.extend_from_slice(&png[8..33]); // the IHDR chunk
        put_chunk(&mut odd, b"eXIf", b"\x01");
        put_chunk(&mut odd, b"oFFs", &PREVIEW_OFFSETS);
        idats(&mut odd);
        let issues = Png::parse(&odd).unwrap().preview_layout_issues();
        assert!(issues.iter().any(|i| i.contains("eXIf")), "{issues:?}");
        // A wrong oFFs payload.
        let mut odd = Vec::new();
        odd.extend_from_slice(&PNG_SIGNATURE);
        odd.extend_from_slice(&png[8..33]);
        put_chunk(&mut odd, b"eXIf", &PREVIEW_EXIF);
        put_chunk(&mut odd, b"oFFs", b"\x01\x00\x00\x00\x00\x00\x00\x00\x00");
        idats(&mut odd);
        let issues = Png::parse(&odd).unwrap().preview_layout_issues();
        assert!(issues.iter().any(|i| i.contains("oFFs")), "{issues:?}");
        // A chunk of another kind between IHDR and IEND.
        let mut odd = Vec::new();
        odd.extend_from_slice(&PNG_SIGNATURE);
        odd.extend_from_slice(&png[8..33]);
        put_chunk(&mut odd, b"tEXt", b"x");
        idats(&mut odd);
        let issues = Png::parse(&odd).unwrap().preview_layout_issues();
        assert!(issues.iter().any(|i| i.contains("tEXt")), "{issues:?}");
    }

    #[test]
    fn forged_dimensions_are_rejected_without_allocating() {
        let small = encode_rgba8(2, 2, &[7; 16]).unwrap();
        let z = Png::parse(&small).unwrap().image_data();
        for (w, h) in [(u32::MAX, u32::MAX), (0, 2), (2, 0), (1 << 20, 1 << 20)] {
            let png = png_with(ImageHeader::rgba8(w, h), &z);
            assert!(Png::parse(&png).unwrap().decode_rgba8().is_err(), "{w}x{h}");
        }
        assert!(encode_rgba8(0, 1, &[]).is_err());
        assert!(encode_rgba8(u32::MAX, u32::MAX, &[]).is_err());
        assert!(encode_rgba8(2, 2, &[0; 15]).is_err());
    }

    #[test]
    fn zlib_wrapper_and_checksum_are_verified() {
        let good = encode_rgba8(3, 2, &[1, 2, 3, 4].repeat(6)).unwrap();
        let z = Png::parse(&good).unwrap().image_data();
        let header = ImageHeader::rgba8(3, 2);
        assert!(
            Png::parse(&png_with(header, &z))
                .unwrap()
                .decode_rgba8()
                .is_ok()
        );
        let mut bad_header = z.clone();
        bad_header[1] ^= 1;
        let mut bad_sum = z.clone();
        *bad_sum.last_mut().unwrap() ^= 1;
        for bad in [bad_header, bad_sum, z[..5].to_vec()] {
            assert!(
                Png::parse(&png_with(header, &bad))
                    .unwrap()
                    .decode_rgba8()
                    .is_err()
            );
        }
    }

    #[test]
    fn non_empty_iend_is_a_layout_issue() {
        let png = encode_rgba8(PREVIEW_SIZE, PREVIEW_SIZE, &vec![9; 256 * 256 * 4]).unwrap();
        let cut = png.len() - 12;
        let mut odd = png[..cut].to_vec();
        put_chunk(&mut odd, b"IEND", b"x");
        let parsed = Png::parse(&odd).unwrap();
        assert!(
            parsed
                .preview_layout_issues()
                .iter()
                .any(|i| i.contains("IEND"))
        );
    }

    #[test]
    fn pair_without_idat_is_a_layout_issue() {
        // The ancillary pair is there, but no image data follows it: the preview carries no
        // pixels, which the layout does not allow.
        let png = encode_rgba8(PREVIEW_SIZE, PREVIEW_SIZE, &vec![9; 256 * 256 * 4]).unwrap();
        let mut odd = Vec::new();
        odd.extend_from_slice(&PNG_SIGNATURE);
        odd.extend_from_slice(&png[8..33]); // the IHDR chunk
        put_chunk(&mut odd, b"eXIf", &PREVIEW_EXIF);
        put_chunk(&mut odd, b"oFFs", &PREVIEW_OFFSETS);
        put_chunk(&mut odd, b"IEND", &[]);
        let parsed = Png::parse(&odd).unwrap();
        assert!(
            parsed
                .preview_layout_issues()
                .iter()
                .any(|i| i.contains("IDAT")),
            "{:?}",
            parsed.preview_layout_issues()
        );
    }

    #[test]
    fn huge_chunk_length_is_truncated() {
        // A chunk length near `usize::MAX` must be reported as truncated: on 32-bit targets
        // the length plus the four-byte CRC would otherwise wrap and mis-slice the data.
        let png = encode_rgba8(PREVIEW_SIZE, PREVIEW_SIZE, &vec![9; 256 * 256 * 4]).unwrap();
        let mut forged = png.clone();
        // The first IDAT's length: 8 signature + 25 IHDR + 26 eXIf + 21 oFFs.
        forged[80..84].copy_from_slice(&u32::MAX.to_be_bytes());
        assert!(matches!(
            Png::parse(&forged),
            Err(F3dError::Truncated { .. })
        ));
    }

    #[test]
    fn adler_matches_known_value() {
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
    }
}
