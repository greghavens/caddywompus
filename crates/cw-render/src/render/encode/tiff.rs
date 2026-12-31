//! TIFF writer of the render process: little-endian baseline TIFF, 8 bits per sample,
//! RGB or RGBA (associated alpha), LZW compression with horizontal differencing, strips of
//! about 8 KiB, 72 dots per inch.
//!
//! The file starts with the header, then the compressed strips, then the directory (on an
//! even offset) followed by the values that do not fit in their entries, each on an even
//! offset, in the order resolution X and Y, bits per sample, strip byte counts, strip
//! offsets, sample format.
//!
//! The LZW coder starts every strip with a clear code, widens codes when the next free
//! entry needs one more bit, clears the table when it fills up, and every 10 000 input
//! bytes compares the compression ratio with the previous check, clearing the table when
//! it has not improved.

use std::collections::HashMap;

use super::Dib;

const CODE_CLEAR: u32 = 256;
const CODE_EOI: u32 = 257;
const CODE_FIRST: u32 = 258;
const BITS_MIN: u32 = 9;
const BITS_MAX: u32 = 12;
const CODE_MAX: u32 = (1 << BITS_MAX) - 1;
const CHECK_GAP: i64 = 10_000;

const fn maxcode(n: u32) -> u32 {
    (1 << n) - 1
}

struct Lzw {
    out: Vec<u8>,
    nextdata: u64,
    nextbits: u32,
    nbits: u32,
    maxcode: u32,
    free_ent: u32,
    incount: i64,
    outcount: i64,
    checkpoint: i64,
    ratio: i64,
    table: HashMap<(u32, u8), u32>,
    ent: Option<u32>,
}

impl Lzw {
    fn new() -> Self {
        Self {
            out: Vec::new(),
            nextdata: 0,
            nextbits: 0,
            nbits: BITS_MIN,
            maxcode: maxcode(BITS_MIN),
            free_ent: CODE_FIRST,
            incount: 0,
            outcount: 0,
            checkpoint: CHECK_GAP,
            ratio: 0,
            table: HashMap::new(),
            ent: None,
        }
    }

    fn put(&mut self, code: u32) {
        self.nextdata = (self.nextdata << self.nbits) | u64::from(code);
        self.nextbits += self.nbits;
        self.out
            .push(((self.nextdata >> (self.nextbits - 8)) & 0xff) as u8);
        self.nextbits -= 8;
        if self.nextbits >= 8 {
            self.out
                .push(((self.nextdata >> (self.nextbits - 8)) & 0xff) as u8);
            self.nextbits -= 8;
        }
        self.outcount += i64::from(self.nbits);
    }

    fn reset(&mut self) {
        self.table.clear();
        self.ratio = 0;
        self.incount = 0;
        self.outcount = 0;
        self.free_ent = CODE_FIRST;
        self.put(CODE_CLEAR);
        self.nbits = BITS_MIN;
        self.maxcode = maxcode(BITS_MIN);
    }

    fn encode(&mut self, data: &[u8]) {
        let mut bytes = data.iter();
        let mut ent = match self.ent {
            Some(e) => e,
            None => {
                let Some(&first) = bytes.next() else {
                    return;
                };
                self.put(CODE_CLEAR);
                self.incount += 1;
                u32::from(first)
            }
        };
        for &c in bytes {
            self.incount += 1;
            if let Some(&code) = self.table.get(&(ent, c)) {
                ent = code;
                continue;
            }
            self.put(ent);
            self.table.insert((ent, c), self.free_ent);
            ent = u32::from(c);
            self.free_ent += 1;
            if self.free_ent == CODE_MAX - 1 {
                self.reset();
            } else if self.free_ent > self.maxcode {
                self.nbits += 1;
                self.maxcode = maxcode(self.nbits);
            } else if self.incount >= self.checkpoint {
                self.checkpoint = self.incount + CHECK_GAP;
                let rat = if self.incount > 0x007f_ffff {
                    let r = self.outcount >> 8;
                    if r == 0 {
                        0x7fff_ffff
                    } else {
                        self.incount / r
                    }
                } else {
                    (self.incount << 8) / self.outcount
                };
                if rat <= self.ratio {
                    self.reset();
                } else {
                    self.ratio = rat;
                }
            }
        }
        self.ent = Some(ent);
    }

    fn finish(mut self) -> Vec<u8> {
        if let Some(ent) = self.ent.take() {
            self.put(ent);
            let free_ent = self.free_ent + 1;
            if free_ent == CODE_MAX - 1 {
                self.put(CODE_CLEAR);
                self.nbits = BITS_MIN;
            } else if free_ent > self.maxcode {
                self.nbits += 1;
            }
        }
        self.put(CODE_EOI);
        if self.nextbits > 0 {
            self.out
                .push(((self.nextdata << (8 - self.nextbits)) & 0xff) as u8);
        }
        self.out
    }
}

/// Rows per strip: as many whole rows as fit in 8 KiB, at least one.
#[must_use]
pub fn rows_per_strip(scanline: usize) -> usize {
    (8192 / scanline.max(1)).max(1)
}

const SHORT: u16 = 3;
const LONG: u16 = 4;
const RATIONAL: u16 = 5;

/// One directory entry: tag, type, count and either the inline value bytes or the bytes
/// stored out of line.
struct Entry {
    tag: u16,
    kind: u16,
    count: u32,
    bytes: Vec<u8>,
}

fn shorts(v: &[u16]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

fn longs(v: &[u32]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

fn entry(tag: u16, kind: u16, count: usize, bytes: Vec<u8>) -> Entry {
    Entry {
        tag,
        kind,
        count: u32::try_from(count).unwrap_or(u32::MAX),
        bytes,
    }
}

/// Encodes a bottom-up BGR(A) image as TIFF.
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn encode(dib: &Dib) -> Vec<u8> {
    write(dib, ASSOCIATED)
}

/// As [`encode`], of an image whose colours are not multiplied by their alpha, and says so.
#[must_use]
pub fn encode_straight(dib: &Dib) -> Vec<u8> {
    write(dib, UNASSOCIATED)
}

/// What the fourth channel of a pixel is: alpha the colours are multiplied by, or not.
const ASSOCIATED: u16 = 1;
const UNASSOCIATED: u16 = 2;

fn write(dib: &Dib, extra_sample: u16) -> Vec<u8> {
    let w = dib.width as usize;
    let h = dib.height as usize;
    let spp = dib.channels();
    let scanline = w * spp;
    let rps = rows_per_strip(scanline);
    let strips = h.div_ceil(rps).max(1);

    let mut out = vec![b'I', b'I', 42, 0, 0, 0, 0, 0];
    let mut offsets = Vec::with_capacity(strips);
    let mut counts = Vec::with_capacity(strips);
    for s in 0..strips {
        let mut lzw = Lzw::new();
        for y in s * rps..((s + 1) * rps).min(h) {
            // Top row first, colour order RGB(A), then horizontal differencing.
            let src = dib.row(h - 1 - y);
            let mut row = vec![0u8; scanline];
            for x in 0..w {
                let p = &src[x * spp..x * spp + spp];
                let d = &mut row[x * spp..x * spp + spp];
                d[0] = p[2];
                d[1] = p[1];
                d[2] = p[0];
                if spp == 4 {
                    d[3] = p[3];
                }
            }
            for i in (spp..scanline).rev() {
                row[i] = row[i].wrapping_sub(row[i - spp]);
            }
            lzw.encode(&row);
        }
        let data = lzw.finish();
        offsets.push(u32::try_from(out.len()).unwrap_or(u32::MAX));
        counts.push(u32::try_from(data.len()).unwrap_or(u32::MAX));
        out.extend_from_slice(&data);
    }

    let (wv, hv) = (
        u16::try_from(w).unwrap_or(u16::MAX),
        u16::try_from(h).unwrap_or(u16::MAX),
    );
    let spp16 = u16::try_from(spp).unwrap_or(3);
    let rational_72 = longs(&[72, 1]);
    // Entries in the order their out-of-line values are laid down.
    let mut entries = vec![
        entry(254, LONG, 1, longs(&[0])),
        entry(256, SHORT, 1, shorts(&[wv])),
        entry(257, SHORT, 1, shorts(&[hv])),
        entry(282, RATIONAL, 1, rational_72.clone()),
        entry(283, RATIONAL, 1, rational_72),
        entry(258, SHORT, spp, shorts(&vec![8; spp])),
        entry(259, SHORT, 1, shorts(&[5])),
        entry(262, SHORT, 1, shorts(&[2])),
        entry(266, SHORT, 1, shorts(&[1])),
        entry(274, SHORT, 1, shorts(&[1])),
        entry(277, SHORT, 1, shorts(&[spp16])),
        entry(
            278,
            SHORT,
            1,
            shorts(&[u16::try_from(rps).unwrap_or(u16::MAX)]),
        ),
        entry(279, LONG, strips, longs(&counts)),
        entry(273, LONG, strips, longs(&offsets)),
        entry(284, SHORT, 1, shorts(&[1])),
        entry(296, SHORT, 1, shorts(&[2])),
        entry(317, SHORT, 1, shorts(&[2])),
        entry(339, SHORT, spp, shorts(&vec![1; spp])),
    ];
    if spp == 4 {
        entries.push(entry(338, SHORT, 1, shorts(&[extra_sample])));
    }

    if out.len() % 2 == 1 {
        out.push(0);
    }
    let dir = out.len();
    out[4..8].copy_from_slice(&u32::try_from(dir).unwrap_or(0).to_le_bytes());
    let n = entries.len();
    let mut data_off = dir + 2 + n * 12 + 4;
    let mut value_of: Vec<[u8; 4]> = Vec::with_capacity(n);
    let mut extra = Vec::new();
    for e in &entries {
        if e.bytes.len() <= 4 {
            let mut v = [0u8; 4];
            v[..e.bytes.len()].copy_from_slice(&e.bytes);
            value_of.push(v);
        } else {
            value_of.push(u32::try_from(data_off).unwrap_or(0).to_le_bytes());
            extra.extend_from_slice(&e.bytes);
            data_off += e.bytes.len();
            if data_off % 2 == 1 {
                extra.push(0);
                data_off += 1;
            }
        }
    }
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by_key(|&i| entries[i].tag);
    out.extend_from_slice(&u16::try_from(n).unwrap_or(0).to_le_bytes());
    for i in order {
        let e = &entries[i];
        out.extend_from_slice(&e.tag.to_le_bytes());
        out.extend_from_slice(&e.kind.to_le_bytes());
        out.extend_from_slice(&e.count.to_le_bytes());
        out.extend_from_slice(&value_of[i]);
    }
    out.extend_from_slice(&[0, 0, 0, 0]);
    out.extend_from_slice(&extra);
    out
}
