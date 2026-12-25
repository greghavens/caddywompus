//! JPEG writer of the render process: baseline sequential JPEG at quality 75 with standard
//! quantisation and Huffman tables, YCbCr with 2×2 chroma sampling, a JFIF 1.01 header at
//! 72 dots per inch.
//!
//! The pipeline is the one of the reference encoder library generation the render process
//! links:
//! * colour conversion in 16-bit fixed point;
//! * no pixel subsampling of the chroma planes: each chroma block is the 8×8 low-frequency
//!   part of a 16×16 integer DCT over full-resolution samples, scaled by a quarter;
//!   luminance uses the 8×8 integer (LL&M) DCT;
//! * planes padded by repeating the last column to whole DCT blocks and the last row to a
//!   whole MCU row; MCU blocks wholly outside the image are coded as DC-only blocks
//!   repeating the previous block's DC;
//! * coefficients divided by eight times the quantiser with rounding away from zero.
//!
//! An image with alpha is written without it.

use super::Dib;

const CONST_BITS: i32 = 13;
const PASS1_BITS: i32 = 2;
const CENTER: i32 = 128;

/// Zigzag position → natural (row-major) index.
const NATURAL_ORDER: [usize; 64] = [
    0, 1, 8, 16, 9, 2, 3, 10, 17, 24, 32, 25, 18, 11, 4, 5, 12, 19, 26, 33, 40, 48, 41, 34, 27, 20,
    13, 6, 7, 14, 21, 28, 35, 42, 49, 56, 57, 50, 43, 36, 29, 22, 15, 23, 30, 37, 44, 51, 58, 59,
    52, 45, 38, 31, 39, 46, 53, 60, 61, 54, 47, 55, 62, 63,
];

const LUMA_QUANT: [u32; 64] = [
    16, 11, 10, 16, 24, 40, 51, 61, 12, 12, 14, 19, 26, 58, 60, 55, 14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62, 18, 22, 37, 56, 68, 109, 103, 77, 24, 35, 55, 64, 81, 104, 113,
    92, 49, 64, 78, 87, 103, 121, 120, 101, 72, 92, 95, 98, 112, 100, 103, 99,
];

const CHROMA_QUANT: [u32; 64] = [
    17, 18, 24, 47, 99, 99, 99, 99, 18, 21, 26, 66, 99, 99, 99, 99, 24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
];

const DC_LUMA_BITS: [u8; 16] = [0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0];
const DC_CHROMA_BITS: [u8; 16] = [0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0];
const DC_VALUES: [u8; 12] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
const AC_LUMA_BITS: [u8; 16] = [0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d];
const AC_LUMA_VALUES: [u8; 162] = [
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08, 0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16, 0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];
const AC_CHROMA_BITS: [u8; 16] = [0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77];
const AC_CHROMA_VALUES: [u8; 162] = [
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34, 0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa,
];

/// The default quality.
pub const QUALITY: u32 = 75;

/// `FIX(x)` at the DCT's 13 fractional bits.
fn fix(x: f64) -> i64 {
    (x * f64::from(1 << CONST_BITS) + 0.5) as i64
}

/// `DESCALE`: arithmetic right shift with rounding.
const fn descale(x: i64, n: i32) -> i64 {
    (x + (1 << (n - 1))) >> n
}

/// Quantisation table for a quality (linear scaling, baseline-limited to 255).
fn quant_table(base: &[u32; 64], quality: u32) -> [u32; 64] {
    let q = quality.clamp(1, 100);
    let scale = if q < 50 { 5000 / q } else { 200 - q * 2 };
    base.map(|b| ((b * scale + 50) / 100).clamp(1, 255))
}

/// The 8×8 integer forward DCT over `rows[r][col0..col0 + 8]`.
fn fdct8(plane: &Plane, row0: usize, col0: usize) -> [i64; 64] {
    let mut d = [0i64; 64];
    for r in 0..8 {
        let e = |i: usize| i64::from(plane.at(row0 + r, col0 + i));
        let tmp0 = e(0) + e(7);
        let tmp1 = e(1) + e(6);
        let tmp2 = e(2) + e(5);
        let tmp3 = e(3) + e(4);
        let tmp10 = tmp0 + tmp3;
        let tmp12 = tmp0 - tmp3;
        let tmp11 = tmp1 + tmp2;
        let tmp13 = tmp1 - tmp2;
        let tmp0 = e(0) - e(7);
        let tmp1 = e(1) - e(6);
        let tmp2 = e(2) - e(5);
        let tmp3 = e(3) - e(4);
        let o = r * 8;
        d[o] = (tmp10 + tmp11 - 8 * i64::from(CENTER)) << PASS1_BITS;
        d[o + 4] = (tmp10 - tmp11) << PASS1_BITS;
        let mut z1 = (tmp12 + tmp13) * 4433;
        z1 += 1 << (CONST_BITS - PASS1_BITS - 1);
        d[o + 2] = (z1 + tmp12 * 6270) >> (CONST_BITS - PASS1_BITS);
        d[o + 6] = (z1 - tmp13 * 15137) >> (CONST_BITS - PASS1_BITS);
        odd8(
            &mut d,
            o,
            1,
            [tmp0, tmp1, tmp2, tmp3],
            CONST_BITS - PASS1_BITS,
        );
    }
    for c in 0..8 {
        let v = |i: usize| d[i * 8 + c];
        let tmp0 = v(0) + v(7);
        let tmp1 = v(1) + v(6);
        let tmp2 = v(2) + v(5);
        let tmp3 = v(3) + v(4);
        let tmp10 = tmp0 + tmp3 + (1 << (PASS1_BITS - 1));
        let tmp12 = tmp0 - tmp3;
        let tmp11 = tmp1 + tmp2;
        let tmp13 = tmp1 - tmp2;
        let tmp0 = v(0) - v(7);
        let tmp1 = v(1) - v(6);
        let tmp2 = v(2) - v(5);
        let tmp3 = v(3) - v(4);
        d[c] = (tmp10 + tmp11) >> PASS1_BITS;
        d[32 + c] = (tmp10 - tmp11) >> PASS1_BITS;
        let mut z1 = (tmp12 + tmp13) * 4433;
        z1 += 1 << (CONST_BITS + PASS1_BITS - 1);
        d[16 + c] = (z1 + tmp12 * 6270) >> (CONST_BITS + PASS1_BITS);
        d[48 + c] = (z1 - tmp13 * 15137) >> (CONST_BITS + PASS1_BITS);
        odd8(
            &mut d,
            c,
            8,
            [tmp0, tmp1, tmp2, tmp3],
            CONST_BITS + PASS1_BITS,
        );
    }
    d
}

/// The odd part of the 8-point DCT: writes outputs 1, 3, 5, 7 at `base + k·stride`.
fn odd8(d: &mut [i64; 64], base: usize, stride: usize, t: [i64; 4], shift: i32) {
    let [mut tmp0, mut tmp1, mut tmp2, mut tmp3] = t;
    let mut tmp12 = tmp0 + tmp2;
    let mut tmp13 = tmp1 + tmp3;
    let mut z1 = (tmp12 + tmp13) * 9633;
    z1 += 1 << (shift - 1);
    tmp12 *= -3196;
    tmp13 *= -16069;
    tmp12 += z1;
    tmp13 += z1;
    z1 = (tmp0 + tmp3) * -7373;
    tmp0 *= 12299;
    tmp3 *= 2446;
    tmp0 += z1 + tmp12;
    tmp3 += z1 + tmp13;
    z1 = (tmp1 + tmp2) * -20995;
    tmp1 *= 25172;
    tmp2 *= 16819;
    tmp1 += z1 + tmp13;
    tmp2 += z1 + tmp12;
    d[base + stride] = tmp0 >> shift;
    d[base + 3 * stride] = tmp1 >> shift;
    d[base + 5 * stride] = tmp2 >> shift;
    d[base + 7 * stride] = tmp3 >> shift;
}

/// One 16-point DCT pass over 16 inputs `x`, producing the 8 low outputs. `pass1` selects
/// the row pass (DC re-centred and up-scaled) or the column pass (scaled down by four).
fn dct16(x: [i64; 16], pass1: bool) -> [i64; 8] {
    let (shift, dc_shift) = if pass1 {
        (CONST_BITS - PASS1_BITS, 0)
    } else {
        (CONST_BITS + PASS1_BITS + 2, PASS1_BITS + 2)
    };
    let tmp0 = x[0] + x[15];
    let tmp1 = x[1] + x[14];
    let tmp2 = x[2] + x[13];
    let tmp3 = x[3] + x[12];
    let tmp4 = x[4] + x[11];
    let tmp5 = x[5] + x[10];
    let tmp6 = x[6] + x[9];
    let tmp7 = x[7] + x[8];
    let mut tmp10 = tmp0 + tmp7;
    let tmp14 = tmp0 - tmp7;
    let mut tmp11 = tmp1 + tmp6;
    let tmp15 = tmp1 - tmp6;
    let mut tmp12 = tmp2 + tmp5;
    let tmp16 = tmp2 - tmp5;
    let mut tmp13 = tmp3 + tmp4;
    let tmp17 = tmp3 - tmp4;
    let tmp0 = x[0] - x[15];
    let tmp1 = x[1] - x[14];
    let tmp2 = x[2] - x[13];
    let tmp3 = x[3] - x[12];
    let tmp4 = x[4] - x[11];
    let tmp5 = x[5] - x[10];
    let tmp6 = x[6] - x[9];
    let tmp7 = x[7] - x[8];
    let mut out = [0i64; 8];
    out[0] = if pass1 {
        (tmp10 + tmp11 + tmp12 + tmp13 - 16 * i64::from(CENTER)) << PASS1_BITS
    } else {
        descale(tmp10 + tmp11 + tmp12 + tmp13, dc_shift)
    };
    out[4] = descale(
        (tmp10 - tmp13) * fix(1.306_562_965) + (tmp11 - tmp12) * 4433,
        shift,
    );
    tmp10 = (tmp17 - tmp15) * fix(0.275_899_379) + (tmp14 - tmp16) * fix(1.387_039_845);
    out[2] = descale(
        tmp10 + tmp15 * fix(1.451_774_982) + tmp16 * fix(2.172_734_804),
        shift,
    );
    out[6] = descale(
        tmp10 - tmp14 * fix(0.211_164_243) - tmp17 * fix(1.061_594_338),
        shift,
    );
    tmp11 = (tmp0 + tmp1) * fix(1.353_318_001) + (tmp6 - tmp7) * fix(0.410_524_528);
    tmp12 = (tmp0 + tmp2) * fix(1.247_225_013) + (tmp5 + tmp7) * fix(0.666_655_658);
    tmp13 = (tmp0 + tmp3) * fix(1.093_201_867) + (tmp4 - tmp7) * fix(0.897_167_586);
    let tmp14 = (tmp1 + tmp2) * fix(0.138_617_169) + (tmp6 - tmp5) * fix(1.407_403_738);
    let tmp15 = (tmp1 + tmp3) * -fix(0.666_655_658) + (tmp4 + tmp6) * -fix(1.247_225_013);
    let tmp16 = (tmp2 + tmp3) * -fix(1.353_318_001) + (tmp5 - tmp4) * fix(0.410_524_528);
    let t10 = tmp11 + tmp12 + tmp13 - tmp0 * fix(2.286_341_144) + tmp7 * fix(0.779_653_625);
    tmp11 += tmp14 + tmp15 + tmp1 * fix(0.071_888_074) - tmp6 * fix(1.663_905_119);
    tmp12 += tmp14 + tmp16 - tmp2 * fix(1.125_726_048) + tmp5 * fix(1.227_391_138);
    tmp13 += tmp15 + tmp16 + tmp3 * fix(1.065_388_962) + tmp4 * fix(2.167_985_692);
    out[1] = descale(t10, shift);
    out[3] = descale(tmp11, shift);
    out[5] = descale(tmp12, shift);
    out[7] = descale(tmp13, shift);
    out
}

/// The 16×16 → 8×8 integer forward DCT over the block at (`row0`, `col0`).
fn fdct16(plane: &Plane, row0: usize, col0: usize) -> [i64; 64] {
    // Row pass: 16 rows of 8 outputs (rows 0..8 in the data, 8..16 in the workspace).
    let mut rows = [[0i64; 8]; 16];
    for (r, out) in rows.iter_mut().enumerate() {
        let x: [i64; 16] = std::array::from_fn(|i| i64::from(plane.at(row0 + r, col0 + i)));
        *out = dct16(x, true);
    }
    let mut d = [0i64; 64];
    for c in 0..8 {
        let x: [i64; 16] = std::array::from_fn(|i| rows[i][c]);
        let o = dct16(x, false);
        for (k, v) in o.iter().enumerate() {
            d[k * 8 + c] = *v;
        }
    }
    d
}

/// A padded sample plane.
struct Plane {
    width: usize,
    data: Vec<u8>,
}

impl Plane {
    fn at(&self, row: usize, col: usize) -> u8 {
        self.data[row * self.width + col]
    }
}

fn quantize(coef: &[i64; 64], divisors: &[i64; 64]) -> [i32; 64] {
    std::array::from_fn(|i| {
        let q = divisors[i];
        let t = coef[i];
        let v = if t < 0 {
            let a = -t + (q >> 1);
            -(if a >= q { a / q } else { 0 })
        } else {
            let a = t + (q >> 1);
            if a >= q { a / q } else { 0 }
        };
        v as i32
    })
}

/// A Huffman code table: code and length per symbol.
struct Huffman {
    code: [u32; 256],
    size: [u8; 256],
}

impl Huffman {
    fn new(bits: &[u8; 16], values: &[u8]) -> Self {
        let mut code = [0u32; 256];
        let mut size = [0u8; 256];
        let mut c = 0u32;
        let mut k = 0usize;
        for (len, &n) in bits.iter().enumerate() {
            for _ in 0..n {
                code[values[k] as usize] = c;
                size[values[k] as usize] = (len + 1) as u8;
                c += 1;
                k += 1;
            }
            c <<= 1;
        }
        Self { code, size }
    }
}

struct BitWriter {
    out: Vec<u8>,
    buffer: u32,
    bits: u32,
}

impl BitWriter {
    fn put(&mut self, code: u32, size: u32) {
        if size == 0 {
            return;
        }
        let mask = (1u32 << size) - 1;
        self.buffer = (self.buffer << size) | (code & mask);
        self.bits += size;
        while self.bits >= 8 {
            let byte = ((self.buffer >> (self.bits - 8)) & 0xff) as u8;
            self.out.push(byte);
            if byte == 0xff {
                self.out.push(0);
            }
            self.bits -= 8;
        }
        self.buffer &= (1u32 << self.bits).wrapping_sub(1);
    }

    fn flush(&mut self) {
        self.put(0x7f, 7);
        self.buffer = 0;
        self.bits = 0;
    }
}

fn nbits(v: i32) -> u32 {
    32 - v.unsigned_abs().leading_zeros()
}

fn encode_block(
    w: &mut BitWriter,
    block: &[i32; 64],
    last_dc: &mut i32,
    dc: &Huffman,
    ac: &Huffman,
) {
    let diff = block[0] - *last_dc;
    *last_dc = block[0];
    let n = nbits(diff);
    w.put(dc.code[n as usize], u32::from(dc.size[n as usize]));
    if n > 0 {
        let bits = if diff < 0 { diff - 1 } else { diff };
        w.put(bits as u32, n);
    }
    let mut run = 0u32;
    for &nat in &NATURAL_ORDER[1..] {
        let v = block[nat];
        if v == 0 {
            run += 1;
            continue;
        }
        while run > 15 {
            w.put(ac.code[0xf0], u32::from(ac.size[0xf0]));
            run -= 16;
        }
        let n = nbits(v);
        let sym = ((run << 4) + n) as usize;
        w.put(ac.code[sym], u32::from(ac.size[sym]));
        let bits = if v < 0 { v - 1 } else { v };
        w.put(bits as u32, n);
        run = 0;
    }
    if run > 0 {
        w.put(ac.code[0], u32::from(ac.size[0]));
    }
}

fn marker(out: &mut Vec<u8>, code: u8, body: &[u8]) {
    out.extend_from_slice(&[0xff, code]);
    let len = u16::try_from(body.len() + 2).unwrap_or(u16::MAX);
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(body);
}

fn dht_body(class_id: u8, bits: &[u8; 16], values: &[u8]) -> Vec<u8> {
    let mut b = vec![class_id];
    b.extend_from_slice(bits);
    b.extend_from_slice(values);
    b
}

/// Encodes a bottom-up BGR(A) image as JPEG at the default quality.
#[must_use]
pub fn encode(dib: &Dib) -> Vec<u8> {
    encode_with_quality(dib, QUALITY)
}

/// Encodes a bottom-up BGR(A) image as JPEG at a quality (1..100).
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn encode_with_quality(dib: &Dib, quality: u32) -> Vec<u8> {
    let w = dib.width as usize;
    let h = dib.height as usize;
    let lq = quant_table(&LUMA_QUANT, quality);
    let cq = quant_table(&CHROMA_QUANT, quality);

    // Colour conversion of the image, top row first.
    let fixs = |x: f64| (x * 65536.0 + 0.5) as i64;
    let half = 1i64 << 15;
    let offset = 128i64 << 16;
    let mut planes = [vec![0u8; w * h], vec![0u8; w * h], vec![0u8; w * h]];
    for y in 0..h {
        for x in 0..w {
            let p = dib.pixel(x, h - 1 - y);
            let (r, g, b) = (i64::from(p[2]), i64::from(p[1]), i64::from(p[0]));
            let yy = (fixs(0.299) * r + fixs(0.587) * g + fixs(0.114) * b + half) >> 16;
            let cb = (-fixs(0.168_735_892) * r - fixs(0.331_264_108) * g
                + (fixs(0.5) * b + offset + half - 1))
                >> 16;
            let cr = ((fixs(0.5) * r + offset + half - 1)
                - fixs(0.418_687_589) * g
                - fixs(0.081_312_411) * b)
                >> 16;
            planes[0][y * w + x] = yy as u8;
            planes[1][y * w + x] = cb as u8;
            planes[2][y * w + x] = cr as u8;
        }
    }

    // Geometry: luminance 2×2 per MCU with 8×8 DCT blocks; chroma one 16×16-sample block.
    let mcu_cols = w.div_ceil(16);
    let mcu_rows = h.div_ceil(16);
    let luma_bw = w.div_ceil(8);
    let luma_bh = h.div_ceil(8);
    let chroma_bw = w.div_ceil(16);
    let padded_h = mcu_rows * 16;
    let pad = |src: &[u8], out_w: usize| -> Plane {
        let mut data = vec![0u8; out_w * padded_h];
        for y in 0..padded_h {
            let sy = y.min(h - 1);
            for x in 0..out_w {
                let sx = x.min(w - 1);
                data[y * out_w + x] = src[sy * w + sx];
            }
        }
        Plane { width: out_w, data }
    };
    let luma = pad(&planes[0], luma_bw * 8);
    let cb = pad(&planes[1], chroma_bw * 16);
    let cr = pad(&planes[2], chroma_bw * 16);
    let ldiv: [i64; 64] = std::array::from_fn(|i| i64::from(lq[i]) << 3);
    let cdiv: [i64; 64] = std::array::from_fn(|i| i64::from(cq[i]) << 3);

    let dc_l = Huffman::new(&DC_LUMA_BITS, &DC_VALUES);
    let ac_l = Huffman::new(&AC_LUMA_BITS, &AC_LUMA_VALUES);
    let dc_c = Huffman::new(&DC_CHROMA_BITS, &DC_VALUES);
    let ac_c = Huffman::new(&AC_CHROMA_BITS, &AC_CHROMA_VALUES);
    let mut bw = BitWriter {
        out: Vec::new(),
        buffer: 0,
        bits: 0,
    };
    let mut last = [0i32; 3];
    let last_col_width = if luma_bw.is_multiple_of(2) { 2 } else { 1 };
    let last_row_height = if luma_bh.is_multiple_of(2) { 2 } else { 1 };
    for my in 0..mcu_rows {
        for mx in 0..mcu_cols {
            // Luminance: two rows of two blocks.
            let mut prev_dc = 0i32;
            let mut blocks: Vec<[i32; 64]> = Vec::with_capacity(4);
            for yi in 0..2 {
                let real_row = my + 1 < mcu_rows || yi < last_row_height;
                let count = if mx + 1 < mcu_cols { 2 } else { last_col_width };
                for xi in 0..2 {
                    let block = if real_row && xi < count {
                        let q =
                            quantize(&fdct8(&luma, (my * 2 + yi) * 8, (mx * 2 + xi) * 8), &ldiv);
                        prev_dc = q[0];
                        q
                    } else {
                        let mut d = [0i32; 64];
                        d[0] = prev_dc;
                        d
                    };
                    blocks.push(block);
                }
            }
            for b in &blocks {
                encode_block(&mut bw, b, &mut last[0], &dc_l, &ac_l);
            }
            let qb = quantize(&fdct16(&cb, my * 16, mx * 16), &cdiv);
            encode_block(&mut bw, &qb, &mut last[1], &dc_c, &ac_c);
            let qr = quantize(&fdct16(&cr, my * 16, mx * 16), &cdiv);
            encode_block(&mut bw, &qr, &mut last[2], &dc_c, &ac_c);
        }
    }
    bw.flush();

    let mut out = vec![0xff, 0xd8];
    marker(
        &mut out,
        0xe0,
        &[b'J', b'F', b'I', b'F', 0, 1, 1, 1, 0, 72, 0, 72, 0, 0],
    );
    for (id, table) in [(0u8, &lq), (1u8, &cq)] {
        let mut body = vec![id];
        body.extend(NATURAL_ORDER.iter().map(|&n| table[n] as u8));
        marker(&mut out, 0xdb, &body);
    }
    let (wh, hh) = (
        u16::try_from(w).unwrap_or(u16::MAX),
        u16::try_from(h).unwrap_or(u16::MAX),
    );
    let mut sof = vec![8];
    sof.extend_from_slice(&hh.to_be_bytes());
    sof.extend_from_slice(&wh.to_be_bytes());
    sof.extend_from_slice(&[3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1]);
    marker(&mut out, 0xc0, &sof);
    marker(&mut out, 0xc4, &dht_body(0x00, &DC_LUMA_BITS, &DC_VALUES));
    marker(
        &mut out,
        0xc4,
        &dht_body(0x10, &AC_LUMA_BITS, &AC_LUMA_VALUES),
    );
    marker(&mut out, 0xc4, &dht_body(0x01, &DC_CHROMA_BITS, &DC_VALUES));
    marker(
        &mut out,
        0xc4,
        &dht_body(0x11, &AC_CHROMA_BITS, &AC_CHROMA_VALUES),
    );
    marker(&mut out, 0xda, &[3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0]);
    out.extend_from_slice(&bw.out);
    out.extend_from_slice(&[0xff, 0xd9]);
    out
}
