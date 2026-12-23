//! The JSON number spelling of the physical-material record: shortest-style Grisu2 digits
//! (Loitsch 2010, the boundary-based variant used by the nlohmann/json library, MIT) and
//! its `%g`-like layout.
//!
//! Digits: the Grisu2 digit generator with the cached powers of ten for the 64-bit
//! significand product. The result round-trips but is not always the shortest possible
//! spelling, so Rust's own float formatting cannot stand in for it.
//!
//! Layout, for the digits `d1…dk` and the decimal point position `n` (value =
//! `0.d1…dk × 10^n`):
//!
//! - `k <= n <= 15`: the digits, `n - k` zeros, then `.0` (`7850.0`, `1e14` → `100000000000000.0`);
//! - `0 < n <= 15`: the digits with the point after the `n`-th (`12.5`);
//! - `-4 < n <= 0`: `0.`, `-n` zeros, the digits (`0.0012`);
//! - otherwise exponential: `d1`, then `.d2…dk` when `k > 1`, then `e`, the sign and at
//!   least two exponent digits (`1e-07`, `2.5e+16`, `1e+100`).
//!
//! A negative value (including -0.0) is prefixed with `-`; zero is `0.0`.

/// A number `f × 2^e`.
#[derive(Clone, Copy)]
struct DiyFp {
    f: u64,
    e: i32,
}

impl DiyFp {
    const fn new(f: u64, e: i32) -> Self {
        Self { f, e }
    }

    fn sub(x: Self, y: Self) -> Self {
        debug_assert!(x.e == y.e && x.f >= y.f);
        Self::new(x.f - y.f, x.e)
    }

    /// The upper 64 bits of the 128-bit product, rounded (ties up).
    fn mul(x: Self, y: Self) -> Self {
        let u_lo = x.f & 0xFFFF_FFFF;
        let u_hi = x.f >> 32;
        let v_lo = y.f & 0xFFFF_FFFF;
        let v_hi = y.f >> 32;
        let p0 = u_lo * v_lo;
        let p1 = u_lo * v_hi;
        let p2 = u_hi * v_lo;
        let p3 = u_hi * v_hi;
        let p0_hi = p0 >> 32;
        let p1_lo = p1 & 0xFFFF_FFFF;
        let p1_hi = p1 >> 32;
        let p2_lo = p2 & 0xFFFF_FFFF;
        let p2_hi = p2 >> 32;
        let mut q = p0_hi + p1_lo + p2_lo;
        q += 1 << 31;
        let h = p3 + p2_hi + p1_hi + (q >> 32);
        Self::new(h, x.e + y.e + 64)
    }

    fn normalize(mut x: Self) -> Self {
        debug_assert!(x.f != 0);
        while x.f >> 63 == 0 {
            x.f <<= 1;
            x.e -= 1;
        }
        x
    }

    fn normalize_to(x: Self, target: i32) -> Self {
        let delta = x.e - target;
        debug_assert!(delta >= 0 && ((x.f << delta) >> delta) == x.f);
        Self::new(x.f << delta, target)
    }
}

/// The normalized value and its two boundaries (sharing the upper boundary's exponent).
fn compute_boundaries(value: f64) -> (DiyFp, DiyFp, DiyFp) {
    const PRECISION: i32 = 53;
    const BIAS: i32 = 1024 - 1 + (PRECISION - 1);
    const MIN_EXP: i32 = 1 - BIAS;
    const HIDDEN: u64 = 1 << (PRECISION - 1);
    let bits = value.to_bits();
    let e = bits >> (PRECISION - 1);
    let f = bits & (HIDDEN - 1);
    let v = if e == 0 {
        DiyFp::new(f, MIN_EXP)
    } else {
        DiyFp::new(f + HIDDEN, e as i32 - BIAS)
    };
    let lower_closer = f == 0 && e > 1;
    let m_plus = DiyFp::new(2 * v.f + 1, v.e - 1);
    let m_minus = if lower_closer {
        DiyFp::new(4 * v.f - 1, v.e - 2)
    } else {
        DiyFp::new(2 * v.f - 1, v.e - 1)
    };
    let w_plus = DiyFp::normalize(m_plus);
    let w_minus = DiyFp::normalize_to(m_minus, w_plus.e);
    (DiyFp::normalize(v), w_minus, w_plus)
}

const ALPHA: i32 = -60;

/// Cached powers of ten `(f, e, k)` with `f × 2^e ≈ 10^k`, k from -300 in steps of 8.
const CACHED_POWERS: [(u64, i32, i32); 79] = [
    (0xAB70FE17C79AC6CA, -1060, -300),
    (0xFF77B1FCBEBCDC4F, -1034, -292),
    (0xBE5691EF416BD60C, -1007, -284),
    (0x8DD01FAD907FFC3C, -980, -276),
    (0xD3515C2831559A83, -954, -268),
    (0x9D71AC8FADA6C9B5, -927, -260),
    (0xEA9C227723EE8BCB, -901, -252),
    (0xAECC49914078536D, -874, -244),
    (0x823C12795DB6CE57, -847, -236),
    (0xC21094364DFB5637, -821, -228),
    (0x9096EA6F3848984F, -794, -220),
    (0xD77485CB25823AC7, -768, -212),
    (0xA086CFCD97BF97F4, -741, -204),
    (0xEF340A98172AACE5, -715, -196),
    (0xB23867FB2A35B28E, -688, -188),
    (0x84C8D4DFD2C63F3B, -661, -180),
    (0xC5DD44271AD3CDBA, -635, -172),
    (0x936B9FCEBB25C996, -608, -164),
    (0xDBAC6C247D62A584, -582, -156),
    (0xA3AB66580D5FDAF6, -555, -148),
    (0xF3E2F893DEC3F126, -529, -140),
    (0xB5B5ADA8AAFF80B8, -502, -132),
    (0x87625F056C7C4A8B, -475, -124),
    (0xC9BCFF6034C13053, -449, -116),
    (0x964E858C91BA2655, -422, -108),
    (0xDFF9772470297EBD, -396, -100),
    (0xA6DFBD9FB8E5B88F, -369, -92),
    (0xF8A95FCF88747D94, -343, -84),
    (0xB94470938FA89BCF, -316, -76),
    (0x8A08F0F8BF0F156B, -289, -68),
    (0xCDB02555653131B6, -263, -60),
    (0x993FE2C6D07B7FAC, -236, -52),
    (0xE45C10C42A2B3B06, -210, -44),
    (0xAA242499697392D3, -183, -36),
    (0xFD87B5F28300CA0E, -157, -28),
    (0xBCE5086492111AEB, -130, -20),
    (0x8CBCCC096F5088CC, -103, -12),
    (0xD1B71758E219652C, -77, -4),
    (0x9C40000000000000, -50, 4),
    (0xE8D4A51000000000, -24, 12),
    (0xAD78EBC5AC620000, 3, 20),
    (0x813F3978F8940984, 30, 28),
    (0xC097CE7BC90715B3, 56, 36),
    (0x8F7E32CE7BEA5C70, 83, 44),
    (0xD5D238A4ABE98068, 109, 52),
    (0x9F4F2726179A2245, 136, 60),
    (0xED63A231D4C4FB27, 162, 68),
    (0xB0DE65388CC8ADA8, 189, 76),
    (0x83C7088E1AAB65DB, 216, 84),
    (0xC45D1DF942711D9A, 242, 92),
    (0x924D692CA61BE758, 269, 100),
    (0xDA01EE641A708DEA, 295, 108),
    (0xA26DA3999AEF774A, 322, 116),
    (0xF209787BB47D6B85, 348, 124),
    (0xB454E4A179DD1877, 375, 132),
    (0x865B86925B9BC5C2, 402, 140),
    (0xC83553C5C8965D3D, 428, 148),
    (0x952AB45CFA97A0B3, 455, 156),
    (0xDE469FBD99A05FE3, 481, 164),
    (0xA59BC234DB398C25, 508, 172),
    (0xF6C69A72A3989F5C, 534, 180),
    (0xB7DCBF5354E9BECE, 561, 188),
    (0x88FCF317F22241E2, 588, 196),
    (0xCC20CE9BD35C78A5, 614, 204),
    (0x98165AF37B2153DF, 641, 212),
    (0xE2A0B5DC971F303A, 667, 220),
    (0xA8D9D1535CE3B396, 694, 228),
    (0xFB9B7CD9A4A7443C, 720, 236),
    (0xBB764C4CA7A44410, 747, 244),
    (0x8BAB8EEFB6409C1A, 774, 252),
    (0xD01FEF10A657842C, 800, 260),
    (0x9B10A4E5E9913129, 827, 268),
    (0xE7109BFBA19C0C9D, 853, 276),
    (0xAC2820D9623BF429, 880, 284),
    (0x80444B5E7AA7CF85, 907, 292),
    (0xBF21E44003ACDD2D, 933, 300),
    (0x8E679C2F5E44FF8F, 960, 308),
    (0xD433179D9C8CB841, 986, 316),
    (0x9E19DB92B4E31BA9, 1013, 324),
];

/// The cached power `c ≈ 10^-k` whose product with a number of binary exponent `e` lands
/// in the digit generator's exponent window.
fn cached_power(e: i32) -> (u64, i32, i32) {
    let f = ALPHA - e - 1;
    let k = (f * 78913) / (1 << 18) + i32::from(f > 0);
    let index = (300 + k + 7) / 8;
    CACHED_POWERS[index as usize]
}

/// `(k, 10^(k-1))` with `10^(k-1) <= n < 10^k`; `(1, 1)` for `n == 0`.
fn largest_pow10(n: u32) -> (i32, u32) {
    let mut pow10 = 1_000_000_000u32;
    let mut k = 10;
    while k > 1 && n < pow10 {
        pow10 /= 10;
        k -= 1;
    }
    (k, pow10)
}

fn round_last(buf: &mut [u8], dist: u64, delta: u64, mut rest: u64, ten_k: u64) {
    let last = buf.len() - 1;
    while rest < dist
        && delta - rest >= ten_k
        && (rest + ten_k < dist || dist - rest > rest + ten_k - dist)
    {
        buf[last] -= 1;
        rest += ten_k;
    }
}

/// The digits of `value` (> 0, finite) and the decimal exponent of their last digit.
fn grisu2(value: f64) -> (Vec<u8>, i32) {
    let (v, m_minus, m_plus) = compute_boundaries(value);
    let (cf, ce, ck) = cached_power(m_plus.e);
    let c = DiyFp::new(cf, ce);
    let w = DiyFp::mul(v, c);
    let w_minus = DiyFp::mul(m_minus, c);
    let w_plus = DiyFp::mul(m_plus, c);
    let lower = DiyFp::new(w_minus.f + 1, w_minus.e);
    let upper = DiyFp::new(w_plus.f - 1, w_plus.e);
    let mut exponent = -ck;

    let mut delta = DiyFp::sub(upper, lower).f;
    let mut dist = DiyFp::sub(upper, w).f;
    let shift = -upper.e;
    let one = 1u64 << shift;
    let mut p1 = (upper.f >> shift) as u32;
    let mut p2 = upper.f & (one - 1);
    let mut digits = Vec::with_capacity(17);

    let (k, mut pow10) = largest_pow10(p1);
    let mut n = k;
    while n > 0 {
        let d = p1 / pow10;
        let r = p1 % pow10;
        digits.push(b'0' + d as u8);
        p1 = r;
        n -= 1;
        let rest = (u64::from(p1) << shift) + p2;
        if rest <= delta {
            exponent += n;
            round_last(&mut digits, dist, delta, rest, u64::from(pow10) << shift);
            return (digits, exponent);
        }
        pow10 /= 10;
    }
    let mut m = 0;
    loop {
        p2 *= 10;
        let d = p2 >> shift;
        let r = p2 & (one - 1);
        digits.push(b'0' + d as u8);
        p2 = r;
        m += 1;
        delta *= 10;
        dist *= 10;
        if p2 <= delta {
            break;
        }
    }
    exponent -= m;
    round_last(&mut digits, dist, delta, p2, one);
    (digits, exponent)
}

/// Spell a finite double the way the record's JSON writer does (see the module docs).
#[must_use]
pub fn format(value: f64) -> String {
    debug_assert!(value.is_finite());
    let mut out = String::new();
    let mut value = value;
    if value.is_sign_negative() {
        value = -value;
        out.push('-');
    }
    if value == 0.0 {
        out.push_str("0.0");
        return out;
    }
    let (digits, exponent) = grisu2(value);
    let digits = std::str::from_utf8(&digits).expect("ASCII digits");
    let k = digits.len() as i32;
    let n = k + exponent;
    const MIN_EXP: i32 = -4;
    const MAX_EXP: i32 = 15;
    if k <= n && n <= MAX_EXP {
        out.push_str(digits);
        out.extend(std::iter::repeat_n('0', (n - k) as usize));
        out.push_str(".0");
    } else if 0 < n && n <= MAX_EXP {
        out.push_str(&digits[..n as usize]);
        out.push('.');
        out.push_str(&digits[n as usize..]);
    } else if MIN_EXP < n && n <= 0 {
        out.push_str("0.");
        out.extend(std::iter::repeat_n('0', (-n) as usize));
        out.push_str(digits);
    } else {
        out.push_str(&digits[..1]);
        if k > 1 {
            out.push('.');
            out.push_str(&digits[1..]);
        }
        let e = n - 1;
        out.push('e');
        out.push(if e < 0 { '-' } else { '+' });
        out.push_str(&format!("{:02}", e.unsigned_abs()));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::format;

    #[test]
    fn layout_cases() {
        let cases: [(f64, &str); 22] = [
            (0.0, "0.0"),
            (-0.0, "-0.0"),
            (1.0, "1.0"),
            (7850.0, "7850.0"),
            (-3.5, "-3.5"),
            (0.3, "0.3"),
            (12.5, "12.5"),
            (0.0012, "0.0012"),
            (0.001, "0.001"),
            (0.0001, "0.0001"),
            (0.00001, "1e-05"),
            (1.2e-5, "1.2e-05"),
            (1e-7, "1e-07"),
            (2.1e11, "210000000000.0"),
            (1e14, "100000000000000.0"),
            (123_456_789_012_345.0, "123456789012345.0"),
            // A single digit at 10^15 is past the fixed-point window.
            (1e15, "1e+15"),
            (1e16, "1e+16"),
            (2.5e16, "2.5e+16"),
            (1e100, "1e+100"),
            (5e-324, "5e-324"),
            (f64::MAX, "1.7976931348623157e+308"),
        ];
        for (value, text) in cases {
            assert_eq!(format(value), text, "{value:e}");
        }
    }

    #[test]
    fn grisu2_digits_are_not_always_the_shortest() {
        // Reference outputs where Grisu2 emits more digits than the shortest spelling.
        let cases: [(u64, &str); 5] = [
            (0x436c_f2a7_38bc_3f9a, "6.5184794985757904e+16"),
            (0x4360_0bd3_e8f9_30a0, "3.6132835216164096e+16"),
            (0xc35f_eae0_87f5_f1ca, "-3.5935897410586408e+16"),
            (0xc361_e67b_4189_74b8, "-4.0307933271795136e+16"),
            (0xd037_e73e_2b4c_4a87, "-2.7678121638309208e+78"),
        ];
        for (bits, text) in cases {
            let value = f64::from_bits(bits);
            assert_eq!(format(value), text);
            // Still exact on read-back, and longer than the shortest form.
            assert_eq!(text.parse::<f64>().unwrap(), value);
            let shortest = format!("{value:e}");
            let mantissa = |s: &str| {
                s.trim_start_matches('-')
                    .split('e')
                    .next()
                    .unwrap()
                    .replace('.', "")
                    .len()
            };
            assert!(mantissa(text) > mantissa(&shortest), "{shortest}");
        }
    }

    #[test]
    fn digits_round_trip() {
        // Grisu2 digits always read back to the same double.
        let mut state = 0x9E37_79B9_7F4A_7C15u64;
        for _ in 0..200_000 {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            let value = f64::from_bits(state);
            if !value.is_finite() {
                continue;
            }
            let text = format(value);
            assert_eq!(
                text.parse::<f64>().unwrap().to_bits(),
                value.to_bits(),
                "{text}"
            );
        }
    }
}
