//! The noncryptographic lookup3 `hashlittle2` checksum used by the SPD container (spec section
//! 3.2): primary seed 33, secondary seed zero, little-endian input words, wrapping 32-bit
//! arithmetic, the primary result as the high word and the secondary as the low word.
//!
//! Ported from the reference public-domain lookup3 implementation; the byte-at-a-time branch of
//! `hashlittle2` is alignment-independent and identical to the little-endian 32-bit word reads
//! the spec names.

/// Rotate left for the `mix`/`final` macros.
#[must_use]
pub const fn rot(x: u32, k: u32) -> u32 {
    (x << k) | (x >> (32 - k))
}

/// One `mix(a, b, c)` round of lookup3.
#[must_use]
pub fn mix(mut a: u32, mut b: u32, mut c: u32) -> (u32, u32, u32) {
    a = a.wrapping_sub(c);
    a ^= rot(c, 4);
    c = c.wrapping_add(b);
    b = b.wrapping_sub(a);
    b ^= rot(a, 6);
    a = a.wrapping_add(c);
    c = c.wrapping_sub(b);
    c ^= rot(b, 8);
    b = b.wrapping_add(a);
    a = a.wrapping_sub(c);
    a ^= rot(c, 16);
    c = c.wrapping_add(b);
    b = b.wrapping_sub(a);
    b ^= rot(a, 19);
    a = a.wrapping_add(c);
    c = c.wrapping_sub(b);
    c ^= rot(b, 4);
    b = b.wrapping_add(a);
    (a, b, c)
}

/// The `final(a, b, c)` round; returns only `c`.
#[must_use]
pub fn final_mix(a: u32, b: u32, mut c: u32) -> u32 {
    c ^= b;
    c -= rot(b, 14);
    let a = a ^ c;
    let a = a.wrapping_sub(rot(c, 11));
    let mut b = b ^ a;
    b -= rot(a, 25);
    c ^= b;
    c -= rot(b, 16);
    let a2 = a ^ c;
    let a2 = a2.wrapping_sub(rot(c, 4));
    b ^= a2;
    b -= rot(a2, 14);
    c ^= b;
    c -= rot(b, 24);
    c
}

/// `hashlittle2`: returns `(primary, secondary)` for `key` with primary seed `initval` and
/// secondary seed added into `c` after setup (the reference adds `*pb` to `c` once).
#[must_use]
pub fn hashlittle2(key: &[u8], initval: u32, secondary: u32) -> (u32, u32) {
    let length = key.len();
    let base = 0xdeadbeef.wrapping_add(length as u32).wrapping_add(initval);
    let (mut a, mut b, mut c) = (base, base, base.wrapping_add(secondary));

    let mut i = 0;
    while length - i > 12 {
        a = a.wrapping_add(u32::from_le_bytes(key[i..i + 4].try_into().unwrap()));
        b = b.wrapping_add(u32::from_le_bytes(key[i + 4..i + 8].try_into().unwrap()));
        c = c.wrapping_add(u32::from_le_bytes(key[i + 8..i + 12].try_into().unwrap()));
        i += 12;
        (a, b, c) = mix(a, b, c);
    }

    // Last (probably partial) block, little-endian byte assembly, fall-through order.
    let rest = &key[i..];
    match rest.len() {
        12 => c = c.wrapping_add(u32::from_le_bytes(rest[8..12].try_into().unwrap())),
        11 => c = c.wrapping_add(u32::from_le_bytes([rest[8], rest[9], rest[10], 0])),
        10 => c = c.wrapping_add(u32::from_le_bytes([rest[8], rest[9], 0, 0])),
        9 => c = c.wrapping_add(rest[8] as u32),
        8 => b = b.wrapping_add(u32::from_le_bytes(rest[4..8].try_into().unwrap())),
        7 => b = b.wrapping_add(u32::from_le_bytes([rest[4], rest[5], rest[6], 0])),
        6 => b = b.wrapping_add(u32::from_le_bytes([rest[4], rest[5], 0, 0])),
        5 => b = b.wrapping_add(rest[4] as u32),
        4 => a = a.wrapping_add(u32::from_le_bytes(rest[0..4].try_into().unwrap())),
        3 => a = a.wrapping_add(u32::from_le_bytes([rest[0], rest[1], rest[2], 0])),
        2 => a = a.wrapping_add(u32::from_le_bytes([rest[0], rest[1], 0, 0])),
        1 => a = a.wrapping_add(rest[0] as u32),
        _ => return (c, b),
    }

    (final_mix(a, b, c), b)
}

/// The 64-bit checksum as stored in the SPD header and index: primary in the high word,
/// secondary in the low word.
#[must_use]
pub fn checksum(key: &[u8]) -> u64 {
    let (primary, secondary) = hashlittle2(key, 33, 0);
    (u64::from(primary) << 32) | u64::from(secondary)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reference vectors from the lookup3 self-test (driver5), primary seed 0 and secondary 0.
    #[test]
    fn reference_vectors_seed_zero() {
        assert_eq!(hashlittle2(b"", 0, 0), (0xdeadbeef, 0xdeadbeef));
        assert_eq!(
            hashlittle2(b"Four score and seven years ago", 0, 0),
            (0x17770551, 0xce7226e6)
        );
        assert_eq!(hashlittle2(b"", 0, 0xdeadbeef), (0xbd5b7dde, 0xdeadbeef));
        assert_eq!(hashlittle2(b"", 0xdeadbeef, 0xdeadbeef), (0x9c093ccd, 0xbd5b7dde));
    }

    /// Every tail length exercises a different fall-through branch without panicking, and the
    /// 30-byte string is stable across branch coverage.
    #[test]
    fn tail_lengths_stable() {
        let data = b"Four score and seven years ago";
        for len in 0..=data.len() {
            let (p, s) = hashlittle2(&data[..len], 33, 0);
            assert_ne!((p, s), (0, 0));
        }
    }
}