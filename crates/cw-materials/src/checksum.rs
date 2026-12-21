//! The noncryptographic lookup3-variant checksum used by SPD containers.
//!
//! Transcribed from the SPD translator's hash routine (the hash the translator calls
//! for every stored segment and for the compressed index). It is *not* the canonical
//! `hashlittle2` from lookup3.c: the mix is a rotate-based chain over three accumulators with
//! unusual initialization (`0xdeadbeef + len + seed1`, then `+ seed2` on top), and the tail
//! switch adds partial little-endian words per accumulator instead of the canonical tail.
//!
//! The function takes the two seeds through the output pointers (the caller pre-loads them):
//! Fusion's call sites seed the primary with 33 and the secondary with 0. The result is
//! combined with the primary output as the high word and the secondary as the low word.
//!
//! The original code branches on the data pointer's alignment (aligned loads vs. byte-wise
//! word assembly, and different tail code shapes), but both branches assemble the same
//! little-endian words and apply the same accumulator updates, so the result depends only on
//! the bytes — the single-path implementation below is byte-equivalent. One edge case differs
//! nowhere observable in practice: a length that is a nonzero multiple of 12 leaves `r == 0`,
//! and both branches then write the accumulators directly, skipping the finalization chain.

/// Primary seed supplied at Fusion's hash call sites (the `0x21` written before each call).
pub const PRIMARY_SEED: u32 = 33;

/// Secondary seed supplied at Fusion's hash call sites (always zero).
pub const SECONDARY_SEED: u32 = 0;

/// The initialization constant: `0xdeadbeef` (as a signed word, `-0x21524111`).
const MAGIC: u32 = 0xdead_beef;

/// Hash `data` with the given seeds; returns `(primary << 32) | secondary`.
///
/// `seed1` is mixed into the first accumulator together with the length and `MAGIC`; `seed2`
/// is added on top of that result.
pub fn hashlittle2(data: &[u8], seed1: u32, seed2: u32) -> u64 {
    let len = data.len() as u64;
    // u5/u6/u8 below follow the reference implementation's register names: u5 = a, u6 = b, u8 = c.
    let mut a = MAGIC.wrapping_add(len as u32).wrapping_add(seed1);
    let mut b = a.wrapping_add(seed2);
    let mut c = a;

    let mut k = 0usize;
    if len > 12 {
        let nblocks = (len - 13) / 12 + 1;
        for _ in 0..nblocks {
            let w0 = word(data, k);
            let w1 = word(data, k + 4);
            let w2 = word(data, k + 8);
            b = b.wrapping_add(w2);
            let i7 = b.wrapping_add(a).wrapping_add(w1);
            c = b.rotate_left(4) ^ w0.wrapping_sub(b).wrapping_add(c);
            let i9 = c.wrapping_add(i7);
            c = c.rotate_left(6) ^ a.wrapping_add(w1).wrapping_sub(c);
            let i2 = c.wrapping_add(i9);
            c = c.rotate_left(8) ^ i7.wrapping_sub(c);
            let i7n = c.wrapping_add(i2);
            a = c.rotate_left(16) ^ i9.wrapping_sub(c);
            c = a.wrapping_add(i7n);
            b = a.rotate_right(13) ^ i2.wrapping_sub(a);
            a = b.wrapping_add(c);
            b = b.rotate_left(4) ^ i7n.wrapping_sub(b);
            k += 12;
        }
    }
    let r = (len - k as u64) as usize;

    match r {
        // Both code paths write the accumulators straight out; no finalization.
        0 => return (b as u64) << 32 | a as u64,
        1..=3 => c = c.wrapping_add(partial(data, k, r)),
        4 => c = c.wrapping_add(word(data, k)),
        5..=7 => {
            a = a.wrapping_add(partial(data, k + 4, r - 4));
            c = c.wrapping_add(word(data, k));
        }
        8 => {
            a = a.wrapping_add(word(data, k + 4));
            c = c.wrapping_add(word(data, k));
        }
        9..=11 => {
            b = b.wrapping_add(partial(data, k + 8, r - 8));
            a = a.wrapping_add(word(data, k + 4));
            c = c.wrapping_add(word(data, k));
        }
        _ => {
            // r == 12
            b = b.wrapping_add(word(data, k + 8));
            a = a.wrapping_add(word(data, k + 4));
            c = c.wrapping_add(word(data, k));
        }
    }

    // Finalization chain (LAB_18009640e).
    b = (b ^ a).wrapping_sub(a.rotate_left(14));
    c = (b ^ c).wrapping_sub(b.rotate_left(11));
    a = (a ^ c).wrapping_sub(c.rotate_right(7));
    b = (b ^ a).wrapping_sub(a.rotate_left(16));
    c = (b ^ c).wrapping_sub(b.rotate_left(4));
    a = (a ^ c).wrapping_sub(c.rotate_left(14));
    b = (b ^ a).wrapping_sub(a.rotate_right(8));

    (b as u64) << 32 | a as u64
}

/// Hash `data` with Fusion's SPD seeds ([`PRIMARY_SEED`], [`SECONDARY_SEED`]).
pub fn checksum(data: &[u8]) -> u64 {
    hashlittle2(data, PRIMARY_SEED, SECONDARY_SEED)
}

/// Little-endian 32-bit word at `i` (caller guarantees `i + 4 <= data.len()`).
fn word(data: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(data[i..i + 4].try_into().unwrap())
}

/// Little-endian partial word of `n` (1..=3) bytes at `i`.
fn partial(data: &[u8], i: usize, n: usize) -> u32 {
    let mut v = 0u32;
    for j in 0..n {
        v |= (data[i + j] as u32) << (8 * j);
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic pseudo-random bytes (same generator the expected values were computed
    /// with), so the synthetic vectors below are reproducible without a fixture file.
    fn synthetic(len: usize) -> Vec<u8> {
        let mut state = 20261221u32;
        (0..len)
            .map(|_| {
                // xorshift32
                state ^= state << 13;
                state ^= state >> 17;
                state ^= state << 5;
                state
            })
            .map(|v| (v >> 8) as u8)
            .collect()
    }

    #[test]
    fn empty_input() {
        // r == 0 path: accumulators written straight out, no finalization.
        assert_eq!(
            checksum(&[]),
            0xdeadbf10deadbf10,
            "0xdeadbeef + 0 + 33 seeds both outputs identically"
        );
    }

    #[test]
    fn synthetic_vectors_all_tail_lengths() {
        // Expected values from the verified model; lengths 0..=25 cover every tail case
        // (r = 1..=12 plus multi-block remainders), 120/121 straddle the block boundary.
        let vectors: &[(usize, u64)] = &[
            (0, 0xdeadbf10deadbf10),
            (1, 0x32c6590c502100aa),
            (2, 0x4bf6af900fa17ab7),
            (3, 0xa6965af59c9583c1),
            (4, 0x4f8012877842d289),
            (5, 0x006373729fd91307),
            (6, 0x3dc4c08a815da0d6),
            (7, 0xfc900e93f6897235),
            (8, 0xeafe8384f16f8fda),
            (9, 0x14eeefa257c0b2b0),
            (10, 0x1de159fe5dc0d7a1),
            (11, 0xe4d3e2f5bf59d608),
            (12, 0x28f908ec7da85fb1),
            (13, 0x883459973f5b189e),
            (14, 0x6e109f2a526e89a1),
            (15, 0xe22cec90b6bfced1),
            (16, 0x5d6729db4cfdffaf),
            (17, 0x13054ea46c862414),
            (18, 0xa3a9b0fd7faa6924),
            (19, 0x1fed8962a6d4b1a7),
            (20, 0x6da417f226fd42d5),
            (21, 0x34db23a2605a5937),
            (22, 0x6edbe6bd164dd0fe),
            (23, 0x75e141d9fb076e2b),
            (24, 0x73fbdfe46019aeb9),
            (25, 0x1a9c33f30b2ade49),
            (120, 0x9e0614d7f3d7a454),
            (121, 0x62be227d7351a9a0),
            (221, 0xcb9fd16761bf19b2),
            (300, 0x414e3f7e9cddd26c),
        ];
        for &(len, expected) in vectors {
            assert_eq!(checksum(&synthetic(len)), expected, "len {len}");
        }
    }

    #[test]
    fn seed_variants() {
        let data = synthetic(221);
        assert_eq!(hashlittle2(&data, 0, 0), 0x91bc19841b90a655);
        assert_eq!(hashlittle2(&data, 1, 2), 0x67db6532ee18dffa);
        assert_eq!(
            hashlittle2(&data, 0xdead_beef, 0x1234_5678),
            0x13fc703713455f46
        );
        assert_eq!(hashlittle2(&data, 33, 33), 0x3d54cbbd81de0a69);
    }

    /// The 221-byte compressed index of `prism_library.spdc` as shipped, and the checksum the
    /// file's header records for it. This is a real Fusion output vector: it pins the whole
    /// algorithm (word order, tail handling, finalization, seed placement) end to end.
    #[test]
    fn prism_library_index_vector() {
        const PRISM_INDEX_HEX: &str = concat!(
            "789c8591d18ac32010459f9baf10dfb79a74d42998f45324db4c5aa135256697",
            "76bf7e55d85d285df23020f71e8639680ff7eb857dd21cfd145a5e6f2567148e",
            "d3e0c3a9e51fcbf886fcd05536de5232d0fd0f95ace65db5c90d85657eb0d05f",
            "a9e5cea5c015d6b96d5a9ea18d9dc6912d8f5b027c58e84433ef00ad4871a98f",
            "d17fd133a0f4ae69ac285da1865714800469ac187eb1731fcfcf546d767ba324",
            "2889660f8869941599cc0ee247e25fa1771ffad9535c714a2723ac68e553f4aa",
            "96961a9a352bd0a811920e2a83601498974ee55dbea4abaa6fdded9a93",
        );
        let bytes = hex_decode(PRISM_INDEX_HEX);
        assert_eq!(bytes.len(), 221);
        assert_eq!(checksum(&bytes), 4_164_216_954_690_883_059);
    }

    fn hex_decode(s: &str) -> Vec<u8> {
        (0..s.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
            .collect()
    }
}
