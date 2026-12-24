//! Random numbers of the ray tracer.
//!
//! Every pixel sample owns a stream derived from the render seed, the pixel and the sample
//! number, so the image does not depend on how the work is split between threads.

/// A PCG32 generator (XSH-RR output, 64-bit state).
#[derive(Clone, Debug)]
pub struct Rng {
    state: u64,
    inc: u64,
}

const MULT: u64 = 6_364_136_223_846_793_005;

/// A 64-bit mix of one word (SplitMix64 finaliser).
#[must_use]
pub fn mix64(mut z: u64) -> u64 {
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

impl Rng {
    /// A generator for `stream` started from `seed`.
    #[must_use]
    pub fn new(seed: u64, stream: u64) -> Self {
        let mut r = Self {
            state: 0,
            inc: (stream << 1) | 1,
        };
        r.next_u32();
        r.state = r.state.wrapping_add(seed);
        r.next_u32();
        r
    }

    /// The stream of one pixel sample.
    #[must_use]
    pub fn for_sample(seed: u64, pixel: u64, sample: u64) -> Self {
        Self::new(
            mix64(seed ^ mix64(pixel)),
            mix64(sample.wrapping_add(pixel << 20)),
        )
    }

    /// The next 32 random bits.
    pub fn next_u32(&mut self) -> u32 {
        let old = self.state;
        self.state = old.wrapping_mul(MULT).wrapping_add(self.inc);
        #[allow(clippy::cast_possible_truncation)]
        let xorshifted = (((old >> 18) ^ old) >> 27) as u32;
        #[allow(clippy::cast_possible_truncation)]
        let rot = (old >> 59) as u32;
        xorshifted.rotate_right(rot)
    }

    /// A uniform number in [0, 1).
    pub fn next_f32(&mut self) -> f32 {
        // 24 random bits: every value is exact and below one.
        #[allow(clippy::cast_precision_loss)]
        let v = (self.next_u32() >> 8) as f32;
        v * (1.0 / 16_777_216.0)
    }

    /// Two uniform numbers in [0, 1).
    pub fn next_2d(&mut self) -> (f32, f32) {
        (self.next_f32(), self.next_f32())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn streams_are_reproducible_and_distinct() {
        let mut a = Rng::for_sample(7, 3, 1);
        let mut b = Rng::for_sample(7, 3, 1);
        let mut c = Rng::for_sample(7, 3, 2);
        let xa: Vec<u32> = (0..8).map(|_| a.next_u32()).collect();
        let xb: Vec<u32> = (0..8).map(|_| b.next_u32()).collect();
        let xc: Vec<u32> = (0..8).map(|_| c.next_u32()).collect();
        assert_eq!(xa, xb);
        assert_ne!(xa, xc);
    }

    #[test]
    fn uniform_in_unit_interval() {
        let mut r = Rng::new(1, 1);
        let mut sum = 0.0f64;
        for _ in 0..100_000 {
            let v = r.next_f32();
            assert!((0.0..1.0).contains(&v));
            sum += f64::from(v);
        }
        assert!((sum / 100_000.0 - 0.5).abs() < 0.01);
    }
}
