//! Byte-addressed working blocks of the shape nester.
//!
//! The nester keeps its state in a handful of large fixed-layout blocks whose arrays overlap
//! and are indexed with the same offsets everywhere. Keeping them as raw bytes with typed
//! accessors makes every read and write land exactly where the layout puts it, including the
//! deliberate overlaps.

/// One fixed-size working block.
#[derive(Clone)]
pub(crate) struct Block {
    bytes: Vec<u8>,
}

impl Block {
    /// A zeroed block of `len` bytes.
    pub(crate) fn new(len: usize) -> Self {
        Self {
            bytes: vec![0; len],
        }
    }

    fn at<const N: usize>(&self, off: isize) -> [u8; N] {
        let o = usize::try_from(off).expect("block offset");
        self.bytes[o..o + N].try_into().expect("block range")
    }

    fn put<const N: usize>(&mut self, off: isize, v: [u8; N]) {
        let o = usize::try_from(off).expect("block offset");
        self.bytes[o..o + N].copy_from_slice(&v);
    }

    /// A block holding `src`, zero-padded or cut to `len` bytes.
    pub(crate) fn from_raw(src: &[u8], len: usize) -> Self {
        let mut bytes = src.to_vec();
        bytes.resize(len, 0);
        Self { bytes }
    }

    /// The `f32` at byte `off`.
    pub(crate) fn f(&self, off: isize) -> f32 {
        f32::from_le_bytes(self.at(off))
    }

    /// Stores an `f32` at byte `off`.
    pub(crate) fn set_f(&mut self, off: isize, v: f32) {
        self.put(off, v.to_le_bytes());
    }

    /// The `i32` at byte `off`.
    pub(crate) fn i(&self, off: isize) -> i32 {
        i32::from_le_bytes(self.at(off))
    }

    /// Stores an `i32` at byte `off`.
    pub(crate) fn set_i(&mut self, off: isize, v: i32) {
        self.put(off, v.to_le_bytes());
    }

    /// The `i16` at byte `off`.
    pub(crate) fn h(&self, off: isize) -> i16 {
        i16::from_le_bytes(self.at(off))
    }

    /// Stores an `i16` at byte `off`.
    pub(crate) fn set_h(&mut self, off: isize, v: i16) {
        self.put(off, v.to_le_bytes());
    }

    /// The byte at `off`.
    pub(crate) fn b(&self, off: isize) -> u8 {
        self.at::<1>(off)[0]
    }

    /// Stores a byte at `off`.
    pub(crate) fn set_b(&mut self, off: isize, v: u8) {
        self.put(off, [v]);
    }

    /// The `f64` at byte `off`.
    pub(crate) fn d(&self, off: isize) -> f64 {
        f64::from_le_bytes(self.at(off))
    }

    /// Stores an `f64` at byte `off`.
    pub(crate) fn set_d(&mut self, off: isize, v: f64) {
        self.put(off, v.to_le_bytes());
    }

    /// Copies `n` bytes from `src` to `dst` (regions may overlap).
    pub(crate) fn copy(&mut self, dst: isize, src: isize, n: usize) {
        let d = usize::try_from(dst).expect("block offset");
        let s = usize::try_from(src).expect("block offset");
        self.bytes.copy_within(s..s + n, d);
    }

    /// The raw bytes (comparison tooling).
    #[allow(dead_code)]
    pub(crate) fn raw(&self) -> &[u8] {
        &self.bytes
    }
}

/// Approximate equality used throughout: `|a - b| <= tol`.
pub(crate) fn near(a: f32, b: f32, tol: f32) -> bool {
    (a - b).abs() <= tol
}
