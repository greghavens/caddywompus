//! The image files the render process writes: the 8-bit image built from the finished
//! framebuffer and its PNG, JPEG and TIFF encodings, plus the resampled preview and
//! thumbnail.

pub mod jpeg;
pub mod png;
pub mod resample;
pub mod tiff;
mod zlib;

use super::rendering::{ImageFormat, framebuffer_to_scanlines};

/// An 8-bit image stored bottom row first with blue-green-red(-alpha) pixels, as the
/// framebuffer conversion produces it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Dib {
    /// Width (px).
    pub width: u32,
    /// Height (px).
    pub height: u32,
    /// Whether pixels carry alpha (4 bytes) or not (3 bytes).
    pub alpha: bool,
    /// The pixels, row 0 at the bottom, rows packed without padding.
    pub bits: Vec<u8>,
}

impl Dib {
    /// The image of an RGBA float framebuffer (row 0 at the bottom).
    #[must_use]
    pub fn from_framebuffer(rgba: &[f32], width: u32, height: u32, alpha: bool) -> Self {
        Self {
            width,
            height,
            alpha,
            bits: framebuffer_to_scanlines(rgba, width as usize, height as usize, alpha),
        }
    }

    /// A black image.
    #[must_use]
    pub fn black(width: u32, height: u32, alpha: bool) -> Self {
        let channels = if alpha { 4 } else { 3 };
        Self {
            width,
            height,
            alpha,
            bits: vec![0; width as usize * height as usize * channels],
        }
    }

    /// Bytes per pixel.
    #[must_use]
    pub const fn channels(&self) -> usize {
        if self.alpha { 4 } else { 3 }
    }

    /// Stored row `y` (0 = bottom).
    #[must_use]
    pub fn row(&self, y: usize) -> &[u8] {
        let n = self.width as usize * self.channels();
        &self.bits[y * n..(y + 1) * n]
    }

    /// The pixel at column `x` of stored row `y`.
    #[must_use]
    pub fn pixel(&self, x: usize, y: usize) -> &[u8] {
        let c = self.channels();
        &self.row(y)[x * c..x * c + c]
    }
}

/// Encodes an image in a format.
#[must_use]
pub fn encode(dib: &Dib, format: ImageFormat) -> Vec<u8> {
    match format {
        ImageFormat::Png => png::encode(dib),
        ImageFormat::Jpeg => jpeg::encode(dib),
        ImageFormat::Tiff => tiff::encode(dib),
    }
}

/// As [`encode`], for an image whose colours are not multiplied by their alpha.
#[must_use]
pub fn encode_straight(dib: &Dib, format: ImageFormat) -> Vec<u8> {
    match format {
        ImageFormat::Tiff => tiff::encode_straight(dib),
        other => encode(dib, other),
    }
}

#[cfg(test)]
mod tests;
