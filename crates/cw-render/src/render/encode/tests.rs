//! Encoder tests. With `CW_TEST_RENDER_DIR` pointing at a directory of images written by
//! the reference render process (`*.png`, `*.tiff`, and `*.jpg` next to a `.tiff` and a
//! `.png` of the same render), every image is decoded and re-encoded and must come out
//! byte-identical.

use std::path::{Path, PathBuf};

use super::{Dib, jpeg, png as png_enc, resample, tiff as tiff_enc};

fn gradient(width: u32, height: u32, alpha: bool) -> Dib {
    let c = if alpha { 4 } else { 3 };
    let mut bits = Vec::new();
    for y in 0..height {
        for x in 0..width {
            let v = [
                (x * 7 + y * 3) as u8,
                (x * 2 + y * 5) as u8,
                ((x ^ y) * 9) as u8,
                (x + y) as u8,
            ];
            bits.extend_from_slice(&v[..c]);
        }
    }
    Dib {
        width,
        height,
        alpha,
        bits,
    }
}

/// Decodes a PNG into a bottom-up BGR(A) image.
fn decode_png(bytes: &[u8]) -> Dib {
    let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut reader = decoder.read_info().unwrap();
    let mut buf = vec![0; reader.output_buffer_size().unwrap()];
    let info = reader.next_frame(&mut buf).unwrap();
    let alpha = info.color_type == png::ColorType::Rgba;
    from_top_down_rgb(&buf[..info.buffer_size()], info.width, info.height, alpha)
}

fn from_top_down_rgb(buf: &[u8], width: u32, height: u32, alpha: bool) -> Dib {
    let c = if alpha { 4 } else { 3 };
    let row = width as usize * c;
    let mut bits = Vec::with_capacity(buf.len());
    for y in (0..height as usize).rev() {
        for px in buf[y * row..(y + 1) * row].chunks(c) {
            bits.extend_from_slice(&[px[2], px[1], px[0]]);
            if alpha {
                bits.push(px[3]);
            }
        }
    }
    Dib {
        width,
        height,
        alpha,
        bits,
    }
}

fn decode_tiff(bytes: &[u8]) -> Dib {
    let mut d = tiff::decoder::Decoder::new(std::io::Cursor::new(bytes)).unwrap();
    let (w, h) = d.dimensions().unwrap();
    let alpha = matches!(d.colortype().unwrap(), tiff::ColorType::RGBA(8));
    let tiff::decoder::DecodingResult::U8(buf) = d.read_image().unwrap() else {
        panic!("not an 8-bit image");
    };
    from_top_down_rgb(&buf, w, h, alpha)
}

#[test]
fn png_round_trips() {
    for alpha in [false, true] {
        let img = gradient(37, 19, alpha);
        assert_eq!(decode_png(&png_enc::encode(&img)), img);
    }
}

#[test]
fn tiff_files_tell_which_alpha_they_carry() {
    let tag = |bytes: &[u8]| {
        let half = |i: usize| u16::from_le_bytes([bytes[i], bytes[i + 1]]);
        let dir = u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]) as usize;
        (0..usize::from(half(dir)))
            .map(|k| dir + 2 + 12 * k)
            .find(|e| half(*e) == 338)
            .map(|e| half(e + 8))
    };
    let img = gradient(9, 5, true);
    assert_eq!(tag(&tiff_enc::encode(&img)), Some(1));
    assert_eq!(tag(&tiff_enc::encode_straight(&img)), Some(2));
    assert_eq!(decode_tiff(&tiff_enc::encode_straight(&img)), img);
    assert_eq!(
        tag(&tiff_enc::encode_straight(&gradient(9, 5, false))),
        None
    );
}

#[test]
fn tiff_round_trips() {
    for (w, h) in [(37, 19), (1500, 9)] {
        let img = gradient(w, h, false);
        assert_eq!(decode_tiff(&tiff_enc::encode(&img)), img);
    }
    let img = gradient(30, 300, true);
    assert_eq!(decode_tiff(&tiff_enc::encode(&img)), img);
}

#[test]
fn jpeg_layout() {
    let img = gradient(45, 23, false);
    let bytes = jpeg::encode(&img);
    assert_eq!(&bytes[..4], &[0xff, 0xd8, 0xff, 0xe0]);
    assert_eq!(&bytes[bytes.len() - 2..], &[0xff, 0xd9]);
    // Luminance table at quality 75 starts 8, 6, 6, 7 in zigzag order.
    let dqt = bytes.windows(2).position(|w| w == [0xff, 0xdb]).unwrap();
    assert_eq!(&bytes[dqt + 5..dqt + 9], &[8, 6, 6, 7]);
}

#[test]
fn resample_keeps_flat_images_flat() {
    let img = Dib {
        width: 50,
        height: 40,
        alpha: false,
        bits: vec![77; 50 * 40 * 3],
    };
    let out = resample::rescale(&img, (5, 0, 40, 40), 16, 16);
    assert!(out.bits.iter().all(|&v| v == 77));
    assert_eq!((out.width, out.height), (16, 16));
}

fn reference_dir() -> Option<PathBuf> {
    std::env::var_os("CW_TEST_RENDER_DIR").map(PathBuf::from)
}

fn files(dir: &Path, ext: &str) -> Vec<PathBuf> {
    let mut v: Vec<PathBuf> = std::fs::read_dir(dir)
        .unwrap()
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|e| e == ext))
        .collect();
    v.sort();
    v
}

#[test]
fn reference_images_reencode_byte_identically() {
    let Some(dir) = reference_dir() else {
        return;
    };
    let mut checked = 0;
    for p in files(&dir, "png") {
        let bytes = std::fs::read(&p).unwrap();
        // Viewport captures come from another writer; render outputs carry the 72-dpi chunk.
        if !bytes.windows(4).any(|w| w == b"pHYs") {
            continue;
        }
        assert_eq!(
            png_enc::encode(&decode_png(&bytes)),
            bytes,
            "{}",
            p.display()
        );
        checked += 1;
    }
    for p in files(&dir, "tiff") {
        let bytes = std::fs::read(&p).unwrap();
        let img = decode_tiff(&bytes);
        assert_eq!(tiff_enc::encode(&img), bytes, "{}", p.display());
        checked += 1;
        // The JPEG of the same render: only comparable when that render is known to repeat
        // exactly, shown by a PNG of it decoding to the TIFF's pixels.
        let jpg = p.with_extension("jpg");
        let png_twin = p.with_extension("png");
        let same_pixels =
            png_twin.is_file() && decode_png(&std::fs::read(&png_twin).unwrap()) == img;
        if jpg.is_file() && same_pixels {
            let reference = std::fs::read(&jpg).unwrap();
            let ours = jpeg::encode(&img);
            assert_eq!(ours, reference, "{}", jpg.display());
            checked += 1;
        }
    }
    assert!(checked > 0, "no reference images in {}", dir.display());
}
