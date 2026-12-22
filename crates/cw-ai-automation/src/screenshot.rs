//! The `screenshot` Read query (§3.10): the graphics-view seam, the std-only PNG
//! encoder and the std-only base64 encoder.
//!
//! Steps (§3.10): take the active graphics view; when `direction` is given and is not
//! `current`, rotate the camera to that direction, capture, then restore the previous
//! camera; capture at `width` × `height` (default: the canvas size) with the
//! anti-aliasing and transparent-background flags (both default true); encode the
//! captured pixels. The result is
//! `{"type": "image", "mimeType": "image/png", "base64Data": "<base64>"}`; the
//! assistant upload is cloud and excluded.

use serde_json::{Value, json};

/// The `type` value of the returned image entry (§3.10).
pub const IMAGE_TYPE: &str = "image";
/// The `mimeType` value of the returned image entry (§3.10).
pub const MIME_TYPE: &str = "image/png";

/// The capture seam (§3.10): the graphics view the screenshot queries against. The
/// renderer lives outside this crate and implements the trait; the capture returns
/// RGBA pixels (8 bits per channel, alpha last).
pub trait GraphicsView {
    /// The current camera direction; `None` when the view does not report one.
    fn camera_direction(&self) -> Option<String>;

    /// Rotates the camera to the given direction (§3.10); `false` when the direction
    /// could not be set.
    fn set_camera_direction(&mut self, direction: &str) -> bool;

    /// The canvas size the width and height default to (§3.10).
    fn canvas_size(&self) -> (u32, u32);

    /// Captures `width` × `height` pixels with the two flags (§3.10).
    fn capture(
        &mut self,
        width: u32,
        height: u32,
        anti_aliasing: bool,
        transparent_background: bool,
    ) -> Vec<u8>;
}

/// The failure strings, in the order the checks run (§3.10): no graphics view; the
/// direction could not be set; the capture produced no image; the PNG could not be
/// written. There is no separate canvas check.
pub const FAILURE_CAUSES: [&str; 4] = [
    "no active graphics view: screenshots need the design workspace",
    "camera direction could not be set",
    "the screenshot capture failed",
    "the PNG buffer could not be written",
];

/// The smallest and largest width or height a capture takes (§3.10); requests outside
/// are clamped.
pub const SIZE_RANGE: (u32, u32) = (32, 4096);

/// Runs the `screenshot` query (§3.10): clamp the size, save the camera, set the
/// direction, capture, encode. The camera is restored after a direction failure, after
/// a capture or encode failure and after success. Returns the image entry or the error
/// string of the first failing step.
pub fn run(args: &Value, view: Option<&mut (dyn GraphicsView + 'static)>) -> Value {
    let Some(view) = view else {
        return error(FAILURE_CAUSES[0]);
    };
    let (canvas_w, canvas_h) = view.canvas_size();
    let size = |key: &str, default: u32| {
        let requested = args
            .get(key)
            .and_then(Value::as_u64)
            .unwrap_or_else(|| u64::from(default));
        u32::try_from(requested.clamp(u64::from(SIZE_RANGE.0), u64::from(SIZE_RANGE.1)))
            .expect("clamped into u32")
    };
    let width = size("width", canvas_w);
    let height = size("height", canvas_h);
    let anti_aliasing = args
        .get("antiAliasing")
        .and_then(Value::as_bool)
        .unwrap_or(true);
    let transparent = args
        .get("transparentBackground")
        .and_then(Value::as_bool)
        .unwrap_or(true);
    let previous = view.camera_direction();
    let direction = args
        .get("direction")
        .and_then(Value::as_str)
        .filter(|d| *d != "current");
    let restore = |view: &mut dyn GraphicsView| {
        if direction.is_some()
            && let Some(prev) = &previous
        {
            let _ = view.set_camera_direction(prev);
        }
    };
    if let Some(direction) = direction
        && !view.set_camera_direction(direction)
    {
        restore(view);
        return error(FAILURE_CAUSES[1]);
    }
    let pixels = view.capture(width, height, anti_aliasing, transparent);
    restore(view);
    let expected = usize::try_from(u64::from(width) * u64::from(height) * 4).unwrap_or(usize::MAX);
    if pixels.len() != expected {
        return error(FAILURE_CAUSES[2]);
    }
    json!({
        "type": IMAGE_TYPE,
        "mimeType": MIME_TYPE,
        "base64Data": base64::encode(&png::encode(width, height, &pixels)),
    })
}

fn error(message: impl Into<String>) -> Value {
    json!({"error": message.into()})
}

// =================================================================== PNG (§3.10)

/// The std-only PNG encoder: zlib stored blocks, colour type 6 (RGBA, 8 bits per
/// channel). The filter byte of every scanline is 0 (None).
pub mod png {
    /// The 8-byte PNG signature (§3.10 image parity compares it exactly).
    pub const SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];

    /// Encodes RGBA pixels (8 bits per channel, alpha last) into a PNG file (§3.10).
    #[must_use]
    pub fn encode(width: u32, height: u32, rgba: &[u8]) -> Vec<u8> {
        let mut out = Vec::with_capacity(SIGNATURE.len() + 256 + rgba.len());
        out.extend_from_slice(&SIGNATURE);
        // IHDR: width, height, 8-bit depth, colour type 6 (RGBA).
        let mut ihdr = Vec::with_capacity(13);
        ihdr.extend_from_slice(&width.to_be_bytes());
        ihdr.extend_from_slice(&height.to_be_bytes());
        ihdr.push(8);
        ihdr.push(6);
        ihdr.extend_from_slice(&[0, 0, 0]);
        chunk(&mut out, b"IHDR", &ihdr);
        // The raw scanlines: a zero filter byte (None) before every row.
        let row_bytes = usize::try_from(width).unwrap_or(0).saturating_mul(4);
        let mut raw = Vec::with_capacity(
            row_bytes
                .saturating_add(1)
                .saturating_mul(usize::try_from(height).unwrap_or(0)),
        );
        for y in 0..height {
            raw.push(0); // filter: None.
            let start = usize::try_from(y).unwrap_or(0).saturating_mul(row_bytes);
            raw.extend_from_slice(rgba.get(start..start + row_bytes).unwrap_or(&[]));
        }
        // IDAT: one zlib stream of stored blocks over the raw scanlines.
        let mut stream =
            Vec::with_capacity(raw.len() + 8 + raw.len().div_ceil(65_535).saturating_mul(5));
        stream.push(0x78);
        stream.push(0x01); // CMF, FLG: deflate, no preset dictionary, fastest level.
        let mut pos = 0;
        while pos < raw.len() {
            let n = (raw.len() - pos).min(65_535);
            let last = pos + n >= raw.len();
            stream.push(u8::from(last));
            stream.extend_from_slice(&(n as u16).to_le_bytes());
            stream.extend_from_slice(&(u16::MAX - n as u16).to_le_bytes());
            stream.extend_from_slice(&raw[pos..pos + n]);
            pos += n;
        }
        stream.extend_from_slice(&adler32(&raw).to_be_bytes());
        chunk(&mut out, b"IDAT", &stream);
        chunk(&mut out, b"IEND", &[]);
        out
    }

    /// Writes one PNG chunk: length, type, data, CRC over type and data.
    fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
        out.extend_from_slice(&(data.len() as u32).to_be_bytes());
        out.extend_from_slice(kind);
        out.extend_from_slice(data);
        let mut buf = Vec::with_capacity(kind.len() + data.len());
        buf.extend_from_slice(kind);
        buf.extend_from_slice(data);
        out.extend_from_slice(&crc32(&buf).to_be_bytes());
    }

    /// The CRC32 (polynomial 0xEDB88320, reflected) of the buffer.
    pub fn crc32(data: &[u8]) -> u32 {
        let mut table = [0u32; 256];
        for (i, slot) in table.iter_mut().enumerate() {
            let mut c = i as u32;
            for _ in 0..8 {
                c = if c & 1 != 0 {
                    0xEDB88320 ^ (c >> 1)
                } else {
                    c >> 1
                };
            }
            *slot = c;
        }
        let mut crc = 0xFFFF_FFFFu32;
        for b in data {
            crc = table[((crc ^ u32::from(*b)) & 0xFF) as usize] ^ (crc >> 8);
        }
        crc ^ 0xFFFF_FFFF
    }

    /// The Adler32 of the buffer, big-endian in the zlib stream.
    pub fn adler32(data: &[u8]) -> u32 {
        let mut a = 1u32;
        let mut b = 0u32;
        for x in data {
            a = (a + u32::from(*x)) % 65_521;
            b = (b + a) % 65_521;
        }
        (b << 16) | a
    }
}

// =================================================================== base64 (§3.10)

/// The std-only base64 encoder (RFC 4648 alphabet, `=` padding).
pub mod base64 {
    const ALPHABET: [u8; 64] = *b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

    /// Encodes the bytes into base64 text with `=` padding.
    #[must_use]
    pub fn encode(data: &[u8]) -> String {
        let mut out = String::with_capacity(data.len().div_ceil(3) * 4);
        for chunk in data.chunks(3) {
            let b = [
                chunk[0],
                *chunk.get(1).unwrap_or(&0),
                *chunk.get(2).unwrap_or(&0),
            ];
            let n = u32::from(b[0]) << 16 | u32::from(b[1]) << 8 | u32::from(b[2]);
            out.push(char::from(ALPHABET[(n >> 18) as usize & 0x3F]));
            out.push(char::from(ALPHABET[(n >> 12) as usize & 0x3F]));
            out.push(if chunk.len() > 1 {
                char::from(ALPHABET[(n >> 6) as usize & 0x3F])
            } else {
                '='
            });
            out.push(if chunk.len() > 2 {
                char::from(ALPHABET[n as usize & 0x3F])
            } else {
                '='
            });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;

    struct FakeView {
        direction: RefCell<Option<String>>,
        set_ok: bool,
        canvas: (u32, u32),
        capture_ok: bool,
        captures: Vec<(u32, u32, bool, bool)>,
    }

    impl FakeView {
        fn new() -> Self {
            Self {
                direction: RefCell::new(Some("Home".to_owned())),
                set_ok: true,
                canvas: (64, 48),
                capture_ok: true,
                captures: Vec::new(),
            }
        }
    }

    impl GraphicsView for FakeView {
        fn camera_direction(&self) -> Option<String> {
            self.direction.borrow().clone()
        }
        fn set_camera_direction(&mut self, direction: &str) -> bool {
            if self.set_ok {
                *self.direction.borrow_mut() = Some(direction.to_owned());
            }
            self.set_ok
        }
        fn canvas_size(&self) -> (u32, u32) {
            self.canvas
        }
        fn capture(&mut self, width: u32, height: u32, aa: bool, tb: bool) -> Vec<u8> {
            self.captures.push((width, height, aa, tb));
            if self.capture_ok {
                vec![200; width as usize * height as usize * 4]
            } else {
                Vec::new()
            }
        }
    }

    #[test]
    fn no_view_errors_first() {
        let value = run(&json!({}), None);
        assert_eq!(value["error"], FAILURE_CAUSES[0]);
    }

    #[test]
    fn defaults_use_the_canvas_size_and_true_flags() {
        let mut view = FakeView::new();
        let value = run(&json!({"queryType": "screenshot"}), Some(&mut view));
        assert_eq!(value["type"], "image");
        assert_eq!(value["mimeType"], "image/png");
        assert_eq!(view.captures, vec![(64, 48, true, true)]);
        assert!(value["base64Data"].as_str().unwrap().len() > 4);
    }

    #[test]
    fn explicit_size_is_clamped_and_flags_pass_through() {
        let mut view = FakeView::new();
        let value = run(
            &json!({
                "width": 8, "height": 5000, "antiAliasing": false, "transparentBackground": false
            }),
            Some(&mut view),
        );
        assert_eq!(view.captures, vec![(32, 4096, false, false)]);
        assert!(value.get("error").is_none());
        let value = run(&json!({"width": 100, "height": 4096}), Some(&mut view));
        assert!(value.get("error").is_none());
        assert_eq!(view.captures[1], (100, 4096, true, true));
    }

    #[test]
    fn directional_capture_restores_the_camera() {
        let mut view = FakeView::new();
        let value = run(&json!({"direction": "Front"}), Some(&mut view));
        assert!(value.get("error").is_none());
        // The camera was rotated, then restored to the previous direction.
        assert_eq!(view.camera_direction().as_deref(), Some("Home"));
    }

    #[test]
    fn current_direction_does_not_rotate() {
        let mut view = FakeView::new();
        let value = run(&json!({"direction": "current"}), Some(&mut view));
        assert!(value.get("error").is_none());
        assert_eq!(view.camera_direction().as_deref(), Some("Home"));
    }

    #[test]
    fn failed_direction_set_errors() {
        let mut view = FakeView::new();
        view.set_ok = false;
        let value = run(&json!({"direction": "Front"}), Some(&mut view));
        assert_eq!(value["error"], FAILURE_CAUSES[1]);
        assert!(view.captures.is_empty());
    }

    #[test]
    fn failed_capture_errors_and_restores_the_camera() {
        let mut view = FakeView::new();
        view.capture_ok = false;
        let value = run(&json!({"direction": "Front"}), Some(&mut view));
        assert_eq!(value["error"], FAILURE_CAUSES[2]);
        assert_eq!(view.camera_direction().as_deref(), Some("Home"));
    }

    #[test]
    fn png_signature_and_colour_type() {
        let rgba = vec![0u8; 4 * 2 * 3];
        let png = png::encode(2, 3, &rgba);
        assert_eq!(&png[..8], &png::SIGNATURE);
        // IHDR follows the signature: length 13, then the type.
        assert_eq!(&png[8..12], 13u32.to_be_bytes());
        assert_eq!(&png[12..16], b"IHDR");
        // Width 2, height 3, depth 8, colour type 6.
        assert_eq!(&png[16..20], 2u32.to_be_bytes());
        assert_eq!(&png[20..24], 3u32.to_be_bytes());
        assert_eq!(png[24], 8);
        assert_eq!(png[25], 6);
        // The CRC of the IHDR chunk covers type and data.
        let mut expected = Vec::new();
        expected.extend_from_slice(b"IHDR");
        expected.extend_from_slice(&png[16..29]);
        assert_eq!(&png[29..33], &png::crc32(&expected).to_be_bytes());
    }

    #[test]
    fn base64_known_vectors() {
        assert_eq!(base64::encode(b""), "");
        assert_eq!(base64::encode(b"f"), "Zg==");
        assert_eq!(base64::encode(b"fo"), "Zm8=");
        assert_eq!(base64::encode(b"foo"), "Zm9v");
        assert_eq!(base64::encode(b"foob"), "Zm9vYg==");
        assert_eq!(base64::encode(b"fooba"), "Zm9vYmE=");
        assert_eq!(base64::encode(b"foobar"), "Zm9vYmFy");
        // The binary vector from the RFC.
        assert_eq!(base64::encode(&[0x00, 0x01, 0x02]), "AAEC");
        assert_eq!(
            base64::encode(b"any carnal pleasure"),
            "YW55IGNhcm5hbCBwbGVhc3VyZQ=="
        );
        assert_eq!(
            base64::encode(b"any carnal pleasure."),
            "YW55IGNhcm5hbCBwbGVhc3VyZS4="
        );
    }

    #[test]
    fn png_crc_and_adler_vectors() {
        // The CRC32 of "123456789" is 0xCBF43926.
        assert_eq!(png::crc32(b"123456789"), 0xCBF4_3926);
        // The Adler32 of "Wikipedia" is 0x11E60398 (A = 1 + sum of bytes = 920).
        assert_eq!(png::adler32(b"Wikipedia"), 0x11E6_0398);
        // The Adler32 of the empty buffer is 1 (A = 1, B = 0).
        assert_eq!(png::adler32(b""), 1);
    }

    #[test]
    fn png_stored_blocks_round_trip_shape() {
        // One 3x2 image: the raw scanlines carry a zero filter byte per row.
        let rgba = vec![7u8; 3 * 2 * 4];
        let png = png::encode(3, 2, &rgba);
        // The IDAT chunk holds the zlib stream: 0x78 0x01, stored blocks, Adler32.
        let idat = find_chunk(&png, b"IDAT").expect("IDAT chunk");
        assert_eq!(idat[0], 0x78);
        assert_eq!(idat[1], 0x01);
        // The raw length is (3*4 + 1) per row over 2 rows: one stored block.
        let raw_len = (3 * 4 + 1) * 2;
        assert!(raw_len <= 65_535);
        assert_eq!(idat[2], 1); // BFINAL: the single block is the last.
        assert_eq!(u16::from_le_bytes([idat[3], idat[4]]), raw_len as u16);
        // The scanlines: a zero filter byte before every row of constant pixels. Each
        // row carries `width * 4` pixel bytes, so slice the image per scanline.
        let mut raw = Vec::new();
        let row_bytes = 3 * 4;
        for row in 0..2 {
            raw.push(0);
            let start = row * row_bytes;
            raw.extend_from_slice(&rgba[start..start + row_bytes]);
        }
        assert_eq!(&idat[7..7 + raw_len], &raw[..]);
        // The Adler32 trailer matches the raw scanlines.
        let trailer = u32::from_be_bytes([
            idat[7 + raw_len],
            idat[8 + raw_len],
            idat[9 + raw_len],
            idat[10 + raw_len],
        ]);
        assert_eq!(trailer, png::adler32(&raw));
        assert_eq!(idat.len(), 2 + 5 + raw_len + 4);
    }

    fn find_chunk(png: &[u8], kind: &[u8; 4]) -> Option<Vec<u8>> {
        let mut i = 8;
        while i + 8 <= png.len() {
            let len = u32::from_be_bytes([png[i], png[i + 1], png[i + 2], png[i + 3]]) as usize;
            if &png[i + 4..i + 8] == kind {
                return Some(png[i + 8..i + 8 + len].to_vec());
            }
            i += 12 + len;
        }
        None
    }
}
