//! Raster images on sheets (drawing spec §19).
//!
//! Images are inserted and drawn; the API offers no way to list them. An image is copied into
//! the drawing when it is inserted, so the drawing does not depend on the source file
//! afterwards. PNG and JPEG files are supported.
//!
//! Size: an inserted image is `D * S` wide (drawing length units), `S` being the scale and
//! `D` the default insert width (58 mm on ISO drawings, 2.62007874015748 in on ASME
//! drawings), and as high as its pixel aspect ratio makes it. The position is the lower-left
//! corner, and the image turns about it by the rotation angle.

use std::sync::Arc;

use cw_math::{Point2, Vector2};
use serde::{Deserialize, Serialize};

use crate::drawing::{Drawing, SheetId};
use crate::enums::DrawingStandardTypes;
use crate::error::{DrawingError, DrawingResult};
use crate::render::{Primitive, SheetPicture, layers};

/// Default insert width of an image on ISO drawings (mm).
pub const ISO_IMAGE_WIDTH: f64 = 58.0;
/// Default insert width of an image on ASME drawings (inches).
pub const ASME_IMAGE_WIDTH: f64 = 2.620_078_740_157_48;

/// Input of an image insertion.
#[derive(Clone, Debug, PartialEq)]
pub struct ImageInsertInput {
    path: String,
    position: Point2,
    /// Scale (checked at insertion: must be positive).
    pub scale: f64,
    /// Rotation about the position (radians).
    pub rotation_angle: f64,
}

impl Default for ImageInsertInput {
    fn default() -> Self {
        Self {
            path: String::new(),
            position: Point2::ORIGIN,
            scale: 1.0,
            rotation_angle: 0.0,
        }
    }
}

impl ImageInsertInput {
    /// The image file path.
    #[must_use]
    pub fn image_file_path(&self) -> &str {
        &self.path
    }

    /// Sets the image file path; `None` is stored as empty.
    pub fn set_image_file_path(&mut self, path: Option<&str>) {
        self.path = path.unwrap_or_default().to_string();
    }

    /// The position (document unit).
    #[must_use]
    pub fn position(&self) -> Point2 {
        self.position
    }

    /// Sets the position; `None` is refused.
    pub fn set_position(&mut self, p: Option<Point2>) -> DrawingResult<()> {
        self.position = p.ok_or_else(|| DrawingError::bad_call("the image position is missing"))?;
        Ok(())
    }
}

/// An image placed on a sheet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SheetImage {
    /// The encoded file content.
    #[serde(with = "crate::serde_util::arc_bytes")]
    pub(crate) data: Arc<Vec<u8>>,
    /// Lower-left corner (paper mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) origin: Point2,
    /// Image x-axis on the sheet (full width, mm).
    #[serde(with = "crate::serde_util::v2")]
    pub(crate) u: Vector2,
    /// Image y-axis on the sheet (full height, mm).
    #[serde(with = "crate::serde_util::v2")]
    pub(crate) v: Vector2,
    /// The file name (no folder) the image was inserted from.
    #[serde(default)]
    pub(crate) file_name: String,
    /// The full path the image was inserted from (empty in a file saved before it was
    /// recorded).
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub(crate) source_path: String,
}

/// The pixel size of an encoded PNG or JPEG image.
pub fn image_pixel_size(data: &[u8]) -> Option<(u32, u32)> {
    let mut doc = crate::pdf::PdfDocument::new();
    let id = doc.add_image(data).ok()?;
    doc.image_size(id)
}

/// The sheet size (drawing length units) of an image of pixel size `w` x `h` inserted at a
/// scale: the standard's default width times the scale, and the height that keeps the
/// pixel aspect ratio.
#[must_use]
pub fn default_image_size(
    standard: DrawingStandardTypes,
    w: f64,
    h: f64,
    scale: f64,
) -> (f64, f64) {
    let width = match standard {
        DrawingStandardTypes::Iso => ISO_IMAGE_WIDTH,
        DrawingStandardTypes::Asme => ASME_IMAGE_WIDTH,
    } * scale;
    (width, width / (w / h))
}

impl Drawing {
    /// A fresh image input.
    #[must_use]
    pub fn create_image_insert_input(&self) -> ImageInsertInput {
        ImageInsertInput::default()
    }

    /// Inserts an image (§19). The path must name a readable PNG or JPEG file and the scale
    /// must be positive.
    pub fn insert_image(
        &mut self,
        sheet: SheetId,
        input: Option<&ImageInsertInput>,
    ) -> DrawingResult<bool> {
        let input = input.ok_or_else(|| DrawingError::bad_call("the image input is missing"))?;
        if input.path.is_empty() {
            return Err(DrawingError::bad_call("the image file path is empty"));
        }
        if input.scale.is_nan() || input.scale <= 0.0 {
            return Err(DrawingError::bad_call("the image scale must be positive"));
        }
        if self.sheet(sheet)?.name.is_empty() {
            return Err(DrawingError::bad_call("the image's sheet has no name"));
        }
        let origin = self.to_paper(input.position);
        let failed = || DrawingError::bad_call("the image could not be inserted");
        let data = std::fs::read(&input.path).map_err(|_| failed())?;
        let (pw, ph) = image_pixel_size(&data).ok_or_else(failed)?;
        let (w, h) = default_image_size(self.standard(), f64::from(pw), f64::from(ph), input.scale);
        let unit = crate::units::drawing_length_unit_mm(self.standard());
        let dir = Vector2::new(input.rotation_angle.cos(), input.rotation_angle.sin());
        let image = SheetImage {
            data: Arc::new(data),
            origin,
            u: dir * (w * unit),
            v: dir.perp() * (h * unit),
            file_name: std::path::Path::new(&input.path)
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_default(),
            source_path: std::path::absolute(&input.path)
                .map_or_else(|_| input.path.clone(), |p| p.to_string_lossy().into_owned()),
        };
        self.sheet_mut(sheet)?.content.images.push(image);
        Ok(true)
    }

    pub(crate) fn render_images(
        &self,
        sheet: SheetId,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let out: Vec<Primitive> = self
            .sheet(sheet)?
            .content
            .images
            .iter()
            .map(|i| Primitive::Image {
                data: i.data.clone(),
                origin: i.origin,
                u: i.u,
                v: i.v,
                name: i.file_name.clone(),
                source: i.source_path.clone(),
                generated: false,
            })
            .collect();
        if !out.is_empty() {
            pic.layer(layers::ZERO).extend(out);
        }
        Ok(())
    }
}

/// The order of two dictionary keys, as the CAD engine's dictionaries keep them: UTF-16 code
/// units compared one by one after lower-casing (`A`–`Z` directly, units above 0x7F by their
/// Unicode lower case), a key that ends first sorting before a longer one.
#[must_use]
pub fn dictionary_key_order(a: &str, b: &str) -> std::cmp::Ordering {
    fn low(u: u16) -> u32 {
        match u {
            0x41..=0x5a => u32::from(u) + 0x20,
            0x80.. => char::from_u32(u32::from(u))
                .and_then(|c| {
                    let mut l = c.to_lowercase();
                    let first = l.next()?;
                    l.next().is_none().then_some(first)
                })
                .map_or(u32::from(u), u32::from),
            _ => u32::from(u),
        }
    }
    let (mut a, mut b) = (a.encode_utf16(), b.encode_utf16());
    loop {
        match (a.next(), b.next()) {
            (None, None) => return std::cmp::Ordering::Equal,
            (Some(_), None) => return std::cmp::Ordering::Greater,
            (None, Some(_)) => return std::cmp::Ordering::Less,
            (Some(x), Some(y)) => match low(x).cmp(&low(y)) {
                std::cmp::Ordering::Equal => {}
                o => return o,
            },
        }
    }
}

/// The positions of `keys` in the order a dictionary holding them walks its entries (see
/// [`dictionary_key_order`]); keys that compare equal keep their order.
#[must_use]
pub fn dictionary_order<S: AsRef<str>>(keys: &[S]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..keys.len()).collect();
    order.sort_by(|&i, &j| dictionary_key_order(keys[i].as_ref(), keys[j].as_ref()));
    order
}

/// The keys of image definitions in a CAD file's image dictionary, one per file name in
/// order. A key is the file's name without folder or extension; when an earlier definition
/// already holds that key (compared without regard to case, as dictionary keys are), the
/// key takes the first free suffix `_1`, `_2`, … as the CAD engine's raster-image name
/// suggestion does.
#[must_use]
pub fn image_dictionary_keys<S: AsRef<str>>(files: &[S]) -> Vec<String> {
    let mut out: Vec<String> = Vec::with_capacity(files.len());
    for f in files {
        let file = f.as_ref().rsplit(['/', '\\']).next().unwrap_or("");
        let stem = match file.rfind('.') {
            Some(i) if i > 0 => &file[..i],
            _ => file,
        };
        let stem = if stem.is_empty() { "image" } else { stem };
        let taken = |n: &str| {
            out.iter()
                .any(|o| dictionary_key_order(o, n) == std::cmp::Ordering::Equal)
        };
        let mut name = stem.to_string();
        let mut k = 0u32;
        while taken(&name) {
            k += 1;
            name = format!("{stem}_{k}");
        }
        out.push(name);
    }
    out
}

#[cfg(test)]
pub(crate) mod tests {

    #[test]
    fn dictionary_keys_order_without_regard_to_case() {
        use std::cmp::Ordering::{Equal, Greater, Less};
        assert_eq!(super::dictionary_key_order("LOGO", "logo"), Equal);
        assert_eq!(super::dictionary_key_order("a", "B"), Less);
        assert_eq!(super::dictionary_key_order("ab", "a"), Greater);
        assert_eq!(super::dictionary_key_order("", "a"), Less);
        assert_eq!(super::dictionary_key_order("\u{c4}x", "\u{e4}x"), Equal);
        // `_` (0x5f) sorts after the digits and before the lower-case letters
        assert_eq!(super::dictionary_key_order("logo_1", "logo1"), Greater);
        assert_eq!(super::dictionary_key_order("logo_1", "logoa"), Less);
        assert_eq!(super::dictionary_order(&["z", "A", "m", "a"]), [1, 3, 2, 0]);
    }

    #[test]
    fn image_dictionary_keys_take_the_first_free_numbered_suffix() {
        let keys = super::image_dictionary_keys(&[
            "a/logo.png",
            "b\\LOGO.jpg",
            "logo.png",
            "logo_1.png",
            ".png",
            "",
        ]);
        assert_eq!(
            keys,
            ["logo", "LOGO_1", "logo_2", "logo_1_1", ".png", "image"]
        );
    }
    use super::*;
    use crate::enums::DrawingUnitTypes;

    /// A 2 x 1 pixel RGB PNG.
    pub(crate) fn tiny_png() -> Vec<u8> {
        let raw = [0u8, 255, 0, 0, 0, 0, 255];
        let mut z = Vec::new();
        z.extend_from_slice(&[0x78, 0x01]);
        // One stored deflate block.
        z.push(1);
        let len = raw.len() as u16;
        z.extend_from_slice(&len.to_le_bytes());
        z.extend_from_slice(&(!len).to_le_bytes());
        z.extend_from_slice(&raw);
        let (mut a, mut b) = (1u32, 0u32);
        for x in raw {
            a = (a + u32::from(x)) % 65521;
            b = (b + a) % 65521;
        }
        z.extend_from_slice(&((b << 16) | a).to_be_bytes());
        let mut png = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
        let chunk = |png: &mut Vec<u8>, kind: &[u8], body: &[u8]| {
            png.extend_from_slice(&(body.len() as u32).to_be_bytes());
            let mut c = kind.to_vec();
            c.extend_from_slice(body);
            png.extend_from_slice(&c);
            png.extend_from_slice(&crc32(&c).to_be_bytes());
        };
        let mut ihdr = Vec::new();
        ihdr.extend_from_slice(&2u32.to_be_bytes());
        ihdr.extend_from_slice(&1u32.to_be_bytes());
        ihdr.extend_from_slice(&[8, 2, 0, 0, 0]);
        chunk(&mut png, b"IHDR", &ihdr);
        chunk(&mut png, b"IDAT", &z);
        chunk(&mut png, b"IEND", &[]);
        png
    }

    fn crc32(data: &[u8]) -> u32 {
        let mut c = 0xFFFF_FFFFu32;
        for b in data {
            c ^= u32::from(*b);
            for _ in 0..8 {
                c = if c & 1 != 0 {
                    0xEDB8_8320 ^ (c >> 1)
                } else {
                    c >> 1
                };
            }
        }
        !c
    }

    #[test]
    fn default_size_is_the_standard_width_times_the_scale() {
        assert_eq!(
            default_image_size(DrawingStandardTypes::Iso, 400.0, 100.0, 20.0),
            (1160.0, 290.0)
        );
        assert_eq!(
            default_image_size(DrawingStandardTypes::Iso, 400.0, 100.0, 1.0),
            (58.0, 14.5)
        );
        assert_eq!(
            default_image_size(DrawingStandardTypes::Iso, 200.0, 100.0, 2.0),
            (116.0, 58.0)
        );
        let (w, h) = default_image_size(DrawingStandardTypes::Asme, 100.0, 100.0, 3.0);
        assert!((w - 7.860_236_220_472_44).abs() < 1e-12 && (h - w).abs() < 1e-12);
    }

    #[test]
    fn insertion_checks_and_places() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        assert!(d.insert_image(s, None).is_err());
        let mut input = d.create_image_insert_input();
        assert!(d.insert_image(s, Some(&input)).is_err());
        let dir = std::env::temp_dir().join(format!("cw-drawing-image-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("tiny.png");
        std::fs::write(&path, tiny_png()).unwrap();
        input.set_image_file_path(Some(path.to_str().unwrap()));
        input.scale = 0.0;
        assert!(d.insert_image(s, Some(&input)).is_err());
        input.scale = 40.0;
        input.set_position(Some(Point2::new(10.0, 20.0))).unwrap();
        assert!(input.set_position(None).is_err());
        assert!(d.insert_image(s, Some(&input)).unwrap());
        let img = &d.sheet(s).unwrap().content.images[0];
        assert_eq!(img.origin, Point2::new(10.0, 20.0));
        // 2 x 1 pixels at scale 40: 58 * 40 = 2320 mm wide, half as high.
        assert!((img.u.x - 2320.0).abs() < 1e-9 && (img.v.y - 1160.0).abs() < 1e-9);
        input.set_image_file_path(Some(dir.join("missing.png").to_str().unwrap()));
        assert!(d.insert_image(s, Some(&input)).is_err());
        let pic = d.render_sheet(s).unwrap();
        assert!(pic.layers.iter().any(|l| l.name == layers::ZERO));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
