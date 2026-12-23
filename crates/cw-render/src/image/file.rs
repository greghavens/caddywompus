//! Image files of canvases and decals: the accepted file rule, the pixel size read from the
//! file header, the embedded copy and `saveImage`.

use std::path::{Path, PathBuf};

use crate::error::{ApiError, ApiResult};

/// File extensions an image file may have (compared lower-cased).
pub const IMAGE_EXTENSIONS: [&str; 5] = ["png", "jpeg", "jpg", "tif", "tiff"];

/// Raster formats of embedded images.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RasterFormat {
    /// PNG.
    Png,
    /// JPEG.
    Jpeg,
    /// TIFF.
    Tiff,
}

/// Converts embedded image bytes between raster formats; the application's image library.
pub trait ImageCodec {
    /// The image re-encoded in `to`, or `None` when it cannot be converted.
    fn transcode(&self, bytes: &[u8], from: RasterFormat, to: RasterFormat) -> Option<Vec<u8>>;
}

/// The extension of a file name, without its dot and in ASCII lower case: the text after
/// the last `.` of the name's last component (split at `/` and `\`). A component that is
/// `.` or `..`, or has no dot, has none; a name such as `.png` has `png`.
#[must_use]
pub fn file_extension(name: &str) -> String {
    let last = name.rsplit(['/', '\\']).next().unwrap_or_default();
    if last == "." || last == ".." {
        return String::new();
    }
    last.rfind('.')
        .map(|i| last[i + 1..].to_ascii_lowercase())
        .unwrap_or_default()
}

/// Whether a path names an existing entry with an accepted image extension
/// ([`file_extension`]). The content is not inspected here.
#[must_use]
pub fn is_valid_image_file(path: &Path) -> bool {
    let ext = file_extension(&path.to_string_lossy());
    IMAGE_EXTENSIONS.contains(&ext.as_str()) && std::fs::symlink_metadata(path).is_ok()
}

fn be16(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from(u16::from_be_bytes(
        b.get(at..at + 2)?.try_into().ok()?,
    )))
}

fn be32(b: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_be_bytes(b.get(at..at + 4)?.try_into().ok()?))
}

fn png_size(b: &[u8]) -> Option<(u32, u32)> {
    if b.get(..8)? != b"\x89PNG\r\n\x1a\n" || b.get(12..16)? != b"IHDR" {
        return None;
    }
    Some((be32(b, 16)?, be32(b, 20)?))
}

fn jpeg_size(b: &[u8]) -> Option<(u32, u32)> {
    if b.get(..2)? != [0xFF, 0xD8] {
        return None;
    }
    let mut i = 2;
    loop {
        while *b.get(i)? != 0xFF {
            i += 1;
        }
        while *b.get(i)? == 0xFF {
            i += 1;
        }
        let marker = *b.get(i)?;
        i += 1;
        if matches!(marker, 0xD8 | 0x01 | 0xD0..=0xD7) {
            continue;
        }
        if marker == 0xD9 {
            return None;
        }
        let len = be16(b, i)? as usize;
        let sof = matches!(marker, 0xC0..=0xCF) && !matches!(marker, 0xC4 | 0xC8 | 0xCC);
        if sof {
            return Some((be16(b, i + 5)?, be16(b, i + 3)?));
        }
        i += len;
    }
}

/// The values of the given IFD0 tags of a TIFF block (`None` for a tag that is absent);
/// `None` when the bytes are not a TIFF block.
fn tiff_tags<const N: usize>(b: &[u8], tags: [u16; N]) -> Option<[Option<u32>; N]> {
    let le = match b.get(..4)? {
        [b'I', b'I', 42, 0] => true,
        [b'M', b'M', 0, 42] => false,
        _ => return None,
    };
    let u16_at = |at: usize| -> Option<u32> {
        let s: [u8; 2] = b.get(at..at + 2)?.try_into().ok()?;
        Some(u32::from(if le {
            u16::from_le_bytes(s)
        } else {
            u16::from_be_bytes(s)
        }))
    };
    let u32_at = |at: usize| -> Option<u32> {
        let s: [u8; 4] = b.get(at..at + 4)?.try_into().ok()?;
        Some(if le {
            u32::from_le_bytes(s)
        } else {
            u32::from_be_bytes(s)
        })
    };
    let ifd = u32_at(4)? as usize;
    let n = u16_at(ifd)? as usize;
    let mut out = [None; N];
    for k in 0..n {
        let e = ifd + 2 + k * 12;
        let tag = u16_at(e)?;
        let kind = u16_at(e + 2)?;
        let value = if kind == 3 {
            u16_at(e + 8)?
        } else {
            u32_at(e + 8)?
        };
        for (slot, want) in out.iter_mut().zip(tags) {
            if u32::from(want) == tag {
                *slot = Some(value);
            }
        }
    }
    Some(out)
}

fn tiff_size(b: &[u8]) -> Option<(u32, u32)> {
    let [w, h] = tiff_tags(b, [256, 257])?;
    Some((w?, h?))
}

/// The EXIF orientation (1..8) of a JPEG (its `Exif` APP1 block) or TIFF image; `None`
/// when the image carries none.
fn exif_orientation(b: &[u8]) -> Option<u32> {
    if b.get(..2)? != [0xFF, 0xD8] {
        return tiff_tags(b, [274])?[0];
    }
    let mut i = 2;
    loop {
        if *b.get(i)? != 0xFF {
            return None;
        }
        let marker = *b.get(i + 1)?;
        if matches!(marker, 0xD9 | 0xDA) {
            return None;
        }
        let len = be16(b, i + 2)? as usize;
        if marker == 0xE1 && b.get(i + 4..i + 10)? == b"Exif\0\0" {
            return tiff_tags(b.get(i + 10..i + 2 + len)?, [274])?[0];
        }
        i += 2 + len;
    }
}

/// The raster format and pixel size (width, height) read from an image's header; `None`
/// when the bytes are not a PNG, JPEG or TIFF image with a readable size, or the size is 0.
#[must_use]
pub fn image_info(bytes: &[u8]) -> Option<(RasterFormat, u32, u32)> {
    let (f, (w, h)) = if let Some(s) = png_size(bytes) {
        (RasterFormat::Png, s)
    } else if let Some(s) = jpeg_size(bytes) {
        (RasterFormat::Jpeg, s)
    } else {
        (RasterFormat::Tiff, tiff_size(bytes)?)
    };
    (w > 0 && h > 0).then_some((f, w, h))
}

/// An image embedded in a canvas or decal: the file's bytes and the name it came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EmbeddedImage {
    /// The original file name as given.
    pub filename: String,
    /// The file's bytes.
    pub bytes: Vec<u8>,
    /// The raster format.
    pub format: RasterFormat,
    /// Width (px).
    pub width: u32,
    /// Height (px).
    pub height: u32,
}

impl EmbeddedImage {
    /// The checks every image-file setter runs, in order: a missing name, an empty name, a
    /// path that does not exist, a path that is not an accepted image file, and an image
    /// whose size cannot be read are refused. On success the file is embedded.
    ///
    /// # Errors
    /// Code 3 for each refusal.
    pub fn load(filename: Option<&str>) -> ApiResult<Self> {
        let name = filename.ok_or_else(|| ApiError::bad_call("the image file name is missing"))?;
        if name.is_empty() {
            return Err(ApiError::bad_call("the image file name is empty"));
        }
        let path = Path::new(name);
        if std::fs::symlink_metadata(path).is_err() {
            return Err(ApiError::bad_call("the image file does not exist"));
        }
        if !is_valid_image_file(path) {
            return Err(ApiError::bad_call(
                "the image must be a .png, .jpg, .jpeg, .tif or .tiff file",
            ));
        }
        let bytes = std::fs::read(path).unwrap_or_default();
        let (format, width, height) =
            image_info(&bytes).ok_or_else(|| ApiError::bad_call("the image cannot be read"))?;
        Ok(Self {
            filename: name.to_owned(),
            bytes,
            format,
            width,
            height,
        })
    }

    /// The image's size as displayed (width, height): the stored size, swapped when the EXIF
    /// orientation is 5 to 8 (a quarter turn).
    #[must_use]
    pub fn display_size(&self) -> (u32, u32) {
        match exif_orientation(&self.bytes) {
            Some(5..=8) => (self.height, self.width),
            _ => (self.width, self.height),
        }
    }

    /// The file `saveImage` writes: a name ending in `.png`, `.jpg`, `.tif` or `.tiff` (any
    /// case) keeps it and chooses the format; any other name, the empty one included, gets
    /// `.png` appended.
    #[must_use]
    pub fn output_path(filename: &str) -> (PathBuf, RasterFormat) {
        let ext = file_extension(filename);
        match ext.as_str() {
            "png" => (PathBuf::from(filename), RasterFormat::Png),
            "jpg" => (PathBuf::from(filename), RasterFormat::Jpeg),
            "tif" | "tiff" => (PathBuf::from(filename), RasterFormat::Tiff),
            _ => (PathBuf::from(format!("{filename}.png")), RasterFormat::Png),
        }
    }

    /// A decal's `saveImage(filename)`: the image is written in the format of
    /// [`Self::output_path`] (re-encoded through the application's codec when it differs).
    /// An existing file is never overwritten. Returns the path written.
    ///
    /// # Errors
    /// Code 3 for an existing file, or when the image cannot be converted or written.
    pub fn save(&self, filename: &str, codec: Option<&dyn ImageCodec>) -> ApiResult<PathBuf> {
        let (path, format) = Self::output_path(filename);
        if std::fs::symlink_metadata(&path).is_ok() {
            return Err(ApiError::bad_call("the file already exists"));
        }
        let bytes = if format == self.format {
            Some(self.bytes.clone())
        } else {
            codec.and_then(|c| c.transcode(&self.bytes, self.format, format))
        }
        .ok_or_else(|| ApiError::bad_call("the image could not be saved"))?;
        std::fs::write(&path, bytes)
            .map_err(|_| ApiError::bad_call("the image could not be saved"))?;
        Ok(path)
    }

    /// A canvas's `saveImage(filename)`: the original image file is copied as it is to the
    /// path of [`Self::output_path`], whatever format that name implies. An existing file is
    /// never overwritten. Returns the path written.
    ///
    /// # Errors
    /// Code 3 for an existing file or a failed copy.
    pub fn copy_to(&self, filename: &str) -> ApiResult<PathBuf> {
        let (path, _) = Self::output_path(filename);
        if std::fs::symlink_metadata(&path).is_ok() {
            return Err(ApiError::bad_call("the file already exists"));
        }
        std::fs::write(&path, &self.bytes)
            .map_err(|_| ApiError::bad_call("the file could not be copied"))?;
        Ok(path)
    }
}

/// A minimal valid PNG header of the given size (for tests and fixtures).
#[must_use]
pub fn png_header(width: u32, height: u32) -> Vec<u8> {
    let mut v = b"\x89PNG\r\n\x1a\n\x00\x00\x00\x0dIHDR".to_vec();
    v.extend_from_slice(&width.to_be_bytes());
    v.extend_from_slice(&height.to_be_bytes());
    v.extend_from_slice(&[8, 6, 0, 0, 0, 0, 0, 0, 0]);
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extensions_follow_the_last_dot_of_the_last_component() {
        assert_eq!(file_extension("a/b.PNG"), "png");
        assert_eq!(file_extension("a\\b.Jpg"), "jpg");
        assert_eq!(file_extension(".png"), "png");
        assert_eq!(file_extension("x.tar.tif"), "tif");
        assert_eq!(file_extension("noext"), "");
        assert_eq!(file_extension("dir.png/file"), "");
        assert_eq!(file_extension(".."), "");
        assert_eq!(file_extension("name."), "");
        assert_eq!(EmbeddedImage::output_path(".tiff").1, RasterFormat::Tiff);
    }

    fn tmp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("cw-render-img-{}-{name}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn header_sizes() {
        assert_eq!(
            image_info(&png_header(640, 480)),
            Some((RasterFormat::Png, 640, 480))
        );
        let jpeg = [
            0xFF, 0xD8, 0xFF, 0xE0, 0, 4, 0, 0, 0xFF, 0xC0, 0, 11, 8, 0, 200, 1, 44, 3, 0, 0, 0,
        ];
        assert_eq!(image_info(&jpeg), Some((RasterFormat::Jpeg, 300, 200)));
        let mut tiff = vec![b'I', b'I', 42, 0, 8, 0, 0, 0, 2, 0];
        tiff.extend_from_slice(&[0, 1, 3, 0, 1, 0, 0, 0, 100, 0, 0, 0]);
        tiff.extend_from_slice(&[1, 1, 4, 0, 1, 0, 0, 0, 50, 0, 0, 0]);
        assert_eq!(image_info(&tiff), Some((RasterFormat::Tiff, 100, 50)));
        assert_eq!(image_info(b"GIF89a"), None);
        assert_eq!(image_info(&png_header(0, 4)), None);
    }

    #[test]
    fn load_rules() {
        let dir = tmp("load");
        assert!(EmbeddedImage::load(None).is_err());
        assert!(EmbeddedImage::load(Some("")).is_err());
        assert!(EmbeddedImage::load(Some(dir.join("none.png").to_str().unwrap())).is_err());
        let bad_ext = dir.join("a.gif");
        std::fs::write(&bad_ext, png_header(2, 2)).unwrap();
        assert!(EmbeddedImage::load(bad_ext.to_str()).is_err());
        let not_image = dir.join("b.PNG");
        std::fs::write(&not_image, b"text").unwrap();
        assert!(EmbeddedImage::load(not_image.to_str()).is_err());
        let good = dir.join("c.Tif");
        std::fs::write(&good, png_header(3, 4)).unwrap();
        let img = EmbeddedImage::load(good.to_str()).unwrap();
        assert_eq!(
            (img.width, img.height, img.format),
            (3, 4, RasterFormat::Png)
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn save_rules() {
        let dir = tmp("save");
        let src = dir.join("src.png");
        std::fs::write(&src, png_header(2, 2)).unwrap();
        let img = EmbeddedImage::load(src.to_str()).unwrap();
        // Existing file: refused.
        assert_eq!(
            img.save(src.to_str().unwrap(), None)
                .unwrap_err()
                .code_value(),
            3
        );
        let out = img
            .save(dir.join("copy.PNG").to_str().unwrap(), None)
            .unwrap();
        assert_eq!(std::fs::read(&out).unwrap(), png_header(2, 2));
        let appended = img
            .save(dir.join("copy.bmp").to_str().unwrap(), None)
            .unwrap();
        assert_eq!(appended, dir.join("copy.bmp.png"));
        assert_eq!(
            img.save(dir.join("x.jpg").to_str().unwrap(), None)
                .unwrap_err()
                .code_value(),
            3
        );
        struct Codec;
        impl ImageCodec for Codec {
            fn transcode(&self, _b: &[u8], _f: RasterFormat, _t: RasterFormat) -> Option<Vec<u8>> {
                Some(vec![1, 2, 3])
            }
        }
        let j = img
            .save(dir.join("x.jpg").to_str().unwrap(), Some(&Codec))
            .unwrap();
        assert_eq!(std::fs::read(j).unwrap(), vec![1, 2, 3]);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn save_extension_handling() {
        // `.png`, `.jpg`, `.tif` and `.tiff` are kept in any case; `.jpeg` and an empty
        // extension get `.png` appended.
        assert_eq!(
            EmbeddedImage::output_path("a.TIF"),
            (PathBuf::from("a.TIF"), RasterFormat::Tiff)
        );
        assert_eq!(
            EmbeddedImage::output_path("a.tiff"),
            (PathBuf::from("a.tiff"), RasterFormat::Tiff)
        );
        assert_eq!(
            EmbeddedImage::output_path("a.Jpg"),
            (PathBuf::from("a.Jpg"), RasterFormat::Jpeg)
        );
        assert_eq!(
            EmbeddedImage::output_path("a.jpeg"),
            (PathBuf::from("a.jpeg.png"), RasterFormat::Png)
        );
        assert_eq!(
            EmbeddedImage::output_path(""),
            (PathBuf::from(".png"), RasterFormat::Png)
        );
        let dir = tmp("ext");
        let src = dir.join("src.png");
        std::fs::write(&src, png_header(2, 2)).unwrap();
        let img = EmbeddedImage::load(src.to_str()).unwrap();
        assert_eq!(
            img.save(dir.join("a.jpeg").to_str().unwrap(), None)
                .unwrap(),
            dir.join("a.jpeg.png")
        );
        // A canvas copies the original bytes whatever the name implies.
        let copied = img.copy_to(dir.join("c.jpg").to_str().unwrap()).unwrap();
        assert_eq!(copied, dir.join("c.jpg"));
        assert_eq!(std::fs::read(&copied).unwrap(), png_header(2, 2));
        assert_eq!(
            img.copy_to(copied.to_str().unwrap())
                .unwrap_err()
                .code_value(),
            3
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
