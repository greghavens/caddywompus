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
    #[serde(
        default,
        with = "crate::serde_util::os_path",
        skip_serializing_if = "crate::image::path_is_empty"
    )]
    pub(crate) source_path: std::path::PathBuf,
}

pub(crate) fn path_is_empty(p: &std::path::Path) -> bool {
    p.as_os_str().is_empty()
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
            // kept as the path the C library gives back, so a folder whose name is not
            // valid UTF-8 survives for the export's copy
            source_path: std::path::absolute(&input.path)
                .unwrap_or_else(|_| std::path::PathBuf::from(&input.path)),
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

/// The order of two dictionary keys, as the CAD engine's dictionaries keep them, in the
/// code page of the process's locale (see [`system_code_page`]); see
/// [`dictionary_key_order_in`].
#[must_use]
pub fn dictionary_key_order(a: &str, b: &str) -> std::cmp::Ordering {
    dictionary_key_order_in(system_code_page(), a, b)
}

/// The order of two dictionary keys, as the CAD engine's dictionaries keep them with the C
/// runtime's character type set to the Windows code page `code_page` (the engine sets it to
/// the system locale's default ANSI code page): UTF-16 code units compared one by one after
/// lower-casing, a key that ends first sorting before a longer one. A unit below 0x80 is
/// lower-cased as ASCII (`A`–`Z`). A unit from 0x80 to 0xFF is lower-cased, as the runtime's
/// `towlower` does, only when it is an upper-case letter as a UTF-16 unit (U+00C0–U+00D6 and
/// U+00D8–U+00DE); it is then taken as that byte of the code page and lower-cased by the code
/// page's own table (so its result is a byte of the code page too), and any other unit in
/// this range stays as it is. A higher unit takes the runtime's own lower case (see
/// [`wide_lower`]), which leaves some letters Unicode lower-cases (U+0130, U+212A) as they
/// are.
#[must_use]
pub fn dictionary_key_order_in(code_page: u16, a: &str, b: &str) -> std::cmp::Ordering {
    let low = |u: u16| -> u32 {
        match u {
            0x41..=0x5a => u32::from(u) + 0x20,
            0xc0..=0xd6 | 0xd8..=0xde => u32::from(code_page_lower(code_page, u as u8)),
            0x100.. => u32::from(wide_lower(u)),
            _ => u32::from(u),
        }
    };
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

/// The lower case of UTF-16 unit `u` (U+0100 or above) as the runtime's `towlower` gives it:
/// `LCMapStringW` with `LCMAP_LOWERCASE` alone, from the table the reference's runtime
/// holds (see [`crate::wide_lower`]); a unit it does not list (U+0130, U+212A and every
/// surrogate among them) keeps its case.
fn wide_lower(u: u16) -> u16 {
    use crate::wide_lower::WIDE_LOWER;
    WIDE_LOWER
        .binary_search_by_key(&u, |&(k, _)| k)
        .map_or(u, |i| WIDE_LOWER[i].1)
}

/// The lower case of byte `b` (0x80 to 0xFF) of Windows code page `code_page`, as the C
/// runtime's narrow lower-case table holds it: the byte's character lower-cased and written
/// back as one byte of the same code page; a byte with no character, no lower case, or a
/// lower case the code page cannot hold as one byte stays as it is. The double-byte code
/// pages (932, 936, 949, 950) have no cased characters in this range.
fn code_page_lower(code_page: u16, b: u8) -> u8 {
    let encoding = match code_page {
        874 => encoding_rs::WINDOWS_874,
        1250 => encoding_rs::WINDOWS_1250,
        1251 => encoding_rs::WINDOWS_1251,
        1252 => encoding_rs::WINDOWS_1252,
        1253 => encoding_rs::WINDOWS_1253,
        1254 => encoding_rs::WINDOWS_1254,
        1255 => encoding_rs::WINDOWS_1255,
        1256 => encoding_rs::WINDOWS_1256,
        1257 => encoding_rs::WINDOWS_1257,
        1258 => encoding_rs::WINDOWS_1258,
        _ => return b,
    };
    let byte = [b];
    let (text, bad) = encoding.decode_without_bom_handling(&byte);
    if bad {
        return b;
    }
    let mut chars = text.chars();
    let (Some(c), None) = (chars.next(), chars.next()) else {
        return b;
    };
    let mut lower = c.to_lowercase();
    let (Some(l), None) = (lower.next(), lower.next()) else {
        return b;
    };
    if l == c {
        return b;
    }
    let mut buf = [0u8; 4];
    let (bytes, _, unmappable) = encoding.encode(l.encode_utf8(&mut buf));
    match (&*bytes, unmappable) {
        ([one], false) => *one,
        _ => b,
    }
}

/// The Windows default ANSI code page of the process's locale: the language and territory
/// the C library resolves for its character-type locale (`LC_ALL`, `LC_CTYPE`, `LANG`, with
/// aliases expanded as it expands them; see [`c_library_locale_tag`]), passed to
/// [`code_page_of`]; 1252 for the C locale or one the C library cannot load.
#[must_use]
pub fn system_code_page() -> u16 {
    static PAGE: std::sync::OnceLock<u16> = std::sync::OnceLock::new();
    *PAGE.get_or_init(|| c_library_locale_tag("").map_or(1252, |t| code_page_of(&t)))
}

/// The locale `name` (`""` for the process's environment) as the GNU C library loads it for
/// character types, written `language_TERRITORY@script`. The character-type locale is loaded
/// first (so `LC_ALL`, then `LC_CTYPE`, then `LANG` decides it, as for the process), and its
/// own name is then loaded again for its address data, which gives the ISO language (its
/// two-letter code, or its three-letter one when it has none) and territory codes (so an alias such as `japanese` gives `ja_JP`, expanded by the C library
/// itself) and the language's own name written in its own script (`srpski`, `српски`),
/// decoded from the locale's character set. That script, as an ISO 15924 code (`latn`,
/// `cyrl`, `cans`, `arab`, `adlm`), is the modifier; failing that, the modifier of the
/// locale's name. When the locale has no address data, the character-type locale's own name
/// (`ja_JP.UTF-8`). `None` when the C library cannot load it, and an empty language for the C
/// and POSIX locales. On other C libraries the name (or, for `""`, the first of `LC_ALL`,
/// `LC_CTYPE`, `LANG` set) as it is.
#[must_use]
pub fn c_library_locale_tag(name: &str) -> Option<String> {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        use std::ffi::{CStr, CString, c_char, c_int, c_void};
        unsafe extern "C" {
            fn newlocale(mask: c_int, locale: *const c_char, base: *mut c_void) -> *mut c_void;
            fn freelocale(locale: *mut c_void);
            fn nl_langinfo_l(item: c_int, locale: *mut c_void) -> *const c_char;
        }
        const LC_CTYPE: c_int = 0;
        const LC_ADDRESS: c_int = 9;
        const CODESET: c_int = 14;
        let item = |category: c_int, index: c_int| (category << 16) | index;
        let load = |mask: c_int, name: &CStr| -> Option<*mut c_void> {
            // SAFETY: `name` is a valid C string; a null base asks for a new locale object.
            let loc = unsafe { newlocale(mask, name.as_ptr(), std::ptr::null_mut()) };
            (!loc.is_null()).then_some(loc)
        };
        let get = |loc: *mut c_void, i: c_int| -> Vec<u8> {
            // SAFETY: `loc` is a live locale object; the result is a C string it owns, copied
            // before the object is freed.
            let p = unsafe { nl_langinfo_l(i, loc) };
            if p.is_null() {
                Vec::new()
            } else {
                unsafe { CStr::from_ptr(p) }.to_bytes().to_vec()
            }
        };
        let ctype = load(1 << LC_CTYPE, &CString::new(name).ok()?)?;
        let ctype_name = get(ctype, item(LC_CTYPE, 0xffff));
        let codeset = get(ctype, CODESET);
        // SAFETY: `ctype` came from `newlocale` and is not used after this.
        unsafe { freelocale(ctype) };
        let Some(address) = load(1 << LC_ADDRESS, &CString::new(ctype_name.clone()).ok()?) else {
            // The character types loaded but the locale has no address data (a locale built
            // without it): its own name is all that says which locale it is.
            return Some(String::from_utf8_lossy(&ctype_name).into_owned());
        };
        // The ISO 639-1 code, or for a language without one (Sakha) the ISO 639-2 one.
        let mut language = String::from_utf8_lossy(&get(address, item(LC_ADDRESS, 9))).into_owned();
        if language.is_empty() {
            language = String::from_utf8_lossy(&get(address, item(LC_ADDRESS, 10))).into_owned();
        }
        let territory = String::from_utf8_lossy(&get(address, item(LC_ADDRESS, 3))).into_owned();
        let language_name = get(address, item(LC_ADDRESS, 8));
        // SAFETY: `address` came from `newlocale` and is not used after this.
        unsafe { freelocale(address) };
        let language_name = encoding_rs::Encoding::for_label(&codeset)
            .unwrap_or(encoding_rs::UTF_8)
            .decode_without_bom_handling(&language_name)
            .0
            .into_owned();
        let modifier = script_of(&language_name).map(str::to_owned).or_else(|| {
            String::from_utf8_lossy(&ctype_name)
                .split_once('@')
                .map(|(_, m)| m.to_owned())
        });
        let mut tag = language;
        if !territory.is_empty() {
            tag = format!("{tag}_{territory}");
        }
        if let Some(m) = modifier {
            tag = format!("{tag}@{m}");
        }
        Some(tag)
    }
    #[cfg(not(all(target_os = "linux", target_env = "gnu")))]
    {
        if !name.is_empty() {
            return Some(name.to_owned());
        }
        Some(
            ["LC_ALL", "LC_CTYPE", "LANG"]
                .iter()
                .filter_map(|k| std::env::var(k).ok())
                .find(|v| !v.is_empty())
                .unwrap_or_default(),
        )
    }
}

/// The ISO 15924 code of the script `text`'s first letter is written in, for the scripts a
/// Windows locale name distinguishes one language by: `latn`, `cyrl`, `cans` (Canadian
/// syllabics), `arab`, `adlm`. `None` for any other script or no letter.
#[cfg_attr(not(all(target_os = "linux", target_env = "gnu")), allow(dead_code))]
fn script_of(text: &str) -> Option<&'static str> {
    let c = text.chars().find(|c| c.is_alphabetic())?;
    match u32::from(c) {
        0x41..=0x5a | 0x61..=0x7a | 0xc0..=0x24f | 0x1e00..=0x1eff => Some("latn"),
        0x400..=0x52f => Some("cyrl"),
        0x1400..=0x167f => Some("cans"),
        0x600..=0x6ff => Some("arab"),
        0x1e900..=0x1e95f => Some("adlm"),
        _ => None,
    }
}

/// The Windows default ANSI code page of a locale tag such as `ja_JP.UTF-8`,
/// `sr_RS@latin` or `prs_AF`: the code page Windows gives a system locale of that name. The
/// tag is matched against Windows locale names: `language-Script-REGION` when its modifier
/// names a script (`@latin`, `@cyrillic`), then `language-REGION`, then the one
/// `language-Script-REGION` for that language and region, or the script the GNU C library's
/// locale of that name writes in where Windows has several (Serbian Cyrillic; Azerbaijani,
/// Bosnian, Fulah and Uzbek Latin; Inuktitut syllabics), then the neutral `language`. A tag that matches no Windows
/// locale, or a Unicode-only locale (which has no ANSI code page), gives 1252.
#[must_use]
pub fn code_page_of(tag: &str) -> u16 {
    use crate::ansi_code_pages::ANSI_CODE_PAGES;
    let find = |name: &str| {
        ANSI_CODE_PAGES
            .binary_search_by(|(n, _)| (*n).cmp(name))
            .ok()
            .map(|i| ANSI_CODE_PAGES[i].1)
    };
    let modifier = tag.split('@').nth(1).map(str::to_ascii_lowercase);
    let script = match modifier.as_deref() {
        Some("latin") => Some("latn".to_owned()),
        Some("cyrillic") => Some("cyrl".to_owned()),
        Some(m) if m.len() == 4 && m.bytes().all(|b| b.is_ascii_lowercase()) => Some(m.to_owned()),
        _ => None,
    };
    let base = tag.split(['.', '@']).next().unwrap_or("").replace('-', "_");
    let mut parts = base.split('_');
    let lang = parts.next().unwrap_or("").to_ascii_lowercase();
    let region = parts.next().unwrap_or("").to_ascii_lowercase();
    let page = (|| {
        if lang.is_empty() {
            return None;
        }
        if !region.is_empty() {
            if let Some(s) = &script
                && let Some(p) = find(&format!("{lang}-{s}-{region}"))
            {
                return Some(p);
            }
            if let Some(p) = find(&format!("{lang}-{region}")) {
                return Some(p);
            }
            let prefix = format!("{lang}-");
            let suffix = format!("-{region}");
            let scripted: Vec<(&str, u16)> = ANSI_CODE_PAGES
                .iter()
                .filter(|(n, _)| {
                    n.starts_with(&prefix) && n.ends_with(&suffix) && n.matches('-').count() == 2
                })
                .copied()
                .collect();
            match scripted.as_slice() {
                [(_, p)] => return Some(*p),
                [] => {}
                _ => {
                    let default = match lang.as_str() {
                        "sr" => Some("cyrl"),
                        "az" | "bs" | "ff" | "uz" => Some("latn"),
                        "iu" => Some("cans"),
                        _ => None,
                    };
                    if let Some(s) = default
                        && let Some(p) = find(&format!("{lang}-{s}-{region}"))
                    {
                        return Some(p);
                    }
                }
            }
        }
        find(&lang)
    })();
    match page {
        Some(p) if p != 0 => p,
        _ => 1252,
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
        assert_eq!(
            super::dictionary_key_order_in(1252, "\u{c4}x", "\u{e4}x"),
            Equal
        );
        // a unit from 0x80 to 0xFF is lower-cased as a byte of the code page: under 1252
        // À (0xC0) becomes à (0xE0) and so follows ß (0xDF); under 932 it has no case
        assert_eq!(
            super::dictionary_key_order_in(1252, "\u{c0}-Detail", "\u{df}-Detail"),
            Greater
        );
        assert_eq!(
            super::dictionary_key_order_in(932, "\u{c0}-Detail", "\u{df}-Detail"),
            Less
        );
        // under 1251 the byte 0xC0 is А, lower-cased to а (0xE0)
        assert_eq!(
            super::dictionary_key_order_in(1251, "\u{c0}", "\u{e0}"),
            Equal
        );
        // the runtime lower-cases a unit from 0x80 to 0xFF only when it is an upper-case
        // letter as UTF-16: U+008A is a control, so it stays below U+009A even though byte
        // 0x8A of 1252 is Š; and under 1250 £ (U+00A3, byte 0xA3 being Ł there) stays 0xA3,
        // before § (0xA7)
        assert_eq!(
            super::dictionary_key_order_in(1252, "\u{8a}", "\u{9a}"),
            Less
        );
        assert_eq!(
            super::dictionary_key_order_in(1250, "\u{a3}-Detail", "\u{a7}-Detail"),
            Less
        );
        // above 0xFF the lower case without linguistic casing: İ (U+0130) stays U+0130, so
        // it sorts after z and after i
        assert_eq!(
            super::dictionary_key_order_in(1252, "\u{130}-Detail", "z-Detail"),
            Greater
        );
        assert_eq!(
            super::dictionary_key_order_in(1252, "\u{130}", "i"),
            Greater
        );
        // Dari takes 1256, where byte 0xC0 is an uncased letter: À stays before ß
        assert_eq!(super::code_page_of("prs_AF.UTF-8"), 1256);
        assert_eq!(
            super::dictionary_key_order_in(1256, "\u{c0}-Detail", "\u{df}-Detail"),
            Less
        );
        assert_eq!(super::code_page_of("pl_PL.UTF-8"), 1250);
        assert_eq!(super::code_page_of("bs_BA.UTF-8"), 1250);
        assert_eq!(super::code_page_of("sr_ME"), 1251);
        // Uzbek: glibc's uz_UZ is Latin (1254), uz_UZ@cyrillic Cyrillic (1251), where Ý
        // (byte 0xDD, Э) lower-cases to 0xFD and so follows ß
        assert_eq!(super::code_page_of("uz_UZ.UTF-8"), 1254);
        assert_eq!(super::code_page_of("uz_UZ.UTF-8@cyrillic"), 1251);
        assert_eq!(super::code_page_of("az_AZ.UTF-8"), 1254);
        assert_eq!(super::code_page_of(""), 1252);
        // a script code as the modifier picks that script's locale
        assert_eq!(super::code_page_of("uz_UZ@cyrl"), 1251);
        assert_eq!(super::code_page_of("uz_UZ@latn"), 1254);
        assert_eq!(
            super::script_of("\u{40e}\u{437}\u{431}\u{435}\u{43a}\u{447}\u{430}"),
            Some("cyrl")
        );
        assert_eq!(super::script_of("o\u{2018}zbek"), Some("latn"));
        assert_eq!(super::script_of("\u{1403}\u{14c4}"), Some("cans"));
        assert_eq!(super::script_of("\u{4e2d}\u{6587}"), None);
        // above 0xFF the runtime's own table: the Kelvin sign keeps its case and so follows z,
        // while U+1E9E (capital sharp s) too stays as it is
        assert_eq!(
            super::dictionary_key_order_in(1252, "\u{212a}-Detail", "z-Detail"),
            Greater
        );
        assert_eq!(super::wide_lower(0x212a), 0x212a);
        assert_eq!(super::wide_lower(0x1e9e), 0x1e9e);
        assert_eq!(super::wide_lower(0x0410), 0x0430);
        assert_eq!(super::wide_lower(0xd800), 0xd800);
        assert_eq!(
            super::dictionary_key_order_in(1251, "\u{dd}-Detail", "\u{df}-Detail"),
            Greater
        );
        assert_eq!(super::code_page_of("hi_IN.UTF-8"), 1252);
        assert_eq!(super::code_page_of("fr_FR.UTF-8"), 1252);
        // above 0xFF the Unicode lower case
        assert_eq!(
            super::dictionary_key_order_in(932, "\u{410}", "\u{430}"),
            Equal
        );
        assert_eq!(super::code_page_of("ja_JP.UTF-8"), 932);
        assert_eq!(super::code_page_of("zh_TW.UTF-8"), 950);
        assert_eq!(super::code_page_of("sr_RS@latin"), 1250);
        assert_eq!(super::code_page_of("sr_RS.UTF-8"), 1251);
        assert_eq!(super::code_page_of("C"), 1252);
        // `_` (0x5f) sorts after the digits and before the lower-case letters
        assert_eq!(super::dictionary_key_order("logo_1", "logo1"), Greater);
        assert_eq!(super::dictionary_key_order("logo_1", "logoa"), Less);
        assert_eq!(super::dictionary_order(&["z", "A", "m", "a"]), [1, 3, 2, 0]);
    }

    /// The C library resolves the locale itself (these locales load only where installed):
    /// an alias gives its language and territory, the language's own name gives the script,
    /// the character-type locale alone decides, and C has no language.
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn the_c_library_resolves_the_locale() {
        assert_eq!(super::c_library_locale_tag("C").as_deref(), Some(""));
        assert_eq!(super::c_library_locale_tag("no_SUCH.locale"), None);
        if let Some(t) = super::c_library_locale_tag("japanese") {
            assert_eq!(t, "ja_JP");
            assert_eq!(super::code_page_of(&t), 932);
        }
        if let Some(t) = super::c_library_locale_tag("sr_RS.UTF-8@latin") {
            assert_eq!(t, "sr_RS@latn");
            assert_eq!(super::code_page_of(&t), 1250);
        }
        if let Some(t) = super::c_library_locale_tag("uz_UZ.UTF-8@cyrillic") {
            assert_eq!(t, "uz_UZ@cyrl");
            assert_eq!(super::code_page_of(&t), 1251);
        }
        if let Some(t) = super::c_library_locale_tag("uz_UZ.UTF-8") {
            assert_eq!(t, "uz_UZ@latn");
        }
        // Sakha has no two-letter code: its three-letter one is taken.
        if let Some(t) = super::c_library_locale_tag("sah_RU.UTF-8") {
            assert_eq!(t, "sah_RU@cyrl");
            assert_eq!(super::code_page_of(&t), 1251);
        }
    }

    /// A Japanese character-type locale without address data is still Japanese: the locale's
    /// own name decides. Makes a private `ja_JP.UTF-8` holding only character types (the C
    /// library does not check a character-type file's language, so the installed `C.utf8`
    /// one serves) and reruns this test in a child process pointed at it with `LOCPATH`
    /// (where `C.utf8` is installed as a folder).
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn a_locale_without_address_data_keeps_its_code_page() {
        if std::env::var_os("CW_LOCALE_NOADDR_CHILD").is_some() {
            assert_eq!(
                super::c_library_locale_tag("").as_deref(),
                Some("ja_JP.UTF-8")
            );
            assert_eq!(super::system_code_page(), 932);
            return;
        }
        let root = std::env::temp_dir().join(format!("cw-noaddr-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        let dir = root.join("ja_JP.UTF-8");
        std::fs::create_dir_all(&dir).unwrap();
        if std::fs::copy("/usr/lib/locale/C.utf8/LC_CTYPE", dir.join("LC_CTYPE")).is_err() {
            let _ = std::fs::remove_dir_all(&root);
            return;
        }
        let out = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "image::tests::a_locale_without_address_data_keeps_its_code_page",
            ])
            .env_remove("LC_ALL")
            .env("LANG", "C")
            .env("LC_CTYPE", "ja_JP.UTF-8")
            .env("LOCPATH", &root)
            .env("CW_LOCALE_NOADDR_CHILD", "1")
            .output()
            .unwrap();
        let _ = std::fs::remove_dir_all(&root);
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stdout)
        );
    }

    /// With `LANG` English and `LC_CTYPE` Japanese, the process's locale is Japanese: the
    /// character-type locale decides, not `LANG`'s address data. Reruns this test in a child
    /// process with that environment (where both locales are installed).
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    #[test]
    fn the_character_type_locale_alone_decides() {
        if std::env::var_os("CW_LOCALE_CHILD").is_some() {
            assert_eq!(super::c_library_locale_tag("").as_deref(), Some("ja_JP"));
            assert_eq!(super::system_code_page(), 932);
            return;
        }
        if super::c_library_locale_tag("ja_JP.UTF-8").is_none()
            || super::c_library_locale_tag("en_US.UTF-8").is_none()
        {
            return;
        }
        let out = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "image::tests::the_character_type_locale_alone_decides",
            ])
            .env_remove("LC_ALL")
            .env_remove("LC_ADDRESS")
            .env("LANG", "en_US.UTF-8")
            .env("LC_CTYPE", "ja_JP.UTF-8")
            .env("CW_LOCALE_CHILD", "1")
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stdout)
        );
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
