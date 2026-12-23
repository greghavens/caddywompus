//! The SolidWorks drawing payloads of `atf_extension_data` (§5.1,
//! `atf_swx_drawing_extension_data.proto`): sheet data, images and OLE objects.

use super::proto::{Reader, Writer};
use crate::error::{Result, TranslatorError};

/// `SWXSheetData` (fields 1–4).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SwxSheetData {
    /// Width (1).
    pub width: f64,
    /// Height (2).
    pub height: f64,
    /// Active sheet (3).
    pub active: bool,
    /// Sheet units (4).
    pub units: i32,
}

impl SwxSheetData {
    /// The proto3 encoding.
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.double(1, self.width);
        w.double(2, self.height);
        w.boolean(3, self.active);
        w.int32(4, self.units);
        w.finish()
    }

    /// Parses the proto3 encoding.
    ///
    /// # Errors
    /// Malformed input.
    pub fn decode(b: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(b).fields()? {
            match f {
                1 => out.width = v.as_f64()?,
                2 => out.height = v.as_f64()?,
                3 => out.active = v.as_bool()?,
                4 => out.units = v.as_i32()?,
                _ => {}
            }
        }
        Ok(out)
    }
}

/// One image of `SWXImageContainer` (buffer length 13, bitmap 14, transform 15).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SwxImage {
    /// The buffer length (13).
    pub buffer_length: i32,
    /// The bitmap bytes (14).
    pub bitmap: Vec<u8>,
    /// The placement transform (15, repeated double).
    pub transform: Vec<f64>,
}

/// `SWXImageContainer`: images repeated at field 1.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SwxImageContainer {
    /// The images.
    pub images: Vec<SwxImage>,
}

impl SwxImageContainer {
    /// The proto3 encoding.
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        for i in &self.images {
            let mut m = Writer::new();
            m.int32(13, i.buffer_length);
            m.bytes(14, &i.bitmap);
            m.packed_double(15, &i.transform);
            w.message(1, &m.finish());
        }
        w.finish()
    }

    /// Parses the proto3 encoding.
    ///
    /// # Errors
    /// Malformed input.
    pub fn decode(b: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(b).fields()? {
            if f != 1 {
                continue;
            }
            let mut img = SwxImage::default();
            for (g, x) in Reader::new(v.as_bytes()?).fields()? {
                match g {
                    13 => img.buffer_length = x.as_i32()?,
                    14 => img.bitmap = x.as_bytes()?.to_vec(),
                    15 => img.transform.extend(x.as_packed_f64()?),
                    _ => {}
                }
            }
            if usize::try_from(img.buffer_length).ok() != Some(img.bitmap.len())
                && img.buffer_length != 0
            {
                return Err(TranslatorError::parse(
                    "image buffer length disagrees with its bytes",
                ));
            }
            out.images.push(img);
        }
        Ok(out)
    }
}

/// One OLE record (length 1, bytes 2, aspect 3, boundary points 4).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SwxOleObject {
    /// The data length (1).
    pub length: i32,
    /// The data (2).
    pub data: Vec<u8>,
    /// The display aspect (3).
    pub aspect: i32,
    /// The boundary points (4, repeated double).
    pub boundary: Vec<f64>,
}

/// `SWXOLEObjectContainer`: OLE records repeated at field 1.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SwxOleObjectContainer {
    /// The records.
    pub objects: Vec<SwxOleObject>,
}

impl SwxOleObjectContainer {
    /// The proto3 encoding.
    #[must_use]
    pub fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        for o in &self.objects {
            let mut m = Writer::new();
            m.int32(1, o.length);
            m.bytes(2, &o.data);
            m.int32(3, o.aspect);
            m.packed_double(4, &o.boundary);
            w.message(1, &m.finish());
        }
        w.finish()
    }

    /// Parses the proto3 encoding.
    ///
    /// # Errors
    /// Malformed input.
    pub fn decode(b: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(b).fields()? {
            if f != 1 {
                continue;
            }
            let mut o = SwxOleObject::default();
            for (g, x) in Reader::new(v.as_bytes()?).fields()? {
                match g {
                    1 => o.length = x.as_i32()?,
                    2 => o.data = x.as_bytes()?.to_vec(),
                    3 => o.aspect = x.as_i32()?,
                    4 => o.boundary.extend(x.as_packed_f64()?),
                    _ => {}
                }
            }
            out.objects.push(o);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swx_payloads_round_trip() {
        let s = SwxSheetData {
            width: 0.297,
            height: 0.21,
            active: true,
            units: 1,
        };
        let b = s.encode();
        assert_eq!(b[0], 0x09);
        assert_eq!(SwxSheetData::decode(&b).unwrap(), s);
        let c = SwxImageContainer {
            images: vec![SwxImage {
                buffer_length: 3,
                bitmap: vec![1, 2, 3],
                transform: vec![1.0, 0.0],
            }],
        };
        let e = c.encode();
        // Field 13 length-delimited key is 0x68 (13 << 3 | 0).
        assert!(e.windows(2).any(|w| w == [0x68, 0x03]));
        assert_eq!(SwxImageContainer::decode(&e).unwrap(), c);
        let o = SwxOleObjectContainer {
            objects: vec![SwxOleObject {
                length: 2,
                data: vec![9, 9],
                aspect: 1,
                boundary: vec![0.0, 1.0, 2.0, 3.0],
            }],
        };
        assert_eq!(SwxOleObjectContainer::decode(&o.encode()).unwrap(), o);
    }
}
