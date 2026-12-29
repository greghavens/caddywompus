//! Import of paged DWG databases and drawing templates.

mod entity;
mod r2007;
mod spline;
use super::dwg::{magic_sequence, page_checksum};
pub use entity::{DwgEntity, DwgLayout, Space};
use std::collections::BTreeMap;

fn take<'a>(src: &mut &'a [u8], n: usize) -> Option<&'a [u8]> {
    let (head, tail) = src.split_at_checked(n)?;
    *src = tail;
    Some(head)
}
fn byte(src: &mut &[u8]) -> Option<usize> {
    Some(usize::from(take(src, 1)?[0]))
}
fn word(b: &[u8], i: usize) -> Option<u32> {
    Some(u32::from_le_bytes(
        b.get(i..)?.first_chunk::<4>()?.to_owned(),
    ))
}
fn length(b: &[u8], i: usize) -> Option<usize> {
    usize::try_from(u64::from_le_bytes(*b.get(i..)?.first_chunk::<8>()?)).ok()
}

fn extended(src: &mut &[u8]) -> Option<usize> {
    let mut n = 0usize;
    loop {
        let b = byte(src)?;
        if b != 0 {
            return n.checked_add(b);
        }
        n = n.checked_add(255)?;
    }
}

// The match offset counts backwards from the last byte. Newly copied
// bytes can themselves be the source of the rest of a run.
fn inflate(mut src: &[u8], limit: usize) -> Option<Vec<u8>> {
    let mut dst = Vec::new();
    let mut tail = 0;
    loop {
        if tail == 0 && *src.first()? < 16 {
            let n = byte(&mut src)?;
            tail = if n == 0 {
                18 + extended(&mut src)?
            } else {
                n + 3
            };
        }
        if tail > limit - dst.len() {
            return None;
        }
        dst.extend_from_slice(take(&mut src, tail)?);
        let op = byte(&mut src)?;
        if op == 17 {
            return Some(dst);
        }
        let (count, back, extra) = match op {
            16..=63 => {
                let count = match op {
                    16 => 9 + extended(&mut src)?,
                    32 => 33 + extended(&mut src)?,
                    18..=31 => 2 + (op & 7),
                    _ => op.checked_sub(30)?,
                };
                let low = byte(&mut src)?;
                let high = byte(&mut src)?;
                let base = if op < 32 { 16384 + ((op & 8) << 11) } else { 1 };
                (count, base + (low >> 2) + (high << 6), low & 3)
            }
            64.. => (
                (op >> 4) - 1,
                1 + ((op >> 2) & 3) + (byte(&mut src)? << 2),
                op & 3,
            ),
            _ => return None,
        };
        let start = dst.len().checked_sub(back)?;
        if count > limit - dst.len() {
            return None;
        }
        for i in 0..count {
            dst.push(dst[start + i]);
        }
        tail = extra;
    }
}

fn system(src: &[u8], kind: u32) -> Option<Vec<u8>> {
    let mut header = *src.first_chunk::<20>()?;
    if word(&header, 0)? != kind {
        return None;
    }
    let size = word(&header, 4)? as usize;
    let data = src.get(20..)?.get(..word(&header, 8)? as usize)?;
    let check = word(&header, 16)?;
    header[16..].fill(0);
    if size > 64 << 20 || page_checksum(page_checksum(0, &header), data) != check {
        return None;
    }
    let out = inflate(data, size)?;
    (out.len() == size).then_some(out)
}

fn sections(file: &[u8]) -> Option<BTreeMap<String, Vec<u8>>> {
    let mut h: Vec<_> = file
        .get(128..236)?
        .iter()
        .zip(magic_sequence(108))
        .map(|(a, b)| a ^ b)
        .collect();
    let crc = word(&h, 104)?;
    h[104..].fill(0);
    if length(&h, 52)?.checked_add(108)? > file.len()
        || !h.starts_with(b"AcFssFcAJMB")
        || crc32fast::hash(&h) != crc
    {
        return None;
    }
    let map = system(file.get(256..)?.get(length(&h, 84)?..)?, 0x41630e3b)?;
    let mut entries = map.as_slice();
    let mut pages = BTreeMap::new();
    let mut addr = 256usize;
    while !entries.is_empty() {
        let entry = take(&mut entries, 8)?;
        let id = word(entry, 0)?;
        let size = word(entry, 4)? as usize;
        if (id as i32) < 0 {
            take(&mut entries, 16)?;
        } else if pages.insert(id, (addr, size)).is_some() {
            return None;
        }
        addr = addr.checked_add(size)?;
    }
    let loc = pages.get(&word(&h, 92)?)?.0;
    let directory = system(file.get(loc..)?, 0x4163003b)?;
    let mut records = directory.as_slice();
    let count = word(take(&mut records, 20)?, 0)?;
    let mut out = BTreeMap::new();
    let mut budget = 512usize << 20;
    for _ in 0..count {
        let rec = take(&mut records, 96)?;
        let size = length(rec, 0)?;
        let n = word(rec, 8)? as usize;
        let block = word(rec, 12)? as usize;
        let compressed = word(rec, 20)? == 2;
        let name = rec[32..].split(|&b| b == 0).next()?;
        let refs = take(&mut records, n.checked_mul(16)?)?;
        if !matches!(
            name,
            b"AcDb:Handles" | b"AcDb:AcDbObjects" | b"AcDb:Classes" | b"AcDb:Header"
        ) {
            continue;
        }
        budget = budget.checked_sub(size)?;
        if block == 0 || block > 16 << 20 || size.div_ceil(block) != n {
            return None;
        }
        let mut data = Vec::new();
        for r in refs.as_chunks::<16>().0 {
            let (pos, len) = *pages.get(&word(r, 0)?)?;
            let page = file.get(pos..)?.get(..len)?;
            let mask = 0x4164536b ^ pos as u32;
            let mut hdr = *page.first_chunk::<32>()?;
            for w in hdr.as_chunks_mut::<4>().0 {
                *w = (u32::from_le_bytes(*w) ^ mask).to_le_bytes();
            }
            if word(&hdr, 0)? != 0x4163043b
                || word(&hdr, 4)? != word(rec, 24)?
                || word(&hdr, 8)? != word(r, 4)?
                || length(&hdr, 16)? != data.len()
                || length(r, 8)? != data.len()
            {
                return None;
            }
            let payload = page.get(32..)?.get(..word(&hdr, 8)? as usize)?;
            let sum = page_checksum(0, payload);
            let header_sum = word(&hdr, 24)?;
            hdr[24..28].fill(0);
            if sum != word(&hdr, 28)? || page_checksum(sum, &hdr) != header_sum {
                return None;
            }
            let bytes;
            let decoded = if compressed {
                bytes = inflate(payload, block)?;
                bytes.as_slice()
            } else {
                payload
            };
            data.extend_from_slice(decoded.get(..block.min(size - data.len()))?);
        }
        if data.len() != size
            || out
                .insert(String::from_utf8(name.to_vec()).ok()?, data)
                .is_some()
        {
            return None;
        }
    }
    Some(out)
}

use super::{cad::CadVersion, dwg::crc16};
use crate::error::{FileErrorCode, Result, TranslatorError};

/// A drawing database with each object indexed by its persistent handle.
#[derive(Debug)]
pub struct DwgDocument {
    /// File release.
    pub version: CadVersion,
    /// Object records including custom classes, keyed by handle.
    pub objects: BTreeMap<u64, DwgObject>,
    /// File header variable section, including its framing.
    pub header: Vec<u8>,
    /// DXF class names indexed by their file-specific object codes.
    pub class_names: BTreeMap<u16, String>,
    /// Class definitions, including their framing.
    pub classes: Vec<u8>,
}

/// One database record. Unknown classes retain their data and references.
#[derive(Debug)]
pub struct DwgObject {
    /// Fixed type code or custom class number.
    pub type_code: u16,
    /// Record bytes beginning at the object type.
    pub body: Vec<u8>,
    /// Bit offset to the stream of object references.
    pub handle_start: usize,
}

struct Bits<'a> {
    data: &'a [u8],
    pos: usize,
}
impl Bits<'_> {
    fn bits(&mut self, n: usize) -> Option<u64> {
        let mut x = 0;
        for _ in 0..n {
            x = (x << 1) | u64::from((self.data.get(self.pos / 8)? >> (7 - self.pos % 8)) & 1);
            self.pos += 1;
        }
        Some(x)
    }
    fn little(&mut self, n: usize) -> Option<u64> {
        let mut x = 0;
        for i in 0..n {
            x |= self.bits(8)? << (8 * i);
        }
        Some(x)
    }
    fn handle(&mut self) -> Option<(u64, u64)> {
        let code = self.bits(4)?;
        let len = self.bits(4)? as usize;
        if len > 8 {
            return None;
        }
        Some((code, self.bits(len * 8)?))
    }
    fn object_type(&mut self) -> Option<u16> {
        Some(match self.bits(2)? {
            0 => self.bits(8)? as u16,
            1 => self.bits(8)? as u16 + 0x1f0,
            _ => self.little(2)? as u16,
        })
    }
}

fn modular(input: &mut &[u8], signed: bool) -> Option<i64> {
    let mut value = 0i64;
    for shift in (0..63).step_by(7) {
        let b = byte(input)? as i64;
        if b < 128 {
            if signed && b & 64 != 0 {
                return Some(-(value | ((b & 63) << shift)));
            }
            return Some(value | (b << shift));
        }
        value |= (b & 127) << shift;
    }
    None
}

fn object(legacy: bool, src: &[u8], handle: u64, budget: &mut usize) -> Option<DwgObject> {
    let mut input = src;
    let mut size = 0usize;
    for shift in [0, 15, 30] {
        let part = u16::from_le_bytes(take(&mut input, 2)?.try_into().ok()?);
        size |= usize::from(part & 0x7fff) << shift;
        if part < 0x8000 {
            break;
        }
        if shift == 30 {
            return None;
        }
    }
    let handle_bits = if legacy {
        0
    } else {
        usize::try_from(modular(&mut input, false)?).ok()?
    };
    let body = take(&mut input, size)?;
    *budget = budget.checked_sub(size)?;
    let crc = crc16(0xc0c1, &src[..src.len() - input.len()]);
    if crc != u16::from_le_bytes(*input.first_chunk::<2>()?) {
        return None;
    }
    let handle_start = size.checked_mul(8)?.checked_sub(handle_bits)?;
    let mut bits = Bits { data: body, pos: 0 };
    let (type_code, handle_start) = if legacy {
        (bits.short()?, bits.little(4)? as usize)
    } else {
        (bits.object_type()?, handle_start)
    };
    if handle_start > size * 8 {
        return None;
    }
    if bits.handle()? != (0, handle) || bits.pos > handle_start {
        return None;
    }
    Some(DwgObject {
        type_code,
        body: body.to_vec(),
        handle_start,
    })
}

fn records(legacy: bool, mut map: &[u8], data: &[u8]) -> Option<BTreeMap<u64, DwgObject>> {
    let mut objects = BTreeMap::new();
    let mut budget = data.len();
    loop {
        let size = usize::from(u16::from_be_bytes(*map.first_chunk::<2>()?));
        let run = take(&mut map, size)?;
        if crc16(0xc0c1, run) != u16::from_be_bytes(take(&mut map, 2)?.try_into().ok()?) {
            return None;
        }
        if size == 2 {
            return Some(objects);
        }
        let mut entries = run.get(2..)?;
        let (mut handle, mut offset) = (0u64, 0i64);
        while !entries.is_empty() {
            handle = handle.checked_add(modular(&mut entries, false)? as u64)?;
            offset = offset.checked_add(modular(&mut entries, true)?)?;
            let obj = object(
                legacy,
                data.get(usize::try_from(offset).ok()?..)?,
                handle,
                &mut budget,
            )?;
            if objects.insert(handle, obj).is_some() {
                return None;
            }
        }
    }
}

/// Read an uncompressed 2007 or a 2010, 2013 or 2018 DWG drawing or template.
///
/// # Errors
/// Unsupported release, missing sections, invalid page or object data.
pub fn read_dwg(file: &[u8]) -> Result<DwgDocument> {
    let invalid = || TranslatorError::file(FileErrorCode::InvalidFile, "invalid DWG database");
    let version = match file.get(..6).ok_or_else(invalid)? {
        b"AC1021" => CadVersion::R2007,
        b"AC1024" => CadVersion::R2010,
        b"AC1027" => CadVersion::R2013,
        b"AC1032" => CadVersion::R2018,
        _ => {
            return Err(TranslatorError::file(
                FileErrorCode::VersionNotSupported,
                "unsupported DWG release",
            ));
        }
    };
    let legacy = version == CadVersion::R2007;
    let mut s = if legacy {
        r2007::sections(file)
    } else {
        sections(file)
    }
    .ok_or_else(invalid)?;
    let objects = records(
        legacy,
        s.get("AcDb:Handles").ok_or_else(invalid)?,
        s.get("AcDb:AcDbObjects").ok_or_else(invalid)?,
    )
    .ok_or_else(invalid)?;
    Ok(DwgDocument {
        version,
        objects,
        header: s.remove("AcDb:Header").ok_or_else(invalid)?,
        class_names: entity::class_names(s.get("AcDb:Classes").ok_or_else(invalid)?)
            .unwrap_or_default(),
        classes: s.remove("AcDb:Classes").ok_or_else(invalid)?,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::formats::{
        cad::{CadDatabase, CadVersion},
        dwg::write_dwg,
    };

    #[test]
    fn paged_databases() {
        for v in [
            CadVersion::R2007,
            CadVersion::R2010,
            CadVersion::R2013,
            CadVersion::R2018,
        ] {
            let file = write_dwg(&CadDatabase::new(), v).unwrap();
            assert!(!read_dwg(&file).unwrap().objects.is_empty());
            let mut damaged = file.clone();
            damaged[128] ^= 1;
            assert!(read_dwg(&damaged).is_err());
            for i in (0..file.len()).step_by(137) {
                assert!(read_dwg(&file[..i]).is_err());
            }
        }
        if let Some(path) = std::env::var_os("CW_DWG_SAMPLE") {
            let file = std::fs::read(path).unwrap();
            let doc = read_dwg(&file).unwrap();
            assert!(!doc.class_names.is_empty());
            assert!(!doc.layouts().is_empty());
            assert!(doc.to_drawing().unwrap().sheet_count() > 0);
            assert!(
                doc.objects
                    .values()
                    .any(|o| o.type_code == 0x33 && o.symbol_name().as_deref() == Some("0"))
            );
            for (&id, o) in &doc.objects {
                if matches!(o.type_code, 0x11..=0x13 | 0x1b | 0x23 | 0x4d) {
                    let e = doc.entity(id).expect("drawing geometry");
                    assert_eq!(doc.objects[&e.layer].type_code, 0x33);
                }
            }
        }
    }
}
