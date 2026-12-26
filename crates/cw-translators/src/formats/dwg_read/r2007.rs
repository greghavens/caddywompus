//! The uncompressed 2007 container. Remove interleaving, validate each
//! codeword, then assemble the named streams from the two system maps.

use super::{length, take, word};
use crate::formats::dwg::{
    checked_codewords, crc64_mirrored, crc64_normal, r21_checksum, update_seed1, update_seed2,
};
use std::collections::BTreeMap;

fn u64_at(b: &[u8], at: usize) -> Option<u64> {
    Some(u64::from_le_bytes(*b.get(at..)?.first_chunk()?))
}

fn map(src: &[u8], len: usize, copies: usize, crc: u64) -> Option<Vec<u8>> {
    let total = len.checked_next_multiple_of(8)?.checked_mul(copies)?;
    if total > 64 << 20 {
        return None;
    }
    let mut bytes = checked_codewords(src, total.div_ceil(239), true, true)?;
    if bytes.len() < len {
        return None;
    }
    bytes.truncate(len);
    (crc64_mirrored(update_seed1(0, len), &bytes) == crc).then_some(bytes)
}

pub(super) fn sections(file: &[u8]) -> Option<BTreeMap<String, Vec<u8>>> {
    let head = checked_codewords(file.get(128..)?, 3, true, true)?;
    if word(&head, 24)? as i32 != -272 {
        return None;
    }
    let h = head.get(32..304)?;
    if length(h, 8)? != file.len()
        || u64_at(&head, 16)? != crc64_normal(update_seed2(0, h.len()), h)
    {
        return None;
    }
    let body = file.get(0x480..)?;
    if length(h, 0x50)? != length(h, 0x58)? || length(h, 0xb0)? != length(h, 0xc8)? {
        return None;
    }
    let pages = map(
        body.get(length(h, 0x38)?..)?,
        length(h, 0x50)?,
        length(h, 0x18)?,
        u64_at(h, 0x80)?,
    )?;
    let mut index = BTreeMap::new();
    let mut cursor = body;
    let mut page_map = pages.as_slice();
    while !page_map.is_empty() {
        let entry = take(&mut page_map, 16)?;
        let page = take(&mut cursor, length(entry, 0)?)?;
        if index.insert(length(entry, 8)?, page).is_some() {
            return None;
        }
    }
    let directory = map(
        index.get(&length(h, 0xc0)?)?,
        length(h, 0xb0)?,
        length(h, 0xd8)?,
        u64_at(h, 0xa8)?,
    )?;
    let mut src = directory.as_slice();
    let mut result = BTreeMap::new();
    let mut budget = 512usize << 20;
    while !src.is_empty() {
        let rec = take(&mut src, 64)?;
        let size = length(rec, 0)?;
        let name = take(&mut src, length(rec, 32)?)?;
        let units: Vec<_> = name
            .as_chunks::<2>()
            .0
            .iter()
            .map(|b| u16::from_le_bytes(*b))
            .take_while(|&x| x != 0)
            .collect();
        let name = String::from_utf16(&units).ok()?;
        let refs = take(&mut src, length(rec, 56)?.checked_mul(56)?)?;
        if !matches!(
            name.as_str(),
            "AcDb:Handles" | "AcDb:AcDbObjects" | "AcDb:Header" | "AcDb:Classes"
        ) {
            continue;
        }
        budget = budget.checked_sub(size)?;
        let mut data = Vec::new();
        for r in refs.as_chunks::<56>().0 {
            let len = length(r, 24)?;
            if len > size - data.len() || length(r, 32)? != len || length(r, 0)? != data.len() {
                return None;
            }
            let page = index.get(&length(r, 16)?)?;
            let blocks = len.next_multiple_of(8).div_ceil(251);
            let bytes = checked_codewords(page, blocks, false, length(rec, 48)? == 4)?;
            let chunk = bytes.get(..len)?;
            if u64::from(r21_checksum(0, chunk)) != u64_at(r, 40)?
                || crc64_mirrored(update_seed1(0, len), chunk) != u64_at(r, 48)?
            {
                return None;
            }
            data.extend_from_slice(chunk);
        }
        if data.len() != size || result.insert(name, data).is_some() {
            return None;
        }
    }
    Some(result)
}
