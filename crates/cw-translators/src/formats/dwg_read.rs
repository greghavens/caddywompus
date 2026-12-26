//! Import of paged DWG databases and drawing templates.

use super::dwg::{magic_sequence, page_checksum};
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
        if block > 16 << 20 || size > block.checked_mul(n)? {
            return None;
        }
        let mut data = Vec::new();
        for r in refs.chunks_exact(16) {
            let (pos, len) = *pages.get(&word(r, 0)?)?;
            let page = file.get(pos..)?.get(..len)?;
            let mask = 0x4164536b ^ pos as u32;
            let mut hdr = *page.first_chunk::<32>()?;
            for w in hdr.chunks_exact_mut(4) {
                w.copy_from_slice(&(word(w, 0)? ^ mask).to_le_bytes());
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::formats::{
        cad::{CadDatabase, CadVersion},
        dwg::write_dwg,
    };

    #[test]
    fn paged_databases() {
        for v in [CadVersion::R2010, CadVersion::R2013, CadVersion::R2018] {
            let file = write_dwg(&CadDatabase::new(), v).unwrap();
            assert_eq!(sections(&file).unwrap().len(), 4);
            for i in (0..file.len()).step_by(137) {
                assert!(sections(&file[..i]).is_none());
            }
        }
        if let Some(path) = std::env::var_os("CW_DWG_SAMPLE") {
            let file = std::fs::read(path).unwrap();
            assert_eq!(sections(&file).unwrap().len(), 4);
        }
    }
}
