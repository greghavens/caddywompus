//! The TrueType facts a PDF writer needs to embed a font as real text: units per em,
//! bounding box, ascent, descent, cap height, italic angle, the PostScript name, and the
//! advance width of each character through the Unicode `cmap`.

use crate::error::{Result, TranslatorError};

/// A parsed TrueType font.
#[derive(Clone, Debug, PartialEq)]
pub struct TrueTypeFont {
    /// The font file.
    pub data: Vec<u8>,
    /// `head.unitsPerEm`.
    pub units_per_em: u16,
    /// `head` bounding box: x min, y min, x max, y max (font units).
    pub bbox: [i16; 4],
    /// `hhea.ascender`.
    pub ascent: i16,
    /// `hhea.descender`.
    pub descent: i16,
    /// `OS/2.sCapHeight` when present, else the ascent.
    pub cap_height: i16,
    /// `post.italicAngle` in degrees.
    pub italic_angle: f64,
    /// The PostScript name (`name` id 6), spaces removed; `Font` when absent.
    pub postscript_name: String,
    /// The family name (`name` id 16, else 1); empty when absent.
    pub family: String,
    /// Bold (`OS/2` selection bit 5, else `head` style bit 0).
    pub bold: bool,
    /// Italic (`OS/2` selection bit 0, else `head` style bit 1).
    pub italic: bool,
    advances: Vec<u16>,
    /// Unicode code point to glyph id pairs, sorted.
    cmap: Vec<(u32, u16)>,
}

fn bad(msg: &str) -> TranslatorError {
    TranslatorError::invalid(format!("TrueType font: {msg}"))
}

fn u16_at(d: &[u8], at: usize) -> Result<u16> {
    d.get(at..at + 2)
        .map(|b| u16::from_be_bytes([b[0], b[1]]))
        .ok_or_else(|| bad("truncated table"))
}

fn i16_at(d: &[u8], at: usize) -> Result<i16> {
    u16_at(d, at).map(|v| v as i16)
}

fn u32_at(d: &[u8], at: usize) -> Result<u32> {
    d.get(at..at + 4)
        .map(|b| u32::from_be_bytes([b[0], b[1], b[2], b[3]]))
        .ok_or_else(|| bad("truncated table"))
}

impl TrueTypeFont {
    /// Parses a font file (a single font, `0x00010000` or `true` tag).
    ///
    /// # Errors
    /// A missing required table (`head`, `hhea`, `hmtx`, `cmap`) or truncated data.
    pub fn parse(data: Vec<u8>) -> Result<Self> {
        let tag = u32_at(&data, 0)?;
        if tag != 0x0001_0000 && &data[..4] != b"true" {
            return Err(bad("not a TrueType outline font"));
        }
        let n = usize::from(u16_at(&data, 4)?);
        let mut tables = std::collections::HashMap::new();
        for i in 0..n {
            let rec = 12 + 16 * i;
            let name = data
                .get(rec..rec + 4)
                .ok_or_else(|| bad("truncated table directory"))?;
            let off = u32_at(&data, rec + 8)? as usize;
            let len = u32_at(&data, rec + 12)? as usize;
            if off.checked_add(len).is_none_or(|e| e > data.len()) {
                return Err(bad("table outside the file"));
            }
            tables.insert(<[u8; 4]>::try_from(name).unwrap_or_default(), (off, len));
        }
        let table = |t: &[u8; 4]| -> Result<&[u8]> {
            let &(o, l) = tables
                .get(t)
                .ok_or_else(|| bad(&format!("no {} table", String::from_utf8_lossy(t))))?;
            Ok(&data[o..o + l])
        };
        let head = table(b"head")?;
        let units_per_em = u16_at(head, 18)?;
        let bbox = [
            i16_at(head, 36)?,
            i16_at(head, 38)?,
            i16_at(head, 40)?,
            i16_at(head, 42)?,
        ];
        let hhea = table(b"hhea")?;
        let ascent = i16_at(hhea, 4)?;
        let descent = i16_at(hhea, 6)?;
        let n_metrics = usize::from(u16_at(hhea, 34)?);
        let hmtx = table(b"hmtx")?;
        let advances = (0..n_metrics)
            .map(|i| u16_at(hmtx, 4 * i))
            .collect::<Result<Vec<_>>>()?;
        let cap_height = table(b"OS/2")
            .ok()
            .filter(|t| u16_at(t, 0).is_ok_and(|v| v >= 2))
            .and_then(|t| i16_at(t, 88).ok())
            .unwrap_or(ascent);
        let italic_angle = table(b"post")
            .ok()
            .and_then(|t| u32_at(t, 4).ok())
            .map_or(0.0, |v| f64::from(v as i32) / 65536.0);
        let postscript_name = table(b"name")
            .ok()
            .and_then(|t| name_string(t, 6).ok().flatten())
            .map(|s| {
                s.chars()
                    .filter(|c| c.is_ascii_graphic() && !"[](){}<>/%".contains(*c))
                    .collect::<String>()
            })
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| "Font".into());
        let family = table(b"name")
            .ok()
            .and_then(|t| {
                name_string(t, 16)
                    .ok()
                    .flatten()
                    .or_else(|| name_string(t, 1).ok().flatten())
            })
            .unwrap_or_default();
        let mac_style = u16_at(head, 44).unwrap_or(0);
        let selection = table(b"OS/2").ok().and_then(|t| u16_at(t, 62).ok());
        let (bold, italic) = match selection {
            Some(f) => (f & 0x20 != 0, f & 0x01 != 0),
            None => (mac_style & 1 != 0, mac_style & 2 != 0),
        };
        let cmap = parse_cmap(table(b"cmap")?)?;
        Ok(Self {
            data,
            units_per_em,
            bbox,
            ascent,
            descent,
            cap_height,
            italic_angle,
            postscript_name,
            family,
            bold,
            italic,
            advances,
            cmap,
        })
    }

    /// The glyph of a character (0 when the font has none).
    #[must_use]
    pub fn glyph(&self, c: char) -> u16 {
        self.cmap
            .binary_search_by_key(&u32::from(c), |&(u, _)| u)
            .map_or(0, |i| self.cmap[i].1)
    }

    /// A character's advance width in 1/1000 em, as PDF widths are given.
    #[must_use]
    pub fn width_1000(&self, c: char) -> f64 {
        let g = usize::from(self.glyph(c));
        let adv = self
            .advances
            .get(g)
            .or(self.advances.last())
            .copied()
            .unwrap_or(0);
        f64::from(adv) * 1000.0 / f64::from(self.units_per_em.max(1))
    }

    /// A value in font units scaled to 1/1000 em.
    #[must_use]
    pub fn scale_1000(&self, v: i16) -> f64 {
        f64::from(v) * 1000.0 / f64::from(self.units_per_em.max(1))
    }
}

/// A `name` table string (Unicode or Windows records decoded as UTF-16, others as
/// single bytes); the first non-empty record of the id.
fn name_string(t: &[u8], id: u16) -> Result<Option<String>> {
    let count = usize::from(u16_at(t, 2)?);
    let strings = usize::from(u16_at(t, 4)?);
    for i in 0..count {
        let r = 6 + 12 * i;
        let (platform, name_id) = (u16_at(t, r)?, u16_at(t, r + 6)?);
        if name_id != id {
            continue;
        }
        let len = usize::from(u16_at(t, r + 8)?);
        let off = strings + usize::from(u16_at(t, r + 10)?);
        let Some(raw) = t.get(off..off + len) else {
            continue;
        };
        let s = if platform == 3 || platform == 0 {
            let units: Vec<u16> = raw
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| u16::from_be_bytes(*c))
                .collect();
            String::from_utf16_lossy(&units)
        } else {
            raw.iter().map(|&b| char::from(b)).collect()
        };
        let s = s.trim().to_owned();
        if !s.is_empty() {
            return Ok(Some(s));
        }
    }
    Ok(None)
}

/// The Unicode mapping from a format 4 (BMP) or format 12 subtable.
fn parse_cmap(t: &[u8]) -> Result<Vec<(u32, u16)>> {
    let n = usize::from(u16_at(t, 2)?);
    let mut best: Option<(u8, usize)> = None;
    for i in 0..n {
        let r = 4 + 8 * i;
        let (platform, encoding) = (u16_at(t, r)?, u16_at(t, r + 2)?);
        let off = u32_at(t, r + 4)? as usize;
        let format = u16_at(t, off)?;
        let rank = match (platform, encoding, format) {
            (3, 10, 12) | (0, 4 | 6, 12) => 3,
            (3, 1, 4) | (0, _, 4) => 2,
            _ => 0,
        };
        if rank > 0 && best.is_none_or(|(b, _)| rank > b) {
            best = Some((rank, off));
        }
    }
    let Some((_, off)) = best else {
        return Err(bad("no Unicode character map"));
    };
    let s = &t[off..];
    let mut map = Vec::new();
    match u16_at(s, 0)? {
        4 => {
            let segs = usize::from(u16_at(s, 6)? / 2);
            let ends = 14;
            let starts = ends + 2 * segs + 2;
            let deltas = starts + 2 * segs;
            let ranges = deltas + 2 * segs;
            for k in 0..segs {
                let end = u16_at(s, ends + 2 * k)?;
                let start = u16_at(s, starts + 2 * k)?;
                let delta = u16_at(s, deltas + 2 * k)?;
                let ro = usize::from(u16_at(s, ranges + 2 * k)?);
                if start == 0xFFFF {
                    continue;
                }
                for c in start..=end {
                    let g = if ro == 0 {
                        c.wrapping_add(delta)
                    } else {
                        let at = ranges + 2 * k + ro + 2 * usize::from(c - start);
                        match u16_at(s, at)? {
                            0 => 0,
                            g => g.wrapping_add(delta),
                        }
                    };
                    if g != 0 {
                        map.push((u32::from(c), g));
                    }
                    if c == u16::MAX {
                        break;
                    }
                }
            }
        }
        12 => {
            let groups = u32_at(s, 12)? as usize;
            for k in 0..groups {
                let g = 16 + 12 * k;
                let (a, b, first) = (u32_at(s, g)?, u32_at(s, g + 4)?, u32_at(s, g + 8)?);
                for c in a..=b.min(a + 0x1_0000) {
                    let glyph = first + (c - a);
                    if let Ok(glyph) = u16::try_from(glyph) {
                        map.push((c, glyph));
                    }
                }
            }
        }
        _ => return Err(bad("unsupported character map format")),
    }
    map.sort_unstable();
    map.dedup_by_key(|e| e.0);
    Ok(map)
}

/// Builds a small TrueType file with the tables this parser reads (for tests).
#[cfg(test)]
pub(crate) fn test_font() -> Vec<u8> {
    fn be16(v: &mut Vec<u8>, x: u16) {
        v.extend_from_slice(&x.to_be_bytes());
    }
    // Glyphs: 0 .notdef (500), 1 'A' (600), 2 'B' (700), 3 space (250).
    let mut head = vec![0u8; 54];
    head[18..20].copy_from_slice(&1000u16.to_be_bytes());
    for (i, v) in [-50i16, -200, 1000, 900].iter().enumerate() {
        head[36 + 2 * i..38 + 2 * i].copy_from_slice(&v.to_be_bytes());
    }
    // Style bits: bold.
    head[45] = 1;
    let mut hhea = vec![0u8; 36];
    hhea[4..6].copy_from_slice(&800i16.to_be_bytes());
    hhea[6..8].copy_from_slice(&(-200i16).to_be_bytes());
    hhea[34..36].copy_from_slice(&4u16.to_be_bytes());
    let mut hmtx = Vec::new();
    for w in [500u16, 600, 700, 250] {
        be16(&mut hmtx, w);
        be16(&mut hmtx, 0);
    }
    // cmap format 4: segments [0x20,0x20] -> 3, [0x41,0x42] -> 1,2, [0xFFFF].
    let mut sub = Vec::new();
    be16(&mut sub, 4);
    be16(&mut sub, 0);
    be16(&mut sub, 0);
    be16(&mut sub, 6);
    for _ in 0..3 {
        be16(&mut sub, 0);
    }
    for e in [0x20u16, 0x42, 0xFFFF] {
        be16(&mut sub, e);
    }
    be16(&mut sub, 0);
    for s in [0x20u16, 0x41, 0xFFFF] {
        be16(&mut sub, s);
    }
    for d in [3u16.wrapping_sub(0x20), 1u16.wrapping_sub(0x41), 1] {
        be16(&mut sub, d);
    }
    for _ in 0..3 {
        be16(&mut sub, 0);
    }
    let len = u16::try_from(sub.len()).unwrap_or(0);
    sub[2..4].copy_from_slice(&len.to_be_bytes());
    let mut cmap = Vec::new();
    be16(&mut cmap, 0);
    be16(&mut cmap, 1);
    be16(&mut cmap, 3);
    be16(&mut cmap, 1);
    cmap.extend_from_slice(&12u32.to_be_bytes());
    cmap.extend_from_slice(&sub);
    let mut name = Vec::new();
    let ps: Vec<u8> = "Test Sans"
        .encode_utf16()
        .flat_map(u16::to_be_bytes)
        .collect();
    // Two records sharing one string: the PostScript name (6) and the family (1).
    for x in [0u16, 2, 30] {
        be16(&mut name, x);
    }
    for id in [6u16, 1] {
        for x in [3u16, 1, 0x409, id] {
            be16(&mut name, x);
        }
        be16(&mut name, u16::try_from(ps.len()).unwrap_or(0));
        be16(&mut name, 0);
    }
    name.extend_from_slice(&ps);
    let tables: [(&[u8; 4], Vec<u8>); 5] = [
        (b"cmap", cmap),
        (b"head", head),
        (b"hhea", hhea),
        (b"hmtx", hmtx),
        (b"name", name),
    ];
    let mut out = Vec::new();
    out.extend_from_slice(&0x0001_0000u32.to_be_bytes());
    be16(&mut out, 5);
    for _ in 0..3 {
        be16(&mut out, 0);
    }
    let mut off = 12 + 16 * tables.len();
    let mut body = Vec::new();
    for (tag, t) in &tables {
        out.extend_from_slice(*tag);
        out.extend_from_slice(&0u32.to_be_bytes());
        out.extend_from_slice(&u32::try_from(off).unwrap_or(0).to_be_bytes());
        out.extend_from_slice(&u32::try_from(t.len()).unwrap_or(0).to_be_bytes());
        body.extend_from_slice(t);
        while body.len() % 4 != 0 {
            body.push(0);
        }
        off = 12 + 16 * tables.len() + body.len();
    }
    out.extend_from_slice(&body);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_metrics_and_cmap() {
        let f = TrueTypeFont::parse(test_font()).unwrap();
        assert_eq!(f.units_per_em, 1000);
        assert_eq!(f.bbox, [-50, -200, 1000, 900]);
        assert_eq!((f.ascent, f.descent, f.cap_height), (800, -200, 800));
        assert_eq!(f.postscript_name, "TestSans");
        assert_eq!(f.family, "Test Sans");
        // Without an OS/2 table the style comes from the head style bits.
        assert!(f.bold && !f.italic);
        assert_eq!(f.glyph('A'), 1);
        assert_eq!(f.glyph('B'), 2);
        assert_eq!(f.glyph(' '), 3);
        assert_eq!(f.glyph('Z'), 0);
        assert!((f.width_1000('B') - 700.0).abs() < 1e-9);
        assert!((f.width_1000('Z') - 500.0).abs() < 1e-9);
    }

    #[test]
    fn rejects_other_files() {
        assert!(TrueTypeFont::parse(b"OTTO\0\0\0\0\0\0\0\0".to_vec()).is_err());
        assert!(TrueTypeFont::parse(vec![0, 1, 0, 0, 0, 0]).is_err());
    }
}
