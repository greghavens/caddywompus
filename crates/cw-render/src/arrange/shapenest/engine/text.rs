//! Fields of the engine's option strings: the text between separators, read as numbers.

use super::{Engine, Ptr};

/// Characters that count as blank at the ends of a field.
fn blank(c: u8) -> bool {
    c == b' ' || c == b'\t' || c == 0
}

/// Field `nth` (from 1) of `s`, split at `sep`, without blanks around it or one pair of
/// quotes. Past the last separator the last field stands.
pub(crate) fn field(s: &[u8], sep: u8, nth: i32) -> &[u8] {
    let len = s.iter().rposition(|&c| !blank(c)).map_or(0, |k| k + 1);
    // One-based ends of the field, as positions.
    let (mut from, mut to) = (0, -1i64);
    for _ in 0..nth {
        from = to + 2;
        if from <= len as i64 {
            let start = from as usize - 1;
            to = match s[start..len].iter().position(|&c| c == sep) {
                Some(k) => (start + k) as i64,
                None => len as i64,
            };
        }
    }
    if from < 1 || to < from {
        return &[];
    }
    let mut f = &s[from as usize - 1..to as usize];
    while let Some((&c, rest)) = f.split_last() {
        if !blank(c) {
            break;
        }
        f = rest;
    }
    while let Some((&c, rest)) = f.split_first() {
        if !blank(c) {
            break;
        }
        f = rest;
    }
    if 1 < f.len() && f[0] == b'"' && f[f.len() - 1] == b'"' {
        f = &f[1..f.len() - 1];
    }
    f
}

/// Field `nth` of `s` as a whole number, 0 when it is not one.
pub(crate) fn parse_int(s: &[u8], sep: u8, nth: i32) -> i32 {
    std::str::from_utf8(field(s, sep, nth))
        .ok()
        .and_then(|t| t.trim().parse().ok())
        .unwrap_or(0)
}

/// Field `nth` of `s` as a number, 0 when it is not one.
pub(crate) fn parse_real(s: &[u8], sep: u8, nth: i32) -> f32 {
    let f = field(s, sep, nth);
    if !f.contains(&b'.') {
        return parse_int(s, sep, nth) as f32;
    }
    std::str::from_utf8(f)
        .ok()
        .and_then(|t| t.trim().parse().ok())
        .unwrap_or(0.0)
}

impl Engine {
    /// The `len` characters at `p`.
    pub(crate) fn text(&self, p: Ptr, len: i32) -> Vec<u8> {
        (0..len as Ptr).map(|k| self.m.b(p + k)).collect()
    }

    /// The third field, split at `x`, of string `*idx` of the pool (its first `len`
    /// characters) as a number: the material width in a name.
    pub(crate) fn width_in_name(&mut self, idx: Ptr, len: i32) -> f32 {
        let mark = self.mark();
        let name = self.alloc(len as usize);
        self.pool_string(idx, name, len);
        let s = self.text(name, len);
        self.release(mark);
        parse_real(&s, b'x', 3)
    }
}
