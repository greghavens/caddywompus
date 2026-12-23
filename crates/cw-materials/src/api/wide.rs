//! UTF-16 text for asset display names.
//!
//! Names are held as UTF-16 code units, the unit the naming rules count in. A name may hold
//! a lone surrogate (a name shortened between the two halves of a pair keeps the first half),
//! so it is not always valid Unicode; conversion to `String` happens only where a boundary
//! needs it.

use std::fmt;

/// A UTF-16 string that may contain lone surrogates.
#[derive(Clone, PartialEq, Eq, Hash, Default, PartialOrd, Ord)]
pub struct Wide(Vec<u16>);

/// One decoded element of a [`Wide`]: a character or a lone surrogate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    /// A Unicode scalar value.
    Char(char),
    /// A surrogate without its partner.
    Lone(u16),
}

impl Wide {
    /// An empty name.
    #[must_use]
    pub const fn new() -> Self {
        Self(Vec::new())
    }

    /// From code units.
    #[must_use]
    pub const fn from_units(units: Vec<u16>) -> Self {
        Self(units)
    }

    /// The code units.
    #[must_use]
    pub fn units(&self) -> &[u16] {
        &self.0
    }

    /// Number of code units.
    #[must_use]
    pub fn len(&self) -> usize {
        self.0.len()
    }

    /// Whether empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    /// Append a string.
    pub fn push_str(&mut self, s: &str) {
        self.0.extend(s.encode_utf16());
    }

    /// Append another name.
    pub fn push_wide(&mut self, w: &Self) {
        self.0.extend_from_slice(&w.0);
    }

    /// Remove the last code unit (which may split a surrogate pair).
    pub fn pop_unit(&mut self) -> Option<u16> {
        self.0.pop()
    }

    /// The first `n` code units.
    #[must_use]
    pub fn left(&self, n: usize) -> Self {
        Self(self.0[..n.min(self.0.len())].to_vec())
    }

    /// The code units from `n` on.
    #[must_use]
    pub fn mid(&self, n: usize) -> Self {
        Self(self.0[n.min(self.0.len())..].to_vec())
    }

    /// Decode into characters and lone surrogates.
    pub fn decode(&self) -> impl Iterator<Item = Unit> + '_ {
        char::decode_utf16(self.0.iter().copied()).map(|r| match r {
            Ok(c) => Unit::Char(c),
            Err(e) => Unit::Lone(e.unpaired_surrogate()),
        })
    }

    /// Build from decoded elements.
    #[must_use]
    pub fn encode(units: impl IntoIterator<Item = Unit>) -> Self {
        let mut out = Vec::new();
        let mut buf = [0u16; 2];
        for u in units {
            match u {
                Unit::Char(c) => out.extend_from_slice(c.encode_utf16(&mut buf)),
                Unit::Lone(s) => out.push(s),
            }
        }
        Self(out)
    }

    /// The text as a `String`, lone surrogates replaced by U+FFFD.
    #[must_use]
    pub fn to_string_lossy(&self) -> String {
        String::from_utf16_lossy(&self.0)
    }

    /// The text as a `String` when it is valid Unicode.
    #[must_use]
    pub fn to_string_exact(&self) -> Option<String> {
        String::from_utf16(&self.0).ok()
    }

    /// Without leading and trailing whitespace characters.
    #[must_use]
    pub fn trimmed(&self) -> Self {
        let items: Vec<Unit> = self.decode().collect();
        let ws = |u: &Unit| matches!(u, Unit::Char(c) if c.is_whitespace());
        let start = items.iter().position(|u| !ws(u)).unwrap_or(items.len());
        let end = items.iter().rposition(|u| !ws(u)).map_or(start, |e| e + 1);
        Self::encode(items[start..end].iter().copied())
    }

    /// Lower-cased per character (Unicode, locale-independent); lone surrogates kept.
    #[must_use]
    pub fn to_lowercase(&self) -> Self {
        Self::encode(self.decode().flat_map(|u| -> Vec<Unit> {
            match u {
                Unit::Char(c) => c.to_lowercase().map(Unit::Char).collect(),
                Unit::Lone(s) => vec![Unit::Lone(s)],
            }
        }))
    }

    /// Split on whitespace runs, dropping empty parts.
    #[must_use]
    pub fn split_whitespace(&self) -> Vec<Self> {
        let mut out = Vec::new();
        let mut cur = Vec::new();
        for u in self.decode() {
            if matches!(u, Unit::Char(c) if c.is_whitespace()) {
                if !cur.is_empty() {
                    out.push(Self::encode(std::mem::take(&mut cur)));
                }
            } else {
                cur.push(u);
            }
        }
        if !cur.is_empty() {
            out.push(Self::encode(cur));
        }
        out
    }

    /// Whether `needle` occurs as a run of code units.
    #[must_use]
    pub fn contains(&self, needle: &Self) -> bool {
        needle.is_empty()
            || self
                .0
                .windows(needle.len())
                .any(|w| w == needle.0.as_slice())
    }

    /// Whether the last code unit is the given ASCII character.
    #[must_use]
    pub fn ends_with_char(&self, c: u8) -> bool {
        self.0.last() == Some(&u16::from(c))
    }
}

impl From<&str> for Wide {
    fn from(s: &str) -> Self {
        Self(s.encode_utf16().collect())
    }
}

impl From<String> for Wide {
    fn from(s: String) -> Self {
        Self::from(s.as_str())
    }
}

impl From<&String> for Wide {
    fn from(s: &String) -> Self {
        Self::from(s.as_str())
    }
}

impl PartialEq<str> for Wide {
    fn eq(&self, other: &str) -> bool {
        self.0.iter().copied().eq(other.encode_utf16())
    }
}

impl PartialEq<&str> for Wide {
    fn eq(&self, other: &&str) -> bool {
        *self == **other
    }
}

impl fmt::Debug for Wide {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "\"")?;
        for u in self.decode() {
            match u {
                Unit::Char(c) => write!(f, "{}", c.escape_debug())?,
                Unit::Lone(s) => write!(f, "\\u{{{s:x}}}")?,
            }
        }
        write!(f, "\"")
    }
}

impl fmt::Display for Wide {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.to_string_lossy())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lone_surrogates_survive() {
        let mut w = Wide::from("a\u{1F600}");
        assert_eq!(w.len(), 3);
        w.pop_unit();
        assert_eq!(w.units(), &[0x61, 0xD83D]);
        assert_eq!(w.to_string_exact(), None);
        assert_eq!(w.to_string_lossy(), "a\u{FFFD}");
        assert_eq!(w.to_lowercase(), w);
        assert_eq!(format!("{w:?}"), "\"a\\u{d83d}\"");
    }

    #[test]
    fn text_operations() {
        let w = Wide::from("\u{a0} Steel Red \t");
        assert_eq!(w.trimmed(), "Steel Red");
        assert_eq!(
            w.to_lowercase().split_whitespace(),
            [Wide::from("steel"), Wide::from("red")]
        );
        assert!(Wide::from("steel").contains(&Wide::from("tee")));
        assert!(Wide::from("x(").ends_with_char(b'('));
        assert_eq!(Wide::from("abc").left(2), "ab");
        assert_eq!(Wide::from("abc").mid(1), "bc");
        // Code-unit order.
        assert!(Wide::from("\u{FF21}").units() > Wide::from("\u{1F600}").units());
    }
}
