//! Atom-tokenised document encoding (spec section 3.3).
//!
//! Inside `<spd>` and `<metaspd>` every element name, attribute name, attribute value and text
//! content is an atom reference, not literal text. The atom table is a sequence of `<a>text</a>`
//! entries (XML-escaped); the n-th entry (0-based) is atom n. References are written in a
//! little-endian base-64 positional code over the alphabet
//!
//! ```text
//! . 0 1 2 3 4 5 6 7 8 9 A … Z _ a … z      (64 symbols, '.' = 0, '0' = 1, … 'z' = 63)
//! ```
//!
//! with the first character the least significant digit: `z` = 63, `.0` = 64, `00` = 65,
//! `.1` = 128. Because names can start with a digit or `.`, the segment is not well-formed XML
//! and is tokenised with the simple tag/attribute/text scanner here, not an XML parser.

use crate::error::{MaterialsError, Result};

/// The 64-symbol alphabet of the positional code; index in the slice is the digit value.
pub const ALPHABET: &[u8; 64] =
    b".0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ_abcdefghijklmnopqrstuvwxyz";

/// Decode one atom reference. Returns `None` when the text holds a symbol outside the alphabet.
#[must_use]
pub fn decode_atom_ref(text: &str) -> Option<usize> {
    let mut value: usize = 0;
    let mut scale: usize = 1;
    for ch in text.bytes() {
        let digit = ALPHABET
            .iter()
            .position(|&b| b == ch)?;
        value += scale * digit;
        scale *= 64;
    }
    Some(value)
}

/// Encode an atom index in the little-endian positional code.
#[must_use]
pub fn encode_atom_ref(mut value: usize) -> String {
    if value == 0 {
        return ".".to_string();
    }
    let mut out = Vec::new();
    while value > 0 {
        out.push(ALPHABET[value % 64]);
        value /= 64;
    }
    // SAFETY: every byte pushed is from ALPHABET, valid ASCII.
    String::from_utf8(out).unwrap()
}

/// The atom table of one document: the serialized table order is the only authority for the
/// index-to-text mapping.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AtomTable {
    atoms: Vec<String>,
}

impl AtomTable {
    /// The atoms in table order.
    #[must_use]
    pub fn atoms(&self) -> &[String] {
        &self.atoms
    }

    /// Number of atoms.
    #[must_use]
    pub fn len(&self) -> usize {
        self.atoms.len()
    }

    /// True when the table is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.atoms.is_empty()
    }

    /// Look up one atom by index.
    #[must_use]
    pub fn get(&self, index: usize) -> Option<&str> {
        self.atoms.get(index).map(String::as_str)
    }

    /// Append an atom (used when authoring a new document; the authoring order is U-AL-3).
    pub fn push(&mut self, text: impl Into<String>) -> usize {
        self.atoms.push(text.into());
        self.atoms.len() - 1
    }

    /// Index of `text` if present, else append it and return the new index.
    pub fn intern(&mut self, text: &str) -> usize {
        if let Some(pos) = self.atoms.iter().position(|a| a == text) {
            return pos;
        }
        self.push(text)
    }

    /// Parse the `<atom_table>…</atom_table>` region: a sequence of `<a>text</a>` entries with
    /// XML-escaped text.
    pub fn parse(region: &[u8]) -> Result<Self> {
        let text = std::str::from_utf8(region)
            .map_err(|e| MaterialsError::MalformedDocument(format!("atom table is not UTF-8: {e}")))?;
        let mut atoms = Vec::new();
        let mut rest = text;
        while let Some(start) = rest.find("<a>") {
            rest = &rest[start + 3..];
            let end = rest
                .find("</a>")
                .ok_or_else(|| MaterialsError::MalformedDocument("unterminated <a> atom".into()))?;
            atoms.push(xml_unescape(&rest[..end]));
            rest = &rest[end + 4..];
        }
        Ok(Self { atoms })
    }

    /// Serialize the table region (byte-exact for a round-tripped table).
    #[must_use]
    pub fn serialize(&self) -> String {
        let mut out = String::from("<atom_table>");
        for atom in &self.atoms {
            out.push_str("<a>");
            out.push_str(&xml_escape(atom));
            out.push_str("</a>");
        }
        out.push_str("</atom_table>");
        out
    }
}

/// XML-escape the three characters element text cannot carry literally.
#[must_use]
pub fn xml_escape(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for ch in text.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            _ => out.push(ch),
        }
    }
    out
}

/// Unescape the named XML entities in atom text and attribute content.
#[must_use]
pub fn xml_unescape(text: &str) -> String {
    if !text.contains('&') {
        return text.to_string();
    }
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(pos) = rest.find('&') {
        out.push_str(&rest[..pos]);
        rest = &rest[pos + 1..];
        let (entity, tail) = match rest.find(';') {
            Some(end) if end - pos < 10 => rest.split_at(end),
            _ => (rest, ""),
        };
        match entity {
            "amp" => out.push('&'),
            "lt" => out.push('<'),
            "gt" => out.push('>'),
            "quot" => out.push('"'),
            "apos" => out.push('\''),
            _ => {
                out.push('&');
                out.push_str(entity);
                if !tail.is_empty() {
                    out.push(';');
                }
            }
        }
        rest = tail;
    }
    out.push_str(rest);
    out
}

/// One tokenised event of the atom-encoded document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Event {
    /// A start tag; name and attribute values are decoded through the atom table.
    StartTag {
        /// Element name text.
        name: String,
        /// Attribute (key, value) pairs in document order, decoded.
        attrs: Vec<(String, String)>,
        /// True for `<tag/>`.
        self_closing: bool,
    },
    /// An end tag; name decoded.
    EndTag {
        /// Element name text.
        name: String,
    },
    /// Text content: whitespace-separated atom references, decoded and rejoined with single
    /// spaces (the documents carry no whitespace between elements).
    Text {
        /// Decoded text.
        value: String,
    },
}

/// The simple tag/attribute/text scanner. It is not an XML parser: names and values are plain
/// runs terminated by the delimiter characters, which is all the atom documents need.
pub struct Scanner<'a> {
    data: &'a [u8],
    pos: usize,
    atoms: &'a AtomTable,
}

impl<'a> Scanner<'a> {
    /// New scanner over the part of the document before `<atom_table>`.
    #[must_use]
    pub fn new(data: &'a [u8], atoms: &'a AtomTable) -> Self {
        Self { data, pos: 0, atoms }
    }

    /// Resolve one atom reference; out-of-range references fail the whole library (U-AL-28).
    fn resolve(&self, text: &str) -> Result<String> {
        match decode_atom_ref(text) {
            Some(index) => self
                .atoms
                .get(index)
                .map_or_else(|| Err(MaterialsError::AtomOutOfRange {
                    reference: text.to_string(),
                    table_len: self.atoms.len(),
                }), ToString::to_string),
            None => Ok(text.to_string()),
        }
    }

    /// Next event, or `None` at end of input.
    pub fn next_event(&mut self) -> Result<Option<Event>> {
        loop {
            if self.pos >= self.data.len() {
                return Ok(None);
            }
            if self.data[self.pos] != b'<' {
                // Text run up to the next tag.
                let start = self.pos;
                while self.pos < self.data.len() && self.data[self.pos] != b'<' {
                    self.pos += 1;
                }
                let raw = &self.data[start..self.pos];
                let mut value = String::new();
                for token in raw.split(|b| b.is_ascii_whitespace()) {
                    if token.is_empty() {
                        continue;
                    }
                    if !value.is_empty() {
                        value.push(' ');
                    }
                    value.push_str(&self.resolve(&String::from_utf8_lossy(token))?);
                }
                if !value.is_empty() {
                    return Ok(Some(Event::Text { value }));
                }
                // Whitespace-only run between elements: no event, keep scanning.
                continue;
            }

        // Tag.
        self.pos += 1; // consume '<'
        let closing = self.pos < self.data.len() && self.data[self.pos] == b'/';
        if closing {
            self.pos += 1;
        }
        let name_start = self.pos;
        while self.pos < self.data.len() && !self.data[self.pos].is_ascii_whitespace() && self.data[self.pos] != b'>' && self.data[self.pos] != b'/' {
            self.pos += 1;
        }
        let name = self.resolve(&String::from_utf8_lossy(&self.data[name_start..self.pos]))?;
        if closing {
            // `</name>`
            while self.pos < self.data.len() && self.data[self.pos] != b'>' {
                self.pos += 1;
            }
            self.pos += 1; // consume '>'
            return Ok(Some(Event::EndTag { name }));
        }

        let mut attrs = Vec::new();
        let mut self_closing = false;
        loop {
            while self.pos < self.data.len() && self.data[self.pos].is_ascii_whitespace() {
                self.pos += 1;
            }
            if self.pos >= self.data.len() {
                return Err(MaterialsError::MalformedDocument("unterminated tag".into()));
            }
            match self.data[self.pos] {
                b'>' => {
                    self.pos += 1;
                    break;
                }
                b'/' => {
                    self.pos += 1;
                    self_closing = true;
                    break;
                }
                _ => {}
            }
            let key_start = self.pos;
            while self.pos < self.data.len() && self.data[self.pos] != b'=' && self.data[self.pos] != b'>' && !self.data[self.pos].is_ascii_whitespace() {
                self.pos += 1;
            }
            let key = self.resolve(&String::from_utf8_lossy(&self.data[key_start..self.pos]))?;
            while self.pos < self.data.len() && self.data[self.pos].is_ascii_whitespace() {
                self.pos += 1;
            }
            let mut value = String::new();
            if self.pos < self.data.len() && self.data[self.pos] == b'=' {
                self.pos += 1;
                while self.pos < self.data.len() && self.data[self.pos].is_ascii_whitespace() {
                    self.pos += 1;
                }
                if self.pos < self.data.len() && (self.data[self.pos] == b'"' || self.data[self.pos] == b'\'') {
                    let quote = self.data[self.pos];
                    self.pos += 1;
                    let val_start = self.pos;
                    while self.pos < self.data.len() && self.data[self.pos] != quote {
                        self.pos += 1;
                    }
                    value = self.resolve(&String::from_utf8_lossy(&self.data[val_start..self.pos]))?;
                    self.pos += 1; // consume quote
                }
            }
            attrs.push((key, value));
        }
        if self_closing {
            // Consume the closing '>'.
            while self.pos < self.data.len() && self.data[self.pos] != b'>' {
                self.pos += 1;
            }
            self.pos += 1;
        }
        Ok(Some(Event::StartTag { name, attrs, self_closing }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Section 3.3 pins the positional code values.
    #[test]
    fn reference_values() {
        assert_eq!(decode_atom_ref("z"), Some(63));
        assert_eq!(decode_atom_ref(".0"), Some(64));
        assert_eq!(decode_atom_ref("00"), Some(65));
        assert_eq!(decode_atom_ref(".1"), Some(128));
        assert_eq!(decode_atom_ref("."), Some(0));
        assert_eq!(encode_atom_ref(63), "z");
        assert_eq!(encode_atom_ref(64), ".0");
        assert_eq!(encode_atom_ref(65), "00");
        assert_eq!(encode_atom_ref(128), ".1");
        for value in [0, 1, 63, 64, 22_358, 1_000_000] {
            assert_eq!(decode_atom_ref(&encode_atom_ref(value)), Some(value));
        }
        assert_eq!(decode_atom_ref("a b"), None);
    }

    /// Atom table parse/serialize round trip with escaping.
    #[test]
    fn table_round_trip() {
        let region = b"<atom_table><a>name</a><a>unit</a><a>a&amp;b</a></atom_table>";
        let table = AtomTable::parse(region).unwrap();
        assert_eq!(table.atoms(), ["name", "unit", "a&b"]);
        assert_eq!(table.serialize(), "<atom_table><a>name</a><a>unit</a><a>a&amp;b</a></atom_table>");
        assert_eq!(xml_unescape("a&amp;lt;b"), "a&lt;b");
    }

    /// The scanner tokenises names that start with a digit or `.` and decodes every name,
    /// attribute key, attribute value and text through the table.
    #[test]
    fn scanner_decodes_everything() {
        let mut table = AtomTable::default();
        table.push("Generic"); // 0
        table.push("name"); // 1
        table.push("Brushed-001"); // 2
        table.push("type"); // 3
        table.push("vec4f"); // 4
        table.push("generic_diffuse"); // 5
        table.push("1. 0. 1. 1."); // 6
        let data = br#"<0 1="2" 3="4">5</0>"#;
        let mut scanner = Scanner::new(data, &table);
        assert_eq!(
            scanner.next_event().unwrap(),
            Some(Event::StartTag {
                name: "Generic".into(),
                attrs: vec![("name".into(), "Brushed-001".into()), ("type".into(), "vec4f".into())],
                self_closing: false,
            })
        );
        assert_eq!(scanner.next_event().unwrap(), Some(Event::Text { value: "generic_diffuse".into() }));
        assert_eq!(scanner.next_event().unwrap(), Some(Event::EndTag { name: "Generic".into() }));
        assert_eq!(scanner.next_event().unwrap(), None);
    }

    /// Whitespace-separated text tokens decode per token and rejoin with single spaces.
    #[test]
    fn scanner_splits_text_tokens() {
        let mut table = AtomTable::default();
        table.push("0."); // 0
        table.push("None"); // 1
        table.push("1."); // 2
        let data = b"0. 1. 1. 2. 0.";
        let mut scanner = Scanner::new(data, &table);
        assert_eq!(
            scanner.next_event().unwrap(),
            Some(Event::Text { value: "0. None 1. 1. 0.".into() })
        );
    }

    /// Out-of-range references fail the whole library.
    #[test]
    fn scanner_rejects_out_of_range() {
        let table = AtomTable::default(); // empty
        let data = b"<99/>";
        let mut scanner = Scanner::new(data, &table);
        assert!(matches!(
            scanner.next_event(),
            Err(MaterialsError::AtomOutOfRange { .. })
        ));
    }
}