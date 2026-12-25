//! The XML layer of MaterialX documents: a tolerant reader and the writer.
//!
//! The reader accepts exactly what the MaterialX library loader accepts, which is more than
//! strict XML: an `&` that does not start a recognised entity reference is kept as a literal
//! character, and `prefix:name` element and attribute names are plain names (no namespace
//! processing). Its other rules are the loader's default parse mode:
//!
//! - the XML declaration, processing instructions, comments and the document type are skipped;
//! - CDATA sections are kept as text nodes;
//! - a text run made only of whitespace is dropped, any other run is kept whole;
//! - `\r\n` and a lone `\r` in text become `\n`;
//! - in attribute values each `\t`, `\n` and `\r` becomes a space (`\r\n` one space);
//! - the five named entities and decimal or hexadecimal character references are decoded.
//!
//! The input encoding is detected from a byte-order mark or from the first four bytes
//! (UTF-8, UTF-16 and UTF-32 in either byte order); a declaration naming Latin-1 is honoured.
//!
//! The writer produces the loader's own output format: an XML declaration
//! `<?xml version="1.0"?>`, two-space indentation, `name="value"` attributes in order, empty
//! elements closed with ` />`, and LF line ends. In attribute values `&` and `"` are escaped,
//! `<` and `>` are written as they are, and control characters other than tab are written as
//! two-digit decimal character references.

use std::fmt;

/// A parse failure: a description and the byte offset into the (UTF-8) document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct XmlError {
    /// What went wrong, in the loader's wording.
    pub description: &'static str,
    /// Byte offset of the failure.
    pub offset: usize,
}

impl fmt::Display for XmlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} at character {}", self.description, self.offset)
    }
}

impl std::error::Error for XmlError {}

/// One node of a parsed document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum XmlNode {
    /// An element.
    Element(XmlElement),
    /// Text: character data or a CDATA section.
    Text(String),
}

/// One element: its name, its attributes in document order (duplicates kept), its children.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct XmlElement {
    /// Element name, prefix included.
    pub name: String,
    /// Attributes in document order.
    pub attributes: Vec<(String, String)>,
    /// Child nodes in document order.
    pub children: Vec<XmlNode>,
}

impl XmlElement {
    /// A new element without attributes or children.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            attributes: Vec::new(),
            children: Vec::new(),
        }
    }

    /// The value of the first attribute with this name.
    #[must_use]
    pub fn attribute(&self, name: &str) -> Option<&str> {
        self.attributes
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, v)| v.as_str())
    }

    /// The child elements, in order.
    pub fn elements(&self) -> impl Iterator<Item = &XmlElement> {
        self.children.iter().filter_map(|c| match c {
            XmlNode::Element(e) => Some(e),
            XmlNode::Text(_) => None,
        })
    }
}

/// The deepest element nesting the reader accepts.
const MAX_DEPTH: usize = 1024;

/// Parse a document; the result holds the top-level nodes (text outside the document element
/// is dropped, as the loader does).
///
/// # Errors
/// A malformed tag, an unterminated construct or mismatched start and end tags.
pub fn parse(input: &[u8]) -> Result<Vec<XmlNode>, XmlError> {
    let text = decode(input);
    Parser {
        s: &text,
        pos: 0,
        depth: 0,
    }
    .document()
}

/// Detect the encoding and convert to UTF-8 bytes.
fn decode(input: &[u8]) -> Vec<u8> {
    let b = |i: usize| input.get(i).copied();
    let head = [b(0), b(1), b(2), b(3)];
    match head {
        [Some(0), Some(0), Some(0xfe), Some(0xff)] => utf32(&input[4..], true),
        [Some(0xff), Some(0xfe), Some(0), Some(0)] => utf32(&input[4..], false),
        [Some(0xfe), Some(0xff), ..] => utf16(&input[2..], true),
        [Some(0xff), Some(0xfe), ..] => utf16(&input[2..], false),
        [Some(0xef), Some(0xbb), Some(0xbf), _] => input[3..].to_vec(),
        [Some(0), Some(0), Some(0), Some(0x3c)] => utf32(input, true),
        [Some(0x3c), Some(0), Some(0), Some(0)] => utf32(input, false),
        [Some(0), Some(0x3c), Some(0), Some(0x3f)] => utf16(input, true),
        [Some(0x3c), Some(0), Some(0x3f), Some(0)] => utf16(input, false),
        _ => {
            if declares_latin1(input) {
                input
                    .iter()
                    .map(|&c| char::from(c))
                    .collect::<String>()
                    .into_bytes()
            } else {
                input.to_vec()
            }
        }
    }
}

fn utf16(data: &[u8], big: bool) -> Vec<u8> {
    let units = data.as_chunks::<2>().0.iter().map(|c| {
        if big {
            u16::from_be_bytes([c[0], c[1]])
        } else {
            u16::from_le_bytes([c[0], c[1]])
        }
    });
    char::decode_utf16(units)
        .map(|r| r.unwrap_or(char::REPLACEMENT_CHARACTER))
        .collect::<String>()
        .into_bytes()
}

fn utf32(data: &[u8], big: bool) -> Vec<u8> {
    data.as_chunks::<4>()
        .0
        .iter()
        .map(|c| {
            let v = if big {
                u32::from_be_bytes([c[0], c[1], c[2], c[3]])
            } else {
                u32::from_le_bytes([c[0], c[1], c[2], c[3]])
            };
            char::from_u32(v).unwrap_or(char::REPLACEMENT_CHARACTER)
        })
        .collect::<String>()
        .into_bytes()
}

/// True when the document starts with a declaration whose encoding is Latin-1.
fn declares_latin1(input: &[u8]) -> bool {
    let Some(rest) = input.strip_prefix(b"<?xml") else {
        return false;
    };
    let end = rest
        .windows(2)
        .position(|w| w == b"?>")
        .unwrap_or(rest.len());
    let decl = String::from_utf8_lossy(&rest[..end]).to_ascii_lowercase();
    let Some(i) = decl.find("encoding") else {
        return false;
    };
    let tail = decl[i + "encoding".len()..].trim_start();
    let Some(tail) = tail.strip_prefix('=') else {
        return false;
    };
    let tail = tail.trim_start();
    let quote = tail.chars().next();
    let value = match quote {
        Some(q @ ('"' | '\'')) => tail[1..].split(q).next().unwrap_or(""),
        _ => return false,
    };
    value == "latin1" || value == "iso-8859-1"
}

fn is_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\r' | b'\n')
}

fn is_start_symbol(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_' || c == b':' || c >= 0x80
}

fn is_symbol(c: u8) -> bool {
    is_start_symbol(c) || c.is_ascii_digit() || c == b'-' || c == b'.'
}

const E_START: &str = "Error parsing start element tag";
const E_ATTR: &str = "Error parsing element attribute";
const E_END: &str = "Error parsing end element tag";
const E_MISMATCH: &str = "Start-end tags mismatch";
const E_TAG: &str = "Unrecognized tag";
const E_COMMENT: &str = "Error parsing comment";
const E_CDATA: &str = "Error parsing CDATA section";
const E_PI: &str = "Error parsing document declaration/processing instruction";
const E_DOCTYPE: &str = "Error parsing document type declaration";
const E_NO_ELEMENT: &str = "No document element found";
const E_DEPTH: &str = "Maximum element nesting exceeded";

struct Parser<'a> {
    s: &'a [u8],
    pos: usize,
    depth: usize,
}

impl Parser<'_> {
    fn peek(&self) -> Option<u8> {
        self.s.get(self.pos).copied()
    }

    fn at(&self, lit: &[u8]) -> bool {
        self.s[self.pos..].starts_with(lit)
    }

    fn err(&self, description: &'static str) -> XmlError {
        XmlError {
            description,
            offset: self.pos,
        }
    }

    fn skip_ws(&mut self) {
        while self.peek().is_some_and(is_space) {
            self.pos += 1;
        }
    }

    fn document(mut self) -> Result<Vec<XmlNode>, XmlError> {
        let mut nodes = Vec::new();
        let mut any_element = false;
        while self.pos < self.s.len() {
            if self.peek() == Some(b'<') {
                if let Some(node) = self.markup()? {
                    if matches!(node, XmlNode::Element(_)) {
                        any_element = true;
                    }
                    // Text at document level is dropped; CDATA there likewise.
                    if let XmlNode::Element(_) = node {
                        nodes.push(node);
                    }
                }
            } else {
                // Character data outside the document element is ignored.
                while self.peek().is_some_and(|c| c != b'<') {
                    self.pos += 1;
                }
            }
        }
        if !any_element {
            return Err(self.err(E_NO_ELEMENT));
        }
        Ok(nodes)
    }

    /// At `<`: an element, or a skipped construct (`None`), or a CDATA text node.
    fn markup(&mut self) -> Result<Option<XmlNode>, XmlError> {
        if self.at(b"<?") {
            self.pos += 2;
            match find(self.s, self.pos, b"?>") {
                Some(i) => self.pos = i + 2,
                None => return Err(self.err(E_PI)),
            }
            return Ok(None);
        }
        if self.at(b"<!--") {
            self.pos += 4;
            match find(self.s, self.pos, b"-->") {
                Some(i) => self.pos = i + 3,
                None => return Err(self.err(E_COMMENT)),
            }
            return Ok(None);
        }
        if self.at(b"<![CDATA[") {
            self.pos += 9;
            let start = self.pos;
            let Some(end) = find(self.s, self.pos, b"]]>") else {
                return Err(self.err(E_CDATA));
            };
            self.pos = end + 3;
            return Ok(Some(XmlNode::Text(eol(&self.s[start..end]))));
        }
        if self.at(b"<!DOCTYPE") {
            self.doctype()?;
            return Ok(None);
        }
        if self.at(b"<!") {
            return Err(self.err(E_TAG));
        }
        self.element().map(|e| Some(XmlNode::Element(e)))
    }

    fn doctype(&mut self) -> Result<(), XmlError> {
        self.pos += 9;
        let mut depth = 0usize;
        while let Some(c) = self.peek() {
            match c {
                b'"' | b'\'' => {
                    self.pos += 1;
                    while self.peek().is_some_and(|d| d != c) {
                        self.pos += 1;
                    }
                    if self.peek().is_none() {
                        return Err(self.err(E_DOCTYPE));
                    }
                    self.pos += 1;
                }
                b'[' => {
                    depth += 1;
                    self.pos += 1;
                }
                b']' => {
                    depth = depth.saturating_sub(1);
                    self.pos += 1;
                }
                b'>' if depth == 0 => {
                    self.pos += 1;
                    return Ok(());
                }
                _ => self.pos += 1,
            }
        }
        Err(self.err(E_DOCTYPE))
    }

    fn name(&mut self, error: &'static str) -> Result<String, XmlError> {
        let start = self.pos;
        if !self.peek().is_some_and(is_start_symbol) {
            return Err(self.err(error));
        }
        while self.peek().is_some_and(is_symbol) {
            self.pos += 1;
        }
        Ok(String::from_utf8_lossy(&self.s[start..self.pos]).into_owned())
    }

    fn element(&mut self) -> Result<XmlElement, XmlError> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err(self.err(E_DEPTH));
        }
        self.pos += 1; // '<'
        if !self.peek().is_some_and(is_start_symbol) {
            return Err(self.err(E_TAG));
        }
        let mut el = XmlElement::new(self.name(E_START)?);
        // Attributes.
        loop {
            let had_space = self.peek().is_some_and(is_space);
            self.skip_ws();
            match self.peek() {
                Some(b'/') => {
                    self.pos += 1;
                    if self.peek() != Some(b'>') {
                        return Err(self.err(E_START));
                    }
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(el);
                }
                Some(b'>') => {
                    self.pos += 1;
                    break;
                }
                Some(c) if is_start_symbol(c) && had_space => {
                    let key = self.name(E_ATTR)?;
                    self.skip_ws();
                    if self.peek() != Some(b'=') {
                        return Err(self.err(E_ATTR));
                    }
                    self.pos += 1;
                    self.skip_ws();
                    let quote = match self.peek() {
                        Some(q @ (b'"' | b'\'')) => q,
                        _ => return Err(self.err(E_ATTR)),
                    };
                    self.pos += 1;
                    let start = self.pos;
                    let Some(end) = self.s[start..]
                        .iter()
                        .position(|&c| c == quote)
                        .map(|i| start + i)
                    else {
                        return Err(self.err(E_ATTR));
                    };
                    self.pos = end + 1;
                    el.attributes
                        .push((key, attribute_value(&self.s[start..end])));
                    // After a value: whitespace, '/' or '>' must follow.
                    if !self
                        .peek()
                        .is_some_and(|c| is_space(c) || c == b'/' || c == b'>')
                    {
                        return Err(self.err(E_ATTR));
                    }
                }
                _ => return Err(self.err(E_START)),
            }
        }
        // Content.
        loop {
            let Some(c) = self.peek() else {
                return Err(self.err(E_MISMATCH));
            };
            if c == b'<' {
                if self.at(b"</") {
                    self.pos += 2;
                    let start = self.pos;
                    while self.peek().is_some_and(is_symbol) {
                        self.pos += 1;
                    }
                    if self.s[start..self.pos] != *el.name.as_bytes() {
                        return Err(self.err(E_MISMATCH));
                    }
                    self.skip_ws();
                    if self.peek() != Some(b'>') {
                        return Err(self.err(E_END));
                    }
                    self.pos += 1;
                    self.depth -= 1;
                    return Ok(el);
                }
                if let Some(node) = self.markup()? {
                    el.children.push(node);
                }
            } else {
                let start = self.pos;
                while self.peek().is_some_and(|c| c != b'<') {
                    self.pos += 1;
                }
                let run = &self.s[start..self.pos];
                if !run.iter().all(|&c| is_space(c)) {
                    el.children.push(XmlNode::Text(text_value(run)));
                }
            }
        }
    }
}

fn find(s: &[u8], from: usize, lit: &[u8]) -> Option<usize> {
    s.get(from..)?
        .windows(lit.len())
        .position(|w| w == lit)
        .map(|i| from + i)
}

/// `\r\n` and lone `\r` to `\n`.
fn eol(run: &[u8]) -> String {
    let mut out = Vec::with_capacity(run.len());
    let mut i = 0;
    while i < run.len() {
        if run[i] == b'\r' {
            out.push(b'\n');
            if run.get(i + 1) == Some(&b'\n') {
                i += 1;
            }
        } else {
            out.push(run[i]);
        }
        i += 1;
    }
    finish(out)
}

/// Text: line ends normalised, then entities decoded.
fn text_value(run: &[u8]) -> String {
    let mut out = Vec::with_capacity(run.len());
    let mut i = 0;
    while i < run.len() {
        match run[i] {
            b'\r' => {
                out.push(b'\n');
                if run.get(i + 1) == Some(&b'\n') {
                    i += 1;
                }
                i += 1;
            }
            b'&' => i = escape(run, i, &mut out),
            c => {
                out.push(c);
                i += 1;
            }
        }
    }
    finish(out)
}

/// Attribute value: whitespace characters to spaces, then entities decoded.
fn attribute_value(run: &[u8]) -> String {
    let mut out = Vec::with_capacity(run.len());
    let mut i = 0;
    while i < run.len() {
        match run[i] {
            b'\r' => {
                out.push(b' ');
                if run.get(i + 1) == Some(&b'\n') {
                    i += 1;
                }
                i += 1;
            }
            b'\t' | b'\n' => {
                out.push(b' ');
                i += 1;
            }
            b'&' => i = escape(run, i, &mut out),
            c => {
                out.push(c);
                i += 1;
            }
        }
    }
    finish(out)
}

/// A decoded value ends at its first NUL (the loader keeps values as C strings).
fn finish(mut bytes: Vec<u8>) -> String {
    if let Some(nul) = bytes.iter().position(|&c| c == 0) {
        bytes.truncate(nul);
    }
    String::from_utf8_lossy(&bytes).into_owned()
}

/// Decode the reference starting at `run[i] == '&'`; returns the index to continue at. An
/// unrecognised or unterminated reference is copied literally up to the character that broke
/// it, and scanning resumes at that character.
fn escape(run: &[u8], i: usize, out: &mut Vec<u8>) -> usize {
    let get = |k: usize| run.get(k).copied().unwrap_or(0);
    let literal = |out: &mut Vec<u8>, to: usize| {
        out.extend_from_slice(&run[i..to.min(run.len())]);
        to
    };
    let mut k = i + 1;
    match get(k) {
        b'#' => {
            let mut code: u32 = 0;
            if get(k + 1) == b'x' {
                k += 2;
                if get(k) == b';' {
                    return literal(out, k);
                }
                loop {
                    let ch = get(k);
                    if ch.is_ascii_digit() {
                        code = code.wrapping_mul(16).wrapping_add(u32::from(ch - b'0'));
                    } else if (ch | b' ').wrapping_sub(b'a') <= 5 {
                        code = code
                            .wrapping_mul(16)
                            .wrapping_add(u32::from((ch | b' ') - b'a' + 10));
                    } else if ch == b';' {
                        break;
                    } else {
                        return literal(out, k);
                    }
                    k += 1;
                }
            } else {
                k += 1;
                if get(k) == b';' {
                    return literal(out, k);
                }
                loop {
                    let ch = get(k);
                    if ch.is_ascii_digit() {
                        code = code.wrapping_mul(10).wrapping_add(u32::from(ch - b'0'));
                    } else if ch == b';' {
                        break;
                    } else {
                        return literal(out, k);
                    }
                    k += 1;
                }
            }
            push_code_point(out, code);
            k + 1
        }
        b'a' => {
            if run[k..].starts_with(b"amp;") {
                out.push(b'&');
                k + 4
            } else if run[k..].starts_with(b"apos;") {
                out.push(b'\'');
                k + 5
            } else {
                literal(out, broken_at(run, k, &[b"amp;", b"apos;"]))
            }
        }
        b'g' => named(run, i, k, b"gt;", b'>', out),
        b'l' => named(run, i, k, b"lt;", b'<', out),
        b'q' => named(run, i, k, b"quot;", b'"', out),
        _ => {
            out.push(b'&');
            i + 1
        }
    }
}

fn named(run: &[u8], i: usize, k: usize, name: &[u8], ch: u8, out: &mut Vec<u8>) -> usize {
    if run[k..].starts_with(name) {
        out.push(ch);
        k + name.len()
    } else {
        let to = broken_at(run, k, &[name]);
        out.extend_from_slice(&run[i..to.min(run.len())]);
        to
    }
}

/// The index of the first character that no candidate name accepts (the scan stops there).
fn broken_at(run: &[u8], k: usize, names: &[&[u8]]) -> usize {
    let mut best = k;
    for name in names {
        let mut j = 0;
        while j < name.len() && run.get(k + j) == Some(&name[j]) {
            j += 1;
        }
        best = best.max(k + j);
    }
    best
}

/// The UTF-8 form of a decoded character reference, as the loader writes it (any value up to
/// four bytes; values that are not characters become the replacement character).
fn push_code_point(out: &mut Vec<u8>, code: u32) {
    match char::from_u32(code) {
        Some(c) => {
            let mut buf = [0u8; 4];
            out.extend_from_slice(c.encode_utf8(&mut buf).as_bytes());
        }
        None => out.extend_from_slice("\u{fffd}".as_bytes()),
    }
}

/// Serialise elements in the loader's output format (declaration first).
#[must_use]
pub fn write(root: &XmlElement) -> String {
    let mut out = String::from("<?xml version=\"1.0\"?>\n");
    write_element(&mut out, root, 0);
    out
}

fn write_element(out: &mut String, el: &XmlElement, depth: usize) {
    for _ in 0..depth {
        out.push_str("  ");
    }
    let name = if el.name.is_empty() {
        ":anonymous"
    } else {
        el.name.as_str()
    };
    out.push('<');
    out.push_str(name);
    for (k, v) in &el.attributes {
        out.push(' ');
        out.push_str(k);
        out.push_str("=\"");
        escape_attribute(out, v);
        out.push('"');
    }
    if el.children.is_empty() {
        out.push_str(" />\n");
        return;
    }
    out.push_str(">\n");
    for child in &el.children {
        match child {
            XmlNode::Element(e) => write_element(out, e, depth + 1),
            XmlNode::Text(t) => {
                for _ in 0..=depth {
                    out.push_str("  ");
                }
                escape_text(out, t);
                out.push('\n');
            }
        }
    }
    for _ in 0..depth {
        out.push_str("  ");
    }
    out.push_str("</");
    out.push_str(name);
    out.push_str(">\n");
}

fn escape_attribute(out: &mut String, v: &str) {
    for c in v.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '"' => out.push_str("&quot;"),
            '\t' => out.push('\t'),
            c if (c as u32) < 32 => {
                let n = c as u32;
                out.push_str("&#");
                out.push(char::from(b'0' + (n / 10) as u8));
                out.push(char::from(b'0' + (n % 10) as u8));
                out.push(';');
            }
            c => out.push(c),
        }
    }
}

fn escape_text(out: &mut String, v: &str) {
    for c in v.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '\t' | '\r' | '\n' => out.push(c),
            c if (c as u32) < 32 => {
                let n = c as u32;
                out.push_str("&#");
                out.push(char::from(b'0' + (n / 10) as u8));
                out.push(char::from(b'0' + (n % 10) as u8));
                out.push(';');
            }
            c => out.push(c),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn root(src: &str) -> XmlElement {
        match parse(src.as_bytes()).unwrap().remove(0) {
            XmlNode::Element(e) => e,
            XmlNode::Text(_) => unreachable!(),
        }
    }

    #[test]
    fn literal_ampersand_and_prefixed_names_are_accepted() {
        let e = root(
            "<?xml version=\"1.0\"?>\n<!-- c --><materialx version=\"1.38\">\
             <implementation name=\"IM_and\" sourcecode=\"{{in1}} && {{in2}}\" />\
             <cw:bitmap name=\"b\" />\
             </materialx>",
        );
        let children: Vec<_> = e.elements().collect();
        assert_eq!(
            children[0].attribute("sourcecode"),
            Some("{{in1}} && {{in2}}")
        );
        assert_eq!(children[1].name, "cw:bitmap");
    }

    #[test]
    fn references_whitespace_and_breaks() {
        let e = root("<a v=\"x&amp;y&lt;&#65;&#x42;&am&#12x&\tz\r\nw\" />");
        assert_eq!(e.attribute("v"), Some("x&y<AB&am&#12x& z w"));
        let e = root("<a>\r\n  t &gt; u\r</a>");
        assert_eq!(e.children, vec![XmlNode::Text("\n  t > u\n".into())]);
    }

    #[test]
    fn whitespace_only_text_is_dropped_and_tags_must_match() {
        let e = root("<a>\n  <b/>\n</a>");
        assert_eq!(e.children.len(), 1);
        assert_eq!(parse(b"<a><b></a>").unwrap_err().description, E_MISMATCH);
        assert_eq!(parse(b"<a x=1/>").unwrap_err().description, E_ATTR);
        assert_eq!(parse(b"   ").unwrap_err().description, E_NO_ELEMENT);
    }

    #[test]
    fn utf16_input_is_decoded() {
        let mut bytes = vec![0xff, 0xfe];
        for u in "<a v=\"\u{e9}\"/>".encode_utf16() {
            bytes.extend_from_slice(&u.to_le_bytes());
        }
        assert_eq!(root_of(&bytes).attribute("v"), Some("\u{e9}"));
    }

    fn root_of(bytes: &[u8]) -> XmlElement {
        match parse(bytes).unwrap().remove(0) {
            XmlNode::Element(e) => e,
            XmlNode::Text(_) => unreachable!(),
        }
    }

    #[test]
    fn writer_format() {
        let mut r = XmlElement::new("materialx");
        r.attributes.push(("version".into(), "1.39".into()));
        let mut n = XmlElement::new("input");
        n.attributes
            .push(("value".into(), "a<b>&\"c\"\n\td".into()));
        r.children.push(XmlNode::Element(n));
        assert_eq!(
            write(&r),
            "<?xml version=\"1.0\"?>\n<materialx version=\"1.39\">\n  \
             <input value=\"a<b>&amp;&quot;c&quot;&#10;\td\" />\n</materialx>\n"
        );
    }
}
