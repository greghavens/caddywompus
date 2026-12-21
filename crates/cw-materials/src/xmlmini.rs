//! A minimal XML reader for the well-formed documents this crate meets: the SPD index segment
//! (spec section 3.2, "parse it as ordinary XML") and the small side-car files of section 8.
//!
//! It is not a general XML implementation: no DTD, no CDATA, no namespaces, no mixed content.
//! Elements, attributes (single or double quoted), text and the five named entities are
//! supported, which is the full grammar of the documents in scope.

use crate::error::{MaterialsError, Result};

/// One parsed element.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Node {
    /// Element name.
    pub name: String,
    /// Attributes in document order; values entity-unescaped.
    pub attrs: Vec<(String, String)>,
    /// Child elements in document order.
    pub children: Vec<Node>,
    /// Concatenated text content (entity-unescaped); empty for containers.
    pub text: String,
}

impl Node {
    /// First attribute value with the given key.
    #[must_use]
    pub fn attr(&self, key: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    /// Child elements with the given name, in order.
    pub fn children_named(&self, name: &str) -> impl Iterator<Item = &Node> {
        self.children.iter().filter(move |c| c.name == name)
    }
}

/// Parse a whole document: optional `<?xml ...?>` declaration, one root element, optional
/// trailing whitespace. Returns the root node.
pub fn parse_document(data: &[u8]) -> Result<Node> {
    let text = std::str::from_utf8(data)
        .map_err(|e| MaterialsError::XmlCar(format!("document is not UTF-8: {e}")))?;
    let mut parser = Parser {
        data: text.as_bytes(),
        pos: 0,
    };
    parser.skip_bom_and_decl();
    let root = parser.parse_element()?;
    // Only whitespace may follow the root.
    while parser.pos < parser.data.len() && parser.data[parser.pos].is_ascii_whitespace() {
        parser.pos += 1;
    }
    if parser.pos != parser.data.len() {
        return Err(MaterialsError::XmlCar(
            "trailing content after root element".into(),
        ));
    }
    Ok(root)
}

struct Parser<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn skip_bom_and_decl(&mut self) {
        // UTF-8 BOM.
        if self.data.starts_with(&[0xef, 0xbb, 0xbf]) {
            self.pos = 3;
        }
        // XML declaration(s) and whitespace.
        loop {
            while self.pos < self.data.len() && self.data[self.pos].is_ascii_whitespace() {
                self.pos += 1;
            }
            if self.data[self.pos..].starts_with(b"<?") {
                while self.pos < self.data.len() && !self.data[self.pos..].starts_with(b"?>") {
                    self.pos += 1;
                }
                self.pos += 2;
            } else {
                return;
            }
        }
    }

    fn parse_element(&mut self) -> Result<Node> {
        if self.pos >= self.data.len() || self.data[self.pos] != b'<' {
            return Err(MaterialsError::XmlCar(
                "expected '<' at element start".into(),
            ));
        }
        self.pos += 1;
        let name = self.read_name()?;
        let mut attrs = Vec::new();
        loop {
            self.skip_ws();
            if self.pos >= self.data.len() {
                return Err(MaterialsError::XmlCar(format!(
                    "unterminated element <{name}"
                )));
            }
            match self.data[self.pos] {
                b'>' => {
                    self.pos += 1;
                    break;
                }
                b'/' => {
                    // Self-closing: the caller must have checked for '>' next.
                    self.pos += 1;
                    if self.pos >= self.data.len() || self.data[self.pos] != b'>' {
                        return Err(MaterialsError::XmlCar(format!(
                            "malformed self-closing tag <{name}"
                        )));
                    }
                    self.pos += 1;
                    return Ok(Node {
                        name,
                        attrs,
                        children: Vec::new(),
                        text: String::new(),
                    });
                }
                _ => {
                    let key = self.read_name()?;
                    self.skip_ws();
                    let mut value = String::new();
                    if self.pos < self.data.len() && self.data[self.pos] == b'=' {
                        self.pos += 1;
                        self.skip_ws();
                        value = self.read_quoted()?;
                    }
                    attrs.push((key, unescape_entities(&value)));
                }
            }
        }
        let (children, text) = self.parse_content(&name)?;
        Ok(Node {
            name,
            attrs,
            children,
            text,
        })
    }

    /// Parse content up to and including `</name>`; returns children and concatenated text.
    fn parse_content(&mut self, name: &str) -> Result<(Vec<Node>, String)> {
        let mut children = Vec::new();
        let mut text = String::new();
        loop {
            if self.pos >= self.data.len() {
                return Err(MaterialsError::XmlCar(format!(
                    "unexpected end of file inside <{name}>"
                )));
            }
            if self.data[self.pos] == b'<' {
                if self.data[self.pos + 1..].starts_with(b"/") {
                    // End tag.
                    self.pos += 2;
                    let closing = self.read_name()?;
                    if closing != name {
                        return Err(MaterialsError::XmlCar(format!(
                            "mismatched end tag </{closing}> for <{name}>"
                        )));
                    }
                    self.skip_ws();
                    if self.pos >= self.data.len() || self.data[self.pos] != b'>' {
                        return Err(MaterialsError::XmlCar(format!(
                            "malformed end tag </{closing}>"
                        )));
                    }
                    self.pos += 1;
                    return Ok((children, text));
                }
                if self.data[self.pos + 1..].starts_with(b"!--") {
                    while self.pos < self.data.len() && !self.data[self.pos..].starts_with(b"-->") {
                        self.pos += 1;
                    }
                    self.pos += 3;
                    continue;
                }
                children.push(self.parse_element()?);
            } else {
                let start = self.pos;
                while self.pos < self.data.len() && self.data[self.pos] != b'<' {
                    self.pos += 1;
                }
                text.push_str(&unescape_entities(&String::from_utf8_lossy(
                    &self.data[start..self.pos],
                )));
            }
        }
    }

    fn read_name(&mut self) -> Result<String> {
        let start = self.pos;
        while self.pos < self.data.len() {
            let b = self.data[self.pos];
            if b.is_ascii_alphanumeric() || b == b'_' || b == b'-' || b == b'.' || b == b':' {
                self.pos += 1;
            } else {
                break;
            }
        }
        if self.pos == start {
            return Err(MaterialsError::XmlCar("expected a name".into()));
        }
        Ok(String::from_utf8_lossy(&self.data[start..self.pos]).into_owned())
    }

    fn read_quoted(&mut self) -> Result<String> {
        if self.pos >= self.data.len() {
            return Err(MaterialsError::XmlCar(
                "expected a quoted attribute value".into(),
            ));
        }
        let quote = self.data[self.pos];
        if quote != b'"' && quote != b'\'' {
            return Err(MaterialsError::XmlCar("attribute value not quoted".into()));
        }
        self.pos += 1;
        let start = self.pos;
        while self.pos < self.data.len() && self.data[self.pos] != quote {
            self.pos += 1;
        }
        if self.pos >= self.data.len() {
            return Err(MaterialsError::XmlCar(
                "unterminated attribute value".into(),
            ));
        }
        let value = String::from_utf8_lossy(&self.data[start..self.pos]).into_owned();
        self.pos += 1;
        Ok(value)
    }

    fn skip_ws(&mut self) {
        while self.pos < self.data.len() && self.data[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }
}

/// Unescape the five named XML entities (whitespace-tolerant readers of section 8.2 see
/// irregular attribute spacing, but entities are standard here).
fn unescape_entities(text: &str) -> String {
    if !text.contains('&') {
        return text.to_string();
    }
    crate::atom::xml_unescape(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_declaration_attributes_and_entities() {
        let doc = br#"<?xml version="1.0" encoding="utf-8"?>
<root attr="a &amp; b" other='single'>
	<child x="1">text</child>
	<empty/>
</root>"#;
        let root = parse_document(doc).unwrap();
        assert_eq!(root.name, "root");
        assert_eq!(root.attr("attr"), Some("a & b"));
        assert_eq!(root.attr("other"), Some("single"));
        assert_eq!(root.children.len(), 2);
        assert_eq!(root.children[0].text, "text");
        assert_eq!(root.children[0].attr("x"), Some("1"));
        assert_eq!(root.children[1].children.len(), 0);
    }

    #[test]
    fn rejects_mismatched_tags() {
        assert!(parse_document(b"<a><b></c></a>").is_err());
        assert!(parse_document(b"<a>text").is_err());
    }
}
