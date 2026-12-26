//! The XML tree of an EAGLE file and its reader and writer.
//!
//! Every EAGLE file (board, schematic, library, design rules, CAM-adjacent
//! data) is one XML document. The tree keeps what the writer needs to reproduce
//! a file the engine wrote, byte for byte:
//!
//! - elements keep their attributes in file order, values as text;
//! - an element without children remembers whether it was written as `<x/>` or
//!   as `<x></x>` (the engine writes empty lists such as `<attributes>` as an
//!   open/close pair);
//! - the text before the root element (declaration and document type) and after
//!   it are kept, with line breaks normalised to `\n`.
//!
//! The writer lays the tree out as the engine does: one element per line, an
//! element holding only text on one line with its text, line breaks written as
//! the chosen terminator (the reference writes `\r\n`), attribute values with
//! `<`, `>`, `&` and `"` escaped, text with `<`, `>` and `&` escaped and control
//! characters other than tab, line feed and carriage return dropped.

use std::fmt;

/// One node of the tree: an element or a run of text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Node {
    /// A child element.
    Element(Element),
    /// Character data (entities decoded, line breaks normalised to `\n`).
    Text(String),
}

/// An element: name, attributes in order, children in order.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Element {
    /// Tag name.
    pub name: String,
    /// Attributes in file order, values decoded.
    pub attrs: Vec<(String, String)>,
    /// Children in file order.
    pub children: Vec<Node>,
    /// For an element without children: written as `<x>`, line break, `</x>`
    /// rather than `<x/>`.
    pub open_close: bool,
    /// Blanks written before the start tag on its line (the engine indents a few
    /// list items by one space).
    pub indent: String,
    /// Blanks written before the end tag of an element with element children.
    pub close_indent: String,
}

impl Element {
    /// A new element without attributes or children (written `<name/>`).
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }

    /// Builder: append an attribute.
    pub fn with_attr(mut self, name: impl Into<String>, value: impl Into<String>) -> Self {
        self.attrs.push((name.into(), value.into()));
        self
    }

    /// Builder: append a child element.
    pub fn with_child(mut self, child: Element) -> Self {
        self.children.push(Node::Element(child));
        self
    }

    /// Builder: append text.
    pub fn with_text(mut self, text: impl Into<String>) -> Self {
        self.children.push(Node::Text(text.into()));
        self
    }

    /// The value of attribute `name`, if present.
    pub fn attr(&self, name: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, v)| v.as_str())
    }

    /// Sets attribute `name`: replaces the value in place when present, appends
    /// it otherwise.
    pub fn set_attr(&mut self, name: &str, value: impl Into<String>) {
        let value = value.into();
        match self.attrs.iter_mut().find(|(k, _)| k == name) {
            Some(slot) => slot.1 = value,
            None => self.attrs.push((name.to_string(), value)),
        }
    }

    /// Removes attribute `name`; true when it was present.
    pub fn remove_attr(&mut self, name: &str) -> bool {
        let before = self.attrs.len();
        self.attrs.retain(|(k, _)| k != name);
        before != self.attrs.len()
    }

    /// The child elements in order.
    pub fn elements(&self) -> impl Iterator<Item = &Element> {
        self.children.iter().filter_map(|n| match n {
            Node::Element(e) => Some(e),
            Node::Text(_) => None,
        })
    }

    /// The child elements in order, mutable.
    pub fn elements_mut(&mut self) -> impl Iterator<Item = &mut Element> {
        self.children.iter_mut().filter_map(|n| match n {
            Node::Element(e) => Some(e),
            Node::Text(_) => None,
        })
    }

    /// The first child element named `name`.
    pub fn child(&self, name: &str) -> Option<&Element> {
        self.elements().find(|e| e.name == name)
    }

    /// The first child element named `name`, mutable.
    pub fn child_mut(&mut self, name: &str) -> Option<&mut Element> {
        self.elements_mut().find(|e| e.name == name)
    }

    /// Every child element named `name`, in order.
    pub fn children_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Element> + 'a {
        self.elements().filter(move |e| e.name == name)
    }

    /// Follows a path of child names (`["drawing", "board", "signals"]`), taking
    /// the first match at each step.
    pub fn path(&self, names: &[&str]) -> Option<&Element> {
        let mut at = self;
        for n in names {
            at = at.child(n)?;
        }
        Some(at)
    }

    /// Mutable form of [`Element::path`].
    pub fn path_mut(&mut self, names: &[&str]) -> Option<&mut Element> {
        let mut at = self;
        for n in names {
            at = at.child_mut(n)?;
        }
        Some(at)
    }

    /// The concatenated text of the direct text children.
    pub fn text(&self) -> String {
        let mut out = String::new();
        for n in &self.children {
            if let Node::Text(t) = n {
                out.push_str(t);
            }
        }
        out
    }

    /// Every descendant element (depth first, document order), self excluded.
    pub fn descendants(&self) -> Vec<&Element> {
        let mut out = Vec::new();
        fn walk<'a>(e: &'a Element, out: &mut Vec<&'a Element>) {
            for c in e.elements() {
                out.push(c);
                walk(c, out);
            }
        }
        walk(self, &mut out);
        out
    }
}

/// A parsed XML document.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct XmlDocument {
    /// Text before the root element (declaration, document type), line breaks as `\n`.
    pub prolog: String,
    /// The root element.
    pub root: Element,
    /// Text after the root element, line breaks as `\n`.
    pub epilog: String,
}

/// The declaration and document type the engine writes before `<eagle>`.
pub const EAGLE_PROLOG: &str =
    "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<!DOCTYPE eagle SYSTEM \"eagle.dtd\">\n";

/// A reader failure: the XML is not well formed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct XmlError {
    /// Human-readable reason with the position of the problem.
    pub message: String,
}

impl fmt::Display for XmlError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for XmlError {}

impl XmlDocument {
    /// A document with the engine's prolog and the given root, ending in one line break.
    pub fn new(root: Element) -> Self {
        Self {
            prolog: EAGLE_PROLOG.to_string(),
            root,
            epilog: "\n".to_string(),
        }
    }

    /// Parses `text`. A leading byte-order mark is skipped.
    pub fn parse(text: &str) -> Result<Self, XmlError> {
        let text = text.strip_prefix('\u{feff}').unwrap_or(text);
        let opts = roxmltree::ParsingOptions {
            allow_dtd: true,
            nodes_limit: u32::MAX,
            ..Default::default()
        };
        let doc = roxmltree::Document::parse_with_options(text, opts).map_err(|e| XmlError {
            message: e.to_string(),
        })?;
        let root = doc.root_element();
        let range = root.range();
        let prolog = normalise_breaks(&text[..range.start]);
        let epilog = normalise_breaks(&text[range.end..]);
        Ok(Self {
            prolog,
            root: convert(text, root),
            epilog,
        })
    }

    /// Parses UTF-8 bytes (a byte-order mark is skipped).
    pub fn parse_bytes(bytes: &[u8]) -> Result<Self, XmlError> {
        let text = std::str::from_utf8(bytes).map_err(|e| XmlError {
            message: format!("not UTF-8: {e}"),
        })?;
        Self::parse(text)
    }

    /// Writes the document with the given line terminator.
    pub fn write(&self, eol: &str) -> String {
        let mut out = String::with_capacity(1 << 16);
        out.push_str(&self.prolog.replace('\n', eol));
        write_element(&self.root, eol, &mut out);
        // The epilog holds the line break after the root's end tag.
        out.truncate(out.len() - eol.len());
        out.push_str(&self.epilog.replace('\n', eol));
        out
    }
}

fn normalise_breaks(s: &str) -> String {
    s.replace("\r\n", "\n").replace('\r', "\n")
}

fn convert(src: &str, node: roxmltree::Node<'_, '_>) -> Element {
    let mut e = Element::new(node.tag_name().name());
    for a in node.attributes() {
        let name = match a.namespace() {
            Some(_) => {
                // Keep the prefix as written.
                let q = &src[a.range_qname()];
                q.to_string()
            }
            None => a.name().to_string(),
        };
        e.attrs.push((name, a.value().to_string()));
    }
    let mut has_element = false;
    for c in node.children() {
        if c.is_element() {
            has_element = true;
        }
    }
    let mut pending_indent = String::new();
    for c in node.children() {
        if c.is_element() {
            let mut child = convert(src, c);
            child.indent = std::mem::take(&mut pending_indent);
            e.children.push(Node::Element(child));
        } else if c.is_text() {
            let t = c.text().unwrap_or("");
            // Layout whitespace between elements is not content; the blanks after
            // its last line break indent the next tag.
            if has_element && t.trim().is_empty() {
                let n = normalise_breaks(t);
                pending_indent = match n.rfind('\n') {
                    Some(i) => n[i + 1..].to_string(),
                    None => n,
                };
                continue;
            }
            let t = normalise_breaks(t);
            match e.children.last_mut() {
                Some(Node::Text(prev)) => prev.push_str(&t),
                _ => e.children.push(Node::Text(t)),
            }
        }
    }
    if has_element {
        e.close_indent = pending_indent;
    }
    let only_blank = node
        .children()
        .all(|c| c.is_text() && c.text().unwrap_or("").trim().is_empty());
    if !has_element && only_blank && node.children().next().is_some() {
        let n = normalise_breaks(
            node.children()
                .map(|c| c.text().unwrap_or(""))
                .collect::<String>()
                .as_str(),
        );
        if let Some(i) = n.rfind('\n') {
            e.close_indent = n[i + 1..].to_string();
            e.children.clear();
        }
    }
    if e.children.is_empty() {
        let r = node.range();
        e.open_close = !src[r].ends_with("/>");
    }
    e
}

/// Escapes an attribute value as the engine does.
pub fn escape_attr(value: &str, out: &mut String) {
    for c in value.chars() {
        match c {
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '&' => out.push_str("&amp;"),
            '"' => out.push_str("&quot;"),
            _ => out.push(c),
        }
    }
}

/// Escapes character data as the engine does: control characters other than
/// tab, line feed and carriage return are dropped.
pub fn escape_text(value: &str, out: &mut String) {
    for c in value.chars() {
        match c {
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '&' => out.push_str("&amp;"),
            '\t' | '\n' | '\r' => out.push(c),
            c if (c as u32) < 0x20 => {}
            _ => out.push(c),
        }
    }
}

fn write_element(e: &Element, eol: &str, out: &mut String) {
    out.push_str(&e.indent);
    out.push('<');
    out.push_str(&e.name);
    for (k, v) in &e.attrs {
        out.push(' ');
        out.push_str(k);
        out.push_str("=\"");
        let mut a = String::new();
        escape_attr(v, &mut a);
        // Line breaks in values go through the same text conversion as the rest
        // of the file.
        out.push_str(&a.replace('\n', eol));
        out.push('"');
    }
    if e.children.is_empty() {
        if e.open_close {
            out.push('>');
            out.push_str(eol);
            out.push_str(&e.close_indent);
            out.push_str("</");
            out.push_str(&e.name);
            out.push('>');
        } else {
            out.push_str("/>");
        }
        out.push_str(eol);
        return;
    }
    out.push('>');
    let only_text = e.children.iter().all(|n| matches!(n, Node::Text(_)));
    if only_text {
        let mut t = String::new();
        escape_text(&e.text(), &mut t);
        out.push_str(&t.replace('\n', eol));
    } else {
        out.push_str(eol);
        for c in &e.children {
            match c {
                Node::Element(ch) => write_element(ch, eol, out),
                Node::Text(t) => {
                    let mut s = String::new();
                    escape_text(t, &mut s);
                    out.push_str(&s.replace('\n', eol));
                    out.push_str(eol);
                }
            }
        }
    }
    if !only_text {
        out.push_str(&e.close_indent);
    }
    out.push_str("</");
    out.push_str(&e.name);
    out.push('>');
    out.push_str(eol);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_the_engine_layout() {
        let src = "<?xml version=\"1.0\" encoding=\"utf-8\"?>\r\n<!DOCTYPE eagle SYSTEM \"eagle.dtd\">\r\n<eagle version=\"9.6.2\">\r\n<drawing>\r\n<attributes>\r\n</attributes>\r\n<text x=\"1\" y=\"2\">&gt;NAME</text>\r\n<description>a &amp; b\r\nline 2</description>\r\n<layer number=\"1\" name=\"Top &quot;x&quot;\"/>\r\n</drawing>\r\n</eagle>\r\n";
        let doc = XmlDocument::parse(src).unwrap();
        let attrs = doc.root.path(&["drawing", "attributes"]).unwrap();
        assert!(attrs.open_close);
        assert_eq!(
            doc.root.path(&["drawing", "description"]).unwrap().text(),
            "a & b\nline 2"
        );
        assert_eq!(doc.write("\r\n"), src);
    }

    #[test]
    fn text_escape_drops_control_characters() {
        let mut s = String::new();
        escape_text("a\u{1}b\tc<\"", &mut s);
        assert_eq!(s, "ab\tc&lt;\"");
        let mut s = String::new();
        escape_attr("a\"<>&", &mut s);
        assert_eq!(s, "a&quot;&lt;&gt;&amp;");
    }
}
