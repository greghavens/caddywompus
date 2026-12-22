//! A small XML element tree used by the machine, template and document readers and writers.

use xml::reader::{EventReader, XmlEvent};

/// An XML element with its attributes, child elements and text.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Element {
    /// Local name.
    pub name: String,
    /// Namespace URI of the element, when any.
    pub namespace: Option<String>,
    /// Attributes in document order (local names).
    pub attrs: Vec<(String, String)>,
    /// Child elements in order.
    pub children: Vec<Element>,
    /// Concatenated character data directly inside the element.
    pub text: String,
}

impl Element {
    /// An element with a name.
    #[must_use]
    pub fn new(name: &str) -> Self {
        Element {
            name: name.to_string(),
            ..Element::default()
        }
    }

    /// Builder: adds an attribute.
    #[must_use]
    pub fn attr(mut self, k: &str, v: impl Into<String>) -> Self {
        self.set_attr(k, v);
        self
    }

    /// Builder: adds a child.
    #[must_use]
    pub fn child(mut self, c: Element) -> Self {
        self.children.push(c);
        self
    }

    /// Builder: sets the text.
    #[must_use]
    pub fn with_text(mut self, t: impl Into<String>) -> Self {
        self.text = t.into();
        self
    }

    /// Sets (or replaces) an attribute.
    pub fn set_attr(&mut self, k: &str, v: impl Into<String>) {
        let v = v.into();
        if let Some(slot) = self.attrs.iter_mut().find(|(n, _)| n == k) {
            slot.1 = v;
        } else {
            self.attrs.push((k.to_string(), v));
        }
    }

    /// Attribute value.
    #[must_use]
    pub fn get(&self, k: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(n, _)| n == k)
            .map(|(_, v)| v.as_str())
    }

    /// First child with that name.
    #[must_use]
    pub fn find(&self, name: &str) -> Option<&Element> {
        self.children.iter().find(|c| c.name == name)
    }

    /// Children with that name.
    pub fn find_all<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Element> + 'a {
        self.children.iter().filter(move |c| c.name == name)
    }

    /// Serialises with a declaration, two-space indentation and escaped text.
    #[must_use]
    pub fn to_document(&self) -> String {
        let mut s = String::from("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n");
        self.write_into(&mut s, 0);
        s
    }

    fn write_into(&self, s: &mut String, depth: usize) {
        let pad = "  ".repeat(depth);
        s.push_str(&pad);
        s.push('<');
        s.push_str(&self.name);
        if depth == 0 {
            if let Some(ns) = &self.namespace {
                s.push_str(&format!(" xmlns=\"{}\"", escape(ns)));
            }
        }
        for (k, v) in &self.attrs {
            s.push_str(&format!(" {k}=\"{}\"", escape(v)));
        }
        if self.children.is_empty() && self.text.is_empty() {
            s.push_str("/>\n");
            return;
        }
        s.push('>');
        if self.children.is_empty() {
            s.push_str(&escape(&self.text));
        } else {
            s.push('\n');
            if !self.text.is_empty() {
                s.push_str(&pad);
                s.push_str("  ");
                s.push_str(&escape(&self.text));
                s.push('\n');
            }
            for c in &self.children {
                c.write_into(s, depth + 1);
            }
            s.push_str(&pad);
        }
        s.push_str(&format!("</{}>\n", self.name));
    }
}

/// Escapes text for attributes and character data.
#[must_use]
pub fn escape(t: &str) -> String {
    let mut s = String::with_capacity(t.len());
    for c in t.chars() {
        match c {
            '&' => s.push_str("&amp;"),
            '<' => s.push_str("&lt;"),
            '>' => s.push_str("&gt;"),
            '"' => s.push_str("&quot;"),
            '\'' => s.push_str("&apos;"),
            '\n' => s.push_str("&#10;"),
            '\r' => s.push_str("&#13;"),
            '\t' => s.push_str("&#9;"),
            _ => s.push(c),
        }
    }
    s
}

/// Parses a document into its root element.
///
/// # Errors
/// The XML parser's message.
pub fn parse(text: &str) -> Result<Element, String> {
    let reader = EventReader::new(text.as_bytes());
    let mut stack: Vec<Element> = Vec::new();
    let mut root = None;
    for ev in reader {
        match ev.map_err(|e| e.to_string())? {
            XmlEvent::StartElement {
                name, attributes, ..
            } => {
                let mut e = Element::new(&name.local_name);
                e.namespace = name.namespace.clone();
                e.attrs = attributes
                    .into_iter()
                    .map(|a| (a.name.local_name, a.value))
                    .collect();
                stack.push(e);
            }
            XmlEvent::EndElement { .. } => {
                let mut e = stack.pop().ok_or("unbalanced end tag")?;
                if !e.children.is_empty() {
                    e.text = e.text.trim().to_string();
                }
                match stack.last_mut() {
                    Some(parent) => {
                        if e.namespace == parent.namespace {
                            e.namespace = None;
                        }
                        parent.children.push(e);
                    }
                    None => root = Some(e),
                }
            }
            XmlEvent::Characters(t) | XmlEvent::CData(t) => {
                if let Some(e) = stack.last_mut() {
                    e.text.push_str(&t);
                }
            }
            _ => {}
        }
    }
    root.ok_or_else(|| "the document has no root element".to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let mut e = Element::new("root")
            .attr("a", "x<\"y\">&")
            .child(Element::new("leaf").with_text("t & u\nv"))
            .child(Element::new("empty").attr("k", "1"));
        e.namespace = Some("urn:test".into());
        let text = e.to_document();
        let back = parse(&text).unwrap();
        assert_eq!(back, e);
        assert_eq!(back.find("leaf").unwrap().text, "t & u\nv");
        assert_eq!(back.find_all("empty").count(), 1);
        assert!(parse("<a><b></a>").is_err());
        assert!(parse("").is_err());
    }
}
