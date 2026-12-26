//! The MaterialX document model: a tree of elements, each with a category, a name, ordered
//! attributes and children, kept in an arena so that parents and ancestors can be reached.
//!
//! Reading follows the library loader: the attributes of the XML element become element
//! attributes (except `name`), children named like an earlier sibling are skipped, a child
//! without a name gets `<category>1` (incremented until unique), XInclude elements at the top
//! level are resolved and imported as libraries before the tree is built, and the document is
//! upgraded to the current version afterwards. Writing produces the loader's XML layout, with
//! elements imported from other files written as XInclude references.

use super::upgrade;
use super::xml::{self, XmlElement, XmlNode};
use super::{MtlxError, Result};

/// The current document version.
pub const CURRENT_VERSION: (u32, u32) = (1, 39);

/// The category of the document root.
pub const DOCUMENT_CATEGORY: &str = "materialx";

/// Index of an element in its document.
pub type ElemId = usize;

/// The XInclude element name.
const XINCLUDE_TAG: &str = "xi:include";
/// The XInclude namespace attribute and its value.
const XINCLUDE_NAMESPACE: &str = "xmlns:xi";
const XINCLUDE_URL: &str = "http://www.w3.org/2001/XInclude";
/// The deepest element tree and XInclude chain the reader accepts.
const MAX_TREE_DEPTH: usize = 256;
const MAX_XINCLUDE_DEPTH: usize = 256;

/// Element categories with a dedicated element class; any other category below a graph
/// element (the document or a node graph) is a node.
const RESERVED_CATEGORIES: &[&str] = &[
    "attributedef",
    "backdrop",
    "collection",
    "comment",
    "geominfo",
    "geomprop",
    "geompropdef",
    "implementation",
    "input",
    "look",
    "lookgroup",
    "materialassign",
    "member",
    "newline",
    "nodedef",
    "nodegraph",
    "output",
    "property",
    "propertyassign",
    "propertyset",
    "propertysetassign",
    "targetdef",
    "token",
    "typedef",
    "unit",
    "unitdef",
    "unittypedef",
    "variant",
    "variantassign",
    "variantset",
    "visibility",
];

#[derive(Debug, Clone)]
struct Elem {
    category: String,
    name: String,
    attributes: Vec<(String, String)>,
    children: Vec<ElemId>,
    parent: Option<ElemId>,
    source_uri: String,
}

/// A MaterialX document.
#[derive(Debug, Clone)]
pub struct Document {
    arena: Vec<Elem>,
}

/// Reads the bytes of the file an XInclude names.
pub type XIncludeReader = dyn Fn(&str) -> Result<Vec<u8>>;

/// How a document is read.
#[allow(missing_debug_implementations)]
pub struct ReadOptions<'a> {
    /// Upgrade the document to the current version after reading (the default).
    pub upgrade_version: bool,
    /// Reads the file an XInclude names; `None` skips XIncludes.
    pub xinclude: Option<&'a XIncludeReader>,
    /// The source URI recorded on the document and its elements.
    pub source_uri: String,
    /// The XInclude chain being read (cycle and depth checks).
    pub parent_xincludes: Vec<String>,
}

impl Default for ReadOptions<'_> {
    fn default() -> Self {
        Self {
            upgrade_version: true,
            xinclude: None,
            source_uri: String::new(),
            parent_xincludes: Vec::new(),
        }
    }
}

impl Default for Document {
    fn default() -> Self {
        Self::new()
    }
}

impl Document {
    /// A new empty document at the current version.
    #[must_use]
    pub fn new() -> Self {
        let mut d = Self {
            arena: vec![Elem {
                category: DOCUMENT_CATEGORY.into(),
                name: String::new(),
                attributes: Vec::new(),
                children: Vec::new(),
                parent: None,
                source_uri: String::new(),
            }],
        };
        d.set_version(CURRENT_VERSION);
        d
    }

    /// The root element.
    #[must_use]
    pub const fn root(&self) -> ElemId {
        0
    }

    /// Category of an element.
    #[must_use]
    pub fn category(&self, id: ElemId) -> &str {
        &self.arena[id].category
    }

    /// Change the category of an element.
    pub fn set_category(&mut self, id: ElemId, category: &str) {
        self.arena[id].category = category.to_string();
    }

    /// Name of an element.
    #[must_use]
    pub fn name(&self, id: ElemId) -> &str {
        &self.arena[id].name
    }

    /// Rename an element (the caller keeps sibling names unique).
    pub fn set_name(&mut self, id: ElemId, name: &str) {
        self.arena[id].name = name.to_string();
    }

    /// Parent of an element.
    #[must_use]
    pub fn parent(&self, id: ElemId) -> Option<ElemId> {
        self.arena[id].parent
    }

    /// Children in order.
    #[must_use]
    pub fn children(&self, id: ElemId) -> &[ElemId] {
        &self.arena[id].children
    }

    /// Children of one category, in order.
    #[must_use]
    pub fn children_of(&self, id: ElemId, category: &str) -> Vec<ElemId> {
        self.arena[id]
            .children
            .iter()
            .copied()
            .filter(|&c| self.arena[c].category == category)
            .collect()
    }

    /// The child with this name.
    #[must_use]
    pub fn child(&self, id: ElemId, name: &str) -> Option<ElemId> {
        self.arena[id]
            .children
            .iter()
            .copied()
            .find(|&c| self.arena[c].name == name)
    }

    /// Position of the named child.
    #[must_use]
    pub fn child_index(&self, id: ElemId, name: &str) -> Option<usize> {
        self.arena[id]
            .children
            .iter()
            .position(|&c| self.arena[c].name == name)
    }

    /// An attribute value; empty when absent.
    #[must_use]
    pub fn attribute(&self, id: ElemId, key: &str) -> &str {
        self.arena[id]
            .attributes
            .iter()
            .find(|(k, _)| k == key)
            .map_or("", |(_, v)| v.as_str())
    }

    /// True when the attribute is present.
    #[must_use]
    pub fn has_attribute(&self, id: ElemId, key: &str) -> bool {
        self.arena[id].attributes.iter().any(|(k, _)| k == key)
    }

    /// All attributes in order.
    #[must_use]
    pub fn attributes(&self, id: ElemId) -> &[(String, String)] {
        &self.arena[id].attributes
    }

    /// Set an attribute: an existing one keeps its position.
    pub fn set_attribute(&mut self, id: ElemId, key: &str, value: &str) {
        let attrs = &mut self.arena[id].attributes;
        if let Some(slot) = attrs.iter_mut().find(|(k, _)| k == key) {
            slot.1 = value.to_string();
        } else {
            attrs.push((key.to_string(), value.to_string()));
        }
    }

    /// Remove an attribute.
    pub fn remove_attribute(&mut self, id: ElemId, key: &str) {
        self.arena[id].attributes.retain(|(k, _)| k != key);
    }

    /// The source URI of an element (the library file it came from).
    #[must_use]
    pub fn source_uri(&self, id: ElemId) -> &str {
        &self.arena[id].source_uri
    }

    /// Set the source URI of an element.
    pub fn set_source_uri(&mut self, id: ElemId, uri: &str) {
        self.arena[id].source_uri = uri.to_string();
    }

    /// The document version from the root's `version` attribute.
    #[must_use]
    pub fn version(&self) -> (u32, u32) {
        let v = self.attribute(self.root(), "version");
        let mut it = v.split('.');
        let major = it.next().and_then(|s| s.parse().ok()).unwrap_or(0);
        let minor = it.next().and_then(|s| s.parse().ok()).unwrap_or(0);
        (major, minor)
    }

    /// Set the document version.
    pub fn set_version(&mut self, (major, minor): (u32, u32)) {
        let root = self.root();
        self.set_attribute(root, "version", &format!("{major}.{minor}"));
    }

    /// A name for a new child: invalid characters replaced, then incremented until unused.
    #[must_use]
    pub fn create_valid_child_name(&self, id: ElemId, name: &str) -> String {
        let mut name = if name.is_empty() {
            "_".to_string()
        } else {
            create_valid_name(name)
        };
        while self.child(id, &name).is_some() {
            name = increment_name(&name);
        }
        name
    }

    /// Append a child; an empty name becomes `<category>1` made unique.
    ///
    /// # Errors
    /// The name is already used by a sibling.
    pub fn add_child(&mut self, parent: ElemId, category: &str, name: &str) -> Result<ElemId> {
        let name = if name.is_empty() {
            self.create_valid_child_name(parent, &format!("{category}1"))
        } else {
            name.to_string()
        };
        if self.child(parent, &name).is_some() {
            return Err(MtlxError::Exception(format!(
                "Child name is not unique: {name}"
            )));
        }
        let id = self.arena.len();
        self.arena.push(Elem {
            category: category.to_string(),
            name,
            attributes: Vec::new(),
            children: Vec::new(),
            parent: Some(parent),
            source_uri: String::new(),
        });
        self.arena[parent].children.push(id);
        Ok(id)
    }

    /// Move the named child to `index`.
    pub fn set_child_index(&mut self, parent: ElemId, name: &str, index: usize) {
        if let Some(from) = self.child_index(parent, name) {
            let children = &mut self.arena[parent].children;
            let c = children.remove(from);
            let index = index.min(children.len());
            children.insert(index, c);
        }
    }

    /// Detach the named child.
    pub fn remove_child(&mut self, parent: ElemId, name: &str) {
        if let Some(i) = self.child_index(parent, name) {
            let c = self.arena[parent].children.remove(i);
            self.arena[c].parent = None;
        }
    }

    /// All elements below `id` (itself included), depth first, in order.
    #[must_use]
    pub fn traverse(&self, id: ElemId) -> Vec<ElemId> {
        let mut out = Vec::new();
        let mut stack = vec![id];
        while let Some(e) = stack.pop() {
            out.push(e);
            for &c in self.arena[e].children.iter().rev() {
                stack.push(c);
            }
        }
        out
    }

    /// True for the document and node graphs.
    #[must_use]
    pub fn is_graph_element(&self, id: ElemId) -> bool {
        let c = self.category(id);
        (c == DOCUMENT_CATEGORY && self.parent(id).is_none()) || c == "nodegraph"
    }

    /// True for a node: an unreserved category directly below a graph element.
    #[must_use]
    pub fn is_node(&self, id: ElemId) -> bool {
        self.parent(id).is_some_and(|p| self.is_graph_element(p))
            && !RESERVED_CATEGORIES.contains(&self.category(id))
    }

    /// True for inputs and outputs.
    #[must_use]
    pub fn is_port(&self, id: ElemId) -> bool {
        matches!(self.category(id), "input" | "output")
    }

    /// The nearest graph element at or above `id`.
    #[must_use]
    pub fn graph_ancestor(&self, id: ElemId) -> Option<ElemId> {
        let mut e = Some(id);
        while let Some(x) = e {
            if self.is_graph_element(x) {
                return Some(x);
            }
            e = self.parent(x);
        }
        None
    }

    /// `name` qualified with the nearest namespace at or above `id`.
    #[must_use]
    pub fn qualified_name(&self, id: ElemId, name: &str) -> String {
        let mut e = Some(id);
        while let Some(x) = e {
            let ns = self.attribute(x, "namespace");
            if !ns.is_empty() {
                if let Some(i) = name.find(':')
                    && &name[..i] == ns
                {
                    return name.to_string();
                }
                return format!("{ns}:{name}");
            }
            e = self.parent(x);
        }
        name.to_string()
    }

    /// The node of a graph with this name.
    #[must_use]
    pub fn node(&self, graph: ElemId, name: &str) -> Option<ElemId> {
        self.child(graph, name).filter(|&c| self.is_node(c))
    }

    /// Typed input lookup on any interface element.
    #[must_use]
    pub fn input(&self, id: ElemId, name: &str) -> Option<ElemId> {
        self.child(id, name)
            .filter(|&c| self.category(c) == "input")
    }

    /// Add an input of a type.
    ///
    /// # Errors
    /// The name is already used.
    pub fn add_input(&mut self, id: ElemId, name: &str, ty: &str) -> Result<ElemId> {
        let i = self.add_child(id, "input", name)?;
        self.set_attribute(i, "type", ty);
        Ok(i)
    }

    /// Copy the attributes and children of `src` (in `from`) onto `dst`, replacing its own.
    pub fn copy_content_from(&mut self, dst: ElemId, from: &Document, src: ElemId) {
        self.arena[dst].source_uri = from.arena[src].source_uri.clone();
        self.arena[dst].attributes = from.arena[src].attributes.clone();
        let old = std::mem::take(&mut self.arena[dst].children);
        for c in old {
            self.arena[c].parent = None;
        }
        for &c in &from.arena[src].children {
            let cat = from.category(c).to_string();
            let name = from.name(c).to_string();
            if let Ok(n) = self.add_child(dst, &cat, &name) {
                self.copy_content_from(n, from, c);
            }
        }
    }

    /// Copy content within this document.
    pub fn copy_content_within(&mut self, dst: ElemId, src: ElemId) {
        let snapshot = self.clone();
        self.copy_content_from(dst, &snapshot, src);
    }

    /// Import the top-level elements of a library: each under its qualified name, skipping
    /// names already present; the library's file prefix, geometry prefix, colour space,
    /// namespace and source URI are carried onto elements that lack them.
    ///
    /// # Errors
    /// A library element without a category.
    pub fn import_library(&mut self, library: &Document) -> Result<()> {
        let lroot = library.root();
        for &child in library.children(lroot) {
            if library.category(child).is_empty() {
                return Err(MtlxError::Exception(format!(
                    "Trying to import child without a category: {}",
                    library.name(child)
                )));
            }
            let qualified = library.qualified_name(child, library.name(child));
            if self.child(self.root(), &qualified).is_some() {
                continue;
            }
            let copy = self.add_child(self.root(), library.category(child), &qualified)?;
            self.copy_content_from(copy, library, child);
            for key in ["fileprefix", "geomprefix", "colorspace", "namespace"] {
                if !self.has_attribute(copy, key) && library.has_attribute(lroot, key) {
                    let v = library.attribute(lroot, key).to_string();
                    self.set_attribute(copy, key, &v);
                }
            }
            if self.source_uri(copy).is_empty() && !library.source_uri(lroot).is_empty() {
                let v = library.source_uri(lroot).to_string();
                self.set_source_uri(copy, &v);
            }
        }
        Ok(())
    }

    /// Read a document from XML bytes.
    ///
    /// # Errors
    /// Malformed XML, no `materialx` root, a duplicate imported name, an XInclude cycle or
    /// read failure, or too deep a tree.
    pub fn read(bytes: &[u8], options: &ReadOptions<'_>) -> Result<Self> {
        let nodes = xml::parse(bytes).map_err(MtlxError::Parse)?;
        let root = nodes
            .iter()
            .find_map(|n| match n {
                XmlNode::Element(e) if e.name == DOCUMENT_CATEGORY => Some(e),
                _ => None,
            })
            .ok_or_else(|| MtlxError::Exception("No root MaterialX element found.".into()))?;
        let mut doc = Self::new();
        let droot = doc.root();
        doc.set_source_uri(droot, &options.source_uri);
        if let Some(read_include) = options.xinclude {
            for child in root.elements() {
                if child.name != XINCLUDE_TAG {
                    continue;
                }
                let href = child.attribute("href").unwrap_or("").to_string();
                if options.parent_xincludes.contains(&href) {
                    return Err(MtlxError::Exception("XInclude cycle detected.".into()));
                }
                if options.parent_xincludes.len() >= MAX_XINCLUDE_DEPTH {
                    return Err(MtlxError::Exception(
                        "Maximum XInclude depth exceeded.".into(),
                    ));
                }
                let mut parents = options.parent_xincludes.clone();
                parents.push(href.clone());
                let sub = ReadOptions {
                    upgrade_version: options.upgrade_version,
                    xinclude: options.xinclude,
                    source_uri: parents[0].clone(),
                    parent_xincludes: parents,
                };
                let library = Self::read(&read_include(&href)?, &sub)?;
                doc.import_library(&library)?;
            }
        }
        doc.element_from_xml(root, droot, 1)?;
        if !options.source_uri.is_empty() {
            for e in doc.traverse(droot) {
                if doc.arena[e].source_uri.is_empty() {
                    doc.arena[e].source_uri = options.source_uri.clone();
                }
            }
        }
        if options.upgrade_version {
            upgrade::upgrade_version(&mut doc)?;
        }
        Ok(doc)
    }

    fn element_from_xml(&mut self, x: &XmlElement, id: ElemId, depth: usize) -> Result<()> {
        for (k, v) in &x.attributes {
            if k != "name" {
                self.set_attribute(id, k, v);
            }
        }
        for child in &x.children {
            let (category, name, element) = match child {
                XmlNode::Element(e) => {
                    (e.name.as_str(), e.attribute("name").unwrap_or(""), Some(e))
                }
                XmlNode::Text(_) => ("", "", None),
            };
            if category == XINCLUDE_TAG {
                continue;
            }
            if self.child(id, name).is_some() {
                continue;
            }
            if depth >= MAX_TREE_DEPTH {
                return Err(MtlxError::Exception("Maximum tree depth exceeded.".into()));
            }
            let c = self.add_child(id, category, name)?;
            if let Some(e) = element {
                self.element_from_xml(e, c, depth + 1)?;
            }
        }
        Ok(())
    }

    /// Serialise in the loader's XML layout. Top-level elements whose source URI differs
    /// from the document's are written once per file as XInclude references when
    /// `write_xinclude` is set.
    #[must_use]
    pub fn write(&self, write_xinclude: bool) -> String {
        xml::write(&self.element_to_xml(self.root(), write_xinclude))
    }

    fn element_to_xml(&self, id: ElemId, write_xinclude: bool) -> XmlElement {
        let mut x = XmlElement::new(if self.parent(id).is_none() {
            DOCUMENT_CATEGORY
        } else {
            self.category(id)
        });
        if !self.name(id).is_empty() {
            x.attributes.push(("name".into(), self.name(id).into()));
        }
        x.attributes.extend(self.attributes(id).iter().cloned());
        let doc_uri = self.source_uri(self.root());
        let mut written: Vec<&str> = Vec::new();
        for &c in self.children(id) {
            let uri = self.source_uri(c);
            if write_xinclude && !uri.is_empty() && uri != doc_uri {
                if !written.contains(&uri) {
                    if !x.attributes.iter().any(|(k, _)| k == XINCLUDE_NAMESPACE) {
                        x.attributes
                            .push((XINCLUDE_NAMESPACE.into(), XINCLUDE_URL.into()));
                    }
                    let mut inc = XmlElement::new(XINCLUDE_TAG);
                    let href = if uri.starts_with('/') || uri.get(1..2) == Some(":") {
                        uri.to_string()
                    } else {
                        uri.replace('\\', "/")
                    };
                    inc.attributes.push(("href".into(), href));
                    x.children.push(XmlNode::Element(inc));
                    written.push(uri);
                }
                continue;
            }
            if self.category(c) == "comment" {
                // Comments are written as XML comments by the loader; this writer emits
                // none, since documents are never read with comments kept.
                continue;
            }
            x.children
                .push(XmlNode::Element(self.element_to_xml(c, write_xinclude)));
        }
        x
    }
}

/// Replace every byte that is not an ASCII letter, digit, `_` or `:` with `_`.
#[must_use]
pub fn create_valid_name(name: &str) -> String {
    name.bytes()
        .map(|b| {
            if b.is_ascii_alphanumeric() || b == b'_' || b == b':' {
                char::from(b)
            } else {
                '_'
            }
        })
        .collect()
}

/// `name2` for a name without a trailing number, else the trailing number plus one.
#[must_use]
pub fn increment_name(name: &str) -> String {
    let split = name.trim_end_matches(|c: char| c.is_ascii_digit()).len();
    if split < name.len() {
        let n: u64 = name[split..].parse().unwrap_or(0);
        format!("{}{}", &name[..split], n + 1)
    } else {
        format!("{name}2")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn read_skips_duplicates_and_names_anonymous_children() {
        let src = br#"<?xml version="1.0"?>
<materialx version="1.39" colorspace="lin_rec709">
  <nodedef name="ND_a" node="a"><output name="out" type="float" /></nodedef>
  <nodedef name="ND_a" node="dup" />
  <look />
  <look />
</materialx>"#;
        let d = Document::read(src, &ReadOptions::default()).unwrap();
        let names: Vec<_> = d.children(d.root()).iter().map(|&c| d.name(c)).collect();
        assert_eq!(names, ["ND_a", "look1", "look2"]);
        assert_eq!(d.attribute(d.root(), "colorspace"), "lin_rec709");
        assert_eq!(
            d.write(false),
            "<?xml version=\"1.0\"?>\n<materialx version=\"1.39\" colorspace=\"lin_rec709\">\n  \
             <nodedef name=\"ND_a\" node=\"a\">\n    <output name=\"out\" type=\"float\" />\n  \
             </nodedef>\n  <look name=\"look1\" />\n  <look name=\"look2\" />\n</materialx>\n"
        );
    }

    #[test]
    fn import_qualifies_names_and_skips_existing() {
        let lib = Document::read(
            br#"<materialx version="1.39" namespace="ns"><nodedef name="ND_x" node="x" /></materialx>"#,
            &ReadOptions::default(),
        )
        .unwrap();
        let mut d = Document::new();
        d.import_library(&lib).unwrap();
        d.import_library(&lib).unwrap();
        let c = d.children(d.root()).to_vec();
        assert_eq!(c.len(), 1);
        assert_eq!(d.name(c[0]), "ns:ND_x");
        assert_eq!(d.attribute(c[0], "namespace"), "ns");
        assert_eq!(d.qualified_name(c[0], "x"), "ns:x");
    }

    #[test]
    fn names() {
        assert_eq!(increment_name("swizzle"), "swizzle2");
        assert_eq!(increment_name("node9"), "node10");
        assert_eq!(create_valid_name("a-b.c:d"), "a_b_c:d");
    }
}
