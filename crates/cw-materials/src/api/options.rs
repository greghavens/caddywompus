//! The remembered user-library list in the user options file (`NMachineSpecificOptions.xml`
//! in the roaming options folder).
//!
//! The file is UTF-16 little-endian with a byte-order mark, an XML declaration line, LF line
//! endings with a final newline, two spaces of indentation per level and attributes in
//! alphabetical order. Under the root `OptionGroups`, the group
//! `ProteinMaterialOptionGroup` holds two parallel lists as element text: the library names
//! under `ProteinMaterialLibraryNameOptionId` and the absolute paths under
//! `ProteinMaterialLibraryPathOptionId`, one child per entry.
//!
//! Reading takes every child's text in document order without checking child names. Saving
//! edits the existing document: for each value removed since the last load or save the first
//! child with that text is deleted, each added value is appended, unknown elements are kept,
//! and an empty list loses its option element.

use std::path::PathBuf;

use crate::error::{MaterialsError, Result};
use crate::xmlmini::{self, Node};

/// The root element.
pub const ROOT: &str = "OptionGroups";
/// The option group.
pub const GROUP: &str = "ProteinMaterialOptionGroup";
/// The name list option.
pub const NAMES: &str = "ProteinMaterialLibraryNameOptionId";
/// The path list option.
pub const PATHS: &str = "ProteinMaterialLibraryPathOptionId";
/// The child element of a name entry.
pub const NAME_ENTRY: &str = "MaterialLibraryName";
/// The child element of a path entry.
pub const PATH_ENTRY: &str = "MaterialLibraryPath";
/// The group's schema version attribute value.
pub const GROUP_SCHEMA_VERSION: &str = "2";
/// The declaration line.
pub const DECLARATION: &str = r#"<?xml version="1.0" encoding="UTF-16" standalone="no" ?>"#;

/// The two lists as read.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct RememberedLists {
    /// Library names.
    pub names: Vec<String>,
    /// Library paths.
    pub paths: Vec<String>,
}

impl RememberedLists {
    /// The (name, path) pairs to restore at startup; `None` when the two lists differ in
    /// length, in which case no user library is restored.
    #[must_use]
    pub fn pairs(&self) -> Option<Vec<(String, PathBuf)>> {
        (self.names.len() == self.paths.len()).then(|| {
            self.names
                .iter()
                .zip(&self.paths)
                .map(|(n, p)| (n.clone(), PathBuf::from(p)))
                .collect()
        })
    }
}

fn decode(data: &[u8]) -> Result<String> {
    let body = data.strip_prefix(&[0xff, 0xfe]).unwrap_or(data);
    if !body.len().is_multiple_of(2) {
        return Err(MaterialsError::XmlCar("odd UTF-16 length".into()));
    }
    let units: Vec<u16> = body
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| u16::from_le_bytes(*c))
        .collect();
    String::from_utf16(&units).map_err(|e| MaterialsError::XmlCar(format!("bad UTF-16: {e}")))
}

fn encode(text: &str) -> Vec<u8> {
    let mut out = vec![0xff, 0xfe];
    for u in text.encode_utf16() {
        out.extend_from_slice(&u.to_le_bytes());
    }
    out
}

fn list_of(group: Option<&Node>, option: &str) -> Vec<String> {
    group
        .and_then(|g| g.children_named(option).next())
        .map(|o| o.children.iter().map(|c| c.text.clone()).collect())
        .unwrap_or_default()
}

/// Read the remembered lists from the options file. A missing group or list reads as empty.
///
/// # Errors
/// A document that is not UTF-16 XML.
pub fn read(data: &[u8]) -> Result<RememberedLists> {
    let text = decode(data)?;
    let root = xmlmini::parse_document(text.as_bytes())?;
    let group = root.children_named(GROUP).next();
    Ok(RememberedLists {
        names: list_of(group, NAMES),
        paths: list_of(group, PATHS),
    })
}

fn element(name: &str, attrs: &[(&str, &str)]) -> Node {
    Node {
        name: name.to_string(),
        attrs: attrs
            .iter()
            .map(|(k, v)| ((*k).to_string(), (*v).to_string()))
            .collect(),
        children: Vec::new(),
        text: String::new(),
    }
}

/// Values removed from `before` to `after`, and values added, each as a multiset.
fn diff(before: &[String], after: &[String]) -> (Vec<String>, Vec<String>) {
    let mut remaining: Vec<&String> = after.iter().collect();
    let mut removed = Vec::new();
    for v in before {
        if let Some(pos) = remaining.iter().position(|a| *a == v) {
            remaining.remove(pos);
        } else {
            removed.push(v.clone());
        }
    }
    let mut leftover: Vec<&String> = before.iter().collect();
    let mut added = Vec::new();
    for v in after {
        if let Some(pos) = leftover.iter().position(|b| *b == v) {
            leftover.remove(pos);
        } else {
            added.push(v.clone());
        }
    }
    (removed, added)
}

fn apply_list(
    group: &mut Node,
    option: &str,
    entry: &str,
    label: &str,
    before: &[String],
    after: &[String],
) {
    if before == after {
        return;
    }
    let (removed, added) = diff(before, after);
    if !group.children.iter().any(|c| c.name == option) {
        group
            .children
            .push(element(option, &[("ToolTip", label), ("UserName", label)]));
    }
    let Some(opt) = group.children.iter_mut().find(|c| c.name == option) else {
        return;
    };
    for value in &removed {
        if let Some(pos) = opt.children.iter().position(|c| c.text == *value) {
            opt.children.remove(pos);
        }
    }
    for value in added {
        let mut child = element(entry, &[]);
        child.text = value;
        opt.children.push(child);
    }
    if after.is_empty() {
        group.children.retain(|c| c.name != option);
    }
}

/// Save the lists into the options document. `existing` is the current file (or `None`);
/// `before` the lists as last loaded or saved; `after` the lists now; `label` the localized
/// group and option label written to the `ToolTip` and `UserName` attributes of elements
/// created here. Only the lists that changed are touched.
///
/// # Errors
/// An existing document that cannot be read.
pub fn save(
    existing: Option<&[u8]>,
    before: &RememberedLists,
    after: &RememberedLists,
    label: &str,
) -> Result<Vec<u8>> {
    let mut root = match existing {
        Some(data) => xmlmini::parse_document(decode(data)?.as_bytes())?,
        None => element(ROOT, &[]),
    };
    drop_layout_text(&mut root);
    if before != after {
        if !root.children.iter().any(|c| c.name == GROUP) {
            root.children.push(element(
                GROUP,
                &[
                    ("SchemaVersion", GROUP_SCHEMA_VERSION),
                    ("ToolTip", label),
                    ("UserName", label),
                ],
            ));
        }
        if let Some(group) = root.children.iter_mut().find(|c| c.name == GROUP) {
            apply_list(group, NAMES, NAME_ENTRY, label, &before.names, &after.names);
            apply_list(group, PATHS, PATH_ENTRY, label, &before.paths, &after.paths);
        }
    }
    let mut text = String::from(DECLARATION);
    text.push('\n');
    write_node(&root, 0, &mut text);
    Ok(encode(&text))
}

/// The text of an element with children is only the layout whitespace between them.
fn drop_layout_text(node: &mut Node) {
    if !node.children.is_empty() {
        node.text.clear();
        for c in &mut node.children {
            drop_layout_text(c);
        }
    }
}

fn escape(text: &str, out: &mut String) {
    for c in text.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            _ => out.push(c),
        }
    }
}

fn write_node(node: &Node, depth: usize, out: &mut String) {
    let indent = "  ".repeat(depth);
    out.push_str(&indent);
    out.push('<');
    out.push_str(&node.name);
    let mut attrs: Vec<&(String, String)> = node.attrs.iter().collect();
    attrs.sort_by(|a, b| a.0.cmp(&b.0));
    for (k, v) in attrs {
        out.push(' ');
        out.push_str(k);
        out.push_str("=\"");
        escape(v, out);
        out.push('"');
    }
    if node.children.is_empty() {
        if node.text.is_empty() {
            out.push_str("/>\n");
        } else {
            out.push('>');
            escape(&node.text, out);
            out.push_str("</");
            out.push_str(&node.name);
            out.push_str(">\n");
        }
        return;
    }
    out.push_str(">\n");
    for c in &node.children {
        write_node(c, depth + 1, out);
    }
    out.push_str(&indent);
    out.push_str("</");
    out.push_str(&node.name);
    out.push_str(">\n");
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lists(n: &[&str], p: &[&str]) -> RememberedLists {
        RememberedLists {
            names: n.iter().map(|s| (*s).to_string()).collect(),
            paths: p.iter().map(|s| (*s).to_string()).collect(),
        }
    }

    #[test]
    fn save_then_read() {
        let empty = RememberedLists::default();
        let one = lists(&["Mine"], &["/x/Mine.matlib"]);
        let bytes = save(None, &empty, &one, "Label").unwrap();
        assert_eq!(&bytes[..2], &[0xff, 0xfe]);
        let text = decode(&bytes).unwrap();
        assert_eq!(
            text,
            "<?xml version=\"1.0\" encoding=\"UTF-16\" standalone=\"no\" ?>\n\
             <OptionGroups>\n\
             \x20 <ProteinMaterialOptionGroup SchemaVersion=\"2\" ToolTip=\"Label\" UserName=\"Label\">\n\
             \x20   <ProteinMaterialLibraryNameOptionId ToolTip=\"Label\" UserName=\"Label\">\n\
             \x20     <MaterialLibraryName>Mine</MaterialLibraryName>\n\
             \x20   </ProteinMaterialLibraryNameOptionId>\n\
             \x20   <ProteinMaterialLibraryPathOptionId ToolTip=\"Label\" UserName=\"Label\">\n\
             \x20     <MaterialLibraryPath>/x/Mine.matlib</MaterialLibraryPath>\n\
             \x20   </ProteinMaterialLibraryPathOptionId>\n\
             \x20 </ProteinMaterialOptionGroup>\n\
             </OptionGroups>\n"
        );
        assert_eq!(read(&bytes).unwrap(), one);
        assert_eq!(
            read(&bytes).unwrap().pairs().unwrap()[0].1,
            PathBuf::from("/x/Mine.matlib")
        );
        // Removing the only entry drops both option elements; the group stays.
        let cleared = save(Some(&bytes), &one, &empty, "Label").unwrap();
        let text = decode(&cleared).unwrap();
        assert!(text.contains(
            "<ProteinMaterialOptionGroup SchemaVersion=\"2\" ToolTip=\"Label\" UserName=\"Label\"/>"
        ));
        assert_eq!(read(&cleared).unwrap(), empty);
    }

    #[test]
    fn edits_keep_unknown_elements_and_order() {
        let doc = "<?xml version=\"1.0\"?><OptionGroups><Other A=\"1\"/>\
                   <ProteinMaterialOptionGroup SchemaVersion=\"2\" ToolTip=\"L\" UserName=\"L\">\
                   <ProteinMaterialLibraryNameOptionId><MaterialLibraryName>a</MaterialLibraryName>\
                   <Odd>b</Odd></ProteinMaterialLibraryNameOptionId>\
                   <ProteinMaterialLibraryPathOptionId><MaterialLibraryPath>/a</MaterialLibraryPath>\
                   </ProteinMaterialLibraryPathOptionId></ProteinMaterialOptionGroup></OptionGroups>";
        let bytes = encode(doc);
        let got = read(&bytes).unwrap();
        // Misnamed children count; the lists differ in length, so nothing is restored.
        assert_eq!(got.names, ["a", "b"]);
        assert_eq!(got.pairs(), None);
        let after = lists(&["b", "c"], &["/a", "/c"]);
        let saved = save(Some(&bytes), &got, &after, "L").unwrap();
        let text = decode(&saved).unwrap();
        assert!(text.contains("<Other A=\"1\"/>"));
        assert_eq!(read(&saved).unwrap(), after);
    }
}
