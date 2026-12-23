//! The packaging metadata of a library package: each folder's `core.xml` (the folder's own
//! fields) and `cnx.xml` (its links to sub-folders and files), and the top-level
//! `[Content_Types].xml` and design-package members.
//!
//! Fields are written in key order, each as an element named by its type
//! (`<time name="created">…</time>`). A folder that has no `identifier` of its own is
//! written with the package root's identifier first. Fields are set only when a package,
//! folder or file is created; later commits leave them alone:
//!
//! - a new package root: `created` and `updated` (now), `identifier` (a new GUID),
//!   `last saved` (empty), `read only` (0), `updates` (1);
//! - a new folder: `created` and `updated` (now), `name`, `updates` (1);
//! - a new file link: `created` (now), `interop content` (0), `name` (the file name),
//!   `type` (`application/xml` for `.xml` files, otherwise `application/octet-stream`);
//!   each is added only when the link does not have it yet;
//! - a resource file link (an embedded thumbnail) has no fields.
//!
//! Folder links come first in a `cnx.xml`, then file links, each in name order; a file
//! link is named by the file name without its extension. Link names and the keys and values
//! of link fields are percent-encoded when written; reading takes link names back through
//! percent-decoding but keeps field keys and values as written, so a link read back and
//! written again carries its keys encoded once more (`interop%2520content`), beside the
//! `interop content` field the next write of the file adds again.
//!
//! Every commit rewrites the `cnx.xml` of every folder that has links and the `core.xml` of
//! every folder, children before their parent and siblings in name order. A member that
//! already exists keeps its place in the container; a new one is appended.
//!
//! Times are local time written as `YYYY-MM-DDThh:mm:ssZ`.
//!
//! Names and values are escaped by replacing `&`, `<`, `>` and `"` (in that order) with
//! their entity references; nothing else is escaped.

use std::collections::{BTreeMap, BTreeSet};

use crate::error::Result;
use std::fmt::Write as _;

/// The class of a folder's own node.
pub const ASSET_CLASS: &str = "schema.caddywompus.package.1.asset";
/// The class of a file link.
pub const RESOURCE_CLASS: &str = "schema.caddywompus.data.1.resource";
/// The design-package format named by the design-package member.
pub const DESIGN_PACKAGE_FORMAT: &str = "caddywompus:design-package:2009";

/// A local time, to the second.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LocalTime {
    /// Year.
    pub year: i32,
    /// Month, 1 to 12.
    pub month: u32,
    /// Day of the month.
    pub day: u32,
    /// Hour.
    pub hour: u32,
    /// Minute.
    pub minute: u32,
    /// Second.
    pub second: u32,
}

impl LocalTime {
    /// The time as stored: `YYYY-MM-DDThh:mm:ssZ`.
    #[must_use]
    pub fn w3c(&self) -> String {
        format!(
            "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z",
            self.year, self.month, self.day, self.hour, self.minute, self.second
        )
    }
}

/// One field value, by type.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Field {
    /// `time`.
    Time(String),
    /// `uuid`.
    Uuid(String),
    /// `string`.
    Str(String),
    /// `uri`.
    Uri(String),
    /// `bool` (0 or 1).
    Bool(bool),
    /// `uint32`.
    Uint32(u32),
}

impl Field {
    fn element(&self) -> (&'static str, String) {
        match self {
            Self::Time(s) => ("time", s.clone()),
            Self::Uuid(s) => ("uuid", s.clone()),
            Self::Str(s) => ("string", s.clone()),
            Self::Uri(s) => ("uri", s.clone()),
            Self::Bool(b) => ("bool", u8::from(*b).to_string()),
            Self::Uint32(n) => ("uint32", n.to_string()),
        }
    }
}

/// A set of fields, kept in key order.
pub type Fields = BTreeMap<String, Field>;

fn escape(s: &str, out: &mut String) {
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            c => out.push(c),
        }
    }
}

/// Percent-encode the UTF-8 bytes of `s`. Letters, digits and `! # $ & ' ( ) * + , - . / :
/// ; = ? @ [ ] _ ~` are kept; every other byte becomes `%` and two upper-case hex digits,
/// except bytes 1 to 15, which become `%0` and one hex digit.
#[must_use]
pub fn percent_encode(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for &b in s.as_bytes() {
        let keep = b.is_ascii_alphanumeric() || b"!#$&'()*+,-./:;=?@[]_~".contains(&b);
        if keep {
            out.push(char::from(b));
        } else if (1..=15).contains(&b) {
            let _ = write!(out, "%0{b:X}");
        } else {
            let _ = write!(out, "%{b:02X}");
        }
    }
    out
}

/// Percent-decode `s`: every `%` followed by two hex digits becomes that byte; anything else
/// is kept. Bytes that do not form UTF-8 become replacement characters.
#[must_use]
pub fn percent_decode(s: &str) -> String {
    let b = s.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let hex = |c: u8| char::from(c).to_digit(16);
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%' && i + 2 < b.len() {
            if let (Some(h), Some(l)) = (hex(b[i + 1]), hex(b[i + 2])) {
                out.push(u8::try_from(h * 16 + l).unwrap_or(0));
                i += 3;
                continue;
            }
        }
        out.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn write_fields(out: &mut String, fields: &Fields, encode: bool) {
    for (k, v) in fields {
        let (ty, text) = v.element();
        let (k, text) = if encode {
            (percent_encode(k), percent_encode(&text))
        } else {
            (k.clone(), text)
        };
        let _ = write!(out, "<{ty} name=\"");
        escape(&k, out);
        out.push_str("\">");
        escape(&text, out);
        let _ = write!(out, "</{ty}>");
    }
}

const HEAD: &str = "<?xml version=\"1.0\" encoding=\"utf-8\" ?><root version=\"1\" name=\"root\">";

/// The fields of a new package root.
#[must_use]
pub fn root_fields(identifier: &str, now: &LocalTime) -> Fields {
    let t = now.w3c();
    Fields::from([
        ("created".into(), Field::Time(t.clone())),
        ("identifier".into(), Field::Uuid(identifier.to_owned())),
        ("last saved".into(), Field::Str(String::new())),
        ("read only".into(), Field::Bool(false)),
        ("updated".into(), Field::Time(t)),
        ("updates".into(), Field::Uint32(1)),
    ])
}

/// The fields of a new folder.
#[must_use]
pub fn folder_fields(name: &str, now: &LocalTime) -> Fields {
    let t = now.w3c();
    Fields::from([
        ("created".into(), Field::Time(t.clone())),
        ("name".into(), Field::Str(name.to_owned())),
        ("updated".into(), Field::Time(t)),
        ("updates".into(), Field::Uint32(1)),
    ])
}

/// The fields of a new file link.
#[must_use]
pub fn file_fields(file: &str, now: &LocalTime) -> Fields {
    let mime = if file.ends_with(".xml") {
        "application/xml"
    } else {
        "application/octet-stream"
    };
    Fields::from([
        ("created".into(), Field::Time(now.w3c())),
        ("interop content".into(), Field::Bool(false)),
        ("name".into(), Field::Uri(file.to_owned())),
        ("type".into(), Field::Str(mime.to_owned())),
    ])
}

/// A folder's `core.xml`. `root_identifier` is written first when the folder has no
/// identifier of its own.
#[must_use]
pub fn core_xml(fields: &Fields, root_identifier: &str) -> String {
    let mut out = String::from(HEAD);
    out.push_str("<group name=\"content\"><node name=\"asset\" class=\"");
    out.push_str(ASSET_CLASS);
    out.push_str("\">");
    if !fields.contains_key("identifier") {
        out.push_str("<uuid name=\"identifier\">");
        escape(root_identifier, &mut out);
        out.push_str("</uuid>");
    }
    write_fields(&mut out, fields, false);
    out.push_str("</node></group></root>");
    out
}

/// A folder's links: its sub-folders, and its files by file name with their link fields
/// (`None` for a resource link, which has none).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Links {
    /// Sub-folder names.
    pub folders: BTreeSet<String>,
    /// File names and their link fields.
    pub files: BTreeMap<String, Option<Fields>>,
}

impl Links {
    /// Whether there are no links.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.folders.is_empty() && self.files.is_empty()
    }
}

/// A folder's `cnx.xml`: links to its sub-folders, then to its files (named by the file
/// name without its extension), each in name order. Names, keys and values are
/// percent-encoded.
#[must_use]
pub fn cnx_xml(links: &Links) -> String {
    let mut out = String::from(HEAD);
    out.push_str("<group name=\"default\">");
    for f in &links.folders {
        out.push_str("<link name=\"");
        escape(&percent_encode(f), &mut out);
        out.push_str("\"></link>");
    }
    let mut files: Vec<(&str, &Option<Fields>)> = links
        .files
        .iter()
        .map(|(file, f)| (file.split('.').next().unwrap_or(file), f))
        .collect();
    files.sort_by(|a, b| a.0.cmp(b.0));
    for (name, fields) in files {
        out.push_str("<link name=\"");
        escape(&percent_encode(name), &mut out);
        out.push_str("\" class=\"");
        out.push_str(RESOURCE_CLASS);
        out.push_str("\">");
        if let Some(fields) = fields {
            write_fields(&mut out, fields, true);
        }
        out.push_str("</link>");
    }
    out.push_str("</group></root>");
    out
}

/// One folder of a package: its own fields and its links.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Folder {
    /// The folder's own fields.
    pub fields: Fields,
    /// Its links.
    pub links: Links,
}

/// The folder tree of a package, by folder path (`""` for the package root, then
/// `/`-separated names, not encoded).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PackageTree {
    /// The folders.
    pub folders: BTreeMap<String, Folder>,
}

fn join(folder: &str, name: &str) -> String {
    if folder.is_empty() {
        name.to_owned()
    } else {
        format!("{folder}/{name}")
    }
}

/// The container member name of `name` in `folder`: each path part percent-encoded.
#[must_use]
pub fn member_name(folder: &str, name: &str) -> String {
    join(folder, name)
        .split('/')
        .map(percent_encode)
        .collect::<Vec<_>>()
        .join("/")
}

fn parse_field(n: &crate::xmlmini::Node) -> Option<(String, Field)> {
    let key = n.attr("name")?.to_owned();
    let t = n.text.clone();
    let v = match n.name.as_str() {
        "time" => Field::Time(t),
        "uuid" => Field::Uuid(t),
        "string" => Field::Str(t),
        "uri" => Field::Uri(t),
        "bool" => Field::Bool(t == "1"),
        "uint32" => Field::Uint32(t.parse().ok()?),
        _ => return None,
    };
    Some((key, v))
}

impl PackageTree {
    /// A new package: the root (with `package_id`), the library folder `library_id` (with
    /// its own identifier and `embed option` when non-zero), and its `AssetData` and
    /// `Schemas` folders.
    #[must_use]
    pub fn new(package_id: &str, library_id: &str, embed_option: u32, now: &LocalTime) -> Self {
        let mut t = Self::default();
        t.folders.insert(
            String::new(),
            Folder {
                fields: root_fields(package_id, now),
                links: Links::default(),
            },
        );
        t.ensure_folder(library_id, now);
        let lib = t.folders.get_mut(library_id).map(|f| &mut f.fields);
        if let Some(f) = lib {
            f.insert("identifier".into(), Field::Uuid(library_id.to_owned()));
            if embed_option != 0 {
                f.insert("embed option".into(), Field::Uint32(embed_option));
            }
        }
        t.ensure_folder(&join(library_id, "AssetData"), now);
        t.ensure_folder(&join(library_id, "Schemas"), now);
        t
    }

    /// The package root's identifier.
    #[must_use]
    pub fn root_identifier(&self) -> String {
        match self
            .folders
            .get("")
            .and_then(|f| f.fields.get("identifier"))
        {
            Some(Field::Uuid(s) | Field::Str(s)) => s.clone(),
            _ => String::new(),
        }
    }

    /// Create `path` and every missing folder above it, each with new-folder fields and a
    /// link in its parent.
    pub fn ensure_folder(&mut self, path: &str, now: &LocalTime) {
        if path.is_empty() || self.folders.contains_key(path) {
            return;
        }
        let (parent, name) = path.rsplit_once('/').unwrap_or(("", path));
        self.ensure_folder(parent, now);
        if let Some(p) = self.folders.get_mut(parent) {
            p.links.folders.insert(name.to_owned());
        }
        self.folders.insert(
            path.to_owned(),
            Folder {
                fields: folder_fields(name, now),
                links: Links::default(),
            },
        );
    }

    /// Link the file `name` in `folder` (created when missing). `fields` are added one by
    /// one where the link lacks them; `None` makes a resource link with no fields.
    pub fn add_file(&mut self, folder: &str, name: &str, fields: Option<Fields>, now: &LocalTime) {
        self.ensure_folder(folder, now);
        let Some(f) = self.folders.get_mut(folder) else {
            return;
        };
        let slot = f.links.files.entry(name.to_owned()).or_insert(None);
        if let Some(new) = fields {
            let have = slot.get_or_insert_with(Fields::new);
            for (k, v) in new {
                have.entry(k).or_insert(v);
            }
        }
    }

    /// Remove the link of file `name` in `folder`.
    pub fn remove_file(&mut self, folder: &str, name: &str) {
        if let Some(f) = self.folders.get_mut(folder) {
            f.links.files.remove(name);
        }
    }

    /// Read the tree from a container's `core.xml` and `cnx.xml` members. Link names are
    /// percent-decoded; field keys and values are kept as written. A folder's leading
    /// identifier that only repeats the root's is not kept as its own.
    ///
    /// # Errors
    /// A metadata member is not well-formed.
    pub fn read(container: &crate::matlib::MatLib) -> Result<Self> {
        let mut t = Self::default();
        let mut leading: BTreeMap<String, Field> = BTreeMap::new();
        for m in &container.members {
            let (dir, leaf) = m.name.rsplit_once('/').unwrap_or(("", m.name.as_str()));
            if leaf != crate::matlib::names::CORE && leaf != crate::matlib::names::CNX {
                continue;
            }
            let path = dir
                .split('/')
                .filter(|s| !s.is_empty())
                .map(percent_decode)
                .collect::<Vec<_>>()
                .join("/");
            let doc = crate::xmlmini::parse_document(&m.data)?;
            let folder = t.folders.entry(path.clone()).or_default();
            for group in doc.children_named("group") {
                if leaf == crate::matlib::names::CORE {
                    for node in group.children_named("node") {
                        let mut first = true;
                        for c in &node.children {
                            if let Some((k, v)) = parse_field(c) {
                                if first && k == "identifier" {
                                    leading.insert(path.clone(), v);
                                } else {
                                    folder.fields.insert(k, v);
                                }
                            }
                            first = false;
                        }
                    }
                } else {
                    for link in group.children_named("link") {
                        let name = percent_decode(link.attr("name").unwrap_or(""));
                        if link.attr("class").is_none() {
                            folder.links.folders.insert(name);
                        } else {
                            let fields: Fields =
                                link.children.iter().filter_map(parse_field).collect();
                            let file = match fields.get("name") {
                                Some(Field::Uri(u)) => u.clone(),
                                _ => name,
                            };
                            let fields = (!link.children.is_empty()).then_some(fields);
                            folder.links.files.insert(file, fields);
                        }
                    }
                }
            }
        }
        // A leading identifier equal to the root's is the written-in root identifier.
        let root = t.root_identifier();
        for (path, v) in leading {
            let repeats_root = matches!(&v, Field::Uuid(s) | Field::Str(s) if *s == root);
            if path.is_empty() || !repeats_root {
                if let Some(f) = t.folders.get_mut(&path) {
                    f.fields.insert("identifier".into(), v);
                }
            }
        }
        Ok(t)
    }

    /// Write every folder's metadata into `container`: the `cnx.xml` of each folder with
    /// links, then (for a new package) the content-types and design-package members, then
    /// every folder's `core.xml`; folders children first, siblings in name order. Existing
    /// members are replaced in place; new ones are appended in that order.
    pub fn write(&self, container: &mut crate::matlib::MatLib, new_package: bool) {
        let root = self.root_identifier();
        let order = self.post_order("");
        for path in &order {
            let f = &self.folders[path.as_str()];
            if !f.links.is_empty() {
                put_member(
                    container,
                    member_name(path, crate::matlib::names::CNX),
                    cnx_xml(&f.links).into_bytes(),
                );
            }
        }
        if new_package {
            put_member(
                container,
                crate::matlib::names::CONTENT_TYPES.to_owned(),
                content_types_xml().as_bytes().to_vec(),
            );
            put_member(
                container,
                crate::matlib::names::DESIGN_PACKAGE.to_owned(),
                design_package_xml().into_bytes(),
            );
        }
        for path in &order {
            let f = &self.folders[path.as_str()];
            put_member(
                container,
                member_name(path, crate::matlib::names::CORE),
                core_xml(&f.fields, &root).into_bytes(),
            );
        }
    }

    fn post_order(&self, path: &str) -> Vec<String> {
        let mut out = Vec::new();
        if let Some(f) = self.folders.get(path) {
            for c in &f.links.folders {
                out.extend(self.post_order(&join(path, c)));
            }
            out.push(path.to_owned());
        }
        out
    }
}

/// Replace the member `name` in place, or append it.
pub fn put_member(container: &mut crate::matlib::MatLib, name: String, data: Vec<u8>) {
    match container.members.iter_mut().find(|m| m.name == name) {
        Some(m) => m.data = data,
        None => container.members.push(crate::matlib::Member { name, data }),
    }
}

/// The `[Content_Types].xml` member.
#[must_use]
pub fn content_types_xml() -> &'static str {
    "<?xml version=\"1.0\" encoding=\"utf-8\" ?><Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\"><Default Extension=\"xml\" ContentType=\"application/xml\"/><Default Extension=\"bin\" ContentType=\"application/octet-stream\"/><Default Extension=\"\" ContentType=\"application/octet-stream\"/></Types>"
}

/// The design-package member.
#[must_use]
pub fn design_package_xml() -> String {
    format!(
        "<?xml version=\"1.0\" encoding=\"utf-8\" ?><formats><format>{DESIGN_PACKAGE_FORMAT}</format></formats>"
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const T: LocalTime = LocalTime {
        year: 2025,
        month: 3,
        day: 26,
        hour: 16,
        minute: 37,
        second: 5,
    };

    #[test]
    fn times_and_folder_nodes() {
        assert_eq!(T.w3c(), "2025-03-26T16:37:05Z");
        let core = core_xml(&folder_fields("AssetData", &T), "B737");
        assert_eq!(
            core,
            format!(
                "{HEAD}<group name=\"content\"><node name=\"asset\" class=\"{ASSET_CLASS}\"><uuid name=\"identifier\">B737</uuid><time name=\"created\">2025-03-26T16:37:05Z</time><string name=\"name\">AssetData</string><time name=\"updated\">2025-03-26T16:37:05Z</time><uint32 name=\"updates\">1</uint32></node></group></root>"
            )
        );
        let root = core_xml(&root_fields("B737", &T), "");
        assert!(root.contains("<time name=\"created\">2025-03-26T16:37:05Z</time><uuid name=\"identifier\">B737</uuid><string name=\"last saved\"></string><bool name=\"read only\">0</bool>"));
    }

    #[test]
    fn links_list_folders_then_files_by_name() {
        let mut links = Links::default();
        links
            .folders
            .extend(["Schemas".to_owned(), "AssetData".to_owned()]);
        for f in ["StreamVersionTable", "AssetTableOfContents.bin"] {
            links.files.insert(f.to_owned(), Some(file_fields(f, &T)));
        }
        let x = cnx_xml(&links);
        let a = x.find("<link name=\"AssetData\"></link><link name=\"Schemas\"></link>");
        let b = x.find("<link name=\"AssetTableOfContents\" class=");
        let c = x.find("<link name=\"StreamVersionTable\" class=");
        assert!(a.is_some() && a < b && b < c);
        assert!(x.contains("<time name=\"created\">2025-03-26T16:37:05Z</time><bool name=\"interop%20content\">0</bool><uri name=\"name\">AssetTableOfContents.bin</uri><string name=\"type\">application/octet-stream</string>"));
    }

    #[test]
    fn percent_encoding_keeps_the_reserved_set() {
        assert_eq!(
            percent_encode("High-Strength, Low-Alloy Steel(1)_png"),
            "High-Strength,%20Low-Alloy%20Steel(1)_png"
        );
        assert_eq!(
            percent_encode("a%b\"c<>\\^{|}\u{1}\u{10}é"),
            "a%25b%22c%3C%3E%5C%5E%7B%7C%7D%01%10%C3%A9"
        );
        assert_eq!(
            percent_encode("!#$&'()*+,-./:;=?@[]_~"),
            "!#$&'()*+,-./:;=?@[]_~"
        );
        assert_eq!(percent_decode("a%20b%2"), "a b%2");
    }

    #[test]
    fn a_new_package_has_the_empty_favourites_layout() {
        let mut c = crate::matlib::MatLib {
            members: Vec::new(),
        };
        PackageTree::new("P1", "L1", 5, &T).write(&mut c, true);
        let names: Vec<&str> = c.members.iter().map(|m| m.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "L1/cnx.xml",
                "cnx.xml",
                "[Content_Types].xml",
                "design-package.xml",
                "L1/AssetData/core.xml",
                "L1/Schemas/core.xml",
                "L1/core.xml",
                "core.xml",
            ]
        );
        let lib = String::from_utf8(c.member("L1/core.xml").unwrap().to_vec()).unwrap();
        assert!(lib.contains("<time name=\"created\">2025-03-26T16:37:05Z</time><uint32 name=\"embed option\">5</uint32><uuid name=\"identifier\">L1</uuid><string name=\"name\">L1</string>"));
        let data = String::from_utf8(c.member("L1/AssetData/core.xml").unwrap().to_vec()).unwrap();
        assert!(data.contains("\"><uuid name=\"identifier\">P1</uuid><time name=\"created\">"));
    }

    #[test]
    fn rereading_keeps_keys_raw_so_a_rewrite_encodes_them_again() {
        let mut c = crate::matlib::MatLib {
            members: Vec::new(),
        };
        let mut t = PackageTree::new("P1", "L1", 0, &T);
        t.add_file(
            "L1/AssetData",
            "InstanceProperties.bin",
            Some(file_fields("InstanceProperties.bin", &T)),
            &T,
        );
        t.write(&mut c, true);
        let mut again = PackageTree::read(&c).unwrap();
        // The leading root identifier of a plain folder is not taken as its own.
        assert!(
            !again.folders["L1/AssetData"]
                .fields
                .contains_key("identifier")
        );
        assert!(again.folders["L1"].fields.contains_key("identifier"));
        again.add_file(
            "L1/AssetData",
            "InstanceProperties.bin",
            Some(file_fields("InstanceProperties.bin", &T)),
            &T,
        );
        let before = c.members.len();
        again.write(&mut c, false);
        assert_eq!(c.members.len(), before);
        let cnx = String::from_utf8(c.member("L1/AssetData/cnx.xml").unwrap().to_vec()).unwrap();
        assert!(cnx.contains("<bool name=\"interop%20content\">0</bool><bool name=\"interop%2520content\">0</bool><uri name=\"name\">InstanceProperties.bin</uri>"));
        let core = String::from_utf8(c.member("L1/AssetData/core.xml").unwrap().to_vec()).unwrap();
        assert!(core.contains("\"><uuid name=\"identifier\">P1</uuid><time name=\"created\">"));
    }
}
