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
//! - a new file link: `created` (now), `interop%20content` (0), `name` (the file name),
//!   `type` (`application/xml` for `.xml` files, otherwise `application/octet-stream`).
//!
//! Folder links come first in a `cnx.xml`, then file links, each in name order; a file
//! link is named by the file name without its extension.
//!
//! Times are local time written as `YYYY-MM-DDThh:mm:ssZ`.
//!
//! Names and values are escaped by replacing `&`, `<`, `>` and `"` (in that order) with
//! their entity references; nothing else is escaped.

use std::collections::BTreeMap;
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

fn write_fields(out: &mut String, fields: &Fields) {
    for (k, v) in fields {
        let (ty, text) = v.element();
        let _ = write!(out, "<{ty} name=\"");
        escape(k, out);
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
        ("interop%20content".into(), Field::Bool(false)),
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
    write_fields(&mut out, fields);
    out.push_str("</node></group></root>");
    out
}

/// A folder's `cnx.xml`: links to its sub-folders, then to its files (by file name, with
/// their link fields).
#[must_use]
pub fn cnx_xml(folders: &[&str], files: &BTreeMap<String, Fields>) -> String {
    let mut out = String::from(HEAD);
    out.push_str("<group name=\"default\">");
    let mut folders = folders.to_vec();
    folders.sort_unstable();
    for f in folders {
        out.push_str("<link name=\"");
        escape(f, &mut out);
        out.push_str("\"></link>");
    }
    let mut links: Vec<(&str, &Fields)> = files
        .iter()
        .map(|(file, f)| (file.split('.').next().unwrap_or(file), f))
        .collect();
    links.sort_by(|a, b| a.0.cmp(b.0));
    for (name, fields) in links {
        out.push_str("<link name=\"");
        escape(name, &mut out);
        out.push_str("\" class=\"");
        out.push_str(RESOURCE_CLASS);
        out.push_str("\">");
        write_fields(&mut out, fields);
        out.push_str("</link>");
    }
    out.push_str("</group></root>");
    out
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
        let files = BTreeMap::from([
            (
                "StreamVersionTable".to_owned(),
                file_fields("StreamVersionTable", &T),
            ),
            (
                "AssetTableOfContents.bin".to_owned(),
                file_fields("AssetTableOfContents.bin", &T),
            ),
        ]);
        let x = cnx_xml(&["Schemas", "AssetData"], &files);
        let a = x.find("<link name=\"AssetData\"></link><link name=\"Schemas\"></link>");
        let b = x.find("<link name=\"AssetTableOfContents\" class=");
        let c = x.find("<link name=\"StreamVersionTable\" class=");
        assert!(a.is_some() && a < b && b < c);
        assert!(x.contains("<time name=\"created\">2025-03-26T16:37:05Z</time><bool name=\"interop%20content\">0</bool><uri name=\"name\">AssetTableOfContents.bin</uri><string name=\"type\">application/octet-stream</string>"));
    }
}
