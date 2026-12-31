//! EAGLE files: the XML form in which boards, schematics, libraries and design
//! rules are saved, opened and exported.
//!
//! - [`xml`]: the element tree with the engine's reader and writer layout;
//! - [`number`]: exact millimetre text of internal units;
//! - [`dotnet`]: number and length text as the board-to-database export reads it;
//! - [`edb`]: board export to a layout database for field simulation.

pub mod cam;
mod canon;
pub mod dotnet;
pub mod edb;
pub mod export;
pub mod number;
mod pages;
pub mod pdf;
pub mod route;
pub mod spline;
pub mod vfont;
pub use pages::Page;
mod layout;
pub mod plot;
mod ratsnest;
pub mod xml;

use std::path::Path;

use xml::{Element, Node, XmlDocument, XmlError};

/// What an EAGLE file holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DrawingKind {
    /// `drawing/board` (`.brd`).
    Board,
    /// `drawing/schematic` (`.sch`).
    Schematic,
    /// `drawing/library` (`.lbr`).
    Library,
}

/// The line terminator the reference writes.
pub const REFERENCE_EOL: &str = "\r\n";

/// A loaded EAGLE file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EagleFile {
    /// The XML document.
    pub doc: XmlDocument,
}

/// Failure to read or write an EAGLE file.
#[derive(Debug)]
pub enum EagleFileError {
    /// The file could not be read or written.
    Io(std::io::Error),
    /// The text is not well-formed XML.
    Xml(XmlError),
    /// The root element is not `eagle`.
    NotEagle(String),
}

impl std::fmt::Display for EagleFileError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Xml(e) => write!(f, "{e}"),
            Self::NotEagle(n) => write!(f, "root element is <{n}>, not <eagle>"),
        }
    }
}

impl std::error::Error for EagleFileError {}

/// The attributes the reader takes as coordinates.
const COORDINATES: [&str; 8] = ["x", "y", "x1", "y1", "x2", "y2", "x3", "y3"];

/// The largest circle radius the reader takes: 1000 mm.
const RADIUS_LIMIT_U: i32 = 320_000_000;

/// The lengths the reader checks, by element and attribute: the largest value it takes
/// (none below zero), and what the object keeps when the value is not taken, as it is
/// written back (`None`: left out, the object's default).
const LENGTHS: [(&str, &str, i32, Option<&str>); 21] = [
    ("circle", "radius", RADIUS_LIMIT_U, Some("0")),
    ("circle", "width", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("wire", "width", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("text", "size", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("attribute", "size", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("label", "size", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("hole", "drill", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("smd", "dx", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("smd", "dy", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("pad", "drill", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("pad", "diameter", crate::units::WIDTH_LIMIT_U, None),
    ("via", "drill", crate::units::WIDTH_LIMIT_U, Some("0")),
    ("via", "diameter", crate::units::WIDTH_LIMIT_U, None),
    (
        "dimension",
        "textsize",
        crate::units::WIDTH_LIMIT_U,
        Some("3.5"),
    ),
    ("dimension", "width", crate::units::WIDTH_LIMIT_U, None),
    ("dimension", "extwidth", crate::units::WIDTH_LIMIT_U, None),
    ("dimension", "extlength", crate::units::WIDTH_LIMIT_U, None),
    ("dimension", "extoffset", crate::units::WIDTH_LIMIT_U, None),
    (
        "polygon",
        "width",
        crate::units::WIDTH_LIMIT_U,
        Some("0.1524"),
    ),
    (
        "polygon",
        "spacing",
        crate::units::WIDTH_LIMIT_U,
        Some("1.27"),
    ),
    ("polygon", "isolate", crate::units::WIDTH_LIMIT_U, None),
];

/// Applies the reader's value rules to every element: a coordinate that is not a number,
/// or lies beyond ±2000 mm, is not taken and the object keeps its zero; a checked length
/// that is not a number, is below zero or above its limit is not taken and the object
/// keeps its own value. Splines follow their own rules ([`spline::read`]); one the
/// reader does not take is removed.
fn read_coordinates(e: &mut Element) {
    for k in COORDINATES {
        if let Some(v) = e.attr(k)
            && !number::mm_text_to_units(v).is_some_and(crate::units::coord_ok)
        {
            e.set_attr(k, "0");
        }
    }
    for (element, k, limit, kept) in LENGTHS {
        if e.name != element {
            continue;
        }
        if let Some(v) = e.attr(k)
            && !number::mm_text_to_units(v).is_some_and(|u| (0..=limit).contains(&u))
        {
            match kept {
                Some(text) => e.set_attr(k, text),
                None => {
                    e.remove_attr(k);
                }
            }
        }
    }
    e.children.retain_mut(|n| match n {
        Node::Element(s) if s.name == "spline" => spline::read(s),
        _ => true,
    });
    for c in e.elements_mut().filter(|c| c.name != "spline") {
        read_coordinates(c);
    }
}

impl EagleFile {
    /// Parses EAGLE XML text.
    pub fn parse(text: &str) -> Result<Self, EagleFileError> {
        Self::read(XmlDocument::parse(text).map_err(EagleFileError::Xml)?)
    }

    /// Reads and parses a file.
    pub fn load(path: &Path) -> Result<Self, EagleFileError> {
        let bytes = std::fs::read(path).map_err(EagleFileError::Io)?;
        Self::read(XmlDocument::parse_bytes(&bytes).map_err(EagleFileError::Xml)?)
    }

    /// Takes a parsed document as the reader takes it.
    fn read(mut doc: XmlDocument) -> Result<Self, EagleFileError> {
        if doc.root.name != "eagle" {
            return Err(EagleFileError::NotEagle(doc.root.name.clone()));
        }
        read_coordinates(&mut doc.root);
        Ok(Self { doc })
    }

    /// The text of the file with the given line terminator.
    pub fn to_text(&self, eol: &str) -> String {
        self.doc.write(eol)
    }

    /// Writes the file with the reference line terminator.
    pub fn save(&self, path: &Path) -> Result<(), EagleFileError> {
        std::fs::write(path, self.to_text(REFERENCE_EOL)).map_err(EagleFileError::Io)
    }

    /// The `version` attribute of the root.
    pub fn version(&self) -> &str {
        self.doc.root.attr("version").unwrap_or("")
    }

    /// The `drawing` element.
    pub fn drawing(&self) -> Option<&Element> {
        self.doc.root.child("drawing")
    }

    /// Mutable `drawing` element.
    pub fn drawing_mut(&mut self) -> Option<&mut Element> {
        self.doc.root.child_mut("drawing")
    }

    /// What the drawing holds.
    pub fn kind(&self) -> Option<DrawingKind> {
        let d = self.drawing()?;
        if d.child("board").is_some() {
            Some(DrawingKind::Board)
        } else if d.child("schematic").is_some() {
            Some(DrawingKind::Schematic)
        } else if d.child("library").is_some() {
            Some(DrawingKind::Library)
        } else {
            None
        }
    }

    /// `drawing/board`.
    pub fn board(&self) -> Option<&Element> {
        self.drawing()?.child("board")
    }

    /// `drawing/schematic`.
    pub fn schematic(&self) -> Option<&Element> {
        self.drawing()?.child("schematic")
    }

    /// `drawing/library`.
    pub fn library(&self) -> Option<&Element> {
        self.drawing()?.child("library")
    }

    /// `drawing/layers/layer` elements in order.
    pub fn layers(&self) -> Vec<&Element> {
        match self.drawing().and_then(|d| d.child("layers")) {
            Some(l) => l.children_named("layer").collect(),
            None => Vec::new(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splines_follow_their_own_reading_rules() {
        let f = EagleFile::parse(
            r#"<eagle version="9.7.0"><drawing><board><plain>
<spline width="250" layer="21"><vertex x="3000" y="1"/><vertex x="q" y="2"/><vertex x="2" y="z"/></spline>
<spline width="1"><vertex y="1"/></spline>
<spline width="1"></spline>
<wire x1="3000" y1="1" x2="2" y2="1" width="1" layer="21"/>
</plain></board></drawing></eagle>"#,
        )
        .unwrap();
        let plain = f.board().unwrap().child("plain").unwrap();
        let names: Vec<_> = plain.elements().map(|e| e.name.as_str()).collect();
        assert_eq!(names, ["spline", "wire"]);
        let s = plain.child("spline").unwrap();
        assert_eq!(
            (s.attr("width"), s.attr("layer")),
            (Some("0.1524"), Some("20"))
        );
        let v: Vec<_> = s
            .elements()
            .map(|v| (v.attr("x").unwrap(), v.attr("y").unwrap()))
            .collect();
        // Vertices are plain numbers: beyond the coordinate range they are kept.
        assert_eq!(v, [("3000", "1"), ("2", "2147483647")]);
        assert_eq!(plain.child("wire").unwrap().attr("x1"), Some("0"));
    }

    #[test]
    fn a_length_out_of_range_is_not_taken() {
        let f = EagleFile::parse(
            r#"<eagle version="9.7.0"><drawing><board><plain>
<circle x="10" y="10" radius="1100" width="0.2" layer="21"/>
<circle x="11" y="10" radius="-1" width="0.2" layer="21"/>
<circle x="12" y="10" radius="1" width="250" layer="21"/>
<circle x="13" y="10" radius="1" width="-0.1" layer="21"/>
<circle x="14" y="10" radius="1000" width="200" layer="21"/>
<circle x="15" y="10" radius="1000.01" width="200.01" layer="21"/>
<circle x="16" y="10" radius="abc" width="xyz" layer="21"/>
<wire x1="1" y1="1" x2="2" y2="1" width="250" layer="21"/>
<wire x1="1" y1="3" x2="2" y2="3" width="200" layer="21"/>
<text x="20" y="1" size="-1" layer="25">S</text>
<label x="21" y="1" size="250" layer="95"/>
<hole x="30" y="1" drill="250"/>
<dimension x1="40" y1="1" x2="41" y2="1" x3="40" y3="2" textsize="250" width="-1" extwidth="250" extlength="-1" extoffset="250" layer="47"/>
<dimension x1="40" y1="3" x2="41" y2="3" x3="40" y3="4" textsize="200" width="200" extwidth="200" extlength="200" extoffset="200" layer="47"/>
<polygon width="250" layer="21" spacing="-1" isolate="250"><vertex x="50" y="1"/></polygon>
<polygon width="-1" layer="21" spacing="200" isolate="200"><vertex x="50" y="3"/></polygon>
</plain><libraries><library name="l"><packages><package name="p">
<smd name="3" x="3" y="0" dx="250" dy="-1" layer="1"/>
<smd name="4" x="4" y="0" dx="200" dy="200.01" layer="1"/>
<pad name="5" x="5" y="0" drill="-1" diameter="250"/>
</package></packages></library></libraries><elements><element name="E" x="0" y="0">
<attribute name="NAME" x="1" y="1" size="250" layer="25"/>
</element></elements><signals><signal name="S">
<via x="5" y="5" extent="1-16" drill="250" diameter="-1"/>
</signal></signals></board></drawing></eagle>"#,
        )
        .unwrap();
        let text = f.to_text("\n");
        for kept in [
            r#"<circle x="10" y="10" radius="0" width="0.2""#,
            r#"<circle x="11" y="10" radius="0" width="0.2""#,
            r#"<circle x="12" y="10" radius="1" width="0""#,
            r#"<circle x="13" y="10" radius="1" width="0""#,
            r#"<circle x="14" y="10" radius="1000" width="200""#,
            r#"<circle x="15" y="10" radius="0" width="0""#,
            r#"<circle x="16" y="10" radius="0" width="0""#,
            r#"<wire x1="1" y1="1" x2="2" y2="1" width="0""#,
            r#"<wire x1="1" y1="3" x2="2" y2="3" width="200""#,
            r#"<text x="20" y="1" size="0""#,
            r#"<label x="21" y="1" size="0""#,
            r#"<hole x="30" y="1" drill="0"/>"#,
            r#"x3="40" y3="2" textsize="3.5" layer="47"/>"#,
            r#"textsize="200" width="200" extwidth="200" extlength="200" extoffset="200""#,
            r#"<polygon width="0.1524" layer="21" spacing="1.27">"#,
            r#"<polygon width="0.1524" layer="21" spacing="200" isolate="200">"#,
            r#"<smd name="3" x="3" y="0" dx="0" dy="0""#,
            r#"<smd name="4" x="4" y="0" dx="200" dy="0""#,
            r#"<pad name="5" x="5" y="0" drill="0"/>"#,
            r#"<attribute name="NAME" x="1" y="1" size="0""#,
            r#"<via x="5" y="5" extent="1-16" drill="0"/>"#,
        ] {
            assert!(text.contains(kept), "{kept} not in {text}");
        }
    }

    /// Every engine-written XML file under `CW_EAGLE_SAMPLES_DIR` (a folder of
    /// `.brd`, `.sch`, `.lbr`, `.edru` files, searched recursively) reads and
    /// writes back byte for byte.
    #[test]
    fn engine_files_round_trip() {
        let Some(dir) = std::env::var_os("CW_EAGLE_SAMPLES_DIR") else {
            return;
        };
        let mut stack = vec![std::path::PathBuf::from(dir)];
        let mut n = 0;
        while let Some(p) = stack.pop() {
            for e in std::fs::read_dir(&p).unwrap() {
                let path = e.unwrap().path();
                if path.is_dir() {
                    stack.push(path);
                    continue;
                }
                let ext = path.extension().and_then(|x| x.to_str()).unwrap_or("");
                if !["brd", "sch", "lbr", "edru"].contains(&ext) {
                    continue;
                }
                let bytes = std::fs::read(&path).unwrap();
                let text = String::from_utf8(bytes).unwrap();
                // Files another tool wrote (character references for line breaks,
                // a bare `>` in an attribute value) are read, but only
                // engine-written files must round-trip.
                if text.contains("&#x") || has_bare_gt_in_attribute(&text) {
                    EagleFile::parse(&text).unwrap();
                    continue;
                }
                let eol = if text.contains("\r\n") { "\r\n" } else { "\n" };
                let f = EagleFile::parse(&text).unwrap();
                assert!(
                    f.to_text(eol) == text,
                    "round trip differs: {}",
                    path.display()
                );
                n += 1;
            }
        }
        assert!(n > 0);
    }

    fn has_bare_gt_in_attribute(text: &str) -> bool {
        text.lines().any(|l| {
            let l = l.trim_start();
            l.starts_with('<')
                && l[1..]
                    .find('>')
                    .is_some_and(|i| l[..i + 1].matches('"').count() % 2 == 1)
        })
    }
}
