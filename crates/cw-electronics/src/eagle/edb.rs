//! Board export to an electronics database for field simulation.
//!
//! A board is converted into the content of a layout database: materials, a
//! layer stack, pad-stack definitions, nets, the board outline with its holes,
//! traces, teardrops, vias, components with their pins and two-pin RLC models,
//! package definitions and copper polygons. The database files themselves are
//! written by the simulation vendor's database kernel, so the result here is the
//! database content ([`EdbDatabase`]) in creation order, which a kernel binding
//! stores and which tests compare after reopening.
//!
//! Inputs are an EAGLE board file (`.brd`) or a board archive (`.fbrd`, a ZIP
//! whose active asset folder holds the board XML) and an optional `eaglerc`
//! file for layer colours. Numbers are read with the `en-US` rules and every
//! length handed to the database is the text `<number>mm` with the number in
//! fifteen-digit general form ([`super::dotnet`]).
//!
//! The converter's observable quirks are kept: pad and via sizes come from the
//! annular-ring rules only; package polygon holes are not transformed; teardrop
//! points are bare numbers (read as metres); vias and through-hole pads with the
//! same drill, span, shape, rotation and stop flag share a pad stack; the exit
//! code is 0 even when an export step fails.
//!
//! Failures fall in two phases. Loading reads the layers, rules, packages, pads,
//! elements, contacts, teardrops and via positions and spans; a bad value there
//! stops the run before any database exists. A via's drill, the holes, outline
//! and signal wires and the polygons are read during the export, so a bad value
//! there stops the export part-way, leaving the database holding what was
//! created before it ([`export`] returns that content with the failure). Paths
//! and polygons are created only on layers the stack has: the stack-up form has
//! no `outline` layer, so its outline polygon (and the extent's base polygon)
//! is not created.

use std::collections::HashMap;
use std::path::{Path, PathBuf};

use super::dotnet::{format_double, parse_double, parse_int, parse_length_mm};
use super::xml::{Element, XmlDocument};

/// Exit code of a run that ends in an unhandled failure (bad number, missing
/// layer, unknown colour index), as the runtime reports it.
pub const UNHANDLED_FAILURE_EXIT: i32 = 0xE043_4352_u32 as i32;

/// An unhandled failure: the run stops with [`UNHANDLED_FAILURE_EXIT`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Failure(pub String);

impl std::fmt::Display for Failure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Failure {}

type R<T> = Result<T, Failure>;

fn fail<T>(msg: impl Into<String>) -> R<T> {
    Err(Failure(msg.into()))
}

/// Enumerated attributes the board reader validates: element, attribute,
/// accepted values. A value outside the list makes loading fail.
const ENUMERATED_ATTRIBUTES: &[(&str, &str, &[&str])] = &[
    (
        "attribute",
        "align",
        &[
            "bottom-left",
            "bottom-center",
            "bottom-right",
            "center-left",
            "center",
            "center-right",
            "top-left",
            "top-center",
            "top-right",
        ],
    ),
    ("attribute", "constant", &["no", "yes"]),
    ("attribute", "display", &["off", "value", "name", "both"]),
    (
        "attribute",
        "font",
        &["vector", "proportional", "fixed", "custom"],
    ),
    ("attribute", "locked", &["no", "yes"]),
    ("board_group", "selectable", &["no", "yes"]),
    ("circle", "locked", &["no", "yes"]),
    ("connect", "route", &["all", "any"]),
    ("contactref", "route", &["all", "any"]),
    ("deviceset", "library_locally_modified", &["no", "yes"]),
    ("deviceset", "locally_modified", &["no", "yes"]),
    ("deviceset", "uservalue", &["no", "yes"]),
    (
        "dimension",
        "dtype",
        &[
            "parallel",
            "horizontal",
            "vertical",
            "radius",
            "diameter",
            "angle",
            "leader",
        ],
    ),
    ("dimension", "locked", &["no", "yes"]),
    ("dimension", "unit", &["mic", "mm", "mil", "inch"]),
    ("dimension", "visible", &["no", "yes"]),
    ("element", "locked", &["no", "yes"]),
    ("element", "override_locally_modified", &["no", "yes"]),
    ("element", "populate", &["no", "yes"]),
    ("element", "smashed", &["no", "yes"]),
    ("frame", "border-bottom", &["no", "yes"]),
    ("frame", "border-left", &["no", "yes"]),
    ("frame", "border-right", &["no", "yes"]),
    ("frame", "border-top", &["no", "yes"]),
    ("frame", "locked", &["no", "yes"]),
    (
        "gate",
        "addlevel",
        &["must", "can", "next", "request", "always"],
    ),
    ("grid", "altunitdist", &["mic", "mm", "mil", "inch"]),
    ("grid", "altunit", &["mic", "mm", "mil", "inch"]),
    ("grid", "display", &["no", "yes"]),
    ("grid", "style", &["lines", "dots"]),
    ("grid", "unitdist", &["mic", "mm", "mil", "inch"]),
    ("grid", "unit", &["mic", "mm", "mil", "inch"]),
    ("instance", "smashed", &["no", "yes"]),
    (
        "label",
        "align",
        &[
            "bottom-left",
            "bottom-center",
            "bottom-right",
            "center-left",
            "center",
            "center-right",
            "top-left",
            "top-center",
            "top-right",
        ],
    ),
    (
        "label",
        "font",
        &["vector", "proportional", "fixed", "custom"],
    ),
    ("label", "xref", &["no", "yes"]),
    ("layer", "active", &["no", "yes"]),
    ("layerdef", "locally_modified_material", &["no", "yes"]),
    ("layer", "locked", &["no", "yes"]),
    (
        "layerstackup",
        "allow_instack_material_edit",
        &["no", "yes"],
    ),
    (
        "layerstackup",
        "display_unit",
        &["mic", "mm", "mil", "inch"],
    ),
    ("layer", "visible", &["no", "yes"]),
    ("moduleinst", "smashed", &["no", "yes"]),
    ("note", "severity", &["info", "warning", "error"]),
    ("package3d", "footprint_synced", &["no", "yes"]),
    ("package3d", "library_locally_modified", &["no", "yes"]),
    ("package3d", "locally_modified", &["no", "yes"]),
    ("package3d", "type", &["model", "box", "empty"]),
    ("package", "library_locally_modified", &["no", "yes"]),
    ("package", "locally_modified", &["no", "yes"]),
    ("pad", "first", &["no", "yes"]),
    (
        "pad",
        "shape",
        &["square", "round", "octagon", "long", "offset", "slot"],
    ),
    ("pad", "stop", &["no", "yes"]),
    ("pad", "thermals", &["no", "yes"]),
    ("part", "override_locally_modified", &["no", "yes"]),
    ("pass", "active", &["no", "yes"]),
    (
        "pin",
        "direction",
        &["nc", "in", "out", "io", "oc", "pwr", "pas", "hiz", "sup"],
    ),
    ("pin", "function", &["none", "dot", "clk", "dotclk"]),
    ("pin", "length", &["point", "short", "middle", "long"]),
    ("pinmapping", "iddevicewide", &["no", "yes"]),
    ("pinmapping", "isusermap", &["no", "yes"]),
    ("pin", "visible", &["off", "pad", "pin", "both"]),
    ("polygon", "orphans", &["no", "yes"]),
    ("polygonPour", "hatched", &["no", "yes"]),
    ("polygonPour", "orphans", &["no", "yes"]),
    (
        "polygon",
        "pour",
        &[
            "solid", "hatch", "cutout", "get", "set", "get", "set", "get", "set", "get", "set",
            "get", "set", "get", "set", "get", "set", "get", "set", "get", "set", "get", "set",
        ],
    ),
    ("polygonPour", "thermals", &["no", "yes"]),
    ("polygon", "thermals", &["no", "yes"]),
    (
        "port",
        "direction",
        &["nc", "in", "out", "io", "oc", "pwr", "pas", "hiz"],
    ),
    (
        "probe",
        "font",
        &["vector", "proportional", "fixed", "custom"],
    ),
    ("probe", "xref", &["no", "yes"]),
    ("rectangle", "locked", &["no", "yes"]),
    ("schematic_group", "selectable", &["no", "yes"]),
    ("schematic_group", "showAnnotations", &["no", "yes"]),
    (
        "schematic_group",
        "style",
        &["continuous", "longdash", "shortdash", "dashdot", "pin"],
    ),
    (
        "schematic_group",
        "titleFont",
        &["vector", "proportional", "fixed", "custom"],
    ),
    ("setting", "alwaysvectorfont", &["no", "yes"]),
    ("setting", "keepoldvectorfont", &["no", "yes"]),
    ("setting", "verticaltext", &["up", "down"]),
    ("signal", "airwireshidden", &["no", "yes"]),
    ("smd", "cream", &["no", "yes"]),
    ("smd", "stop", &["no", "yes"]),
    ("smd", "thermals", &["no", "yes"]),
    ("symbol", "library_locally_modified", &["no", "yes"]),
    ("symbol", "locally_modified", &["no", "yes"]),
    (
        "text",
        "align",
        &[
            "bottom-left",
            "bottom-center",
            "bottom-right",
            "center-left",
            "center",
            "center-right",
            "top-left",
            "top-center",
            "top-right",
        ],
    ),
    (
        "text",
        "font",
        &["vector", "proportional", "fixed", "custom"],
    ),
    ("text", "locked", &["no", "yes"]),
    ("variantdef", "current", &["no", "yes"]),
    ("variant", "populate", &["no", "yes"]),
    ("via", "alwaysstop", &["no", "yes"]),
    ("viadef", "complement", &["no", "yes"]),
    ("viadef", "microvia", &["no", "yes"]),
    ("via", "shape", &["square", "round", "octagon"]),
    ("viastitch", "staggered", &["no", "yes"]),
    ("wire", "cap", &["flat", "round"]),
    (
        "wire",
        "style",
        &["continuous", "longdash", "shortdash", "dashdot", "pin"],
    ),
];

/// Element names the board reader knows; elements with other names are skipped
/// together with everything inside them.
const KNOWN_ELEMENTS: &[&str] = &[
    "approved",
    "attribute",
    "attributes",
    "autorouter",
    "board",
    "board_group",
    "bus",
    "busses",
    "circle",
    "class",
    "classes",
    "clearance",
    "compatibility",
    "connect",
    "connects",
    "contactref",
    "description",
    "designrules",
    "device",
    "devices",
    "deviceset",
    "devicesets",
    "dimension",
    "drawing",
    "eagle",
    "element",
    "elements",
    "errors",
    "filter",
    "filters",
    "frame",
    "gate",
    "gates",
    "grid",
    "groups",
    "hole",
    "instance",
    "instances",
    "junction",
    "label",
    "layer",
    "layerdef",
    "layers",
    "layerstackup",
    "libraries",
    "library",
    "material",
    "metadata",
    "mfgpreviewcolor",
    "mfgpreviewcolors",
    "model",
    "module",
    "moduleinst",
    "moduleinsts",
    "modules",
    "net",
    "nets",
    "note",
    "package",
    "package3d",
    "package3dinstance",
    "package3dinstances",
    "packageinstance",
    "packageinstances",
    "packages",
    "packages3d",
    "pad",
    "param",
    "part",
    "parts",
    "pass",
    "pin",
    "pinmap",
    "pinmapping",
    "pinref",
    "plain",
    "polygon",
    "polygoncutout",
    "polygonfilldetails",
    "polygonholelist",
    "polygonholesegments",
    "polygonoutlineobjects",
    "polygonoutlinesegments",
    "polygonPour",
    "polygonshape",
    "port",
    "portref",
    "ports",
    "pos",
    "probe",
    "rectangle",
    "schematic",
    "schematic_group",
    "segment",
    "setting",
    "settings",
    "sheet",
    "sheets",
    "signal",
    "signals",
    "smd",
    "spice",
    "spline",
    "stitchwires",
    "symbol",
    "symbols",
    "teardrop",
    "technologies",
    "technology",
    "template",
    "text",
    "variant",
    "variantdef",
    "variantdefs",
    "vertex",
    "via",
    "viadef",
    "vias",
    "viastitch",
    "wire",
];

/// Default palette and layer colour indices (`Palette.0.<i>` ARGB, `Layer.Color.<n>`).
const RC_DEFAULTS: &[(&str, &str)] = &[
    ("Palette.0.0", "0xFF414141"),
    ("Palette.0.1", "0xC80696D7"),
    ("Palette.0.2", "0xB462D987"),
    ("Palette.0.3", "0xCC32C8C8"),
    ("Palette.0.4", "0xC8FF4164"),
    ("Palette.0.5", "0xCCFFBA08"),
    ("Palette.0.6", "0xCCD9D9D9"),
    ("Palette.0.7", "0xCCC8C8C8"),
    ("Palette.0.8", "0xB4282828"),
    ("Palette.0.9", "0xB40000FF"),
    ("Palette.0.10", "0xB400FF00"),
    ("Palette.0.11", "0xB400FFFF"),
    ("Palette.0.12", "0xCCFF0000"),
    ("Palette.0.13", "0xCCFF00FF"),
    ("Palette.0.14", "0xB462D987"),
    ("Palette.0.15", "0xC8FFFFFF"),
    ("Palette.0.16", "0xC800BFBF"),
    ("Palette.0.17", "0xC8FAAF3C"),
    ("Palette.0.18", "0xC89FC966"),
    ("Palette.0.19", "0xC8A7BACF"),
    ("Palette.0.20", "0xC8BB7A14"),
    ("Palette.0.21", "0xC8658D30"),
    ("Palette.0.22", "0xC823A597"),
    ("Palette.0.23", "0xC8A76EF5"),
    ("Palette.0.24", "0xB462D986"),
    ("Palette.0.25", "0xC8C5A1F8"),
    ("Palette.0.26", "0xC8FF8CC6"),
    ("Palette.0.27", "0xC8F26A52"),
    ("Palette.0.28", "0xC89BD5EF"),
    ("Palette.0.29", "0xC8FFBEAB"),
    ("Palette.0.30", "0xC8E8430F"),
    ("Palette.0.31", "0xCCAFD134"),
    ("Palette.0.32", "0xC8996699"),
    ("Palette.0.33", "0xC8CC9999"),
    ("Palette.0.34", "0xC8CC6666"),
    ("Palette.0.35", "0xC8660033"),
    ("Palette.0.36", "0xC8663366"),
    ("Palette.0.37", "0xC8996666"),
    ("Palette.0.38", "0xC8336699"),
    ("Palette.0.39", "0xC8339999"),
    ("Palette.0.40", "0xC8CC99CC"),
    ("Palette.0.41", "0xC8FFCCCC"),
    ("Palette.0.42", "0xC8FF9999"),
    ("Palette.0.43", "0xC8990033"),
    ("Palette.0.44", "0xC8996699"),
    ("Palette.0.45", "0xC8CC9999"),
    ("Palette.0.46", "0xC86699CC"),
    ("Palette.0.47", "0xC866CCCC"),
    ("Palette.0.48", "0xC8FBAF5D"),
    ("Palette.0.49", "0xC8AFD134"),
    ("Palette.0.50", "0x64666666"),
    ("Palette.0.51", "0x64666666"),
    ("Palette.0.52", "0xFFD9D9D9"),
    ("Palette.0.53", "0xC8BBBBBB"),
    ("Palette.0.54", "0xFFD9D9D9"),
    ("Palette.0.55", "0xC8969696"),
    ("Palette.0.56", "0xB4815CC2"),
    ("Palette.0.57", "0xDCFAC36E"),
    ("Palette.0.58", "0xDC009292"),
    ("Palette.0.59", "0xDC009292"),
    ("Palette.0.60", "0xDCBBBBBB"),
    ("Palette.0.61", "0xDCFAC36E"),
    ("Palette.0.62", "0xF0B2B2B2"),
    ("Palette.0.63", "0xF0B2B2B2"),
    ("Palette.0.64", "0xFF535353"),
    ("Palette.0.65", "0xFF1491FF"),
    ("Palette.0.66", "0xFF17FF83"),
    ("Palette.0.67", "0xFF01D5FF"),
    ("Palette.0.68", "0xFFFF474E"),
    ("Palette.0.69", "0xFFFFEA47"),
    ("Palette.0.70", "0xCCFFFFFF"),
    ("Palette.0.71", "0xCCFFFFFF"),
    ("Palette.0.72", "0xB4333333"),
    ("Palette.0.73", "0xFF6647FF"),
    ("Palette.0.74", "0xFF47FF66"),
    ("Palette.0.75", "0xFF47E0FF"),
    ("Palette.0.76", "0xFFFF6647"),
    ("Palette.0.77", "0xFFFF47E0"),
    ("Palette.0.78", "0xFF17FF83"),
    ("Palette.0.79", "0xC8FFFFFF"),
    ("Palette.0.80", "0xFF00CCF4"),
    ("Palette.0.81", "0xFFFFD341"),
    ("Palette.0.82", "0xFF6CFF02"),
    ("Palette.0.83", "0xFF0A58FF"),
    ("Palette.0.84", "0xFFEFB800"),
    ("Palette.0.85", "0xFF4BB400"),
    ("Palette.0.86", "0xFF00C9D3"),
    ("Palette.0.87", "0xFFAD3BFF"),
    ("Palette.0.88", "0xFF17FF83"),
    ("Palette.0.89", "0xFFAC3EFF"),
    ("Palette.0.90", "0xFFFF4788"),
    ("Palette.0.91", "0xFFFF7637"),
    ("Palette.0.92", "0xFF33A0FF"),
    ("Palette.0.93", "0xFFFF8E47"),
    ("Palette.0.94", "0xFFFF7F2A"),
    ("Palette.0.95", "0xFFA6FF0D"),
    ("Palette.0.96", "0xFFC400A3"),
    ("Palette.0.97", "0xFFFF3006"),
    ("Palette.0.98", "0xFFFF3006"),
    ("Palette.0.99", "0xFF83002C"),
    ("Palette.0.100", "0xFF83006D"),
    ("Palette.0.101", "0xFFC42100"),
    ("Palette.0.102", "0xFF0041C4"),
    ("Palette.0.103", "0xFF00A3C4"),
    ("Palette.0.104", "0xFFFF06D6"),
    ("Palette.0.105", "0xFFFF6647"),
    ("Palette.0.106", "0xFFFF6647"),
    ("Palette.0.107", "0xFFC40021"),
    ("Palette.0.108", "0xFFC400A3"),
    ("Palette.0.109", "0xFFFF3006"),
    ("Palette.0.110", "0xFF0659FF"),
    ("Palette.0.111", "0xFF06D6FF"),
    ("Palette.0.112", "0xFFFFC342"),
    ("Palette.0.113", "0xFFA6FF0D"),
    ("Palette.0.114", "0x64838383"),
    ("Palette.0.115", "0x64838383"),
    ("Palette.0.116", "0xFFFFFFFF"),
    ("Palette.0.117", "0xC8EFEFEF"),
    ("Palette.0.118", "0xFFFFFFFF"),
    ("Palette.0.119", "0xC8C0C0C0"),
    ("Palette.0.120", "0xFF8000F8"),
    ("Palette.0.121", "0xFFFFD341"),
    ("Palette.0.122", "0xFF009CBB"),
    ("Palette.0.123", "0xFF009CBB"),
    ("Palette.0.124", "0xDCEFEFEF"),
    ("Palette.0.125", "0xFFFFD341"),
    ("Palette.0.126", "0xF0E4E4E4"),
    ("Palette.0.127", "0xF0E4E4E4"),
    ("Layer.Color.1", "4"),
    ("Layer.Color.2", "16"),
    ("Layer.Color.3", "17"),
    ("Layer.Color.4", "18"),
    ("Layer.Color.5", "19"),
    ("Layer.Color.6", "25"),
    ("Layer.Color.7", "26"),
    ("Layer.Color.8", "27"),
    ("Layer.Color.9", "28"),
    ("Layer.Color.10", "29"),
    ("Layer.Color.11", "30"),
    ("Layer.Color.12", "20"),
    ("Layer.Color.13", "21"),
    ("Layer.Color.14", "22"),
    ("Layer.Color.15", "23"),
    ("Layer.Color.16", "1"),
    ("Layer.Color.17", "2"),
    ("Layer.Color.18", "2"),
    ("Layer.Color.19", "6"),
    ("Layer.Color.20", "24"),
    ("Layer.Color.21", "7"),
    ("Layer.Color.22", "7"),
    ("Layer.Color.23", "15"),
    ("Layer.Color.24", "15"),
    ("Layer.Color.25", "7"),
    ("Layer.Color.26", "7"),
    ("Layer.Color.27", "7"),
    ("Layer.Color.28", "7"),
    ("Layer.Color.29", "7"),
    ("Layer.Color.30", "7"),
    ("Layer.Color.31", "7"),
    ("Layer.Color.32", "7"),
    ("Layer.Color.33", "6"),
    ("Layer.Color.34", "6"),
    ("Layer.Color.35", "7"),
    ("Layer.Color.36", "7"),
    ("Layer.Color.37", "7"),
    ("Layer.Color.38", "7"),
    ("Layer.Color.39", "4"),
    ("Layer.Color.40", "1"),
    ("Layer.Color.41", "4"),
    ("Layer.Color.42", "1"),
    ("Layer.Color.43", "2"),
    ("Layer.Color.44", "7"),
    ("Layer.Color.45", "7"),
    ("Layer.Color.46", "3"),
    ("Layer.Color.47", "7"),
    ("Layer.Color.48", "7"),
    ("Layer.Color.49", "7"),
    ("Layer.Color.51", "7"),
    ("Layer.Color.52", "7"),
    ("Layer.Color.88", "9"),
    ("Layer.Color.89", "9"),
    ("Layer.Color.90", "5"),
    ("Layer.Color.91", "2"),
    ("Layer.Color.92", "1"),
    ("Layer.Color.93", "2"),
    ("Layer.Color.94", "4"),
    ("Layer.Color.95", "7"),
    ("Layer.Color.96", "7"),
    ("Layer.Color.97", "7"),
    ("Layer.Color.98", "6"),
    ("Layer.Color.99", "7"),
];

// ---------------------------------------------------------------------------
// Database content model
// ---------------------------------------------------------------------------

/// A value handed to the database: an expression text (`0.1mm`) or a bare number.
#[derive(Clone, Debug, PartialEq)]
pub enum EdbValue {
    /// An expression the database parses (lengths carry `mm`).
    Expr(String),
    /// A plain number (unitless; lengths given this way are read as metres).
    Num(f64),
}

impl EdbValue {
    fn mm(v: f64) -> Self {
        Self::Expr(format!("{}mm", format_double(v)))
    }
}

/// A point.
#[derive(Clone, Debug, PartialEq)]
pub struct EdbPoint {
    /// X.
    pub x: EdbValue,
    /// Y.
    pub y: EdbValue,
}

impl EdbPoint {
    fn mm(x: f64, y: f64) -> Self {
        Self {
            x: EdbValue::mm(x),
            y: EdbValue::mm(y),
        }
    }
}

/// One segment of an outline: a line, or an arc with direction (0 counter-clockwise,
/// 1 clockwise) and centre.
#[derive(Clone, Debug, PartialEq)]
pub enum EdbArc {
    /// Straight segment.
    Line {
        /// Start.
        start: EdbPoint,
        /// End.
        end: EdbPoint,
    },
    /// Circular arc.
    Arc {
        /// Start.
        start: EdbPoint,
        /// End.
        end: EdbPoint,
        /// 0 counter-clockwise, 1 clockwise.
        direction: u32,
        /// Centre.
        center: EdbPoint,
    },
}

/// Polygon data.
#[derive(Clone, Debug, PartialEq)]
pub enum EdbPolygon {
    /// Built from arcs.
    Arcs {
        /// Segments in order.
        arcs: Vec<EdbArc>,
        /// Closed.
        closed: bool,
        /// Voids.
        holes: Vec<EdbPolygon>,
    },
    /// Built from points.
    Points {
        /// Vertices.
        points: Vec<EdbPoint>,
        /// Closed.
        closed: bool,
        /// Voids.
        holes: Vec<EdbPolygon>,
    },
    /// A circle (used for drilled-hole voids).
    Circle {
        /// Centre x.
        x: EdbValue,
        /// Centre y.
        y: EdbValue,
        /// Radius.
        radius: EdbValue,
    },
}

/// A material with its properties (3 permittivity, 5 conductivity, 6 loss tangent).
#[derive(Clone, Debug, PartialEq)]
pub struct EdbMaterial {
    /// Name.
    pub name: String,
    /// Property id and value, in the order set.
    pub properties: Vec<(u32, f64)>,
}

/// A layer of the stack (types: 0 signal, 1 dielectric, 8 assembly/outline).
#[derive(Clone, Debug, PartialEq)]
pub struct EdbLayer {
    /// Name.
    pub name: String,
    /// Layer type.
    pub layer_type: u32,
    /// Thickness expression (stack layers only).
    pub thickness: Option<String>,
    /// Elevation expression (stack layers only).
    pub elevation: Option<String>,
    /// Material.
    pub material: Option<String>,
    /// Fill material (signal layers of a two-or-more signal stack).
    pub fill_material: Option<String>,
    /// Colour.
    pub color: Option<(u8, u8, u8)>,
    /// Top/bottom association (2 = bottom associated).
    pub top_bottom_association: Option<u32>,
    /// Transparency.
    pub transparency: u32,
}

/// One pad of a pad-stack definition.
#[derive(Clone, Debug, PartialEq)]
pub struct EdbPad {
    /// Layer name.
    pub layer: String,
    /// Pad type (0 regular).
    pub pad_type: u32,
    /// Geometry (1 circle, 2 square, 3 rectangle, 4 oval, 6 n-sided polygon).
    pub geometry: u32,
    /// Geometry parameters.
    pub params: Vec<EdbValue>,
    /// Offset x.
    pub offset_x: EdbValue,
    /// Offset y.
    pub offset_y: EdbValue,
    /// Rotation.
    pub rotation: EdbValue,
}

/// A pad-stack definition.
#[derive(Clone, Debug, PartialEq)]
pub struct EdbPadstackDef {
    /// Name `PADSTACK-<start>-<end>-<k>`.
    pub name: String,
    /// Material.
    pub material: String,
    /// Plating percentage.
    pub plating: EdbValue,
    /// Hole geometry.
    pub hole_geometry: u32,
    /// Hole parameters.
    pub hole_params: Vec<EdbValue>,
    /// Hole offset x.
    pub hole_offset_x: EdbValue,
    /// Hole offset y.
    pub hole_offset_y: EdbValue,
    /// Hole rotation.
    pub hole_rotation: EdbValue,
    /// Hole range (3 upper pad to lower pad).
    pub hole_range: u32,
    /// Layers of the definition.
    pub layers: Vec<String>,
    /// Pads in layer order.
    pub pads: Vec<EdbPad>,
}

/// A placed pad stack: a via or a component pin.
#[derive(Clone, Debug, PartialEq)]
pub struct EdbPadstackInstance {
    /// Name.
    pub name: String,
    /// Net name (empty for none).
    pub net: String,
    /// Definition name.
    pub def: String,
    /// Position.
    pub position: EdbPoint,
    /// Rotation (radians).
    pub rotation: EdbValue,
    /// Layout layer to definition layer.
    pub layer_map: Vec<(String, String)>,
    /// First and last mapped layout layer.
    pub layer_range: Option<(String, String)>,
    /// Marked as a layout pin.
    pub is_layout_pin: bool,
}

/// A drawn primitive.
#[derive(Clone, Debug, PartialEq)]
pub enum EdbPrimitive {
    /// A path with round end caps and corners.
    Path {
        /// Layer name.
        layer: String,
        /// Net name (empty for none).
        net: String,
        /// Width expression.
        width: EdbValue,
        /// Centre line.
        data: EdbPolygon,
    },
    /// A filled polygon.
    Polygon {
        /// Layer name.
        layer: String,
        /// Net name (empty for none).
        net: String,
        /// Shape.
        data: EdbPolygon,
    },
}

/// RLC values of a two-pin component: value and enabled flag for R, L and C.
#[derive(Clone, Debug, PartialEq)]
pub struct EdbRlc {
    /// Pin pair.
    pub pins: (String, String),
    /// Resistance.
    pub r: (EdbValue, bool),
    /// Inductance.
    pub l: (EdbValue, bool),
    /// Capacitance.
    pub c: (EdbValue, bool),
    /// Parallel.
    pub parallel: bool,
}

/// A component (types: 0 other, 1 resistor, 2 inductor, 3 capacitor, 4 IC).
#[derive(Clone, Debug, PartialEq)]
pub struct EdbComponent {
    /// Name.
    pub name: String,
    /// Component definition.
    pub def: String,
    /// Type.
    pub component_type: u32,
    /// Placement layer name; `None` when the stack has no layer of that name.
    pub placement_layer: Option<String>,
    /// Member pin names in order.
    pub members: Vec<String>,
    /// Two-pin model.
    pub rlc: Option<EdbRlc>,
}

/// The cell's simulation extent: a polygon (type 3) with a zero dielectric extent.
#[derive(Clone, Debug, PartialEq)]
pub struct EdbExtent {
    /// Extent type.
    pub extent_type: u32,
    /// Index into [`EdbDatabase::primitives`] of the base polygon; `None` when the
    /// outline polygon could not be created (no `outline` layer in the stack).
    pub base_polygon: Option<usize>,
    /// Dielectric extent size and whether it is a multiple.
    pub dielectric_extent: (f64, bool),
}

/// The database content produced by an export.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct EdbDatabase {
    /// Database directory.
    pub path: String,
    /// Circuit cell name (output file name without extension).
    pub cell_name: String,
    /// Materials in creation order.
    pub materials: Vec<EdbMaterial>,
    /// Layers in insertion order (bottom first).
    pub layers: Vec<EdbLayer>,
    /// Layer collection mode (0 laminate).
    pub layer_mode: u32,
    /// Pad-stack definitions.
    pub padstack_defs: Vec<EdbPadstackDef>,
    /// Nets with the power/ground flag.
    pub nets: Vec<(String, bool)>,
    /// Primitives in creation order.
    pub primitives: Vec<EdbPrimitive>,
    /// Pad-stack instances in creation order.
    pub padstack_instances: Vec<EdbPadstackInstance>,
    /// Component definitions with their pin names.
    pub component_defs: Vec<(String, Vec<String>)>,
    /// Components.
    pub components: Vec<EdbComponent>,
    /// Package definitions with their height.
    pub package_defs: Vec<(String, EdbValue)>,
    /// Simulation extent.
    pub extent: Option<EdbExtent>,
}

impl EdbDatabase {
    fn signal_layers_top_first(&self) -> Vec<String> {
        self.layers
            .iter()
            .rev()
            .filter(|l| l.layer_type == 0)
            .map(|l| l.name.clone())
            .collect()
    }

    fn net_name(&self, name: Option<&str>) -> String {
        match name {
            Some(n) if self.nets.iter().any(|(k, _)| k == n) => n.to_string(),
            _ => String::new(),
        }
    }

    /// Creates a path or polygon on its layer; nothing is created (and `None`
    /// returned) when the stack has no layer of that name.
    fn create_primitive(&mut self, p: EdbPrimitive) -> Option<usize> {
        let layer = match &p {
            EdbPrimitive::Path { layer, .. } | EdbPrimitive::Polygon { layer, .. } => layer,
        };
        if !self.layers.iter().any(|l| &l.name == layer) {
            return None;
        }
        self.primitives.push(p);
        Some(self.primitives.len() - 1)
    }

    fn create_material(&mut self, name: &str) -> Option<usize> {
        if self.materials.iter().any(|m| m.name == name) {
            return None;
        }
        self.materials.push(EdbMaterial {
            name: name.to_string(),
            properties: Vec::new(),
        });
        Some(self.materials.len() - 1)
    }
}

// ---------------------------------------------------------------------------
// Board reading
// ---------------------------------------------------------------------------

fn validate(e: &Element) -> R<()> {
    for (name, value) in &e.attrs {
        if let Some((_, _, allowed)) = ENUMERATED_ATTRIBUTES
            .iter()
            .find(|(el, at, _)| *el == e.name && at == name)
            && !allowed.contains(&value.as_str())
        {
            return fail(format!(
                "instance validation error: '{value}' is not a valid value for {}.{name}",
                e.name
            ));
        }
    }
    for c in e.elements() {
        if KNOWN_ELEMENTS.contains(&c.name.as_str()) {
            validate(c)?;
        }
    }
    Ok(())
}

fn attr<'a>(e: &'a Element, name: &str) -> Option<&'a str> {
    e.attr(name)
}

fn num(e: &Element, name: &str) -> R<f64> {
    match attr(e, name) {
        Some(v) => parse_double(v)
            .ok_or_else(|| Failure(format!("input string '{v}' was not in a correct format"))),
        None => fail(format!("value cannot be null: {}.{name}", e.name)),
    }
}

fn num_or(e: &Element, name: &str, default: &str) -> R<f64> {
    let v = attr(e, name).unwrap_or(default);
    parse_double(v)
        .ok_or_else(|| Failure(format!("input string '{v}' was not in a correct format")))
}

fn int(e: &Element, name: &str) -> R<i32> {
    match attr(e, name) {
        Some(v) => parse_int(v)
            .ok_or_else(|| Failure(format!("input string '{v}' was not in a correct format"))),
        None => fail(format!("value cannot be null: {}.{name}", e.name)),
    }
}

fn length(text: &str) -> R<f64> {
    parse_length_mm(text).ok_or_else(|| Failure(format!("unable to parse length '{text}'")))
}

/// The rotation in radians from an orientation text (`[S][M]R<deg>`); 0 when it
/// has no `R` part.
pub fn parse_rotation(rot: &str) -> R<f64> {
    // First match of S?M?R([-+]?[0-9]*\.?[0-9]*).
    if let Some(i) = rot.find('R') {
        let digits: String = {
            let rest = &rot[i + 1..];
            let mut end = 0;
            let b = rest.as_bytes();
            if end < b.len() && (b[end] == b'-' || b[end] == b'+') {
                end += 1;
            }
            while end < b.len() && b[end].is_ascii_digit() {
                end += 1;
            }
            if end < b.len() && b[end] == b'.' {
                end += 1;
            }
            while end < b.len() && b[end].is_ascii_digit() {
                end += 1;
            }
            rest[..end].to_string()
        };
        let v = parse_double(&digits).ok_or_else(|| {
            Failure(format!(
                "input string '{digits}' was not in a correct format"
            ))
        })?;
        return Ok(v * std::f64::consts::PI / 180.0);
    }
    Ok(0.0)
}

/// A wire as the converter reads it (millimetres).
#[derive(Clone, Debug, PartialEq)]
pub struct Wire {
    /// Start x.
    pub x1: f64,
    /// Start y.
    pub y1: f64,
    /// End x.
    pub x2: f64,
    /// End y.
    pub y2: f64,
    /// Width.
    pub width: f64,
    /// Layer number.
    pub layer: i32,
    /// Arc sweep in degrees (0 straight).
    pub curve: f64,
}

impl Wire {
    fn read(e: &Element) -> R<Self> {
        Ok(Self {
            x1: num(e, "x1")?,
            y1: num(e, "y1")?,
            x2: num(e, "x2")?,
            y2: num(e, "y2")?,
            width: num(e, "width")?,
            curve: parse_double(attr(e, "curve").unwrap_or("0")).unwrap_or(0.0),
            layer: int(e, "layer")?,
        })
    }

    fn flip(&mut self) {
        std::mem::swap(&mut self.x1, &mut self.x2);
        std::mem::swap(&mut self.y1, &mut self.y2);
        self.curve = 0.0 - self.curve;
    }
}

const EPS: f64 = 1e-8;

fn close_pt(x1: f64, y1: f64, x2: f64, y2: f64) -> bool {
    ((x1 - x2).powi(2) + (y1 - y2).powi(2)).sqrt() < EPS
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < EPS
}

/// Chains outline wires (see the module notes): fewer than three wires give an
/// empty chain; the chain may stay open; wires that never attach are dropped.
pub fn outline_cycle(mut raw: Vec<Wire>) -> Vec<Wire> {
    let mut chain: Vec<Wire> = Vec::new();
    if raw.len() <= 2 {
        return chain;
    }
    loop {
        let mut stuck = true;
        let mut i = 0;
        while i < raw.len() {
            let w = raw[i].clone();
            // Tail test.
            let tail = chain.last().map(|a| {
                if close_pt(a.x2, a.y2, w.x1, w.y1) {
                    1
                } else if close_pt(a.x2, a.y2, w.x2, w.y2) {
                    2
                } else {
                    0
                }
            });
            if chain.is_empty() || tail.unwrap_or(0) != 0 {
                let mut w = raw.remove(i);
                if tail == Some(2) {
                    w.flip();
                }
                chain.push(w);
                stuck = false;
                break;
            }
            let head = chain.first().map(|a| {
                if close_pt(a.x1, a.y1, w.x1, w.y1) {
                    2
                } else if close_pt(a.x1, a.y1, w.x2, w.y2) {
                    1
                } else {
                    0
                }
            });
            if let Some(t) = head.filter(|&t| t != 0) {
                let mut w = raw.remove(i);
                if t == 2 {
                    w.flip();
                }
                chain.insert(0, w);
                stuck = false;
                break;
            }
            i += 1;
        }
        if raw.is_empty() || stuck {
            break;
        }
    }
    chain
}

/// Centre and radius of an arc wire from its chord and sweep.
pub fn arc_center(x1: f64, y1: f64, x2: f64, y2: f64, curve: f64) -> (f64, f64, f64) {
    let d = ((x2 - x1).powf(2.0) + (y2 - y1).powf(2.0)).sqrt();
    let mx = (x2 + x1) / 2.0;
    let my = (y2 + y1) / 2.0;
    let mut nx = (y1 - y2) / d;
    let mut ny = (x2 - x1) / d;
    let mut h = curve * (std::f64::consts::PI / 180.0) / 2.0;
    if h < 0.0 {
        h = 0.0 - h;
        nx = 0.0 - nx;
        ny = 0.0 - ny;
    }
    let r = d / 2.0 / h.sin();
    let mut s = (r.powf(2.0) - (d / 2.0).powf(2.0)).sqrt();
    if h > std::f64::consts::PI / 2.0 {
        s = 0.0 - s;
    }
    (mx + s * nx, my + s * ny, r)
}

/// The shape of a pad, SMD or via.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PadShape {
    /// Square (rectangle for SMDs).
    Square,
    /// Round.
    Round,
    /// Octagon.
    Octagon,
    /// Slot.
    Slot,
    /// Long (rounded SMD).
    Long,
    /// Offset.
    Offset,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Location {
    Top,
    Inner,
    Bottom,
}

#[derive(Clone, Debug, PartialEq)]
struct DesignRules {
    layer_setup: Option<String>,
    mt_copper: Vec<String>,
    mt_isolate: Vec<String>,
    rv: [f64; 5],
    rl_min: [f64; 5],
    rl_max: [f64; 5],
    elongation_long: f64,
    elongation_offset: f64,
    stackup: Vec<StackLayer>,
    materials: Vec<StackMaterial>,
}

// Indices into the ring arrays.
const VIA_INNER: usize = 0;
const VIA_OUTER: usize = 1;
const PAD_TOP: usize = 2;
const PAD_INNER: usize = 3;
const PAD_BOTTOM: usize = 4;

#[derive(Clone, Debug, PartialEq)]
struct StackMaterial {
    name: String,
    conductivity: f64,
    permittivity: f64,
    loss_tangent: f64,
}

#[derive(Clone, Debug, PartialEq)]
struct StackLayer {
    number: i32,
    name: String,
    signal: bool,
    thickness: f64,
    material: usize,
}

fn material_name(raw: &str) -> String {
    raw.chars()
        .map(|c| {
            if c == '.' || c == ',' || c == '+' || c.is_whitespace() {
                '_'
            } else {
                c
            }
        })
        .collect()
}

impl DesignRules {
    fn read(board: &Element) -> R<Self> {
        let mut r = Self {
            layer_setup: None,
            mt_copper: Vec::new(),
            mt_isolate: Vec::new(),
            rv: [0.0; 5],
            rl_min: [0.0; 5],
            rl_max: [0.0; 5],
            elongation_long: 0.0,
            elongation_offset: 0.0,
            stackup: Vec::new(),
            materials: Vec::new(),
        };
        let mut have_copper = false;
        let mut have_isolate = false;
        let dr = board.child("designrules");
        let params: Vec<&Element> = dr
            .map(|d| d.children_named("param").collect())
            .unwrap_or_default();
        let plain = |v: &str| {
            parse_double(v)
                .ok_or_else(|| Failure(format!("input string '{v}' was not in a correct format")))
        };
        for p in params {
            let name = attr(p, "name").unwrap_or("");
            let value = attr(p, "value");
            let need =
                || value.ok_or_else(|| Failure(format!("value cannot be null: param {name}")));
            let ring = |n: &str| -> Option<usize> {
                Some(match n {
                    "ViaInner" => VIA_INNER,
                    "ViaOuter" => VIA_OUTER,
                    "PadTop" => PAD_TOP,
                    "PadInner" => PAD_INNER,
                    "PadBottom" => PAD_BOTTOM,
                    _ => return None,
                })
            };
            match name {
                "layerSetup" => r.layer_setup = value.map(str::to_string),
                "mtCopper" => {
                    r.mt_copper = need()?.split(' ').map(str::to_string).collect();
                    have_copper = true;
                }
                "mtIsolate" => {
                    r.mt_isolate = need()?.split(' ').map(str::to_string).collect();
                    have_isolate = true;
                }
                "psElongationLong" => {
                    r.elongation_long = value.and_then(parse_double).unwrap_or(100.0)
                }
                "psElongationOffset" => {
                    r.elongation_offset = value.and_then(parse_double).unwrap_or(100.0)
                }
                _ => {
                    if let Some(k) = name.strip_prefix("rv").and_then(ring) {
                        r.rv[k] = plain(need()?)?;
                    } else if let Some(k) = name.strip_prefix("rlMin").and_then(ring) {
                        r.rl_min[k] = length(need()?)?;
                    } else if let Some(k) = name.strip_prefix("rlMax").and_then(ring) {
                        r.rl_max[k] = length(need()?)?;
                    }
                }
            }
        }
        if !have_copper {
            r.mt_copper.clear();
        }
        if !have_isolate {
            r.mt_isolate.clear();
        }
        // Layer stack-up.
        if let Some(ls) = dr.and_then(|d| d.child("layerstackup")) {
            for def in ls.children_named("layerdef") {
                let ty = attr(def, "type")
                    .ok_or_else(|| Failure("value cannot be null: layerdef.type".into()))?
                    .to_lowercase();
                if ty != "signal" && ty != "core" && ty != "prepreg" {
                    continue;
                }
                let signal = ty == "signal";
                let number = int(def, "layer")?;
                let name = attr(def, "name").unwrap_or("").to_string();
                let empty = Element::new("material");
                let m = def.child("material").unwrap_or(&empty);
                let thickness =
                    length(attr(m, "thickness").ok_or_else(|| {
                        Failure("value cannot be null: material.thickness".into())
                    })?)?;
                let (mut conductivity, mut permittivity, mut loss) = (0.0, 0.0, 0.0);
                if signal {
                    conductivity = 58_000_000.0;
                    if let Some(v) = attr(m, "conductivity").and_then(parse_double) {
                        conductivity = v;
                    }
                } else {
                    if let Some(v) = attr(m, "dielectric_constant_1g").and_then(parse_double) {
                        permittivity = v;
                    }
                    if let Some(v) = attr(m, "dissipation_factor_1g").and_then(parse_double) {
                        loss = v;
                    }
                }
                let raw = format!(
                    "{}-{}-{}-{}-{}",
                    attr(m, "name").unwrap_or(""),
                    attr(m, "type").unwrap_or(""),
                    format_double(conductivity),
                    format_double(permittivity),
                    format_double(loss)
                );
                let mat = StackMaterial {
                    name: material_name(&raw),
                    conductivity,
                    permittivity,
                    loss_tangent: loss,
                };
                // A material of the same name reuses the first object, but each
                // layer still appends an entry.
                let idx = match r.materials.iter().position(|x| x.name == mat.name) {
                    Some(first) => {
                        let again = r.materials[first].clone();
                        r.materials.push(again);
                        first
                    }
                    None => {
                        r.materials.push(mat);
                        r.materials.len() - 1
                    }
                };
                r.stackup.push(StackLayer {
                    number,
                    name,
                    signal,
                    thickness,
                    material: idx,
                });
            }
        }
        Ok(r)
    }

    fn ring(&self, k: usize, drill: f64) -> f64 {
        drill + 2.0 * (drill * self.rv[k]).max(self.rl_min[k]).min(self.rl_max[k])
    }
}

/// Pad-stack data of a pad, SMD, via or flipped single-layer stack.
#[derive(Clone, Debug, PartialEq)]
pub struct PadStack {
    start: i32,
    end: i32,
    drill: f64,
    slot_length: f64,
    size_x: f64,
    size_y: f64,
    rotation: f64,
    roundness: f64,
    stop: bool,
    shape: PadShape,
    kind: StackKind,
    /// A via's drill as written: it is read only when the export first needs the
    /// stack (so a bad drill fails during the export, not while loading).
    drill_text: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum StackKind {
    Pad,
    Smd { layer: i32 },
    Via,
    Flipped,
}

impl PadStack {
    /// The stack with a via's drill read; other stacks are returned as they are.
    fn resolved(&self) -> R<PadStack> {
        match &self.drill_text {
            None => Ok(self.clone()),
            Some(t) => {
                let d = parse_double(t).ok_or_else(|| {
                    Failure(format!("input string '{t}' was not in a correct format"))
                })?;
                Ok(PadStack {
                    drill: d,
                    slot_length: d,
                    size_x: d,
                    size_y: d,
                    drill_text: None,
                    ..self.clone()
                })
            }
        }
    }

    fn size(&self, rules: &DesignRules, loc: Location) -> (f64, f64) {
        match self.kind {
            StackKind::Pad => {
                let k = match loc {
                    Location::Top => PAD_TOP,
                    Location::Inner => PAD_INNER,
                    Location::Bottom => PAD_BOTTOM,
                };
                let s = rules.ring(k, self.drill);
                (s, s)
            }
            StackKind::Via => {
                let k = if loc == Location::Inner {
                    VIA_INNER
                } else {
                    VIA_OUTER
                };
                let s = rules.ring(k, self.drill);
                (s, s)
            }
            StackKind::Smd { layer } => match loc {
                Location::Top if layer == 1 => (self.size_x, self.size_y),
                Location::Bottom if layer == 16 => (self.size_x, self.size_y),
                _ => (0.0, 0.0),
            },
            StackKind::Flipped => match loc {
                Location::Top if self.start == 1 => (self.size_x, self.size_y),
                Location::Bottom if self.start == 16 => (self.size_x, self.size_y),
                _ => (0.0, 0.0),
            },
        }
    }

    fn flip(&self) -> PadStack {
        match self.kind {
            StackKind::Via | StackKind::Flipped => self.clone(),
            _ => PadStack {
                start: if self.start != 1 { 1 } else { 16 },
                end: if self.end == 16 { 1 } else { 16 },
                kind: StackKind::Flipped,
                ..self.clone()
            },
        }
    }

    fn equals(&self, o: &PadStack) -> bool {
        self.start == o.start
            && self.end == o.end
            && close(self.drill, o.drill)
            && close(self.size_x, o.size_x)
            && close(self.size_y, o.size_y)
            && self.shape == o.shape
            && close(self.roundness, o.roundness)
            && close(self.rotation, o.rotation)
            && self.stop == o.stop
    }

    fn hash(&self) -> i32 {
        fn dh(v: f64) -> i32 {
            // The runtime's hash of a double: zero hashes to 0, otherwise the
            // two 32-bit halves of the bit pattern xor-ed.
            if v == 0.0 {
                return 0;
            }
            let b = v.to_bits();
            (b as i32) ^ ((b >> 32) as i32)
        }
        let mut h: i32 = self.start;
        h = h.wrapping_mul(397) ^ self.end;
        h = h.wrapping_mul(397) ^ dh(self.drill);
        h = h.wrapping_mul(397) ^ dh(self.size_x);
        h = h.wrapping_mul(397) ^ dh(self.size_y);
        h = h.wrapping_mul(397) ^ (self.shape as i32);
        h = h.wrapping_mul(397) ^ dh(self.rotation);
        h = h.wrapping_mul(397) ^ dh(self.roundness);
        h.wrapping_mul(397) ^ i32::from(self.stop)
    }
}

fn pad_shape(v: &str) -> PadShape {
    match v {
        "square" => PadShape::Square,
        "octagon" => PadShape::Octagon,
        "long" => PadShape::Long,
        "offset" => PadShape::Offset,
        "slot" => PadShape::Slot,
        _ => PadShape::Round,
    }
}

fn read_pad(e: &Element) -> R<PadStack> {
    let drill = num(e, "drill")?;
    Ok(PadStack {
        start: 1,
        end: 16,
        drill,
        slot_length: num_or(e, "slotLength", "0")?,
        size_x: drill,
        size_y: drill,
        rotation: parse_rotation(attr(e, "rot").unwrap_or("R0"))?,
        roundness: 0.0,
        stop: attr(e, "stop").unwrap_or("yes") == "yes",
        shape: pad_shape(attr(e, "shape").unwrap_or("round")),
        kind: StackKind::Pad,
        drill_text: None,
    })
}

fn read_smd(e: &Element) -> R<PadStack> {
    let rotation = parse_rotation(attr(e, "rot").unwrap_or("R0"))?;
    let roundness = num_or(e, "roundness", "0")?;
    let size_x = num(e, "dx")?;
    let size_y = num(e, "dy")?;
    let layer = int(e, "layer")?;
    Ok(PadStack {
        start: layer,
        end: layer,
        drill: 0.0,
        slot_length: 0.0,
        size_x,
        size_y,
        rotation,
        roundness,
        stop: attr(e, "stop").unwrap_or("yes") == "yes",
        shape: if roundness > 0.0 {
            PadShape::Long
        } else {
            PadShape::Square
        },
        kind: StackKind::Smd { layer },
        drill_text: None,
    })
}

/// Reads a via. `pos` replaces the via's own position (a via stitch writes each
/// stitch position into its template via, missing values included).
fn read_via(e: &Element, pos: Option<&Element>) -> R<(PadStack, f64, f64)> {
    let (px, py) = match pos {
        Some(p) => (attr(p, "x"), attr(p, "y")),
        None => (attr(e, "x"), attr(e, "y")),
    };
    let coord = |v: Option<&str>, name: &str| -> R<f64> {
        let v = v.ok_or_else(|| Failure(format!("value cannot be null: via.{name}")))?;
        parse_double(v)
            .ok_or_else(|| Failure(format!("input string '{v}' was not in a correct format")))
    };
    let xv = coord(px, "x")?;
    let yv = coord(py, "y")?;
    let ext =
        attr(e, "extent").ok_or_else(|| Failure("value cannot be null: via.extent".into()))?;
    let parts: Vec<&str> = ext.split('-').collect();
    let p = |s: &str| {
        parse_int(s)
            .ok_or_else(|| Failure(format!("input string '{s}' was not in a correct format")))
    };
    let start = p(parts[0])?;
    let end = p(parts[parts.len() - 1])?;
    let drill_text = attr(e, "drill")
        .ok_or_else(|| Failure("value cannot be null: via.drill".into()))?
        .to_string();
    let shape = match attr(e, "shape").unwrap_or("round") {
        "square" => PadShape::Square,
        "octagon" => PadShape::Octagon,
        _ => PadShape::Round,
    };
    Ok((
        PadStack {
            start,
            end,
            drill: 0.0,
            slot_length: 0.0,
            size_x: 0.0,
            size_y: 0.0,
            rotation: 0.0,
            roundness: 0.0,
            stop: attr(e, "alwaysstop").unwrap_or("no") == "yes",
            shape,
            kind: StackKind::Via,
            drill_text: Some(drill_text),
        },
        xv,
        yv,
    ))
}

/// The via of a via stitch: the via of its last template, or `None` when the
/// stitch has no template. A template without a via element still holds an
/// empty via (`Some(None)`), which fails to load for want of an extent.
fn stitch_template(stitch: &Element) -> Option<Option<&Element>> {
    stitch
        .children_named("template")
        .last()
        .map(|t| t.child("via"))
}

#[derive(Clone, Debug)]
struct PadInstance {
    name: String,
    x: f64,
    y: f64,
    stack: PadStack,
}

#[derive(Clone, Debug)]
struct Package<'a> {
    name: String,
    pads: Vec<PadInstance>,
    wires: Vec<Wire>,
    source: &'a Element,
}

#[derive(Clone, Debug)]
struct Elem<'a> {
    name: String,
    value: String,
    x: f64,
    y: f64,
    rotation: f64,
    mirror: bool,
    package: usize,
    _source: &'a Element,
}

impl Elem<'_> {
    fn transform(&self, x: f64, y: f64) -> (f64, f64) {
        let m = if self.mirror { -1.0 } else { 1.0 };
        let rx = self.x + m * (x * self.rotation.cos() - y * self.rotation.sin());
        let ry = self.y + y * self.rotation.cos() + x * self.rotation.sin();
        (rx, ry)
    }
}

#[derive(Clone, Debug)]
struct CopperLayer {
    number: i32,
    name: String,
    thickness: f64,
    dielectric_above: f64,
    color: (u8, u8, u8),
}

#[derive(Clone, Debug)]
struct Via {
    x: f64,
    y: f64,
    stack: PadStack,
    signal: String,
}

/// A board loaded for export.
#[derive(Debug)]
pub struct EdbBoard<'a> {
    board: &'a Element,
    rules: DesignRules,
    layers: Vec<CopperLayer>,
    signals: Vec<(&'a Element, String, bool)>,
    packages: Vec<Package<'a>>,
    package_index: Vec<((String, String), usize)>,
    elements: Vec<Elem<'a>>,
    vias: Vec<Via>,
    contacts: HashMap<(String, String), String>,
}

/// The palette and layer colour settings (`eaglerc` keys).
#[derive(Clone, Debug)]
pub struct RcSettings {
    options: HashMap<String, String>,
}

impl Default for RcSettings {
    fn default() -> Self {
        Self {
            options: RC_DEFAULTS
                .iter()
                .map(|(k, v)| ((*k).to_string(), (*v).to_string()))
                .collect(),
        }
    }
}

impl RcSettings {
    /// Defaults overridden line by line by an rc file's text (`key = value`, `#`
    /// comments, quotes removed, a key without `=` set to empty).
    pub fn with_overrides(text: &str) -> Self {
        let mut s = Self::default();
        for line in text.lines() {
            let t = line.trim();
            if t.starts_with('#') {
                continue;
            }
            let parts: Vec<&str> = t.splitn(2, '=').filter(|p| !p.is_empty()).collect();
            match parts.len() {
                0 => {}
                1 => {
                    s.options.insert(parts[0].trim().to_string(), String::new());
                }
                _ => {
                    s.options.insert(
                        parts[0].trim().to_string(),
                        parts[1].trim().replace('"', ""),
                    );
                }
            }
        }
        s
    }

    fn get(&self, key: &str) -> Option<&str> {
        self.options.get(key).map(String::as_str)
    }

    fn colors(&self) -> HashMap<String, (u8, u8, u8)> {
        let mut out = HashMap::new();
        for i in 0..255 {
            let text = match self.get(&format!("Palette.0.{i}")) {
                Some(t) if !t.is_empty() => t.to_string(),
                _ => "0x00FF0000".to_string(),
            };
            let hex = text.replace("0x", "").to_lowercase();
            // An entry that does not read is skipped.
            if let Some(v) = parse_hex_u32(&hex) {
                out.insert(
                    i.to_string(),
                    (
                        ((v >> 16) & 0xff) as u8,
                        ((v >> 8) & 0xff) as u8,
                        (v & 0xff) as u8,
                    ),
                );
            }
        }
        out
    }
}

/// Reads a hexadecimal number the way the palette reader does: an optional `+`,
/// an optional `0x`/`0X`, then at least one hex digit and nothing else; the
/// value must fit 32 bits. A `-` sign is refused.
fn parse_hex_u32(s: &str) -> Option<u32> {
    let b = s.as_bytes();
    let mut i = 0;
    match b.first()? {
        b'-' => return None,
        b'+' => i += 1,
        _ => {}
    }
    if i + 1 < b.len() && b[i] == b'0' && (b[i + 1] == b'x' || b[i + 1] == b'X') {
        i += 2;
    }
    if i == b.len() {
        return None;
    }
    let mut v: u32 = 0;
    for &c in &b[i..] {
        let d = (c as char).to_digit(16)?;
        v = v.checked_mul(16)?.checked_add(d)?;
    }
    Some(v)
}

/// First code points of the decimal-digit runs (ten digits each) a regular
/// expression's `\d` matches. Matching works on UTF-16 units, so only digits of
/// the basic multilingual plane count.
const DECIMAL_DIGIT_ZEROS: [u32; 37] = [
    0x30, 0x660, 0x6F0, 0x7C0, 0x966, 0x9E6, 0xA66, 0xAE6, 0xB66, 0xBE6, 0xC66, 0xCE6, 0xD66,
    0xDE6, 0xE50, 0xED0, 0xF20, 0x1040, 0x1090, 0x17E0, 0x1810, 0x1946, 0x19D0, 0x1A80, 0x1A90,
    0x1B50, 0x1BB0, 0x1C40, 0x1C50, 0xA620, 0xA8D0, 0xA900, 0xA9D0, 0xA9F0, 0xAA50, 0xABF0, 0xFF10,
];

fn is_decimal_digit(c: char) -> bool {
    let c = c as u32;
    DECIMAL_DIGIT_ZEROS
        .iter()
        .any(|&z| (z..z + 10).contains(&c))
}

/// Number of decimal digits starting at `from`.
fn digit_run(s: &[char], from: usize) -> usize {
    s.iter()
        .skip(from)
        .take_while(|&&c| is_decimal_digit(c))
        .count()
}

/// `^…$` for a name: the end is the end of the text or a single final line feed.
fn matches_to_end(s: &[char], at: usize) -> bool {
    at == s.len() || (at + 1 == s.len() && s[at] == '\n')
}

/// Whether a signal name marks a power or ground net: it contains `GND`, `VCC`,
/// `VDD` or `VSS`, or starts with a voltage such as `3V`, `3.3V`, `3V3`, `+5V`,
/// `-12V`, `+V` or `V+` (letters in any case).
fn is_power_net(name: &str) -> bool {
    let s: Vec<char> = name.chars().collect();
    let lower: Vec<char> = s.iter().map(|c| c.to_ascii_lowercase()).collect();
    let has = |k: &str| {
        let k: Vec<char> = k.chars().collect();
        lower.windows(k.len()).any(|w| w == k.as_slice())
    };
    if has("gnd") || has("vcc") || has("vdd") || has("vss") {
        return true;
    }
    let v = |i: usize| lower.get(i) == Some(&'v');
    // ^\d+\.\d+v | ^\d+v\d+ | ^\d+v
    let d = digit_run(&s, 0);
    if d > 0 {
        if v(d) {
            return true;
        }
        if s.get(d) == Some(&'.') {
            let f = digit_run(&s, d + 1);
            if f > 0 && v(d + 1 + f) {
                return true;
            }
        }
    }
    // ^[+-]\d+v\d+ | ^[+-]\d+v | ^[+-]v
    if matches!(s.first(), Some('+') | Some('-')) && v(1 + digit_run(&s, 1)) {
        return true;
    }
    // ^v[+-]
    v(0) && matches!(s.get(1), Some('+') | Some('-'))
}

/// Component type from an element name: 4 IC (`U1`, `IC2`), 1 resistor (`R1`),
/// 3 capacitor (`C1`), 2 inductor (`L1`), 0 other; letters in either case.
fn component_type(name: &str) -> u32 {
    let s: Vec<char> = name.chars().collect();
    let prefixed = |prefix: &[&[char]]| -> bool {
        if s.len() < prefix.len() {
            return false;
        }
        if !prefix.iter().zip(&s).all(|(set, c)| set.contains(c)) {
            return false;
        }
        let d = digit_run(&s, prefix.len());
        d > 0 && matches_to_end(&s, prefix.len() + d)
    };
    if prefixed(&[&['U', 'u']]) || prefixed(&[&['I', 'i'], &['C', 'c']]) {
        return 4;
    }
    if prefixed(&[&['R', 'r']]) {
        return 1;
    }
    if prefixed(&[&['C', 'c']]) {
        return 3;
    }
    if prefixed(&[&['L', 'l']]) {
        return 2;
    }
    0
}

fn items<'a>(e: Option<&'a Element>, container: &str, item: &'a str) -> Vec<&'a Element> {
    match e.and_then(|e| e.child(container)) {
        Some(c) => c.children_named(item).collect(),
        None => Vec::new(),
    }
}

impl<'a> EdbBoard<'a> {
    /// Reads a parsed board file (the root `eagle` element).
    pub fn read(eagle: &'a Element, rc: &RcSettings) -> R<Self> {
        validate(eagle)?;
        let drawing = eagle.child("drawing");
        let board = drawing
            .and_then(|d| d.child("board"))
            .ok_or_else(|| Failure("value cannot be null: the drawing holds no board".into()))?;
        let rules = DesignRules::read(board)?;
        let mut b = Self {
            board,
            rules,
            layers: Vec::new(),
            signals: Vec::new(),
            packages: Vec::new(),
            package_index: Vec::new(),
            elements: Vec::new(),
            vias: Vec::new(),
            contacts: HashMap::new(),
        };
        // Packages, indexed by (library, package); later ones replace earlier.
        for lib in items(Some(board), "libraries", "library") {
            let lname = attr(lib, "name").unwrap_or("").to_string();
            for pkg in items(Some(lib), "packages", "package") {
                let mut pads = Vec::new();
                for it in pkg.elements() {
                    match it.name.as_str() {
                        "pad" => pads.push(PadInstance {
                            name: attr(it, "name").unwrap_or("").to_string(),
                            x: num(it, "x")?,
                            y: num(it, "y")?,
                            stack: read_pad(it)?,
                        }),
                        "smd" => pads.push(PadInstance {
                            name: attr(it, "name").unwrap_or("").to_string(),
                            x: num(it, "x")?,
                            y: num(it, "y")?,
                            stack: read_smd(it)?,
                        }),
                        _ => {}
                    }
                }
                let mut wires = Vec::new();
                for w in pkg.children_named("wire") {
                    if matches!(attr(w, "layer"), Some("1" | "16" | "20")) {
                        wires.push(Wire::read(w)?);
                    }
                }
                let key = (lname.clone(), attr(pkg, "name").unwrap_or("").to_string());
                let p = Package {
                    name: key.1.clone(),
                    pads,
                    wires,
                    source: pkg,
                };
                match b.package_index.iter().position(|(k, _)| *k == key) {
                    Some(i) => {
                        let slot = b.package_index[i].1;
                        b.packages[slot] = p;
                    }
                    None => {
                        b.packages.push(p);
                        b.package_index.push((key, b.packages.len() - 1));
                    }
                }
            }
        }
        let signals = items(Some(board), "signals", "signal");
        for s in &signals {
            for c in s.children_named("contactref") {
                b.contacts.insert(
                    (
                        attr(c, "element").unwrap_or("").to_string(),
                        attr(c, "pad").unwrap_or("").to_string(),
                    ),
                    attr(s, "name").unwrap_or("").to_string(),
                );
            }
        }
        b.read_layers(drawing, rc)?;
        for s in &signals {
            let name = attr(s, "name").unwrap_or("").to_string();
            let power = is_power_net(&name);
            b.signals.push((s, name.clone(), power));
            for it in s.elements() {
                match it.name.as_str() {
                    "via" => {
                        let (stack, x, y) = read_via(it, None)?;
                        b.vias.push(Via {
                            x,
                            y,
                            stack,
                            signal: name.clone(),
                        });
                    }
                    "viastitch" => {
                        let Some(tpl) = stitch_template(it) else {
                            continue;
                        };
                        let empty = Element::new("via");
                        let tpl = tpl.unwrap_or(&empty);
                        for vs in it.children_named("vias") {
                            for pos in vs.children_named("pos") {
                                let (stack, x, y) = read_via(tpl, Some(pos))?;
                                b.vias.push(Via {
                                    x,
                                    y,
                                    stack,
                                    signal: name.clone(),
                                });
                            }
                        }
                    }
                    "contactref" => {
                        b.contacts.insert(
                            (
                                attr(it, "element").unwrap_or("").to_string(),
                                attr(it, "pad").unwrap_or("").to_string(),
                            ),
                            name.clone(),
                        );
                    }
                    "teardrop" => {
                        Teardrop::read(it)?;
                    }
                    _ => {}
                }
            }
        }
        for e in items(Some(board), "elements", "element") {
            let key = (
                attr(e, "library").unwrap_or("").to_string(),
                attr(e, "package").unwrap_or("").to_string(),
            );
            let Some(&(_, idx)) = b.package_index.iter().find(|(k, _)| *k == key) else {
                continue;
            };
            let rot = attr(e, "rot").unwrap_or("R0");
            b.elements.push(Elem {
                name: attr(e, "name").unwrap_or("").to_string(),
                value: attr(e, "value").unwrap_or("").to_string(),
                x: num(e, "x")?,
                y: num(e, "y")?,
                rotation: parse_rotation(rot)?,
                mirror: rot.contains('M'),
                package: idx,
                _source: e,
            });
        }
        Ok(b)
    }

    fn read_layers(&mut self, drawing: Option<&Element>, rc: &RcSettings) -> R<()> {
        let setup = self
            .rules
            .layer_setup
            .clone()
            .ok_or_else(|| Failure("value cannot be null: layerSetup".into()))?;
        let cleaned: String = setup
            .chars()
            .map(|c| if "[]()*+:".contains(c) { ' ' } else { c })
            .collect();
        let mut used: Vec<i32> = Vec::new();
        let mut seen: Vec<&str> = Vec::new();
        for tok in cleaned.split(' ') {
            if seen.contains(&tok) {
                continue;
            }
            seen.push(tok);
            if let Some(n) = parse_int(tok) {
                used.push(n);
            }
        }
        used.sort();
        let copper: Vec<f64> = self
            .rules
            .mt_copper
            .iter()
            .map(|s| length(s))
            .collect::<R<_>>()?;
        let isolate: Vec<f64> = self
            .rules
            .mt_isolate
            .iter()
            .map(|s| length(s))
            .collect::<R<_>>()?;
        let colors = rc.colors();
        let mut layers: Vec<&Element> = items(drawing, "layers", "layer");
        let mut keyed = Vec::new();
        for l in layers.drain(..) {
            keyed.push((int(l, "number")?, l));
        }
        keyed.sort_by_key(|(n, _)| *n);
        let mut below = 0.0;
        for (n, l) in keyed {
            if !used.contains(&n) {
                continue;
            }
            let idx = (n - 1) as usize;
            let mut color_key = attr(l, "color").unwrap_or("").to_string();
            if color_key.is_empty() {
                color_key = rc
                    .get(&format!("Layer.Color.{n}"))
                    .unwrap_or("")
                    .to_string();
            }
            let color = *colors.get(&color_key).ok_or_else(|| {
                Failure(format!(
                    "the given key '{color_key}' was not present in the dictionary"
                ))
            })?;
            let above = if n <= 1 { 0.0 } else { below };
            let iso = if n < 16 {
                *isolate
                    .get(idx)
                    .ok_or_else(|| Failure("index was out of range".into()))?
            } else {
                0.0
            };
            below = iso;
            let thick = *copper
                .get(idx)
                .ok_or_else(|| Failure("index was out of range".into()))?;
            self.layers.push(CopperLayer {
                number: n,
                name: attr(l, "name").unwrap_or("").to_string(),
                thickness: thick,
                dielectric_above: above,
                color,
            });
        }
        Ok(())
    }

    fn layer(&self, n: i32) -> Option<&CopperLayer> {
        self.layers.iter().find(|l| l.number == n)
    }

    fn plain(&self) -> R<&'a Element> {
        self.board
            .child("plain")
            .ok_or_else(|| Failure("object reference not set: board has no plain".into()))
    }

    fn element_wires(&self, e: &Elem<'_>) -> Vec<Wire> {
        self.packages[e.package]
            .wires
            .iter()
            .map(|w| {
                let mut t = w.clone();
                (t.x1, t.y1) = e.transform(w.x1, w.y1);
                (t.x2, t.y2) = e.transform(w.x2, w.y2);
                t
            })
            .collect()
    }

    fn outline(&self) -> R<Vec<Wire>> {
        let raw: Vec<Wire> = self
            .plain()?
            .children_named("wire")
            .filter(|w| attr(w, "layer") == Some("20"))
            .map(Wire::read)
            .collect::<R<_>>()?;
        let c = outline_cycle(raw);
        if !c.is_empty() {
            return Ok(c);
        }
        for e in &self.elements {
            let w: Vec<Wire> = self
                .element_wires(e)
                .into_iter()
                .filter(|w| w.layer == 20)
                .collect();
            let c = outline_cycle(w);
            if !c.is_empty() {
                return Ok(c);
            }
        }
        Ok(Vec::new())
    }

    fn holes(&self) -> R<Vec<(f64, f64, f64)>> {
        let mut out = Vec::new();
        for h in self.plain()?.children_named("hole") {
            out.push((num(h, "x")?, num(h, "y")?, num(h, "drill")?));
        }
        for e in &self.elements {
            for h in self.packages[e.package].source.children_named("hole") {
                let (x, y) = e.transform(num(h, "x")?, num(h, "y")?);
                out.push((x, y, num(h, "drill")?));
            }
        }
        Ok(out)
    }

    fn all_stacks(&self) -> R<Vec<PadStack>> {
        let mut out = Vec::new();
        for (s, _, _) in &self.signals {
            for it in s.elements() {
                if it.name == "via" {
                    out.push(read_via(it, None)?.0);
                }
                if it.name == "viastitch" {
                    let Some(tpl) = stitch_template(it) else {
                        continue;
                    };
                    let empty = Element::new("via");
                    let tpl = tpl.unwrap_or(&empty);
                    for vs in it.children_named("vias") {
                        for pos in vs.children_named("pos") {
                            out.push(read_via(tpl, Some(pos))?.0);
                        }
                    }
                }
            }
        }
        for e in &self.elements {
            for p in &self.packages[e.package].pads {
                out.push(p.stack.clone());
                if p.stack.start == p.stack.end {
                    out.push(p.stack.flip());
                }
            }
        }
        Ok(out)
    }
}

#[derive(Clone, Debug)]
struct Teardrop {
    style: String,
    layer: i32,
    vx: f64,
    vy: f64,
    bl: f64,
    tl: f64,
    bx: f64,
    by: f64,
    tx: f64,
    ty: f64,
}

impl Teardrop {
    fn read(e: &Element) -> R<Self> {
        num(e, "wr")?;
        num(e, "lr")?;
        Ok(Self {
            style: attr(e, "style").unwrap_or("").to_string(),
            layer: int(e, "layer")?,
            vx: num(e, "vx")?,
            vy: num(e, "vy")?,
            bl: num(e, "bl")?,
            tl: num(e, "tl")?,
            bx: num(e, "bx")?,
            by: num(e, "by")?,
            tx: num(e, "tx")?,
            ty: num(e, "ty")?,
        })
    }

    fn polygon(&self) -> Vec<(f64, f64)> {
        let d = ((self.bx - self.tx).powf(2.0) + (self.by - self.ty).powf(2.0)).sqrt();
        let (px, py) = (self.by - self.ty, self.tx - self.bx);
        let kt = self.tl / 2.0 / d;
        let kb = self.bl / 2.0 / d;
        let mut out = vec![(self.tx + px * kt, self.ty + py * kt)];
        let second = (self.tx - px * kt, self.ty - py * kt);
        out.push(second);
        if self.style == "c" {
            let to = (self.bx - px * kb, self.by - py * kb);
            out.extend(shallow_arc_points(second, to));
        }
        out.push((self.bx - px * kb, self.by - py * kb));
        out.push((self.vx, self.vy));
        let base2 = (self.bx + px * kb, self.by + py * kb);
        out.push(base2);
        if self.style == "c" {
            let to = (self.tx + px * kt, self.ty + py * kt);
            out.extend(shallow_arc_points(base2, to));
        }
        out
    }
}

/// Three points of a shallow counter-clockwise arc from `a` to `b` whose centre
/// lies at the chord midpoint plus twice the chord's perpendicular: the points
/// at one quarter, one half and three quarters of the sweep.
fn shallow_arc_points(a: (f64, f64), b: (f64, f64)) -> [(f64, f64); 3] {
    let (px, py) = (a.1 - b.1, b.0 - a.0);
    let c = ((a.0 + b.0) / 2.0 + px * 2.0, (a.1 + b.1) / 2.0 + py * 2.0);
    let mid = |p: (f64, f64), q: (f64, f64)| {
        let r = ((p.0 - c.0).powi(2) + (p.1 - c.1).powi(2)).sqrt();
        let a1 = (p.1 - c.1).atan2(p.0 - c.0);
        let a2 = (q.1 - c.1).atan2(q.0 - c.0);
        let mut sweep = a2 - a1;
        while sweep <= 0.0 {
            sweep += std::f64::consts::TAU;
        }
        let m = a1 + sweep / 2.0;
        (c.0 + r * m.cos(), c.1 + r * m.sin())
    };
    let m = mid(a, b);
    [mid(a, m), m, mid(m, b)]
}

// ---------------------------------------------------------------------------
// Export
// ---------------------------------------------------------------------------

fn line(x1: f64, y1: f64, x2: f64, y2: f64) -> EdbArc {
    EdbArc::Line {
        start: EdbPoint::mm(x1, y1),
        end: EdbPoint::mm(x2, y2),
    }
}

fn wire_arc(w: &Wire) -> EdbArc {
    if w.curve != 0.0 {
        let (cx, cy, _) = arc_center(w.x1, w.y1, w.x2, w.y2, w.curve);
        EdbArc::Arc {
            start: EdbPoint::mm(w.x1, w.y1),
            end: EdbPoint::mm(w.x2, w.y2),
            direction: u32::from(w.curve < 0.0),
            center: EdbPoint::mm(cx, cy),
        }
    } else {
        line(w.x1, w.y1, w.x2, w.y2)
    }
}

/// Runs the export of a loaded board into a fresh database named after
/// `destination`. Returns the database content and whether every step succeeded.
pub fn export(board: &EdbBoard<'_>, destination: &str) -> (EdbDatabase, R<bool>) {
    let cell = Path::new(destination)
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let mut db = EdbDatabase {
        path: destination.to_string(),
        cell_name: cell,
        ..Default::default()
    };
    let result = export_into(board, &mut db);
    (db, result)
}

/// The export steps in order. A failure leaves `db` holding what was created
/// before it.
fn export_into(board: &EdbBoard<'_>, db: &mut EdbDatabase) -> R<bool> {
    let legacy = board.rules.stackup.is_empty();
    // 1. Materials.
    if let Some(i) = db.create_material("air") {
        db.materials[i].properties.push((3, 1.0006));
    }
    if legacy {
        for (name, props) in [
            ("copper", vec![(5, 58_000_000.0)]),
            ("FR4", vec![(3, 4.5), (6, 0.02)]),
            ("prepreg", vec![(3, 4.2), (6, 0.02)]),
        ] {
            if let Some(i) = db.create_material(name) {
                db.materials[i].properties = props;
            }
        }
    } else {
        for m in &board.rules.materials {
            if let Some(i) = db.create_material(&m.name) {
                db.materials[i].properties = vec![
                    (5, m.conductivity),
                    (3, m.permittivity),
                    (6, m.loss_tangent),
                ];
            }
        }
    }
    // 2. Stack-up.
    write_stackup(board, db)?;
    // 3. Pad stacks.
    // A via's drill is read here, when its stack is first hashed.
    let stacks = board.all_stacks()?;
    let mut table: Vec<(PadStack, String, i32)> = Vec::new();
    let mut k = 0;
    for p in stacks {
        let p = p.resolved()?;
        let h = p.hash();
        if table.iter().any(|(q, _, qh)| *qh == h && q.equals(&p)) {
            continue;
        }
        table.push((p.clone(), format!("PADSTACK-{}-{}-{k}", p.start, p.end), h));
        k += 1;
    }
    let signal_layers = db.signal_layers_top_first();
    for (key, name, _) in &table {
        let mut def = EdbPadstackDef {
            name: name.clone(),
            material: "copper".into(),
            plating: EdbValue::Num(20.0),
            hole_geometry: 1,
            hole_params: vec![EdbValue::mm(key.drill)],
            hole_offset_x: EdbValue::Num(0.0),
            hole_offset_y: EdbValue::Num(0.0),
            hole_rotation: EdbValue::Num(0.0),
            hole_range: 3,
            layers: signal_layers.clone(),
            pads: Vec::new(),
        };
        for (i, lname) in signal_layers.iter().enumerate() {
            let loc = if i == 0 {
                Location::Top
            } else if i == signal_layers.len() - 1 {
                Location::Bottom
            } else {
                Location::Inner
            };
            let (sx, sy) = key.size(&board.rules, loc);
            let (mut ox, oy) = (0.0, 0.0);
            let mut params = Vec::new();
            let round_param =
                |sx: f64, sy: f64| EdbValue::mm(sx.min(sy) * (key.roundness / 100.0) / 2.0);
            let geometry = match key.shape {
                PadShape::Square => {
                    params.push(EdbValue::mm(sx));
                    params.push(EdbValue::mm(sy));
                    if (sx - sy).abs() > 1e-8 { 3 } else { 2 }
                }
                PadShape::Round => {
                    params.push(EdbValue::mm(sx));
                    1
                }
                PadShape::Octagon => {
                    params.push(EdbValue::mm(sx));
                    params.push(EdbValue::Num(8.0));
                    6
                }
                PadShape::Offset => {
                    ox = sx / 2.0;
                    def.hole_geometry = 1;
                    def.hole_params = vec![EdbValue::mm(key.drill)];
                    def.hole_offset_x = EdbValue::Expr("0mm".into());
                    def.hole_offset_y = EdbValue::Expr("0mm".into());
                    def.hole_rotation = EdbValue::Num(0.0);
                    if key.start == key.end {
                        params.extend([EdbValue::mm(sx), EdbValue::mm(sy), round_param(sx, sy)]);
                    } else {
                        params.extend([
                            EdbValue::mm(sx * (1.0 + board.rules.elongation_offset / 100.0)),
                            EdbValue::mm(sx),
                            EdbValue::mm(sx),
                        ]);
                    }
                    4
                }
                PadShape::Slot => {
                    def.hole_geometry = 4;
                    def.hole_params = vec![
                        EdbValue::mm(key.slot_length),
                        EdbValue::mm(key.drill),
                        EdbValue::mm(key.drill),
                    ];
                    def.hole_offset_x = EdbValue::Expr("0mm".into());
                    def.hole_offset_y = EdbValue::Expr("0mm".into());
                    def.hole_rotation = EdbValue::Num(0.0);
                    if key.start == key.end {
                        params.extend([EdbValue::mm(sx), EdbValue::mm(sy), round_param(sx, sy)]);
                    } else {
                        params.extend([
                            EdbValue::mm(sx * (1.0 + board.rules.elongation_long / 100.0)),
                            EdbValue::mm(sx),
                            EdbValue::mm(sx),
                        ]);
                    }
                    4
                }
                PadShape::Long => {
                    if key.start == key.end {
                        params.extend([EdbValue::mm(sx), EdbValue::mm(sy), round_param(sx, sy)]);
                    } else {
                        params.extend([
                            EdbValue::mm(sx * (1.0 + board.rules.elongation_long / 100.0)),
                            EdbValue::mm(sx),
                            EdbValue::mm(sx),
                        ]);
                    }
                    4
                }
            };
            if sx.abs() > 1e-8 && sy.abs() > 1e-8 {
                def.pads.push(EdbPad {
                    layer: lname.clone(),
                    pad_type: 0,
                    geometry,
                    params,
                    offset_x: EdbValue::mm(ox),
                    offset_y: EdbValue::mm(oy),
                    rotation: EdbValue::Num(0.0),
                });
            }
        }
        db.padstack_defs.push(def);
    }
    let lookup = |p: &PadStack| -> R<String> {
        let p = &p.resolved()?;
        let h = p.hash();
        table
            .iter()
            .find(|(q, _, qh)| *qh == h && q.equals(p))
            .map(|(_, n, _)| n.clone())
            .ok_or_else(|| Failure("the given key was not present in the dictionary".into()))
    };
    // 4. Nets.
    for (_, name, power) in &board.signals {
        if !db.nets.iter().any(|(n, _)| n == name) {
            db.nets.push((name.clone(), *power));
        }
    }
    // 5. Outline. Holes are read first; an outline polygon goes on the
    // `outline` layer, which only the legacy stack has.
    let mut holes = Vec::new();
    for (x, y, drill) in board.holes()? {
        holes.push(EdbPolygon::Circle {
            x: EdbValue::mm(x),
            y: EdbValue::mm(y),
            radius: EdbValue::mm(drill / 2.0),
        });
    }
    let outline = board.outline()?;
    if !outline.is_empty() {
        let arcs: Vec<EdbArc> = outline.iter().map(wire_arc).collect();
        let base = db.create_primitive(EdbPrimitive::Polygon {
            layer: "outline".into(),
            net: String::new(),
            data: EdbPolygon::Arcs {
                arcs,
                closed: true,
                holes,
            },
        });
        db.extent = Some(EdbExtent {
            extent_type: 3,
            base_polygon: base,
            dielectric_extent: (0.0, true),
        });
    }
    // 6. Signal geometry: each signal's wires (all read before any is written),
    // then each signal's teardrops, then the package copper of every element.
    for (s, name, _) in &board.signals {
        let wires: Vec<Wire> = s.children_named("wire").map(Wire::read).collect::<R<_>>()?;
        for w in &wires {
            write_wire(board, db, w, name);
        }
    }
    for (s, name, _) in &board.signals {
        let drops: Vec<Teardrop> = s
            .children_named("teardrop")
            .map(Teardrop::read)
            .collect::<R<_>>()?;
        for t in drops {
            let layer = board
                .layer(t.layer)
                .ok_or_else(|| Failure("object reference not set: teardrop layer".into()))?
                .name
                .clone();
            let points = t
                .polygon()
                .into_iter()
                .map(|(x, y)| EdbPoint {
                    x: EdbValue::Num(x),
                    y: EdbValue::Num(y),
                })
                .collect();
            let net = db.net_name(Some(name));
            db.create_primitive(EdbPrimitive::Polygon {
                layer,
                net,
                data: EdbPolygon::Points {
                    points,
                    closed: true,
                    holes: Vec::new(),
                },
            });
        }
    }
    for e in &board.elements {
        for w in board
            .element_wires(e)
            .into_iter()
            .filter(|w| (1..=16).contains(&w.layer))
        {
            write_wire(board, db, &w, "");
        }
    }
    // 7. Vias.
    for (i, v) in board.vias.iter().enumerate() {
        let def = lookup(&v.stack)?;
        let net = db.net_name(Some(&v.signal));
        let inst = EdbPadstackInstance {
            name: format!("VIA-{}", i + 1),
            net,
            def: def.clone(),
            position: EdbPoint::mm(v.x, v.y),
            rotation: EdbValue::Num(0.0),
            layer_map: Vec::new(),
            layer_range: None,
            is_layout_pin: false,
        };
        db.padstack_instances.push(inst);
        let last = db.padstack_instances.len() - 1;
        set_layer_mapping(db, last)?;
    }
    // 8. Components.
    for e in &board.elements {
        let pkg = &board.packages[e.package];
        if !db.component_defs.iter().any(|(n, _)| *n == pkg.name) {
            db.component_defs.push((pkg.name.clone(), Vec::new()));
        }
        let ctype = component_type(&e.name);
        let layer_no = if board.layers.len() == 1 {
            board.layers[0].number
        } else if e.mirror {
            16
        } else {
            1
        };
        let placement_name = board
            .layer(layer_no)
            .ok_or_else(|| Failure("object reference not set: placement layer".into()))?
            .name
            .clone();
        let placement = db
            .layers
            .iter()
            .any(|l| l.name == placement_name)
            .then_some(placement_name);
        let mut pins: Vec<usize> = Vec::new();
        for p in &pkg.pads {
            let stack = if e.mirror && p.stack.start == p.stack.end {
                p.stack.flip()
            } else {
                p.stack.clone()
            };
            let def = lookup(&stack)?;
            let sig = board
                .contacts
                .get(&(e.name.clone(), p.name.clone()))
                .cloned();
            let (x, y) = e.transform(p.x, p.y);
            let net = db.net_name(sig.as_deref());
            db.padstack_instances.push(EdbPadstackInstance {
                name: p.name.clone(),
                net,
                def,
                position: EdbPoint::mm(x, y),
                rotation: EdbValue::Num(e.rotation + p.stack.rotation),
                layer_map: Vec::new(),
                layer_range: None,
                is_layout_pin: false,
            });
            pins.push(db.padstack_instances.len() - 1);
        }
        for &i in &pins {
            set_layer_mapping(db, i)?;
        }
        for &i in &pins {
            db.padstack_instances[i].is_layout_pin = true;
        }
        for &i in &pins {
            let pin = db.padstack_instances[i].name.clone();
            if let Some((_, list)) = db.component_defs.iter_mut().find(|(n, _)| *n == pkg.name)
                && !list.contains(&pin)
            {
                list.push(pin);
            }
        }
        let members: Vec<String> = pins
            .iter()
            .map(|&i| db.padstack_instances[i].name.clone())
            .collect();
        let mut comp = EdbComponent {
            name: e.name.clone(),
            def: pkg.name.clone(),
            component_type: ctype,
            placement_layer: placement,
            members: members.clone(),
            rlc: None,
        };
        if pins.len() == 2 && matches!(ctype, 1..=3) {
            let v = || EdbValue::Expr(e.value.clone());
            let z = || EdbValue::Num(0.0);
            let (r, l, c) = match ctype {
                1 => ((v(), true), (z(), false), (z(), false)),
                2 => ((z(), false), (v(), true), (z(), false)),
                _ => ((z(), false), (z(), false), (v(), true)),
            };
            comp.rlc = Some(EdbRlc {
                pins: (members[0].clone(), members[1].clone()),
                r,
                l,
                c,
                parallel: false,
            });
        }
        db.components.push(comp);
    }
    // 9. Package definitions.
    for p in &board.packages {
        db.package_defs
            .push((p.name.clone(), EdbValue::Expr("0.25mm".into())));
    }
    // 10. Polygons. Shapes are read per group (a pour's shapes, the board's,
    // an element's) before any of the group is written; a pour's hatching
    // wires follow its shapes.
    for (s, name, _) in &board.signals {
        for pour in s.children_named("polygonpour") {
            let shapes: Vec<(&Element, i32)> = pour
                .children_named("polygonfilldetails")
                .flat_map(|fd| fd.children_named("polygonshape"))
                .map(|sh| Ok((sh, int(sh, "layer")?)))
                .collect::<R<_>>()?;
            for (shape, layer) in shapes {
                write_shape(board, db, Some(name), shape, layer, None)?;
            }
            let hatching: Vec<Wire> = pour
                .children_named("polygonfilldetails")
                .flat_map(|fd| fd.children_named("wire"))
                .map(Wire::read)
                .collect::<R<_>>()?;
            for w in hatching {
                if let Some(l) = board.layer(w.layer) {
                    let net = db.net_name(Some(name));
                    db.create_primitive(EdbPrimitive::Path {
                        layer: l.name.clone(),
                        net,
                        width: EdbValue::mm(w.width),
                        data: EdbPolygon::Points {
                            points: vec![EdbPoint::mm(w.x1, w.y1), EdbPoint::mm(w.x2, w.y2)],
                            closed: false,
                            holes: Vec::new(),
                        },
                    });
                }
            }
        }
    }
    let shapes: Vec<(&Element, i32)> = board
        .plain()?
        .children_named("polygonshape")
        .map(|sh| Ok((sh, int(sh, "layer")?)))
        .collect::<R<_>>()?;
    for (shape, layer) in shapes {
        write_shape(board, db, None, shape, layer, None)?;
    }
    for e in &board.elements {
        let shapes: Vec<(&Element, i32)> = board.packages[e.package]
            .source
            .children_named("polygonshape")
            .map(|sh| Ok((sh, int(sh, "layer")?)))
            .collect::<R<_>>()?;
        for (shape, layer) in shapes {
            write_shape(board, db, None, shape, layer, Some(e))?;
        }
    }
    Ok(true)
}

fn write_wire(board: &EdbBoard<'_>, db: &mut EdbDatabase, w: &Wire, signal: &str) {
    let Some(l) = board.layer(w.layer) else {
        return;
    };
    let net = db.net_name(if signal.is_empty() {
        None
    } else {
        Some(signal)
    });
    let data = if w.curve != 0.0 {
        EdbPolygon::Arcs {
            arcs: vec![wire_arc(w)],
            closed: false,
            holes: Vec::new(),
        }
    } else {
        EdbPolygon::Points {
            points: vec![EdbPoint::mm(w.x1, w.y1), EdbPoint::mm(w.x2, w.y2)],
            closed: false,
            holes: Vec::new(),
        }
    };
    db.create_primitive(EdbPrimitive::Path {
        layer: l.name.clone(),
        net,
        width: EdbValue::mm(w.width),
        data,
    });
}

fn write_shape(
    board: &EdbBoard<'_>,
    db: &mut EdbDatabase,
    signal: Option<&str>,
    shape: &Element,
    layer: i32,
    element: Option<&Elem<'_>>,
) -> R<()> {
    let Some(l) = board.layer(layer) else {
        return Ok(());
    };
    let mut pts = Vec::new();
    for seg in shape.children_named("polygonoutlinesegments") {
        for v in seg.children_named("vertex") {
            let (x, y) = (num(v, "x")?, num(v, "y")?);
            pts.push(match element {
                Some(e) => e.transform(x, y),
                None => (x, y),
            });
        }
    }
    let mut arcs = Vec::new();
    for i in 0..pts.len().saturating_sub(1) {
        arcs.push(line(pts[i].0, pts[i].1, pts[i + 1].0, pts[i + 1].1));
    }
    let mut holes = Vec::new();
    for hl in shape.children_named("polygonholelist") {
        for hs in hl.children_named("polygonholesegments") {
            let mut hp = Vec::new();
            for v in hs.children_named("vertex") {
                // Hole vertices are taken as written (not transformed).
                hp.push(EdbPoint::mm(num(v, "x")?, num(v, "y")?));
            }
            if !hp.is_empty() {
                holes.push(EdbPolygon::Points {
                    points: hp,
                    closed: true,
                    holes: Vec::new(),
                });
            }
        }
    }
    let net = db.net_name(signal);
    db.create_primitive(EdbPrimitive::Polygon {
        layer: l.name.clone(),
        net,
        data: EdbPolygon::Arcs {
            arcs,
            closed: true,
            holes,
        },
    });
    Ok(())
}

fn set_layer_mapping(db: &mut EdbDatabase, inst: usize) -> R<()> {
    let def_name = db.padstack_instances[inst].def.clone();
    let Some(def) = db.padstack_defs.iter().find(|d| d.name == def_name) else {
        return Ok(());
    };
    let layout: Vec<String> = db.layers.iter().map(|l| l.name.clone()).collect();
    let mut map = Vec::new();
    for name in &def.layers {
        if layout.contains(name) {
            map.push((name.clone(), name.clone()));
        }
    }
    // The range runs from the first to the last mapped layer; with none mapped
    // the export fails (a sequence without elements has no first one).
    let range = match (map.first(), map.last()) {
        (Some(a), Some(b)) => (a.0.clone(), b.0.clone()),
        _ => return fail("sequence contains no elements"),
    };
    let i = &mut db.padstack_instances[inst];
    i.layer_map = map;
    i.layer_range = Some(range);
    Ok(())
}

fn write_stackup(board: &EdbBoard<'_>, db: &mut EdbDatabase) -> R<()> {
    let grey = Some((192, 192, 192));
    let mut layers = Vec::new();
    let mut elevation = 0.0;
    let stack = |name: String, ty: u32, thick: String, elev: String, mat: &str, color| EdbLayer {
        name,
        layer_type: ty,
        thickness: Some(thick),
        elevation: Some(elev),
        material: Some(mat.to_string()),
        fill_material: None,
        color,
        top_bottom_association: None,
        transparency: 60,
    };
    if board.rules.stackup.is_empty() {
        layers.push(stack(
            "Base Air".into(),
            1,
            "0.1mm".into(),
            "0mm".into(),
            "air",
            grey,
        ));
        elevation += 0.1;
        for cl in board.layers.iter().rev() {
            let mut l = stack(
                cl.name.clone(),
                0,
                format!("{}mm", format_double(cl.thickness)),
                format!("{}mm", format_double(elevation)),
                "copper",
                Some(cl.color),
            );
            if cl.number == 16 {
                l.top_bottom_association = Some(2);
            }
            elevation += cl.thickness;
            layers.push(l);
            if cl.dielectric_above > 0.0 {
                layers.push(stack(
                    format!("dielectric-{}", cl.number),
                    1,
                    format!("{}mm", format_double(cl.dielectric_above)),
                    format!("{}mm", format_double(elevation)),
                    "FR4",
                    grey,
                ));
                elevation += cl.dielectric_above;
            }
        }
        layers.push(stack(
            "Surface Air".into(),
            1,
            "0.1mm".into(),
            format!("{}mm", format_double(elevation)),
            "air",
            grey,
        ));
        layers.push(EdbLayer {
            name: "outline".into(),
            layer_type: 8,
            thickness: None,
            elevation: None,
            material: None,
            fill_material: None,
            color: None,
            top_bottom_association: None,
            transparency: 60,
        });
    } else {
        let mut signals = 0;
        for sl in board.rules.stackup.iter().rev() {
            let mat = board.rules.materials[sl.material].name.clone();
            if sl.signal {
                signals += 1;
                let color = board
                    .layer(sl.number)
                    .ok_or_else(|| {
                        Failure("object reference not set: stack-up signal layer".into())
                    })?
                    .color;
                let mut l = stack(
                    sl.name.clone(),
                    0,
                    format!("{}mm", format_double(sl.thickness)),
                    format!("{}mm", format_double(elevation)),
                    &mat,
                    Some(color),
                );
                if sl.number == 16 {
                    l.top_bottom_association = Some(2);
                }
                elevation += sl.thickness;
                layers.push(l);
            } else {
                layers.push(stack(
                    format!("dielectric-{}", sl.number),
                    1,
                    format!("{}mm", format_double(sl.thickness)),
                    format!("{}mm", format_double(elevation)),
                    &mat,
                    grey,
                ));
                elevation += sl.thickness;
            }
        }
        if signals >= 2 {
            let mut seen = 0;
            let n = layers.len();
            for i in (0..n).rev() {
                if layers[i].layer_type == 1 {
                    continue;
                }
                if i == n - 1 || i == 0 {
                    seen += 1;
                    layers[i].fill_material = Some("air".into());
                } else {
                    let from = if seen < signals / 2 { i + 1 } else { i - 1 };
                    layers[i].fill_material = layers[from].material.clone();
                    seen += 1;
                }
            }
        }
    }
    db.layers = layers;
    db.layer_mode = 0;
    Ok(())
}

// ---------------------------------------------------------------------------
// Command line
// ---------------------------------------------------------------------------

/// Parsed command line of the converter.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Arguments {
    /// Input board (`.brd` or `.fbrd`).
    pub input: String,
    /// Output database directory.
    pub output: String,
    /// Start the simulation desktop afterwards.
    pub launch: bool,
    /// rc file for layer colours.
    pub rc_file: Option<String>,
}

/// Usage text printed with a parse error.
pub const USAGE: &str = "Usage: board2edb [ -h|--help ] [ --version ] [ -l|--launch [ BOOL ] ] [ -r|--rc RC_FILE ] IN.{f}brd OUT.edb";

/// Parses the arguments; an error carries the message printed with the usage
/// (exit code 2).
pub fn parse_arguments(args: &[String]) -> Result<Arguments, String> {
    let mut a = Arguments::default();
    let mut positional = Vec::new();
    let mut i = 0;
    while i < args.len() {
        let t = args[i].as_str();
        match t {
            "-l" | "--launch" => {
                if i + 1 < args.len() {
                    let v = args[i + 1].to_lowercase();
                    a.launch = match v.as_str() {
                        "true" => true,
                        "false" => false,
                        _ => {
                            return Err(format!(
                                "could not convert '{}' to a boolean",
                                args[i + 1]
                            ));
                        }
                    };
                    i += 2;
                } else {
                    a.launch = false;
                    i += 1;
                }
            }
            "-r" | "--rc" => {
                if i + 1 >= args.len() {
                    return Err(format!("argument {t} requires a value"));
                }
                a.rc_file = Some(args[i + 1].clone());
                i += 2;
            }
            _ if t.starts_with('-') && t.len() > 1 => return Err(format!("unknown argument {t}")),
            _ => {
                positional.push(t.to_string());
                i += 1;
            }
        }
    }
    if positional.len() < 2 {
        return Err("missing required positional arguments IN.{f}brd OUT.edb".into());
    }
    if positional.len() > 2 {
        return Err(format!("unexpected argument {}", positional[2]));
    }
    a.input = positional[0].clone();
    a.output = positional[1].clone();
    Ok(a)
}

/// Loads a board file: `.brd` as XML, `.fbrd` from its archive's active PCB asset.
/// `Ok(None)` for other extensions or an archive whose board folder is empty.
pub fn load_board_file(path: &Path) -> Result<Option<XmlDocument>, Failure> {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    let bytes = std::fs::read(path).map_err(|e| Failure(e.to_string()))?;
    match ext.as_str() {
        "brd" => XmlDocument::parse_bytes(&bytes)
            .map(Some)
            .map_err(|e| Failure(e.to_string())),
        "fbrd" => {
            let archive = cw_zip::ZipArchive::new(&bytes).map_err(|e| Failure(e.to_string()))?;
            let names: Vec<String> = archive
                .entries()
                .iter()
                .map(|e| e.decoded_name().into_owned())
                .collect();
            let Some(k) = fbrd_board_member(&names)? else {
                return Ok(None);
            };
            let data = archive
                .read(&archive.entries()[k])
                .map_err(|e| Failure(e.to_string()))?;
            XmlDocument::parse_bytes(&data)
                .map(Some)
                .map_err(|e| Failure(e.to_string()))
        }
        _ => Ok(None),
    }
}

/// Folder of a board archive that holds the board file.
const FBRD_BOARD_FOLDER: [&str; 2] = ["PCB Document Asset[Active]", "electron.BlobParts"];

/// Upper-cases one UTF-16 unit the way the file system orders names: a unit
/// with a single-unit upper case maps to it, everything else stays.
fn fs_upcase(u: u16) -> u16 {
    match char::from_u32(u32::from(u)) {
        Some(c) => {
            let mut up = c.to_uppercase();
            match (up.next(), up.next()) {
                (Some(x), None) if (x as u32) <= 0xFFFF => x as u16,
                _ => u,
            }
        }
        None => u,
    }
}

fn fs_key(name: &str) -> Vec<u16> {
    name.encode_utf16().map(fs_upcase).collect()
}

/// The path components an archive member extracts to, or a failure for a name
/// the file system refuses or one that leaves the target folder. Both `/` and
/// `\\` separate components; `.` is dropped, `..` goes up, and trailing dots
/// and blanks of a component are removed.
fn member_components(name: &str) -> R<Vec<String>> {
    if name
        .chars()
        .any(|c| (c as u32) < 32 || matches!(c, '"' | '<' | '>' | '|' | ':' | '*' | '?'))
    {
        return fail(format!("illegal characters in path: {name}"));
    }
    let mut out: Vec<String> = Vec::new();
    for part in name.split(['/', '\\']) {
        if part == ".." {
            if out.pop().is_none() {
                return fail(format!("extracting would leave the target folder: {name}"));
            }
            continue;
        }
        let t = part.trim_end_matches(['.', ' ']);
        if !t.is_empty() {
            out.push(t.to_string());
        }
    }
    Ok(out)
}

/// Picks the board file of a board archive: the archive is extracted and the
/// first file directly inside `PCB Document Asset[Active]/electron.BlobParts`
/// in the folder's listing order (names compared upper-cased, unit by unit) is
/// the board. `Ok(None)` when that folder holds no file; a failure when the
/// folder does not exist or the extraction fails (two members landing on the
/// same file, names differing only in case included).
pub fn fbrd_board_member(names: &[String]) -> R<Option<usize>> {
    let mut seen: Vec<Vec<Vec<u16>>> = Vec::new();
    let mut folder_exists = false;
    let mut candidates: Vec<(Vec<u16>, usize)> = Vec::new();
    let folder: Vec<Vec<u16>> = FBRD_BOARD_FOLDER.iter().map(|p| fs_key(p)).collect();
    for (k, name) in names.iter().enumerate() {
        let comps = member_components(name)?;
        let is_dir = name.ends_with('/') || name.ends_with('\\') || comps.is_empty();
        let keys: Vec<Vec<u16>> = comps.iter().map(|c| fs_key(c)).collect();
        if keys.len() >= folder.len() && keys[..folder.len()] == folder[..] {
            folder_exists = true;
        }
        if is_dir {
            continue;
        }
        if seen.contains(&keys) {
            return fail(format!("the file '{name}' already exists"));
        }
        if keys.len() == folder.len() + 1 && keys[..folder.len()] == folder[..] {
            candidates.push((keys[folder.len()].clone(), k));
        }
        seen.push(keys);
    }
    if !folder_exists {
        return fail("could not find a part of the path: the board folder is missing");
    }
    // A member whose path is also used as a folder by another member cannot be
    // extracted as a file.
    for keys in &seen {
        if seen
            .iter()
            .any(|other| other.len() > keys.len() && other[..keys.len()] == keys[..])
        {
            return fail("cannot create a file where a folder of the same name exists");
        }
    }
    candidates.sort();
    Ok(candidates.first().map(|&(_, k)| k))
}

/// Result of a converter run.
#[derive(Debug)]
pub struct RunResult {
    /// Process exit code.
    pub exit_code: i32,
    /// Text written to standard error.
    pub stderr: String,
    /// The database content, when the export ran: complete, or what was created
    /// before [`RunResult::export_failure`].
    pub database: Option<EdbDatabase>,
    /// The failure that stopped the export part-way.
    pub export_failure: Option<String>,
    /// The desktop launch the run asked for: program and its argument.
    pub launch: Option<(PathBuf, String)>,
}

/// Runs the converter. `desktop` is the simulation desktop's program when one is
/// installed: the no-argument probe checks its folder, and `--launch true`
/// starts it on the new database.
pub fn run(args: &[String], desktop: Option<&Path>) -> RunResult {
    let mut res = RunResult {
        exit_code: 0,
        stderr: String::new(),
        database: None,
        export_failure: None,
        launch: None,
    };
    if args.is_empty() {
        if desktop.and_then(Path::parent).is_none_or(|d| !d.is_dir()) {
            res.stderr
                .push_str("The simulation tools are not installed\n");
            res.exit_code = 1;
        }
        return res;
    }
    let a = match parse_arguments(args) {
        Ok(a) => a,
        Err(m) => {
            res.stderr = format!("{USAGE}\n{m}\n");
            res.exit_code = 2;
            return res;
        }
    };
    if !Path::new(&a.input).is_file() {
        res.stderr = format!("The board file does not exist: {}\n", a.input);
        res.exit_code = 2;
        return res;
    }
    let parent = windows_directory_name(&a.output);
    if parent
        .as_deref()
        .is_none_or(|p| p.is_empty() || !Path::new(p).is_dir())
    {
        res.stderr = format!("The destination folder of {} does not exist\n", a.output);
        res.exit_code = 3;
        return res;
    }
    // Loading the board (and the rc file) fails before any database exists.
    let loaded = (|| -> R<(XmlDocument, RcSettings)> {
        let rc = match &a.rc_file {
            Some(p) if !p.is_empty() => RcSettings::with_overrides(
                &std::fs::read_to_string(p).map_err(|e| Failure(e.to_string()))?,
            ),
            _ => RcSettings::default(),
        };
        let doc = load_board_file(Path::new(&a.input))?.ok_or_else(|| {
            Failure("object reference not set to an instance of an object".into())
        })?;
        Ok((doc, rc))
    })();
    let (doc, rc) = match loaded {
        Ok(v) => v,
        Err(f) => {
            res.stderr = format!("Unhandled Exception: {f}\n");
            res.exit_code = UNHANDLED_FAILURE_EXIT;
            return res;
        }
    };
    let board = match EdbBoard::read(&doc.root, &rc) {
        Ok(b) => b,
        Err(f) => {
            res.stderr = format!("Unhandled Exception: {f}\n");
            res.exit_code = UNHANDLED_FAILURE_EXIT;
            return res;
        }
    };
    // The export replaces an existing database folder, then writes the content;
    // a failure part-way leaves what was created before it.
    let out = Path::new(&a.output);
    if out.is_dir()
        && let Err(e) = std::fs::remove_dir_all(out)
    {
        res.stderr = format!("Unhandled Exception: {e}\n");
        res.exit_code = UNHANDLED_FAILURE_EXIT;
        return res;
    }
    let (db, result) = export(&board, &a.output);
    res.database = Some(db);
    if let Err(f) = result {
        res.export_failure = Some(f.0.clone());
        res.stderr = format!("Unhandled Exception: {f}\n");
        res.exit_code = UNHANDLED_FAILURE_EXIT;
        return res;
    }
    if a.launch {
        match desktop {
            Some(exe) => {
                if exe.is_file() {
                    res.launch = Some((
                        exe.to_path_buf(),
                        format!("\"{}\"", Path::new(&a.output).join("edb.def").display()),
                    ));
                }
            }
            None => {
                res.stderr = "Unhandled Exception: value cannot be null: path1\n".into();
                res.exit_code = UNHANDLED_FAILURE_EXIT;
            }
        }
    }
    res
}

/// The directory part of a path the way the converter takes it: everything
/// before the last `/` or `\`; empty when there is none.
fn windows_directory_name(p: &str) -> Option<String> {
    let i = p.rfind(['/', '\\'])?;
    Some(p[..i].to_string())
}

/// Maps the converter's exit code to the host's outcome: `Ok` on 0, otherwise
/// the error the export command reports (1 without message, 2 input missing,
/// 3 output folder missing, others with the code and standard error).
pub fn host_outcome(exit_code: i32, stderr: &str) -> Result<(), String> {
    match exit_code {
        0 => Ok(()),
        1 => Err(String::new()),
        2 => Err("The input board file is missing.".into()),
        3 => Err("The output folder does not exist.".into()),
        c => Err(format!(
            "Export to the simulation database failed with code {c}: {stderr}"
        )),
    }
}

/// The host's command line for the converter: `-l true` only when the user asked
/// to open the result, then the board file and the output path.
pub fn host_arguments(open_result: bool, board_file: &str, output: &str) -> Vec<String> {
    let mut v = Vec::new();
    if open_result {
        v.push("-l".into());
        v.push("true".into());
    }
    v.push(board_file.into());
    v.push(output.into());
    v
}

/// Output extensions the host accepts for the export (`.edb` is written as a
/// folder; the others are packed after export).
pub const HOST_EXTENSIONS: &[&str] = &["edb", "tgz", "zip", "tar"];

#[cfg(test)]
mod tests {
    use super::*;

    fn board_xml() -> String {
        r#"<?xml version="1.0" encoding="utf-8"?>
<eagle version="9.7.0"><drawing>
<layers>
<layer number="16" name="Bottom" color="1" fill="1"/>
<layer number="1" name="Top" color="4" fill="1"/>
<layer number="20" name="Dimension" color="24" fill="1"/>
</layers>
<board>
<plain>
<wire x1="0" y1="0" x2="10" y2="0" width="0" layer="20"/>
<wire x1="10" y1="10" x2="10" y2="0" width="0" layer="20"/>
<wire x1="10" y1="10" x2="0" y2="10" width="0" layer="20" curve="90"/>
<wire x1="0" y1="10" x2="0" y2="0" width="0" layer="20"/>
<hole x="5" y="5" drill="3.2"/>
</plain>
<libraries><library name="lib"><packages>
<package name="R0805">
<smd name="1" x="-1" y="0" dx="1" dy="1.2" layer="1"/>
<smd name="2" x="1" y="0" dx="1" dy="1.2" layer="1"/>
<wire x1="-2" y1="1" x2="2" y2="1" width="0.1" layer="1"/>
</package>
<package name="TH"><pad name="A" x="0" y="0" drill="0.6"/></package>
</packages></library></libraries>
<designrules name="d">
<param name="layerSetup" value="(1*16)"/>
<param name="mtCopper" value="0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm 0.035mm"/>
<param name="mtIsolate" value="1.5mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm"/>
<param name="rvPadTop" value="0.25"/><param name="rvPadInner" value="0.25"/><param name="rvPadBottom" value="0.25"/>
<param name="rlMinPadTop" value="10mil"/><param name="rlMaxPadTop" value="20mil"/>
<param name="rlMinPadInner" value="10mil"/><param name="rlMaxPadInner" value="20mil"/>
<param name="rlMinPadBottom" value="10mil"/><param name="rlMaxPadBottom" value="20mil"/>
<param name="rvViaOuter" value="0.25"/><param name="rvViaInner" value="0.25"/>
<param name="rlMinViaOuter" value="8mil"/><param name="rlMaxViaOuter" value="20mil"/>
<param name="rlMinViaInner" value="8mil"/><param name="rlMaxViaInner" value="20mil"/>
</designrules>
<elements>
<element name="R1" library="lib" package="R0805" value="10k" x="5" y="5" rot="MR90"/>
<element name="X1" library="lib" package="TH" value="" x="2" y="2"/>
<element name="Z1" library="nope" package="TH" value="" x="2" y="2"/>
</elements>
<signals>
<signal name="GND"><contactref element="R1" pad="1"/><via x="3" y="3" extent="1-16" drill="0.6" alwaysstop="yes"/>
<wire x1="0" y1="0" x2="1" y2="1" width="0.2" layer="1"/></signal>
<signal name="N$1"><contactref element="R1" pad="2"/><contactref element="X1" pad="A"/></signal>
</signals>
</board></drawing></eagle>"#
            .to_string()
    }

    #[test]
    fn exports_a_legacy_board() {
        let doc = XmlDocument::parse(&board_xml()).unwrap();
        let board = EdbBoard::read(&doc.root, &RcSettings::default()).unwrap();
        let (db, ok) = export(&board, "/x/out.edb");
        assert_eq!(ok, Ok(true));
        assert_eq!(db.cell_name, "out");
        let names: Vec<&str> = db.layers.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "Base Air",
                "Bottom",
                "dielectric-16",
                "Top",
                "Surface Air",
                "outline"
            ]
        );
        // Layer 16's dielectric-above is the isolation below the previous used layer.
        assert_eq!(db.layers[2].thickness.as_deref(), Some("1.5mm"));
        assert_eq!(db.layers[1].top_bottom_association, Some(2));
        assert_eq!(
            db.materials
                .iter()
                .map(|m| m.name.as_str())
                .collect::<Vec<_>>(),
            ["air", "copper", "FR4", "prepreg"]
        );
        // Via and the through-hole pad share a stack (same drill, span, shape).
        assert_eq!(db.padstack_defs.len(), 3);
        assert_eq!(db.padstack_defs[0].name, "PADSTACK-1-16-0");
        // Via ring: 0.6 + 2*min(max(0.15, 0.2032), 0.508) = 1.0064.
        assert_eq!(
            db.padstack_defs[0].pads[0].params[0],
            EdbValue::Expr("1.0064mm".into())
        );
        assert_eq!(db.padstack_defs[1].name, "PADSTACK-1-1-1");
        assert_eq!(db.padstack_defs[2].name, "PADSTACK-16-16-2");
        assert_eq!(
            db.nets,
            [("GND".to_string(), true), ("N$1".to_string(), false)]
        );
        let r1 = db.components.iter().find(|c| c.name == "R1").unwrap();
        assert_eq!(r1.component_type, 1);
        assert_eq!(r1.placement_layer.as_deref(), Some("Bottom"));
        assert_eq!(
            r1.rlc.as_ref().unwrap().r,
            (EdbValue::Expr("10k".into()), true)
        );
        assert!(db.components.iter().all(|c| c.name != "Z1"));
        let pin = db
            .padstack_instances
            .iter()
            .find(|p| p.name == "1")
            .unwrap();
        assert_eq!(pin.def, "PADSTACK-16-16-2");
        assert_eq!(pin.net, "GND");
        assert!(
            matches!(db.primitives[0], EdbPrimitive::Polygon { ref layer, .. } if layer == "outline")
        );
        assert_eq!(db.extent.as_ref().unwrap().base_polygon, Some(0));
    }

    #[test]
    fn a_bad_via_drill_fails_during_the_export() {
        let xml = board_xml().replace(
            r#"extent="1-16" drill="0.6" alwaysstop="yes""#,
            r#"extent="1-16" drill="x" alwaysstop="yes""#,
        );
        let doc = XmlDocument::parse(&xml).unwrap();
        // Loading reads the via's position and span only.
        let board = EdbBoard::read(&doc.root, &RcSettings::default()).unwrap();
        let (db, ok) = export(&board, "/x/out.edb");
        assert!(ok.is_err());
        // Materials and the stack exist; no pad stack was created.
        assert_eq!(db.materials.len(), 4);
        assert_eq!(db.layers.len(), 6);
        assert!(db.padstack_defs.is_empty());
        // A bad via position fails while loading.
        let xml = board_xml().replace(r#"<via x="3""#, r#"<via x="x""#);
        let doc = XmlDocument::parse(&xml).unwrap();
        assert!(EdbBoard::read(&doc.root, &RcSettings::default()).is_err());
    }

    #[test]
    fn via_stitches_use_the_last_template() {
        let stitch = |templates: &str| {
            board_xml().replace(
                "<wire x1=\"0\" y1=\"0\" x2=\"1\" y2=\"1\" width=\"0.2\" layer=\"1\"/></signal>",
                &format!(
                    "<wire x1=\"0\" y1=\"0\" x2=\"1\" y2=\"1\" width=\"0.2\" layer=\"1\"/>\
                     <viastitch>{templates}<vias><pos x=\"7\" y=\"8\"/></vias></viastitch></signal>"
                ),
            )
        };
        let read = |xml: String| {
            let doc = XmlDocument::parse(&xml).unwrap();
            EdbBoard::read(&doc.root, &RcSettings::default()).map(|b| {
                b.vias
                    .iter()
                    .map(|v| (v.x, v.y, v.stack.drill_text.clone()))
                    .collect::<Vec<_>>()
            })
        };
        let via = |d: &str| format!("<template><via extent=\"1-16\" drill=\"{d}\"/></template>");
        // The last template's via, at the stitch position.
        let v = read(stitch(&format!("{}{}", via("0.3"), via("0.4")))).unwrap();
        assert_eq!(v[1], (7.0, 8.0, Some("0.4".to_string())));
        // A last template without a via holds an empty via, which has no extent.
        assert!(read(stitch(&format!("{}<template/>", via("0.3")))).is_err());
        // No template: the stitch adds nothing.
        assert_eq!(read(stitch("")).unwrap().len(), 1);
    }

    #[test]
    fn primitives_need_their_layer_in_the_stack() {
        let mut db = EdbDatabase::default();
        let poly = |layer: &str| EdbPrimitive::Polygon {
            layer: layer.into(),
            net: String::new(),
            data: EdbPolygon::Points {
                points: Vec::new(),
                closed: true,
                holes: Vec::new(),
            },
        };
        assert_eq!(db.create_primitive(poly("outline")), None);
        db.layers.push(EdbLayer {
            name: "outline".into(),
            layer_type: 8,
            thickness: None,
            elevation: None,
            material: None,
            fill_material: None,
            color: None,
            top_bottom_association: None,
            transparency: 60,
        });
        assert_eq!(db.create_primitive(poly("outline")), Some(0));
    }

    #[test]
    fn board_archive_member_choice() {
        let n = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        let dir = "PCB Document Asset[Active]/electron.BlobParts/";
        // Listing order compares upper-cased names: `a` before `B`.
        let names = n(&[
            &format!("{dir}b.xml"),
            &format!("{dir}a.xml"),
            &format!("{dir}sub/0.xml"),
        ]);
        assert_eq!(fbrd_board_member(&names).unwrap(), Some(1));
        // Only a sub-folder: no board file.
        assert_eq!(
            fbrd_board_member(&n(&[&format!("{dir}sub/0.xml")])).unwrap(),
            None
        );
        // Folder missing, or names colliding when case is ignored: failures.
        assert!(fbrd_board_member(&n(&["other/x.xml"])).is_err());
        assert!(fbrd_board_member(&n(&[&format!("{dir}A.xml"), &format!("{dir}a.xml")])).is_err());
        assert!(fbrd_board_member(&n(&["../x.xml"])).is_err());
        // Back-slashes separate folders too, and folder names ignore case.
        assert_eq!(
            fbrd_board_member(&n(&[
                "pcb document asset[active]\\ELECTRON.BLOBPARTS\\b.xml"
            ]))
            .unwrap(),
            Some(0)
        );
    }

    #[test]
    fn number_and_name_rules() {
        use super::super::dotnet::parse_int;
        assert_eq!(parse_double(" 1,000.5 "), Some(1000.5));
        assert_eq!(parse_double(",1"), None);
        assert_eq!(parse_double("1.2,3"), None);
        assert_eq!(parse_double("\u{a0}1"), None);
        assert_eq!(parse_double("1e400"), None);
        assert_eq!(parse_double("1e"), None);
        assert!(parse_double("\u{a0}+NaN ").unwrap().is_nan());
        assert_eq!(parse_double("-Infinity"), Some(f64::NEG_INFINITY));
        assert_eq!(parse_int("\t-12 "), Some(-12));
        assert_eq!(parse_int("\u{a0}1"), None);
        // Decimal digits of other scripts count as digits; a final line feed ends a name.
        assert_eq!(component_type("R\u{663}"), 1);
        assert_eq!(component_type("C1\n"), 3);
        assert_eq!(component_type("C1\n\n"), 0);
        assert_eq!(component_type("R\u{1D7CE}"), 0);
        assert!(is_power_net("\u{665}V"));
        assert_eq!(parse_hex_u32("0xff"), Some(255));
        assert_eq!(parse_hex_u32("+ff"), Some(255));
        assert_eq!(parse_hex_u32("-ff"), None);
        assert_eq!(parse_hex_u32("0x"), None);
        assert_eq!(parse_hex_u32("1ffffffff"), None);
        let rc = RcSettings::with_overrides("Palette.0.3 = 0X00102030");
        assert_eq!(rc.colors().get("3"), Some(&(0x10, 0x20, 0x30)));
    }

    #[test]
    fn outline_chaining_flips_and_prepends() {
        let w = |x1, y1, x2, y2| Wire {
            x1,
            y1,
            x2,
            y2,
            width: 0.0,
            layer: 20,
            curve: 0.0,
        };
        let c = outline_cycle(vec![
            w(0.0, 0.0, 1.0, 0.0),
            w(2.0, 1.0, 1.0, 0.0),
            w(0.0, 1.0, 0.0, 0.0),
        ]);
        assert_eq!(c.len(), 3);
        assert_eq!((c[0].x1, c[0].y1), (0.0, 1.0));
        assert_eq!((c[2].x1, c[2].x2), (1.0, 2.0));
        assert!(outline_cycle(vec![w(0.0, 0.0, 1.0, 0.0), w(1.0, 0.0, 2.0, 0.0)]).is_empty());
    }

    #[test]
    fn names_and_arguments() {
        assert!(
            is_power_net("+3V3")
                && is_power_net("3.3V_A")
                && is_power_net("agnd")
                && is_power_net("V+")
        );
        assert!(!is_power_net("DATA") && !is_power_net("3.3"));
        assert_eq!(component_type("ic12"), 4);
        assert_eq!(component_type("C1"), 3);
        assert_eq!(component_type("RX1"), 0);
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        assert!(
            !parse_arguments(&s(&["a.brd", "o.edb", "-l"]))
                .unwrap()
                .launch
        );
        assert!(
            parse_arguments(&s(&["-l", "TRUE", "a.brd", "o.edb"]))
                .unwrap()
                .launch
        );
        assert!(parse_arguments(&s(&["-l", "a.brd", "o.edb"])).is_err());
        assert_eq!(run(&s(&["a.brd"]), None).exit_code, 2);
        assert_eq!(
            host_arguments(true, "b.brd", "o.edb"),
            s(&["-l", "true", "b.brd", "o.edb"])
        );
        assert_eq!(material_name("FR-4 1.2,x+y"), "FR-4_1_2_x_y");
        assert_eq!(parse_rotation("SMR45").unwrap(), std::f64::consts::PI / 4.0);
    }

    #[test]
    fn bad_layer_colour_fails() {
        let xml = board_xml().replace("color=\"4\"", "color=\"300\"");
        let doc = XmlDocument::parse(&xml).unwrap();
        assert!(EdbBoard::read(&doc.root, &RcSettings::default()).is_err());
    }
}
