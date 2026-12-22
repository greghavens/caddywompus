//! The TSM line-oriented ASCII format of the T-Spline kernel (§5.4).
//!
//! The format is the text of `getTSMDescription`, `saveAsTSMFile`,
//! `addByTSMDescription` and `addByTSMFile`. Integers are plain decimal
//! (`-1` for "none"); reals are written as `%.18g` (18 significant digits in
//! general notation, so `1.5`, `0.100000000000000006`,
//! `1.00000000000000008e-05`). Every line ends with a single LF, the last one
//! included, and the text is ASCII.
//!
//! **Layout**, in order:
//!
//! 1. the seven-byte tag `#TS0200`, then an empty line;
//! 2. six header lines: `degree`, `cap-type`, `star-smoothness`, `units`
//!    (a real and a unit word), `end-conditions`, `star-knot-rule`;
//! 3. the slot tables `f`, `e`, `v`, `l`: line `n` of a table is record
//!    `n − 1`, and a free record is the bare letter, so later records keep
//!    their numbers;
//! 4. the sorted maps `ec` (edge, end condition) and `pp` (vertex, poke
//!    points);
//! 5. the grip map, when a vertex owns more grips than its position grip or
//!    the grip numbers do not follow the vertex numbers: `0m odd-grip-map`,
//!    then one `0m gvp <vertex>` (position grip) or `0m gv <vertex>` line per
//!    grip, then one `0m cg <vertex> 4 c0 c1 c2 c3 <grips…>` line per vertex
//!    with extra grips;
//! 6. the grip table: `0g x y z w` per grip, a bare `0g` for a free record;
//! 7. the extension records in ascending extension order — creases
//!    (`100edges`, `100verts`), radial symmetry (`105…`), linked grips
//!    (`50000grip`), frozen entities (`50001vert`, `50001face`, `50001edge`,
//!    `50001grip`) — then one empty line, always present;
//! 8. the trailer: `tol`, `geom-tol`, `ver`, `behavior-version`,
//!    `compat-version`; the two versions are dotted `major.minor.patch`.
//!
//! **Records.** Ids inside fields are record numbers (0-based).
//!
//! * `f <link> <flags>`: the face's origin link (its loop starts at that
//!   link's origin vertex) and its flags (bit 0: hidden).
//! * `e <link> <interval>`: the edge's origin link (leaving its start vertex)
//!   and its knot interval.
//! * `v <link> <direction>`: the link that orients the vertex and the
//!   direction it runs in (`NORTH`, `EAST`, `SOUTH`, `WEST`, `UP`, `DOWN`,
//!   `INVALID_DIRECTION`).
//! * `l <prev> <next> <opp> <vertex> <face> <edge> <flags>`: a half-edge.
//!   Each edge has two, each the other's `opp`. A link that runs along a face
//!   loop has that face, and `prev`/`next` walk the loop; a link along the
//!   open border has face `-1`, and `prev`/`next` walk the border.
//!   Flags bits 0–1: 0 for a corner, 1 for a straight continuation (a
//!   T-junction of the face, or a border vertex that is not a corner), 2 for
//!   a border corner.
//! * `ec <edge> <value>`: `0` marks an edge on a clamped border.
//! * `pp <vertex> <ints…>`: the vertex's poke points, ascending.
//!
//! **Reader.** The first seven bytes must be the tag ([`TsmErrorKind::BadTag`]
//! otherwise). The rest is read line by line as whitespace-separated tokens:
//! extra spaces, tabs, CR before LF, blank lines, extra trailing fields and
//! unknown keywords are tolerated, and the header and trailer lines may come
//! in any order. A record with too few or non-numeric fields fails the read.
//! A missing header or trailer line keeps its default; after reading, the
//! versions, end conditions and tolerances are completed by the rules of
//! [`read_tsm`].

use std::collections::BTreeMap;
use std::fmt;
use std::io::Read;

use cw_math::Point3;

use crate::cage::{Cage, Mirror, Radial, RawEdge, RawFace, RawGrip, RawVertex};

/// The seven-byte version tag (§5.4). The reader reads exactly these seven
/// bytes and refuses anything else ([`TsmErrorKind::BadTag`]).
pub const TSM_TAG: [u8; 7] = *b"#TS0200";

/// The largest TSM file or stream the stream reader accepts, in bytes; a
/// longer (or endless) stream fails ([`TsmErrorKind::TooLarge`]) without being
/// accumulated further.
pub const MAX_TSM_BYTES: usize = 0x1000_0000;

/// The most extra grip rows a `0m cg` line may give one direction.
pub const MAX_GRIP_ROWS: u32 = 16;

/// The behaviour version a new surface is written with (14.2.0).
pub const CURRENT_BEHAVIOR_VERSION: u32 = 14_002_000;
/// The compatibility version a new surface is written with (13.3.0).
pub const CURRENT_COMPAT_VERSION: u32 = 13_003_000;
/// The tolerance a new surface carries (`tol` and `geom-tol`).
pub const DEFAULT_TOLERANCE: f64 = 1e-5;

/// A version number as `major · 10⁶ + minor · 10³ + patch`, written dotted.
#[must_use]
pub fn version_text(value: u32) -> String {
    format!(
        "{}.{}.{}",
        value / 1_000_000,
        (value % 1_000_000) / 1000,
        value % 1000
    )
}

/// Parses a dotted version (`14.2.0`) or a plain integer.
#[must_use]
pub fn parse_version(text: &str) -> Option<u32> {
    let parts: Vec<&str> = text.split('.').collect();
    match parts.as_slice() {
        [whole] => whole.parse().ok(),
        [major, minor, patch] => {
            let (major, minor, patch): (u32, u32, u32) = (
                major.parse().ok()?,
                minor.parse().ok()?,
                patch.parse().ok()?,
            );
            if minor >= 1000 || patch >= 1000 {
                return None;
            }
            major
                .checked_mul(1_000_000)?
                .checked_add(minor * 1000 + patch)
        }
        _ => None,
    }
}

/// What went wrong in a TSM read or write.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TsmErrorKind {
    /// The file or stream could not be opened, read or written.
    Io,
    /// The text does not start with the version tag [`TSM_TAG`].
    BadTag,
    /// The text is larger than [`MAX_TSM_BYTES`].
    TooLarge,
    /// The text has the tag but its records do not follow the format, or
    /// they do not describe a cage.
    Malformed,
}

/// A TSM read or write failure: what went wrong and a message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TsmError {
    kind: TsmErrorKind,
    message: String,
}

impl TsmError {
    /// A failure of the given kind.
    pub fn new(kind: TsmErrorKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            message: message.into(),
        }
    }

    /// What went wrong.
    #[must_use]
    pub fn kind(&self) -> TsmErrorKind {
        self.kind
    }

    /// The message.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }
}

impl fmt::Display for TsmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for TsmError {}

impl From<&str> for TsmError {
    fn from(message: &str) -> Self {
        Self::new(TsmErrorKind::Malformed, message)
    }
}

/// The cap-continuity type of a `cap-type` header line (§5.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum CapType {
    /// Written `INVALID_CAP_TYPE`; the stored value is −1.
    Invalid = -1,
    /// Written `G0CAPS`.
    G0 = 0,
    /// Written `G1CAPS`. `getTSMDescription` forces this type (§4.1).
    G1 = 1,
    /// Written `G2CAPS`.
    G2 = 2,
}

impl CapType {
    /// The stored value.
    #[must_use]
    pub const fn raw(self) -> i32 {
        self as i32
    }

    /// The header text.
    #[must_use]
    pub const fn text(self) -> &'static str {
        match self {
            Self::Invalid => "INVALID_CAP_TYPE",
            Self::G0 => "G0CAPS",
            Self::G1 => "G1CAPS",
            Self::G2 => "G2CAPS",
        }
    }

    /// Decodes a header text; `None` for anything else.
    #[must_use]
    pub fn from_text(text: &str) -> Option<Self> {
        match text {
            "INVALID_CAP_TYPE" => Some(Self::Invalid),
            "G0CAPS" => Some(Self::G0),
            "G1CAPS" => Some(Self::G1),
            "G2CAPS" => Some(Self::G2),
            _ => None,
        }
    }
}

/// The direction of a `v` (vertex) record (§5.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum VertexDirection {
    /// `NORTH`.
    North = 0,
    /// `EAST`.
    East = 1,
    /// `SOUTH`.
    South = 2,
    /// `WEST`.
    West = 3,
    /// `UP`.
    Up = 4,
    /// `DOWN`.
    Down = 5,
    /// `INVALID_DIRECTION`.
    Invalid = 6,
}

impl VertexDirection {
    /// The stored value.
    #[must_use]
    pub const fn raw(self) -> i32 {
        self as i32
    }

    /// The record text.
    #[must_use]
    pub const fn text(self) -> &'static str {
        match self {
            Self::North => "NORTH",
            Self::East => "EAST",
            Self::South => "SOUTH",
            Self::West => "WEST",
            Self::Up => "UP",
            Self::Down => "DOWN",
            Self::Invalid => "INVALID_DIRECTION",
        }
    }

    /// Decodes a record text; `None` for anything else.
    #[must_use]
    pub fn from_text(text: &str) -> Option<Self> {
        match text {
            "NORTH" => Some(Self::North),
            "EAST" => Some(Self::East),
            "SOUTH" => Some(Self::South),
            "WEST" => Some(Self::West),
            "UP" => Some(Self::Up),
            "DOWN" => Some(Self::Down),
            "INVALID_DIRECTION" => Some(Self::Invalid),
            _ => None,
        }
    }
}

impl CapType {
    /// The cap type of a stored value (−1 to 2); anything else is invalid.
    #[must_use]
    pub const fn from_raw(value: i32) -> Self {
        match value {
            0 => Self::G0,
            1 => Self::G1,
            2 => Self::G2,
            _ => Self::Invalid,
        }
    }
}

impl VertexDirection {
    /// The direction of a stored value (0 to 6).
    #[must_use]
    pub const fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::North),
            1 => Some(Self::East),
            2 => Some(Self::South),
            3 => Some(Self::West),
            4 => Some(Self::Up),
            5 => Some(Self::Down),
            6 => Some(Self::Invalid),
            _ => None,
        }
    }
}

/// The grip map (§5.4): which vertex owns each grip, and the layout of the
/// extra grips of each vertex that has some.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GripMap {
    /// Per grip record: the owning vertex and whether the grip is that
    /// vertex's position grip. `None` for a free grip record.
    pub owners: Vec<Option<(i32, bool)>>,
    /// Per vertex with extra grips: the rows along each direction and the
    /// extra grips in layout order.
    pub layouts: BTreeMap<i32, (Vec<u32>, Vec<i32>)>,
}

/// The crease records (extension 100): creased edges and sharp vertices.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CreaseRecords {
    /// The creased edges, ascending.
    pub edges: Vec<i32>,
    /// The sharp vertices, ascending.
    pub vertices: Vec<i32>,
}

/// The radial symmetry records (extension 105) as written.
#[derive(Clone, Debug, PartialEq)]
pub struct RadialRecords {
    /// The frame origin, X axis and Y axis, each as `x y z w`.
    pub plane: [f64; 12],
    /// The isolated faces.
    pub isolate: Vec<i32>,
    /// The number of segments.
    pub segments: i32,
    /// The sweep.
    pub sweep: f64,
    /// Forward and reverse partner maps of edges, faces and vertices, in the
    /// order `ef`, `er`, `ff`, `fr`, `vf`, `vr`.
    pub maps: [BTreeMap<i32, i32>; 6],
}

/// A mirror symmetry record (extension 105, `105sym 0`) as written.
#[derive(Clone, Debug, PartialEq)]
pub struct MirrorRecords {
    /// The frame origin, first axis and second axis, each as `x y z w`.
    pub plane: [f64; 12],
    /// The isolated faces.
    pub isolate: Vec<i32>,
    /// Element and image maps, in the order `fr`, `er`, `vr` (elements on
    /// the positive side of the plane), then `f`, `e`, `v` (the others).
    pub maps: [BTreeMap<i32, i32>; 6],
}

/// The frozen entities (extension 50001).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FrozenRecords {
    /// Frozen vertices.
    pub vertices: Vec<i32>,
    /// Frozen faces.
    pub faces: Vec<i32>,
    /// Frozen edges.
    pub edges: Vec<i32>,
    /// Frozen grips.
    pub grips: Vec<i32>,
}

/// The kernel surface as the TSM text carries it (§5.4).
///
/// The slot tables (`faces`, `edges`, `vertices`, `links`, `grips`) are
/// positional: index `n` is record `n`, and `None` is a free record. The maps
/// are written in key order whatever order the entries were added in.
#[derive(Clone, Debug, PartialEq)]
pub struct TsmSurface {
    /// `degree`.
    pub degree: u32,
    /// `cap-type`.
    pub cap_type: CapType,
    /// `star-smoothness`.
    pub star_smoothness: i32,
    /// `units`: the multiplier.
    pub units_multiplier: f64,
    /// `units`: the unit word.
    pub units_name: String,
    /// `end-conditions`: 0 `OPEN`, 1 `MULTIPLE_KNOTS`, 2 `SUBD_CREASES`.
    pub end_conditions: i32,
    /// `star-knot-rule`: 0 `NURCCS`, 1 `POLAR`.
    pub star_knot_rule: i32,
    /// The `f` table: origin link and flags.
    pub faces: Vec<Option<[i32; 2]>>,
    /// The `e` table: origin link and knot interval.
    pub edges: Vec<Option<(i32, f64)>>,
    /// The `v` table: orienting link and direction.
    pub vertices: Vec<Option<(i32, VertexDirection)>>,
    /// The `l` table: prev, next, opp, vertex, face, edge, flags.
    pub links: Vec<Option<[i32; 7]>>,
    /// The `ec` records: edge and end condition.
    pub end_condition_records: BTreeMap<i32, f64>,
    /// The `pp` records: vertex and poke points.
    pub poke_point_records: BTreeMap<i32, Vec<i32>>,
    /// The grip map, when one is written.
    pub grip_map: Option<GripMap>,
    /// The `g` table: `x y z w` per grip.
    pub grips: Vec<Option<[f64; 4]>>,
    /// Extension 100, when present.
    pub creases: Option<CreaseRecords>,
    /// Extension 105, when present.
    pub radial: Option<RadialRecords>,
    /// Extension 105: the mirror symmetry records, in order.
    pub mirrors: Vec<MirrorRecords>,
    /// Extension 50000: the linked grips.
    pub linked_grips: Vec<i32>,
    /// Extension 50001: the frozen entities.
    pub frozen: FrozenRecords,
    /// `tol`.
    pub tol: f64,
    /// `geom-tol`.
    pub geom_tol: f64,
    /// `ver`.
    pub ver: i32,
    /// `behavior-version`, as `major · 10⁶ + minor · 10³ + patch`.
    pub behavior_version: u32,
    /// `compat-version`, same encoding.
    pub compat_version: u32,
}

impl TsmSurface {
    /// The header and trailer of a new surface: a cubic surface with G1
    /// caps, star smoothness 0, units `1 meters`, end conditions
    /// `SUBD_CREASES`, the `NURCCS` star knot rule, tolerances 1e-5,
    /// `ver 1`, behaviour version 14.2.0 and compatibility version 13.3.0;
    /// empty tables.
    #[must_use]
    pub fn new() -> Self {
        Self {
            degree: 3,
            cap_type: CapType::G1,
            star_smoothness: 0,
            units_multiplier: 1.0,
            units_name: "meters".to_string(),
            end_conditions: 2,
            star_knot_rule: 0,
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
            links: Vec::new(),
            end_condition_records: BTreeMap::new(),
            poke_point_records: BTreeMap::new(),
            grip_map: None,
            grips: Vec::new(),
            creases: None,
            radial: None,
            mirrors: Vec::new(),
            linked_grips: Vec::new(),
            frozen: FrozenRecords::default(),
            tol: DEFAULT_TOLERANCE,
            geom_tol: DEFAULT_TOLERANCE,
            ver: 1,
            behavior_version: CURRENT_BEHAVIOR_VERSION,
            compat_version: CURRENT_COMPAT_VERSION,
        }
    }

    /// The header and trailer a primitive is created with: [`Self::new`].
    #[must_use]
    pub fn primitive() -> Self {
        Self::new()
    }

    /// The surface without anything the cage carries: the header and the
    /// trailer only.
    #[must_use]
    pub fn without_tables(&self) -> Self {
        Self {
            degree: self.degree,
            cap_type: self.cap_type,
            star_smoothness: self.star_smoothness,
            units_multiplier: self.units_multiplier,
            units_name: self.units_name.clone(),
            end_conditions: self.end_conditions,
            star_knot_rule: self.star_knot_rule,
            tol: self.tol,
            geom_tol: self.geom_tol,
            ver: self.ver,
            behavior_version: self.behavior_version,
            compat_version: self.compat_version,
            ..Self::new()
        }
    }
}

impl Default for TsmSurface {
    fn default() -> Self {
        Self::new()
    }
}

/// Formats a real as TSM text stores it: the C++ stream default
/// notation at 18 significant digits, i.e. `%.18g` — fixed notation when the
/// decimal exponent is in −4..17, exponential with a signed exponent of at
/// least two digits otherwise, trailing zeros stripped.
#[must_use]
pub fn fmt_real_18(x: f64) -> String {
    if x.is_nan() {
        return "nan".to_string();
    }
    if x.is_infinite() {
        return if x.is_sign_negative() {
            "-inf".to_string()
        } else {
            "inf".to_string()
        };
    }
    if x == 0.0 {
        return if x.is_sign_negative() {
            "-0".to_string()
        } else {
            "0".to_string()
        };
    }
    const PRECISION: i32 = 18;
    // The exact decimal exponent from Rust's scientific format.
    let sci = format!("{:e}", x);
    let (_, exponent) = sci.split_once('e').expect("scientific format");
    let exp: i32 = exponent.parse().expect("decimal exponent");
    let s = if !(-4..PRECISION).contains(&exp) {
        let mantissa = format!("{:.*e}", (PRECISION - 1) as usize, x);
        let (digits, e) = mantissa.split_once('e').expect("exponential format");
        let e: i32 = e.parse().expect("exponent");
        format!("{digits}e{:>+03}", e)
    } else {
        let decimals = (PRECISION - 1 - exp).max(0) as usize;
        format!("{:.*}", decimals, x)
    };
    strip_trailing_zeros(&s)
}

/// Strips the trailing zeros (and a then-empty fractional point) that `%g`
/// removes, keeping the exponent part intact.
fn strip_trailing_zeros(s: &str) -> String {
    let (mantissa, exponent) = match s.split_once('e') {
        Some((m, e)) => (m, Some(e)),
        None => (s, None),
    };
    let trimmed = match mantissa.find('.') {
        Some(dot) => {
            let frac = mantissa[dot + 1..].trim_end_matches('0');
            if frac.is_empty() {
                mantissa[..dot].to_string()
            } else {
                format!("{}.{}", &mantissa[..dot], frac)
            }
        }
        None => mantissa.to_string(),
    };
    match exponent {
        Some(e) => format!("{trimmed}e{e}"),
        None => trimmed,
    }
}

/// Writes a [`TsmSurface`] as the text of §5.4 (see the module docs for the
/// layout).
#[must_use]
pub fn write_tsm(surface: &TsmSurface) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    out.push_str("#TS0200\n\n");
    let _ = writeln!(out, "degree {}", surface.degree);
    let _ = writeln!(out, "cap-type {}", surface.cap_type.text());
    let _ = writeln!(out, "star-smoothness {}", surface.star_smoothness);
    let _ = writeln!(
        out,
        "units {} {}",
        fmt_real_18(surface.units_multiplier),
        surface.units_name
    );
    let _ = writeln!(
        out,
        "end-conditions {}",
        end_conditions_text(surface.end_conditions)
    );
    let _ = writeln!(
        out,
        "star-knot-rule {}",
        star_knot_rule_text(surface.star_knot_rule)
    );
    for face in &surface.faces {
        match face {
            Some([link, flags]) => {
                let _ = writeln!(out, "f {link} {flags}");
            }
            None => out.push_str("f\n"),
        }
    }
    for edge in &surface.edges {
        match edge {
            Some((link, interval)) => {
                let _ = writeln!(out, "e {link} {}", fmt_real_18(*interval));
            }
            None => out.push_str("e\n"),
        }
    }
    for vertex in &surface.vertices {
        match vertex {
            Some((link, direction)) => {
                let _ = writeln!(out, "v {link} {}", direction.text());
            }
            None => out.push_str("v\n"),
        }
    }
    for link in &surface.links {
        match link {
            Some(c) => {
                let _ = writeln!(
                    out,
                    "l {} {} {} {} {} {} {}",
                    c[0], c[1], c[2], c[3], c[4], c[5], c[6]
                );
            }
            None => out.push_str("l\n"),
        }
    }
    for (edge, value) in &surface.end_condition_records {
        let _ = writeln!(out, "ec {edge} {}", fmt_real_18(*value));
    }
    for (vertex, list) in &surface.poke_point_records {
        let _ = write!(out, "pp {vertex}");
        for i in list {
            let _ = write!(out, " {i}");
        }
        out.push('\n');
    }
    if let Some(map) = &surface.grip_map {
        out.push_str("0m odd-grip-map\n");
        for owner in &map.owners {
            match owner {
                Some((vertex, true)) => {
                    let _ = writeln!(out, "0m gvp {vertex}");
                }
                Some((vertex, false)) => {
                    let _ = writeln!(out, "0m gv {vertex}");
                }
                None => out.push_str("0m gv -1\n"),
            }
        }
        for (vertex, (rows, grips)) in &map.layouts {
            let _ = write!(out, "0m cg {vertex} {}", rows.len());
            for c in rows {
                let _ = write!(out, " {c}");
            }
            for g in grips {
                let _ = write!(out, " {g}");
            }
            out.push('\n');
        }
    }
    for grip in &surface.grips {
        match grip {
            Some(c) => {
                let _ = writeln!(
                    out,
                    "0g {} {} {} {}",
                    fmt_real_18(c[0]),
                    fmt_real_18(c[1]),
                    fmt_real_18(c[2]),
                    fmt_real_18(c[3])
                );
            }
            None => out.push_str("0g\n"),
        }
    }
    if let Some(creases) = &surface.creases {
        out.push_str("100edges");
        for e in &creases.edges {
            let _ = write!(out, " {e}");
        }
        out.push_str("\n100verts");
        for v in &creases.vertices {
            let _ = write!(out, " {v}");
        }
        out.push('\n');
    }
    if let Some(radial) = &surface.radial {
        out.push_str("105sym 1\n105plane");
        for c in &radial.plane {
            let _ = write!(out, " {}", fmt_real_18(*c));
        }
        out.push('\n');
        if !radial.isolate.is_empty() {
            out.push_str("105isolate");
            for f in &radial.isolate {
                let _ = write!(out, " {f}");
            }
            out.push('\n');
        }
        let _ = writeln!(out, "105r segments {}", radial.segments);
        let _ = writeln!(out, "105r sweep {}", fmt_real_18(radial.sweep));
        for (keyword, map) in RADIAL_MAP_KEYWORDS.iter().zip(&radial.maps) {
            let _ = write!(out, "105r {keyword}");
            for (id, value) in map {
                let _ = write!(out, "  {id} {value}");
            }
            out.push('\n');
        }
    }
    for mirror in &surface.mirrors {
        out.push_str("105sym 0\n105plane");
        for c in &mirror.plane {
            let _ = write!(out, " {}", fmt_real_18(*c));
        }
        out.push('\n');
        if !mirror.isolate.is_empty() {
            out.push_str("105isolate");
            for f in &mirror.isolate {
                let _ = write!(out, " {f}");
            }
            out.push('\n');
        }
        for (keyword, map) in MIRROR_MAP_KEYWORDS.iter().zip(&mirror.maps) {
            let _ = write!(out, "105a {keyword}");
            for (id, value) in map {
                let _ = write!(out, "  {id} {value}");
            }
            out.push('\n');
        }
    }
    for g in &surface.linked_grips {
        let _ = writeln!(out, "50000grip {g}");
    }
    let frozen = &surface.frozen;
    for (keyword, ids) in [
        ("50001vert", &frozen.vertices),
        ("50001face", &frozen.faces),
        ("50001edge", &frozen.edges),
        ("50001grip", &frozen.grips),
    ] {
        for id in ids {
            let _ = writeln!(out, "{keyword} {id}");
        }
    }
    // The extension block always ends with an empty line.
    out.push('\n');
    let _ = writeln!(out, "tol {}", fmt_real_18(surface.tol));
    let _ = writeln!(out, "geom-tol {}", fmt_real_18(surface.geom_tol));
    let _ = writeln!(out, "ver {}", surface.ver);
    let _ = writeln!(
        out,
        "behavior-version {}",
        version_text(surface.behavior_version)
    );
    let _ = writeln!(
        out,
        "compat-version {}",
        version_text(surface.compat_version)
    );
    out
}

/// The keywords of the six radial partner maps, in written order.
const RADIAL_MAP_KEYWORDS: [&str; 6] = ["ef", "er", "ff", "fr", "vf", "vr"];

/// The keywords of the six mirror maps, in written order.
const MIRROR_MAP_KEYWORDS: [&str; 6] = ["fr", "er", "vr", "f", "e", "v"];

/// The `end-conditions` header text (§5.4).
#[must_use]
pub fn end_conditions_text(value: i32) -> String {
    match value {
        0 => "OPEN".to_string(),
        1 => "MULTIPLE_KNOTS".to_string(),
        2 => "SUBD_CREASES".to_string(),
        other => other.to_string(),
    }
}

/// The `star-knot-rule` header text (§5.4).
#[must_use]
pub fn star_knot_rule_text(value: i32) -> String {
    match value {
        0 => "NURCCS".to_string(),
        1 => "POLAR".to_string(),
        other => other.to_string(),
    }
}

fn bad(what: &str) -> TsmError {
    TsmError::new(TsmErrorKind::Malformed, what.to_string())
}

fn io_failure(what: &str) -> TsmError {
    TsmError::new(TsmErrorKind::Io, what.to_string())
}

/// Reads a TSM file (§5.1 `addByTSMFile`). The seven-byte tag is read and
/// checked **before** anything else is accumulated, so a file with a wrong
/// header fails at once whatever follows it; then at most [`MAX_TSM_BYTES`]
/// are read, and a longer (or endless) stream fails without being
/// accumulated further. The text then goes through [`read_tsm`].
pub fn read_tsm_file(path: &str) -> Result<TsmSurface, TsmError> {
    let file = std::fs::File::open(path)
        .map_err(|err| io_failure(&format!("the TSM file cannot be opened: {err}")))?;
    read_tsm_stream(file)
}

/// The bounded stream reader behind [`read_tsm_file`].
pub fn read_tsm_stream(stream: impl Read) -> Result<TsmSurface, TsmError> {
    read_tsm(&read_tagged_text(stream)?)
}

/// Reads a TSS file: a series of TSM records, each starting with the tag at
/// the start of a line. The file is read with the same bounds as
/// [`read_tsm_file`] and split by [`read_tss`].
pub fn read_tss_file(path: &str) -> Result<Vec<TsmSurface>, TsmError> {
    let file = std::fs::File::open(path)
        .map_err(|err| io_failure(&format!("the TSS file cannot be opened: {err}")))?;
    read_tss(&read_tagged_text(file)?)
}

/// Parses a TSS text: every line that starts with the tag [`TSM_TAG`] opens
/// a new record, and each record is read by [`read_tsm`] into its own
/// surface, in file order. The text must start with the tag; a record that
/// fails to read fails the whole series.
pub fn read_tss(text: &str) -> Result<Vec<TsmSurface>, TsmError> {
    if !text.as_bytes().starts_with(&TSM_TAG) {
        return Err(TsmError::new(
            TsmErrorKind::BadTag,
            "unrecognised TSM version tag",
        ));
    }
    let mut starts = vec![0];
    let mut offset = 0;
    for line in text.split_inclusive('\n') {
        if offset > 0 && line.as_bytes().starts_with(&TSM_TAG) {
            starts.push(offset);
        }
        offset += line.len();
    }
    starts.push(text.len());
    starts
        .windows(2)
        .map(|w| read_tsm(&text[w[0]..w[1]]))
        .collect()
}

/// Reads a tagged text from a stream: the seven-byte tag is read and checked
/// before anything else is accumulated, then at most [`MAX_TSM_BYTES`] are
/// read in all.
fn read_tagged_text(stream: impl Read) -> Result<String, TsmError> {
    let mut stream = stream.take(MAX_TSM_BYTES as u64 + 1);
    let mut tag = [0u8; 7];
    let mut filled = 0;
    while filled < tag.len() {
        match stream.read(&mut tag[filled..]) {
            Ok(0) => break,
            Ok(n) => filled += n,
            Err(err) if err.kind() == std::io::ErrorKind::Interrupted => {}
            Err(err) => return Err(io_failure(&format!("the TSM stream cannot be read: {err}"))),
        }
    }
    if filled < tag.len() || tag != TSM_TAG {
        return Err(TsmError::new(
            TsmErrorKind::BadTag,
            "unrecognised TSM version tag",
        ));
    }
    let mut bytes = tag.to_vec();
    stream
        .read_to_end(&mut bytes)
        .map_err(|err| io_failure(&format!("the TSM stream cannot be read: {err}")))?;
    if bytes.len() > MAX_TSM_BYTES {
        return Err(TsmError::new(
            TsmErrorKind::TooLarge,
            "the TSM text is larger than the reader accepts",
        ));
    }
    let text = String::from_utf8(bytes).map_err(|_| bad("the TSM text is not ASCII"))?;
    Ok(text)
}

/// Parses a TSM text (§5.4).
///
/// The first seven bytes must be the tag, or the read fails with
/// [`TsmErrorKind::BadTag`]. The rest is read as described in the module
/// docs. Before reading, the surface holds the reader defaults: degree 3, G1
/// caps, star smoothness 0, units `1 meters`, end conditions
/// `MULTIPLE_KNOTS`, the `NURCCS` star knot rule, `tol` 1e-5, `geom-tol` −1,
/// `ver 1`, behaviour version 4.0.1 and compatibility version 0. After
/// reading, in this order:
///
/// 1. a behaviour version below 4.2.0 becomes 4.2.0 when the text has crease
///    records or the end conditions are `SUBD_CREASES`;
/// 2. crease records force the end conditions to `SUBD_CREASES`;
/// 3. a negative `geom-tol` takes the value of `tol`;
/// 4. a compatibility version of 0 becomes the one [`compat_version_for`]
///    gives the behaviour version.
///
/// A repeated `ec` or `pp` key keeps the last record.
pub fn read_tsm(text: &str) -> Result<TsmSurface, TsmError> {
    let bytes = text.as_bytes();
    if bytes.len() < TSM_TAG.len() || bytes[..TSM_TAG.len()] != TSM_TAG {
        return Err(TsmError::new(
            TsmErrorKind::BadTag,
            "unrecognised TSM version tag",
        ));
    }
    let mut surface = TsmSurface {
        end_conditions: 1,
        geom_tol: -1.0,
        behavior_version: 4_000_001,
        compat_version: 0,
        ..TsmSurface::new()
    };
    let mut symmetry: Vec<SymmetryBuilder> = Vec::new();
    for line in text[TSM_TAG.len()..].lines() {
        let mut tokens = line.split_whitespace();
        let Some(keyword) = tokens.next() else {
            continue;
        };
        let rest: Vec<&str> = tokens.collect();
        read_line(&mut surface, &mut symmetry, keyword, &rest)?;
    }
    for record in symmetry {
        record.finish(&mut surface);
    }
    if surface.behavior_version < 4_002_000
        && (surface.creases.is_some() || surface.end_conditions == 2)
    {
        surface.behavior_version = 4_002_000;
    }
    if surface.creases.is_some() {
        surface.end_conditions = 2;
    }
    if surface.geom_tol < 0.0 {
        surface.geom_tol = surface.tol;
    }
    if surface.compat_version == 0 {
        surface.compat_version = compat_version_for(surface.behavior_version);
    }
    Ok(surface)
}

/// One symmetry record (a `105sym` line and the lines after it) as it is
/// read.
#[derive(Default)]
struct SymmetryBuilder {
    kind: i32,
    plane: Option<[f64; 12]>,
    isolate: Vec<i32>,
    segments: i32,
    sweep: Option<f64>,
    maps: [BTreeMap<i32, i32>; 6],
    mirror_maps: [BTreeMap<i32, i32>; 6],
}

impl SymmetryBuilder {
    /// Adds the record to the surface: kind 1 is radial (the first one is
    /// kept), kind 0 a mirror; other kinds are skipped.
    fn finish(self, surface: &mut TsmSurface) {
        let plane = self.plane.unwrap_or([0.0; 12]);
        match self.kind {
            1 if surface.radial.is_none() => {
                surface.radial = Some(RadialRecords {
                    plane,
                    isolate: self.isolate,
                    segments: self.segments,
                    sweep: self.sweep.unwrap_or(1.0),
                    maps: self.maps,
                });
            }
            0 => surface.mirrors.push(MirrorRecords {
                plane,
                isolate: self.isolate,
                maps: self.mirror_maps,
            }),
            _ => {}
        }
    }
}

fn int(field: Option<&&str>, what: &str) -> Result<i32, TsmError> {
    field
        .ok_or_else(|| bad(&format!("{what} is missing a field")))?
        .parse::<i32>()
        .map_err(|_| bad(&format!("{what} is not an integer")))
}

fn real(field: Option<&&str>, what: &str) -> Result<f64, TsmError> {
    field
        .ok_or_else(|| bad(&format!("{what} is missing a field")))?
        .parse::<f64>()
        .map_err(|_| bad(&format!("{what} is not a real")))
}

fn ints(fields: &[&str], what: &str) -> Result<Vec<i32>, TsmError> {
    fields.iter().map(|f| int(Some(f), what)).collect()
}

fn read_line(
    surface: &mut TsmSurface,
    symmetry: &mut Vec<SymmetryBuilder>,
    keyword: &str,
    rest: &[&str],
) -> Result<(), TsmError> {
    let first = rest.first();
    match keyword {
        "degree" => {
            surface.degree = first
                .ok_or_else(|| bad("degree is missing a field"))?
                .parse::<u32>()
                .map_err(|_| bad("degree is not an unsigned integer"))?;
        }
        "cap-type" => {
            let text = first.ok_or_else(|| bad("cap-type is missing a field"))?;
            surface.cap_type = CapType::from_text(text)
                .or_else(|| {
                    // A stored value of 3 or more is replaced by the default, G1.
                    text.parse::<i32>().ok().map(|v| {
                        if v >= 3 {
                            CapType::G1
                        } else {
                            CapType::from_raw(v)
                        }
                    })
                })
                .ok_or_else(|| bad("unknown cap-type"))?;
        }
        "star-smoothness" => surface.star_smoothness = int(first, "star-smoothness")?,
        "units" => {
            surface.units_multiplier = real(first, "units")?;
            surface.units_name = rest
                .get(1)
                .ok_or_else(|| bad("units has no unit word"))?
                .to_string();
        }
        "end-conditions" => {
            let text = first.ok_or_else(|| bad("end-conditions is missing a field"))?;
            surface.end_conditions = match *text {
                "OPEN" => 0,
                "MULTIPLE_KNOTS" => 1,
                "SUBD_CREASES" => 2,
                other => int(Some(&other), "end-conditions")?,
            };
        }
        "star-knot-rule" => {
            let text = first.ok_or_else(|| bad("star-knot-rule is missing a field"))?;
            surface.star_knot_rule = match *text {
                "NURCCS" => 0,
                "POLAR" => 1,
                other => int(Some(&other), "star-knot-rule")?,
            };
        }
        "f" => surface.faces.push(match first {
            None => None,
            Some(_) => Some([int(rest.first(), "f")?, int(rest.get(1), "f")?]),
        }),
        "e" => surface.edges.push(match first {
            None => None,
            Some(_) => Some((int(rest.first(), "e")?, real(rest.get(1), "e")?)),
        }),
        "v" => surface.vertices.push(match first {
            None => None,
            Some(_) => {
                let link = int(rest.first(), "v")?;
                let text = rest.get(1).ok_or_else(|| bad("v is missing a field"))?;
                let direction = VertexDirection::from_text(text)
                    .or_else(|| text.parse::<i32>().ok().and_then(VertexDirection::from_raw))
                    .ok_or_else(|| bad("v direction"))?;
                Some((link, direction))
            }
        }),
        "l" => surface.links.push(match first {
            None => None,
            Some(_) => {
                let mut cells = [0; 7];
                for (i, cell) in cells.iter_mut().enumerate() {
                    *cell = int(rest.get(i), "l")?;
                }
                Some(cells)
            }
        }),
        "ec" => {
            let edge = int(first, "ec")?;
            let value = real(rest.get(1), "ec")?;
            surface.end_condition_records.insert(edge, value);
        }
        "pp" => {
            let vertex = int(first, "pp")?;
            let mut list = ints(&rest[1..], "pp")?;
            list.sort_unstable();
            list.dedup();
            surface.poke_point_records.insert(vertex, list);
        }
        "0g" => surface.grips.push(match first {
            None => None,
            Some(_) => {
                let mut cells = [0.0; 4];
                for (i, cell) in cells.iter_mut().enumerate() {
                    *cell = real(rest.get(i), "0g")?;
                }
                Some(cells)
            }
        }),
        "0m" => read_grip_map_line(surface, rest)?,
        "100edges" => {
            surface.creases.get_or_insert_with(Default::default).edges = ints(rest, "100edges")?
        }
        "100verts" => {
            surface
                .creases
                .get_or_insert_with(Default::default)
                .vertices = ints(rest, "100verts")?;
        }
        "105sym" => symmetry.push(SymmetryBuilder {
            kind: int(first, "105sym")?,
            ..SymmetryBuilder::default()
        }),
        "105plane" | "105isolate" | "105r" | "105a" if symmetry.is_empty() => {}
        "105plane" => {
            let radial = symmetry.last_mut().expect("checked above");
            let mut plane = [0.0; 12];
            for (i, cell) in plane.iter_mut().enumerate() {
                *cell = real(rest.get(i), "105plane")?;
            }
            radial.plane = Some(plane);
        }
        "105isolate" => {
            symmetry.last_mut().expect("checked above").isolate = ints(rest, "105isolate")?
        }
        "105r" => {
            let radial = symmetry.last_mut().expect("checked above");
            let key = first.ok_or_else(|| bad("105r is missing a field"))?;
            match *key {
                "segments" => radial.segments = int(rest.get(1), "105r segments")?,
                "sweep" => radial.sweep = Some(real(rest.get(1), "105r sweep")?),
                other => {
                    if let Some(at) = RADIAL_MAP_KEYWORDS.iter().position(|k| *k == other) {
                        let values = ints(&rest[1..], "105r map")?;
                        if values.len() % 2 != 0 {
                            return Err(bad("a 105r map entry is missing its value"));
                        }
                        radial.maps[at] = values.chunks(2).map(|p| (p[0], p[1])).collect();
                    }
                }
            }
        }
        "105a" => {
            let record = symmetry.last_mut().expect("checked above");
            let key = first.ok_or_else(|| bad("105a is missing a field"))?;
            if let Some(at) = MIRROR_MAP_KEYWORDS.iter().position(|k| k == key) {
                let values = ints(&rest[1..], "105a map")?;
                if values.len() % 2 != 0 {
                    return Err(bad("a 105a map entry is missing its value"));
                }
                record.mirror_maps[at] = values.chunks(2).map(|p| (p[0], p[1])).collect();
            }
        }
        "50000grip" => surface.linked_grips.push(int(first, "50000grip")?),
        "50001vert" => surface.frozen.vertices.push(int(first, "50001vert")?),
        "50001face" => surface.frozen.faces.push(int(first, "50001face")?),
        "50001edge" => surface.frozen.edges.push(int(first, "50001edge")?),
        "50001grip" => surface.frozen.grips.push(int(first, "50001grip")?),
        "tol" => surface.tol = real(first, "tol")?,
        "geom-tol" => surface.geom_tol = real(first, "geom-tol")?,
        "ver" => surface.ver = int(first, "ver")?,
        "behavior-version" => {
            surface.behavior_version = first
                .and_then(|t| parse_version(t))
                .ok_or_else(|| bad("behavior-version is not a version"))?;
        }
        "compat-version" => {
            surface.compat_version = first
                .and_then(|t| parse_version(t))
                .ok_or_else(|| bad("compat-version is not a version"))?;
        }
        // Unknown keywords are skipped.
        _ => {}
    }
    Ok(())
}

/// Reads one `0m` line of the grip map.
fn read_grip_map_line(surface: &mut TsmSurface, rest: &[&str]) -> Result<(), TsmError> {
    let Some(key) = rest.first() else {
        return Ok(());
    };
    match *key {
        "odd-grip-map" => {
            surface.grip_map.get_or_insert_with(GripMap::default);
        }
        "gvp" | "gv" => {
            let vertex = int(rest.get(1), "0m gv")?;
            let owner = (vertex >= 0).then_some((vertex, *key == "gvp"));
            surface
                .grip_map
                .get_or_insert_with(GripMap::default)
                .owners
                .push(owner);
        }
        "cg" => {
            let vertex = int(rest.get(1), "0m cg")?;
            let n = int(rest.get(2), "0m cg")?;
            if !(0..=16).contains(&n) {
                return Err(bad("0m cg has an impossible direction count"));
            }
            let n = n as usize;
            let mut rows = Vec::with_capacity(n);
            for i in 0..n {
                let c = int(rest.get(3 + i), "0m cg")?;
                if c < 0 || c as u32 > MAX_GRIP_ROWS {
                    return Err(bad("0m cg has more grip rows than the reader accepts"));
                }
                rows.push(c as u32);
            }
            let count: u32 = (0..n).map(|k| rows[k] * (rows[(k + 1) % n] + 1)).sum();
            let mut grips = Vec::with_capacity(count as usize);
            for i in 0..count as usize {
                grips.push(int(rest.get(3 + n + i), "0m cg")?);
            }
            surface
                .grip_map
                .get_or_insert_with(GripMap::default)
                .layouts
                .insert(vertex, (rows, grips));
        }
        _ => {}
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The cage encoding (module documentation)
// ---------------------------------------------------------------------------

/// The link of `edge` that leaves `from` (one of its endpoints).
fn link_leaving(cage: &Cage, edge: u32, from: u32) -> u32 {
    let e = cage.raw_edge(edge).expect("live edge");
    if e.start().index() == from {
        e.links()[0]
    } else {
        e.links()[1]
    }
}

/// Where a link runs along a face loop: the face slot and the loop position.
type LoopPlace = (u32, usize);

/// Fills the body tables of a surface from the cage; the header and trailer
/// come from `meta`.
#[must_use]
pub fn encode_cage(cage: &Cage, meta: &TsmSurface) -> TsmSurface {
    let mut out = meta.without_tables();
    let [nf, ne, nv, nl, ng] = cage.record_lengths().map(|n| n as usize);
    let vertex_record = |v: u32| cage.raw_vertex(v).expect("live vertex").record() as i32;
    let edge_record = |e: u32| cage.raw_edge(e).expect("live edge").record() as i32;
    let face_record = |f: u32| cage.raw_face(f).expect("live face").record() as i32;

    // Face links.
    let mut places: BTreeMap<u32, LoopPlace> = BTreeMap::new();
    let mut faces = vec![None; nf];
    for face in cage.faces() {
        let slot = face.id().index();
        let (vertices, edges) = (face.raw_vertices(), face.raw_edges());
        for i in 0..vertices.len() {
            places.insert(link_leaving(cage, edges[i], vertices[i]), (slot, i));
        }
        faces[face.record() as usize] = Some([
            link_leaving(cage, edges[0], vertices[0]) as i32,
            face.flags(),
        ]);
    }
    out.faces = faces;

    // Links, edges and end conditions.
    let mut links: Vec<Option<[i32; 7]>> = vec![None; nl];
    let mut edges = vec![None; ne];
    let mut outer = Vec::new();
    for edge in cage.edges() {
        let slot = edge.id().index();
        edges[edge.record() as usize] = Some((edge.links()[0] as i32, edge.knot_interval()));
        if let Some(value) = edge.end_condition() {
            out.end_condition_records
                .insert(edge.record() as i32, value);
        }
        for side in 0..2 {
            let link = edge.links()[side];
            let origin = if side == 0 {
                edge.start().index()
            } else {
                edge.end().index()
            };
            let opp = edge.links()[1 - side] as i32;
            let cells = match places.get(&link) {
                Some(&(face, i)) => {
                    let f = cage.raw_face(face).expect("live face");
                    let (vertices, loop_edges) = (f.raw_vertices(), f.raw_edges());
                    let n = vertices.len();
                    let prev =
                        link_leaving(cage, loop_edges[(i + n - 1) % n], vertices[(i + n - 1) % n]);
                    let next = link_leaving(cage, loop_edges[(i + 1) % n], vertices[(i + 1) % n]);
                    let flags = i32::from(f.raw_t_junctions().contains(&origin));
                    [
                        prev as i32,
                        next as i32,
                        opp,
                        vertex_record(origin),
                        face_record(face),
                        edge.record() as i32,
                        flags,
                    ]
                }
                None => {
                    outer.push((link, slot, origin));
                    let flags = if cage.raw_vertex_faces(origin).len() == 1 {
                        2
                    } else {
                        1
                    };
                    [
                        -1,
                        -1,
                        opp,
                        vertex_record(origin),
                        -1,
                        edge.record() as i32,
                        flags,
                    ]
                }
            };
            links[link as usize] = Some(cells);
        }
    }
    // Border links: the next one leaves this link's destination; it is found
    // by turning around the destination through the faces there.
    for &(link, edge, origin) in &outer {
        let destination = cage.raw_edge(edge).expect("live").other(origin);
        let mut t = link_leaving(cage, edge, destination);
        let mut next = t;
        for _ in 0..nl {
            let Some(&(face, i)) = places.get(&t) else {
                next = t;
                break;
            };
            let f = cage.raw_face(face).expect("live face");
            let n = f.raw_vertices().len();
            let candidate = link_leaving(cage, f.raw_edges()[(i + n - 1) % n], destination);
            next = candidate;
            if !places.contains_key(&candidate) {
                break;
            }
            t = candidate;
        }
        links[link as usize].as_mut().expect("written")[1] = next as i32;
        if let Some(cells) = links[next as usize].as_mut()
            && cells[4] == -1
        {
            cells[0] = link as i32;
        }
    }
    out.links = links;
    out.edges = edges;

    // Vertices, poke points.
    let live_link = |link: u32| (link as usize) < nl && out.links[link as usize].is_some();
    let mut vertices = vec![None; nv];
    for v in cage.vertices() {
        let orientation = v
            .orientation()
            .filter(|&l| live_link(l))
            .map_or(-1, |l| l as i32);
        vertices[v.record() as usize] = Some((orientation, v.direction()));
        if !v.poke_points().is_empty() {
            out.poke_point_records
                .insert(v.record() as i32, v.poke_points().to_vec());
        }
    }
    out.vertices = vertices;

    // Grips and the grip map.
    let grip_record = |g: CageGripRef| cage.grip(g).expect("live grip").record() as i32;
    let mut grips = vec![None; ng];
    let mut owners = vec![None; ng];
    let mut layouts = BTreeMap::new();
    let mut needs_map = ng != nv;
    for v in cage.vertices() {
        let list = v.grips();
        if list.len() > 1 || grip_record(list[0]) != v.record() as i32 {
            needs_map = true;
        }
        for (i, &g) in list.iter().enumerate() {
            owners[grip_record(g) as usize] = Some((v.record() as i32, i == 0));
        }
        if list.len() > 1 {
            layouts.insert(
                v.record() as i32,
                (
                    v.grip_rows().to_vec(),
                    list[1..].iter().map(|&g| grip_record(g)).collect(),
                ),
            );
        }
    }
    for g in cage.grips() {
        let p = g.position();
        grips[g.record() as usize] = Some([p.x, p.y, p.z, g.weight()]);
    }
    out.grips = grips;
    if needs_map {
        out.grip_map = Some(GripMap { owners, layouts });
    }

    // Extensions.
    if cage.has_crease_records() {
        let mut edges: Vec<i32> = cage
            .edges()
            .filter(|e| e.is_creased())
            .map(|e| e.record() as i32)
            .collect();
        edges.sort_unstable();
        let mut vertices: Vec<i32> = cage
            .vertices()
            .filter(|v| v.is_sharp())
            .map(|v| v.record() as i32)
            .collect();
        vertices.sort_unstable();
        out.creases = Some(CreaseRecords { edges, vertices });
    }
    if let Some(radial) = cage.radial() {
        let map = |forward: &BTreeMap<u32, u32>, record: &dyn Fn(u32) -> i32| {
            let f: BTreeMap<i32, i32> = forward
                .iter()
                .map(|(&a, &b)| (record(a), record(b)))
                .collect();
            let r: BTreeMap<i32, i32> = f.iter().map(|(&a, &b)| (b, a)).collect();
            (f, r)
        };
        let (ef, er) = map(&radial.edges, &edge_record);
        let (ff, fr) = map(&radial.faces, &face_record);
        let (vf, vr) = map(&radial.vertices, &vertex_record);
        let mut isolate: Vec<i32> = radial.isolate.iter().map(|&f| face_record(f)).collect();
        isolate.sort_unstable();
        out.radial = Some(RadialRecords {
            plane: radial.plane,
            isolate,
            segments: radial.segments,
            sweep: radial.sweep,
            maps: [ef, er, ff, fr, vf, vr],
        });
    }
    out.mirrors = cage
        .mirrors()
        .iter()
        .map(|mirror| {
            let split = |map: &BTreeMap<u32, (u32, bool)>, record: &dyn Fn(u32) -> i32| {
                let mut flagged = BTreeMap::new();
                let mut plain = BTreeMap::new();
                for (&a, &(b, flag)) in map {
                    let side = if flag { &mut flagged } else { &mut plain };
                    side.insert(record(a), record(b));
                }
                (flagged, plain)
            };
            let (fr, f) = split(&mirror.faces, &face_record);
            let (er, e) = split(&mirror.edges, &edge_record);
            let (vr, v) = split(&mirror.vertices, &vertex_record);
            let mut isolate: Vec<i32> = mirror.isolate.iter().map(|&f| face_record(f)).collect();
            isolate.sort_unstable();
            MirrorRecords {
                plane: mirror.plane,
                isolate,
                maps: [fr, er, vr, f, e, v],
            }
        })
        .collect();
    let sorted = |mut v: Vec<i32>| {
        v.sort_unstable();
        v
    };
    out.linked_grips = sorted(
        cage.grips()
            .filter(|g| g.is_linked())
            .map(|g| g.record() as i32)
            .collect(),
    );
    out.frozen = FrozenRecords {
        vertices: sorted(
            cage.vertices()
                .filter(|v| v.is_immobilized())
                .map(|v| v.record() as i32)
                .collect(),
        ),
        faces: sorted(
            cage.faces()
                .filter(|f| f.is_immobilized())
                .map(|f| f.record() as i32)
                .collect(),
        ),
        edges: sorted(
            cage.edges()
                .filter(|e| e.is_immobilized())
                .map(|e| e.record() as i32)
                .collect(),
        ),
        grips: sorted(
            cage.grips()
                .filter(|g| g.is_frozen())
                .map(|g| g.record() as i32)
                .collect(),
        ),
    };
    out
}

type CageGripRef = crate::cage::CageGripId;

/// A record number that must name a live record of a table.
fn live_record<T>(table: &[Option<T>], id: i32, what: &str) -> Result<u32, TsmError> {
    if id < 0 || id as usize >= table.len() || table[id as usize].is_none() {
        return Err(bad(&format!("{what} names a record that does not exist")));
    }
    Ok(id as u32)
}

/// Rebuilds a cage from the body tables of a surface. Every cross reference
/// is checked; a table that does not describe a cage fails with
/// [`TsmErrorKind::Malformed`].
pub fn decode_cage(surface: &TsmSurface) -> Result<Cage, TsmError> {
    let (nv, ng) = (surface.vertices.len(), surface.grips.len());
    let links = &surface.links;

    // Grip owners.
    let mut owners: Vec<Option<(u32, bool)>> = vec![None; ng];
    match &surface.grip_map {
        Some(map) => {
            if map.owners.len() > ng {
                return Err(bad("the grip map names more grips than the table holds"));
            }
            for (g, owner) in map.owners.iter().enumerate() {
                if let Some((vertex, primary)) = owner {
                    let vertex = live_record(&surface.vertices, *vertex, "a grip owner")?;
                    owners[g] = Some((vertex, *primary));
                }
            }
        }
        None => {
            for (g, owner) in owners.iter_mut().enumerate() {
                if surface.grips[g].is_some() {
                    let vertex = live_record(&surface.vertices, g as i32, "a grip")?;
                    *owner = Some((vertex, true));
                }
            }
        }
    }
    let mut grips: Vec<Option<RawGrip>> = Vec::with_capacity(ng);
    for (g, record) in surface.grips.iter().enumerate() {
        grips.push(match (record, owners[g]) {
            (Some([x, y, z, w]), Some((vertex, primary))) => Some(RawGrip {
                vertex,
                position: Point3::new(*x, *y, *z),
                is_tangency: !primary,
                is_linked: false,
                is_frozen: false,
                weight: *w,
            }),
            (Some(_), None) => return Err(bad("a grip has no owning vertex")),
            (None, Some(_)) => return Err(bad("the grip map names a free grip")),
            (None, None) => None,
        });
    }

    // Vertices and their grips.
    let mut vertices: Vec<Option<RawVertex>> = Vec::with_capacity(nv);
    for (v, record) in surface.vertices.iter().enumerate() {
        let Some((orientation, direction)) = record else {
            vertices.push(None);
            continue;
        };
        let owned: Vec<(u32, bool)> = owners
            .iter()
            .enumerate()
            .filter_map(|(g, o)| {
                o.filter(|(owner, _)| *owner as usize == v)
                    .map(|(_, p)| (g as u32, p))
            })
            .collect();
        let primaries: Vec<u32> = owned.iter().filter(|(_, p)| *p).map(|(g, _)| *g).collect();
        let [primary] = primaries.as_slice() else {
            return Err(bad("a vertex does not have exactly one position grip"));
        };
        let extras: Vec<u32> = owned.iter().filter(|(_, p)| !*p).map(|(g, _)| *g).collect();
        let layout = surface
            .grip_map
            .as_ref()
            .and_then(|m| m.layouts.get(&(v as i32)));
        let (rows, list) = match layout {
            Some((rows, list)) => {
                if rows.len() != 4 {
                    return Err(bad("a grip layout does not have four directions"));
                }
                let mut ordered = Vec::with_capacity(list.len());
                for &g in list {
                    let g = live_record(&surface.grips, g, "a grip layout")?;
                    if !extras.contains(&g) || ordered.contains(&g) {
                        return Err(bad("a grip layout names a grip the vertex does not own"));
                    }
                    ordered.push(g);
                }
                if ordered.len() != extras.len() {
                    return Err(bad("a grip layout leaves out grips of its vertex"));
                }
                ([rows[0], rows[1], rows[2], rows[3]], ordered)
            }
            None => ([extras.len() as u32, 0, 0, 0], extras),
        };
        let orientation = match *orientation {
            -1 => None,
            l => Some(live_record(links, l, "a v record")?),
        };
        let mut grips_of = vec![*primary];
        grips_of.extend(list);
        vertices.push(Some(RawVertex {
            position: grips[*primary as usize].as_ref().expect("live").position,
            grips: grips_of,
            grip_rows: rows,
            is_immobilized: false,
            orientation,
            direction: *direction,
            is_sharp: false,
            poke_points: Vec::new(),
        }));
    }

    // Edges from their links.
    let link = |id: i32, what: &str| -> Result<[i32; 7], TsmError> {
        let l = live_record(links, id, what)?;
        Ok(links[l as usize].expect("live"))
    };
    let mut edges: Vec<Option<RawEdge>> = Vec::with_capacity(surface.edges.len());
    for (e, record) in surface.edges.iter().enumerate() {
        let Some((origin, interval)) = record else {
            edges.push(None);
            continue;
        };
        let a = link(*origin, "an e record")?;
        let b = link(a[2], "an l opp field")?;
        if b[2] != *origin || a[5] != e as i32 || b[5] != e as i32 {
            return Err(bad("an edge's two links do not pair up"));
        }
        let start = live_record(&surface.vertices, a[3], "an l vertex field")?;
        let end = live_record(&surface.vertices, b[3], "an l vertex field")?;
        if start == end {
            return Err(bad("an edge starts and ends at one vertex"));
        }
        edges.push(Some(RawEdge {
            start,
            end,
            links: [*origin as u32, a[2] as u32],
            is_creased: false,
            is_immobilized: false,
            knot_interval: *interval,
            end_condition: None,
        }));
    }
    for (l, cells) in links.iter().enumerate() {
        if let Some(c) = cells {
            let edge = live_record(&surface.edges, c[5], "an l edge field")?;
            let pair = edges[edge as usize].as_ref().expect("live").links;
            if !pair.contains(&(l as u32)) {
                return Err(bad("a link is not one of its edge's links"));
            }
        }
    }

    // Faces from their link loops.
    let mut faces: Vec<Option<RawFace>> = Vec::with_capacity(surface.faces.len());
    let mut face_links = vec![0usize; surface.faces.len()];
    for (f, record) in surface.faces.iter().enumerate() {
        let Some([origin, flags]) = record else {
            faces.push(None);
            continue;
        };
        let mut loop_vertices = Vec::new();
        let mut loop_edges = Vec::new();
        let mut t_junctions = Vec::new();
        let mut at = *origin;
        loop {
            let c = link(at, "an f record or l next field")?;
            if c[4] != f as i32 {
                return Err(bad("a face loop runs through a link of another face"));
            }
            let next = link(c[1], "an l next field")?;
            if next[0] != at {
                return Err(bad("a face loop's prev and next fields disagree"));
            }
            let opp = link(c[2], "an l opp field")?;
            if opp[3] != next[3] {
                return Err(bad("a face loop is not connected"));
            }
            loop_vertices.push(c[3] as u32);
            loop_edges.push(c[5] as u32);
            if c[6] & 3 == 1 {
                t_junctions.push(c[3] as u32);
            }
            if loop_vertices.len() > links.len() {
                return Err(bad("a face loop does not close"));
            }
            at = c[1];
            if at == *origin {
                break;
            }
        }
        if loop_vertices.len() < 2 {
            return Err(bad("a face loop is too short"));
        }
        face_links[f] = loop_vertices.len();
        faces.push(Some(RawFace {
            vertices: loop_vertices,
            edges: loop_edges,
            t_junctions,
            is_immobilized: false,
            flags: *flags,
        }));
    }
    let mut counted = vec![0usize; surface.faces.len()];
    for c in links.iter().flatten() {
        if c[4] != -1 {
            let f = live_record(&surface.faces, c[4], "an l face field")?;
            counted[f as usize] += 1;
        }
    }
    if counted != face_links {
        return Err(bad("a link names a face whose loop does not reach it"));
    }

    // Records keyed by entity.
    for (&e, &value) in &surface.end_condition_records {
        let e = live_record(&surface.edges, e, "an ec record")?;
        edges[e as usize].as_mut().expect("live").end_condition = Some(value);
    }
    for (&v, list) in &surface.poke_point_records {
        let v = live_record(&surface.vertices, v, "a pp record")?;
        vertices[v as usize].as_mut().expect("live").poke_points = list.clone();
    }
    if let Some(creases) = &surface.creases {
        for &e in &creases.edges {
            let e = live_record(&surface.edges, e, "a crease record")?;
            edges[e as usize].as_mut().expect("live").is_creased = true;
        }
        for &v in &creases.vertices {
            let v = live_record(&surface.vertices, v, "a crease record")?;
            vertices[v as usize].as_mut().expect("live").is_sharp = true;
        }
    }
    for &g in &surface.linked_grips {
        let g = live_record(&surface.grips, g, "a linked-grip record")?;
        grips[g as usize].as_mut().expect("live").is_linked = true;
    }
    let frozen = &surface.frozen;
    for &v in &frozen.vertices {
        let v = live_record(&surface.vertices, v, "a frozen-vertex record")?;
        vertices[v as usize].as_mut().expect("live").is_immobilized = true;
    }
    for &f in &frozen.faces {
        let f = live_record(&surface.faces, f, "a frozen-face record")?;
        faces[f as usize].as_mut().expect("live").is_immobilized = true;
    }
    for &e in &frozen.edges {
        let e = live_record(&surface.edges, e, "a frozen-edge record")?;
        edges[e as usize].as_mut().expect("live").is_immobilized = true;
    }
    for &g in &frozen.grips {
        let g = live_record(&surface.grips, g, "a frozen-grip record")?;
        grips[g as usize].as_mut().expect("live").is_frozen = true;
    }
    let radial = match &surface.radial {
        Some(r) => {
            let slots =
                |map: &BTreeMap<i32, i32>, table: usize| -> Result<BTreeMap<u32, u32>, TsmError> {
                    map.iter()
                        .map(|(&a, &b)| {
                            if a < 0 || b < 0 || a as usize >= table || b as usize >= table {
                                Err(bad("a 105r map entry names a record that does not exist"))
                            } else {
                                Ok((a as u32, b as u32))
                            }
                        })
                        .collect()
                };
            let isolate = r
                .isolate
                .iter()
                .map(|&f| live_record(&surface.faces, f, "a 105isolate record"))
                .collect::<Result<Vec<u32>, TsmError>>()?;
            Some(Radial {
                plane: r.plane,
                segments: r.segments,
                sweep: r.sweep,
                isolate,
                edges: slots(&r.maps[0], surface.edges.len())?,
                faces: slots(&r.maps[2], surface.faces.len())?,
                vertices: slots(&r.maps[4], surface.vertices.len())?,
            })
        }
        None => None,
    };
    let mut mirrors = Vec::new();
    for m in &surface.mirrors {
        let join = |flagged: &BTreeMap<i32, i32>,
                    plain: &BTreeMap<i32, i32>,
                    table: usize|
         -> Result<BTreeMap<u32, (u32, bool)>, TsmError> {
            let mut out = BTreeMap::new();
            for (map, flag) in [(flagged, true), (plain, false)] {
                for (&a, &b) in map {
                    if a < 0 || b < 0 || a as usize >= table || b as usize >= table {
                        return Err(bad("a 105a map entry names a record that does not exist"));
                    }
                    out.insert(a as u32, (b as u32, flag));
                }
            }
            Ok(out)
        };
        let isolate = m
            .isolate
            .iter()
            .map(|&f| live_record(&surface.faces, f, "a 105isolate record"))
            .collect::<Result<Vec<u32>, TsmError>>()?;
        mirrors.push(Mirror {
            plane: m.plane,
            isolate,
            faces: join(&m.maps[0], &m.maps[3], surface.faces.len())?,
            edges: join(&m.maps[1], &m.maps[4], surface.edges.len())?,
            vertices: join(&m.maps[2], &m.maps[5], surface.vertices.len())?,
        });
    }
    let mut cage = Cage::from_raw_parts(faces, edges, vertices, grips, surface.creases.is_some());
    cage.set_radial(radial);
    cage.set_mirrors(mirrors);
    Ok(cage)
}

/// The compatibility version the reader gives a surface whose text carries
/// none: the largest entry of the compatibility table that is not above the
/// behaviour version, or 0 when the behaviour version is not a known one.
#[must_use]
pub fn compat_version_for(behavior: u32) -> u32 {
    if !KNOWN_BEHAVIOR_VERSIONS.contains(&behavior) {
        return 0;
    }
    COMPAT_VERSIONS
        .iter()
        .copied()
        .filter(|&v| v <= behavior)
        .max()
        .unwrap_or(0)
}

/// The behaviour versions the kernel knows.
const KNOWN_BEHAVIOR_VERSIONS: &[u32] = &[
    4_000_001,
    4_001_000,
    4_002_000,
    4_002_001,
    4_002_002,
    4_002_003,
    4_002_004,
    4_002_005,
    4_002_006,
    4_003_000,
    4_003_001,
    4_003_002,
    4_003_003,
    4_004_000,
    5_000_000,
    5_000_001,
    5_001_000,
    5_002_000,
    5_003_000,
    5_004_000,
    5_005_000,
    6_000_000,
    6_001_000,
    6_002_000,
    6_003_000,
    6_004_000,
    6_004_001,
    6_005_000,
    6_006_000,
    6_007_000,
    6_008_000,
    6_009_000,
    6_009_001,
    6_009_002,
    6_009_003,
    7_000_000,
    7_000_001,
    7_000_002,
    7_000_003,
    7_001_000,
    7_001_001,
    7_002_000,
    7_002_001,
    8_000_000,
    8_001_000,
    8_001_001,
    8_002_000,
    8_003_000,
    8_003_001,
    9_000_000,
    9_000_001,
    9_001_000,
    9_001_001,
    9_002_000,
    9_003_000,
    9_004_000,
    9_005_000,
    9_005_001,
    10_000_000,
    10_001_000,
    10_002_000,
    10_002_001,
    10_003_000,
    10_003_001,
    10_003_002,
    10_003_003,
    11_000_000,
    11_000_001,
    11_001_000,
    11_002_000,
    11_002_001,
    11_002_002,
    11_003_000,
    11_003_001,
    11_004_000,
    11_004_001,
    11_004_002,
    11_004_003,
    12_000_000,
    12_001_000,
    12_001_001,
    12_001_002,
    12_001_003,
    12_002_000,
    12_002_001,
    12_003_000,
    12_003_001,
    13_000_000,
    13_001_000,
    13_002_000,
    13_002_001,
    13_003_000,
    14_000_000,
    14_001_000,
    14_001_001,
    14_002_000,
    2_000_000_000,
];

/// The compatibility table. (The kernel also lists 11.2.0, which it never
/// chooses; it is left out.)
const COMPAT_VERSIONS: &[u32] = &[
    4_000_001,
    4_001_000,
    4_002_000,
    4_002_001,
    4_002_002,
    4_002_003,
    4_002_004,
    4_002_005,
    4_002_006,
    4_003_000,
    4_003_001,
    4_003_002,
    4_003_003,
    4_004_000,
    5_000_000,
    5_001_000,
    6_000_000,
    6_002_000,
    6_004_000,
    6_006_000,
    6_007_000,
    7_000_000,
    7_001_000,
    7_002_000,
    8_000_000,
    8_001_000,
    9_001_000,
    9_002_000,
    10_001_000,
    10_003_000,
    11_000_000,
    11_003_000,
    12_001_003,
    13_001_000,
    13_003_000,
    2_000_000_000,
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tsm::VertexDirection;

    #[test]
    fn fmt_real_18_matches_the_percent_g_rule() {
        assert_eq!(fmt_real_18(1.0), "1");
        assert_eq!(fmt_real_18(-1.0), "-1");
        assert_eq!(fmt_real_18(0.5), "0.5");
        assert_eq!(fmt_real_18(1.5), "1.5");
        assert_eq!(fmt_real_18(0.1), "0.100000000000000006");
        assert_eq!(fmt_real_18(0.0001), "0.000100000000000000005");
        assert_eq!(fmt_real_18(123.456), "123.456000000000003");
        assert_eq!(fmt_real_18(1e-5), "1.00000000000000008e-05");
        assert_eq!(fmt_real_18(1e18), "1e+18");
        assert_eq!(fmt_real_18(1e17), "100000000000000000");
        assert_eq!(fmt_real_18(0.0), "0");
        assert_eq!(fmt_real_18(-0.0), "-0");
        assert_eq!(fmt_real_18(f64::NAN), "nan");
        assert_eq!(fmt_real_18(f64::INFINITY), "inf");
        assert_eq!(fmt_real_18(1.0 / 3.0), "0.333333333333333315");
        assert_eq!(
            fmt_real_18(0.666_666_666_666_666_629_659_232_512_495),
            "0.66666666666666663"
        );
    }

    #[test]
    fn compat_versions_follow_the_table() {
        assert_eq!(compat_version_for(4_000_001), 4_000_001);
        assert_eq!(compat_version_for(14_002_000), 13_003_000);
        assert_eq!(compat_version_for(11_002_001), 11_000_000);
        assert_eq!(compat_version_for(12_001_003), 12_001_003);
        assert_eq!(compat_version_for(2_000_000_000), 2_000_000_000);
        assert_eq!(compat_version_for(14_002_001), 0);
    }

    #[test]
    fn versions_are_dotted() {
        assert_eq!(version_text(14_002_000), "14.2.0");
        assert_eq!(version_text(4_000_001), "4.0.1");
        assert_eq!(parse_version("13.3.0"), Some(13_003_000));
        assert_eq!(parse_version("0.0.0"), Some(0));
        assert_eq!(parse_version("7"), Some(7));
        assert_eq!(parse_version("1.2"), None);
        assert_eq!(parse_version("1.2000.0"), None);
    }

    #[test]
    fn an_empty_surface_has_the_new_surface_header_and_trailer() {
        let text = write_tsm(&TsmSurface::new());
        assert_eq!(
            text,
            "#TS0200\n\ndegree 3\ncap-type G1CAPS\nstar-smoothness 0\nunits 1 meters\n\
             end-conditions SUBD_CREASES\nstar-knot-rule NURCCS\n\n\
             tol 1.00000000000000008e-05\ngeom-tol 1.00000000000000008e-05\nver 1\n\
             behavior-version 14.2.0\ncompat-version 13.3.0\n"
        );
        assert_eq!(read_tsm(&text).unwrap(), TsmSurface::new());
    }

    #[test]
    fn free_records_are_bare_and_keep_their_numbers() {
        let mut surface = TsmSurface::new();
        surface.faces = vec![Some([3, 0]), None, Some([5, 1])];
        surface.vertices = vec![None, Some((2, VertexDirection::West))];
        surface.grips = vec![Some([1.0, 2.0, 3.0, 1.0]), None];
        let text = write_tsm(&surface);
        assert!(text.contains("f 3 0\nf\nf 5 1\n"));
        assert!(text.contains("v\nv 2 WEST\n"));
        assert!(text.contains("0g 1 2 3 1\n0g\n"));
        assert_eq!(read_tsm(&text).unwrap(), surface);
    }

    #[test]
    fn extension_records_are_written_in_extension_order_before_the_empty_line() {
        let mut surface = TsmSurface::new();
        surface.creases = Some(CreaseRecords {
            edges: vec![1, 4],
            vertices: vec![],
        });
        surface.linked_grips = vec![2];
        surface.frozen.faces = vec![0];
        surface.frozen.edges = vec![3];
        let text = write_tsm(&surface);
        assert!(
            text.contains("100edges 1 4\n100verts\n50000grip 2\n50001face 0\n50001edge 3\n\ntol ")
        );
        assert_eq!(read_tsm(&text).unwrap(), surface);
    }

    #[test]
    fn the_reader_tolerates_spacing_order_and_unknown_lines() {
        let text = "#TS0200\r\n\r\n  star-knot-rule\tPOLAR\r\ndegree 3 extra\r\n\
                    some-keyword 1 2 3\r\nf 0 0\r\nunits 2.5 cm\r\nver 4\r\n";
        let surface = read_tsm(text).unwrap();
        assert_eq!(surface.star_knot_rule, 1);
        assert_eq!(surface.faces, vec![Some([0, 0])]);
        assert_eq!(surface.units_multiplier, 2.5);
        assert_eq!(surface.units_name, "cm");
        assert_eq!(surface.ver, 4);
        // Missing lines keep the reader defaults, then the completion rules
        // run: MULTIPLE_KNOTS stays, geom-tol takes tol, behaviour 4.0.1.
        assert_eq!(surface.end_conditions, 1);
        assert_eq!(surface.geom_tol, DEFAULT_TOLERANCE);
        assert_eq!(surface.behavior_version, 4_000_001);
        assert_eq!(surface.compat_version, compat_version_for(4_000_001));
    }

    #[test]
    fn crease_records_and_subd_creases_raise_the_behaviour_version() {
        let creased = read_tsm("#TS0200\n100edges\nend-conditions OPEN\n").unwrap();
        assert_eq!(creased.end_conditions, 2);
        assert_eq!(creased.behavior_version, 4_002_000);
        let subd = read_tsm("#TS0200\nend-conditions SUBD_CREASES\n").unwrap();
        assert_eq!(subd.behavior_version, 4_002_000);
        let kept =
            read_tsm("#TS0200\nend-conditions SUBD_CREASES\nbehavior-version 14.2.0\n").unwrap();
        assert_eq!(kept.behavior_version, 14_002_000);
        assert_eq!(kept.compat_version, 13_003_000);
    }

    #[test]
    fn short_or_non_numeric_records_fail_and_the_last_ec_wins() {
        for text in [
            "#TS0200\nf 1\n",
            "#TS0200\nl 1 2 3\n",
            "#TS0200\ne x 1\n",
            "#TS0200\n0g 1 2\n",
        ] {
            assert_eq!(
                read_tsm(text).unwrap_err().kind(),
                TsmErrorKind::Malformed,
                "{text}"
            );
        }
        let surface = read_tsm("#TS0200\nec 2 0\nec 2 5\n").unwrap();
        assert_eq!(surface.end_condition_records.get(&2), Some(&5.0));
    }

    #[test]
    fn the_reader_refuses_anything_but_the_tag() {
        for text in [
            "",
            "#TS020",
            "#TS0100\n",
            "TS0200\n",
            "not a tsm file at all",
        ] {
            assert_eq!(read_tsm(text).unwrap_err().kind(), TsmErrorKind::BadTag);
        }
    }

    #[test]
    fn the_stream_reader_checks_the_tag_and_its_bound() {
        let err = read_tsm_stream(std::io::Cursor::new(b"#TS0100 and more".to_vec())).unwrap_err();
        assert_eq!(err.kind(), TsmErrorKind::BadTag);
        let endless = std::io::repeat(b' ');
        let tagged = std::io::Read::chain(std::io::Cursor::new(TSM_TAG.to_vec()), endless);
        assert_eq!(
            read_tsm_stream(tagged).unwrap_err().kind(),
            TsmErrorKind::TooLarge
        );
    }

    #[test]
    fn a_series_splits_at_each_tag_line_and_fails_as_a_whole() {
        let mut a = TsmSurface::new();
        a.degree = 3;
        let mut b = TsmSurface::new();
        b.degree = 1;
        let text = format!("{}{}", write_tsm(&a), write_tsm(&b));
        let series = read_tss(&text).unwrap();
        assert_eq!(series.len(), 2);
        assert_eq!(series[0], read_tsm(&write_tsm(&a)).unwrap());
        assert_eq!(series[1], read_tsm(&write_tsm(&b)).unwrap());
        assert_eq!(read_tss(&write_tsm(&a)).unwrap().len(), 1);
        let broken = format!("{}#TS0200\nf 1\n", write_tsm(&a));
        assert_eq!(
            read_tss(&broken).unwrap_err().kind(),
            TsmErrorKind::Malformed
        );
        assert_eq!(read_tss("").unwrap_err().kind(), TsmErrorKind::BadTag);
        assert_eq!(
            read_tss(" #TS0200\n").unwrap_err().kind(),
            TsmErrorKind::BadTag
        );
    }

    #[test]
    fn grip_map_lines_round_trip() {
        let mut surface = TsmSurface::new();
        surface.grip_map = Some(GripMap {
            owners: vec![Some((0, true)), Some((0, false)), Some((1, true))],
            layouts: [(0, (vec![1, 0, 0, 0], vec![1]))].into_iter().collect(),
        });
        let text = write_tsm(&surface);
        assert!(
            text.contains("0m odd-grip-map\n0m gvp 0\n0m gv 0\n0m gvp 1\n0m cg 0 4 1 0 0 0 1\n")
        );
        assert_eq!(read_tsm(&text).unwrap(), surface);
        let too_many = text.replace("0m cg 0 4 1 0 0 0 1", "0m cg 0 4 17 0 0 0 1");
        assert!(read_tsm(&too_many).is_err());
    }

    #[test]
    fn cap_type_and_direction_values() {
        assert_eq!(CapType::from_raw(1), CapType::G1);
        assert_eq!(CapType::from_raw(9), CapType::Invalid);
        assert_eq!(VertexDirection::from_raw(6), Some(VertexDirection::Invalid));
        assert_eq!(VertexDirection::from_raw(7), None);
        assert_eq!(end_conditions_text(2), "SUBD_CREASES");
        assert_eq!(star_knot_rule_text(0), "NURCCS");
    }
}
