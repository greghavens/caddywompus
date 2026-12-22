//! The TSM line-oriented ASCII format of the T-Spline kernel (§5.4).
//!
//! The format is the text of `getTSMDescription`, `saveAsTSMFile`,
//! `addByTSMDescription` and `addByTSMFile`. Every real is written with **18
//! significant digits**. A reader accepts only text whose first seven bytes are
//! the version tag `#TS0200`; anything else is refused ([`TsmErrorKind::BadTag`]),
//! which `addByTSMDescription` reports as code 3.
//!
//! Layout, in order: the seven-byte tag followed by two LFs; six header
//! lines (`degree`, `cap-type`, `star-smoothness`, `units`, `end-conditions`,
//! `star-knot-rule`), each a keyword, one space and a value; the body
//! records in the fixed order `f`, `e`, `v`, `l` slot tables, then `ec` and
//! `pp` records from two sorted maps, an optional unidentified block between
//! `pp` and `g`, the `g` table, then the per-entry list records (keywords not
//! yet identified) and the five trailing lines `tol`, `geom-tol`, `ver`,
//! `behavior-version`, `compat-version`. In the five slot tables every slot
//! from 1 to the table size gets one line and a free (deleted) slot is the
//! bare letter; record numbers are positional and 1-based. In the `g` table
//! both a used and a free slot start with `0g` (unusual; UNCERTAIN-13).
//! Integers are 32-bit and written in decimal without padding; reals use the
//! C++ stream default notation at 18 significant digits (as `%.18g`). Every
//! line ends with a single LF, the last one included.
//!
//! **Cage encoding.** The meaning of each body-record field in the reference
//! kernel is UNCERTAIN-13. This crate gives the tables one meaning of its own,
//! so that a body is built, imported, edited and serialized from one model: the
//! cage ([`encode_cage`], [`decode_cage`]). Records are numbered from 1 and
//! "none" is `-1`:
//!
//! * `g` *k*: grip slot *k* — position `x y z` and its weight.
//! * `v` *i*: vertex slot *i* — the number of its position grip, and the
//!   preserved direction field.
//! * `e` *j*: edge slot *j* — the number of its structural link, and its knot
//!   interval.
//! * `f` *n*: face slot *n* — the number of its first loop link, and its flags
//!   (bit 0: immobilized).
//! * `l`: links, seven integers `face edge origin destination next previous
//!   flags`. Each live edge has one structural link first (face `-1`, origin =
//!   start, destination = end, no neighbours; flag bit 0: edge immobilized);
//!   then each live face lists one link per side in loop order (flag bit 0:
//!   the origin vertex is a T-junction of the face).
//! * `ec`: one record per creased edge, keyed by the edge number, value 1.
//! * `pp`: one record per vertex with state beyond the defaults, keyed by the
//!   vertex number: `flags positionGripLinked` (flag bit 0: immobilized), then
//!   one `grip linked` pair per tangency handle.

use std::collections::{BTreeMap, HashSet};
use std::fmt;
use std::io::Read;

use cw_math::Point3;

use crate::cage::{Cage, RawEdge, RawFace, RawGrip, RawVertex};

/// The seven-byte version tag (§5.4). The reader reads exactly these seven
/// bytes and refuses anything else ([`TsmErrorKind::BadTag`]).
pub const TSM_TAG: [u8; 7] = *b"#TS0200";

/// The largest TSM text the readers accept, in bytes. The block container of
/// §5.4 refuses a declared size above this value, and the readers apply the
/// same bound to plain text and files.
pub const MAX_TSM_BYTES: usize = 0x1000_0000;
/// The most records any one table (each slot table, each sorted map, each
/// unidentified block) may hold.
pub const MAX_TABLE_RECORDS: usize = 1 << 22;
/// The longest integer list a `pp` record may carry.
pub const MAX_PP_LIST: usize = 1 << 16;
/// The longest raw line an unidentified block may carry, in bytes.
pub const MAX_RAW_LINE: usize = 1 << 16;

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

/// The kernel surface as the TSM text carries it (§5.4).
///
/// The five slot tables (`faces`, `edges`, `vertices`, `links`, `grips`) are
/// positional: index `i` is slot `i + 1`, and `None` is a free (deleted)
/// slot, which keeps its number. `eces` and `pps` are the two sorted maps:
/// the writer emits them in key order whatever order the entries were added
/// in. `optional_block` and `extra_records` hold the raw lines of the two
/// unidentified record blocks (between `pp` and `g`, and after the `g`
/// table), written verbatim before the trailing records.
#[derive(Clone, Debug, PartialEq)]
pub struct TsmSurface {
    /// `degree`: an unsigned integer.
    pub degree: u32,
    /// `cap-type`.
    pub cap_type: CapType,
    /// `star-smoothness`: a signed integer.
    pub star_smoothness: i32,
    /// `units`: the real multiplier.
    pub units_multiplier: f64,
    /// `units`: the unit name text after the multiplier.
    pub units_name: String,
    /// `end-conditions`: the stored integer (0 `OPEN`, 1 `MULTIPLE_KNOTS`,
    /// 2 `SUBD_CREASES`; anything else is written as the integer).
    pub end_conditions: i32,
    /// `star-knot-rule`: the stored integer (0 `NURCCS`, 1 `POLAR`;
    /// anything else is written as the integer).
    pub star_knot_rule: i32,
    /// The `f` slot table: two integers per used slot.
    pub faces: Vec<Option<[i32; 2]>>,
    /// The `e` slot table: an integer and a real per used slot.
    pub edges: Vec<Option<(i32, f64)>>,
    /// The `v` slot table: an integer and a direction per used slot.
    pub vertices: Vec<Option<(i32, VertexDirection)>>,
    /// The `l` slot table: seven integers per used slot.
    pub links: Vec<Option<[i32; 7]>>,
    /// The `ec` records: an integer key and a real, a sorted map.
    pub eces: BTreeMap<i32, f64>,
    /// The `pp` records: an integer key followed by a list of integers, a
    /// sorted map.
    pub pps: BTreeMap<i32, Vec<i32>>,
    /// The raw lines of the optional block written between `pp` and `g`
    /// when an optional kernel object is present (not yet identified).
    pub optional_block: Vec<String>,
    /// The `g` table: four reals per used slot (each line starts with `0g`,
    /// used and free slots alike; UNCERTAIN-13).
    pub grips: Vec<Option<[f64; 4]>>,
    /// The raw lines written by the per-entry kernel list after the `g`
    /// table (keywords not yet identified).
    pub extra_records: Vec<String>,
    /// `tol`: a real.
    pub tol: f64,
    /// `geom-tol`: a real.
    pub geom_tol: f64,
    /// `ver`: `0` when the stored version field is 0, otherwise a value
    /// written by a separate routine (not yet identified); stored as the
    /// text written after the keyword.
    pub ver: String,
    /// `behavior-version`: an integer.
    pub behavior_version: i32,
    /// `compat-version`: an integer.
    pub compat_version: i32,
}

impl TsmSurface {
    /// A surface with the neutral header values and empty tables: zero
    /// tolerances, version `0`, behaviour and compatibility versions `0`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            degree: 0,
            cap_type: CapType::Invalid,
            star_smoothness: 0,
            units_multiplier: 1.0,
            units_name: String::new(),
            end_conditions: 0,
            star_knot_rule: 0,
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
            links: Vec::new(),
            eces: BTreeMap::new(),
            pps: BTreeMap::new(),
            optional_block: Vec::new(),
            grips: Vec::new(),
            extra_records: Vec::new(),
            tol: 0.0,
            geom_tol: 0.0,
            ver: "0".to_string(),
            behavior_version: 0,
            compat_version: 0,
        }
    }

    /// The header and trailer a primitive built by this crate carries: a
    /// cubic surface with G1 caps in centimetres; everything else neutral.
    /// These values are model choices (UNCERTAIN-13).
    #[must_use]
    pub fn primitive() -> Self {
        Self {
            degree: 3,
            cap_type: CapType::G1,
            units_name: "cm".to_string(),
            ..Self::new()
        }
    }

    /// The surface without its body tables: the header, the two
    /// unidentified blocks and the trailer.
    #[must_use]
    pub fn without_tables(&self) -> Self {
        Self {
            faces: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
            links: Vec::new(),
            eces: BTreeMap::new(),
            pps: BTreeMap::new(),
            grips: Vec::new(),
            ..self.clone()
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

/// Writes a [`TsmSurface`] to the exact text of §5.4: the tag, two LFs, the
/// six header lines, the body records in order (the `ec` and `pp` maps in
/// key order), and the five trailing lines, every line ended with a single
/// LF.
#[must_use]
pub fn write_tsm(surface: &TsmSurface) -> String {
    let mut out = String::new();
    // The writer emits the tag followed by two LFs.
    out.push_str("#TS0200\n\n");
    out.push_str(&format!("degree {}\n", surface.degree));
    out.push_str(&format!("cap-type {}\n", surface.cap_type.text()));
    out.push_str(&format!("star-smoothness {}\n", surface.star_smoothness));
    out.push_str(&format!(
        "units {} {}\n",
        fmt_real_18(surface.units_multiplier),
        surface.units_name
    ));
    out.push_str(&format!(
        "end-conditions {}\n",
        end_conditions_text(surface.end_conditions)
    ));
    out.push_str(&format!(
        "star-knot-rule {}\n",
        star_knot_rule_text(surface.star_knot_rule)
    ));
    for face in &surface.faces {
        match face {
            Some([a, b]) => out.push_str(&format!("f {a} {b}\n")),
            None => out.push_str("f\n"),
        }
    }
    for edge in &surface.edges {
        match edge {
            Some((id, r)) => out.push_str(&format!("e {id} {}\n", fmt_real_18(*r))),
            None => out.push_str("e\n"),
        }
    }
    for vertex in &surface.vertices {
        match vertex {
            Some((id, dir)) => out.push_str(&format!("v {id} {}\n", dir.text())),
            None => out.push_str("v\n"),
        }
    }
    for link in &surface.links {
        match link {
            Some(c) => out.push_str(&format!(
                "l {} {} {} {} {} {} {}\n",
                c[0], c[1], c[2], c[3], c[4], c[5], c[6]
            )),
            None => out.push_str("l\n"),
        }
    }
    // The two maps are sorted: key order, whatever the insertion order.
    for (key, r) in &surface.eces {
        out.push_str(&format!("ec {key} {}\n", fmt_real_18(*r)));
    }
    for (key, list) in &surface.pps {
        out.push_str(&format!("pp {key}"));
        for i in list {
            out.push_str(&format!(" {i}"));
        }
        out.push('\n');
    }
    for line in &surface.optional_block {
        out.push_str(line);
        out.push('\n');
    }
    for grip in &surface.grips {
        match grip {
            Some(c) => out.push_str(&format!(
                "0g {} {} {} {}\n",
                fmt_real_18(c[0]),
                fmt_real_18(c[1]),
                fmt_real_18(c[2]),
                fmt_real_18(c[3])
            )),
            None => out.push_str("0g\n"),
        }
    }
    for line in &surface.extra_records {
        out.push_str(line);
        out.push('\n');
    }
    out.push_str(&format!("tol {}\n", fmt_real_18(surface.tol)));
    out.push_str(&format!("geom-tol {}\n", fmt_real_18(surface.geom_tol)));
    out.push_str(&format!("ver {}\n", surface.ver));
    out.push_str(&format!("behavior-version {}\n", surface.behavior_version));
    // The last line also ends with the terminator.
    out.push_str(&format!("compat-version {}\n", surface.compat_version));
    out
}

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
    read_tsm(&text)
}

/// Parses a TSM text (§5.4). The tag must be `#TS0200` or the parse fails
/// with [`TsmErrorKind::BadTag`] (which `addByTSMDescription` reports as code 3).
/// Beyond the tag the reader accepts exactly the layout [`write_tsm`]
/// produces — the documented header order, the fixed record order and the
/// five trailing lines — and keeps the raw lines of the two unidentified
/// blocks. Every integer is parsed at its stored width (32 bits; `degree`
/// unsigned), so an out-of-range value is a parse error rather than a
/// narrowed one. The text, each table, each `pp` list and each raw line are
/// bounded ([`MAX_TSM_BYTES`], [`MAX_TABLE_RECORDS`], [`MAX_PP_LIST`],
/// [`MAX_RAW_LINE`]); a repeated `ec` or `pp` key is a parse error. The
/// reference reader's tolerance for extra whitespace, CR characters, missing
/// records and out-of-range ids is UNCERTAIN-13.
pub fn read_tsm(text: &str) -> Result<TsmSurface, TsmError> {
    let bytes = text.as_bytes();
    if bytes.len() < TSM_TAG.len() || bytes[..TSM_TAG.len()] != TSM_TAG {
        return Err(TsmError::new(
            TsmErrorKind::BadTag,
            "unrecognised TSM version tag",
        ));
    }
    if bytes.len() > MAX_TSM_BYTES {
        return Err(TsmError::new(
            TsmErrorKind::TooLarge,
            "the TSM text is larger than the reader accepts",
        ));
    }

    // The writer emits two LFs after the tag and one after every line;
    // blank lines carry no record.
    let mut lines = text[TSM_TAG.len()..]
        .lines()
        .filter(|line| !line.trim().is_empty());
    let mut surface = TsmSurface::new();

    // The six header lines, in the documented order.
    surface.degree = header(&mut lines, "degree")?
        .parse::<u32>()
        .map_err(|_| bad("degree is not a 32-bit unsigned integer"))?;
    surface.cap_type =
        CapType::from_text(&header(&mut lines, "cap-type")?).ok_or(bad("unknown cap-type"))?;
    surface.star_smoothness = header(&mut lines, "star-smoothness")?
        .parse::<i32>()
        .map_err(|_| bad("star-smoothness is not a 32-bit integer"))?;
    // `units`: a real multiplier, one space, then the unit name text.
    let units = header(&mut lines, "units")?;
    let (multiplier, name) = units.split_once(' ').ok_or(bad("units has no name"))?;
    surface.units_multiplier = multiplier
        .parse::<f64>()
        .map_err(|_| bad("units multiplier is not a real"))?;
    surface.units_name = name.to_string();
    surface.end_conditions = match header(&mut lines, "end-conditions")?.as_str() {
        "OPEN" => 0,
        "MULTIPLE_KNOTS" => 1,
        "SUBD_CREASES" => 2,
        other => other
            .parse::<i32>()
            .map_err(|_| bad("end-conditions is not a known value or a 32-bit integer"))?,
    };
    surface.star_knot_rule = match header(&mut lines, "star-knot-rule")?.as_str() {
        "NURCCS" => 0,
        "POLAR" => 1,
        other => other
            .parse::<i32>()
            .map_err(|_| bad("star-knot-rule is not a known value or a 32-bit integer"))?,
    };

    // Body records. Tables appear in the fixed order f, e, v, l, then the
    // ec/pp records, then the optional block, then the g table.
    let mut in_g = false;
    let mut reached_trailing = false;
    while let Some(line) = lines.next() {
        let mut fields = line.split(' ');
        let keyword = fields.next().unwrap_or("");
        match keyword {
            "f" => push_bounded(&mut surface.faces, parse_f(&mut fields)?, "f")?,
            "e" => push_bounded(&mut surface.edges, parse_e(&mut fields)?, "e")?,
            "v" => push_bounded(&mut surface.vertices, parse_v(&mut fields)?, "v")?,
            "l" => push_bounded(&mut surface.links, parse_l(&mut fields)?, "l")?,
            "ec" => {
                let (key, value) = parse_ec(&mut fields)?;
                insert_bounded(&mut surface.eces, key, value, "ec")?;
            }
            "pp" => {
                let (key, list) = parse_pp(&mut fields)?;
                insert_bounded(&mut surface.pps, key, list, "pp")?;
            }
            "0g" => {
                in_g = true;
                push_bounded(&mut surface.grips, parse_g(&mut fields)?, "g")?;
            }
            "tol" => {
                surface.tol = parse_real(fields.next(), "tol")?;
                if fields.next().is_some() {
                    return Err(bad("tol record shape"));
                }
                surface.geom_tol = parse_real(Some(&header(&mut lines, "geom-tol")?), "geom-tol")?;
                surface.ver = header(&mut lines, "ver")?;
                surface.behavior_version =
                    header(&mut lines, "behavior-version")?
                        .parse::<i32>()
                        .map_err(|_| bad("behavior-version is not a 32-bit integer"))?;
                surface.compat_version = header(&mut lines, "compat-version")?
                    .parse::<i32>()
                    .map_err(|_| bad("compat-version is not a 32-bit integer"))?;
                reached_trailing = true;
                break;
            }
            // Unknown keywords: the per-entry list records (after the g
            // table) and the optional block (before it), whose keywords are
            // not yet identified; keep the raw lines.
            _ => {
                if line.len() > MAX_RAW_LINE {
                    return Err(bad(
                        "an unidentified record is longer than the reader accepts",
                    ));
                }
                let block = if in_g {
                    &mut surface.extra_records
                } else {
                    &mut surface.optional_block
                };
                push_bounded(block, line.to_string(), "unidentified")?;
            }
        }
    }

    // The five trailing lines are required: the writer always emits them,
    // and a text that never reaches `tol` is not a surface.
    if !reached_trailing {
        return Err(bad("missing trailing records"));
    }
    Ok(surface)
}

fn push_bounded<T>(table: &mut Vec<T>, value: T, what: &str) -> Result<(), TsmError> {
    if table.len() >= MAX_TABLE_RECORDS {
        return Err(bad(&format!(
            "the {what} table has more records than the reader accepts"
        )));
    }
    table.push(value);
    Ok(())
}

fn insert_bounded<T>(
    map: &mut BTreeMap<i32, T>,
    key: i32,
    value: T,
    what: &str,
) -> Result<(), TsmError> {
    if map.len() >= MAX_TABLE_RECORDS {
        return Err(bad(&format!(
            "the {what} map has more records than the reader accepts"
        )));
    }
    if map.insert(key, value).is_some() {
        return Err(bad(&format!("the {what} map repeats a key")));
    }
    Ok(())
}

/// Reads the value of a header line, enforcing the documented order.
fn header<'a>(
    lines: &mut impl Iterator<Item = &'a str>,
    keyword: &str,
) -> Result<String, TsmError> {
    let line = lines
        .next()
        .ok_or_else(|| bad(&format!("missing header {keyword}")))?;
    match line.split_once(' ') {
        Some((k, v)) if k == keyword => Ok(v.to_string()),
        _ => Err(bad(&format!("expected header {keyword}"))),
    }
}

fn parse_int(field: &str, what: &str) -> Result<i32, TsmError> {
    field
        .parse::<i32>()
        .map_err(|_| bad(&format!("{what} is not a 32-bit integer")))
}

fn parse_real(field: Option<&str>, what: &str) -> Result<f64, TsmError> {
    field
        .ok_or_else(|| bad(what))?
        .parse::<f64>()
        .map_err(|_| bad(&format!("{what} is not a real")))
}

type Fields<'a> = std::str::Split<'a, char>;

fn parse_f(fields: &mut Fields<'_>) -> Result<Option<[i32; 2]>, TsmError> {
    match (fields.next(), fields.next()) {
        (None, _) => Ok(None),
        (Some(a), Some(b)) if fields.next().is_none() => {
            Ok(Some([parse_int(a, "f record")?, parse_int(b, "f record")?]))
        }
        _ => Err(bad("f record shape")),
    }
}

fn parse_e(fields: &mut Fields<'_>) -> Result<Option<(i32, f64)>, TsmError> {
    match (fields.next(), fields.next()) {
        (None, _) => Ok(None),
        (Some(a), Some(b)) if fields.next().is_none() => Ok(Some((
            parse_int(a, "e record")?,
            parse_real(Some(b), "e record")?,
        ))),
        _ => Err(bad("e record shape")),
    }
}

fn parse_v(fields: &mut Fields<'_>) -> Result<Option<(i32, VertexDirection)>, TsmError> {
    match (fields.next(), fields.next()) {
        (None, _) => Ok(None),
        (Some(a), Some(b)) if fields.next().is_none() => Ok(Some((
            parse_int(a, "v record")?,
            VertexDirection::from_text(b).ok_or(bad("v record direction"))?,
        ))),
        _ => Err(bad("v record shape")),
    }
}

fn parse_l(fields: &mut Fields<'_>) -> Result<Option<[i32; 7]>, TsmError> {
    let mut cells = [0; 7];
    for (i, cell) in cells.iter_mut().enumerate() {
        match fields.next() {
            // A bare `l` is a free slot; a used slot starts with its first integer.
            None if i == 0 => return Ok(None),
            None => return Err(bad("l record shape")),
            Some(v) => *cell = parse_int(v, "l record")?,
        }
    }
    if fields.next().is_some() {
        return Err(bad("l record shape"));
    }
    Ok(Some(cells))
}

fn parse_ec(fields: &mut Fields<'_>) -> Result<(i32, f64), TsmError> {
    match (fields.next(), fields.next()) {
        (Some(a), Some(b)) if fields.next().is_none() => {
            Ok((parse_int(a, "ec key")?, parse_real(Some(b), "ec record")?))
        }
        _ => Err(bad("ec record shape")),
    }
}

fn parse_pp(fields: &mut Fields<'_>) -> Result<(i32, Vec<i32>), TsmError> {
    let key = parse_int(fields.next().ok_or(bad("pp record key"))?, "pp key")?;
    let mut list = Vec::new();
    for field in fields {
        if list.len() >= MAX_PP_LIST {
            return Err(bad("a pp record is longer than the reader accepts"));
        }
        list.push(parse_int(field, "pp list")?);
    }
    Ok((key, list))
}

fn parse_g(fields: &mut Fields<'_>) -> Result<Option<[f64; 4]>, TsmError> {
    let mut cells = [0.0; 4];
    for (i, cell) in cells.iter_mut().enumerate() {
        match fields.next() {
            // A bare `0g` is a free slot; a used slot starts with its first real.
            None if i == 0 => return Ok(None),
            None => return Err(bad("g record shape")),
            Some(v) => *cell = parse_real(Some(v), "g record")?,
        }
    }
    if fields.next().is_some() {
        return Err(bad("g record shape"));
    }
    Ok(Some(cells))
}

// ---------------------------------------------------------------------------
// The cage encoding (module documentation)
// ---------------------------------------------------------------------------

/// "None" in a record field.
const NONE: i32 = -1;
/// Link and face flag: immobilized (structural links, faces) or T-junction
/// (face links).
const FLAG_BIT0: i32 = 1;

/// A 1-based record number of a 0-based slot.
fn number(slot: usize) -> i32 {
    slot as i32 + 1
}

/// Fills the body tables of `meta` from the cage; the header, the two
/// unidentified blocks and the trailer of `meta` are kept.
#[must_use]
pub fn encode_cage(cage: &Cage, meta: &TsmSurface) -> TsmSurface {
    let mut out = meta.without_tables();
    let [face_slots, edge_slots, vertex_slots, grip_slots] = cage.slot_counts();
    out.grips = (0..grip_slots)
        .map(|k| {
            cage.raw_grip(k as u32).map(|g| {
                let p = g.position();
                [p.x, p.y, p.z, g.weight()]
            })
        })
        .collect();
    out.vertices = (0..vertex_slots)
        .map(|i| {
            cage.raw_vertex(i as u32)
                .map(|v| (number(v.grips()[0].index() as usize), v.direction()))
        })
        .collect();
    let mut links: Vec<Option<[i32; 7]>> = Vec::new();
    let mut edges = vec![None; edge_slots];
    for (j, slot) in edges.iter_mut().enumerate() {
        if let Some(e) = cage.raw_edge(j as u32) {
            let flags = if e.is_immobilized() { FLAG_BIT0 } else { 0 };
            links.push(Some([
                NONE,
                number(j),
                number(e.start().index() as usize),
                number(e.end().index() as usize),
                NONE,
                NONE,
                flags,
            ]));
            *slot = Some((number(links.len() - 1), e.knot_interval()));
            if e.is_creased() {
                out.eces.insert(number(j), 1.0);
            }
        }
    }
    out.edges = edges;
    let mut faces = vec![None; face_slots];
    for (n, slot) in faces.iter_mut().enumerate() {
        if let Some(f) = cage.raw_face(n as u32) {
            let vertices = f.raw_vertices();
            let face_edges = f.raw_edges();
            let count = vertices.len();
            let first = links.len();
            for i in 0..count {
                let flags = if f.raw_t_junctions().contains(&vertices[i]) {
                    FLAG_BIT0
                } else {
                    0
                };
                links.push(Some([
                    number(n),
                    number(face_edges[i] as usize),
                    number(vertices[i] as usize),
                    number(vertices[(i + 1) % count] as usize),
                    number(first + (i + 1) % count),
                    number(first + (i + count - 1) % count),
                    flags,
                ]));
            }
            let flags = if f.is_immobilized() { FLAG_BIT0 } else { 0 };
            *slot = Some([number(first), flags]);
        }
    }
    out.faces = faces;
    out.links = links;
    for i in 0..vertex_slots {
        if let Some(v) = cage.raw_vertex(i as u32) {
            let grips = v.grips();
            let position_linked = cage.grip(grips[0]).expect("live").is_linked();
            let flags = if v.is_immobilized() { FLAG_BIT0 } else { 0 };
            if flags == 0 && position_linked && grips.len() == 1 {
                continue;
            }
            let mut list = vec![flags, i32::from(position_linked)];
            for grip in &grips[1..] {
                list.push(number(grip.index() as usize));
                list.push(i32::from(cage.grip(*grip).expect("live").is_linked()));
            }
            out.pps.insert(number(i), list);
        }
    }
    out
}

/// A record number as a 0-based slot of a table of `len` slots, or a parse
/// error.
fn slot_of(number: i32, len: usize, what: &str) -> Result<u32, TsmError> {
    if number >= 1 && (number as usize) <= len {
        Ok(number as u32 - 1)
    } else {
        Err(bad(&format!(
            "{what} refers to a record that does not exist"
        )))
    }
}

fn flag(value: i32, what: &str) -> Result<bool, TsmError> {
    match value {
        0 => Ok(false),
        1 => Ok(true),
        _ => Err(bad(&format!("{what} is not 0 or 1"))),
    }
}

/// Builds a cage from the body tables of a parsed surface (the inverse of
/// [`encode_cage`]). Every cross reference is checked — record numbers in
/// range and live, face loops closed and consistent with their edges, every
/// link and grip used exactly once, at most two faces per edge, finite
/// positions — and any failure is a parse error ([`TsmErrorKind::Malformed`]). A surface
/// whose tables are all empty gives an empty cage.
pub fn decode_cage(surface: &TsmSurface) -> Result<Cage, TsmError> {
    let (nf, ne, nv, nl, ng) = (
        surface.faces.len(),
        surface.edges.len(),
        surface.vertices.len(),
        surface.links.len(),
        surface.grips.len(),
    );
    let link = |number: i32, what: &str| -> Result<[i32; 7], TsmError> {
        let slot = slot_of(number, nl, what)?;
        surface.links[slot as usize].ok_or_else(|| bad(&format!("{what} refers to a free link")))
    };
    let live_vertex = |number: i32, what: &str| -> Result<u32, TsmError> {
        let slot = slot_of(number, nv, what)?;
        surface.vertices[slot as usize]
            .map(|_| slot)
            .ok_or_else(|| bad(&format!("{what} refers to a free vertex")))
    };
    let mut used_links: HashSet<u32> = HashSet::new();
    let mut used_grips: HashSet<u32> = HashSet::new();

    // Grips.
    let mut grips: Vec<Option<RawGrip>> = Vec::with_capacity(ng);
    for record in &surface.grips {
        grips.push(match record {
            Some([x, y, z, w]) => {
                if ![*x, *y, *z, *w].iter().all(|c| c.is_finite()) {
                    return Err(bad("a g record is not finite"));
                }
                Some(RawGrip {
                    vertex: 0,
                    position: Point3::new(*x, *y, *z),
                    is_tangency: false,
                    is_linked: true,
                    weight: *w,
                })
            }
            None => None,
        });
    }

    // Vertices and their position grips.
    let mut vertices: Vec<Option<RawVertex>> = Vec::with_capacity(nv);
    for (i, record) in surface.vertices.iter().enumerate() {
        vertices.push(match record {
            Some((grip_number, direction)) => {
                let grip = slot_of(*grip_number, ng, "a v record")?;
                let g = grips[grip as usize]
                    .as_mut()
                    .ok_or(bad("a v record refers to a free grip"))?;
                if !used_grips.insert(grip) {
                    return Err(bad("a grip belongs to two vertices"));
                }
                g.vertex = i as u32;
                Some(RawVertex {
                    position: g.position,
                    grips: vec![grip],
                    is_immobilized: false,
                    direction: *direction,
                })
            }
            None => None,
        });
    }

    // Vertex properties and tangency handles.
    for (key, list) in &surface.pps {
        let vertex = live_vertex(*key, "a pp record")?;
        if list.len() < 2 || list.len() % 2 != 0 {
            return Err(bad("a pp record has the wrong length"));
        }
        let v = vertices[vertex as usize].as_mut().expect("live");
        if list[0] & !FLAG_BIT0 != 0 {
            return Err(bad("a pp record has unknown vertex flags"));
        }
        v.is_immobilized = list[0] & FLAG_BIT0 != 0;
        grips[v.grips[0] as usize].as_mut().expect("live").is_linked =
            flag(list[1], "a pp position-grip flag")?;
        for pair in list[2..].chunks(2) {
            let grip = slot_of(pair[0], ng, "a pp record")?;
            let g = grips[grip as usize]
                .as_mut()
                .ok_or(bad("a pp record refers to a free grip"))?;
            if !used_grips.insert(grip) {
                return Err(bad("a grip belongs to two vertices"));
            }
            g.vertex = vertex;
            g.is_tangency = true;
            g.is_linked = flag(pair[1], "a pp grip flag")?;
            v.grips.push(grip);
        }
    }
    if grips.iter().flatten().count() != used_grips.len() {
        return Err(bad("a grip belongs to no vertex"));
    }

    // Edges through their structural links.
    let mut edges: Vec<Option<RawEdge>> = Vec::with_capacity(ne);
    let mut seen_pairs: HashSet<(u32, u32)> = HashSet::new();
    for (j, record) in surface.edges.iter().enumerate() {
        edges.push(match record {
            Some((link_number, interval)) => {
                let l = link(*link_number, "an e record")?;
                let slot = *link_number as u32 - 1;
                if l[0] != NONE || l[1] != number(j) || l[4] != NONE || l[5] != NONE {
                    return Err(bad("an e record does not refer to its structural link"));
                }
                if l[6] & !FLAG_BIT0 != 0 {
                    return Err(bad("a structural link has unknown flags"));
                }
                if !used_links.insert(slot) {
                    return Err(bad("a link is used twice"));
                }
                let start = live_vertex(l[2], "a structural link")?;
                let end = live_vertex(l[3], "a structural link")?;
                if start == end {
                    return Err(bad("an edge joins a vertex to itself"));
                }
                let pair = (start.min(end), start.max(end));
                if !seen_pairs.insert(pair) {
                    return Err(bad("two edges join the same vertices"));
                }
                if !interval.is_finite() {
                    return Err(bad("a knot interval is not finite"));
                }
                Some(RawEdge {
                    start,
                    end,
                    is_creased: false,
                    is_immobilized: l[6] & FLAG_BIT0 != 0,
                    knot_interval: *interval,
                })
            }
            None => None,
        });
    }
    for (key, value) in &surface.eces {
        let edge = slot_of(*key, ne, "an ec record")?;
        let e = edges[edge as usize]
            .as_mut()
            .ok_or(bad("an ec record refers to a free edge"))?;
        if *value != 1.0 {
            return Err(bad("an ec record carries a crease value other than 1"));
        }
        e.is_creased = true;
    }

    // Faces through their loop links.
    let mut faces: Vec<Option<RawFace>> = Vec::with_capacity(nf);
    let mut edge_face_count = vec![0usize; ne];
    for (n, record) in surface.faces.iter().enumerate() {
        faces.push(match record {
            Some([first, flags]) => {
                if flags & !FLAG_BIT0 != 0 {
                    return Err(bad("an f record has unknown flags"));
                }
                let mut loop_vertices = Vec::new();
                let mut loop_edges = Vec::new();
                let mut t_junctions = Vec::new();
                let mut current = *first;
                loop {
                    let l = link(current, "an f record")?;
                    let slot = current as u32 - 1;
                    if l[0] != number(n) {
                        return Err(bad("a face link names another face"));
                    }
                    if !used_links.insert(slot) {
                        return Err(bad("a face loop does not close"));
                    }
                    let edge = slot_of(l[1], ne, "a face link")?;
                    let e = edges[edge as usize]
                        .as_ref()
                        .ok_or(bad("a face link refers to a free edge"))?;
                    let origin = live_vertex(l[2], "a face link")?;
                    let dest = live_vertex(l[3], "a face link")?;
                    if !((e.start == origin && e.end == dest)
                        || (e.start == dest && e.end == origin))
                    {
                        return Err(bad("a face link does not follow its edge"));
                    }
                    let next = link(l[4], "a face link")?;
                    if next[2] != l[3] || next[5] != current {
                        return Err(bad("a face loop is inconsistent"));
                    }
                    match l[6] {
                        0 => {}
                        FLAG_BIT0 => t_junctions.push(origin),
                        _ => return Err(bad("a face link has unknown flags")),
                    }
                    loop_vertices.push(origin);
                    loop_edges.push(edge);
                    edge_face_count[edge as usize] += 1;
                    current = l[4];
                    if current == *first {
                        break;
                    }
                }
                let distinct: HashSet<u32> = loop_vertices.iter().copied().collect();
                if loop_vertices.len() < 3 || distinct.len() != loop_vertices.len() {
                    return Err(bad("a face loop is not a simple polygon"));
                }
                if loop_vertices.len() - t_junctions.len() < 3 {
                    return Err(bad("a face has too few corners"));
                }
                Some(RawFace {
                    vertices: loop_vertices,
                    edges: loop_edges,
                    t_junctions,
                    is_immobilized: flags & FLAG_BIT0 != 0,
                })
            }
            None => None,
        });
    }
    if edge_face_count.iter().any(|&c| c > 2) {
        return Err(bad("an edge borders more than two faces"));
    }
    if surface.links.iter().flatten().count() != used_links.len() {
        return Err(bad("a link belongs to no edge or face"));
    }
    Ok(Cage::from_raw_parts(faces, edges, vertices, grips))
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;

    #[test]
    fn fmt_real_18_matches_the_percent_g_rule() {
        // Fixed notation for decimal exponents in −4..17, trailing zeros
        // stripped (§5.4: the C++ stream default notation at 18 significant
        // digits).
        assert_eq!(fmt_real_18(1.0), "1");
        assert_eq!(fmt_real_18(-1.0), "-1");
        assert_eq!(fmt_real_18(0.5), "0.5");
        assert_eq!(fmt_real_18(100.0), "100");
        // At 18 significant digits the binary representation error of the
        // double shows.
        assert_eq!(fmt_real_18(0.0001), "0.000100000000000000005");
        assert_eq!(fmt_real_18(123.456), "123.456000000000003");
        // Exponential notation below −4 and at or above 18, signed exponent
        // of at least two digits.
        assert_eq!(fmt_real_18(1e-5), "1.00000000000000008e-05");
        assert_eq!(fmt_real_18(1.5e-7), "1.49999999999999993e-07");
        assert_eq!(fmt_real_18(1e18), "1e+18");
        assert_eq!(fmt_real_18(1e20), "1e+20");
        assert_eq!(fmt_real_18(1e17), "100000000000000000");
        // Zero keeps its sign.
        assert_eq!(fmt_real_18(0.0), "0");
        assert_eq!(fmt_real_18(-0.0), "-0");
        // Non-finite values follow the C stream text.
        assert_eq!(fmt_real_18(f64::NAN), "nan");
        assert_eq!(fmt_real_18(f64::INFINITY), "inf");
        assert_eq!(fmt_real_18(f64::NEG_INFINITY), "-inf");
        assert_eq!(fmt_real_18(1.0 / 3.0), "0.333333333333333315");
    }

    #[test]
    fn writer_emits_tag_two_lfs_and_header_order() {
        let mut surface = TsmSurface::new();
        surface.degree = 3;
        surface.cap_type = CapType::G1;
        surface.star_smoothness = -2;
        surface.units_multiplier = 1.0;
        surface.units_name = "cm".to_string();
        surface.end_conditions = 1;
        surface.star_knot_rule = 0;
        let text = write_tsm(&surface);
        assert!(text.starts_with("#TS0200\n\n"));
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(
            lines,
            vec![
                "#TS0200",
                "",
                "degree 3",
                "cap-type G1CAPS",
                "star-smoothness -2",
                "units 1 cm",
                "end-conditions MULTIPLE_KNOTS",
                "star-knot-rule NURCCS",
                "tol 0",
                "geom-tol 0",
                "ver 0",
                "behavior-version 0",
                "compat-version 0",
            ]
        );
        // Every line ends with a single LF, the last one included.
        assert!(text.ends_with("compat-version 0\n"));
    }

    #[test]
    fn slot_tables_keep_positional_numbers() {
        let mut surface = TsmSurface::new();
        surface.faces = vec![Some([1, 2]), None, Some([3, 4])];
        surface.edges = vec![Some((7, 0.25)), None];
        surface.vertices = vec![Some((1, VertexDirection::East)), None];
        surface.links = vec![None, Some([1, 2, 3, 4, 5, 6, 7])];
        let text = write_tsm(&surface);
        for line in [
            "f 1 2\n",
            "f\n",
            "f 3 4\n",
            "e 7 0.25\n",
            "e\n",
            "v 1 EAST\n",
            "v\n",
            "l\n",
            "l 1 2 3 4 5 6 7\n",
        ] {
            assert!(text.contains(line), "{line}");
        }
        // The f table comes before the e table, and so on (§5.4 order).
        let f_pos = text.find("f 1 2").unwrap();
        let e_pos = text.find("e 7 0.25").unwrap();
        let v_pos = text.find("v 1 EAST").unwrap();
        let l_pos = text.find("l 1 2 3 4").unwrap();
        assert!(f_pos < e_pos && e_pos < v_pos && v_pos < l_pos);
    }

    #[test]
    fn sorted_maps_are_written_in_key_order() {
        // §5.4: the ec and pp records come from two sorted maps. Keys added
        // in the order 9, 2 are written 2, 9.
        let mut surface = TsmSurface::new();
        surface.eces.insert(9, 0.5);
        surface.eces.insert(2, 0.25);
        surface.pps.insert(9, vec![1]);
        surface.pps.insert(2, vec![3, 4]);
        let text = write_tsm(&surface);
        let ec2 = text.find("ec 2 0.25\n").expect("ec 2");
        let ec9 = text.find("ec 9 0.5\n").expect("ec 9");
        assert!(ec2 < ec9);
        let pp2 = text.find("pp 2 3 4\n").expect("pp 2");
        let pp9 = text.find("pp 9 1\n").expect("pp 9");
        assert!(ec9 < pp2 && pp2 < pp9);
        // A repeated key is a parse error.
        let repeated = text.replace("ec 9 0.5\n", "ec 2 0.5\n");
        assert!(read_tsm(&repeated).is_err());
    }

    #[test]
    fn integers_are_parsed_at_their_stored_width() {
        let text = write_tsm(&TsmSurface::new());
        // A header integer past 32 bits is a parse error, not a narrowed
        // value that would write back as OPEN.
        for (from, to) in [
            ("end-conditions OPEN", "end-conditions 4294967296"),
            ("star-knot-rule NURCCS", "star-knot-rule 4294967296"),
            ("star-smoothness 0", "star-smoothness 2147483648"),
            ("degree 0", "degree 4294967296"),
            ("degree 0", "degree -1"),
            ("behavior-version 0", "behavior-version 2147483648"),
            ("compat-version 0", "compat-version -2147483649"),
        ] {
            let changed = text.replace(from, to);
            assert!(read_tsm(&changed).is_err(), "{to}");
        }
        // In range, an integer end condition round-trips as itself.
        let changed = text.replace("end-conditions OPEN", "end-conditions 2147483647");
        let surface = read_tsm(&changed).expect("in range");
        assert_eq!(surface.end_conditions, i32::MAX);
        assert_eq!(write_tsm(&surface), changed);
        // Record integers too.
        let mut s = TsmSurface::new();
        s.faces = vec![Some([1, 2])];
        let text = write_tsm(&s).replace("f 1 2", "f 1 4294967298");
        assert!(read_tsm(&text).is_err());
    }

    #[test]
    fn g_table_lines_start_with_zero_g() {
        // §5.4: both a used and a free slot start with `0g` (UNCERTAIN-13).
        let mut surface = TsmSurface::new();
        surface.grips = vec![Some([1.0, 2.0, 3.0, 4.0]), None];
        let text = write_tsm(&surface);
        assert!(text.contains("0g 1 2 3 4\n"));
        assert!(text.contains("0g\n"));
    }

    #[test]
    fn round_trip_preserves_everything() {
        let mut surface = TsmSurface::new();
        surface.degree = 2;
        surface.cap_type = CapType::G2;
        surface.star_smoothness = 5;
        surface.units_multiplier = 2.54;
        surface.units_name = "inch".to_string();
        surface.end_conditions = 2;
        surface.star_knot_rule = 1;
        surface.faces = vec![Some([0, 1]), None, Some([2, 3])];
        surface.edges = vec![Some((3, 0.125)), None];
        surface.vertices = vec![
            Some((0, VertexDirection::Up)),
            Some((1, VertexDirection::Invalid)),
        ];
        surface.links = vec![Some([1, 0, -1, 2, 2, 0, 7])];
        surface.eces = BTreeMap::from([(0, 0.5), (3, -1.25)]);
        surface.pps = BTreeMap::from([(1, vec![2, 3]), (4, vec![])]);
        surface.optional_block = vec!["xx 1 2".to_string()];
        surface.grips = vec![Some([0.0, 0.0, 0.0, 1.0]), None];
        surface.extra_records = vec!["zz 9".to_string()];
        surface.tol = 1e-7;
        surface.geom_tol = 0.001;
        surface.ver = "7".to_string();
        surface.behavior_version = 1;
        surface.compat_version = 2;
        let text = write_tsm(&surface);
        let read = read_tsm(&text).expect("writer output parses");
        assert_eq!(read, surface);
        // Writing the parsed surface reproduces the text byte for byte.
        assert_eq!(write_tsm(&read), text);
    }

    #[test]
    fn reader_refuses_anything_but_the_tag() {
        // §5.4: the reader reads exactly seven bytes and refuses anything
        // else as a bad tag.
        for text in ["", "#TS020", "#TS0300\n", "XML-ish\n", "#ts0200\n"] {
            let err = read_tsm(text).expect_err("refused");
            assert_eq!(err.kind(), TsmErrorKind::BadTag);
        }
        // A bare tag passes the byte check but has no records.
        assert!(read_tsm("#TS0200").is_err());
    }

    #[test]
    fn stream_reader_checks_the_tag_before_accumulating() {
        // An endless stream with a wrong header fails at once: only the
        // seven tag bytes are read.
        let endless = std::io::repeat(b'x');
        let err = read_tsm_stream(endless).expect_err("wrong tag");
        assert_eq!(err.kind(), TsmErrorKind::BadTag);
        // An endless stream with the right tag stops at the byte bound
        // instead of accumulating forever.
        let endless = std::io::Cursor::new(TSM_TAG.to_vec()).chain(std::io::repeat(b'\n'));
        let err = read_tsm_stream(endless).expect_err("too long");
        assert_eq!(err.kind(), TsmErrorKind::TooLarge);
        // A valid stream parses.
        let text = write_tsm(&TsmSurface::new());
        assert_eq!(
            read_tsm_stream(text.as_bytes()).expect("valid"),
            TsmSurface::new()
        );
    }

    #[test]
    fn variable_length_records_are_bounded() {
        let mut surface = TsmSurface::new();
        surface.pps.insert(1, vec![0; MAX_PP_LIST + 1]);
        let text = write_tsm(&surface);
        assert!(read_tsm(&text).is_err());
        let mut surface = TsmSurface::new();
        surface.optional_block = vec!["q".repeat(MAX_RAW_LINE + 1)];
        assert!(read_tsm(&write_tsm(&surface)).is_err());
    }

    #[test]
    fn reader_rejects_missing_trailing_records() {
        let mut surface = TsmSurface::new();
        surface.degree = 1;
        let mut truncated = write_tsm(&surface);
        if let Some(pos) = truncated.find("tol ") {
            truncated.truncate(pos);
        }
        assert!(read_tsm(&truncated).is_err());
    }

    #[test]
    fn cap_type_and_direction_texts() {
        assert_eq!(CapType::Invalid.text(), "INVALID_CAP_TYPE");
        assert_eq!(CapType::G0.raw(), 0);
        assert_eq!(CapType::from_text("G1CAPS"), Some(CapType::G1));
        assert_eq!(CapType::from_text("G3CAPS"), None);
        assert_eq!(VertexDirection::Invalid.raw(), 6);
        assert_eq!(
            VertexDirection::from_text("INVALID_DIRECTION"),
            Some(VertexDirection::Invalid)
        );
        assert_eq!(VertexDirection::from_text("SIDEWAYS"), None);
    }

    #[test]
    fn end_conditions_and_star_knot_rule_texts() {
        assert_eq!(end_conditions_text(0), "OPEN");
        assert_eq!(end_conditions_text(1), "MULTIPLE_KNOTS");
        assert_eq!(end_conditions_text(2), "SUBD_CREASES");
        assert_eq!(end_conditions_text(3), "3");
        assert_eq!(end_conditions_text(-1), "-1");
        assert_eq!(star_knot_rule_text(0), "NURCCS");
        assert_eq!(star_knot_rule_text(1), "POLAR");
        assert_eq!(star_knot_rule_text(2), "2");
    }

    fn two_quads_with_state() -> Cage {
        let mut cage = Cage::new();
        let v: Vec<_> = [
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.0),
            (0.0, 1.0),
            (1.0, 1.0),
            (2.0, 1.0),
        ]
        .into_iter()
        .map(|(x, y)| cage.add_vertex(Point3::new(x, y, 0.0)).unwrap())
        .collect();
        let a = cage.add_face(&[v[0], v[1], v[4], v[3]]).unwrap();
        cage.add_face(&[v[1], v[2], v[5], v[4]]).unwrap();
        let tangency = cage
            .add_tangency_grip(v[4], Point3::new(1.0, 1.5, 0.2))
            .unwrap();
        cage.set_grip_linked(tangency.index(), false);
        let shared = cage.find_edge(v[1].index(), v[4].index()).unwrap();
        cage.set_edge_creased(shared, true);
        cage.set_edge_immobilized(shared, true);
        cage.set_vertex_immobilized(v[0].index(), true);
        cage.set_face_immobilized(a.index(), true);
        // A split leaves a T-junction mark and an uneven knot interval.
        let bottom = cage.find_edge(v[0].index(), v[1].index()).unwrap();
        let (middle, _) = cage.split_edge(bottom, 0.25);
        cage.mark_t_junction(a.index(), middle);
        cage
    }

    #[test]
    fn cage_encoding_round_trips() {
        let cage = two_quads_with_state();
        let surface = encode_cage(&cage, &TsmSurface::primitive());
        let text = write_tsm(&surface);
        let read = read_tsm(&text).expect("parses");
        let decoded = decode_cage(&read).expect("decodes");
        assert_eq!(decoded, cage);
        // Re-encoding the decoded cage writes the same text.
        assert_eq!(write_tsm(&encode_cage(&decoded, &read)), text);
        // The positions are in the text.
        assert!(text.contains("0g 2 1 0 1\n"));
        assert!(text.contains("ec "));
    }

    #[test]
    fn cage_decoding_rejects_broken_references() {
        let cage = two_quads_with_state();
        let surface = encode_cage(&cage, &TsmSurface::primitive());
        // A vertex pointing at a grip that does not exist.
        let mut broken = surface.clone();
        broken.vertices[0] = Some((999, VertexDirection::Invalid));
        assert!(decode_cage(&broken).is_err());
        // A face loop that does not close.
        let mut broken = surface.clone();
        let first = broken.faces[0].unwrap()[0] as usize - 1;
        let mut l = broken.links[first].unwrap();
        l[4] = l[4] % broken.links.len() as i32 + 1;
        broken.links[first] = Some(l);
        assert!(decode_cage(&broken).is_err());
        // A non-finite grip.
        let mut broken = surface.clone();
        broken.grips[0] = Some([f64::NAN, 0.0, 0.0, 1.0]);
        assert!(decode_cage(&broken).is_err());
        // A crease on a free edge number.
        let mut broken = surface.clone();
        broken.eces.insert(999, 1.0);
        assert!(decode_cage(&broken).is_err());
        // An unused link.
        let mut broken = surface;
        broken.links.push(Some([NONE, 1, 1, 2, NONE, NONE, 0]));
        assert!(decode_cage(&broken).is_err());
        // Empty tables decode to an empty cage.
        assert_eq!(decode_cage(&TsmSurface::new()).unwrap().vertex_count(), 0);
    }
}
