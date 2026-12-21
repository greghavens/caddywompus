//! The TSM line-oriented ASCII format of the T-Spline kernel (§5.4).
//!
//! Writer: `tsplines_save_TSplineSurface`, which sets the number stream to
//! **18 significant digits** and writes the header and body. Reader entry
//! accepts only text whose first seven bytes are the version tag `#TS0200`;
//! anything else fails to parse with kernel outcome 6, which
//! `addByTSMDescription` reports as code 3.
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
//! Integers are decimal without padding; reals use the C++ stream default
//! notation at 18 significant digits (as `%.18g`). Every line ends with a
//! single LF, the last one included.

use std::fmt;

/// The seven-byte version tag (§5.4). The reader reads exactly these seven
/// bytes and refuses anything else with kernel outcome 6.
pub const TSM_TAG: [u8; 7] = *b"#TS0200";

/// Kernel outcome: a value below its minimum (§5.3 outcome table).
pub const OUTCOME_BELOW_MINIMUM: i32 = 22;
/// Kernel outcome: a value above its maximum (§5.3 outcome table).
pub const OUTCOME_ABOVE_MAXIMUM: i32 = 21;
/// Kernel outcome: an input the shape cannot have, including a refused TSM
/// version tag (§5.3, §5.4).
pub const OUTCOME_REFUSED: i32 = 6;
/// Kernel outcome: accepted (§5.3 outcome table).
pub const OUTCOME_ACCEPTED: i32 = 1;

/// A TSM read or write failure: a kernel outcome code and a message.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TsmError {
    outcome: i32,
    message: String,
}

impl TsmError {
    /// A failure with the given kernel outcome.
    pub fn new(outcome: i32, message: impl Into<String>) -> Self {
        Self {
            outcome,
            message: message.into(),
        }
    }

    /// The kernel outcome code (§5.3 table: 1 accepted, 22 below minimum,
    /// 21 above maximum, 6 refused).
    #[must_use]
    pub fn outcome(&self) -> i32 {
        self.outcome
    }

    /// The message.
    #[must_use]
    pub fn message(&self) -> &str {
        &self.message
    }
}

impl fmt::Display for TsmError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} (outcome {})", self.message, self.outcome)
    }
}

impl std::error::Error for TsmError {}

impl From<&str> for TsmError {
    fn from(message: &str) -> Self {
        Self::new(OUTCOME_REFUSED, message)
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
/// slot, which keeps its number. `eces` and `pps` are the entries of the two
/// sorted maps, in write order. `optional_block` and `extra_records` hold the
/// raw lines of the two unidentified record blocks (between `pp` and `g`, and
/// after the `g` table), written verbatim before the trailing records.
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
    pub faces: Vec<Option<[i64; 2]>>,
    /// The `e` slot table: an integer and a real per used slot.
    pub edges: Vec<Option<(i64, f64)>>,
    /// The `v` slot table: an integer and a direction per used slot.
    pub vertices: Vec<Option<(i64, VertexDirection)>>,
    /// The `l` slot table: seven integers per used slot.
    pub links: Vec<Option<[i64; 7]>>,
    /// The `ec` records: an integer key and a real, in sorted-map order.
    pub eces: Vec<(i64, f64)>,
    /// The `pp` records: an integer key followed by a list of integers, in
    /// sorted-map order.
    pub pps: Vec<(i64, Vec<i64>)>,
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
    pub behavior_version: i64,
    /// `compat-version`: an integer.
    pub compat_version: i64,
}

impl TsmSurface {
    /// A surface with the neutral header values and empty tables. The
    /// trailing values are the ones a fresh kernel surface carries: zero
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
            eces: Vec::new(),
            pps: Vec::new(),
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
}

impl Default for TsmSurface {
    fn default() -> Self {
        Self::new()
    }
}

/// Formats a real the way the kernel writer does: the C++ stream default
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
/// six header lines, the body records in order, and the five trailing lines,
/// every line ended with a single LF.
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
            Some([a, b]) => {
                out.push_str(&format!("f {a} {b}\n"));
            }
            None => out.push_str("f\n"),
        }
    }
    for edge in &surface.edges {
        match edge {
            Some((id, r)) => {
                out.push_str(&format!("e {id} {}\n", fmt_real_18(*r)));
            }
            None => out.push_str("e\n"),
        }
    }
    for vertex in &surface.vertices {
        match vertex {
            Some((id, dir)) => {
                out.push_str(&format!("v {id} {}\n", dir.text()));
            }
            None => out.push_str("v\n"),
        }
    }
    for link in &surface.links {
        match link {
            Some(cells) => {
                out.push_str(&format!(
                    "l {} {} {} {} {} {} {}\n",
                    cells[0], cells[1], cells[2], cells[3], cells[4], cells[5], cells[6]
                ));
            }
            None => out.push_str("l\n"),
        }
    }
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
            Some(cells) => {
                out.push_str(&format!(
                    "0g {} {} {} {}\n",
                    fmt_real_18(cells[0]),
                    fmt_real_18(cells[1]),
                    fmt_real_18(cells[2]),
                    fmt_real_18(cells[3])
                ));
            }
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

/// Parses a TSM text (§5.4). Only the first seven bytes are settled: the tag
/// must be `#TS0200` or the parse fails with kernel outcome 6 (which
/// `addByTSMDescription` reports as code 3). Beyond the tag the reader here
/// accepts exactly the layout [`write_tsm`] produces — the documented header
/// order, the fixed record order and the five trailing lines — and keeps the
/// raw lines of the two unidentified blocks. The original reader's tolerance
/// for extra whitespace, CR characters, missing records and out-of-range ids
/// is UNCERTAIN-13.
pub fn read_tsm(text: &str) -> Result<TsmSurface, TsmError> {
    let bytes = text.as_bytes();
    if bytes.len() < TSM_TAG.len() || bytes[..TSM_TAG.len()] != TSM_TAG {
        return Err(TsmError::new(
            OUTCOME_REFUSED,
            "unrecognised TSM version tag",
        ));
    }

    let mut lines = Vec::new();
    for line in text[TSM_TAG.len()..].lines() {
        // The writer emits two LFs after the tag and one after every line;
        // blank lines carry no record.
        if !line.trim().is_empty() {
            lines.push(line);
        }
    }

    let mut surface = TsmSurface::new();
    let mut idx = 0;
    let mut reached_trailing = false;

    // The six header lines, in the documented order.
    surface.degree = parse_header(&mut lines, &mut idx, "degree", |v| {
        v.parse::<u32>()
            .map_err(|_| "degree is not an unsigned integer")
    })?;
    let cap = parse_header(&mut lines, &mut idx, "cap-type", |v| {
        CapType::from_text(v)
            .map(|c| c.raw() as i64)
            .ok_or("unknown cap-type")
    })?;
    surface.cap_type = CapType::from_raw_or_refuse(cap as i32)?;
    surface.star_smoothness = parse_header(&mut lines, &mut idx, "star-smoothness", |v| {
        v.parse::<i32>()
            .map_err(|_| "star-smoothness is not an integer")
    })?;

    // `units`: a real multiplier, one space, then the unit name text.
    let units = header_value(&mut lines, &mut idx, "units")?;
    let (multiplier, name) = units
        .split_once(' ')
        .ok_or_else(|| TsmError::new(OUTCOME_REFUSED, "units has no name"))?;
    surface.units_multiplier = multiplier
        .parse::<f64>()
        .map_err(|_| TsmError::new(OUTCOME_REFUSED, "units multiplier is not a real"))?;
    surface.units_name = name.to_string();

    let end_conditions = parse_header(&mut lines, &mut idx, "end-conditions", |v| match v {
        "OPEN" => Ok(0),
        "MULTIPLE_KNOTS" => Ok(1),
        "SUBD_CREASES" => Ok(2),
        _ => v
            .parse::<i64>()
            .map_err(|_| "end-conditions is not a known value or an integer"),
    })?;
    surface.end_conditions = end_conditions as i32;
    let star_knot_rule = parse_header(&mut lines, &mut idx, "star-knot-rule", |v| match v {
        "NURCCS" => Ok(0),
        "POLAR" => Ok(1),
        _ => v
            .parse::<i64>()
            .map_err(|_| "star-knot-rule is not a known value or an integer"),
    })?;
    surface.star_knot_rule = star_knot_rule as i32;

    // Body records. Tables appear in the fixed order f, e, v, l, then the
    // ec/pp records, then the optional block, then the g table.
    let mut in_g = false;
    while idx < lines.len() {
        let line = lines[idx];
        idx += 1;
        let mut fields = line.split(' ');
        let keyword = fields.next().unwrap_or("");
        match keyword {
            "f" => surface.faces.push(parse_f(&mut fields)?),
            "e" => surface.edges.push(parse_e(&mut fields)?),
            "v" => surface.vertices.push(parse_v(&mut fields)?),
            "l" => surface.links.push(parse_l(&mut fields)?),
            "ec" => surface.eces.push(parse_ec(&mut fields)?),
            "pp" => surface.pps.push(parse_pp(&mut fields)?),
            "0g" => {
                in_g = true;
                surface.grips.push(parse_g(&mut fields)?);
            }
            "tol" => {
                surface.tol = parse_real_field(&mut fields, "tol")?;
                surface.geom_tol = parse_real_after(&mut lines, &mut idx, "geom-tol")?;
                surface.ver = header_value(&mut lines, &mut idx, "ver")?;
                surface.behavior_version =
                    parse_int_after(&mut lines, &mut idx, "behavior-version")?;
                surface.compat_version = parse_int_after(&mut lines, &mut idx, "compat-version")?;
                reached_trailing = true;
                break;
            }
            // Unknown keywords: the per-entry list records (after the g
            // table) and the optional block (before it), whose keywords are
            // not yet identified; keep the raw lines.
            _ => {
                if in_g {
                    surface.extra_records.push(line.to_string());
                } else {
                    surface.optional_block.push(line.to_string());
                }
            }
        }
    }

    // The five trailing lines are required: the writer always emits them,
    // and a text that never reaches `tol` is not a surface.
    if !reached_trailing {
        return Err(TsmError::new(OUTCOME_REFUSED, "missing trailing records"));
    }
    Ok(surface)
}

/// Reads the value of a header line, enforcing the documented order.
fn header_value(lines: &mut Vec<&str>, idx: &mut usize, keyword: &str) -> Result<String, TsmError> {
    let line = lines
        .get(*idx)
        .ok_or_else(|| TsmError::new(OUTCOME_REFUSED, format!("missing header {keyword}")))?;
    let value = match line.split_once(' ') {
        Some((k, v)) if k == keyword => v.to_string(),
        _ => {
            return Err(TsmError::new(
                OUTCOME_REFUSED,
                format!("expected header {keyword}"),
            ));
        }
    };
    *idx += 1;
    Ok(value)
}

/// Reads a header line and maps its value.
fn parse_header<T, E: Into<TsmError>>(
    lines: &mut Vec<&str>,
    idx: &mut usize,
    keyword: &str,
    parse: impl Fn(&str) -> Result<T, E>,
) -> Result<T, TsmError> {
    let value = header_value(lines, idx, keyword)?;
    parse(&value).map_err(Into::into)
}

impl CapType {
    fn from_raw_or_refuse(raw: i32) -> Result<Self, TsmError> {
        match raw {
            -1 => Ok(Self::Invalid),
            0 => Ok(Self::G0),
            1 => Ok(Self::G1),
            2 => Ok(Self::G2),
            _ => Err(TsmError::new(OUTCOME_REFUSED, "unknown cap-type")),
        }
    }
}

fn parse_f(fields: &mut std::str::Split<'_, char>) -> Result<Option<[i64; 2]>, TsmError> {
    match (fields.next(), fields.next()) {
        (None, _) => Ok(None),
        (Some(a), Some(b)) if fields.next().is_none() => Ok(Some([
            a.parse().map_err(|_| bad("f record id"))?,
            b.parse().map_err(|_| bad("f record field"))?,
        ])),
        _ => Err(bad("f record shape")),
    }
}

fn parse_e(fields: &mut std::str::Split<'_, char>) -> Result<Option<(i64, f64)>, TsmError> {
    match (fields.next(), fields.next()) {
        (None, _) => Ok(None),
        (Some(a), Some(b)) if fields.next().is_none() => Ok(Some((
            a.parse().map_err(|_| bad("e record id"))?,
            b.parse().map_err(|_| bad("e record real"))?,
        ))),
        _ => Err(bad("e record shape")),
    }
}

fn parse_v(
    fields: &mut std::str::Split<'_, char>,
) -> Result<Option<(i64, VertexDirection)>, TsmError> {
    match (fields.next(), fields.next()) {
        (None, _) => Ok(None),
        (Some(a), Some(b)) if fields.next().is_none() => Ok(Some((
            a.parse().map_err(|_| bad("v record id"))?,
            VertexDirection::from_text(b).ok_or_else(|| bad("v record direction"))?,
        ))),
        _ => Err(bad("v record shape")),
    }
}

fn parse_l(fields: &mut std::str::Split<'_, char>) -> Result<Option<[i64; 7]>, TsmError> {
    let mut cells = [0; 7];
    for (i, cell) in cells.iter_mut().enumerate() {
        match fields.next() {
            // A bare `l` is a free slot; a used slot starts with its first integer.
            None if i == 0 => return Ok(None),
            None => return Err(bad("l record field")),
            Some(v) => *cell = v.parse().map_err(|_| bad("l record field"))?,
        }
    }
    if fields.next().is_some() {
        return Err(bad("l record shape"));
    }
    Ok(Some(cells))
}

fn parse_ec(fields: &mut std::str::Split<'_, char>) -> Result<(i64, f64), TsmError> {
    match (fields.next(), fields.next()) {
        (Some(a), Some(b)) if fields.next().is_none() => Ok((
            a.parse().map_err(|_| bad("ec record key"))?,
            b.parse().map_err(|_| bad("ec record real"))?,
        )),
        _ => Err(bad("ec record shape")),
    }
}

fn parse_pp(fields: &mut std::str::Split<'_, char>) -> Result<(i64, Vec<i64>), TsmError> {
    let key = fields
        .next()
        .and_then(|v| v.parse::<i64>().ok())
        .ok_or_else(|| bad("pp record key"))?;
    let mut list = Vec::new();
    for field in fields {
        list.push(field.parse::<i64>().map_err(|_| bad("pp record list"))?);
    }
    Ok((key, list))
}

fn parse_g(fields: &mut std::str::Split<'_, char>) -> Result<Option<[f64; 4]>, TsmError> {
    let mut cells = [0.0; 4];
    for (i, cell) in cells.iter_mut().enumerate() {
        match fields.next() {
            // A bare `0g` is a free slot; a used slot starts with its first real.
            None if i == 0 => return Ok(None),
            None => return Err(bad("g record field")),
            Some(v) => *cell = v.parse().map_err(|_| bad("g record real"))?,
        }
    }
    if fields.next().is_some() {
        return Err(bad("g record shape"));
    }
    Ok(Some(cells))
}

fn parse_real_field(
    fields: &mut std::str::Split<'_, char>,
    keyword: &str,
) -> Result<f64, TsmError> {
    let value = fields.next().ok_or_else(|| bad(keyword))?;
    value.parse::<f64>().map_err(|_| bad(keyword))
}

fn parse_real_after(
    lines: &mut Vec<&str>,
    idx: &mut usize,
    keyword: &str,
) -> Result<f64, TsmError> {
    let value = header_value(lines, idx, keyword)?;
    value
        .parse::<f64>()
        .map_err(|_| TsmError::new(OUTCOME_REFUSED, format!("{keyword} is not a real")))
}

fn parse_int_after(lines: &mut Vec<&str>, idx: &mut usize, keyword: &str) -> Result<i64, TsmError> {
    let value = header_value(lines, idx, keyword)?;
    value
        .parse::<i64>()
        .map_err(|_| TsmError::new(OUTCOME_REFUSED, format!("{keyword} is not an integer")))
}

fn bad(what: &str) -> TsmError {
    TsmError::new(OUTCOME_REFUSED, what.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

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
        // double shows: 0.0001 as a double is 1.00000000000000005e-4, and
        // %.18g (what the C++ stream writes) prints all 18 digits.
        assert_eq!(fmt_real_18(0.0001), "0.000100000000000000005");
        assert_eq!(fmt_real_18(123.456), "123.456000000000003");
        // Exponential notation below −4 and at or above 18, signed exponent
        // of at least two digits.
        assert_eq!(fmt_real_18(1e-5), "1.00000000000000008e-05");
        assert_eq!(fmt_real_18(1.5e-7), "1.49999999999999993e-07");
        assert_eq!(fmt_real_18(1e18), "1e+18");
        assert_eq!(fmt_real_18(1e20), "1e+20");
        // 17 decimal digits fit the fixed form exactly at 18 significant
        // digits.
        assert_eq!(fmt_real_18(1e17), "100000000000000000");
        // Zero keeps its sign.
        assert_eq!(fmt_real_18(0.0), "0");
        assert_eq!(fmt_real_18(-0.0), "-0");
        // Non-finite values follow the C stream text.
        assert_eq!(fmt_real_18(f64::NAN), "nan");
        assert_eq!(fmt_real_18(f64::INFINITY), "inf");
        assert_eq!(fmt_real_18(f64::NEG_INFINITY), "-inf");
        // 18 significant digits: 1/3 rounds at the 18th digit.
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
        let mut lines = text.lines();
        assert_eq!(lines.next().unwrap(), "#TS0200");
        assert_eq!(lines.next().unwrap(), "");
        assert_eq!(lines.next().unwrap(), "degree 3");
        assert_eq!(lines.next().unwrap(), "cap-type G1CAPS");
        assert_eq!(lines.next().unwrap(), "star-smoothness -2");
        assert_eq!(lines.next().unwrap(), "units 1 cm");
        assert_eq!(lines.next().unwrap(), "end-conditions MULTIPLE_KNOTS");
        assert_eq!(lines.next().unwrap(), "star-knot-rule NURCCS");
        assert_eq!(lines.next().unwrap(), "tol 0");
        assert_eq!(lines.next().unwrap(), "geom-tol 0");
        assert_eq!(lines.next().unwrap(), "ver 0");
        assert_eq!(lines.next().unwrap(), "behavior-version 0");
        assert_eq!(lines.next().unwrap(), "compat-version 0");
        assert!(lines.next().is_none());
        // Every line ends with a single LF, the last one included.
        assert!(text.ends_with("compat-version 0\n"));
    }

    #[test]
    fn slot_tables_keep_positional_numbers() {
        let mut surface = TsmSurface::new();
        surface.faces = vec![
            Some([1, 2]),
            None, // a free slot keeps its number
            Some([3, 4]),
        ];
        surface.edges = vec![Some((7, 0.25)), None];
        surface.vertices = vec![Some((1, VertexDirection::East)), None];
        surface.links = vec![None, Some([1, 2, 3, 4, 5, 6, 7])];
        let text = write_tsm(&surface);
        assert!(text.contains("f 1 2\n"));
        assert!(text.contains("f\n"));
        assert!(text.contains("f 3 4\n"));
        assert!(text.contains("e 7 0.25\n"));
        assert!(text.contains("e\n"));
        assert!(text.contains("v 1 EAST\n"));
        assert!(text.contains("v\n"));
        assert!(text.contains("l\n"));
        assert!(text.contains("l 1 2 3 4 5 6 7\n"));
        // The f table comes before the e table, and so on (§5.4 order).
        let f_pos = text.find("f 1 2").unwrap();
        let e_pos = text.find("e 7 0.25").unwrap();
        let v_pos = text.find("v 1 EAST").unwrap();
        let l_pos = text.find("l 1 2 3 4").unwrap();
        assert!(f_pos < e_pos && e_pos < v_pos && v_pos < l_pos);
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
        surface.eces = vec![(0, 0.5), (3, -1.25)];
        surface.pps = vec![(1, vec![2, 3]), (4, vec![])];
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
        assert_eq!(read.degree, surface.degree);
        assert_eq!(read.cap_type, surface.cap_type);
        assert_eq!(read.star_smoothness, surface.star_smoothness);
        assert_eq!(read.units_multiplier, surface.units_multiplier);
        assert_eq!(read.units_name, surface.units_name);
        assert_eq!(read.end_conditions, surface.end_conditions);
        assert_eq!(read.star_knot_rule, surface.star_knot_rule);
        assert_eq!(read.faces, surface.faces);
        assert_eq!(read.edges, surface.edges);
        assert_eq!(read.vertices, surface.vertices);
        assert_eq!(read.links, surface.links);
        assert_eq!(read.eces, surface.eces);
        assert_eq!(read.pps, surface.pps);
        assert_eq!(read.optional_block, surface.optional_block);
        assert_eq!(read.grips, surface.grips);
        assert_eq!(read.extra_records, surface.extra_records);
        assert_eq!(read.tol, surface.tol);
        assert_eq!(read.geom_tol, surface.geom_tol);
        assert_eq!(read.ver, surface.ver);
        assert_eq!(read.behavior_version, surface.behavior_version);
        assert_eq!(read.compat_version, surface.compat_version);
        // Writing the parsed surface reproduces the text byte for byte.
        assert_eq!(write_tsm(&read), text);
    }

    #[test]
    fn reader_refuses_anything_but_the_tag() {
        // §5.4: the reader reads exactly seven bytes and refuses anything
        // else with outcome 6.
        for text in ["", "#TS020", "#TS0300\n", "XML-ish\n", "#ts0200\n"] {
            let err = read_tsm(text).expect_err("refused");
            assert_eq!(err.outcome(), OUTCOME_REFUSED);
        }
        // A bare tag passes the byte check but has no records.
        assert!(read_tsm("#TS0200").is_err());
    }

    #[test]
    fn reader_rejects_missing_trailing_records() {
        let mut surface = TsmSurface::new();
        surface.degree = 1;
        let text = write_tsm(&surface);
        let mut truncated = text;
        // Cut the text before the trailing lines.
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
}
