//! The CLD toolpath text format: the human-readable toolpath export of one operation,
//! the toolpath import of a setup, and the result format of custom strategy kernels.
//!
//! A file is a header line `FILE TYPE=<type>, VERSION=1.0` (the type is [`FILE_TYPE`], text the
//! format requires), comment lines starting with `#`, then one `OPERATION BEGIN` …
//! `OPERATION END` block per operation. A block holds the
//! operation, tool, holder, feed, coolant, spindle and work-plane records, then the motion:
//! `MOVEMENT <kind>` switches the movement kind of the following moves, `LINE TO(x,y,z)` is a
//! straight move and `ARC TO(x,y,z) CEN(x,y,z) NORM(x,y,z)` a circular move about `CEN` in the
//! plane with normal `NORM` (counter-clockwise about the normal). Keys and values are
//! separated by `, `; numbers are written with six decimals; lengths are millimetres.
//!
//! Parsing keeps every record so a parsed file writes back byte for byte.

mod exchange;
use std::fmt::Write as _;

use crate::error::{CamError, CamResult};
use crate::toolpath::movement;

/// File type of the header.
pub const FILE_TYPE: &str = "AutodeskCLD";
/// Format version written.
pub const VERSION: &str = "1.0";

/// Movement kind names, indexed by `MOVEMENT_*` value.
pub const MOVEMENT_NAMES: [&str; 20] = [
    "RAPID",
    "LEAD_IN",
    "CUTTING",
    "LEAD_OUT",
    "LINK_TRANSITION",
    "LINK_DIRECT",
    "RAMP_HELIX",
    "RAMP_PROFILE",
    "RAMP_ZIG_ZAG",
    "RAMP",
    "PLUNGE",
    "PREDRILL",
    "EXTENDED",
    "REDUCED",
    "FINISH_CUTTING",
    "HIGH_FEED",
    "DEPOSITING",
    "CONNECTION",
    "DRILL_BREAKTHROUGH",
    "GUN_DRILL_POSITIONING",
];

/// The `MOVEMENT_*` value of a name.
#[must_use]
pub fn movement_value(name: &str) -> Option<u32> {
    MOVEMENT_NAMES
        .iter()
        .position(|n| *n == name)
        .and_then(|i| u32::try_from(i).ok())
}

/// The name of a `MOVEMENT_*` value.
#[must_use]
pub fn movement_name(value: u32) -> Option<&'static str> {
    MOVEMENT_NAMES.get(value as usize).copied()
}

/// A value of a `KEY=value` pair.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum Value {
    /// A quoted string (written with `"`).
    Quoted(String),
    /// An unquoted token (ids, GUIDs, names like `RPM`).
    Bare(String),
    /// A number written with six decimals.
    Number(f64),
    /// An integer.
    Integer(i64),
    /// A list of `XY(r,z)` points.
    Profile(Vec<[f64; 2]>),
}

impl Value {
    fn write(&self, out: &mut String) {
        match self {
            Value::Quoted(s) => {
                let _ = write!(out, "\"{s}\"");
            }
            Value::Bare(s) => out.push_str(s),
            Value::Number(v) => out.push_str(&num(*v)),
            Value::Integer(v) => {
                let _ = write!(out, "{v}");
            }
            Value::Profile(points) => {
                out.push('[');
                for (i, p) in points.iter().enumerate() {
                    if i > 0 {
                        out.push_str(", ");
                    }
                    let _ = write!(out, "XY({},{})", num(p[0]), num(p[1]));
                }
                out.push(']');
            }
        }
    }

    /// The value as a number.
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Number(v) => Some(*v),
            #[allow(clippy::cast_precision_loss)]
            Value::Integer(v) => Some(*v as f64),
            Value::Bare(s) | Value::Quoted(s) => s.parse().ok(),
            Value::Profile(_) => None,
        }
    }

    /// The value as text.
    #[must_use]
    pub fn as_text(&self) -> String {
        match self {
            Value::Quoted(s) | Value::Bare(s) => s.clone(),
            other => {
                let mut s = String::new();
                other.write(&mut s);
                s
            }
        }
    }
}

/// A number with six decimals (`%f`).
#[must_use]
pub fn num(v: f64) -> String {
    let s = format!("{v:.6}");
    if s == "-0.000000" {
        "-0.000000".to_string()
    } else {
        s
    }
}

/// A record line inside an operation block.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub enum Record {
    /// `<WORD> K=v, K=v, …` (OPERATION, TOOL, HOLDER, SPINDLE).
    Pairs {
        /// Leading word.
        word: String,
        /// Key/value pairs in order.
        pairs: Vec<(String, Value)>,
    },
    /// `FEED <MOVEMENT>=<value>`.
    Feed {
        /// Movement name.
        movement: String,
        /// Feed (mm/min).
        value: f64,
    },
    /// `COOLANT <mode>`.
    Coolant(String),
    /// `WORKPLANE X_AXIS(…) Z_AXIS(…) ORIGIN(…)`.
    Workplane {
        /// X axis.
        x_axis: [f64; 3],
        /// Z axis.
        z_axis: [f64; 3],
        /// Origin.
        origin: [f64; 3],
    },
    /// `MOVEMENT <kind>`.
    Movement(String),
    /// `LINE TO(x,y,z)`.
    Line([f64; 3]),
    /// `ARC TO(…) CEN(…) NORM(…)`.
    Arc {
        /// End point.
        to: [f64; 3],
        /// Centre.
        center: [f64; 3],
        /// Plane normal.
        normal: [f64; 3],
    },
    /// A line this format does not model, kept verbatim.
    Other(String),
}

fn triple(name: &str, v: [f64; 3]) -> String {
    format!("{name}({},{},{})", num(v[0]), num(v[1]), num(v[2]))
}

impl Record {
    fn write(&self, out: &mut String) {
        match self {
            Record::Pairs { word, pairs } => {
                out.push_str(word);
                for (i, (k, v)) in pairs.iter().enumerate() {
                    out.push_str(if i == 0 { " " } else { ", " });
                    out.push_str(k);
                    out.push('=');
                    v.write(out);
                }
            }
            Record::Feed { movement, value } => {
                let _ = write!(out, "FEED {movement}={}", num(*value));
            }
            Record::Coolant(m) => {
                let _ = write!(out, "COOLANT {m}");
            }
            Record::Workplane {
                x_axis,
                z_axis,
                origin,
            } => {
                let _ = write!(
                    out,
                    "WORKPLANE {} {} {}",
                    triple("X_AXIS", *x_axis),
                    triple("Z_AXIS", *z_axis),
                    triple("ORIGIN", *origin)
                );
            }
            Record::Movement(m) => {
                let _ = write!(out, "MOVEMENT {m}");
            }
            Record::Line(p) => out.push_str(&format!("LINE {}", triple("TO", *p))),
            Record::Arc { to, center, normal } => {
                let _ = write!(
                    out,
                    "ARC {} {} {}",
                    triple("TO", *to),
                    triple("CEN", *center),
                    triple("NORM", *normal)
                );
            }
            Record::Other(s) => out.push_str(s),
        }
    }
}

/// One `OPERATION BEGIN` … `OPERATION END` block.
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Operation {
    /// Records in order.
    pub records: Vec<Record>,
}

impl Operation {
    /// The pairs of the first record with that leading word.
    #[must_use]
    pub fn pairs(&self, word: &str) -> Option<&[(String, Value)]> {
        self.records.iter().find_map(|r| match r {
            Record::Pairs { word: w, pairs } if w == word => Some(pairs.as_slice()),
            _ => None,
        })
    }

    /// A value of the first record with that word.
    #[must_use]
    pub fn value(&self, word: &str, key: &str) -> Option<&Value> {
        self.pairs(word)?
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v)
    }

    /// The feed of a movement kind.
    #[must_use]
    pub fn feed(&self, movement: &str) -> Option<f64> {
        self.records.iter().find_map(|r| match r {
            Record::Feed { movement: m, value } if m == movement => Some(*value),
            _ => None,
        })
    }
}

/// A whole CLD file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CldFile {
    /// Version of the header.
    pub version: String,
    /// Comment lines (without the `# `).
    pub comments: Vec<String>,
    /// Operation blocks.
    pub operations: Vec<Operation>,
}

impl CldFile {
    /// Writes the file (`\n` line ends, final newline).
    #[must_use]
    pub fn to_text(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "FILE TYPE={FILE_TYPE}, VERSION={}", self.version);
        for c in &self.comments {
            let _ = writeln!(out, "# {c}");
        }
        for op in &self.operations {
            out.push_str("OPERATION BEGIN\n");
            for r in &op.records {
                r.write(&mut out);
                out.push('\n');
            }
            out.push_str("OPERATION END\n");
        }
        out
    }

    /// Parses a file.
    ///
    /// # Errors
    /// Code 3 when the header is missing or not a CLD header, a block is not closed,
    /// or a motion record is malformed.
    pub fn parse(text: &str) -> CamResult<CldFile> {
        let mut lines = text.lines();
        let header = lines
            .next()
            .ok_or_else(|| CamError::bad_call("the toolpath file is empty"))?;
        let rest = header
            .strip_prefix("FILE TYPE=")
            .ok_or_else(|| CamError::bad_call("the toolpath file has no file type header"))?;
        let (ftype, version) = rest
            .split_once(", VERSION=")
            .ok_or_else(|| CamError::bad_call("the toolpath file header has no version"))?;
        if ftype != FILE_TYPE {
            return Err(CamError::bad_call("the file is not a CLD toolpath"));
        }
        let mut file = CldFile {
            version: version.to_string(),
            ..CldFile::default()
        };
        let mut current: Option<Operation> = None;
        for line in lines {
            if let Some(c) = line.strip_prefix('#') {
                file.comments
                    .push(c.strip_prefix(' ').unwrap_or(c).to_string());
                continue;
            }
            if line == "OPERATION BEGIN" {
                if current.is_some() {
                    return Err(CamError::bad_call("an operation block is not closed"));
                }
                current = Some(Operation::default());
                continue;
            }
            if line == "OPERATION END" {
                let op = current
                    .take()
                    .ok_or_else(|| CamError::bad_call("an operation block end has no start"))?;
                file.operations.push(op);
                continue;
            }
            if line.is_empty() && current.is_none() {
                continue;
            }
            let op = current
                .as_mut()
                .ok_or_else(|| CamError::bad_call("a record is outside an operation block"))?;
            op.records.push(parse_record(line)?);
        }
        if current.is_some() {
            return Err(CamError::bad_call("the last operation block is not closed"));
        }
        Ok(file)
    }
}

fn parse_num(s: &str) -> CamResult<f64> {
    s.trim()
        .parse()
        .map_err(|_| CamError::bad_call(format!("'{s}' is not a number")))
}

fn parse_triple(s: &str, name: &str) -> CamResult<([f64; 3], usize)> {
    let start = s
        .find(&format!("{name}("))
        .ok_or_else(|| CamError::bad_call(format!("{name} is missing")))?
        + name.len()
        + 1;
    let end = s[start..]
        .find(')')
        .ok_or_else(|| CamError::bad_call(format!("{name} is not closed")))?
        + start;
    let parts: Vec<&str> = s[start..end].split(',').collect();
    if parts.len() != 3 {
        return Err(CamError::bad_call(format!("{name} needs three numbers")));
    }
    Ok((
        [
            parse_num(parts[0])?,
            parse_num(parts[1])?,
            parse_num(parts[2])?,
        ],
        end + 1,
    ))
}

fn parse_value(raw: &str) -> CamResult<Value> {
    if let Some(inner) = raw.strip_prefix('"').and_then(|r| r.strip_suffix('"')) {
        return Ok(Value::Quoted(inner.to_string()));
    }
    if let Some(inner) = raw.strip_prefix('[').and_then(|r| r.strip_suffix(']')) {
        let mut pts = Vec::new();
        for item in inner.split("), ").filter(|s| !s.is_empty()) {
            let body = item.trim_start_matches("XY(").trim_end_matches(')');
            let (a, b) = body
                .split_once(',')
                .ok_or_else(|| CamError::bad_call("a profile point needs two numbers"))?;
            pts.push([parse_num(a)?, parse_num(b)?]);
        }
        return Ok(Value::Profile(pts));
    }
    if raw.contains('.') && raw.parse::<f64>().is_ok() && num(parse_num(raw)?) == raw {
        return Ok(Value::Number(parse_num(raw)?));
    }
    if let Ok(i) = raw.parse::<i64>()
        && i.to_string() == raw
    {
        return Ok(Value::Integer(i));
    }
    Ok(Value::Bare(raw.to_string()))
}

/// Splits `K=v, K=v` respecting quotes and brackets.
fn split_pairs(s: &str) -> CamResult<Vec<(String, Value)>> {
    let mut out = Vec::new();
    let bytes = s.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let eq = s[i..]
            .find('=')
            .ok_or_else(|| CamError::bad_call(format!("'{}' has no value", &s[i..])))?
            + i;
        let key = s[i..eq].to_string();
        let mut j = eq + 1;
        let (mut quote, mut depth) = (false, 0i32);
        while j < bytes.len() {
            match bytes[j] {
                b'"' => quote = !quote,
                b'[' | b'(' if !quote => depth += 1,
                b']' | b')' if !quote => depth -= 1,
                b',' if !quote && depth == 0 && s[j..].starts_with(", ") => break,
                _ => {}
            }
            j += 1;
        }
        out.push((key, parse_value(&s[eq + 1..j])?));
        i = if j < bytes.len() { j + 2 } else { j };
    }
    Ok(out)
}

fn parse_record(line: &str) -> CamResult<Record> {
    if let Some(r) = line.strip_prefix("LINE ") {
        return Ok(Record::Line(parse_triple(r, "TO")?.0));
    }
    if let Some(r) = line.strip_prefix("ARC ") {
        return Ok(Record::Arc {
            to: parse_triple(r, "TO")?.0,
            center: parse_triple(r, "CEN")?.0,
            normal: parse_triple(r, "NORM")?.0,
        });
    }
    if let Some(r) = line.strip_prefix("MOVEMENT ") {
        return Ok(Record::Movement(r.to_string()));
    }
    if let Some(r) = line.strip_prefix("COOLANT ") {
        return Ok(Record::Coolant(r.to_string()));
    }
    if let Some(r) = line.strip_prefix("WORKPLANE ") {
        return Ok(Record::Workplane {
            x_axis: parse_triple(r, "X_AXIS")?.0,
            z_axis: parse_triple(r, "Z_AXIS")?.0,
            origin: parse_triple(r, "ORIGIN")?.0,
        });
    }
    if let Some(r) = line.strip_prefix("FEED ") {
        let (m, v) = r
            .split_once('=')
            .ok_or_else(|| CamError::bad_call("a feed record has no value"))?;
        return Ok(Record::Feed {
            movement: m.to_string(),
            value: parse_num(v)?,
        });
    }
    if let Some((word, rest)) = line.split_once(' ')
        && word.chars().all(|c| c.is_ascii_uppercase() || c == '_')
        && rest.contains('=')
    {
        return Ok(Record::Pairs {
            word: word.to_string(),
            pairs: split_pairs(rest)?,
        });
    }
    Ok(Record::Other(line.to_string()))
}

/// One motion of an operation, in file units (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    /// Straight move.
    Line {
        /// `MOVEMENT_*` value.
        movement: u32,
        /// End point.
        to: [f64; 3],
    },
    /// Circular move counter-clockwise about `normal`.
    Arc {
        /// `MOVEMENT_*` value.
        movement: u32,
        /// End point.
        to: [f64; 3],
        /// Centre.
        center: [f64; 3],
        /// Plane normal.
        normal: [f64; 3],
    },
}

impl Operation {
    /// The motions of the block with their movement kinds (unknown kinds count as cutting).
    #[must_use]
    pub fn motions(&self) -> Vec<Motion> {
        let mut kind = movement::RAPID;
        let mut out = Vec::new();
        for r in &self.records {
            match r {
                Record::Movement(m) => kind = movement_value(m).unwrap_or(movement::CUTTING),
                Record::Line(p) => out.push(Motion::Line {
                    movement: kind,
                    to: *p,
                }),
                Record::Arc { to, center, normal } => out.push(Motion::Arc {
                    movement: kind,
                    to: *to,
                    center: *center,
                    normal: *normal,
                }),
                _ => {}
            }
        }
        out
    }

    /// Appends motions, writing a `MOVEMENT` record whenever the kind changes.
    pub fn push_motions(&mut self, motions: &[Motion], mut current: Option<u32>) {
        for m in motions {
            let k = match m {
                Motion::Line { movement, .. } | Motion::Arc { movement, .. } => *movement,
            };
            if current != Some(k) {
                self.records.push(Record::Movement(
                    movement_name(k).unwrap_or("CUTTING").to_string(),
                ));
                current = Some(k);
            }
            self.records.push(match *m {
                Motion::Line { to, .. } => Record::Line(to),
                Motion::Arc {
                    to, center, normal, ..
                } => Record::Arc { to, center, normal },
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BODY: &str = "# Date: 2-3-2025 10:00:00\n# Source: \"SAMPLE PART\"\nOPERATION BEGIN\nOPERATION NAME=\"Contour1\", TYPE=\"Contour\", ID=7\nTOOL DESCRIPTION=\"flat 3\", TYPE=\"bull nose end mill\", GUID=00000000-0000-4000-8000-000000000001, ID=3, NUMBER=4, DIAM=3.000000, CORNER_RAD=0.500000, FLUTES=2\nHOLDER DESCRIPTION=\"Collet 6\", GUID=, PRODUCT_ID=\"H-6\", PROFILE=[XY(10.500000,0.000000), XY(13.500000,38.119000)]\nFEED CUTTING=1500.000000\nFEED LEAD_IN=1200.000000\nCOOLANT FLOOD\nSPINDLE SPEED=8000.000000, MODE=RPM, DIR=CW\nWORKPLANE X_AXIS(-1.000000,0.000000,0.000000) Z_AXIS(0.000000,0.000000,-1.000000) ORIGIN(30.000000,-3.300000,11.000000)\nMOVEMENT RAPID\nLINE TO(-6.400000,-5.600000,27.000000)\nMOVEMENT LEAD_IN\nARC TO(-6.100000,-5.500000,10.900000) CEN(-6.100000,-5.500000,11.200000) NORM(0.402479,-0.915429,0.000000)\nMOVEMENT CUTTING\nLINE TO(-6.000000,-5.000000,10.900000)\nOPERATION END\n";

    fn header() -> String {
        format!("FILE TYPE={FILE_TYPE}, VERSION={VERSION}\n")
    }

    #[test]
    fn sample_round_trips_byte_for_byte() {
        let text = header() + BODY;
        let f = CldFile::parse(&text).unwrap();
        assert_eq!(f.operations.len(), 1);
        let op = &f.operations[0];
        assert_eq!(op.value("TOOL", "DIAM").unwrap().as_f64(), Some(3.0));
        assert_eq!(op.value("TOOL", "FLUTES"), Some(&Value::Integer(2)));
        assert_eq!(
            op.value("HOLDER", "GUID"),
            Some(&Value::Bare(String::new()))
        );
        assert_eq!(op.feed("LEAD_IN"), Some(1200.0));
        let m = op.motions();
        assert_eq!(m.len(), 3);
        assert!(matches!(m[1], Motion::Arc { movement: 1, .. }));
        assert_eq!(f.to_text(), text);
    }

    #[test]
    fn bad_files_are_refused() {
        assert!(CldFile::parse("").is_err());
        assert!(CldFile::parse("FILE TYPE=Other, VERSION=1.0\n").is_err());
        assert!(CldFile::parse(&(header() + "OPERATION BEGIN\n")).is_err());
        assert!(CldFile::parse(&(header() + "LINE TO(1,2,3)\n")).is_err());
    }
}
