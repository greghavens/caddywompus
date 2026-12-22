//! Probing results files: the text a probing cycle writes back, read into its sections and
//! lines. This module holds the text layer: the line reader, the START/END section split, the
//! line grammar (machine values, file keys and the report records) and the callbacks it
//! drives. Building the results model from those callbacks is done by the receiver.
//!
//! Every pattern is searched from the start of one line (`^` where the grammar anchors). A
//! pattern's match count is one plus the highest-numbered group that took part, so an optional
//! group left out lowers the count.

use regex_lite::{Captures, Regex};

/// Interface error raised for a units code other than millimetre (0) or inch (1).
pub const ERROR_BAD_UNITS: i32 = 1010;

/// Status bit: more than one section was found (or a second START arrived in one section).
pub const STATUS_MULTIPLE_SECTIONS: u32 = 1;
/// Status bit: the file holds no line, or no section.
pub const STATUS_NO_DATA: u32 = 4;
/// Status bit: data lines were found outside every section.
pub const STATUS_DATA_OUTSIDE_SECTION: u32 = 5;

/// An extraction status: a set of numbered bits (0 to 6), merged by union.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExtractionStatus(pub u32);

impl ExtractionStatus {
    /// Sets or clears one bit; bits from 7 up are ignored.
    pub fn set(&mut self, bit: u32, on: bool) {
        if bit < 7 {
            if on {
                self.0 |= 1 << bit;
            } else {
                self.0 &= !(1 << bit);
            }
        }
    }
    /// Whether one bit is set.
    pub fn test(&self, bit: u32) -> bool {
        bit < 7 && self.0 & (1 << bit) != 0
    }
    /// Adds every bit of another status.
    pub fn merge(&mut self, other: ExtractionStatus) {
        self.0 |= other.0;
    }
}

/// The linear unit of a results file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResultsUnits {
    Millimeter,
    Inch,
}

impl ResultsUnits {
    /// The units of a units code: 0 is millimetre, 1 is inch, anything else is refused.
    pub fn from_code(code: i32) -> Result<Self, i32> {
        match code {
            0 => Ok(Self::Millimeter),
            1 => Ok(Self::Inch),
            _ => Err(ERROR_BAD_UNITS),
        }
    }
    /// A linear value in millimetres: inch values are multiplied by 25.4.
    pub fn linear(self, value: f64) -> f64 {
        match self {
            Self::Inch => value * 25.4,
            Self::Millimeter => value,
        }
    }
}

/// Splits file bytes into lines. A line ends at NUL, LF, CR, a 0xFF byte or the end of the
/// file; empty lines are dropped. A line that is valid UTF-8 is kept as it is; any other line
/// is read byte for byte (the C locale).
pub fn read_lines(bytes: &[u8]) -> Vec<String> {
    bytes
        .split(|b| matches!(b, 0 | b'\n' | b'\r' | 0xFF))
        .filter(|l| !l.is_empty())
        .map(|l| match std::str::from_utf8(l) {
            Ok(s) => s.to_owned(),
            Err(_) => l.iter().map(|&b| b as char).collect(),
        })
        .collect()
}

/// C `atof`: the longest leading decimal number (optional sign, digits, point, exponent) after
/// leading white space, or 0.
pub fn c_atof(text: &str) -> f64 {
    let s = text.trim_start_matches([' ', '\t', '\n', '\x0b', '\x0c', '\r']);
    let b = s.as_bytes();
    let mut i = 0;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let digits_start = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    let mut mantissa_digits = i - digits_start;
    if i < b.len() && b[i] == b'.' {
        i += 1;
        let frac_start = i;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        mantissa_digits += i - frac_start;
    }
    if mantissa_digits == 0 {
        return 0.0;
    }
    let mut end = i;
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
            j += 1;
        }
        let exp_start = j;
        while j < b.len() && b[j].is_ascii_digit() {
            j += 1;
        }
        if j > exp_start {
            end = j;
        }
    }
    let mut number = s[..end].to_owned();
    if number.ends_with('.') {
        number.push('0');
    }
    if number.starts_with('.') || number.starts_with("-.") || number.starts_with("+.") {
        number = number.replacen('.', "0.", 1);
    }
    number.parse().unwrap_or(0.0)
}

/// A captured number: when the text holds a '-' anywhere the value is negative, and the text
/// is read after its leading '+', '-' and space characters.
pub fn clean_number(text: &str) -> f64 {
    let body = text.trim_start_matches(['+', '-', ' ']);
    if text.contains('-') {
        c_atof(&format!("-{body}"))
    } else {
        c_atof(body)
    }
}

/// A record number: a base-10 32-bit integer filling the text (trailing white space allowed),
/// not negative.
pub fn parse_count(text: &str) -> Option<i32> {
    if text.is_empty() {
        return None;
    }
    let trimmed = text.trim_end_matches(|c: char| c.is_ascii_whitespace());
    let value: i64 = trimmed.trim_start().parse().ok()?;
    let value = i32::try_from(value).ok()?;
    (value >= 0).then_some(value)
}

/// An angle kept as its sine and cosine, built from degrees as the model does: the sine and
/// cosine of the angle modulo 180°, negated when the angle modulo 360° is 180° or more.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SinCos {
    pub sin: f64,
    pub cos: f64,
}

/// Floating modulo into [0, m) with an integer quotient, as the model computes it.
fn positive_mod(x: f64, m: f64) -> f64 {
    if m == 0.0 {
        return 0.0;
    }
    let r = x - f64::from((x / m).floor() as i32) * m;
    if r < 0.0 { r + m } else { r }
}

impl SinCos {
    pub fn from_degrees(degrees: f64) -> Self {
        let turn = positive_mod(degrees, 360.0);
        let half = positive_mod(degrees, 180.0) * std::f64::consts::PI / 180.0;
        let (mut sin, mut cos) = (half.sin(), half.cos());
        if 180.0 <= turn {
            sin = -sin;
            cos = -cos;
        }
        Self { sin, cos }
    }
}

/// The code of a report record: header A gives a component and a feature number, header B a
/// feature number and a name (the component is then −1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordCode {
    pub component: i32,
    pub feature: i32,
    pub name: Option<String>,
}

/// A SIZE line: nominal, actual and an optional tolerance, in millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SizeValue {
    pub nominal: f64,
    pub actual: f64,
    pub tolerance: Option<f64>,
}

/// A POSN line: nominal, actual and an optional true-position tolerance, in millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PositionValue {
    pub nominal: f64,
    pub actual: f64,
    pub tolerance: Option<f64>,
}

/// A POSN line whose axis was not measured: its nominal and optional tolerance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisNominal {
    pub nominal: f64,
    pub tolerance: Option<f64>,
}

/// An ANG line, in degrees (never unit-converted).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngleValue {
    pub nominal: SinCos,
    pub actual: SinCos,
    pub tolerance: Option<SinCos>,
}

/// A circle in the XY plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle2 {
    pub center: [f64; 2],
    pub radius: f64,
}

/// A plane through `point` with unit normal `normal`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane3 {
    pub normal: [f64; 3],
    pub point: [f64; 3],
}

/// A workplane frame: origin and unit axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Workplane {
    pub origin: [f64; 3],
    pub x: [f64; 3],
    pub y: [f64; 3],
    pub z: [f64; 3],
}

/// What a results file says, in reading order.
pub trait ResultsCallbacks {
    fn start(&mut self);
    fn end(&mut self);
    /// G330: a workplane.
    fn workplane_g330(&mut self, frame: &Workplane);
    /// G331: a workplane.
    fn workplane_g331(&mut self, frame: &Workplane);
    /// G800: a nominal inspection point with its surface normal, offset and the upper and
    /// lower tolerances (lower ≤ upper).
    fn inspection_point(
        &mut self,
        point: [f64; 3],
        normal: [f64; 3],
        offset: f64,
        upper: f64,
        lower: f64,
    );
    /// G801: a measured probe centre and probe radius (≥ 0).
    fn measured_point(&mut self, centre: [f64; 3], radius: f64);
    fn toolpath_id(&mut self, id: u32, sub_id: Option<u32>);
    fn cycle_depth(&mut self, depth: f64);
    fn results_file(&mut self, name: &str);
    fn circle(
        &mut self,
        code: &RecordCode,
        nominal: Circle2,
        actual: Circle2,
        diameter_tolerance: Option<f64>,
        position_tolerance: Option<f64>,
    );
    fn rectangle(
        &mut self,
        code: &RecordCode,
        length: &SizeValue,
        width: &SizeValue,
        x: &PositionValue,
        y: &PositionValue,
    );
    fn perpendicular_x(
        &mut self,
        code: &RecordCode,
        size: &SizeValue,
        x: &PositionValue,
        y_nominal: f64,
    );
    fn perpendicular_y(
        &mut self,
        code: &RecordCode,
        size: &SizeValue,
        x_nominal: f64,
        y: &PositionValue,
    );
    fn surface(
        &mut self,
        code: &RecordCode,
        axis: usize,
        nominal: Plane3,
        actual: Plane3,
        tolerance: Option<f64>,
    );
    fn corner(
        &mut self,
        code: &RecordCode,
        nominal: [f64; 2],
        actual: [f64; 2],
        tolerance: Option<f64>,
    );
    fn angle(&mut self, code: &RecordCode, value: &AngleValue);
}

/// One plus the highest-numbered group that took part, or `None` without a match.
fn count(caps: &Captures<'_>) -> usize {
    (0..caps.len())
        .rev()
        .find(|&i| caps.get(i).is_some())
        .map_or(0, |i| i + 1)
}

fn group<'a>(caps: &Captures<'a>, i: usize) -> &'a str {
    caps.get(i).map_or("", |m| m.as_str())
}

/// The compiled line grammar.
#[derive(Debug)]
pub struct Grammar {
    separator: Regex,
    header_a: Regex,
    header_b: Regex,
    size_d: Regex,
    size_axis: [Regex; 3],
    posn: [Regex; 3],
    posn_r: Regex,
    posn_z: Regex,
    not_measured: [Regex; 2],
    zero_actual: [Regex; 2],
    angle: Regex,
    out_of_tol: Regex,
    out_of_pos: Regex,
    angle_out_of_tol: Regex,
    tool_offset: Regex,
    toolpath_id: Regex,
    cycle_depth: Regex,
    results_file: Regex,
    start: Regex,
    end: Regex,
}

const S: &str = r"\s*";
const SEP: &str = r"[\s/]\s*";
const OS: &str = r"/?\s*";
const NUM: &str = r"[-+]?\s*[\d.]+";
const UNUM: &str = r"\+?[\d.]+";
const ZERO: &str = r"(?:0+(?:\.0*)?|\.0+)";
const NZ: &str = r"[-+]?\s*(?:\d*\.?\d*[1-9]+\d*|[1-9]+\d*\.\d*)";

fn tolv() -> String {
    format!("(?:EMPTY|({UNUM}))")
}

fn re(pattern: &str) -> Regex {
    Regex::new(pattern).expect("results grammar pattern")
}

impl Default for Grammar {
    fn default() -> Self {
        Self::new()
    }
}

impl Grammar {
    pub fn new() -> Self {
        let tv = tolv();
        let size_axis = |a: &str| {
            re(&format!(
                "^SIZE{S}{a}{OS}({NUM}){SEP}ACTUAL{OS}({NUM}){SEP}TOL{OS}{tv}{SEP}DEV{OS}{NUM}{OS}"
            ))
        };
        let posn = |a: &str| {
            re(&format!(
                "^POSN{S}{a}{OS}({NUM}){SEP}ACTUAL{OS}({NUM}){SEP}(?:TOL TP{OS}{tv}{SEP})?DEV{OS}{NUM}{OS}"
            ))
        };
        let not_measured = |a: &str| {
            re(&format!(
                "^POSN{S}{a}{OS}({NUM}){SEP}ACTUAL{OS}(?:NaN|EMPTY){SEP}(?:TOL TP{OS}{tv}{SEP})?DEV{OS}(?:NaN|EMPTY){S}"
            ))
        };
        let zero_actual = |a: &str| {
            re(&format!(
                "^POSN{S}{a}{OS}({NZ}){SEP}ACTUAL{OS}{ZERO}{SEP}(?:TOL TP{OS}{tv}{SEP})?DEV{OS}{ZERO}{OS}"
            ))
        };
        Self {
            separator: re(r"^\s*-+\s*\\?$"),
            header_a: re(&format!(
                r"^{S}COMPONENT NO{SEP}(\d+){SEP}FEATURE NO{SEP}(\d+){S}"
            )),
            header_b: re(&format!(
                r"^{S}FEATURE NO{SEP}(\d+){SEP}FEATURE NAME{SEP}(.*?){S}\\?$"
            )),
            size_d: re(&format!(
                "^SIZE{S}D{OS}({UNUM}){SEP}ACTUAL{OS}({UNUM}){SEP}(?:TOL{OS}{tv}{SEP})?DEV{OS}{NUM}{OS}"
            )),
            size_axis: [size_axis("X"), size_axis("Y"), size_axis("Z")],
            posn: [posn("X"), posn("Y"), posn("Z")],
            posn_r: posn("R"),
            posn_z: re(&format!(
                "^POSN{S}Z{OS}({NUM}){SEP}ACTUAL{OS}({NUM}){SEP}DEV{OS}{NUM}{OS}"
            )),
            not_measured: [not_measured("X"), not_measured("Y")],
            zero_actual: [zero_actual("X"), zero_actual("Y")],
            angle: re(&format!(
                "^ANG{OS}({NUM}){SEP}ACTUAL{OS}({NUM}){SEP}(?:TOL{OS}{tv}{SEP})?DEV{OS}{NUM}{OS}"
            )),
            out_of_tol: re(&format!(r"{S}\++OUT OF TOL\++{S}ERROR{OS}{NUM}{OS}")),
            out_of_pos: re(&format!(
                r"{S}\++OUT OF POS\++{S}ERROR TP{OS}{NUM}{OS}(?:RADIAL)?{S}"
            )),
            angle_out_of_tol: re(&format!(r"{S}\++ANG OUT OF TOL\++{S}ERROR{OS}{NUM}{OS}")),
            tool_offset: re(&format!(r"^TOOL OFFSET{OS}H[\d]+{S}")),
            toolpath_id: re(r"^[\s*]*TOOLPATHID[\s*]+(\d+(?:\.\d*)?)[\s*\\]*$"),
            cycle_depth: re(r"^[\s*]*CYCLEDEPTH[\s*]+([-+]?[\s*]*[\d.]+)[\s*\\]*"),
            results_file: re(r"^[\s*]*RESULTSFILE[\s*]+(.*?)[\s*\\]*$"),
            start: re(r"^.*START(?:[\s*]*'.*?')?[\s*]*"),
            end: re(r"^END(?:[\s*]*'.*?')?[\s*]*"),
        }
    }

    fn matches(r: &Regex, line: &str) -> bool {
        r.is_match(line)
    }

    /// Whether a line opens a section.
    pub fn is_start(&self, line: &str) -> bool {
        Self::matches(&self.start, line)
    }
    /// Whether a line closes a section.
    pub fn is_end(&self, line: &str) -> bool {
        Self::matches(&self.end, line)
    }
}

/// One results-file line parser: the grammar plus the file's units.
#[derive(Debug)]
pub struct LineParser<'g> {
    pub grammar: &'g Grammar,
    pub units: ResultsUnits,
}

/// The fields a machine values line must hold, in order, after its keyword.
const G330_FIELDS: &str = "NABCXYZIR";
const G331_FIELDS: &str = "NABCXYZ";
const G800_FIELDS: &str = "NXYZIJKOUL";
const G801_FIELDS: &str = "NXYZR";

/// Splits a machine values line into its field values, or `None` when it is not one. The line,
/// after its leading white space and '*', must begin with the keyword. Tabs, line breaks and
/// '*' then count as spaces, letters are upper-cased, the keyword is removed, the rest is
/// trimmed (spaces before, spaces and '\' after) and must read field letter, value, field
/// letter, value… for every field in order, each value a plain signed number.
pub fn split_values(line: &str, keyword: &str, fields: &str) -> Option<Vec<String>> {
    let lead = line.trim_start_matches([' ', '\n', '\r', '\t', '\x0b', '*']);
    if lead.len() < keyword.len() || !lead.starts_with(keyword) {
        return None;
    }
    let mapped: String = line
        .chars()
        .map(|c| match c {
            '\t' | '\n' | '\x0b' | '\r' | '*' => ' ',
            c => c.to_ascii_uppercase(),
        })
        .collect();
    let at = mapped.find(keyword)?;
    let mut rest = format!("{}{}", &mapped[..at], &mapped[at + keyword.len()..]);
    rest = rest
        .trim_start_matches(' ')
        .trim_end_matches([' ', '\\'])
        .to_owned();
    let value_shape = Regex::new(r"^ *[+-]? *[\d.]+ *$").expect("value pattern");
    let letters: Vec<char> = fields.chars().collect();
    let mut values = Vec::with_capacity(letters.len());
    for (i, &letter) in letters.iter().enumerate() {
        if rest.find(letter) != Some(0) {
            return None;
        }
        rest.remove(0);
        if rest.is_empty() {
            return None;
        }
        let end = if i + 1 < letters.len() {
            rest.find(letters[i + 1])?
        } else {
            rest.len()
        };
        let value = &rest[..end];
        if value.is_empty() || !value_shape.is_match(value) {
            return None;
        }
        values.push(value.to_owned());
        rest = rest[end..].to_owned();
    }
    Some(values)
}

/// The workplane of a G330/G331 line: T(X, Y, Z) · Rz(C) · Ry(B) · Rx(A), angles in degrees.
pub fn workplane_from_abc(a: f64, b: f64, c: f64, origin: [f64; 3]) -> Workplane {
    type M = [[f64; 4]; 4];
    let identity: M = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    let mul = |x: &M, y: &M| {
        let mut out = [[0.0; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                let mut s = 0.0;
                for k in 0..4 {
                    s += x[i][k] * y[k][j];
                }
                out[i][j] = s;
            }
        }
        out
    };
    let mut t = identity;
    t[0][3] = origin[0];
    t[1][3] = origin[1];
    t[2][3] = origin[2];
    let (sa, sb, sc) = (
        SinCos::from_degrees(a),
        SinCos::from_degrees(b),
        SinCos::from_degrees(c),
    );
    let mut rx = identity;
    rx[1][1] = sa.cos;
    rx[2][2] = sa.cos;
    rx[1][2] = -sa.sin;
    rx[2][1] = sa.sin;
    let mut ry = identity;
    ry[0][0] = sb.cos;
    ry[2][2] = sb.cos;
    ry[2][0] = -sb.sin;
    ry[0][2] = sb.sin;
    let mut rz = identity;
    rz[0][0] = sc.cos;
    rz[1][1] = sc.cos;
    rz[0][1] = -sc.sin;
    rz[1][0] = sc.sin;
    let m = mul(&mul(&mul(&t, &rz), &ry), &rx);
    let axis = |j: usize| {
        let v = [m[0][j], m[1][j], m[2][j]];
        let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        [v[0] / len, v[1] / len, v[2] / len]
    };
    Workplane {
        origin: [m[0][3], m[1][3], m[2][3]],
        x: axis(0),
        y: axis(1),
        z: axis(2),
    }
}

impl LineParser<'_> {
    fn linear(&self, text: &str) -> f64 {
        self.units.linear(clean_number(text))
    }

    /// Reads machine values lines (G800, G801, G330, G331, in that order).
    fn values_line(&self, line: &str, cb: &mut dyn ResultsCallbacks) -> bool {
        if let Some(v) = split_values(line, "G800", G800_FIELDS) {
            let p = [self.linear(&v[1]), self.linear(&v[2]), self.linear(&v[3])];
            let n = [
                clean_number(&v[4]),
                clean_number(&v[5]),
                clean_number(&v[6]),
            ];
            let (offset, upper, lower) =
                (self.linear(&v[7]), self.linear(&v[8]), self.linear(&v[9]));
            if lower <= upper {
                cb.inspection_point(p, n, offset, upper, lower);
                return true;
            }
        }
        if let Some(v) = split_values(line, "G801", G801_FIELDS) {
            let p = [self.linear(&v[1]), self.linear(&v[2]), self.linear(&v[3])];
            let r = self.linear(&v[4]);
            if 0.0 <= r {
                cb.measured_point(p, r);
                return true;
            }
        }
        for (keyword, fields, g331) in [("G330", G330_FIELDS, false), ("G331", G331_FIELDS, true)] {
            if let Some(v) = split_values(line, keyword, fields) {
                let (a, b, c) = (
                    clean_number(&v[1]),
                    clean_number(&v[2]),
                    clean_number(&v[3]),
                );
                let o = [self.linear(&v[4]), self.linear(&v[5]), self.linear(&v[6])];
                let frame = workplane_from_abc(a, b, c, o);
                if g331 {
                    cb.workplane_g331(&frame);
                } else {
                    cb.workplane_g330(&frame);
                }
                return true;
            }
        }
        false
    }

    /// Handles the line at `*at` of `lines[..end]`: START/END, the file keys, machine values or
    /// a report record. A record moves `*at` to its last line. Returns whether the line was
    /// understood.
    pub fn handle(
        &self,
        lines: &[String],
        at: &mut usize,
        end: usize,
        cb: &mut dyn ResultsCallbacks,
    ) -> bool {
        let g = self.grammar;
        let line = lines[*at].as_str();
        if g.is_start(line) {
            cb.start();
            return true;
        }
        if g.is_end(line) {
            cb.end();
            return true;
        }
        if let Some(caps) = g.toolpath_id.captures(line) {
            let v = clean_number(group(&caps, 1));
            if v != 0.0 {
                let scaled = (v * 10000.0) as i32 as u32;
                let sub = scaled % 100;
                cb.toolpath_id(scaled / 10000, (sub != 0).then_some(sub));
                return true;
            }
        }
        if self.values_line(line, cb) {
            return true;
        }
        if let Some(caps) = g.cycle_depth.captures(line) {
            cb.cycle_depth(self.linear(group(&caps, 1)));
            return true;
        }
        if let Some(caps) = g.results_file.captures(line) {
            cb.results_file(group(&caps, 1));
            return true;
        }
        self.record(lines, at, end, cb)
    }

    // --- report records -------------------------------------------------------------------

    fn code(&self, line: &str) -> Option<RecordCode> {
        let g = self.grammar;
        if let Some(c) = g.header_a.captures(line).filter(|c| count(c) == 3) {
            let feature = parse_count(group(&c, 2))?;
            let component = parse_count(group(&c, 1))?;
            return Some(RecordCode {
                component,
                feature,
                name: None,
            });
        }
        let c = g.header_b.captures(line).filter(|c| count(c) == 3)?;
        let feature = parse_count(group(&c, 1))?;
        let name = group(&c, 2);
        if name.is_empty() {
            return None;
        }
        Some(RecordCode {
            component: -1,
            feature,
            name: Some(name.to_owned()),
        })
    }

    /// The record header from line `at`: a separator line, the header, and a separator line
    /// exactly when one came first. Returns the code and the header's last line.
    fn header(&self, lines: &[String], at: usize, end: usize) -> Option<(RecordCode, usize)> {
        let sep = |i: usize| self.grammar.separator.is_match(&lines[i]);
        let mut c = at;
        let opened = sep(c);
        if opened {
            c += 1;
            if c >= end {
                return None;
            }
        }
        let code = self.code(&lines[c])?;
        if c + 1 >= end {
            return (!opened).then_some((code, c));
        }
        let closed = sep(c + 1);
        if opened != closed {
            return None;
        }
        if closed {
            c += 1;
        }
        Some((code, c))
    }

    /// The first data line after a header ending at `c`, past an optional TOOL OFFSET line.
    fn first_data_line(&self, lines: &[String], c: usize, end: usize) -> Option<usize> {
        let mut c = c + 1;
        if c >= end {
            return None;
        }
        if self.grammar.tool_offset.is_match(&lines[c]) {
            c += 1;
            if c >= end {
                return None;
            }
        }
        Some(c)
    }

    /// A SIZE (or POSN R) line at `c` with an optional following OUT OF TOL line.
    fn size(
        &self,
        lines: &[String],
        c: usize,
        end: usize,
        r: &Regex,
    ) -> Option<(SizeValue, usize)> {
        let caps = r.captures(&lines[c])?;
        let n = count(&caps);
        if !(3..=4).contains(&n) {
            return None;
        }
        let value = SizeValue {
            nominal: self.linear(group(&caps, 1)),
            actual: self.linear(group(&caps, 2)),
            tolerance: (n == 4).then(|| self.linear(group(&caps, 3))),
        };
        let last = if c + 1 < end && self.grammar.out_of_tol.is_match(&lines[c + 1]) {
            c + 1
        } else {
            c
        };
        Some((value, last))
    }

    fn diameter(&self, lines: &[String], c: usize, end: usize) -> Option<(SizeValue, usize)> {
        self.size(lines, c, end, &self.grammar.size_d)
            .or_else(|| self.size(lines, c, end, &self.grammar.posn_r))
    }

    fn position(&self, line: &str, r: &Regex) -> Option<PositionValue> {
        let caps = r.captures(line)?;
        let n = count(&caps);
        if !(3..=4).contains(&n) {
            return None;
        }
        Some(PositionValue {
            nominal: self.linear(group(&caps, 1)),
            actual: self.linear(group(&caps, 2)),
            tolerance: (n == 4).then(|| self.linear(group(&caps, 3))),
        })
    }

    fn axis_nominal(&self, line: &str, axis: usize) -> Option<AxisNominal> {
        let g = self.grammar;
        let read = |r: &Regex| {
            let caps = r.captures(line)?;
            let n = count(&caps);
            if !(2..=3).contains(&n) {
                return None;
            }
            Some(AxisNominal {
                nominal: self.linear(group(&caps, 1)),
                tolerance: (n == 3).then(|| self.linear(group(&caps, 2))),
            })
        };
        read(&g.not_measured[axis]).or_else(|| read(&g.zero_actual[axis]))
    }

    /// Past an optional OUT OF POS line after `c`.
    fn past_out_of_pos(&self, lines: &[String], c: usize, end: usize) -> usize {
        if c + 1 < end && self.grammar.out_of_pos.is_match(&lines[c + 1]) {
            c + 1
        } else {
            c
        }
    }

    fn record(
        &self,
        lines: &[String],
        at: &mut usize,
        end: usize,
        cb: &mut dyn ResultsCallbacks,
    ) -> bool {
        let i = *at;
        if let Some((a, a_end)) = self.perpendicular_x(lines, i, end) {
            if a_end + 1 < end
                && let Some((b, b_end)) = self.perpendicular_y(lines, a_end + 1, end)
                && rectangle_pairs(&a, &b)
            {
                cb.rectangle(&a.code, &a.size, &b.size, &a.position, &b.position);
                *at = b_end;
                return true;
            }
            cb.perpendicular_x(&a.code, &a.size, &a.position, a.other.nominal);
            *at = a_end;
            return true;
        }
        if let Some((b, b_end)) = self.perpendicular_y(lines, i, end) {
            cb.perpendicular_y(&b.code, &b.size, b.other.nominal, &b.position);
            *at = b_end;
            return true;
        }
        if let Some(last) = self.circle(lines, i, end, cb) {
            *at = last;
            return true;
        }
        if let Some(last) = self.corner(lines, i, end, cb) {
            *at = last;
            return true;
        }
        for axis in 0..3 {
            if let Some(last) = self.surface(lines, i, end, axis, cb) {
                *at = last;
                return true;
            }
        }
        if let Some(last) = self.angle(lines, i, end, cb) {
            *at = last;
            return true;
        }
        false
    }

    /// Header, size, POSN X measured, Y not measured, optional OUT OF POS; the two
    /// tolerances must agree.
    fn perpendicular_x(&self, lines: &[String], at: usize, end: usize) -> Option<(Single, usize)> {
        let (code, c) = self.header(lines, at, end)?;
        let c = self.first_data_line(lines, c, end)?;
        let (size, c) = self.diameter(lines, c, end)?;
        let c = c + 1;
        if c >= end {
            return None;
        }
        let position = self.position(&lines[c], &self.grammar.posn[0])?;
        let c = c + 1;
        if c >= end {
            return None;
        }
        let other = self.axis_nominal(&lines[c], 1)?;
        let last = self.past_out_of_pos(lines, c, end);
        same_tolerance(position.tolerance, other.tolerance).then_some((
            Single {
                code,
                size,
                position,
                other,
            },
            last,
        ))
    }

    /// Header, size, POSN X not measured, POSN Y measured, optional OUT OF POS.
    fn perpendicular_y(&self, lines: &[String], at: usize, end: usize) -> Option<(Single, usize)> {
        let (code, c) = self.header(lines, at, end)?;
        let c = self.first_data_line(lines, c, end)?;
        let (size, c) = self.diameter(lines, c, end)?;
        let c = c + 1;
        if c >= end {
            return None;
        }
        let other = self.axis_nominal(&lines[c], 0)?;
        let c = c + 1;
        if c >= end {
            return None;
        }
        let position = self.position(&lines[c], &self.grammar.posn[1])?;
        let last = self.past_out_of_pos(lines, c, end);
        same_tolerance(other.tolerance, position.tolerance).then_some((
            Single {
                code,
                size,
                position,
                other,
            },
            last,
        ))
    }

    /// Header, size (diameter), POSN X, POSN Y, optional OUT OF POS.
    fn circle(
        &self,
        lines: &[String],
        at: usize,
        end: usize,
        cb: &mut dyn ResultsCallbacks,
    ) -> Option<usize> {
        let (code, c) = self.header(lines, at, end)?;
        let c = self.first_data_line(lines, c, end)?;
        let (size, c) = self.diameter(lines, c, end)?;
        let c = c + 1;
        if c >= end {
            return None;
        }
        let x = self.position(&lines[c], &self.grammar.posn[0])?;
        let c = c + 1;
        if c >= end {
            return None;
        }
        let y = self.position(&lines[c], &self.grammar.posn[1])?;
        let last = self.past_out_of_pos(lines, c, end);
        if !same_tolerance(x.tolerance, y.tolerance) {
            return None;
        }
        let nominal = Circle2 {
            center: [x.nominal, y.nominal],
            radius: size.nominal * 0.5,
        };
        let actual = Circle2 {
            center: [x.actual, y.actual],
            radius: size.actual * 0.5,
        };
        cb.circle(&code, nominal, actual, size.tolerance, x.tolerance);
        Some(last)
    }

    /// Header, POSN X, POSN Y, optional OUT OF POS.
    fn corner(
        &self,
        lines: &[String],
        at: usize,
        end: usize,
        cb: &mut dyn ResultsCallbacks,
    ) -> Option<usize> {
        let (code, c) = self.header(lines, at, end)?;
        let c = self.first_data_line(lines, c, end)?;
        let x = self.position(&lines[c], &self.grammar.posn[0])?;
        let c = c + 1;
        if c >= end {
            return None;
        }
        let y = self.position(&lines[c], &self.grammar.posn[1])?;
        let last = self.past_out_of_pos(lines, c, end);
        if !same_tolerance(x.tolerance, y.tolerance) {
            return None;
        }
        cb.corner(
            &code,
            [x.nominal, y.nominal],
            [x.actual, y.actual],
            x.tolerance,
        );
        Some(last)
    }

    /// Header, then a SIZE line of the axis or a POSN line of the axis without tolerance. On
    /// X, a POSN line followed by a POSN Y line is a corner, not a surface.
    fn surface(
        &self,
        lines: &[String],
        at: usize,
        end: usize,
        axis: usize,
        cb: &mut dyn ResultsCallbacks,
    ) -> Option<usize> {
        let g = self.grammar;
        let (code, c) = self.header(lines, at, end)?;
        let c = self.first_data_line(lines, c, end)?;
        let posn = if axis == 2 { &g.posn_z } else { &g.posn[axis] };
        let (nominal, actual, tolerance, last) =
            if let Some((size, last)) = self.size(lines, c, end, &g.size_axis[axis]) {
                (size.nominal, size.actual, size.tolerance, last)
            } else {
                let p = self.position(&lines[c], posn)?;
                if p.tolerance.is_some() {
                    return None;
                }
                if axis == 0 && c + 1 < end && self.position(&lines[c + 1], &g.posn[1]).is_some() {
                    return None;
                }
                (p.nominal, p.actual, None, c)
            };
        let mut normal = [0.0; 3];
        normal[axis] = 1.0;
        let mut nominal_point = [0.0; 3];
        nominal_point[axis] = nominal;
        let mut actual_point = [0.0; 3];
        actual_point[axis] = actual;
        cb.surface(
            &code,
            axis,
            Plane3 {
                normal,
                point: nominal_point,
            },
            Plane3 {
                normal,
                point: actual_point,
            },
            tolerance,
        );
        Some(last)
    }

    /// Header, ANG line (degrees), optional ANG OUT OF TOL.
    fn angle(
        &self,
        lines: &[String],
        at: usize,
        end: usize,
        cb: &mut dyn ResultsCallbacks,
    ) -> Option<usize> {
        let g = self.grammar;
        let (code, c) = self.header(lines, at, end)?;
        let c = self.first_data_line(lines, c, end)?;
        let caps = g.angle.captures(&lines[c])?;
        let n = count(&caps);
        if !(3..=4).contains(&n) {
            return None;
        }
        let value = AngleValue {
            nominal: SinCos::from_degrees(clean_number(group(&caps, 1))),
            actual: SinCos::from_degrees(clean_number(group(&caps, 2))),
            tolerance: (n == 4).then(|| SinCos::from_degrees(clean_number(group(&caps, 3)))),
        };
        let last = if c + 1 < end && g.angle_out_of_tol.is_match(&lines[c + 1]) {
            c + 1
        } else {
            c
        };
        cb.angle(&code, &value);
        Some(last)
    }
}

/// One single-axis record: its size, the measured position and the other axis's nominal.
struct Single {
    code: RecordCode,
    size: SizeValue,
    position: PositionValue,
    other: AxisNominal,
}

/// Two optional tolerances agree: both absent, or both present within 1e-11.
fn same_tolerance(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(a), Some(b)) => (a - b).abs() <= 1e-11,
        _ => false,
    }
}

/// An X record followed by a Y record form a rectangle when they share the component, the
/// second feature number is the first plus one, each record's other-axis nominal matches the
/// other's measured nominal, and the size and position tolerances agree.
fn rectangle_pairs(a: &Single, b: &Single) -> bool {
    a.code.component == b.code.component
        && a.code.feature + 1 == b.code.feature
        && (a.position.nominal - b.other.nominal).abs() <= 1e-11
        && (b.position.nominal - a.other.nominal).abs() <= 1e-11
        && same_tolerance(a.size.tolerance, b.size.tolerance)
        && same_tolerance(a.position.tolerance, b.position.tolerance)
}

/// Runs the line parser over `lines[from..to]`; lines a record consumes are skipped.
pub fn parse_range(
    parser: &LineParser<'_>,
    lines: &[String],
    from: usize,
    to: usize,
    cb: &mut dyn ResultsCallbacks,
) {
    let mut at = from;
    while at < to {
        parser.handle(lines, &mut at, to, cb);
        at += 1;
    }
}

/// Callbacks that only notice data: every data line sets the data-outside-section bit.
struct OutsideIdentifier {
    status: ExtractionStatus,
}

impl ResultsCallbacks for OutsideIdentifier {
    fn start(&mut self) {}
    fn end(&mut self) {}
    fn workplane_g330(&mut self, _: &Workplane) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn workplane_g331(&mut self, _: &Workplane) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn inspection_point(&mut self, _: [f64; 3], _: [f64; 3], _: f64, _: f64, _: f64) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn measured_point(&mut self, _: [f64; 3], _: f64) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn toolpath_id(&mut self, _: u32, _: Option<u32>) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn cycle_depth(&mut self, _: f64) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn results_file(&mut self, _: &str) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn circle(&mut self, _: &RecordCode, _: Circle2, _: Circle2, _: Option<f64>, _: Option<f64>) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn rectangle(
        &mut self,
        _: &RecordCode,
        _: &SizeValue,
        _: &SizeValue,
        _: &PositionValue,
        _: &PositionValue,
    ) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn perpendicular_x(&mut self, _: &RecordCode, _: &SizeValue, _: &PositionValue, _: f64) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn perpendicular_y(&mut self, _: &RecordCode, _: &SizeValue, _: f64, _: &PositionValue) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn surface(&mut self, _: &RecordCode, _: usize, _: Plane3, _: Plane3, _: Option<f64>) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn corner(&mut self, _: &RecordCode, _: [f64; 2], _: [f64; 2], _: Option<f64>) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
    fn angle(&mut self, _: &RecordCode, _: &AngleValue) {
        self.status.set(STATUS_DATA_OUTSIDE_SECTION, true);
    }
}

/// The sections of a file and the status of the split.
#[derive(Clone, Debug, PartialEq)]
pub struct Sections {
    /// Line ranges `[from, to)`; a section runs from its START line through its END line, or
    /// up to the next START line or the end of the file when it is not closed.
    pub ranges: Vec<(usize, usize)>,
    pub status: ExtractionStatus,
}

/// Splits lines into sections. The lines outside the sections (before the first START,
/// between an END and the next START, and after the last section) are parsed only to notice
/// data there. No line or no section sets the no-data bit; two or more sections set the
/// multiple-sections bit.
pub fn split_sections(parser: &LineParser<'_>, lines: &[String]) -> Sections {
    let mut status = ExtractionStatus::default();
    if lines.is_empty() {
        status.set(STATUS_NO_DATA, true);
        return Sections {
            ranges: Vec::new(),
            status,
        };
    }
    let mut ranges = Vec::new();
    let mut open: Option<usize> = None;
    let mut outside: Option<usize> = Some(0);
    let check_outside = |outside: Option<usize>, upto: usize, status: &mut ExtractionStatus| {
        if let Some(from) = outside
            && from != upto
        {
            let mut id = OutsideIdentifier {
                status: ExtractionStatus::default(),
            };
            parse_range(parser, lines, from, upto, &mut id);
            status.merge(id.status);
        }
    };
    for (i, line) in lines.iter().enumerate() {
        if parser.grammar.is_start(line) {
            check_outside(outside, i, &mut status);
            if let Some(from) = open {
                ranges.push((from, i));
            }
            open = Some(i);
            outside = None;
        } else if parser.grammar.is_end(line)
            && let Some(from) = open.take()
        {
            ranges.push((from, i + 1));
            outside = Some(i + 1);
        }
    }
    if let Some(from) = open {
        ranges.push((from, lines.len()));
        outside = Some(lines.len());
    }
    check_outside(outside, lines.len(), &mut status);
    match ranges.len() {
        0 => status.set(STATUS_NO_DATA, true),
        1 => {}
        _ => status.set(STATUS_MULTIPLE_SECTIONS, true),
    }
    Sections { ranges, status }
}

/// The version a results file declares: major.minor.build, or unversioned (0.0.0).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ResultsFileVersion {
    pub major: u32,
    pub minor: u32,
    pub build: u32,
}

impl ResultsFileVersion {
    /// Reads "major.minor.build": three base-10 numbers, major above 0; anything else is
    /// unversioned.
    pub fn parse(text: &str) -> Self {
        let mut parts = text.splitn(3, '.');
        let (Some(a), Some(b), Some(c)) = (parts.next(), parts.next(), parts.next()) else {
            return Self::default();
        };
        let number = |s: &str| -> Option<i32> {
            let t = s.trim_end_matches(|ch: char| ch.is_ascii_whitespace());
            if t.is_empty() {
                return None;
            }
            i32::try_from(t.trim_start().parse::<i64>().ok()?).ok()
        };
        match (number(a), number(b), number(c)) {
            (Some(major), Some(minor), Some(build)) if major > 0 && minor >= 0 && build >= 0 => {
                Self {
                    major: major as u32,
                    minor: minor as u32,
                    build: build as u32,
                }
            }
            _ => Self::default(),
        }
    }
    pub fn unversioned(&self) -> bool {
        self.major == 0
    }
    /// Ordering by major, then minor, then build.
    pub fn is_less_than(&self, other: &Self) -> bool {
        (self.major, self.minor, self.build) < (other.major, other.minor, other.build)
    }
}

/// The file references a results file names.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FileReferences {
    pub results_file_version: String,
    pub cad_file_name: String,
    pub cldata_file_name: String,
    pub settings_file_name: String,
    pub document_id: String,
    pub document_version: String,
    pub model_version: String,
}

impl FileReferences {
    pub fn version(&self) -> ResultsFileVersion {
        ResultsFileVersion::parse(&self.results_file_version)
    }
}

/// Reads the file references: each key takes its value from the first line where
/// `KEY` is followed by blanks or '*' and a non-empty value (trailing blanks, '*' and '\'
/// dropped). RESULTSFILEVERSION must read major.minor.build without leading zeros.
pub fn extract_file_references(bytes: &[u8]) -> FileReferences {
    let value = r"[\s*]+(.*?)[\s*\\]*$";
    let version = r"[\s*]+([1-9]\d*\.(?:0|[1-9]\d*)\.(?:0|[1-9]\d*))[\s*\\]*$";
    let key = |k: &str, tail: &str| re(&format!("^.*{k}{tail}"));
    let patterns = [
        key("RESULTSFILEVERSION", version),
        key("CADFILENAME", value),
        key("CLDATAFILENAME", value),
        key("SETTINGSFILENAME", value),
        key("DOCUMENTID", value),
        key("DOCUMENTVERSION", value),
        key("MODELVERSION", value),
    ];
    let mut found: [String; 7] = Default::default();
    for line in read_lines(bytes) {
        for (slot, pattern) in found.iter_mut().zip(&patterns) {
            if slot.is_empty()
                && let Some(c) = pattern.captures(&line).filter(|c| count(c) == 2)
            {
                *slot = group(&c, 1).to_owned();
            }
        }
        if found.iter().all(|s| !s.is_empty()) {
            break;
        }
    }
    let [
        results_file_version,
        cad_file_name,
        cldata_file_name,
        settings_file_name,
        document_id,
        document_version,
        model_version,
    ] = found;
    FileReferences {
        results_file_version,
        cad_file_name,
        cldata_file_name,
        settings_file_name,
        document_id,
        document_version,
        model_version,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn references_take_the_first_value_and_versions_order() {
        let refs = extract_file_references(
            b"(RESULTSFILEVERSION 2.10.0)\n* CADFILENAME  part.f3d **\nCADFILENAME other\nRESULTSFILEVERSION 02.1.1\n",
        );
        assert_eq!(refs.cad_file_name, "part.f3d");
        assert_eq!(refs.results_file_version, "");
        let v = ResultsFileVersion::parse("2.10.0");
        assert!(ResultsFileVersion::parse("2.9.7").is_less_than(&v));
        assert!(ResultsFileVersion::parse("0.1.1").unversioned());
    }

    #[test]
    fn machine_values_and_records_follow_the_grammar() {
        assert_eq!(clean_number("- 1.5"), -1.5);
        assert_eq!(clean_number("+2."), 2.0);
        let v = split_values("*G801 N1 X-1 Y2. Z 3 R0.5\\", "G801", "NXYZR").unwrap();
        assert_eq!(v, ["1 ", "-1 ", "2. ", " 3 ", "0.5"].map(String::from));
        assert!(split_values("G801 N1 X1 Y2 R0.5", "G801", "NXYZR").is_none());
        let a = SinCos::from_degrees(-90.0);
        assert!((a.sin + 1.0).abs() < 1e-15 && a.cos.abs() < 1e-15);
    }
}

/// Interface error raised when a file-reference path is not valid UTF-8 text.
pub const ERROR_BAD_PATH: i32 = 1011;
/// Interface error raised when the file-reference file cannot be read.
pub const ERROR_UNREADABLE_FILE: i32 = 1012;

/// Reads the file references of the file at `path` (UTF-8 bytes). The path must be UTF-8 and
/// name a readable regular file.
pub fn extract_file_references_from_file(path: &[u8]) -> Result<FileReferences, i32> {
    let path = std::str::from_utf8(path).map_err(|_| ERROR_BAD_PATH)?;
    let path = std::path::Path::new(path);
    if !path.is_file() {
        return Err(ERROR_UNREADABLE_FILE);
    }
    let bytes = std::fs::read(path).map_err(|_| ERROR_UNREADABLE_FILE)?;
    Ok(extract_file_references(&bytes))
}

#[cfg(test)]
mod file_tests {
    use super::*;

    #[test]
    fn reference_files_report_bad_paths_and_unreadable_files() {
        assert_eq!(
            extract_file_references_from_file(b"\xff"),
            Err(ERROR_BAD_PATH)
        );
        let dir = std::env::temp_dir();
        assert_eq!(
            extract_file_references_from_file(dir.to_str().unwrap().as_bytes()),
            Err(ERROR_UNREADABLE_FILE)
        );
        let file = dir.join(format!("cw-cam-refs-{}.txt", std::process::id()));
        std::fs::write(&file, "DOCUMENTID abc\n").unwrap();
        let refs = extract_file_references_from_file(file.to_str().unwrap().as_bytes()).unwrap();
        std::fs::remove_file(&file).unwrap();
        assert_eq!(refs.document_id, "abc");
    }
}
