//! Simulation data files (§22): the shipped fatigue material map, the
//! injection-moulding default material document and the localized
//! message lookup.
//!
//! §22.3: 54 fatigue-capable physical materials map to material library
//! ids running contiguously from `MaterialSim-200` to `MaterialSim-253`,
//! in file order ([`FATIGUE_MATERIALS`], [`parse_fatigue_materials`]).
//!
//! §22.4: the injection-moulding default material is a single record
//! ("Generic PP", supplier GENERIC, grade code CM16972, crystalline)
//! whose structure is a lossless read/write contract: 131 Tcode records,
//! dates stored as both text and epoch milliseconds, values stored flat
//! and row-major ([`MaterialDoc`]). The default process settings come
//! from tcodes 11002 (melt 493.15 K) and 11108 (mould 323.15 K).
//!
//! §22.5: the message tables ([`StringTable`]) carry the user-visible
//! messages per locale; a missing key or an empty translation returns
//! the caller's English default, a translation whose highest placeholder
//! number exceeds the default's is stale (English default used) and one
//! whose highest placeholder is lower is not caught.
//!
//! The loaders parse file text and validate strictly; reading the files
//! is the host's job.

use crate::error::{ErrorCode, SimError};
use std::collections::HashMap;

/// A malformed configuration file.
fn config_err(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::Unexpected, message)
}

/// One fatigue material mapping (§22.3): the physical material name and
/// its `ProteinMaterialId`.
pub type FatigueMaterial = (&'static str, &'static str);

/// The material document root ids and record types (§22.4).
pub const TSET_ID: u32 = 21000;
pub const TSET_SUB_ID: u32 = 16972;
pub const TSET_ROOT_TYPE: &str = "tset";
pub const TCODE_RECORD_TYPE: &str = "tcode";

/// The default material facts (§22.4): "Generic PP", a polypropylene
/// from supplier GENERIC, crystalline structure.
pub const DEFAULT_MATERIAL_NAME: &str = "Generic PP";
pub const DEFAULT_MATERIAL_CLASS: &str = "polypropylene";
pub const DEFAULT_MATERIAL_SUPPLIER: &str = "GENERIC";
pub const DEFAULT_MATERIAL_GRADE_CODE: &str = "CM16972";
pub const DEFAULT_MATERIAL_STRUCTURE: &str = "crystalline";

/// The contiguous id range of the fatigue materials (§22.3): the ids run
/// contiguously from `MaterialSim-200` to `MaterialSim-253`, in file
/// order.
pub const FATIGUE_ID_FIRST: u32 = 200;
pub const FATIGUE_ID_LAST: u32 = 253;

/// The `attributes.Description` join (§22.4): the trade name and the
/// manufacturer joined by a spaced colon; the literal values are taken
/// from the file as a fixture.
pub const DESCRIPTION_JOIN: &str = ": ";

/// Dates are stored as both text and epoch milliseconds (§22.4): for
/// example 1592784000000 for 22-JUN-20.
pub const EPOCH_MS_22JUN20: i64 = 1_592_784_000_000;
pub const EPOCH_MS_01JUL32: i64 = 1_972_252_800_000;

/// The default process settings tcodes (§22.4): melt temperature 11002
/// at 493.15 K (220 C) and mold surface temperature 11108 at 323.15 K
/// (50 C). These are what the injection-molding report shows under
/// Process Settings.
pub const MELT_TCODE: u32 = 11002;
pub const MELT_K: f64 = 493.15;
pub const MOLD_TCODE: u32 = 11108;
pub const MOLD_K: f64 = 323.15;

/// Convert a "DD-MMM-YY" date text to epoch milliseconds UTC (§22.4):
/// the month is matched case-insensitively and the two-digit year maps
/// into the 2000s.
#[must_use]
pub fn date_text_to_epoch_ms(text: &str) -> Option<i64> {
    const MONTHS: [&str; 12] = [
        "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC",
    ];
    let mut parts = text.split('-');
    let day: i64 = parts.next()?.parse().ok()?;
    let month_text = parts.next()?.to_ascii_uppercase();
    let year: i64 = parts.next()?.parse().ok()?;
    if parts.next().is_some() {
        return None;
    }
    let month = MONTHS.iter().position(|m| *m == month_text)? as i64 + 1;
    if !(1..=31).contains(&day) || !(1..=12).contains(&month) {
        return None;
    }
    let year = 2000 + year;
    Some(days_from_civil(year, month, day) * 86_400_000)
}

/// Days from the Unix epoch to a civil date (the standard algorithm).
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = y - era * 400;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe - 719468
}

/// Convert epoch milliseconds UTC back to a civil date (§22.4).
#[must_use]
pub fn epoch_ms_to_ymd(ms: i64) -> (i64, i64, i64) {
    let days = ms.div_euclid(86_400_000);
    let z = days + 719468;
    let era = if z >= 0 { z } else { z - 146096 } / 146097;
    let doe = z - era * 146097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (if m <= 2 { y + 1 } else { y }, m, d)
}

pub const KELVIN_OFFSET: f64 = 273.15;

/// Kelvin to Celsius.
#[must_use]
pub const fn kelvin_to_celsius(k: f64) -> f64 {
    k - KELVIN_OFFSET
}

/// The lookup outcome (§22.5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LookupOutcome {
    /// Start-up is still running: the default is returned without a
    /// lookup.
    EnglishDefaultNoLookup,
    /// A missing key: the caller's English default.
    EnglishDefault,
    /// An empty translation with the flag set: another string kept in
    /// the table entry (probably the table's own source text).
    TableSourceText,
    /// An empty translation without the flag: the caller's English
    /// default.
    EmptyTranslationEnglishDefault,
    /// A stale translation (highest placeholder number larger than the
    /// default's): a warning is logged and the English default is used.
    StaleWarningEnglishDefault,
    /// The translation is used.
    Translation,
}

/// The string-table lookup (§22.5): a missing key or an empty
/// translation returns the caller's English default (with the flag set
/// and an empty translation, the string kept in the table entry
/// instead); a translation whose highest placeholder number is larger
/// than the English default's is stale (warning logged, English default
/// used) and one whose highest placeholder is lower is not caught;
/// while start-up is still running the default is returned without a
/// lookup.
#[must_use]
pub const fn string_lookup(
    startup_running: bool,
    key_missing: bool,
    translation_empty: bool,
    flag_set: bool,
    translation_highest: i32,
    default_highest: i32,
) -> LookupOutcome {
    if startup_running {
        return LookupOutcome::EnglishDefaultNoLookup;
    }
    if key_missing {
        return LookupOutcome::EnglishDefault;
    }
    if translation_empty {
        if flag_set {
            return LookupOutcome::TableSourceText;
        }
        return LookupOutcome::EmptyTranslationEnglishDefault;
    }
    if translation_highest > default_highest {
        return LookupOutcome::StaleWarningEnglishDefault;
    }
    LookupOutcome::Translation
}

/// The highest positional placeholder number in a text (§22.5): `%1%`,
/// `%2%` and `%1$.3f` style markers contribute their number; `%s%`,
/// bare `%s` and `%%` contribute none.
#[must_use]
pub fn highest_placeholder(text: &str) -> i32 {
    let bytes = text.as_bytes();
    let mut i = 0;
    let mut highest = 0i32;
    while i < bytes.len() {
        if bytes[i] == b'%' {
            if i + 1 < bytes.len() && bytes[i + 1] == b'%' {
                i += 2;
                continue;
            }
            let mut j = i + 1;
            let mut value = 0i32;
            let mut digits = 0;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                value = value * 10 + i32::from(bytes[j] - b'0');
                digits += 1;
                j += 1;
            }
            if digits > 0 && value > highest {
                highest = value;
            }
            i = j;
            continue;
        }
        i += 1;
    }
    highest
}

/// The 54 fatigue material mappings (§22.3), in file order.
pub const FATIGUE_MATERIALS: &[FatigueMaterial] = &[
    ("5083_87_COLD_FORMED", "MaterialSim-200"),
    ("5052_H32", "MaterialSim-201"),
    ("5454_0_COLD_FORMED", "MaterialSim-202"),
    ("6061_T6_80_HOT_FORMED", "MaterialSim-203"),
    ("6061_T6_0_COLD_FORMED", "MaterialSim-204"),
    ("7175_T73_0_HOT_FORMED", "MaterialSim-205"),
    ("MANTEN", "MaterialSim-206"),
    ("RQC100", "MaterialSim-207"),
    ("SAE1006_85_HR", "MaterialSim-208"),
    ("SAE1006_85B_HR", "MaterialSim-209"),
    ("SAE1008_91_HR", "MaterialSim-210"),
    ("SAE1015_80_NORM", "MaterialSim-211"),
    ("SAE1018_106_HR", "MaterialSim-212"),
    ("SAE1018_118_QT", "MaterialSim-213"),
    ("SAE1018_209_QT", "MaterialSim-214"),
    ("SAE1020_107_HR", "MaterialSim-215"),
    ("SAE1020_108_ANLD", "MaterialSim-216"),
    ("SAE1030_128_HR", "MaterialSim-217"),
    ("SAE1030_128A_HR", "MaterialSim-218"),
    ("SAE1045_225_ANLD", "MaterialSim-219"),
    ("SAE1045_390_QT", "MaterialSim-220"),
    ("SAE1045_450_QT", "MaterialSim-221"),
    ("SAE1045_500_QT", "MaterialSim-222"),
    ("SAE1045_595_QT", "MaterialSim-223"),
    ("SAE1045_705_QT", "MaterialSim-224"),
    ("SAE1045_HV_HR", "MaterialSim-225"),
    ("SAE1080_371_QT", "MaterialSim-226"),
    ("SAE1080_410_QT", "MaterialSim-227"),
    ("SAE1080_421_AUST", "MaterialSim-228"),
    ("SAE1522_289_HR", "MaterialSim-229"),
    ("SAE1522_304_HR", "MaterialSim-230"),
    ("SAE1541_362_QT", "MaterialSim-231"),
    ("SAE1561_234_HR", "MaterialSim-232"),
    ("SAE4130_259_QT", "MaterialSim-233"),
    ("SAE4130_366_QT", "MaterialSim-234"),
    ("SAE4142_380_QT", "MaterialSim-235"),
    ("SAE4142_400_QT", "MaterialSim-236"),
    ("SAE4142_450_QT", "MaterialSim-237"),
    ("SAE4142_450A_QT", "MaterialSim-238"),
    ("SAE4142_475_QT", "MaterialSim-239"),
    ("SAE4142_475A_QT", "MaterialSim-240"),
    ("SAE4142_560_QT", "MaterialSim-241"),
    ("SAE4142_670_QT", "MaterialSim-242"),
    ("SAE4340_242_HR", "MaterialSim-243"),
    ("SAE4340_350A_QT", "MaterialSim-244"),
    ("SAE4340_350B_QT", "MaterialSim-245"),
    ("SAE4340_350C_QT", "MaterialSim-246"),
    ("SAE4340_409_QT", "MaterialSim-247"),
    ("SAE5160_434_QT", "MaterialSim-248"),
    ("SAE5210_517_H", "MaterialSim-249"),
    ("SAE8630_254_NORM", "MaterialSim-250"),
    ("SAE8640_361_QT", "MaterialSim-251"),
    ("SAE9262_260_NORM", "MaterialSim-252"),
    ("SAE9262_271_QT", "MaterialSim-253"),
];

// ---------------------------------------------------------------------------
// Config loaders (§22)
// ---------------------------------------------------------------------------

mod xml {
    //! A minimal XML scanner for the §22 configuration files: elements,
    //! attributes with their literal source preserved, character
    //! references and comments. No DTD processing (an internal subset is
    //! refused), no namespaces and no CDATA sections; the grammars at
    //! each loader document what the scanners accept.

    use super::{SimError, config_err};

    /// Nesting deeper than this is rejected; the config files are one or
    /// two levels deep.
    pub const MAX_DEPTH: usize = 64;

    /// One parsed attribute. `raw` is the literal source text from the
    /// attribute name through the closing quote, so spellings such as
    /// `AppName ="Simulation"` (§22.1) survive the parse.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct Attr {
        /// The attribute name.
        pub name: String,
        /// The attribute value with character references decoded.
        pub value: String,
        /// The literal attribute source.
        pub raw: String,
    }

    /// One parsed element.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub struct Node {
        /// The element name.
        pub name: String,
        /// The attributes in document order.
        pub attrs: Vec<Attr>,
        /// The child elements in document order.
        pub children: Vec<Node>,
    }

    impl Node {
        /// The first attribute with this name.
        #[must_use]
        pub fn attr(&self, name: &str) -> Option<&Attr> {
            self.attrs.iter().find(|a| a.name == name)
        }

        /// The decoded value of the first attribute with this name.
        #[must_use]
        pub fn value(&self, name: &str) -> Option<&str> {
            self.attr(name).map(|a| a.value.as_str())
        }

        /// The child elements with this name, in document order.
        #[must_use]
        pub fn children_named(&self, name: &str) -> Vec<&Node> {
            self.children.iter().filter(|c| c.name == name).collect()
        }
    }

    struct Scanner<'a> {
        bytes: &'a [u8],
        pos: usize,
    }

    impl Scanner<'_> {
        fn peek(&self) -> Option<u8> {
            self.bytes.get(self.pos).copied()
        }

        fn starts_with(&self, prefix: &[u8]) -> bool {
            self.bytes[self.pos..].starts_with(prefix)
        }

        fn eat(&mut self, byte: u8) -> Result<(), SimError> {
            if self.peek() == Some(byte) {
                self.pos += 1;
                Ok(())
            } else {
                Err(config_err(format!(
                    "expected '{}' at byte {}",
                    byte as char, self.pos
                )))
            }
        }

        fn skip_ws(&mut self) {
            while matches!(
                self.peek(),
                Some(b' ') | Some(b'\t') | Some(b'\r') | Some(b'\n')
            ) {
                self.pos += 1;
            }
        }

        /// Skip whitespace, comments, processing instructions and the
        /// doctype; an internal DTD subset is refused.
        fn skip_trivia(&mut self) -> Result<(), SimError> {
            loop {
                self.skip_ws();
                if self.starts_with(b"<!--") {
                    self.scan_until(b"-->")?;
                } else if self.starts_with(b"<?") {
                    self.scan_until(b"?>")?;
                } else if self.starts_with(b"<!") {
                    if self.bytes[self.pos..].starts_with(b"<!DOCTYPE")
                        || self.bytes[self.pos..].starts_with(b"<!doctype")
                    {
                        let rest = &self.bytes[self.pos + 2..];
                        let bracket = rest.iter().position(|&b| b == b'[');
                        let gt = rest.iter().position(|&b| b == b'>');
                        if bracket.is_some_and(|b| gt.is_some_and(|g| b < g)) {
                            return Err(config_err("internal DTD subsets are not supported"));
                        }
                    }
                    self.scan_until(b">")?;
                } else {
                    return Ok(());
                }
            }
        }

        /// Advance past `terminator`, erroring at end of input.
        fn scan_until(&mut self, terminator: &[u8]) -> Result<(), SimError> {
            if let Some(offset) = self.bytes[self.pos..]
                .windows(terminator.len())
                .position(|w| w == terminator)
            {
                self.pos += offset + terminator.len();
                Ok(())
            } else {
                Err(config_err("unterminated comment, instruction or doctype"))
            }
        }

        fn name(&mut self) -> Result<String, SimError> {
            let start = self.pos;
            while let Some(c) = self.peek() {
                if c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_' | b'.' | b':') {
                    self.pos += 1;
                } else {
                    break;
                }
            }
            if self.pos == start {
                return Err(config_err(format!("expected a name at byte {}", self.pos)));
            }
            std::str::from_utf8(&self.bytes[start..self.pos])
                .map(str::to_owned)
                .map_err(|_| config_err("invalid name"))
        }

        fn attribute(&mut self) -> Result<Attr, SimError> {
            let start = self.pos;
            let name = {
                let name_start = self.pos;
                while let Some(c) = self.peek() {
                    if c.is_ascii_whitespace() || matches!(c, b'=' | b'/' | b'>') {
                        break;
                    }
                    self.pos += 1;
                }
                if self.pos == name_start {
                    return Err(config_err(format!(
                        "expected an attribute name at byte {}",
                        self.pos
                    )));
                }
                std::str::from_utf8(&self.bytes[name_start..self.pos])
                    .map(str::to_owned)
                    .map_err(|_| config_err("invalid attribute name"))?
            };
            self.skip_ws();
            self.eat(b'=')?;
            self.skip_ws();
            let quote = self
                .peek()
                .ok_or_else(|| config_err("unterminated attribute"))?;
            if quote != b'"' && quote != b'\'' {
                return Err(config_err("attribute value must be quoted"));
            }
            self.pos += 1;
            let value_start = self.pos;
            loop {
                match self.peek() {
                    None => return Err(config_err("unterminated attribute value")),
                    Some(c) if c == quote => {
                        self.pos += 1;
                        break;
                    }
                    Some(_) => self.pos += 1,
                }
            }
            let value = decode_refs(
                std::str::from_utf8(&self.bytes[value_start..self.pos - 1])
                    .map_err(|_| config_err("invalid attribute value"))?,
            );
            let raw = std::str::from_utf8(&self.bytes[start..self.pos])
                .map(str::to_owned)
                .map_err(|_| config_err("invalid attribute source"))?;
            Ok(Attr { name, value, raw })
        }

        fn element(&mut self, depth: usize) -> Result<Node, SimError> {
            if depth > MAX_DEPTH {
                return Err(config_err("nesting deeper than the supported maximum"));
            }
            self.eat(b'<')?;
            let name = self.name()?;
            let mut attrs = Vec::new();
            loop {
                self.skip_ws();
                match self.peek() {
                    Some(b'/') => {
                        self.pos += 1;
                        self.eat(b'>')?;
                        return Ok(Node {
                            name,
                            attrs,
                            children: Vec::new(),
                        });
                    }
                    Some(b'>') => {
                        self.pos += 1;
                        break;
                    }
                    None => return Err(config_err(format!("unterminated <{name}>"))),
                    _ => attrs.push(self.attribute()?),
                }
            }
            let mut children = Vec::new();
            loop {
                if self.starts_with(b"</") {
                    break;
                }
                if self.peek().is_none() {
                    return Err(config_err(format!("unclosed <{name}>")));
                }
                if self.starts_with(b"<!--") {
                    self.scan_until(b"-->")?;
                } else if self.starts_with(b"<?") {
                    self.scan_until(b"?>")?;
                } else if self.peek() == Some(b'<') {
                    children.push(self.element(depth + 1)?);
                } else {
                    // Text content: skip it byte-wise; '<' is ASCII, so
                    // multi-byte UTF-8 sequences are never split.
                    while let Some(c) = self.peek() {
                        if c == b'<' {
                            break;
                        }
                        self.pos += 1;
                    }
                }
            }
            self.pos += 1; // '<'
            self.eat(b'/')?;
            let close_name = self.name()?;
            if close_name != name {
                return Err(config_err(format!("</{close_name}> closes <{name}>")));
            }
            self.skip_ws();
            self.eat(b'>')?;
            Ok(Node {
                name,
                attrs,
                children,
            })
        }
    }

    /// Decode the character references the config files use: the five
    /// named ones and decimal/hex numeric references. Unknown references
    /// pass through as written.
    fn decode_refs(text: &str) -> String {
        let mut out = String::with_capacity(text.len());
        let mut rest = text;
        while let Some(amp) = rest.find('&') {
            out.push_str(&rest[..amp]);
            let after = &rest[amp + 1..];
            let Some(semi) = after.find(';') else {
                out.push('&');
                rest = after;
                continue;
            };
            let entity = &after[..semi];
            match entity {
                "lt" => out.push('<'),
                "gt" => out.push('>'),
                "amp" => out.push('&'),
                "quot" => out.push('"'),
                "apos" => out.push('\''),
                _ => {
                    let numeric = entity
                        .strip_prefix("#x")
                        .or_else(|| entity.strip_prefix("#X"))
                        .and_then(|digits| u32::from_str_radix(digits, 16).ok())
                        .or_else(|| entity.strip_prefix('#').and_then(|d| d.parse::<u32>().ok()))
                        .and_then(char::from_u32);
                    match numeric {
                        Some(c) => out.push(c),
                        None => {
                            out.push('&');
                            out.push_str(entity);
                            out.push(';');
                        }
                    }
                    rest = &after[semi + 1..];
                    continue;
                }
            }
            rest = &after[semi + 1..];
        }
        out.push_str(rest);
        out
    }

    /// Parse a document: prolog trivia, one root element, trailing
    /// trivia.
    pub fn parse_document(text: &str) -> Result<Node, SimError> {
        let mut scanner = Scanner {
            bytes: text.as_bytes(),
            pos: 0,
        };
        scanner.skip_trivia()?;
        if scanner.peek() != Some(b'<') {
            return Err(config_err("expected the root element"));
        }
        let root = scanner.element(0)?;
        scanner.skip_trivia()?;
        if scanner.pos != scanner.bytes.len() {
            return Err(config_err("content after the root element"));
        }
        Ok(root)
    }
}

/// One parsed fatigue material mapping (§22.3).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FatigueMaterialDoc {
    /// The physical material name.
    pub name: String,
    /// The `ProteinMaterialId`.
    pub protein_material_id: String,
}

/// Parse the fatigue materials (§22.3).
///
/// The fixture grammar: a root element (any name) with `<Material>`
/// children carrying `Name` and `ProteinMaterialId`; unknown child
/// elements are ignored. The loader enforces the §22.3 contract on top
/// of the grammar: every id is a `MaterialSim-<number>` and the ids run
/// contiguously upward in file order.
pub fn parse_fatigue_materials(text: &str) -> Result<Vec<FatigueMaterialDoc>, SimError> {
    let root = xml::parse_document(text)?;
    let mut materials = Vec::new();
    for material in root.children_named("Material") {
        materials.push(FatigueMaterialDoc {
            name: material
                .value("Name")
                .map(str::to_owned)
                .ok_or_else(|| config_err("fatigue material without a Name"))?,
            protein_material_id: material
                .value("ProteinMaterialId")
                .map(str::to_owned)
                .ok_or_else(|| config_err("fatigue material without a ProteinMaterialId"))?,
        });
    }
    let mut expected: Option<u32> = None;
    for material in &materials {
        let number = material
            .protein_material_id
            .strip_prefix("MaterialSim-")
            .and_then(|digits| digits.parse::<u32>().ok())
            .ok_or_else(|| {
                config_err(format!(
                    "bad ProteinMaterialId '{}'",
                    material.protein_material_id
                ))
            })?;
        if let Some(previous) = expected.filter(|&previous| number != previous + 1) {
            return Err(config_err(format!(
                "fatigue ids must run contiguously: {} follows {}",
                number, previous
            )));
        }
        expected = Some(number);
    }
    Ok(materials)
}

/// One entry of a parsed string table (§22.5).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StringEntry {
    /// The `commandName` lookup key.
    pub command_name: String,
    /// The `devLabel` English source text.
    pub dev_label: String,
    /// The `translation` localized text (empty in `en-US`).
    pub translation: String,
}

/// A parsed `StringTable/<locale>/<Module>.xml` file (§22.5).
#[derive(Debug)]
pub struct StringTable {
    entries: Vec<StringEntry>,
    index: HashMap<String, usize>,
    startup_running: bool,
}

impl StringTable {
    /// Parse a string table. The schema is fixed by §22.5: a `<Resource>`
    /// root whose children are all `<label>` elements carrying
    /// `commandName`, `devLabel` and `translation` (escaped-HTML markup
    /// decoded by the scanner); a later duplicate `commandName` replaces
    /// the earlier entry.
    pub fn parse(text: &str) -> Result<Self, SimError> {
        let root = xml::parse_document(text)?;
        if root.name != "Resource" {
            return Err(config_err(format!(
                "expected a <Resource> root, found <{}>",
                root.name
            )));
        }
        let mut table = Self {
            entries: Vec::new(),
            index: HashMap::new(),
            startup_running: false,
        };
        for child in &root.children {
            if child.name != "label" {
                return Err(config_err(format!(
                    "unexpected <{}> in the string table",
                    child.name
                )));
            }
            let entry = StringEntry {
                command_name: child
                    .value("commandName")
                    .map(str::to_owned)
                    .ok_or_else(|| config_err("string entry without a commandName"))?,
                dev_label: child
                    .value("devLabel")
                    .map(str::to_owned)
                    .ok_or_else(|| config_err("string entry without a devLabel"))?,
                translation: child
                    .value("translation")
                    .map(str::to_owned)
                    .ok_or_else(|| config_err("string entry without a translation"))?,
            };
            match table.index.get(&entry.command_name).copied() {
                Some(previous) => table.entries[previous] = entry,
                None => {
                    table
                        .index
                        .insert(entry.command_name.clone(), table.entries.len());
                    table.entries.push(entry);
                }
            }
        }
        Ok(table)
    }

    /// Whether start-up is still running (§22.5): while it is, the
    /// default is returned without a lookup.
    #[must_use]
    pub fn startup_running(&self) -> bool {
        self.startup_running
    }

    /// Set the start-up-running state.
    pub fn set_startup_running(&mut self, running: bool) {
        self.startup_running = running;
    }

    /// The entry for a key.
    #[must_use]
    pub fn entry(&self, key: &str) -> Option<&StringEntry> {
        self.index.get(key).map(|&i| &self.entries[i])
    }

    /// The §22.5 lookup applied to the parsed entries: while start-up is
    /// running the default is returned without a lookup; a missing key
    /// returns the caller's English default; an empty translation
    /// returns the table entry's own source text with the flag set and
    /// the default otherwise; a translation whose highest placeholder
    /// number exceeds the default's is stale (the host logs the warning)
    /// and returns the default; anything else returns the translation.
    #[must_use]
    pub fn get_localized_string(&self, key: &str, english_default: &str, flag_set: bool) -> String {
        let entry = self.entry(key);
        let outcome = string_lookup(
            self.startup_running,
            entry.is_none(),
            entry.is_some_and(|e| e.translation.is_empty()),
            flag_set,
            entry.map_or(0, |e| highest_placeholder(&e.translation)),
            highest_placeholder(english_default),
        );
        match outcome {
            LookupOutcome::Translation => entry.map_or_else(String::new, |e| e.translation.clone()),
            LookupOutcome::TableSourceText => {
                entry.map_or_else(String::new, |e| e.dev_label.clone())
            }
            _ => english_default.to_string(),
        }
    }
}

mod json {
    //! A minimal lossless JSON reader and writer for §22.4: object member
    //! order, string literals (escapes included) and number literals are
    //! preserved verbatim, so a parsed document writes back byte-for-byte
    //! apart from inter-token whitespace. Object keys are re-encoded with
    //! the standard minimal escapes.

    use super::{SimError, config_err};

    /// Nesting deeper than this is rejected; the material document is
    /// three levels deep.
    pub const MAX_DEPTH: usize = 64;

    /// A parsed JSON value.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub enum Json {
        /// The null literal.
        Null,
        /// A boolean.
        Bool(bool),
        /// A number, kept as the literal text.
        Number(String),
        /// A string, kept as the literal source including quotes and
        /// escapes.
        StringLit(String),
        /// An array.
        Array(Vec<Json>),
        /// An object, members in document order.
        Object(Vec<(String, Json)>),
    }

    impl Json {
        /// Object member lookup by key.
        #[must_use]
        pub fn get(&self, key: &str) -> Option<&Json> {
            match self {
                Json::Object(members) => members.iter().find(|(k, _)| k == key).map(|(_, v)| v),
                _ => None,
            }
        }

        /// The array items when this is an array.
        #[must_use]
        pub fn as_array(&self) -> Option<&[Json]> {
            match self {
                Json::Array(items) => Some(items),
                _ => None,
            }
        }

        /// The decoded text of a string literal.
        #[must_use]
        pub fn text(&self) -> Option<String> {
            match self {
                Json::StringLit(literal) => Some(decode_string_literal(literal)),
                _ => None,
            }
        }

        /// The value as `i64` when the number literal is an integer.
        #[must_use]
        pub fn as_i64(&self) -> Option<i64> {
            match self {
                Json::Number(literal) => literal.parse().ok(),
                _ => None,
            }
        }

        /// The value as `f64`.
        #[must_use]
        pub fn as_f64(&self) -> Option<f64> {
            match self {
                Json::Number(literal) => literal.parse().ok(),
                _ => None,
            }
        }
    }

    /// Decode a string literal's escapes (`\"`, `\\`, `\/`, `\b`, `\f`,
    /// `\n`, `\r`, `\t` and `\uXXXX` with surrogate pairs); unknown
    /// escapes pass through as written.
    fn decode_string_literal(literal: &str) -> String {
        let bytes = literal.as_bytes();
        let mut out = String::with_capacity(literal.len());
        let mut i = 1; // skip the opening quote
        while i < bytes.len() {
            match bytes[i] {
                b'"' => break,
                b'\\' => {
                    i += 1;
                    if i >= bytes.len() {
                        break;
                    }
                    match bytes[i] {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{8}'),
                        b'f' => out.push('\u{c}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            if let Some((c, consumed)) = decode_unicode_escape(bytes, i + 1) {
                                out.push(c);
                                i += consumed;
                            }
                        }
                        _ => {
                            out.push('\\');
                            out.push(bytes[i] as char);
                        }
                    }
                }
                // Raw UTF-8: copy the whole sequence (continuation bytes
                // are >= 0x80).
                _ if bytes[i] >= 0x80 => {
                    let start = i;
                    i += 1;
                    while i < bytes.len() && bytes[i] >= 0x80 {
                        i += 1;
                    }
                    if let Ok(slice) = std::str::from_utf8(&bytes[start..i]) {
                        out.push_str(slice);
                    }
                }
                _ => out.push(bytes[i] as char),
            }
            i += 1;
        }
        out
    }

    /// Decode the `\uXXXX` escape starting at `pos` (the four hex
    /// digits), joining a surrogate pair when one follows; the returned
    /// count is the number of escape bytes consumed after the `u`.
    fn decode_unicode_escape(bytes: &[u8], pos: usize) -> Option<(char, usize)> {
        let hi = hex4(bytes, pos)?;
        let lo = hex4(bytes, pos + 6).filter(|&lo| {
            (0xD800..0xDC00).contains(&hi)
                && bytes.get(pos + 4) == Some(&b'\\')
                && bytes.get(pos + 5) == Some(&b'u')
                && (0xDC00..0xE000).contains(&lo)
        });
        if let Some(lo) = lo {
            let combined = 0x10000 + ((u32::from(hi) - 0xD800) << 10) + (u32::from(lo) - 0xDC00);
            return char::from_u32(combined).map(|c| (c, 10));
        }
        Some((char::from_u32(u32::from(hi)).unwrap_or('\u{fffd}'), 4))
    }

    fn hex4(bytes: &[u8], pos: usize) -> Option<u16> {
        let mut value = 0u16;
        for &b in bytes.get(pos..pos + 4)? {
            let digit = match b {
                b'0'..=b'9' => b - b'0',
                b'a'..=b'f' => b - b'a' + 10,
                b'A'..=b'F' => b - b'A' + 10,
                _ => return None,
            };
            value = value * 16 + u16::from(digit);
        }
        Some(value)
    }

    /// Encode an object key with the standard minimal escapes.
    fn encode_key(key: &str) -> String {
        let mut out = String::with_capacity(key.len() + 2);
        out.push('"');
        for c in key.chars() {
            match c {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                '\u{8}' => out.push_str("\\b"),
                '\u{c}' => out.push_str("\\f"),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                c if u32::from(c) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
                c => out.push(c),
            }
        }
        out.push('"');
        out
    }

    /// Serialize a value; string and number literals are written
    /// verbatim.
    #[must_use]
    pub fn to_text(value: &Json) -> String {
        let mut out = String::new();
        write_value(value, &mut out);
        out
    }

    fn write_value(value: &Json, out: &mut String) {
        match value {
            Json::Null => out.push_str("null"),
            Json::Bool(true) => out.push_str("true"),
            Json::Bool(false) => out.push_str("false"),
            Json::Number(literal) => out.push_str(literal),
            Json::StringLit(literal) => out.push_str(literal),
            Json::Array(items) => {
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    write_value(item, out);
                }
                out.push(']');
            }
            Json::Object(members) => {
                out.push('{');
                for (i, (key, item)) in members.iter().enumerate() {
                    if i > 0 {
                        out.push(',');
                    }
                    out.push_str(&encode_key(key));
                    out.push(':');
                    write_value(item, out);
                }
                out.push('}');
            }
        }
    }

    struct Scanner<'a> {
        bytes: &'a [u8],
        pos: usize,
    }

    impl Scanner<'_> {
        fn peek(&self) -> Option<u8> {
            self.bytes.get(self.pos).copied()
        }

        fn skip_ws(&mut self) {
            while matches!(
                self.peek(),
                Some(b' ') | Some(b'\t') | Some(b'\r') | Some(b'\n')
            ) {
                self.pos += 1;
            }
        }

        fn literal(&mut self, word: &str) -> Result<(), SimError> {
            if self.bytes[self.pos..].starts_with(word.as_bytes()) {
                self.pos += word.len();
                Ok(())
            } else {
                Err(config_err("invalid JSON literal"))
            }
        }

        fn value(&mut self, depth: usize) -> Result<Json, SimError> {
            if depth > MAX_DEPTH {
                return Err(config_err("nesting deeper than the supported maximum"));
            }
            match self.peek() {
                Some(b'{') => self.object(depth),
                Some(b'[') => self.array(depth),
                Some(b'"') => Ok(Json::StringLit(self.string_literal()?)),
                Some(b't') => {
                    self.literal("true")?;
                    Ok(Json::Bool(true))
                }
                Some(b'f') => {
                    self.literal("false")?;
                    Ok(Json::Bool(false))
                }
                Some(b'n') => {
                    self.literal("null")?;
                    Ok(Json::Null)
                }
                Some(b'-') | Some(b'0'..=b'9') => self.number(),
                _ => Err(config_err(
                    "unexpected character where a JSON value belongs",
                )),
            }
        }

        fn object(&mut self, depth: usize) -> Result<Json, SimError> {
            self.pos += 1; // '{'
            let mut members = Vec::new();
            self.skip_ws();
            if self.peek() == Some(b'}') {
                self.pos += 1;
                return Ok(Json::Object(members));
            }
            loop {
                self.skip_ws();
                if self.peek() != Some(b'"') {
                    return Err(config_err("object key must be a string"));
                }
                let key = decode_string_literal(&self.string_literal()?);
                self.skip_ws();
                if self.peek() != Some(b':') {
                    return Err(config_err("expected ':' between object key and value"));
                }
                self.pos += 1;
                self.skip_ws();
                let value = self.value(depth + 1)?;
                members.push((key, value));
                self.skip_ws();
                match self.peek() {
                    Some(b',') => self.pos += 1,
                    Some(b'}') => {
                        self.pos += 1;
                        return Ok(Json::Object(members));
                    }
                    _ => return Err(config_err("expected ',' or '}' in object")),
                }
            }
        }

        fn array(&mut self, depth: usize) -> Result<Json, SimError> {
            self.pos += 1; // '['
            let mut items = Vec::new();
            self.skip_ws();
            if self.peek() == Some(b']') {
                self.pos += 1;
                return Ok(Json::Array(items));
            }
            loop {
                self.skip_ws();
                items.push(self.value(depth + 1)?);
                self.skip_ws();
                match self.peek() {
                    Some(b',') => self.pos += 1,
                    Some(b']') => {
                        self.pos += 1;
                        return Ok(Json::Array(items));
                    }
                    _ => return Err(config_err("expected ',' or ']' in array")),
                }
            }
        }

        fn number(&mut self) -> Result<Json, SimError> {
            let start = self.pos;
            if self.peek() == Some(b'-') {
                self.pos += 1;
            }
            while let Some(c) = self.peek() {
                let continues = c.is_ascii_digit()
                    || c == b'.'
                    || matches!(c, b'e' | b'E')
                    || (matches!(c, b'+' | b'-')
                        && matches!(self.bytes.get(self.pos - 1), Some(b'e' | b'E')));
                if !continues {
                    break;
                }
                self.pos += 1;
            }
            let text = std::str::from_utf8(&self.bytes[start..self.pos])
                .map_err(|_| config_err("invalid JSON number"))?;
            text.parse::<f64>()
                .map(|_| Json::Number(text.to_owned()))
                .map_err(|_| config_err("invalid JSON number"))
        }

        /// Scan one string literal, keeping the source slice including
        /// the quotes and escapes.
        fn string_literal(&mut self) -> Result<String, SimError> {
            let start = self.pos;
            self.pos += 1; // opening quote
            loop {
                let c = self
                    .peek()
                    .ok_or_else(|| config_err("unterminated JSON string"))?;
                self.pos += 1;
                match c {
                    b'"' => {
                        return std::str::from_utf8(&self.bytes[start..self.pos])
                            .map(str::to_owned)
                            .map_err(|_| config_err("invalid JSON string"));
                    }
                    b'\\' => {
                        let e = self
                            .peek()
                            .ok_or_else(|| config_err("unterminated escape"))?;
                        self.pos += 1;
                        if e == b'u' {
                            for _ in 0..4 {
                                let digit = self
                                    .peek()
                                    .ok_or_else(|| config_err("truncated \\u escape"))?;
                                if !digit.is_ascii_hexdigit() {
                                    return Err(config_err("invalid hex digit in \\u escape"));
                                }
                                self.pos += 1;
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
    }

    /// Parse a JSON document.
    pub fn parse(text: &str) -> Result<Json, SimError> {
        let mut scanner = Scanner {
            bytes: text.as_bytes(),
            pos: 0,
        };
        scanner.skip_ws();
        let value = scanner.value(0)?;
        scanner.skip_ws();
        if scanner.pos != scanner.bytes.len() {
            return Err(config_err("content after the JSON document"));
        }
        Ok(value)
    }
}

/// One `tcode` record of the material document (§22.4), viewed over the
/// lossless tree.
#[derive(Debug, Clone, PartialEq)]
pub struct MaterialTcode {
    /// The `TcodeId`.
    pub tcode_id: i64,
    /// The `Description` text, which can hold a date such as "22-JUN-20"
    /// or a text value.
    pub description: Option<String>,
    /// The optional `Name`.
    pub name: Option<String>,
    /// The optional `Labels`.
    pub labels: Vec<String>,
    /// The optional `Units`.
    pub units: Vec<String>,
    /// The optional `Values`, stored flat and row-major for tabular
    /// data, parsed from the stored number literals.
    pub values: Vec<f64>,
}

/// The §22.4 injection-molding material document (`material.json`),
/// read and written losslessly: the tree is kept verbatim and the typed
/// views read over it. Parsing validates the shape §22.4 fixes — the
/// root is a `tset` with integer `TsetId`/`TsetSubId` and `attributes`
/// holding `Description`, `Name` and a `Tcodes` array of `tcode` records
/// with integer `TcodeId`s; unknown members are preserved.
#[derive(Debug, Clone, PartialEq)]
pub struct MaterialDoc {
    tree: json::Json,
    tset_id: i64,
    tset_sub_id: i64,
    description: String,
    name: String,
    tcodes: Vec<MaterialTcode>,
}

impl MaterialDoc {
    /// Parse and shape-check `material.json`.
    pub fn parse(text: &str) -> Result<Self, SimError> {
        let tree = json::parse(text)?;
        let tset_id = tree
            .get("TsetId")
            .and_then(json::Json::as_i64)
            .ok_or_else(|| config_err("the material root needs an integer TsetId"))?;
        let tset_sub_id = tree
            .get("TsetSubId")
            .and_then(json::Json::as_i64)
            .ok_or_else(|| config_err("the material root needs an integer TsetSubId"))?;
        if tree.get("type").and_then(json::Json::text).as_deref() != Some(TSET_ROOT_TYPE) {
            return Err(config_err("the material root type must be \"tset\""));
        }
        let attributes = tree
            .get("attributes")
            .ok_or_else(|| config_err("the material root needs an attributes object"))?;
        let description = attributes
            .get("Description")
            .and_then(json::Json::text)
            .ok_or_else(|| config_err("attributes.Description must be a string"))?;
        let name = attributes
            .get("Name")
            .and_then(json::Json::text)
            .ok_or_else(|| config_err("attributes.Name must be a string"))?;
        let records = attributes
            .get("Tcodes")
            .and_then(json::Json::as_array)
            .ok_or_else(|| config_err("attributes.Tcodes must be an array"))?;
        let mut tcodes = Vec::with_capacity(records.len());
        for record in records {
            let tcode_id = record
                .get("TcodeId")
                .and_then(json::Json::as_i64)
                .ok_or_else(|| config_err("every tcode needs an integer TcodeId"))?;
            if record.get("type").and_then(json::Json::text).as_deref() != Some(TCODE_RECORD_TYPE) {
                return Err(config_err("every tcode record type must be \"tcode\""));
            }
            let attrs = record
                .get("attributes")
                .ok_or_else(|| config_err("every tcode needs an attributes object"))?;
            tcodes.push(MaterialTcode {
                tcode_id,
                description: optional_text(attrs, "Description")?,
                name: optional_text(attrs, "Name")?,
                labels: optional_string_array(attrs, "Labels")?,
                units: optional_string_array(attrs, "Units")?,
                values: optional_number_array(attrs, "Values")?,
            });
        }
        Ok(Self {
            tree,
            tset_id,
            tset_sub_id,
            description,
            name,
            tcodes,
        })
    }

    /// Serialize losslessly: member order, key text, string escapes and
    /// number literals are preserved; inter-token whitespace is
    /// normalized.
    #[must_use]
    pub fn to_text(&self) -> String {
        json::to_text(&self.tree)
    }

    /// The root `TsetId`.
    #[must_use]
    pub fn tset_id(&self) -> i64 {
        self.tset_id
    }

    /// The root `TsetSubId`.
    #[must_use]
    pub fn tset_sub_id(&self) -> i64 {
        self.tset_sub_id
    }

    /// The `attributes.Description`: the trade name and the manufacturer
    /// joined by a spaced colon (§22.4).
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// The `attributes.Name`: the fixed generic label naming the
    /// thermoplastics material class (§22.4).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The Tcode records, in file order.
    #[must_use]
    pub fn tcodes(&self) -> &[MaterialTcode] {
        &self.tcodes
    }

    /// The record with this `TcodeId`.
    #[must_use]
    pub fn find_tcode(&self, tcode_id: i64) -> Option<&MaterialTcode> {
        self.tcodes.iter().find(|t| t.tcode_id == tcode_id)
    }
}

/// An optional string attribute of a tcode record.
fn optional_text(attrs: &json::Json, key: &str) -> Result<Option<String>, SimError> {
    match attrs.get(key) {
        None => Ok(None),
        Some(value) => value
            .text()
            .map(Some)
            .ok_or_else(|| config_err(format!("{key} must be a string"))),
    }
}

/// An optional string-array attribute of a tcode record.
fn optional_string_array(attrs: &json::Json, key: &str) -> Result<Vec<String>, SimError> {
    match attrs.get(key) {
        None => Ok(Vec::new()),
        Some(json::Json::Array(items)) => items
            .iter()
            .map(|item| {
                item.text()
                    .ok_or_else(|| config_err(format!("{key} must hold strings")))
            })
            .collect(),
        Some(_) => Err(config_err(format!("{key} must be an array"))),
    }
}

/// An optional number-array attribute of a tcode record.
fn optional_number_array(attrs: &json::Json, key: &str) -> Result<Vec<f64>, SimError> {
    match attrs.get(key) {
        None => Ok(Vec::new()),
        Some(json::Json::Array(items)) => items
            .iter()
            .map(|item| {
                item.as_f64()
                    .ok_or_else(|| config_err(format!("{key} must hold numbers")))
            })
            .collect(),
        Some(_) => Err(config_err(format!("{key} must be an array"))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fatigue_materials_are_contiguous_in_file_order() {
        assert_eq!(FATIGUE_MATERIALS.len(), 54);
        assert_eq!(
            FATIGUE_MATERIALS.len() as u32,
            FATIGUE_ID_LAST - FATIGUE_ID_FIRST + 1
        );
        // The first and last mappings, and the contiguity of the ids in
        // file order.
        assert_eq!(
            FATIGUE_MATERIALS[0],
            ("5083_87_COLD_FORMED", "MaterialSim-200")
        );
        assert_eq!(FATIGUE_MATERIALS[53], ("SAE9262_271_QT", "MaterialSim-253"));
        for (i, (_, id)) in FATIGUE_MATERIALS.iter().enumerate() {
            let n: u32 = id.strip_prefix("MaterialSim-").unwrap().parse().unwrap();
            assert_eq!(n, FATIGUE_ID_FIRST + i as u32);
        }
    }

    #[test]
    fn date_epoch_round_trips() {
        // The spec's two example dates.
        assert_eq!(date_text_to_epoch_ms("22-JUN-20"), Some(EPOCH_MS_22JUN20));
        assert_eq!(date_text_to_epoch_ms("01-Jul-32"), Some(EPOCH_MS_01JUL32));
        // The reverse conversion lands on the same civil dates.
        assert_eq!(epoch_ms_to_ymd(EPOCH_MS_22JUN20), (2020, 6, 22));
        assert_eq!(epoch_ms_to_ymd(EPOCH_MS_01JUL32), (2032, 7, 1));
        // The month match is case-insensitive; malformed input fails.
        assert_eq!(
            date_text_to_epoch_ms("22-Jun-20"),
            date_text_to_epoch_ms("22-JUN-20")
        );
        assert_eq!(date_text_to_epoch_ms("22-JUNX-20"), None);
        assert_eq!(date_text_to_epoch_ms("22-JUN-20-00"), None);
        assert_eq!(date_text_to_epoch_ms("32-JUN-20"), None);
    }

    #[test]
    fn default_process_settings() {
        // Melt 493.15 K is 220 C; mold 323.15 K is 50 C.
        assert_eq!(MELT_TCODE, 11002);
        assert_eq!(MOLD_TCODE, 11108);
        assert_eq!(kelvin_to_celsius(MELT_K), 220.0);
        assert_eq!(kelvin_to_celsius(MOLD_K), 50.0);
    }

    #[test]
    fn highest_placeholder_numbers() {
        // The highest placeholder number.
        assert_eq!(highest_placeholder("%1% and %2%"), 2);
        assert_eq!(highest_placeholder("%1$.3f"), 1);
        assert_eq!(highest_placeholder("%3% then %1$"), 3);
        assert_eq!(highest_placeholder("%s%"), 0);
        assert_eq!(highest_placeholder("%s"), 0);
        assert_eq!(highest_placeholder("100%% done"), 0);
        assert_eq!(highest_placeholder("plain"), 0);
    }

    #[test]
    fn lookup_rule_precedence() {
        // Start-up running: default without a lookup.
        assert_eq!(
            string_lookup(true, true, true, true, 5, 1),
            LookupOutcome::EnglishDefaultNoLookup
        );
        // Missing key: English default.
        assert_eq!(
            string_lookup(false, true, false, false, 0, 0),
            LookupOutcome::EnglishDefault
        );
        // Empty translation: table source text with the flag, default
        // without it.
        assert_eq!(
            string_lookup(false, false, true, true, 0, 0),
            LookupOutcome::TableSourceText
        );
        assert_eq!(
            string_lookup(false, false, true, false, 0, 0),
            LookupOutcome::EmptyTranslationEnglishDefault
        );
        // Stale: highest placeholder number larger than the default's.
        assert_eq!(
            string_lookup(false, false, false, false, 2, 1),
            LookupOutcome::StaleWarningEnglishDefault
        );
        // Lower is not caught: the translation is used.
        assert_eq!(
            string_lookup(false, false, false, false, 1, 2),
            LookupOutcome::Translation
        );
        assert_eq!(
            string_lookup(false, false, false, false, 1, 1),
            LookupOutcome::Translation
        );
    }

    // -- Config loaders (§22) ------------------------------------------------

    #[test]
    fn fatigue_materials_parse_and_check_contiguity() {
        // Build the fixture from the static table (§22.3) and check the
        // loader reproduces it: 54 materials, ids contiguous from
        // MaterialSim-200 to MaterialSim-253 in file order.
        let mut text = String::from("<FatigueMaterials>");
        for (name, id) in FATIGUE_MATERIALS {
            text.push_str(&format!(
                r#"<Material Name="{name}" ProteinMaterialId="{id}"/>"#
            ));
        }
        text.push_str("</FatigueMaterials>");
        let materials = parse_fatigue_materials(&text).unwrap();
        assert_eq!(materials.len(), FATIGUE_MATERIALS.len());
        assert_eq!(materials.len(), 54);
        for (expected, parsed) in FATIGUE_MATERIALS.iter().zip(&materials) {
            assert_eq!(parsed.name, expected.0);
            assert_eq!(parsed.protein_material_id, expected.1);
        }
        let first_number: u32 = materials
            .first()
            .unwrap()
            .protein_material_id
            .strip_prefix("MaterialSim-")
            .unwrap()
            .parse()
            .unwrap();
        let last_number: u32 = materials
            .last()
            .unwrap()
            .protein_material_id
            .strip_prefix("MaterialSim-")
            .unwrap()
            .parse()
            .unwrap();
        assert_eq!(first_number, FATIGUE_ID_FIRST);
        assert_eq!(last_number, FATIGUE_ID_LAST);

        // A gap or a foreign id prefix breaks the §22.3 contract.
        let gapped = "<FatigueMaterials><Material Name=\"A\" ProteinMaterialId=\"MaterialSim-200\"/><Material Name=\"B\" ProteinMaterialId=\"MaterialSim-202\"/></FatigueMaterials>";
        assert!(parse_fatigue_materials(gapped).is_err());
        let foreign = "<FatigueMaterials><Material Name=\"A\" ProteinMaterialId=\"MaterialX-200\"/></FatigueMaterials>";
        assert!(parse_fatigue_materials(foreign).is_err());
    }

    fn string_table_fixture() -> String {
        String::from(
            r#"<?xml version="1.0" encoding="utf-8"?>
<Resource>
  <label commandName="SimNoStructuralConstraintDefined"
         devLabel="At least one &lt;b&gt;constraint&lt;/b&gt; is required for load case %1%."
         translation="Mindestens eine constraint für Lastfall %1%."/>
  <label commandName="SimLoadMagnitudeMustBeNonZero"
         devLabel="The magnitude must be non-zero."
         translation=""/>
  <label commandName="SimPointMassInvalidMass"
         devLabel="Enter %1% or a larger mass."
         translation="Gib %2% ein."/>
  <label commandName="SimOnlyOneGravityAllowed"
         devLabel="Only one gravity load is allowed."
         translation="Nur eine Schwerkraftlast erlaubt."/>
</Resource>"#,
        )
    }

    #[test]
    fn string_table_parse_decodes_markup() {
        let table = StringTable::parse(&string_table_fixture()).unwrap();
        // The escaped-HTML markup and the line-feed reference decode.
        let entry = table.entry("SimNoStructuralConstraintDefined").unwrap();
        assert_eq!(
            entry.dev_label,
            "At least one <b>constraint</b> is required for load case %1%."
        );
        assert_eq!(
            entry.translation,
            "Mindestens eine constraint für Lastfall %1%."
        );
        // Numeric character references decode too.
        let numeric = StringTable::parse(
            r#"<Resource><label commandName="K" devLabel="a&#10;b&#x41;c" translation=""/></Resource>"#,
        )
        .unwrap();
        assert_eq!(numeric.entry("K").unwrap().dev_label, "a\nbAc");
        // A later duplicate key replaces the earlier entry.
        let duplicated = StringTable::parse(
            r#"<Resource>
                 <label commandName="K" devLabel="first" translation="one"/>
                 <label commandName="K" devLabel="second" translation="two"/>
               </Resource>"#,
        )
        .unwrap();
        assert_eq!(duplicated.entry("K").unwrap().dev_label, "second");

        // The schema is fixed by §22.5: anything else is an error.
        assert!(
            StringTable::parse(
                r#"<Labels><label commandName="K" devLabel="d" translation="t"/></Labels>"#
            )
            .is_err()
        );
        assert!(
            StringTable::parse(
                r#"<Resource><string commandName="K" devLabel="d" translation="t"/></Resource>"#
            )
            .is_err()
        );
        assert!(
            StringTable::parse(r#"<Resource><label commandName="K" devLabel="d"/></Resource>"#)
                .is_err()
        );
    }

    #[test]
    fn string_table_lookup_follows_the_spec_rules() {
        let mut table = StringTable::parse(&string_table_fixture()).unwrap();
        // While start-up is still running the default is returned
        // without a lookup.
        table.set_startup_running(true);
        assert!(table.startup_running());
        assert_eq!(
            table.get_localized_string(
                "SimPointMassInvalidMass",
                "Enter %1% or a larger mass.",
                false
            ),
            "Enter %1% or a larger mass."
        );
        table.set_startup_running(false);

        // A missing key returns the caller's English default.
        assert_eq!(
            table.get_localized_string("SimNoSuchKey", "The default.", false),
            "The default."
        );
        // A fresh translation (same highest placeholder number) is used.
        assert_eq!(
            table.get_localized_string(
                "SimNoStructuralConstraintDefined",
                "At least one constraint for load case %1%.",
                false
            ),
            "Mindestens eine constraint für Lastfall %1%."
        );
        // A stale translation (highest placeholder number larger than
        // the default's) falls back to the default.
        assert_eq!(
            table.get_localized_string(
                "SimPointMassInvalidMass",
                "Enter %1% or a larger mass.",
                false
            ),
            "Enter %1% or a larger mass."
        );
        // A translation whose highest placeholder is lower is not
        // caught.
        assert_eq!(
            string_lookup(false, false, false, false, 1, 2),
            LookupOutcome::Translation
        );
        // An empty translation returns the default, and with the flag
        // set the string kept in the table entry instead.
        assert_eq!(
            table.get_localized_string(
                "SimLoadMagnitudeMustBeNonZero",
                "A different default.",
                false
            ),
            "A different default."
        );
        assert_eq!(
            table.get_localized_string(
                "SimLoadMagnitudeMustBeNonZero",
                "A different default.",
                true
            ),
            "The magnitude must be non-zero."
        );
        // The en-US table has empty translations everywhere.
        let english = StringTable::parse(
            r#"<Resource><label commandName="K" devLabel="The default." translation=""/></Resource>"#,
        )
        .unwrap();
        assert_eq!(
            english.get_localized_string("K", "The default.", true),
            "The default."
        );
    }

    /// A compact material.json fixture built from the §22.4 facts: the
    /// root record plus representative Tcodes (a plain value, units, a
    /// date as text and epoch milliseconds, an e-notation value, the
    /// exact stored doubles, a quoted Description and the two default
    /// process-settings tcodes).
    fn material_fixture() -> String {
        String::from(
            r#"{"TsetId":21000,"TsetSubId":16972,"type":"tset","attributes":{"Description":"Generic PP: GENERIC","Name":"Thermoplastic","Tcodes":[{"TcodeId":622,"type":"tcode","attributes":{"Description":"coefficient of interaction (Ci)","Values":[0.002]}},{"TcodeId":1000,"type":"tcode","attributes":{"Description":"melt density","Units":["kg/m^3"],"Values":[737.5447]}},{"TcodeId":1004,"type":"tcode","attributes":{"Description":"2-domain modified Tait pvT coefficients","Values":[443.15,1.12e-07,0.001304,1.037e-06,84851800,0.00635,0.001171,3.631e-07,208383000,0.002403,0.0001322,0.05777,1.146e-08]}},{"TcodeId":1010,"type":"tcode","attributes":{"Description":"22-JUN-20","Values":[1592784000000]}},{"TcodeId":1140,"type":"tcode","attributes":{"Description":"specific heat table","Labels":["Temperature","Cp"],"Units":["K","J/kg-K","K/s"],"Values":[305.15,1786.0,-0.333]}},{"TcodeId":1602,"type":"tcode","attributes":{"Description":"mechanical properties E1, E2, v12, v23, G12","Values":[1574770048.0,1530860032.0,0.3580000102519989,0.4399999976158142,523900000.0]}},{"TcodeId":1633,"type":"tcode","attributes":{"Description":"data source \"text\""}},{"TcodeId":11002,"type":"tcode","attributes":{"Description":"melt temperature","Units":["K"],"Values":[493.15]}},{"TcodeId":11108,"type":"tcode","attributes":{"Description":"mold surface temperature","Units":["K"],"Values":[323.15]}}]}}"#,
        )
    }

    #[test]
    fn material_doc_round_trips_losslessly() {
        // §22.4: the structure is a lossless read/write contract; the
        // values, order, text and escapes must round-trip byte-for-byte.
        let fixture = material_fixture();
        let doc = MaterialDoc::parse(&fixture).unwrap();
        assert_eq!(doc.to_text(), fixture);
        // Re-parsing the written text yields the same document.
        let again = MaterialDoc::parse(&doc.to_text()).unwrap();
        assert_eq!(again, doc);
        assert_eq!(again.to_text(), doc.to_text());

        // The root facts.
        assert_eq!(doc.tset_id(), i64::from(TSET_ID));
        assert_eq!(doc.tset_sub_id(), i64::from(TSET_SUB_ID));
        assert_eq!(doc.description(), "Generic PP: GENERIC");
        assert!(doc.description().contains(DESCRIPTION_JOIN));
        assert_eq!(doc.name(), "Thermoplastic");

        // Number literals survive verbatim, including the e-notation
        // and the exact stored doubles.
        assert!(doc.to_text().contains("1.146e-08"));
        assert!(doc.to_text().contains("0.3580000102519989"));
        let tait = doc.find_tcode(1004).unwrap();
        assert_eq!(tait.values.len(), 13);
        assert_eq!(tait.values[1], 1.12e-07);
        let mechanical = doc.find_tcode(1602).unwrap();
        assert_eq!(mechanical.values[2], 0.3580000102519989);

        // Dates are stored as both text and epoch milliseconds.
        let date = doc.find_tcode(1010).unwrap();
        assert_eq!(date.description.as_deref(), Some("22-JUN-20"));
        assert_eq!(date.values[0] as i64, EPOCH_MS_22JUN20);
        assert_eq!(date_text_to_epoch_ms("22-JUN-20"), Some(EPOCH_MS_22JUN20));

        // Optional attributes: Labels/Units decode, absent ones are
        // empty, and a quoted Description round-trips.
        let heat = doc.find_tcode(1140).unwrap();
        assert_eq!(heat.labels, vec!["Temperature", "Cp"]);
        assert_eq!(heat.units.len(), 3);
        let plain = doc.find_tcode(622).unwrap();
        assert!(plain.labels.is_empty());
        assert!(plain.units.is_empty());
        assert_eq!(
            doc.find_tcode(1633).unwrap().description.as_deref(),
            Some("data source \"text\"")
        );
        assert!(doc.to_text().contains(r#"data source \"text\""#));

        // The default process settings (§22.4): melt 493.15 K, mold
        // 323.15 K.
        assert_eq!(
            doc.find_tcode(i64::from(MELT_TCODE)).unwrap().values,
            vec![MELT_K]
        );
        assert_eq!(
            doc.find_tcode(i64::from(MOLD_TCODE)).unwrap().values,
            vec![MOLD_K]
        );
        assert_eq!(kelvin_to_celsius(MELT_K), 220.0);
        assert_eq!(kelvin_to_celsius(MOLD_K), 50.0);
        assert_eq!(doc.tcodes().len(), 9);
    }

    #[test]
    fn material_doc_rejects_bad_shapes() {
        // The shape §22.4 fixes is validated strictly.
        let bad_type = material_fixture().replace(r#""type":"tset""#, r#""type":"TSET""#);
        assert!(MaterialDoc::parse(&bad_type).is_err());
        let missing_id = material_fixture().replace(r#""TsetId":21000,"#, "");
        assert!(MaterialDoc::parse(&missing_id).is_err());
        let string_id =
            material_fixture().replace(r#""TsetSubId":16972"#, r#""TsetSubId":"16972""#);
        assert!(MaterialDoc::parse(&string_id).is_err());
        let no_tcode_id = material_fixture().replace(r#""TcodeId":622,"#, "");
        assert!(MaterialDoc::parse(&no_tcode_id).is_err());
        let values_object = material_fixture().replace(r#""Values":[0.002]"#, r#""Values":{}"#);
        assert!(MaterialDoc::parse(&values_object).is_err());
        let no_description =
            material_fixture().replace(r#""Description":"Generic PP: GENERIC","#, "");
        assert!(MaterialDoc::parse(&no_description).is_err());
        // A tcode record of the wrong type is rejected.
        let wrong_record = material_fixture().replace(
            r#"{"TcodeId":622,"type":"tcode","#,
            r#"{"TcodeId":622,"type":"other","#,
        );
        assert!(MaterialDoc::parse(&wrong_record).is_err());
        // Unknown members are preserved by the lossless tree.
        let unknown = material_fixture().replace(
            r#""Name":"Thermoplastic","#,
            r#""Name":"Thermoplastic","Extra":true,"#,
        );
        let doc = MaterialDoc::parse(&unknown).unwrap();
        assert!(doc.to_text().contains(r#""Extra":true"#));
    }
}
