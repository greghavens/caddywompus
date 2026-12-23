//! Physical-material extension data (spec section 7.3): the record that carries a
//! body's physical material through STEP translation
//! (the physical-material extension record).
//!
//! The record holds a material name and a map from type int to a property — a number
//! and a unit string. Its content type id is
//! `66A95D96-E267-4B3C-940D-EFC0B536759F`. It is serialised as compact JSON (no whitespace)
//! whose objects list their keys in byte order, and whose property list is a flat array
//! alternating the type integer and the property object, in ascending type order:
//!
//! ```text
//! {"m_name":"Steel","m_physicalMaterialProperties2":[0,{"physicalMaterialUnit":"kg/m^3",
//!  "physicalMaterialValue":7850.0},1,{"physicalMaterialUnit":"","physicalMaterialValue":0.3}]}
//! ```
//!
//! Numbers are spelled by [`crate::json_float::format`] (`7850.0`, `1.2e-05`, `1e+15`); a
//! non-finite value is written as `null`. Strings escape only `"`, `\`, and control
//! characters, and are cut at the first NUL.
//!
//! The unit-conversion table ([`from_internal`]) is the conversion from
//! internal units (section 7.3). The multiplications
//! are performed in double precision in the order written (`x * 0.1 * 1000.0`, not
//! `x * 100`), which matters for bit-exact output: for `x = 5.0 / 7.0` the two forms differ
//! by one ulp. The section 7.2 getter-factor layer is modelled by [`structural_factor`]
//! and [`structural`]; it feeds the conversions above but is not part of the record itself.

use std::collections::BTreeMap;

use crate::error::{MaterialsError, Result};

/// Content type id of the physical-material extension data.
pub const CONTENT_TYPE_ID: &str = "66A95D96-E267-4B3C-940D-EFC0B536759F";

/// Property type values (section 7.3).
pub mod prop {
    /// Density (type 0).
    pub const DENSITY: i32 = 0;
    /// Poisson's ratio (type 1).
    pub const POISSONS_RATIO: i32 = 1;
    /// Linear expansion coefficient (type 2).
    pub const LINEAR_EXPANSION: i32 = 2;
    /// Thermal conductivity (type 3).
    pub const THERMAL_CONDUCTIVITY: i32 = 3;
    /// Specific heat (type 4).
    pub const SPECIFIC_HEAT: i32 = 4;
    /// Ultimate tensile strength (type 5).
    pub const ULTIMATE_TENSILE_STRENGTH: i32 = 5;
    /// Yield strength (type 6).
    pub const YIELD_STRENGTH: i32 = 6;
    /// Young's modulus (type 7).
    pub const YOUNGS_MODULUS: i32 = 7;

    /// The order [`super::PhysicalMaterialExtensionData::change_key`] visits the types
    /// : 0, 1, 4, 5, 3, 2, 6, 7.
    pub const CHANGE_KEY_ORDER: [i32; 8] = [0, 1, 4, 5, 3, 2, 6, 7];
}

/// Section 7.2: the property names the structural getters read (after the
/// `structural_` prefix) and the factor each getter multiplies the stored number by
/// before the value reaches the section 7.3 export conversions. Density starts with a
/// zero result if either the instance or its structural connection is absent.
pub mod structural {
    /// `structural_Density` (getter factor 1e-6).
    pub const DENSITY: &str = "Density";
    /// `structural_Thermal_expansion_coefficient` (getter factor 1e-6).
    pub const THERMAL_EXPANSION_COEFFICIENT: &str = "Thermal_expansion_coefficient";
    /// `structural_Poisson_ratio` (getter factor 1).
    pub const POISSON_RATIO: &str = "Poisson_ratio";
    /// `structural_Specific_heat` (getter factor 1e7).
    pub const SPECIFIC_HEAT: &str = "Specific_heat";
    /// `structural_Thermal_conductivity` (getter factor 100).
    pub const THERMAL_CONDUCTIVITY: &str = "Thermal_conductivity";
    /// `structural_Minimum_tensile_strength` (getter factor 10).
    pub const MINIMUM_TENSILE_STRENGTH: &str = "Minimum_tensile_strength";
    /// `structural_Minimum_yield_stress` (getter factor 10).
    pub const MINIMUM_YIELD_STRESS: &str = "Minimum_yield_stress";
    /// `structural_Young_modulus` (getter factor 10).
    pub const YOUNG_MODULUS: &str = "Young_modulus";
}

/// The section 7.2 getter factor for property type `ty`: the stored structural-aspect
/// number is multiplied by this factor before [`PhysicalMaterialExtensionData::from_internal`]
/// applies the export conversion. `None` for types outside the eight settled getters.
#[must_use]
pub fn structural_factor(ty: i32) -> Option<f64> {
    match ty {
        prop::DENSITY | prop::LINEAR_EXPANSION => Some(1e-6),
        prop::POISSONS_RATIO => Some(1.0),
        prop::SPECIFIC_HEAT => Some(1e7),
        prop::THERMAL_CONDUCTIVITY => Some(100.0),
        prop::ULTIMATE_TENSILE_STRENGTH | prop::YIELD_STRENGTH | prop::YOUNGS_MODULUS => Some(10.0),
        _ => None,
    }
}

/// One physical-material property: a double and its unit string (empty when unitless).
#[derive(Debug, Clone, PartialEq)]
pub struct PhysicalMaterialProperty {
    /// The property value in the unit given by [`Self::unit`].
    pub value: f64,
    /// The unit string (`kg/m^3`, `J/(kg K)`, `N/m^2`, `W/(m K)`, `/K`, or empty).
    pub unit: String,
}

/// The physical-material extension-data record.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PhysicalMaterialExtensionData {
    /// Material name (the physical material's UI name).
    pub name: String,
    /// Property map, keyed by [`prop`] type. An ordered map: serialization emits keys in
    /// ascending order, and insertion never replaces an existing key.
    pub properties: BTreeMap<i32, PhysicalMaterialProperty>,
}

impl PhysicalMaterialExtensionData {
    /// A record with the given name and no properties.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            properties: BTreeMap::new(),
        }
    }

    /// Inserts `(type → property)` **only if the type is not yet in the map** (ordered-map
    /// insert: a second call for the same type is silently ignored, the first value wins).
    /// Returns whether the insert happened. There is no remove.
    pub fn set_material_property(&mut self, ty: i32, property: PhysicalMaterialProperty) -> bool {
        use std::collections::btree_map::Entry;
        match self.properties.entry(ty) {
            // An occupied entry keeps the first value: the insert ignores the call.
            Entry::Occupied(_) => false,
            Entry::Vacant(vacant) => {
                vacant.insert(property);
                true
            }
        }
    }

    /// The property the map holds for `ty`, copied out; `None` when the type is absent.
    pub fn material_property(&self, ty: i32) -> Option<(f64, String)> {
        self.properties.get(&ty).map(|p| (p.value, p.unit.clone()))
    }

    /// The value-specified result for `ty`: 1 when the map holds the type and
    /// its unit string is non-empty, or the type is outside 0–7 (test `(type & ~7) != 0`),
    /// or the type is 1; otherwise 0.
    pub fn is_value_specified(&self, ty: i32) -> bool {
        match self.properties.get(&ty) {
            Some(p) => !p.unit.is_empty() || (ty & !7) != 0 || ty == prop::POISSONS_RATIO,
            None => false,
        }
    }

    /// The change key used to detect modification between translations. An empty name
    /// gives an empty key. Otherwise the key is the name, then one section per type in
    /// [`prop::CHANGE_KEY_ORDER`] (0, 1, 4, 5, 3, 2, 6, 7), concatenated with no
    /// separators. A section is the value spelled by [`change_key_number`] followed by the
    /// unit when the unit is non-empty, written when the property is present and either its
    /// unit is non-empty or it is type 1 (Poisson's ratio); otherwise the section is the
    /// single character `#`.
    ///
    /// Example: `Steel` with only a density of 7850 kg/m^3 gives
    /// `Steel7850.000000kg/m^3#######`.
    #[must_use]
    pub fn change_key(&self) -> String {
        let mut key = String::new();
        if self.name.is_empty() {
            return key;
        }
        key.push_str(&self.name);
        for &ty in &prop::CHANGE_KEY_ORDER {
            match self.properties.get(&ty) {
                Some(p) if !p.unit.is_empty() || ty == prop::POISSONS_RATIO => {
                    key.push_str(&change_key_number(p.value));
                    key.push_str(&p.unit);
                }
                _ => key.push('#'),
            }
        }
        key
    }

    /// Converts an internal value of property `ty` to its exported value and unit, with the
    /// exact double-precision multiplication order (section 7.3 table).
    pub fn from_internal(ty: i32, x: f64) -> PhysicalMaterialProperty {
        match ty {
            prop::DENSITY => PhysicalMaterialProperty {
                // kg/cm³ → kg/m³
                value: x * 1_000_000.0,
                unit: "kg/m^3".to_string(),
            },
            prop::YOUNGS_MODULUS => PhysicalMaterialProperty {
                value: x * 0.1 * 1000.0,
                unit: "N/m^2".to_string(),
            },
            prop::POISSONS_RATIO => PhysicalMaterialProperty {
                value: x,
                unit: String::new(),
            },
            prop::SPECIFIC_HEAT => PhysicalMaterialProperty {
                value: x * 1e-7 * 1000.0,
                unit: "J/(kg K)".to_string(),
            },
            prop::LINEAR_EXPANSION => PhysicalMaterialProperty {
                value: x,
                unit: "/K".to_string(),
            },
            prop::THERMAL_CONDUCTIVITY => PhysicalMaterialProperty {
                value: x * 0.01,
                unit: "W/(m K)".to_string(),
            },
            prop::YIELD_STRENGTH => PhysicalMaterialProperty {
                value: x * 0.1 * 1000.0,
                unit: "N/m^2".to_string(),
            },
            prop::ULTIMATE_TENSILE_STRENGTH => PhysicalMaterialProperty {
                value: x * 0.1 * 1000.0,
                unit: "N/m^2".to_string(),
            },
            // Unknown types pass through unchanged with an empty unit.
            _ => PhysicalMaterialProperty {
                value: x,
                unit: String::new(),
            },
        }
    }

    /// The JSON document for the record (see the module docs). Never fails: a non-finite
    /// value is written as `null`.
    #[must_use]
    pub fn to_json(&self) -> String {
        let mut out = String::from("{\"m_name\":");
        json::push_string(&mut out, until_nul(&self.name));
        out.push_str(",\"m_physicalMaterialProperties2\":[");
        for (i, (ty, p)) in self.properties.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&format!("{ty},{{\"physicalMaterialUnit\":"));
            json::push_string(&mut out, until_nul(&p.unit));
            out.push_str(",\"physicalMaterialValue\":");
            if p.value.is_finite() {
                out.push_str(&crate::json_float::format(p.value));
            } else {
                out.push_str("null");
            }
            out.push('}');
        }
        out.push_str("]}");
        out
    }

    /// Parses the JSON document form (strict JSON; the reader of the original record).
    ///
    /// - `m_name` must be a string (an error when missing, null or another type).
    /// - `m_physicalMaterialProperties2` missing, null, an empty array or an empty object
    ///   means no properties; a non-empty object, a scalar or an odd-length array is an
    ///   error. The array is read two elements at a time: the type, then the property.
    /// - A type is a boolean (1 / 0), an integer (its low 32 bits) or a float (truncated
    ///   toward zero; out of the `i32` range it reads as `i32::MIN`); anything else, a
    ///   nested `[type, property]` pair included, is an error.
    /// - A property is an object whose `physicalMaterialValue` is a number and whose
    ///   `physicalMaterialUnit` is a string (cut at the first NUL); anything else is an
    ///   error. A later entry for the same type replaces an earlier one. Extra keys are
    ///   ignored; a duplicated object key keeps its last value.
    /// - A number too large for a double is an error.
    pub fn from_json(text: &str) -> Result<Self> {
        let root = json::parse(text)?;
        let name = root
            .get("m_name")
            .and_then(json::Json::as_str)
            .ok_or_else(|| json_err("m_name is missing or not a string"))?
            .to_string();
        let mut properties = BTreeMap::new();
        match root.get("m_physicalMaterialProperties2") {
            None | Some(json::Json::Null) => {}
            Some(json::Json::Obj(members)) if members.is_empty() => {}
            Some(json::Json::Arr(items)) => {
                if items.len() % 2 != 0 {
                    return Err(json_err("property list has an odd number of elements"));
                }
                for pair in items.chunks(2) {
                    let ty = match &pair[0] {
                        json::Json::Bool(b) => i32::from(*b),
                        json::Json::Int(i) => *i as u32 as i32,
                        json::Json::UInt(u) => *u as u32 as i32,
                        json::Json::Float(f) => truncate_to_i32(*f),
                        _ => return Err(json_err("property type is not a number")),
                    };
                    let body = &pair[1];
                    if !matches!(body, json::Json::Obj(_) | json::Json::Null) {
                        return Err(json_err("property is not an object"));
                    }
                    let value = match body.get("physicalMaterialValue") {
                        Some(json::Json::Int(i)) => *i as f64,
                        Some(json::Json::UInt(u)) => *u as f64,
                        Some(json::Json::Float(f)) => *f,
                        _ => return Err(json_err("physicalMaterialValue is not a number")),
                    };
                    let unit = body
                        .get("physicalMaterialUnit")
                        .and_then(json::Json::as_str)
                        .ok_or_else(|| json_err("physicalMaterialUnit is not a string"))?;
                    properties.insert(
                        ty,
                        PhysicalMaterialProperty {
                            value,
                            unit: until_nul(unit).to_string(),
                        },
                    );
                }
            }
            Some(_) => return Err(json_err("property list is not an array")),
        }
        Ok(Self { name, properties })
    }
}

/// The text before the first NUL (strings pass through a NUL-terminated copy).
fn until_nul(text: &str) -> &str {
    text.split('\0').next().unwrap_or_default()
}

/// A double truncated toward zero to `i32`; values outside the range read as `i32::MIN`
/// (the hardware conversion's invalid-result value).
fn truncate_to_i32(value: f64) -> i32 {
    let t = value.trunc();
    if (-2_147_483_648.0..=2_147_483_647.0).contains(&t) {
        t as i32
    } else {
        i32::MIN
    }
}

fn json_err(message: &str) -> MaterialsError {
    MaterialsError::Json(message.to_string())
}

/// The number spelling of the change key. A value whose magnitude is below 1e-13 (strictly;
/// -0.0 included) becomes +0; any other value is moved 1e-13 further from zero (subtracted
/// when negative, added otherwise, in double arithmetic). The result is then printed with
/// six fixed decimals, `.` as the decimal point and no exponent (`%.6f`): 7850 gives
/// `7850.000000`, 1.2e-5 gives `0.000012`, -1e-9 gives `-0.000000`. Infinities print as
/// `inf` / `-inf`; NaN prints as `nan`, the default negative NaN as `-nan(ind)`, other
/// negative quiet NaNs as `-nan` and signaling NaNs as `nan(snan)` / `-nan(snan)`.
#[must_use]
pub fn change_key_number(value: f64) -> String {
    const SMALL: f64 = 1e-13;
    if value.is_nan() {
        let bits = value.to_bits();
        let negative = bits >> 63 == 1;
        let quiet = bits & (1 << 51) != 0;
        return match (negative, quiet) {
            (false, true) => "nan".to_string(),
            (true, true) if bits == 0xFFF8_0000_0000_0000 => "-nan(ind)".to_string(),
            (true, true) => "-nan".to_string(),
            (false, false) => "nan(snan)".to_string(),
            (true, false) => "-nan(snan)".to_string(),
        };
    }
    if value.is_infinite() {
        return if value < 0.0 { "-inf" } else { "inf" }.to_string();
    }
    let nudged = if value.abs() < SMALL {
        0.0
    } else if value < 0.0 {
        value - SMALL
    } else {
        value + SMALL
    };
    format!("{nudged:.6}")
}

/// A minimal JSON reader and writer for the extension-data document: objects, arrays,
/// strings (with `\uXXXX` escapes and surrogate pairs), numbers, booleans and null. Objects
/// keep their members in document order.
pub(crate) mod json {
    use super::{Result, json_err};

    /// The JSON reader rejects values nested deeper than this; real extension documents are flat.
    pub(crate) const MAX_DEPTH: usize = 256;

    /// A parsed JSON value.
    #[derive(Debug, Clone, PartialEq)]
    pub enum Json {
        /// The null literal.
        Null,
        /// A boolean.
        Bool(bool),
        /// An integer without fraction or exponent that fits `i64` (written with `-`).
        Int(i64),
        /// An integer without fraction or exponent and without `-` that fits `u64`.
        UInt(u64),
        /// Any other number.
        Float(f64),
        /// A string.
        Str(String),
        /// An array.
        Arr(Vec<Json>),
        /// An object, members in document order.
        Obj(Vec<(String, Json)>),
    }

    impl Json {
        /// Object member lookup by key; a duplicated key yields its last value.
        pub fn get(&self, key: &str) -> Option<&Json> {
            match self {
                Json::Obj(members) => members.iter().rev().find(|(k, _)| k == key).map(|(_, v)| v),
                _ => None,
            }
        }

        /// Borrows as a string, if this is one.
        pub fn as_str(&self) -> Option<&str> {
            match self {
                Json::Str(s) => Some(s),
                _ => None,
            }
        }
    }

    /// Parses a whole JSON document.
    pub fn parse(text: &str) -> Result<Json> {
        let bytes = text.as_bytes();
        let mut p = Parser { bytes, pos: 0 };
        p.skip_ws();
        let value = p.value(1)?;
        p.skip_ws();
        if p.pos != bytes.len() {
            return Err(json_err("trailing characters after JSON value"));
        }
        Ok(value)
    }

    /// Appends `s` to `out` as a JSON string: `"` and `\\` escaped, `\\b \\t \\n \\f \\r` for
    /// those control characters, other control characters as lowercase `\\u00xx`, and every
    /// other character (non-ASCII included) as is.
    pub fn push_string(out: &mut String, s: &str) {
        out.push('"');
        for c in s.chars() {
            match c {
                '"' => out.push_str("\\\""),
                '\\' => out.push_str("\\\\"),
                '\n' => out.push_str("\\n"),
                '\r' => out.push_str("\\r"),
                '\t' => out.push_str("\\t"),
                '\u{8}' => out.push_str("\\b"),
                '\u{c}' => out.push_str("\\f"),
                c if (c as u32) < 0x20 => {
                    use std::fmt::Write as _;
                    let _ = write!(out, "\\u{:04x}", c as u32);
                }
                c => out.push(c),
            }
        }
        out.push('"');
    }

    struct Parser<'a> {
        bytes: &'a [u8],
        pos: usize,
    }

    impl<'a> Parser<'a> {
        fn skip_ws(&mut self) {
            while let Some(&c) = self.bytes.get(self.pos) {
                if matches!(c, b' ' | b'\t' | b'\n' | b'\r') {
                    self.pos += 1;
                } else {
                    break;
                }
            }
        }

        fn peek(&self) -> Option<u8> {
            self.bytes.get(self.pos).copied()
        }

        /// Parse one value; `depth` counts nesting from the root value.
        fn value(&mut self, depth: usize) -> Result<Json> {
            if depth > MAX_DEPTH {
                return Err(json_err("nesting deeper than the supported maximum"));
            }
            match self.peek() {
                Some(b'{') => self.object(depth),
                Some(b'[') => self.array(depth),
                Some(b'"') => Ok(Json::Str(self.string()?)),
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
                _ => Err(json_err("unexpected character where a JSON value belongs")),
            }
        }

        fn literal(&mut self, word: &str) -> Result<()> {
            if self.bytes[self.pos..].starts_with(word.as_bytes()) {
                self.pos += word.len();
                Ok(())
            } else {
                Err(json_err("invalid JSON literal"))
            }
        }

        fn object(&mut self, depth: usize) -> Result<Json> {
            self.pos += 1; // '{'
            let mut members = Vec::new();
            self.skip_ws();
            if self.peek() == Some(b'}') {
                self.pos += 1;
                return Ok(Json::Obj(members));
            }
            loop {
                self.skip_ws();
                if self.peek() != Some(b'"') {
                    return Err(json_err("object key must be a string"));
                }
                let key = self.string()?;
                self.skip_ws();
                if self.peek() != Some(b':') {
                    return Err(json_err("expected ':' between object key and value"));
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
                        return Ok(Json::Obj(members));
                    }
                    _ => return Err(json_err("expected ',' or '}' in object")),
                }
            }
        }

        fn array(&mut self, depth: usize) -> Result<Json> {
            self.pos += 1; // '['
            let mut items = Vec::new();
            self.skip_ws();
            if self.peek() == Some(b']') {
                self.pos += 1;
                return Ok(Json::Arr(items));
            }
            loop {
                self.skip_ws();
                items.push(self.value(depth + 1)?);
                self.skip_ws();
                match self.peek() {
                    Some(b',') => self.pos += 1,
                    Some(b']') => {
                        self.pos += 1;
                        return Ok(Json::Arr(items));
                    }
                    _ => return Err(json_err("expected ',' or ']' in array")),
                }
            }
        }

        /// A strict JSON number: `-?(0|[1-9][0-9]*)(\.[0-9]+)?([eE][+-]?[0-9]+)?`. An
        /// integer form becomes [`Json::UInt`] / [`Json::Int`] when it fits, else a float; a
        /// float that overflows to infinity is an error.
        fn number(&mut self) -> Result<Json> {
            let start = self.pos;
            let digits = |p: &mut Self| {
                let from = p.pos;
                while p.peek().is_some_and(|c| c.is_ascii_digit()) {
                    p.pos += 1;
                }
                p.pos - from
            };
            let negative = self.peek() == Some(b'-');
            if negative {
                self.pos += 1;
            }
            match self.peek() {
                Some(b'0') => self.pos += 1,
                Some(b'1'..=b'9') => {
                    digits(self);
                }
                _ => return Err(json_err("invalid JSON number")),
            }
            let mut integral = true;
            if self.peek() == Some(b'.') {
                self.pos += 1;
                if digits(self) == 0 {
                    return Err(json_err("invalid JSON number"));
                }
                integral = false;
            }
            if matches!(self.peek(), Some(b'e' | b'E')) {
                self.pos += 1;
                if matches!(self.peek(), Some(b'+' | b'-')) {
                    self.pos += 1;
                }
                if digits(self) == 0 {
                    return Err(json_err("invalid JSON number"));
                }
                integral = false;
            }
            let text = std::str::from_utf8(&self.bytes[start..self.pos])
                .map_err(|_| json_err("invalid JSON number"))?;
            if integral {
                if negative {
                    if let Ok(i) = text.parse::<i64>() {
                        return Ok(Json::Int(i));
                    }
                } else if let Ok(u) = text.parse::<u64>() {
                    return Ok(Json::UInt(u));
                }
            }
            let value = text
                .parse::<f64>()
                .map_err(|_| json_err("invalid JSON number"))?;
            if !value.is_finite() {
                return Err(json_err("JSON number is out of the double range"));
            }
            Ok(Json::Float(value))
        }

        fn string(&mut self) -> Result<String> {
            self.pos += 1; // opening quote
            let mut out = String::new();
            loop {
                let c = self
                    .peek()
                    .ok_or_else(|| json_err("unterminated JSON string"))?;
                self.pos += 1;
                match c {
                    b'"' => return Ok(out),
                    b'\\' => {
                        let e = self.peek().ok_or_else(|| json_err("unterminated escape"))?;
                        self.pos += 1;
                        match e {
                            b'"' => out.push('"'),
                            b'\\' => out.push('\\'),
                            b'/' => out.push('/'),
                            b'b' => out.push('\u{8}'),
                            b'f' => out.push('\u{c}'),
                            b'n' => out.push('\n'),
                            b'r' => out.push('\r'),
                            b't' => out.push('\t'),
                            b'u' => self.unicode_escape(&mut out)?,
                            _ => return Err(json_err("invalid escape in JSON string")),
                        }
                    }
                    c if c < 0x20 => {
                        return Err(json_err("control character inside a JSON string"));
                    }
                    // Raw UTF-8: copy the whole sequence (continuation bytes are >= 0x80).
                    _ => {
                        let start = self.pos - 1;
                        while let Some(&b) = self.bytes.get(self.pos) {
                            if b < 0x80 {
                                break;
                            }
                            self.pos += 1;
                        }
                        out.push_str(
                            std::str::from_utf8(&self.bytes[start..self.pos])
                                .map_err(|_| json_err("invalid UTF-8 in JSON string"))?,
                        );
                    }
                }
            }
        }

        /// A `\\uXXXX` escape; a high surrogate must be followed by a `\\u` low surrogate and
        /// a lone low surrogate is an error.
        fn unicode_escape(&mut self, out: &mut String) -> Result<()> {
            let hi = self.hex4()?;
            if (0xD800..0xDC00).contains(&hi) {
                if self.peek() != Some(b'\\') || self.bytes.get(self.pos + 1) != Some(&b'u') {
                    return Err(json_err("high surrogate without a low surrogate"));
                }
                self.pos += 2;
                let lo = self.hex4()?;
                if !(0xDC00..0xE000).contains(&lo) {
                    return Err(json_err("high surrogate without a low surrogate"));
                }
                let combined =
                    0x10000 + ((u32::from(hi) - 0xD800) << 10) + (u32::from(lo) - 0xDC00);
                out.push(char::from_u32(combined).expect("valid supplementary code point"));
                return Ok(());
            }
            if (0xDC00..0xE000).contains(&hi) {
                return Err(json_err("lone low surrogate"));
            }
            out.push(char::from_u32(u32::from(hi)).expect("BMP scalar value"));
            Ok(())
        }

        fn hex4(&mut self) -> Result<u16> {
            if self.pos + 4 > self.bytes.len() {
                return Err(json_err("truncated \\u escape"));
            }
            let mut v: u16 = 0;
            for &b in &self.bytes[self.pos..self.pos + 4] {
                let d = match b {
                    b'0'..=b'9' => b - b'0',
                    b'a'..=b'f' => b - b'a' + 10,
                    b'A'..=b'F' => b - b'A' + 10,
                    _ => return Err(json_err("invalid hex digit in \\u escape")),
                };
                v = v * 16 + u16::from(d);
            }
            self.pos += 4;
            Ok(v)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> PhysicalMaterialExtensionData {
        let mut data = PhysicalMaterialExtensionData::new("Steel");
        for ty in [0, 1, 2, 3, 4, 5, 6, 7] {
            data.set_material_property(
                ty,
                PhysicalMaterialExtensionData::from_internal(ty, ty as f64 + 1.0),
            );
        }
        data
    }

    #[test]
    fn json_round_trip_preserves_every_field() {
        let data = sample();
        let text = data.to_json();
        let back = PhysicalMaterialExtensionData::from_json(&text).unwrap();
        assert_eq!(back, data);
    }

    #[test]
    fn json_matches_the_reference_bytes() {
        let mut data = PhysicalMaterialExtensionData::new("Steel");
        for (ty, value, unit) in [
            (prop::POISSONS_RATIO, 0.3, ""),
            (prop::DENSITY, 7850.0, "kg/m^3"),
            (prop::LINEAR_EXPANSION, 1.2e-5, "/K"),
            (prop::YOUNGS_MODULUS, 1e15, "N/m^2"),
            (prop::SPECIFIC_HEAT, -0.0, "J/(kg K)"),
            (prop::THERMAL_CONDUCTIVITY, f64::NAN, "W/(m K)"),
        ] {
            data.set_material_property(
                ty,
                PhysicalMaterialProperty {
                    value,
                    unit: unit.into(),
                },
            );
        }
        assert_eq!(
            data.to_json(),
            "{\"m_name\":\"Steel\",\"m_physicalMaterialProperties2\":[\
             0,{\"physicalMaterialUnit\":\"kg/m^3\",\"physicalMaterialValue\":7850.0},\
             1,{\"physicalMaterialUnit\":\"\",\"physicalMaterialValue\":0.3},\
             2,{\"physicalMaterialUnit\":\"/K\",\"physicalMaterialValue\":1.2e-05},\
             3,{\"physicalMaterialUnit\":\"W/(m K)\",\"physicalMaterialValue\":null},\
             4,{\"physicalMaterialUnit\":\"J/(kg K)\",\"physicalMaterialValue\":-0.0},\
             7,{\"physicalMaterialUnit\":\"N/m^2\",\"physicalMaterialValue\":1e+15}]}"
        );
        // No properties: an empty list. Strings stop at the first NUL; only quote,
        // backslash and control characters are escaped.
        let odd = PhysicalMaterialExtensionData::new("A\"\\\u{1}\u{e9}\u{7f}\0hidden");
        assert_eq!(
            odd.to_json(),
            "{\"m_name\":\"A\\\"\\\\\\u0001\u{e9}\u{7f}\",\"m_physicalMaterialProperties2\":[]}"
        );
    }

    #[test]
    fn serialization_orders_keys_ascending() {
        let mut data = PhysicalMaterialExtensionData::new("Steel");
        // Insert out of order; the ordered map serializes 0, 1, 2, …, 7.
        for ty in [7, 3, 0, 5, 1] {
            data.set_material_property(
                ty,
                PhysicalMaterialProperty {
                    value: ty as f64,
                    unit: "u".into(),
                },
            );
        }
        let text = data.to_json();
        let positions: Vec<usize> = [0, 1, 3, 5, 7]
            .iter()
            .map(|&ty| text.find(&format!("{ty},{{")).unwrap())
            .collect();
        assert!(positions.windows(2).all(|w| w[0] < w[1]), "{text}");
    }

    #[test]
    fn set_material_property_keeps_the_first_value() {
        let mut data = PhysicalMaterialExtensionData::new("Steel");
        assert!(data.set_material_property(
            prop::DENSITY,
            PhysicalMaterialProperty {
                value: 1.0,
                unit: "kg/m^3".into()
            }
        ));
        // A second call for the same type is silently ignored.
        assert!(!data.set_material_property(
            prop::DENSITY,
            PhysicalMaterialProperty {
                value: 2.0,
                unit: "kg/m^3".into()
            }
        ));
        assert_eq!(
            data.material_property(prop::DENSITY),
            Some((1.0, "kg/m^3".to_string()))
        );
    }

    #[test]
    fn is_value_specified_follows_the_reference_rule() {
        let mut data = PhysicalMaterialExtensionData::new("Steel");
        // Unitless poisson's ratio: type 1 is specified regardless of the empty unit.
        data.set_material_property(
            prop::POISSONS_RATIO,
            PhysicalMaterialProperty {
                value: 0.31,
                unit: String::new(),
            },
        );
        assert!(data.is_value_specified(prop::POISSONS_RATIO));
        // Unitless type 2: not specified.
        data.set_material_property(
            prop::LINEAR_EXPANSION,
            PhysicalMaterialProperty {
                value: 1.0,
                unit: String::new(),
            },
        );
        assert!(!data.is_value_specified(prop::LINEAR_EXPANSION));
        // Types outside 0–7 (both signs) are specified when present.
        data.set_material_property(
            9,
            PhysicalMaterialProperty {
                value: 1.0,
                unit: String::new(),
            },
        );
        data.set_material_property(
            -1,
            PhysicalMaterialProperty {
                value: 1.0,
                unit: String::new(),
            },
        );
        assert!(data.is_value_specified(9));
        assert!(data.is_value_specified(-1));
        // Absent types are never specified.
        assert!(!data.is_value_specified(100));
    }

    fn with(name: &str, props: &[(i32, f64, &str)]) -> PhysicalMaterialExtensionData {
        let mut data = PhysicalMaterialExtensionData::new(name);
        for &(ty, value, unit) in props {
            data.set_material_property(
                ty,
                PhysicalMaterialProperty {
                    value,
                    unit: unit.to_string(),
                },
            );
        }
        data
    }

    #[test]
    fn change_key_matches_the_reference_byte_for_byte() {
        let steel = with(
            "Steel",
            &[
                (prop::DENSITY, 7850.0, "kg/m^3"),
                (prop::POISSONS_RATIO, 0.3, ""),
                (prop::SPECIFIC_HEAT, 475.0, "J/(kg K)"),
                (prop::ULTIMATE_TENSILE_STRENGTH, 420_000_000.0, "N/m^2"),
                (prop::THERMAL_CONDUCTIVITY, 50.0, "W/(m K)"),
                (prop::LINEAR_EXPANSION, 1.2e-5, "/K"),
                (prop::YIELD_STRENGTH, 250_000_000.0, "N/m^2"),
                (prop::YOUNGS_MODULUS, 2.1e11, "N/m^2"),
            ],
        );
        assert_eq!(
            steel.change_key(),
            "Steel7850.000000kg/m^30.300000475.000000J/(kg K)420000000.000000N/m^2\
             50.000000W/(m K)0.000012/K250000000.000000N/m^2210000000000.000000N/m^2"
        );
        // Density only: the seven other types are `#` placeholders, Poisson's included.
        let density = with("Steel", &[(prop::DENSITY, 7850.0, "kg/m^3")]);
        assert_eq!(density.change_key(), "Steel7850.000000kg/m^3#######");
        // No properties at all: eight placeholders.
        assert_eq!(with("X", &[]).change_key(), "X########");
        // A present property with an empty unit is a placeholder unless it is type 1.
        let unitless = with(
            "U",
            &[(prop::DENSITY, 1.0, ""), (prop::POISSONS_RATIO, 0.25, "")],
        );
        assert_eq!(unitless.change_key(), "U#0.250000######");
        // An empty name gives an empty key, whatever the properties.
        assert_eq!(with("", &[(prop::DENSITY, 1.0, "kg/m^3")]).change_key(), "");
        // Types outside the visit order never reach the key.
        let mut extra = density.clone();
        extra.set_material_property(
            999,
            PhysicalMaterialProperty {
                value: 5.0,
                unit: "x".into(),
            },
        );
        assert_eq!(extra.change_key(), density.change_key());
    }

    #[test]
    fn change_key_visits_types_in_the_settled_order() {
        // Distinct values per type: type t gets 100·(t+1), so the visit order is readable.
        let props: Vec<(i32, f64, &str)> = (0..8)
            .map(|ty| (ty, 100.0 * f64::from(ty + 1), "u"))
            .collect();
        assert_eq!(
            with("M", &props).change_key(),
            "M100.000000u200.000000u500.000000u600.000000u400.000000u300.000000u\
             700.000000u800.000000u"
        );
    }

    #[test]
    fn change_key_number_spelling() {
        let cases: [(f64, &str); 12] = [
            (7850.0, "7850.000000"),
            (0.3, "0.300000"),
            (2.1e11, "210000000000.000000"),
            (1.2e-5, "0.000012"),
            (-3.5, "-3.500000"),
            (0.0, "0.000000"),
            (-0.0, "0.000000"),
            (1e-14, "0.000000"),
            (-1e-14, "0.000000"),
            (-1e-9, "-0.000000"),
            (5e-7, "0.000001"),
            // Exactly 1e-13 is not below the threshold: it is nudged to 2e-13.
            (1e-13, "0.000000"),
        ];
        for (value, text) in cases {
            assert_eq!(change_key_number(value), text, "{value:e}");
        }
        // The nudge moves away from zero before rounding: 4.99999999999e-7 rounds down on
        // its own, but nudged by 1e-13 it crosses the half and rounds up.
        assert_eq!(change_key_number(4.999_999_999_99e-7), "0.000001");
        assert_eq!(change_key_number(-4.999_999_999_99e-7), "-0.000001");
        assert_eq!(change_key_number(f64::INFINITY), "inf");
        assert_eq!(change_key_number(f64::NEG_INFINITY), "-inf");
        assert_eq!(
            change_key_number(f64::from_bits(0x7FF8_0000_0000_0000)),
            "nan"
        );
        assert_eq!(
            change_key_number(f64::from_bits(0xFFF8_0000_0000_0000)),
            "-nan(ind)"
        );
        assert_eq!(
            change_key_number(f64::from_bits(0xFFF8_0000_0000_0001)),
            "-nan"
        );
        assert_eq!(
            change_key_number(f64::from_bits(0x7FF0_0000_0000_0001)),
            "nan(snan)"
        );
        assert_eq!(
            change_key_number(f64::from_bits(0xFFF0_0000_0000_0001)),
            "-nan(snan)"
        );
    }

    #[test]
    fn from_internal_matches_the_conversion_table() {
        // Section 8.5 fixture values (internal units) through the section 7.3 table.
        let density = PhysicalMaterialExtensionData::from_internal(prop::DENSITY, 0.007866);
        assert_eq!(density.value, 7866.0); // 0.007866 kg/cm³ → kg/m³
        assert_eq!(density.unit, "kg/m^3");

        let youngs =
            PhysicalMaterialExtensionData::from_internal(prop::YOUNGS_MODULUS, 970000000.0);
        assert_eq!(youngs.unit, "N/m^2");
        let heat = PhysicalMaterialExtensionData::from_internal(prop::SPECIFIC_HEAT, 3800000.0);
        assert_eq!(heat.unit, "J/(kg K)");
        let conductivity =
            PhysicalMaterialExtensionData::from_internal(prop::THERMAL_CONDUCTIVITY, 11500.0);
        assert_eq!(conductivity.unit, "W/(m K)");
        let expansion =
            PhysicalMaterialExtensionData::from_internal(prop::LINEAR_EXPANSION, 0.0000205);
        assert_eq!(expansion.unit, "/K");
        let poisson = PhysicalMaterialExtensionData::from_internal(prop::POISSONS_RATIO, 0.31);
        assert_eq!(poisson.value, 0.31);
        assert!(poisson.unit.is_empty());

        // The two-multiplication form is normative: on 5/7 it differs by one ulp from the
        // folded `x * 100.0`, and the implementation must produce the sequential result.
        let x = 5.0f64 / 7.0;
        let modulus = PhysicalMaterialExtensionData::from_internal(prop::YOUNGS_MODULUS, x);
        assert_eq!(modulus.value, x * 0.1 * 1000.0);
        assert_ne!(modulus.value, x * 100.0);
    }

    #[test]
    fn parses_the_flat_list_and_escapes() {
        let text = r#"{"m_name":"Steel \"A\"\nB","m_physicalMaterialProperties2":[0,{"physicalMaterialValue":7866,"physicalMaterialUnit":"kg/m^3"},1,{"physicalMaterialValue":0.31,"physicalMaterialUnit":"","extra":true}],"other":1}"#;
        let data = PhysicalMaterialExtensionData::from_json(text).unwrap();
        assert_eq!(data.name, "Steel \"A\"\nB");
        assert_eq!(data.properties.len(), 2);
        assert_eq!(data.properties[&0].value, 7866.0);
        assert_eq!(data.properties[&1].unit, "");
        // Unicode escapes with a surrogate pair; whitespace between tokens.
        let text = r#" { "m_name" : "\ud83d\ude00" , "m_physicalMaterialProperties2" : [ ] } "#;
        let data = PhysicalMaterialExtensionData::from_json(text).unwrap();
        assert_eq!(data.name, "\u{1f600}");
    }

    fn props(list: &str) -> Result<PhysicalMaterialExtensionData> {
        PhysicalMaterialExtensionData::from_json(&format!(
            r#"{{"m_name":"S","m_physicalMaterialProperties2":{list}}}"#
        ))
    }

    const P: &str = r#"{"physicalMaterialValue":1,"physicalMaterialUnit":"u"}"#;

    #[test]
    fn property_list_shapes() {
        // Missing, null, empty array and empty object: no properties.
        for text in [
            r#"{"m_name":"S"}"#,
            r#"{"m_name":"S","m_physicalMaterialProperties2":null}"#,
            r#"{"m_name":"S","m_physicalMaterialProperties2":[]}"#,
            r#"{"m_name":"S","m_physicalMaterialProperties2":{}}"#,
        ] {
            let data = PhysicalMaterialExtensionData::from_json(text).unwrap();
            assert!(data.properties.is_empty(), "{text}");
        }
        // A non-empty object, a scalar, an odd-length list and the nested pair form fail.
        assert!(props(r#"{"a":1}"#).is_err());
        assert!(props("3").is_err());
        assert!(props(r#""x""#).is_err());
        assert!(props(&format!("[0,{P},1]")).is_err());
        assert!(props(&format!("[[0,{P}]]")).is_err());
        assert!(props(&format!("[[0,{P}],[1,{P}]]")).is_err());
    }

    #[test]
    fn property_type_conversions() {
        let ty = |t: &str| {
            *props(&format!("[{t},{P}]"))
                .unwrap()
                .properties
                .keys()
                .next()
                .unwrap()
        };
        assert_eq!(ty("true"), 1);
        assert_eq!(ty("false"), 0);
        assert_eq!(ty("-5"), -5);
        // Integers keep their low 32 bits.
        assert_eq!(ty("4294967297"), 1);
        assert_eq!(ty("2147483648"), i32::MIN);
        assert_eq!(ty("-2147483649"), i32::MAX);
        // Floats truncate toward zero; out of range they read as i32::MIN.
        assert_eq!(ty("1.9"), 1);
        assert_eq!(ty("-1.9"), -1);
        assert_eq!(ty("3e9"), i32::MIN);
        assert_eq!(ty("-3e9"), i32::MIN);
        for bad in ["null", r#""1""#, "[1]", "{}"] {
            assert!(props(&format!("[{bad},{P}]")).is_err(), "{bad}");
        }
    }

    #[test]
    fn property_body_rules() {
        // Values: integers and floats; anything else fails.
        let v = |b: &str| props(&format!("[0,{b}]"));
        assert_eq!(
            v(r#"{"physicalMaterialValue":18446744073709551615,"physicalMaterialUnit":""}"#)
                .unwrap()
                .properties[&0]
                .value,
            18446744073709551615u64 as f64
        );
        for bad in [
            r#"{"physicalMaterialUnit":""}"#,
            r#"{"physicalMaterialValue":null,"physicalMaterialUnit":""}"#,
            r#"{"physicalMaterialValue":true,"physicalMaterialUnit":""}"#,
            r#"{"physicalMaterialValue":"1","physicalMaterialUnit":""}"#,
            r#"{"physicalMaterialValue":1}"#,
            r#"{"physicalMaterialValue":1,"physicalMaterialUnit":null}"#,
            r#"{"physicalMaterialValue":1,"physicalMaterialUnit":2}"#,
            "null",
            "[]",
            "1",
        ] {
            assert!(v(bad).is_err(), "{bad}");
        }
        // The unit is cut at the first NUL; a duplicated key keeps its last value; a
        // later entry for the same type replaces the earlier one.
        let data = props(
            r#"[0,{"physicalMaterialValue":1,"physicalMaterialValue":2,"physicalMaterialUnit":"a\u0000b"},0,{"physicalMaterialValue":3,"physicalMaterialUnit":"z"},1,{"physicalMaterialValue":4,"physicalMaterialUnit":"a\u0000b"}]"#,
        )
        .unwrap();
        assert_eq!(data.material_property(0), Some((3.0, "z".to_string())));
        assert_eq!(data.material_property(1), Some((4.0, "a".to_string())));
        let data = props(
            r#"[0,{"physicalMaterialValue":1,"physicalMaterialValue":2,"physicalMaterialUnit":""}]"#,
        )
        .unwrap();
        assert_eq!(data.material_property(0), Some((2.0, String::new())));
    }

    #[test]
    fn strict_json_and_name_rules() {
        for bad in [
            r#"{"m_physicalMaterialProperties2":[]}"#,
            r#"{"m_name":null}"#,
            r#"{"m_name":1}"#,
            r#"[]"#,
            r#"{"m_name":"S"} x"#,
            r#"{"m_name":"S",}"#,
            r#"{"m_name":"S","m_physicalMaterialProperties2":[0,{"physicalMaterialValue":01,"physicalMaterialUnit":""}]}"#,
            r#"{"m_name":"S","m_physicalMaterialProperties2":[0,{"physicalMaterialValue":1.,"physicalMaterialUnit":""}]}"#,
            r#"{"m_name":"S","m_physicalMaterialProperties2":[0,{"physicalMaterialValue":1e400,"physicalMaterialUnit":""}]}"#,
            "{\"m_name\":\"a\tb\"}",
            r#"{"m_name":"\udc00"}"#,
            r#"{"m_name":"\ud800x"}"#,
            r#"{"m_name":"S" /* c */}"#,
        ] {
            assert!(
                PhysicalMaterialExtensionData::from_json(bad).is_err(),
                "{bad}"
            );
        }
        // A duplicated m_name keeps the last value.
        let data =
            PhysicalMaterialExtensionData::from_json(r#"{"m_name":"a","m_name":"b"}"#).unwrap();
        assert_eq!(data.name, "b");
    }

    #[test]
    fn json_rejects_nesting_past_the_depth_bound() {
        // k nested arrays put the innermost value at depth k; the bound is MAX_DEPTH.
        let at_bound = format!(
            "{}{}",
            "[".repeat(json::MAX_DEPTH),
            "]".repeat(json::MAX_DEPTH)
        );
        json::parse(&at_bound).expect("parse at the bound");

        let over_bound = format!(
            "{}{}",
            "[".repeat(json::MAX_DEPTH + 1),
            "]".repeat(json::MAX_DEPTH + 1)
        );
        assert!(json::parse(&over_bound).is_err());
        // Objects nest the same way.
        let obj_over = format!(
            "{}{}",
            "{\"a\":".repeat(json::MAX_DEPTH + 1),
            "}".repeat(json::MAX_DEPTH + 1)
        );
        assert!(json::parse(&obj_over).is_err());
    }

    #[test]
    fn content_type_id_is_the_settled_guid() {
        assert_eq!(CONTENT_TYPE_ID, "66A95D96-E267-4B3C-940D-EFC0B536759F");
    }

    #[test]
    fn structural_getter_factors_match_the_table() {
        assert_eq!(structural_factor(prop::DENSITY), Some(1e-6));
        assert_eq!(structural_factor(prop::LINEAR_EXPANSION), Some(1e-6));
        assert_eq!(structural_factor(prop::POISSONS_RATIO), Some(1.0));
        assert_eq!(structural_factor(prop::SPECIFIC_HEAT), Some(1e7));
        assert_eq!(structural_factor(prop::THERMAL_CONDUCTIVITY), Some(100.0));
        assert_eq!(
            structural_factor(prop::ULTIMATE_TENSILE_STRENGTH),
            Some(10.0)
        );
        assert_eq!(structural_factor(prop::YIELD_STRENGTH), Some(10.0));
        assert_eq!(structural_factor(prop::YOUNGS_MODULUS), Some(10.0));
        assert_eq!(structural_factor(9), None);
        assert_eq!(structural_factor(-1), None);
    }
}
