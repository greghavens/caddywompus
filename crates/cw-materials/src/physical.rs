//! Physical-material extension data (spec section 7.3): the ATF record that carries a
//! body's physical material through STEP translation
//! (`ATF::MaterialExtensionData::PhysicalMaterialExtensionData2`).
//!
//! The record holds a material name and a map from `MaterialPropertyTypeEnum` (int) to
//! `PhysicalMaterialProperty { double value; UTF16 unit; }`. Its content type id is
//! `66A95D96-E267-4B3C-940D-EFC0B536759F`. Serialization is the default serialization of
//! an ordered map by nlohmann json 3.9.1: an array of `[key, {value, unit}]` pairs in
//! ascending key order:
//!
//! ```text
//! { "m_name": "<material name>",
//!   "m_physicalMaterialProperties2": [ [<type int>, { "physicalMaterialValue": <number>,
//!                                                      "physicalMaterialUnit": "<unit>" }], … ] }
//! ```
//!
//! Numbers use Rust's positional shortest round-trip decimal form (`0.0000001`), while
//! nlohmann switches to scientific notation for extreme magnitudes (`1e-07`), so byte-exact
//! ATF text can differ for very small or very large values while payloads round-trip
//! identically.
//!
//! The unit-conversion table ([`from_internal`]) is the producer's conversion from Fusion
//! internal units (section 7.3, `Na::fillPhysicalMaterialExtensionData`). The multiplications
//! are performed in double precision in the order written (`x * 0.1 * 1000.0`, not
//! `x * 100`), which matters for bit-exact output: for `x = 5.0 / 7.0` the two forms differ
//! by one ulp. The section 7.2 getter-factor layer (the `NsTypes10` structural-aspect getters
//! that scale a stored number before it reaches the producer) is modelled by [`structural_factor`]
//! and [`structural`]; it feeds the conversions above but is not part of the record itself.

use std::collections::BTreeMap;

use crate::error::{MaterialsError, Result};

/// Content type id of the physical-material extension data (`SetTypeId`).
pub const CONTENT_TYPE_ID: &str = "66A95D96-E267-4B3C-940D-EFC0B536759F";

/// `MaterialPropertyTypeEnum` values, as set by the producer (section 7.3).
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
    /// (settled from the producer's call sequence): 0, 1, 4, 5, 3, 2, 6, 7.
    pub const CHANGE_KEY_ORDER: [i32; 8] = [0, 1, 4, 5, 3, 2, 6, 7];
}

/// Section 7.2: the property names the `NsTypes10` structural getters read (after the
/// `structural_` prefix) and the factor each getter multiplies the stored number by
/// before the value reaches the section 7.3 export conversions. Density starts with a
/// zero result if either the instance or its structural connection is absent; the native
/// cache uses −1 as the uninitialized sentinel.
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
    /// Material name (the physical material's UI name; UTF-16 in the native record).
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
    /// emplace: a second call for the same type is silently ignored, the first value wins).
    /// Returns whether the insert happened. There is no remove.
    pub fn set_material_property(&mut self, ty: i32, property: PhysicalMaterialProperty) -> bool {
        use std::collections::btree_map::Entry;
        match self.properties.entry(ty) {
            // An occupied entry keeps the first value: the native emplace ignores the call.
            Entry::Occupied(_) => false,
            Entry::Vacant(vacant) => {
                vacant.insert(property);
                true
            }
        }
    }

    /// The property the map holds for `ty`, copied out; `None` when the type is absent
    /// (the caller's output slot is left unchanged in that case, matching the native
    /// `MaterialProperty(type, out)` accessor).
    pub fn material_property(&self, ty: i32) -> Option<(f64, String)> {
        self.properties.get(&ty).map(|p| (p.value, p.unit.clone()))
    }

    /// The native `IsValueSpecifiedEnum` result for `ty`: 1 when the map holds the type and
    /// its unit string is non-empty, or the type is outside 0–7 (test `(type & ~7) != 0`),
    /// or the type is 1; otherwise 0.
    pub fn is_value_specified(&self, ty: i32) -> bool {
        match self.properties.get(&ty) {
            Some(p) => !p.unit.is_empty() || (ty & !7) != 0 || ty == prop::POISSONS_RATIO,
            None => false,
        }
    }

    /// The change key used to detect modification between translations: when the name is
    /// non-empty, the name, then for the types in [`prop::CHANGE_KEY_ORDER`] the value (and
    /// unit) of each specified property. `None` when the name is empty.
    ///
    /// The order of the appended parts is settled; every part is framed with its byte
    /// length (`<len>:<bytes>`) so adjacent parts cannot merge: a material named `A1` with
    /// a unitless Poisson's ratio of `2` no longer produces the same key as one named `A`
    /// with a ratio of `12` (both spelled `A12` unframed). The framing and the number
    /// spelling are local conventions; the native key is now recorded (UNCERTAIN.md
    /// U-AL-3): bare concatenation with no separator, a `#` marker for each unspecified
    /// property, and printf-style number spelling (`SafeString::sprintf_sf`), not the
    /// nlohmann shortest form. This port's framing, Rust `f64` Display spelling and
    /// omission of unspecified properties are the local choices for an internal
    /// fingerprint.
    pub fn change_key(&self) -> Option<String> {
        if self.name.is_empty() {
            return None;
        }
        let mut key = String::new();
        push_framed(&mut key, &self.name);
        for &ty in &prop::CHANGE_KEY_ORDER {
            if let Some(p) = self.properties.get(&ty)
                && self.is_value_specified(ty)
            {
                push_framed(&mut key, &p.value.to_string());
                push_framed(&mut key, &p.unit);
            }
        }
        Some(key)
    }

    /// Converts a Fusion internal value of property `ty` to its ATF value and unit, with the
    /// producer's exact double-precision multiplication order (section 7.3 table).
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

    /// The nlohmann-shape JSON document for the record (ascending key order).
    ///
    /// Rejects non-finite property values (NaN, ±∞) — including values that overflowed
    /// during a unit conversion — because their Rust spelling (`NaN`, `inf`) is not valid
    /// JSON and the native serialization fails on them.
    pub fn to_json(&self) -> Result<String> {
        for (ty, p) in &self.properties {
            if !p.value.is_finite() {
                return Err(json_err(&format!(
                    "property {ty} has a non-finite value, cannot serialize"
                )));
            }
        }
        let mut out = String::from("{\"m_name\":");
        json::push_string(&mut out, &self.name);
        out.push_str(",\"m_physicalMaterialProperties2\":[");
        for (i, (ty, p)) in self.properties.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&format!("[{ty},{{\"physicalMaterialValue\":"));
            out.push_str(&p.value.to_string());
            out.push_str(",\"physicalMaterialUnit\":");
            json::push_string(&mut out, &p.unit);
            out.push_str("}]");
        }
        out.push_str("]}");
        Ok(out)
    }

    /// Parses the JSON document form (the inverse of [`Self::to_json`], tolerant of
    /// whitespace and of object-member order).
    pub fn from_json(text: &str) -> Result<Self> {
        let root = json::parse(text)?;
        if root.as_object().is_none() {
            return Err(json_err("root is not a JSON object"));
        }
        let name = root
            .get("m_name")
            .and_then(json::Json::as_str)
            .ok_or_else(|| json_err("missing or non-string m_name"))?
            .to_string();
        let list = root
            .get("m_physicalMaterialProperties2")
            .and_then(json::Json::as_array)
            .ok_or_else(|| json_err("missing or non-array m_physicalMaterialProperties2"))?;
        let mut properties = BTreeMap::new();
        for pair in list {
            let pair = pair
                .as_array()
                .ok_or_else(|| json_err("property entry is not a [key, value] pair"))?;
            if pair.len() != 2 {
                return Err(json_err("property entry does not have two elements"));
            }
            let key = pair[0]
                .as_f64()
                .ok_or_else(|| json_err("property key is not a number"))?;
            // The key must be an exact in-range integer: a fractional key truncated through
            // `as i32` and an out-of-range key saturated through it would both assign the
            // value to a different property.
            if !key.is_finite()
                || key.fract() != 0.0
                || key < i32::MIN as f64
                || key > i32::MAX as f64
            {
                return Err(json_err(
                    "property key is not an exact in-range i32 integer",
                ));
            }
            let ty = key as i32;
            let body = &pair[1];
            if body.as_object().is_none() {
                return Err(json_err("property value is not an object"));
            }
            let value = body
                .get("physicalMaterialValue")
                .and_then(json::Json::as_f64)
                .ok_or_else(|| json_err("missing physicalMaterialValue"))?;
            // A number too large for f64 parses to infinity; reject it rather than carry a
            // value the serializer would have to reject anyway.
            if !value.is_finite() {
                return Err(json_err("physicalMaterialValue is not finite"));
            }
            let unit = body
                .get("physicalMaterialUnit")
                .and_then(json::Json::as_str)
                .ok_or_else(|| json_err("missing physicalMaterialUnit"))?
                .to_string();
            properties.insert(ty, PhysicalMaterialProperty { value, unit });
        }
        Ok(Self { name, properties })
    }
}

fn json_err(message: &str) -> MaterialsError {
    MaterialsError::Json(message.to_string())
}

/// Appends `part` to `key` framed with its byte length: `<len>:<part>`. The length makes
/// the decomposition unambiguous, so two records differ whenever any part differs.
fn push_framed(key: &mut String, part: &str) {
    key.push_str(&part.len().to_string());
    key.push(':');
    key.push_str(part);
}

/// A minimal JSON reader and writer for the ATF extension-data document: objects, arrays,
/// strings (with `\uXXXX` escapes and surrogate pairs), numbers, booleans and null. Objects
/// keep their members in document order.
mod json {
    use super::{Result, json_err};

    /// The JSON reader rejects values nested deeper than this; real ATF documents are flat.
    pub(crate) const MAX_DEPTH: usize = 256;

    /// A parsed JSON value.
    #[derive(Debug, Clone, PartialEq)]
    pub enum Json {
        /// The null literal.
        Null,
        /// A boolean.
        Bool(bool),
        /// A number.
        Num(f64),
        /// A string.
        Str(String),
        /// An array.
        Arr(Vec<Json>),
        /// An object, members in document order.
        Obj(Vec<(String, Json)>),
    }

    impl Json {
        /// Object member lookup by key.
        pub fn get(&self, key: &str) -> Option<&Json> {
            match self {
                Json::Obj(members) => members.iter().find(|(k, _)| k == key).map(|(_, v)| v),
                _ => None,
            }
        }

        /// Borrows as an object, if this is one.
        pub fn as_object(&self) -> Option<&Vec<(String, Json)>> {
            match self {
                Json::Obj(members) => Some(members),
                _ => None,
            }
        }

        /// Borrows as an array, if this is one.
        pub fn as_array(&self) -> Option<&Vec<Json>> {
            match self {
                Json::Arr(items) => Some(items),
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

        /// Borrows as a number, if this is one.
        pub fn as_f64(&self) -> Option<f64> {
            match self {
                Json::Num(n) => Some(*n),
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

    /// Appends `s` to `out` as a JSON string with the escapes nlohmann emits.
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

        fn number(&mut self) -> Result<Json> {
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
                .map_err(|_| json_err("invalid JSON number"))?;
            text.parse::<f64>()
                .map(Json::Num)
                .map_err(|_| json_err("invalid JSON number"))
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

        fn unicode_escape(&mut self, out: &mut String) -> Result<()> {
            let hi = self.hex4()?;
            if (0xD800..0xDC00).contains(&hi)
                && self.peek() == Some(b'\\')
                && self.bytes.get(self.pos + 1) == Some(&b'u')
            {
                self.pos += 2;
                let lo = self.hex4()?;
                if (0xDC00..0xE000).contains(&lo) {
                    let combined = 0x10000 + ((hi as u32 - 0xD800) << 10) + (lo as u32 - 0xDC00);
                    out.push(char::from_u32(combined).unwrap_or('\u{fffd}'));
                    return Ok(());
                }
                out.push('\u{fffd}');
                out.push(char::from_u32(lo as u32).unwrap_or('\u{fffd}'));
                return Ok(());
            }
            if (0xDC00..0xE000).contains(&hi) {
                out.push('\u{fffd}');
            } else {
                out.push(char::from_u32(hi as u32).unwrap_or('\u{fffd}'));
            }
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
        let text = data.to_json().unwrap();
        let back = PhysicalMaterialExtensionData::from_json(&text).unwrap();
        assert_eq!(back, data);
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
        let text = data.to_json().unwrap();
        let positions: Vec<usize> = [0, 1, 3, 5, 7]
            .iter()
            .map(|&ty| text.find(&format!("[{ty},")).unwrap())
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
    fn is_value_specified_follows_the_native_rule() {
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

    #[test]
    fn change_key_visits_types_in_the_settled_order() {
        let mut data = PhysicalMaterialExtensionData::new("Steel");
        // Distinct values per type: type t gets 100·(t+1).
        for ty in 0..8 {
            data.set_material_property(
                ty,
                PhysicalMaterialProperty {
                    value: 100.0 * (ty + 1) as f64,
                    unit: "N/m^2".into(),
                },
            );
        }
        let key = data.change_key().unwrap();
        // The name is the first framed part: "5:Steel".
        assert!(key.starts_with("5:Steel"), "{key}");
        // Order 0, 1, 4, 5, 3, 2, 6, 7 → values 100, 200, 500, 600, 400, 300, 700, 800.
        let expected = ["100", "200", "500", "600", "400", "300", "700", "800"];
        let mut last = 0;
        for value in expected {
            let at = key[last..].find(value).unwrap() + last;
            assert!(at >= last, "value {value} out of order in {key}");
            last = at + value.len();
        }
        // An empty name yields no key.
        let mut unnamed = data.clone();
        unnamed.name.clear();
        assert!(unnamed.change_key().is_none());
    }

    #[test]
    fn change_key_framing_separates_adjacent_parts() {
        // Unframed, a material named `A1` with unitless Poisson's ratio `2` and one named
        // `A` with ratio `12` both spell `A12`; the framed keys must differ.
        let mut one = PhysicalMaterialExtensionData::new("A1");
        one.set_material_property(
            prop::POISSONS_RATIO,
            PhysicalMaterialProperty {
                value: 2.0,
                unit: String::new(),
            },
        );
        let mut two = PhysicalMaterialExtensionData::new("A");
        two.set_material_property(
            prop::POISSONS_RATIO,
            PhysicalMaterialProperty {
                value: 12.0,
                unit: String::new(),
            },
        );
        let k1 = one.change_key().unwrap();
        let k2 = two.change_key().unwrap();
        assert_ne!(k1, k2, "{k1} vs {k2}");
        // Each record differs from a record whose only property changed.
        let mut changed = one.clone();
        changed.set_material_property(
            999,
            PhysicalMaterialProperty {
                value: 5.0,
                unit: String::new(),
            },
        );
        // Type 999 is not in the visit order, so the key is unchanged — a change outside
        // the order never reaches the key.
        assert_eq!(changed.change_key().unwrap(), k1);
    }

    #[test]
    fn from_internal_matches_the_producer_conversions() {
        // Section 8.5 fixture values (Fusion internal units) through the section 7.3 table.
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
    fn parses_the_spec_shape_and_escapes() {
        let text = r#"{"m_name":"Steel \"A\"\nB","m_physicalMaterialProperties2":[[0,{"physicalMaterialValue":7866,"physicalMaterialUnit":"kg/m^3"}],[1,{"physicalMaterialValue":0.31,"physicalMaterialUnit":""}]]}"#;
        let data = PhysicalMaterialExtensionData::from_json(text).unwrap();
        assert_eq!(data.name, "Steel \"A\"\nB");
        assert_eq!(data.properties.len(), 2);
        assert_eq!(data.properties[&0].value, 7866.0);
        assert_eq!(data.properties[&1].unit, "");
        // Unicode escapes with a surrogate pair.
        let text = r#"{"m_name":"\ud83d\ude00","m_physicalMaterialProperties2":[]}"#;
        let data = PhysicalMaterialExtensionData::from_json(text).unwrap();
        assert_eq!(data.name, "\u{1f600}");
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
    fn serialization_rejects_non_finite_values() {
        let mut data = PhysicalMaterialExtensionData::new("Steel");
        data.set_material_property(
            prop::DENSITY,
            PhysicalMaterialProperty {
                value: f64::NAN,
                unit: "kg/m^3".into(),
            },
        );
        assert!(data.to_json().is_err(), "NaN is not valid JSON");
        data.set_material_property(
            prop::YOUNGS_MODULUS,
            PhysicalMaterialProperty {
                value: f64::INFINITY,
                unit: "N/m^2".into(),
            },
        );
        assert!(data.to_json().is_err(), "infinity is not valid JSON");
    }

    #[test]
    fn import_rejects_lossy_keys_and_non_finite_values() {
        // A fractional key truncated through `as i32` would assign the value to a
        // different property (1.5 → 1).
        let text = r#"{"m_name":"S","m_physicalMaterialProperties2":[[1.5,{"physicalMaterialValue":1,"physicalMaterialUnit":""}]]}"#;
        assert!(PhysicalMaterialExtensionData::from_json(text).is_err());
        // Out-of-range keys saturated through `as i32` would collide with the boundary.
        let text = r#"{"m_name":"S","m_physicalMaterialProperties2":[[2147483648,{"physicalMaterialValue":1,"physicalMaterialUnit":""}]]}"#;
        assert!(PhysicalMaterialExtensionData::from_json(text).is_err());
        let text = r#"{"m_name":"S","m_physicalMaterialProperties2":[[-2147483649,{"physicalMaterialValue":1,"physicalMaterialUnit":""}]]}"#;
        assert!(PhysicalMaterialExtensionData::from_json(text).is_err());
        // A value too large for f64 parses to infinity; reject it on import.
        let text = r#"{"m_name":"S","m_physicalMaterialProperties2":[[0,{"physicalMaterialValue":1e400,"physicalMaterialUnit":""}]]}"#;
        assert!(PhysicalMaterialExtensionData::from_json(text).is_err());
        // Boundary keys are exact in-range integers and survive.
        let text = r#"{"m_name":"S","m_physicalMaterialProperties2":[[2147483647,{"physicalMaterialValue":1,"physicalMaterialUnit":""}],[-2147483648,{"physicalMaterialValue":1,"physicalMaterialUnit":""}]]}"#;
        let data = PhysicalMaterialExtensionData::from_json(text).unwrap();
        assert_eq!(data.material_property(i32::MAX), Some((1.0, String::new())));
        assert_eq!(data.material_property(i32::MIN), Some((1.0, String::new())));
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
