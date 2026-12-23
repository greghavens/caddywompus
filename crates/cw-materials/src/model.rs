//! Asset data model (spec section 2): assets, schemas, properties, connections, libraries.
//!
//! Textual values are kept byte for byte on round trip: `0.` and `0.0` are both stored.

use std::collections::BTreeMap;

use crate::schema;

/// Value type of a property, from the `type` token of the property element (section 2.1).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ValueType {
    /// `boolean`: `true` / `false`.
    Boolean,
    /// `integer`: decimal, may be negative.
    Integer,
    /// `float`: decimal text (library.spdc).
    Float,
    /// `double`: decimal text (prism_library.spdc).
    Double,
    /// `vec4f`: four space-separated decimals, RGBA.
    Vec4f,
    /// `double3`: three space-separated decimals, RGB.
    Double3,
    /// `string`.
    String,
    /// `stringN` (string2 … string12): N items separated by `;`.
    StringN(u8),
    /// `link`: `#<asset name>` or `<LibraryName>#<asset name>`.
    Link,
    /// `binary`: `#<path>` naming an entry of the binaries segment.
    Binary,
    /// `integer2`: two space-separated integers (metadata only).
    Integer2,
    /// A token this build has not observed; kept verbatim.
    Other(String),
}

impl ValueType {
    /// Parse the `type` token of a property element.
    #[must_use]
    pub fn from_token(token: &str) -> Self {
        match token {
            "boolean" => Self::Boolean,
            "integer" => Self::Integer,
            "float" => Self::Float,
            "double" => Self::Double,
            "vec4f" => Self::Vec4f,
            "double3" => Self::Double3,
            "string" => Self::String,
            "link" => Self::Link,
            "binary" => Self::Binary,
            "integer2" => Self::Integer2,
            other => {
                if let Some(rest) = other.strip_prefix("string")
                    && let Ok(n) = rest.parse::<u8>()
                {
                    return Self::StringN(n);
                }
                Self::Other(other.to_string())
            }
        }
    }

    /// The stored token.
    #[must_use]
    pub fn token(&self) -> String {
        match self {
            Self::Boolean => "boolean".into(),
            Self::Integer => "integer".into(),
            Self::Float => "float".into(),
            Self::Double => "double".into(),
            Self::Vec4f => "vec4f".into(),
            Self::Double3 => "double3".into(),
            Self::String => "string".into(),
            Self::StringN(n) => format!("string{n}"),
            Self::Link => "link".into(),
            Self::Binary => "binary".into(),
            Self::Integer2 => "integer2".into(),
            Self::Other(t) => t.clone(),
        }
    }
}

/// Unit tokens observed on distance-valued properties (section 2.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unit {
    /// `inch`.
    Inch,
    /// `centimeter` (the design's internal length unit).
    Centimeter,
    /// `millimeter`.
    Millimeter,
    /// `ft`.
    Ft,
}

impl Unit {
    /// Parse a unit token; `None` for tokens this build has not observed.
    #[must_use]
    pub fn from_token(token: &str) -> Option<Self> {
        match token {
            "inch" => Some(Self::Inch),
            "centimeter" => Some(Self::Centimeter),
            "millimeter" => Some(Self::Millimeter),
            "ft" => Some(Self::Ft),
            _ => None,
        }
    }

    /// The stored token.
    #[must_use]
    pub const fn token(self) -> &'static str {
        match self {
            Self::Inch => "inch",
            Self::Centimeter => "centimeter",
            Self::Millimeter => "millimeter",
            Self::Ft => "ft",
        }
    }

    /// Multiply a stored value by this unit's factor to get centimetres (section 2.2: a library
    /// value of `12.` with unit `inch` is 30.48 cm).
    #[must_use]
    pub fn to_centimeters(self, value: f64) -> f64 {
        match self {
            Self::Inch => value * 2.54,
            Self::Centimeter => value,
            Self::Millimeter => value * 0.1,
            Self::Ft => value * 30.48,
        }
    }
}

/// One property of an asset (section 2): identifier, value type, optional unit, textual value.
/// A property identifier may occur twice in one asset when it carries both a plain value and a
/// connection (section 2.2).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Property {
    /// Property identifier (element name), e.g. `generic_diffuse`.
    pub id: String,
    /// Value type from the `type` attribute.
    pub value_type: ValueType,
    /// Unit from the `unit` attribute, when present.
    pub unit: Option<Unit>,
    /// Unit token kept verbatim even when not one of the observed four.
    pub unit_token: Option<String>,
    /// The textual value, byte for byte.
    pub value: String,
}

impl Property {
    /// New property.
    #[must_use]
    pub fn new(
        id: impl Into<String>,
        value_type: ValueType,
        unit: Option<Unit>,
        value: impl Into<String>,
    ) -> Self {
        let unit_token = unit.map(|u| u.token().to_string());
        Self {
            id: id.into(),
            value_type,
            unit,
            unit_token,
            value: value.into(),
        }
    }

    /// Parse a `link` value into its parts: `#<asset>` is local, `<Library>#<asset>` is
    /// cross-library (section 2.1).
    #[must_use]
    pub fn link_target(&self) -> Option<(&str, &str)> {
        if self.value_type != ValueType::Link {
            return None;
        }
        let (library, asset) = match self.value.split_once('#') {
            Some((lib, asset)) => (Some(lib), asset),
            None => (None, self.value.as_str()),
        };
        // A local link starts with '#', so the split above leaves an empty library part.
        let library = library.filter(|l| !l.is_empty());
        Some((library.unwrap_or(""), asset))
    }

    /// Decode a `vec4f` value; one stored value has `None` in two channels
    /// (`0.0 None None 1.0`), which a reader must tolerate (section 2.1). The value must
    /// hold exactly four whitespace-separated tokens; the literal `None` marks a channel
    /// with no value, while any other token that does not parse is a malformed value and
    /// decodes to `None` (no channels) rather than a missing channel.
    #[must_use]
    pub fn vec4f_channels(&self) -> Option<[Option<f64>; 4]> {
        let mut tokens = self.value.split_whitespace();
        let mut out = [None; 4];
        for slot in out.iter_mut() {
            let token = tokens.next()?;
            *slot = match token {
                "None" => None,
                _ => Some(token.parse().ok()?),
            };
        }
        // Exact arity: a fifth token makes the value malformed, not a wider vector.
        tokens.next().is_none().then_some(out)
    }

    /// Decode a `double3` value; exactly three whitespace-separated decimals, no more.
    #[must_use]
    pub fn double3_channels(&self) -> Option<[f64; 3]> {
        let mut parts = self.value.split_whitespace();
        let out = [
            parts.next()?.parse().ok()?,
            parts.next()?.parse().ok()?,
            parts.next()?.parse().ok()?,
        ];
        parts.next().is_none().then_some(out)
    }

    /// Decode a plain decimal value (`float`, `double`, `integer`).
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        self.value.trim().parse().ok()
    }

    /// Decode a `stringN` value into its `;`-separated items.
    #[must_use]
    pub fn string_items(&self) -> Vec<&str> {
        self.value.split(';').collect()
    }
}

/// One asset record (section 2): a named record of one class (schema).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Asset {
    /// Class / schema: the element name of the asset record, e.g. `Generic`.
    pub class: String,
    /// Asset name, unique in a library file; lookups are exact and case-sensitive (section 3.4).
    pub name: String,
    /// Properties in document order (order is not canonical between assets of one class).
    pub properties: Vec<Property>,
}

impl Asset {
    /// New asset.
    #[must_use]
    pub fn new(class: impl Into<String>, name: impl Into<String>) -> Self {
        Self {
            class: class.into(),
            name: name.into(),
            properties: Vec::new(),
        }
    }

    /// Add a property, keeping document order.
    pub fn push(&mut self, property: Property) {
        self.properties.push(property);
    }

    /// Find properties by identifier (an identifier may occur twice: plain value + connection).
    pub fn all_of(&self, id: &str) -> impl Iterator<Item = &Property> {
        self.properties.iter().filter(move |p| p.id == id)
    }

    /// First property with the identifier.
    #[must_use]
    pub fn get(&self, id: &str) -> Option<&Property> {
        self.properties.iter().find(|p| p.id == id)
    }

    /// True when this asset is one of the 22 class-template records (section 3.5): its name
    /// equals a template class name.
    #[must_use]
    pub fn is_template(&self) -> bool {
        schema::is_template_class(&self.class) && self.name == self.class
    }

    /// True when the asset is a rendering class (appearance) rather than a texture sub-asset.
    #[must_use]
    pub fn is_appearance(&self) -> bool {
        !schema::is_texture_class(&self.class)
    }
}

/// A library: assets keyed by name, in file order.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct Library {
    /// Assets in document order. Private so the name index can only be maintained through
    /// the mutation methods: an externally removed or reordered asset would make `get`
    /// panic or return the wrong asset.
    assets: Vec<Asset>,
    /// Name-to-position index; exact, case-sensitive (section 3.4). Duplicate names keep the
    /// first position (duplicates are reported by the reader but kept: asset names are not
    /// required to be unique).
    index: BTreeMap<String, usize>,
}

impl Library {
    /// Empty library.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The assets in document order, read-only.
    #[must_use]
    pub fn assets(&self) -> &[Asset] {
        &self.assets
    }

    /// Add an asset, keeping the name index in step.
    pub fn push(&mut self, asset: Asset) {
        self.index
            .entry(asset.name.clone())
            .or_insert(self.assets.len());
        self.assets.push(asset);
    }

    /// Exact, case-sensitive name lookup.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&Asset> {
        self.index.get(name).map(|&i| &self.assets[i])
    }

    /// Names of duplicate assets, in first-occurrence order (kept, but reported).
    #[must_use]
    pub fn duplicates(&self) -> Vec<String> {
        let mut seen = std::collections::HashSet::new();
        let mut dupes = Vec::new();
        for asset in &self.assets {
            if !seen.insert(asset.name.clone()) && !dupes.contains(&asset.name) {
                dupes.push(asset.name.clone());
            }
        }
        dupes
    }

    /// Records per class, in first-appearance order (section 4.1 style tallies).
    #[must_use]
    pub fn class_counts(&self) -> Vec<(String, usize)> {
        let mut order: Vec<String> = Vec::new();
        let mut counts: BTreeMap<String, usize> = BTreeMap::new();
        for asset in &self.assets {
            match counts.entry(asset.class.clone()) {
                std::collections::btree_map::Entry::Occupied(counter) => *counter.into_mut() += 1,
                std::collections::btree_map::Entry::Vacant(vacant) => {
                    order.push(asset.class.clone());
                    vacant.insert(1);
                }
            }
        }
        order
            .into_iter()
            .map(|class| (class.clone(), counts[&class]))
            .collect()
    }

    /// All `link` properties, as `(owner asset name, property id, target)`.
    #[must_use]
    pub fn links(&self) -> Vec<(String, String, String)> {
        let mut out = Vec::new();
        for asset in &self.assets {
            for property in &asset.properties {
                if property.value_type == ValueType::Link {
                    out.push((
                        asset.name.clone(),
                        property.id.clone(),
                        property.value.clone(),
                    ));
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn value_type_tokens() {
        assert_eq!(ValueType::from_token("string2"), ValueType::StringN(2));
        assert_eq!(ValueType::StringN(12).token(), "string12");
        assert_eq!(ValueType::from_token("vec4f"), ValueType::Vec4f);
        assert_eq!(ValueType::from_token("weird").token(), "weird");
    }

    #[test]
    fn unit_centimeters() {
        let v = 12.0;
        assert!((Unit::Inch.to_centimeters(v) - 30.48).abs() < 1e-9);
        assert!((Unit::Ft.to_centimeters(v) - 365.76).abs() < 1e-9);
        assert!((Unit::Millimeter.to_centimeters(v) - 1.2).abs() < 1e-12);
        assert_eq!(Unit::Centimeter.to_centimeters(v), 12.0);
        assert!(Unit::from_token("furlong").is_none());
    }

    #[test]
    fn link_parsing() {
        let local = Property::new("x", ValueType::Link, None, "#Generic-001");
        assert_eq!(local.link_target(), Some(("", "Generic-001")));
        let cross = Property::new("x", ValueType::Link, None, "ProteinLibrary#Protein-410");
        assert_eq!(cross.link_target(), Some(("ProteinLibrary", "Protein-410")));
        let plain = Property::new("x", ValueType::String, None, "#not a link");
        assert_eq!(plain.link_target(), None);
    }

    #[test]
    fn vec4f_tolerates_none_channels() {
        let p = Property::new(
            "generic_bump_map",
            ValueType::Vec4f,
            None,
            "0.0 None None 1.0",
        );
        assert_eq!(p.vec4f_channels(), Some([Some(0.0), None, None, Some(1.0)]));
    }

    #[test]
    fn vec4f_requires_exact_arity_and_parses_every_channel() {
        // Too few and too many tokens are malformed, not short/long vectors.
        let short = Property::new("x", ValueType::Vec4f, None, "0.0 None None");
        assert_eq!(short.vec4f_channels(), None);
        let long = Property::new("x", ValueType::Vec4f, None, "0.0 None None 1.0 2.0");
        assert_eq!(long.vec4f_channels(), None);
        // A malformed channel is a parse failure, distinct from the literal `None`.
        let bad = Property::new("x", ValueType::Vec4f, None, "0.0 abc None 1.0");
        assert_eq!(bad.vec4f_channels(), None);
        // Empty and whitespace-only values carry no channels.
        let empty = Property::new("x", ValueType::Vec4f, None, "");
        assert_eq!(empty.vec4f_channels(), None);
    }

    #[test]
    fn double3_requires_exact_arity() {
        let ok = Property::new("x", ValueType::Double3, None, "0.1 0.2 0.3");
        assert_eq!(ok.double3_channels(), Some([0.1, 0.2, 0.3]));
        let long = Property::new("x", ValueType::Double3, None, "0.1 0.2 0.3 0.4");
        assert_eq!(long.double3_channels(), None);
        let short = Property::new("x", ValueType::Double3, None, "0.1 0.2");
        assert_eq!(short.double3_channels(), None);
        let bad = Property::new("x", ValueType::Double3, None, "0.1 abc 0.3");
        assert_eq!(bad.double3_channels(), None);
    }

    #[test]
    fn class_counts_tallies_every_asset() {
        let mut lib = Library::new();
        lib.push(Asset::new("Generic", "Generic-001"));
        lib.push(Asset::new("Appearance", "Appearance-001"));
        lib.push(Asset::new("Generic", "Generic-002"));
        // First-appearance order with the true tallies (the counter must not reset per
        // asset).
        assert_eq!(
            lib.class_counts(),
            [("Generic".to_string(), 2), ("Appearance".to_string(), 1)]
        );
    }

    #[test]
    fn library_lookup_and_duplicates() {
        let mut lib = Library::new();
        lib.push(Asset::new("Generic", "Generic-001"));
        lib.push(Asset::new("Generic", "Generic-001")); // duplicate kept
        assert!(lib.get("generic-001").is_none()); // case-sensitive
        assert!(lib.get("Generic-001").is_some());
        assert_eq!(lib.duplicates(), ["Generic-001"]);
    }

    #[test]
    fn assets_slice_matches_the_lookup_index() {
        let mut lib = Library::new();
        lib.push(Asset::new("Generic", "Generic-001"));
        lib.push(Asset::new("Appearance", "Appearance-001"));
        lib.push(Asset::new("Generic", "Generic-001")); // duplicate keeps first position
        // Document order through the read-only slice.
        let names: Vec<&str> = lib.assets().iter().map(|a| a.name.as_str()).collect();
        assert_eq!(names, ["Generic-001", "Appearance-001", "Generic-001"]);
        // The index agrees with the slice: the lookup finds the same asset at the same
        // position, duplicates included.
        for (i, asset) in lib.assets().iter().enumerate() {
            assert_eq!(lib.get(&asset.name), Some(asset), "{i} matches");
        }
        // A duplicate lookup keeps the first position.
        assert_eq!(lib.get("Generic-001"), Some(&lib.assets()[0]));
    }
}
