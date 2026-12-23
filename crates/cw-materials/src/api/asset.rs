//! The asset records the Materials API works on: appearances, physical materials and the
//! texture sub-assets connected to their slots, each with a typed property table.
//!
//! An asset is stored by value. Its `id` is the definition name (for example
//! `PrismMaterial-018`) and is shared by every copy made from it; the per-copy
//! `version_guid` is what tells two copies apart inside the store, and the design gives each
//! registered copy its own key on top of that (see [`super::design`]).

use super::wide::Wide;

/// What an asset is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum AssetKind {
    /// A visual asset (appearance).
    Appearance,
    /// A physical material.
    Material,
    /// A texture sub-asset connected to a slot of another asset.
    Texture,
}

/// The kind of value a property holds, which decides the property class it is exposed as.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PropKind {
    /// Plain text.
    String,
    /// A file reference (image path, texture URI).
    Filename,
    /// True/false.
    Boolean,
    /// Integer value(s).
    Integer,
    /// Any scalar: float, double, distance.
    Float,
    /// RGBA colour value(s), channels 0..1.
    Color,
    /// A connection slot whose value is the connected texture.
    Texture,
    /// One of a list of choices, stored as an integer.
    Choice,
    /// A value kind the API never exposes (unspecified, binary, date-time, uuid, reference).
    Hidden,
}

/// The stored value of a property.
#[derive(Debug, Clone, PartialEq)]
pub enum PropValue {
    /// Text (string and filename kinds).
    Str(String),
    /// Boolean.
    Bool(bool),
    /// Integers; more than one value makes the property multi-valued.
    Ints(Vec<i64>),
    /// Scalars; more than one value makes the property multi-valued.
    Floats(Vec<f64>),
    /// Colours as RGBA channels in 0..1.
    Colors(Vec<[f64; 4]>),
    /// Three-component vectors (stored, never shown).
    Vectors(Vec<[f64; 3]>),
    /// The stored integer of a choice.
    Choice(i64),
    /// No value (texture slots, hidden kinds).
    None,
}

/// One entry of a choice list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Choice {
    /// The choice identifier, e.g. `surface_ndf_ggx`.
    pub identifier: String,
    /// The label shown for it in the current language.
    pub label: String,
    /// The integer stored when it is chosen.
    pub stored: i64,
}

/// The connection state of a slot: whether it is enabled and which assets are connected.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Connection {
    /// The connection flag. A disabled connection keeps its assets.
    pub enabled: bool,
    /// The connected assets, first one used.
    pub assets: Vec<ApiAsset>,
}

impl Connection {
    /// True when the connection is enabled and has at least one asset.
    #[must_use]
    pub fn is_active(&self) -> bool {
        self.enabled && !self.assets.is_empty()
    }
}

/// One property of an asset.
#[derive(Debug, Clone, PartialEq)]
pub struct ApiProperty {
    /// Property identifier, e.g. `surface_roughness`.
    pub id: String,
    /// The label shown in the current language.
    pub label: String,
    /// Value kind.
    pub kind: PropKind,
    /// Stored value.
    pub value: PropValue,
    /// The stored unit name, when the property has one.
    pub unit: Option<String>,
    /// Public: listed by count, item and itemByName. A non-public property of a listed kind
    /// is still found by itemById.
    pub public: bool,
    /// Declared read-only flag.
    pub read_only: bool,
    /// Declared lower and upper bounds.
    pub limits: Option<(f64, f64)>,
    /// Declared as a percentage.
    pub percentage: bool,
    /// The choice list of a choice property, in list order.
    pub choices: Vec<Choice>,
    /// Connection state, for properties that can carry a texture.
    pub connection: Option<Connection>,
}

impl ApiProperty {
    /// A property with no unit, flags, limits, choices or connection.
    #[must_use]
    pub fn new(id: &str, kind: PropKind, value: PropValue) -> Self {
        Self {
            id: id.to_string(),
            label: id.to_string(),
            kind,
            value,
            unit: None,
            public: true,
            read_only: false,
            limits: None,
            percentage: false,
            choices: Vec::new(),
            connection: None,
        }
    }

    /// Builder: set the stored unit.
    #[must_use]
    pub fn with_unit(mut self, unit: &str) -> Self {
        self.unit = Some(unit.to_string());
        self
    }

    /// Builder: mark the property as not public.
    #[must_use]
    pub fn private(mut self) -> Self {
        self.public = false;
        self
    }

    /// Builder: make the property connectable (an empty, disabled connection).
    #[must_use]
    pub fn connectable(mut self) -> Self {
        self.connection = Some(Connection::default());
        self
    }

    /// Builder: set the declared bounds.
    #[must_use]
    pub fn with_limits(mut self, low: f64, high: f64) -> Self {
        self.limits = Some((low, high));
        self
    }

    /// Builder: set the choice list.
    #[must_use]
    pub fn with_choices(mut self, choices: &[(&str, i64)]) -> Self {
        self.choices = choices
            .iter()
            .map(|(identifier, stored)| Choice {
                identifier: (*identifier).to_string(),
                label: (*identifier).to_string(),
                stored: *stored,
            })
            .collect();
        self
    }

    /// True when a texture is connected and the connection is enabled.
    #[must_use]
    pub fn has_active_connection(&self) -> bool {
        self.connection.as_ref().is_some_and(Connection::is_active)
    }

    /// The first value of a scalar property.
    #[must_use]
    pub fn float(&self) -> Option<f64> {
        match &self.value {
            PropValue::Floats(v) => v.first().copied(),
            _ => None,
        }
    }

    /// The first value of a colour property.
    #[must_use]
    pub fn color(&self) -> Option<[f64; 4]> {
        match &self.value {
            PropValue::Colors(v) => v.first().copied(),
            _ => None,
        }
    }

    /// The text of a string or filename property.
    #[must_use]
    pub fn text(&self) -> Option<&str> {
        match &self.value {
            PropValue::Str(s) => Some(s),
            _ => None,
        }
    }

    /// The value of a boolean property.
    #[must_use]
    pub fn boolean(&self) -> Option<bool> {
        match &self.value {
            PropValue::Bool(b) => Some(*b),
            _ => None,
        }
    }
}

/// An asset: appearance, physical material or texture sub-asset.
#[derive(Debug, Clone, PartialEq)]
pub struct ApiAsset {
    /// What the asset is.
    pub kind: AssetKind,
    /// The schema (class) name, e.g. `PrismOpaque`, `UnifiedBitmap`.
    pub schema: String,
    /// The definition id, shared by copies.
    pub id: String,
    /// The name shown in the current language, as UTF-16 (it may hold a lone surrogate).
    pub name: Wide,
    /// The description in the reference language (US English); empty when none.
    pub description: String,
    /// The keyword list, in stored order.
    pub keywords: Vec<String>,
    /// The category list, in stored order.
    pub categories: Vec<String>,
    /// The per-copy version GUID.
    pub version_guid: String,
    /// Version number.
    pub version: u32,
    /// Revision number; each committed edit of a library entry adds one.
    pub revision: u32,
    /// The id of the library the asset came from.
    pub library_id: String,
    /// Thumbnail image bytes.
    pub thumbnail: Option<Vec<u8>>,
    /// The stored thumbnail paths, in stored order.
    pub thumbnail_paths: Vec<String>,
    /// The stored hidden flag.
    pub hidden: bool,
    /// Properties in table order.
    pub properties: Vec<ApiProperty>,
    /// For a material: the linked Structural, Thermal and Fatigue sub-assets, in that order
    /// (absent ones left out).
    pub parts: Vec<ApiAsset>,
    /// For a material: its linked appearance.
    pub appearance: Option<Box<ApiAsset>>,
    /// For a material: the stored order of its `physmat_aspects` links, naming the
    /// appearance and the parts (by index into [`Self::parts`]).
    pub aspects: Vec<Aspect>,
    /// For a material: linked assets that are neither its appearance nor one of its parts
    /// (a second link of a part's type, or a type such as `Nonlinear`), in stored order.
    pub other_aspects: Vec<ApiAsset>,
}

/// One link of a material's `physmat_aspects` list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Aspect {
    /// The linked appearance.
    Appearance,
    /// A part, by index into the material's parts.
    Part(usize),
    /// Another linked asset (one the API does not list as a part), by index into the
    /// material's other aspects.
    Other(usize),
}

impl ApiAsset {
    /// A new asset with no properties.
    #[must_use]
    pub fn new(kind: AssetKind, schema: &str, id: &str, name: &str) -> Self {
        Self {
            kind,
            schema: schema.to_string(),
            id: id.to_string(),
            name: Wide::from(name),
            description: String::new(),
            keywords: Vec::new(),
            categories: Vec::new(),
            version_guid: String::new(),
            version: 1,
            revision: 1,
            library_id: String::new(),
            thumbnail: None,
            thumbnail_paths: Vec::new(),
            hidden: false,
            properties: Vec::new(),
            parts: Vec::new(),
            appearance: None,
            aspects: Vec::new(),
            other_aspects: Vec::new(),
        }
    }

    /// The first property with the id.
    #[must_use]
    pub fn property(&self, id: &str) -> Option<&ApiProperty> {
        self.properties.iter().find(|p| p.id == id)
    }

    /// The first property with the id, mutably.
    pub fn property_mut(&mut self, id: &str) -> Option<&mut ApiProperty> {
        self.properties.iter_mut().find(|p| p.id == id)
    }

    /// Two assets are equal for registration (deduplication on assignment, `copyTo` and
    /// adding to a design):
    ///
    /// - the properties, taken in id order, pair up one to one with the same id, value kind
    ///   and connection flag, and identical values (no tolerance); the name, description,
    ///   keyword and category lists count as values;
    /// - connected textures are compared as part of the value, by the same rule;
    /// - the material parts: the counts must match, and each part of `self` is compared with
    ///   the first part of `other` of the same schema (none of that schema counts as equal);
    ///   the linked appearance is compared the same way;
    /// - the version numbers and revisions must be equal.
    ///
    /// The per-copy version GUID, the source library id and the thumbnail never count.
    #[must_use]
    pub fn equivalent(&self, other: &Self) -> bool {
        if self.kind != other.kind
            || self.schema != other.schema
            || self.id != other.id
            || self.name != other.name
            || self.description != other.description
            || self.keywords != other.keywords
            || self.categories != other.categories
            || self.properties.len() != other.properties.len()
            || self.parts.len() != other.parts.len()
        {
            return false;
        }
        let mut a: Vec<&ApiProperty> = self.properties.iter().collect();
        let mut b: Vec<&ApiProperty> = other.properties.iter().collect();
        a.sort_by(|x, y| str_order(&x.id, &y.id));
        b.sort_by(|x, y| str_order(&x.id, &y.id));
        if !a.iter().zip(&b).all(|(x, y)| properties_equivalent(x, y)) {
            return false;
        }
        let parts_equal = self.parts.iter().all(|part| {
            other
                .parts
                .iter()
                .find(|q| q.schema == part.schema)
                .is_none_or(|q| part.equivalent(q))
        });
        let appearance_equal = match (&self.appearance, &other.appearance) {
            (Some(x), Some(y)) => x.equivalent(y),
            (None, None) => true,
            _ => false,
        };
        parts_equal
            && appearance_equal
            && self.version == other.version
            && self.revision == other.revision
    }
}

fn properties_equivalent(a: &ApiProperty, b: &ApiProperty) -> bool {
    let flag = |p: &ApiProperty| p.connection.as_ref().map(|c| c.enabled);
    let assets_equal = match (&a.connection, &b.connection) {
        (Some(x), Some(y)) => {
            x.assets.len() == y.assets.len()
                && x.assets.iter().zip(&y.assets).all(|(p, q)| p.equivalent(q))
        }
        (None, None) => true,
        _ => false,
    };
    a.id == b.id && a.kind == b.kind && flag(a) == flag(b) && a.value == b.value && assets_equal
}

/// Compare two names the way lists are sorted: by UTF-16 code units, so the comparison is
/// case-sensitive, upper case sorts before lower case and a shorter prefix sorts first.
#[must_use]
pub fn name_order(a: &Wide, b: &Wide) -> std::cmp::Ordering {
    a.units().cmp(b.units())
}

/// [`name_order`] for text held as UTF-8 (ids and library names): UTF-16 code-unit order.
#[must_use]
pub fn str_order(a: &str, b: &str) -> std::cmp::Ordering {
    a.encode_utf16().cmp(b.encode_utf16())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> ApiAsset {
        let mut a = ApiAsset::new(AssetKind::Appearance, "PrismOpaque", "Prism-1", "Paint");
        a.properties.push(ApiProperty::new(
            "surface_roughness",
            PropKind::Float,
            PropValue::Floats(vec![0.5]),
        ));
        a
    }

    #[test]
    fn equivalence_ignores_copy_identity() {
        let a = sample();
        let mut b = a.clone();
        b.version_guid = "X".into();
        b.library_id = "L".into();
        b.thumbnail = Some(vec![1]);
        assert!(a.equivalent(&b));
        b.revision += 1;
        assert!(!a.equivalent(&b));
        let mut c = a.clone();
        c.name = "Other".into();
        assert!(!a.equivalent(&c));
        let mut d = a.clone();
        d.properties[0].value = PropValue::Floats(vec![0.6]);
        assert!(!a.equivalent(&d));
    }

    #[test]
    fn utf16_name_order() {
        let mut names: Vec<Wide> = ["b", "B", "a", "x", "ab", "A"].map(Wide::from).to_vec();
        names.sort_by(name_order);
        assert_eq!(
            names,
            ["A", "B", "a", "ab", "b", "x"].map(Wide::from).to_vec()
        );
        // Code units, not code points: U+FF21 sorts before a surrogate pair.
        assert_eq!(
            name_order(&Wide::from("\u{FF21}"), &Wide::from("\u{1F600}")),
            std::cmp::Ordering::Greater
        );
    }
}
