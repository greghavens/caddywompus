//! The Generic form of an appearance of another class.
//!
//! Each appearance class carries rules (`data/generic_forms/<Class>.rules`) that build a
//! Generic appearance from it: constants, operators (small functions of the appearance's
//! properties) and binding tables that write Generic properties. The rules are evaluated
//! the way the reference does it:
//!
//! - a binding writes its destination from a source property (value and connection), a
//!   constant, an operator, or a nested binding table;
//! - an operator whose inputs cannot all be read, or which declines, leaves its destination
//!   unchanged; an operator the rules name but no function implements is reported and also
//!   leaves the destination unchanged;
//! - a nested binding table either names a property of the appearance whose value and
//!   connection are copied (`property_name`), or a texture class to create
//!   (`asset_name`), filled by another table (`bindings_name`) from the appearance or from
//!   the texture connected to `bindings_source_name`.
//!
//! Properties the appearance does not store are read with their schema defaults, as the
//! reference appearance always holds every property of its schema.

use std::collections::BTreeMap;

use super::convert::TextureResolver;
use super::props::Props;
use crate::model::{Asset, Property, Unit, ValueType};

/// A value moved by the rules.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    /// A boolean.
    Bool(bool),
    /// An integer.
    Int(i64),
    /// A number.
    Float(f64),
    /// A colour.
    Color([f64; 3]),
    /// A text.
    Text(String),
    /// A number carrying its unit.
    Measured(f64, Unit),
    /// A list of three numbers (the gradient texture's node positions).
    Floats3([f64; 3]),
}

/// Where a mapping takes its value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Interface,
    Constant,
    Operator,
    Bindings,
}

#[derive(Debug, Clone)]
struct Map {
    kind: Kind,
    source: String,
    destination: String,
}

#[derive(Debug, Clone, Default)]
struct Rules {
    root: String,
    constants: BTreeMap<String, Option<Value>>,
    operators: BTreeMap<String, (String, Vec<Map>)>,
    bindings: BTreeMap<String, Vec<Map>>,
}

macro_rules! rule_files {
    ($($class:literal),* $(,)?) => {
        &[$(($class, include_str!(concat!("../../data/generic_forms/", $class, ".rules")))),*]
    };
}

const RULE_FILES: &[(&str, &str)] = rule_files!(
    "Ceramic",
    "Concrete",
    "DecalAppearance",
    "Glazing",
    "Hardwood",
    "MasonryCMU",
    "MetallicPaint",
    "Metal",
    "Mirror",
    "PlasticVinyl",
    "PrismGlazing",
    "PrismLayered",
    "PrismMetal",
    "PrismOpaque",
    "PrismTransparent",
    "PrismWood",
    "SolidGlass",
    "Stone",
    "WallPaint",
    "Water",
);

fn parse_constant(ty: &str, text: &str) -> Option<Value> {
    match ty {
        "float" => text.trim().parse().ok().map(Value::Float),
        "integer" => text.trim().parse().ok().map(Value::Int),
        "boolean" => match text.trim() {
            "true" | "1" => Some(Value::Bool(true)),
            "false" | "0" => Some(Value::Bool(false)),
            _ => None,
        },
        "string" => Some(Value::Text(text.to_string())),
        "color" => {
            let v: Vec<f64> = text
                .split_whitespace()
                .filter_map(|t| t.parse().ok())
                .collect();
            (v.len() >= 3).then(|| Value::Color([v[0], v[1], v[2]]))
        }
        _ => None,
    }
}

fn parse_rules(text: &str) -> Rules {
    let mut r = Rules::default();
    let mut current: Option<(bool, String)> = None;
    for line in text.lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        match words.as_slice() {
            ["root", name] => r.root = (*name).to_string(),
            ["const", name, ty, rest @ ..] => {
                r.constants
                    .insert((*name).to_string(), parse_constant(ty, &rest.join(" ")));
            }
            ["op", name, function] => {
                r.operators
                    .insert((*name).to_string(), ((*function).to_string(), Vec::new()));
                current = Some((true, (*name).to_string()));
            }
            ["bind", name, _target] => {
                r.bindings.insert((*name).to_string(), Vec::new());
                current = Some((false, (*name).to_string()));
            }
            ["in" | "map", kind, source, destination] => {
                let kind = match *kind {
                    "interface" => Kind::Interface,
                    "constant" => Kind::Constant,
                    "operator" => Kind::Operator,
                    _ => Kind::Bindings,
                };
                let m = Map {
                    kind,
                    source: (*source).to_string(),
                    destination: (*destination).to_string(),
                };
                match &current {
                    Some((true, n)) => r.operators.get_mut(n).expect("declared").1.push(m),
                    Some((false, n)) => r.bindings.get_mut(n).expect("declared").push(m),
                    None => {}
                }
            }
            _ => {}
        }
    }
    r
}

/// The class name of an asset without its `Schema` suffix.
fn class_name(asset: &Asset) -> &str {
    asset.class.strip_suffix("Schema").unwrap_or(&asset.class)
}

/// Whether the Generic form of a class can be evaluated: the class has rules and every
/// operator they name is implemented here (or is one the reference does not implement).
#[must_use]
pub fn has_generic_form(class: &str) -> bool {
    let c = class.strip_suffix("Schema").unwrap_or(class);
    RULE_FILES
        .iter()
        .find(|(n, _)| *n == c)
        .is_some_and(|(_, text)| {
            parse_rules(text).operators.values().all(|(function, _)| {
                super::generic_ops::lookup(function).is_some()
                    || super::generic_ops::NOT_IMPLEMENTED.contains(&function.as_str())
            })
        })
}

/// The inputs of one operator call.
#[allow(missing_debug_implementations)]
pub struct Inputs<'e, 'a> {
    eval: &'e Evaluator<'a>,
    source: &'e Asset,
    maps: &'e [Map],
    depth: usize,
}

impl Inputs<'_, '_> {
    /// The value of an input, when it can be read.
    #[must_use]
    pub fn value(&self, input: &str) -> Option<Value> {
        let m = self.maps.iter().find(|m| m.destination == input)?;
        self.eval.read(self.source, m, self.depth)
    }

    /// An integer input.
    #[must_use]
    pub fn int(&self, input: &str) -> Option<i64> {
        match self.value(input)? {
            Value::Int(i) => Some(i),
            Value::Bool(b) => Some(i64::from(b)),
            _ => None,
        }
    }

    /// A number input.
    #[must_use]
    pub fn float(&self, input: &str) -> Option<f64> {
        match self.value(input)? {
            Value::Float(f) | Value::Measured(f, _) => Some(f),
            #[allow(clippy::cast_precision_loss)]
            Value::Int(i) => Some(i as f64),
            _ => None,
        }
    }

    /// A boolean input.
    #[must_use]
    pub fn boolean(&self, input: &str) -> Option<bool> {
        match self.value(input)? {
            Value::Bool(b) => Some(b),
            Value::Int(i) => Some(i != 0),
            _ => None,
        }
    }

    /// A number read straight from a property of the appearance, not through the rules.
    #[must_use]
    pub fn property_float(&self, property: &str) -> Option<f64> {
        Props::new(self.source)
            .measured(property)
            .ok()
            .map(|m| m.value)
    }

    /// A property of another asset (such as a connected texture) read whole, as the
    /// reference copies it: a number keeps its unit.
    #[must_use]
    pub fn asset_property(asset: &Asset, id: &str) -> Option<Value> {
        let p = Props::new(asset);
        if let Some(m) = p.plain(id).and_then(|_| p.measured(id).ok())
            && let Some(u) = m.unit.as_deref().and_then(Unit::from_token)
        {
            return Some(Value::Measured(m.value, u));
        }
        property_value(asset, id)
    }

    /// A property of the appearance itself read whole (see [`Inputs::asset_property`]).
    #[must_use]
    pub fn own_property(&self, id: &str) -> Option<Value> {
        Self::asset_property(self.source, id)
    }

    /// The texture connected to a property of the appearance, when there is one.
    #[must_use]
    pub fn linked(&self, property: &str) -> Option<Asset> {
        Props::new(self.source)
            .link(property)
            .and_then(|l| (self.eval.resolve)(l))
    }

    /// Whether the appearance property mapped to an input has a texture connected.
    #[must_use]
    pub fn is_linked(&self, input: &str) -> bool {
        self.source_name(input)
            .is_some_and(|p| self.linked(p).is_some())
    }

    /// The value of an input read from another asset (such as a connected texture).
    #[must_use]
    pub fn value_in(&self, asset: &Asset, input: &str) -> Option<Value> {
        let m = self.maps.iter().find(|m| m.destination == input)?;
        self.eval.read(asset, m, self.depth)
    }

    /// The name of the appearance property mapped to an input.
    #[must_use]
    pub fn source_name(&self, input: &str) -> Option<&str> {
        self.maps
            .iter()
            .find(|m| m.destination == input && m.kind == Kind::Interface)
            .map(|m| m.source.as_str())
    }
}

/// An operator: the value it gives, or `None` when it declines.
pub type Operator = fn(&Inputs<'_, '_>) -> Option<Value>;

struct Evaluator<'a> {
    rules: Rules,
    resolve: &'a TextureResolver<'a>,
    created: std::cell::RefCell<Vec<Asset>>,
    messages: std::cell::RefCell<Vec<String>>,
}

const MAX_DEPTH: usize = 32;

fn property_value(source: &Asset, id: &str) -> Option<Value> {
    let p = Props::new(source);
    if let Some(stored) = p.plain(id) {
        return Some(match stored.value_type {
            ValueType::Boolean => Value::Bool(p.boolean(id).ok()?),
            ValueType::Integer => Value::Int(p.integer(id).ok()?),
            ValueType::Float | ValueType::Double => Value::Float(p.measured(id).ok()?.value),
            // Doubles are read at full precision; Vec4f values are single precision.
            ValueType::Double3 => Value::Color(stored.double3_channels()?),
            ValueType::Vec4f => Value::Color(p.color(id).ok()?.map(f64::from)),
            _ => Value::Text(stored.value.clone()),
        });
    }
    let d = p.decl(id)?;
    Some(match d.kind.as_str() {
        "Boolean" => Value::Bool(p.boolean(id).ok()?),
        "Integer" => Value::Int(p.integer(id).ok()?),
        "Float" | "Double" | "Distance" => Value::Float(p.measured(id).ok()?.value),
        "Color" => Value::Color(p.color(id).ok()?.map(f64::from)),
        _ => Value::Text(p.text(id).ok()?),
    })
}

fn to_property(id: &str, v: &Value) -> Property {
    let (ty, text) = match v {
        Value::Bool(b) => (ValueType::Boolean, b.to_string()),
        Value::Int(i) => (ValueType::Integer, i.to_string()),
        Value::Float(f) => (ValueType::Double, format!("{f:?}")),
        Value::Color(c) => (
            ValueType::Double3,
            format!("{:?} {:?} {:?}", c[0], c[1], c[2]),
        ),
        Value::Text(t) => (ValueType::String, t.clone()),
        Value::Floats3(v) => (
            ValueType::Double3,
            format!("{:?} {:?} {:?}", v[0], v[1], v[2]),
        ),
        Value::Measured(f, u) => {
            return Property::new(id, ValueType::Double, Some(*u), format!("{f:?}"));
        }
    };
    Property::new(id, ty, None, text)
}

fn set_plain(target: &mut Asset, id: &str, v: &Value) {
    target
        .properties
        .retain(|p| !(p.id == id && p.value_type != ValueType::Link));
    target.push(to_property(id, v));
}

fn set_link(target: &mut Asset, id: &str, link: Option<Property>) {
    target
        .properties
        .retain(|p| !(p.id == id && p.value_type == ValueType::Link));
    if let Some(mut l) = link {
        l.id = id.to_string();
        target.push(l);
    }
}

impl Evaluator<'_> {
    fn read(&self, source: &Asset, m: &Map, depth: usize) -> Option<Value> {
        match m.kind {
            Kind::Interface => property_value(source, &m.source),
            Kind::Constant => self.rules.constants.get(&m.source).cloned().flatten(),
            Kind::Operator => self.call(source, &m.source, depth + 1),
            Kind::Bindings => {
                self.messages
                    .borrow_mut()
                    .push("a binding table cannot be referenced from an operator".into());
                None
            }
        }
    }

    fn call(&self, source: &Asset, name: &str, depth: usize) -> Option<Value> {
        if depth > MAX_DEPTH {
            return None;
        }
        let (function, maps) = self.rules.operators.get(name)?;
        let Some(f) = super::generic_ops::lookup(function) else {
            if !super::generic_ops::NOT_IMPLEMENTED.contains(&function.as_str()) {
                self.messages
                    .borrow_mut()
                    .push(format!("unsupported operator function: {function}"));
            }
            return None;
        };
        f(&Inputs {
            eval: self,
            source,
            maps,
            depth,
        })
    }

    fn apply(&self, table: &str, source: &Asset, target: &mut Asset, depth: usize) {
        if depth > MAX_DEPTH {
            return;
        }
        let Some(maps) = self.rules.bindings.get(table) else {
            return;
        };
        for m in maps {
            match m.kind {
                Kind::Interface => {
                    if let Some(v) = property_value(source, &m.source) {
                        set_plain(target, &m.destination, &v);
                    }
                    set_link(
                        target,
                        &m.destination,
                        Props::new(source).link(&m.source).cloned(),
                    );
                }
                Kind::Constant | Kind::Operator => {
                    if let Some(v) = self.read(source, m, depth) {
                        set_plain(target, &m.destination, &v);
                    }
                }
                Kind::Bindings => self.nested(&m.source, &m.destination, source, target, depth),
            }
        }
    }

    fn text_of(&self, maps: &[Map], key: &str, source: &Asset, depth: usize) -> Option<String> {
        let m = maps.iter().find(|m| m.destination == key)?;
        match self.read(source, m, depth)? {
            Value::Text(t) if !t.is_empty() => Some(t),
            _ => None,
        }
    }

    fn nested(&self, table: &str, dest: &str, source: &Asset, target: &mut Asset, depth: usize) {
        let Some(maps) = self.rules.bindings.get(table) else {
            return;
        };
        if let Some(class) = self.text_of(maps, "asset_name", source, depth) {
            let Some(fill) = self.text_of(maps, "bindings_name", source, depth) else {
                return;
            };
            let inner_source = match self.text_of(maps, "bindings_source_name", source, depth) {
                Some(p) => match Props::new(source).link(&p).and_then(|l| (self.resolve)(l)) {
                    Some(a) => a,
                    None => return,
                },
                None => source.clone(),
            };
            let name = format!("{}_{dest}_generic", source.name);
            let mut created = Asset::new(format!("{class}Schema"), name.clone());
            self.apply(&fill, &inner_source, &mut created, depth + 1);
            self.created.borrow_mut().push(created);
            set_link(
                target,
                dest,
                Some(Property::new(
                    dest,
                    ValueType::Link,
                    None,
                    format!("#{name}"),
                )),
            );
        } else if let Some(p) = self.text_of(maps, "property_name", source, depth) {
            if let Some(v) = property_value(source, &p) {
                set_plain(target, dest, &v);
            }
            set_link(target, dest, Props::new(source).link(&p).cloned());
        }
    }
}

/// The Generic form of an appearance.
#[derive(Debug, Clone)]
pub struct GenericForm {
    /// The Generic appearance.
    pub generic: Asset,
    /// Texture assets the rules created; the Generic appearance links them by name.
    pub created: Vec<Asset>,
    /// What could not be evaluated.
    pub messages: Vec<String>,
}

/// Evaluates the Generic form of an appearance (see [`has_generic_form`]). A Generic
/// appearance is returned as it is.
#[must_use]
pub fn generic_form(asset: &Asset, resolve: &TextureResolver<'_>) -> Option<GenericForm> {
    if asset.class == "GenericSchema" {
        return Some(GenericForm {
            generic: asset.clone(),
            created: Vec::new(),
            messages: Vec::new(),
        });
    }
    if !has_generic_form(&asset.class) {
        return None;
    }
    let text = RULE_FILES.iter().find(|(n, _)| *n == class_name(asset))?.1;
    let eval = Evaluator {
        rules: parse_rules(text),
        resolve,
        created: std::cell::RefCell::new(Vec::new()),
        messages: std::cell::RefCell::new(Vec::new()),
    };
    let mut generic = Asset::new("GenericSchema", asset.name.clone());
    let root = eval.rules.root.clone();
    eval.apply(&root, asset, &mut generic, 0);
    Some(GenericForm {
        generic,
        created: eval.created.into_inner(),
        messages: eval.messages.into_inner(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_rule_file_parses_with_a_root_table() {
        for (class, text) in RULE_FILES {
            let r = parse_rules(text);
            assert!(
                r.bindings.contains_key(&r.root) || r.bindings.is_empty(),
                "{class}"
            );
        }
    }

    fn none(_: &Property) -> Option<Asset> {
        None
    }

    #[test]
    fn a_ceramic_appearance_gets_its_generic_form() {
        let mut a = Asset::new("CeramicSchema", "Tile");
        a.push(Property::new("ceramic_type", ValueType::Integer, None, "1"));
        a.push(Property::new(
            "ceramic_application",
            ValueType::Integer,
            None,
            "2",
        ));
        a.push(Property::new(
            "ceramic_color",
            ValueType::Double3,
            None,
            "0.2 0.4 0.6",
        ));
        a.push(Property::new(
            "ceramic_pattern",
            ValueType::Integer,
            None,
            "0",
        ));
        a.push(Property::new(
            "ceramic_bump_amount",
            ValueType::Double,
            None,
            "0.3",
        ));
        let form = generic_form(&a, &none).unwrap();
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        assert_eq!(num("generic_reflectivity_at_0deg"), f64::from(0.03f32));
        assert_eq!(num("generic_reflectivity_at_90deg"), f64::from(0.3f32));
        assert_eq!(num("generic_glossiness"), f64::from(0.25f32));
        assert_eq!(num("generic_bump_amount"), f64::from(0.3f32));
        assert_eq!(num("generic_refraction_index"), 1.4);
        assert_eq!(g.color("generic_diffuse").unwrap(), [0.2, 0.4, 0.6]);
        assert!(!g.boolean("generic_is_metal").unwrap());
        // The reference does not implement the round-corner radius operator.
        assert!(form.generic.get("generic_roundcorners_radius").is_none());
        assert!(form.messages.is_empty(), "{:?}", form.messages);
    }

    #[test]
    fn an_out_of_table_input_leaves_the_destination_unchanged() {
        let mut a = Asset::new("CeramicSchema", "Odd");
        a.push(Property::new("ceramic_type", ValueType::Integer, None, "5"));
        let form = generic_form(&a, &none).unwrap();
        assert!(form.generic.get("generic_reflectivity_at_0deg").is_none());
    }

    #[test]
    fn a_glazing_appearance_gets_its_generic_form() {
        let mut a = Asset::new("GlazingSchema", "Glass");
        a.push(Property::new(
            "glazing_no_levels",
            ValueType::Integer,
            None,
            "2",
        ));
        a.push(Property::new(
            "glazing_transmittance_color",
            ValueType::Integer,
            None,
            "3",
        ));
        a.push(Property::new(
            "glazing_reflectance",
            ValueType::Double,
            None,
            "0",
        ));
        let form = generic_form(&a, &none).unwrap();
        let g = Props::new(&form.generic);
        let tint = [0.367f64, 0.514, 0.651].map(|c| (c as f32).powf(0.5));
        assert_eq!(g.color("generic_diffuse").unwrap(), tint);
        // Zero reflectance becomes 1e-4; a grey normalises to (almost) itself.
        let r = f64::from(1e-4f32);
        let (kr, kg, kb) = (f64::from(0.265f32), f64::from(0.67f32), f64::from(0.065f32));
        let expect = ((r * kg + r * kr) + r * kb) / ((kr + kg) + kb);
        assert_eq!(
            g.measured("generic_reflectivity_at_0deg").unwrap().value,
            expect
        );
        assert_eq!(g.measured("generic_transparency").unwrap().value, 0.5);
        assert!(form.messages.is_empty(), "{:?}", form.messages);
    }

    #[test]
    fn a_glazing_index_past_the_tints_leaves_the_diffuse_unchanged() {
        let mut a = Asset::new("GlazingSchema", "Odd");
        a.push(Property::new(
            "glazing_no_levels",
            ValueType::Integer,
            None,
            "1",
        ));
        a.push(Property::new(
            "glazing_transmittance_color",
            ValueType::Integer,
            None,
            "7",
        ));
        let form = generic_form(&a, &none).unwrap();
        assert!(form.generic.get("generic_diffuse").is_none());
    }

    #[test]
    fn a_masonry_cmu_appearance_gets_its_generic_form() {
        let mut a = Asset::new("MasonryCMUSchema", "Block");
        a.push(Property::new(
            "masonrycmu_type",
            ValueType::Integer,
            None,
            "1",
        ));
        a.push(Property::new(
            "masonrycmu_application",
            ValueType::Integer,
            None,
            "0",
        ));
        let form = generic_form(&a, &none).unwrap();
        let g = Props::new(&form.generic);
        assert_eq!(
            g.measured("generic_reflectivity_at_0deg").unwrap().value,
            f64::from(0.08f32)
        );
        // The glossiness function is not implemented by the reference.
        assert!(form.generic.get("generic_glossiness").is_none());
    }

    /// `powf` as the reference's C runtime computes it, recorded on that runtime.
    #[test]
    fn powf_matches_the_reference_runtime() {
        let cases: &[(u32, u32, u32)] = &[
            (0x3f5ba5e3, 0x3f800000, 0x3f5ba5e3),
            (0x3f610625, 0x3e800000, 0x3f77e0a7),
            (0x3f4c0831, 0x3e124925, 0x3f77d5c0),
            (0x3ee6e979, 0x3dcccccd, 0x3f6c67d0),
            (0x3ef1a9fc, 0x3d9d89d9, 0x3f71a261),
            (0x3f039581, 0x3d800000, 0x3f7591e6),
            (0x3f49ba5e, 0x3f000000, 0x3f633fe4),
            (0x3f153f7d, 0x3e4ccccd, 0x3f65d001),
            (0x3eef1aa0, 0x3e000000, 0x3f68c20b),
            (0x3f7c891b, 0x40031534, 0x3f78f45f),
            (0x3f06ce04, 0x40334187, 0x3e29e2f5),
            (0x3d30f873, 0x40083b26, 0x3aa35895),
            (0x3d9ea98c, 0x3c783e10, 0x3f7644ba),
            (0x3ec0f48e, 0x3d800000, 0x3f70da4f),
            (0x3f44cba0, 0x3f6d14bc, 0x3f48a872),
            (0x3e3d96ad, 0x3f6fc42e, 0x3e52fd5d),
            (0x3f5541da, 0x3fea6926, 0x3f3735bb),
            (0x3f245a52, 0x40394e9a, 0x3e8de89b),
            (0x3e01ecf8, 0x3fe42143, 0x3ccebab6),
            (0x3f508c34, 0x3bbfa030, 0x3f7fb17a),
            (0x3f49fdac, 0x3bd0b6a0, 0x3f7f9d2a),
            (0x3e9e72e7, 0x3c20a0a1, 0x3f7d12b9),
            (0x3eab44bf, 0x3f00de67, 0x3f138349),
            (0x3ead563d, 0x3c3e82fa, 0x3f7ccbd0),
        ];
        for &(x, y, z) in cases {
            assert_eq!(
                f32::from_bits(x).powf(f32::from_bits(y)).to_bits(),
                z,
                "{x:08x} {y:08x}"
            );
        }
    }

    #[test]
    fn a_stone_appearance_gets_its_generic_form() {
        let mut a = Asset::new("StoneSchema", "Granite");
        a.push(Property::new(
            "stone_application",
            ValueType::Integer,
            None,
            "2",
        ));
        a.push(Property::new(
            "stone_pattern",
            ValueType::Integer,
            None,
            "1",
        ));
        a.push(Property::new(
            "stone_pattern_amount",
            ValueType::Double,
            None,
            "0.7",
        ));
        a.push(Property::new(
            "stone_bump_amount",
            ValueType::Double,
            None,
            "0.2",
        ));
        let form = generic_form(&a, &none).unwrap();
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        assert_eq!(num("generic_reflectivity_at_0deg"), f64::from(0.2f32));
        assert_eq!(num("generic_glossiness"), f64::from(0.425f32));
        assert_eq!(num("generic_bump_amount"), f64::from(0.7f32));
        assert!(form.messages.is_empty(), "{:?}", form.messages);
    }

    #[test]
    fn a_prism_opaque_appearance_gets_its_glossiness_and_bump() {
        let gloss = |ndf: &str, r: &str| {
            let mut a = Asset::new("PrismOpaqueSchema", "Paint");
            a.push(Property::new(
                "surface_ndf_type",
                ValueType::Integer,
                None,
                ndf,
            ));
            a.push(Property::new(
                "surface_roughness",
                ValueType::Double,
                None,
                r,
            ));
            let form = generic_form(&a, &none).unwrap();
            Props::new(&form.generic)
                .measured("generic_glossiness")
                .unwrap()
                .value
        };
        // Expected values computed independently in single precision.
        assert_eq!(gloss("0", "0.5"), f64::from(f32::from_bits(0x3d0d_6980)));
        assert_eq!(gloss("1", "0.3"), f64::from(f32::from_bits(0x3f05_5f72)));
        assert_eq!(gloss("0", "0.05"), 1.0);
        assert!(gloss_declines("2"));

        // The bump amount comes from the normal-map texture: its normal scale.
        let mut a = Asset::new("PrismOpaqueSchema", "Bumpy");
        a.push(Property::new(
            "surface_normal",
            ValueType::Link,
            None,
            "tex",
        ));
        let tex = |_: &Property| {
            let mut t = Asset::new("BumpMapSchema", "tex");
            t.push(Property::new("bumpmap_Type", ValueType::Integer, None, "1"));
            t.push(Property::new(
                "bumpmap_NormalScale",
                ValueType::Double,
                None,
                "0.75",
            ));
            Some(t)
        };
        let form = generic_form(&a, &tex).unwrap();
        assert_eq!(
            Props::new(&form.generic)
                .measured("generic_bump_amount")
                .unwrap()
                .value,
            0.75
        );
    }

    fn gloss_declines(ndf: &str) -> bool {
        let mut a = Asset::new("PrismOpaqueSchema", "Odd");
        a.push(Property::new(
            "surface_ndf_type",
            ValueType::Integer,
            None,
            ndf,
        ));
        a.push(Property::new(
            "surface_roughness",
            ValueType::Double,
            None,
            "0.5",
        ));
        generic_form(&a, &none)
            .unwrap()
            .generic
            .get("generic_glossiness")
            .is_none()
    }

    #[test]
    fn prism_glazing_and_transparent_appearances_get_their_generic_forms() {
        let mut a = Asset::new("PrismGlazingSchema", "Window");
        a.push(Property::new(
            "glazing_transmission_roughness",
            ValueType::Double,
            None,
            "0.25",
        ));
        a.push(Property::new(
            "glazing_f0",
            ValueType::Double3,
            None,
            "0.5 0.25 1",
        ));
        let form = generic_form(&a, &none).unwrap();
        let g = Props::new(&form.generic);
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let t = g.measured("generic_transparency").unwrap().value;
        assert_eq!(t, f64::from(1.0f32 - 0.25f32));
        // The reference rules map the reflectivity operator as a constant, which does not
        // exist, so the destination keeps its default.
        assert!(form.generic.get("generic_reflectivity_at_0deg").is_none());
        assert!(has_generic_form("PrismTransparentSchema"));
    }

    #[test]
    fn a_prism_metal_appearance_gets_its_generic_form() {
        let mut a = Asset::new("PrismMetalSchema", "Steel");
        a.push(Property::new(
            "metal_f0",
            ValueType::Double3,
            None,
            "0.5 0.25 1",
        ));
        a.push(Property::new(
            "surface_albedo",
            ValueType::Double3,
            None,
            "0.5 0.5 0.5",
        ));
        let form = generic_form(&a, &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(d.double3_channels().unwrap(), [0.25, 0.125, 0.5]);
        assert_eq!(g.measured("generic_diffuse_image_fade").unwrap().value, 0.0);
        let luma = (0.25 * f64::from(0.587f32) + 0.5 * f64::from(0.299f32)) + f64::from(0.114f32);
        #[allow(clippy::cast_possible_truncation)]
        let expect = f64::from(luma as f32);
        assert_eq!(
            g.measured("generic_reflectivity_at_0deg").unwrap().value,
            expect
        );

        // A textured F0: the albedo is the tint, the fade is 1.
        a.push(Property::new("metal_f0", ValueType::Link, None, "tex"));
        let tex = |_: &Property| Some(Asset::new("UnifiedBitmapSchema", "tex"));
        let form = generic_form(&a, &tex).unwrap();
        let g = Props::new(&form.generic);
        let plain = |id: &str| {
            form.generic
                .properties
                .iter()
                .find(|p| p.id == id && p.value_type == ValueType::Double3)
                .and_then(Property::double3_channels)
        };
        assert_eq!(plain("generic_diffuse").unwrap(), [0.5, 0.5, 0.5]);
        assert!(g.link("generic_diffuse").is_some());
        assert_eq!(g.measured("generic_diffuse_image_fade").unwrap().value, 1.0);
    }

    #[test]
    fn a_hardwood_appearance_gets_its_generic_form() {
        let mut a = Asset::new("HardwoodSchema", "Oak");
        a.push(Property::new(
            "hardwood_finish",
            ValueType::Integer,
            None,
            "3",
        ));
        a.push(Property::new(
            "hardwood_tint_enabled",
            ValueType::Boolean,
            None,
            "true",
        ));
        a.push(Property::new(
            "hardwood_tint_color",
            ValueType::Double3,
            None,
            "0.25 0.5 0.75",
        ));
        let form = generic_form(&a, &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        assert_eq!(num("generic_reflectivity_at_0deg"), f64::from(0.0125f32));
        assert_eq!(num("generic_reflectivity_at_90deg"), f64::from(0.06f32));
        assert_eq!(num("generic_glossiness"), f64::from(0.275f32));
        assert_eq!(num("generic_diffuse_image_fade"), 0.5);
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(d.double3_channels().unwrap(), [0.25, 0.5, 0.75]);
    }

    fn water(ty: &str, color: &str) -> Asset {
        let mut a = Asset::new("WaterSchema", "Pool");
        a.push(Property::new("water_type", ValueType::Integer, None, ty));
        a.push(Property::new(
            "water_tint_enable",
            ValueType::Integer,
            None,
            color,
        ));
        a.push(Property::new(
            "water_tint_color",
            ValueType::Double3,
            None,
            "0.1 0.2 0.3",
        ));
        a.push(Property::new(
            "water_bump_amount",
            ValueType::Double,
            None,
            "0.9",
        ));
        a
    }

    #[test]
    fn a_water_appearance_gets_its_generic_form() {
        let form = generic_form(&water("2", "7"), &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        assert_eq!(num("generic_transparency"), f64::from(0.6f32));
        assert_eq!(num("generic_bump_amount"), f64::from(0.3f32));
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(d.double3_channels().unwrap(), [0.1, 0.2, 0.3]);

        // A preset colour choice, and a choice (2) that keeps the type's base colour.
        let form = generic_form(&water("1", "5"), &none).unwrap();
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(
            d.double3_channels().unwrap(),
            [
                0x3fc2_8f5c_28f5_c28f,
                0x3fc4_9ba5_e353_f7cf,
                0x3fb1_26e9_78d4_fdf4
            ]
            .map(f64::from_bits)
        );
        let g = Props::new(&form.generic);
        assert_eq!(
            g.measured("generic_transparency").unwrap().value,
            f64::from(0.45f32)
        );
        assert_eq!(g.measured("generic_bump_amount").unwrap().value, 0.0);
        let form = generic_form(&water("2", "2"), &none).unwrap();
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(
            d.double3_channels().unwrap(),
            [
                0x3fa9_9999_9999_999a,
                0x3fc3_126e_978d_4fdf,
                0x3fcf_1a9f_be76_c8b4
            ]
            .map(f64::from_bits)
        );
    }

    fn metallic_paint(coat: &str, finish: &str) -> Asset {
        let mut a = Asset::new("MetallicPaintSchema", "Car");
        let mut put = |id: &str, ty: ValueType, v: &str| a.push(Property::new(id, ty, None, v));
        put(
            "metallicpaint_base_color",
            ValueType::Double3,
            "0.2 0.4 0.6",
        );
        put(
            "metallicpaint_base_highlightspread",
            ValueType::Double,
            "30",
        );
        put("metallicpaint_topcoat", ValueType::Integer, coat);
        put("metallicpaint_topcoat_falloff", ValueType::Double, "0.25");
        put("metallicpaint_topcoat_glossy", ValueType::Double, "0.5");
        put("metallicpaint_finish", ValueType::Integer, finish);
        put("metallicpaint_finish_peelamount", ValueType::Double, "0.4");
        a
    }

    #[test]
    fn a_metallic_paint_appearance_gets_its_generic_form() {
        let form = generic_form(&metallic_paint("3", "1"), &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        // Expected values computed independently in single precision.
        assert_eq!(num("generic_reflectivity_at_0deg"), 0.75);
        assert_eq!(num("generic_reflectivity_at_90deg"), 0.75);
        assert_eq!(num("generic_glossiness"), 0.230_000_019_073_486_33);
        assert_eq!(num("generic_bump_amount"), f64::from(0.4f32));
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(
            d.double3_channels().unwrap(),
            [
                0.160_003_995_895_385_75,
                0.320_007_991_790_771_5,
                0.480_011_987_686_157_2
            ]
        );

        // Coat 0: the 0-degree default; the 90-degree operator declines, leaving the
        // destination as it was; full glossiness. Finish 0: no bump.
        let form = generic_form(&metallic_paint("0", "0"), &none).unwrap();
        let g = Props::new(&form.generic);
        assert_eq!(
            g.measured("generic_reflectivity_at_0deg").unwrap().value,
            f64::from(0.2f32)
        );
        assert_eq!(g.measured("generic_glossiness").unwrap().value, 1.0);
        assert_eq!(g.measured("generic_bump_amount").unwrap().value, 0.0);
        // The operator's tentative 0.6 is not kept: the destination stays as it was.
        assert!(
            g.measured("generic_reflectivity_at_90deg")
                .map_or(true, |m| m.value != f64::from(0.6f32))
        );
    }

    fn solid_glass(transmittance: &str, bump: &str) -> Asset {
        let mut a = Asset::new("SolidGlassSchema", "Pane");
        let mut put = |id: &str, ty: ValueType, v: &str| a.push(Property::new(id, ty, None, v));
        put(
            "solidglass_transmittance",
            ValueType::Integer,
            transmittance,
        );
        put("solidglass_glossiness", ValueType::Double, "0.3");
        put("solidglass_bump_enable", ValueType::Integer, bump);
        a
    }

    #[test]
    fn a_solid_glass_appearance_gets_its_generic_form() {
        let form = generic_form(&solid_glass("3", "1"), &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        // Expected value computed independently with the same precision steps.
        assert_eq!(
            g.measured("generic_glossiness").unwrap().value,
            0.730_000_019_073_486_3
        );
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(
            d.double3_channels().unwrap(),
            [
                0x3fd7_7ced_9168_72b0,
                0x3fe0_72b0_20c4_9ba6,
                0x3fe4_d4fd_f3b6_45a2
            ]
            .map(f64::from_bits)
        );
        // A custom transmittance (6) declines: the rule constant stays.
        let form = generic_form(&solid_glass("6", "0"), &none).unwrap();
        let d = form.generic.get("generic_diffuse");
        assert!(d.is_none_or(|d| {
            d.double3_channels()
                != Some(
                    [
                        0x3fd7_7ced_9168_72b0,
                        0x3fe0_72b0_20c4_9ba6,
                        0x3fe4_d4fd_f3b6_45a2,
                    ]
                    .map(f64::from_bits),
                )
        }));
    }

    fn plastic_vinyl(ty: &str, application: &str) -> Asset {
        let mut a = Asset::new("PlasticVinylSchema", "Vinyl");
        a.push(Property::new(
            "plasticvinyl_type",
            ValueType::Integer,
            None,
            ty,
        ));
        a.push(Property::new(
            "plasticvinyl_application",
            ValueType::Integer,
            None,
            application,
        ));
        a
    }

    #[test]
    fn a_plastic_vinyl_appearance_gets_its_generic_form() {
        let form = generic_form(&plastic_vinyl("1", "2"), &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        assert_eq!(num("generic_reflectivity_at_0deg"), f64::from(0.15f32));
        assert_eq!(num("generic_transparency"), f64::from(0.875f32));
        assert_eq!(
            num("generic_refraction_translucency_weight"),
            f64::from(0.4f32)
        );
        assert_eq!(num("generic_glossiness"), f64::from(0.2f32));

        let form = generic_form(&plastic_vinyl("2", "2"), &none).unwrap();
        let g = Props::new(&form.generic);
        assert_eq!(
            g.measured("generic_reflectivity_at_0deg").unwrap().value,
            f64::from(0.075f32)
        );
        assert_eq!(g.measured("generic_transparency").unwrap().value, 0.0);
    }

    fn wall_paint(finish: &str, application: &str) -> Asset {
        let mut a = Asset::new("WallPaintSchema", "Wall");
        a.push(Property::new(
            "wallpaint_finish",
            ValueType::Integer,
            None,
            finish,
        ));
        a.push(Property::new(
            "wallpaint_application",
            ValueType::Integer,
            None,
            application,
        ));
        a
    }

    #[test]
    fn a_wall_paint_appearance_gets_its_generic_form() {
        let form = generic_form(&wall_paint("2", "1"), &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        assert_eq!(num("generic_reflectivity_at_0deg"), f64::from(0.12f32));
        assert_eq!(num("generic_reflectivity_at_90deg"), f64::from(0.5f32));
        assert_eq!(num("generic_glossiness"), f64::from(0.335f32));
        assert_eq!(num("generic_bump_amount"), f64::from(0.02f32));
        // Application 1: a bitmap bump texture, scaled in inches.
        let tex = form
            .created
            .iter()
            .find(|t| t.class.starts_with("UnifiedBitmap"))
            .expect("bitmap bump texture");
        let x = tex.get("unifiedbitmap_RealWorldScaleX").unwrap();
        assert_eq!((x.value.as_str(), x.unit), ("50.0", Some(Unit::Inch)));
        let y = tex.get("unifiedbitmap_RealWorldScaleY").unwrap();
        assert_eq!((y.value.as_str(), y.unit), ("300.0", Some(Unit::Inch)));
        assert_eq!(
            tex.get("unifiedbitmap_Bitmap").unwrap().value,
            "1/Mats/Metals.Ornamental Metals.Aluminum.Brushed.Random.jpg"
        );

        // Application 0: a speckle bump; finish 2 with application 2: 0.4 at 90 degrees.
        let form = generic_form(&wall_paint("2", "0"), &none).unwrap();
        assert!(form.created.iter().any(|t| t.class.starts_with("Speckle")));
        let form = generic_form(&wall_paint("2", "2"), &none).unwrap();
        let g = Props::new(&form.generic);
        assert_eq!(
            g.measured("generic_reflectivity_at_90deg").unwrap().value,
            f64::from(0.4f32)
        );
        assert_eq!(
            g.measured("generic_glossiness").unwrap().value,
            f64::from(0.3f32)
        );
    }

    #[test]
    fn a_prism_layered_appearance_gets_its_generic_form() {
        let mut a = Asset::new("PrismLayeredSchema", "Coated");
        let mut put = |id: &str, ty: ValueType, v: &str| a.push(Property::new(id, ty, None, v));
        put("layered_diffuse", ValueType::Double3, "0.8 0.6 0.1");
        put("layered_bottom_f0", ValueType::Double3, "0.2 0.4 0.9");
        put("layered_f0", ValueType::Double, "0.04");
        put("layered_fraction", ValueType::Double, "0.25");
        put("surface_ndf_type", ValueType::Integer, "1");
        put("surface_roughness", ValueType::Double, "0.6");
        put("layered_ndf_type", ValueType::Integer, "0");
        put("layered_roughness", ValueType::Double, "0.5");
        let form = generic_form(&a, &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        // Expected values computed independently in single precision.
        let d = form.generic.get("generic_diffuse").unwrap();
        assert_eq!(
            d.double3_channels().unwrap(),
            [
                0.649_999_976_158_142_1,
                0.550_000_011_920_929,
                0.299_999_982_118_606_57
            ]
        );
        assert_eq!(num("generic_diffuse_image_fade"), 0.0);
        assert_eq!(num("generic_glossiness"), 0.043_816_290_795_803_07);
    }

    fn concrete(finish: &str, sealant: &str) -> Asset {
        let mut a = Asset::new("ConcreteSchema", "Slab");
        a.push(Property::new(
            "concrete_finish",
            ValueType::Integer,
            None,
            finish,
        ));
        a.push(Property::new(
            "concrete_sealant",
            ValueType::Integer,
            None,
            sealant,
        ));
        a.push(Property::new(
            "concrete_color",
            ValueType::Double3,
            None,
            "0.5 0.5 0.5",
        ));
        a
    }

    #[test]
    fn a_concrete_appearance_gets_its_generic_form() {
        let texture = |form: &GenericForm, class: &str| {
            form.created
                .iter()
                .find(|t| t.class.starts_with(class))
                .cloned()
                .unwrap_or_else(|| panic!("no {class} texture"))
        };
        // Broom straight (finish 0), no sealant: a 20 inch bitmap bump.
        let form = generic_form(&concrete("0", "0"), &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        assert_eq!(num("generic_reflectivity_at_0deg"), f64::from(0.05f32));
        assert_eq!(num("generic_reflectivity_at_90deg"), f64::from(0.05f32));
        assert_eq!(num("generic_bump_amount"), 0.5);
        let bmp = texture(&form, "UnifiedBitmap");
        assert_eq!(
            bmp.get("unifiedbitmap_Bitmap").unwrap().value,
            "Mats/Concrete/external.dependency/Simple_Concrete_Mtl_BroomStraight_pattern.jpg"
        );
        let x = bmp.get("unifiedbitmap_RealWorldScaleX").unwrap();
        assert_eq!((x.value.as_str(), x.unit), ("20.0", Some(Unit::Inch)));
        let noise = texture(&form, "Noise");
        assert_eq!(
            Props::new(&noise).measured("noise_Size").unwrap().value,
            7.5
        );
        assert_eq!(
            noise
                .get("noise_Color1")
                .unwrap()
                .double3_channels()
                .unwrap(),
            [0.35; 3]
        );

        // Finish 3 with an epoxy sealant (2): noise bump and a 1.0 reflectivity at 90.
        let form = generic_form(&concrete("3", "2"), &none).unwrap();
        let g = Props::new(&form.generic);
        assert_eq!(
            g.measured("generic_reflectivity_at_90deg").unwrap().value,
            1.0
        );
        assert_eq!(
            g.measured("generic_bump_amount").unwrap().value,
            f64::from(0.01f32)
        );
        let bumps: Vec<_> = form
            .created
            .iter()
            .filter(|t| t.class.starts_with("Noise"))
            .collect();
        assert!(bumps.iter().any(|t| {
            Props::new(t).measured("noise_Size").ok().map(|m| m.value) == Some(f64::from(0.2f32))
        }));

        // Custom finish (4): the bump amount and bitmap come from the appearance's own map.
        let mut a = concrete("4", "1");
        a.push(Property::new(
            "concrete_bump_amount",
            ValueType::Double,
            None,
            "0.7",
        ));
        a.push(Property::new(
            "concrete_bump_map",
            ValueType::Link,
            None,
            "mine",
        ));
        let mine = |_: &Property| {
            let mut t = Asset::new("UnifiedBitmapSchema", "mine");
            t.push(Property::new(
                "unifiedbitmap_Bitmap",
                ValueType::String,
                None,
                "my.png",
            ));
            t.push(Property::new(
                "unifiedbitmap_RealWorldScaleX",
                ValueType::Double,
                Some(Unit::Inch),
                "3.5",
            ));
            Some(t)
        };
        let form = generic_form(&a, &mine).unwrap();
        let g = Props::new(&form.generic);
        assert_eq!(g.measured("generic_bump_amount").unwrap().value, 0.7);
        let bmp = texture(&form, "UnifiedBitmap");
        assert_eq!(bmp.get("unifiedbitmap_Bitmap").unwrap().value, "my.png");
        let x = bmp.get("unifiedbitmap_RealWorldScaleX").unwrap();
        assert_eq!((x.value.as_str(), x.unit), ("3.5", Some(Unit::Inch)));
    }

    fn metal() -> Asset {
        let mut a = Asset::new("MetalSchema", "Copper");
        let mut put = |id: &str, ty: ValueType, v: &str| a.push(Property::new(id, ty, None, v));
        put("metal_type", ValueType::Integer, "3");
        put("metal_finish", ValueType::Integer, "3");
        put("metal_patina", ValueType::Double, "0.3");
        put("metal_color", ValueType::Double3, "0.5 0.5 0.5");
        put("metal_pattern", ValueType::Integer, "2");
        put("metal_pattern_scale", ValueType::Double, "0.5");
        put("metal_perforations", ValueType::Integer, "3");
        put("metal_perforations_size", ValueType::Double, "0.25");
        put("metal_perforations_center", ValueType::Double, "0.5");
        a
    }

    #[test]
    fn a_metal_appearance_gets_its_generic_form() {
        let form = generic_form(&metal(), &none).unwrap();
        assert!(form.messages.is_empty(), "{:?}", form.messages);
        let g = Props::new(&form.generic);
        let num = |id: &str| g.measured(id).unwrap().value;
        // Brushed copper.
        assert_eq!(num("generic_reflectivity_at_0deg"), f64::from(0.9f32));
        assert_eq!(num("generic_glossiness"), f64::from(0.275f32));
        assert!(g.boolean("generic_is_metal").unwrap());
        assert_eq!(
            form.generic
                .get("generic_diffuse")
                .unwrap()
                .double3_channels()
                .unwrap(),
            [0.737, 0.314, 0.184]
        );
        let find = |id: &str, v: &str| {
            form.created
                .iter()
                .any(|t| t.properties.iter().any(|p| p.id == id && p.value == v))
        };
        // The diffuse noise: thresholds from the patina, expected values computed
        // independently in single precision; colour 1 from the patina ramp.
        assert!(find("noise_ThresholdHigh", "0.38999998569488525"));
        assert!(find("noise_ThresholdLow", "0.3800000071525574"));
        assert!(find("noise_ThresholdHigh", "0.39000000715255734"));
        assert!(form.created.iter().any(|t| {
            t.get("noise_Color1").and_then(|p| p.double3_channels())
                == Some([
                    0.624_605_872_950_132_9,
                    0.249_211_762_131_429_2,
                    0.129_152_939_221_438_25,
                ])
        }));
        // The reflectivity noise: black to white. The rules never bind its colours'
        // bitmaps (their bindings-name operators do not exist), so none is made.
        assert!(form.created.iter().any(|t| {
            t.get("noise_Color1").and_then(|p| p.double3_channels()) == Some([0.0; 3])
                && t.get("noise_Color2").and_then(|p| p.double3_channels()) == Some([1.0; 3])
                && t.get("noise_Size").is_some_and(|p| p.value == "2.0")
        }));
        assert!(!find("unifiedbitmap_UScale", "15.0"));
        // Diamond plate bump, 20 / 0.5 inches.
        let bump = form
            .created
            .iter()
            .find(|t| {
                t.get("unifiedbitmap_Bitmap").is_some_and(|p| {
                    p.value
                        == "Mats/Metal/external.dependency/Simple_Metal_Mtl_DiamondPlate_pattern.jpg"
                })
            })
            .expect("bump bitmap");
        let x = bump.get("unifiedbitmap_RealWorldScaleX").unwrap();
        assert_eq!((x.value.as_str(), x.unit), ("40.0", Some(Unit::Inch)));
        // Staggered squares, size 0.25: image 04, scale 2 * 0.25 + 0.4 and offset
        // (s / 2) * 0.5 + s / 4, single precision.
        let cut = form
            .created
            .iter()
            .find(|t| {
                t.get("unifiedbitmap_Bitmap").is_some_and(|p| {
                    p.value
                        == "Mats/Metal/external.dependency/Simple_Metal_Mtl_StaggeredSquares_Pattern04.png"
                })
            })
            .expect("cut-out bitmap");
        let sx = cut.get("unifiedbitmap_RealWorldScaleX").unwrap();
        assert_eq!(
            (sx.value.as_str(), sx.unit),
            ("0.8999999761581421", Some(Unit::Inch))
        );
        let ox = cut.get("unifiedbitmap_RealWorldOffsetX").unwrap();
        assert_eq!(
            (ox.value.as_str(), ox.unit),
            ("0.44999998807907104", Some(Unit::Inch))
        );
    }

    #[test]
    fn metal_cut_out_and_bump_rules() {
        let a = metal();
        let rules = |pairs: &[(&str, &str)]| {
            let mut a = a.clone();
            for (id, v) in pairs {
                a.properties.retain(|p| p.id != *id);
                a.push(Property::new(*id, ValueType::Integer, None, *v));
            }
            generic_form(&a, &none).unwrap()
        };
        let has_bitmap = |form: &GenericForm, v: &str| {
            form.created
                .iter()
                .any(|t| t.get("unifiedbitmap_Bitmap").is_some_and(|p| p.value == v))
        };
        // The cloverleaf has one image; other patterns are numbered.
        let form = rules(&[("metal_perforations", "5")]);
        assert!(has_bitmap(
            &form,
            "Mats/Metal/external.dependency/Simple_Metal_Mtl_Cloverleaf_Pattern.png"
        ));
        // A gradient bump: three node positions.
        let form = rules(&[("metal_pattern", "1")]);
        assert!(form.created.iter().any(|t| {
            t.get("gradient_Position")
                .is_some_and(|p| p.value == "1.0 0.5 0.0")
        }));
        // Plain steel (type 0), polished: grey, no noise.
        let form = rules(&[("metal_type", "0"), ("metal_finish", "0")]);
        let g = Props::new(&form.generic);
        assert_eq!(g.measured("generic_glossiness").unwrap().value, 1.0);
        assert_eq!(
            g.measured("generic_reflectivity_at_0deg").unwrap().value,
            f64::from(0.4f32)
        );
        assert!(!form.created.iter().any(|t| t.get("noise_Color1").is_some()));
    }

    #[test]
    fn every_class_has_a_generic_form() {
        assert!(has_generic_form("CeramicSchema"));
        assert!(has_generic_form("PrismWoodSchema"));
        assert!(has_generic_form("GlazingSchema"));
        assert!(has_generic_form("MasonryCMUSchema"));
        assert!(has_generic_form("StoneSchema"));
        assert!(has_generic_form("PrismOpaqueSchema"));
        assert!(has_generic_form("PrismMetalSchema"));
        assert!(has_generic_form("HardwoodSchema"));
        assert!(has_generic_form("WaterSchema"));
        assert!(has_generic_form("MetallicPaintSchema"));
        assert!(has_generic_form("SolidGlassSchema"));
        assert!(has_generic_form("PlasticVinylSchema"));
        assert!(has_generic_form("WallPaintSchema"));
        assert!(has_generic_form("PrismLayeredSchema"));
        assert!(has_generic_form("ConcreteSchema"));
        assert!(has_generic_form("MetalSchema"));
    }
}
