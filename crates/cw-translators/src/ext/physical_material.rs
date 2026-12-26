//! The physical-material extension data (materials-and-appearances.md §7.3): a body's
//! physical material — its name and up to eight typed properties with their units —
//! carried from the design producer to the STEP writer, and from the STEP reader back.
//!
//! The record itself (JSON payload, change key, unit conversions) lives in
//! [`cw_materials::physical`]; this module gives it its extension-data identity, fills it
//! from a design material, and holds the unit-string tables the STEP reader and writer use
//! for the density property.

use cw_materials::physical::{self, PhysicalMaterialExtensionData, PhysicalMaterialProperty, prop};

use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

/// The extension type id.
pub const PHYSICAL_MATERIAL_TYPE_ID: &str = physical::CONTENT_TYPE_ID;

/// The extension-data class: the material name and its typed properties.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PhysicalMaterialExtensionData2(pub PhysicalMaterialExtensionData);

impl PhysicalMaterialExtensionData2 {
    /// An empty record (no name, no properties).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The material name.
    #[must_use]
    pub fn material_name(&self) -> &str {
        &self.0.name
    }

    /// Replaces the material name.
    pub fn set_material_name(&mut self, name: impl Into<String>) {
        self.0.name = name.into();
    }

    /// Inserts a property unless the type is already present (the first value wins).
    pub fn set_material_property(&mut self, ty: i32, property: PhysicalMaterialProperty) {
        self.0.set_material_property(ty, property);
    }

    /// The property of `ty`, or the default property (value 0, empty unit) when absent,
    /// with whether the value counts as specified.
    #[must_use]
    pub fn material_property(&self, ty: i32) -> (PhysicalMaterialProperty, bool) {
        let p = self
            .0
            .properties
            .get(&ty)
            .cloned()
            .unwrap_or(PhysicalMaterialProperty {
                value: 0.0,
                unit: String::new(),
            });
        (p, self.0.is_value_specified(ty))
    }

    /// The change key of the record.
    #[must_use]
    pub fn change_key(&self) -> String {
        self.0.change_key()
    }

    /// The record of a design material: its UI name, then the eight properties in the
    /// producer's order (density, Young's modulus, Poisson's ratio, specific heat, linear
    /// expansion, thermal conductivity, yield strength, ultimate tensile strength), each
    /// converted from internal units.
    #[must_use]
    pub fn from_definition(m: &PhysicalMaterialDefinition) -> Self {
        let mut d = Self::new();
        d.set_material_name(m.name.clone());
        for (ty, x) in [
            (prop::DENSITY, m.density),
            (prop::YOUNGS_MODULUS, m.youngs_modulus),
            (prop::POISSONS_RATIO, m.poissons_ratio),
            (prop::SPECIFIC_HEAT, m.specific_heat),
            (prop::LINEAR_EXPANSION, m.linear_expansion),
            (prop::THERMAL_CONDUCTIVITY, m.thermal_conductivity),
            (prop::YIELD_STRENGTH, m.yield_strength),
            (prop::ULTIMATE_TENSILE_STRENGTH, m.ultimate_tensile_strength),
        ] {
            d.set_material_property(ty, PhysicalMaterialExtensionData::from_internal(ty, x));
        }
        d
    }
}

impl ExtensionData for PhysicalMaterialExtensionData2 {
    const TYPE_ID: &'static str = PHYSICAL_MATERIAL_TYPE_ID;

    /// The compact JSON document of the record.
    fn to_bytes(&self) -> Vec<u8> {
        self.0.to_json().into_bytes()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let text = std::str::from_utf8(bytes)
            .map_err(|_| TranslatorError::invalid("physical material data is not UTF-8"))?;
        PhysicalMaterialExtensionData::from_json(text)
            .map(Self)
            .map_err(|e| TranslatorError::invalid(e.to_string()))
    }
}

/// A design's physical material as the producer reads it: identity, UI name and the eight
/// property values in internal units (density kg/cm³, moduli and strengths in the internal
/// pressure unit, specific heat and conductivity in internal energy units).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PhysicalMaterialDefinition {
    /// The material's asset id (two materials are the same material when their ids match).
    pub id: String,
    /// The UI name.
    pub name: String,
    /// Density.
    pub density: f64,
    /// Young's modulus.
    pub youngs_modulus: f64,
    /// Poisson's ratio.
    pub poissons_ratio: f64,
    /// Specific heat.
    pub specific_heat: f64,
    /// Linear expansion coefficient.
    pub linear_expansion: f64,
    /// Thermal conductivity.
    pub thermal_conductivity: f64,
    /// Yield strength.
    pub yield_strength: f64,
    /// Ultimate tensile strength.
    pub ultimate_tensile_strength: f64,
}

/// The unit-string name of a mass unit code (`UnitTypeEnum`): `mg`, `g`, `kg`, `t`, `lb`,
/// `oz`, `slug`; every other code (the short ton included) names nothing.
#[must_use]
pub fn mass_name(code: i32) -> &'static str {
    match code {
        36 => "mg",
        37 => "g",
        38 => "kg",
        39 => "t",
        40 => "lb",
        41 => "oz",
        42 => "slug",
        _ => "",
    }
}

/// The unit-string name of the volume built on a length unit code: `m^3` (metre),
/// `cm^3`, `mm^3`, `in^3`, `ml` (the mil code), `ft^3`, `yd^3`; other codes name nothing.
#[must_use]
pub fn volume_name(code: i32) -> &'static str {
    match code {
        11 => "m^3",
        13 => "cm^3",
        14 => "mm^3",
        28 => "in^3",
        29 => "ml",
        31 => "ft^3",
        32 => "yd^3",
        _ => "",
    }
}

/// The mass unit code the writer reads from the part before the `/` of a unit string:
/// `g`, `kg`, `mg`, `t`, `lb`, `oz`, `slug`; anything else is 0 (no unit).
#[must_use]
pub fn mass_code(name: &str) -> i32 {
    match name {
        "g" => 37,
        "kg" => 38,
        "mg" => 36,
        "t" => 39,
        "lb" => 40,
        "oz" => 41,
        "slug" => 42,
        _ => 0,
    }
}

/// The length unit code the writer reads from the part after the `/`: `cm^3`, `m^3`,
/// `mm^3`, `in^3`, `ft^3`, `yd^3`, `mil^3`; anything else is 0.
#[must_use]
pub fn volume_code(name: &str) -> i32 {
    match name {
        "cm^3" => 13,
        "m^3" => 11,
        "mm^3" => 14,
        "in^3" => 28,
        "ft^3" => 31,
        "yd^3" => 32,
        "mil^3" => 29,
        _ => 0,
    }
}

/// The (mass, volume) halves of a unit string: split on `/`; anything but exactly two
/// parts gives two empty halves.
#[must_use]
pub fn split_unit(unit: &str) -> (&str, &str) {
    let parts: Vec<&str> = unit.split('/').collect();
    match parts.as_slice() {
        [a, b] => (a, b),
        _ => ("", ""),
    }
}

/// `IsEqual(a, b, tolerance)`.
fn near(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// The mass unit code of an SI gram with a prefix index (exa 0 … atto 15, none 16):
/// mega → tonne, kilo → kilogram, milli → milligram, anything else → gram.
#[must_use]
pub fn si_mass_code(prefix: Option<usize>) -> i32 {
    match prefix {
        Some(4) => 39,
        Some(5) => 38,
        Some(10) => 36,
        _ => 37,
    }
}

/// The length unit code of an SI metre with a prefix index (exa 0 … atto 15): exa to mega
/// fall back to the metre, kilo … atto map one to one, no prefix is the metre.
#[must_use]
pub fn si_length_code(prefix: Option<usize>) -> i32 {
    match prefix {
        Some(5) => 8,
        Some(6) => 9,
        Some(7) => 10,
        Some(8) => 12,
        Some(9) => 13,
        Some(10) => 14,
        Some(11) => 15,
        Some(12) => 16,
        Some(13) => 17,
        Some(14) => 18,
        Some(15) => 19,
        _ => 11,
    }
}

/// The factor to grams of a mass unit code, for recognising conversion-based masses.
fn grams(code: i32) -> f64 {
    match code {
        36 => 0.001,
        37 => 1.0,
        39 => 1_000_000.0,
        40 => 453.592_37,
        41 => 28.3495,
        42 => 14_593.9,
        _ => 1000.0,
    }
}

/// The mass unit code of a conversion-based mass unit: `factor` of the base unit `base`
/// (a mass unit code), compared in grams with the known units; 0 when none matches.
#[must_use]
pub fn conversion_mass_code(base: i32, factor: f64) -> i32 {
    let g = grams(base) * factor;
    if near(g, 0.001, 1e-6) {
        36
    } else if near(g, 1.0, 0.001) {
        37
    } else if near(g, 1000.0, 0.001) {
        38
    } else if near(g, 1_000_000.0, 1.0) {
        39
    } else if near(g, 907_184.74, 1.0) {
        43
    } else if near(g, 453.592_37, 0.01) {
        40
    } else if near(g, 28.3495, 0.001) {
        41
    } else if near(g, 14_593.9, 0.1) {
        42
    } else {
        0
    }
}

/// The factor to tenths of a millimetre of a length unit code, for recognising
/// conversion-based lengths.
fn tenth_mm(code: i32) -> f64 {
    match code {
        3 => 1e22,
        4 => 1e19,
        5 => 1e16,
        6 => 1e13,
        7 => 1e10,
        8 => 1e7,
        9 => 1e6,
        10 => 1e5,
        12 => 1000.0,
        13 => 100.0,
        14 => 10.0,
        15 => 0.01,
        16 => 1e-5,
        17 => 1e-8,
        18 => 1e-11,
        19 => 1e-14,
        _ => 10_000.0,
    }
}

/// The length unit code of a conversion-based length unit: `factor` of the base unit
/// `base`, compared in tenths of a millimetre with inch, mil, microinch, foot, yard, mile,
/// millimetre and metre; 0 when none matches.
#[must_use]
pub fn conversion_length_code(base: i32, factor: f64) -> i32 {
    let d = tenth_mm(base) * factor;
    if near(d, 254.0, 0.0001) {
        28
    } else if near(d, 0.254, 0.001) {
        29
    } else if near(d, 0.000_254, 1e-6) {
        30
    } else if near(d, 3048.0, 0.001) {
        31
    } else if near(d, 9144.0, 0.001) {
        32
    } else if near(d, 1_609_344.0, 1.0) {
        33
    } else if near(d, 10.0, 1e-5) {
        14
    } else if near(d, 10_000.0, 0.01) {
        11
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn producer_fill_and_payload() {
        let m = PhysicalMaterialDefinition {
            id: "steel".into(),
            name: "Steel".into(),
            density: 0.00785,
            poissons_ratio: 0.3,
            ..PhysicalMaterialDefinition::default()
        };
        let d = PhysicalMaterialExtensionData2::from_definition(&m);
        assert_eq!(d.0.properties.len(), 8);
        let (p, specified) = d.material_property(prop::DENSITY);
        assert_eq!(p.unit, "kg/m^3");
        assert!(specified);
        assert!((p.value - 7850.0).abs() < 1e-9);
        let back = PhysicalMaterialExtensionData2::from_content(&d.to_content()).unwrap();
        assert_eq!(back, d);
        let text = String::from_utf8(d.to_bytes()).unwrap();
        assert!(text.starts_with("{\"m_name\":\"Steel\",\"m_physicalMaterialProperties2\":[0,"));
    }

    #[test]
    fn absent_property_is_the_default() {
        let d = PhysicalMaterialExtensionData2::new();
        let (p, specified) = d.material_property(prop::DENSITY);
        assert_eq!((p.value, p.unit.as_str(), specified), (0.0, "", false));
    }

    #[test]
    fn unit_tables() {
        assert_eq!(split_unit("kg/m^3"), ("kg", "m^3"));
        assert_eq!(split_unit("kg"), ("", ""));
        assert_eq!(mass_name(si_mass_code(Some(5))), "kg");
        assert_eq!(mass_name(si_mass_code(Some(4))), "t");
        assert_eq!(mass_name(si_mass_code(None)), "g");
        assert_eq!(volume_name(si_length_code(None)), "m^3");
        assert_eq!(volume_name(si_length_code(Some(9))), "cm^3");
        assert_eq!(volume_name(si_length_code(Some(5))), "");
        assert_eq!(conversion_mass_code(38, 0.453_592_37), 40);
        assert_eq!(conversion_mass_code(38, 907.184_74), 43);
        assert_eq!(mass_name(43), "");
        assert_eq!(conversion_length_code(14, 25.4), 28);
        assert_eq!(conversion_length_code(14, 304.8), 31);
        assert_eq!(volume_name(conversion_length_code(14, 0.0254)), "ml");
        assert_eq!(conversion_length_code(14, 3.0), 0);
        assert_eq!((mass_code("kg"), volume_code("mil^3")), (38, 29));
    }
}
