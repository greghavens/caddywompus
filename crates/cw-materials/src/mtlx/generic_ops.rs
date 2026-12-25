//! The operators of the Generic-form rules (see `generic_form`).
//!
//! Table values are single-precision constants widened to double, as stored by the
//! reference.

use super::generic_form::{Inputs, Operator, Value};

/// A single-precision constant widened to double.
fn f(v: f32) -> Option<Value> {
    Some(Value::Float(f64::from(v)))
}

/// A lookup by `type` (rows) and `application` (columns), each 0, 1 or 2 / 0 or 1.
fn by_type_application(i: &Inputs<'_, '_>, table: &[[f32; 3]]) -> Option<Value> {
    let t = i.int("type")?;
    let a = i.int("application")?;
    let row = table.get(usize::try_from(t).ok()?)?;
    f(*row.get(usize::try_from(a).ok()?)?)
}

fn ceramic_reflectivity_at_0deg(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(i, &[[0.09, 0.06, 0.04], [0.0375, 0.0325, 0.03]])
}

fn ceramic_reflectivity_at_90deg(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(i, &[[0.9, 0.6, 0.4], [0.375, 0.325, 0.3]])
}

fn ceramic_refl_gloss(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(i, &[[0.85, 0.5, 0.325], [0.9, 0.4, 0.25]])
}

/// The bump amount: `pattern_amount` when the pattern is 1, else `bump_amount`, rounded
/// to single precision.
#[allow(clippy::cast_possible_truncation)]
fn ceramic_bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    let input = if i.int("pattern")? == 1 {
        "pattern_amount"
    } else {
        "bump_amount"
    };
    f(i.float(input)? as f32)
}

fn ceramic_bump_property_name(i: &Inputs<'_, '_>) -> Option<Value> {
    let name = if i.int("pattern")? == 1 {
        "ceramic_pattern_map"
    } else {
        "ceramic_bump_map"
    };
    Some(Value::Text(name.into()))
}

/// The property mapped to `round_corners_radius`, when round corners are on.
fn round_corners_radius_map(i: &Inputs<'_, '_>) -> Option<Value> {
    if !i.boolean("round_corners_on")? {
        return None;
    }
    Some(Value::Text(i.source_name("round_corners_radius")?.into()))
}

const OPERATORS: &[(&str, Operator)] = &[
    ("CeramicBumpMapAmountSpider", ceramic_bump_amount),
    (
        "CeramicBumpMapPropertyNameSpider",
        ceramic_bump_property_name,
    ),
    ("CeramicReflGloss", ceramic_refl_gloss),
    ("CeramicReflectivityAt0Deg", ceramic_reflectivity_at_0deg),
    ("CeramicReflectivityAt90Deg", ceramic_reflectivity_at_90deg),
    ("RoundCornersRadiusMapSpider", round_corners_radius_map),
];

/// Function names the reference rules use but the reference does not implement: their
/// destinations are always left unchanged.
pub const NOT_IMPLEMENTED: &[&str] = &[
    "ConcreteNoiseGlossyTiling",
    "MasonryCMUReflGloss",
    "MetalReflectivityAt0DegNoiseColor1BindingsName",
    "MetalReflectivityAt0DegNoiseColor2BindingsName",
    "RoundCornerRadiusSpider",
];

/// The operator implementing a function name.
#[must_use]
pub fn lookup(function: &str) -> Option<Operator> {
    OPERATORS
        .iter()
        .find(|(n, _)| *n == function)
        .map(|(_, o)| *o)
}
