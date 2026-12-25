//! The operators of the Generic-form rules (see `generic_form`).
//!
//! Table values are single-precision constants widened to double, as stored by the
//! reference.

use super::generic_form::{Inputs, Operator, Value};
use crate::model::Unit;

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
fn bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    let input = if i.int("pattern")? == 1 {
        "pattern_amount"
    } else {
        "bump_amount"
    };
    f(i.float(input)? as f32)
}

/// The class's pattern map when the pattern is 1, else its bump map.
fn bump_property_name(i: &Inputs<'_, '_>, pattern: &str, bump: &str) -> Option<Value> {
    let name = if i.int("pattern")? == 1 {
        pattern
    } else {
        bump
    };
    Some(Value::Text(name.into()))
}

fn ceramic_bump_property_name(i: &Inputs<'_, '_>) -> Option<Value> {
    bump_property_name(i, "ceramic_pattern_map", "ceramic_bump_map")
}

fn stone_bump_property_name(i: &Inputs<'_, '_>) -> Option<Value> {
    bump_property_name(i, "stone_pattern_map", "stone_bump_map")
}

/// A lookup by `application`, 0 to 3.
fn by_application(i: &Inputs<'_, '_>, table: &[f32; 4]) -> Option<Value> {
    f(*table.get(usize::try_from(i.int("application")?).ok()?)?)
}

fn stone_brdf_0_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    by_application(i, &[0.15, 0.125, 0.2, 0.1])
}

fn stone_refl_gloss(i: &Inputs<'_, '_>) -> Option<Value> {
    by_application(i, &[0.8, 0.5, 0.425, 0.2])
}

/// The property mapped to `round_corners_radius`, when round corners are on.
fn round_corners_radius_map(i: &Inputs<'_, '_>) -> Option<Value> {
    if !i.boolean("round_corners_on")? {
        return None;
    }
    Some(Value::Text(i.source_name("round_corners_radius")?.into()))
}

fn masonry_cmu_brdf_0_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(i, &[[0.06, 0.1, 0.0], [0.08, 0.1, 0.0]])
}

/// Luminance weights of the reference's colour luminance (single-precision constants).
const LUM_R: f32 = 0.265;
const LUM_G: f32 = 0.67;
const LUM_B: f32 = 0.065;

/// The luminance of a colour divided by that of the colour scaled to a maximum channel of
/// one, with the reference's operation order (the max follows SSE `maxsd`).
fn normalized_luminance(r: f64, g: f64, b: f64) -> f64 {
    let (kr, kg, kb) = (f64::from(LUM_R), f64::from(LUM_G), f64::from(LUM_B));
    let gr = if g > r { g } else { r };
    let m = if b > gr { b } else { gr };
    let num = (g * kg + r * kr) + b * kb;
    let den = ((r / m) * kr + (g / m) * kg) + (b / m) * kb;
    num / den
}

/// The reflectance rounded to single precision (zero becomes 1e-4), as a grey colour, through
/// the normalised luminance.
#[allow(clippy::cast_possible_truncation)]
fn glazing_brdf_0_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    let mut r = i.float("reflectance")? as f32;
    if r == 0.0 {
        r = 1e-4;
    }
    let c = f64::from(r);
    Some(Value::Float(normalized_luminance(c, c, c)))
}

/// The glazing tints, by `transmittance_color` 0 to 5.
const GLAZING_TINTS: [[f64; 3]; 6] = [
    [0.858, 0.893, 0.879],
    [0.676, 0.797, 0.737],
    [0.451, 0.449, 0.472],
    [0.367, 0.514, 0.651],
    [0.654, 0.788, 0.772],
    [0.583, 0.516, 0.467],
];

/// The refraction colour: a tint raised to `1 / no_levels` in single precision, or the
/// custom `transmittance_map` colour for index 6. Other indices succeed without writing,
/// which leaves the destination unchanged.
#[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
fn glazing_refr_color(i: &Inputs<'_, '_>) -> Option<Value> {
    let levels = i.int("no_levels")? as i32;
    let index = i.int("transmittance_color")? as i32;
    match index {
        0..=5 => {
            let e = (1.0 / f64::from(levels as f32)) as f32;
            let t = GLAZING_TINTS[usize::try_from(index).ok()?];
            Some(Value::Color(t.map(|c| f64::from((c as f32).powf(e)))))
        }
        6 => match i.value("transmittance_map")? {
            Value::Color(c) => Some(Value::Color(c)),
            _ => None,
        },
        _ => None,
    }
}

/// The property mapped to `transmittance_map`, when the custom colour (index 6) is chosen.
fn glazing_transmittance_map(i: &Inputs<'_, '_>) -> Option<Value> {
    if i.int("transmittance_color")? != 6 {
        return None;
    }
    Some(Value::Text(i.source_name("transmittance_map")?.into()))
}

/// `min(hi, lo <= x ? x : lo)`, the reference's single-precision clamp.
fn clamp(x: f32, lo: f32, hi: f32) -> f32 {
    let m = if lo > x { lo } else { x };
    if hi < m { hi } else { m }
}

/// Glossiness from a roughness, by distribution (0 or 1), in single precision.
fn glossiness_of(r: f32, ndf: i64) -> Option<f32> {
    let (x, k) = match ndf {
        0 => {
            let x = clamp(r * r, 0.001, 0.7);
            (x * x, 1.6384f32)
        }
        1 => (clamp(r * r, 0.001, 1.0), 10.24f32),
        _ => return None,
    };
    Some(clamp((k / x - 20.0) / 180.0, 0.0, 1.0))
}

/// Glossiness from the surface roughness, by distribution (0 or 1), in single precision.
#[allow(clippy::cast_possible_truncation)]
fn prism_glossiness(i: &Inputs<'_, '_>) -> Option<Value> {
    let ndf = i.int("ndf_type")?;
    let r = i.float("roughness")? as f32;
    f(glossiness_of(r, ndf)?)
}

/// The bump amount, read from the texture connected to `surface_normal`: its depth for a
/// height map (type 0), its normal scale for a normal map (type 1).
fn prism_bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    bump_amount_from(i, "surface_normal")
}

/// The bump amount read from the texture connected to `property` (see
/// [`prism_bump_amount`]).
fn bump_amount_from(i: &Inputs<'_, '_>, property: &str) -> Option<Value> {
    let map = i.linked(property)?;
    let ty = match i.value_in(&map, "type")? {
        Value::Int(t) => t,
        Value::Bool(b) => i64::from(b),
        _ => return None,
    };
    let input = match ty {
        0 => "depth",
        1 => "normal_scale",
        _ => return None,
    };
    match i.value_in(&map, input)? {
        Value::Float(v) => Some(Value::Float(v)),
        #[allow(clippy::cast_precision_loss)]
        Value::Int(v) => Some(Value::Float(v as f64)),
        _ => None,
    }
}

fn text(s: &str) -> Option<Value> {
    Some(Value::Text(s.into()))
}

fn prism_bump_map_asset_name(_: &Inputs<'_, '_>) -> Option<Value> {
    text("UnifiedBitmap")
}

fn prism_bump_map_bindings_name(_: &Inputs<'_, '_>) -> Option<Value> {
    text("bump_map_unifiedbitmap")
}

fn prism_bump_map_binding_source_name(_: &Inputs<'_, '_>) -> Option<Value> {
    text("surface_normal")
}

fn prism_cutout_property_name(_: &Inputs<'_, '_>) -> Option<Value> {
    text("surface_cutout")
}

/// Transparency from the transmission roughness: `1 - roughness` in single precision.
#[allow(clippy::cast_possible_truncation)]
fn prism_transparency(i: &Inputs<'_, '_>) -> Option<Value> {
    f(1.0 - i.float("roughness")? as f32)
}

/// The luma of the metal F0 colour, rounded to single precision. (The PrismGlazing rules
/// map this operator as a constant, so there it has no effect.)
#[allow(clippy::cast_possible_truncation)]
fn prism_reflectivity_normal(i: &Inputs<'_, '_>) -> Option<Value> {
    let Value::Color([r, g, b]) = i.value("metal_f0")? else {
        return None;
    };
    let (kr, kg, kb) = (
        f64::from(0.299f32),
        f64::from(0.587f32),
        f64::from(0.114f32),
    );
    f(((g * kg + r * kr) + b * kb) as f32)
}

/// The metal diffuse colour: F0 times albedo when neither has a texture, the colour of
/// the input without a texture when one has, black when both have.
fn prism_metal_diffuse_color(i: &Inputs<'_, '_>) -> Option<Value> {
    let color = |input: &str| match i.value(input)? {
        Value::Color(c) => Some(c),
        _ => None,
    };
    match (i.is_linked("metal_f0"), i.is_linked("surface_albedo")) {
        (false, false) => {
            let a = color("surface_albedo")?;
            let f0 = color("metal_f0")?;
            Some(Value::Color([f0[0] * a[0], f0[1] * a[1], f0[2] * a[2]]))
        }
        (false, true) => Some(Value::Color(color("metal_f0")?)),
        (true, false) => Some(Value::Color(color("surface_albedo")?)),
        (true, true) => Some(Value::Color([0.0; 3])),
    }
}

/// 1 when F0 or albedo has a texture, else 0.
fn prism_metal_diffuse_image_fade(i: &Inputs<'_, '_>) -> Option<Value> {
    let linked = i.is_linked("metal_f0") || i.is_linked("surface_albedo");
    f(if linked { 1.0 } else { 0.0 })
}

/// The property whose texture is the diffuse map: F0's when it has one, else albedo's.
fn prism_metal_diffuse_map(i: &Inputs<'_, '_>) -> Option<Value> {
    let input = if i.is_linked("metal_f0") {
        "metal_f0"
    } else if i.is_linked("surface_albedo") {
        "surface_albedo"
    } else {
        return None;
    };
    Some(Value::Text(i.source_name(input)?.into()))
}

/// A lookup by the hardwood `finish`, 0 to 3.
fn by_finish(i: &Inputs<'_, '_>, table: &[f32; 4]) -> Option<Value> {
    f(*table.get(usize::try_from(i.int("finish")?).ok()?)?)
}

fn hardwood_brdf_0_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    by_finish(i, &[0.1, 0.15, 0.15, 0.0125])
}

fn hardwood_brdf_90_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    by_finish(i, &[0.7, 1.0, 1.0, 0.06])
}

fn hardwood_glossiness(i: &Inputs<'_, '_>) -> Option<Value> {
    by_finish(i, &[0.7, 0.55, 0.375, 0.275])
}

/// The tint colour when the tint is on; otherwise the destination is left unchanged.
fn hardwood_generic_diffuse(i: &Inputs<'_, '_>) -> Option<Value> {
    if !i.boolean("tint_enabled")? {
        return None;
    }
    match i.value("tint_color")? {
        Value::Color(c) => Some(Value::Color(c)),
        _ => None,
    }
}

/// 0.5 with the tint on, else 1.
fn hardwood_generic_diffuse_image_fade(i: &Inputs<'_, '_>) -> Option<Value> {
    f(if i.boolean("tint_enabled")? { 0.5 } else { 1.0 })
}

/// The property holding the bump texture, by imperfections (1 or 2).
fn hardwood_bump_map(i: &Inputs<'_, '_>) -> Option<Value> {
    match i.int("imperfections")? {
        1 => text("hardwood_color"),
        2 => text("hardwood_imperfections_shader"),
        _ => None,
    }
}

/// A colour stored as three double bit patterns.
fn bits3(c: [u64; 3]) -> Value {
    Value::Color(c.map(f64::from_bits))
}

/// A fixed amount by water type (0 to 4); the user's bump amount must be present but is
/// replaced.
fn water_bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    i.value("bump_amount")?;
    match i.int("type")? {
        0 => f(0.2),
        1 => f(0.0),
        2 => f(0.3),
        3 | 4 => f(0.15),
        _ => None,
    }
}

fn pass_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    i.value("asset_name")
}

fn pass_bindings_name(i: &Inputs<'_, '_>) -> Option<Value> {
    i.value("bindings_name")
}

/// The noise size by water type (0 to 4).
fn water_bump_map_asset_noise_size(i: &Inputs<'_, '_>) -> Option<Value> {
    let v = match i.int("type")? {
        0..=2 => 8.0,
        3 => 15.0,
        4 => 25.0,
        _ => return None,
    };
    Some(Value::Float(v))
}

/// The base colour by water type (0 to 4), replaced by the colour choice: a preset (0,
/// 1, 4, 5, 6) or the custom colour (7); other choices keep the base colour.
fn water_diffuse_color(i: &Inputs<'_, '_>) -> Option<Value> {
    let base = match i.int("type")? {
        0 => [
            0x3fda_8f5c_28f5_c28f,
            0x3fee_76c8_b439_5810,
            0x3feb_1a9f_be76_c8b4,
        ],
        1 => [
            0x3fb8_e8a7_1de6_9ad4,
            0x3fb8_ce70_3afb_7e91,
            0x3fb7_e282_40b7_8034,
        ],
        2 => [
            0x3fa9_9999_9999_999a,
            0x3fc3_126e_978d_4fdf,
            0x3fcf_1a9f_be76_c8b4,
        ],
        3 | 4 => [
            0x3fee_e147_ae14_7ae1,
            0x3fef_5c28_f5c2_8f5c,
            0x3fef_7ced_9168_72b0,
        ],
        _ => return None,
    };
    let preset = match i.int("color")? {
        0 => [
            0x3fda_9fbe_76c8_b439,
            0x3fee_7ef9_db22_d0e5,
            0x3feb_1a9f_be76_c8b4,
        ],
        1 => [
            0x3fe5_9999_9999_999a,
            0x3fe5_f3b6_45a1_cac1,
            0x3fe1_d2f1_a9fb_e76d,
        ],
        4 => [
            0x3fdd_6041_8937_4bc7,
            0x3fdb_d70a_3d70_a3d7,
            0x3fc8_9374_bc6a_7efa,
        ],
        5 | 6 => [
            0x3fc2_8f5c_28f5_c28f,
            0x3fc4_9ba5_e353_f7cf,
            0x3fb1_26e9_78d4_fdf4,
        ],
        7 => {
            return match i.value("custom_color")? {
                Value::Color(c) => Some(Value::Color(c)),
                _ => None,
            };
        }
        _ => base,
    };
    Some(bits3(preset))
}

/// Transparency by water type (0 to 4).
fn water_transparency(i: &Inputs<'_, '_>) -> Option<Value> {
    match i.int("type")? {
        0 | 3 | 4 => f(0.8),
        1 => f(0.45),
        2 => f(0.6),
        _ => None,
    }
}

/// The base colour darkened by the highlight spread (a percentage), in single
/// precision; the alpha is kept.
fn metallicpaint_diffuse(i: &Inputs<'_, '_>) -> Option<Value> {
    let Value::Color(c) = i.value("color")? else {
        return None;
    };
    let h = i.float("highlightspread")? as f32;
    let k = f64::from(1.0f32 - (h / 100.0f32) * 0.6666f32);
    Some(Value::Color(c.map(|v| v * k)))
}

/// By top coat: 0.78 (1), 0.12 (2), one minus the falloff (3), else 0.2.
fn metallicpaint_reflectivity_at_0deg(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = i.int("type")?;
    let falloff = i.float("falloff")? as f32;
    match t {
        1 => f(0.78),
        2 => f(0.12),
        3 => f(1.0 - falloff),
        _ => f(0.2),
    }
}

/// By top coat: 0.72 (1 or 2), one minus the falloff (3); other coats decline.
fn metallicpaint_reflectivity_at_90deg(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = i.int("type")?;
    let falloff = i.float("falloff")? as f32;
    match t {
        1 | 2 => f(0.72),
        3 => f(1.0 - falloff),
        _ => None,
    }
}

/// By top coat: 1 (0 or 1), 0.31 (2), `(0.6 - 0.28 g) g` from the glossiness (3).
fn metallicpaint_glossiness(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = i.int("type")?;
    let g = i.float("glossy")? as f32;
    match t {
        0 | 1 => f(1.0),
        2 => f(0.31),
        3 => f((0.6f32 - g * 0.28f32) * g),
        _ => None,
    }
}

/// By finish: 0 (0) or the peel amount (1); other finishes decline.
fn metallicpaint_bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    let finish = i.int("finish")?;
    let peel = i.float("finish_peelamount")? as f32;
    match finish {
        0 => Some(Value::Float(0.0)),
        1 => f(peel),
        _ => None,
    }
}

/// The tint colour by transmittance preset (0 to 5); a custom transmittance needs a
/// custom colour input, which the rules do not supply, so it declines.
fn solid_diffuse_color(i: &Inputs<'_, '_>) -> Option<Value> {
    let c = match i.int("transmittance")? {
        0 => [
            0x3feb_74bc_6a7e_f9db,
            0x3fec_9374_bc6a_7efa,
            0x3fec_20c4_9ba5_e354,
        ],
        1 => [
            0x3fe5_a1ca_c083_126f,
            0x3fe9_8106_24dd_2f1b,
            0x3fe7_9581_0624_dd2f,
        ],
        2 => [
            0x3fdc_dd2f_1a9f_be77,
            0x3fdc_bc6a_7ef9_db23,
            0x3fde_353f_7ced_9168,
        ],
        3 => [
            0x3fd7_7ced_9168_72b0,
            0x3fe0_72b0_20c4_9ba6,
            0x3fe4_d4fd_f3b6_45a2,
        ],
        4 => [
            0x3fe4_ed91_6872_b021,
            0x3fe9_374b_c6a7_ef9e,
            0x3fe8_b439_5810_624e,
        ],
        5 => [
            0x3fe2_a7ef_9db2_2d0e,
            0x3fe0_8312_6e97_8d50,
            0x3fdd_e353_f7ce_d917,
        ],
        _ => match i.value("transmittance_custom_color")? {
            Value::Color(c) => return Some(Value::Color(c)),
            _ => return None,
        },
    };
    Some(bits3(c))
}

/// `(1 - g) 0.9 + 0.1` from the appearance's own glossiness `g`: `g` narrowed to
/// single precision, the arithmetic in double, the result narrowed again.
#[allow(clippy::cast_possible_truncation)]
fn solid_glossiness(i: &Inputs<'_, '_>) -> Option<Value> {
    let g = f64::from(i.property_float("solidglass_glossiness")? as f32);
    f(((1.0 - g) * 0.9 + 0.1) as f32)
}

/// Whether the glass has a bump (1 or 2).
fn glass_bumped(i: &Inputs<'_, '_>) -> Option<i64> {
    i.int("type").filter(|t| matches!(t, 1 | 2))
}

fn solidglass_bump_map_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    glass_bumped(i)?;
    pass_asset_name(i)
}

fn solidglass_bump_map_asset_bindings(i: &Inputs<'_, '_>) -> Option<Value> {
    glass_bumped(i)?;
    pass_bindings_name(i)
}

fn solidglass_noise_col1(i: &Inputs<'_, '_>) -> Option<Value> {
    glass_bumped(i)?;
    Some(Value::Color([0.0; 3]))
}

fn solidglass_noise_col2(i: &Inputs<'_, '_>) -> Option<Value> {
    glass_bumped(i)?;
    Some(Value::Color([1.0; 3]))
}

/// 0.8 for bump 1, 0.5 for bump 2.
fn solidglass_noise_size(i: &Inputs<'_, '_>) -> Option<Value> {
    if glass_bumped(i)? == 1 {
        f(0.8)
    } else {
        f(0.5)
    }
}

/// Noise type 2 for bump 1, 0 for bump 2.
fn solidglass_noise_type(i: &Inputs<'_, '_>) -> Option<Value> {
    Some(Value::Int(if glass_bumped(i)? == 1 { 2 } else { 0 }))
}

fn plastic_vinyl_brdf_0_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(i, &[[0.1, 0.1, 0.15], [0.15, 0.1, 0.15], [0.1, 0.1, 0.075]])
}

fn plastic_vinyl_refr_gloss(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(
        i,
        &[[0.95, 0.45, 0.2], [0.95, 0.45, 0.2], [0.465, 0.465, 0.2]],
    )
}

fn plastic_vinyl_transparency(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(i, &[[0.0; 3], [0.975, 0.95, 0.875], [0.0; 3]])
}

/// Type 1, application 3 or more, reports success without writing: the destination
/// stays as it was, as when declining.
fn plastic_vinyl_refr_translucency(i: &Inputs<'_, '_>) -> Option<Value> {
    by_type_application(i, &[[0.0; 3], [0.0, 0.175, 0.4], [0.0; 3]])
}

fn plastic_vinyl_bump_property_name(i: &Inputs<'_, '_>) -> Option<Value> {
    bump_property_name(i, "plasticvinyl_pattern_map", "plasticvinyl_bump_map")
}

/// `finish` (0 to 4) and `application` (0 to 2) of a concrete appearance.
fn concrete_finish_sealant(i: &Inputs<'_, '_>) -> Option<(i64, i64)> {
    let finish = i.int("finish")?;
    let sealant = i.int("application")?;
    ((0..=4).contains(&finish) && (0..=2).contains(&sealant)).then_some((finish, sealant))
}

fn concrete_brdf_0_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    match concrete_finish_sealant(i)? {
        (0 | 1 | 4, 0) => f(0.05),
        (2, 0) => f(0.2),
        _ => f(0.15),
    }
}

fn concrete_brdf_90_degree_refl(i: &Inputs<'_, '_>) -> Option<Value> {
    match concrete_finish_sealant(i)? {
        (_, 0) => f(0.05),
        _ => Some(Value::Float(1.0)),
    }
}

/// A custom finish (4) copies the appearance's own bump amount; when it has none the
/// destination stays as it was.
fn concrete_bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    // The custom finish does not look at the sealant.
    if i.int("finish")? == 4 {
        i.int("application")?;
        return i.own_property("concrete_bump_amount");
    }
    match concrete_finish_sealant(i)? {
        (0 | 2, 0) => f(0.5),
        (1, 0) => f(0.85),
        (3, 0) => Some(Value::Float(0.0)),
        (3, 1) => f(0.02),
        (3, _) => f(0.01),
        (_, 1) => f(0.05),
        _ => f(0.03),
    }
}

fn concrete_refl_gloss_noise_size(i: &Inputs<'_, '_>) -> Option<Value> {
    Some(Value::Float(match concrete_finish_sealant(i)? {
        (0 | 1, 0) => 7.5,
        (2, 0) => 3.5,
        (3, 0) => 1.0,
        (4, 0) => 17.5,
        _ => 5.0,
    }))
}

fn grey(v: f64) -> Option<Value> {
    Some(Value::Color([v; 3]))
}

fn concrete_refl_gloss_noise_col1(i: &Inputs<'_, '_>) -> Option<Value> {
    grey(match concrete_finish_sealant(i)? {
        (0 | 1, 0) => 0.35,
        (2, 0) => 0.25,
        _ => 0.55,
    })
}

fn concrete_refl_gloss_noise_col2(i: &Inputs<'_, '_>) -> Option<Value> {
    grey(match concrete_finish_sealant(i)? {
        (0 | 1, 0) => 0.45,
        (2, 0) => 0.35,
        (4, 0) => 0.55,
        _ => 0.65,
    })
}

/// Broom finishes (0, 1) and the custom one (4) bump with a bitmap, the others with noise.
fn concrete_bitmap_bump(i: &Inputs<'_, '_>) -> Option<bool> {
    match i.int("finish")? {
        0 | 1 | 4 => Some(true),
        2 | 3 => Some(false),
        _ => None,
    }
}

fn concrete_bump_map_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    text(if concrete_bitmap_bump(i)? {
        "UnifiedBitmap"
    } else {
        "Noise"
    })
}

fn concrete_bump_map_asset_bindings(i: &Inputs<'_, '_>) -> Option<Value> {
    text(if concrete_bitmap_bump(i)? {
        "bump_map_asset_unifiedbitmap"
    } else {
        "bump_map_asset_noise"
    })
}

/// A property of the bitmap connected to the appearance's own bump map; when there is
/// none the destination stays as it was.
fn concrete_custom_bitmap(i: &Inputs<'_, '_>, id: &str) -> Option<Value> {
    Inputs::asset_property(&i.linked("concrete_bump_map")?, id)
}

fn concrete_bitmap(i: &Inputs<'_, '_>) -> Option<Value> {
    match i.int("finish")? {
        0 => {
            text("Mats/Concrete/external.dependency/Simple_Concrete_Mtl_BroomStraight_pattern.jpg")
        }
        1 => text("Mats/Concrete/external.dependency/Simple_Concrete_Mtl_BroomCurved_pattern.jpg"),
        4 => concrete_custom_bitmap(i, "unifiedbitmap_Bitmap"),
        _ => None,
    }
}

fn concrete_bitmap_scale(i: &Inputs<'_, '_>, id: &str) -> Option<Value> {
    match i.int("finish")? {
        0 | 1 => Some(Value::Measured(20.0, Unit::Inch)),
        4 => concrete_custom_bitmap(i, id),
        _ => None,
    }
}

fn concrete_bitmap_scale_x(i: &Inputs<'_, '_>) -> Option<Value> {
    concrete_bitmap_scale(i, "unifiedbitmap_RealWorldScaleX")
}

fn concrete_bitmap_scale_y(i: &Inputs<'_, '_>) -> Option<Value> {
    concrete_bitmap_scale(i, "unifiedbitmap_RealWorldScaleY")
}

fn concrete_noise_size(i: &Inputs<'_, '_>) -> Option<Value> {
    match i.int("finish")? {
        2 => Some(Value::Float(0.25)),
        3 => f(0.2),
        _ => None,
    }
}

/// The reference also clears the colour's alpha, which these three-channel colours do
/// not carry.
fn concrete_noise_color1(i: &Inputs<'_, '_>) -> Option<Value> {
    match i.int("finish")? {
        2 => grey(0.0),
        3 => grey(0.5),
        _ => None,
    }
}

fn concrete_noise_color2(i: &Inputs<'_, '_>) -> Option<Value> {
    match i.int("finish")? {
        2 | 3 => grey(1.0),
        _ => None,
    }
}

/// A lookup by `finish` (rows 0 to 5) and `application` (columns 0 to 2).
fn by_finish_application(i: &Inputs<'_, '_>, table: &[[f32; 3]; 6]) -> Option<Value> {
    let finish = i.int("finish")?;
    let a = i.int("application")?;
    let row = table.get(usize::try_from(finish).ok()?)?;
    f(*row.get(usize::try_from(a).ok()?)?)
}

fn wall_paint_refl_0_deg(i: &Inputs<'_, '_>) -> Option<Value> {
    by_finish_application(
        i,
        &[
            [0.0; 3],
            [0.0; 3],
            [0.03, 0.12, 0.12],
            [0.12; 3],
            [0.11, 0.08, 0.08],
            [0.08; 3],
        ],
    )
}

fn wall_paint_refl_90_deg(i: &Inputs<'_, '_>) -> Option<Value> {
    by_finish_application(
        i,
        &[
            [0.0; 3],
            [0.5; 3],
            [0.5, 0.5, 0.4],
            [0.5; 3],
            [0.5; 3],
            [0.5; 3],
        ],
    )
}

/// Outside the table the reference reports success without writing: the destination
/// stays as it was, as when declining.
fn wall_paint_refl_gloss(i: &Inputs<'_, '_>) -> Option<Value> {
    by_finish_application(
        i,
        &[
            [0.3; 3],
            [0.2, 0.215, 0.21],
            [0.28, 0.335, 0.3],
            [0.345, 0.375, 0.35],
            [0.37, 0.445, 0.4],
            [0.52, 0.575, 0.54],
        ],
    )
}

/// The application: 0 for a speckle bump (roller), 1 for a bitmap bump (brush).
fn wall_paint_application(i: &Inputs<'_, '_>, allowed: &[i64]) -> Option<i64> {
    i.int("application").filter(|a| allowed.contains(a))
}

fn wall_paint_bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[0, 1])?;
    f(0.02)
}

fn wall_paint_bump_map_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    text(if wall_paint_application(i, &[0, 1])? == 0 {
        "Speckle"
    } else {
        "UnifiedBitmap"
    })
}

fn wall_paint_bump_map_asset_bindings(i: &Inputs<'_, '_>) -> Option<Value> {
    text(if wall_paint_application(i, &[0, 1])? == 0 {
        "bump_map_asset_speckle"
    } else {
        "bump_map_asset_unifiedbitmap"
    })
}

fn wall_paint_speckle_color1(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[0])?;
    Some(Value::Color([0.0; 3]))
}

fn wall_paint_speckle_color2(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[0])?;
    Some(Value::Color([1.0; 3]))
}

fn wall_paint_speckle_size(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[0])?;
    f(0.04)
}

/// The library texture of the bitmap bump, as the reference names it.
fn wall_paint_bitmap(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[1])?;
    text("1/Mats/Metals.Ornamental Metals.Aluminum.Brushed.Random.jpg")
}

fn wall_paint_bitmap_w_angle(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[1])?;
    Some(Value::Float(90.0))
}

fn wall_paint_bitmap_scale_x(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[1])?;
    Some(Value::Measured(50.0, Unit::Inch))
}

fn wall_paint_bitmap_scale_y(i: &Inputs<'_, '_>) -> Option<Value> {
    wall_paint_application(i, &[1])?;
    Some(Value::Measured(300.0, Unit::Inch))
}

/// `(b - a) t + a` in single precision.
fn lerp(a: f32, b: f32, t: f32) -> f32 {
    (b - a) * t + a
}

/// The luma of a colour as the reference computes it (see
/// [`prism_reflectivity_normal`]).
#[allow(clippy::cast_possible_truncation)]
fn luma(c: [f64; 3]) -> f32 {
    let (kr, kg, kb) = (
        f64::from(0.299f32),
        f64::from(0.587f32),
        f64::from(0.114f32),
    );
    ((c[1] * kg + c[0] * kr) + c[2] * kb) as f32
}

#[allow(clippy::cast_possible_truncation)]
fn fraction(i: &Inputs<'_, '_>) -> Option<f32> {
    Some(i.float("fraction")? as f32)
}

/// The normal texture in use: the layered one when it has a texture, else the surface's.
fn layered_normal_property(i: &Inputs<'_, '_>) -> &'static str {
    if i.linked("layered_normal").is_some() {
        "layered_normal"
    } else {
        "surface_normal"
    }
}

fn prism_layered_bump_binding_source_name(i: &Inputs<'_, '_>) -> Option<Value> {
    fraction(i)?;
    text(layered_normal_property(i))
}

fn prism_layered_bump_amount(i: &Inputs<'_, '_>) -> Option<Value> {
    fraction(i)?;
    bump_amount_from(i, layered_normal_property(i))
}

fn color_input(i: &Inputs<'_, '_>, input: &str) -> Option<[f64; 3]> {
    match i.value(input)? {
        Value::Color(c) => Some(c),
        _ => None,
    }
}

/// Neither colour textured: the two blended by the fraction, channel by channel in single
/// precision. One textured: the other colour. Both: black.
fn prism_layered_diffuse_color(i: &Inputs<'_, '_>) -> Option<Value> {
    let c = match (i.is_linked("top_diffuse"), i.is_linked("bottom_f0")) {
        (false, false) => {
            let top = color_input(i, "top_diffuse")?;
            let bottom = color_input(i, "bottom_f0")?;
            let t = fraction(i)?;
            #[allow(clippy::cast_possible_truncation)]
            std::array::from_fn(|k| f64::from(lerp(top[k] as f32, bottom[k] as f32, t)))
        }
        (false, true) => color_input(i, "top_diffuse")?,
        (true, false) => color_input(i, "bottom_f0")?,
        (true, true) => [0.0; 3],
    };
    Some(Value::Color(c))
}

fn prism_layered_diffuse_image_fade(i: &Inputs<'_, '_>) -> Option<Value> {
    let (top, bottom) = (i.is_linked("top_diffuse"), i.is_linked("bottom_f0"));
    let t = fraction(i)?;
    f(match (top, bottom) {
        (false, false) => 0.0,
        (false, true) => t,
        (true, false) => 1.0 - t,
        (true, true) => 1.0,
    })
}

/// The property holding the diffuse texture: the textured one of the two, or by the
/// fraction when both are textured (top up to one half).
fn prism_layered_diffuse_map(i: &Inputs<'_, '_>) -> Option<Value> {
    let input = match (i.is_linked("top_diffuse"), i.is_linked("bottom_f0")) {
        (false, false) => return None,
        (false, true) => "bottom_f0",
        (true, false) => "top_diffuse",
        (true, true) => {
            if fraction(i)? <= 0.5 {
                "top_diffuse"
            } else {
                "bottom_f0"
            }
        }
    };
    text(i.source_name(input)?)
}

/// The fraction itself when the bottom colour is textured, else the layered F0 blended
/// toward the bottom colour's luma.
#[allow(clippy::cast_possible_truncation)]
fn prism_layered_reflectivity_normal(i: &Inputs<'_, '_>) -> Option<Value> {
    let bottom_linked = i.is_linked("bottom_f0");
    let t = fraction(i)?;
    if bottom_linked {
        return f(t);
    }
    let f0 = i.float("layered_f0")? as f32;
    let bottom = color_input(i, "bottom_f0")?;
    f(lerp(f0, luma(bottom), t))
}

/// The surface and layered glossiness blended by the fraction.
#[allow(clippy::cast_possible_truncation)]
fn prism_layered_glossiness(i: &Inputs<'_, '_>) -> Option<Value> {
    let ndf = i.int("surface_ndf_type")?;
    let r = i.float("surface_roughness")? as f32;
    let layered_ndf = i.int("layered_ndf_type")?;
    let layered_r = i.float("layered_roughness")? as f32;
    let t = fraction(i)?;
    let a = glossiness_of(r, ndf)?;
    let b = glossiness_of(layered_r, layered_ndf)?;
    f(lerp(a, b, t))
}

const OPERATORS: &[(&str, Operator)] = &[
    ("CeramicBumpMapAmountSpider", bump_amount),
    (
        "CeramicBumpMapPropertyNameSpider",
        ceramic_bump_property_name,
    ),
    ("CeramicReflGloss", ceramic_refl_gloss),
    ("CeramicReflectivityAt0Deg", ceramic_reflectivity_at_0deg),
    ("CeramicReflectivityAt90Deg", ceramic_reflectivity_at_90deg),
    ("GlazingBrdf0DegreeRefl", glazing_brdf_0_degree_refl),
    ("GlazingRefrColor", glazing_refr_color),
    ("GlazingTransmittanceMapSpider", glazing_transmittance_map),
    ("ConcreteBrdf0DegreeRefl", concrete_brdf_0_degree_refl),
    ("ConcreteBrdf90DegreeRefl", concrete_brdf_90_degree_refl),
    ("ConcreteBumpAmount", concrete_bump_amount),
    (
        "ConcreteBumpMapAssetBindings",
        concrete_bump_map_asset_bindings,
    ),
    ("ConcreteBumpMapAssetName", concrete_bump_map_asset_name),
    ("ConcreteBumpMapAssetNoiseColor1", concrete_noise_color1),
    ("ConcreteBumpMapAssetNoiseColor2", concrete_noise_color2),
    ("ConcreteBumpMapAssetNoiseSize", concrete_noise_size),
    ("ConcreteBumpMapAssetUnifiedbitmapBitmap", concrete_bitmap),
    (
        "ConcreteBumpMapAssetUnifiedbitmapRealWorldScaleX",
        concrete_bitmap_scale_x,
    ),
    (
        "ConcreteBumpMapAssetUnifiedbitmapRealWorldScaleY",
        concrete_bitmap_scale_y,
    ),
    ("ConcreteGlossinessAssetBindings", pass_bindings_name),
    ("ConcreteGlossinessAssetName", pass_asset_name),
    ("ConcreteReflGlossNoiseCol1", concrete_refl_gloss_noise_col1),
    ("ConcreteReflGlossNoiseCol2", concrete_refl_gloss_noise_col2),
    ("ConcreteReflGlossNoiseSize", concrete_refl_gloss_noise_size),
    ("HardwoodBrdf0DegreeRefl", hardwood_brdf_0_degree_refl),
    ("HardwoodBrdf90DegreeRefl", hardwood_brdf_90_degree_refl),
    ("HardwoodBumpMap", hardwood_bump_map),
    ("HardwoodGenericDiffuse", hardwood_generic_diffuse),
    (
        "HardwoodGenericDiffuseImageFade",
        hardwood_generic_diffuse_image_fade,
    ),
    ("HardwoodGlossiness", hardwood_glossiness),
    ("MasonryCMUBrdf0DegreeRefl", masonry_cmu_brdf_0_degree_refl),
    ("MetallicpaintBumpAmount", metallicpaint_bump_amount),
    ("MetallicpaintBumpMapAssetName", pass_asset_name),
    ("MetallicpaintBumpMapBindingsName", pass_bindings_name),
    ("MetallicpaintDiffuse", metallicpaint_diffuse),
    ("MetallicpaintGlossiness", metallicpaint_glossiness),
    (
        "MetallicpaintReflectivityAt0Deg",
        metallicpaint_reflectivity_at_0deg,
    ),
    (
        "MetallicpaintReflectivityAt90Deg",
        metallicpaint_reflectivity_at_90deg,
    ),
    (
        "PlasticVinylBrdf0DegreeRefl",
        plastic_vinyl_brdf_0_degree_refl,
    ),
    ("PlasticVinylBumpMapAmountSpider", bump_amount),
    ("PlasticVinylRefrGloss", plastic_vinyl_refr_gloss),
    (
        "PlasticVinylRefrTranslucency",
        plastic_vinyl_refr_translucency,
    ),
    ("PlasticVinylTransparency", plastic_vinyl_transparency),
    (
        "PlasticvinylBumpMapPropertyNameSpider",
        plastic_vinyl_bump_property_name,
    ),
    ("PrismCommonBumpAmount", prism_bump_amount),
    ("PrismCommonBumpMapAssetName", prism_bump_map_asset_name),
    (
        "PrismCommonBumpMapBindingSrcName",
        prism_bump_map_binding_source_name,
    ),
    (
        "PrismCommonBumpMapBindingsName",
        prism_bump_map_bindings_name,
    ),
    ("PrismCommonCutoutPropertyName", prism_cutout_property_name),
    ("PrismCommonGlossiness", prism_glossiness),
    ("PrismLayeredBumpAmount", prism_layered_bump_amount),
    (
        "PrismLayeredBumpMapBindingSrcName",
        prism_layered_bump_binding_source_name,
    ),
    ("PrismLayeredDiffuseColor", prism_layered_diffuse_color),
    (
        "PrismLayeredDiffuseImageFade",
        prism_layered_diffuse_image_fade,
    ),
    ("PrismLayeredDiffuseMap", prism_layered_diffuse_map),
    ("PrismLayeredGlossiness", prism_layered_glossiness),
    (
        "PrismLayeredReflectivityNormal",
        prism_layered_reflectivity_normal,
    ),
    ("PrismMetalDiffuseColor", prism_metal_diffuse_color),
    ("PrismMetalDiffuseImageFade", prism_metal_diffuse_image_fade),
    ("PrismMetalDiffuseMap", prism_metal_diffuse_map),
    ("PrismMetalReflectivityNormal", prism_reflectivity_normal),
    ("PrismTransparentTransparency", prism_transparency),
    ("RoundCornersRadiusMapSpider", round_corners_radius_map),
    ("SolidDiffuseColor", solid_diffuse_color),
    ("SolidGlossiness", solid_glossiness),
    (
        "SolidglassBumpMapAssetBindings",
        solidglass_bump_map_asset_bindings,
    ),
    ("SolidglassBumpMapAssetName", solidglass_bump_map_asset_name),
    ("SolidglassBumpMapAssetNoiseCol1", solidglass_noise_col1),
    ("SolidglassBumpMapAssetNoiseCol2", solidglass_noise_col2),
    ("SolidglassBumpMapAssetNoiseSize", solidglass_noise_size),
    ("SolidglassBumpMapAssetNoiseType", solidglass_noise_type),
    ("StoneBrdf0DegreeRefl", stone_brdf_0_degree_refl),
    ("StoneBumpMapAmountSpider", bump_amount),
    ("StoneBumpMapPropertyNameSpider", stone_bump_property_name),
    ("StoneReflGloss", stone_refl_gloss),
    ("WaterBumpAmount", water_bump_amount),
    ("WaterBumpMapAssetBindings", pass_bindings_name),
    ("WaterBumpMapAssetName", pass_asset_name),
    (
        "WaterBumpMapAssetNoiseSize",
        water_bump_map_asset_noise_size,
    ),
    ("WaterDiffuseColor", water_diffuse_color),
    ("WaterTransparency", water_transparency),
    ("WallPaintBumpAmount", wall_paint_bump_amount),
    ("WallPaintRefl0Deg", wall_paint_refl_0_deg),
    ("WallPaintRefl90Deg", wall_paint_refl_90_deg),
    ("WallPaintReflGloss", wall_paint_refl_gloss),
    (
        "WallpaintBumpMapAssetBindings",
        wall_paint_bump_map_asset_bindings,
    ),
    ("WallpaintBumpMapAssetName", wall_paint_bump_map_asset_name),
    (
        "WallpaintBumpMapAssetSpeckleColor1",
        wall_paint_speckle_color1,
    ),
    (
        "WallpaintBumpMapAssetSpeckleColor2",
        wall_paint_speckle_color2,
    ),
    ("WallpaintBumpMapAssetSpeckleSize", wall_paint_speckle_size),
    (
        "WallpaintBumpMapAssetUnifiedbitmapBitmap",
        wall_paint_bitmap,
    ),
    (
        "WallpaintBumpMapAssetUnifiedbitmapRealWorldScaleX",
        wall_paint_bitmap_scale_x,
    ),
    (
        "WallpaintBumpMapAssetUnifiedbitmapRealWorldScaleY",
        wall_paint_bitmap_scale_y,
    ),
    (
        "WallpaintBumpMapAssetUnifiedbitmapWAngle",
        wall_paint_bitmap_w_angle,
    ),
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
