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

// ---- Metal -------------------------------------------------------------------------

/// `type` (0 to 7) of a metal appearance.
fn metal_type(i: &Inputs<'_, '_>) -> Option<i64> {
    i.int("type")
}

/// Is the finish 3 (brushed)? Some operators read the finish without requiring it; a
/// missing finish is not brushed.
fn metal_brushed(i: &Inputs<'_, '_>) -> bool {
    i.int("finish") == Some(3)
}

/// A colour given by the bit patterns of its three channels.
fn metal_color(c: [u64; 3]) -> Option<Value> {
    Some(bits3(c))
}

const METAL_GREY: u64 = 0x3fee_9fbe_76c8_b439;
const METAL_COPPER: [u64; 3] = [
    0x3fe7_9581_0624_dd2f,
    0x3fd4_1893_74bc_6a7f,
    0x3fc7_8d4f_df3b_645a,
];
const METAL_PATINA: [u64; 3] = [
    0x3fda_5e35_3f7c_ed91,
    0x3fd3_53f7_ced9_1687,
    0x3fcd_9168_72b0_20c5,
];

/// Types 3 and 5, the two with noise textures.
fn metal_noise_type(i: &Inputs<'_, '_>) -> Option<i64> {
    metal_type(i).filter(|t| matches!(t, 3 | 5))
}

fn metal_diffuse_color(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    let finish = i.int("finish")?;
    let own = color_input(i, "diffuse_color")?;
    match t {
        0 => match finish {
            0..=2 => metal_color([METAL_GREY; 3]),
            3 => metal_color([
                0x3fe9_db22_d0e5_6042,
                0x3fea_5e35_3f7c_ed91,
                0x3fea_d916_872b_020c,
            ]),
            _ => None,
        },
        1 => Some(Value::Color(own)),
        2 => metal_color([METAL_GREY; 3]),
        3 => metal_color(METAL_COPPER),
        4 => metal_color([
            0x3fe9_78d4_fdf3_b646,
            0x3fe3_53f7_ced9_1687,
            0x3fcd_9168_72b0_20c5,
        ]),
        5 => metal_color(METAL_PATINA),
        6 => metal_color([
            0x3fe7_d70a_3d70_a3d7,
            0x3fe7_9581_0624_dd2f,
            0x3fe7_53f7_ced9_1687,
        ]),
        7 => metal_color([
            0x3fe4_b439_5810_624e,
            0x3fe5_b22d_0e56_0419,
            0x3fe6_353f_7ced_9168,
        ]),
        _ => None,
    }
}

/// Always true.
fn metal_is_metal(_: &Inputs<'_, '_>) -> Option<Value> {
    Some(Value::Bool(true))
}

fn metal_noise_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_type(i)?;
    text("Noise")
}

fn metal_diffuse_asset_bindings(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_type(i)?;
    text("diffuse_asset_bindings")
}

fn metal_diffuse_noise_color1_asset_bindings(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_type(i)?;
    text("diffuse_noise_Color1_asset_bindings")
}

fn metal_diffuse_noise_size(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    i.int("finish")?;
    match t {
        0 => Some(Value::Float(0.75)),
        3 | 5 => Some(Value::Float(2.0)),
        _ => None,
    }
}

/// The patina ramp: twelve colours, sampled at `11 * min(1, max(0, p))` (single precision,
/// as `maxss` / `minss` order their operands, so a NaN passes through) and blended linearly
/// in double precision.
const METAL_PATINA_RAMP: [[u64; 3]; 12] = [
    [
        0x3fe7_9581_0624_dd2f,
        0x3fd4_1893_74bc_6a7f,
        0x3fc7_8d4f_df3b_645a,
    ],
    [
        0x3fdd_1d1d_1d1d_1d1d,
        0x3fb3_1313_1313_1313,
        0x3f80_1010_1010_1010,
    ],
    [
        0x3fdc_9c9c_9c9c_9c9d,
        0x3fb4_1414_1414_1414,
        0x3fb2_1212_1212_1212,
    ],
    [0x3fd8_d8d8_d8d8_d8d9, 0x3fb9_1919_1919_1919, 0],
    [
        0x3fd3_5353_5353_5353,
        0x3fb9_1919_1919_1919,
        0x3f70_1010_1010_1010,
    ],
    [
        0x3fd1_9191_9191_9192,
        0x3fc6_1616_1616_1616,
        0x3fa2_1212_1212_1212,
    ],
    [
        0x3fd7_d7d7_d7d7_d7d8,
        0x3fd2_5252_5252_5252,
        0x3fbd_1d1d_1d1d_1d1d,
    ],
    [
        0x3fd9_d9d9_d9d9_d9da,
        0x3fda_1a1a_1a1a_1a1a,
        0x3fc6_1616_1616_1616,
    ],
    [
        0x3fdd_5d5d_5d5d_5d5d,
        0x3fdf_dfdf_dfdf_dfe0,
        0x3fd0_1010_1010_1010,
    ],
    [
        0x3fe0_f0f0_f0f0_f0f1,
        0x3fe3_f3f3_f3f3_f3f4,
        0x3fd8_5858_5858_5858,
    ],
    [
        0x3fe1_1111_1111_1111,
        0x3fe4_f4f4_f4f4_f4f5,
        0x3fde_dede_dede_dedf,
    ],
    [
        0x3fe4_1414_1414_1414,
        0x3fe7_9797_9797_9798,
        0x3fe2_7272_7272_7272,
    ],
];

#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn metal_patina_ramp(p: f32) -> Option<[f64; 3]> {
    let lo = if 0.0 > p { 0.0 } else { p };
    let x = f64::from(if 1.0_f32 < lo { 1.0 } else { lo } * 11.0_f32);
    let k = x.floor();
    if k.is_nan() {
        return None;
    }
    let idx = k as i32;
    let frac = x - f64::from(idx);
    let row = |n: usize| METAL_PATINA_RAMP.get(n).map(|c| c.map(f64::from_bits));
    let e = row(usize::try_from(idx).ok()?)?;
    if frac > 0.0 {
        let n = row(usize::try_from(idx).ok()? + 1)?;
        let w = 1.0 - frac;
        Some([
            w * e[0] + frac * n[0],
            w * e[1] + frac * n[1],
            w * e[2] + frac * n[2],
        ])
    } else {
        Some(e)
    }
}

/// Copper (3): the ramp colour at the patina, blended towards copper by `1 - patina`.
/// Patina (5): a fixed single-precision colour.
#[allow(clippy::cast_possible_truncation)]
fn metal_diffuse_noise_color1(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    i.int("finish")?;
    let p = i.float("patina")? as f32;
    match t {
        3 => {
            let c = metal_patina_ramp(p)?;
            let w = f64::from(1.0_f32 - p);
            Some(Value::Color([
                (0.737 - c[0]) * w + c[0],
                (0.314 - c[1]) * w + c[1],
                (0.184 - c[2]) * w + c[2],
            ]))
        }
        5 => Some(Value::Color([
            f64::from(0.412_f32),
            f64::from(0.302_f32),
            f64::from(0.231_f32),
        ])),
        _ => None,
    }
}

fn metal_diffuse_noise_color2(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        3 => metal_color(METAL_COPPER),
        5 => metal_color(METAL_PATINA),
        _ => None,
    }
}

/// `f32(patina) * 0.6 + 0.21`, entirely in single precision.
#[allow(clippy::cast_possible_truncation)]
fn metal_diffuse_noise_threshold_high(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    let p = i.float("patina")? as f32;
    matches!(t, 3 | 5).then_some(())?;
    f(p * 0.6_f32 + 0.21_f32)
}

/// `f64(f32(patina)) * 0.6 + 0.2`, in double precision.
#[allow(clippy::cast_possible_truncation)]
fn metal_diffuse_noise_threshold_low(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    let p = i.float("patina")? as f32;
    matches!(t, 3 | 5).then_some(())?;
    Some(Value::Float(f64::from(p) * 0.6 + 0.2))
}

fn metal_noise_type_one(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_type(i)?;
    Some(Value::Int(1))
}

fn metal_diffuse_noise_color1_noise_color1(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        3 => metal_color(METAL_COPPER),
        5 => metal_color(METAL_PATINA),
        _ => None,
    }
}

fn metal_diffuse_noise_color1_noise_color2(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        3 => metal_color([
            0x3fe9_f141_205b_c01b,
            0x3fd6_1b08_9a02_7526,
            0x3fc9_e83e_425a_ee64,
        ]),
        5 => metal_color([
            0x3fdd_013a_92a3_0553,
            0x3fd5_42c3_c9ee_cbfb,
            0x3fd0_432c_a57a_786d,
        ]),
        _ => None,
    }
}

fn metal_diffuse_noise_color1_noise_size(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_type(i)?;
    Some(Value::Float(2.0))
}

fn metal_diffuse_noise_color1_noise_threshold_high(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_type(i)?;
    f(0.61)
}

fn metal_diffuse_noise_color1_noise_threshold_low(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_type(i)?;
    f(0.6)
}

fn metal_reflectivity_at_0deg(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    let finish = i.int("finish")?;
    match (t, finish) {
        (0, _) => f(0.4),
        (1, _) | (3 | 6, 2) => f(0.8),
        (2 | 4, _) | (3, 0 | 1) => Some(Value::Float(1.0)),
        (3 | 5, 3) | (6, 0) => f(0.9),
        (5, 0 | 1) => f(0.7),
        (5, 2) => f(0.3),
        (6, 1) => Some(Value::Float(0.75)),
        (6, 3) => f(0.65),
        (7, _) => f(0.85),
        _ => None,
    }
}

fn metal_refl_gloss(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    let finish = i.int("finish")?;
    match (t, finish) {
        (0, 0) => Some(Value::Float(1.0)),
        (0, 1) => f(0.3),
        (0 | 3 | 4 | 6, 2) | (2, 3) => f(0.225),
        (0, 3) => f(0.2),
        (1, _) | (5, 2) => Some(Value::Float(0.25)),
        (2, 0) => f(0.92),
        (2, 1) => Some(Value::Float(0.5)),
        (2, 2) | (3..=6, 3) => f(0.275),
        (3..=6, 0) => f(0.9),
        (3..=5, 1) => f(0.6),
        (6, 1) => f(0.4),
        (7, _) => f(0.15),
        _ => None,
    }
}

const METAL_BRUSHED_RANDOM: &str = "1/Mats/Metals.Ornamental Metals.Aluminum.Brushed.Random.jpg";
const METAL_BRUSH_PATTERN: &str =
    "Mats/Metal/external.dependency/Simple_Metal_Mtl_Brush_pattern.jpg";

fn metal_reflectivity_at_0deg_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        0 | 2 | 4 | 6 if metal_brushed(i) => text("UnifiedBitmap"),
        1 | 3 => text("Noise"),
        7 => text("UnifiedBitmap"),
        _ => None,
    }
}

fn metal_reflectivity_at_0deg_bindings_name(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        0 | 2 | 4 | 6 if metal_brushed(i) => text("reflectivity_at_0deg_UnifiedBitmap_asset"),
        1 | 3 | 5 => text("reflectivity_at_0deg_noise_asset"),
        7 => text("reflectivity_at_0deg_UnifiedBitmap_asset"),
        _ => None,
    }
}

fn metal_refl0_noise_size(i: &Inputs<'_, '_>) -> Option<Value> {
    let t = metal_type(i)?;
    i.int("finish")?;
    match t {
        1 => Some(Value::Float(0.75)),
        3 | 5 => Some(Value::Float(2.0)),
        _ => None,
    }
}

fn metal_refl0_noise_color1(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        1 => grey(0.1),
        3 | 5 => grey(0.0),
        _ => None,
    }
}

fn metal_refl0_noise_color2(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        1 => grey(0.27),
        3 | 5 => grey(1.0),
        _ => None,
    }
}

/// Type 1 gives a fixed threshold; types 3 and 5 `f64(f32(patina)) * 0.6 + offset`.
#[allow(clippy::cast_possible_truncation)]
fn metal_refl0_threshold(i: &Inputs<'_, '_>, fixed: f64, offset: f64) -> Option<Value> {
    let t = metal_type(i)?;
    let p = i.float("patina")? as f32;
    match t {
        1 => Some(Value::Float(fixed)),
        3 | 5 => Some(Value::Float(f64::from(p) * 0.6 + offset)),
        _ => None,
    }
}

fn metal_refl0_noise_threshold_high(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_refl0_threshold(i, f64::from(0.51_f32), 0.21)
}

fn metal_refl0_noise_threshold_low(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_refl0_threshold(i, 0.5, 0.2)
}

fn metal_refl0_noise_type(i: &Inputs<'_, '_>) -> Option<Value> {
    matches!(metal_type(i)?, 1 | 3 | 5).then_some(Value::Int(1))
}

fn metal_refl0_bitmap(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        0 | 2 | 4 if metal_brushed(i) => text(METAL_BRUSHED_RANDOM),
        5 => text(METAL_BRUSHED_RANDOM),
        6 if metal_brushed(i) => text(METAL_BRUSH_PATTERN),
        7 => text(METAL_BRUSH_PATTERN),
        _ => None,
    }
}

fn metal_refl0_bitmap_brightness(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        0 if metal_brushed(i) => f(0.3),
        7 => f(0.6),
        _ => None,
    }
}

fn metal_refl0_bitmap_invert(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        0 | 2 | 4 | 6 if metal_brushed(i) => Some(Value::Bool(true)),
        7 => Some(Value::Bool(true)),
        _ => None,
    }
}

fn metal_refl0_bitmap_u_scale(i: &Inputs<'_, '_>) -> Option<Value> {
    match metal_type(i)? {
        0 | 2 | 4 | 6 if metal_brushed(i) => Some(Value::Float(20.0)),
        7 => Some(Value::Float(24.0)),
        _ => None,
    }
}

/// The noise colours' bitmaps exist for brushed copper or patina (colour 1) and brushed
/// patina (colour 2).
fn metal_noise_bitmap(i: &Inputs<'_, '_>, second: bool) -> Option<()> {
    let t = metal_type(i)?;
    let ok = if second { t == 5 } else { matches!(t, 3 | 5) };
    (ok && metal_brushed(i)).then_some(())
}

fn metal_noise_color1_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, false)?;
    text("UnifiedBitmap")
}

fn metal_noise_color2_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, true)?;
    text("UnifiedBitmap")
}

fn metal_noise_color1_bitmap(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, false)?;
    text(METAL_BRUSHED_RANDOM)
}

fn metal_noise_color2_bitmap(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, true)?;
    text(METAL_BRUSHED_RANDOM)
}

/// Brushed patina only, for both colours.
fn metal_noise_color1_brightness(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, true)?;
    f(0.2)
}

fn metal_noise_color2_brightness(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, true)?;
    Some(Value::Float(1.0))
}

/// The reference writes the double 90.0 here.
fn metal_noise_color1_invert(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, false)?;
    Some(Value::Float(90.0))
}

fn metal_noise_color2_invert(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, true)?;
    Some(Value::Float(90.0))
}

fn metal_noise_color1_u_scale(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, false)?;
    Some(Value::Float(15.0))
}

fn metal_noise_color2_u_scale(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_noise_bitmap(i, true)?;
    Some(Value::Float(15.0))
}

// Bump map, by `pattern`: 1 gradient, 2 diamond plate, 3 checker plate, 4 custom.

fn metal_bump_map_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_type(i)?;
    match i.int("pattern")? {
        1 => text("Gradient"),
        2 | 3 => text("UnifiedBitmap"),
        _ => None,
    }
}

fn metal_bump_map_asset_bindings(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_type(i)?;
    match i.int("pattern")? {
        1 => text("bump_map_gradient"),
        2 | 3 => text("bump_map_unifiedbitmap"),
        _ => None,
    }
}

fn metal_bump_map_property_name(i: &Inputs<'_, '_>) -> Option<Value> {
    (i.int("pattern")? == 4).then(|| Value::Text("metal_pattern_shader".into()))
}

fn metal_gradient(i: &Inputs<'_, '_>) -> Option<()> {
    (i.int("pattern")? == 1).then_some(())
}

fn metal_bump_map_gradient_type(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_gradient(i)?;
    Some(Value::Int(1))
}

fn metal_bump_map_gradient_uv_scale(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_gradient(i)?;
    Some(Value::Float(1.0))
}

fn metal_bump_map_gradient_position(i: &Inputs<'_, '_>) -> Option<Value> {
    i.value("pattern_scale")?;
    metal_gradient(i)?;
    Some(Value::Floats3([1.0, 0.5, 0.0]))
}

/// `numerator / f64(f32(pattern_scale))`, in inches.
#[allow(clippy::cast_possible_truncation)]
fn metal_pattern_scale(i: &Inputs<'_, '_>, numerator: f64) -> Option<Value> {
    let s = i.float("pattern_scale")? as f32;
    Some(Value::Measured(numerator / f64::from(s), Unit::Inch))
}

fn metal_bump_map_gradient_scale(i: &Inputs<'_, '_>) -> Option<Value> {
    let scale = metal_pattern_scale(i, 2.0)?;
    metal_gradient(i)?;
    Some(scale)
}

fn metal_bump_map_bitmap(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_type(i)?;
    match i.int("pattern")? {
        2 => text("Mats/Metal/external.dependency/Simple_Metal_Mtl_DiamondPlate_pattern.jpg"),
        3 => text("Mats/Metal/external.dependency/Simple_Metal_Mtl_CheckerPlate_pattern.jpg"),
        _ => None,
    }
}

fn metal_bump_map_bitmap_brightness(i: &Inputs<'_, '_>) -> Option<Value> {
    (metal_type(i)? == 3).then_some(())?;
    f(0.86)
}

fn metal_bump_map_bitmap_scale(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_type(i)?;
    let pattern = i.int("pattern")?;
    let scale = metal_pattern_scale(i, 20.0)?;
    matches!(pattern, 2 | 3).then_some(scale)
}

// Cut-out, by `perforations`: 1 staggered circles, 2 straight circles, 3 staggered
// squares, 4 grecian, 5 cloverleaf, 6 hexagons, 7 custom.

fn metal_perforated(i: &Inputs<'_, '_>) -> Option<i64> {
    i.int("perforations").filter(|p| (1..=6).contains(p))
}

fn metal_cutout_asset_name(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_perforated(i)?;
    text("UnifiedBitmap")
}

fn metal_cutout_asset_bindings(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_perforated(i)?;
    text("cutout_opacity_unifiedbitmap")
}

fn metal_cutout_property_name(i: &Inputs<'_, '_>) -> Option<Value> {
    (i.int("perforations")? == 7).then(|| Value::Text("metal_perforations_shader".into()))
}

/// The x86 `cvttss2si`: truncation, with NaN and out-of-range values giving `i32::MIN`.
#[allow(clippy::cast_possible_truncation)]
fn cvttss2si(x: f32) -> i32 {
    if x.is_nan() || !(-2_147_483_648.0..2_147_483_648.0).contains(&x) {
        i32::MIN
    } else {
        x as i32
    }
}

/// The pattern image, numbered by size (two digits, 1 to 20); the cloverleaf has one image.
#[allow(clippy::cast_possible_truncation)]
fn metal_cutout_bitmap(i: &Inputs<'_, '_>) -> Option<Value> {
    let p = metal_perforated(i)?;
    let size = i.float("perforations_size")? as f32;
    let name = [
        "StaggeredCircles",
        "StraightCircles",
        "StaggeredSquares",
        "Grecian",
        "Cloverleaf",
        "Hexagons",
    ][usize::try_from(p - 1).ok()?];
    let mut file = format!("Mats/Metal/external.dependency/Simple_Metal_Mtl_{name}_Pattern");
    if p != 5 {
        let n = if p == 3 {
            cvttss2si((size + size + 1.0).ln() * 10.0 + 0.5)
        } else {
            cvttss2si(size.powf(0.2) * 10.0 + 0.5).wrapping_add(5)
        };
        file.push_str(&format!("{:02}", n.clamp(1, 20)));
    }
    file.push_str(".png");
    text(&file)
}

/// Twice the size, plus 0.4 for patterns 2, 3, 4 and 6; single precision.
#[allow(clippy::cast_possible_truncation)]
fn metal_cutout_scale(i: &Inputs<'_, '_>, y: bool) -> Option<Value> {
    let p = i.int("perforations")?;
    let size = i.float("perforations_size")? as f32;
    metal_perforated(i)?;
    let twice = size + size;
    let s = if matches!(p, 1 | 5) {
        twice
    } else {
        twice + 0.4_f32
    };
    let s = if y && p == 5 { s * 1.15_f32 } else { s };
    Some(Value::Measured(f64::from(s), Unit::Inch))
}

fn metal_cutout_scale_x(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_cutout_scale(i, false)
}

fn metal_cutout_scale_y(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_cutout_scale(i, true)
}

/// `(s * 0.5) * centre`, plus `s * 0.25` for patterns 2, 3, 4 and 6, where
/// `s = 2 * size + 0.4`; other perforation values give 0, as does the cloverleaf's y.
/// Single precision.
#[allow(clippy::cast_possible_truncation)]
fn metal_cutout_offset(i: &Inputs<'_, '_>, y: bool) -> Option<Value> {
    let p = i.int("perforations")?;
    let size = i.float("perforations_size")? as f32;
    let centre = i.float("perforations_center")? as f32;
    let s = size + size + 0.4_f32;
    let v = match p {
        1 | 5 => s * 0.5 * centre,
        2 | 3 | 4 | 6 => s * 0.5 * centre + s * 0.25,
        _ => 0.0,
    };
    let v = if y && p == 5 { 0.0 } else { f64::from(v) };
    Some(Value::Measured(v, Unit::Inch))
}

fn metal_cutout_offset_x(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_cutout_offset(i, false)
}

fn metal_cutout_offset_y(i: &Inputs<'_, '_>) -> Option<Value> {
    metal_cutout_offset(i, true)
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
    ("MetalDiffuseColor", metal_diffuse_color),
    ("MetalReflectivityAt0Deg", metal_reflectivity_at_0deg),
    ("MetalReflGloss", metal_refl_gloss),
    ("MetalIsMetal", metal_is_metal),
    ("MetalDiffuseAssetName", metal_noise_asset_name),
    (
        "MetalDiffuseAssetBindingsName",
        metal_diffuse_asset_bindings,
    ),
    ("MetalDiffuseNoiseSize", metal_diffuse_noise_size),
    ("MetalDiffuseNoiseColor1", metal_diffuse_noise_color1),
    ("MetalDiffuseNoiseColor2", metal_diffuse_noise_color2),
    (
        "MetalDiffuseNoiseThresholdLow",
        metal_diffuse_noise_threshold_low,
    ),
    (
        "MetalDiffuseNoiseThresholdHigh",
        metal_diffuse_noise_threshold_high,
    ),
    ("MetalDiffuseNoiseType", metal_noise_type_one),
    ("MetalDiffuseNoiseColor1AssetName", metal_noise_asset_name),
    (
        "MetalDiffuseNoiseColor1AssetBindingsName",
        metal_diffuse_noise_color1_asset_bindings,
    ),
    (
        "MetalDiffuseNoiseColor1NoiseSize",
        metal_diffuse_noise_color1_noise_size,
    ),
    (
        "MetalDiffuseNoiseColor1NoiseColor1",
        metal_diffuse_noise_color1_noise_color1,
    ),
    (
        "MetalDiffuseNoiseColor1NoiseColor2",
        metal_diffuse_noise_color1_noise_color2,
    ),
    (
        "MetalDiffuseNoiseColor1NoiseThresholdLow",
        metal_diffuse_noise_color1_noise_threshold_low,
    ),
    (
        "MetalDiffuseNoiseColor1NoiseThresholdHigh",
        metal_diffuse_noise_color1_noise_threshold_high,
    ),
    ("MetalDiffuseNoiseColor1NoiseType", metal_noise_type_one),
    (
        "MetalReflectivityAt0DegAssetName",
        metal_reflectivity_at_0deg_asset_name,
    ),
    (
        "MetalReflectivityAt0DegBindingsName",
        metal_reflectivity_at_0deg_bindings_name,
    ),
    ("MetalReflectivityAt0DegNoiseSize", metal_refl0_noise_size),
    (
        "MetalReflectivityAt0DegNoiseColor1",
        metal_refl0_noise_color1,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor2",
        metal_refl0_noise_color2,
    ),
    (
        "MetalReflectivityAt0DegNoiseThresholdLow",
        metal_refl0_noise_threshold_low,
    ),
    (
        "MetalReflectivityAt0DegNoiseThresholdHigh",
        metal_refl0_noise_threshold_high,
    ),
    ("MetalReflectivityAt0DegNoiseType", metal_refl0_noise_type),
    (
        "MetalReflectivityAt0DegUnifiedbitmapBitmap",
        metal_refl0_bitmap,
    ),
    (
        "MetalReflectivityAt0DegUnifiedbitmapInvert",
        metal_refl0_bitmap_invert,
    ),
    (
        "MetalReflectivityAt0DegUnifiedbitmapUScale",
        metal_refl0_bitmap_u_scale,
    ),
    (
        "MetalReflectivityAt0DegUnifiedbitmapBrightness",
        metal_refl0_bitmap_brightness,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor1AssetName",
        metal_noise_color1_asset_name,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor1UnifiedbitmapBitmap",
        metal_noise_color1_bitmap,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor1UnifiedbitmapInvert",
        metal_noise_color1_invert,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor1UnifiedbitmapUScale",
        metal_noise_color1_u_scale,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor1UnifiedbitmapBrightness",
        metal_noise_color1_brightness,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor2AssetName",
        metal_noise_color2_asset_name,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor2UnifiedbitmapBitmap",
        metal_noise_color2_bitmap,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor2UnifiedbitmapInvert",
        metal_noise_color2_invert,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor2UnifiedbitmapUScale",
        metal_noise_color2_u_scale,
    ),
    (
        "MetalReflectivityAt0DegNoiseColor2UnifiedbitmapBrightness",
        metal_noise_color2_brightness,
    ),
    ("MetalCutoutOpacityAssetName", metal_cutout_asset_name),
    (
        "MetalCutoutOpacityAssetBindingsName",
        metal_cutout_asset_bindings,
    ),
    (
        "MetalCutoutOpacityAssetPropertyName",
        metal_cutout_property_name,
    ),
    ("MetalCutoutOpacityUnifiedBitmap", metal_cutout_bitmap),
    (
        "MetalCutoutOpacityUnifiedBitmapRealWorldScaleX",
        metal_cutout_scale_x,
    ),
    (
        "MetalCutoutOpacityUnifiedBitmapRealWorldScaleY",
        metal_cutout_scale_y,
    ),
    (
        "MetalCutoutOpacityUnifiedBitmapRealWorldOffsetX",
        metal_cutout_offset_x,
    ),
    (
        "MetalCutoutOpacityUnifiedBitmapRealWorldOffsetY",
        metal_cutout_offset_y,
    ),
    ("MetalBumpMapAssetName", metal_bump_map_asset_name),
    (
        "MetalBumpMapAssetBindingsName",
        metal_bump_map_asset_bindings,
    ),
    (
        "MetalBumpMapAssetPropertyName",
        metal_bump_map_property_name,
    ),
    ("MetalBumpMapUnifiedBitmap", metal_bump_map_bitmap),
    (
        "MetalBumpMapUnifiedBitmapRealWorldScaleX",
        metal_bump_map_bitmap_scale,
    ),
    (
        "MetalBumpMapUnifiedBitmapRealWorldScaleY",
        metal_bump_map_bitmap_scale,
    ),
    (
        "MetalBumpMapUnifiedBitmapBrightness",
        metal_bump_map_bitmap_brightness,
    ),
    ("MetalBumpMapGradientType", metal_bump_map_gradient_type),
    (
        "MetalBumpMapGradientUVScale",
        metal_bump_map_gradient_uv_scale,
    ),
    (
        "MetalBumpMapGradientRealWorldScaleX",
        metal_bump_map_gradient_scale,
    ),
    (
        "MetalBumpMapGradientRealWorldScaleY",
        metal_bump_map_gradient_scale,
    ),
    (
        "MetalBumpMapGradientPosition",
        metal_bump_map_gradient_position,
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
