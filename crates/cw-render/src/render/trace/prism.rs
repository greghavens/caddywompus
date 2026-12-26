//! Appearance properties → material shader parameters.
//!
//! The physically based appearances carry their lobe set in `interior_model` (0 opaque,
//! 1 metal, 2 layered, 3 transparent, 4 wood, 5 glazing) and their values under the shader's
//! names without the `u_` prefix: `surface_*` for the shared top surface, `opaque_*`,
//! `metal_*`, `layered_*`, `transparent_*`, `glazing_*` and `wood_*` for the lobes. Colours
//! are stored display-encoded and reach the shaders through a 2.2 power on red, green and
//! blue, whatever their `<name>_colorspace` says; only `opaque_mfp_modifier` (a scale on
//! the mean free path, not a colour) is passed as stored. Lengths are stored in
//! millimetres and the renderer works in centimetres.

use std::f32::consts::PI;

use super::bsdf::Ndf;
use super::material::{
    Color, Glazing, Layered, MapSlot, Material, Metal, NormalMap, Opaque, Scalar, Surface,
    Transparent,
};
use super::vec::V3;
use super::wood::{Profile, WoodParams};

/// A property value.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// A number.
    Float(f64),
    /// An integer or choice.
    Int(i64),
    /// A flag.
    Bool(bool),
    /// A colour (r, g, b, a).
    Color([f64; 4]),
    /// Several numbers (matrices, profiles).
    Floats(Vec<f64>),
}

/// Where the converter reads an appearance's properties.
///
/// A normal-map slot `<id>` (`surface_normal`, `layered_normal`) also answers `<id>_type`
/// (0 height map, 1 normal map), `<id>_depth` (height-map depth) and `<id>_scale` (normal
/// scale) from its connected bump texture.
pub trait Properties {
    /// The value of a property.
    fn value(&self, id: &str) -> Option<Value>;
    /// The texture connected to a property, ready to sample.
    fn map(&self, id: &str) -> Option<MapSlot>;
}

/// A stored colour component to the linear value the shaders take.
#[must_use]
pub fn decode_component(c: f64) -> f64 {
    c.powf(2.2)
}

/// The colour properties passed to the shaders as stored.
const UNENCODED_COLORS: [&str; 1] = ["opaque_mfp_modifier"];

struct Reader<'a> {
    p: &'a dyn Properties,
}

impl Reader<'_> {
    fn f(&self, id: &str, default: f32) -> f32 {
        #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        match self.p.value(id) {
            Some(Value::Float(v)) => v as f32,
            Some(Value::Int(v)) => v as f32,
            Some(Value::Floats(v)) if !v.is_empty() => v[0] as f32,
            _ => default,
        }
    }

    fn i(&self, id: &str, default: i64) -> i64 {
        #[allow(clippy::cast_possible_truncation)]
        match self.p.value(id) {
            Some(Value::Int(v)) => v,
            Some(Value::Float(v)) => v as i64,
            Some(Value::Bool(b)) => i64::from(b),
            _ => default,
        }
    }

    fn b(&self, id: &str, default: bool) -> bool {
        match self.p.value(id) {
            Some(Value::Bool(b)) => b,
            Some(Value::Int(v)) => v != 0,
            _ => default,
        }
    }

    fn rgb(&self, id: &str, default: V3) -> V3 {
        let Some(Value::Color(c)) = self.p.value(id) else {
            return default;
        };
        let rgb = if UNENCODED_COLORS.contains(&id) {
            [c[0], c[1], c[2]]
        } else {
            [c[0], c[1], c[2]].map(decode_component)
        };
        // Computed in double precision and stored single, as the scene carries them.
        #[allow(clippy::cast_possible_truncation)]
        V3::new(rgb[0] as f32, rgb[1] as f32, rgb[2] as f32)
    }

    fn color(&self, id: &str, default: V3) -> Color {
        Color {
            value: self.rgb(id, default),
            map: self.p.map(id),
        }
    }

    fn scalar(&self, id: &str, default: f32) -> Scalar {
        Scalar {
            value: self.f(id, default),
            map: self.p.map(id),
        }
    }

    fn normal_map(&self, id: &str) -> Option<NormalMap> {
        let map = self.p.map(id)?;
        let is_gradient = self.i(&format!("{id}_type"), 1) == 0;
        let depth = self.f(&format!("{id}_depth"), 1.0);
        Some(NormalMap {
            map,
            is_gradient,
            gradient_factors: [depth, depth],
            scale: self.f(&format!("{id}_scale"), 1.0),
        })
    }

    fn surface(&self) -> Surface {
        Surface {
            albedo: self.color("surface_albedo", V3::ONE),
            normal_map: self.normal_map("surface_normal"),
            cutout: self.p.map("surface_cutout"),
            roughness: self.scalar("surface_roughness", 0.2),
            anisotropy: self.scalar("surface_anisotropy", 0.0),
            rotation: {
                // Stored in degrees; the shader takes radians.
                let mut s = self.scalar("surface_rotation", 0.0);
                s.value = s.value.to_radians();
                s
            },
            ndf: Ndf::from_type(i32::try_from(self.i("surface_ndf_type", 1)).unwrap_or(1)),
            bump_adjust: false,
        }
    }

    fn profile(&self, prefix: &str, freq: f32, weight: f32) -> Profile {
        let enabled = self.b(&format!("{prefix}_enable"), false);
        let count = usize::try_from(self.i(&format!("{prefix}_band_count"), 1)).unwrap_or(1);
        let freqs = match self.p.value(&format!("{prefix}_frequencies")) {
            Some(Value::Floats(v)) => v,
            _ => vec![f64::from(freq)],
        };
        let weights = match self.p.value(&format!("{prefix}_weights")) {
            Some(Value::Floats(v)) => v,
            _ => vec![f64::from(weight)],
        };
        #[allow(clippy::cast_possible_truncation)]
        let bands = (0..count.min(16))
            .map(|k| {
                (
                    freqs.get(k).copied().unwrap_or(0.0) as f32,
                    weights.get(k).copied().unwrap_or(0.0) as f32,
                )
            })
            .collect();
        Profile { enabled, bands }
    }

    fn matrix(&self, id: &str) -> Option<[f32; 16]> {
        match self.p.value(id) {
            Some(Value::Floats(v)) if v.len() == 16 => {
                let mut m = [0.0f32; 16];
                for (o, x) in m.iter_mut().zip(&v) {
                    #[allow(clippy::cast_possible_truncation)]
                    let f = *x as f32;
                    *o = f;
                }
                Some(m)
            }
            _ => None,
        }
    }
}

/// The material of an appearance; `None` for an `interior_model` the renderer does not know.
#[must_use]
pub fn material(p: &dyn Properties) -> Option<Material> {
    let r = Reader { p };
    let surface = r.surface();
    Some(match r.i("interior_model", 0) {
        0 => Material::Opaque(Opaque {
            surface,
            albedo: r.color("opaque_albedo", V3::ZERO),
            f0: r.scalar("opaque_f0", 0.04),
            translucency: r.b("opaque_translucency", false).then(|| {
                // Millimetres to centimetres.
                (
                    r.f("opaque_mfp", 0.5) / 10.0,
                    r.color("opaque_mfp_modifier", V3::ONE),
                )
            }),
            emission: r.b("opaque_emission", false).then(|| {
                (
                    r.f("opaque_luminance", 0.0),
                    r.color("opaque_luminance_modifier", V3::ONE),
                )
            }),
        }),
        1 => Material::Metal(Metal {
            surface,
            f0: r.color("metal_f0", V3::ZERO),
        }),
        2 => Material::Layered(Layered {
            surface,
            diffuse: r.color("layered_diffuse", V3::ZERO),
            bottom_f0: r.color("layered_bottom_f0", V3::ZERO),
            f0: r.scalar("layered_f0", 0.0),
            roughness: r.scalar("layered_roughness", 0.0),
            // A bitmap linked to the fraction is not sampled: the renderer gives the
            // fraction-0 result whatever the bitmap and the stored value hold.
            fraction: if r.p.map("layered_fraction").is_some() {
                0.0
            } else {
                r.f("layered_fraction", 0.0)
            },
            ndf: Ndf::from_type(i32::try_from(r.i("layered_ndf_type", 1)).unwrap_or(1)),
            normal_map: r.normal_map("layered_normal"),
            anisotropy: r.scalar("layered_anisotropy", 0.0),
            rotation: {
                let mut s = r.scalar("layered_rotation", 0.0);
                s.value = s.value.to_radians();
                s
            },
        }),
        3 => {
            let color = r.rgb("transparent_color", V3::ONE);
            // The colour is what remains after the distance (mm → cm).
            let distance = (r.f("transparent_distance", 1000.0) / 10.0).max(1.0e-6);
            let absorption = color.map(|c| -(c.clamp(1.0e-6, 1.0)).ln() / distance);
            Material::Transparent(Transparent {
                surface,
                ior: r.f("transparent_ior", 1.5),
                absorption,
            })
        }
        4 => {
            let mut w = WoodParams {
                surface,
                ..WoodParams::default()
            };
            if let Some(m) = r.matrix("wood_virtual_tree_transform") {
                w.tree_transform = m;
            }
            if let Some(m) = r.matrix("wood_inverse_virtual_tree_direction_transform") {
                w.inverse_tree_direction_transform = m;
            }
            w.ring_thickness = r.f("wood_ring_thickness", w.ring_thickness);
            w.latewood_ratio = r.f("wood_latewood_ratio", w.latewood_ratio);
            w.earlywood_sharpness = r.f("wood_earlywood_sharpness", w.earlywood_sharpness);
            w.latewood_sharpness = r.f("wood_latewood_sharpness", w.latewood_sharpness);
            w.early_color = r.rgb("wood_early_color", w.early_color);
            w.late_color_power = r.f("wood_late_color_power", w.late_color_power);
            w.secondary_color_power = r.f("wood_secondary_color_power", w.secondary_color_power);
            if r.b("wood_use_manual_late_color", false) {
                w.manual_late_color = Some(r.rgb("wood_manual_late_color", w.early_color));
            }
            w.use_pores = r.b("wood_use_pores", false);
            w.pore_type = i32::try_from(r.i("wood_pore_type", 0)).unwrap_or(0);
            w.pore_cell_dim = r.f("wood_pore_cell_dim", w.pore_cell_dim);
            w.pore_radius = r.f("wood_pore_radius", w.pore_radius);
            w.pore_color_power = r.f("wood_pore_color_power", w.pore_color_power);
            w.pore_depth = r.f("wood_pore_depth", w.pore_depth);
            w.use_rays = r.b("wood_use_rays", false);
            w.ray_color_power = r.f("wood_ray_color_power", w.ray_color_power);
            w.ray_seg_length_z = r.f("wood_ray_seg_length_z", w.ray_seg_length_z);
            w.ray_num_slices = i32::try_from(r.i("wood_ray_num_slices", 30)).unwrap_or(30);
            w.ray_ellipse_radius_x = r.f("wood_ray_ellipse_radius_x", w.ray_ellipse_radius_x);
            w.ray_ellipse_z2x = r.f("wood_ray_ellipse_z2x", w.ray_ellipse_z2x);
            w.fiber_roughness = r.f("wood_fiber_roughness", w.fiber_roughness);
            w.diffuse_lobe_weight = r.f("wood_diffuse_lobe_weight", w.diffuse_lobe_weight);
            if r.b("wood_use_latewood_bump", false) {
                w.latewood_bump = Some(r.f("wood_latewood_bump_depth", 0.02));
            }
            if r.b("wood_use_groove_roughness", false) {
                w.groove_roughness = Some(r.f("wood_groove_roughness", 0.5));
            }
            w.curly_enabled = r.b("wood_curly_distortion_enable", false);
            w.curly_map = p.map("wood_curly_distortion");
            w.curly_scale = r.f("wood_curly_distortion_scale", w.curly_scale);
            w.fiber_perlin = r.profile("wood_fiber_perlin", 0.5, 0.2);
            w.fiber_perlin_scale_z = r.f("wood_fiber_perlin_scale_z", w.fiber_perlin_scale_z);
            w.fiber_cosine = r.profile("wood_fiber_cosine", 1.0 / (2.0 * PI), 0.1);
            w.growth_perlin = r.profile("wood_growth_perlin", 2.0, 0.5);
            w.diffuse_perlin = r.profile("wood_diffuse_perlin", 10.0, 0.5);
            w.diffuse_perlin_scale_z = r.f("wood_diffuse_perlin_scale_z", w.diffuse_perlin_scale_z);
            w.secondary_perlin = r.profile("wood_secondary_perlin", 10.0, 0.5);
            w.secondary_perlin_scale_z =
                r.f("wood_secondary_perlin_scale_z", w.secondary_perlin_scale_z);
            w.earlycolor_perlin = r.profile("wood_earlycolor_perlin", 1.0 / 12.0, 0.5);
            w.latecolor_perlin = r.profile("wood_latecolor_perlin", 1.0 / 12.0, 0.5);
            Material::Wood(Box::new(w))
        }
        5 => Material::Glazing(Glazing {
            surface,
            transmission_color: r.color("glazing_transmission_color", V3::ONE),
            transmission_roughness: r.scalar("glazing_transmission_roughness", 0.2),
            f0: r.color("glazing_f0", V3::ZERO),
            backface_culling: r.b("glazing_backface_culling", true),
        }),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::super::material::Texture;
    use super::*;
    use std::collections::HashMap;
    use std::sync::Arc;

    struct Map(HashMap<&'static str, Value>);
    impl Properties for Map {
        fn value(&self, id: &str) -> Option<Value> {
            self.0.get(id).cloned()
        }
        fn map(&self, _: &str) -> Option<MapSlot> {
            None
        }
    }

    struct Linked(HashMap<&'static str, Value>, &'static str);
    impl Properties for Linked {
        fn value(&self, id: &str) -> Option<Value> {
            self.0.get(id).cloned()
        }
        fn map(&self, id: &str) -> Option<MapSlot> {
            (id == self.1).then(|| MapSlot::plain(Arc::new(Texture::constant([0.5; 4]))))
        }
    }

    #[test]
    fn a_linked_layer_fraction_renders_as_fraction_zero() {
        // Layered boxes rendered with a uniform fraction bitmap linked came out as the
        // fraction-0 box, for bitmaps of 128 and 240 and stored fractions 0 to 1.
        let props = HashMap::from([
            ("interior_model", Value::Int(2)),
            ("layered_fraction", Value::Float(0.75)),
        ]);
        let Some(Material::Layered(l)) = material(&Linked(props.clone(), "layered_fraction"))
        else {
            panic!("not layered");
        };
        assert_eq!(l.fraction, 0.0);
        let Some(Material::Layered(l)) = material(&Linked(props, "none")) else {
            panic!("not layered");
        };
        assert!((l.fraction - 0.75).abs() < 1.0e-6);
    }

    #[test]
    fn satin_steel_f0_is_decoded_as_the_scene_carries_it() {
        let p = Map(HashMap::from([
            ("interior_model", Value::Int(1)),
            (
                "metal_f0",
                Value::Color([0.626_209_681_225, 0.626_209_681_225, 0.626_209_681_225, 1.0]),
            ),
            ("metal_f0_colorspace", Value::Int(1)),
            ("surface_roughness", Value::Float(0.2646)),
        ]));
        let Some(Material::Metal(m)) = material(&p) else {
            panic!("not a metal");
        };
        // The scene carries 0.357095 for the library's 0.626209681225.
        assert!((m.f0.value.x - 0.357_095).abs() < 1.0e-6);
        assert!((m.surface.roughness.value - 0.2646).abs() < 1.0e-6);
    }

    #[test]
    fn colorspace_is_ignored_and_the_mfp_modifier_passes_as_stored() {
        let p = Map(HashMap::from([
            ("interior_model", Value::Int(0)),
            ("opaque_albedo", Value::Color([0.5, 0.5, 0.5, 1.0])),
            ("opaque_albedo_colorspace", Value::Int(2)),
            ("opaque_translucency", Value::Bool(true)),
            ("opaque_mfp_modifier", Value::Color([0.5, 0.25, 1.0, 1.0])),
        ]));
        let Some(Material::Opaque(o)) = material(&p) else {
            panic!("not opaque");
        };
        assert!((o.albedo.value.x - 0.5f32.powf(2.2)).abs() < 1.0e-6);
        let (_, modifier) = o.translucency.expect("translucent");
        assert_eq!(modifier.value, V3::new(0.5, 0.25, 1.0));
    }

    #[test]
    fn transparent_absorption_from_colour_and_distance() {
        let p = Map(HashMap::from([
            ("interior_model", Value::Int(3)),
            ("transparent_color", Value::Color([1.0, 1.0, 1.0, 1.0])),
            ("transparent_distance", Value::Float(10.0)),
        ]));
        let Some(Material::Transparent(t)) = material(&p) else {
            panic!("not transparent");
        };
        assert!(t.absorption.x.abs() < 1.0e-5);
        assert_eq!(t.ior, 1.5);
    }
}
