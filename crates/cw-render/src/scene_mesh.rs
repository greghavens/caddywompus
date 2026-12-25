//! The triangle meshes a render scene is built from.
//!
//! A local render meshes every body at one level of detail, 13 at every render quality,
//! unless the body asks for a finer one (a body's own level only ever raises it). A level
//! turns into faceting controls from the body's bounding-box diagonal `d`:
//!
//! - surface (chord) tolerance `(1 / 2^level) · d`;
//! - normal tolerance 20° below level 13 and 30° from 13 up;
//! - maximum edge length `0.05 · d` at level 13 exactly, otherwise none;
//! - grid aspect ratio 25 on curved faces.
//!
//! The faceting itself is the translators' B-rep faceter, which honours the chord, normal
//! and edge-length controls; it has no grid, so the aspect ratio is carried but shapes
//! nothing.

use cw_brep::BRepBody;
use cw_translators::atf::model::AtfMesh;
use cw_translators::atf::settings::TessellationSettings;
use cw_translators::tess::tessellate_body;

/// The level of detail a local render meshes bodies at.
pub const RENDER_LEVEL: i32 = 13;

/// The grid aspect ratio a local render hands the faceter for curved faces.
pub const RENDER_ASPECT: f32 = 25.0;

/// The faceting controls of one body at one level of detail.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RenderTolerances {
    /// Chord tolerance, cm.
    pub surface: f64,
    /// Normal tolerance, degrees.
    pub normal_degrees: f64,
    /// Maximum edge length, cm, when the level sets one.
    pub max_edge: Option<f64>,
    /// Grid aspect ratio on curved faces.
    pub grid_aspect: f64,
}

/// The level a body is meshed at: the render's level, or the body's own when that is
/// finer.
#[must_use]
pub fn effective_level(body_level: Option<i32>) -> i32 {
    body_level.map_or(RENDER_LEVEL, |l| l.max(RENDER_LEVEL))
}

/// The faceting controls for a body whose bounding-box diagonal is `diagonal` (cm).
#[must_use]
pub fn tolerances(level: i32, diagonal: f64) -> RenderTolerances {
    let scale = 2f64.powi(level);
    RenderTolerances {
        surface: (1.0 / scale) * diagonal,
        normal_degrees: if level < 13 { 20.0 } else { 30.0 },
        max_edge: (level == 13).then_some(diagonal * 0.05),
        grid_aspect: f64::from(RENDER_ASPECT),
    }
}

/// Meshes `body` for a render at `level`.
///
/// # Errors
/// A face whose surface or edges the faceter cannot evaluate.
pub fn mesh_body(body: &BRepBody, level: i32) -> cw_translators::Result<AtfMesh> {
    let b = body.bounding_box();
    let t = tolerances(level, b.min.distance_to(b.max));
    let settings = TessellationSettings {
        surface_tolerance: t.surface,
        normal_tolerance: t.normal_degrees,
        max_edge_length: t.max_edge.unwrap_or(-1.0),
        grid_aspect_ratio: t.grid_aspect,
        ..TessellationSettings::default()
    };
    tessellate_body(body, &settings)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_render_meshes_at_level_13_unless_a_body_asks_for_finer() {
        assert_eq!(effective_level(None), 13);
        assert_eq!(effective_level(Some(9)), 13);
        assert_eq!(effective_level(Some(15)), 15);
    }

    #[test]
    fn level_13_sets_every_control_from_the_diagonal() {
        let t = tolerances(13, 8192.0);
        assert_eq!(t.surface, 1.0);
        assert_eq!(t.normal_degrees, 30.0);
        assert_eq!(t.max_edge, Some(409.6));
        assert_eq!(t.grid_aspect, 25.0);
    }

    #[test]
    fn other_levels_have_no_edge_limit_and_switch_the_normal_tolerance_at_13() {
        let low = tolerances(12, 4096.0);
        assert_eq!(
            (low.surface, low.normal_degrees, low.max_edge),
            (1.0, 20.0, None)
        );
        let high = tolerances(15, 32768.0);
        assert_eq!(
            (high.surface, high.normal_degrees, high.max_edge),
            (1.0, 30.0, None)
        );
    }
    #[test]
    fn a_cylinder_meshes_within_its_render_tolerances() {
        use cw_brep::TemporaryBRepManager;
        use cw_math::Point3;
        let body = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                2.0,
                Point3::new(0.0, 0.0, 3.0),
                2.0,
            )
            .unwrap();
        let mesh = mesh_body(&body, effective_level(None)).unwrap();
        assert!(!mesh.triangles.is_empty());
        let b = body.bounding_box();
        let t = tolerances(13, b.min.distance_to(b.max));
        for p in &mesh.positions {
            let r = p.x.hypot(p.y);
            let on_side = (r - 2.0).abs() < 1e-9;
            let on_cap = (p.z.abs() < 1e-9 || (p.z - 3.0).abs() < 1e-9) && r <= 2.0 + 1e-9;
            assert!(on_side || on_cap, "{p:?} is off the cylinder");
        }
        // Every side chord stays within the chord tolerance of the circle.
        for tri in &mesh.triangles {
            for k in 0..3 {
                let a = mesh.positions[tri[k] as usize];
                let c = mesh.positions[tri[(k + 1) % 3] as usize];
                let mid_r = ((a.x + c.x) / 2.0).hypot((a.y + c.y) / 2.0);
                let on_side_chord =
                    (a.x.hypot(a.y) - 2.0).abs() < 1e-9 && (c.x.hypot(c.y) - 2.0).abs() < 1e-9;
                if on_side_chord {
                    assert!(2.0 - mid_r <= t.surface + 1e-12, "sag {}", 2.0 - mid_r);
                }
            }
        }
    }
}
