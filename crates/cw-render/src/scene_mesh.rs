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
//! The faceting is the kernel's own per-face faceter ([`cw_brep::facet::face`]): each face
//! gridded, triangulated near its boundary and flipped, faces unwelded (a 4 × 3 × 2 box
//! renders as 1584 triangles on 938 vertices). A body with a face that needs a stage of
//! that faceter not yet ported (a spline face's grid, say) is meshed whole by the
//! translators' B-rep faceter instead, which honours the chord, normal and edge-length
//! controls but has no grid.

use cw_brep::BRepBody;
use cw_brep::facet::face::{FaceMesh, FaceSettings, facet_body};
use cw_translators::atf::model::AtfMesh;
use cw_translators::atf::settings::TessellationSettings;
use cw_translators::tess::tessellate_body;

use crate::render::trace::material::Material;
use crate::render::trace::scene::{Background, Camera, Environment, Light, Mesh, Scene};
use crate::render::trace::tonemap::ToneMap;
use crate::render::trace::vec::V3;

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
    let face_settings = FaceSettings {
        surface_tol: t.surface,
        normal_tol: t.normal_degrees,
        max_edge_length: t.max_edge.unwrap_or(0.0),
        grid_aspect_ratio: t.grid_aspect,
    };
    if let Ok(faces) = facet_body(body, &face_settings) {
        return Ok(join_faces(&faces));
    }
    let settings = TessellationSettings {
        surface_tolerance: t.surface,
        normal_tolerance: t.normal_degrees,
        max_edge_length: t.max_edge.unwrap_or(-1.0),
        grid_aspect_ratio: t.grid_aspect,
        ..TessellationSettings::default()
    };
    tessellate_body(body, &settings)
}

/// The faces' meshes as one mesh, unwelded, each triangle tagged with its face.
fn join_faces(faces: &[FaceMesh]) -> AtfMesh {
    let mut m = AtfMesh::default();
    for (k, f) in faces.iter().enumerate() {
        let base = u32::try_from(m.positions.len()).unwrap_or(u32::MAX);
        m.positions.extend_from_slice(&f.positions);
        m.normals.extend_from_slice(&f.normals);
        m.uvs.extend(f.uvs.iter().map(|p| [p.x, p.y]));
        m.triangles
            .extend(f.triangles.iter().map(|t| t.map(|i| base + i)));
        let face = u32::try_from(k).unwrap_or(u32::MAX);
        m.face_segments.extend(f.triangles.iter().map(|_| face));
    }
    m
}

/// A body's render mesh in the tracer's form, with material `material`: positions and the
/// faceter's per-vertex normals narrowed to single precision.
///
/// # Errors
/// A face the faceter cannot evaluate.
pub fn trace_mesh(body: &BRepBody, level: i32, material: usize) -> cw_translators::Result<Mesh> {
    let m = mesh_body(body, level)?;
    #[allow(clippy::cast_possible_truncation)]
    let v = |x: f64, y: f64, z: f64| V3::new(x as f32, y as f32, z as f32);
    let positions = m.positions.iter().map(|p| v(p.x, p.y, p.z)).collect();
    let normals = if m.normals.len() == m.positions.len() {
        m.normals.iter().map(|n| v(n.x, n.y, n.z)).collect()
    } else {
        Vec::new()
    };
    // Texture coordinates are the faces' own surface parameters (cm).
    #[allow(clippy::cast_possible_truncation)]
    let uvs = m.uvs.iter().map(|p| [p[0] as f32, p[1] as f32]).collect();
    Ok(Mesh {
        positions,
        normals,
        uv_sets: if m.uvs.len() == m.positions.len() {
            vec![uvs]
        } else {
            Vec::new()
        },
        indices: m.triangles,
        material,
        ..Mesh::default()
    })
}

/// One body of a render: its B-rep, its own level of detail if it asks for one, and its
/// material.
#[derive(Debug)]
pub struct SceneBody<'a> {
    /// The body.
    pub body: &'a BRepBody,
    /// The body's own level of detail, if any.
    pub level: Option<i32>,
    /// The body's material.
    pub material: Material,
}

/// Builds the tracer scene of `bodies`, each meshed at its effective level with its own
/// material, under the given camera, environment, background, lights and tone mapper.
///
/// # Errors
/// A face the faceter cannot evaluate.
pub fn build_scene(
    bodies: Vec<SceneBody<'_>>,
    camera: Camera,
    environment: Environment,
    background: Background,
    lights: Vec<Light>,
    tone: ToneMap,
) -> cw_translators::Result<Scene> {
    let mut meshes = Vec::with_capacity(bodies.len());
    let mut materials = Vec::with_capacity(bodies.len());
    for b in bodies {
        meshes.push(trace_mesh(
            b.body,
            effective_level(b.level),
            materials.len(),
        )?);
        materials.push(b.material);
    }
    Ok(Scene::new(
        meshes,
        materials,
        camera,
        environment,
        background,
        lights,
        tone,
    ))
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
    /// The 4 × 3 × 2 box meshes as the render meshes it: every face its full grid of
    /// cells at two triangles each, faces unwelded.
    #[test]
    fn a_box_meshes_as_its_render_grids() {
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};
        let obb = OrientedBoundingBox3D::create(
            Point3::new(2.0, 1.5, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            4.0,
            3.0,
            2.0,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let m = mesh_body(&body, RENDER_LEVEL).unwrap();
        assert_eq!((m.triangles.len(), m.positions.len()), (1584, 938));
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
    #[test]
    fn bodies_become_one_mesh_each_with_their_own_material() {
        use std::sync::Arc;

        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3};

        use crate::render::trace::env::{EnvSampler, LatLong};
        use crate::render::trace::material::MapSlot;
        use crate::render::trace::prism::{self, Properties};
        use crate::render::trace::scene::Projection;

        struct Empty;
        impl Properties for Empty {
            fn value(&self, _: &str) -> Option<crate::render::trace::prism::Value> {
                None
            }
            fn map(&self, _: &str) -> Option<MapSlot> {
                None
            }
        }
        let m = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(5.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            2.0,
            2.0,
        )
        .unwrap();
        let cube = m.create_box(&obb).unwrap();
        let cyl = m
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                2.0,
                Point3::new(0.0, 0.0, 3.0),
                2.0,
            )
            .unwrap();
        let mat = || prism::material(&Empty).unwrap();
        let map = Arc::new(LatLong::constant(V3::new(1.0, 1.0, 1.0)));
        let env = Environment::new(map.clone(), Environment::rotation(0.0), 1.0);
        let _ = EnvSampler::new(&map);
        let camera = Camera {
            eye: V3::new(0.0, -20.0, 1.5),
            forward: V3::new(0.0, 1.0, 0.0),
            up: V3::new(0.0, 0.0, 1.0),
            projection: Projection::Perspective { fov_y: 0.6 },
            lens_radius: 0.0,
            focal_distance: 20.0,
        };
        let scene = build_scene(
            vec![
                SceneBody {
                    body: &cube,
                    level: None,
                    material: mat(),
                },
                SceneBody {
                    body: &cyl,
                    level: Some(15),
                    material: mat(),
                },
            ],
            camera,
            env,
            Background::Environment,
            Vec::new(),
            ToneMap {
                ev: 0.0,
                color_preserving: false,
            },
        )
        .unwrap();
        assert_eq!(scene.meshes.len(), 2);
        assert_eq!(scene.materials.len(), 2);
        assert_eq!((scene.meshes[0].material, scene.meshes[1].material), (0, 1));
        assert!(scene.meshes.iter().all(|m| !m.indices.is_empty()));
        let tris: usize = scene.meshes.iter().map(|m| m.indices.len()).sum();
        assert_eq!(scene.tri_refs.len(), tris);
        for mesh in &scene.meshes {
            assert_eq!(mesh.normals.len(), mesh.positions.len());
        }
    }
}
