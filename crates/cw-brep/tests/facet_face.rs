//! The per-face driver on whole bodies, against the render's recorded meshes.

use cw_brep::facet::face::{FaceSettings, facet_body};
use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::{Point3, Vector3};

/// The render's settings for a body of diagonal `d` at level 13.
fn render(d: f64) -> FaceSettings {
    FaceSettings {
        surface_tol: d / 8192.0,
        normal_tol: 30.0,
        max_edge_length: d * 0.05,
        grid_aspect_ratio: 25.0,
    }
}

/// A 4 x 3 x 2 box: the render meshes each face as its full grid, two triangles a cell,
/// 1,584 triangles and 938 vertices in all (faces unwelded); every triangle faces out.
#[test]
fn box_gets_the_recorded_render_mesh() {
    let m = TemporaryBRepManager::get();
    let obb = OrientedBoundingBox3D::create(
        Point3::new(2.0, 1.5, 1.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        4.0,
        3.0,
        2.0,
    )
    .expect("box");
    let body = m.create_box(&obb).expect("box");
    let d = (4.0f64 * 4.0 + 3.0 * 3.0 + 2.0 * 2.0).sqrt();
    let faces = facet_body(&body, &render(d)).expect("facets");
    assert_eq!(faces.len(), 6);
    let mut counts: Vec<_> = faces
        .iter()
        .map(|f| (f.triangles.len(), f.positions.len()))
        .collect();
    counts.sort_unstable();
    assert_eq!(
        counts,
        vec![
            (192, 117),
            (192, 117),
            (240, 144),
            (240, 144),
            (360, 208),
            (360, 208)
        ]
    );
    for f in &faces {
        for t in &f.triangles {
            let [a, b, c] = t.map(|i| f.positions[i as usize]);
            let n = (b - a).cross(c - a);
            let face_n = f.normals[t[0] as usize];
            assert!(n.dot(face_n) > 0.0, "{a:?} {b:?} {c:?} {face_n:?}");
        }
    }
}
