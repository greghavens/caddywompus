//! The order an extrude makes its faces, loops and edges in. The faceter numbers its
//! working mesh in that order, so the order is part of the mesh a body gets.

use cw_brep::BRepBody;
use cw_features::extrude::{ExtrudeFeatures, FeatureOperations, ProfileGeometry, ProfileShape};
use cw_features::{Component, ValueInput};
use cw_geom::Surface;
use cw_math::{Point3, Vector3};

fn extrude(shape: ProfileShape, distance: f64) -> BRepBody {
    let mut c = Component::new();
    let p = c.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape,
    });
    let id = ExtrudeFeatures::add_simple(
        &mut c,
        Some(p),
        Some(ValueInput::Real(distance)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .expect("extrude");
    let computed = c.compute_extrude(id).expect("computed");
    BRepBody::from_built_topology(computed.topology.expect("a body"))
}

fn near(a: Point3, b: Point3) -> bool {
    a.distance_to(b) < 1e-12
}

/// A box from the profile (0, 0), (4, 0), (4, 3), (0, 3): the sides from the profile's
/// last-but-one edge back round to its last, each loop from its bottom edge along the
/// profile; then the far cap and the profile-side cap, centred on the profile's box.
/// Bottom and top edges run along the profile, the rising edges upwards.
#[test]
fn a_box_is_made_side_by_side_then_far_cap_then_near_cap() {
    let body = extrude(
        ProfileShape::Polygon {
            points: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(4.0, 0.0, 0.0),
                Point3::new(4.0, 3.0, 0.0),
                Point3::new(0.0, 3.0, 0.0),
            ],
            closed: true,
        },
        2.0,
    );
    let topo = body.topology();
    let normals: Vec<Vector3> = body
        .faces()
        .iter()
        .map(|&f| match &topo.face(f).expect("face").surface {
            Surface::Plane(p) => p.normal(),
            other => panic!("{other:?}"),
        })
        .collect();
    let expected = [
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, -1.0, 0.0),
        Vector3::new(-1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        Vector3::new(0.0, 0.0, -1.0),
    ];
    for (n, e) in normals.iter().zip(expected) {
        assert!((*n - e).length() < 1e-12, "{normals:?}");
    }
    // The first side starts at (4, 3) along its bottom edge, which is the first edge.
    let f0 = body.faces()[0];
    let l0 = topo.face_loops(f0)[0];
    let c0 = topo.coedge(topo.loop_coedges(l0)[0]).expect("coedge");
    assert_eq!(c0.edge.index(), 0);
    let e0 = topo.edge(c0.edge).expect("edge");
    assert!(c0.forward);
    assert!(near(
        topo.vertex(e0.start).expect("v").point,
        Point3::new(4.0, 3.0, 0.0)
    ));
    assert!(near(
        topo.vertex(e0.end).expect("v").point,
        Point3::new(0.0, 3.0, 0.0)
    ));
    // Rising edges run upwards.
    for e in body.edges() {
        let e = topo.edge(e).expect("edge");
        let (a, b) = (
            topo.vertex(e.start).expect("v").point,
            topo.vertex(e.end).expect("v").point,
        );
        if (a.x - b.x).abs() < 1e-12 && (a.y - b.y).abs() < 1e-12 {
            assert!(a.z < b.z, "{a:?} {b:?}");
        }
    }
    // The caps are centred on the profile's box.
    for (k, z) in [(4, 2.0), (5, 0.0)] {
        let Surface::Plane(p) = &topo.face(body.faces()[k]).expect("face").surface else {
            panic!("a cap is a plane");
        };
        assert!(
            near(p.origin(), Point3::new(2.0, 1.5, z)),
            "{:?}",
            p.origin()
        );
    }
}

/// A cylinder: the side (with the far rim's loop first), the far cap, the near cap; the
/// far rim is the first edge.
#[test]
fn a_cylinder_is_made_far_rim_first() {
    let body = extrude(
        ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 2.0,
        },
        3.0,
    );
    let topo = body.topology();
    let faces = body.faces();
    assert!(matches!(
        topo.face(faces[0]).expect("f").surface,
        Surface::Cylinder(_)
    ));
    let Surface::Plane(far) = &topo.face(faces[1]).expect("f").surface else {
        panic!("the far cap is a plane");
    };
    assert!((far.origin().z - 3.0).abs() < 1e-12);
    let e0 = topo.edge(body.edges()[0]).expect("edge");
    assert!((topo.vertex(e0.start).expect("v").point.z - 3.0).abs() < 1e-12);
    let l0 = topo.face_loops(faces[0])[0];
    let c0 = topo.coedge(topo.loop_coedges(l0)[0]).expect("coedge");
    assert_eq!(c0.edge.index(), 0);
    assert!(!c0.forward);
}
