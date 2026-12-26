//! User coordinate systems (brep-geometry-construction.md §13).

use cw_design::construction::ucs::{UcsGeometryType, UcsKeyPointType, UcsValue};
use cw_design::construction::{
    ConstructionEntity, ConstructionKind, CurveGeometry, EdgeRef, FaceRef, OriginItem, PlaneFrame,
    SurfaceGeometry,
};
use cw_design::{ComponentKey, Design, DesignResult, Transform, ValueInput};

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

fn root(d: &Design) -> ComponentKey {
    d.root_component_key()
}

fn origin_point(d: &Design) -> ConstructionEntity {
    ConstructionEntity::Construction(d.origin_construction(root(d), OriginItem::Point).unwrap())
}

fn close(a: &Transform, b: &Transform) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-8)
}

fn top_face() -> ConstructionEntity {
    ConstructionEntity::Face(FaceRef {
        body: None,
        id: 1,
        surface: SurfaceGeometry::Plane(PlaneFrame::XY.offset(3.0)),
        reversed: false,
        point_on_face: [0.5, 0.5, 3.0],
        centroid: [0.0, 0.0, 3.0],
        axial_extent: None,
        edge_ids: vec![7],
        boundary: Vec::new(),
        context: Vec::new(),
    })
}

fn top_edge() -> ConstructionEntity {
    ConstructionEntity::Edge(EdgeRef {
        body: None,
        id: 7,
        curve: CurveGeometry::Line {
            start: [1.0, -2.0, 3.0],
            end: [1.0, 2.0, 3.0],
        },
        context: Vec::new(),
    })
}

#[test]
fn a_parametric_system_on_the_origin_point_turns_x_then_y_then_z() {
    let mut d = Design::new_parametric();
    let g = d
        .create_ucs_geometry_by_point(Some(&origin_point(&d)))
        .unwrap();
    assert_eq!(g.geometry_type(), UcsGeometryType::ConstructionPoint);
    assert_eq!(g.key_point_type(), UcsKeyPointType::Center);
    assert_eq!(g.origin(), Some([0.0; 3]));
    let mut input = d.create_ucs_input(root(&d), Some(&g)).unwrap();
    for (which, v) in [
        (UcsValue::OffsetX, "1 cm"),
        (UcsValue::OffsetY, "2 cm"),
        (UcsValue::OffsetZ, "3 cm"),
        (UcsValue::AngleX, "11.5 deg"),
        (UcsValue::AngleY, "22.9 deg"),
        (UcsValue::AngleZ, "45.8 deg"),
    ] {
        input
            .set_value(&d, which, &ValueInput::Expression(v.into()))
            .unwrap();
    }
    let before = d.timeline_count().unwrap();
    let u = d.add_ucs(Some(&input)).unwrap();
    assert_eq!(d.timeline_count().unwrap(), before + 1);
    assert_eq!(d.ucs_name(&u).unwrap(), "User Coordinate System1");
    assert_eq!(
        d.undo_labels().last().map(String::as_str),
        Some("create user coordinate system")
    );
    let expected: Transform = [
        0.642_218_318,
        -0.660_407_589,
        0.389_123_950,
        1.0, //
        0.756_603_674,
        0.627_552_215,
        -0.183_654_832,
        2.0, //
        -0.122_908_553,
        0.412_359_107,
        0.902_692_336,
        3.0, //
        0.0,
        0.0,
        0.0,
        1.0,
    ];
    assert!(
        close(&d.ucs_transform(&u).unwrap(), &expected),
        "{:?}",
        d.ucs_transform(&u).unwrap()
    );
    // Six model parameters with their roles.
    let roles: Vec<String> = [
        UcsValue::OffsetX,
        UcsValue::OffsetY,
        UcsValue::OffsetZ,
        UcsValue::AngleX,
        UcsValue::AngleY,
        UcsValue::AngleZ,
    ]
    .iter()
    .map(|w| {
        let p = d.ucs_parameter(&u, *w).unwrap().expect("a parameter");
        d.parameter_role(p).unwrap().unwrap()
    })
    .collect();
    assert_eq!(
        roles,
        [
            "OffsetX", "OffsetY", "OffsetZ", "AngleX", "AngleY", "AngleZ"
        ]
    );
    // Editing a parameter places it again.
    let ox = d.ucs_parameter(&u, UcsValue::OffsetX).unwrap().unwrap();
    d.set_parameter_expression(ox, "50 mm").unwrap();
    assert!((d.ucs_transform(&u).unwrap()[3] - 5.0).abs() < 1e-9);
}

#[test]
fn the_owned_entities_follow_the_system_and_stay_out_of_the_collections() {
    let mut d = Design::new_parametric();
    let g = d
        .create_ucs_geometry_by_point(Some(&origin_point(&d)))
        .unwrap();
    let mut input = d.create_ucs_input(root(&d), Some(&g)).unwrap();
    input
        .set_value(&d, UcsValue::OffsetZ, &ValueInput::Real(4.0))
        .unwrap();
    let u = d.add_ucs(Some(&input)).unwrap();
    assert_eq!(
        d.construction_count(root(&d), ConstructionKind::Plane)
            .unwrap(),
        0
    );
    assert_eq!(
        d.construction_count(root(&d), ConstructionKind::Axis)
            .unwrap(),
        3
    );
    let xy = d.ucs_construction(&u, OriginItem::XyPlane).unwrap();
    let f = d.construction_plane_geometry(&xy).unwrap();
    assert_eq!(f.origin, [0.0, 0.0, 4.0]);
    assert_eq!(f.normal(), [0.0, 0.0, 1.0]);
    let xz = d.ucs_construction(&u, OriginItem::XzPlane).unwrap();
    assert_eq!(
        d.construction_plane_geometry(&xz).unwrap().normal(),
        [0.0, 1.0, 0.0]
    );
    assert!(d.construction_is_ucs_geometry(&xy).unwrap());
    assert_eq!(d.construction_parent_ucs(&xy).unwrap(), Some(u.clone()));
    assert_eq!(d.construction_name(&xy).unwrap(), "XY");
    assert!(d.construction_is_parametric(&xy).unwrap());
    assert!(!d.construction_light_bulb(&xy).unwrap());
    assert_eq!(code(d.delete_construction(&xy)), 3);
    assert_eq!(code(d.set_construction_name(&xy, "Mine")), 2);
    assert_eq!(code(d.construction_definition(&xy)), 2);
    // The system's light bulb gates its entities.
    d.set_construction_light_bulb(&xy, true).unwrap();
    assert!(d.construction_is_visible(&xy).unwrap());
    d.set_ucs_light_bulb(&u, false).unwrap();
    assert!(!d.construction_is_visible(&xy).unwrap());
    assert!(!d.ucs_is_visible(&u).unwrap());
    // Deleting the system takes its entities; undo brings them back.
    d.delete_ucs(&u).unwrap();
    assert!(!d.construction_is_valid(&xy));
    assert!(d.user_coordinate_systems(root(&d)).unwrap().is_empty());
    d.undo().unwrap();
    assert!(d.construction_is_valid(&xy));
    assert_eq!(
        d.ucs_item_by_name(root(&d), "User Coordinate System1")
            .unwrap(),
        Some(u)
    );
}

#[test]
fn a_planar_face_with_an_edge_takes_its_key_point_and_x_along_the_edge() {
    let mut d = Design::new_parametric();
    let face = top_face();
    let edge = top_edge();
    let g = d
        .create_ucs_geometry_by_planar_face(Some(&face), Some(&edge), UcsKeyPointType::Start as i32)
        .unwrap();
    assert_eq!(g.origin(), Some([1.0, -2.0, 3.0]));
    let input = d.create_ucs_input(root(&d), Some(&g)).unwrap();
    let u = d.add_ucs(Some(&input)).unwrap();
    let t = d.ucs_transform(&u).unwrap();
    // X along the edge (+Y), Z the face normal, Y = Z × X = −X.
    assert!(close(
        &t,
        &[
            0.0, -1.0, 0.0, 1.0, //
            1.0, 0.0, 0.0, -2.0, //
            0.0, 0.0, 1.0, 3.0, //
            0.0, 0.0, 0.0, 1.0,
        ]
    ));
    let middle = d
        .create_ucs_geometry_by_planar_face(
            Some(&face),
            Some(&edge),
            UcsKeyPointType::Middle as i32,
        )
        .unwrap();
    assert_eq!(middle.origin(), Some([1.0, 0.0, 3.0]));
    let center = d
        .create_ucs_geometry_by_planar_face(Some(&face), None, UcsKeyPointType::Center as i32)
        .unwrap();
    assert_eq!(center.origin(), Some([0.0, 0.0, 3.0]));
    // Without an edge only Center is allowed; the key point must be in range.
    assert_eq!(
        code(d.create_ucs_geometry_by_planar_face(Some(&face), None, 0)),
        3
    );
    assert_eq!(
        code(d.create_ucs_geometry_by_planar_face(Some(&face), Some(&edge), 4)),
        3
    );
    assert_eq!(
        code(d.create_ucs_geometry_by_planar_face(Some(&edge), None, 3)),
        3
    );
    assert_eq!(
        code(d.create_ucs_geometry_by_non_planar_face(Some(&face), 3)),
        3
    );
}

#[test]
fn non_planar_faces_and_curves_check_their_key_points() {
    let d = Design::new_parametric();
    let face = |surface| {
        ConstructionEntity::Face(FaceRef {
            body: None,
            id: 2,
            surface,
            reversed: false,
            point_on_face: [0.0; 3],
            centroid: [0.0, 0.0, 1.0],
            axial_extent: Some([0.0, 4.0]),
            edge_ids: Vec::new(),
            boundary: Vec::new(),
            context: Vec::new(),
        })
    };
    let sphere = face(SurfaceGeometry::Sphere {
        center: [1.0, 1.0, 1.0],
        radius: 2.0,
    });
    let cylinder = face(SurfaceGeometry::Cylinder {
        origin: [0.0; 3],
        axis: [0.0, 0.0, 1.0],
        radius: 1.0,
    });
    let g = d
        .create_ucs_geometry_by_non_planar_face(Some(&sphere), 3)
        .unwrap();
    assert_eq!(g.origin(), Some([1.0, 1.0, 1.0]));
    assert_eq!(
        code(d.create_ucs_geometry_by_non_planar_face(Some(&sphere), 0)),
        3
    );
    assert_eq!(
        code(d.create_ucs_geometry_by_non_planar_face(Some(&cylinder), 3)),
        3
    );
    let end = d
        .create_ucs_geometry_by_non_planar_face(Some(&cylinder), 2)
        .unwrap();
    assert_eq!(end.origin(), Some([0.0, 0.0, 4.0]));
    let mid = d
        .create_ucs_geometry_by_non_planar_face(Some(&cylinder), 1)
        .unwrap();
    assert_eq!(mid.origin(), Some([0.0, 0.0, 2.0]));
    // A straight edge refuses Center and takes its start, middle and end.
    let edge = top_edge();
    assert_eq!(code(d.create_ucs_geometry_by_curve(Some(&edge), 3)), 3);
    let g = d.create_ucs_geometry_by_curve(Some(&edge), 1).unwrap();
    assert_eq!(g.geometry_type(), UcsGeometryType::Edge);
    assert_eq!(g.origin(), Some([1.0, 0.0, 3.0]));
    assert_eq!(code(d.create_ucs_geometry_by_point(Some(&edge))), 3);
    assert_eq!(code(d.create_ucs_input(root(&d), None)), 3);
}

#[test]
fn an_axis_entity_replaces_z() {
    let mut d = Design::new_parametric();
    let g = d
        .create_ucs_geometry_by_point(Some(&origin_point(&d)))
        .unwrap();
    let mut input = d.create_ucs_input(root(&d), Some(&g)).unwrap();
    assert_eq!(code(input.set_z_axis_entity(None)), 3);
    let x_axis = ConstructionEntity::Construction(
        d.origin_construction(root(&d), OriginItem::XAxis).unwrap(),
    );
    input.set_z_axis_entity(Some(&x_axis)).unwrap();
    let u = d.add_ucs(Some(&input)).unwrap();
    let t = d.ucs_transform(&u).unwrap();
    // Z along world X; the old X ran along it, so X becomes the old Z and Y = Z × X.
    assert!(close(
        &t,
        &[
            0.0, 0.0, 1.0, 0.0, //
            0.0, -1.0, 0.0, 0.0, //
            1.0, 0.0, 0.0, 0.0, //
            0.0, 0.0, 0.0, 1.0,
        ]
    ));
    assert!(d.ucs_z_axis_entity(&u).unwrap().is_some());
    assert!(d.ucs_x_axis_entity(&u).unwrap().is_none());
}

#[test]
fn geometry_edits_need_the_marker_before_the_system() {
    let mut d = Design::new_parametric();
    let g = d
        .create_ucs_geometry_by_point(Some(&origin_point(&d)))
        .unwrap();
    let input = d.create_ucs_input(root(&d), Some(&g)).unwrap();
    let u = d.add_ucs(Some(&input)).unwrap();
    let face = top_face();
    let to = d
        .create_ucs_geometry_by_planar_face(Some(&face), None, 3)
        .unwrap();
    assert_eq!(code(d.set_ucs_geometry(&u, Some(&to))), 3);
    assert_eq!(code(d.set_ucs_geometry(&u, None)), 3);
    let entry = d.ucs_timeline_object(&u).unwrap().expect("entry");
    d.roll_to(entry, true).unwrap();
    // Rolled back, the system is not listed, but its geometry can be set.
    assert!(d.user_coordinate_systems(root(&d)).unwrap().is_empty());
    d.set_ucs_geometry(&u, Some(&to)).unwrap();
    assert_eq!(
        d.undo_labels().last().map(String::as_str),
        Some("edit user coordinate system")
    );
    d.move_to_end().unwrap();
    assert_eq!(d.ucs_transform(&u).unwrap()[11], 3.0);
    assert_eq!(
        d.ucs_geometry_of(&u).unwrap().geometry_type(),
        UcsGeometryType::PlanarFace
    );
}

#[test]
fn a_direct_system_keeps_its_placement_without_a_timeline_entry() {
    let mut d = Design::new_direct();
    let g = d
        .create_ucs_geometry_by_point(Some(&origin_point(&d)))
        .unwrap();
    let mut input = d.create_ucs_input(root(&d), Some(&g)).unwrap();
    input
        .set_value(
            &d,
            UcsValue::OffsetY,
            &ValueInput::Expression("2 cm".into()),
        )
        .unwrap();
    let u = d.add_ucs(Some(&input)).unwrap();
    assert!(d.ucs_timeline_object(&u).unwrap().is_none());
    assert!(d.ucs_parameter(&u, UcsValue::OffsetY).unwrap().is_none());
    assert_eq!(d.ucs_transform(&u).unwrap()[7], 2.0);
    let o = d.ucs_construction(&u, OriginItem::Point).unwrap();
    assert!(!d.construction_is_parametric(&o).unwrap());
    assert_eq!(d.construction_point_geometry(&o).unwrap(), [0.0, 2.0, 0.0]);
    assert_eq!(code(d.set_ucs_geometry(&u, Some(&g))), 3);
    d.set_ucs_name(&u, "Fixture").unwrap();
    assert_eq!(d.ucs_name(&u).unwrap(), "Fixture");
    d.delete_ucs(&u).unwrap();
    assert!(!d.construction_is_valid(&o));
}
