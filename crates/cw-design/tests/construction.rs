//! Construction planes, axes and points (brep-geometry-construction.md §9-§12, §14).

mod common;

use common::scratch_dir;
use cw_design::construction::definition::RequestKind;
use cw_design::construction::defs::{DefinitionClass, DefinitionSetting, DefinitionValue};
use cw_design::construction::input::{PlaneSetting, PointSetting};
use cw_design::construction::{
    ConstructionEntity, ConstructionKey, ConstructionKind, CurveGeometry, EdgeRef, OriginItem,
    PathDistanceType, PlaneFrame, VertexRef,
};
use cw_design::types::IDENTITY;
use cw_design::{
    ComponentKey, Design, DesignResult, Document, GroupCollection, GroupFamily, GroupItem,
    HealthState, ValueInput,
};

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

fn message<T: std::fmt::Debug>(r: DesignResult<T>) -> String {
    r.expect_err("the call should fail").message().to_owned()
}

fn root(d: &Design) -> ComponentKey {
    d.root_component_key()
}

fn origin(d: &Design, item: OriginItem) -> ConstructionEntity {
    ConstructionEntity::Construction(d.origin_construction(root(d), item).expect("origin"))
}

fn offset_plane(d: &mut Design, from: &ConstructionEntity, offset: &str) -> ConstructionKey {
    let mut input = d
        .create_construction_plane_input(root(d), None)
        .expect("input");
    input
        .set_by_offset(d, from, &ValueInput::Expression(offset.into()))
        .expect("setByOffset");
    d.add_construction_plane(&input).expect("add")
}

fn near(a: [f64; 3], b: [f64; 3]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9)
}

fn line_edge(start: [f64; 3], end: [f64; 3]) -> ConstructionEntity {
    ConstructionEntity::Edge(EdgeRef {
        body: None,
        id: 1,
        curve: CurveGeometry::Line { start, end },
        context: Vec::new(),
    })
}

#[test]
fn a_fresh_root_lists_only_its_origin_axes_and_point() {
    let d = Design::new_parametric();
    let r = root(&d);
    assert_eq!(d.construction_count(r, ConstructionKind::Plane).unwrap(), 0);
    assert_eq!(d.construction_count(r, ConstructionKind::Axis).unwrap(), 3);
    assert_eq!(d.construction_count(r, ConstructionKind::Point).unwrap(), 1);
    assert!(
        d.construction_item(r, ConstructionKind::Plane, 0)
            .unwrap()
            .is_none()
    );
    let x = d
        .construction_item(r, ConstructionKind::Axis, 0)
        .unwrap()
        .unwrap();
    assert_eq!(x.origin_item(), Some(OriginItem::XAxis));
    let xy = d.origin_construction(r, OriginItem::XyPlane).unwrap();
    assert!(!d.construction_is_deletable(&xy).unwrap());
    assert!(!d.construction_is_parametric(&xy).unwrap());
}

#[test]
fn a_parametric_offset_plane_is_a_timeline_feature_with_role_parameters() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    let before = d.timeline_count().unwrap();
    let p = offset_plane(&mut d, &xy, "2 cm");
    assert_eq!(d.timeline_count().unwrap(), before + 1);
    assert_eq!(d.construction_name(&p).unwrap(), "Plane1");
    assert!(d.construction_is_parametric(&p).unwrap());
    assert!(near(
        d.construction_plane_geometry(&p).unwrap().origin,
        [0.0, 0.0, 2.0]
    ));
    let entry = d.construction_timeline_object(&p).unwrap().expect("entry");
    let mut roles: Vec<(String, f64)> = d
        .model_parameters()
        .into_iter()
        .filter(|k| d.parameter_created_by(*k).unwrap() == Some(entry))
        .map(|k| {
            (
                d.parameter_role(k).unwrap().unwrap(),
                d.parameter_value(k).unwrap(),
            )
        })
        .collect();
    roles.sort_by(|a, b| a.0.cmp(&b.0));
    assert_eq!(
        roles,
        vec![
            ("AlongDistance".to_owned(), 2.0),
            ("ExtraOffset".to_owned(), 0.0)
        ]
    );
    // Editing the offset parameter moves the plane.
    let offset = d
        .construction_definition_parameter(&p, DefinitionValue::Offset)
        .unwrap()
        .expect("offset parameter");
    d.set_parameter_expression(offset, "5 cm").unwrap();
    assert!(near(
        d.construction_plane_geometry(&p).unwrap().origin,
        [0.0, 0.0, 5.0]
    ));
    assert_eq!(d.construction_creation_type(&p).unwrap(), Some(0));
    assert_eq!(
        d.construction_requests(&p).unwrap(),
        (Some(RequestKind::PlaneOffset), RequestKind::PlaneOffset)
    );
}

#[test]
fn every_component_numbers_its_construction_entities_on_its_own() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    offset_plane(&mut d, &xy, "1 cm");
    offset_plane(&mut d, &xy, "2 cm");
    let o = d.add_new_component(root(&d), IDENTITY).unwrap();
    let c = d.occurrence_component(o).unwrap();
    let sub_xy =
        ConstructionEntity::Construction(d.origin_construction(c, OriginItem::XyPlane).unwrap());
    let mut input = d.create_construction_plane_input(c, None).unwrap();
    input
        .set_by_offset(&d, &sub_xy, &ValueInput::Expression("1 cm".into()))
        .unwrap();
    let p = d.add_construction_plane(&input).unwrap();
    assert_eq!(d.construction_name(&p).unwrap(), "Plane1");
    assert_eq!(d.construction_count(c, ConstructionKind::Plane).unwrap(), 1);
    assert_eq!(
        d.construction_count(root(&d), ConstructionKind::Plane)
            .unwrap(),
        2
    );
    assert!(
        d.construction_item_by_name(root(&d), ConstructionKind::Plane, "Plane2")
            .unwrap()
            .is_some()
    );
    assert!(
        d.construction_item_by_name(root(&d), ConstructionKind::Plane, "plane2")
            .unwrap()
            .is_none()
    );
}

#[test]
fn add_needs_a_definition_and_a_parametric_design_refuses_a_fixed_plane() {
    let mut d = Design::new_parametric();
    let input = d.create_construction_plane_input(root(&d), None).unwrap();
    assert_eq!(code(d.add_construction_plane(&input)), 3);
    let mut input = d.create_construction_plane_input(root(&d), None).unwrap();
    input.set_by_plane(&d, PlaneFrame::XY.offset(1.0)).unwrap();
    assert_eq!(code(d.add_construction_plane(&input)), 3);
    assert_eq!(
        d.construction_count(root(&d), ConstructionKind::Plane)
            .unwrap(),
        0
    );
}

#[test]
fn a_direct_design_keeps_a_fixed_plane_that_its_definition_can_move() {
    let mut d = Design::new_direct();
    let mut input = d.create_construction_plane_input(root(&d), None).unwrap();
    input.set_by_plane(&d, PlaneFrame::XY.offset(3.0)).unwrap();
    let p = d.add_construction_plane(&input).unwrap();
    assert!(!d.construction_is_parametric(&p).unwrap());
    assert!(d.construction_timeline_object(&p).unwrap().is_none());
    let def = d.construction_definition(&p).unwrap();
    assert_eq!(def.class, DefinitionClass::PlaneByPlane);
    assert_eq!(
        def.class.class_type(),
        "cw::fusion::ConstructionPlaneByPlaneDefinition"
    );
    assert_eq!(
        def.setting,
        DefinitionSetting::Plane(PlaneSetting::ByPlane(PlaneFrame::XY.offset(3.0)))
    );
    d.set_construction_plane_by_plane(&p, PlaneFrame::XY.offset(-1.0))
        .unwrap();
    assert!(near(
        d.construction_plane_geometry(&p).unwrap().origin,
        [0.0, 0.0, -1.0]
    ));
    // Redefining an entity without history fails.
    let setting = PlaneSetting::Offset {
        planar: origin(&d, OriginItem::XyPlane),
        offset: ValueInput::Real(1.0),
    };
    assert_eq!(code(d.redefine_construction_plane(&p, &setting)), 3);
    // An offset plane in a direct design is kept as a fixed plane too.
    let mut input = d.create_construction_plane_input(root(&d), None).unwrap();
    input
        .set_by_offset(&d, &origin(&d, OriginItem::XzPlane), &ValueInput::Real(2.0))
        .unwrap();
    let q = d.add_construction_plane(&input).unwrap();
    assert_eq!(
        d.construction_definition(&q).unwrap().class,
        DefinitionClass::PlaneByPlane
    );
    assert_eq!(d.construction_name(&q).unwrap(), "Plane2");
}

#[test]
fn the_offset_definition_reports_its_inputs_and_redefine_keeps_its_parameter() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    let p = offset_plane(&mut d, &xy, "2 cm");
    let def = d.construction_definition(&p).unwrap();
    assert_eq!(def.class, DefinitionClass::PlaneOffset);
    assert_eq!(def.parent, p);
    let DefinitionSetting::Plane(PlaneSetting::Offset { planar, offset }) = def.setting else {
        panic!("an offset setting");
    };
    assert_eq!(planar, xy);
    assert_eq!(offset, ValueInput::Expression("2 cm".into()));
    let before = d
        .construction_definition_parameter(&p, DefinitionValue::Offset)
        .unwrap();
    let params = d.model_parameters().len();
    let setting = PlaneSetting::Offset {
        planar: origin(&d, OriginItem::XzPlane),
        offset: ValueInput::Expression("4 cm".into()),
    };
    assert!(d.redefine_construction_plane(&p, &setting).unwrap());
    let frame = d.construction_plane_geometry(&p).unwrap();
    assert!((frame.origin[1].abs() - 4.0).abs() < 1e-9);
    assert_eq!(
        d.construction_definition_parameter(&p, DefinitionValue::Offset)
            .unwrap(),
        before
    );
    assert_eq!(d.model_parameters().len(), params);
    assert_eq!(
        d.undo_labels().last().map(String::as_str),
        Some("edit offset plane")
    );
    // Another class is refused.
    let other = PlaneSetting::TwoPlanes {
        one: xy.clone(),
        two: origin(&d, OriginItem::XzPlane),
    };
    assert_eq!(
        message(d.redefine_construction_plane(&p, &other)),
        "the definition is of another kind; redefine it with its own method"
    );
    // The retired distance-on-path setting cannot redefine.
    let retired = PlaneSetting::DistanceOnPath {
        path: line_edge([0.0; 3], [1.0, 0.0, 0.0]),
        distance: ValueInput::Real(0.5),
    };
    assert_eq!(code(d.redefine_construction_plane(&p, &retired)), 3);
}

#[test]
fn redefine_refuses_an_input_that_comes_after_the_entity() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    let first = offset_plane(&mut d, &xy, "1 cm");
    let second = offset_plane(&mut d, &xy, "2 cm");
    let setting = PlaneSetting::Offset {
        planar: ConstructionEntity::Construction(second),
        offset: ValueInput::Real(1.0),
    };
    assert_eq!(
        message(d.redefine_construction_plane(&first, &setting)),
        "an input of the definition comes after the entity in the timeline"
    );
}

#[test]
fn an_angle_plane_without_a_reference_keeps_its_zero_angle_frame() {
    let mut d = Design::new_parametric();
    let x = origin(&d, OriginItem::XAxis);
    let mut input = d.create_construction_plane_input(root(&d), None).unwrap();
    input
        .set_by_angle(&d, &x, &ValueInput::Expression("0 deg".into()), None)
        .unwrap();
    let p = d.add_construction_plane(&input).unwrap();
    assert_eq!(d.construction_creation_type(&p).unwrap(), Some(5));
    let n = d.construction_plane_geometry(&p).unwrap().normal();
    // The X axis is perpendicular to world Z, so the zero-angle normal is Z.
    assert!(near(n, [0.0, 0.0, 1.0]) || near(n, [0.0, 0.0, -1.0]));
    let angle = d
        .construction_definition_parameter(&p, DefinitionValue::Angle)
        .unwrap()
        .expect("angle parameter");
    assert_eq!(
        d.parameter_role(angle).unwrap().as_deref(),
        Some("RotateAngle")
    );
    d.set_parameter_expression(angle, "90 deg").unwrap();
    let n = d.construction_plane_geometry(&p).unwrap().normal();
    assert!(n[2].abs() < 1e-9, "the plane turned about X: {n:?}");
}

#[test]
fn a_path_plane_moves_between_distance_and_to_object_forms() {
    let mut d = Design::new_parametric();
    let edge = line_edge([0.0; 3], [10.0, 0.0, 0.0]);
    let mut input = d.create_construction_plane_input(root(&d), None).unwrap();
    input
        .set_by_path(
            &d,
            &edge,
            PathDistanceType::Proportional,
            &ValueInput::Real(0.5),
        )
        .unwrap();
    let p = d.add_construction_plane(&input).unwrap();
    assert!(near(
        d.construction_plane_geometry(&p).unwrap().origin,
        [5.0, 0.0, 0.0]
    ));
    assert_eq!(d.construction_creation_type(&p).unwrap(), Some(6));
    let distance = d
        .construction_definition_parameter(&p, DefinitionValue::Distance)
        .unwrap()
        .expect("distance");
    assert_eq!(
        d.parameter_role(distance).unwrap().as_deref(),
        Some("PathDistance")
    );
    assert!(
        d.construction_definition_parameter(&p, DefinitionValue::Offset)
            .unwrap()
            .is_none()
    );
    let to_object = PlaneSetting::PathToObject {
        path: edge.clone(),
        to_object: ConstructionEntity::Vertex(VertexRef {
            body: None,
            id: 2,
            point: [4.0, 1.0, 0.0],
            context: Vec::new(),
        }),
        offset: ValueInput::Expression("1 cm".into()),
    };
    assert!(d.redefine_construction_plane(&p, &to_object).unwrap());
    assert_eq!(d.construction_creation_type(&p).unwrap(), Some(15));
    let DefinitionSetting::Plane(PlaneSetting::PathToObject { .. }) =
        d.construction_definition(&p).unwrap().setting
    else {
        panic!("a to-object setting");
    };
    let offset = d
        .construction_definition_parameter(&p, DefinitionValue::Offset)
        .unwrap()
        .expect("offset");
    assert_eq!(
        d.parameter_role(offset).unwrap().as_deref(),
        Some("ExtraOffset")
    );
    assert!(
        d.construction_definition_parameter(&p, DefinitionValue::Distance)
            .unwrap()
            .is_none()
    );
    // Back to the proportional form.
    let back = PlaneSetting::Path {
        path: edge,
        distance_type: PathDistanceType::Proportional,
        distance: ValueInput::Real(0.25),
    };
    assert!(d.redefine_construction_plane(&p, &back).unwrap());
    assert!(near(
        d.construction_plane_geometry(&p).unwrap().origin,
        [2.5, 0.0, 0.0]
    ));
    assert!(
        d.construction_definition_parameter(&p, DefinitionValue::Offset)
            .unwrap()
            .is_none()
    );
}

#[test]
fn origin_light_bulbs_and_bounds_are_kept_per_component_and_undone() {
    let mut d = Design::new_parametric();
    let xy = d
        .origin_construction(root(&d), OriginItem::XyPlane)
        .unwrap();
    assert!(d.construction_light_bulb(&xy).unwrap());
    d.set_construction_light_bulb(&xy, false).unwrap();
    assert!(!d.construction_light_bulb(&xy).unwrap());
    assert!(!d.construction_is_visible(&xy).unwrap());
    d.undo().unwrap();
    assert!(d.construction_light_bulb(&xy).unwrap());
    d.set_construction_display_bounds(&xy, Some([-1.0, -2.0, 3.0, 4.0]))
        .unwrap();
    assert_eq!(
        d.construction_display_bounds(&xy).unwrap(),
        [-1.0, -2.0, 3.0, 4.0]
    );
    let o = d.add_new_component(root(&d), IDENTITY).unwrap();
    let c = d.occurrence_component(o).unwrap();
    let sub_xy = d.origin_construction(c, OriginItem::XyPlane).unwrap();
    assert_ne!(
        d.construction_display_bounds(&sub_xy).unwrap(),
        [-1.0, -2.0, 3.0, 4.0]
    );
    let x = d.origin_construction(root(&d), OriginItem::XAxis).unwrap();
    assert_eq!(
        code(d.set_construction_display_bounds(&x, Some([0.0, 0.0, 1.0, 1.0]))),
        3
    );
    assert_eq!(code(d.set_construction_display_bounds(&xy, None)), 3);
}

#[test]
fn deleting_a_referenced_plane_leaves_its_dependent_with_its_geometry_and_a_warning() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    let first = offset_plane(&mut d, &xy, "1 cm");
    let second = offset_plane(
        &mut d,
        &ConstructionEntity::Construction(first.clone()),
        "2 cm",
    );
    assert!(near(
        d.construction_plane_geometry(&second).unwrap().origin,
        [0.0, 0.0, 3.0]
    ));
    d.delete_construction(&first).unwrap();
    assert!(!d.construction_is_valid(&first));
    assert!(near(
        d.construction_plane_geometry(&second).unwrap().origin,
        [0.0, 0.0, 3.0]
    ));
    assert_eq!(
        d.construction_health_state(&second).unwrap(),
        HealthState::WarningFeatureHealthState
    );
    assert_eq!(
        d.construction_count(root(&d), ConstructionKind::Plane)
            .unwrap(),
        1
    );
}

#[test]
fn undo_of_add_removes_the_entity_and_its_parameters() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    let params = d.model_parameters().len();
    let p = offset_plane(&mut d, &xy, "1 cm");
    assert_eq!(d.model_parameters().len(), params + 2);
    assert_eq!(
        d.undo_labels().last().map(String::as_str),
        Some("create construction plane")
    );
    d.undo().unwrap();
    assert!(!d.construction_is_valid(&p));
    assert_eq!(d.model_parameters().len(), params);
    d.redo().unwrap();
    assert!(d.construction_is_valid(&p));
    assert_eq!(d.construction_name(&p).unwrap(), "Plane1");
}

#[test]
fn construction_groups_take_construction_entities_and_gate_their_visibility() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    let p = offset_plane(&mut d, &xy, "1 cm");
    let entry = p.entry().expect("entry");
    let g = d
        .add_browser_group(
            GroupCollection::Component(root(&d), GroupFamily::Construction),
            "Datums",
            &[GroupItem::Construction(entry)],
        )
        .unwrap();
    assert!(d.construction_is_visible(&p).unwrap());
    d.set_browser_group_light_bulb(g, false).unwrap();
    assert!(!d.construction_is_visible(&p).unwrap());
    assert!(d.construction_light_bulb(&p).unwrap());
    // A sketch group does not take a construction entity.
    let sketches = d.add_browser_group(
        GroupCollection::Component(root(&d), GroupFamily::Sketch),
        "Sketches",
        &[GroupItem::Construction(entry)],
    );
    assert_eq!(code(sketches), 3);
}

#[test]
fn points_and_axes_are_numbered_by_kind_and_report_their_definitions() {
    let mut d = Design::new_parametric();
    let mut input = d.create_construction_point_input(root(&d), None).unwrap();
    input
        .set_by_three_planes(
            &d,
            &origin(&d, OriginItem::XyPlane),
            &origin(&d, OriginItem::XzPlane),
            &origin(&d, OriginItem::YzPlane),
        )
        .unwrap();
    let pt = d.add_construction_point(&input).unwrap();
    assert_eq!(d.construction_name(&pt).unwrap(), "Point1");
    assert!(near(d.construction_point_geometry(&pt).unwrap(), [0.0; 3]));
    assert_eq!(
        d.construction_definition(&pt).unwrap().class,
        DefinitionClass::PointThreePlanes
    );
    let mut input = d.create_construction_axis_input(root(&d), None).unwrap();
    input
        .set_by_two_planes(
            &d,
            &origin(&d, OriginItem::XyPlane),
            &origin(&d, OriginItem::XzPlane),
        )
        .unwrap();
    let ax = d.add_construction_axis(&input).unwrap();
    assert_eq!(d.construction_name(&ax).unwrap(), "Axis1");
    let line = d.construction_axis_geometry(&ax).unwrap();
    assert!(line.direction[0].abs() > 0.999);
    assert_eq!(
        d.construction_definition(&ax).unwrap().class,
        DefinitionClass::AxisTwoPlane
    );
    // A point redefined from three planes to two edges.
    let setting = PointSetting::TwoEdges {
        one: line_edge([1.0, -1.0, 0.0], [1.0, 1.0, 0.0]),
        two: line_edge([0.0, 0.0, 0.0], [2.0, 0.0, 0.0]),
    };
    assert_eq!(code(d.redefine_construction_point(&pt, &setting)), 3);
    let same = PointSetting::ThreePlanes {
        one: ConstructionEntity::Plane(PlaneFrame::XY.offset(2.0)),
        two: origin(&d, OriginItem::XzPlane),
        three: origin(&d, OriginItem::YzPlane),
    };
    // A transient plane is refused in a parametric design.
    assert_eq!(code(d.redefine_construction_point(&pt, &same)), 3);
    // The origin axes report fixed definitions.
    let z = d.origin_construction(root(&d), OriginItem::ZAxis).unwrap();
    let def = d.construction_definition(&z).unwrap();
    assert_eq!(def.class, DefinitionClass::AxisByLine);
}

#[test]
fn a_saved_design_reopens_with_its_construction_entities() {
    let mut d = Design::new_parametric();
    let xy = origin(&d, OriginItem::XyPlane);
    let p = offset_plane(&mut d, &xy, "7 mm");
    d.set_construction_name(&p, "Datum").unwrap();
    let xz = d
        .origin_construction(root(&d), OriginItem::XzPlane)
        .unwrap();
    d.set_construction_light_bulb(&xz, false).unwrap();
    let dir = scratch_dir("construction");
    let mut doc = Document::new(d);
    doc.save_as(&dir.join("Datums.c3d"), "first").unwrap();
    drop(doc);
    let reopened = Document::open(&dir.join("Datums.c3d")).unwrap();
    let r = reopened.design();
    let back = r
        .construction_item_by_name(r.root_component_key(), ConstructionKind::Plane, "Datum")
        .unwrap()
        .expect("the plane");
    assert!(near(
        r.construction_plane_geometry(&back).unwrap().origin,
        [0.0, 0.0, 0.7]
    ));
    let xz = r
        .origin_construction(r.root_component_key(), OriginItem::XzPlane)
        .unwrap();
    assert!(!r.construction_light_bulb(&xz).unwrap());
}

#[test]
fn redefining_a_sketch_moves_it_onto_the_new_plane_with_its_content() {
    let mut d = Design::new_parametric();
    let xy_key = d
        .origin_construction(root(&d), OriginItem::XyPlane)
        .unwrap();
    let xy = origin(&d, OriginItem::XyPlane);
    let sketch = d.add_sketch_on_plane(None, &xy_key).unwrap();
    d.add_sketch_line(sketch, [1.0, 2.0, 0.0], [3.0, 2.0, 0.0])
        .unwrap();
    assert_eq!(
        d.sketch_reference_plane(sketch).unwrap(),
        Some(xy_key.clone())
    );
    let p = offset_plane(&mut d, &xy, "2 cm");
    assert!(d.redefine_sketch(sketch, &p).unwrap());
    assert_eq!(d.sketch_reference_plane(sketch).unwrap(), Some(p.clone()));
    // The content keeps its sketch coordinates and moves with the sketch.
    assert!(near(
        d.sketch_to_model(sketch, [1.0, 2.0, 0.0]).unwrap(),
        [1.0, 2.0, 2.0]
    ));
    // Back onto the XZ origin plane: the axes a new sketch there gets.
    let xz_key = d
        .origin_construction(root(&d), OriginItem::XzPlane)
        .unwrap();
    assert!(d.set_sketch_reference_plane(sketch, &xz_key).unwrap());
    assert!(near(
        d.sketch_to_model(sketch, [1.0, 2.0, 0.0]).unwrap(),
        [1.0, 0.0, -2.0]
    ));
    // A key that is not a plane is refused.
    let x_axis = d.origin_construction(root(&d), OriginItem::XAxis).unwrap();
    assert_eq!(code(d.redefine_sketch(sketch, &x_axis)), 3);
    // Undo restores the previous plane.
    d.undo().unwrap();
    assert_eq!(d.sketch_reference_plane(sketch).unwrap(), Some(p));
}
