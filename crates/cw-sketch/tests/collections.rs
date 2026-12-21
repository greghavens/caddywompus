//! Typed-collection semantics (§2.5) exercised through the creators the crate implements:
//! positional indices over each collection's own members (not entity indices), stable entity
//! ids, creation order across kinds, out-of-range failures, and the constraint collection.

use cw_math::{Matrix4, Point3};
use cw_sketch::{
    CurveKind, GeometricConstraint, PointArg, Sketch, SketchEntity, SketchError, SketchErrorCode,
    SketchPointHandle,
};

fn sketch() -> Sketch {
    Sketch::new("Sketch1", Matrix4::IDENTITY)
}

fn raw(x: f64, y: f64) -> PointArg {
    PointArg::Raw(Point3::new(x, y, 0.0))
}

fn origin_handle(s: &Sketch) -> PointArg {
    PointArg::Handle(SketchPointHandle {
        sketch: s.id(),
        id: s.points().entity_id(0).expect("projected origin"),
        point: Point3::ORIGIN,
    })
}

#[test]
fn collection_indices_are_positional_over_members() {
    let mut s = sketch();
    // Entity indices and collection indices must not be conflated: after the projected origin
    // and the line's two points, the line sits at entity index 3 but at lines() index 0.
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
        .unwrap();
    assert_eq!(s.entity_index(line).unwrap(), 3);
    assert_eq!(s.lines().count(), 1);
    assert_eq!(s.lines().item(0).unwrap().id(), line);
    assert_eq!(s.lines().entity_id(0), Some(line));
    assert_eq!(s.lines().entity_id(1), None);
    // The out-of-range lookup fails with the shared lookup's recorded error.
    let err = s.lines().item(1).unwrap_err();
    assert_eq!(err, SketchError::BadIndex);
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Bad index parameter");

    // A circle does not shift the line's collection index, and the curve collection sees
    // both kinds in creation order.
    let circle = s
        .add_circle_by_center_radius(Some(raw(5.0, 5.0)), 2.0)
        .unwrap();
    assert_eq!(s.lines().count(), 1);
    assert_eq!(s.circles().count(), 1);
    assert_eq!(s.circles().entity_id(0), Some(circle));
    assert_eq!(s.curves().count(), 2);
    assert_eq!(s.curves().item(0).unwrap().id(), line);
    assert_eq!(s.curves().item(1).unwrap().id(), circle);

    // Membership changes recompute the positional indices: deleting the line leaves the
    // circle at lines()-unaffected circles() index 0 and curves() index 0.
    assert!(s.delete_entity(line));
    assert_eq!(s.lines().count(), 0);
    assert_eq!(s.lines().item(0).err(), Some(SketchError::BadIndex));
    assert_eq!(s.curves().count(), 1);
    assert_eq!(s.curves().item(0).unwrap().id(), circle);
    assert!(s.curves().item(1).is_err());
}

#[test]
fn creation_order_spans_kinds() {
    let mut s = sketch();
    let line1 = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
        .unwrap();
    let circle = s
        .add_circle_by_center_radius(Some(raw(5.0, 5.0)), 2.0)
        .unwrap();
    let arc = s
        .add_arc_by_center_start_sweep(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)), 1.0)
        .unwrap();
    let line2 = s
        .add_line_by_two_points(Some(raw(3.0, 3.0)), Some(raw(4.0, 4.0)))
        .unwrap();
    // The curve collection keeps creation order across kinds; each typed collection keeps
    // its own kind-filtered order.
    assert_eq!(
        s.curves().iter().map(|c| c.id()).collect::<Vec<_>>(),
        vec![line1, circle, arc, line2]
    );
    assert_eq!(
        s.curves().iter().map(|c| c.kind()).collect::<Vec<_>>(),
        vec![
            CurveKind::Line,
            CurveKind::Circle,
            CurveKind::Arc,
            CurveKind::Line
        ]
    );
    assert_eq!(
        s.lines().iter().map(|c| c.id()).collect::<Vec<_>>(),
        vec![line1, line2]
    );
    assert_eq!(s.arcs().item(0).unwrap().id(), arc);
    assert_eq!(s.circles().item(0).unwrap().id(), circle);
}

fn assert_bad_index<T: std::fmt::Debug>(result: Result<T, SketchError>) {
    let err = result.unwrap_err();
    assert_eq!(err, SketchError::BadIndex);
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Bad index parameter");
}

#[test]
fn out_of_range_is_recorded_as_bad_index() {
    let s = sketch();
    // Only the projected origin exists: every curve collection is empty and every
    // out-of-range item records the shared lookup's error.
    assert_bad_index(s.curves().item(0));
    assert_bad_index(s.lines().item(0));
    assert_bad_index(s.arcs().item(0));
    assert_bad_index(s.circles().item(0));
    assert_bad_index(s.points().item(999));
    assert_bad_index(s.geometric_constraints().item(0));
}

#[test]
fn kinds_without_creators_have_empty_collections() {
    let s = sketch();
    // No creator exists yet for these kinds; their collections are empty and behave like
    // any other out-of-range lookup.
    assert_eq!(s.ellipses().count(), 0);
    assert_eq!(s.elliptical_arcs().count(), 0);
    assert_eq!(s.conic_curves().count(), 0);
    assert_eq!(s.control_point_splines().count(), 0);
    assert_eq!(s.fitted_splines().count(), 0);
    assert_eq!(s.fixed_splines().count(), 0);
    assert_eq!(s.texts().count(), 0);
    assert_eq!(s.ellipses().item(0).err(), Some(SketchError::BadIndex));
    assert_eq!(
        s.elliptical_arcs().item(0).err(),
        Some(SketchError::BadIndex)
    );
    assert_eq!(s.conic_curves().item(0).err(), Some(SketchError::BadIndex));
    assert_eq!(
        s.control_point_splines().item(0).err(),
        Some(SketchError::BadIndex)
    );
    assert_eq!(
        s.fitted_splines().item(0).err(),
        Some(SketchError::BadIndex)
    );
    assert_eq!(s.fixed_splines().item(0).err(), Some(SketchError::BadIndex));
    assert_eq!(s.texts().item(0).err(), Some(SketchError::BadIndex));
}

#[test]
fn geometric_constraints_collection() {
    let mut s = sketch();
    // The midpoint creator submits a midpoint request, so exactly one constraint exists.
    let line = s
        .add_line_by_midpoint(Some(raw(1.0, 0.0)), Some(raw(3.0, 0.0)))
        .unwrap();
    assert_eq!(s.geometric_constraints().count(), 1);
    assert!(matches!(
        s.geometric_constraints().item(0).unwrap(),
        GeometricConstraint::MidPoint { line: l, .. } if *l == line
    ));
    // The two-point line creator submits no constraint; the count is unchanged.
    s.add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
        .unwrap();
    assert_eq!(s.geometric_constraints().count(), 1);
    assert_eq!(
        s.geometric_constraints().item(1).err(),
        Some(SketchError::BadIndex)
    );
}

#[test]
fn points_collection_and_handle_sharing() {
    let mut s = sketch();
    // Only the projected origin point exists.
    assert_eq!(s.points().count(), 1);

    // Raw inputs create a fresh point per endpoint (§2.3 Point3D rule).
    s.add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(2.0, 2.0)))
        .unwrap();
    assert_eq!(s.points().count(), 3);

    // A SketchPoint handle shares the point: no new point for the start (the raw end still
    // creates one), and the line references the origin directly.
    let handle = origin_handle(&s);
    let line = s
        .add_line_by_two_points(Some(handle), Some(raw(3.0, 3.0)))
        .unwrap();
    assert_eq!(s.points().count(), 4);
    let origin_id = s.points().entity_id(0).unwrap();
    assert_eq!(
        match s.entity_by_id(line).unwrap() {
            SketchEntity::Curve(c) => c.point_refs()[0],
            _ => panic!("not a curve"),
        },
        origin_id
    );
}
