//! The fully-constrained status of a sketch and of its points and curves, and the
//! auto-constrain validator's "already fully constrained" gate.

use cw_math::{Matrix4, Point3};
use cw_sketch::{
    DimensionOrientations, EntityId, PointArg, Sketch, SketchEntity, SketchError,
    SketchPointHandle, sketch::SketchCurveConstructionState,
};

fn sketch() -> Sketch {
    Sketch::new("Status", Matrix4::IDENTITY)
}

fn p(x: f64, y: f64) -> Point3 {
    Point3::new(x, y, 0.0)
}

fn origin(s: &Sketch) -> EntityId {
    s.iter().next().expect("origin point").id()
}

fn ends(s: &Sketch, curve: EntityId) -> Vec<EntityId> {
    match s.entity_by_id(curve).expect("curve") {
        SketchEntity::Curve(c) => c.point_refs().to_vec(),
        _ => panic!("not a curve"),
    }
}

fn line(s: &mut Sketch, a: Point3, b: Point3) -> EntityId {
    s.add_line_by_two_points(Some(PointArg::Raw(a)), Some(PointArg::Raw(b)))
        .expect("line")
}

fn status(s: &Sketch, id: EntityId) -> bool {
    s.entity_is_fully_constrained(id).expect("status")
}

#[test]
fn fresh_sketch_is_fully_constrained() {
    let s = sketch();
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, origin(&s)));
}

#[test]
fn free_line_and_point() {
    let mut s = sketch();
    let l = line(&mut s, p(1.0, 1.0), p(3.0, 2.0));
    let q = s.add_point(Some(p(5.0, 5.0))).expect("point");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(!status(&s, l));
    for e in ends(&s, l) {
        assert!(!status(&s, e));
    }
    assert!(!status(&s, q));
    assert!(status(&s, origin(&s)));
}

#[test]
fn line_on_origin_horizontal_dimensioned() {
    let mut s = sketch();
    let l = line(&mut s, p(0.0, 0.0), p(3.0, 0.0));
    let e = ends(&s, l);
    s.add_coincident(Some(e[0]), Some(origin(&s))).ok();
    s.add_horizontal(Some(l)).expect("horizontal");
    s.add_distance_dimension(
        e[0],
        e[1],
        DimensionOrientations::Aligned,
        p(1.5, 1.0),
        true,
    )
    .expect("dimension");
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, l));
    assert!(status(&s, e[1]));

    // A free point added after leaves the line settled and the sketch not.
    let q = s.add_point(Some(p(5.0, 5.0))).expect("point");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, l));
    assert!(!status(&s, q));
}

#[test]
fn horizontal_only_is_not_settled() {
    let mut s = sketch();
    let l = line(&mut s, p(1.0, 1.0), p(3.0, 1.0));
    s.add_horizontal(Some(l)).expect("horizontal");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(!status(&s, l));
}

#[test]
fn fixed_line_counts() {
    let mut s = sketch();
    let l = line(&mut s, p(1.0, 1.0), p(3.0, 2.0));
    for e in ends(&s, l) {
        s.set_is_fixed(e, true).expect("fix");
    }
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, l));
}

#[test]
fn one_fixed_end_settles_only_that_end() {
    let mut s = sketch();
    let l = line(&mut s, p(1.0, 1.0), p(3.0, 2.0));
    let e = ends(&s, l);
    s.set_is_fixed(e[0], true).expect("fix");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, e[0]));
    assert!(!status(&s, e[1]));
    assert!(!status(&s, l));
}

#[test]
fn circle_needs_centre_and_radius() {
    let mut s = sketch();
    let c = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(1.0, 1.0))), 2.0)
        .expect("circle");
    let centre = ends(&s, c)[0];
    s.set_is_fixed(centre, true).expect("fix");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, centre));
    assert!(!status(&s, c));

    s.add_diameter_dimension(c, p(3.0, 3.0), true)
        .expect("diameter");
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, c));
}

#[test]
fn driven_dimension_takes_part_but_settles_nothing() {
    let mut s = sketch();
    let l = line(&mut s, p(1.0, 1.0), p(3.0, 2.0));
    let e = ends(&s, l);
    s.add_distance_dimension(
        e[0],
        e[1],
        DimensionOrientations::Aligned,
        p(2.0, 3.0),
        false,
    )
    .expect("dimension");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(!status(&s, l));
}

#[test]
fn compute_succeeds() {
    let mut s = sketch();
    line(&mut s, p(1.0, 1.0), p(3.0, 2.0));
    assert!(s.compute());
    assert_eq!(s.is_fully_constrained(), Some(false));
}

#[test]
fn auto_constrain_refuses_a_fully_constrained_sketch() {
    let mut s = sketch();
    let l = line(&mut s, p(1.0, 1.0), p(3.0, 2.0));
    assert_eq!(s.create_auto_constrain_input().validate(), Ok(()));
    for e in ends(&s, l) {
        s.set_is_fixed(e, true).expect("fix");
    }
    assert_eq!(
        s.create_auto_constrain_input().validate(),
        Err(SketchError::AutoConstrainInput("fully_constrained"))
    );
}

#[test]
fn start_on_origin_settles_only_the_start() {
    let mut s = sketch();
    let l = line(&mut s, p(0.0, 0.0), p(3.0, 1.0));
    let e = ends(&s, l);
    s.add_coincident(Some(e[0]), Some(origin(&s))).ok();
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, e[0]));
    assert!(!status(&s, e[1]));
    assert!(!status(&s, l));
}

#[test]
fn fixed_line_leaves_its_points_free() {
    let mut s = sketch();
    let l = line(&mut s, p(1.0, 1.0), p(3.0, 2.0));
    s.set_is_fixed(l, true).expect("fix");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, l));
    for e in ends(&s, l) {
        assert!(!status(&s, e));
    }
}

#[test]
fn fixed_point_alone() {
    let mut s = sketch();
    let q = s.add_point(Some(p(1.0, 1.0))).expect("point");
    s.set_is_fixed(q, true).expect("fix");
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, q));
}

#[test]
fn rectangle_without_its_sides_held() {
    let mut s = sketch();
    let sides: Vec<EntityId> = s
        .add_two_point_rectangle(PointArg::Raw(p(0.0, 0.0)), PointArg::Raw(p(4.0, 2.0)))
        .expect("rectangle")
        .iter()
        .map(|c| c.id())
        .collect();
    let a = ends(&s, sides[0]);
    s.add_coincident(Some(a[0]), Some(origin(&s))).ok();
    s.add_distance_dimension(
        a[0],
        a[1],
        DimensionOrientations::Horizontal,
        p(2.0, -1.0),
        true,
    )
    .expect("dimension");
    let b = ends(&s, sides[1]);
    s.add_distance_dimension(
        b[0],
        b[1],
        DimensionOrientations::Vertical,
        p(5.0, 1.0),
        true,
    )
    .expect("dimension");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, a[0]));
    assert!(!status(&s, a[1]));
    for side in sides {
        assert!(!status(&s, side));
    }
}

#[test]
fn circle_states() {
    // Diameter alone: neither the centre nor the circle.
    let mut s = sketch();
    let c = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(1.0, 1.0))), 2.0)
        .expect("circle");
    s.add_diameter_dimension(c, p(3.0, 3.0), true)
        .expect("diameter");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(!status(&s, c));
    assert!(!status(&s, ends(&s, c)[0]));

    // A fixed circle holds its centre.
    let mut s = sketch();
    let c = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(1.0, 1.0))), 2.0)
        .expect("circle");
    s.set_is_fixed(c, true).expect("fix");
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, ends(&s, c)[0]));

    // Centre on the origin and a radius.
    let mut s = sketch();
    let c = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(0.0, 0.0))), 2.0)
        .expect("circle");
    let centre = ends(&s, c)[0];
    s.add_coincident(Some(centre), Some(origin(&s))).ok();
    s.add_radial_dimension(c, p(3.0, 3.0), true)
        .expect("radius");
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, c));
    assert!(status(&s, centre));
}

#[test]
fn two_perpendicular_lines_dimensioned() {
    let mut s = sketch();
    let a = line(&mut s, p(0.0, 0.0), p(3.0, 0.0));
    let ae = ends(&s, a);
    let b = s
        .add_line_by_two_points(
            Some(PointArg::Handle(SketchPointHandle::new(
                s.id(),
                ae[1],
                p(3.0, 0.0),
            ))),
            Some(PointArg::Raw(p(3.0, 2.0))),
        )
        .expect("line");
    let be = ends(&s, b);
    s.add_coincident(Some(ae[0]), Some(origin(&s))).ok();
    s.add_horizontal(Some(a)).expect("horizontal");
    s.add_perpendicular(Some(a), Some(b))
        .expect("perpendicular");
    s.add_distance_dimension(
        ae[0],
        ae[1],
        DimensionOrientations::Aligned,
        p(1.5, -1.0),
        true,
    )
    .expect("dimension");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, a));
    assert!(!status(&s, b));
    s.add_distance_dimension(
        be[0],
        be[1],
        DimensionOrientations::Aligned,
        p(4.0, 1.0),
        true,
    )
    .expect("dimension");
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, b));
}

#[test]
fn point_sliding_on_a_settled_line() {
    let mut s = sketch();
    let l = line(&mut s, p(0.0, 0.0), p(3.0, 0.0));
    let e = ends(&s, l);
    s.add_coincident(Some(e[0]), Some(origin(&s))).ok();
    s.add_horizontal(Some(l)).expect("horizontal");
    s.add_distance_dimension(
        e[0],
        e[1],
        DimensionOrientations::Aligned,
        p(1.5, 1.0),
        true,
    )
    .expect("dimension");
    let q = s.add_point(Some(p(1.0, 0.0))).expect("point");
    s.add_coincident(Some(q), Some(l)).expect("on line");
    assert_eq!(s.is_fully_constrained(), Some(false));
    assert!(status(&s, l));
    assert!(!status(&s, q));
}

#[test]
fn construction_line_is_treated_alike() {
    let mut s = sketch();
    let l = line(&mut s, p(0.0, 0.0), p(3.0, 0.0));
    s.set_construction_state(&[l], SketchCurveConstructionState::Construction)
        .expect("construction");
    let e = ends(&s, l);
    s.add_coincident(Some(e[0]), Some(origin(&s))).ok();
    s.add_horizontal(Some(l)).expect("horizontal");
    s.add_distance_dimension(
        e[0],
        e[1],
        DimensionOrientations::Aligned,
        p(1.5, 1.0),
        true,
    )
    .expect("dimension");
    assert_eq!(s.is_fully_constrained(), Some(true));
    assert!(status(&s, l));
}
