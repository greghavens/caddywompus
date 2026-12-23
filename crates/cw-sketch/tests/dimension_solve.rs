//! Driving dimensions whose conflict with the sketch is indirect, through a chain of
//! constraints and other dimensions. Every dimension is created at its measured value and
//! solved with the rest of the sketch: one the others already imply fails with code 3 as
//! over-constrained and is not kept. The expected positions are the exact results these
//! sketches must give.

use cw_math::{Matrix4, Point3};
use cw_sketch::{
    CurveGeometry, DimensionId, DimensionOrientations, EntityId, PointArg, Sketch, SketchEntity,
    SketchError, SketchErrorCode, SketchPointHandle,
};

const TOL: f64 = 1e-9;

fn sketch() -> Sketch {
    Sketch::new("Solve", Matrix4::IDENTITY)
}

fn p(x: f64, y: f64) -> Point3 {
    Point3::new(x, y, 0.0)
}

fn point_at(s: &Sketch, id: EntityId) -> Point3 {
    match s.entity_by_id(id).expect("entity") {
        SketchEntity::Point(q) => q.geometry(),
        _ => panic!("not a point"),
    }
}

fn near(a: Point3, b: Point3) -> bool {
    a.distance_to(b) <= TOL
}

fn over_constrained() -> SketchError {
    SketchError::InvalidGeometry("over_constrained")
}

fn failed_to_solve() -> SketchError {
    SketchError::InvalidGeometry("failed_to_solve")
}

/// Every point of the sketch with its position, to show that nothing moved.
fn positions(s: &Sketch) -> Vec<(EntityId, Point3)> {
    s.iter()
        .filter_map(|e| match e {
            SketchEntity::Point(q) => Some((q.id(), q.geometry())),
            _ => None,
        })
        .collect()
}

fn radius(s: &Sketch, id: EntityId) -> f64 {
    match s.entity_by_id(id).expect("entity") {
        SketchEntity::Curve(c) => match c.geometry() {
            CurveGeometry::Circle(k) => k.radius(),
            other => panic!("not a circle: {other:?}"),
        },
        _ => panic!("not a curve"),
    }
}

fn centre(s: &Sketch, id: EntityId) -> Point3 {
    match s.entity_by_id(id).expect("entity") {
        SketchEntity::Curve(c) => match c.geometry() {
            CurveGeometry::Circle(k) => k.center(),
            other => panic!("not a circle: {other:?}"),
        },
        _ => panic!("not a curve"),
    }
}

/// The newest point of the sketch at `at` (the sketch origin point, made first, is only
/// chosen when nothing else is there).
fn point_id(s: &Sketch, at: Point3) -> EntityId {
    let mut found = None;
    for e in s.iter() {
        if let SketchEntity::Point(q) = e
            && near(q.geometry(), at)
        {
            found = Some(q.id());
        }
    }
    found.expect("a point there")
}

/// The line of the sketch from `a` to `b` (either way round).
fn line_id(s: &Sketch, a: Point3, b: Point3) -> EntityId {
    s.iter()
        .find_map(|e| match e {
            SketchEntity::Curve(c) => match c.geometry() {
                CurveGeometry::Line(l)
                    if (near(l.start(), a) && near(l.end(), b))
                        || (near(l.start(), b) && near(l.end(), a)) =>
                {
                    Some(c.id())
                }
                _ => None,
            },
            _ => None,
        })
        .expect("a line there")
}

/// The two-point rectangle (0,0)-(4,3), with horizontal and vertical constraints on its
/// sides when `constrained` (the API's rectangle adds none). Returns the four corners
/// bottom-left, bottom-right, top-right, top-left.
fn rectangle(s: &mut Sketch, constrained: bool) -> [EntityId; 4] {
    s.add_two_point_rectangle(PointArg::Raw(p(0.0, 0.0)), PointArg::Raw(p(4.0, 3.0)))
        .expect("rectangle");
    let corners = [p(0.0, 0.0), p(4.0, 0.0), p(4.0, 3.0), p(0.0, 3.0)];
    if constrained {
        for (i, horizontal) in [true, false, true, false].into_iter().enumerate() {
            let side = line_id(s, corners[i], corners[(i + 1) % 4]);
            if horizontal {
                s.add_horizontal(Some(side)).expect("horizontal");
            } else {
                s.add_vertical(Some(side)).expect("vertical");
            }
        }
    }
    corners.map(|c| point_id(s, c))
}

fn handle(s: &Sketch, id: EntityId) -> PointArg {
    PointArg::Handle(SketchPointHandle::new(s.id(), id, point_at(s, id)))
}

/// The triangle A(0,0), B(3,0), C(3,4): lines AB, BC and CA sharing their corners.
/// Returns the corners and the lines.
fn triangle(s: &mut Sketch) -> ([EntityId; 3], [EntityId; 3]) {
    let ab = s
        .add_line_by_two_points(
            Some(PointArg::Raw(p(0.0, 0.0))),
            Some(PointArg::Raw(p(3.0, 0.0))),
        )
        .expect("AB");
    let (a, b) = (point_id(s, p(0.0, 0.0)), point_id(s, p(3.0, 0.0)));
    let bc = s
        .add_line_by_two_points(Some(handle(s, b)), Some(PointArg::Raw(p(3.0, 4.0))))
        .expect("BC");
    let c = point_id(s, p(3.0, 4.0));
    let ca = s
        .add_line_by_two_points(Some(handle(s, c)), Some(handle(s, a)))
        .expect("CA");
    ([a, b, c], [ab, bc, ca])
}

fn aligned_at(
    s: &mut Sketch,
    a: EntityId,
    b: EntityId,
    text: Point3,
) -> Result<DimensionId, SketchError> {
    s.add_distance_dimension(a, b, DimensionOrientations::Aligned, text, true)
        .map(|d| d.id())
}

#[test]
fn a_dimension_implied_by_the_rest_of_the_sketch_is_over_constrained() {
    let mut s = sketch();
    let [bl, br, tr, tl] = rectangle(&mut s, true);
    let width = aligned_at(&mut s, bl, br, p(2.0, -1.0)).expect("bottom width");
    let width = s.dimension_by_id(width).expect("width");
    assert!(width.is_driving());
    assert!((width.value() - 4.0).abs() <= TOL);
    let before = positions(&s);
    // The top width is fixed by the bottom width and the verticals.
    let err = aligned_at(&mut s, tr, tl, p(2.0, 4.0)).unwrap_err();
    assert_eq!(err, over_constrained());
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(s.dimensions().len(), 1);
    assert_eq!(positions(&s), before);

    // Without the side constraints the top width is independent of the bottom one, and
    // driving it to 5 moves only its second point.
    let mut s = sketch();
    let [bl, br, tr, tl] = rectangle(&mut s, false);
    aligned_at(&mut s, bl, br, p(2.0, -1.0)).expect("bottom width");
    let before = positions(&s);
    let top = aligned_at(&mut s, tr, tl, p(2.0, 4.0)).expect("top width");
    assert_eq!(positions(&s), before);
    s.set_dimension_value(top, 5.0).expect("top width 5");
    assert!(near(point_at(&s, bl), p(0.0, 0.0)));
    assert!(near(point_at(&s, br), p(4.0, 0.0)));
    assert!(near(point_at(&s, tr), p(4.0, 3.0)));
    let moved = point_at(&s, tl);
    assert!(
        near(moved, p(-0.9999942589670354, 3.007576958274074)),
        "top-left at {moved:?}"
    );
}

#[test]
fn an_angle_moves_the_second_line_and_a_closing_length_is_over_constrained() {
    for (text, c_after) in [
        // Text inside the triangle: the interior angle at B.
        (p(2.6, 0.6), p(0.9999999999999991, 3.4641016151377544)),
        // Text right of B: the other sector.
        (p(3.6, 0.6), p(5.0, 3.4641016151377544)),
    ] {
        let mut s = sketch();
        let ([a, b, c], [ab, bc, ca]) = triangle(&mut s);
        aligned_at(&mut s, a, b, p(1.5, -1.0)).expect("AB = 3");
        aligned_at(&mut s, b, c, p(4.0, 2.0)).expect("BC = 4");
        let before = positions(&s);
        let angle = s
            .add_angular_dimension(ab, bc, text, true)
            .expect("angle at its measured 90 degrees");
        assert!((angle.value() - std::f64::consts::FRAC_PI_2).abs() <= TOL);
        assert_eq!(
            positions(&s),
            before,
            "creating at the measured value moves nothing"
        );
        s.set_dimension_value(angle.id(), 60f64.to_radians())
            .expect("60 degrees");
        assert!(near(point_at(&s, a), p(0.0, 0.0)));
        assert!(near(point_at(&s, b), p(3.0, 0.0)));
        assert!(
            near(point_at(&s, c), c_after),
            "C at {:?}, expected {c_after:?}",
            point_at(&s, c)
        );
        // CA is now fixed by AB, BC and the angle.
        let dims = s.dimensions().len();
        let before = positions(&s);
        let _ = ca;
        assert_eq!(
            aligned_at(&mut s, c, a, p(0.5, 3.0)).unwrap_err(),
            over_constrained()
        );
        assert_eq!(s.dimensions().len(), dims);
        assert_eq!(positions(&s), before);
    }
}

#[test]
fn with_three_sides_driving_the_angle_is_over_constrained() {
    let mut s = sketch();
    let ([a, b, c], [ab, bc, _]) = triangle(&mut s);
    aligned_at(&mut s, a, b, p(1.5, -1.0)).expect("AB = 3");
    aligned_at(&mut s, b, c, p(4.0, 2.0)).expect("BC = 4");
    aligned_at(&mut s, c, a, p(0.5, 3.0)).expect("CA = 5");
    let before = positions(&s);
    assert_eq!(
        s.add_angular_dimension(ab, bc, p(2.6, 0.6), true)
            .unwrap_err(),
        over_constrained()
    );
    assert_eq!(s.dimensions().len(), 3);
    assert_eq!(positions(&s), before);
}

#[test]
fn an_angle_alone_moves_the_second_lines_far_point_by_least_motion() {
    let mut s = sketch();
    let ([a, b, c], [ab, bc, _]) = triangle(&mut s);
    let angle = s
        .add_angular_dimension(ab, bc, p(2.6, 0.6), true)
        .expect("angle");
    s.set_dimension_value(angle.id(), 60f64.to_radians())
        .expect("60 degrees");
    assert!(near(point_at(&s, a), p(0.0, 0.0)));
    assert!(near(point_at(&s, b), p(3.0, 0.0)));
    let moved = point_at(&s, c);
    assert!(
        near(moved, p(1.695106447956401, 2.260141930608535)),
        "C at {moved:?}"
    );
}

#[test]
fn equal_circles_follow_one_diameter_and_the_other_fails_to_solve() {
    let mut s = sketch();
    let c1 = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(0.0, 0.0))), 1.0)
        .expect("c1");
    let c2 = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(5.0, 0.0))), 2.0)
        .expect("c2");
    // The second circle adapts to the first; both centres stay.
    s.add_equal(Some(c1), Some(c2)).expect("equal");
    assert!((radius(&s, c1) - 1.0).abs() <= TOL);
    assert!((radius(&s, c2) - 1.0).abs() <= TOL);
    assert!(near(centre(&s, c1), p(0.0, 0.0)) && near(centre(&s, c2), p(5.0, 0.0)));
    let d1 = s
        .add_diameter_dimension(c1, p(0.0, 2.0), true)
        .expect("diameter of c1");
    assert!((d1.value() - 2.0).abs() <= TOL);
    // c2's diameter follows from the equal constraint and c1's diameter.
    let err = s.add_diameter_dimension(c2, p(5.0, 3.0), true).unwrap_err();
    assert_eq!(err, failed_to_solve());
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(s.dimensions().len(), 1);
    // Driving c1 to 3 resizes both circles in place.
    s.set_dimension_value(d1.id(), 3.0).expect("diameter 3");
    assert!((radius(&s, c1) - 1.5).abs() <= TOL);
    assert!((radius(&s, c2) - 1.5).abs() <= TOL);
    assert!(near(centre(&s, c1), p(0.0, 0.0)) && near(centre(&s, c2), p(5.0, 0.0)));

    // Given the larger circle first, the smaller one grows to match it.
    let mut s = sketch();
    let c1 = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(0.0, 0.0))), 1.0)
        .expect("c1");
    let c2 = s
        .add_circle_by_center_radius(Some(PointArg::Raw(p(5.0, 0.0))), 2.0)
        .expect("c2");
    s.add_equal(Some(c2), Some(c1)).expect("equal");
    assert!((radius(&s, c1) - 2.0).abs() <= TOL);
    assert!((radius(&s, c2) - 2.0).abs() <= TOL);
}

#[test]
fn a_value_with_no_solution_is_kept_and_nothing_moves() {
    let mut s = sketch();
    let ([a, b, c], _) = triangle(&mut s);
    aligned_at(&mut s, a, b, p(1.5, -1.0)).expect("AB = 3");
    aligned_at(&mut s, b, c, p(4.0, 2.0)).expect("BC = 4");
    let ca = aligned_at(&mut s, c, a, p(0.5, 3.0)).expect("CA = 5");
    let before = positions(&s);
    // No triangle has sides 3, 4 and 8: the value is taken and the geometry stays.
    s.set_dimension_value(ca, 8.0).expect("CA = 8");
    let kept = s.dimension_by_id(ca).expect("CA");
    assert!((kept.value() - 8.0).abs() <= TOL);
    assert!(kept.is_driving());
    assert_eq!(positions(&s), before);
    // A reachable value then solves from where the geometry is.
    s.set_dimension_value(ca, 4.5).expect("CA = 4.5");
    assert!(near(point_at(&s, a), p(0.0, 0.0)));
    assert!(near(point_at(&s, b), p(3.0, 0.0)));
    let moved = point_at(&s, c);
    assert!(
        near(moved, p(2.208333333333335, 3.9208753982865723)),
        "C at {moved:?}"
    );
}

#[test]
fn making_an_implied_dimension_driving_reverts_it_to_driven() {
    let mut s = sketch();
    let [bl, br, tr, tl] = rectangle(&mut s, true);
    aligned_at(&mut s, bl, br, p(2.0, -1.0)).expect("bottom width");
    let top = s
        .add_distance_dimension(tr, tl, DimensionOrientations::Aligned, p(2.0, 4.0), false)
        .expect("driven top width")
        .id();
    let before = positions(&s);
    assert_eq!(
        s.set_dimension_is_driving(top, true).unwrap_err(),
        over_constrained()
    );
    assert!(!s.dimension_by_id(top).expect("top").is_driving());
    assert_eq!(positions(&s), before);
}

#[test]
fn aligned_horizontal_and_vertical_distances_between_level_points_are_independent() {
    let mut s = sketch();
    let a = s.add_point(Some(p(1.0, 1.0))).expect("a");
    let b = s.add_point(Some(p(4.0, 1.0))).expect("b");
    for (orientation, text, value) in [
        (DimensionOrientations::Aligned, p(2.0, 2.0), 3.0),
        (DimensionOrientations::Horizontal, p(2.0, 0.0), 3.0),
        (DimensionOrientations::Vertical, p(5.0, 0.0), 0.0),
    ] {
        let d = s
            .add_distance_dimension(a, b, orientation, text, true)
            .expect("independent");
        assert!((d.value() - value).abs() <= TOL);
    }
    assert_eq!(s.dimensions().len(), 3);

    // Off level, the third one is implied by the first two.
    let mut s = sketch();
    let a = s.add_point(Some(p(1.0, 1.0))).expect("a");
    let b = s.add_point(Some(p(4.0, 3.0))).expect("b");
    s.add_distance_dimension(a, b, DimensionOrientations::Aligned, p(2.0, 3.0), true)
        .expect("aligned");
    s.add_distance_dimension(a, b, DimensionOrientations::Horizontal, p(2.0, 0.0), true)
        .expect("horizontal");
    assert_eq!(
        s.add_distance_dimension(a, b, DimensionOrientations::Vertical, p(5.0, 0.0), true)
            .unwrap_err(),
        over_constrained()
    );
    assert_eq!(s.dimensions().len(), 2);
}
