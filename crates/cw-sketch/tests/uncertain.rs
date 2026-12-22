//! Choices the crate makes where Fusion's behaviour is still open (see `UNCERTAIN.md`). Each
//! test pins the current choice and is ignored until a differential run against Fusion
//! confirms it; the choices with direct evidence (items 3, 4, 6, 11, 12, 14, 15, 16, 17, 18)
//! are active regressions here.
//!
//! Three choices are pinned by ignored unit tests inside the crate instead, because the public
//! API cannot construct them: the spline-mirror auxiliary-point rule (item 5, `sketch.rs`),
//! the spline-split divergence (item 7, `sketch.rs`) and the spline-trim divergence
//! (item 13, `sketch.rs`).

use cw_math::{Matrix4, Point3, Vector3};
use cw_sketch::creators::{PolygonInput, SplinePointArg};
use cw_sketch::{
    CurveGeometry, GeometricConstraint, MirrorInput, MirrorLineArg, PointArg, Sketch, SketchEntity,
    SketchError, SketchErrorCode, SketchPointHandle,
};

fn sketch() -> Sketch {
    Sketch::new("Draft", Matrix4::IDENTITY)
}

fn raw(x: f64, y: f64) -> PointArg {
    PointArg::Raw(Point3::new(x, y, 0.0))
}

fn curve_of(s: &Sketch, id: cw_sketch::EntityId) -> &cw_sketch::SketchCurve {
    match s.entity_by_id(id).expect("entity") {
        SketchEntity::Curve(c) => c,
        _ => panic!("not a curve"),
    }
}

/// is2D uses 1e-6 throughout: a point is 3D when |z| > 1e-6; a line is 2D when its start
/// point lies within 1e-6 of the sketch plane and its unit direction's z is within 1e-6, so a
/// line from the origin to (3, 3, z) stays 2D up to z of about 4.24e-6.
#[test]
fn is2d_epsilon() {
    let zs = [0.0, 1e-6, 1.01e-6, 2e-6, 4.2e-6, 4.3e-6, 1e-5];
    let mut s = sketch();
    let mut lines = Vec::new();
    for &z in &zs {
        lines.push(
            s.add_line_by_two_points(
                Some(PointArg::Raw(Point3::new(0.0, 0.0, 0.0))),
                Some(PointArg::Raw(Point3::new(3.0, 3.0, z))),
            )
            .unwrap(),
        );
    }
    let flags: Vec<bool> = lines.iter().map(|&id| curve_of(&s, id).is2d()).collect();
    assert_eq!(flags, vec![true, true, true, true, true, false, false]);
    let ends: Vec<(f64, bool)> = s
        .iter()
        .filter_map(|e| match e {
            SketchEntity::Point(p) if p.geometry().z != 0.0 => Some((p.geometry().z, p.is2d())),
            _ => None,
        })
        .collect();
    assert_eq!(
        ends,
        vec![
            (1e-6, true),
            (1.01e-6, false),
            (2e-6, false),
            (4.2e-6, false),
            (4.3e-6, false),
            (1e-5, false)
        ]
    );
    // The start point decides the offset test; a short line tilts out sooner.
    let mut s = sketch();
    let line = |s: &mut Sketch, a: Point3, b: Point3| {
        s.add_line_by_two_points(Some(PointArg::Raw(a)), Some(PointArg::Raw(b)))
            .unwrap()
    };
    let low = line(
        &mut s,
        Point3::new(0.0, 0.0, 0.9e-6),
        Point3::new(3.0, 3.0, 0.9e-6),
    );
    let high = line(
        &mut s,
        Point3::new(0.0, 0.0, 1.5e-6),
        Point3::new(3.0, 3.0, 1.5e-6),
    );
    let short = line(&mut s, Point3::ORIGIN, Point3::new(0.001, 0.0, 1e-8));
    assert!(curve_of(&s, low).is2d());
    assert!(!curve_of(&s, high).is2d());
    assert!(!curve_of(&s, short).is2d());
    // Circles: the centre's offset from the sketch plane is tested against 1e-6.
    let circle = |s: &mut Sketch, z: f64| {
        s.add_circle_by_center_radius(Some(PointArg::Raw(Point3::new(5.0, 0.0, z))), 1.0)
            .unwrap()
    };
    let on = circle(&mut s, 1e-6);
    let off = circle(&mut s, 1.1e-6);
    assert!(curve_of(&s, on).is2d());
    assert!(!curve_of(&s, off).is2d());
    // Splines: 2D when every control point is within 1e-6, or the control polygon lies in a
    // plane through the origin whose normal is within 1e-6 of Z.
    let spline = |s: &mut Sketch, pts: &[Point3]| {
        let args: Vec<SplinePointArg<'_>> = pts.iter().map(|p| SplinePointArg::Raw(*p)).collect();
        s.add_control_point_spline(&args, 3).unwrap()
    };
    let flat = spline(
        &mut s,
        &[
            Point3::ORIGIN,
            Point3::new(1.0, 1.0, 0.5e-6),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 0.0),
        ],
    );
    let bent = spline(
        &mut s,
        &[
            Point3::ORIGIN,
            Point3::new(1.0, 1.0, 2e-6),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(3.0, 1.0, 0.0),
        ],
    );
    let tilted = spline(
        &mut s,
        &[
            Point3::ORIGIN,
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(10.0, 10.0, 5e-6),
            Point3::new(0.0, 10.0, 5e-6),
        ],
    );
    assert!(curve_of(&s, flat).is2d());
    assert!(!curve_of(&s, bent).is2d());
    assert!(curve_of(&s, tilted).is2d());
}

/// The midpoint constraint target is checked (U-39 resolved): the outcome depends on whether
/// the midPoint input is a SketchPoint. Raw input → Fusion makes a point at the line's middle
/// and constrains it to the new line; a SketchPoint input → Fusion constrains the caller's
/// point. Both branches create a MidPoint constraint; the crate matches.
#[test]
fn midpoint_constraint_target() {
    // Raw midpoint: the constrained point is fresh and is not one of the line's endpoints.
    let mut s = sketch();
    let line = s
        .add_line_by_midpoint(Some(raw(1.0, 0.0)), Some(raw(3.0, 0.0)))
        .unwrap();
    let constrained = s
        .constraints()
        .iter()
        .find_map(|c| match c {
            GeometricConstraint::MidPoint { line: l, point } => Some((*l, *point)),
            _ => None,
        })
        .expect("midpoint constraint");
    assert_eq!(constrained.0, line);
    assert!(!curve_of(&s, line).point_refs().contains(&constrained.1));
    assert!(matches!(
        s.entity_by_id(constrained.1).unwrap(),
        SketchEntity::Point(_)
    ));

    // Handle midpoint: the constrained point is the caller's SketchPoint.
    let mut s = sketch();
    s.add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
        .unwrap();
    let caller = s
        .iter()
        .find_map(|e| match e {
            SketchEntity::Point(p)
                if p.geometry() == Point3::new(1.0, 0.0, 0.0) && !p.is_fixed() =>
            {
                Some(p.id())
            }
            _ => None,
        })
        .expect("caller point");
    let handle = SketchPointHandle::new(s.id(), caller, Point3::new(1.0, 0.0, 0.0));
    s.add_line_by_midpoint(Some(PointArg::Handle(handle)), Some(raw(3.0, 0.0)))
        .unwrap();
    let constrained = s
        .constraints()
        .iter()
        .find_map(|c| match c {
            GeometricConstraint::MidPoint { point, .. } => Some(*point),
            _ => None,
        })
        .expect("midpoint constraint");
    assert_eq!(constrained, caller);
}

/// The off-circle projection is checked: Fusion builds the circle from (centre, normal,
/// |start − centre|), takes its closest point to the given end — the radial projection along
/// the centre→end ray — and shares the caller's SketchPoint only when the computed point
/// equals the given one within the tolerance; otherwise a fresh point is created at the
/// projected position. The crate matches.
#[test]
fn arc_end_off_circle_projection() {
    let mut s = sketch();
    let id = s
        .add_arc_by_center_start_end(
            Some(raw(0.0, 0.0)),
            Some(raw(1.0, 0.0)),
            Some(raw(3.0, 3.0)),
            None,
        )
        .unwrap();
    let arc = match curve_of(&s, id).geometry() {
        CurveGeometry::Arc(a) => *a,
        _ => panic!("not an arc"),
    };
    let k = std::f64::consts::FRAC_1_SQRT_2;
    let end = arc.end_point();
    assert!((end.x - k).abs() < 1e-12);
    assert!((end.y - k).abs() < 1e-12);
    assert!(end.z.abs() < 1e-12);
    assert!((arc.radius() - 1.0).abs() < 1e-12);
    // The passed point (3, 3, 0) is not shared: no entity sits at it. The projected end
    // position gets a fresh point, and the refs are [centre, given start, fresh point] in
    // geometric order (this is the CCW case).
    assert_eq!(s.entity_count(), 5); // origin + centre + start + fresh end + arc
    assert!(!s.iter().any(
        |e| matches!(e, SketchEntity::Point(p) if p.geometry() == Point3::new(3.0, 3.0, 0.0))
    ));
    let refs = curve_of(&s, id).point_refs();
    assert_eq!(refs.len(), 3);
    match s.entity_by_id(refs[2]) {
        Some(SketchEntity::Point(p)) => assert!((p.geometry() - end).length() < 1e-12),
        _ => panic!("third ref is not a point"),
    }
}

fn point_at(s: &Sketch, id: cw_sketch::EntityId) -> Point3 {
    match s.entity_by_id(id).expect("entity") {
        SketchEntity::Point(p) => p.geometry(),
        _ => panic!("not a point"),
    }
}

fn close(a: Point3, b: Point3) -> bool {
    a.distance_to(b) < 1e-9
}

/// Mirror returns the direct mirrors in input order, then the points it created in creation
/// order: a line's start and end, an arc's centre, start and end. The mirrored arc runs
/// counter-clockwise from the mirror of the source's end to the mirror of its start.
#[test]
fn mirror_auxiliary_order() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(-1.0, 0.0)), Some(raw(-1.0, 1.0)))
        .unwrap();
    let arc = s
        .add_arc_by_center_start_sweep(
            Some(raw(0.0, 0.0)),
            Some(raw(2.0, 0.0)),
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
    let axis = s
        .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
        .unwrap();
    let out = s
        .mirror(
            &[MirrorInput::Entity(line), MirrorInput::Entity(arc)],
            Some(MirrorLineArg::Line(axis)),
        )
        .unwrap();
    assert_eq!(out.len(), 7);
    let expected = [
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(-2.0, 0.0, 0.0),
        Point3::new(0.0, 2.0, 0.0),
    ];
    for (id, p) in out[2..].iter().zip(expected) {
        assert!(close(point_at(&s, *id), p));
    }
    assert_eq!(curve_of(&s, out[0]).point_refs(), &out[2..4]);
    // The mirrored arc references its centre, its start (the mirror of the source end) and
    // its end (the mirror of the source start).
    assert_eq!(curve_of(&s, out[1]).point_refs(), &[out[4], out[6], out[5]]);
    match curve_of(&s, out[1]).geometry() {
        CurveGeometry::Arc(a) => {
            assert!(close(a.start_point(), Point3::new(0.0, 2.0, 0.0)));
            assert!(close(a.end_point(), Point3::new(-2.0, 0.0, 0.0)));
            assert!((a.normal() - Vector3::Z).length() < 1e-12);
        }
        _ => panic!("not an arc"),
    }
}

/// A source point is mirrored once per call: two lines sharing an end point share its
/// mirror, and a point input that is also a line end is a direct mirror the line reuses.
#[test]
fn mirror_shares_mirrored_points() {
    let mut s = sketch();
    let first = s
        .add_line_by_two_points(Some(raw(-1.0, 0.0)), Some(raw(-2.0, 0.0)))
        .unwrap();
    let q = curve_of(&s, first).point_refs()[1];
    let q_handle = SketchPointHandle::new(s.id(), q, Point3::new(-2.0, 0.0, 0.0));
    let second = s
        .add_line_by_two_points(Some(PointArg::Handle(q_handle)), Some(raw(-2.0, 1.0)))
        .unwrap();
    let axis = s
        .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
        .unwrap();
    let out = s
        .mirror(
            &[MirrorInput::Entity(first), MirrorInput::Entity(second)],
            Some(MirrorLineArg::Line(axis)),
        )
        .unwrap();
    // [L1', L2', P', Q', R'] — Q' once.
    assert_eq!(out.len(), 5);
    let expected = [
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
        Point3::new(2.0, 1.0, 0.0),
    ];
    for (id, p) in out[2..].iter().zip(expected) {
        assert!(close(point_at(&s, *id), p));
    }
    assert_eq!(curve_of(&s, out[1]).point_refs()[0], out[3]);

    // A point input is mirrored before the curves: it fills its own slot and the line
    // reuses it, so the line's other end is the only extra point.
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(-1.0, 0.0)), Some(raw(-2.0, 0.0)))
        .unwrap();
    let q = curve_of(&s, line).point_refs()[1];
    let axis = s
        .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
        .unwrap();
    let out = s
        .mirror(
            &[MirrorInput::Entity(line), MirrorInput::Entity(q)],
            Some(MirrorLineArg::Line(axis)),
        )
        .unwrap();
    assert_eq!(out.len(), 3);
    assert!(close(point_at(&s, out[1]), Point3::new(2.0, 0.0, 0.0)));
    assert!(close(point_at(&s, out[2]), Point3::new(1.0, 0.0, 0.0)));
    assert_eq!(curve_of(&s, out[0]).point_refs(), &[out[2], out[1]]);
}

fn line_ends(s: &Sketch, id: cw_sketch::EntityId) -> (Point3, Point3) {
    match curve_of(s, id).geometry() {
        CurveGeometry::Line(l) => (l.start(), l.end()),
        _ => panic!("not a line"),
    }
}

fn coincident_pairs(s: &Sketch) -> Vec<(cw_sketch::EntityId, cw_sketch::EntityId)> {
    s.constraints()
        .iter()
        .filter_map(|c| match c {
            GeometricConstraint::Coincident { first, second } => Some((*first, *second)),
            _ => None,
        })
        .collect()
}

/// Split returns the original first, then the new curve. The new piece runs between the
/// split point and the nearer end (split→end on a tie); both pieces share one junction
/// point. Off the curve the result is the original alone; a closed curve gives nothing.
#[test]
fn split_result_order_and_constraint() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
        .unwrap();
    let count = s.entity_count();
    let out = s.split(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
    assert_eq!(out.len(), 2);
    assert_eq!(out[0], line);
    let (a, b) = line_ends(&s, out[0]);
    assert!(close(a, Point3::new(0.0, 0.0, 0.0)) && close(b, Point3::new(1.0, 0.0, 0.0)));
    let (a, b) = line_ends(&s, out[1]);
    assert!(close(a, Point3::new(1.0, 0.0, 0.0)) && close(b, Point3::new(2.0, 0.0, 0.0)));
    // One new junction point shared by both pieces; a line split adds no constraint.
    assert_eq!(s.entity_count(), count + 2);
    assert_eq!(
        curve_of(&s, out[0]).point_refs()[1],
        curve_of(&s, out[1]).point_refs()[0]
    );
    assert!(s.constraints().is_empty());

    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
        .unwrap();
    let out = s.split(line, Point3::new(0.5, 0.0, 0.0), true).unwrap();
    assert_eq!(out[0], line);
    let (a, b) = line_ends(&s, out[0]);
    assert!(close(a, Point3::new(0.5, 0.0, 0.0)) && close(b, Point3::new(2.0, 0.0, 0.0)));
    let (a, b) = line_ends(&s, out[1]);
    assert!(close(a, Point3::new(0.0, 0.0, 0.0)) && close(b, Point3::new(0.5, 0.0, 0.0)));
    assert_eq!(
        s.split(line, Point3::new(1.0, 0.5, 0.0), true).unwrap(),
        vec![line]
    );
    let circle = s
        .add_circle_by_center_radius(Some(raw(5.0, 0.0)), 1.0)
        .unwrap();
    assert!(
        s.split(circle, Point3::new(6.0, 0.0, 0.0), true)
            .unwrap()
            .is_empty()
    );

    // An arc split gives the new arc its own centre point and, with createConstraints, a
    // concentric constraint to the original.
    let mut s = sketch();
    let arc = s
        .add_arc_by_center_start_sweep(
            Some(raw(0.0, 0.0)),
            Some(raw(1.0, 0.0)),
            std::f64::consts::PI,
        )
        .unwrap();
    let out = s.split(arc, Point3::new(0.0, 1.0, 0.0), true).unwrap();
    let centre = curve_of(&s, out[0]).point_refs()[0];
    let new_centre = curve_of(&s, out[1]).point_refs()[0];
    assert_ne!(centre, new_centre);
    assert!(close(point_at(&s, new_centre), Point3::ORIGIN));
    assert_eq!(
        s.constraints(),
        &[GeometricConstraint::Concentric {
            first: arc,
            second: out[1]
        }]
    );
}

/// A middle cut returns the two pieces in order and deletes the original; with
/// createConstraints the pieces are collinear and each new boundary point is tied to the
/// curve that cut it. An end cut shortens the line in place; with no cutter the line is
/// deleted; a pick on a crossing fails with code 3.
#[test]
fn trim_result_order_and_constraint() {
    let scene = || {
        let mut s = sketch();
        let line = s
            .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
            .unwrap();
        let a = s
            .add_line_by_two_points(Some(raw(0.5, -1.0)), Some(raw(0.5, 1.0)))
            .unwrap();
        let b = s
            .add_line_by_two_points(Some(raw(1.5, -1.0)), Some(raw(1.5, 1.0)))
            .unwrap();
        (s, line, a, b)
    };
    let (mut s, line, cutter_a, cutter_b) = scene();
    let out = s.trim(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
    assert_eq!(out.len(), 2);
    assert!(s.entity_by_id(line).is_none());
    let (a, b) = line_ends(&s, out[0]);
    assert!(close(a, Point3::new(0.0, 0.0, 0.0)) && close(b, Point3::new(0.5, 0.0, 0.0)));
    let (a, b) = line_ends(&s, out[1]);
    assert!(close(a, Point3::new(1.5, 0.0, 0.0)) && close(b, Point3::new(4.0, 0.0, 0.0)));
    let left_end = curve_of(&s, out[0]).point_refs()[1];
    let right_start = curve_of(&s, out[1]).point_refs()[0];
    assert!(close(point_at(&s, left_end), Point3::new(0.5, 0.0, 0.0)));
    assert!(close(point_at(&s, right_start), Point3::new(1.5, 0.0, 0.0)));
    assert!(s.constraints().contains(&GeometricConstraint::Collinear {
        first: out[0],
        second: out[1]
    }));
    assert_eq!(
        coincident_pairs(&s),
        vec![(left_end, cutter_a), (right_start, cutter_b)]
    );
    assert_eq!(s.constraints().len(), 3);

    let (mut s, line, _, _) = scene();
    s.trim(line, Point3::new(1.0, 0.0, 0.0), false).unwrap();
    assert!(s.constraints().is_empty());

    let (mut s, line, _, _) = scene();
    assert_eq!(
        s.trim(line, Point3::new(0.2, 0.0, 0.0), true).unwrap(),
        vec![line]
    );
    let (a, b) = line_ends(&s, line);
    assert!(close(a, Point3::new(0.5, 0.0, 0.0)) && close(b, Point3::new(4.0, 0.0, 0.0)));

    let (mut s, line, _, _) = scene();
    let err = s.trim(line, Point3::new(0.5, 0.0, 0.0), true).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);

    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
        .unwrap();
    assert!(
        s.trim(line, Point3::new(1.0, 0.0, 0.0), true)
            .unwrap()
            .is_empty()
    );
    assert!(s.entity_by_id(line).is_none());
}

/// Arcs trim like lines: a middle cut gives two arcs, the second with a new centre point,
/// tied concentric, each new boundary point tied to the cutter; a start-side pick shortens
/// the arc in place.
#[test]
fn arc_trim_middle_and_end() {
    let scene = || {
        let mut s = sketch();
        let arc = s
            .add_arc_by_center_start_sweep(
                Some(raw(0.0, 0.0)),
                Some(raw(1.0, 0.0)),
                std::f64::consts::PI,
            )
            .unwrap();
        let cutter = s
            .add_line_by_two_points(Some(raw(-2.0, 0.5)), Some(raw(2.0, 0.5)))
            .unwrap();
        (s, arc, cutter)
    };
    let k = 0.75_f64.sqrt();
    let (mut s, arc, cutter) = scene();
    let out = s.trim(arc, Point3::new(0.0, 1.0, 0.0), true).unwrap();
    assert_eq!(out.len(), 2);
    assert!(s.entity_by_id(arc).is_none());
    let ends = |s: &Sketch, id| match curve_of(s, id).geometry() {
        CurveGeometry::Arc(a) => (a.start_point(), a.end_point()),
        _ => panic!("not an arc"),
    };
    let (a, b) = ends(&s, out[0]);
    assert!(close(a, Point3::new(1.0, 0.0, 0.0)) && close(b, Point3::new(k, 0.5, 0.0)));
    let (a, b) = ends(&s, out[1]);
    assert!(close(a, Point3::new(-k, 0.5, 0.0)) && close(b, Point3::new(-1.0, 0.0, 0.0)));
    let c0 = curve_of(&s, out[0]).point_refs()[0];
    let c1 = curve_of(&s, out[1]).point_refs()[0];
    assert_ne!(c0, c1);
    assert!(close(point_at(&s, c1), Point3::ORIGIN));
    assert!(s.constraints().contains(&GeometricConstraint::Concentric {
        first: out[0],
        second: out[1]
    }));
    let tied: Vec<_> = coincident_pairs(&s)
        .into_iter()
        .filter(|(_, c)| *c == cutter)
        .collect();
    assert_eq!(tied.len(), 2);

    let (mut s, arc, _) = scene();
    assert_eq!(
        s.trim(arc, Point3::new(0.95, 0.2, 0.0), true).unwrap(),
        vec![arc]
    );
    let (a, b) = ends(&s, arc);
    assert!(close(a, Point3::new(k, 0.5, 0.0)) && close(b, Point3::new(-1.0, 0.0, 0.0)));
}

/// Fitted splines are full trim participants: an end pick cuts the spline back to the
/// crossing (a new spline through the crossing and the remaining fit points), a middle pick
/// gives two new splines, and a spline bounds the trim of a line it crosses.
#[test]
fn spline_trim() {
    let fit = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(1.0, 1.0, 0.0),
        Point3::new(2.0, 0.0, 0.0),
        Point3::new(3.0, 1.0, 0.0),
    ];
    let spline_in = |s: &mut Sketch| {
        let args: Vec<SplinePointArg<'_>> = fit.iter().map(|p| SplinePointArg::Raw(*p)).collect();
        s.add_fitted_spline(&args).unwrap()
    };
    let fit_of = |s: &Sketch, id| match curve_of(s, id).geometry() {
        CurveGeometry::FittedSpline { fit_points, .. } => fit_points.clone(),
        other => panic!("expected a fitted spline, got {other:?}"),
    };
    // Remove-start: the new spline starts at the crossing with x = 1.5.
    let mut s = sketch();
    let spline = spline_in(&mut s);
    s.add_line_by_two_points(Some(raw(1.5, -2.0)), Some(raw(1.5, 2.0)))
        .unwrap();
    let out = s.trim(spline, Point3::new(0.5, 0.6, 0.0), true).unwrap();
    assert_eq!(out.len(), 1);
    assert!(s.entity_by_id(spline).is_none());
    let pts = fit_of(&s, out[0]);
    assert!((pts[0].x - 1.5).abs() < 1e-6);
    assert_eq!(pts[1..], fit[2..]);
    // Remove-end: the new spline ends at the crossing.
    let mut s = sketch();
    let spline = spline_in(&mut s);
    s.add_line_by_two_points(Some(raw(1.5, -2.0)), Some(raw(1.5, 2.0)))
        .unwrap();
    let out = s.trim(spline, Point3::new(2.5, 0.4, 0.0), true).unwrap();
    let pts = fit_of(&s, out[0]);
    assert_eq!(pts[..2], fit[..2]);
    assert!((pts[2].x - 1.5).abs() < 1e-6);
    // Remove-middle between x = 1.5 and x = 2.5: two new splines.
    let mut s = sketch();
    let spline = spline_in(&mut s);
    for x in [1.5, 2.5] {
        s.add_line_by_two_points(Some(raw(x, -2.0)), Some(raw(x, 2.0)))
            .unwrap();
    }
    let out = s.trim(spline, Point3::new(2.0, 0.0, 0.0), true).unwrap();
    assert_eq!(out.len(), 2);
    let (first, second) = (fit_of(&s, out[0]), fit_of(&s, out[1]));
    assert_eq!(first[..2], fit[..2]);
    assert!((first[2].x - 1.5).abs() < 1e-6);
    assert!((second[0].x - 2.5).abs() < 1e-6);
    assert_eq!(second[1], fit[3]);
    // The spline as a cutter: the line y = 0.5 is bounded by its crossings.
    let mut s = sketch();
    spline_in(&mut s);
    let line = s
        .add_line_by_two_points(Some(raw(-1.0, 0.5)), Some(raw(4.0, 0.5)))
        .unwrap();
    let out = s.trim(line, Point3::new(-0.5, 0.5, 0.0), true).unwrap();
    assert_eq!(out, vec![line]);
    let (a, _) = line_ends(&s, line);
    assert!(a.x > 0.0 && a.x < 1.0 && (a.y - 0.5).abs() < 1e-9);
}

/// Trim of an arc through the public calls: the upper unit semicircle cut by a vertical
/// line through its apex. Picking the start side removes the start quarter and the arc is
/// modified in place (case a); the other quarter and the rest of the sketch are kept.
#[test]
fn arc_trim_keeps_the_unpicked_quarter() {
    let mut s = sketch();
    let arc = s
        .add_arc_by_center_start_sweep(
            Some(raw(0.0, 0.0)),
            Some(raw(1.0, 0.0)),
            std::f64::consts::PI,
        )
        .unwrap();
    s.add_line_by_two_points(Some(raw(0.0, -2.0)), Some(raw(0.0, 2.0)))
        .unwrap();
    let out = s.trim(arc, Point3::new(0.7, 0.7, 0.0), true).unwrap();
    assert_eq!(out, vec![arc]);
    match curve_of(&s, arc).geometry() {
        CurveGeometry::Arc(a) => {
            assert!((a.sweep() - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
            assert!(a.start_point().distance_to(Point3::new(0.0, 1.0, 0.0)) < 1e-12);
            assert!(a.end_point().distance_to(Point3::new(-1.0, 0.0, 0.0)) < 1e-12);
        }
        other => panic!("expected an arc, got {other:?}"),
    }
}

/// Mirrored points are always fresh points (mirroring the invisible projected origin gives an
/// ordinary visible point); mirrored curves copy the source's construction and centerline
/// flags and are otherwise fresh.
#[test]
fn mirror_copies_get_fresh_flags() {
    let mut s = sketch();
    let origin = s
        .iter()
        .find_map(|e| match e {
            SketchEntity::Point(p) if p.is_projected() => Some(p.id()),
            _ => None,
        })
        .expect("projected origin");
    let out = s
        .mirror(
            &[MirrorInput::Entity(origin)],
            Some(MirrorLineArg::Projected {
                point: Point3::ORIGIN,
                direction: Vector3::X,
            }),
        )
        .unwrap();
    assert_eq!(out.len(), 1);
    let copy = match s.entity_by_id(out[0]).unwrap() {
        SketchEntity::Point(p) => p,
        _ => panic!("not a point"),
    };
    assert!(copy.is_visible());
    assert!(!copy.is_fixed());
    assert!(!copy.is_reference());
    assert!(!copy.is_projected());
    let source = match s.entity_by_id(origin).unwrap() {
        SketchEntity::Point(p) => p,
        _ => panic!("not a point"),
    };
    assert!(source.is_projected() && !source.is_visible());

    // Curves: construction and centerline are copied.
    let mut s = sketch();
    let construction = s
        .add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(2.0, 1.0)))
        .unwrap();
    let centerline = s
        .add_line_by_two_points(Some(raw(1.0, 2.0)), Some(raw(2.0, 2.0)))
        .unwrap();
    s.set_construction_state(
        &[construction],
        cw_sketch::sketch::SketchCurveConstructionState::Construction,
    )
    .unwrap();
    s.set_centerline_state(
        &[centerline],
        cw_sketch::sketch::SketchLineCenterlineState::Centerline,
    )
    .unwrap();
    let out = s
        .mirror(
            &[
                MirrorInput::Entity(construction),
                MirrorInput::Entity(centerline),
            ],
            Some(MirrorLineArg::Projected {
                point: Point3::ORIGIN,
                direction: Vector3::Y,
            }),
        )
        .unwrap();
    assert!(curve_of(&s, out[0]).is_construction());
    assert!(!curve_of(&s, out[0]).is_centerline());
    assert!(curve_of(&s, out[1]).is_centerline());
    assert!(!curve_of(&s, out[1]).is_construction());
    assert!(!curve_of(&s, out[1]).is_fixed());
    assert!(curve_of(&s, out[1]).is_visible());
    assert!(!curve_of(&s, out[1]).is_reference());
}

/// Mirror holds a line symmetric through its two end points (one symmetry constraint per
/// end point pair, none on the curves) and a circle through one curve-level constraint;
/// each references the mirror line.
#[test]
fn mirror_symmetry_attaches_to_curves() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(-1.0, 0.0)), Some(raw(-1.0, 1.0)))
        .unwrap();
    let axis = s
        .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
        .unwrap();
    let out = s
        .mirror(
            &[MirrorInput::Entity(line)],
            Some(MirrorLineArg::Line(axis)),
        )
        .unwrap();
    let ends = curve_of(&s, line).point_refs().to_vec();
    assert_eq!(
        s.constraints(),
        &[
            GeometricConstraint::Symmetry {
                first: ends[0],
                second: out[1],
                line: axis
            },
            GeometricConstraint::Symmetry {
                first: ends[1],
                second: out[2],
                line: axis
            },
        ]
    );
    assert!(close(point_at(&s, out[1]), Point3::new(1.0, 0.0, 0.0)));
    assert!(close(point_at(&s, out[2]), Point3::new(1.0, 1.0, 0.0)));

    let mut s = sketch();
    let circle = s
        .add_circle_by_center_radius(Some(raw(-3.0, 0.0)), 1.0)
        .unwrap();
    let axis = s
        .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
        .unwrap();
    let out = s
        .mirror(
            &[MirrorInput::Entity(circle)],
            Some(MirrorLineArg::Line(axis)),
        )
        .unwrap();
    assert_eq!(
        s.constraints(),
        &[GeometricConstraint::Symmetry {
            first: circle,
            second: out[0],
            line: axis
        }]
    );
}

/// Fusion's per-check mirror failures (§6.6). Every check fails with code 3 and an empty
/// result (checked 2026-12-21). Fusion validates the entries in input order before resolving
/// the axis, so a simultaneous entry-and-axis fault reports the entry error. The messages are
/// the crate's own wording.
#[test]
fn mirror_check_codes_and_messages() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(-1.0, 0.0)), Some(raw(-1.0, 1.0)))
        .unwrap();
    let axis_id = s
        .add_line_by_two_points(Some(raw(0.0, -1.0)), Some(raw(0.0, 1.0)))
        .unwrap();
    let axis = MirrorLineArg::Line(axis_id);

    // 1. empty array — checked before the null mirrorLine.
    let err = s.mirror(&[], None).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "sketchEntities is empty");

    // 2. null mirrorLine — the check-specific message, not the generic null-argument
    // pattern.
    let err = s.mirror(&[MirrorInput::Null], None).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "mirrorLine was not supplied");

    // 3. null entry.
    let err = s.mirror(&[MirrorInput::Null], Some(axis)).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "sketchEntities holds a null entry");

    // 5. foreign entry.
    let err = s
        .mirror(&[MirrorInput::Foreign(99, 0)], Some(axis))
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "an entry of sketchEntities belongs to a different sketch"
    );

    // 6. foreign mirrorLine.
    let err = s
        .mirror(
            &[MirrorInput::Entity(line)],
            Some(MirrorLineArg::Foreign(99)),
        )
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "the mirrorLine sketch line belongs to a different sketch"
    );

    // 7. unsupported mirrorLine type.
    let err = s
        .mirror(
            &[MirrorInput::Entity(line)],
            Some(MirrorLineArg::Unsupported),
        )
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "mirrorLine must be a sketch line, a straight B-Rep edge, a planar B-Rep face, a construction axis or a construction plane"
    );

    // 8. unreducible mirrorLine.
    let err = s
        .mirror(
            &[MirrorInput::Entity(line)],
            Some(MirrorLineArg::Unreducible),
        )
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "mirrorLine does not project to a line in this sketch"
    );

    // 8b. precedence: the entries are validated before the axis, so a null entry with an
    // unreducible axis reports the entry error.
    let err = s
        .mirror(&[MirrorInput::Null], Some(MirrorLineArg::Unreducible))
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "sketchEntities holds a null entry");

    // 9. mirrorLine also among the entities.
    let err = s
        .mirror(
            &[MirrorInput::Entity(line), MirrorInput::Entity(axis_id)],
            Some(axis),
        )
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "mirrorLine is also listed in sketchEntities");

    // Every failure leaves the sketch untouched.
    assert_eq!(s.entity_count(), 7); // origin + line + axis, each with its points
}

/// The point-resolution checks are code-2 internal failures, one key per creator argument
/// (checked 2026-12-21). Drive the real creator path: a handle naming a deleted point does not
/// resolve, and the creator fails code 2 naming the argument that did not resolve.
#[test]
fn point_check_keys() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(1.0, 0.0)))
        .unwrap();
    let start_id = curve_of(&s, line).point_refs()[0];
    let handle = SketchPointHandle::new(s.id(), start_id, Point3::ORIGIN);
    s.delete_entity(start_id);
    let err = s
        .add_line_by_two_points(Some(PointArg::Handle(handle)), Some(raw(2.0, 0.0)))
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
    assert_eq!(
        err.message(),
        "internal check failed: startPoint does not name a point of this sketch"
    );

    // The arc creator names its own argument.
    let mut s = sketch();
    let seed = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(0.5, 0.0)))
        .unwrap();
    let centre_id = curve_of(&s, seed).point_refs()[0];
    let centre_handle = SketchPointHandle::new(s.id(), centre_id, Point3::ORIGIN);
    s.delete_entity(centre_id);
    let err = s
        .add_arc_by_center_start_end(
            Some(PointArg::Handle(centre_handle)),
            Some(raw(1.0, 0.0)),
            Some(raw(0.0, 1.0)),
            None,
        )
        .unwrap_err();
    assert_eq!(
        err.message(),
        "internal check failed: centerPoint does not name a point of this sketch"
    );

    // The midpoint line creator names midPoint.
    let mut s = sketch();
    let seed = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(0.5, 0.0)))
        .unwrap();
    let mid_id = curve_of(&s, seed).point_refs()[0];
    let mid_handle = SketchPointHandle::new(s.id(), mid_id, Point3::ORIGIN);
    s.delete_entity(mid_id);
    let before = s.entity_count();
    let err = s
        .add_line_by_midpoint(Some(PointArg::Handle(mid_handle)), Some(raw(1.0, 0.0)))
        .unwrap_err();
    assert_eq!(err, SketchError::InternalValidation("mid_point_unresolved"));
    assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
    assert_eq!(s.entity_count(), before);
}

/// The polygon duplicate error is checked (item 14): Fusion refuses to add a polygon
/// constraint identical to one already present, and the add fails code 3 with a message
/// naming the duplicate constraint (the crate's own wording). The failed add leaves nothing
/// behind (the fixture leaves one polygon), so the crate aborts before pushing entities.
#[test]
fn polygon_duplicate_constraint_error() {
    let mut s = sketch();
    let scribed = || {
        PolygonInput::scribed(
            PointArg::Raw(Point3::new(2.0, 2.0, 0.0)),
            4,
            0.0,
            1.0,
            false,
        )
    };
    let first = s.add_polygon(scribed()).unwrap();
    assert_eq!(first.len(), 4);
    let entities_after_first = s.entity_count();
    let constraints_after_first = s.constraints().len();

    // The identical second call fails with code 3.
    let err = s.add_polygon(scribed()).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "the polygon could not be constrained: an identical polygon constraint already exists"
    );
    // Atomic: the duplicate call left the sketch untouched.
    assert_eq!(s.entity_count(), entities_after_first);
    assert_eq!(s.constraints().len(), constraints_after_first);

    // A different polygon (rotated start angle) is not a duplicate: its constraint is added.
    let _rotated = s
        .add_polygon(PolygonInput::scribed(
            PointArg::Raw(Point3::new(2.0, 2.0, 0.0)),
            4,
            std::f64::consts::FRAC_PI_4,
            1.0,
            false,
        ))
        .unwrap();
    assert_eq!(s.constraints().len(), constraints_after_first + 1);
}

/// The conic rho failure is checked (item 16): Fusion rejects `rho <= 0.0 || 1.0 <= rho` with
/// code 3 — the strict open interval (0, 1). The crate's `InvalidArgument("rhoValue")` fails
/// with the same code. The crate additionally rejects non-finite rho: the reference's two
/// comparisons are both false for NaN, so the reference lets NaN through (crate hardening,
/// registered in item 16).
#[test]
fn conic_rho_boundaries() {
    let mut s = sketch();
    let start = Point3::new(0.0, 0.0, 0.0);
    let end = Point3::new(2.0, 0.0, 0.0);
    let apex = Point3::new(1.0, 1.0, 0.0);
    for rho in [0.0, 1.0, -0.5, 1.5, f64::NAN] {
        let err = s.add_conic(start, end, apex, rho).unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "rhoValue must lie strictly between 0 and 1");
    }
    // The strict open interval accepts 0.5; the stored conic carries the rho.
    let id = s.add_conic(start, end, apex, 0.5).unwrap();
    match curve_of(&s, id).geometry() {
        CurveGeometry::Conic { rho, .. } => assert_eq!(*rho, 0.5),
        _ => panic!("not a conic"),
    }
}

/// The fitted-spline creator is checked (item 15): the reference's API takes no degree (it
/// takes only the fitPoints collection) and checks the collection count before examining the
/// entries — fewer than two items fail code 3 without inspecting them, and a null/invalid
/// entry in a collection of two or more fails code 3 with a per-entry error. The crate
/// matches, including the count-first ordering.
#[test]
fn fitted_spline_length_and_entry_errors() {
    let mut s = sketch();
    // Fewer than two items: the length error wins regardless of entry validity.
    let err = s.add_fitted_spline(&[]).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "at least two fit points are required");
    let one = [SplinePointArg::Raw(Point3::new(0.0, 0.0, 0.0))];
    assert_eq!(
        s.add_fitted_spline(&one).unwrap_err().message(),
        "at least two fit points are required"
    );
    let one_bad = [SplinePointArg::Other];
    assert_eq!(
        s.add_fitted_spline(&one_bad).unwrap_err().message(),
        "at least two fit points are required"
    );
    // Two or more items with an invalid entry: the per-entry error.
    let bad = [
        SplinePointArg::Raw(Point3::new(0.0, 0.0, 0.0)),
        SplinePointArg::Other,
    ];
    let err = s.add_fitted_spline(&bad).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "fitPoints holds a missing or unusable entry");
    // Two valid points: the cubic fitted spline is created (degree fixed at 3).
    let two = [
        SplinePointArg::Raw(Point3::new(0.0, 0.0, 0.0)),
        SplinePointArg::Raw(Point3::new(1.0, 1.0, 0.0)),
    ];
    let id = s.add_fitted_spline(&two).unwrap();
    match curve_of(&s, id).geometry() {
        CurveGeometry::FittedSpline {
            degree, fit_points, ..
        } => {
            assert_eq!(*degree, 3);
            assert_eq!(fit_points.len(), 2);
        }
        _ => panic!("not a fitted spline"),
    }
}

/// §22.1 fixture: fillet AB,BD with hints A,D and radius 0.2 trims at (4.8,1) and (5,1.2),
/// and adds two tangency constraints (U-42 resolved for the tested pairs). The crate matches:
/// each input keeps its hint-side endpoint and its corner-side endpoint is replaced by the
/// tangency point, the arc sits at the inner offset centre, and one Tangent constraint per
/// input is recorded (the reference submits point-on-curve type-1 pairs instead).
#[test]
fn fillet_line_line_trim_and_tangents() {
    let mut s = sketch();
    let ab = s
        .add_line_by_two_points(Some(raw(1.0, 1.0)), Some(raw(5.0, 1.0)))
        .unwrap();
    let bd = s
        .add_line_by_two_points(Some(raw(5.0, 1.0)), Some(raw(5.0, 4.0)))
        .unwrap();
    let arc = s
        .add_fillet(Some(ab), raw(1.0, 1.0), Some(bd), raw(5.0, 4.0), 0.2)
        .unwrap();
    // Trims: AB keeps A=(1,1) and trims to (4.8,1); BD trims to (5,1.2) and keeps D=(5,4).
    let (ab_start, ab_end) = match curve_of(&s, ab).geometry() {
        CurveGeometry::Line(l) => (l.start(), l.end()),
        _ => panic!("not a line"),
    };
    assert_eq!(ab_start, Point3::new(1.0, 1.0, 0.0));
    assert!((ab_end.x - 4.8).abs() < 1e-12);
    assert_eq!(ab_end.y, 1.0);
    let (bd_start, bd_end) = match curve_of(&s, bd).geometry() {
        CurveGeometry::Line(l) => (l.start(), l.end()),
        _ => panic!("not a line"),
    };
    assert_eq!(bd_start.x, 5.0);
    assert!((bd_start.y - 1.2).abs() < 1e-12);
    assert_eq!(bd_end, Point3::new(5.0, 4.0, 0.0));
    // The arc: radius 0.2, centre at the inner offset intersection (4.8,1.2).
    let arc_geom = match curve_of(&s, arc).geometry() {
        CurveGeometry::Arc(a) => *a,
        _ => panic!("not an arc"),
    };
    assert!((arc_geom.radius() - 0.2).abs() < 1e-12);
    assert!((arc_geom.center().x - 4.8).abs() < 1e-12);
    assert!((arc_geom.center().y - 1.2).abs() < 1e-12);
    // Two tangency constraints, one per trimmed input.
    let tangents: Vec<(cw_sketch::EntityId, cw_sketch::EntityId)> = s
        .constraints()
        .iter()
        .filter_map(|c| match c {
            GeometricConstraint::Tangent { first, second } => Some((*first, *second)),
            _ => None,
        })
        .collect();
    assert_eq!(tangents, vec![(arc, ab), (arc, bd)]);
}

/// Blend-curve validation and construction. The reference facts are settled
/// (item 18): the blend is a constrained spline (`SketchFittedSpline` at the API level), not
/// a tangent arc; Fusion adds one continuity constraint per end (tangent under G1,
/// curvature under G2) and no trims; every failure is code 3 — a null curve or point, the
/// same curve twice, a foreign curve, a closed curve, an uncomputable blend. The validation
/// arms below pin the checked reference behaviour; the last part builds a valid blend.
#[test]
fn blend_curve_validation_and_construction() {
    let mut s = sketch();
    let l1 = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
        .unwrap();
    let l2 = s
        .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(2.0, 1.0)))
        .unwrap();
    // The same curve twice: code 3.
    let err = s
        .add_blend_curve(Some(l1), raw(2.0, 0.0), Some(l1), raw(2.0, 0.0), false)
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "firstCurve and secondCurve are the same curve"
    );
    // A missing curve: the §8 null-argument pattern, code 3.
    let err = s
        .add_blend_curve(None, raw(2.0, 0.0), Some(l2), raw(2.0, 1.0), false)
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "required argument firstCurve was not supplied"
    );
    // A closed curve (the circle's kind is among the closed kinds): code 3. The circle's
    // geometry also pins the circumcentre solve: centre (2,0), radius 2√2, equidistant from
    // all three input points.
    let circle = s
        .add_three_point_circle(
            Point3::new(0.0, -2.0, 0.0),
            Point3::new(4.0, -2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        )
        .unwrap();
    let circle_geom = match curve_of(&s, circle).geometry() {
        CurveGeometry::Circle(c) => c,
        _ => panic!("not a circle"),
    };
    assert!((circle_geom.center().x - 2.0).abs() < 1e-12);
    assert!(circle_geom.center().y.abs() < 1e-12);
    assert!((circle_geom.radius() - 2.0 * std::f64::consts::SQRT_2).abs() < 1e-12);
    let err = s
        .add_blend_curve(Some(l1), raw(2.0, 0.0), Some(circle), raw(0.0, -2.0), false)
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "the blend curve could not be computed");
    // Two distinct open curves: a fitted spline from (2,0) to (2,1) whose inner fit points
    // sit on the outward tangents (+X at both ends) at a tenth of the end-to-end distance,
    // tied to each input by a tangency (the G1 default adds two tangencies).
    let blend = s
        .add_blend_curve(Some(l1), raw(2.0, 0.0), Some(l2), raw(2.0, 1.0), false)
        .unwrap();
    match curve_of(&s, blend).geometry() {
        CurveGeometry::FittedSpline { fit_points, .. } => {
            let expected = [
                Point3::new(2.0, 0.0, 0.0),
                Point3::new(2.1, 0.0, 0.0),
                Point3::new(2.1, 1.0, 0.0),
                Point3::new(2.0, 1.0, 0.0),
            ];
            assert_eq!(fit_points.len(), 4);
            for (got, want) in fit_points.iter().zip(expected) {
                assert!(got.distance_to(want) < 1e-12, "{got:?} != {want:?}");
            }
        }
        _ => panic!("not a fitted spline"),
    }
    // The blend shares the inputs' end points.
    assert_eq!(
        curve_of(&s, blend).point_refs()[0],
        curve_of(&s, l1).point_refs()[1]
    );
    assert_eq!(
        curve_of(&s, blend).point_refs()[3],
        curve_of(&s, l2).point_refs()[1]
    );
    assert_eq!(
        s.constraints().to_vec(),
        vec![
            GeometricConstraint::Tangent {
                first: blend,
                second: l1
            },
            GeometricConstraint::Tangent {
                first: blend,
                second: l2
            },
        ]
    );
    // Curvature continuity: two Smooth constraints instead.
    let smooth = s
        .add_blend_curve(Some(l1), raw(0.0, 0.0), Some(l2), raw(0.0, 1.0), true)
        .unwrap();
    let smooth_count = s
        .constraints()
        .iter()
        .filter(|c| matches!(c, GeometricConstraint::Smooth { first, .. } if *first == smooth))
        .count();
    assert_eq!(smooth_count, 2);
}

/// An elliptical arc is open, so it can be blended; a blend whose chosen ends coincide is
/// uncomputable and adds nothing.
#[test]
fn blend_accepts_an_elliptical_arc_and_rejects_coincident_ends() {
    let mut s = sketch();
    let arc = s
        .add_elliptical_arc_by_angle(
            raw(0.0, 0.0),
            Vector3::new(3.0, 0.0, 0.0),
            Vector3::new(0.0, 2.0, 0.0),
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
    let line = s
        .add_line_by_two_points(Some(raw(5.0, 0.0)), Some(raw(8.0, 0.0)))
        .unwrap();
    s.add_blend_curve(Some(arc), raw(3.0, 0.0), Some(line), raw(5.0, 0.0), false)
        .expect("elliptical arc blend");
    let touching = s
        .add_line_by_two_points(Some(raw(3.0, 0.0)), Some(raw(3.0, -4.0)))
        .unwrap();
    let before = s.iter().count();
    let constraints = s.constraints().len();
    let err = s
        .add_blend_curve(
            Some(arc),
            raw(3.0, 0.0),
            Some(touching),
            raw(3.0, 0.0),
            false,
        )
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(s.iter().count(), before);
    assert_eq!(s.constraints().len(), constraints);
}
