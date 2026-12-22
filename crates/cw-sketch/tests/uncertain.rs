//! Choices the crate makes where the XLayer bodies leave a behaviour open (see
//! `UNCERTAIN.md`). Each test pins the current choice and is ignored until a differential run
//! against Fusion confirms it; the choices with direct evidence (items 3, 4, 6, 11, 12, 14,
//! 15, 16, 17, 18) are active regressions here.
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
    Sketch::new("Sketch1", Matrix4::IDENTITY)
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

/// Compare: Fusion's `is2D` reports at z values across the kernel's tolerance band. The point
/// epsilon is verified — the kernel's `Point3D::is3D` is `1e-6 < |z|` (active unit tests in
/// `entity.rs` cover it); the curve epsilon is a coplanarity test against the runtime
/// `getResabs()` value, whose exact magnitude is not visible in the bodies. The crate uses
/// `IS_2D_CURVE_TOLERANCE = 1.01e-6` (inclusive), anchored on the recorded fixture: a line is
/// 2D through z = 1.01e-6 and false at z = 1e-5. Compare Fusion's is2D report at each probe;
/// if any probe differs, update the constant.
#[test]
#[ignore = "needs differential confirmation"]
fn is2d_epsilon() {
    let zs = [0.0, 1e-6, 1.01e-6, 2e-6, 1e-5];
    let mut s = sketch();
    for &z in &zs {
        // The fixture's shape: from an in-plane A to (3,3,z); the endpoints retain z.
        s.add_line_by_two_points(
            Some(PointArg::Raw(Point3::new(0.0, 0.0, 0.0))),
            Some(PointArg::Raw(Point3::new(3.0, 3.0, z))),
        )
        .unwrap();
    }
    // Each line: 2D through the curve tolerance (inclusive), false above it.
    let lines: Vec<bool> = s
        .iter()
        .filter_map(|e| match e {
            SketchEntity::Curve(c) => Some(c.is2d()),
            _ => None,
        })
        .collect();
    assert_eq!(lines, vec![true, true, true, false, false]);
    // The end points' is2D follows the point tolerance (1e-6, kernel-verified): only the
    // z = 1e-6 end is 2D.
    let ends: Vec<(f64, bool)> = s
        .iter()
        .filter_map(|e| match e {
            SketchEntity::Point(p) if p.geometry().z != 0.0 => Some((p.geometry().z, p.is2d())),
            _ => None,
        })
        .collect();
    assert_eq!(
        ends,
        vec![(1e-6, true), (1.01e-6, false), (2e-6, false), (1e-5, false)]
    );
}

/// The midpoint constraint target is verified (U-39 resolved): the branch condition
/// (X14:105403) keys on the midPoint input's SketchPoint backing. Raw input → the reference's
/// midpoint request makes a point at the line's middle and constrains it to the new line; a
/// SketchPoint input → the body constrains the caller's point (:105483–105497). Both branches
/// create a MidPoint constraint (internal code `0x1000`); the crate matches.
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

/// The off-circle projection is verified: the body builds the circle from (centre, normal,
/// |start − centre|), takes its closest point to the given end — the radial projection along
/// the centre→end ray — and shares the caller's SketchPoint only when the computed point
/// equals the given one within the tolerance (X14:42140–42150); otherwise a fresh point is
/// created at the projected position. The crate matches.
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

/// Compare: the order of the auxiliary SketchPoints Fusion's `Sketch::mirror` returns after
/// the direct mirrors (U-88). The crate groups them per source entity, in input order: the
/// mirror line's endpoints, then the mirror arc's centre.
#[test]
#[ignore = "needs differential confirmation"]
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
    // Two direct mirrors (input order), then the auxiliary points grouped per source.
    assert_eq!(out.len(), 5);
    assert!(matches!(
        s.entity_by_id(out[0]).unwrap(),
        SketchEntity::Curve(_)
    ));
    assert!(matches!(
        s.entity_by_id(out[1]).unwrap(),
        SketchEntity::Curve(_)
    ));
    for id in &out[2..] {
        assert!(matches!(
            s.entity_by_id(*id).unwrap(),
            SketchEntity::Point(_)
        ));
    }
    // The first mirror's auxiliary points are its point references, in reference order.
    assert_eq!(curve_of(&s, out[0]).point_refs(), &out[2..4]);
    assert_eq!(curve_of(&s, out[1]).point_refs(), &out[4..5]);
}

/// Compare: the order of the collection `SketchCurve::split` returns (U-32). The crate returns
/// the original (shortened) first, then the new curve. The constraint kinds are settled (a
/// line split adds none; an arc split adds a Concentric — active regression
/// `split_and_trim_constraint_kinds`); what stays open is the order alone.
#[test]
#[ignore = "needs differential confirmation"]
fn split_result_order_and_constraint() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
        .unwrap();
    let out = s.split(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
    // The original keeps its id and comes first.
    assert_eq!(out.len(), 2);
    assert_eq!(out[0], line);
    // The original now ends at the split; the new piece runs from the split to the old end.
    let (orig_start, orig_end) = match curve_of(&s, out[0]).geometry() {
        CurveGeometry::Line(l) => (l.start(), l.end()),
        _ => panic!("not a line"),
    };
    assert_eq!(orig_start, Point3::new(0.0, 0.0, 0.0));
    assert!((orig_end.x - 1.0).abs() < 1e-12);
    let (new_start, new_end) = match curve_of(&s, out[1]).geometry() {
        CurveGeometry::Line(l) => (l.start(), l.end()),
        _ => panic!("not a line"),
    };
    assert!((new_start.x - 1.0).abs() < 1e-12);
    assert_eq!(new_end, Point3::new(2.0, 0.0, 0.0));
    // A line split adds no constraint (kind settled; only the order is open).
    assert!(s.constraints().is_empty());
}

/// Compare: the order of the pieces `trim` returns for a middle cut (U-32). The crate removes
/// the segment nearest the pick, returns the kept pieces in boundary order (the piece at the
/// lower parameter first), and ties the two pieces with a Collinear constraint (the kind is
/// settled; verified from the reference's trim body — active regression
/// `split_and_trim_constraint_kinds`). Compare Fusion's result order; if it differs, update
/// the crate and this pin.
#[test]
#[ignore = "needs differential confirmation"]
fn trim_result_order_and_constraint() {
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
        .unwrap();
    // The cutters producing the two boundaries; the crate trims only the target.
    let _cutter_a = s
        .add_line_by_two_points(Some(raw(0.5, -1.0)), Some(raw(0.5, 1.0)))
        .unwrap();
    let _cutter_b = s
        .add_line_by_two_points(Some(raw(1.5, -1.0)), Some(raw(1.5, 1.0)))
        .unwrap();
    // The pick lies between the two crossings: the middle segment is removed.
    let out = s.trim(line, Point3::new(1.0, 0.0, 0.0), true).unwrap();
    // Two new pieces in boundary order: the lower-parameter piece first, original deleted.
    assert_eq!(out.len(), 2);
    assert!(!out.contains(&line));
    let (left_start, left_end) = match curve_of(&s, out[0]).geometry() {
        CurveGeometry::Line(l) => (l.start(), l.end()),
        _ => panic!("not a line"),
    };
    assert_eq!(left_start, Point3::new(0.0, 0.0, 0.0));
    assert!((left_end.x - 0.5).abs() < 1e-12);
    let (right_start, right_end) = match curve_of(&s, out[1]).geometry() {
        CurveGeometry::Line(l) => (l.start(), l.end()),
        _ => panic!("not a line"),
    };
    assert!((right_start.x - 1.5).abs() < 1e-12);
    assert_eq!(right_end, Point3::new(4.0, 0.0, 0.0));
    assert!(s.entity_by_id(line).is_none());
    // The middle cut ties the two pieces with a collinear constraint (kind settled).
    assert!(s.constraints().iter().any(|c| matches!(
        c,
        GeometricConstraint::Collinear { first, second }
            if *first == out[0] && *second == out[1]
    )));
    // Nothing else: no per-piece coincident stand-ins for a two-piece middle cut.
    assert!(
        !s.constraints()
            .iter()
            .any(|c| matches!(c, GeometricConstraint::Coincident { .. }))
    );
}

/// Compare: Fusion's trim of an arc target. The crate does not compute arc boundaries, so
/// the arc is deleted per the no-intersections case and an empty collection is returned
/// (registered divergence).
#[test]
#[ignore = "needs differential confirmation"]
fn arc_trim_is_divergence() {
    let mut s = sketch();
    let arc = s
        .add_arc_by_center_start_sweep(
            Some(raw(0.0, 0.0)),
            Some(raw(1.0, 0.0)),
            std::f64::consts::PI,
        )
        .unwrap();
    // A line crossing the arc's circle: the boundary computation ignores arc targets.
    s.add_line_by_two_points(Some(raw(-2.0, 0.0)), Some(raw(2.0, 0.0)))
        .unwrap();
    let out = s.trim(arc, Point3::new(0.0, 1.0, 0.0), true).unwrap();
    assert!(out.is_empty());
    assert!(s.entity_by_id(arc).is_none());
}

/// Compare: the flag values a mirror copy carries (DT). The crate gives copies the
/// fresh-geometry defaults rather than the source's flags — pinned here on the projected
/// origin, which the crate creates as invisible, fixed reference geometry.
#[test]
#[ignore = "needs differential confirmation"]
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
    // The source keeps its own flags.
    let source = match s.entity_by_id(origin).unwrap() {
        SketchEntity::Point(p) => p,
        _ => panic!("not a point"),
    };
    assert!(source.is_projected() && !source.is_visible());
}

/// Compare: where Fusion's mirror symmetry constraints attach for a SketchLine source (the
/// endpoint SketchPoints). The crate models the pair at entity level — the constraint
/// references the original curve and its mirror.
#[test]
#[ignore = "needs differential confirmation"]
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
    let symmetry = s
        .constraints()
        .iter()
        .find_map(|c| match c {
            GeometricConstraint::Symmetry { first, second } => Some((*first, *second)),
            _ => None,
        })
        .expect("symmetry constraint");
    assert_eq!(symmetry.0, line);
    assert_eq!(symmetry.1, out[0]);
    // Entity level, not endpoint-point level: the referenced entities are curves.
    assert!(matches!(
        s.entity_by_id(symmetry.0).unwrap(),
        SketchEntity::Curve(_)
    ));
    assert!(matches!(
        s.entity_by_id(symmetry.1).unwrap(),
        SketchEntity::Curve(_)
    ));
}

/// Compare: Fusion's per-check mirror failure messages (§6.6). Every check fails with code 3
/// and an empty result; the per-check strings are verified verbatim at X14:28575–:28853. The
/// body validates the entries in input order (X14:28618–28658) before resolving the axis
/// (:28690), so a simultaneous entry-and-axis fault reports the entry error.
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
    assert_eq!(
        err.message(),
        "sketchEntities must contain at least one entity"
    );

    // 2. null mirrorLine — the check-specific message, not the layer-wide null-argument
    // pattern.
    let err = s.mirror(&[MirrorInput::Null], None).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Bad mirrorLine parameter");

    // 3. null entry.
    let err = s.mirror(&[MirrorInput::Null], Some(axis)).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Null entity in sketchEntities");

    // 5. foreign entry.
    let err = s
        .mirror(&[MirrorInput::Foreign(99, 0)], Some(axis))
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "All entities in sketchEntities must belong to this sketch"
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
        "mirrorLine SketchLine must belong to this sketch"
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
        "mirrorLine must be a SketchLine, linear BRepEdge, planar BRepFace, ConstructionAxis, or ConstructionPlane"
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
        "mirrorLine could not be projected to this sketch"
    );

    // 8b. precedence: the entries are validated before the axis, so a null entry with an
    // unreducible axis reports the entry error.
    let err = s
        .mirror(&[MirrorInput::Null], Some(MirrorLineArg::Unreducible))
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Null entity in sketchEntities");

    // 9. mirrorLine also among the entities.
    let err = s
        .mirror(
            &[MirrorInput::Entity(line), MirrorInput::Entity(axis_id)],
            Some(axis),
        )
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "mirrorLine cannot also appear in sketchEntities"
    );

    // Every failure leaves the sketch untouched.
    assert_eq!(s.entity_count(), 7); // origin + line + axis, each with its points
}

/// The `getAcGePoint3D` conversion literals are verified verbatim per creator (X14:105164/
/// :105196, :105718/:105742, :41961/:41989/:42017, :42507/:42535, :46588). Drive the real
/// creator path: a handle naming a deleted point does not resolve, and the creator logs its
/// conversion condition (code 2) with its own literal form.
#[test]
fn get_ac_ge_point3d_condition_literals() {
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
        "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(startPoint, acStartPoint, &pStartPoint)"
    );

    // The arc creator logs the same condition without the `Xl::Fusion::` prefix and with
    // per-creator variable names.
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
        "InternalValidationError : SketchCurves::getAcGePoint3D(centerPoint, geCenterPt, &centerPt)"
    );

    // The remaining creators' arms keep their verified literals.
    assert_eq!(
        SketchError::InternalValidation("getAcGePoint3D(midPoint, acMidPoint, &pMidPoint)")
            .message(),
        "InternalValidationError : Xl::Fusion::SketchCurves::getAcGePoint3D(midPoint, acMidPoint, &pMidPoint)"
    );
    assert_eq!(
        SketchError::InternalValidation(
            "SketchCurves::getAcGePoint3D(centerPoint, acgeCenter, &center)"
        )
        .message(),
        "InternalValidationError : SketchCurves::getAcGePoint3D(centerPoint, acgeCenter, &center)"
    );
    // The verified two-point-line ownership conditions keep their verbatim strings.
    assert_eq!(
        SketchError::InternalValidation("pStartPoint->sketch() == mSketch").message(),
        "InternalValidationError : pStartPoint->sketch() == mSketch"
    );
}

/// The polygon duplicate error is verified (item 14): the request gates its constraint on
/// `MSketch::hasSameConstraint(sketch, points, 0x2000)` (@18013eb60, called from
/// `PolygonRequest::onExecute` @1801f7210); the duplicate status carries the text
/// "Constraint has already been applied to the selected sketch object." under the key
/// "SketchConstraintHasSameConstraint", and X14's `addPolygon_raw` logs code 3 with the prefix
/// "Failed to add polygon constraint: " (X14:68888–68906). The failed request leaves nothing
/// behind (the fixture's "leave one polygon"), so the crate aborts before pushing entities.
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

    // The identical second call fails with the verified code-3 message.
    let err = s.add_polygon(scribed()).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "Failed to add polygon constraint: Constraint has already been applied to the selected sketch object."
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

/// The conic rho failure is verified verbatim (item 16): X14's conic creator rejects
/// `rho <= 0.0 || 1.0 <= rho` with code 3 "invalid argument rhoValue"
/// (X14:52251–52257, XLayerSketchConicCurves.cpp:0x5d) — the strict open interval (0, 1).
/// The crate's `InvalidArgument("rhoValue")` produces the same code-3 message. The crate
/// additionally rejects non-finite rho: the reference's two comparisons are both false for
/// NaN, so the reference lets NaN through (crate hardening, registered in item 16).
#[test]
fn conic_rho_boundaries() {
    let mut s = sketch();
    let start = Point3::new(0.0, 0.0, 0.0);
    let end = Point3::new(2.0, 0.0, 0.0);
    let apex = Point3::new(1.0, 1.0, 0.0);
    for rho in [0.0, 1.0, -0.5, 1.5, f64::NAN] {
        let err = s.add_conic(start, end, apex, rho).unwrap_err();
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err.message(), "invalid argument rhoValue");
    }
    // The strict open interval accepts 0.5; the stored conic carries the rho.
    let id = s.add_conic(start, end, apex, 0.5).unwrap();
    match curve_of(&s, id).geometry() {
        CurveGeometry::Conic { rho, .. } => assert_eq!(*rho, 0.5),
        _ => panic!("not a conic"),
    }
}

/// The fitted-spline creator is verified (item 15): the reference's API takes no degree
/// (`add(adsk::core::ObjectCollection* fitPoints)`, X14:93266) and checks the collection
/// count before examining the entries — fewer than two items raise "fitPoitns lenth less
/// than 1" (X14:93278–93283) without inspecting them, and a null/invalid entry in a
/// collection of two or more raises "Invalid parameter in fitPoints" (X14:93423). The crate
/// matches, including the count-first ordering.
#[test]
fn fitted_spline_length_and_entry_errors() {
    let mut s = sketch();
    // Fewer than two items: the length error wins regardless of entry validity.
    let err = s.add_fitted_spline(&[]).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "fitPoitns lenth less than 1");
    let one = [SplinePointArg::Raw(Point3::new(0.0, 0.0, 0.0))];
    assert_eq!(
        s.add_fitted_spline(&one).unwrap_err().message(),
        "fitPoitns lenth less than 1"
    );
    let one_bad = [SplinePointArg::Other];
    assert_eq!(
        s.add_fitted_spline(&one_bad).unwrap_err().message(),
        "fitPoitns lenth less than 1"
    );
    // Two or more items with an invalid entry: the per-entry error.
    let bad = [
        SplinePointArg::Raw(Point3::new(0.0, 0.0, 0.0)),
        SplinePointArg::Other,
    ];
    let err = s.add_fitted_spline(&bad).unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Invalid parameter in fitPoints");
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

/// Blend-curve validation and the unimplemented-solver stub. The reference facts are settled
/// (item 18): the blend is a constrained spline (`SketchFittedSpline` at the API level), not
/// a tangent arc; the request adds one continuity constraint per end (tangent under G1,
/// curvature under G2) and no trims; every failure is code 3 — a null curve or point, the
/// same curve twice, a foreign curve, a closed curve, an uncomputable blend. The validation
/// arms below pin the verified reference behaviour; the last assertion pins the crate's
/// current stub (a valid pair fails with the solver-failure string, adding nothing) and
/// flips when the solver lands.
#[test]
fn blend_curve_validation_and_stub() {
    let mut s = sketch();
    let l1 = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(2.0, 0.0)))
        .unwrap();
    let l2 = s
        .add_line_by_two_points(Some(raw(0.0, 1.0)), Some(raw(2.0, 1.0)))
        .unwrap();
    // The same curve twice: the verified "must be different curves" error, code 3.
    let err = s
        .add_blend_curve(Some(l1), raw(2.0, 0.0), Some(l1), raw(2.0, 0.0), false)
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "firstCurve and secondCurve must be different curves"
    );
    // A missing curve: the §8 null-argument pattern, code 3.
    let err = s
        .add_blend_curve(None, raw(2.0, 0.0), Some(l2), raw(2.0, 1.0), false)
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Invalid parameter firstCurve");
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
    assert_eq!(err.message(), "Failed to create blend curve geometry");
    // Two distinct open curves: the stub rejects the otherwise-valid pair — the reference
    // would build a spline with two tangent constraints. The stub adds nothing.
    let entities_before = s.iter().count();
    let err = s
        .add_blend_curve(Some(l1), raw(2.0, 0.0), Some(l2), raw(2.0, 1.0), false)
        .unwrap_err();
    assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Failed to create blend curve geometry");
    assert_eq!(s.iter().count(), entities_before);
    assert!(s.constraints().is_empty());
}

/// Item 6, resolved (verified): the split/trim constraint kinds. Splitting an arc adds a
/// Concentric constraint between the original and the new piece (raw code `4`); splitting a
/// line adds none. A middle line cut adds a Collinear constraint between the two pieces
/// (raw code `2`) — the reference accepts the removed gap between them — and no per-piece
/// coincident stand-ins remain.
#[test]
fn split_and_trim_constraint_kinds() {
    // Arc split: the two pieces are concentric, tied original ↔ new piece.
    let mut s = sketch();
    let arc = s
        .add_arc_by_center_start_sweep(
            Some(raw(0.0, 0.0)),
            Some(raw(1.0, 0.0)),
            std::f64::consts::PI,
        )
        .unwrap();
    let k = std::f64::consts::FRAC_1_SQRT_2;
    let parts = s.split(arc, Point3::new(k, k, 0.0), true).unwrap();
    assert_eq!(parts.len(), 2);
    assert!(s.constraints().iter().any(|c| matches!(
        c,
        GeometricConstraint::Concentric { first, second }
            if *first == arc && *second == parts[1]
    )));
    // Line split: no constraint at all — the reference only transfers existing ones.
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
        .unwrap();
    let parts = s.split(line, Point3::new(2.0, 0.0, 0.0), true).unwrap();
    assert_eq!(parts.len(), 2);
    assert!(s.constraints().is_empty());
    // Middle line cut: the two pieces are collinear with each other.
    let mut s = sketch();
    let line = s
        .add_line_by_two_points(Some(raw(0.0, 0.0)), Some(raw(4.0, 0.0)))
        .unwrap();
    let _cut_a = s
        .add_line_by_two_points(Some(raw(1.0, -1.0)), Some(raw(1.0, 1.0)))
        .unwrap();
    let _cut_b = s
        .add_line_by_two_points(Some(raw(3.0, -1.0)), Some(raw(3.0, 1.0)))
        .unwrap();
    let out = s.trim(line, Point3::new(2.0, 0.0, 0.0), true).unwrap();
    assert_eq!(out.len(), 2);
    assert!(s.constraints().iter().any(|c| matches!(
        c,
        GeometricConstraint::Collinear { first, second }
            if *first == out[0] && *second == out[1]
    )));
    // The collinear tie replaces the per-piece coincident stand-ins.
    assert!(
        !s.constraints()
            .iter()
            .any(|c| matches!(c, GeometricConstraint::Coincident { .. }))
    );
}
