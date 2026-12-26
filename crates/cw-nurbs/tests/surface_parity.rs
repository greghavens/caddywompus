//! Surface behaviour pinned to exact results.

use cw_math::eval::{EvalError, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector3};
use cw_nurbs::{Direction, NurbsError, NurbsSurface, NurbsSurfaceProperties as Props};

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn bad(name: &'static str) -> NurbsError {
    NurbsError::InvalidArgument(name)
}

const K: [f64; 4] = [0.0, 0.0, 1.0, 1.0];

fn unit_square() -> [Point3; 4] {
    [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ]
}

fn bilinear(pts: &[Point3]) -> NurbsSurface {
    NurbsSurface::create(1, 1, 2, 2, pts, &K, &K, &[], Props::OPEN, Props::OPEN).unwrap()
}

// ----- construction -----

#[test]
fn construction_checks_run_in_order() {
    let pts = unit_square();
    let o = Props::OPEN;
    let r = Props::RATIONAL;
    let create = |du, dv, cu, cv, pts: &[Point3], ku: &[f64], kv: &[f64], w: &[f64], pu, pv| {
        NurbsSurface::create(du, dv, cu, cv, pts, ku, kv, w, pu, pv).unwrap_err()
    };
    assert_eq!(create(0, 0, 9, 9, &pts, &[], &[], &[], o, o), bad("knotsU"));
    assert_eq!(create(0, 0, 9, 9, &pts, &K, &[], &[], o, o), bad("knotsV"));
    assert_eq!(create(0, 0, 9, 9, &pts, &K, &K, &[], o, o), bad("degreeU"));
    assert_eq!(create(1, 0, 9, 9, &pts, &K, &K, &[], o, o), bad("degreeV"));
    assert_eq!(
        create(1, 1, 9, 9, &pts, &K, &K, &[], o, o),
        bad("controlPointCountU")
    );
    assert_eq!(
        create(1, 1, 2, 9, &pts, &K, &K, &[], o, o),
        bad("controlPointCountV")
    );
    assert_eq!(
        create(1, 1, 2, 2, &pts[..3], &K, &K, &[], o, o),
        bad("controlPoints")
    );
    assert_eq!(
        create(1, 1, 2, 2, &pts, &K, &K, &[], r, o),
        bad("PropertiesV")
    );
    assert_eq!(
        create(1, 1, 2, 2, &pts, &K, &K, &[1.0; 4], o, o),
        bad("weights")
    );
    assert_eq!(
        create(1, 1, 2, 2, &pts, &K, &K, &[1.0; 3], r, r),
        bad("weights")
    );
    // A periodic direction may be given `count + degree + 1` knots; other bits are ignored.
    assert!(
        NurbsSurface::create(
            1,
            1,
            2,
            2,
            &pts,
            &K,
            &K,
            &[],
            Props::from_bits(0x20),
            Props::OPEN | Props::CLOSED
        )
        .is_ok()
    );
}

#[test]
fn definitions_the_kernel_cannot_hold_give_the_empty_surface() {
    let pts = unit_square();
    let r = Props::RATIONAL;
    let s = NurbsSurface::create(1, 1, 2, 2, &pts, &K, &K, &[0.0, 1.0, 1.0, 1.0], r, r).unwrap();
    assert!(s.is_empty());
    let d = s.get_data();
    assert_eq!((d.degree_u, d.degree_v), (0, 0));
    assert_eq!((d.control_point_count_u, d.control_point_count_v), (0, 0));
    assert!(d.control_points.is_empty() && d.knots_u.is_empty() && d.weights.is_empty());
    assert_eq!(
        (d.properties_u, d.properties_v),
        (Props::CLOSED, Props::CLOSED)
    );
    assert_eq!(s.point_at(Point2::new(0.3, 0.7)).unwrap(), Point3::ORIGIN);
    assert_eq!((s.u_range().start, s.u_range().end), (0.0, 1.0));
    assert!(s.is_closed_in_u() && s.is_closed_in_v());
}

#[test]
fn unclamped_directions_report_two_knots_fewer() {
    let mut pts = Vec::new();
    for i in 0..3 {
        for j in 0..2 {
            pts.push(p3(f64::from(i), f64::from(j), 0.0));
        }
    }
    let ku = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
    let s = NurbsSurface::create(2, 1, 3, 2, &pts, &ku, &K, &[], Props::OPEN, Props::OPEN).unwrap();
    assert_eq!(s.get_data().knots_u, vec![1.0, 2.0, 3.0, 4.0]);
    assert_eq!((s.u_range().start, s.u_range().end), (2.0, 3.0));
    assert_eq!(s.get_data().knots_v, K.to_vec());
}

// ----- properties and closure -----

#[test]
fn properties_follow_the_geometry() {
    let twisted = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, -0.5, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 0.5, 0.0),
    ];
    let s = bilinear(&twisted);
    assert_eq!(
        (s.properties_u(), s.properties_v()),
        (Props::OPEN, Props::OPEN)
    );
    assert!(!s.is_closed_in_u() && !s.is_closed_in_v());
    let collapsed = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let s = bilinear(&collapsed);
    assert_eq!(
        (s.properties_u(), s.properties_v()),
        (Props::OPEN, Props::OPEN)
    );
    let r = Props::RATIONAL;
    let s = NurbsSurface::create(1, 1, 2, 2, &unit_square(), &K, &K, &[1.0; 4], r, r).unwrap();
    let nine = Props::OPEN | Props::RATIONAL;
    assert_eq!((s.properties_u(), s.properties_v()), (nine, nine));
    assert_eq!(s.get_data().weights, vec![1.0; 4]);
}

#[test]
fn param_anomaly_reports_no_singularities() {
    for pts in [
        [
            p3(0.0, 0.0, 0.0),
            p3(0.0, -0.5, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 0.5, 0.0),
        ],
        [
            p3(0.0, 0.0, 0.0),
            p3(0.0, 0.0, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.0, 1.0, 0.0),
        ],
    ] {
        let s = bilinear(&pts);
        let a = s.param_anomaly();
        assert!(a.periodicity_u.is_none() && a.periodicity_v.is_none());
        assert!(s.singularities_u().is_empty() && s.singularities_v().is_empty());
        let r = s.parametric_range();
        assert_eq!(
            (r.min, r.max),
            (Point2::new(0.0, 0.0), Point2::new(1.0, 1.0))
        );
    }
}

// ----- evaluation -----

#[test]
fn interior_knots_and_the_range_end_use_the_span_below() {
    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(1.0, 0.0, 1.0),
        p3(1.0, 1.0, 1.0),
    ];
    let e = 1.0 + 5e-9;
    let s = NurbsSurface::create(
        1,
        1,
        3,
        2,
        &pts,
        &[0.0, 0.0, 1.0, e, e],
        &K,
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let end = s.evaluate(Point2::new(e, 0.5), 1).unwrap();
    assert_eq!(end.point, p3(1.0, 0.5, 1.0));
    assert!((end.du.z - 2.0000000121549422e8).abs() < 1e-3);
    assert_eq!((end.du.x, end.du.y), (0.0, 0.0));
    assert_eq!(end.dv, Vector3::Y);
    let knot = s.evaluate(Point2::new(1.0, 0.5), 1).unwrap();
    assert_eq!(knot.point, p3(1.0, 0.5, 0.0));
    assert_eq!(knot.du, Vector3::X);
    assert_eq!(knot.dv, Vector3::Y);
}

fn collapsed_edge() -> NurbsSurface {
    // S(u, v) = (u, u·v, 0): the U = 0 edge is a single point.
    bilinear(&[
        p3(0.0, 0.0, 0.0),
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ])
}

#[test]
fn normals_and_curvature_never_fail() {
    let s = collapsed_edge();
    let at_edge = Point2::new(0.0, 0.5);
    // Su × Sv vanishes on the collapsed edge: the normal is its limit from inside.
    let n = s.normal_at_parameter(at_edge).unwrap();
    assert_eq!(n, Vector3::Z);
    assert!(n.x.is_sign_negative() && n.y.is_sign_negative());
    let d = s.evaluate(at_edge, 2).unwrap();
    assert_eq!(d.du, Vector3::new(1.0, 0.5, 0.0));
    assert_eq!(d.dv, Vector3::ZERO);
    assert_eq!(
        (d.duu, d.duv, d.dvv),
        (Vector3::ZERO, Vector3::Y, Vector3::ZERO)
    );
    let inside = Point2::new(0.5, 0.5);
    assert_eq!(s.normal_at_parameter(inside).unwrap(), Vector3::Z);
    let d = s.evaluate(inside, 2).unwrap();
    assert_eq!(d.du, Vector3::new(1.0, 0.5, 0.0));
    assert_eq!(d.dv, Vector3::new(0.0, 0.5, 0.0));
    for uv in [at_edge, inside] {
        let k = s.curvature(uv).unwrap();
        assert_eq!(k.max_tangent, Vector3::ZERO);
        assert_eq!((k.max_curvature, k.min_curvature), (-1e12, -1e12));
    }
}

#[test]
fn a_cone_apex_takes_the_first_order_limit_normal() {
    let o = p3(0.0, 0.0, 0.0);
    let s = NurbsSurface::create(
        1,
        2,
        2,
        3,
        &[
            o,
            o,
            o,
            p3(1.0, 0.0, 1.0),
            p3(1.0, 1.0, 1.0),
            p3(0.0, 1.0, 1.0),
        ],
        &K,
        &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    let a = -0.48507125007266594;
    let expected = Vector3::new(a, a, 0.7276068751089989);
    let n = s.normal_at_parameter(Point2::new(0.0, 0.5)).unwrap();
    assert!((n - expected).length() < 1e-15, "{n:?}");
    let inside = s.normal_at_parameter(Point2::new(0.5, 0.5)).unwrap();
    assert!((inside - expected).length() < 1e-15, "{inside:?}");
}

#[test]
fn without_a_collapsed_boundary_the_slower_one_gives_the_limit_normal() {
    // S = (u + v − uv, uv, uv): at (0, 0) Su = Sv = (1, 0, 0). The tie between the two
    // boundary derivatives goes to the V = 0 boundary.
    let s = bilinear(&[
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 1.0),
    ]);
    let c = 0.7071067811865475;
    assert_eq!(
        s.normal_at_parameter(Point2::new(0.0, 0.0)).unwrap(),
        Vector3::new(0.0, c, -c)
    );
    // With Su = (2, 0, 0) the U = 0 boundary (|Sv|² = 1 < 4) gives it.
    let s = bilinear(&[
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(2.0, 0.0, 0.0),
        p3(1.0, 1.0, 1.0),
    ]);
    let n = s.normal_at_parameter(Point2::new(0.0, 0.0)).unwrap();
    assert_eq!(n, Vector3::new(-0.0, -c, c));
    assert!(n.x.is_sign_negative());
}

#[test]
fn near_equal_knots_merge_and_count_together() {
    let pts: Vec<Point3> = (0..4)
        .flat_map(|i| (0..2).map(move |j| p3(f64::from(i), f64::from(j), 0.0)))
        .collect();
    let e = 0.5 + 5e-11;
    // Degree 1: the interior run 0.5, 0.5 + 5e-11 reaches degree + 1 and is refused.
    let s = NurbsSurface::create(
        1,
        1,
        4,
        2,
        &pts,
        &[0.0, 0.0, 0.5, e, 1.0, 1.0],
        &K,
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert!(s.is_empty());
    assert_eq!(s.point_at(Point2::new(e, 0.5)).unwrap(), Point3::ORIGIN);
    // Degree 2: the same run is allowed and stored merged.
    let pts: Vec<Point3> = (0..5)
        .flat_map(|i| (0..2).map(move |j| p3(f64::from(i), f64::from(j), 0.0)))
        .collect();
    let s = NurbsSurface::create(
        2,
        1,
        5,
        2,
        &pts,
        &[0.0, 0.0, 0.0, 0.5, e, 1.0, 1.0, 1.0],
        &K,
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    assert_eq!(
        s.get_data().knots_u,
        vec![0.0, 0.0, 0.0, 0.5, 0.5, 1.0, 1.0, 1.0]
    );
}

// ----- transform -----

#[test]
fn transform_keeps_a_rigid_motion_and_a_uniform_scale() {
    let mut w = Matrix4::IDENTITY;
    w.m[3][3] = 0.5;
    let r = Props::RATIONAL;
    let pts = [p3(0.1, 0.0, 0.0); 4];
    let mut s = NurbsSurface::create(1, 1, 2, 2, &pts, &K, &K, &[9.0; 4], r, r).unwrap();
    let before = s.get_data();
    s.transform_by(&w).unwrap();
    assert_eq!(s.get_data(), before);
    let huge = [
        p3(1e308, 0.0, 0.0),
        p3(1e308, 1.0, 0.0),
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
    ];
    let mut s = NurbsSurface::create(1, 1, 2, 2, &huge, &K, &K, &[1.0; 4], r, r).unwrap();
    let before = s.get_data();
    s.transform_by(&w).unwrap();
    assert_eq!(s.get_data(), before);

    let mut scale = Matrix4::IDENTITY;
    scale.m[0][0] = 2.0;
    scale.m[1][1] = 3.0;
    scale.m[2][2] = 4.0;
    let mut s = bilinear(&unit_square());
    s.transform_by(&scale).unwrap();
    assert_eq!(
        s.control_points(),
        &[
            p3(0.0, 0.0, 0.0),
            p3(0.0, 2.0, 0.0),
            p3(2.0, 0.0, 0.0),
            p3(2.0, 2.0, 0.0)
        ]
    );

    // Only the normalised column directions and the first column's length count.
    let mut s = bilinear(&unit_square());
    let mut x2 = Matrix4::IDENTITY;
    x2.m[0][0] = 2.0;
    s.transform_by(&x2).unwrap();
    assert_eq!(s.control_points()[3], p3(2.0, 2.0, 0.0));

    // Shear with a scale other than 1 is not a similarity: nothing changes.
    let mut sheared_scale = Matrix4::IDENTITY;
    sheared_scale.m[0][0] = 2.0;
    sheared_scale.m[0][1] = 1.0;
    let mut s = bilinear(&unit_square());
    s.transform_by(&sheared_scale).unwrap();
    assert_eq!(s.control_points(), &unit_square());

    // A reflection keeps the mirrored control net and reverses the reported normal.
    let mut mirror = Matrix4::IDENTITY;
    mirror.m[2][2] = -1.0;
    let mut s = bilinear(&unit_square());
    s.transform_by(&mirror).unwrap();
    assert_eq!(s.control_points(), &unit_square());
    assert_eq!(
        s.normal_at_parameter(Point2::new(0.5, 0.5)).unwrap(),
        -Vector3::Z
    );

    let mut shear = Matrix4::IDENTITY;
    shear.m[0][1] = 1.0;
    let c = 0.7071067811865475;
    let mut s = bilinear(&unit_square());
    s.transform_by(&shear).unwrap();
    assert_eq!(
        s.control_points(),
        &[
            p3(0.0, 0.0, 0.0),
            p3(c, c, 0.0),
            p3(1.0, 0.0, 0.0),
            p3(1.7071067811865475, c, 0.0)
        ]
    );
}

// ----- closest point -----

#[test]
fn points_off_the_surface_have_no_parameter() {
    let s = bilinear(&unit_square());
    assert_eq!(
        s.parameter_at_point(p3(5.0, 0.5, 3.0)),
        Err(EvalError::NoSolution)
    );
    // The plural query reports (0, 0) for every point without consulting the surface.
    let mut out = [Point2::new(9.0, 9.0)];
    s.parameters_at_points(&[p3(5.0, 0.5, 3.0)], &mut out)
        .unwrap();
    assert_eq!(out, [Point2::new(0.0, 0.0)]);
}

fn knots(degree: usize) -> Vec<f64> {
    let mut k = vec![0.0; degree + 1];
    k.extend(vec![1.0; degree + 1]);
    k
}

/// A single-span clamped patch; `rows` holds one row of points per U index.
fn patch(du: usize, dv: usize, rows: &[&[Point3]]) -> NurbsSurface {
    let pts: Vec<Point3> = rows.iter().flat_map(|r| r.iter().copied()).collect();
    NurbsSurface::create(
        du,
        dv,
        rows.len(),
        rows[0].len(),
        &pts,
        &knots(du),
        &knots(dv),
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap()
}

#[test]
fn singular_parameters_are_never_reported() {
    let o = p3(0.0, 0.0, 0.0);
    let cone = patch(
        1,
        2,
        &[
            &[o, o, o],
            &[p3(1.0, 0.0, 1.0), p3(1.0, 1.0, 1.0), p3(0.0, 1.0, 1.0)],
        ],
    );
    let both_u_ends = patch(
        2,
        1,
        &[
            &[o, o],
            &[p3(0.5, 0.0, 0.0), p3(0.5, 1.0, 0.0)],
            &[p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)],
        ],
    );
    let empty = NurbsSurface::create(
        1,
        1,
        4,
        2,
        &[o; 8],
        &[0.0, 0.0, 0.5, 0.5 + 5e-11, 1.0, 1.0],
        &K,
        &[],
        Props::OPEN,
        Props::OPEN,
    )
    .unwrap();
    for s in [
        bilinear(&unit_square()),
        collapsed_edge(),
        cone,
        both_u_ends,
        empty,
    ] {
        for dir in [Direction::U, Direction::V] {
            assert_eq!(s.singular_parameters(dir), ([0.0; 2], 0));
        }
        assert!(s.singularities_u().is_empty() && s.singularities_v().is_empty());
    }
}

#[test]
fn every_limit_normal_branch() {
    let o = p3(0.0, 0.0, 0.0);
    let n = |s: &NurbsSurface, u: f64, v: f64| s.normal_at_parameter(Point2::new(u, v)).unwrap();
    // Compares bit for bit, so the sign of every zero counts.
    let same = |got: Vector3, want: [f64; 3]| {
        let bits = |v: [f64; 3]| v.map(f64::to_bits);
        assert_eq!(
            bits([got.x, got.y, got.z]),
            bits(want),
            "{got:?} vs {want:?}"
        );
    };
    let up = [0.0, 0.0, 1.0];
    let none = [0.0; 3];

    // Su × Sv tiny but well above the surface's typical size: its direction is used.
    let e = 1e-6;
    let s = bilinear(&[o, p3(0.0, e, 0.0), p3(e, 0.0, 0.0), p3(e, e, 0.0)]);
    same(n(&s, 0.5, 0.5), up);

    // Nearly collapsed edge: the cross product there is still taken as regular.
    let s = bilinear(&[
        o,
        p3(0.0, 5e-13, 0.0),
        p3(1e-3, 0.0, 0.0),
        p3(1e-3, 1e-3, 0.0),
    ]);
    same(n(&s, 0.0, 0.5), up);

    // Collapsed U-high edge: first-order limit without the sign flip of the low edge.
    let s = bilinear(&[o, p3(0.0, 1.0, 0.0), p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)]);
    same(n(&s, 1.0, 0.5), up);

    // First order where Ms is tiny but dominates the second derivatives.
    let a = 2f64.powi(-25);
    let s = patch(
        3,
        1,
        &[
            &[o, o],
            &[p3(0.25, 0.0, 0.0), p3(0.25, a, 0.0)],
            &[p3(0.5, 0.0, 0.0), p3(0.5, 2.0 * a, 0.0)],
            &[p3(1.0, 0.0, 0.0), p3(1.0, 10.0, 0.0)],
        ],
    );
    same(n(&s, 0.0, 0.5), [-0.0, -0.0, 1.0]);

    // S = (u, u²v, 0): second-order limit.
    let s = patch(
        2,
        1,
        &[
            &[o, o],
            &[p3(0.5, 0.0, 0.0), p3(0.5, 0.0, 0.0)],
            &[p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)],
        ],
    );
    same(n(&s, 0.0, 0.5), up);

    // S = (u², uv, 0) at the corner: no direction across the edge, so no normal.
    let s = patch(
        2,
        1,
        &[
            &[o, o],
            &[o, p3(0.0, 0.5, 0.0)],
            &[p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 0.0)],
        ],
    );
    same(n(&s, 0.0, 0.0), none);

    // A surface that is a line: interior point, the U-high edge is chosen, no normal.
    let s = bilinear(&[o, o, p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)]);
    same(n(&s, 0.5, 0.5), none);

    // Just off the corner of S = (u + v − uv, uv, uv): the cross product is regular again.
    let s = bilinear(&[o, p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 0.0), p3(1.0, 1.0, 1.0)]);
    let r = n(&s, 1e-15, 0.0);
    let c = std::f64::consts::FRAC_1_SQRT_2;
    same(r, [0.0, -c, c]);

    // S = (u + v, (u − 0.25)v + v², 0) at (0.25, 0): Mr and Ms agree, the special case.
    let s = patch(
        1,
        2,
        &[
            &[o, p3(0.5, -0.125, 0.0), p3(1.0, 0.75, 0.0)],
            &[p3(1.0, 0.0, 0.0), p3(1.5, 0.375, 0.0), p3(2.0, 1.75, 0.0)],
        ],
    );
    same(n(&s, 0.25, 0.0), [-0.0, -0.0, 1.0]);
    // Mirrored about u = 0.5: the U-high edge wins the tie and they disagree.
    let s = patch(
        1,
        2,
        &[
            &[o, p3(0.5, -0.375, 0.0), p3(1.0, 0.25, 0.0)],
            &[p3(1.0, 0.0, 0.0), p3(1.5, 0.125, 0.0), p3(2.0, 1.25, 0.0)],
        ],
    );
    same(n(&s, 0.75, 0.0), [0.0, 0.0, -1.0]);

    // S = (u, u(v − ½)² + u²(v − ½), 0): mixed terms send it to the second-order limit.
    let s = patch(
        2,
        2,
        &[
            &[o, o, o],
            &[
                p3(0.5, 0.125, 0.0),
                p3(0.5, -0.125, 0.0),
                p3(0.5, 0.125, 0.0),
            ],
            &[p3(1.0, -0.25, 0.0), p3(1.0, -0.25, 0.0), p3(1.0, 0.75, 0.0)],
        ],
    );
    same(n(&s, 0.0, 0.5), up);

    // S = (u², u(v − ½), (v − ½)²): the V-high edge has no direction across it.
    let s = patch(
        2,
        2,
        &[
            &[p3(0.0, 0.0, 0.25), p3(0.0, 0.0, -0.25), p3(0.0, 0.0, 0.25)],
            &[
                p3(0.0, -0.25, 0.25),
                p3(0.0, 0.0, -0.25),
                p3(0.0, 0.25, 0.25),
            ],
            &[p3(1.0, -0.5, 0.25), p3(1.0, 0.0, -0.25), p3(1.0, 0.5, 0.25)],
        ],
    );
    same(n(&s, 0.0, 0.5), none);

    // Both nearby edges collapsed: whichever is chosen, no normal.
    let s = bilinear(&[o, o, o, p3(1.0, 1.0, 1.0)]);
    same(n(&s, 0.0, 0.0), none);
    same(n(&s, 0.25, 0.0), none);
}
