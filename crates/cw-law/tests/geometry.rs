//! Laws over curve and surface items.

use cw_geom::Torus;
use cw_geom::kernel::curve::KernelCurve;
use cw_geom::kernel::interval::Interval as KInterval;
use cw_geom::{Plane, Surface};
use cw_law::data::{DataKind, LawData};
use cw_law::{LawError, Session, evaluate, str_to_law};
use cw_math::{Point3, Vector3};

fn law_over(text: &str, item: LawData) -> cw_law::law::Law {
    str_to_law(text.as_bytes(), &[Some(item)], &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law")
}

fn line() -> LawData {
    let c = KernelCurve::Straight {
        root: Point3::new(1.0, 2.0, 3.0),
        direction: Vector3::new(0.0, 0.6, 0.8),
        scale: 2.0,
        subset: KInterval::new(0.0, 5.0),
    };
    LawData::with_curve(DataKind::Curve, c, 0.0, 5.0)
}

fn circle() -> LawData {
    let c = KernelCurve::Ellipse {
        centre: Point3::new(0.0, 0.0, 0.0),
        normal: Vector3::new(0.0, 0.0, 1.0),
        major: Vector3::new(2.0, 0.0, 0.0),
        ratio: 1.0,
        subset: KInterval::new(0.0, 6.0),
    };
    LawData::with_curve(DataKind::Curve, c, 0.0, 6.0)
}

#[test]
fn a_curve_item_gives_points_and_derivatives() {
    let p = evaluate(&law_over("CUR(EDGE1)", line()), &[1.5], None).unwrap();
    assert_eq!(p, vec![1.0, 1.5 * 2.0 * 0.6 + 2.0, 1.5 * 2.0 * 0.8 + 3.0]);
    let d = evaluate(&law_over("DCUR(EDGE1,1)", line()), &[1.5], None).unwrap();
    assert_eq!(d, vec![0.0, 2.0 * 0.6, 2.0 * 0.8]);
    let d2 = evaluate(&law_over("DCUR(EDGE1,2)", line()), &[1.5], None).unwrap();
    assert_eq!(d2, vec![0.0, 0.0, 0.0]);
    // Only the point and the first two derivatives.
    assert_eq!(
        evaluate(&law_over("DCUR(EDGE1,3)", line()), &[1.5], None).unwrap_err(),
        LawError::Hard(0x1771e)
    );
}

#[test]
fn a_circle_item_its_curvature_and_chords() {
    let t = 0.7f64;
    let p = evaluate(&law_over("CUR(EDGE1)", circle()), &[t], None).unwrap();
    assert!((p[0] - 2.0 * t.cos()).abs() < 1e-15 && (p[1] - 2.0 * t.sin()).abs() < 1e-15);
    // The curvature law wants a path item: a curve item is a problem to build it over, and
    // a session that carries on evaluates the curve's curvature.
    let read = |s: &mut Session| str_to_law(b"CURC(EDGE1)", &[Some(circle())], s);
    assert!(read(&mut { Session::STOP }).is_err());
    let mut carry = Session::CARRY_ON;
    let k = read(&mut carry).unwrap().unwrap();
    assert!(carry.problem_found());
    let k = evaluate(&k, &[t], None).unwrap();
    assert!((k[0] - 0.5).abs() < 1e-15);
    let d = evaluate(
        &law_over("CURD(EDGE1)", circle()),
        &[0.0, std::f64::consts::PI],
        None,
    )
    .unwrap();
    assert!((d[0] - 4.0).abs() < 1e-14);
    // The squared chord over the squared parameter step; 1e10 for steps under resabs.
    let i = evaluate(&law_over("CURI(EDGE1)", line()), &[1.0, 3.0], None).unwrap();
    assert!((i[0] - 4.0).abs() < 1e-14);
    let i = evaluate(&law_over("CURI(EDGE1)", line()), &[1.0, 1.0], None).unwrap();
    assert_eq!(i, vec![10_000_000_000.0]);
}

#[test]
fn a_surface_item_gives_points_and_derivatives() {
    let plane = Plane::create(Point3::new(0.0, 0.0, 1.0), Vector3::new(0.0, 0.0, 1.0)).unwrap();
    let full = cw_law::interval::Interval::new(-10.0, 10.0);
    let item = || LawData::with_surface(Surface::Plane(plane), full, full);
    let p = evaluate(&law_over("SURF(SURF1)", item()), &[0.0, 0.0], None).unwrap();
    assert_eq!(p, vec![0.0, 0.0, 1.0]);
    let pu = evaluate(&law_over("DSURF(SURF1,1,0)", item()), &[0.3, 0.4], None).unwrap();
    let pv = evaluate(&law_over("DSURF(SURF1,0,1)", item()), &[0.3, 0.4], None).unwrap();
    let cross = [
        pu[1] * pv[2] - pu[2] * pv[1],
        pu[2] * pv[0] - pu[0] * pv[2],
        pu[0] * pv[1] - pu[1] * pv[0],
    ];
    assert!((cross[2].abs() - 1.0).abs() < 1e-15);
    assert_eq!(
        evaluate(&law_over("DSURF(SURF1,1,2)", item()), &[0.3, 0.4], None).unwrap_err(),
        LawError::Hard(0x17701)
    );
    // Only a spline surface has a spline position.
    assert_eq!(
        evaluate(&law_over("BS(SURF1)", item()), &[0.3, 0.4], None).unwrap_err(),
        LawError::Hard(0x17749)
    );
}

#[test]
fn a_torus_item_takes_the_shorter_evaluator() {
    let t = Torus::create(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        3.0,
        1.0,
    )
    .unwrap();
    let full = cw_law::interval::Interval::new(-10.0, 10.0);
    let item = LawData::with_surface(Surface::Torus(t), full, full);
    let (u, v) = (0.4f64, 1.1f64);
    let p = evaluate(&law_over("SURF(SURF1)", item), &[u, v], None).unwrap();
    let r = 3.0 + u.cos();
    let rho = (p[0] * p[0] + p[1] * p[1]).sqrt();
    assert!((rho - r).abs() < 1e-14 && (p[2] - u.sin()).abs() < 1e-15);
}

#[test]
fn the_curvatures_of_a_surface_item() {
    let full = cw_law::interval::Interval::new(-10.0, 10.0);
    let o = Point3::new(0.0, 0.0, 0.0);
    let cyl = || {
        let c = cw_geom::Cylinder::create(o, Vector3::new(0.0, 0.0, 1.0), 2.0).unwrap();
        LawData::with_surface(Surface::Cylinder(c), full, full)
    };
    let at =
        |text: &str, item: LawData| evaluate(&law_over(text, item), &[0.3, 0.7], None).unwrap();
    let (max, min) = (at("MAXCUR(SURF1)", cyl())[0], at("MINCUR(SURF1)", cyl())[0]);
    assert!(max >= min);
    assert!((max.abs().max(min.abs()) - 0.5).abs() < 1e-15 && max.abs().min(min.abs()) == 0.0);
    assert_eq!(at("GAUSCUR(SURF1)", cyl())[0], max * min);
    assert_eq!(at("MEANCUR(SURF1)", cyl())[0], (max + min) * 0.5);
    let sphere = || {
        let s = cw_geom::Sphere::create(o, 4.0).unwrap();
        LawData::with_surface(Surface::Sphere(s), full, full)
    };
    assert_eq!(at("GAUSCUR(SURF1)", sphere())[0], 0.25 * 0.25);
    assert_eq!(at("MEANCUR(SURF1)", sphere())[0], 0.25);
}

#[test]
fn lengths_and_feet_on_curve_items() {
    // The line runs from (1, 2, 3) along (0, 0.6, 0.8) at scale 2 over [0, 5].
    let lp = law_over("LENGTH_PARAM(EDGE1, X, 3)", line());
    assert_eq!(evaluate(&lp, &[1.0], None).unwrap(), vec![2.5]);
    // A length past the end stops at it.
    assert_eq!(evaluate(&lp, &[4.5], None).unwrap(), vec![5.0]);
    let perp = law_over("CURVEPERP(EDGE1, VEC(5, 2 + 1.2 * X, 3 + 1.6 * X))", line());
    let t = evaluate(&perp, &[2.0], None).unwrap();
    assert!((t[0] - 2.0).abs() < 1e-15, "{t:?}");
    // Held to the curve's ends.
    assert_eq!(evaluate(&perp, &[9.0], None).unwrap(), vec![5.0]);
    let guessed = law_over("CURVEPERP(EDGE1, VEC(0, 2, 3), 1)", line());
    assert_eq!(evaluate(&guessed, &[0.0], None).unwrap(), vec![0.0]);
    // An ellipse: the length a quarter of the way round a circle of radius 2.
    let lp = law_over("LENGTH_PARAM(EDGE1, 0, X)", circle());
    let t = evaluate(&lp, &[std::f64::consts::PI], None).unwrap();
    assert!((t[0] - std::f64::consts::FRAC_PI_2).abs() < 1e-15, "{t:?}");
}

#[test]
fn feet_on_surface_items() {
    let plane = Plane::create(Point3::new(0.0, 0.0, 1.0), Vector3::new(0.0, 0.0, 1.0)).unwrap();
    let full = cw_law::interval::Interval::new(-10.0, 10.0);
    let item = LawData::with_surface(Surface::Plane(plane), full, full);
    let p = evaluate(&law_over("SURF(SURF1)", item.clone()), &[0.25, -0.5], None).unwrap();
    let perp = law_over("SURFPERP(SURF1, VEC(X, Y, 7))", item.clone());
    let uv = evaluate(&perp, &[p[0], p[1]], None).unwrap();
    assert!(
        (uv[0] - 0.25).abs() < 1e-15 && (uv[1] + 0.5).abs() < 1e-15,
        "{uv:?}"
    );
    // Held to the item's intervals.
    let far = evaluate(&perp, &[1e3, -1e3], None).unwrap();
    assert!(far.iter().all(|t| t.abs() == 10.0), "{far:?}");
    // A torus foot, near a guess.
    let torus = Torus::create(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        3.0,
        1.0,
    )
    .unwrap();
    let pi = cw_law::interval::Interval::new(-std::f64::consts::PI, std::f64::consts::PI);
    let item = LawData::with_surface(Surface::Torus(torus), pi, pi);
    let on = evaluate(&law_over("SURF(SURF1)", item.clone()), &[0.5, 1.0], None).unwrap();
    let perp = law_over(
        &format!("SURFPERP(SURF1, VEC({}, {}, {}))", on[0], on[1], on[2]),
        item.clone(),
    );
    let uv = evaluate(&perp, &[0.0], None).unwrap();
    assert!(
        (uv[0] - 0.5).abs() < 1e-12 && (uv[1] - 1.0).abs() < 1e-12,
        "{uv:?}"
    );
    let guessed = law_over(
        &format!(
            "SURFPERP(SURF1, VEC({}, {}, {}), VEC(0.4, 0.9))",
            on[0], on[1], on[2]
        ),
        item,
    );
    let uv = evaluate(&guessed, &[0.0], None).unwrap();
    assert!(
        (uv[0] - 0.5).abs() < 1e-12 && (uv[1] - 1.0).abs() < 1e-12,
        "{uv:?}"
    );
}

#[test]
fn a_mapped_law_reads_its_input_across_an_item_range() {
    // The law of the first item at (e − s)·x + s for the second item's range s..e = 0..5.
    let law = str_to_law(b"MAP(X^2, EDGE1)", &[Some(line())], &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law");
    assert_eq!(evaluate(&law, &[0.5], None).unwrap(), vec![6.25]);
}

#[test]
fn feet_on_ellipse_items() {
    // The circle of radius 2 about the origin, over [0, 6].
    let perp = law_over("CURVEPERP(EDGE1, VEC(3 * cos(X), 3 * sin(X), 1))", circle());
    let t = evaluate(&perp, &[1.25], None).unwrap();
    assert!((t[0] - 1.25).abs() < 1e-15, "{t:?}");
    let c = KernelCurve::Ellipse {
        centre: Point3::new(0.0, 0.0, 0.0),
        normal: Vector3::new(0.0, 0.0, 1.0),
        major: Vector3::new(2.0, 0.0, 0.0),
        ratio: 0.5,
        subset: KInterval::unbounded(),
    };
    let item = LawData::with_curve(DataKind::Curve, c, -3.0, 3.0);
    // P(t) = (2 cos t, sin t) has the normal (cos t, 2 sin t); half of it out from P(t) is a
    // point whose foot is P(t).
    let perp = law_over("CURVEPERP(EDGE1, VEC(2.5 * cos(X), 2 * sin(X), 0))", item);
    let t = evaluate(&perp, &[0.6], None).unwrap();
    assert!((t[0] - 0.6).abs() < 1e-9, "{t:?}");
}

#[test]
fn wire_joins_and_reversed_edge_derivatives() {
    use cw_law::data::WireEdge;
    let line = WireEdge {
        curve: KernelCurve::Straight {
            root: Point3::new(0., 0., 0.),
            direction: Vector3::X,
            scale: 1.,
            subset: KInterval::new(0., 2.),
        },
        start: 1.,
        range: (0., 2.),
        scale: 2.,
    };
    let arc = WireEdge {
        curve: KernelCurve::Ellipse {
            centre: Point3::new(0., 0., 0.),
            normal: Vector3::Z,
            major: Vector3::new(2., 0., 0.),
            ratio: 1.,
            subset: KInterval::new(-3., 0.),
        },
        start: 2.,
        range: (0., -3.),
        scale: -3.,
    };
    assert!(LawData::with_wire(vec![]).is_none());
    assert!(LawData::with_wire(vec![arc.clone(), line.clone()]).is_none());
    for start in [1.5, 2.5, f64::NAN] {
        let mut bad = arc.clone();
        bad.start = start;
        assert!(LawData::with_wire(vec![line.clone(), bad]).is_none());
    }
    for scale in [0., f64::INFINITY, f64::NAN, 1.] {
        let mut bad = arc.clone();
        bad.scale = scale;
        assert!(LawData::with_wire(vec![bad]).is_none());
    }
    let item = LawData::with_wire(vec![line, arc]).unwrap();
    assert_eq!(item.range(), (1., 3.));
    let wire = law_over("WIRE(WIRE1)", item.clone());
    let first = wire.derivative(&mut { Session::STOP }, 0).unwrap();
    let second = first.derivative(&mut { Session::STOP }, 0).unwrap();
    assert_eq!(evaluate(&wire, &[1.5], None).unwrap(), [1., 0., 0.]);
    assert_eq!(evaluate(&first, &[1.5], None).unwrap(), [2., 0., 0.]);
    assert_eq!(evaluate(&wire, &[2.], None).unwrap(), [2., 0., 0.]);
    assert_eq!(evaluate(&first, &[2.], None).unwrap(), [0., -6., 0.]);
    assert_eq!(evaluate(&second, &[2.], None).unwrap(), [-18., 0., 0.]);
    let joins = cw_law::singular::singularities(&mut { Session::STOP }, &wire, 1., 3.).unwrap();
    assert_eq!(joins.at[0], [2.]);
    assert_eq!(joins.kind[0], [1]);
    let curvature = str_to_law(b"CURC(WIRE1)", &[Some(item.clone())], &mut {
        Session::CARRY_ON
    })
    .unwrap()
    .unwrap();
    assert_eq!(evaluate(&curvature, &[1.5], None).unwrap(), [0.]);
    assert_eq!(evaluate(&curvature, &[2.], None).unwrap(), [0.5]);
    assert_eq!(
        evaluate(&law_over("DWIRE(WIRE1,3)", item), &[1.5], None),
        Err(LawError::Hard(0x1771f))
    );
}

#[test]
fn pcurve_laws_keep_both_parameters_and_differentiate_in_knot_units() {
    use cw_math::Point2;
    let curve = cw_nurbs::NurbsCurve2::create_non_rational(
        &[
            Point2::new(0., 0.),
            Point2::new(1., 0.),
            Point2::new(2., 4.),
        ],
        2,
        &[1., 1., 1., 3., 3., 3.],
        false,
    )
    .unwrap();
    let item = LawData::with_pcurve(curve);
    assert_eq!(item.range(), (1., 3.));
    let pc = law_over("PCUR(PCURVE1)", item.clone());
    assert_eq!(evaluate(&pc, &[2.], None).unwrap(), [1., 1.]);
    let d = pc.derivative(&mut { Session::STOP }, 0).unwrap();
    assert_eq!(evaluate(&d, &[2.], None).unwrap(), [1., 2.]);
    let dd = law_over("DPCUR(PCURVE1,2)", item.clone());
    assert_eq!(evaluate(&dd, &[2.], None).unwrap(), [0., 2.]);
    let invalid = law_over("DPCUR(PCURVE1,3)", item);
    assert_eq!(
        evaluate(&invalid, &[2.], None),
        Err(LawError::Hard(0x1773c))
    );
}

#[test]
fn spline_law_extrapolates_and_differentiates() {
    let item = LawData::with_spline(
        2,
        2,
        vec![0., 0., 0., 1., 1., 1.],
        vec![0., 0., 1., 0., 2., 4.],
    )
    .unwrap();
    let l = law_over("SPLINE_LAW(SPLINE_LAW1)", item);
    let d = l.derivative(&mut { Session::STOP }, 0).unwrap();
    let dd = d.derivative(&mut { Session::STOP }, 0).unwrap();
    assert_eq!(evaluate(&l, &[0.5], None).unwrap(), [1., 1.]);
    assert_eq!(evaluate(&l, &[-1.], None).unwrap(), [-2., 0.]);
    assert_eq!(evaluate(&l, &[2.], None).unwrap(), [4., 12.]);
    assert_eq!(evaluate(&d, &[0.5], None).unwrap(), [2., 4.]);
    assert_eq!(evaluate(&dd, &[1.], Some(-1)).unwrap(), [0., 8.]);
    assert_eq!(evaluate(&dd, &[1.], Some(1)).unwrap(), [0., 0.]);
}

#[test]
fn spline_knots_keep_their_sided_values_and_multiplicity() {
    let item = LawData::with_spline(
        1,
        1,
        vec![0., 0., 1., 2., 2., 3., 3.],
        vec![0., 1., 1., 4., 5.],
    )
    .unwrap();
    let l = law_over("SPLINE_LAW(SPLINE_LAW1)", item);
    let s = cw_law::singular::singularities(&mut { Session::STOP }, &l, 0., 3.).unwrap();
    assert_eq!(s.at[0], [1., 2.]);
    assert_eq!(s.kind[0], [1, 0]);
    assert_eq!(evaluate(&l, &[2.], Some(-1)).unwrap(), [1.]);
    assert_eq!(evaluate(&l, &[2.], Some(1)).unwrap(), [4.]);
    assert!(LawData::with_spline(1, 1, vec![0., 0., 0., 1., 1.], vec![0., 1., 2.]).is_none());
    assert!(LawData::with_spline(1, 0, vec![], vec![]).is_none());
}

#[test]
fn pattern_transforms_use_the_last_axis_as_the_fast_index() {
    use cw_law::transf::Transf;
    let transforms = (0..6)
        .map(|i| Transf::translate([f64::from(i), 2., 3.]))
        .collect();
    let item = LawData::with_pattern(vec![2, 3], transforms).unwrap();
    let law = law_over("PATTRANS(PAT1)", item);
    assert_eq!(law.take_dim().unwrap(), 2);
    let v = evaluate(&law, &[1., 1.], None).unwrap();
    assert_eq!(&v[..9], &Transf::IDENTITY.matrix);
    assert_eq!(&v[9..], &[4., 2., 3., 1.]);
    assert_eq!(evaluate(&law, &[0.5, 1.], None).unwrap()[9], 2.);
    assert_eq!(evaluate(&law, &[0., -1.], None).unwrap()[9..12], [0.; 3]);
    assert!(evaluate(&law, &[0.], None).is_err());
    assert!(LawData::with_pattern(vec![2, 3], vec![]).is_none());
    assert!(LawData::with_pattern(vec![i32::MAX, 2], vec![]).is_none());
}

#[test]
fn analytic_curve_forms_drive_frenet_normals() {
    let ellipse = LawData::with_curve(
        DataKind::Curve,
        KernelCurve::Ellipse {
            centre: Point3::new(3., -1., 5.),
            normal: Vector3::X,
            major: Vector3::new(0., 4., 0.),
            ratio: 0.25,
            subset: KInterval::new(0., 3.),
        },
        0.,
        3.,
    );
    for item in [line(), circle(), ellipse] {
        let analytic = item.law_form().unwrap().unwrap();
        let direct = law_over("CUR(EDGE1)", item);
        let derivative = analytic.derivative(&mut { Session::STOP }, 0).unwrap();
        let direct_derivative = direct.derivative(&mut { Session::STOP }, 0).unwrap();
        for (a, b) in [(analytic, direct), (derivative, direct_derivative)] {
            for t in [0., 0.25, 1.5, 2.99] {
                let expected = evaluate(&b, &[t], None).unwrap();
                let got = evaluate(&a, &[t], None).unwrap();
                assert!(
                    got.iter().zip(expected).all(|(x, y)| (x - y).abs() < 1e-12),
                    "{t} {got:?}"
                );
            }
        }
    }
    let normal = law_over("FRENET(CUR(EDGE1))", circle());
    assert_eq!(evaluate(&normal, &[0.], None).unwrap(), [-1., 0., 0.]);
}

#[test]
fn surface_perp_uses_the_spline_foot_and_respects_item_bounds() {
    use cw_law::interval::Interval;
    use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties};
    let open = NurbsSurfaceProperties::OPEN;
    let knots = [0., 0., 1., 1.];
    let net = [
        Point3::new(0., 0., 1.),
        Point3::new(0., 4., 1.),
        Point3::new(2., 0., 3.),
        Point3::new(2., 4., 3.),
    ];
    let surface = NurbsSurface::create(1, 1, 2, 2, &net, &knots, &knots, &[], open, open).unwrap();
    let interval = Interval::new(0.3, 0.6);
    let item = LawData::with_surface(Surface::Nurbs(surface), interval, interval);
    // Orthogonal projection onto z = x + 1 gives (0.5, 3, 1.5) at (0.25, 0.75).
    let fit = law_over("SURFPERP(SURF1,VEC(-0.5,3,2.5))", item.clone());
    let near = law_over("SURFPERP(SURF1,VEC(-0.5,3,2.5),VEC(0.2,0.7))", item);
    assert_eq!(evaluate(&fit, &[0.], None).unwrap(), [0.3, 0.6]);
    let uv = evaluate(&near, &[0.], None).unwrap();
    assert!(
        (uv[0] - 0.25).abs() < 1e-10 && (uv[1] - 0.75).abs() < 1e-10,
        "{uv:?}"
    );
}

#[test]
fn fit_splits_at_a_corner_and_rejects_a_jump() {
    let fit = |knots, values| {
        let data = LawData::with_spline(1, 3, knots, values).unwrap();
        let law = law_over("SPLINE_LAW(SPLINE_LAW1)", data);
        cw_law::lawfit::sg_curve_law(&mut { Session::STOP }, &law, 0., 2., 1e-5).unwrap()
    };
    let corner = fit(
        vec![0., 0., 0.7, 2., 2.],
        vec![0., 0., 0., 1., 0., 0., 1., 1., 0.],
    );
    let (bs, _) = corner.fit.unwrap();
    assert_eq!(&bs.knots[4..7], &[0.7; 3]);
    assert_eq!(bs.points.len(), 7);
    assert_eq!(bs.points[3], [1., 0., 0.]);
    assert_eq!(bs.points[2][1], 0.);
    assert_eq!(bs.points[4][0], 1.);
    let jump = fit(
        vec![0., 0., 0.7, 0.7, 2., 2.],
        vec![0., 0., 0., 1., 0., 0., 2., 0., 0., 2., 1., 0.],
    );
    assert!(jump.fit.is_none());
    assert_eq!(jump.fitol, -1.);
}
