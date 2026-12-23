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
