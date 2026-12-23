//! The kernel's exact parameter-space curves for the cases it knows without fitting: any
//! curve lying in a plane, a circle about the axis of a circular cone or cylinder, and a
//! straight line along a cone's or cylinder's rulings.
//!
//! - **On the surface:** the curve must pass the surface's point test at 0, ¼, ½, ¾ and 1 of
//!   its range (not at 1 when periodic). A range under `1e-11` long has no such curve.
//! - **Plane:** the curve's spline form is carried into the plane's frame (`u` along the unit
//!   u-direction, `v` along normal × u, both scaled by `1/|u-derivative|`, `v` reversed on a
//!   plane whose v runs the other way) and its z dropped.
//! - **Circle on a circular cone or cylinder:** its axis parallel to the cone's (the cross
//!   product's squared length under `1e-20`) and its centre on that axis to `resabs`. The
//!   curve is the line between the parameters of its ends, v raised by a turn so it runs the
//!   circle's way (with the axes opposed, the start raised); a closed circle runs one full turn.
//! - **Straight on a cone or cylinder** (or a spline of one span at degree 1): the line between
//!   the parameters of its ends. Where the ends' v differ by over `1e-11` the tolerance is
//!   at most `resabs` (`resabs` when not positive). On a cylinder, ends over π apart in v take
//!   the start's v when the end point is still met within the tolerance. On a cone, an end at
//!   the apex takes the other end's v; ends over π/100 apart take the v of the end further from
//!   the apex, checked against both ends' points. With a positive tolerance the curve's middle
//!   must lie within it of the surface point at the middle parameters.

use super::bs::BsCurve;
use super::curve::KernelCurve;
use super::cvec::{RESABS, RESNOR};
use super::interval::Interval;
use super::surface::KernelSurface;

type V = [f64; 3];

/// The point of `curve` at `t` by the kernel's position evaluator.
fn point_at(curve: &KernelCurve, t: f64) -> Option<V> {
    match curve.eval(t) {
        Some((p, _)) => Some(p),
        None => curve.evaluate(t, 0, 0).map(|d| d.point),
    }
}

/// `(1 − f)·lo + f·hi`.
fn interpolate(r: &Interval, f: f64) -> f64 {
    (1.0 - f) * r.lo + f * r.hi
}

/// Whether every component of `a − b` is within `tol` and `|a − b|² ≤ tol²`.
fn within(a: V, b: V, tol: f64) -> bool {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    d.iter().all(|v| *v <= tol && -tol <= *v)
        && d[1] * d[1] + d[0] * d[0] + d[2] * d[2] <= tol * tol
}

/// Whether `curve` lies on `surface` at the kernel's five sample points.
fn on_surface(curve: &KernelCurve, surface: &KernelSurface) -> Option<bool> {
    let r = curve.param_range();
    let n = if curve.periodic() { 4 } else { 5 };
    for i in 0..n {
        let p = point_at(curve, interpolate(&r, f64::from(i) * 0.25))?;
        if !surface.test_point_tol(p, 0.0)? {
            return Some(false);
        }
    }
    Some(true)
}

/// A degree-1 parameter-space line from `a` to `b` over `r`.
fn line(a: [f64; 2], b: [f64; 2], r: &Interval, closed: bool, periodic: bool) -> BsCurve {
    BsCurve {
        degree: 1,
        knots: vec![r.lo, r.lo, r.hi, r.hi],
        ctrl: vec![[a[0], a[1], 0.0], [b[0], b[1], 0.0]],
        weights: None,
        closed,
        periodic,
    }
}

/// The plane case: the curve's spline form in the plane's frame.
fn plane_pcurve(curve: &KernelCurve, surface: &KernelSurface, r: &Interval) -> Option<BsCurve> {
    let KernelSurface::Plane {
        root,
        normal,
        u_deriv,
        reverse_v,
    } = surface
    else {
        return None;
    };
    let lu = (u_deriv[0] * u_deriv[0] + u_deriv[1] * u_deriv[1] + u_deriv[2] * u_deriv[2]).sqrt();
    if lu == 0.0 {
        return None;
    }
    let u = [u_deriv[0] / lu, u_deriv[1] / lu, u_deriv[2] / lu];
    let n = *normal;
    let s = 1.0 / lu;
    let identity = within(u, [1.0, 0.0, 0.0], RESABS) && within(n, [0.0, 0.0, 1.0], RESABS);
    let v = [
        n[1] * u[2] - n[2] * u[1],
        n[2] * u[0] - n[0] * u[2],
        n[0] * u[1] - n[1] * u[0],
    ];
    let mut bs = BsCurve::make_cur(curve, r.lo, r.hi)?;
    let flip = if *reverse_v { -1.0 } else { 1.0 };
    bs.transform(|p| {
        let d = [p[0] - root[0], p[1] - root[1], p[2] - root[2]];
        if identity {
            [d[0] * s, d[1] * s * flip, 0.0]
        } else {
            [
                (d[0] * u[0] + d[1] * u[1] + d[2] * u[2]) * s,
                (d[0] * v[0] + d[1] * v[1] + d[2] * v[2]) * s * flip,
                0.0,
            ]
        }
    });
    Some(bs)
}

/// The circle about a circular cone's axis, or `None` when the circle is not one.
fn circle_pcurve(
    curve: &KernelCurve,
    surface: &KernelSurface,
    r: &Interval,
) -> Option<Option<BsCurve>> {
    let (
        KernelCurve::Ellipse {
            centre: cc,
            normal: cn,
            ratio: cr,
            ..
        },
        KernelSurface::Cone {
            centre: sc,
            normal: a,
            ratio: sr,
            ..
        },
    ) = (curve, surface)
    else {
        return Some(None);
    };
    if *cr != 1.0 || *sr != 1.0 {
        return Some(None);
    }
    let c = [cn.x, cn.y, cn.z];
    let x1 = a[2] * c[0] - a[0] * c[2];
    let x2 = a[1] * c[2] - a[2] * c[1];
    let x3 = a[0] * c[1] - a[1] * c[0];
    if RESNOR * RESNOR <= x1 * x1 + x2 * x2 + x3 * x3 {
        return Some(None);
    }
    let mut d = [cc.x - sc[0], cc.y - sc[1], cc.z - sc[2]];
    let h = d[0] * a[0] + d[1] * a[1] + d[2] * a[2];
    for k in 0..3 {
        d[k] -= h * a[k];
    }
    if !super::cvec::is_zero(d, RESABS) {
        return Some(None);
    }
    let periodic = curve.periodic();
    let closed = curve.closed();
    let rev = 0.0 > c[1] * a[1] + c[0] * a[0] + c[2] * a[2];
    let tau = std::f64::consts::TAU;
    let mut uv0 = surface.param(point_at(curve, r.lo)?, None);
    let mut uv1;
    if !closed {
        uv1 = surface.param(point_at(curve, r.hi)?, None);
        if !rev {
            if uv0[1] > uv1[1] {
                uv1[1] += tau;
            }
        } else if uv1[1] > uv0[1] {
            uv0[1] += tau;
        }
    } else if !rev {
        uv1 = [uv0[0], uv0[1] + tau];
    } else {
        uv1 = uv0;
        uv0[1] += tau;
    }
    Some(Some(line(uv0, uv1, r, closed, periodic)))
}

/// A straight along a cone's or cylinder's rulings.
fn straight_pcurve(curve: &KernelCurve, surface: &KernelSurface, tol: f64) -> Option<BsCurve> {
    let KernelSurface::Cone { sine, .. } = surface else {
        return None;
    };
    let mut r = curve.param_range();
    if r.bounds != super::interval::Bounds::Both {
        r = Interval::new(0.0, 1.0);
    }
    let pa = point_at(curve, r.lo)?;
    let pb = point_at(curve, r.hi)?;
    let mut s = surface.param(pa, None);
    let mut e = surface.param(pb, None);
    let mut tol = tol;
    if 1e-11 < (e[1] - s[1]).abs() {
        tol = if 0.0 > tol { RESABS } else { RESABS.min(tol) };
    }
    let mut straight = true;
    let eval = |uv: [f64; 2]| surface.evaluate(uv, 0).map(|(d, _)| d.point);
    if sine.abs() < RESNOR {
        if (e[1] - s[1]).abs() > std::f64::consts::PI {
            let pe = eval(e)?;
            e[1] = s[1];
            if tol > 0.0 && !within(eval(e)?, pe, tol) {
                straight = false;
            }
        }
    } else {
        let apex = surface.apex()?;
        if within(pa, apex, RESABS) {
            s[1] = e[1];
        } else if within(pb, apex, RESABS) {
            e[1] = s[1];
        } else if (e[1] - s[1]).abs() > std::f64::consts::PI / 100.0 {
            let ps = eval(s)?;
            let pe = eval(e)?;
            let dist = |p: V| {
                let d = [p[0] - apex[0], p[1] - apex[1], p[2] - apex[2]];
                (d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt()
            };
            if dist(pb) > dist(pa) {
                s[1] = e[1];
            } else {
                e[1] = s[1];
            }
            if tol <= 0.0 {
                return Some(line(s, e, &r, false, false));
            }
            if !(within(eval(s)?, ps, tol) && within(eval(e)?, pe, tol)) {
                straight = false;
            }
        }
    }
    if !straight {
        return None;
    }
    if tol > 0.0 {
        let pm = point_at(curve, r.mid_pt())?;
        let (foot, _) = surface.point_perp(pm, None)?;
        let mid = [0.5 * (e[0] + s[0]), 0.5 * (s[1] + e[1])];
        if !within(foot, eval(mid)?, tol) {
            return None;
        }
    }
    Some(line(s, e, &r, false, false))
}

/// The kernel's exact parameter-space curve of `curve` on `surface`, with the fitting
/// tolerance `tol`; `None` when the kernel has no special case for the pair.
pub(crate) fn special_case(
    curve: &KernelCurve,
    surface: &KernelSurface,
    tol: f64,
) -> Option<BsCurve> {
    let r = curve.param_range();
    if r.length() < 1e-11 {
        return None;
    }
    match surface {
        KernelSurface::Plane { .. } => {
            if !on_surface(curve, surface)? {
                return None;
            }
            plane_pcurve(curve, surface, &r)
        }
        KernelSurface::Cone { .. } => {
            if !on_surface(curve, surface)? {
                return None;
            }
            let one_span_line = matches!(curve, KernelCurve::Spline { curve: c, .. }
                if c.degree() == 1 && c.control_point_count() == 2);
            if let Some(found) = circle_pcurve(curve, surface, &r)? {
                return Some(found);
            }
            if matches!(curve, KernelCurve::Straight { .. }) || one_span_line {
                return straight_pcurve(curve, surface, tol);
            }
            None
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Cylinder, Plane, Surface};
    use cw_math::{Point3, Vector3};

    #[test]
    fn circle_in_plane_maps_to_the_plane_frame() {
        let plane = Surface::Plane(
            Plane::create(Point3::new(0.0, 0.0, 1.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        );
        let ks = KernelSurface::from_surface(&plane);
        let c = KernelCurve::Ellipse {
            centre: Point3::new(1.0, 0.0, 1.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::new(0.0, std::f64::consts::PI),
        };
        let pc = special_case(&c, &ks, 0.0).unwrap();
        // Between the arcs' break angles a rational arc is not parametrised by angle; every
        // point is on the circle, and the break angles land where the curve does.
        for k in 0..=10 {
            let t = std::f64::consts::PI * f64::from(k) / 10.0;
            let p = pc.eval(t);
            let r = ((p[0] - 1.0).powi(2) + p[1].powi(2)).sqrt();
            assert!((r - 2.0).abs() < 1e-12, "{t} {p:?}");
        }
        for t in [0.0, std::f64::consts::FRAC_PI_2, std::f64::consts::PI] {
            let p = pc.eval(t);
            let uv = ks.param([1.0 + 2.0 * t.cos(), 2.0 * t.sin(), 1.0], None);
            assert!((p[0] - uv[0]).abs() < 1e-12 && (p[1] - uv[1]).abs() < 1e-12);
        }
    }

    #[test]
    fn off_surface_curve_has_none() {
        let plane = Surface::Plane(
            Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        );
        let ks = KernelSurface::from_surface(&plane);
        let c = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(0.0, 0.6, 0.8),
            scale: 1.0,
            subset: Interval::new(0.0, 1.0),
        };
        assert!(special_case(&c, &ks, 0.0).is_none());
    }

    #[test]
    fn ruling_on_a_cylinder_is_a_line_in_u() {
        let cyl = Surface::Cylinder(
            Cylinder::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0), 2.0).unwrap(),
        );
        let ks = KernelSurface::from_surface(&cyl);
        let c = KernelCurve::Straight {
            root: Point3::new(2.0, 0.0, 0.0),
            direction: Vector3::new(0.0, 0.0, 1.0),
            scale: 1.0,
            subset: Interval::new(0.0, 3.0),
        };
        let pc = special_case(&c, &ks, 0.0).unwrap();
        let (a, b) = (pc.eval(0.0), pc.eval(3.0));
        assert_eq!(a[1], b[1]);
        assert!((ks.evaluate([b[0], b[1]], 0).unwrap().0.point[2] - 3.0).abs() < 1e-12);
    }

    #[test]
    fn circle_about_a_cylinder_axis_runs_a_full_turn() {
        let cyl = Surface::Cylinder(
            Cylinder::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0), 2.0).unwrap(),
        );
        let ks = KernelSurface::from_surface(&cyl);
        let pi = std::f64::consts::PI;
        let c = KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 1.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::new(-pi, pi),
        };
        let pc = special_case(&c, &ks, 0.0).unwrap();
        assert!(pc.closed);
        let (a, b) = (pc.ctrl[0], pc.ctrl[1]);
        assert_eq!(a[0], b[0]);
        assert!((b[1] - a[1]).abs() - std::f64::consts::TAU < 1e-12);
    }
}
