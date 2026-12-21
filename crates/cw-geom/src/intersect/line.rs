//! Intersections of `Line3D` and `InfiniteLine3D` with curves and surfaces.

use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Tolerance, Vector3};

use crate::conic::Conic;
use crate::conventions::INTERSECTION_TOLERANCE;
use crate::curve3d::{Curve3D, InfiniteLine3D, Line3D};
use crate::intersect::hits::PointHits;
use crate::intersect::solve::{
    Cand, Cands, Params, accept, polynomial_candidates, quadratic_candidates,
};
use crate::surface::Surface;

/// A line as the intersection code sees it: `origin + t·dir` for `t` in `[lo, hi]`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LineRef {
    pub origin: Point3,
    pub dir: Vector3,
    pub lo: f64,
    pub hi: f64,
}

impl LineRef {
    pub fn segment(l: &Line3D) -> Self {
        Self {
            origin: l.start_point(),
            dir: l.direction(),
            lo: 0.0,
            hi: 1.0,
        }
    }

    pub fn infinite(l: &InfiniteLine3D) -> Self {
        Self {
            origin: l.origin(),
            dir: l.raw_direction(),
            lo: f64::NEG_INFINITY,
            hi: f64::INFINITY,
        }
    }

    pub fn of(c: &Curve3D) -> Option<Self> {
        match c {
            Curve3D::Line(l) => Some(Self::segment(l)),
            Curve3D::InfiniteLine(l) => Some(Self::infinite(l)),
            _ => None,
        }
    }

    /// The point at `t` when `t` is inside the range (with the intersection tolerance as
    /// slack, then clamped), otherwise `None`.
    #[inline]
    pub fn point_in_range(&self, t: f64) -> Option<Point3> {
        let slack = INTERSECTION_TOLERANCE / self.dir.length();
        if t < self.lo - slack || t > self.hi + slack {
            return None;
        }
        Some(self.origin + self.dir * t.clamp(self.lo, self.hi))
    }
}

/// The conic of a circular or elliptical curve.
pub(crate) fn conic_of(c: &Curve3D) -> Option<Conic<Point3>> {
    match c {
        Curve3D::Arc(a) => Some(a.conic()),
        Curve3D::Circle(a) => Some(a.conic()),
        Curve3D::Ellipse(a) => Some(a.conic()),
        Curve3D::EllipticalArc(a) => Some(a.conic()),
        _ => None,
    }
}

/// Distance from `p` to the bounded curve.
#[inline]
pub(crate) fn distance_to_curve(c: &Curve3D, p: Point3) -> f64 {
    match c.parameter_at_point(p).and_then(|t| c.point_at(t)) {
        Ok(q) => q.distance_to(p),
        Err(_) => f64::INFINITY,
    }
}

/// Turns accepted line parameters into points, in ascending parameter order.
fn points(line: &LineRef, params: &Params) -> PointHits {
    let mut out = PointHits::new();
    for &t in params.iter() {
        if let Some(p) = line.point_in_range(t) {
            out.push(p);
        }
    }
    out
}

/// Points where `line` meets the bounded curve `curve`.
pub(crate) fn line_curve(line: &LineRef, curve: &Curve3D) -> PointHits {
    let mut cands = Cands::new();
    if let Some(other) = LineRef::of(curve) {
        // Closest points of two non-parallel lines; parallel (or overlapping) lines give
        // nothing.
        let (d1, d2) = (line.dir, other.dir);
        if d1.is_parallel_to_with(d2, Tolerance::GLOBAL) {
            return PointHits::new();
        }
        let w0 = line.origin - other.origin;
        let (a, b, c) = (d1.dot(d1), d1.dot(d2), d2.dot(d2));
        let (d, e) = (d1.dot(w0), d2.dot(w0));
        let den = a * c - b * b;
        cands.push(Cand {
            t: (b * e - c * d) / den,
            critical: false,
        });
    } else if let Some(k) = conic_of(curve) {
        conic_candidates(line, &k, &mut cands);
    }
    let params = accept(&mut cands, |t| match line.point_in_range(t) {
        Some(p) => distance_to_curve(curve, p),
        None => f64::INFINITY,
    });
    points(line, &params)
}

/// Candidate line parameters where the line meets the conic's full curve.
fn conic_candidates(line: &LineRef, k: &Conic<Point3>, cands: &mut Cands) {
    let (ra, rb) = (k.a.length(), k.b.length());
    let x = k.a / ra;
    let y = k.b / rb;
    let n = x.cross(y).normalized();
    let h = n.dot(line.origin - k.center);
    let dn = n.dot(line.dir);
    if !n.is_perpendicular_to_with(line.dir, Tolerance::GLOBAL) {
        cands.push(Cand {
            t: -h / dn,
            critical: false,
        });
        return;
    }
    if h.abs() > INTERSECTION_TOLERANCE {
        return;
    }
    // Coplanar: solve (px + t dx)²/a² + (py + t dy)²/b² = 1.
    let w = line.origin - k.center;
    let (px, py) = (w.dot(x), w.dot(y));
    let (dx, dy) = (line.dir.dot(x), line.dir.dot(y));
    let (ia, ib) = (1.0 / (ra * ra), 1.0 / (rb * rb));
    quadratic_candidates(
        px * px * ia + py * py * ib - 1.0,
        2.0 * (px * dx * ia + py * dy * ib),
        dx * dx * ia + dy * dy * ib,
        cands,
    );
}

/// Points where `line` meets the (untrimmed) surface, in ascending line parameter.
pub(crate) fn line_surface(line: &LineRef, surface: &Surface) -> PointHits {
    let len = line.dir.length();
    let u = line.dir / len;
    let mut cands = Cands::new();
    match surface {
        Surface::Plane(p) => {
            let n = p.normal();
            if n.is_perpendicular_to_with(u, Tolerance::GLOBAL) {
                return PointHits::new();
            }
            cands.push(Cand {
                t: n.dot(p.origin() - line.origin) / n.dot(u),
                critical: false,
            });
        }
        Surface::Sphere(s) => {
            let l = line.origin - s.origin();
            let r = s.radius();
            quadratic_candidates(l.dot(l) - r * r, 2.0 * l.dot(u), 1.0, &mut cands);
        }
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::EllipticalCylinder(_)
        | Surface::EllipticalCone(_) => {
            let core = match surface {
                Surface::Cylinder(c) => c.core(),
                Surface::Cone(c) => c.core(),
                Surface::EllipticalCylinder(c) => c.core(),
                Surface::EllipticalCone(c) => c.core(),
                _ => unreachable!(),
            };
            let l = core.frame.local_point(line.origin);
            let d = core.frame.vector_to_local(u);
            let (a, b) = (core.a, core.b);
            if !core.is_cone() {
                if !(a > 0.0 && b > 0.0) {
                    return PointHits::new();
                }
                let (ia, ib) = (1.0 / (a * a), 1.0 / (b * b));
                quadratic_candidates(
                    l.x * l.x * ia + l.y * l.y * ib - 1.0,
                    2.0 * (l.x * d.x * ia + l.y * d.y * ib),
                    d.x * d.x * ia + d.y * d.y * ib,
                    &mut cands,
                );
            } else {
                // x² + q²·y² = (a + ka·z)², q = a/b (1 for a circular cone).
                let q2 = if core.is_circular() {
                    1.0
                } else {
                    (a / b) * (a / b)
                };
                let k = core.ka;
                let f0 = a + k * l.z;
                quadratic_candidates(
                    l.x * l.x + q2 * l.y * l.y - f0 * f0,
                    2.0 * (l.x * d.x + q2 * l.y * d.y - k * f0 * d.z),
                    d.x * d.x + q2 * d.y * d.y - k * k * d.z * d.z,
                    &mut cands,
                );
            }
        }
        Surface::Torus(t) => {
            let f = t.frame();
            let l = f.local_point(line.origin);
            let d = f.vector_to_local(u);
            let (big, r) = (t.major_radius(), t.minor_radius());
            let beta = 2.0 * l.dot(d);
            let gamma = l.dot(l) + big * big - r * r;
            let k = 4.0 * big * big;
            let c = [
                gamma * gamma - k * (l.x * l.x + l.y * l.y),
                2.0 * beta * gamma - k * 2.0 * (l.x * d.x + l.y * d.y),
                beta * beta + 2.0 * gamma - k * (d.x * d.x + d.y * d.y),
                2.0 * beta,
                1.0,
            ];
            polynomial_candidates(&c, &mut cands);
        }
    }
    // Candidates are unit-speed distances; convert to line parameters.
    for c in cands.as_mut_slice() {
        c.t /= len;
    }
    let params = accept(&mut cands, |t| match line.point_in_range(t) {
        Some(p) => surface.distance_to(p),
        None => f64::INFINITY,
    });
    points(line, &params)
}

impl Line3D {
    /// Points where this segment meets `curve` (bounded on both sides), in ascending order
    /// along this segment. Parallel lines and overlapping geometry give no points (see
    /// [`OVERLAP_REPORTS_NOTHING`](crate::conventions::OVERLAP_REPORTS_NOTHING)); a tangency
    /// gives one point.
    #[must_use]
    pub fn intersect_with_curve(&self, curve: &Curve3D) -> PointHits {
        line_curve(&LineRef::segment(self), curve)
    }

    /// Points where this segment meets `surface`, in ascending order along the segment.
    #[must_use]
    pub fn intersect_with_surface(&self, surface: &Surface) -> PointHits {
        line_surface(&LineRef::segment(self), surface)
    }
}

impl InfiniteLine3D {
    /// Points where this line meets `curve` (bounded where the curve is), in ascending
    /// parameter order along this line. Rules as [`Line3D::intersect_with_curve`].
    #[must_use]
    pub fn intersect_with_curve(&self, curve: &Curve3D) -> PointHits {
        line_curve(&LineRef::infinite(self), curve)
    }

    /// Points where this line meets `surface`, in ascending parameter order.
    #[must_use]
    pub fn intersect_with_surface(&self, surface: &Surface) -> PointHits {
        line_surface(&LineRef::infinite(self), surface)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curve3d::{Arc3D, Circle3D, Ellipse3D};
    use crate::surface::{Cone, Cylinder, Plane, Sphere, Torus};
    use std::f64::consts::FRAC_PI_4;

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn line_line() {
        let a = Line3D::create(p(-1.0, 0.0, 0.0), p(1.0, 0.0, 0.0)).unwrap();
        let b = Line3D::create(p(0.5, -1.0, 0.0), p(0.5, 1.0, 0.0)).unwrap();
        let h = a.intersect_with_curve(&Curve3D::Line(b));
        assert_eq!(h.as_slice(), &[p(0.5, 0.0, 0.0)]);
        // Only the extension meets: bounded segments give nothing.
        let c = Line3D::create(p(2.0, -1.0, 0.0), p(2.0, 1.0, 0.0)).unwrap();
        assert!(a.intersect_with_curve(&Curve3D::Line(c)).is_empty());
        let inf = a.as_infinite_line();
        assert_eq!(
            inf.intersect_with_curve(&Curve3D::Line(c)).as_slice(),
            &[p(2.0, 0.0, 0.0)]
        );
        // Skew lines.
        let d = Line3D::create(p(0.0, -1.0, 1e-6), p(0.0, 1.0, 1e-6)).unwrap();
        assert!(a.intersect_with_curve(&Curve3D::Line(d)).is_empty());
        // Parallel and overlapping.
        let e = Line3D::create(p(0.0, 0.0, 0.0), p(3.0, 0.0, 0.0)).unwrap();
        assert!(a.intersect_with_curve(&Curve3D::Line(e)).is_empty());
    }

    #[test]
    fn line_conics() {
        let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
        let l = Line3D::create(p(-2.0, 0.0, 0.0), p(2.0, 0.0, 0.0)).unwrap();
        let h = l.intersect_with_curve(&Curve3D::Circle(c));
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-1.0, 0.0, 0.0)) && close(h[1], p(1.0, 0.0, 0.0)));
        // Tangent.
        let t = Line3D::create(p(-2.0, 1.0, 0.0), p(2.0, 1.0, 0.0)).unwrap();
        let h = t.intersect_with_curve(&Curve3D::Circle(c));
        assert_eq!(h.len(), 1);
        assert!(close(h[0], p(0.0, 1.0, 0.0)));
        // Through the plane.
        let v = Line3D::create(p(0.0, 1.0, -1.0), p(0.0, 1.0, 1.0)).unwrap();
        let h = v.intersect_with_curve(&Curve3D::Circle(c));
        assert_eq!(h.as_slice(), &[p(0.0, 1.0, 0.0)]);
        // Arc bounds: an upper half arc only meets the vertical line through (0, -1, z) never.
        let arc =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.0, 3.0).unwrap();
        let w = Line3D::create(p(0.0, -1.0, -1.0), p(0.0, -1.0, 1.0)).unwrap();
        assert!(w.intersect_with_curve(&Curve3D::Arc(arc)).is_empty());
        let e = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap();
        let h = l.intersect_with_curve(&Curve3D::Ellipse(e));
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-2.0, 0.0, 0.0)) && close(h[1], p(2.0, 0.0, 0.0)));
    }

    #[test]
    fn line_surfaces() {
        let l = InfiniteLine3D::create(p(-5.0, 0.0, 0.0), Vector3::X).unwrap();
        let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 2.0).unwrap());
        let h = l.intersect_with_surface(&s);
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-2.0, 0.0, 0.0)) && close(h[1], p(2.0, 0.0, 0.0)));
        let c = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
        let h = l.intersect_with_surface(&c);
        assert!(close(h[0], p(-1.0, 0.0, 0.0)) && close(h[1], p(1.0, 0.0, 0.0)));
        // Along the axis: nothing.
        let ax = InfiniteLine3D::create(p(1.0, 0.0, 0.0), Vector3::Z).unwrap();
        assert!(ax.intersect_with_surface(&c).is_empty());
        let pl = Surface::Plane(Plane::create(p(3.0, 0.0, 0.0), Vector3::X).unwrap());
        assert_eq!(
            l.intersect_with_surface(&pl).as_slice(),
            &[p(3.0, 0.0, 0.0)]
        );
        // Cone widening along +Z from radius 1 at z = 0: the line z = 1 meets it at |x| = 2.
        let k = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
        let l1 = InfiniteLine3D::create(p(-5.0, 0.0, 1.0), Vector3::X).unwrap();
        let h = l1.intersect_with_surface(&k);
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-2.0, 0.0, 1.0)) && close(h[1], p(2.0, 0.0, 1.0)));
        // Below the apex (z = −3) the other nappe does not count.
        let l2 = InfiniteLine3D::create(p(-5.0, 0.0, -3.0), Vector3::X).unwrap();
        assert!(l2.intersect_with_surface(&k).is_empty());
        let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
        let h = l.intersect_with_surface(&t);
        assert_eq!(h.len(), 4);
        for (got, want) in h.iter().zip([-4.0, -2.0, 2.0, 4.0]) {
            assert!(close(*got, p(want, 0.0, 0.0)), "{got:?}");
        }
        // Tangent to the top of the torus: one circle of contact, the line touches at two points.
        let top = InfiniteLine3D::create(p(-5.0, 0.0, 1.0), Vector3::X).unwrap();
        let h = top.intersect_with_surface(&t);
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-3.0, 0.0, 1.0)) && close(h[1], p(3.0, 0.0, 1.0)));
    }
}
