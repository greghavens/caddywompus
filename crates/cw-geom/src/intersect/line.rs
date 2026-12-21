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

/// Points where `line` meets the bounded curve `curve`. Fusion's `intersectWithCurve` reports
/// hits in curve-parameter order (decompiled verdict: angle 0 first, counter-clockwise on a
/// circle), so the accepted line parameters are re-ordered by the curve parameter of the hit;
/// hits without a resolvable curve parameter keep their line order.
pub(crate) fn line_curve(line: &LineRef, curve: &Curve3D) -> PointHits {
    let mut cands = Cands::new();
    if let Some(other) = LineRef::of(curve) {
        // Closest points of two non-parallel lines; parallel (or overlapping) lines give
        // nothing. The parameter comes from the cross product of the directions, which keeps
        // its precision for nearly parallel lines (unlike the normal-equation determinant).
        let (d1, d2) = (line.dir, other.dir);
        if d1.is_parallel_to_with(d2, Tolerance::GLOBAL) {
            return PointHits::new();
        }
        let n = d1.cross(d2);
        let w = other.origin - line.origin;
        cands.push(Cand {
            t: w.cross(d2).dot(n) / n.length_squared(),
            critical: false,
        });
    } else if let Curve3D::Nurbs(c) = curve {
        crate::intersect::nurbs::line_nurbs_curve(line, c, &mut cands);
    } else if let Some(k) = conic_of(curve) {
        conic_candidates(line, &k, &mut cands);
    }
    let params = accept(&mut cands, |t| match line.point_in_range(t) {
        Some(p) => distance_to_curve(curve, p),
        None => f64::INFINITY,
    });
    let mut out = points(line, &params);
    out.as_mut_slice().sort_by(|a, b| {
        let (pa, pb) = (
            curve.parameter_at_point(*a).ok(),
            curve.parameter_at_point(*b).ok(),
        );
        match (pa, pb) {
            (Some(x), Some(y)) => x.partial_cmp(&y).unwrap_or(std::cmp::Ordering::Equal),
            _ => std::cmp::Ordering::Equal,
        }
    });
    out
}

/// Candidate line parameters where the line meets the conic's full curve.
fn conic_candidates(line: &LineRef, k: &Conic<Point3>, cands: &mut Cands) {
    let (ra, rb) = (k.a.length(), k.b.length());
    let x = k.a / ra;
    let y = k.b / rb;
    let n = x.cross(y).normalized();
    // Work from the point of the line closest to the centre, so that a far-away line origin
    // does not cost the precision of the quadratic below.
    let s0 = (k.center - line.origin).dot(line.dir) / line.dir.length_squared();
    let origin = line.origin + line.dir * s0;
    let h = n.dot(origin - k.center);
    let dn = n.dot(line.dir);
    let parallel = n.is_perpendicular_to_with(line.dir, Tolerance::GLOBAL);
    if !parallel {
        cands.push(Cand {
            t: s0 - h / dn,
            critical: false,
        });
    }
    if parallel && h.abs() > INTERSECTION_TOLERANCE {
        return;
    }
    // The line's projection onto the conic's plane: (px + t dx)²/a² + (py + t dy)²/b² = 1.
    // Its roots are hits only where the line itself is within tolerance of the plane, which
    // covers coplanar lines and lines so nearly in the plane that they cross the conic twice
    // within tolerance (the plane crossing alone would miss those).
    let w = origin - k.center;
    let (px, py) = (w.dot(x), w.dot(y));
    let (dx, dy) = (line.dir.dot(x), line.dir.dot(y));
    let (ia, ib) = (1.0 / (ra * ra), 1.0 / (rb * rb));
    let mut planar = Cands::new();
    quadratic_candidates(
        px * px * ia + py * py * ib - 1.0,
        2.0 * (px * dx * ia + py * dy * ib),
        dx * dx * ia + dy * dy * ib,
        &mut planar,
    );
    for c in planar.iter() {
        if (h + dn * c.t).abs() <= INTERSECTION_TOLERANCE {
            cands.push(Cand {
                t: s0 + c.t,
                critical: c.critical,
            });
        }
    }
}

/// Points where `line` meets the (untrimmed) surface, in ascending line parameter.
///
/// Each surface is solved in its own frame along the unit direction of the line, measured
/// from the point of the line closest to the surface's centre (or axis, or apex), so that a
/// far-away line origin does not cost the precision of the polynomial coefficients.
pub(crate) fn line_surface(line: &LineRef, surface: &Surface) -> PointHits {
    let len = line.dir.length();
    let u = line.dir / len;
    let mut cands = Cands::new();
    // Unit-speed distance from `line.origin` to the point the candidates are measured from.
    let mut s0 = 0.0;
    match surface {
        Surface::Plane(p) => {
            let n = p.unit_normal();
            if n.is_perpendicular_to_with(u, Tolerance::GLOBAL) {
                return PointHits::new();
            }
            cands.push(Cand {
                t: n.dot(p.origin() - line.origin) / n.dot(u),
                critical: false,
            });
        }
        Surface::Sphere(s) => {
            s0 = (s.origin() - line.origin).dot(u);
            let l = (line.origin + u * s0) - s.origin();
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
            let l0 = core.frame.local_point(line.origin);
            let d = core.frame.vector_to_local(u);
            let (a, b) = (core.a, core.b);
            if !core.is_cone() {
                // Closest approach to the axis.
                let dxy = d.x * d.x + d.y * d.y;
                if dxy > 0.0 {
                    s0 = -(l0.x * d.x + l0.y * d.y) / dxy;
                }
                let l = l0 + d * s0;
                ruled_cylinder_candidates(l, d, a, b, &mut cands);
            } else if core.ka.is_finite() && core.kb.is_finite() {
                // A non-finite slope (an accepted NaN half-angle) makes the cone unevaluable:
                // no candidates. Current choice (UNCERTAIN item 6).
                // Closest approach to the apex; x² + q²·y² = (a + ka·z)², q = a/b (1 for a
                // circular cone).
                s0 = -(l0 - Vector3::new(0.0, 0.0, core.apex_v())).dot(d);
                let l = l0 + d * s0;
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
            let l0 = f.local_point(line.origin);
            let d = f.vector_to_local(u);
            s0 = -l0.dot(d);
            let l = l0 + d * s0;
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
        Surface::Nurbs(_) => return crate::intersect::nurbs::line_nurbs_surface(line, surface),
    }
    // Candidates are unit-speed distances from the shifted origin; convert to line parameters.
    for c in cands.as_mut_slice() {
        c.t = (c.t + s0) / len;
    }
    let params = accept(&mut cands, |t| match line.point_in_range(t) {
        Some(p) => surface.distance_to(p),
        None => f64::INFINITY,
    });
    points(line, &params)
}

/// Candidates (unit-speed distances from local point `l` along local unit direction `d`) where
/// a line meets the elliptical cylinder `x²/a² + y²/b² = 1`, including the degenerate
/// cylinders a zero radius gives: the axis itself (both radii zero) and a flat strip (one
/// radius zero).
fn ruled_cylinder_candidates(l: Vector3, d: Vector3, a: f64, b: f64, cands: &mut Cands) {
    if a > 0.0 && b > 0.0 {
        let (ia, ib) = (1.0 / (a * a), 1.0 / (b * b));
        quadratic_candidates(
            l.x * l.x * ia + l.y * l.y * ib - 1.0,
            2.0 * (l.x * d.x * ia + l.y * d.y * ib),
            d.x * d.x * ia + d.y * d.y * ib,
            cands,
        );
    } else if a == 0.0 && b == 0.0 {
        // The axis: `l` is already the closest approach to it.
        if d.x * d.x + d.y * d.y > 0.0 {
            cands.push(Cand {
                t: 0.0,
                critical: false,
            });
        }
    } else {
        // A strip in the plane `y = 0` (b = 0) or `x = 0` (a = 0).
        let (lc, dc) = if b == 0.0 { (l.y, d.y) } else { (l.x, d.x) };
        if dc.abs() > Tolerance::GLOBAL.equal_vector {
            cands.push(Cand {
                t: -lc / dc,
                critical: false,
            });
        }
    }
}

impl Line3D {
    /// Points where this segment meets `curve` (bounded on both sides), in curve-parameter
    /// order (Fusion's `intersectWithCurve` reports hits by the curve parameter, not the
    /// line parameter). Parallel lines and overlapping geometry give no points (see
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
    /// Points where this line meets `curve` (bounded where the curve is), in curve-parameter
    /// order (Fusion's `intersectWithCurve` reports hits by the curve parameter, not the
    /// line parameter). Rules as [`Line3D::intersect_with_curve`].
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
        // Curve-parameter order: angle 0 (1,0,0) first, then angle π (−1,0,0).
        assert!(close(h[0], p(1.0, 0.0, 0.0)) && close(h[1], p(-1.0, 0.0, 0.0)));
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
        // Curve-parameter order: eccentric angle 0 (2,0,0) first, then π (−2,0,0).
        assert!(close(h[0], p(2.0, 0.0, 0.0)) && close(h[1], p(-2.0, 0.0, 0.0)));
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
