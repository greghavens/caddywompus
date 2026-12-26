//! Intersections of `Line3D` and `InfiniteLine3D` with curves and surfaces.

use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Tolerance, Vector3};

use crate::conic::Conic;
use crate::conventions::INTERSECTION_TOLERANCE;
use crate::curve3d::{Curve3D, InfiniteLine3D, Line3D};
use crate::error::GeomError;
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

/// The line parameter where `line` meets `other`, both bounded by their ranges. Crossing lines
/// meet at their closest points (accepted within the intersection tolerance). Parallel lines
/// meet only when they are collinear and their ranges touch at an end within the tolerance;
/// an overlap of positive length gives nothing.
fn line_line(line: &LineRef, other: &LineRef) -> Option<f64> {
    let (d1, d2) = (line.dir, other.dir);
    if d1.is_parallel_to_with(d2, Tolerance::GLOBAL) {
        let w = other.origin - line.origin;
        let len2 = d1.length_squared();
        let s0 = w.dot(d1) / len2;
        if (w - d1 * s0).length() > INTERSECTION_TOLERANCE {
            return None;
        }
        // The other line's range in this line's parameter.
        let k = d2.dot(d1) / len2;
        let (a, b) = (s0 + k * other.lo, s0 + k * other.hi);
        let (a, b) = if a <= b { (a, b) } else { (b, a) };
        let (lo, hi) = (a.max(line.lo), b.min(line.hi));
        let slack = INTERSECTION_TOLERANCE / d1.length().max(f64::MIN_POSITIVE);
        if lo.is_nan() || hi.is_nan() || lo > hi + slack || (hi - lo) > slack {
            return None;
        }
        return Some(0.5 * (lo + hi));
    }
    // The parameter comes from the cross product of the directions, which keeps its
    // precision for nearly parallel lines (unlike the normal-equation determinant).
    let n = d1.cross(d2);
    let w = other.origin - line.origin;
    let t = w.cross(d2).dot(n) / n.length_squared();
    let s = w.cross(d1).dot(n) / n.length_squared();
    let p = line.point_in_range(t)?;
    let q = other.point_in_range(s)?;
    (p.distance_to(q) <= INTERSECTION_TOLERANCE).then_some(t)
}

/// Appends `p` unless a point within the intersection tolerance is already there.
fn push_merged(out: &mut PointHits, p: Point3) {
    if !out
        .iter()
        .any(|q| q.distance_to(p) <= INTERSECTION_TOLERANCE)
    {
        out.push(p);
    }
}

/// Line × polyline, segment by segment in the polyline's order.
///
/// A hit lies at a joint when it is within the tolerance of its segment's start point and in
/// the first half of the segment (the joint with the previous segment), or within the
/// tolerance of its end point and in the second half (the joint with the next segment). The
/// first and last segments are neighbours only when the polyline closes within the
/// tolerance. Hits are taken in order; each hit at a joint removes every later hit on the
/// segments meeting there that lies within the tolerance of it, and its own point is kept.
fn line_polyline(line: &LineRef, pts: &[Point3]) -> PointHits {
    let tol2 = INTERSECTION_TOLERANCE * INTERSECTION_TOLERANCE;
    let segs = pts.len().saturating_sub(1);
    let mut raw: Vec<(usize, f64, Point3)> = Vec::new();
    for (i, w) in pts.windows(2).enumerate() {
        let seg = LineRef {
            origin: w[0],
            dir: w[1] - w[0],
            lo: 0.0,
            hi: 1.0,
        };
        if seg.dir.length_squared() == 0.0 {
            continue;
        }
        let Some(p) = line_line(line, &seg).and_then(|t| line.point_in_range(t)) else {
            continue;
        };
        let t = (p - w[0]).dot(seg.dir) / seg.dir.length_squared();
        raw.push((i, t, p));
    }
    let mut out = PointHits::new();
    while !raw.is_empty() {
        let (i, t, p) = raw.remove(0);
        let (start, end) = (pts[i], pts[i + 1]);
        let mut lower = i;
        if p.distance_squared_to(start) <= tol2 && 1.0 - t > t {
            lower = if i == 0 { segs - 1 } else { i - 1 };
            if i == 0 && pts[segs].distance_squared_to(start) > tol2 {
                lower = i;
            }
        }
        let mut upper = i;
        if p.distance_squared_to(end) <= tol2 && 1.0 - t < t {
            upper = if i == segs - 1 { 0 } else { i + 1 };
            if i == segs - 1 && pts[0].distance_squared_to(end) > tol2 {
                upper = i;
            }
        }
        if lower != i || upper != i {
            raw.retain(|&(j, _, q)| {
                !((j == lower || j == upper) && q.distance_squared_to(p) <= tol2)
            });
        }
        out.push(p);
    }
    out
}

/// Points where `line` meets the bounded curve `curve`.
///
/// - Another line: the crossing point; collinear lines give the point where their ranges
///   touch at an end, and nothing when they overlap over a positive length.
/// - Circle or circular arc: the hits in curve-parameter order (angle 0 first, counter-
///   clockwise).
/// - Ellipse, elliptical arc or NURBS curve: the hits in line-parameter order, each the
///   midpoint of the line point and its closest curve point; a run where the curve lies on
///   the line gives one point at its start in line order.
/// - Polyline: one point per segment crossing, in the polyline's order; a crossing at a joint
///   reported by both segments that meet there is kept once (see `line_polyline`).
pub(crate) fn line_curve(line: &LineRef, curve: &Curve3D) -> PointHits {
    if let Some(other) = LineRef::of(curve) {
        let mut out = PointHits::new();
        if let Some(p) = line_line(line, &other).and_then(|t| line.point_in_range(t)) {
            out.push(p);
        }
        return out;
    }
    if let Curve3D::Polyline(poly) = curve {
        return line_polyline(line, poly.points());
    }
    let mut cands = Cands::new();
    let circular = matches!(curve, Curve3D::Circle(_) | Curve3D::Arc(_));
    if let Curve3D::Nurbs(c) = curve {
        crate::intersect::nurbs::line_nurbs_curve(line, c, &mut cands);
    } else if let Some(k) = conic_of(curve) {
        conic_candidates(line, &k, &mut cands);
    }
    let params = accept(&mut cands, |t| match line.point_in_range(t) {
        Some(p) => distance_to_curve(curve, p),
        None => f64::INFINITY,
    });
    let mut out = points(line, &params);
    if circular {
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
        return out;
    }
    let mut mid = PointHits::new();
    for &p in out.iter() {
        let q = curve
            .parameter_at_point(p)
            .and_then(|t| curve.point_at(t))
            .unwrap_or(p);
        push_merged(&mut mid, p.midpoint(q));
    }
    mid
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

/// The overlap of `line` with an analytic surface it lies on, as the line-parameter interval
/// of the overlap: a plane or cylinder containing the line holds all of it, a cone holds the
/// part of a generator from the apex on the side of the cone. `None` when the line does not
/// lie on the surface.
fn analytic_overlap(line: &LineRef, surface: &Surface) -> Option<(f64, f64)> {
    let len = line.dir.length();
    let u = line.dir / len;
    let all = (f64::NEG_INFINITY, f64::INFINITY);
    match surface {
        Surface::Plane(p) => {
            let n = p.unit_normal();
            (n.is_perpendicular_to_with(u, Tolerance::GLOBAL)
                && n.dot(line.origin - p.origin()).abs() <= INTERSECTION_TOLERANCE)
                .then_some(all)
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
            let f = &core.frame;
            if !core.is_cone() {
                let d = f.vector_to_local(u);
                if !Vector3::Z.is_parallel_to_with(d, Tolerance::GLOBAL) {
                    return None;
                }
                return (surface.distance_to(line.origin) <= INTERSECTION_TOLERANCE).then_some(all);
            }
            if !core.ka.is_finite() {
                return None;
            }
            let apex = f.world_point(Vector3::new(0.0, 0.0, core.apex_v()));
            let w = apex - line.origin;
            if (w - u * w.dot(u)).length() > INTERSECTION_TOLERANCE {
                return None;
            }
            // Through the apex: on the cone when a point one unit along lies on it.
            let t_apex = w.dot(u) / len;
            let ahead = apex + u;
            let behind = apex - u;
            let tol = INTERSECTION_TOLERANCE;
            if surface.distance_to(ahead) <= tol {
                Some((t_apex, f64::INFINITY))
            } else if surface.distance_to(behind) <= tol {
                Some((f64::NEG_INFINITY, t_apex))
            } else {
                None
            }
        }
        _ => None,
    }
}

/// Hits of `line` on a ruled surface whose major radius is zero.
///
/// A cylinder (sine of the half-angle below the normal tolerance) is never met: its
/// on-surface test divides by the zero major radius. A cone (whichever its minor radius) is
/// met by a line through its apex (the origin), at the apex: the line passes within the point
/// tolerance of it, or the sine times its distance from the line is below the normal
/// tolerance. A generator gives the same single point. Any other line fails: the
/// intersection runs on the cone's zero-size cross-section and reports an error.
fn degenerate_cone_apex_hit(line: &LineRef, surface: &Surface) -> Result<PointHits, GeomError> {
    let core = match surface {
        Surface::Cone(c) => c.core(),
        Surface::EllipticalCone(c) => c.core(),
        _ => return Ok(PointHits::new()),
    };
    let resnor = cw_math::tolerance::kernel::resnor();
    if core.sin_h.is_nan() || core.sin_h.abs() < resnor {
        return Ok(PointHits::new());
    }
    let apex = core.frame.origin;
    let len2 = line.dir.dot(line.dir);
    let t = (apex - line.origin).dot(line.dir) / len2;
    let dist = (line.origin + line.dir * t).distance_to(apex);
    let through_apex = dist <= INTERSECTION_TOLERANCE || core.sin_h.abs() * dist < resnor;
    if !through_apex {
        return Err(GeomError::InternalValidation(
            "line intersection with a zero-radius cone failed",
        ));
    }
    let mut out = PointHits::new();
    if line.point_in_range(t).is_some() {
        out.push(apex);
    }
    Ok(out)
}

/// [`line_surface`] with its failure: a line that misses the apex of a cone whose major
/// radius is zero.
pub(crate) fn line_surface_checked(
    line: &LineRef,
    surface: &Surface,
) -> Result<PointHits, GeomError> {
    if surface.is_degenerate_ruled() {
        return degenerate_cone_apex_hit(line, surface);
    }
    Ok(line_surface(line, surface))
}

/// Points where `line` meets the (untrimmed) surface, in ascending line parameter.
///
/// Each surface is solved in its own frame along the unit direction of the line, measured
/// from the point of the line closest to the surface's centre (or axis, or apex), so that a
/// far-away line origin does not cost the precision of the polynomial coefficients.
///
/// A line lying on the surface gives one point, at the low end of the overlap in line order.
/// An overlap unbounded at both ends starts 10000 cm behind the line's origin; one unbounded
/// only below starts 20000 cm before its high end.
pub(crate) fn line_surface(line: &LineRef, surface: &Surface) -> PointHits {
    if surface.is_degenerate_ruled() {
        return degenerate_cone_apex_hit(line, surface).unwrap_or_default();
    }
    if let Some((a, b)) = analytic_overlap(line, surface) {
        let (lo, hi) = (a.max(line.lo), b.min(line.hi));
        let mut out = PointHits::new();
        if lo <= hi {
            // An unbounded end of the overlap is replaced by a point on the line, measured by
            // arc length along the unit direction from the line's origin: with both ends
            // unbounded the run starts at −10000; with only the low end unbounded it starts
            // 20000 before the high end.
            let speed = line.dir.length();
            let unit = line.dir / speed;
            let at = |s: f64| line.origin + unit * s;
            let p = match (lo.is_finite(), hi.is_finite()) {
                (true, _) => line.origin + line.dir * lo,
                (false, false) => at(-10000.0),
                (false, true) => at(hi * speed - 20000.0),
            };
            out.push(p);
        }
        return out;
    }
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
                // A non-finite slope (a NaN half-angle) evaluates to NaN: no candidates.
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
    /// Points where this segment meets `curve` (bounded on both sides); the order and the
    /// overlap rules depend on the curve (see `line_curve`). A tangency gives one point.
    #[must_use]
    pub fn intersect_with_curve(&self, curve: &Curve3D) -> PointHits {
        line_curve(&LineRef::segment(self), curve)
    }

    /// Points where this segment meets `surface`, in ascending order along the segment.
    ///
    /// # Errors
    /// [`GeomError::InternalValidation`] for a cone whose major radius is zero, when the line
    /// misses its apex.
    pub fn intersect_with_surface(&self, surface: &Surface) -> Result<PointHits, GeomError> {
        line_surface_checked(&LineRef::segment(self), surface)
    }
}

impl InfiniteLine3D {
    /// Points where this line meets `curve` (bounded where the curve is). Rules as
    /// [`Line3D::intersect_with_curve`].
    #[must_use]
    pub fn intersect_with_curve(&self, curve: &Curve3D) -> PointHits {
        line_curve(&LineRef::infinite(self), curve)
    }

    /// Points where this line meets `surface`, in ascending parameter order.
    ///
    /// # Errors
    /// [`GeomError::InternalValidation`] for a cone whose major radius is zero, when the line
    /// misses its apex.
    pub fn intersect_with_surface(&self, surface: &Surface) -> Result<PointHits, GeomError> {
        line_surface_checked(&LineRef::infinite(self), surface)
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
        // Parallel and overlapping: nothing; collinear and touching at an end: that point.
        let e = Line3D::create(p(0.0, 0.0, 0.0), p(3.0, 0.0, 0.0)).unwrap();
        assert!(a.intersect_with_curve(&Curve3D::Line(e)).is_empty());
        let f = Line3D::create(p(1.0, 0.0, 0.0), p(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            a.intersect_with_curve(&Curve3D::Line(f)).as_slice(),
            &[p(1.0, 0.0, 0.0)]
        );
        let g = Line3D::create(p(1.0 + 1e-9, 0.0, 0.0), p(2.0, 0.0, 0.0)).unwrap();
        assert!(a.intersect_with_curve(&Curve3D::Line(g)).is_empty());
        // A polyline: one point per segment crossing, in the polyline's order.
        let poly = crate::curve3d::Polyline3D::create(vec![
            p(0.2, -1.0, 0.0),
            p(0.2, 1.0, 0.0),
            p(0.4, -1.0, 0.0),
        ])
        .unwrap();
        let h = a.intersect_with_curve(&Curve3D::Polyline(poly.clone()));
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(0.2, 0.0, 0.0)) && close(h[1], p(0.3, 0.0, 0.0)));
        let back = Line3D::create(p(1.0, 0.0, 0.0), p(-1.0, 0.0, 0.0)).unwrap();
        let h = back.intersect_with_curve(&Curve3D::Polyline(poly));
        assert!(close(h[0], p(0.2, 0.0, 0.0)) && close(h[1], p(0.3, 0.0, 0.0)));
        // Through a joint: one point, from the earlier segment.
        let vee = crate::curve3d::Polyline3D::create(vec![
            p(0.5, 1.0, 0.0),
            p(0.5, 0.0, 0.0),
            p(0.7, 1.0, 0.0),
        ])
        .unwrap();
        let h = a.intersect_with_curve(&Curve3D::Polyline(vee));
        assert_eq!(h.as_slice(), &[p(0.5, 0.0, 0.0)]);
        // A closed square crossed through two corners: the joint at the closing vertex joins
        // the last segment to the first, so each corner is reported once.
        let square = crate::curve3d::Polyline3D::create(vec![
            p(0.0, 0.0, 0.0),
            p(1.0, 0.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(0.0, 1.0, 0.0),
            p(0.0, 0.0, 0.0),
        ])
        .unwrap();
        let diag = Line3D::create(p(-1.0, -1.0, 0.0), p(2.0, 2.0, 0.0)).unwrap();
        let h = diag.intersect_with_curve(&Curve3D::Polyline(square));
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(0.0, 0.0, 0.0)) && close(h[1], p(1.0, 1.0, 0.0)));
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
        // Ellipses keep line order.
        assert!(close(h[0], p(-2.0, 0.0, 0.0)) && close(h[1], p(2.0, 0.0, 0.0)));
        let r = Line3D::create(p(2.0, 0.0, 0.0), p(-2.0, 0.0, 0.0)).unwrap();
        let h = r.intersect_with_curve(&Curve3D::Ellipse(e));
        assert!(close(h[0], p(2.0, 0.0, 0.0)) && close(h[1], p(-2.0, 0.0, 0.0)));
    }

    #[test]
    fn line_surfaces() {
        let l = InfiniteLine3D::create(p(-5.0, 0.0, 0.0), Vector3::X).unwrap();
        let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 2.0).unwrap());
        let h = l.intersect_with_surface(&s).unwrap();
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-2.0, 0.0, 0.0)) && close(h[1], p(2.0, 0.0, 0.0)));
        let c = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
        let h = l.intersect_with_surface(&c).unwrap();
        assert!(close(h[0], p(-1.0, 0.0, 0.0)) && close(h[1], p(1.0, 0.0, 0.0)));
        // Along a generator, unbounded both ways: 10000 behind the line's origin.
        let ax = InfiniteLine3D::create(p(1.0, 0.0, 3.0), Vector3::Z).unwrap();
        assert_eq!(
            ax.intersect_with_surface(&c).unwrap().as_slice(),
            &[p(1.0, 0.0, 3.0 - 10000.0)]
        );
        // In a plane: the low end in line order.
        let xy = Surface::Plane(Plane::create(Point3::ORIGIN, Vector3::Z).unwrap());
        let seg = Line3D::create(p(0.0, 0.0, 0.0), p(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            seg.intersect_with_surface(&xy).unwrap().as_slice(),
            &[p(0.0, 0.0, 0.0)]
        );
        let rev = Line3D::create(p(2.0, 0.0, 0.0), p(0.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            rev.intersect_with_surface(&xy).unwrap().as_slice(),
            &[p(2.0, 0.0, 0.0)]
        );
        let pl = Surface::Plane(Plane::create(p(3.0, 0.0, 0.0), Vector3::X).unwrap());
        assert_eq!(
            l.intersect_with_surface(&pl).unwrap().as_slice(),
            &[p(3.0, 0.0, 0.0)]
        );
        // Cone widening along +Z from radius 1 at z = 0: the line z = 1 meets it at |x| = 2.
        let k = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
        let l1 = InfiniteLine3D::create(p(-5.0, 0.0, 1.0), Vector3::X).unwrap();
        let h = l1.intersect_with_surface(&k).unwrap();
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-2.0, 0.0, 1.0)) && close(h[1], p(2.0, 0.0, 1.0)));
        // Below the apex (z = −3) the other nappe does not count.
        let l2 = InfiniteLine3D::create(p(-5.0, 0.0, -3.0), Vector3::X).unwrap();
        assert!(l2.intersect_with_surface(&k).unwrap().is_empty());
        let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
        let h = l.intersect_with_surface(&t).unwrap();
        assert_eq!(h.len(), 4);
        for (got, want) in h.iter().zip([-4.0, -2.0, 2.0, 4.0]) {
            assert!(close(*got, p(want, 0.0, 0.0)), "{got:?}");
        }
        // Tangent to the top of the torus: one circle of contact, the line touches at two points.
        let top = InfiniteLine3D::create(p(-5.0, 0.0, 1.0), Vector3::X).unwrap();
        let h = top.intersect_with_surface(&t).unwrap();
        assert_eq!(h.len(), 2);
        assert!(close(h[0], p(-3.0, 0.0, 1.0)) && close(h[1], p(3.0, 0.0, 1.0)));
    }
}
