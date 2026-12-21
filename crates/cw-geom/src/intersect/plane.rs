//! Intersections of a `Plane` with curves and surfaces.

use std::f64::consts::{PI, TAU};

use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Tolerance, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::conventions::{
    CONE_SECTION_CAP_EXTENT, CONE_SECTION_DIRECTION_FOLLOWS_N_CROSS_AXIS,
    CONE_SECTION_KNOT_RANGE, INTERSECTION_TOLERANCE, IS_CIRCULAR_TOLERANCE,
};
use crate::curve3d::{Circle3D, Curve3D, Ellipse3D, InfiniteLine3D, Line3D};
use crate::error::GeomError;
use crate::intersect::hits::{PointHits, SurfaceHits, SurfaceIntersection};
use crate::intersect::line::{LineRef, conic_of, line_surface};
use crate::intersect::solve::{Cand, Cands, accept};
use crate::surface::ruled::RuledCore;
use crate::surface::{Plane, Sphere, Surface, Torus};

const TOL: f64 = INTERSECTION_TOLERANCE;

/// Relative tolerance for the angular case distinctions of a plane and a cone (tangent
/// generator, closed section).
const CONE_RELATIVE_TOLERANCE: f64 = 1e-12;

/// Points where the plane meets the bounded curve, in ascending curve parameter.
pub(crate) fn plane_curve(plane: &Plane, curve: &Curve3D) -> PointHits {
    if let Some(line) = LineRef::of(curve) {
        return line_surface(&line, &Surface::Plane(*plane));
    }
    let Some(k) = conic_of(curve) else {
        return PointHits::new();
    };
    let n = plane.unit_normal();
    if n.is_zero_length() {
        return PointHits::new();
    }
    let o = plane.origin();
    let a = n.dot(k.a);
    let b = n.dot(k.b);
    let d = n.dot(k.center - o);
    let r = a.hypot(b);
    let scale = k.a.length().max(k.b.length());
    if r <= Tolerance::GLOBAL.equal_vector * scale {
        // The curve's plane is parallel to this plane: no points (or an overlap).
        return PointHits::new();
    }
    let range = curve.parameter_range();
    let full = curve.is_periodic();
    let slack = TOL / scale;
    let map = |t: f64| -> Option<f64> {
        if full {
            return Some(crate::conventions::normalize_angle(t));
        }
        let m = range.start + (t - range.start).rem_euclid(TAU);
        if m <= range.end + slack {
            Some(m.min(range.end))
        } else if m - TAU >= range.start - slack {
            Some(range.start)
        } else {
            None
        }
    };
    let phi = b.atan2(a);
    let mut cands = Cands::new();
    let mut push = |t: f64, critical: bool| {
        if let Some(m) = map(t) {
            cands.push(Cand { t: m, critical });
        }
    };
    push(phi, true);
    push(phi + PI, true);
    let c = -d / r;
    if c.abs() <= 1.0 {
        let w = c.acos();
        push(phi + w, false);
        push(phi - w, false);
    }
    let params = accept(&mut cands, |t| (n.dot(k.point(t) - o)).abs());
    let mut out = PointHits::new();
    for &t in params.iter() {
        let p = k.point(t);
        if !out.iter().any(|q| q.distance_to(p) <= TOL) {
            out.push(p);
        }
    }
    out
}

/// The circle, ellipse or point with centre `center` and conjugate semi-diameters `p`, `q`,
/// lying in the plane with unit normal `n` (the curve's normal).
fn conic_from_conjugate(
    center: Point3,
    p: Vector3,
    q: Vector3,
    n: Vector3,
) -> Option<SurfaceIntersection> {
    let t0 = 0.5 * (2.0 * p.dot(q)).atan2(p.dot(p) - q.dot(q));
    let (s, c) = t0.sin_cos();
    let u = p * c + q * s;
    let v = q * c - p * s;
    let (lu, lv) = (u.length(), v.length());
    let (major, a, b) = if lu >= lv { (u, lu, lv) } else { (v, lv, lu) };
    if a <= TOL {
        return Some(SurfaceIntersection::Point(center));
    }
    if b <= TOL {
        // A flat section (of an elliptical cylinder with a zero radius): a segment.
        return Line3D::create(center - major, center + major)
            .ok()
            .map(|l| SurfaceIntersection::Curve(Curve3D::Line(l)));
    }
    if (a - b).abs() <= IS_CIRCULAR_TOLERANCE {
        return Circle3D::create_by_center(center, n, 0.5 * (a + b))
            .ok()
            .map(|c| SurfaceIntersection::Curve(Curve3D::Circle(c)));
    }
    let m = (major - n * n.dot(major)).normalized();
    Ellipse3D::create(center, n, m, a, b)
        .ok()
        .map(|e| SurfaceIntersection::Curve(Curve3D::Ellipse(e)))
}

fn push_line(out: &mut SurfaceHits, origin: Point3, dir: Vector3) {
    if let Ok(l) = InfiniteLine3D::create(origin, dir) {
        out.push(SurfaceIntersection::Curve(Curve3D::InfiniteLine(l)));
    }
}

fn push_circle(out: &mut SurfaceHits, center: Point3, n: Vector3, radius: f64) {
    if radius <= TOL {
        out.push(SurfaceIntersection::Point(center));
    } else if let Ok(c) = Circle3D::create_by_center(center, n, radius) {
        out.push(SurfaceIntersection::Curve(Curve3D::Circle(c)));
    }
}

fn plane_sphere(plane: &Plane, n: Vector3, s: &Sphere) -> SurfaceHits {
    let mut out = SurfaceHits::new();
    let c = s.origin();
    let r = s.radius();
    let dd = n.dot(c - plane.origin());
    let foot = c - n * dd;
    if dd.abs() > r + TOL {
        return out;
    }
    if (dd.abs() - r).abs() <= TOL {
        out.push(SurfaceIntersection::Point(foot));
    } else {
        push_circle(&mut out, foot, n, (r * r - dd * dd).sqrt());
    }
    out
}

fn plane_cylinder(plane: &Plane, n: Vector3, surface: &Surface, core: &RuledCore) -> SurfaceHits {
    let mut out = SurfaceHits::new();
    let f = &core.frame;
    let nz = n.dot(f.z);
    let o = plane.origin();
    if n.is_perpendicular_to_with(f.z, Tolerance::GLOBAL) {
        // Plane parallel to the axis: lines along the axis through the points where the trace
        // of the plane in the cross-section through the origin meets the cross-section.
        let nl = Vector3::new(n.dot(f.x), n.dot(f.y), 0.0);
        let h = n.dot(f.origin - o);
        let nn = nl.length_squared();
        let p0 = nl * (-h / nn);
        let dir = Vector3::new(-nl.y, nl.x, 0.0);
        let line = LineRef {
            origin: f.world_point(p0),
            dir: f.vector_to_world(dir),
            lo: f64::NEG_INFINITY,
            hi: f64::INFINITY,
        };
        if core.a == 0.0 && core.b == 0.0 {
            if h.abs() <= TOL {
                push_line(&mut out, f.origin, f.z);
            }
            return out;
        }
        for &p in line_surface(&line, surface).iter() {
            push_line(&mut out, p, f.z);
        }
        return out;
    }
    let h0 = n.dot(o - f.origin) / nz;
    let center = f.origin + f.z * h0;
    let p = f.x * core.a - f.z * (core.a * n.dot(f.x) / nz);
    let q = f.y * core.b - f.z * (core.b * n.dot(f.y) / nz);
    if let Some(item) = conic_from_conjugate(center, p, q, n) {
        out.push(item);
    }
    out
}

fn plane_cone(plane: &Plane, n: Vector3, core: &RuledCore) -> Result<SurfaceHits, GeomError> {
    let mut out = SurfaceHits::new();
    let f = &core.frame;
    // Map the cone onto a circular cone of radius `a` by scaling local y by a/b.
    let ratio = if core.is_circular() {
        1.0
    } else {
        core.a / core.b
    };
    let unmap = |v: Vector3| Vector3::new(v.x, v.y / ratio, v.z);
    let nl = f.vector_to_local(n);
    let ql = f.local_point(plane.origin());
    let nm = Vector3::new(nl.x, nl.y / ratio, nl.z).normalized();
    let qm = Vector3::new(ql.x, ql.y * ratio, ql.z);
    let k = core.ka;
    let (sigma, tau) = (k.signum(), k.abs());
    let apex = Vector3::new(0.0, 0.0, -core.a / k);
    let apex_world = f.world_point(apex);
    let gen_at = |u: f64| -> Vector3 {
        let (s, c) = u.sin_cos();
        Vector3::new(tau * c, tau * s, sigma)
    };
    let d = nm.dot(qm - apex);
    let alpha = tau * nm.x;
    let beta = tau * nm.y;
    let gamma = sigma * nm.z;
    let r = alpha.hypot(beta);
    let phi = beta.atan2(alpha);
    let rel = CONE_RELATIVE_TOLERANCE * r.max(gamma.abs());
    if d.abs() <= TOL {
        // Through the apex: the generators in the plane.
        if r <= rel || gamma.abs() > r + rel {
            out.push(SurfaceIntersection::Point(apex_world));
        } else if (gamma.abs() - r).abs() <= rel {
            let u = if gamma > 0.0 { phi + PI } else { phi };
            push_line(&mut out, apex_world, f.vector_to_world(unmap(gen_at(u))));
        } else {
            let w = (-gamma / r).acos();
            for u in [phi + w, phi - w] {
                push_line(&mut out, apex_world, f.vector_to_world(unmap(gen_at(u))));
            }
        }
        return Ok(out);
    }
    if gamma.abs() <= r + rel {
        // Parabola or hyperbola: one branch of the section, an exact rational quadratic. The
        // cone is unbounded from its apex, so the branch is capped by a plane perpendicular
        // to the axis, `CONE_SECTION_CAP_EXTENT` beyond the branch vertex on the side the
        // branch opens towards.
        if gamma.abs() >= r && d * gamma < 0.0 {
            // A parabola on the missing nappe.
            return Ok(out);
        }
        let u_v = if d > 0.0 { phi } else { phi + PI };
        let mu_at = |u: f64| d / (r * (u - phi).cos() + gamma);
        let shoulder = apex + gen_at(u_v) * mu_at(u_v);
        let mu_cut = mu_at(u_v) + CONE_SECTION_CAP_EXTENT;
        let psi = ((d / mu_cut - gamma) / r).clamp(-1.0, 1.0).acos();
        let point_at = |u: f64| apex + gen_at(u) * mu_at(u);
        // The start point follows the direction convention: the chord from start to end has
        // a non-negative dot with `nm × axis` (see `CONE_SECTION_DIRECTION_FOLLOWS_N_CROSS_AXIS`;
        // the sign survives the map to world space, which has a positive determinant).
        // The cap cuts the branch at mu = mu_cut, i.e. at cos(u − phi) = (d/mu_cut − gamma)/r:
        // the two ends sit at phi ± psi, and the branch (and its vertex at u_v) lies between
        // them by symmetry.
        let (u0, u1) = {
            let (a, b) = (point_at(phi - psi), point_at(phi + psi));
            let follows = (b - a).dot(nm.cross(Vector3::Z)) >= 0.0;
            if follows == CONE_SECTION_DIRECTION_FOLLOWS_N_CROSS_AXIS {
                (phi - psi, phi + psi)
            } else {
                (phi + psi, phi - psi)
            }
        };
        let (p0, p2) = (point_at(u0), point_at(u1));
        // The end tangents meet at the middle control point: T(u) = mu'(u)·g(u) + mu(u)·g'(u)
        // with mu'(u) = mu(u)^2·r·sin(u − phi)/d.
        let tangent_at = |u: f64| {
            let mu = mu_at(u);
            let (s, c) = u.sin_cos();
            mu * mu * r * (u - phi).sin() / d * gen_at(u) + mu * tau * Vector3::new(-s, c, 0.0)
        };
        let (t0, t1) = (tangent_at(u0), tangent_at(u1));
        let mid = (p0 + p2) * 0.5;
        let den = t0.cross(t1).dot(nm);
        let p1 = if den.abs() > CONE_RELATIVE_TOLERANCE * t0.length() * t1.length() {
            p0 + t0 * ((p2 - p0).cross(t1).dot(nm) / den)
        } else {
            // Numerically parallel end tangents (degenerate only): the parabolic placement,
            // which gives the weight one.
            shoulder * 2.0 - mid
        };
        // The shoulder point (the section vertex, by symmetry) pins the middle weight:
        // w = |S − M| / |P1 − S|.
        let w = (shoulder - mid).length() / (p1 - shoulder).length();
        let (k0, k1) = CONE_SECTION_KNOT_RANGE;
        let to_world = |p: Vector3| f.world_point(unmap(p));
        let curve = NurbsCurve3::create_rational(
            &[to_world(p0), to_world(p1), to_world(p2)],
            2,
            &[k0, k0, k0, k1, k1, k1],
            &[1.0, w, 1.0],
            false,
        )?;
        out.push(SurfaceIntersection::Curve(Curve3D::Nurbs(curve)));
        return Ok(out);
    }
    if (gamma > 0.0) != (d > 0.0) {
        // The closed section lies on the missing nappe.
        return Ok(out);
    }
    let (center_m, pm, qm2) = if r <= rel {
        let zc = nm.dot(qm) / nm.z;
        let rho = core.a + k * zc;
        (
            Vector3::new(0.0, 0.0, zc),
            Vector3::new(rho, 0.0, 0.0),
            Vector3::new(0.0, rho, 0.0),
        )
    } else {
        let g1 = gen_at(phi);
        let g2 = gen_at(phi + PI);
        let mu1 = d / (r + gamma);
        let mu2 = d / (gamma - r);
        let v1 = apex + g1 * mu1;
        let v2 = apex + g2 * mu2;
        let center = (v1 + v2) * 0.5;
        let major = (v1 - v2) * 0.5;
        let minor_dir = nm.cross(major).normalized();
        let b = (mu1 * tau * mu2 * tau).max(0.0).sqrt();
        (center, major, minor_dir * b)
    };
    let center = f.world_point(unmap(center_m));
    let p = f.vector_to_world(unmap(pm));
    let q = f.vector_to_world(unmap(qm2));
    if let Some(item) = conic_from_conjugate(center, p, q, n) {
        out.push(item);
    }
    Ok(out)
}

fn plane_torus(plane: &Plane, n: Vector3, t: &Torus) -> Result<SurfaceHits, GeomError> {
    let mut out = SurfaceHits::new();
    let f = t.frame();
    let (big, r) = (t.major_radius(), t.minor_radius());
    let o = plane.origin();
    if n.is_parallel_to_with(f.z, Tolerance::GLOBAL) {
        let hz = f.z.dot(o - f.origin);
        let center = f.origin + f.z * hz;
        if hz.abs() > r + TOL {
            return Ok(out);
        }
        if (hz.abs() - r).abs() <= TOL {
            push_circle(&mut out, center, n, big);
            return Ok(out);
        }
        let w = (r * r - hz * hz).sqrt();
        push_circle(&mut out, center, n, big + w);
        push_circle(&mut out, center, n, (big - w).abs());
        return Ok(out);
    }
    if n.is_perpendicular_to_with(f.z, Tolerance::GLOBAL) && n.dot(f.origin - o).abs() <= TOL {
        let w = n.cross(f.z).normalized();
        push_circle(&mut out, f.origin + w * big, n, r);
        push_circle(&mut out, f.origin - w * big, n, r);
        return Ok(out);
    }
    // The torus reaches `R·|n⊥| + r` from its centre along the plane normal (n⊥ the part of
    // the normal perpendicular to the axis), at `centre ± (R·m + r·n)` with `m` the unit n⊥.
    // A plane beyond that misses it, and a plane at that distance touches it at one point;
    // only the remaining oblique sections need curves this crate cannot represent.
    let nz = n.dot(f.z);
    let n_perp = n - f.z * nz;
    let reach = big * n_perp.length() + r;
    let s = n.dot(o - f.origin);
    if s.abs() > reach + TOL {
        return Ok(out);
    }
    if (s.abs() - reach).abs() <= TOL {
        let m = n_perp.normalized();
        let side = if s >= 0.0 { 1.0 } else { -1.0 };
        out.push(SurfaceIntersection::Point(
            f.origin + (m * big + n * r) * side,
        ));
        return Ok(out);
    }
    Err(GeomError::RequiresNurbs)
}

impl Plane {
    /// Points where the plane meets `curve` (bounded where the curve is), in ascending curve
    /// parameter order. A curve lying in a parallel plane gives no points (also when it lies in
    /// this plane, see
    /// [`OVERLAP_REPORTS_NOTHING`](crate::conventions::OVERLAP_REPORTS_NOTHING)); a tangency
    /// gives one point.
    #[must_use]
    pub fn intersect_with_curve(&self, curve: &Curve3D) -> PointHits {
        plane_curve(self, curve)
    }

    /// The intersection of the plane with `surface`, as points and curves.
    ///
    /// - Another plane: one [`InfiniteLine3D`] (from
    ///   [`intersect_with_plane`](Self::intersect_with_plane)); parallel planes fail with
    ///   [`GeomError::NullCollectionItem`], as in Fusion.
    /// - Sphere: a [`Circle3D`], or a point where the plane touches.
    /// - Cylinders: a circle or ellipse, or for a plane parallel to the axis zero, one
    ///   (tangent) or two lines along the axis.
    /// - Cones: a circle or ellipse for a closed section on the cone's nappe (nothing when the
    ///   section lies beyond the apex), one branch of a rational quadratic NURBS curve for a
    ///   parabolic or hyperbolic section (capped
    ///   [`CONE_SECTION_CAP_EXTENT`](crate::conventions::CONE_SECTION_CAP_EXTENT) beyond the
    ///   branch vertex), and the apex point or one or two lines along the generators for a
    ///   plane through the apex.
    /// - Torus: up to two circles for a plane perpendicular to the axis or containing it
    ///   (outer or `+` side first); other sections fail with [`GeomError::RequiresNurbs`].
    ///
    /// Result curves lie in this plane and use its normal.
    ///
    /// # Errors
    /// As listed.
    pub fn intersect_with_surface(&self, surface: &Surface) -> Result<SurfaceHits, GeomError> {
        if let Surface::Plane(p) = surface {
            let line = self
                .intersect_with_plane(p)
                .ok_or(GeomError::NullCollectionItem)?;
            let mut out = SurfaceHits::new();
            out.push(SurfaceIntersection::Curve(Curve3D::InfiniteLine(line)));
            return Ok(out);
        }
        let n = self.unit_normal();
        if n.is_zero_length() {
            return Ok(SurfaceHits::new());
        }
        match surface {
            Surface::Sphere(s) => Ok(plane_sphere(self, n, s)),
            Surface::Cylinder(c) => Ok(plane_cylinder(self, n, surface, c.core())),
            Surface::EllipticalCylinder(c) => Ok(plane_cylinder(self, n, surface, c.core())),
            Surface::Cone(c) => plane_cone(self, n, c.core()),
            Surface::EllipticalCone(c) => plane_cone(self, n, c.core()),
            Surface::Torus(t) => plane_torus(self, n, t),
            Surface::Nurbs(_) => Err(GeomError::RequiresNurbs),
            Surface::Plane(_) => unreachable!(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curve3d::Arc3D;
    use crate::surface::{Cone, Cylinder, EllipticalCone, EllipticalCylinder};
    use cw_math::eval::SurfaceEvaluator;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    fn xy(z: f64) -> Plane {
        Plane::create(p(0.0, 0.0, z), Vector3::Z).unwrap()
    }

    #[test]
    fn plane_curves() {
        let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::X, 1.0).unwrap();
        let h = xy(0.0).intersect_with_curve(&Curve3D::Circle(c));
        assert_eq!(h.len(), 2);
        // Parameter order: the circle starts along +Y and turns towards +Z.
        assert!(close(h[0], p(0.0, 1.0, 0.0)) && close(h[1], p(0.0, -1.0, 0.0)));
        let h = xy(1.0).intersect_with_curve(&Curve3D::Circle(c));
        assert_eq!(h.len(), 1);
        assert!(close(h[0], p(0.0, 0.0, 1.0)));
        assert!(xy(1.5).intersect_with_curve(&Curve3D::Circle(c)).is_empty());
        // In-plane circle: nothing.
        let flat = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
        assert!(
            xy(0.0)
                .intersect_with_curve(&Curve3D::Circle(flat))
                .is_empty()
        );
        let arc =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::X, Vector3::Y, 1.0, 0.0, FRAC_PI_2)
                .unwrap();
        let h = xy(0.0).intersect_with_curve(&Curve3D::Arc(arc));
        assert_eq!(h.as_slice(), &[p(0.0, 1.0, 0.0)]);
        let l = Line3D::create(p(0.0, 0.0, -1.0), p(0.0, 0.0, 1.0)).unwrap();
        assert_eq!(
            xy(0.5).intersect_with_curve(&Curve3D::Line(l)).as_slice(),
            &[p(0.0, 0.0, 0.5)]
        );
        assert!(xy(2.0).intersect_with_curve(&Curve3D::Line(l)).is_empty());
    }

    #[test]
    fn plane_plane() {
        let a = xy(0.0);
        assert_eq!(
            a.intersect_with_surface(&Surface::Plane(xy(1.0)))
                .unwrap_err(),
            GeomError::NullCollectionItem
        );
        let b = Plane::create(Point3::ORIGIN, Vector3::X).unwrap();
        let h = a.intersect_with_surface(&Surface::Plane(b)).unwrap();
        assert!(matches!(
            h[0],
            SurfaceIntersection::Curve(Curve3D::InfiniteLine(_))
        ));
    }

    #[test]
    fn plane_sphere_and_cylinder() {
        let s = Surface::Sphere(Sphere::create(Point3::ORIGIN, 2.0).unwrap());
        let h = xy(1.0).intersect_with_surface(&s).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Circle(c)) => {
                assert!(close(c.center(), p(0.0, 0.0, 1.0)));
                assert!((c.radius() - 3.0f64.sqrt()).abs() < 1e-15);
            }
            other => panic!("{other:?}"),
        }
        let h = xy(2.0).intersect_with_surface(&s).unwrap();
        assert_eq!(
            h.as_slice(),
            &[SurfaceIntersection::Point(p(0.0, 0.0, 2.0))]
        );
        let cyl = Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
        let h = xy(3.0).intersect_with_surface(&cyl).unwrap();
        assert!(matches!(
            h[0],
            SurfaceIntersection::Curve(Curve3D::Circle(_))
        ));
        // Oblique at 45°: ellipse with radii √2 and 1.
        let tilted = Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 1.0)).unwrap();
        let h = tilted.intersect_with_surface(&cyl).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Ellipse(e)) => {
                assert!((e.major_radius() - 2.0f64.sqrt()).abs() < 1e-14);
                assert!((e.minor_radius() - 1.0).abs() < 1e-14);
                for i in 0..8 {
                    let q = e.point_at(i as f64).unwrap();
                    assert!(cyl.distance_to(q) < 1e-13 && tilted.distance_to(q) < 1e-13);
                }
            }
            other => panic!("{other:?}"),
        }
        // Parallel to the axis: two lines, one tangent line, none.
        let side = Plane::create(p(0.5, 0.0, 0.0), Vector3::X).unwrap();
        assert_eq!(side.intersect_with_surface(&cyl).unwrap().len(), 2);
        let tangent = Plane::create(p(1.0, 0.0, 0.0), Vector3::X).unwrap();
        assert_eq!(tangent.intersect_with_surface(&cyl).unwrap().len(), 1);
        let away = Plane::create(p(2.0, 0.0, 0.0), Vector3::X).unwrap();
        assert!(away.intersect_with_surface(&cyl).unwrap().is_empty());
        let ec = Surface::EllipticalCylinder(
            EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0).unwrap(),
        );
        let h = tilted.intersect_with_surface(&ec).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Ellipse(e)) => {
                for i in 0..8 {
                    let q = e.point_at(i as f64).unwrap();
                    assert!(ec.distance_to(q) < 1e-12 && tilted.distance_to(q) < 1e-13);
                }
            }
            other => panic!("{other:?}"),
        }
    }

    #[test]
    fn plane_cones() {
        let k = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
        let h = xy(1.0).intersect_with_surface(&k).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Circle(c)) => {
                assert!((c.radius() - 2.0).abs() < 1e-14);
            }
            other => panic!("{other:?}"),
        }
        // Below the apex: nothing.
        assert!(xy(-3.0).intersect_with_surface(&k).unwrap().is_empty());
        // Through the apex and perpendicular to the axis: the apex point.
        let h = xy(-1.0).intersect_with_surface(&k).unwrap();
        assert!(matches!(h[0], SurfaceIntersection::Point(_)));
        // A plane containing the axis: two generators.
        let meridian = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
        assert_eq!(meridian.intersect_with_surface(&k).unwrap().len(), 2);
        // Slightly tilted plane: ellipse on the cone.
        let tilted = Plane::create(p(0.0, 0.0, 1.0), Vector3::new(0.3, 0.0, 1.0)).unwrap();
        let h = tilted.intersect_with_surface(&k).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Ellipse(e)) => {
                for i in 0..8 {
                    let q = e.point_at(i as f64).unwrap();
                    assert!(k.distance_to(q) < 1e-12, "{}", k.distance_to(q));
                    assert!(tilted.distance_to(q) < 1e-12);
                }
            }
            other => panic!("{other:?}"),
        }
        // Steeper than the generators: one hyperbola branch as a rational quadratic, its
        // middle weight above one.
        let steep = Plane::create(p(0.5, 0.0, 0.0), Vector3::X).unwrap();
        let h = steep.intersect_with_surface(&k).unwrap();
        assert_eq!(h.len(), 1);
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                assert_eq!(c.degree(), 2);
                assert_eq!(c.control_point_count(), 3);
                assert!(c.is_rational());
                let w = c.weights().unwrap()[1];
                assert!(w > 1.0, "hyperbola weight {w}");
                // The shoulder point (t = 1/2) is the branch vertex. Checked at 1e-9 rather
                // than the usual 1e-12: `CONE_SECTION_CAP_EXTENT` gives coordinates of ~1e4
                // and weights of ~2e4, and float cancellation leaves ~1e-12 noise.
                assert!(
                    c.point_at(0.5).unwrap().distance_to(p(0.5, 0.0, -0.5)) < 1e-9,
                    "{:?}",
                    c.point_at(0.5).unwrap()
                );
                for i in 0..=4 {
                    let q = c.point_at(0.25 * i as f64).unwrap();
                    assert!(k.distance_to(q) < 1e-7, "{}", k.distance_to(q));
                    assert!(steep.distance_to(q) < 1e-9);
                }
            }
            other => panic!("{other:?}"),
        }
        // Parallel to a generator: a parabola, whose middle weight is one.
        let para = Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, -1.0)).unwrap();
        let h = para.intersect_with_surface(&k).unwrap();
        assert_eq!(h.len(), 1);
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                let w = c.weights().unwrap()[1];
                assert!((w - 1.0).abs() < 1e-9, "parabola weight {w}");
                // The shoulder point (t = 1/2) is the branch vertex; see the hyperbola case
                // above for why the check is at 1e-9 (`CONE_SECTION_CAP_EXTENT` noise).
                assert!(
                    c.point_at(0.5).unwrap().distance_to(p(-0.5, 0.0, -0.5)) < 1e-9,
                    "{:?}",
                    c.point_at(0.5).unwrap()
                );
                for i in 0..=4 {
                    let q = c.point_at(0.25 * i as f64).unwrap();
                    assert!(k.distance_to(q) < 1e-7, "{}", k.distance_to(q));
                    assert!(para.distance_to(q) < 1e-9);
                }
            }
            other => panic!("{other:?}"),
        }
        let ek = Surface::EllipticalCone(
            EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, FRAC_PI_4)
                .unwrap(),
        );
        let h = tilted.intersect_with_surface(&ek).unwrap();
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Ellipse(e)) => {
                for i in 0..8 {
                    let q = e.point_at(i as f64).unwrap();
                    assert!(ek.distance_to(q) < 1e-11, "{}", ek.distance_to(q));
                    assert!(tilted.distance_to(q) < 1e-12);
                }
            }
            other => panic!("{other:?}"),
        }
        let _ = ek.parametric_range();
    }

    #[test]
    fn plane_torus() {
        let t = Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap());
        let h = xy(0.0).intersect_with_surface(&t).unwrap();
        assert_eq!(h.len(), 2);
        match (&h[0], &h[1]) {
            (
                SurfaceIntersection::Curve(Curve3D::Circle(a)),
                SurfaceIntersection::Curve(Curve3D::Circle(b)),
            ) => {
                assert_eq!((a.radius(), b.radius()), (4.0, 2.0));
            }
            other => panic!("{other:?}"),
        }
        let h = xy(1.0).intersect_with_surface(&t).unwrap();
        assert_eq!(h.len(), 1);
        let meridian = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
        assert_eq!(meridian.intersect_with_surface(&t).unwrap().len(), 2);
        let oblique = Plane::create(Point3::ORIGIN, Vector3::new(0.0, 1.0, 1.0)).unwrap();
        assert_eq!(
            oblique.intersect_with_surface(&t).unwrap_err(),
            GeomError::RequiresNurbs
        );
    }
}
