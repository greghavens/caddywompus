//! Intersections of a `Plane` with curves and surfaces.

use std::f64::consts::{PI, TAU};

use cw_math::eval::CurveEvaluator;
use cw_math::{Point2, Point3, Tolerance, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::conventions::{
    INTERSECTION_TOLERANCE, IS_CIRCULAR_TOLERANCE, SECTION_WORLD_BOX_EXTENT,
    VILLARCEAU_ANGLE_TOLERANCE, VILLARCEAU_CENTRE_TOLERANCE,
};
use crate::curve3d::{Arc3D, Circle3D, Curve3D, Ellipse3D, InfiniteLine3D};
use crate::error::GeomError;
use crate::intersect::hits::{PointHits, SurfaceHits, SurfaceIntersection};
use crate::intersect::kernel_cone::{self, KCone, KEllipse, KPlane};
use crate::intersect::line::{LineRef, conic_of, line_surface};
use crate::intersect::solve::{Cand, Cands, accept};
use crate::intersect::tracer;
use crate::surface::ruled::RuledCore;
use crate::surface::{Plane, Sphere, Surface, Torus};

const TOL: f64 = INTERSECTION_TOLERANCE;

/// The plane as the kernel receives it: the origin and the normal getter's value, normalised
/// again by the kernel.
fn kernel_plane(plane: &Plane) -> KPlane {
    let n = plane.normal();
    KPlane {
        root: plane.origin(),
        normal: kernel_cone::unit(n.x, n.y, n.z),
    }
}

/// The cone as the kernel receives it: its base ellipse (origin, normal `X × Y` normalised by
/// the kernel, major axis `a·X`, ratio `b/a`) and the sine and cosine of the half-angle.
fn kernel_cone(core: &RuledCore) -> KCone {
    let f = &core.frame;
    let n = f.x.cross(f.y);
    KCone {
        base: KEllipse {
            centre: f.origin,
            normal: kernel_cone::unit(n.x, n.y, n.z),
            major: f.x * core.a,
            ratio: core.b / core.a,
        },
        sin: core.sin_h,
        cos: core.cos_h,
    }
}

/// Resolution of the angular and normal tests of the analytic sections.
const RESNOR: f64 = 1e-10;

/// Relative tolerance for the angular case distinctions of a plane and a cone (tangent
/// generator, closed section).
const CONE_RELATIVE_TOLERANCE: f64 = 1e-12;

/// Smallest shoulder ratio (see `plane_cone`) at which a closed cone section is an ellipse;
/// a parabola has exactly 1/4.
const SHOULDER_RATIO_MIN: f64 = 0.250_000_01;

/// Smallest normal component of the shoulder generator for which the shoulder test applies.
const SHOULDER_COMPONENT_MIN: f64 = 100.0 * RESNOR;

/// Below this absolute half-angle cosine a cone's open sections end on a circle instead of on
/// planes perpendicular to the axis.
const STEEP_CONE_COSINE: f64 = 0.1;

/// Points where the plane meets the bounded curve, in ascending curve parameter.
///
/// A curve lying in the plane gives one point, at the start of its parameter range (an
/// infinite line: its origin); a bounded [`Line3D`](crate::Line3D) lying in the plane gives
/// nothing. A polyline gives one point per segment crossing and one at the start of each run
/// of segments lying in the plane.
pub(crate) fn plane_curve(plane: &Plane, curve: &Curve3D) -> PointHits {
    let n = plane.unit_normal();
    let o = plane.origin();
    let mut out = PointHits::new();
    if n.is_zero_length() {
        return out;
    }
    let in_plane = |p: Point3| n.dot(p - o).abs() <= TOL;
    match curve {
        Curve3D::Line(l) => {
            if in_plane(l.start_point()) && in_plane(l.end_point()) {
                return out;
            }
            return line_surface(&LineRef::segment(l), &Surface::Plane(*plane));
        }
        Curve3D::InfiniteLine(l) => {
            if in_plane(l.origin())
                && n.is_perpendicular_to_with(l.raw_direction(), Tolerance::GLOBAL)
            {
                out.push(l.origin());
                return out;
            }
            return line_surface(&LineRef::infinite(l), &Surface::Plane(*plane));
        }
        Curve3D::Polyline(poly) => {
            let pts = poly.points();
            let mut in_run = false;
            for w in pts.windows(2) {
                let (a, b) = (w[0], w[1]);
                let (da, db) = (n.dot(a - o), n.dot(b - o));
                if da.abs() <= TOL && db.abs() <= TOL {
                    if !in_run && !out.iter().any(|q| q.distance_to(a) <= TOL) {
                        out.push(a);
                    }
                    in_run = true;
                    continue;
                }
                in_run = false;
                let p = if da.abs() <= TOL {
                    Some(a)
                } else if db.abs() <= TOL {
                    Some(b)
                } else if (da < 0.0) != (db < 0.0) {
                    Some(a + (b - a) * (da / (da - db)))
                } else {
                    None
                };
                if let Some(p) = p
                    && !out.iter().any(|q| q.distance_to(p) <= TOL)
                {
                    out.push(p);
                }
            }
            return out;
        }
        Curve3D::Nurbs(c) => return crate::intersect::nurbs::plane_nurbs_curve(plane, c),
        _ => {}
    }
    let Some(k) = conic_of(curve) else {
        return out;
    };
    let a = n.dot(k.a);
    let b = n.dot(k.b);
    let d = n.dot(k.center - o);
    let r = a.hypot(b);
    let scale = k.a.length().max(k.b.length());
    let range = curve.parameter_range();
    if r <= Tolerance::GLOBAL.equal_vector * scale {
        // The curve's plane is parallel to this plane: nothing, or the start point when the
        // curve lies in this plane.
        if d.abs() <= TOL {
            out.push(k.point(range.start));
        }
        return out;
    }
    let full = curve.is_periodic();
    let slack = TOL / scale;
    let map = |t: f64| -> Option<f64> {
        let m = range.start + (t - range.start).rem_euclid(TAU);
        if full {
            return Some(m);
        }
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
    for &t in params.iter() {
        let p = k.point(t);
        if !out.iter().any(|q| q.distance_to(p) <= TOL) {
            out.push(p);
        }
    }
    out
}

/// A closed section circle: centre, normal, parameter-0 direction and radius, over `[−π, π]`.
fn section_circle(
    center: Point3,
    normal: Vector3,
    reference: Vector3,
    radius: f64,
) -> SurfaceIntersection {
    SurfaceIntersection::Curve(Curve3D::Circle(
        Circle3D::with_frame(center, normal, reference, radius).with_range_start(-PI),
    ))
}

/// A closed section ellipse over `[−π, π]` (a circle when the radii agree within the
/// tolerance).
fn section_ellipse(
    center: Point3,
    normal: Vector3,
    major: Vector3,
    a: f64,
    b: f64,
) -> SurfaceIntersection {
    let x = (major - normal * normal.dot(major)).normalized();
    if (a - b).abs() <= IS_CIRCULAR_TOLERANCE {
        return section_circle(center, normal, x, 0.5 * (a + b));
    }
    let e = Ellipse3D::create(center, normal, x, a, b)
        .unwrap_or_else(|_| unreachable!("the ellipse factory accepts every argument"));
    SurfaceIntersection::Curve(Curve3D::Ellipse(e.with_range_start(-PI)))
}

/// The ellipse (or circle, or point) with centre `center` and conjugate semi-diameters `p`,
/// `q`, lying in the plane with unit normal `n`. A zero minor semi-axis gives an ellipse with
/// minor radius 0 (the section of a strip).
fn conic_from_conjugate(center: Point3, p: Vector3, q: Vector3, n: Vector3) -> SurfaceIntersection {
    let t0 = 0.5 * (2.0 * p.dot(q)).atan2(p.dot(p) - q.dot(q));
    let (s, c) = t0.sin_cos();
    let u = p * c + q * s;
    let v = q * c - p * s;
    let (lu, lv) = (u.length(), v.length());
    let (major, a, b) = if lu >= lv { (u, lu, lv) } else { (v, lv, lu) };
    if a <= TOL {
        return SurfaceIntersection::Point(center);
    }
    let b = if b <= TOL { 0.0 } else { b };
    section_ellipse(center, n, major, a, b)
}

/// Unit `v × w`, or the unit `v × w2` when the first is not longer than 0.5.
fn cross_reference(v: Vector3, w: Vector3, w2: Vector3) -> Vector3 {
    let c = v.cross(w);
    if c.length() > 0.5 {
        c.normalized()
    } else {
        v.cross(w2).normalized()
    }
}

fn push_line(out: &mut SurfaceHits, origin: Point3, dir: Vector3) {
    if let Ok(l) = InfiniteLine3D::create(origin, dir) {
        out.push(SurfaceIntersection::Curve(Curve3D::InfiniteLine(l)));
    }
}

/// Plane × sphere: nothing beyond reach or within the tolerance of it (a point contact is
/// never returned), and otherwise the circle with the plane's normal and parameter 0 along `n × X` (`n × Y` when
/// that is not longer than 0.5).
fn plane_sphere(plane: &Plane, n: Vector3, s: &Sphere) -> SurfaceHits {
    let mut out = SurfaceHits::new();
    let c = s.origin();
    let r = s.radius();
    let dd = n.dot(c - plane.origin());
    let foot = c - n * dd;
    if dd.abs() > r - TOL {
        return out;
    }
    let reference = cross_reference(n, Vector3::X, Vector3::Y);
    out.push(section_circle(foot, n, reference, (r * r - dd * dd).sqrt()));
    out
}

/// Plane × cylinder. A plane perpendicular to the axis gives the cross-section (parameter 0
/// along the surface's reference direction), an oblique plane the ellipse of the conjugate
/// semi-diameters, and a plane parallel to the axis the generators it cuts: unit lines
/// through the points of the cross-section through the origin, in descending angle around
/// the axis, each running along `outward normal × n` (along the axis for a tangent plane).
fn plane_cylinder(plane: &Plane, n: Vector3, surface: &Surface, core: &RuledCore) -> SurfaceHits {
    let mut out = SurfaceHits::new();
    let f = &core.frame;
    let nz = n.dot(f.z);
    let o = plane.origin();
    if n.is_perpendicular_to_with(f.z, Tolerance::GLOBAL) {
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
        let mut lines: Vec<(f64, Point3, Vector3)> = Vec::new();
        for &p in line_surface(&line, surface).iter() {
            let l = f.local_point(p);
            let angle = l.y.atan2(l.x);
            // The outward normal of the cross-section at the point.
            let outward = f.vector_to_world(Vector3::new(
                l.x / (core.a * core.a),
                l.y / (core.b * core.b),
                0.0,
            ));
            let c = n.cross(outward);
            let dir = if c.length() > RESNOR * outward.length() {
                c.normalized()
            } else {
                f.z
            };
            lines.push((angle, p, dir));
        }
        lines.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (_, p, dir) in lines {
            push_line(&mut out, p, dir);
        }
        return out;
    }
    let h0 = n.dot(o - f.origin) / nz;
    let center = f.origin + f.z * h0;
    if n.cross(f.z).length() <= RESNOR {
        out.push(section_ellipse(center, n, f.x, core.a, core.b));
        return out;
    }
    let p = f.x * core.a - f.z * (core.a * n.dot(f.x) / nz);
    let q = f.y * core.b - f.z * (core.b * n.dot(f.y) / nz);
    out.push(conic_from_conjugate(center, p, q, n));
    out
}

/// Sections of a ruled surface whose major radius is zero (its minor axis, built from the
/// zero major axis, is zero too, and its radius ratio is NaN).
///
/// - Cylinder: the base circle has no size, so it lies in every plane; a plane through the
///   origin meets it in a coincident run, which comes back as two infinite lines whose origin
///   and direction are NaN. Any other plane gives nothing.
/// - Cone, with `d` the signed distance of the apex (the origin) from the plane:
///   - `|d|` within the point tolerance: the intersection fails.
///   - `d` above it: no closed section is tried; the plane is cut by the end planes of the
///     ±1e4 box, which gives nothing when they are parallel to it, and otherwise lines that
///     miss the apex, whose intersection with the cone fails.
///   - `d` below it: a closed section is tried. On a plane perpendicular to the axis it is an
///     elliptical arc centred where the axis meets the plane, with NaN axes and radii over
///     `[−π, π]`, when the minor radius is not zero; any other closed attempt gives nothing.
fn degenerate_ruled_section(
    plane: &Plane,
    n: Vector3,
    surface: &Surface,
) -> Result<SurfaceHits, GeomError> {
    let (core, elliptical) = match surface {
        Surface::Cylinder(c) => (c.core(), false),
        Surface::EllipticalCylinder(c) => (c.core(), false),
        Surface::Cone(c) => (c.core(), false),
        Surface::EllipticalCone(c) => (c.core(), true),
        _ => return Ok(SurfaceHits::new()),
    };
    let origin = core.frame.origin;
    let d = n.dot(origin - plane.origin());
    let mut out = SurfaceHits::new();
    let nan3 = Vector3::new(f64::NAN, f64::NAN, f64::NAN);
    if !core.is_cone() {
        if d.abs() <= INTERSECTION_TOLERANCE {
            let nan_point = Point3::new(f64::NAN, f64::NAN, f64::NAN);
            for _ in 0..2 {
                out.push(SurfaceIntersection::Curve(Curve3D::InfiniteLine(
                    InfiniteLine3D::create(nan_point, nan3)?,
                )));
            }
        }
        return Ok(out);
    }
    let fail = || {
        Err(GeomError::InternalValidation(
            "plane intersection with a zero-radius cone failed",
        ))
    };
    let axis = core.frame.z;
    let perpendicular = n.is_parallel_to_with(axis, Tolerance::GLOBAL);
    if d.abs() <= INTERSECTION_TOLERANCE {
        return fail();
    }
    if d > 0.0 {
        return if perpendicular { Ok(out) } else { fail() };
    }
    if perpendicular && elliptical && core.b != 0.0 {
        let centre = origin + axis * (-d / n.dot(axis));
        out.push(SurfaceIntersection::Curve(Curve3D::EllipticalArc(
            crate::curve3d::EllipticalArc3D::create(
                centre,
                nan3,
                nan3,
                f64::NAN,
                f64::NAN,
                -PI,
                PI,
            )?,
        )));
    }
    Ok(out)
}

/// Plane × cone.
///
/// With `C` the origin, `a` the axis, `R` the radius, `s`, `c` the half-angle's sine and cosine,
/// `p0` the plane origin and `n` its unit normal:
///
/// 1. A cone with `|c| < 1e-10` is the plane through `C` perpendicular to `a`.
/// 2. A plane through the apex (within `max(1e-10, |s|·tol)` of it, scaled by `s`) gives the
///    generators it contains as infinite lines, computed step for step as the reference does
///    (see `kernel_cone`), and nothing when it touches only the apex.
/// 3. A closed section is attempted when `s·((C − p0)·n) < R·c·(n·a)` (both sides negated
///    when the right one is negative). Perpendicular to the axis it is the exact
///    cross-section (parameter 0 along the reference direction); otherwise it is accepted
///    when the shoulder generator `g(C + M + W)` has a normal component of at least `1e-8`
///    and the shoulder ratio `D(C + M)·D(C + W) / (2·D(C + M + W)²)` is at least
///    `0.25000001`, `D(P) = ((s/R)·(C − P) − c·a)·n` the normal component of the generator
///    through `P`, `M`, `W` the major and minor semi-axis vectors (the ratio is exactly 1/4
///    for a parabola). A closed section carries the plane normal, reversed when `c < 0`.
/// 4. Otherwise the section is the branch that leaves the world box (±1e4 cm): it ends on the
///    planes perpendicular to the axis at `p·a = ±1e4·(|aₓ| + |a_y| + |a_z|)` on the side the
///    cone opens to (for `|c| < 0.1`, on the circular cross-section whose radius is the
///    largest distance of a box corner from the axis). It is one exact rational quadratic
///    over `[0, L]`, `L` the length of the control polygon through its shoulder point
///    (`|A − Q| + |Q − B|`), running along `n × outward normal` (its chord has a negative
///    dot with `n × a`). A section that does not reach the box gives nothing.
fn plane_cone(plane: &Plane, n: Vector3, core: &RuledCore) -> Result<SurfaceHits, GeomError> {
    let mut out = SurfaceHits::new();
    let (sh, ch) = (core.sin_h, core.cos_h);
    if !(sh.is_finite() && ch.is_finite() && core.ka.is_finite() && core.kb.is_finite()) {
        // A NaN half-angle gives no section.
        return Ok(out);
    }
    let f = &core.frame;
    let axis = f.z;
    let big_r = core.a;
    let p0 = plane.origin();
    if ch.abs() < RESNOR {
        let flat = Plane::create(f.origin, axis)?;
        let line = plane
            .intersect_with_plane(&flat)
            .ok_or(GeomError::NullCollectionItem)?;
        out.push(SurfaceIntersection::Curve(Curve3D::InfiniteLine(line)));
        return Ok(out);
    }
    // Map the cone onto a circular cone of radius `a` by scaling local y by a/b.
    let ratio = if core.is_circular() {
        1.0
    } else {
        core.a / core.b
    };
    let unmap = |v: Vector3| Vector3::new(v.x, v.y / ratio, v.z);
    let nl = f.vector_to_local(n);
    let ql = f.local_point(p0);
    let nm = Vector3::new(nl.x, nl.y / ratio, nl.z).normalized();
    let qm = Vector3::new(ql.x, ql.y * ratio, ql.z);
    let k = core.ka;
    let (sigma, tau) = (k.signum(), k.abs());
    let apex = Vector3::new(0.0, 0.0, -core.a / k);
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

    // 2. Through the apex.
    let kplane = kernel_plane(plane);
    let kcone = kernel_cone(core);
    if kernel_cone::through_apex(&kplane, &kcone, TOL) {
        for (origin, dir) in kernel_cone::apex_section(&kplane, &kcone, TOL) {
            let line = InfiniteLine3D::create(origin, dir)?;
            out.push(SurfaceIntersection::Curve(Curve3D::InfiniteLine(line)));
        }
        return Ok(out);
    }

    // 3. Closed section.
    let (mut dp, mut da) = (sh * n.dot(f.origin - p0), big_r * ch * n.dot(axis));
    if da < 0.0 {
        dp = -dp;
        da = -da;
    }
    let normal = if ch < 0.0 { -n } else { n };
    if dp < da {
        if n.cross(axis).length() <= RESNOR {
            let t = n.dot(p0 - f.origin) / n.dot(axis);
            let grow = if t.abs() < TOL { 0.0 } else { t * sh / ch };
            let scale = (big_r + grow) / big_r;
            out.push(section_ellipse(
                f.origin + axis * t,
                normal,
                f.x,
                core.a * scale,
                core.b * scale,
            ));
            return Ok(out);
        }
        let (m, w) = (f.x * core.a, f.y * core.b);
        let gen_normal = |p: Point3| ((f.origin - p) * (sh / big_r) - axis * ch).dot(n);
        let dc = gen_normal(f.origin + m + w);
        if dc.abs() >= SHOULDER_COMPONENT_MIN {
            let q = gen_normal(f.origin + m) * gen_normal(f.origin + w) / (2.0 * dc * dc);
            if q >= SHOULDER_RATIO_MIN && r > rel {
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
                out.push(conic_from_conjugate(
                    f.world_point(unmap(center)),
                    f.vector_to_world(unmap(major)),
                    f.vector_to_world(unmap(minor_dir * b)),
                    normal,
                ));
                return Ok(out);
            }
        }
    } else if gamma.abs() > r + rel {
        // An ellipse on the nappe the cone does not have.
        return Ok(out);
    }

    // 4. The branch to the world box.
    if d * gamma < 0.0 && gamma.abs() >= r - rel {
        // A parabola (or a near-parabolic ellipse) on the missing nappe.
        return Ok(out);
    }
    if r <= rel {
        return Ok(out);
    }
    let u_v = if d > 0.0 { phi } else { phi + PI };
    let mu_at = |u: f64| d / (r * (u - phi).cos() + gamma);
    let shoulder = apex + gen_at(u_v) * mu_at(u_v);
    // Height of the cap above the origin along the axis, in local coordinates.
    let z_cap = if ch.abs() >= STEEP_CONE_COSINE {
        let a = axis;
        sigma * SECTION_WORLD_BOX_EXTENT * (a.x.abs() + a.y.abs() + a.z.abs())
            - (f.origin - Point3::ORIGIN).dot(a)
    } else {
        let e = SECTION_WORLD_BOX_EXTENT;
        let mut rho_max: f64 = 0.0;
        for i in 0..8 {
            let corner = Point3::new(
                if i & 1 == 0 { -e } else { e },
                if i & 2 == 0 { -e } else { e },
                if i & 4 == 0 { -e } else { e },
            );
            let w = corner - f.origin;
            rho_max = rho_max.max((w - axis * w.dot(axis)).length());
        }
        apex.z + sigma * rho_max / tau
    };
    let mu_cut = sigma * (z_cap - apex.z);
    let mu_v = mu_at(u_v);
    if mu_cut.is_nan() || mu_v.is_nan() || mu_cut <= mu_v {
        return Ok(out);
    }
    // The cap cuts the branch at extent mu_cut, i.e. at cos(u − phi) = (d/mu_cut − gamma)/r:
    // the two ends sit at phi ± psi, and the branch (and its vertex at u_v) lies between
    // them by symmetry. The ends are carried as (cos, sin) offset pairs rather than an angle:
    // an acos/cos round trip near ±π/2 loses absolute precision.
    let arg = (d / mu_cut - gamma) / r;
    if !(-1.0..=1.0).contains(&arg) {
        return Ok(out);
    }
    let half_span = (1.0 - arg * arg).max(0.0).sqrt();
    let (sin_phi, cos_phi) = phi.sin_cos();
    let end_gen = |sgn: f64| -> Vector3 {
        let sd = sgn * half_span;
        Vector3::new(
            tau * (arg * cos_phi - sd * sin_phi),
            tau * (sd * cos_phi + arg * sin_phi),
            sigma,
        )
    };
    let end_point = |sgn: f64| apex + end_gen(sgn) * mu_cut;
    // The end tangents: T(u) = mu'(u)·g(u) + mu(u)·g'(u) with
    // mu'(u) = mu(u)^2·r·sin(u − phi)/d and g'(u) = tau·(−sin u, cos u, 0).
    let end_tangent = |sgn: f64| {
        let sd = sgn * half_span;
        let cu = arg * cos_phi - sd * sin_phi;
        let su = sd * cos_phi + arg * sin_phi;
        let mp = mu_cut * mu_cut * r * sd / d;
        mp * end_gen(sgn) + mu_cut * tau * Vector3::new(-su, cu, 0.0)
    };
    let to_world = |p: Vector3| f.world_point(unmap(p));
    // The curve runs along n × outward normal: its chord has a negative dot with n × axis.
    let (s0, s1) = {
        let chord = to_world(end_point(1.0)) - to_world(end_point(-1.0));
        if chord.dot(n.cross(axis)) < 0.0 {
            (-1.0, 1.0)
        } else {
            (1.0, -1.0)
        }
    };
    let (p0m, p2m) = (end_point(s0), end_point(s1));
    let t0 = end_tangent(s0);
    let mid = (p0m + p2m) * 0.5;
    // The end tangents meet at the middle control point, on the section axis through the
    // shoulder point (the section vertex) and the chord midpoint by symmetry; solving along
    // that axis stays well conditioned when the tangents are nearly parallel.
    let sec_axis = shoulder - mid;
    let c1 = sec_axis.cross(t0);
    let p1m = if c1.length() > CONE_RELATIVE_TOLERANCE * sec_axis.length() * t0.length() {
        let c2 = (p0m - mid).cross(t0);
        mid + sec_axis * (c2.dot(c1) / c1.length_squared())
    } else {
        shoulder * 2.0 - mid
    };
    // The shoulder point pins the middle weight: w = |S − M| / |P1 − S|.
    let w = (shoulder - mid).length() / (p1m - shoulder).length();
    let (pa, pq, pb) = (to_world(p0m), to_world(shoulder), to_world(p2m));
    let l = pa.distance_to(pq) + pq.distance_to(pb);
    let curve = NurbsCurve3::create_rational(
        &[pa, to_world(p1m), pb],
        2,
        &[0.0, 0.0, 0.0, l, l, l],
        &[1.0, w, 1.0],
        false,
    )?;
    out.push(SurfaceIntersection::Curve(Curve3D::Nurbs(curve)));
    Ok(out)
}

/// Plane × torus.
///
/// - Perpendicular to the axis: nothing beyond the tube or within the tolerance of its top or
///   bottom; otherwise the outer circle (the plane's normal) and the inner circle (the
///   reversed normal), the inner one dropped when its radius is not above the tolerance. Parameter 0 lies along `n × Y` (`n × X` when that is not longer
///   than 0.5).
/// - Through the axis: the two circles of the minor radius.
/// - Bitangent through the centre (Villarceau): four arcs of the major radius, see
///   `villarceau`.
/// - Otherwise nothing where the plane only touches the outside of the torus (within the
///   tolerance), or the traced closed sections.
fn plane_torus(plane: &Plane, n: Vector3, t: &Torus) -> Result<SurfaceHits, GeomError> {
    let mut out = SurfaceHits::new();
    let f = t.frame();
    let (big, r) = (t.major_radius(), t.minor_radius());
    let o = plane.origin();
    let reference = cross_reference(n, Vector3::Y, Vector3::X);
    if n.is_parallel_to_with(f.z, Tolerance::GLOBAL) {
        let hz = f.z.dot(o - f.origin);
        let center = f.origin + f.z * hz;
        if hz.abs() > r - TOL {
            return Ok(out);
        }
        let w = (r * r - hz * hz).sqrt();
        out.push(section_circle(center, n, reference, big + w));
        if big - w > TOL {
            out.push(section_circle(center, -n, reference, big - w));
        }
        return Ok(out);
    }
    if n.is_perpendicular_to_with(f.z, Tolerance::GLOBAL) && n.dot(f.origin - o).abs() <= TOL {
        let w = n.cross(f.z).normalized();
        out.push(section_circle(f.origin + w * big, n, reference, r));
        out.push(section_circle(f.origin - w * big, n, reference, r));
        return Ok(out);
    }
    let nz = n.dot(f.z);
    let n_perp = n - f.z * nz;
    let reach = big * n_perp.length() + r;
    let s = n.dot(o - f.origin);
    if s.abs() > reach - TOL {
        return Ok(out);
    }
    if s.abs() <= VILLARCEAU_CENTRE_TOLERANCE
        && (n_perp.length() - r / big).abs() <= VILLARCEAU_ANGLE_TOLERANCE
    {
        villarceau(&mut out, f.origin, f.z, n, big, r)?;
        return Ok(out);
    }
    // General oblique section: traced. The loops are seeded first at the plane's cuts with
    // the outer equator (tube angle 0), in ascending equator angle: there the curves start,
    // and in that order they come.
    let ring = big + r;
    let (a, b, c) = (ring * n.dot(f.x), ring * n.dot(f.y), n.dot(f.origin - o));
    let mut seeds: Vec<Point2> = Vec::new();
    let rho = a.hypot(b);
    if rho > 0.0 && c.abs() <= rho {
        let phi = b.atan2(a);
        let half = (-c / rho).clamp(-1.0, 1.0).acos();
        for v in [phi - half, phi + half] {
            let v = (v + PI).rem_euclid(TAU) - PI;
            let v = if v <= -PI { PI } else { v };
            if !seeds.iter().any(|s| (s.y - v).abs() <= 1e-12) {
                seeds.push(Point2::new(0.0, v));
            }
        }
        seeds.sort_by(|p, q| p.y.total_cmp(&q.y));
    }
    for curve in tracer::trace_section(t, plane.origin(), n, &seeds)? {
        out.push(SurfaceIntersection::Curve(Curve3D::Nurbs(curve)));
    }
    Ok(out)
}

/// The Villarceau section of a torus (centre `c`, unit axis `axis`, radii `big`, `r`) by the
/// bitangent plane through its centre with unit normal `n`: two circles of radius `big`
/// centred at `c ± r·u`, `u = unit(n × axis)`, which meet at `P1 = c + √(big² − r²)·unit(n × u)`
/// and `P2` opposite. Each circle is split at those points into two arcs of reference
/// direction `u`, emitted in the order: the `+` circle with normal `−n` from `P2` to `P1`,
/// with normal `+n` from `P2` to `P1`; the `−` circle with normal `−n` from `P1` to `P2`,
/// with normal `+n` from `P1` to `P2`.
fn villarceau(
    out: &mut SurfaceHits,
    c: Point3,
    axis: Vector3,
    n: Vector3,
    big: f64,
    r: f64,
) -> Result<(), GeomError> {
    let u = n.cross(axis).normalized();
    let w = n.cross(u).normalized();
    let half = (big * big - r * r).max(0.0).sqrt();
    let (p1, p2) = (c + w * half, c - w * half);
    for (side, from, to) in [(1.0, p2, p1), (-1.0, p1, p2)] {
        let center = c + u * (r * side);
        for normal in [-n, n] {
            let y = normal.cross(u);
            let angle = |p: Point3| {
                let v = p - center;
                v.dot(y).atan2(v.dot(u))
            };
            let arc = Arc3D::create_by_center(center, normal, u, big, angle(from), angle(to))?;
            out.push(SurfaceIntersection::Curve(Curve3D::Arc(arc)));
        }
    }
    Ok(())
}

impl Plane {
    /// Points where the plane meets `curve` (bounded where the curve is), in ascending curve
    /// parameter order. A curve lying in the plane gives one point at the start of its range
    /// (an infinite line: its origin), except a bounded line segment, which gives nothing; a
    /// curve in a parallel plane gives nothing; a tangency gives one point.
    #[must_use]
    pub fn intersect_with_curve(&self, curve: &Curve3D) -> PointHits {
        plane_curve(self, curve)
    }

    /// The intersection of the plane with `surface`: every point first, then every curve.
    ///
    /// - Another plane: one [`InfiniteLine3D`] (from
    ///   [`intersect_with_plane`](Self::intersect_with_plane)); parallel planes fail with
    ///   [`GeomError::NullCollectionItem`].
    /// - Sphere: a [`Circle3D`] over `[−π, π]`, or the point where the plane touches.
    /// - Cylinders: the cross-section or an ellipse, or for a plane parallel to the axis the
    ///   generators it cuts (see `plane_cylinder`).
    /// - Cones: see `plane_cone` (closed sections, branches to the world box, the apex point,
    ///   and [`GeomError::NullCollectionItem`] for a plane containing a generator through the
    ///   apex).
    /// - Torus: see `plane_torus` (circles, the Villarceau arcs, touching points, traced
    ///   closed sections).
    /// - NURBS surface: traced as cubic NURBS curves.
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
        if surface.is_degenerate_ruled() {
            return degenerate_ruled_section(self, n, surface);
        }
        let hits = match surface {
            Surface::Sphere(s) => plane_sphere(self, n, s),
            Surface::Cylinder(c) => plane_cylinder(self, n, surface, c.core()),
            Surface::EllipticalCylinder(c) => plane_cylinder(self, n, surface, c.core()),
            // A zero half-angle is a cylinder (ka = 0): its sections take the cylinder path.
            Surface::Cone(c) if c.core().ka == 0.0 => plane_cylinder(self, n, surface, c.core()),
            Surface::Cone(c) => plane_cone(self, n, c.core())?,
            Surface::EllipticalCone(c) if c.core().ka == 0.0 => {
                plane_cylinder(self, n, surface, c.core())
            }
            Surface::EllipticalCone(c) => plane_cone(self, n, c.core())?,
            Surface::Torus(t) => plane_torus(self, n, t)?,
            Surface::Nurbs(_) => {
                let mut out = SurfaceHits::new();
                for curve in tracer::trace_section(surface, self.origin(), n, &[])? {
                    out.push(SurfaceIntersection::Curve(Curve3D::Nurbs(curve)));
                }
                out
            }
            Surface::Plane(_) => unreachable!(),
        };
        let mut out = SurfaceHits::new();
        for h in hits
            .iter()
            .filter(|h| matches!(h, SurfaceIntersection::Point(_)))
        {
            out.push(h.clone());
        }
        for h in hits
            .iter()
            .filter(|h| !matches!(h, SurfaceIntersection::Point(_)))
        {
            out.push(h.clone());
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::curve3d::{Arc3D, Line3D};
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
        // In-plane circle: one point, at the start of the coincident run (parameter 0).
        let flat = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
        let h = xy(0.0).intersect_with_curve(&Curve3D::Circle(flat));
        assert_eq!(h.len(), 1);
        assert!(close(h[0], flat.point_at(0.0).unwrap()));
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
        // A touching plane gives nothing.
        assert!(xy(2.0).intersect_with_surface(&s).unwrap().is_empty());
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
        // Through the apex and perpendicular to the axis: a point contact, so nothing.
        assert!(xy(-1.0).intersect_with_surface(&k).unwrap().is_empty());
        // A plane containing the axis meets the cone in its two generators, as infinite lines.
        let meridian = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
        let h = meridian.intersect_with_surface(&k).unwrap();
        assert_eq!(h.len(), 2);
        assert!(
            h.iter()
                .all(|x| matches!(x, SurfaceIntersection::Curve(Curve3D::InfiniteLine(_))))
        );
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
                // The shoulder point (the middle of the range) is the branch vertex. Checked
                // at 1e-9 rather than 1e-12: the world box gives coordinates of ~1e4 and
                // weights of ~2e4, and float cancellation leaves ~1e-12 noise.
                let r = c.parameter_range();
                assert!(
                    r.start == 0.0 && (r.end - 28286.392558967).abs() < 1e-6,
                    "{r:?}"
                );
                let at = |f: f64| c.point_at(r.start + (r.end - r.start) * f).unwrap();
                // The branch runs along n × outward normal.
                assert!(
                    at(0.0).distance_to(p(0.5, -10000.9999875, 10000.0)) < 1e-6,
                    "{:?}",
                    at(0.0)
                );
                assert!(
                    at(0.5).distance_to(p(0.5, 0.0, -0.5)) < 1e-9,
                    "{:?}",
                    at(0.5)
                );
                for i in 0..=4 {
                    let q = at(0.25 * i as f64);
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
                // The shoulder point (the middle of the range) is the branch vertex; see the
                // hyperbola case above for why the check is at 1e-9.
                let r = c.parameter_range();
                assert!(
                    r.start == 0.0 && (r.end - 28287.099639235).abs() < 1e-6,
                    "{r:?}"
                );
                let at = |f: f64| c.point_at(r.start + (r.end - r.start) * f).unwrap();
                assert!(
                    at(0.5).distance_to(p(-0.5, 0.0, -0.5)) < 1e-9,
                    "{:?}",
                    at(0.5)
                );
                for i in 0..=4 {
                    let q = at(0.25 * i as f64);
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
                    // The elliptical cone without extents is bounded at u = ±1/sin h (z = ±2),
                    // and this section reaches above that, so check the implicit equation.
                    let implicit = (q.x / (2.0 + q.z)).powi(2) + (q.y / (1.0 + 0.5 * q.z)).powi(2);
                    assert!((implicit - 1.0).abs() < 1e-12, "{implicit}");
                    assert!(tilted.distance_to(q) < 1e-12);
                }
            }
            other => panic!("{other:?}"),
        }
        let _ = ek.parametric_range();
    }

    /// Boundary cases of `plane_cone`: the near-tangent weight solve, the capped ends at a
    /// near-apex cut, the fall-through inside the parabolic band, and an open section of an
    /// elliptical cone.
    #[test]
    fn plane_cone_section_boundaries() {
        // A cone with |cos h| below 1e-10 is the plane through its origin perpendicular to
        // the axis, so a plane parallel to the axis cuts it in a line.
        let flat =
            Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, PI / 2.0 - 1e-13).unwrap());
        let plane_x = Plane::create(p(0.5, 0.0, 0.0), Vector3::X).unwrap();
        let h = plane_x.intersect_with_surface(&flat).unwrap();
        assert!(
            matches!(
                &h[..],
                [SurfaceIntersection::Curve(Curve3D::InfiniteLine(_))]
            ),
            "{h:?}"
        );
        // A steep cone (|cos h| < 0.1) is capped by the cross-section whose radius is the
        // largest distance of a world-box corner from the axis.
        let steep =
            Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, PI / 2.0 - 0.05).unwrap());
        let h = plane_x.intersect_with_surface(&steep).unwrap();
        assert_eq!(h.len(), 1);
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                assert_eq!(c.degree(), 2);
                let rho = SECTION_WORLD_BOX_EXTENT * 2.0_f64.sqrt();
                let r = c.parameter_range();
                for t in [r.start, r.end] {
                    let e = c.point_at(t).unwrap();
                    let radial = e.x.hypot(e.y);
                    assert!((radial - rho).abs() < 1e-6 * rho, "{e:?}");
                    assert!((e.x - 0.5).abs() < 1e-9, "{e:?}");
                }
                for i in 0..=8 {
                    let q = c
                        .point_at(r.start + (r.end - r.start) * i as f64 / 8.0)
                        .unwrap();
                    assert!(steep.distance_to(q) < 1e-6, "{}", steep.distance_to(q));
                }
            }
            other => panic!("{other:?}"),
        }
        // Near-apex cut of the 45-degree cone: the capped ends must sit on the cap plane to
        // rounding. The endpoints carry the cap angle directly (no acos round trip), so the
        // miss is zero here; an acos round trip misses by ~1.9 in absolute terms.
        let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap());
        for x in [1e-9, 2e-10] {
            let plane = Plane::create(p(x, 0.0, 0.0), Vector3::X).unwrap();
            let h = plane.intersect_with_surface(&cone).unwrap();
            assert_eq!(h.len(), 1);
            match &h[0] {
                SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                    // The branch leaves the world box on the plane z = 1e4.
                    let cap_z = SECTION_WORLD_BOX_EXTENT;
                    // The ends of the clamped section are its first and last control points.
                    let cps = c.control_points();
                    for e in [cps[0], cps[cps.len() - 1]] {
                        assert!((e.z - cap_z).abs() < 1e-6, "{e:?}");
                        assert!((e.x - x).abs() <= x * 1e-12, "{e:?}");
                    }
                }
                other => panic!("{other:?}"),
            }
        }
        // Inside the parabolic band the shoulder ratio stays below its threshold, so the
        // near-parabola is rejected and gives nothing; further out it is a closed ellipse.
        let apex = p(0.0, 0.0, -1.0);
        for c in [1.0 + 5e-13, 1.0 + 1e-9] {
            let n = Vector3::new(1.0, 0.0, c).normalized();
            let plane = Plane::create(apex + n * 1e-9, n).unwrap();
            assert!(
                plane.intersect_with_surface(&cone).unwrap().is_empty(),
                "{c}"
            );
        }
        {
            let n = Vector3::new(1.0, 0.0, 1.001).normalized();
            let plane = Plane::create(apex + n * 1e-9, n).unwrap();
            let h = plane.intersect_with_surface(&cone).unwrap();
            assert_eq!(h.len(), 1);
            match &h[0] {
                SurfaceIntersection::Curve(curve @ Curve3D::Ellipse(_)) => {
                    let r = curve.parameter_range();
                    for i in 0..=8 {
                        let q = curve
                            .point_at(r.start + (r.end - r.start) * i as f64 / 8.0)
                            .unwrap();
                        assert!(cone.distance_to(q) < 1e-9, "{}", cone.distance_to(q));
                        assert!(plane.distance_to(q) < 1e-9, "{}", plane.distance_to(q));
                    }
                }
                other => panic!("{other:?}"),
            }
        }
        // Open section of an elliptical cone: the steep plane cuts one branch, capped like
        // the circular-cone case. The cone equation is (X/(2+Z))^2 + (Y/(1+0.5Z))^2 = 1;
        // the branch leaves the world box on the plane z = 1e4, where
        // the ends follow from the equation exactly.
        let ek = Surface::EllipticalCone(
            EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, FRAC_PI_4)
                .unwrap(),
        );
        let steep = Plane::create(p(0.5, 0.0, 0.0), Vector3::X).unwrap();
        let h = steep.intersect_with_surface(&ek).unwrap();
        assert_eq!(h.len(), 1);
        match &h[0] {
            SurfaceIntersection::Curve(Curve3D::Nurbs(c)) => {
                assert_eq!(c.degree(), 2);
                assert!(c.is_rational());
                let w = c.weights().unwrap()[1];
                assert!((w - 20_004.0).abs() < 1e-3, "elliptical weight {w}");
                let y_exp = 5001.0 * (1.0 - (0.5_f64 / 10002.0).powi(2)).sqrt();
                let r = c.parameter_range();
                for i in 0..=8 {
                    let q = c
                        .point_at(r.start + (r.end - r.start) * i as f64 / 8.0)
                        .unwrap();
                    let implicit = (q.x / (2.0 + q.z)).powi(2) + (q.y / (1.0 + 0.5 * q.z)).powi(2);
                    assert!((implicit - 1.0).abs() < 1e-9, "{implicit}");
                    assert!(steep.distance_to(q) < 1e-12, "{}", steep.distance_to(q));
                }
                let cps = c.control_points();
                for e in [cps[0], cps[cps.len() - 1]] {
                    assert!((e.x - 0.5).abs() < 1e-12, "{e:?}");
                    assert!((e.z - SECTION_WORLD_BOX_EXTENT).abs() < 1e-9, "{e:?}");
                    assert!((e.y.abs() - y_exp).abs() < 1e-7, "{e:?}");
                }
            }
            other => panic!("{other:?}"),
        }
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
        // Touching the top of the tube: nothing.
        assert!(xy(1.0).intersect_with_surface(&t).unwrap().is_empty());
        let meridian = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
        assert_eq!(meridian.intersect_with_surface(&t).unwrap().len(), 2);
        let oblique = Plane::create(Point3::ORIGIN, Vector3::new(0.0, 1.0, 1.0)).unwrap();
        // |n⊥| = 1/√2 ≠ r/R, so this is not a Villarceau section: the tracer emits two
        // closed NURBS loops.
        let h = oblique.intersect_with_surface(&t).unwrap();
        assert_eq!(h.len(), 2);
        assert!(
            h.iter()
                .all(|hit| matches!(hit, SurfaceIntersection::Curve(Curve3D::Nurbs(_))))
        );
    }

    /// A zero half-angle cone evaluates as a cylinder, so its plane sections are the
    /// cylinder sections: the perpendicular cut is a circle of the cone radius and a plane
    /// through the axis gives two generators. (The cone path alone computes an infinite
    /// apex and a NaN residual, losing every section.)
    #[test]
    fn zero_angle_cone_sections_are_cylinder_sections() {
        let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.0).unwrap());
        let h = xy(0.0).intersect_with_surface(&cone).unwrap();
        match h.as_slice() {
            [SurfaceIntersection::Curve(Curve3D::Circle(c))] => {
                assert!((c.radius() - 1.0).abs() < 1e-14, "{c:?}");
                assert!(close(c.center(), p(0.0, 0.0, 0.0)), "{c:?}");
            }
            other => panic!("{other:?}"),
        }
        let meridian = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
        let h = meridian.intersect_with_surface(&cone).unwrap();
        assert_eq!(h.len(), 2, "{h:?}");
        assert!(
            h.iter()
                .all(|hit| matches!(hit, SurfaceIntersection::Curve(Curve3D::InfiniteLine(_))))
        );
        // Off-axis parallel to the axis: two generator lines, as for the cylinder.
        let side = Plane::create(p(0.5, 0.0, 0.0), Vector3::X).unwrap();
        assert_eq!(side.intersect_with_surface(&cone).unwrap().len(), 2);
        // The elliptical zero-angle cone is the elliptical cylinder with the same radii.
        let ek = Surface::EllipticalCone(
            EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 0.0).unwrap(),
        );
        let h = xy(0.0).intersect_with_surface(&ek).unwrap();
        match h.as_slice() {
            [SurfaceIntersection::Curve(Curve3D::Ellipse(e))] => {
                assert!((e.major_radius() - 2.0).abs() < 1e-14, "{e:?}");
                assert!((e.minor_radius() - 1.0).abs() < 1e-14, "{e:?}");
            }
            other => panic!("{other:?}"),
        }
        let ek_meridian = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
        assert_eq!(
            ek_meridian.intersect_with_surface(&ek).unwrap().len(),
            2,
            "elliptical zero-angle cone through-axis cut"
        );
    }
}
