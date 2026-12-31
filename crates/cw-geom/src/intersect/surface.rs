//! Intersection curves of any two surfaces inside a region, for the solid booleans.
//!
//! Exact curves come first: a plane's sections by lines, circles and ellipses, surfaces of revolution about one
//! axis (circles), cylinders with parallel axes and cones with one apex (lines), and
//! cylinders and cones around one inscribed sphere (the conics of two planes). Every other
//! pair is marched in space along the cross product of the two surface normals and fitted
//! by a C1 cubic spline within [`FIT`] of the exact locus; a marched curve of two quadrics
//! that turns out planar is replaced by the exact conic of its plane.
//!
//! A march starts from the caller's seeds (the points where the edges of one body meet the
//! faces of the other), from the sign changes of the distance to one surface over a grid on
//! the other, and from a search that finds every loop no edge crosses or fails (see `seek`). It ends where it
//! closes, leaves the region or a bounded patch, or reaches a point where the surfaces touch
//! and branches of the intersection meet.

use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{BoundingBox3, Interval, Point2, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::curve3d::{Circle3D, Curve3D, Ellipse3D, Line3D};
use crate::error::GeomError;
use crate::intersect::hits::SurfaceIntersection;
use crate::intersect::seek::closed_curve_seeds;
use crate::intersect::tracer::hermite;
use crate::surface::ruled::RuledCore;
use crate::surface::{Plane, Surface};

/// Largest distance (cm) of a fitted curve from the exact intersection.
const FIT: f64 = 1e-7;
/// Distance (cm) within which a point counts as on a surface.
const ON: f64 = 1e-9;
/// Distance (cm) from a surface that is no rounding: a hundredth of the distance the kernel
/// takes two points for one within.
const CLEAR: f64 = 1e-8;
/// Distance (cm) and direction difference within which two axes or centres are one.
const SAME: f64 = 1e-9;
/// Largest turn of the curve over one marching step (radians).
const MAX_TURN: f64 = 0.1;
/// Grid cells per direction of the seeding grid.
const GRID: usize = 48;
/// The sine of the angle between the surfaces below which a meeting of branches is looked for.
const NEARLY_TANGENT: f64 = 0.7;

/// A point's signed distance from a surface, positive on the side the geometric normal
/// points to (outward for closed cross-sections).
#[derive(Clone, Copy, Debug)]
pub struct SurfaceOffset {
    /// The signed distance (exact, except first-order accurate for elliptical cross-sections).
    pub distance: f64,
    /// Its unit gradient.
    pub normal: Vector3,
    /// How far (cm) the point lies beyond the edge of a bounded patch, measured along it; 0
    /// for the analytic surfaces.
    pub beyond: f64,
}

fn finite(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn core_of(s: &Surface) -> Option<&RuledCore> {
    match s {
        Surface::Cylinder(c) => Some(c.core()),
        Surface::Cone(c) => Some(c.core()),
        Surface::EllipticalCylinder(c) => Some(c.core()),
        Surface::EllipticalCone(c) => Some(c.core()),
        _ => None,
    }
}

impl Surface {
    /// The signed offset of `p` from the surface; `None` where it has no direction (on an
    /// axis, at a centre or an apex) or the surface does not evaluate.
    #[must_use]
    pub fn offset_of(&self, p: Point3) -> Option<SurfaceOffset> {
        let at = |distance: f64, normal: Vector3| {
            (distance.is_finite() && (normal.length() - 1.0).abs() < 1e-6).then_some(
                SurfaceOffset {
                    distance,
                    normal,
                    beyond: 0.0,
                },
            )
        };
        match self {
            Surface::Plane(pl) => {
                let n = pl.unit_normal();
                at((p - pl.origin()).dot(n), n)
            }
            Surface::Sphere(s) => {
                let w = p - s.origin();
                let l = w.length();
                at(l - s.radius(), w / l)
            }
            Surface::Torus(t) => {
                let (o, axis, major, minor) = t.get_data();
                let axis = axis.normalized();
                let w = p - o;
                let h = w.dot(axis);
                let r = w - axis * h;
                let q = r * (1.0 - major / r.length()) + axis * h;
                let l = q.length();
                at(l - minor, q / l)
            }
            Surface::Nurbs(s) => {
                if !finite(p) {
                    return None;
                }
                let uv = s.closest_parameters(p);
                let q = self.evaluate(uv, 0).ok()?.point;
                let n = self.normal_at_parameter(uv).ok()?;
                let w = p - q;
                let distance = w.dot(n);
                let mut out = at(distance, n)?;
                out.beyond = (w - n * distance).length();
                Some(out)
            }
            _ => {
                let core = core_of(self)?;
                if core.is_degenerate() {
                    return None;
                }
                let l = core.frame.local_point(p);
                let (x, y) = (l.x / core.a, l.y / core.b);
                let rho = x.hypot(y);
                // F = a·(√((x/a)² + (y/b)²) − 1) − k·z
                let grad = Vector3::new(
                    core.a * x / (core.a * rho),
                    core.a * y / (core.b * rho),
                    -core.ka,
                );
                let len = grad.length();
                at(
                    (core.a * (rho - 1.0) - core.ka * l.z) / len,
                    core.frame.vector_to_world(grad / len),
                )
            }
        }
    }

    /// The curves (and nothing for points of contact) in which this surface meets `other`
    /// inside `region`. A curve may reach outside the region, and may be given more than
    /// once; two surfaces that coincide give nothing. `seeds` are known points of the
    /// intersection: a curve through any of them is found however short it is.
    ///
    /// # Errors
    /// [`GeomError::InternalValidation`] when a curve can be neither followed nor fitted.
    pub fn intersect_with_surface(
        &self,
        other: &Surface,
        region: &BoundingBox3,
        seeds: &[Point3],
    ) -> Result<Vec<Curve3D>, GeomError> {
        let size = region.size().length().max(1e-3);
        let pad = Vector3::new(1.0, 1.0, 1.0) * (0.05 * size);
        let region = BoundingBox3 {
            min: region.min - pad,
            max: region.max + pad,
        };
        if let Some(curves) = exact(self, other, &region)? {
            return Ok(curves);
        }
        // The normal jumps at a fold, and with it the curve's direction: each smooth part of a
        // spline has curves of its own, end to end across the fold.
        let mut out = Vec::new();
        let (own, others) = (smooth_parts(self)?, smooth_parts(other)?);
        for a in &own {
            for b in &others {
                out.extend(march_all(a, b, &region, seeds)?);
            }
        }
        Ok(out)
    }
}

/// Where a bounded piece of curve meets a surface.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveMeets {
    /// The whole piece lies on the surface.
    Along,
    /// At these parameters, ascending (crossings and touches).
    At(Vec<f64>),
}

/// Where `curve` over the bounded `range` meets the untrimmed `surface`: every crossing, and
/// every touch within `tolerance` (cm). The piece lies along the surface when all of it is
/// within the tolerance.
#[must_use]
pub fn curve_meets_surface(
    curve: &Curve3D,
    range: Interval,
    surface: &Surface,
    tolerance: f64,
) -> CurveMeets {
    let g = |t: f64| -> Option<f64> {
        let p = curve.evaluate(t, 0).ok()?.point;
        surface.offset_of(p).map(|o| o.distance)
    };
    let on = |t: f64| -> bool {
        curve
            .evaluate(t, 0)
            .ok()
            .and_then(|d| surface.offset_of(d.point))
            .is_some_and(|o| o.distance.abs() <= tolerance && o.beyond <= tolerance)
    };
    let even = even_samples(curve, range);
    let samples: Vec<(f64, Option<f64>)> = even.iter().map(|&t| (t, g(t))).collect();
    if samples
        .iter()
        .all(|s| s.1.is_none_or(|v| v.abs() <= tolerance && on(s.0)))
        && samples.iter().filter(|s| s.1.is_some()).count() > samples.len() / 2
    {
        return CurveMeets::Along;
    }
    let samples = refined(curve, surface, samples, &g);
    let n = samples.len() - 1;
    let at = |k: usize| samples[k].0;
    let bisect = |mut a: f64, mut b: f64, fa: f64| -> f64 {
        for _ in 0..100 {
            let m = 0.5 * (a + b);
            if m <= a.min(b) || m >= a.max(b) {
                break;
            }
            match g(m) {
                Some(fm) if (fm < 0.0) == (fa < 0.0) => a = m,
                _ => b = m,
            }
        }
        0.5 * (a + b)
    };
    let mut roots: Vec<f64> = Vec::new();
    for w in samples.windows(2) {
        if let ((a, Some(fa)), (b, Some(fb))) = (w[0], w[1])
            && (fa < 0.0) != (fb < 0.0)
        {
            roots.push(bisect(a, b, fa));
        }
    }
    // Close approaches between crossings: a touch, or two crossings between two samples.
    for k in 0..=n {
        let Some(f) = samples[k].1 else { continue };
        let side = if f < 0.0 { -1.0 } else { 1.0 };
        let before = k.checked_sub(1).and_then(|j| samples[j].1);
        let after = samples.get(k + 1).and_then(|s| s.1);
        let least = |o: Option<f64>| o.is_none_or(|v| v * side >= f * side);
        if !(least(before) && least(after)) {
            continue;
        }
        let (mut a, mut b) = (at(k.saturating_sub(1)), at((k + 1).min(n)));
        let h = |t: f64| g(t).map_or(f64::INFINITY, |v| v * side);
        // Golden-section search for the least signed distance.
        let ratio = 0.618_033_988_749_894_9;
        let (mut c, mut d) = (b - (b - a) * ratio, a + (b - a) * ratio);
        let (mut fc, mut fd) = (h(c), h(d));
        for _ in 0..80 {
            if fc < fd {
                (b, d, fd) = (d, c, fc);
                c = b - (b - a) * ratio;
                fc = h(c);
            } else {
                (a, c, fc) = (c, d, fd);
                d = a + (b - a) * ratio;
                fd = h(d);
            }
        }
        let mut t = 0.5 * (a + b);
        for end in [range.start, range.end, at(k)] {
            if h(end) <= h(t) {
                t = end;
            }
        }
        let v = h(t);
        if v < 0.0 {
            for end in [at(k.saturating_sub(1)), at((k + 1).min(n))] {
                if h(end).is_finite() && h(end) >= 0.0 {
                    roots.push(bisect(t, end, v * side));
                }
            }
        } else if v <= tolerance {
            roots.push(t);
        }
    }
    roots.retain(|&t| on(t));
    roots.sort_by(f64::total_cmp);
    let mut out: Vec<f64> = Vec::new();
    for t in roots {
        let new = out
            .last()
            .is_none_or(|&l| match (curve.evaluate(l, 0), curve.evaluate(t, 0)) {
                (Ok(p), Ok(q)) => p.point.distance_to(q.point) > 1e-9,
                _ => true,
            });
        if new {
            out.push(t);
        }
    }
    CurveMeets::At(out)
}

/// Parameters along a range to sample a curve at: evenly over it, or over every stretch
/// between two knots of a spline, which can hold a bend of its own.
#[must_use]
pub fn even_samples(curve: &Curve3D, range: Interval) -> Vec<f64> {
    let over = |a: f64, b: f64, n: usize| (0..n).map(move |k| a + (b - a) * k as f64 / n as f64);
    let mut out: Vec<f64> = match curve {
        Curve3D::Nurbs(c) => {
            let mut stops: Vec<f64> = c
                .knots()
                .iter()
                .copied()
                .filter(|&k| k > range.start && k < range.end)
                .collect();
            stops.push(range.start);
            stops.push(range.end);
            stops.sort_by(f64::total_cmp);
            stops.dedup_by(|a, b| (*a - *b).abs() <= 1e-12 * range.length());
            let each = (64 / stops.len().max(1)).max(4);
            stops
                .windows(2)
                .flat_map(|w| over(w[0], w[1], each))
                .collect()
        }
        Curve3D::Polyline(_) => over(range.start, range.end, 512).collect(),
        _ => over(range.start, range.end, 64).collect(),
    };
    out.push(range.end);
    out
}

/// The shortest stretch of curve (cm) looked into for a crossing its ends do not show.
const SHORTEST: f64 = 1e-3;

/// More samples wherever the curve could reach the surface between two of them: a stretch no
/// longer than the distances of its two ends from the surface together cannot.
fn refined(
    curve: &Curve3D,
    surface: &Surface,
    samples: Vec<(f64, Option<f64>)>,
    g: &dyn Fn(f64) -> Option<f64>,
) -> Vec<(f64, Option<f64>)> {
    let place = |t: f64| curve.evaluate(t, 0).ok().map(|d| d.point);
    // The offset is a distance, but for the stretch of an elliptical section.
    let least = core_of(surface).map_or(1.0, |c| c.a.min(c.b) / c.a.max(c.b));
    let far = |v: Option<f64>| v.map_or(0.0, |v| v.abs() * least);
    let mut out: Vec<(f64, Option<f64>)> = Vec::with_capacity(samples.len());
    for w in samples.windows(2) {
        out.push(w[0]);
        let (Some(p), Some(q)) = (place(w[0].0), place(w[1].0)) else {
            continue;
        };
        let mut left = vec![(w[0], p, w[1], q)];
        while let Some((a, p, b, q)) = left.pop() {
            // A little over the chord, for the bulge between two samples.
            let long = 1.2 * p.distance_to(q);
            let t = 0.5 * (a.0 + b.0);
            let mid = place(t);
            let long = long.max(mid.map_or(0.0, |m| 1.05 * (m.distance_to(p) + m.distance_to(q))));
            if long <= SHORTEST || far(a.1) + far(b.1) > long || out.len() > 200_000 {
                if a.0 != w[0].0 {
                    out.push(a);
                }
                continue;
            }
            let Some(m) = mid else { continue };
            let c = (t, g(t));
            left.push((c, m, b, q));
            left.push((a, p, c, m));
        }
    }
    out.extend(samples.last());
    out
}

// ----- exact curves -----

/// The parameters of an infinite line inside the box.
fn line_in_box(o: Point3, d: Vector3, b: &BoundingBox3) -> Option<(f64, f64)> {
    let (mut lo, mut hi) = (f64::NEG_INFINITY, f64::INFINITY);
    for (o, d, a, z) in [
        (o.x, d.x, b.min.x, b.max.x),
        (o.y, d.y, b.min.y, b.max.y),
        (o.z, d.z, b.min.z, b.max.z),
    ] {
        if d.abs() < 1e-300 {
            if o < a || o > z {
                return None;
            }
            continue;
        }
        let (s, t) = ((a - o) / d, (z - o) / d);
        lo = lo.max(s.min(t));
        hi = hi.min(s.max(t));
    }
    (hi > lo && lo.is_finite() && hi.is_finite()).then_some((lo, hi))
}

/// A line cut to the box; any other curve whole.
fn clip(curve: Curve3D, region: &BoundingBox3) -> Option<Curve3D> {
    let Curve3D::InfiniteLine(l) = &curve else {
        return Some(curve);
    };
    let (o, d) = l.get_data();
    let d = d.try_normalized()?;
    let (a, b) = line_in_box(o, d, region)?;
    Line3D::create(o + d * a, o + d * b).ok().map(Curve3D::Line)
}

/// A plane's sections by lines, circles and ellipses, cut to the region; `None` where the
/// section is of another kind.
fn plane_sections(
    plane: &Plane,
    other: &Surface,
    region: &BoundingBox3,
) -> Result<Option<Vec<Curve3D>>, GeomError> {
    if matches!(other, Surface::Nurbs(_)) {
        return Ok(None);
    }
    if let Surface::Torus(t) = other {
        // Only the sections by circles are analytic; anything else is marched.
        let axis = t.axis().normalized();
        let n = plane.unit_normal();
        let square = n.cross(axis).length() <= 1e-12;
        let through = n.dot(axis).abs() <= 1e-12 && plane.distance_to(t.origin()) <= 1e-10;
        let tilt = (n - axis * n.dot(axis)).length() - t.minor_radius() / t.major_radius();
        let bitangent = plane.distance_to(t.origin()) <= 1e-10 && tilt.abs() <= 1e-12;
        if !(square || through || bitangent) {
            return Ok(None);
        }
    }
    let hits = match plane.intersect_with_surface(other) {
        Ok(h) => h,
        Err(GeomError::NullCollectionItem) => return Ok(Some(Vec::new())),
        Err(e) => return Err(e),
    };
    let mut out = Vec::new();
    for h in hits.as_slice() {
        match h {
            // An open section of a cone runs out to the edge of the world, too long to
            // measure on: it is marched inside the region instead.
            SurfaceIntersection::Curve(Curve3D::Nurbs(_)) => return Ok(None),
            SurfaceIntersection::Curve(c) => out.extend(clip(c.clone(), region)),
            SurfaceIntersection::Point(_) => {}
        }
    }
    // A plane through an apex also cuts the nappe the cone does not have.
    if matches!(other, Surface::Cone(_) | Surface::EllipticalCone(_)) {
        out = out.into_iter().flat_map(|c| one_nappe(c, other)).collect();
    }
    Ok(Some(out))
}

/// The part of a line through a cone's apex that lies on the cone's own nappe.
fn one_nappe(curve: Curve3D, cone: &Surface) -> Option<Curve3D> {
    let Curve3D::Line(l) = &curve else {
        return Some(curve);
    };
    let core = core_of(cone)?;
    if !core.is_cone() {
        return Some(curve);
    }
    let apex = core
        .frame
        .world_point(Vector3::new(0.0, 0.0, core.apex_v()));
    let (a, b) = (l.start_point(), l.end_point());
    let open = core.frame.vector_to_world(Vector3::new(0.0, 0.0, core.ka));
    match ((a - apex).dot(open) > 0.0, (b - apex).dot(open) > 0.0) {
        (true, true) => Some(curve),
        (true, false) => Line3D::create(a, apex).ok().map(Curve3D::Line),
        (false, true) => Line3D::create(apex, b).ok().map(Curve3D::Line),
        (false, false) => None,
    }
}

/// The half of a meridian section a surface of revolution about an axis is swept from.
#[derive(Clone, Copy)]
enum Meridian {
    /// `ρ = r + k·h`.
    Line { r: f64, k: f64 },
    /// The circle about `(ρ, h)`.
    Circle { rho: f64, h: f64, r: f64 },
}

/// The surface's section about the axis through `o` along the unit `d`, when it is a
/// surface of revolution about it.
fn meridian(s: &Surface, o: Point3, d: Vector3) -> Option<Meridian> {
    let on_axis = |p: Point3| (p - o).cross(d).length() <= SAME;
    match s {
        Surface::Sphere(s) => on_axis(s.origin()).then(|| Meridian::Circle {
            rho: 0.0,
            h: (s.origin() - o).dot(d),
            r: s.radius(),
        }),
        Surface::Torus(t) => {
            let (c, axis, major, minor) = t.get_data();
            (axis.normalized().cross(d).length() <= SAME && on_axis(c)).then(|| Meridian::Circle {
                rho: major,
                h: (c - o).dot(d),
                r: minor,
            })
        }
        Surface::Cylinder(_) | Surface::Cone(_) => {
            let core = core_of(s)?;
            let z = core.frame.z;
            if z.cross(d).length() > SAME || !on_axis(core.frame.origin) {
                return None;
            }
            let k = core.ka * z.dot(d).signum();
            let h = (core.frame.origin - o).dot(d);
            Some(Meridian::Line {
                r: core.a - k * h,
                k,
            })
        }
        _ => None,
    }
}

/// The points `(ρ, h)` two meridian sections share (a touch within the tolerance included);
/// `None` when they are the same section.
fn meridian_points(a: Meridian, b: Meridian) -> Option<Vec<(f64, f64)>> {
    use Meridian::{Circle, Line};
    let line_circle = |r: f64, k: f64, rho: f64, h: f64, rr: f64| {
        // Foot of the centre on the line, then along it.
        let len = k.hypot(1.0);
        let (ur, uh) = (k / len, 1.0 / len);
        let along = (rho - r) * ur + h * uh;
        let foot = (r + ur * along, uh * along);
        let off = (rho - foot.0).hypot(h - foot.1);
        if off > rr + ON {
            return Vec::new();
        }
        let half = (rr * rr - off * off).max(0.0).sqrt();
        if rr - off <= ON {
            return vec![foot];
        }
        vec![
            (foot.0 - ur * half, foot.1 - uh * half),
            (foot.0 + ur * half, foot.1 + uh * half),
        ]
    };
    Some(match (a, b) {
        (Line { r: r1, k: k1 }, Line { r: r2, k: k2 }) => {
            if (k1 - k2).abs() <= 1e-12 {
                if (r1 - r2).abs() <= ON {
                    return None;
                }
                Vec::new()
            } else {
                let h = (r2 - r1) / (k1 - k2);
                vec![(r1 + k1 * h, h)]
            }
        }
        (Line { r, k }, Circle { rho, h, r: rr }) | (Circle { rho, h, r: rr }, Line { r, k }) => {
            line_circle(r, k, rho, h, rr)
        }
        (
            Circle {
                rho: p1,
                h: h1,
                r: r1,
            },
            Circle {
                rho: p2,
                h: h2,
                r: r2,
            },
        ) => {
            let (dx, dy) = (p2 - p1, h2 - h1);
            let d = dx.hypot(dy);
            if d <= ON {
                if (r1 - r2).abs() <= ON {
                    return None;
                }
                return Some(Vec::new());
            }
            if d > r1 + r2 + ON || d < (r1 - r2).abs() - ON {
                return Some(Vec::new());
            }
            let along = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
            let half = (r1 * r1 - along * along).max(0.0).sqrt();
            let m = (p1 + dx * along / d, h1 + dy * along / d);
            if (r1 + r2 - d).abs() <= ON || (d - (r1 - r2).abs()).abs() <= ON {
                vec![m]
            } else {
                vec![
                    (m.0 - dy * half / d, m.1 + dx * half / d),
                    (m.0 + dy * half / d, m.1 - dx * half / d),
                ]
            }
        }
    })
}

/// The curves two surfaces of revolution about one axis share: circles about it.
fn coaxial(a: &Surface, b: &Surface) -> Option<Vec<Curve3D>> {
    let axis_of = |s: &Surface| match s {
        Surface::Cylinder(_) | Surface::Cone(_) => core_of(s).map(|c| (c.frame.origin, c.frame.z)),
        Surface::Torus(t) => Some((t.origin(), t.axis().normalized())),
        _ => None,
    };
    let (o, d) = match (axis_of(a).or_else(|| axis_of(b)), a, b) {
        (Some(axis), _, _) => axis,
        (None, Surface::Sphere(p), Surface::Sphere(q)) => {
            let w = q.origin() - p.origin();
            match w.try_normalized() {
                Some(d) if w.length() > SAME => (p.origin(), d),
                _ => return Some(Vec::new()),
            }
        }
        _ => return None,
    };
    let points = meridian_points(meridian(a, o, d)?, meridian(b, o, d)?).unwrap_or_default();
    Some(
        points
            .into_iter()
            .filter(|p| p.0 > 1e-6)
            .filter_map(|(rho, h)| {
                Circle3D::create_proper(o + d * h, d, rho)
                    .ok()
                    .map(Curve3D::Circle)
            })
            .collect(),
    )
}

/// The cross-section of a ruled surface at height `z` along its axis.
fn cross_section(core: &RuledCore, z: f64) -> Option<Curve3D> {
    let f = &core.frame;
    let w = 1.0 + core.ka * z / core.a;
    let c = f.world_point(Vector3::new(0.0, 0.0, z));
    if core.is_circular() {
        Circle3D::create_proper(c, f.z, core.a * w)
            .ok()
            .map(Curve3D::Circle)
    } else {
        Ellipse3D::create_proper(c, f.z, f.x, core.a * w, core.b * w)
            .ok()
            .map(Curve3D::Ellipse)
    }
}

/// The lines two cylinders with parallel axes, or two cones with one apex, share.
fn shared_rulings(a: &Surface, b: &Surface, region: &BoundingBox3) -> Option<Vec<Curve3D>> {
    let (ca, cb) = (core_of(a)?, core_of(b)?);
    if ca.is_degenerate() || cb.is_degenerate() || ca.is_cone() != cb.is_cone() {
        return None;
    }
    let (section, apex) = if ca.is_cone() {
        let tip = |c: &RuledCore| c.frame.world_point(Vector3::new(0.0, 0.0, c.apex_v()));
        if tip(ca).distance_to(tip(cb)) > SAME {
            return None;
        }
        (cross_section(ca, 0.0)?, Some(tip(ca)))
    } else {
        if ca.frame.z.cross(cb.frame.z).length() > 1e-12 {
            return None;
        }
        (cross_section(ca, 0.0)?, None)
    };
    let CurveMeets::At(params) = curve_meets_surface(&section, section.parameter_range(), b, ON)
    else {
        return Some(Vec::new());
    };
    Some(
        params
            .into_iter()
            .filter_map(|t| {
                let p = section.evaluate(t, 0).ok()?.point;
                let (o, d) = match apex {
                    Some(tip) => (tip, (p - tip).try_normalized()?),
                    None => (p, ca.frame.z),
                };
                let (mut lo, hi) = line_in_box(o, d, region)?;
                if apex.is_some() {
                    lo = lo.max(0.0);
                }
                (hi > lo).then_some(())?;
                Line3D::create(o + d * lo, o + d * hi)
                    .ok()
                    .map(Curve3D::Line)
            })
            .collect(),
    )
}

/// The conics two circular cylinders or cones around one inscribed sphere share: they lie
/// in two planes.
fn common_sphere(
    a: &Surface,
    b: &Surface,
    region: &BoundingBox3,
) -> Result<Option<Vec<Curve3D>>, GeomError> {
    let (Some(ca), Some(cb)) = (core_of(a), core_of(b)) else {
        return Ok(None);
    };
    if !(ca.is_circular() && cb.is_circular()) {
        return Ok(None);
    }
    let (oa, da, ob, db) = (ca.frame.origin, ca.frame.z, cb.frame.origin, cb.frame.z);
    let n = da.cross(db);
    let nn = n.length_squared();
    if nn < 1e-16 {
        return Ok(None);
    }
    let w = ob - oa;
    if (w.dot(n) / nn.sqrt()).abs() > SAME {
        return Ok(None);
    }
    let center = oa + da * (w.cross(db).dot(n) / nn);
    // |x|² − ρ² = λ·(x·axis − c)² about the centre: the sphere's radius, λ and c.
    let form = |c: &RuledCore| {
        let z = c.frame.local_point(center).z;
        if c.is_cone() {
            let s = c.apex_v() - z;
            let (sin2, cos2) = (c.sin_h * c.sin_h, c.cos_h * c.cos_h);
            (s.abs() * sin2.sqrt(), 1.0 / cos2, s * sin2)
        } else {
            (c.a, 1.0, 0.0)
        }
    };
    let ((ra, la, pa), (rb, lb, pb)) = (form(ca), form(cb));
    if (ra - rb).abs() > SAME {
        return Ok(None);
    }
    let mut out = Vec::new();
    for sign in [1.0, -1.0] {
        let normal = da * la.sqrt() - db * (sign * lb.sqrt());
        let offset = la.sqrt() * pa - sign * lb.sqrt() * pb;
        let len = normal.length();
        if len < 1e-12 {
            continue;
        }
        let plane = Plane::create(center + normal * (offset / (len * len)), normal / len)?;
        let Some(sections) = plane_sections(&plane, a, region)? else {
            return Ok(None);
        };
        for c in sections {
            // Only the nappe `b` has.
            let r = c.parameter_range();
            let on = (0..=8).all(|k| {
                c.evaluate(r.start + r.length() * f64::from(k) / 8.0, 0)
                    .ok()
                    .is_some_and(|d| b.distance_to(d.point) <= 1e-6)
            });
            if on {
                out.push(c);
            }
        }
    }
    Ok(Some(out))
}

/// The intersection as exact curves, for the pairs that have them.
fn exact(
    a: &Surface,
    b: &Surface,
    region: &BoundingBox3,
) -> Result<Option<Vec<Curve3D>>, GeomError> {
    if a.is_degenerate_ruled() || b.is_degenerate_ruled() {
        return Ok(Some(Vec::new()));
    }
    if let Surface::Plane(p) = a {
        return plane_sections(p, b, region);
    }
    if let Surface::Plane(p) = b {
        return plane_sections(p, a, region);
    }
    if let Some(c) = coaxial(a, b) {
        return Ok(Some(c));
    }
    if let Some(c) = shared_rulings(a, b, region) {
        return Ok(Some(c));
    }
    common_sphere(a, b, region)
}

// ----- marched curves -----

/// The change of a surface's normal across a knot line that makes it a fold (radians).
const FOLD: f64 = 1e-4;

/// A spline surface cut at the knot lines it is folded along; any other surface whole.
fn smooth_parts(s: &Surface) -> Result<Vec<Surface>, GeomError> {
    let Surface::Nurbs(n) = s else {
        return Ok(vec![s.clone()]);
    };
    let (ur, vr) = (n.u_range(), n.v_range());
    let inner = |knots: &[f64], r: Interval| -> Vec<(f64, usize)> {
        let mut out: Vec<(f64, usize)> = Vec::new();
        for &k in knots.iter().filter(|&&k| k > r.start && k < r.end) {
            match out.last_mut() {
                Some(l) if (l.0 - k).abs() <= 1e-12 * r.length() => l.1 += 1,
                _ => out.push((k, 1)),
            }
        }
        out
    };
    let (us, vs) = (
        inner(n.evaluation_knots_u(), ur),
        inner(n.evaluation_knots_v(), vr),
    );
    let stops = |ks: &[(f64, usize)], r: Interval| -> Vec<f64> {
        let mut out = vec![r.start];
        out.extend(ks.iter().map(|k| k.0));
        out.push(r.end);
        out
    };
    // The knots of one direction the normal jumps at somewhere along the other.
    let folds = |along_u: bool| -> Vec<f64> {
        let (ks, degree, r, across) = if along_u {
            (&us, n.degree_u(), ur, stops(&vs, vr))
        } else {
            (&vs, n.degree_v(), vr, stops(&us, ur))
        };
        let at = stops(ks, r);
        let normal = |k: f64, o: f64| {
            let uv = if along_u {
                Point2::new(k, o)
            } else {
                Point2::new(o, k)
            };
            s.normal_at_parameter(uv).ok()
        };
        ks.iter()
            .enumerate()
            .filter(|(_, k)| k.1 >= degree)
            .filter(|(i, k)| {
                let step = 1e-7 * (at[i + 1] - at[*i]).min(at[i + 2] - at[i + 1]);
                across.windows(2).any(|w| {
                    (0..=8).any(|j| {
                        let o = w[0] + (w[1] - w[0]) * (0.02 + 0.12 * f64::from(j));
                        match (normal(k.0 - step, o), normal(k.0 + step, o)) {
                            (Some(a), Some(b)) => a.cross(b).length() > FOLD || a.dot(b) < 0.0,
                            _ => false,
                        }
                    })
                })
            })
            .map(|(_, k)| k.0)
            .collect()
    };
    let bounds = |r: Interval, folds: Vec<f64>| {
        let mut out = vec![r.start];
        out.extend(folds);
        out.push(r.end);
        out
    };
    let (us, vs) = (bounds(ur, folds(true)), bounds(vr, folds(false)));
    if us.len() == 2 && vs.len() == 2 {
        return Ok(vec![s.clone()]);
    }
    let mut out = Vec::new();
    for u in us.windows(2) {
        for v in vs.windows(2) {
            let part = n.extract(u[0], u[1], v[0], v[1]).map_err(|_| LOST)?;
            out.push(Surface::Nurbs(part));
        }
    }
    Ok(out)
}

const LOST: GeomError =
    GeomError::InternalValidation("the intersection of two surfaces could not be followed");

/// How far a point may lie beyond a bounded patch and still be on it.
const PATCH_EDGE: f64 = 1e-9;

struct Pair<'a> {
    a: &'a Surface,
    b: &'a Surface,
    region: &'a BoundingBox3,
    scale: f64,
}

impl Pair<'_> {
    fn normals(&self, p: Point3) -> Option<(Vector3, Vector3)> {
        Some((self.a.offset_of(p)?.normal, self.b.offset_of(p)?.normal))
    }

    /// The unit direction of the intersection at `p`, and the sine of the surfaces' angle.
    fn tangent(&self, p: Point3) -> Option<(Vector3, f64)> {
        let (na, nb) = self.normals(p)?;
        let t = na.cross(nb);
        let s = t.length();
        (s > 1e-9).then(|| (t / s, s))
    }

    /// The point of the intersection in the plane through `target` across `t`.
    fn project(&self, target: Point3, t: Option<Vector3>) -> Option<Point3> {
        let mut p = target;
        for _ in 0..40 {
            let (fa, fb) = (self.a.offset_of(p)?, self.b.offset_of(p)?);
            let (na, nb) = (fa.normal, fb.normal);
            let (t, g) = match t {
                Some(t) => (t, (p - target).dot(t)),
                None => (na.cross(nb).try_normalized()?, 0.0),
            };
            let det = na.dot(nb.cross(t));
            if det.abs() < 1e-9 {
                return None;
            }
            let step =
                (nb.cross(t) * -fa.distance + t.cross(na) * -fb.distance + na.cross(nb) * -g) / det;
            if step.length().is_nan() || step.length() > self.scale {
                return None;
            }
            p += step;
            if step.length() <= 1e-14 * (1.0 + p.as_vector().length()) {
                break;
            }
        }
        let (fa, fb) = (self.a.offset_of(p)?, self.b.offset_of(p)?);
        (fa.distance.abs() <= ON && fb.distance.abs() <= ON).then_some(p)
    }

    /// Whether `p` lies on both patches and in the region.
    fn inside(&self, p: Point3) -> bool {
        let on = |s: &Surface| s.offset_of(p).is_some_and(|o| o.beyond <= PATCH_EDGE);
        self.region.contains(p) && on(self.a) && on(self.b)
    }

    /// Whether the surfaces go through one another at a point they share at a slight angle,
    /// or only touch: a little to either side along one of them the other lies to different
    /// sides of it, or to one. The step grows until the other is clearly off; surfaces that
    /// cross less deep than that and part again touch as far as anyone can tell.
    fn crosses(&self, p: Point3) -> bool {
        let Some((t, _)) = self.tangent(p) else {
            return false;
        };
        let Some(n) = self.a.offset_of(p).map(|o| o.normal) else {
            return false;
        };
        let aside = n.cross(t).normalized();
        let height = |h: f64| -> Option<f64> {
            let mut q = p + aside * h;
            for _ in 0..10 {
                let o = self.a.offset_of(q)?;
                q -= o.normal * o.distance;
                if o.distance.abs() <= 1e-14 {
                    break;
                }
            }
            Some(self.b.offset_of(q)?.distance)
        };
        let mut h = CLEAR;
        while h <= 0.1 * self.scale {
            let (Some(l), Some(r)) = (height(-h), height(h)) else {
                return false;
            };
            if l.abs() > CLEAR || r.abs() > CLEAR {
                return (l < 0.0) != (r < 0.0);
            }
            h *= 2.0;
        }
        false
    }

    /// The point near `p` where the surfaces touch while meeting (branches of the
    /// intersection cross there), by Gauss–Newton on both distances and the difference of
    /// the normals; or an apex of one lying on the other.
    fn meeting(&self, p: Point3, reach: f64) -> Option<Point3> {
        for (s, o) in [(self.a, self.b), (self.b, self.a)] {
            if let Some(core) = core_of(s)
                && core.is_cone()
            {
                let tip = core
                    .frame
                    .world_point(Vector3::new(0.0, 0.0, core.apex_v()));
                if tip.distance_to(p) <= reach
                    && o.offset_of(tip).is_some_and(|f| f.distance.abs() <= ON)
                {
                    return Some(tip);
                }
            }
        }
        let (na, nb) = self.normals(p)?;
        let sense = na.dot(nb).signum();
        let residual = |q: Point3| -> Option<[f64; 5]> {
            let (fa, fb) = (self.a.offset_of(q)?, self.b.offset_of(q)?);
            let d = fa.normal - fb.normal * sense;
            Some([fa.distance, fb.distance, d.x, d.y, d.z])
        };
        let mut q = p;
        for _ in 0..30 {
            let r = residual(q)?;
            let h = 1e-6 * self.scale.min(1.0);
            let mut jac = [[0.0; 3]; 5];
            for (c, e) in [Vector3::X, Vector3::Y, Vector3::Z].into_iter().enumerate() {
                let (u, v) = (residual(q + e * h)?, residual(q - e * h)?);
                for k in 0..5 {
                    jac[k][c] = (u[k] - v[k]) / (2.0 * h);
                }
            }
            let mut m = [[0.0; 3]; 3];
            let mut g = [0.0; 3];
            for k in 0..5 {
                for i in 0..3 {
                    g[i] -= jac[k][i] * r[k];
                    for j in 0..3 {
                        m[i][j] += jac[k][i] * jac[k][j];
                    }
                }
            }
            let col = |i: usize| Vector3::new(m[0][i], m[1][i], m[2][i]);
            let (c0, c1, c2) = (col(0), col(1), col(2));
            let rhs = Vector3::new(g[0], g[1], g[2]);
            let det = c0.dot(c1.cross(c2));
            if det.abs() < 1e-300 {
                return None;
            }
            let step = Vector3::new(
                rhs.dot(c1.cross(c2)) / det,
                c0.dot(rhs.cross(c2)) / det,
                c0.dot(c1.cross(rhs)) / det,
            );
            if step.length().is_nan() || step.length() > reach {
                return None;
            }
            q += step;
            if q.distance_to(p) > reach {
                return None;
            }
            if step.length() <= 1e-12 * (1.0 + q.as_vector().length()) {
                break;
            }
        }
        let r = residual(q)?;
        (r[0].abs() <= 1e-8 && r[1].abs() <= 1e-8 && r[2].abs() + r[3].abs() + r[4].abs() <= 1e-6)
            .then_some(q)
    }
}

/// Follows the intersection from `start` along `sign` times its direction; `true` when it
/// came back to the start.
fn march(pair: &Pair<'_>, start: Point3, sign: f64) -> Result<(Vec<Point3>, bool), GeomError> {
    let h_max = pair.scale * 0.05;
    let h_min = pair.scale * 1e-10;
    let mut h = h_max * 0.02;
    let mut pts = vec![start];
    let (t0, _) = pair.tangent(start).ok_or(LOST)?;
    let mut dir = t0 * sign;
    let mut cur = start;
    let mut travelled = 0.0;
    loop {
        if pts.len() > 100_000 {
            return Err(LOST);
        }
        let to_start = start - cur;
        let along = to_start.dot(dir);
        if travelled > 4.0 * h
            && along > 0.0
            && along <= 1.5 * h
            && (to_start - dir * along).length() <= 0.25 * h
            && dir.dot(t0 * sign) > 0.5
        {
            return Ok((pts, true));
        }
        // Near a meeting of branches the curve ends at it.
        if pair.tangent(cur).is_none_or(|(_, s)| s < NEARLY_TANGENT)
            && let Some(m) = pair.meeting(cur, (4.0 * h).max(0.02 * pair.scale))
        {
            let d = m - cur;
            if d.length() <= 1e-9 {
                return Ok((pts, false));
            }
            if d.dot(dir) > 0.8 * d.length() && d.length() <= (1e-3 * pair.scale).max(h_min) {
                pts.push(m);
                return Ok((pts, false));
            }
            if d.dot(dir) > 0.0 {
                h = h.min(0.5 * d.length());
            }
        }
        let next = loop {
            if h < h_min {
                return match pair.meeting(cur, 1e-3 * pair.scale) {
                    Some(m) => {
                        if m.distance_to(cur) > 1e-12 {
                            pts.push(m);
                        }
                        Ok((pts, false))
                    }
                    None => Err(LOST),
                };
            }
            let target = cur + dir * h;
            if let Some(q) = pair.project(target, Some(dir))
                && q.distance_to(target) <= 0.5 * h
                && let Some((t, _)) = pair.tangent(q)
            {
                // Past a meeting of branches the direction jumps over to its opposite.
                let t = if t.dot(dir) < 0.0 { -t } else { t };
                if t.dot(dir) >= MAX_TURN.cos() {
                    // Where the surfaces lean together between the two points the step has
                    // gone over a meeting, or across to another branch passing close by.
                    let sine = |p: Point3| pair.tangent(p).map_or(0.0, |t| t.1);
                    let (mid, least) = [0.25, 0.5, 0.75]
                        .map(|f| cur + (q - cur) * f)
                        .map(|p| (p, sine(p)))
                        .into_iter()
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .unwrap_or((cur, 0.0));
                    let (a, b) = (sine(cur), sine(q));
                    if least >= 0.6 * a.min(b) && a.min(b) >= 0.4 * a.max(b) {
                        break (q, t);
                    }
                    if let Some(m) = pair.meeting(mid, h) {
                        if m.distance_to(cur) > 1e-9 {
                            pts.push(m);
                        }
                        return Ok((pts, false));
                    }
                }
            }
            h *= 0.5;
        };
        let (q, t) = next;
        if !pair.inside(q) {
            // The last point on both patches and in the region.
            let (mut lo, mut hi) = (0.0, h);
            let mut last = cur;
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                match pair.project(cur + dir * mid, Some(dir)) {
                    Some(p) if pair.inside(p) => {
                        lo = mid;
                        last = p;
                    }
                    _ => hi = mid,
                }
            }
            if last.distance_to(cur) > 1e-9 {
                pts.push(last);
            }
            return Ok((pts, false));
        }
        travelled += q.distance_to(cur);
        pts.push(q);
        cur = q;
        dir = t;
        h = (h * 1.5).min(h_max);
    }
}

/// The spline through the marched points, refined until it is within [`FIT`] of the
/// intersection.
fn fit(pair: &Pair<'_>, mut pts: Vec<Point3>, closed: bool) -> Result<NurbsCurve3, GeomError> {
    for _ in 0..40 {
        let n = pts.len();
        let mut tangents: Vec<Option<Vector3>> =
            pts.iter().map(|&p| pair.tangent(p).map(|t| t.0)).collect();
        for i in 0..n {
            let chord = if i + 1 < n {
                pts[i + 1] - pts[i]
            } else if closed {
                pts[0] - pts[i]
            } else {
                pts[i] - pts[i - 1]
            };
            if let Some(t) = &mut tangents[i]
                && t.dot(chord) < 0.0
            {
                *t = -*t;
            }
        }
        // At a meeting of branches the direction follows from the neighbour's: the chord
        // of an arc turns half as far as its tangent.
        for (i, j) in [(0, 1), (n - 1, n - 2)] {
            if tangents[i].is_none() {
                let chord = if i < j {
                    pts[j] - pts[i]
                } else {
                    pts[i] - pts[j]
                }
                .normalized();
                let t = tangents[j].unwrap_or(chord);
                tangents[i] = Some((chord * (2.0 * chord.dot(t)) - t).normalized());
            }
        }
        // Where the surfaces all but touch along the way, between its neighbours'.
        for i in 1..n.saturating_sub(1) {
            if tangents[i].is_none() {
                tangents[i] = (pts[i + 1] - pts[i - 1]).try_normalized();
            }
        }
        let tangents: Vec<Vector3> = tangents.into_iter().collect::<Option<_>>().ok_or(LOST)?;
        let curve = hermite(&pts, &tangents, closed).ok_or(LOST)?;
        let segs = if closed { n } else { n - 1 };
        let mut inserts = Vec::new();
        for i in 0..segs {
            let (t0, t1) = (curve.knots()[3 + 3 * i], curve.knots()[6 + 3 * i]);
            if t1 - t0 <= 1e-6 {
                continue;
            }
            let mut worst: f64 = 0.0;
            let mut mid = None;
            for f in [0.25, 0.5, 0.75] {
                let d = curve.evaluate(t0 + (t1 - t0) * f, 1).map_err(|_| LOST)?;
                let q = pair.project(d.point, d.d1.try_normalized()).ok_or(LOST)?;
                worst = worst.max(q.distance_to(d.point));
                if f == 0.5 {
                    mid = Some(q);
                }
            }
            if worst > FIT
                && let Some(m) = mid
            {
                inserts.push((i + 1, m));
            }
        }
        if inserts.is_empty() {
            return Ok(curve);
        }
        for (i, p) in inserts.into_iter().rev() {
            pts.insert(i, p);
        }
    }
    Err(LOST)
}

/// The exact conic a marched curve of two quadrics runs along, when it is planar.
fn planar_conic(
    a: &Surface,
    curve: &NurbsCurve3,
    region: &BoundingBox3,
) -> Result<Option<Curve3D>, GeomError> {
    let r = curve.parameter_range();
    let at = |f: f64| curve.point_at(r.start + r.length() * f).map_err(|_| LOST);
    let samples: Vec<Point3> = (0..=24)
        .map(|k| at(f64::from(k) / 24.0))
        .collect::<Result<_, _>>()?;
    let o = samples[0];
    // The widest triangle's plane.
    let mut n = Vector3::new(0.0, 0.0, 0.0);
    for i in 1..samples.len() {
        for j in i + 1..samples.len() {
            let m = (samples[i] - o).cross(samples[j] - o);
            if m.length() > n.length() {
                n = m;
            }
        }
    }
    let Some(n) = n.try_normalized() else {
        return Ok(None);
    };
    if samples.iter().any(|&p| (p - o).dot(n).abs() > 2.0 * FIT) {
        return Ok(None);
    }
    let plane = Plane::create(o, n)?;
    for c in plane_sections(&plane, a, region)?.unwrap_or_default() {
        let range = c.parameter_range();
        let near = |p: Point3| {
            c.parameter_at_point(p).ok().is_some_and(|t| {
                c.evaluate(t.clamp(range.start, range.end), 0)
                    .is_ok_and(|d| d.point.distance_to(p) <= 1e-6)
            })
        };
        if samples.iter().all(|&p| near(p)) {
            return Ok(Some(c));
        }
    }
    Ok(None)
}

/// The part of `s`'s parameter plane that can lie in the region.
fn patch(s: &Surface, region: &BoundingBox3) -> Option<(Interval, Interval)> {
    let (mut u, v) = (s.u_range(), s.v_range());
    if !u.is_bounded() {
        let core = core_of(s)?;
        let scale = core.a * core.cos_h.abs();
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..8 {
            let c = Point3::new(
                if i & 1 == 0 {
                    region.min.x
                } else {
                    region.max.x
                },
                if i & 2 == 0 {
                    region.min.y
                } else {
                    region.max.y
                },
                if i & 4 == 0 {
                    region.min.z
                } else {
                    region.max.z
                },
            );
            let z = core.frame.local_point(c).z / scale;
            lo = lo.min(z);
            hi = hi.max(z);
        }
        u = Interval::new(lo.max(u.start), hi.min(u.end));
        if u.start >= u.end {
            return None;
        }
    }
    (u.is_bounded() && v.is_bounded()).then_some((u, v))
}

/// Points of the intersection where a grid over `g` changes sides of `f`.
fn grid_seeds(pair: &Pair<'_>, g: &Surface, f: &Surface) -> Vec<Point3> {
    let Some((ur, vr)) = patch(g, pair.region) else {
        return Vec::new();
    };
    let point = |uv: Point2| {
        g.evaluate(uv, 0)
            .ok()
            .map(|d| d.point)
            .filter(|p| finite(*p))
    };
    let value = |uv: Point2| -> Option<f64> {
        let o = f.offset_of(point(uv)?)?;
        (o.beyond <= 0.02 * pair.scale).then_some(o.distance)
    };
    // Shifted off the seams, so the crossings do not hang on equal parameters.
    let axis = |r: Interval, periodic: bool, k: usize| {
        let shift = if periodic { 0.37 / GRID as f64 } else { 0.0 };
        r.start + r.length() * (k as f64 / GRID as f64 + shift)
    };
    let (pu, pv) = (g.period_u().is_some(), g.period_v().is_some());
    let uv = |i: usize, j: usize| Point2::new(axis(ur, pu, i), axis(vr, pv, j));
    let side = GRID + 1;
    let mut grid: Vec<Option<f64>> = Vec::with_capacity(side * side);
    for i in 0..side {
        for j in 0..side {
            grid.push(
                point(uv(i, j))
                    .filter(|p| pair.region.contains(*p))
                    .and_then(|_| value(uv(i, j))),
            );
        }
    }
    let at = |i: usize, j: usize| grid[i * side + j];
    let lerp =
        |a: Point2, b: Point2, t: f64| Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
    let mut seeds = Vec::new();
    let mut cross = |a: Point2, b: Point2, fa: f64| {
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..60 {
            let m = 0.5 * (lo + hi);
            match value(lerp(a, b, m)) {
                Some(v) if (v < 0.0) == (fa < 0.0) => lo = m,
                _ => hi = m,
            }
        }
        if let Some(p) = point(lerp(a, b, 0.5 * (lo + hi)))
            && let Some(q) = pair.project(p, None)
            && q.distance_to(p) <= 1e-3 * pair.scale
            && pair.inside(q)
        {
            seeds.push(q);
        }
    };
    for i in 0..side {
        for j in 0..side {
            let Some(f0) = at(i, j) else { continue };
            for (k, l) in [(i + 1, j), (i, j + 1)] {
                if k < side
                    && l < side
                    && let Some(f1) = at(k, l)
                    && (f0 < 0.0) != (f1 < 0.0)
                {
                    cross(uv(i, j), uv(k, l), f0);
                }
            }
        }
    }
    seeds
}

/// A fitted curve with its points at the knots.
struct Followed {
    curve: NurbsCurve3,
    stops: Vec<(f64, Point3)>,
}

impl Followed {
    fn new(curve: NurbsCurve3) -> Self {
        let mut knots = curve.knots().to_vec();
        knots.dedup();
        let stops = knots
            .into_iter()
            .filter_map(|t| Some((t, curve.point_at(t).ok()?)))
            .collect();
        Self { curve, stops }
    }

    /// Whether the curve passes within `reach` of `p`: from the foot on each of the chords
    /// near it. A span turns by less than [`MAX_TURN`], so it bulges little from its chord.
    fn passes(&self, p: Point3, reach: f64) -> bool {
        self.stops.windows(2).any(|w| {
            let ((a, p0), (b, p1)) = (w[0], w[1]);
            let d = p1 - p0;
            let l = d.length();
            let f = ((p - p0).dot(d) / (l * l).max(1e-300)).clamp(0.0, 1.0);
            if (p0 + d * f).distance_to(p) > 0.1 * l + reach {
                return false;
            }
            let mut t = a + (b - a) * f;
            for _ in 0..20 {
                let Ok(c) = self.curve.evaluate(t, 1) else {
                    return false;
                };
                let step = (p - c.point).dot(c.d1) / c.d1.length_squared().max(1e-300);
                let next = (t + step).clamp(a, b);
                let still = (next - t).abs() <= 1e-13 * (1.0 + t.abs());
                t = next;
                if still {
                    break;
                }
            }
            self.curve
                .point_at(t)
                .is_ok_and(|q| q.distance_to(p) <= reach)
        })
    }
}

fn march_all(
    a: &Surface,
    b: &Surface,
    region: &BoundingBox3,
    seeds: &[Point3],
) -> Result<Vec<Curve3D>, GeomError> {
    let pair = Pair {
        a,
        b,
        region,
        scale: region.size().length(),
    };
    // Sample the surface that is dear to measure from: a spline.
    let (g, f) = match (a, b) {
        (Surface::Nurbs(_), _) => (a, b),
        (_, Surface::Nurbs(_)) => (b, a),
        // The search is sharpest against a surface that is round one way all over.
        (Surface::Torus(_), _) => (a, b),
        (_, Surface::Torus(_)) => (b, a),
        _ if patch(a, region).is_some() => (a, b),
        _ => (b, a),
    };
    let mut starts: Vec<Point3> = seeds
        .iter()
        .filter_map(|&p| pair.project(p, None).filter(|q| q.distance_to(p) <= 1e-5))
        .collect();
    starts.extend(grid_seeds(&pair, g, f));
    let span = match core_of(g) {
        Some(_) => match patch(g, region) {
            Some((u, _)) => Some(u),
            None => return Ok(Vec::new()),
        },
        None => None,
    };
    let found = closed_curve_seeds(g, f, [core_of(g), core_of(f)], span, region)?;
    starts.extend(found.iter().filter_map(|&p| pair.project(p, None)));
    let quadric = |s: &Surface| core_of(s).is_some() || matches!(s, Surface::Sphere(_));
    let mut out: Vec<Curve3D> = Vec::new();
    let mut fitted: Vec<Followed> = Vec::new();
    // Where the surfaces all but touch a point is only known so nearly: those come last, and
    // most are on a curve found from elsewhere.
    let sine = |p: Point3| pair.tangent(p).map_or(0.0, |t| t.1);
    let (clear, slight): (Vec<Point3>, Vec<Point3>) =
        starts.into_iter().partition(|&p| sine(p) >= 1e-3);
    for p in clear.into_iter().chain(slight) {
        let reach = 1e-6 + ON / sine(p).max(1e-5);
        let covered = fitted.iter().any(|c| c.passes(p, reach));
        // At a meeting of branches no curve starts: its branches have seeds of their own.
        let off = |s: &Surface| s.offset_of(p).is_none_or(|o| o.beyond > 1e-6);
        // Nor where they only touch.
        if covered || off(a) || off(b) || sine(p) < 1e-3 && !pair.crosses(p) {
            continue;
        }
        let (fwd, mut closed) = march(&pair, p, 1.0)?;
        let mut pts = fwd;
        if !closed {
            let (mut back, round) = march(&pair, p, -1.0)?;
            if round {
                // One way it left the region by less than a step, the other it came round.
                (pts, closed) = (back, true);
            } else {
                back.reverse();
                back.pop();
                back.extend(pts);
                pts = back;
            }
        }
        let length: f64 = pts.windows(2).map(|w| w[0].distance_to(w[1])).sum();
        if pts.len() < 2 || length <= 1e-6 {
            continue;
        }
        let curve = fit(&pair, pts, closed)?;
        let conic = if quadric(a) && quadric(b) {
            planar_conic(a, &curve, region)?
        } else {
            None
        };
        match conic {
            Some(c) => {
                if !out.contains(&c) {
                    out.push(c);
                }
            }
            None => out.push(Curve3D::Nurbs(curve.clone())),
        }
        fitted.push(Followed::new(curve));
    }
    // Every point the search found is on a curve now, but for touches: a curve that got away
    // must not pass for none.
    let lost = found.iter().any(|&p| {
        if !pair.inside(p) || pair.tangent(p).is_none_or(|t| t.1 <= 1e-3) {
            return false;
        }
        // One found within the tolerance of a touch lies that far beside its curve, or by a
        // place the surfaces only come near one another.
        let on = |s: &Surface| s.offset_of(p).is_some_and(|o| o.distance.abs() <= 1e-8);
        let near = pair.project(p, None);
        let at = match near {
            Some(q) => pair.inside(q) && pair.tangent(q).is_some_and(|t| t.1 > 1e-3),
            None => on(a) && on(b),
        };
        let q = near.unwrap_or(p);
        at && !fitted.iter().any(|c| c.passes(q, 1e-5))
    });
    if lost {
        return Err(LOST);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::{Cone, Cylinder, Sphere, Torus};

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn cube(h: f64) -> BoundingBox3 {
        BoundingBox3::new(p(-h, -h, -h), p(h, h, h))
    }

    fn cylinder(o: Point3, d: Vector3, r: f64) -> Surface {
        Surface::Cylinder(Cylinder::create(o, d, r).expect("a cylinder"))
    }

    fn sphere(o: Point3, r: f64) -> Surface {
        Surface::Sphere(Sphere::create(o, r).expect("a sphere"))
    }

    /// The curves, each checked to lie on both surfaces; the number that are closed.
    fn meet(a: &Surface, b: &Surface, h: f64) -> (Vec<Curve3D>, usize) {
        let curves = a
            .intersect_with_surface(b, &cube(h), &[])
            .expect("the surfaces meet");
        let mut closed = 0;
        for c in &curves {
            let r = c.parameter_range();
            let at = |t: f64| c.evaluate(t, 0).expect("a point").point;
            for k in 0..=997 {
                let q = at(r.start + r.length() * f64::from(k) / 997.0);
                assert!(a.distance_to(q) < 1e-6 && b.distance_to(q) < 1e-6, "{q:?}");
            }
            closed += usize::from(at(r.start).distance_to(at(r.end)) < 1e-9);
        }
        (curves, closed)
    }

    #[test]
    fn exact_pairs_give_exact_curves() {
        let z = cylinder(Point3::ORIGIN, Vector3::Z, 1.0);
        let circles = |b: &Surface| {
            let (c, _) = meet(&z, b, 5.0);
            assert!(c.iter().all(|c| matches!(c, Curve3D::Circle(_))), "{c:?}");
            c.len()
        };
        assert_eq!(circles(&sphere(p(0.0, 0.0, 1.0), 2.0)), 2);
        // a sphere of the cylinder's own radius touches it along one circle
        assert_eq!(circles(&sphere(p(0.0, 0.0, 1.0), 1.0)), 1);
        assert_eq!(circles(&sphere(p(0.0, 0.0, 1.0), 0.5)), 0);
        let torus =
            Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 1.2, 0.5).expect("a torus"));
        assert_eq!(circles(&torus), 2);
        let (c, _) = meet(
            &sphere(Point3::ORIGIN, 1.0),
            &sphere(p(1.0, 1.0, 0.0), 1.0),
            5.0,
        );
        assert!(matches!(c[..], [Curve3D::Circle(_)]));
        // parallel cylinders share lines, equal crossing ones two ellipses
        let (c, _) = meet(&z, &cylinder(p(1.5, 0.0, 0.0), Vector3::Z, 1.0), 5.0);
        assert!(
            matches!(c[..], [Curve3D::Line(_), Curve3D::Line(_)]),
            "{c:?}"
        );
        let (c, closed) = meet(&z, &cylinder(p(0.0, 0.0, 1.0), Vector3::X, 1.0), 5.0);
        assert!(
            matches!(c[..], [Curve3D::Ellipse(_), Curve3D::Ellipse(_)]),
            "{c:?}"
        );
        assert_eq!(closed, 2);
        // a cone and a cylinder around one inscribed sphere
        let half = 0.4_f64;
        let cone = Surface::Cone(
            Cone::create(p(0.0, 0.0, 0.0), Vector3::Z, 1.0 / half.cos(), -half).expect("a cone"),
        );
        let (c, _) = meet(&cone, &cylinder(Point3::ORIGIN, Vector3::X, 1.0), 5.0);
        assert!(
            c.len() >= 2
                && c.iter()
                    .all(|c| !matches!(c, Curve3D::Nurbs(n) if n.degree() == 3))
        );
    }

    #[test]
    fn marched_pairs_stay_on_both_surfaces() {
        let z = cylinder(Point3::ORIGIN, Vector3::Z, 1.0);
        let (c, closed) = meet(&z, &cylinder(Point3::ORIGIN, Vector3::X, 0.6), 5.0);
        assert_eq!((c.len(), closed), (2, 2));
        let (c, closed) = meet(&z, &sphere(p(0.9, 0.0, 0.0), 0.8), 5.0);
        assert_eq!((c.len(), closed), (1, 1));
        // a loop far smaller than a grid cell
        let (c, closed) = meet(&z, &sphere(p(1.5, 0.1, 0.2), 0.504_988), 5.0);
        assert_eq!((c.len(), closed), (1, 1));
        let torus =
            Surface::Torus(Torus::create(Point3::ORIGIN, Vector3::Z, 2.0, 0.5).expect("a torus"));
        let (c, closed) = meet(&torus, &cylinder(p(2.0, 0.0, 0.0), Vector3::X, 0.3), 5.0);
        assert_eq!((c.len(), closed), (4, 4));
        let plane = Surface::Plane(
            Plane::create(p(0.1, 0.0, 0.0), Vector3::new(1.0, 0.2, 0.3)).expect("a plane"),
        );
        let (c, closed) = meet(&torus, &plane, 5.0);
        assert_eq!((c.len(), closed), (2, 2));
        let cone = Surface::Cone(
            Cone::create(Point3::ORIGIN, Vector3::new(0.2, 0.1, 1.0), 1.0, -0.4).expect("a cone"),
        );
        let (c, closed) = meet(&cone, &sphere(p(0.8, 0.0, 0.0), 0.7), 5.0);
        assert_eq!((c.len(), closed), (1, 1));
    }

    #[test]
    fn a_curve_ends_where_the_surfaces_touch() {
        // a sphere touching the inside of a cylinder from within: the curve is a figure of
        // eight through the point of contact
        let z = cylinder(Point3::ORIGIN, Vector3::Z, 1.0);
        let (c, _) = meet(&z, &sphere(p(-0.5, 0.0, 0.0), 1.5), 5.0);
        let touch = p(1.0, 0.0, 0.0);
        assert!(!c.is_empty());
        for c in &c {
            let r = c.parameter_range();
            for t in [r.start, r.end] {
                let q = c.evaluate(t, 0).expect("an end").point;
                assert!(q.distance_to(touch) < 1e-6, "{q:?}");
            }
        }
        assert_eq!(c.len(), 2);
    }

    #[test]
    fn a_curve_meets_a_surface_at_crossings_and_touches() {
        let s = sphere(Point3::ORIGIN, 1.0);
        let line = |y: f64| {
            Curve3D::Line(Line3D::create(p(-3.0, y, 0.0), p(5.0, y, 0.0)).expect("a line"))
        };
        let at = |y: f64| match curve_meets_surface(&line(y), Interval::new(0.0, 1.0), &s, 1e-6) {
            CurveMeets::At(t) => t,
            CurveMeets::Along => panic!("not along"),
        };
        let t = at(0.0);
        assert!((t[0] - 0.25).abs() < 1e-12 && (t[1] - 0.5).abs() < 1e-12 && t.len() == 2);
        assert_eq!(at(1.0 - 1e-6).len(), 2);
        assert_eq!(at(1.0).len(), 1);
        assert_eq!(at(1.0 + 1e-5).len(), 0);
        let ring = Curve3D::Circle(
            Circle3D::create_by_center(Point3::ORIGIN, Vector3::X, 1.0).expect("a circle"),
        );
        assert_eq!(
            curve_meets_surface(&ring, ring.parameter_range(), &s, 1e-6),
            CurveMeets::Along
        );
    }
}
