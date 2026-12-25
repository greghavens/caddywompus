//! Geometry the entity layer needs around the records: edge curves trimmed to their
//! vertices, reversed surfaces and the exact NURBS forms of the analytic surfaces (the
//! kernel has no face-sense flag, so a reversed face takes a reversed surface), and the
//! cone conventions of the records.

use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};

use cw_geom::{Curve3D, Plane, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties};

use super::{failed, invalid, unsupported};
use crate::acis::Result;

/// The corners of the box around a closed surface with no edges (a whole sphere or
/// torus); nothing for other surfaces.
pub fn closed_surface_extent(s: &Surface) -> Vec<Point3> {
    let (o, r) = match s {
        Surface::Sphere(sp) => (sp.origin(), sp.radius()),
        Surface::Torus(tr) => (tr.origin(), tr.major_radius() + tr.minor_radius()),
        _ => return Vec::new(),
    };
    vec![o - Vector3::new(r, r, r), o + Vector3::new(r, r, r)]
}

/// The curve of an edge from `p0` to `p1` running along `curve` (an unbounded or full
/// curve trimmed to its vertices; the kernel wants the curve's parameter range to start
/// at the start vertex and end at the end vertex). `closed` marks an edge that starts and
/// ends at one vertex and runs once around the closed curve.
///
/// # Errors
/// A curve the vertices do not lie on, or a closed edge on an open curve.
pub fn trim_curve(curve: &Curve3D, p0: Point3, p1: Point3, closed: bool) -> Result<Curve3D> {
    let geom = |e: cw_geom::GeomError| failed(format!("edge curve: {e}"));
    let angle = |center: Point3, normal: Vector3, refv: Vector3, p: Point3| {
        let d = p - center;
        let y = normal.cross(refv);
        d.dot(y).atan2(d.dot(refv)).rem_euclid(2.0 * PI)
    };
    // The vertices of a stored body sit on their curves only to the file's tolerance
    // (a vertex a little above a circle's plane is common), while the kernel wants an
    // edge's curve to end on its vertices. A circle is therefore rebuilt through them: a
    // closed one moved along its axis to the vertex's height with the vertex's distance
    // from the axis as radius, an open one through both vertices and the stored circle's
    // point halfway between them.
    let circle = |center: Point3, normal: Vector3, radius: f64| -> Result<Curve3D> {
        let d = p0 - center;
        let refv = d - normal * d.dot(normal);
        if refv.length() < 1e-12 {
            return Err(invalid("edge vertex on the circle axis"));
        }
        let refv = refv.normalized();
        if closed {
            let center = center + normal * d.dot(normal);
            let radius = center.distance_to(p0);
            return Ok(Curve3D::Arc(
                cw_geom::Arc3D::create_by_center(center, normal, refv, radius, 0.0, 2.0 * PI)
                    .map_err(geom)?,
            ));
        }
        let end = angle(center, normal, refv, p1);
        let end = if end <= 1e-12 { 2.0 * PI } else { end };
        let y = normal.cross(refv);
        let half = end / 2.0;
        let mid = center + (refv * half.cos() + y * half.sin()) * radius;
        let arc = cw_geom::Arc3D::create_by_three_points(p0, mid, p1).map_err(geom)?;
        // Three points too close to a line for a circumcircle keep the stored circle.
        let r = arc.parameter_range();
        let hits = |t: f64, p: Point3| {
            arc.evaluate(t, 0)
                .is_ok_and(|e| e.point.distance_to(p) <= 1e-12 * radius.max(1.0))
        };
        if arc.radius().is_finite() && hits(r.start, p0) && hits(r.end, p1) {
            Ok(Curve3D::Arc(arc))
        } else {
            Ok(Curve3D::Arc(
                cw_geom::Arc3D::create_by_center(center, normal, refv, radius, 0.0, end)
                    .map_err(geom)?,
            ))
        }
    };
    match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
            if closed {
                return Err(invalid("a closed edge on a line"));
            }
            Ok(Curve3D::Line(
                cw_geom::Line3D::create(p0, p1).map_err(geom)?,
            ))
        }
        Curve3D::Circle(c) => {
            if closed
                && c.evaluate(c.parameter_range().start, 0)
                    .is_ok_and(|d| d.point.distance_to(p0) <= 1e-12)
            {
                return Ok(curve.clone());
            }
            circle(c.center(), c.normal(), c.radius())
        }
        Curve3D::Arc(a) => circle(a.center(), a.normal(), a.radius()),
        Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_) => {
            let (center, normal, major, a, b) = match curve {
                Curve3D::Ellipse(e) => {
                    let (c, n, m, a, b) = e.get_data();
                    (c, n, m, a, b)
                }
                Curve3D::EllipticalArc(e) => (
                    e.center(),
                    e.normal(),
                    e.major_axis(),
                    e.major_radius(),
                    e.minor_radius(),
                ),
                _ => unreachable!(),
            };
            let major = major.normalized();
            let y = normal.cross(major);
            // As for circles, the ellipse is fitted to its vertices: moved along its
            // normal to their height, and its radii set so that both lie on it (one
            // vertex: both radii scaled alike).
            let h0 = (p0 - center).dot(normal);
            let h1 = (p1 - center).dot(normal);
            let center = center + normal * ((h0 + h1) / 2.0);
            let uv = |p: Point3| {
                let d = p - center;
                (d.dot(major), d.dot(y))
            };
            let ((u0, v0), (u1, v1)) = (uv(p0), uv(p1));
            let scaled = || {
                let k = ((u0 / a).powi(2) + (v0 / b).powi(2)).sqrt();
                (a * k, b * k)
            };
            let (a, b) = if closed {
                scaled()
            } else {
                // u²/a² + v²/b² = 1 at both vertices, linear in 1/a² and 1/b².
                let det = u0 * u0 * v1 * v1 - u1 * u1 * v0 * v0;
                let ia = (v1 * v1 - v0 * v0) / det;
                let ib = (u0 * u0 - u1 * u1) / det;
                let near = |r: f64, old: f64| r.is_finite() && (r - old).abs() <= 1e-6 * old;
                if ia > 0.0 && ib > 0.0 && near(1.0 / ia.sqrt(), a) && near(1.0 / ib.sqrt(), b) {
                    (1.0 / ia.sqrt(), 1.0 / ib.sqrt())
                } else {
                    scaled()
                }
            };
            let t = |p: Point3| {
                let d = p - center;
                (d.dot(y) / b).atan2(d.dot(major) / a)
            };
            let t0 = t(p0);
            let mut t1 = if closed { t0 + 2.0 * PI } else { t(p1) };
            while t1 <= t0 + 1e-12 {
                t1 += 2.0 * PI;
            }
            Ok(Curve3D::EllipticalArc(
                cw_geom::EllipticalArc3D::create(center, normal, major, a, b, t0, t1)
                    .map_err(geom)?,
            ))
        }
        Curve3D::Nurbs(n) => {
            let fail = |e: cw_nurbs::NurbsError| failed(format!("edge curve: {e}"));
            let range = n.parameter_range();
            let t0 = curve
                .parameter_at_point(p0)
                .map_err(|e| failed(format!("{e:?}")))?;
            if closed {
                if (t0 - range.start).abs() < 1e-12 || (t0 - range.end).abs() < 1e-12 {
                    return Ok(curve.clone());
                }
                // Restart the closed curve at the vertex: the piece after it, then the piece
                // before it.
                let a = n.extract(t0, range.end).map_err(fail)?;
                let b = n.extract(range.start, t0).map_err(fail)?;
                return Ok(Curve3D::Nurbs(join(&a, &b)?));
            }
            let t1 = curve
                .parameter_at_point(p1)
                .map_err(|e| failed(format!("{e:?}")))?;
            if t1 > t0 {
                if (t0 - range.start).abs() < 1e-12 && (t1 - range.end).abs() < 1e-12 {
                    return Ok(curve.clone());
                }
                Ok(Curve3D::Nurbs(n.extract(t0, t1).map_err(fail)?))
            } else if let Some(period) = curve.period() {
                let a = n.extract(t0, range.end).map_err(fail)?;
                let b = n
                    .extract(range.start, t1.max(range.start + period * 1e-9))
                    .map_err(fail)?;
                Ok(Curve3D::Nurbs(join(&a, &b)?))
            } else {
                Err(invalid("edge vertices out of order on the curve"))
            }
        }
        _ => Err(unsupported("not an edge curve kind")),
    }
}

/// Two clamped NURBS curves of one degree joined end to start (C0 at the joint; the
/// second curve's weights are scaled to meet the first's).
fn join(a: &cw_geom::NurbsCurve3, b: &cw_geom::NurbsCurve3) -> Result<cw_geom::NurbsCurve3> {
    let fail = |e: cw_nurbs::NurbsError| failed(format!("edge curve: {e}"));
    let p = a.degree();
    if b.degree() != p {
        return Err(invalid("joined curves differ in degree"));
    }
    let ka = a.knots();
    let kb = b.knots();
    let shift = ka[ka.len() - 1] - kb[0];
    let mut knots: Vec<f64> = ka[..ka.len() - 1].to_vec();
    knots.extend(kb[p + 1..].iter().map(|k| k + shift));
    let mut pts = a.control_points().to_vec();
    pts.extend_from_slice(&b.control_points()[1..]);
    let rational = a.weights().is_some() || b.weights().is_some();
    if rational {
        let wa: Vec<f64> = a
            .weights()
            .unwrap_or_else(|| vec![1.0; a.control_points().len()]);
        let wb: Vec<f64> = b
            .weights()
            .unwrap_or_else(|| vec![1.0; b.control_points().len()]);
        let scale = wa[wa.len() - 1] / wb[0];
        let mut ws = wa;
        ws.extend(wb[1..].iter().map(|w| w * scale));
        cw_geom::NurbsCurve3::create_rational(&pts, p, &knots, &ws, false).map_err(fail)
    } else {
        cw_geom::NurbsCurve3::create_non_rational(&pts, p, &knots, false).map_err(fail)
    }
}

/// The surface with the opposite normal, covering at least `points`. A plane keeps its
/// second direction and turns its first: the parameters the kernel itself works a
/// reversed face in (its first parameter negated), so the face meshes as the kernel
/// meshes it.
///
/// # Errors
/// A surface with no reversed form.
pub fn reversed_surface(surface: &Surface, points: &[Point3]) -> Result<Surface> {
    match surface {
        Surface::Plane(p) => Ok(Surface::Plane(
            Plane::create_using_directions(p.origin(), -p.u_direction(), p.v_direction())
                .map_err(|e| failed(format!("plane: {e}")))?,
        )),
        Surface::Nurbs(n) => Ok(Surface::Nurbs(transpose(n)?)),
        other => Ok(Surface::Nurbs(surface_as_nurbs(other, points, true)?)),
    }
}

/// A NURBS surface with its parameter directions exchanged (the normal flips).
///
/// # Errors
/// A surface the NURBS layer refuses.
pub fn transpose(n: &NurbsSurface) -> Result<NurbsSurface> {
    let (cu, cv) = (n.control_point_count_u(), n.control_point_count_v());
    let mut pts = Vec::with_capacity(cu * cv);
    let mut ws = Vec::new();
    let weights = n.weights();
    for j in 0..cv {
        for i in 0..cu {
            pts.push(n.control_point(i, j));
            if let Some(w) = weights {
                ws.push(w[i * cv + j]);
            }
        }
    }
    NurbsSurface::create(
        n.degree_v(),
        n.degree_u(),
        cv,
        cu,
        &pts,
        n.knots_v(),
        n.knots_u(),
        &ws,
        n.properties_v(),
        n.properties_u(),
    )
    .map_err(|e| failed(format!("NURBS surface: {e}")))
}

const W: f64 = FRAC_1_SQRT_2;
/// The full unit circle: control points (x, y), weights and knots over `[0, 2π]`.
const CIRCLE: [(f64, f64, f64); 9] = [
    (1.0, 0.0, 1.0),
    (1.0, 1.0, W),
    (0.0, 1.0, 1.0),
    (-1.0, 1.0, W),
    (-1.0, 0.0, 1.0),
    (-1.0, -1.0, W),
    (0.0, -1.0, 1.0),
    (1.0, -1.0, W),
    (1.0, 0.0, 1.0),
];
const CIRCLE_KNOTS: [f64; 12] = [
    0.0,
    0.0,
    0.0,
    FRAC_PI_2,
    FRAC_PI_2,
    PI,
    PI,
    3.0 * FRAC_PI_2,
    3.0 * FRAC_PI_2,
    2.0 * PI,
    2.0 * PI,
    2.0 * PI,
];

/// A surface swept by the unit circle (u) along a profile (v): control point
/// `o + ρ·(sx·cx·X + sy·cy·Y) + z·Z` for circle point `(cx, cy)` and profile point
/// `(ρ, z)`, weight `wc·wp`. `flip` negates `Y` (reverses u and the normal).
#[allow(clippy::too_many_arguments)]
fn sweep_circle(
    o: Point3,
    x: Vector3,
    y: Vector3,
    z: Vector3,
    sx: f64,
    sy: f64,
    profile: &[(f64, f64, f64)],
    profile_degree: usize,
    profile_knots: &[f64],
    flip: bool,
) -> Result<NurbsSurface> {
    let y = if flip { y * -1.0 } else { y };
    let mut pts = Vec::with_capacity(9 * profile.len());
    let mut ws = Vec::with_capacity(9 * profile.len());
    for &(cx, cy, wc) in &CIRCLE {
        for &(rho, h, wp) in profile {
            pts.push(o + x * (rho * sx * cx) + y * (rho * sy * cy) + z * h);
            ws.push(wc * wp);
        }
    }
    let closed_v = profile.len() > 2 && {
        let (a, b) = (profile[0], profile[profile.len() - 1]);
        (a.0 - b.0).abs() < 1e-12 && (a.1 - b.1).abs() < 1e-12
    };
    let pv = if closed_v {
        NurbsSurfaceProperties::CLOSED
    } else {
        NurbsSurfaceProperties::OPEN
    };
    NurbsSurface::create(
        2,
        profile_degree,
        9,
        profile.len(),
        &pts,
        &CIRCLE_KNOTS,
        profile_knots,
        &ws,
        NurbsSurfaceProperties::CLOSED | NurbsSurfaceProperties::RATIONAL,
        pv | NurbsSurfaceProperties::RATIONAL,
    )
    .map_err(|e| failed(format!("NURBS form: {e}")))
}

/// The extent along `axis` from `origin` of `points`, widened by 1 % (at least 1e-6).
fn axial_range(origin: Point3, axis: Vector3, points: &[Point3]) -> (f64, f64) {
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for p in points {
        let v = (*p - origin).dot(axis);
        lo = lo.min(v);
        hi = hi.max(v);
    }
    if !lo.is_finite() {
        return (0.0, 1.0);
    }
    let pad = ((hi - lo) * 0.01).max(1e-6);
    (lo - pad, hi + pad)
}

/// The exact NURBS form of an analytic surface (the patch covering `points` for the
/// unbounded cylinders and cones), with the normal reversed when `reverse` is set.
///
/// # Errors
/// A plane (use the plane itself) or a refused NURBS.
pub fn surface_as_nurbs(
    surface: &Surface,
    points: &[Point3],
    reverse: bool,
) -> Result<NurbsSurface> {
    match surface {
        Surface::Nurbs(n) => {
            if reverse {
                transpose(n)
            } else {
                Ok(n.clone())
            }
        }
        Surface::Plane(_) => Err(unsupported("a plane has no closed NURBS form here")),
        Surface::Cylinder(c) => {
            let (o, z, x) = (c.origin(), c.axis(), c.reference_direction());
            let (v0, v1) = axial_range(o, z, points);
            let r = c.radius();
            sweep_circle(
                o,
                x,
                z.cross(x),
                z,
                1.0,
                1.0,
                &[(r, v0, 1.0), (r, v1, 1.0)],
                1,
                &[v0, v0, v1, v1],
                reverse,
            )
        }
        Surface::EllipticalCylinder(c) => {
            let (o, z, x) = (c.origin(), c.axis(), c.reference_direction());
            let (v0, v1) = axial_range(o, z, points);
            sweep_circle(
                o,
                x,
                z.cross(x),
                z,
                c.major_radius(),
                c.minor_radius(),
                &[(1.0, v0, 1.0), (1.0, v1, 1.0)],
                1,
                &[v0, v0, v1, v1],
                reverse,
            )
        }
        Surface::Cone(c) => {
            let (o, z, x) = (c.origin(), c.axis(), c.reference_direction());
            let k = c.half_angle().tan();
            let (mut v0, mut v1) = axial_range(o, z, points);
            // Clamp at the apex (radius zero).
            if k.abs() > 1e-15 {
                let apex = -c.radius() / k;
                if k > 0.0 {
                    v0 = v0.max(apex);
                } else {
                    v1 = v1.min(apex);
                }
            }
            let rho = |v: f64| (c.radius() + k * v).max(0.0);
            sweep_circle(
                o,
                x,
                z.cross(x),
                z,
                1.0,
                1.0,
                &[(rho(v0), v0, 1.0), (rho(v1), v1, 1.0)],
                1,
                &[v0, v0, v1, v1],
                reverse,
            )
        }
        Surface::EllipticalCone(c) => {
            let (o, z, x) = (c.origin(), c.axis(), c.reference_direction());
            let a = c.major_radius();
            let k = c.half_angle().tan();
            let (mut v0, mut v1) = axial_range(o, z, points);
            if k.abs() > 1e-15 {
                let apex = -a / k;
                if k > 0.0 {
                    v0 = v0.max(apex);
                } else {
                    v1 = v1.min(apex);
                }
            }
            let s = |v: f64| (1.0 + v * k / a).max(0.0);
            sweep_circle(
                o,
                x,
                z.cross(x),
                z,
                a,
                c.minor_radius(),
                &[(s(v0), v0, 1.0), (s(v1), v1, 1.0)],
                1,
                &[v0, v0, v1, v1],
                reverse,
            )
        }
        Surface::Sphere(s) => {
            // The sphere's frame is the world frame.
            let (o, z, x) = (s.origin(), Vector3::Z, Vector3::X);
            let r = s.radius();
            let profile = [
                (0.0, -r, 1.0),
                (r, -r, W),
                (r, 0.0, 1.0),
                (r, r, W),
                (0.0, r, 1.0),
            ];
            sweep_circle(
                o,
                x,
                z.cross(x),
                z,
                1.0,
                1.0,
                &profile,
                2,
                &[
                    -FRAC_PI_2, -FRAC_PI_2, -FRAC_PI_2, 0.0, 0.0, FRAC_PI_2, FRAC_PI_2, FRAC_PI_2,
                ],
                reverse,
            )
        }
        Surface::Torus(t) => {
            let (o, z, x) = (t.origin(), t.axis(), t.reference_direction());
            let (big, small) = (t.major_radius(), t.minor_radius());
            let profile: Vec<(f64, f64, f64)> = CIRCLE
                .iter()
                .map(|&(cx, cy, w)| (big + small * cx, small * cy, w))
                .collect();
            sweep_circle(
                o,
                x,
                z.cross(x),
                z,
                1.0,
                1.0,
                &profile,
                2,
                &CIRCLE_KNOTS,
                reverse,
            )
        }
        _ => Err(unsupported("no NURBS form for this surface kind")),
    }
}

/// The cone conventions: the record's sine and cosine of the half angle.
#[derive(Clone, Copy, Debug)]
pub struct ConeSense {
    sine: f64,
    cosine: f64,
}

impl ConeSense {
    /// From the stored values.
    #[must_use]
    pub const fn new(sine: f64, cosine: f64) -> Self {
        Self { sine, cosine }
    }

    /// The kernel cone's axis and signed half angle: the radius grows by
    /// `tan(half)` per unit along the axis, `tan(half)` being the record's sine over its
    /// cosine, signs included (a negative cosine turns a widening cone into a narrowing
    /// one, and also points its normal at the axis).
    #[must_use]
    pub fn kernel_axis_and_half_angle(self, axis: Vector3) -> (Vector3, f64) {
        (axis, (self.sine / self.cosine).atan())
    }

    /// The record's normal at `q`: square to the cone's surface, away from the axis, or
    /// towards it when the cosine is negative.
    #[must_use]
    pub fn normal(self, center: Point3, axis: Vector3, q: Point3) -> Option<Vector3> {
        let d = q - center;
        let radial = d - axis * d.dot(axis);
        if radial.length() <= 0.0 {
            return None;
        }
        let r = radial.normalized();
        let s = if self.cosine < 0.0 { -1.0 } else { 1.0 };
        Some((r * self.cosine.abs() - axis * self.sine * s) * s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cone_sense_follows_the_signs_of_sine_and_cosine() {
        let axis = Vector3::new(0.0, 0.0, 1.0);
        let c = Point3::new(0.0, 0.0, 0.0);
        let (s, k) = (0.5_f64, 0.75_f64.sqrt());
        // Positive cosine: widening along the axis, normal away from it.
        let (_, half) = ConeSense::new(s, k).kernel_axis_and_half_angle(axis);
        assert!((half - s.atan2(k)).abs() < 1e-15 && half > 0.0);
        let n = ConeSense::new(s, k)
            .normal(c, axis, Point3::new(1.0, 0.0, 0.0))
            .unwrap();
        assert!((n.x - k).abs() < 1e-15 && (n.z + s).abs() < 1e-15);
        // Negative cosine: narrowing along the axis, normal towards it.
        let (_, half) = ConeSense::new(s, -k).kernel_axis_and_half_angle(axis);
        assert!(half < 0.0 && (half.tan() + s / k).abs() < 1e-15);
        let n = ConeSense::new(s, -k)
            .normal(c, axis, Point3::new(1.0, 0.0, 0.0))
            .unwrap();
        assert!((n.x + k).abs() < 1e-15 && (n.z + s).abs() < 1e-15);
        // The normal is square to the narrowing generator (direction (−tan, 1) per unit).
        let generator = Vector3::new(-s / k, 0.0, 1.0);
        assert!(n.dot(generator).abs() < 1e-15);
    }
}
