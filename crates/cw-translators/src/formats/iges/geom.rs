//! IGES entities as kernel geometry: the curve entities (100 arc, 102 composite, 104
//! conic, 106 copious data, 110 line, 112 parametric spline, 126 rational B-spline, 130
//! offset), points (116, 125), the surface entities (108 plane, 114 parametric spline,
//! 118 ruled, 120 revolution, 122 tabulated cylinder, 128 rational B-spline, 140 offset,
//! 190-198 analytic) and transformation matrices (124), in centimetres.
//!
//! Each surface keeps the IGES parameterisation beside its kernel form, so a boundary
//! given only in parameter space (142 with a parameter-space curve) maps to model space
//! by the definition of the entity: 118 on `[0, 1]` squared between the curves, 120 by the
//! generatrix parameter and the angle in radians, 122 on `[0, 1]` squared, 190 by the
//! reference direction, 192 and 194 by an angle in degrees and the distance along the
//! surface line, 196 by two angles in degrees, 198 by the tube angle and the reversed
//! axial angle in degrees, 114 and 128 by their own knots.

use cw_geom::{
    Arc3D, Cone, Curve3D, Cylinder, EllipticalArc3D, InfiniteLine3D, Line3D, Plane, Polyline3D,
    Sphere, Surface, Torus,
};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use super::file::{Entity, IgesFile, Param, resolve};
use crate::error::{Result, TranslatorError};
use crate::formats::construct;

fn bad(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::invalid(msg)
}

fn geom(e: cw_geom::GeomError) -> TranslatorError {
    TranslatorError::failed(format!("geometry: {e}"))
}

/// How the IGES `(u, v)` of a surface map to model space.
#[derive(Clone, Debug)]
pub enum UvMap {
    /// The kernel surface's own parameters (114, 128).
    Same,
    /// No parameterisation (108, and 190 form 0).
    None,
    /// `o + u x + v y` (190 form 1).
    Plane {
        /// Origin.
        o: Point3,
        /// U direction.
        x: Vector3,
        /// V direction.
        y: Vector3,
    },
    /// The cylinder, cone, sphere and torus maps (192-198).
    Analytic {
        /// The entity type.
        kind: i64,
        /// Origin.
        o: Point3,
        /// Reference (X) direction.
        x: Vector3,
        /// Y direction.
        y: Vector3,
        /// Axis.
        z: Vector3,
        /// Radius (major radius for a torus).
        r: f64,
        /// Minor radius (torus) or semi-angle in radians (cone).
        k: f64,
    },
    /// `(1 - v) a(u) + v b(u)` on the normalised parameters (118).
    Ruled {
        /// The first curve.
        a: Box<Curve3D>,
        /// The second curve (already reversed when the direction flag asks).
        b: Box<Curve3D>,
    },
    /// The generatrix turned about the axis (120).
    Revolution {
        /// The generatrix.
        c: Box<Curve3D>,
        /// A point on the axis.
        o: Point3,
        /// The unit axis.
        axis: Vector3,
    },
    /// The directrix swept along `d` (122), both parameters on `[0, 1]`.
    Tabulated {
        /// The directrix.
        c: Box<Curve3D>,
        /// The sweep.
        d: Vector3,
    },
    /// The base surface moved along its normal (140).
    Offset {
        /// The base.
        base: Box<ISurf>,
        /// The distance along the base's IGES normal.
        d: f64,
    },
}

/// A surface entity read: its kernel form and its IGES parameterisation.
#[derive(Clone, Debug)]
pub struct ISurf {
    /// The kernel surface (centimetres).
    pub surface: Surface,
    /// The IGES parameterisation.
    pub map: UvMap,
}

fn on_curve(c: &Curve3D, s: f64) -> Option<Point3> {
    let r = c.parameter_range();
    let t = r.start + (r.end - r.start) * s;
    c.evaluate(t, 0).ok().map(|d| d.point)
}

impl ISurf {
    /// The model-space point at IGES parameters `(u, v)`.
    #[must_use]
    pub fn eval(&self, u: f64, v: f64) -> Option<Point3> {
        match &self.map {
            UvMap::Same => self
                .surface
                .evaluate(Point2::new(u, v), 0)
                .ok()
                .map(|d| d.point),
            UvMap::None => None,
            UvMap::Plane { o, x, y } => Some(*o + *x * u + *y * v),
            UvMap::Analytic {
                kind,
                o,
                x,
                y,
                z,
                r,
                k,
            } => {
                let rad = |deg: f64| deg.to_radians();
                let ring = |a: f64| *x * a.cos() + *y * a.sin();
                Some(match kind {
                    192 => *o + ring(rad(u)) * *r + *z * v,
                    194 => *o + ring(rad(u)) * (r + v * k.sin()) + *z * (v * k.cos()),
                    196 => {
                        let (a, b) = (rad(u), rad(v));
                        *o + ring(a) * (r * b.cos()) + *z * (r * b.sin())
                    }
                    198 => {
                        let (tube, around) = (rad(u), rad(360.0 - v));
                        *o + ring(around) * (r + k * tube.cos()) + *z * (k * tube.sin())
                    }
                    _ => return None,
                })
            }
            UvMap::Ruled { a, b } => {
                let (p, q) = (on_curve(a, u)?, on_curve(b, u)?);
                Some(p + (q - p) * v)
            }
            UvMap::Revolution { c, o, axis } => {
                let p = c.evaluate(u, 0).ok()?.point;
                Some(construct::rotate(p, *o, *axis, v))
            }
            UvMap::Tabulated { c, d } => Some(on_curve(c, u)? + *d * v),
            UvMap::Offset { base, d } => {
                let p = base.eval(u, v)?;
                Some(p + base.normal(u, v)? * *d)
            }
        }
    }

    /// The unit IGES normal at `(u, v)` (the cross product of the parameter
    /// derivatives, by central differences).
    #[must_use]
    pub fn normal(&self, u: f64, v: f64) -> Option<Vector3> {
        if let UvMap::Same = self.map {
            let d = self.surface.evaluate(Point2::new(u, v), 1).ok()?;
            let n = d.du.cross(d.dv);
            return (n.length() > 1e-300).then(|| n.normalized());
        }
        let h = 1e-5;
        let du = self.eval(u + h, v)? - self.eval(u - h, v)?;
        let dv = self.eval(u, v + h)? - self.eval(u, v - h)?;
        let n = du.cross(dv);
        (n.length() > 1e-300).then(|| n.normalized())
    }

    /// A parameter pair inside the surface, for comparing normals.
    fn probe(&self) -> (f64, f64) {
        match &self.map {
            UvMap::Analytic { kind: 194, r, .. } if *r <= 0.0 => (30.0, 1.0),
            UvMap::Analytic { .. } => (30.0, 20.0),
            UvMap::Ruled { .. } | UvMap::Tabulated { .. } => (0.37, 0.41),
            UvMap::Revolution { c, .. } => {
                let r = c.parameter_range();
                (r.start + 0.37 * (r.end - r.start), 0.3)
            }
            UvMap::Offset { base, .. } => base.probe(),
            _ => {
                let (ur, vr) = (self.surface.u_range(), self.surface.v_range());
                let mid = |a: f64, b: f64| {
                    if a.is_finite() && b.is_finite() {
                        a + 0.37 * (b - a)
                    } else {
                        0.0
                    }
                };
                (mid(ur.start, ur.end), mid(vr.start, vr.end))
            }
        }
    }

    /// True when the kernel surface's normal is the IGES normal.
    #[must_use]
    pub fn kernel_agrees(&self) -> bool {
        match &self.map {
            UvMap::Same | UvMap::None => return true,
            UvMap::Plane { x, y, .. } => {
                if let Surface::Plane(p) = &self.surface {
                    return p.normal().dot(x.cross(*y)) > 0.0;
                }
            }
            _ => {}
        }
        let (u, v) = self.probe();
        let (Some(p), Some(n)) = (self.eval(u, v), self.normal(u, v)) else {
            return true;
        };
        let Ok(uv) = crate::tess::surface_param(&self.surface, p) else {
            return true;
        };
        match self.surface.normal_at_parameter(uv) {
            Ok(k) => k.dot(n) >= 0.0,
            Err(_) => true,
        }
    }
}

/// The geometry reader over a parsed file.
#[derive(Debug)]
pub struct Geo<'a> {
    /// The file.
    pub f: &'a IgesFile,
    /// File unit to centimetres.
    pub s: f64,
    /// The model tolerance, centimetres (approximations).
    pub tol: f64,
}

impl<'a> Geo<'a> {
    /// Entity `i`.
    ///
    /// # Errors
    /// An index out of range.
    pub fn e(&self, i: usize) -> Result<&'a Entity> {
        self.f
            .entities
            .get(i)
            .ok_or_else(|| bad("entity pointer out of range"))
    }

    /// The entity a pointer parameter names.
    #[must_use]
    pub fn ptr(&self, e: &Entity, k: usize) -> Option<usize> {
        resolve(e.p(k), self.f.entities.len())
    }

    /// Parameter `k` as a real, zero when it is left out. An entity with anything else
    /// there never comes here: [`Self::e`] refuses it.
    fn real(e: &Entity, k: usize) -> f64 {
        debug_assert!(matches!(
            e.p(k),
            None | Some(Param::Null | Param::Int(_) | Param::Real(_))
        ));
        e.real(k).unwrap_or(0.0)
    }

    /// Parameter `k` as a flag or code, zero when it is left out.
    fn int(e: &Entity, k: usize) -> Result<i64> {
        match e.p(k) {
            None | Some(Param::Null) => Ok(0),
            Some(p) => p.int().ok_or_else(|| {
                bad(format!(
                    "entity {} has no whole number at {}",
                    e.kind,
                    k + 1
                ))
            }),
        }
    }

    /// Parameter `k` as a count of things the entity lists: 0 when it states none. A
    /// count the entity has no data for is refused before anything is made of its size.
    fn count(e: &Entity, k: usize) -> Result<usize> {
        let n = usize::try_from(Self::int(e, k)?)
            .map_err(|_| bad(format!("entity {} states a negative count", e.kind)))?;
        if n > e.params.len() {
            return Err(bad(format!(
                "entity {} states {n} members and holds {} parameters",
                e.kind,
                e.params.len()
            )));
        }
        Ok(n)
    }

    /// Checks that the entity holds the `needed` parameters its counts state.
    fn holds(e: &Entity, needed: Option<usize>) -> Result<()> {
        match needed {
            Some(n) if n <= e.params.len() => Ok(()),
            _ => Err(bad(format!(
                "entity {} ends before the data its counts state",
                e.kind
            ))),
        }
    }

    /// A 124 matrix itself (with the matrices it is placed by), translation scaled by
    /// `s`.
    fn m124(&self, t: usize, s: f64, depth: usize) -> Matrix4 {
        let Ok(e) = self.e(t) else {
            return Matrix4::IDENTITY;
        };
        if e.kind != 124 {
            return Matrix4::IDENTITY;
        }
        let mut m = Matrix4::IDENTITY;
        for (row, line) in m.m.iter_mut().enumerate().take(3) {
            for (col, cell) in line.iter_mut().enumerate().take(3) {
                *cell = Self::real(e, 4 * row + col);
            }
            line[3] = Self::real(e, 4 * row + 3) * s;
        }
        match e.transform {
            Some(p) if depth < 16 && p != t => self.m124(p, s, depth + 1) * m,
            _ => m,
        }
    }

    /// The placement of entity `i` from its directory entry (identity when none),
    /// translation scaled by `s`.
    #[must_use]
    pub fn placement(&self, i: usize, s: f64) -> Matrix4 {
        match self.e(i).ok().and_then(|e| e.transform) {
            Some(t) => self.m124(t, s, 0),
            None => Matrix4::IDENTITY,
        }
    }

    /// A point entity (116, or a flash's reference point 125), placed, in centimetres.
    ///
    /// # Errors
    /// Another entity type.
    pub fn point(&self, i: usize) -> Result<Point3> {
        let e = self.e(i)?;
        let p = match e.kind {
            116 => Point3::new(Self::real(e, 0), Self::real(e, 1), Self::real(e, 2)),
            125 => Point3::new(Self::real(e, 0), Self::real(e, 1), 0.0),
            k => return Err(bad(format!("entity {k} is not a point"))),
        };
        Ok(self.placement(i, self.s) * Point3::new(p.x * self.s, p.y * self.s, p.z * self.s))
    }

    /// A direction entity (123), placed (rotation only).
    ///
    /// # Errors
    /// Another entity type or a zero vector.
    pub fn direction(&self, i: usize) -> Result<Vector3> {
        let e = self.e(i)?;
        if e.kind != 123 {
            return Err(bad(format!("entity {} is not a direction", e.kind)));
        }
        let v = Vector3::new(Self::real(e, 0), Self::real(e, 1), Self::real(e, 2));
        let v = self.placement(i, 1.0).transform_vector(v);
        if v.length() < 1e-300 {
            return Err(bad("zero direction"));
        }
        Ok(v.normalized())
    }

    /// The model-space pieces of a curve entity, placed, in centimetres.
    ///
    /// # Errors
    /// An entity that is not a supported curve, or degenerate data.
    pub fn curves(&self, i: usize) -> Result<Vec<Curve3D>> {
        self.curves_scaled(i, self.s, 0)
    }

    /// The pieces of a curve entity in parameter space (no unit scaling).
    ///
    /// # Errors
    /// As [`curves`](Self::curves).
    pub fn param_curves(&self, i: usize) -> Result<Vec<Curve3D>> {
        self.curves_scaled(i, 1.0, 0)
    }

    /// One curve: the pieces of a composite joined into one NURBS curve.
    ///
    /// # Errors
    /// As [`curves`](Self::curves), or pieces that do not join.
    pub fn curve(&self, i: usize) -> Result<Curve3D> {
        let parts = self.curves(i)?;
        join_curves(&parts)
    }

    fn curves_scaled(&self, i: usize, s: f64, depth: usize) -> Result<Vec<Curve3D>> {
        if depth > 32 {
            return Err(bad("composite curves nest too deeply"));
        }
        let e = self.e(i)?;
        let mut out = match e.kind {
            100 => vec![self.arc(e, s)?],
            102 => {
                let n = Self::count(e, 0)?;
                let mut parts = Vec::new();
                for k in 0..n {
                    let c = self
                        .ptr(e, 1 + k)
                        .ok_or_else(|| bad("composite curve member missing"))?;
                    parts.extend(self.curves_scaled(c, s, depth + 1)?);
                }
                parts
            }
            104 => vec![self.conic(e, s)?],
            106 => vec![self.copious(e, s)?],
            110 => vec![self.line(e, s)?],
            112 => vec![self.spline_curve(e, s)?],
            126 => vec![Curve3D::Nurbs(self.nurbs_curve(e, s)?)],
            130 => vec![self.offset_curve(e, s, depth)?],
            k => {
                return Err(TranslatorError::unsupported(format!(
                    "entity {k} is not a curve"
                )));
            }
        };
        let m = self.placement(i, s);
        if m != Matrix4::IDENTITY {
            for c in &mut out {
                c.transform_by(&m).map_err(geom)?;
            }
        }
        Ok(out)
    }

    fn arc(&self, e: &Entity, s: f64) -> Result<Curve3D> {
        let r = |k| Self::real(e, k) * s;
        let (zt, c, a, b) = (r(0), (r(1), r(2)), (r(3), r(4)), (r(5), r(6)));
        let center = Point3::new(c.0, c.1, zt);
        let radius = (a.0 - c.0).hypot(a.1 - c.1);
        if radius <= 0.0 {
            return Err(bad("circular arc of zero radius"));
        }
        let a0 = (a.1 - c.1).atan2(a.0 - c.0);
        let mut a1 = (b.1 - c.1).atan2(b.0 - c.0);
        let full = (a.0 - b.0).hypot(a.1 - b.1) <= 1e-9 * radius.max(1.0);
        if full {
            a1 = a0 + 2.0 * std::f64::consts::PI;
        }
        while a1 <= a0 {
            a1 += 2.0 * std::f64::consts::PI;
        }
        let refv = Vector3::new(a0.cos(), a0.sin(), 0.0);
        Ok(Curve3D::Arc(
            Arc3D::create_by_center(
                center,
                Vector3::new(0.0, 0.0, 1.0),
                refv,
                radius,
                0.0,
                a1 - a0,
            )
            .map_err(geom)?,
        ))
    }

    fn conic(&self, e: &Entity, s: f64) -> Result<Curve3D> {
        let k = |i| Self::real(e, i);
        let (a, b, c, d, ee, f) = (k(0), k(1), k(2), k(3), k(4), k(5));
        let zt = k(6);
        let (p0, p2) = ((k(7), k(8)), (k(9), k(10)));
        let q = |x: f64, y: f64| a * x * x + b * x * y + c * y * y + d * x + ee * y + f;
        let to3 = |x: f64, y: f64| Point3::new(x * s, y * s, zt * s);
        let disc = b * b - 4.0 * a * c;
        if e.form == 1 || (e.form == 0 && disc < 0.0) {
            // An ellipse: centre, axes and the arc counter-clockwise from start to end.
            let det = 4.0 * a * c - b * b;
            if det.abs() < 1e-300 {
                return Err(bad("degenerate ellipse"));
            }
            let cx = (-2.0 * c * d + b * ee) / det;
            let cy = (-2.0 * a * ee + b * d) / det;
            let f0 = f + (d * cx + ee * cy) / 2.0;
            let th = 0.5 * b.atan2(a - c);
            let (st, ct) = th.sin_cos();
            let l1 = a * ct * ct + b * st * ct + c * st * st;
            let l2 = a * st * st - b * st * ct + c * ct * ct;
            let (r1, r2) = ((-f0 / l1).sqrt(), (-f0 / l2).sqrt());
            if !(r1.is_finite() && r2.is_finite() && r1 > 0.0 && r2 > 0.0) {
                return Err(bad("conic is not a real ellipse"));
            }
            let (major, ra, rb) = if r1 >= r2 {
                (Vector3::new(ct, st, 0.0), r1, r2)
            } else {
                (Vector3::new(-st, ct, 0.0), r2, r1)
            };
            let minor = Vector3::new(0.0, 0.0, 1.0).cross(major);
            let t = |p: (f64, f64)| {
                let v = Vector3::new(p.0 - cx, p.1 - cy, 0.0);
                (v.dot(minor) / rb).atan2(v.dot(major) / ra)
            };
            let t0 = t(p0);
            let mut t1 = t(p2);
            if (p0.0 - p2.0).hypot(p0.1 - p2.1) <= 1e-9 * ra.max(1.0) {
                t1 = t0 + 2.0 * std::f64::consts::PI;
            }
            while t1 <= t0 {
                t1 += 2.0 * std::f64::consts::PI;
            }
            return Ok(Curve3D::EllipticalArc(
                EllipticalArc3D::create(
                    to3(cx, cy),
                    Vector3::new(0.0, 0.0, 1.0),
                    major,
                    ra * s,
                    rb * s,
                    t0,
                    t1,
                )
                .map_err(geom)?,
            ));
        }
        // A parabola or hyperbola arc: a rational quadratic with the tangents' meeting
        // point in the middle and the weight from the conic point halfway across.
        let grad = |x: f64, y: f64| (2.0 * a * x + b * y + d, b * x + 2.0 * c * y + ee);
        let (g0, g2) = (grad(p0.0, p0.1), grad(p2.0, p2.1));
        let (t0, t2) = ((-g0.1, g0.0), (-g2.1, g2.0));
        let den = t0.0 * t2.1 - t0.1 * t2.0;
        if den.abs() < 1e-300 {
            return Err(bad("conic arc with parallel end tangents"));
        }
        let al = ((p2.0 - p0.0) * t2.1 - (p2.1 - p0.1) * t2.0) / den;
        let p1 = (p0.0 + al * t0.0, p0.1 + al * t0.1);
        let m = ((p0.0 + p2.0) / 2.0, (p0.1 + p2.1) / 2.0);
        let at = |u: f64| q(m.0 + u * (p1.0 - m.0), m.1 + u * (p1.1 - m.1));
        let (q0, qh, q1) = (at(0.0), at(0.5), at(1.0));
        let qa = 2.0 * q1 - 4.0 * qh + 2.0 * q0;
        let qb = 4.0 * qh - q1 - 3.0 * q0;
        let roots: Vec<f64> = if qa.abs() < 1e-300 {
            vec![-q0 / qb]
        } else {
            let disc = qb * qb - 4.0 * qa * q0;
            if disc < 0.0 {
                return Err(bad("conic arc has no shoulder point"));
            }
            let sq = disc.sqrt();
            vec![(-qb + sq) / (2.0 * qa), (-qb - sq) / (2.0 * qa)]
        };
        let u = roots
            .into_iter()
            .filter(|u| *u > 0.0 && *u < 1.0)
            .min_by(|x, y| (x - 0.5).abs().total_cmp(&(y - 0.5).abs()))
            .ok_or_else(|| bad("conic arc has no shoulder point"))?;
        let w = u / (1.0 - u);
        Ok(Curve3D::Nurbs(construct::conic_arc(
            to3(p0.0, p0.1),
            to3(p1.0, p1.1),
            to3(p2.0, p2.1),
            w,
        )?))
    }

    /// The points of a copious-data entity (106 forms 1-3, 11-13 and 63).
    ///
    /// # Errors
    /// A form this reader does not take.
    pub fn copious_points(&self, e: &Entity, s: f64) -> Result<Vec<Point3>> {
        let ip = Self::int(e, 0)?;
        let n = Self::count(e, 1)?;
        Self::holds(
            e,
            Some(match ip {
                1 => 3 + 2 * n,
                2 => 2 + 3 * n,
                3 => 2 + 6 * n,
                _ => 2,
            }),
        )?;
        let r = |k: usize| Self::real(e, k) * s;
        Ok(match ip {
            1 => {
                let z = r(2);
                (0..n)
                    .map(|k| Point3::new(r(3 + 2 * k), r(4 + 2 * k), z))
                    .collect()
            }
            2 => (0..n)
                .map(|k| Point3::new(r(2 + 3 * k), r(3 + 3 * k), r(4 + 3 * k)))
                .collect(),
            3 => (0..n)
                .map(|k| Point3::new(r(2 + 6 * k), r(3 + 6 * k), r(4 + 6 * k)))
                .collect(),
            _ => return Err(bad(format!("copious data with interpretation flag {ip}"))),
        })
    }

    fn copious(&self, e: &Entity, s: f64) -> Result<Curve3D> {
        if !matches!(e.form, 11..=13 | 63) {
            return Err(TranslatorError::unsupported(format!(
                "copious data form {} is not a curve",
                e.form
            )));
        }
        let mut pts = self.copious_points(e, s)?;
        if e.form == 63
            && pts.first() != pts.last()
            && let Some(p) = pts.first().copied()
        {
            pts.push(p);
        }
        pts.dedup_by(|a, b| a.distance_to(*b) == 0.0);
        if pts.len() < 2 {
            return Err(bad("polyline with fewer than two points"));
        }
        Ok(Curve3D::Polyline(Polyline3D::create(pts).map_err(geom)?))
    }

    fn line(&self, e: &Entity, s: f64) -> Result<Curve3D> {
        let r = |k| Self::real(e, k) * s;
        let (a, b) = (Point3::new(r(0), r(1), r(2)), Point3::new(r(3), r(4), r(5)));
        match e.form {
            1 | 2 => Ok(Curve3D::InfiniteLine(
                InfiniteLine3D::create(a, b - a).map_err(geom)?,
            )),
            _ => Ok(Curve3D::Line(Line3D::create(a, b).map_err(geom)?)),
        }
    }

    fn spline_curve(&self, e: &Entity, s: f64) -> Result<Curve3D> {
        let ndim = Self::int(e, 2)?;
        let n = Self::count(e, 3)?;
        if n == 0 {
            return Err(bad("parametric spline without segments"));
        }
        Self::holds(e, Some(5 + n + 12 * n))?;
        let t: Vec<f64> = (0..=n).map(|k| Self::real(e, 4 + k)).collect();
        let base = 5 + n;
        let mut pts: Vec<Point3> = Vec::new();
        let mut knots = vec![t[0]; 4];
        for k in 0..n {
            let c = |j: usize| Self::real(e, base + 12 * k + j) * s;
            let z = |j: usize| if ndim == 2 && j > 0 { 0.0 } else { c(8 + j) };
            let coeffs: Vec<[f64; 3]> = (0..4).map(|j| [c(j), c(4 + j), z(j)]).collect();
            let h = t[k + 1] - t[k];
            if h <= 0.0 {
                return Err(bad("parametric spline breakpoints do not increase"));
            }
            let b = construct::power_to_bezier(&coeffs, h);
            if pts.is_empty() {
                pts.extend(b);
            } else {
                pts.extend_from_slice(&b[1..]);
            }
            knots.extend(std::iter::repeat_n(
                t[k + 1],
                if k + 1 == n { 4 } else { 3 },
            ));
        }
        Ok(Curve3D::Nurbs(construct::curve(
            &pts,
            &vec![1.0; pts.len()],
            3,
            &knots,
        )?))
    }

    fn nurbs_curve(&self, e: &Entity, s: f64) -> Result<NurbsCurve3> {
        let (k, m) = (Self::count(e, 0)?, Self::count(e, 1)?);
        let n = k + 1;
        let nk = n + m + 1;
        Self::holds(e, Some(6 + nk + 4 * n))?;
        let knots: Vec<f64> = (0..nk).map(|j| Self::real(e, 6 + j)).collect();
        let wb = 6 + nk;
        let weights: Vec<f64> = (0..n).map(|j| Self::real(e, wb + j)).collect();
        let pb = wb + n;
        let pts: Vec<Point3> = (0..n)
            .map(|j| {
                Point3::new(
                    Self::real(e, pb + 3 * j) * s,
                    Self::real(e, pb + 3 * j + 1) * s,
                    Self::real(e, pb + 3 * j + 2) * s,
                )
            })
            .collect();
        let rational = Self::int(e, 4)? == 0 && weights.windows(2).any(|w| w[0] != w[1]);
        let w = if rational { weights } else { vec![1.0; n] };
        let c = construct::curve(&pts, &w, m, &knots)?;
        let (v0, v1) = (e.real(pb + 3 * n), e.real(pb + 3 * n + 1));
        let r = c.parameter_range();
        match (v0, v1) {
            (Some(a), Some(b))
                if a < b
                    && (a > r.start + 1e-12 || b < r.end - 1e-12)
                    && a >= r.start - 1e-12
                    && b <= r.end + 1e-12 =>
            {
                c.extract(a.max(r.start), b.min(r.end))
                    .map_err(|e| TranslatorError::failed(format!("B-spline range: {e}")))
            }
            _ => Ok(c),
        }
    }

    fn offset_curve(&self, e: &Entity, s: f64, depth: usize) -> Result<Curve3D> {
        let base_i = self
            .ptr(e, 0)
            .ok_or_else(|| bad("offset curve without base"))?;
        let base = join_curves(&self.curves_scaled(base_i, s, depth + 1)?)?;
        let flag = Self::int(e, 1)?;
        let (d1, td1, d2, td2) = (
            Self::real(e, 5) * s,
            Self::real(e, 6),
            Self::real(e, 7) * s,
            Self::real(e, 8),
        );
        let v = Vector3::new(Self::real(e, 9), Self::real(e, 10), Self::real(e, 11));
        if v.length() < 1e-300 {
            return Err(bad("offset curve without a plane normal"));
        }
        let v = v.normalized();
        let r = base.parameter_range();
        let dist = move |t: f64| {
            if flag == 2 && (td2 - td1).abs() > 1e-300 {
                d1 + (d2 - d1) * (t - td1) / (td2 - td1)
            } else {
                d1
            }
        };
        let f = |t: f64| -> Option<Point3> {
            let d = base.evaluate(t, 1).ok()?;
            let side = d.d1.cross(v);
            (side.length() > 1e-300).then(|| d.point + side.normalized() * dist(t))
        };
        Ok(Curve3D::Nurbs(construct::approximate_curve(
            &f, r.start, r.end, self.tol,
        )?))
    }

    /// A surface entity in centimetres with its IGES parameterisation.
    ///
    /// # Errors
    /// An entity that is not a supported surface, or degenerate data.
    pub fn surface(&self, i: usize) -> Result<ISurf> {
        self.surface_at(i, 0)
    }

    fn surface_at(&self, i: usize, depth: usize) -> Result<ISurf> {
        if depth > 8 {
            return Err(bad("offset surfaces nest too deeply"));
        }
        let e = self.e(i)?;
        let s = self.s;
        let mut out = match e.kind {
            108 => {
                let n = Vector3::new(Self::real(e, 0), Self::real(e, 1), Self::real(e, 2));
                let l2 = n.dot(n);
                if l2 < 1e-300 {
                    return Err(bad("plane without a normal"));
                }
                let o = n * (Self::real(e, 3) * s / l2);
                ISurf {
                    surface: Surface::Plane(
                        Plane::create(Point3::new(o.x, o.y, o.z), n).map_err(geom)?,
                    ),
                    map: UvMap::None,
                }
            }
            114 => self.spline_surface(e)?,
            118 => {
                let a = self.curve_nurbs(self.ptr(e, 0))?;
                let mut b = self.curve_nurbs(self.ptr(e, 1))?;
                if Self::int(e, 2)? == 1 {
                    b.reverse();
                }
                ISurf {
                    surface: Surface::Nurbs(construct::ruled(&a, &b)?),
                    map: UvMap::Ruled {
                        a: Box::new(Curve3D::Nurbs(a)),
                        b: Box::new(Curve3D::Nurbs(b)),
                    },
                }
            }
            120 => {
                let li = self
                    .ptr(e, 0)
                    .ok_or_else(|| bad("revolution without axis"))?;
                let axis_line = self.curve(li)?;
                let r = axis_line.parameter_range();
                let (Ok(a0), Ok(a1)) =
                    (axis_line.evaluate(r.start, 0), axis_line.evaluate(r.end, 0))
                else {
                    return Err(bad("revolution axis does not evaluate"));
                };
                let (o, axis) = (a0.point, a1.point - a0.point);
                if axis.length() < 1e-300 {
                    return Err(bad("revolution about a zero axis"));
                }
                let gi = self
                    .ptr(e, 1)
                    .ok_or_else(|| bad("revolution without generatrix"))?;
                let g = self.curve(gi)?;
                let gn = g.as_nurbs_curve().map_err(geom)?;
                let (sa, ta) = (Self::real(e, 2), Self::real(e, 3));
                ISurf {
                    surface: Surface::Nurbs(construct::revolve(&gn, o, axis, sa, ta)?),
                    map: UvMap::Revolution {
                        c: Box::new(g),
                        o,
                        axis: axis.normalized(),
                    },
                }
            }
            122 => {
                let c = self.curve(
                    self.ptr(e, 0)
                        .ok_or_else(|| bad("tabulated cylinder without directrix"))?,
                )?;
                let r = c.parameter_range();
                let start = c
                    .evaluate(r.start, 0)
                    .map_err(|e| bad(format!("{e:?}")))?
                    .point;
                let l = Point3::new(
                    Self::real(e, 1) * s,
                    Self::real(e, 2) * s,
                    Self::real(e, 3) * s,
                );
                let d = l - start;
                let n = c.as_nurbs_curve().map_err(geom)?;
                ISurf {
                    surface: Surface::Nurbs(construct::extrude(&n, d)?),
                    map: UvMap::Tabulated { c: Box::new(c), d },
                }
            }
            128 => ISurf {
                surface: Surface::Nurbs(self.nurbs_surface(e)?),
                map: UvMap::Same,
            },
            140 => {
                let d = Self::real(e, 3) * s;
                let base = self.surface_at(
                    self.ptr(e, 4)
                        .ok_or_else(|| bad("offset surface without base"))?,
                    depth + 1,
                )?;
                self.offset_surface(base, d)?
            }
            190..=198 => self.analytic(e)?,
            k => {
                return Err(TranslatorError::unsupported(format!(
                    "entity {k} is not a surface"
                )));
            }
        };
        // The entity's own placement (the curves and points it refers to were placed by
        // theirs already).
        let m = self.placement(i, s);
        if m != Matrix4::IDENTITY {
            out = transformed(out, &m)?;
        }
        Ok(out)
    }

    fn curve_nurbs(&self, i: Option<usize>) -> Result<NurbsCurve3> {
        let i = i.ok_or_else(|| bad("missing curve"))?;
        self.curve(i)?.as_nurbs_curve().map_err(geom)
    }

    fn spline_surface(&self, e: &Entity) -> Result<ISurf> {
        let s = self.s;
        let (m, n) = (Self::count(e, 2)?, Self::count(e, 3)?);
        if m == 0 || n == 0 {
            return Err(bad("parametric spline surface without patches"));
        }
        // The values after the last row of patches are not used, so they may be missing.
        let patches = (48 * m).checked_mul(n + 1).map(|p| p - 48);
        Self::holds(e, patches.and_then(|p| p.checked_add(6 + m + n)))?;
        let tu: Vec<f64> = (0..=m).map(|k| Self::real(e, 4 + k)).collect();
        let tv: Vec<f64> = (0..=n).map(|k| Self::real(e, 5 + m + k)).collect();
        let mut at = 6 + m + n;
        let (cu, cv) = (3 * m + 1, 3 * n + 1);
        let mut net = vec![Point3::new(0.0, 0.0, 0.0); cu * cv];
        let binom = |n: usize, k: usize| -> f64 {
            (0..k).fold(1.0, |acc, j| acc * (n - j) as f64 / (j + 1) as f64)
        };
        // Power to Bézier on the unit interval: b_r = sum_k C(r,k)/C(3,k) a_k.
        let mut conv = [[0.0; 4]; 4];
        for (r, row) in conv.iter_mut().enumerate() {
            for (k, cell) in row.iter_mut().enumerate().take(r + 1) {
                *cell = binom(r, k) / binom(3, k);
            }
        }
        for i in 0..m {
            for j in 0..n {
                let (h, g) = (tu[i + 1] - tu[i], tv[j + 1] - tv[j]);
                let mut coeffs = [[[0.0f64; 3]; 4]; 4];
                for (d, block) in (0..3).zip([0usize, 16, 32]) {
                    for (ku, column) in coeffs.iter_mut().enumerate() {
                        for (kv, cell) in column.iter_mut().enumerate() {
                            let v = Self::real(e, at + block + ku + 4 * kv);
                            cell[d] = v
                                * h.powi(i32::try_from(ku).unwrap_or(0))
                                * g.powi(i32::try_from(kv).unwrap_or(0));
                        }
                    }
                }
                for r in 0..4 {
                    for c in 0..4 {
                        let mut p = [0.0; 3];
                        for (ku, cr) in conv[r].iter().enumerate() {
                            for (kv, cc) in conv[c].iter().enumerate() {
                                let f = cr * cc;
                                if f != 0.0 {
                                    for d in 0..3 {
                                        p[d] += f * coeffs[ku][kv][d];
                                    }
                                }
                            }
                        }
                        net[(3 * i + r) * cv + 3 * j + c] =
                            Point3::new(p[0] * s, p[1] * s, p[2] * s);
                    }
                }
                at += 48;
            }
            // The values after each row of patches are not used.
            at += 48;
        }
        let knots = |t: &[f64]| {
            let mut k = vec![t[0]; 4];
            for (idx, v) in t.iter().enumerate().skip(1) {
                k.extend(std::iter::repeat_n(
                    *v,
                    if idx + 1 == t.len() { 4 } else { 3 },
                ));
            }
            k
        };
        Ok(ISurf {
            surface: Surface::Nurbs(construct::surface(
                3,
                3,
                cu,
                cv,
                &net,
                &[],
                &knots(&tu),
                &knots(&tv),
            )?),
            map: UvMap::Same,
        })
    }

    fn nurbs_surface(&self, e: &Entity) -> Result<cw_nurbs::NurbsSurface> {
        let s = self.s;
        let (k1, k2) = (Self::count(e, 0)?, Self::count(e, 1)?);
        let (m1, m2) = (Self::count(e, 2)?, Self::count(e, 3)?);
        let (n1, n2) = (k1 + 1, k2 + 1);
        let (a, b) = (n1 + m1 + 1, n2 + m2 + 1);
        let net = n1.checked_mul(n2).and_then(|n| n.checked_mul(4));
        Self::holds(e, net.and_then(|n| n.checked_add(9 + a + b)))?;
        let mut at = 9;
        let ku: Vec<f64> = (0..a).map(|j| Self::real(e, at + j)).collect();
        at += a;
        let kv: Vec<f64> = (0..b).map(|j| Self::real(e, at + j)).collect();
        at += b;
        let mut w = vec![1.0; n1 * n2];
        let mut pts = vec![Point3::new(0.0, 0.0, 0.0); n1 * n2];
        // The first index runs fastest in the file; the net here is u-major.
        for j in 0..n2 {
            for i in 0..n1 {
                w[i * n2 + j] = Self::real(e, at + j * n1 + i);
            }
        }
        at += n1 * n2;
        for j in 0..n2 {
            for i in 0..n1 {
                let o = at + 3 * (j * n1 + i);
                pts[i * n2 + j] = Point3::new(
                    Self::real(e, o) * s,
                    Self::real(e, o + 1) * s,
                    Self::real(e, o + 2) * s,
                );
            }
        }
        at += 3 * n1 * n2;
        let rational = Self::int(e, 6)? == 0 && w.windows(2).any(|p| p[0] != p[1]);
        if !rational {
            w = vec![1.0; n1 * n2];
        }
        let srf = construct::surface(m1, m2, n1, n2, &pts, &w, &ku, &kv)?;
        let lim: Vec<Option<f64>> = (0..4).map(|k| e.real(at + k)).collect();
        if let [Some(u0), Some(u1), Some(v0), Some(v1)] = lim[..] {
            let (ur, vr) = (srf.u_range(), srf.v_range());
            let inside = u0 < u1
                && v0 < v1
                && u0 >= ur.start - 1e-12
                && u1 <= ur.end + 1e-12
                && v0 >= vr.start - 1e-12
                && v1 <= vr.end + 1e-12;
            let smaller = u0 > ur.start + 1e-12
                || u1 < ur.end - 1e-12
                || v0 > vr.start + 1e-12
                || v1 < vr.end - 1e-12;
            if inside && smaller {
                return srf
                    .extract(
                        u0.max(ur.start),
                        u1.min(ur.end),
                        v0.max(vr.start),
                        v1.min(vr.end),
                    )
                    .map_err(|e| TranslatorError::failed(format!("B-spline surface range: {e}")));
            }
        }
        Ok(srf)
    }

    fn analytic(&self, e: &Entity) -> Result<ISurf> {
        let s = self.s;
        let p = |k: usize| -> Result<Point3> {
            self.point(
                self.ptr(e, k)
                    .ok_or_else(|| bad("analytic surface without point"))?,
            )
        };
        let dir = |k: usize| -> Result<Vector3> {
            self.direction(
                self.ptr(e, k)
                    .ok_or_else(|| bad("analytic surface without direction"))?,
            )
        };
        let frame = |z: Vector3, refk: Option<usize>| -> Result<(Vector3, Vector3)> {
            let x = match refk {
                Some(k) if e.form == 1 => dir(k)?,
                _ => z.arbitrary_perpendicular(),
            };
            let x = (x - z * x.dot(z)).normalized();
            Ok((x, z.cross(x)))
        };
        let analytic = |kind, o, x, y, z, r, k| UvMap::Analytic {
            kind,
            o,
            x,
            y,
            z,
            r,
            k,
        };
        Ok(match e.kind {
            190 => {
                let o = p(0)?;
                let n = dir(1)?;
                if e.form == 1 {
                    let (x, y) = frame(n, Some(2))?;
                    ISurf {
                        surface: Surface::Plane(
                            Plane::create_using_directions(o, x, y).map_err(geom)?,
                        ),
                        map: UvMap::Plane { o, x, y },
                    }
                } else {
                    ISurf {
                        surface: Surface::Plane(Plane::create(o, n).map_err(geom)?),
                        map: UvMap::None,
                    }
                }
            }
            192 => {
                let (o, z, r) = (p(0)?, dir(1)?, Self::real(e, 2) * s);
                let (x, y) = frame(z, Some(3))?;
                ISurf {
                    surface: Surface::Cylinder(Cylinder::create(o, z, r).map_err(geom)?),
                    map: analytic(192, o, x, y, z, r, 0.0),
                }
            }
            194 => {
                let (o, z, r) = (p(0)?, dir(1)?, Self::real(e, 2) * s);
                let ang = Self::real(e, 3).to_radians();
                let (x, y) = frame(z, Some(4))?;
                ISurf {
                    surface: Surface::Cone(Cone::create(o, z, r, ang).map_err(geom)?),
                    map: analytic(194, o, x, y, z, r, ang),
                }
            }
            196 => {
                let (o, r) = (p(0)?, Self::real(e, 1) * s);
                let z = if e.form == 1 {
                    dir(2)?
                } else {
                    Vector3::new(0.0, 0.0, 1.0)
                };
                let (x, y) = frame(z, Some(3))?;
                ISurf {
                    surface: Surface::Sphere(Sphere::create(o, r).map_err(geom)?),
                    map: analytic(196, o, x, y, z, r, 0.0),
                }
            }
            198 => {
                let (o, z) = (p(0)?, dir(1)?);
                let (rr, r) = (Self::real(e, 2) * s, Self::real(e, 3) * s);
                let (x, y) = frame(z, Some(4))?;
                ISurf {
                    surface: Surface::Torus(Torus::create(o, z, rr, r).map_err(geom)?),
                    map: analytic(198, o, x, y, z, rr, r),
                }
            }
            k => {
                return Err(TranslatorError::unsupported(format!(
                    "entity {k} is not a surface"
                )));
            }
        })
    }

    fn offset_surface(&self, base: ISurf, d: f64) -> Result<ISurf> {
        // The distance along the kernel normal.
        let dk = if base.kernel_agrees() { d } else { -d };
        let exact = match &base.surface {
            Surface::Plane(p) => {
                let n = p.normal().normalized();
                Some(Surface::Plane(
                    Plane::create_using_directions(
                        p.origin() + n * dk,
                        p.u_direction(),
                        p.v_direction(),
                    )
                    .map_err(geom)?,
                ))
            }
            Surface::Cylinder(c) if c.radius() + dk > 0.0 => Some(Surface::Cylinder(
                Cylinder::create(c.origin(), c.axis(), c.radius() + dk).map_err(geom)?,
            )),
            Surface::Sphere(sp) if sp.radius() + dk > 0.0 => Some(Surface::Sphere(
                Sphere::create(sp.origin(), sp.radius() + dk).map_err(geom)?,
            )),
            Surface::Torus(t) if t.minor_radius() + dk > 0.0 => Some(Surface::Torus(
                Torus::create(
                    t.origin(),
                    t.axis(),
                    t.major_radius(),
                    t.minor_radius() + dk,
                )
                .map_err(geom)?,
            )),
            Surface::Cone(c) => {
                let h = c.half_angle();
                let r = c.radius() + dk / h.cos();
                (r >= 0.0)
                    .then(|| Cone::create(c.origin(), c.axis(), r, h).map(Surface::Cone))
                    .transpose()
                    .map_err(geom)?
            }
            _ => None,
        };
        let surface = match exact {
            Some(s) => s,
            None => {
                let (ur, vr) = (base.surface.u_range(), base.surface.v_range());
                if !(ur.start.is_finite()
                    && ur.end.is_finite()
                    && vr.start.is_finite()
                    && vr.end.is_finite())
                {
                    return Err(TranslatorError::unsupported(
                        "offset of an unbounded surface",
                    ));
                }
                let b = &base.surface;
                let f = |u: f64, v: f64| -> Option<Point3> {
                    let dd = b.evaluate(Point2::new(u, v), 1).ok()?;
                    let n = dd.du.cross(dd.dv);
                    (n.length() > 1e-300).then(|| dd.point + n.normalized() * dk)
                };
                Surface::Nurbs(construct::approximate_surface(
                    &f,
                    (ur.start, ur.end),
                    (vr.start, vr.end),
                    self.tol,
                )?)
            }
        };
        let map = match base.map {
            UvMap::None => UvMap::None,
            _ => UvMap::Offset {
                base: Box::new(base),
                d,
            },
        };
        Ok(ISurf { surface, map })
    }
}

/// A surface moved by a placement.
fn transformed(mut s: ISurf, m: &Matrix4) -> Result<ISurf> {
    s.surface.transform_by(m).map_err(geom)?;
    let v = |x: Vector3| m.transform_vector(x);
    s.map = match s.map {
        UvMap::Same => UvMap::Same,
        UvMap::None => UvMap::None,
        UvMap::Plane { o, x, y } => UvMap::Plane {
            o: *m * o,
            x: v(x),
            y: v(y),
        },
        UvMap::Analytic {
            kind,
            o,
            x,
            y,
            z,
            r,
            k,
        } => UvMap::Analytic {
            kind,
            o: *m * o,
            x: v(x),
            y: v(y),
            z: v(z),
            r,
            k,
        },
        UvMap::Ruled { mut a, mut b } => {
            a.transform_by(m).map_err(geom)?;
            b.transform_by(m).map_err(geom)?;
            UvMap::Ruled { a, b }
        }
        UvMap::Revolution { mut c, o, axis } => {
            c.transform_by(m).map_err(geom)?;
            UvMap::Revolution {
                c,
                o: *m * o,
                axis: v(axis).normalized(),
            }
        }
        UvMap::Tabulated { mut c, d } => {
            c.transform_by(m).map_err(geom)?;
            UvMap::Tabulated { c, d: v(d) }
        }
        UvMap::Offset { base, d } => UvMap::Offset {
            base: Box::new(transformed(*base, m)?),
            d,
        },
    };
    Ok(s)
}

/// Curve pieces joined into one curve (a single piece is kept as it is; several become
/// one NURBS curve, each piece degree-raised to the highest degree).
///
/// # Errors
/// No pieces, or a piece with no NURBS form.
pub fn join_curves(parts: &[Curve3D]) -> Result<Curve3D> {
    match parts {
        [] => Err(bad("empty composite curve")),
        [one] => Ok(one.clone()),
        _ => {
            let mut ns: Vec<NurbsCurve3> = parts
                .iter()
                .map(|c| c.as_nurbs_curve().map_err(geom).map(|n| n.to_clamped()))
                .collect::<Result<_>>()?;
            let p = ns.iter().map(NurbsCurve3::degree).max().unwrap_or(1);
            for n in &mut ns {
                n.elevate_degree(p - n.degree());
            }
            let mut acc = construct::reparametrized(&ns[0], 0.0, 1.0)?;
            for (k, n) in ns.iter().enumerate().skip(1) {
                let next = construct::reparametrized(n, k as f64, k as f64 + 1.0)?;
                acc = acc.merge(&next);
            }
            Ok(Curve3D::Nurbs(acc))
        }
    }
}

/// The parameter value of a parameter-space point (the pieces of a parameter-space
/// curve sampled as `(u, v)` pairs).
#[must_use]
pub fn uv(p: Point3) -> (f64, f64) {
    (p.x, p.y)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::formats::iges::file::Entity;
    use std::f64::consts::PI;

    fn reals(v: &[f64]) -> Vec<Param> {
        v.iter().map(|x| Param::Real(*x)).collect()
    }

    fn geo(f: &IgesFile) -> Geo<'_> {
        Geo {
            f,
            s: 0.1,
            tol: 1e-6,
        }
    }

    /// Counts far above an entity's data fail the entity; nothing is made of their size.
    #[test]
    fn counts_that_outrun_the_data_are_refused() {
        let huge = 9.0e15;
        for (kind, counts) in [
            (128, vec![huge, huge, 3.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (128, vec![50.0, 50.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (128, vec![3.0, 3.0, huge, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
            (126, vec![huge, 3.0, 0.0, 0.0, 0.0, 0.0]),
            (126, vec![3.0, huge, 0.0, 0.0, 0.0, 0.0]),
            (114, vec![3.0, 1.0, huge, huge]),
            (114, vec![3.0, 1.0, 9.0, 9.0]),
            (112, vec![3.0, 1.0, 3.0, huge]),
            (106, vec![2.0, huge]),
            (102, vec![huge]),
        ] {
            let mut p = reals(&counts);
            p.extend(reals(&[0.5; 60]));
            let form = if kind == 106 { 12 } else { 0 };
            let f = IgesFile {
                entities: vec![Entity::new(kind, form, p)],
                ..IgesFile::default()
            };
            let g = geo(&f);
            let failed = if matches!(kind, 114 | 128) {
                g.surface(0).is_err()
            } else {
                g.curve(0).is_err()
            };
            assert!(failed, "{kind} {counts:?}");
        }
    }

    /// Curves that are made of themselves end in an error.
    #[test]
    fn curves_that_refer_to_themselves_are_refused() {
        let mut offset = vec![Param::Ptr(0), Param::Int(1)];
        offset.extend(reals(&[
            0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0,
        ]));
        for (kind, p) in [(130, offset), (102, vec![Param::Int(1), Param::Ptr(0)])] {
            let f = IgesFile {
                entities: vec![Entity::new(kind, 0, p)],
                ..IgesFile::default()
            };
            assert!(geo(&f).curve(0).is_err(), "{kind}");
        }
    }

    /// A surface of one patch and its twin without the last coordinate.
    #[test]
    fn a_surface_short_of_one_coordinate_is_refused() {
        let mut p = reals(&[1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
        p.extend(reals(&[0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0]));
        p.extend(reals(&[1.0; 4]));
        p.extend(reals(&[
            0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 5.0,
        ]));
        let read = |p: Vec<Param>| {
            let f = IgesFile {
                entities: vec![Entity::new(128, 0, p)],
                ..IgesFile::default()
            };
            geo(&f).surface(0).is_ok()
        };
        let short = p[..p.len() - 1].to_vec();
        assert!(read(p));
        assert!(!read(short));
    }

    fn pt(c: &Curve3D, t: f64) -> Point3 {
        c.evaluate(t, 0).unwrap().point
    }

    #[test]
    fn arcs_conics_and_placement() {
        let mut f = IgesFile::default();
        // A 124 turning a quarter about z and moving 10 mm along x.
        f.entities.push(Entity::new(
            124,
            0,
            reals(&[0.0, -1.0, 0.0, 10.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]),
        ));
        let mut arc = Entity::new(100, 0, reals(&[5.0, 0.0, 0.0, 20.0, 0.0, 0.0, 20.0]));
        arc.transform = Some(0);
        f.entities.push(arc);
        // An ellipse x^2/400 + y^2/100 = 1 from (20,0) to (-20,0).
        f.entities.push(Entity::new(
            104,
            1,
            reals(&[
                1.0 / 400.0,
                0.0,
                1.0 / 100.0,
                0.0,
                0.0,
                -1.0,
                0.0,
                20.0,
                0.0,
                -20.0,
                0.0,
            ]),
        ));
        // A parabola y = x^2 (x^2 - y = 0) from (-1,1) to (2,4).
        f.entities.push(Entity::new(
            104,
            3,
            reals(&[1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, -1.0, 1.0, 2.0, 4.0]),
        ));
        // A hyperbola x^2 - y^2 = 1 from (1,0) to (2, sqrt 3).
        f.entities.push(Entity::new(
            104,
            2,
            reals(&[
                1.0,
                0.0,
                -1.0,
                0.0,
                0.0,
                -1.0,
                0.0,
                1.0,
                0.0,
                2.0,
                3f64.sqrt(),
            ]),
        ));
        let g = geo(&f);
        let a = g.curve(1).unwrap();
        let r = a.parameter_range();
        // Quarter arc radius 2 cm about (0,0,0.5) cm, turned and moved by 1 cm.
        assert!(pt(&a, r.start).distance_to(Point3::new(1.0, 2.0, 0.5)) < 1e-12);
        assert!(pt(&a, r.end).distance_to(Point3::new(-1.0, 0.0, 0.5)) < 1e-12);
        let e = g.curve(2).unwrap();
        let r = e.parameter_range();
        assert!((r.end - r.start - PI).abs() < 1e-12);
        let mid = pt(&e, 0.5 * (r.start + r.end));
        assert!(
            mid.distance_to(Point3::new(0.0, 1.0, 0.0)) < 1e-12,
            "{mid:?}"
        );
        for (k, check) in [(3usize, 0usize), (4, 1)] {
            let c = g.curve(k).unwrap();
            let r = c.parameter_range();
            for t in [0.1, 0.5, 0.8] {
                let p = pt(&c, r.start + t * (r.end - r.start));
                let (x, y) = (p.x * 10.0, p.y * 10.0);
                let v = if check == 0 {
                    x * x - y
                } else {
                    x * x - y * y - 1.0
                };
                assert!(v.abs() < 1e-9, "{k} {t} {v}");
            }
        }
    }

    #[test]
    fn splines_and_surfaces() {
        let mut f = IgesFile::default();
        // A 112 of two cubic segments in 3D: x = t, y = t^2, z = 0 on [0,1] then [1,2].
        let mut p = vec![
            Param::Int(3),
            Param::Int(2),
            Param::Int(3),
            Param::Int(2),
            Param::Real(0.0),
            Param::Real(1.0),
            Param::Real(2.0),
        ];
        p.extend(reals(&[
            0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        ]));
        p.extend(reals(&[
            1.0, 1.0, 0.0, 0.0, 1.0, 2.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0,
        ]));
        f.entities.push(Entity::new(112, 0, p));
        // A 128: the bilinear patch over [0,10]^2 at z = x y / 10.
        let mut s = vec![
            Param::Int(1),
            Param::Int(1),
            Param::Int(1),
            Param::Int(1),
            Param::Int(0),
            Param::Int(0),
            Param::Int(1),
            Param::Int(0),
            Param::Int(0),
        ];
        s.extend(reals(&[
            0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
        ]));
        s.extend(reals(&[
            0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 10.0,
        ]));
        s.extend(reals(&[0.0, 1.0, 0.0, 1.0]));
        f.entities.push(Entity::new(128, 0, s));
        let g = Geo {
            f: &f,
            s: 1.0,
            tol: 1e-6,
        };
        let c = g.curve(0).unwrap();
        for t in [0.0, 0.5, 1.0, 1.5, 2.0] {
            let q = pt(&c, t);
            assert!(
                q.distance_to(Point3::new(t, t * t, 0.0)) < 1e-12,
                "{t} {q:?}"
            );
        }
        let srf = g.surface(1).unwrap();
        let q = srf.eval(0.25, 0.5).unwrap();
        assert!(q.distance_to(Point3::new(2.5, 5.0, 1.25)) < 1e-12);
        assert!(srf.kernel_agrees());
    }

    #[test]
    fn analytic_maps_and_normals() {
        let mut f = IgesFile::default();
        f.entities
            .push(Entity::new(116, 0, reals(&[0.0, 0.0, 0.0])));
        f.entities
            .push(Entity::new(123, 0, reals(&[0.0, 0.0, 1.0])));
        f.entities
            .push(Entity::new(123, 0, reals(&[1.0, 0.0, 0.0])));
        let ptrs = |v: &[Param]| v.to_vec();
        f.entities.push(Entity::new(
            192,
            1,
            ptrs(&[
                Param::Ptr(0),
                Param::Ptr(1),
                Param::Real(20.0),
                Param::Ptr(2),
            ]),
        ));
        f.entities.push(Entity::new(
            194,
            1,
            ptrs(&[
                Param::Ptr(0),
                Param::Ptr(1),
                Param::Real(20.0),
                Param::Real(30.0),
                Param::Ptr(2),
            ]),
        ));
        f.entities.push(Entity::new(
            196,
            1,
            ptrs(&[
                Param::Ptr(0),
                Param::Real(20.0),
                Param::Ptr(1),
                Param::Ptr(2),
            ]),
        ));
        f.entities.push(Entity::new(
            198,
            1,
            ptrs(&[
                Param::Ptr(0),
                Param::Ptr(1),
                Param::Real(50.0),
                Param::Real(10.0),
                Param::Ptr(2),
            ]),
        ));
        let g = geo(&f);
        let cyl = g.surface(3).unwrap();
        assert!(
            cyl.eval(90.0, 3.0)
                .unwrap()
                .distance_to(Point3::new(0.0, 2.0, 3.0))
                < 1e-12
        );
        assert!(cyl.kernel_agrees());
        let cone = g.surface(4).unwrap();
        let q = cone.eval(0.0, 1.0).unwrap();
        assert!(q.distance_to(Point3::new(2.0 + 0.5, 0.0, 3f64.sqrt() / 2.0)) < 1e-12);
        assert!(cone.kernel_agrees());
        let sph = g.surface(5).unwrap();
        assert!(
            sph.eval(0.0, 90.0)
                .unwrap()
                .distance_to(Point3::new(0.0, 0.0, 2.0))
                < 1e-12
        );
        assert!(sph.kernel_agrees());
        let tor = g.surface(6).unwrap();
        // Tube angle 0 on the outer equator, at major angle 360 - v.
        assert!(
            tor.eval(0.0, 270.0)
                .unwrap()
                .distance_to(Point3::new(0.0, 6.0, 0.0))
                < 1e-12
        );
        let n = tor.normal(0.0, 270.0).unwrap();
        let k = tor.kernel_agrees();
        // The kernel torus has the outward normal; the IGES map's sense decides.
        assert_eq!(k, n.dot(Vector3::new(0.0, 1.0, 0.0)) > 0.0);
    }
}
