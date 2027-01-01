//! The STEP reader: units, the product and assembly structure, B-Rep bodies (manifold
//! solids, solids with voids, faceted solids and shell-based surface models) on the
//! analytic, B-spline and swept surfaces, body colours and material properties.

use std::collections::HashMap;

use cw_geom::{
    Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, InfiniteLine3D, Line3D, NurbsCurve3,
    NurbsSurface, NurbsSurfaceProperties, Plane, Polyline3D, Sphere, Surface, Torus,
};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Matrix4, Point3, Vector3};

use super::p21::{Exchange, Param, Record};
use crate::atf::model::{
    AtfData, AtfMesh, AtfNode, Material, NodeId, RenderStyle, Rgba, Universe, mul,
};
use crate::atf::processor::{EventManager, Severity};
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::formats::exchange::{
    XBody, XCoedge, XEdge, XFace, XShell, face_walk, to_body, trim_curve,
};
use crate::units::AtfUnit;

#[path = "read_pmi.rs"]
pub mod pmi;

fn bad(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::file(FileErrorCode::InvalidFile, msg)
}

/// A placement frame.
#[derive(Clone, Copy, Debug)]
struct Frame {
    o: Point3,
    x: Vector3,
    z: Vector3,
}

impl Frame {
    fn y(&self) -> Vector3 {
        self.z.cross(self.x)
    }

    /// The matrix taking local coordinates to this frame.
    fn matrix(&self) -> Matrix4 {
        let y = self.y();
        let mut m = Matrix4::IDENTITY;
        for (c, v) in [self.x, y, self.z].iter().enumerate() {
            m.m[0][c] = v.x;
            m.m[1][c] = v.y;
            m.m[2][c] = v.z;
        }
        m.m[0][3] = self.o.x;
        m.m[1][3] = self.o.y;
        m.m[2][3] = self.o.z;
        m
    }
}

/// Reads geometry and topology out of one exchange structure, in centimetres.
pub struct Reader<'a> {
    ex: &'a Exchange,
    /// File length unit to centimetres.
    scale: f64,
    /// File plane-angle unit to radians.
    angle: f64,
}

impl std::fmt::Debug for Reader<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Reader")
            .field("scale", &self.scale)
            .finish()
    }
}

fn param(r: &Record, i: usize) -> Result<&Param> {
    r.params
        .get(i)
        .ok_or_else(|| bad(format!("{} lacks parameter {}", r.name, i + 1)))
}

/// A sense or orientation; one that is there and is neither true nor false is no answer.
fn flag(p: &Param) -> Result<bool> {
    match p {
        Param::Unset | Param::Derived => Ok(true),
        p => p.as_bool().ok_or_else(|| bad("expected true or false")),
    }
}

/// Records that place or describe a representation's geometry and are none themselves.
fn is_helper(name: &str) -> bool {
    [
        "AXIS",
        "CARTESIAN_",
        "DIRECTION",
        "PLACEMENT",
        "CAMERA",
        "COORDINATES_LIST",
        "ANNOTATION",
        "DRAUGHTING",
        "TESSELLATED_ANNOTATION",
    ]
    .iter()
    .any(|start| name.starts_with(start))
        || name.ends_with("REPRESENTATION_ITEM")
        || name.ends_with("STYLED_ITEM")
        || name.ends_with("CALLOUT")
}

/// Geometry of any kind that no product comes to, with its type: the items of shape
/// representations not in `held`, and bodies, meshes and curve sets that nothing uses. What
/// the held items are made of is reached through them.
fn unreached(ex: &Exchange, held: &std::collections::HashSet<u64>) -> Vec<(u64, String)> {
    let mut reached = std::collections::HashSet::new();
    let mut todo: Vec<u64> = held.iter().copied().collect();
    while let Some(id) = todo.pop() {
        if reached.insert(id) {
            for r in ex.get(id).into_iter().flatten() {
                r.params.iter().for_each(|p| references(p, &mut todo));
            }
        }
    }
    // What is used by something other than its look, its layer and its representation.
    let mut used = std::collections::HashSet::new();
    let mut listed = std::collections::BTreeSet::new();
    for &id in &ex.order {
        for r in ex.get(id).into_iter().flatten() {
            let n = r.name.as_str();
            let mut named = Vec::new();
            r.params.iter().for_each(|p| references(p, &mut named));
            if n.ends_with("REPRESENTATION") {
                if n.ends_with("SHAPE_REPRESENTATION")
                    || n == "CONSTRUCTIVE_GEOMETRY_REPRESENTATION"
                {
                    listed.extend(rep_items(ex, id));
                }
            } else if !(n.ends_with("STYLED_ITEM")
                || matches!(
                    n,
                    "PRESENTATION_LAYER_ASSIGNMENT"
                        | "INVISIBILITY"
                        | "GEOMETRIC_ITEM_SPECIFIC_USAGE"
                        | "ITEM_IDENTIFIED_REPRESENTATION_USAGE"
                ))
            {
                used.extend(named);
            }
        }
    }
    let read =
        |n: &str| BODY_ITEMS.contains(&n) || MESH_ITEMS.contains(&n) || SET_ITEMS.contains(&n);
    ex.order
        .iter()
        .filter(|id| !reached.contains(id))
        .filter_map(|&id| {
            let records = ex.get(id)?;
            let name = records
                .iter()
                .find(|r| read(&r.name))
                .or_else(|| records.first())?
                .name
                .as_str();
            let geometry =
                (listed.contains(&id) && !is_helper(name)) || (read(name) && !used.contains(&id));
            geometry.then(|| (id, name.to_owned()))
        })
        .collect()
}

/// Every record a value refers to.
fn references(p: &Param, out: &mut Vec<u64>) {
    match p {
        Param::List(l) => l.iter().for_each(|p| references(p, out)),
        Param::Typed(_, p) => references(p, out),
        p => out.extend(p.as_ref()),
    }
}

impl<'a> Reader<'a> {
    fn rec(&self, id: u64) -> Result<&'a [Record]> {
        self.ex
            .get(id)
            .ok_or_else(|| bad(format!("missing instance #{id}")))
    }

    fn simple(&self, id: u64) -> Result<&'a Record> {
        let recs = self.rec(id)?;
        recs.first()
            .filter(|_| recs.len() == 1)
            .ok_or_else(|| bad(format!("#{id} is not a simple instance")))
    }

    fn by_name(&self, id: u64, name: &str) -> Result<&'a Record> {
        self.ex
            .record(id, name)
            .ok_or_else(|| bad(format!("#{id} is not a {name}")))
    }

    fn reference(&self, p: &Param) -> Result<u64> {
        p.as_ref().ok_or_else(|| bad("expected a reference"))
    }

    fn real(p: &Param) -> Result<f64> {
        p.as_f64().ok_or_else(|| bad("expected a real"))
    }

    fn point(&self, id: u64) -> Result<Point3> {
        let r = self.by_name(id, "CARTESIAN_POINT")?;
        let c: Vec<f64> = param(r, 1)?
            .as_list()
            .ok_or_else(|| bad("point coordinates"))?
            .iter()
            .map(Self::real)
            .collect::<Result<_>>()?;
        if !(1..=3).contains(&c.len()) {
            return Err(bad(format!("#{id} has {} coordinates", c.len())));
        }
        // A point of fewer dimensions lies on the axes it does not name.
        let s = self.scale;
        Ok(Point3::new(
            c.first().copied().unwrap_or(0.0) * s,
            c.get(1).copied().unwrap_or(0.0) * s,
            c.get(2).copied().unwrap_or(0.0) * s,
        ))
    }

    fn direction(&self, id: u64) -> Result<Vector3> {
        let r = self.by_name(id, "DIRECTION")?;
        let c: Vec<f64> = param(r, 1)?
            .as_list()
            .ok_or_else(|| bad("direction ratios"))?
            .iter()
            .map(Self::real)
            .collect::<Result<_>>()?;
        if !(1..=3).contains(&c.len()) {
            return Err(bad(format!("#{id} has {} coordinates", c.len())));
        }
        // A point of fewer dimensions lies on the axes it does not name.
        let v = Vector3::new(
            c.first().copied().unwrap_or(0.0),
            c.get(1).copied().unwrap_or(0.0),
            c.get(2).copied().unwrap_or(0.0),
        );
        if v.length() == 0.0 {
            return Err(bad(format!("zero direction #{id}")));
        }
        Ok(v.normalized())
    }

    fn opt_direction(&self, p: Option<&Param>, default: Vector3) -> Result<Vector3> {
        match p.and_then(Param::as_ref) {
            Some(id) => self.direction(id),
            None => Ok(default),
        }
    }

    fn placement(&self, id: u64) -> Result<Frame> {
        let r = self.by_name(id, "AXIS2_PLACEMENT_3D")?;
        let o = self.point(self.reference(param(r, 1)?)?)?;
        let z = self.opt_direction(r.params.get(2), Vector3::new(0.0, 0.0, 1.0))?;
        let x0 = self.opt_direction(r.params.get(3), Vector3::new(1.0, 0.0, 0.0))?;
        let mut x = x0 - z * x0.dot(z);
        if x.length() < 1e-12 {
            x = z.arbitrary_perpendicular();
        }
        Ok(Frame {
            o,
            x: x.normalized(),
            z,
        })
    }

    /// Expand multiplicities against the control net, accepting both full
    /// vectors and files which omit one copy of each end knot.
    fn knots(mults: &Param, knots: &Param, n: usize, degree: usize) -> Result<Vec<f64>> {
        if degree == 0 || degree >= n {
            return Err(bad("spline degree outside control net"));
        }
        let m = mults.as_list().ok_or_else(|| bad("knot multiplicities"))?;
        let k = knots.as_list().ok_or_else(|| bad("knots"))?;
        if m.len() != k.len() || m.len() < 2 {
            return Err(bad("knot arrays have different or incomplete lengths"));
        }
        let size = n + degree + 1;
        let mut out = Vec::with_capacity(size);
        for (m, k) in m.iter().zip(k) {
            let copies = m
                .as_i64()
                .and_then(|v| usize::try_from(v).ok())
                .ok_or_else(|| bad("knot multiplicity"))?;
            let value = Self::real(k)?;
            if copies == 0
                || copies > size - out.len()
                || !value.is_finite()
                || out.last().is_some_and(|&prev| prev > value)
            {
                return Err(bad("invalid spline knot sequence"));
            }
            out.extend(std::iter::repeat_n(value, copies));
        }
        if out.len() + 2 == size {
            out.insert(0, out[0]);
            out.push(out[out.len() - 1]);
        }
        if out.len() != size {
            return Err(bad("spline knot count"));
        }
        Ok(out)
    }

    /// STEP's named knot families carry no explicit values. Uniform
    /// profiles are unclamped. Quasi-uniform profiles have repeated ends.
    fn spline_axis(
        kind: &Record,
        first: usize,
        axis: usize,
        n: usize,
        degree: usize,
    ) -> Result<Vec<f64>> {
        if degree == 0 || degree >= n {
            return Err(bad("degree outside control net"));
        }
        let size = n + degree + 1;
        let clamped = match kind.name.as_str() {
            "BEZIER_CURVE" | "BEZIER_SURFACE" => {
                if n != degree + 1 {
                    return Err(bad("Bezier control point count"));
                }
                true
            }
            "QUASI_UNIFORM_CURVE" | "QUASI_UNIFORM_SURFACE" => true,
            "UNIFORM_CURVE" | "UNIFORM_SURFACE" => false,
            _ => {
                let offset = usize::from(kind.name == "B_SPLINE_SURFACE_WITH_KNOTS");
                return Self::knots(
                    param(kind, first + axis)?,
                    param(kind, first + axis + 1 + offset)?,
                    n,
                    degree,
                );
            }
        };
        Ok((0..size)
            .map(|j| {
                if clamped {
                    j.saturating_sub(degree).min(n - degree) as f64
                } else {
                    j as f64
                }
            })
            .collect())
    }

    fn curve(&self, mut id: u64) -> Result<Curve3D> {
        // Unwrap aliases iteratively. A self-referential entity must not
        // recurse until the stack runs out.
        let mut seen = std::collections::HashSet::new();
        while let [r] = self.rec(id)? {
            if !matches!(
                r.name.as_str(),
                "SURFACE_CURVE"
                    | "SEAM_CURVE"
                    | "INTERSECTION_CURVE"
                    | "BOUNDED_SURFACE_CURVE"
                    | "TRIMMED_CURVE"
            ) {
                break;
            }
            if !seen.insert(id) {
                return Err(bad("recursive curve definition"));
            }
            id = self.reference(param(r, 1)?)?;
        }
        let geom = |e: cw_geom::GeomError| bad(format!("curve #{id}: {e}"));
        let recs = self.rec(id)?;
        if let Some(b) = recs.iter().find(|r| {
            matches!(
                r.name.as_str(),
                "B_SPLINE_CURVE_WITH_KNOTS"
                    | "BEZIER_CURVE"
                    | "UNIFORM_CURVE"
                    | "QUASI_UNIFORM_CURVE"
            )
        }) {
            let (base, offset, first) = if recs.len() == 1 {
                (b, 1, 6)
            } else {
                (self.by_name(id, "B_SPLINE_CURVE")?, 0, 0)
            };
            let p = param(base, offset)?
                .as_i64()
                .and_then(|d| usize::try_from(d).ok())
                .ok_or_else(|| bad("curve degree"))?;
            let pts = param(base, offset + 1)?;
            let weights = self
                .ex
                .record(id, "RATIONAL_B_SPLINE_CURVE")
                .map(|r| param(r, 0))
                .transpose()?;
            let cps: Vec<Point3> = pts
                .as_list()
                .ok_or_else(|| bad("control points"))?
                .iter()
                .map(|q| self.point(self.reference(q)?))
                .collect::<Result<_>>()?;
            let k = Self::spline_axis(b, first, 0, cps.len(), p)?;
            let nerr = |e: cw_nurbs::NurbsError| bad(format!("curve #{id}: {e}"));
            let n = match weights {
                Some(raw) => {
                    let w = raw.as_list().ok_or_else(|| bad("curve weights"))?;
                    let w: Vec<f64> = w.iter().map(Self::real).collect::<Result<_>>()?;
                    NurbsCurve3::create_rational(&cps, p, &k, &w, false).map_err(nerr)?
                }
                None => NurbsCurve3::create_non_rational(&cps, p, &k, false).map_err(nerr)?,
            };
            return Ok(Curve3D::Nurbs(n));
        }
        let r = match recs {
            [r] => r,
            _ => return Err(bad(format!("unsupported complex curve #{id}"))),
        };
        Ok(match r.name.as_str() {
            "LINE" => {
                let o = self.point(self.reference(param(r, 1)?)?)?;
                let v = self.by_name(self.reference(param(r, 2)?)?, "VECTOR")?;
                let d = self.direction(self.reference(param(v, 1)?)?)?;
                Curve3D::InfiniteLine(InfiniteLine3D::create(o, d).map_err(geom)?)
            }
            "CIRCLE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                let rad = Self::real(param(r, 2)?)? * self.scale;
                Curve3D::Circle(Circle3D::create_by_center(f.o, f.z, rad).map_err(geom)?)
            }
            "ELLIPSE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                let a = Self::real(param(r, 2)?)? * self.scale;
                let b = Self::real(param(r, 3)?)? * self.scale;
                let (a, b, x) = if b > a { (b, a, f.y()) } else { (a, b, f.x) };
                Curve3D::Ellipse(Ellipse3D::create(f.o, f.z, x, a, b).map_err(geom)?)
            }
            "POLYLINE" => {
                let pts: Vec<Point3> = param(r, 1)?
                    .as_list()
                    .ok_or_else(|| bad("polyline points"))?
                    .iter()
                    .map(|q| self.point(self.reference(q)?))
                    .collect::<Result<_>>()?;
                Curve3D::Polyline(Polyline3D::create(pts).map_err(geom)?)
            }
            other => {
                return Err(TranslatorError::unsupported(format!(
                    "curve {other} (#{id})"
                )));
            }
        })
    }

    /// A linear sweep's vector defines its direction and parameter scale.
    /// The trimming wires can extend to either side, beyond one vector length.
    fn swept(&self, r: &Record, bounds: &[Point3]) -> Result<Surface> {
        use crate::formats::{construct, exchange::transpose};
        use std::f64::consts::TAU;
        let mut curve = self.free_curve(self.reference(param(r, 1)?)?)?;
        let axis_id = self.reference(param(r, 2)?)?;
        let extrusion = r.name == "SURFACE_OF_LINEAR_EXTRUSION";
        let (origin, axis, span) = if extrusion {
            let vector = self.by_name(axis_id, "VECTOR")?;
            let dir = self.direction(self.reference(param(vector, 1)?)?)?;
            let length = Self::real(param(vector, 2)?)? * self.scale;
            if !length.is_finite() || length <= 0. {
                return Err(bad("invalid extrusion vector"));
            }
            (Point3::new(0., 0., 0.), dir, length)
        } else {
            let place = self.by_name(axis_id, "AXIS1_PLACEMENT")?;
            (
                self.point(self.reference(param(place, 1)?)?)?,
                self.opt_direction(place.params.get(2), Vector3::new(0., 0., 1.))?,
                0.,
            )
        };
        let projection = |p: Point3| (p - origin).dot(axis);
        let (lo, hi) = bounds
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), &p| {
                (a.min(projection(p)), b.max(projection(p)))
            });
        if let Curve3D::InfiniteLine(line) = curve {
            let d = line.direction();
            let o = line.origin();
            if extrusion {
                let normal = d.cross(axis);
                if normal.length() < 1e-12 {
                    return Err(bad("parallel sweep and profile"));
                }
                return Plane::create(o, normal)
                    .map(Surface::Plane)
                    .map_err(|e| bad(format!("linear sweep: {e}")));
            }
            let slope = d.dot(axis);
            if slope.abs() < 1e-12 {
                // A radial line sweeps a plane. The angular parameter runs
                // first, so a profile directed outwards faces down.
                let radial = (o - origin) - axis * projection(o);
                let n = if radial.dot(d) >= 0. { -axis } else { axis };
                return Plane::create(o, n)
                    .map(Surface::Plane)
                    .map_err(|e| bad(format!("radial sweep: {e}")));
            }
            if !lo.is_finite() || hi <= lo {
                return Err(bad("unbounded revolution"));
            }
            let a = (lo - projection(o)) / slope;
            let b = (hi - projection(o)) / slope;
            curve = Curve3D::Line(
                Line3D::create(o + d * a.min(b), o + d * a.max(b))
                    .map_err(|e| bad(format!("swept line: {e}")))?,
            );
        }
        let profile = curve
            .as_nurbs_curve()
            .map_err(|e| bad(format!("swept curve: {e}")))?;
        if !extrusion {
            // STEP uses azimuth first. The shared constructor runs along
            // the profile first, so exchange the parameters and the normal.
            return Ok(Surface::Nurbs(transpose(&construct::revolve(
                &profile, origin, axis, 0., TAU,
            )?)?));
        }
        let (points, weights) = construct::parts(&profile);
        let mut low = 0_f64;
        let mut high = span;
        if lo.is_finite() {
            for &pt in &points {
                low = low.min(lo - projection(pt));
                high = high.max(hi - projection(pt));
            }
        }
        let base = if low < 0. {
            let bottom = points.iter().map(|&p| p + axis * low).collect::<Vec<_>>();
            construct::curve(&bottom, &weights, profile.degree(), profile.knots())?
        } else {
            profile
        };
        Ok(Surface::Nurbs(construct::extrude(
            &base,
            axis * (high - low),
        )?))
    }

    fn surface(&self, id: u64, bounds: &[Point3]) -> Result<Surface> {
        let geom = |e: cw_geom::GeomError| bad(format!("surface #{id}: {e}"));
        let recs = self.rec(id)?;
        if let Some(b) = recs.iter().find(|r| {
            matches!(
                r.name.as_str(),
                "B_SPLINE_SURFACE_WITH_KNOTS"
                    | "BEZIER_SURFACE"
                    | "QUASI_UNIFORM_SURFACE"
                    | "UNIFORM_SURFACE"
            )
        }) {
            let (base, offset, first) = if recs.len() == 1 {
                (b, 1, 8)
            } else {
                (self.by_name(id, "B_SPLINE_SURFACE")?, 0, 0)
            };
            let degree = |i| {
                param(base, i)?
                    .as_i64()
                    .and_then(|v| usize::try_from(v).ok())
                    .ok_or_else(|| bad("surface degree"))
            };
            let (du, dv) = (degree(offset)?, degree(offset + 1)?);
            let grid = param(base, offset + 2)?;
            let weights = self
                .ex
                .record(id, "RATIONAL_B_SPLINE_SURFACE")
                .map(|r| param(r, 0))
                .transpose()?;
            let rows = grid.as_list().ok_or_else(|| bad("control grid"))?;
            let mut pts = Vec::new();
            let mut cv = 0;
            for row in rows {
                let row = row.as_list().ok_or_else(|| bad("control grid row"))?;
                if row.is_empty() || (cv != 0 && cv != row.len()) {
                    return Err(bad("invalid surface control grid"));
                }
                cv = row.len();
                for q in row {
                    pts.push(self.point(self.reference(q)?)?);
                }
            }
            let cu = rows.len();
            let ku = Self::spline_axis(b, first, 0, cu, du)?;
            let kv = Self::spline_axis(b, first, 1, cv, dv)?;
            let mut w = Vec::new();
            if let Some(grid) = weights {
                let rows = grid
                    .as_list()
                    .filter(|rows| rows.len() == cu)
                    .ok_or_else(|| bad("weight grid"))?;
                for r in rows {
                    let weights = r
                        .as_list()
                        .filter(|row| row.len() == cv)
                        .ok_or_else(|| bad("weight grid row"))?;
                    for weight in weights {
                        w.push(Self::real(weight)?);
                    }
                }
            }
            // A rational surface states it in both directions.
            let props = if w.is_empty() {
                NurbsSurfaceProperties::NONE
            } else {
                NurbsSurfaceProperties::RATIONAL
            };
            let n = NurbsSurface::create(du, dv, cu, cv, &pts, &ku, &kv, &w, props, props)
                .map_err(|e| bad(format!("surface #{id}: {e}")))?;
            return Ok(Surface::Nurbs(n));
        }
        let r = match recs {
            [r] => r,
            _ => return Err(bad(format!("unsupported complex surface #{id}"))),
        };
        Ok(match r.name.as_str() {
            "SURFACE_OF_LINEAR_EXTRUSION" | "SURFACE_OF_REVOLUTION" => self.swept(r, bounds)?,
            "PLANE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                Surface::Plane(Plane::create_using_directions(f.o, f.x, f.y()).map_err(geom)?)
            }
            "CYLINDRICAL_SURFACE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                let rad = Self::real(param(r, 2)?)? * self.scale;
                Surface::Cylinder(Cylinder::create(f.o, f.z, rad).map_err(geom)?)
            }
            "CONICAL_SURFACE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                let rad = Self::real(param(r, 2)?)? * self.scale;
                let half = Self::real(param(r, 3)?)? * self.angle;
                Surface::Cone(Cone::create(f.o, f.z, rad, half).map_err(geom)?)
            }
            "SPHERICAL_SURFACE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                let rad = Self::real(param(r, 2)?)? * self.scale;
                Surface::Sphere(Sphere::create(f.o, rad).map_err(geom)?)
            }
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                let big = Self::real(param(r, 2)?)? * self.scale;
                let small = Self::real(param(r, 3)?)? * self.scale;
                Surface::Torus(Torus::create(f.o, f.z, big, small).map_err(geom)?)
            }
            other => {
                return Err(TranslatorError::unsupported(format!(
                    "surface {other} (#{id})"
                )));
            }
        })
    }
}

impl Reader<'_> {
    /// True when the kernel surface's normal at `probe` (a point of the face, or a
    /// point of the surface when the face has none) points against the STEP entity's
    /// normal there. B-spline surfaces are taken as they are.
    fn normal_disagrees(&self, id: u64, s: &Surface, probe: Option<Point3>) -> Result<bool> {
        let Some(r) = self.ex.get(id).and_then(|v| match v {
            [r] => Some(r),
            _ => None,
        }) else {
            return Ok(false);
        };
        let frame = || -> Result<Frame> { self.placement(self.reference(param(r, 1)?)?) };
        let probe = match (probe, s) {
            (Some(p), _) => p,
            (None, Surface::Sphere(sp)) => sp.origin() + Vector3::new(0.0, 0.0, sp.radius()),
            (None, Surface::Torus(t)) => {
                t.origin()
                    + t.reference_direction().normalized() * (t.major_radius() + t.minor_radius())
            }
            _ => return Ok(false),
        };
        let radial = |f: &Frame, q: Point3| {
            let d = q - f.o;
            d - f.z * d.dot(f.z)
        };
        let n_step = match r.name.as_str() {
            "PLANE" => frame()?.z,
            "CYLINDRICAL_SURFACE" => radial(&frame()?, probe),
            "CONICAL_SURFACE" => {
                let f = frame()?;
                let semi = Self::real(param(r, 3)?)? * self.angle;
                let rd = radial(&f, probe);
                if rd.length() == 0.0 {
                    return Ok(false);
                }
                rd.normalized() * semi.cos() - f.z * semi.sin()
            }
            "SPHERICAL_SURFACE" => probe - frame()?.o,
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                let f = frame()?;
                let big = Self::real(param(r, 2)?)? * self.scale;
                let rd = radial(&f, probe);
                let c = if rd.length() > 0.0 {
                    f.o + rd.normalized() * big
                } else {
                    f.o
                };
                probe - c
            }
            _ => return Ok(false),
        };
        Ok(s.normal_at_point(probe).is_ok_and(|n| n.dot(n_step) < 0.0))
    }
}

/// Builds the exchange form of one body item.
struct BodyBuilder<'r, 'a> {
    rd: &'r Reader<'a>,
    x: XBody,
    vertices: HashMap<u64, usize>,
    edges: HashMap<u64, (usize, bool)>,
    /// The face entities in the order their faces were made.
    faces: Vec<u64>,
}

impl BodyBuilder<'_, '_> {
    fn vertex(&mut self, id: u64) -> Result<usize> {
        if let Some(&i) = self.vertices.get(&id) {
            return Ok(i);
        }
        let r = self.rd.by_name(id, "VERTEX_POINT")?;
        let p = self.rd.point(self.rd.reference(param(r, 1)?)?)?;
        self.x.vertices.push(p);
        let i = self.x.vertices.len() - 1;
        self.vertices.insert(id, i);
        Ok(i)
    }

    /// The exchange edge of an `EDGE_CURVE` and whether it runs from the STEP edge's
    /// start to its end.
    fn edge(&mut self, id: u64) -> Result<(usize, bool)> {
        if let Some(&e) = self.edges.get(&id) {
            return Ok(e);
        }
        let r = self.rd.by_name(id, "EDGE_CURVE")?;
        let v1 = self.vertex(self.rd.reference(param(r, 1)?)?)?;
        let v2 = self.vertex(self.rd.reference(param(r, 2)?)?)?;
        let curve = self.rd.curve(self.rd.reference(param(r, 3)?)?)?;
        let same = flag(param(r, 4)?)?;
        // The exchange edge runs along its curve.
        let (s, e) = if same { (v1, v2) } else { (v2, v1) };
        let (p0, p1) = (self.x.vertices[s], self.x.vertices[e]);
        let trimmed = trim_curve(&curve, p0, p1, s == e)?;
        self.x.edges.push(XEdge {
            curve: trimmed,
            start: s,
            end: e,
            degenerate: false,
        });
        let out = (self.x.edges.len() - 1, same);
        self.edges.insert(id, out);
        Ok(out)
    }

    fn pole(&mut self, v: usize) -> Result<usize> {
        let p = self.x.vertices[v];
        let stand_in = Line3D::create(p, p + Vector3::new(1.0, 0.0, 0.0))
            .map_err(|e| bad(format!("pole: {e}")))?;
        self.x.edges.push(XEdge {
            curve: Curve3D::Line(stand_in),
            start: v,
            end: v,
            degenerate: true,
        });
        Ok(self.x.edges.len() - 1)
    }

    fn polygon(&mut self, pts: &[u64]) -> Result<Vec<XCoedge>> {
        let mut out = Vec::new();
        let n = pts.len();
        for k in 0..n {
            let a = self.poly_vertex(pts[k])?;
            let b = self.poly_vertex(pts[(k + 1) % n])?;
            if a == b {
                continue;
            }
            let (p0, p1) = (self.x.vertices[a], self.x.vertices[b]);
            // Shared polygon edges are found by their end vertices.
            let found = self
                .x
                .edges
                .iter()
                .position(|e| !e.degenerate && e.start == b && e.end == a);
            let (edge, forward) = match found {
                Some(i) => (i, false),
                None => {
                    let line = Line3D::create(p0, p1).map_err(|e| bad(format!("polygon: {e}")))?;
                    self.x.edges.push(XEdge {
                        curve: Curve3D::Line(line),
                        start: a,
                        end: b,
                        degenerate: false,
                    });
                    (self.x.edges.len() - 1, true)
                }
            };
            out.push(XCoedge { edge, forward });
        }
        Ok(out)
    }

    fn poly_vertex(&mut self, point: u64) -> Result<usize> {
        // Polygon points are vertices of their own, keyed by the point instance.
        let key = u64::MAX - point;
        if let Some(&i) = self.vertices.get(&key) {
            return Ok(i);
        }
        let p = self.rd.point(point)?;
        self.x.vertices.push(p);
        let i = self.x.vertices.len() - 1;
        self.vertices.insert(key, i);
        Ok(i)
    }

    fn face(&mut self, id: u64) -> Result<XFace> {
        let recs = self.rd.rec(id)?;
        let r = recs
            .iter()
            .find(|r| matches!(r.name.as_str(), "ADVANCED_FACE" | "FACE_SURFACE" | "FACE"))
            .ok_or_else(|| bad(format!("#{id} is not a face")))?;
        let bounds = param(r, 1)?.as_list().ok_or_else(|| bad("face bounds"))?;
        let surf_id = r
            .params
            .get(2)
            .and_then(Param::as_ref)
            .ok_or_else(|| bad(format!("face #{id} has no surface")))?;
        let surface_kind = self.rd.ex.name(surf_id).unwrap_or_default();
        let same_sense = flag(param(r, 3)?)?;
        let mut loops: Vec<(bool, Vec<XCoedge>)> = Vec::new();
        for b in bounds {
            let bid = self.rd.reference(b)?;
            let br = self.rd.simple(bid)?;
            let outer = br.name == "FACE_OUTER_BOUND";
            let lid = self.rd.reference(param(br, 1)?)?;
            let orient = flag(param(br, 2)?)?;
            let lr = self.rd.simple(lid)?;
            let mut cs = match lr.name.as_str() {
                "EDGE_LOOP" => {
                    let mut cs = Vec::new();
                    for oe in param(lr, 1)?.as_list().ok_or_else(|| bad("loop edges"))? {
                        let oer = self.rd.by_name(self.rd.reference(oe)?, "ORIENTED_EDGE")?;
                        let ec = self.rd.reference(param(oer, 3)?)?;
                        let o = flag(param(oer, 4)?)?;
                        let (edge, same) = self.edge(ec)?;
                        cs.push(XCoedge {
                            edge,
                            forward: o == same,
                        });
                    }
                    cs
                }
                "VERTEX_LOOP" => {
                    if matches!(
                        surface_kind,
                        "SPHERICAL_SURFACE" | "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE"
                    ) {
                        // A whole sphere or torus: no loop at all.
                        continue;
                    }
                    let v = self.vertex(self.rd.reference(param(lr, 1)?)?)?;
                    let edge = self.pole(v)?;
                    vec![XCoedge {
                        edge,
                        forward: true,
                    }]
                }
                "POLY_LOOP" => {
                    let pts: Vec<u64> = param(lr, 1)?
                        .as_list()
                        .ok_or_else(|| bad("polygon points"))?
                        .iter()
                        .map(|p| self.rd.reference(p))
                        .collect::<Result<_>>()?;
                    self.polygon(&pts)?
                }
                other => return Err(TranslatorError::unsupported(format!("loop {other}"))),
            };
            if !orient {
                cs.reverse();
                for c in &mut cs {
                    c.forward = !c.forward;
                }
            }
            loops.push((outer, cs));
        }
        // The outer bound first.
        if let Some(i) = loops.iter().position(|l| l.0) {
            let o = loops.remove(i);
            loops.insert(0, o);
        }
        // The loops run with the face on their left seen against the face normal, which
        // is the material normal of the exchange form too. The kernel surface built
        // from the entity may face the other way than the entity's own normal (its
        // parameterisation follows the kernel's conventions): then the sense flips.
        let loops: Vec<Vec<XCoedge>> = loops.into_iter().map(|l| l.1).collect();
        let probe = loops
            .iter()
            .flatten()
            .map(|c| self.x.vertices[self.x.edges[c.edge].start])
            .next();
        let mut limits = Vec::new();
        if matches!(
            surface_kind,
            "SURFACE_OF_REVOLUTION" | "SURFACE_OF_LINEAR_EXTRUSION"
        ) {
            for co in loops.iter().flatten() {
                let edge = &self.x.edges[co.edge];
                limits.extend([self.x.vertices[edge.start], self.x.vertices[edge.end]]);
                let domain = edge.curve.parameter_range();
                for k in 1..16 {
                    if let Ok(value) = edge
                        .curve
                        .evaluate(domain.start + domain.length() * f64::from(k) / 16., 0)
                    {
                        limits.push(value.point);
                    }
                }
            }
        }
        let surface = self.rd.surface(surf_id, &limits)?;
        let flip = self.rd.normal_disagrees(surf_id, &surface, probe)?;
        self.faces.push(id);
        Ok(XFace {
            surface,
            same_sense: same_sense != flip,
            loops,
        })
    }

    fn shell(&mut self, mut id: u64) -> Result<XShell> {
        let mut visited = std::collections::HashSet::new();
        let mut flip = false;
        while let Some(o) = self.rd.rec(id)?.iter().find(|r| {
            matches!(
                r.name.as_str(),
                "ORIENTED_CLOSED_SHELL" | "ORIENTED_OPEN_SHELL"
            )
        }) {
            if !visited.insert(id) {
                return Err(bad("recursive shell definition"));
            }
            flip ^= !param(o, 3)?
                .as_bool()
                .ok_or_else(|| bad("shell orientation"))?;
            id = self.rd.reference(param(o, 2)?)?;
        }
        let r = self.rd.simple(id)?;
        let closed = match r.name.as_str() {
            "OPEN_SHELL" => false,
            "CLOSED_SHELL" => true,
            _ => return Err(bad(format!("invalid boundary shell #{id}"))),
        };
        let mut faces = vec![];
        for f in param(r, 1)?.as_list().ok_or_else(|| bad("shell faces"))? {
            let mut face = self.face(self.rd.reference(f)?)?;
            if flip {
                face.same_sense = !face.same_sense;
                for ring in &mut face.loops {
                    ring.reverse();
                    for c in ring {
                        c.forward = !c.forward;
                    }
                }
            }
            faces.push(face);
        }
        Ok(XShell { closed, faces })
    }
}

/// The kinds of representation item that carry a body.
const BODY_ITEMS: [&str; 4] = [
    "MANIFOLD_SOLID_BREP",
    "BREP_WITH_VOIDS",
    "FACETED_BREP",
    "SHELL_BASED_SURFACE_MODEL",
];

impl Reader<'_> {
    /// The exchange form of a body item and the face entity of each of its faces in
    /// exchange order.
    fn body_with_faces(&self, id: u64) -> Result<(XBody, Vec<u64>)> {
        let mut b = BodyBuilder {
            rd: self,
            x: XBody::default(),
            vertices: HashMap::new(),
            edges: HashMap::new(),
            faces: Vec::new(),
        };
        let recs = self.rec(id)?;
        let r = recs
            .iter()
            .find(|r| BODY_ITEMS.contains(&r.name.as_str()))
            .ok_or_else(|| bad(format!("#{id} is not a body")))?;
        match r.name.as_str() {
            "SHELL_BASED_SURFACE_MODEL" => {
                for s in param(r, 1)?.as_list().ok_or_else(|| bad("shells"))? {
                    let mut sh = b.shell(self.reference(s)?)?;
                    sh.closed = false;
                    b.x.lumps.push(vec![sh]);
                }
            }
            _ => {
                let mut shells = vec![b.shell(self.reference(param(r, 1)?)?)?];
                if r.name == "BREP_WITH_VOIDS" {
                    for v in param(r, 2)?.as_list().ok_or_else(|| bad("voids"))? {
                        shells.push(b.shell(self.reference(v)?)?);
                    }
                }
                b.x.lumps.push(shells);
            }
        }
        Ok((b.x, b.faces))
    }

    /// A free (wireframe) curve: trimmed curves are bounded by their trims.
    fn free_curve(&self, id: u64) -> Result<Curve3D> {
        let [r] = self.rec(id)? else {
            return self.curve(id);
        };
        if r.name != "TRIMMED_CURVE" {
            return self.curve(id);
        }
        let basis_id = self.reference(param(r, 1)?)?;
        let basis = self.curve(basis_id)?;
        let mode = param(r, 5)?.as_enum();
        let trim = |p: &Param| -> Result<(Point3, Option<f64>)> {
            let list = p.as_list().ok_or_else(|| bad("curve trim"))?;
            let vertex = list.iter().find_map(Param::as_ref);
            let number = list.iter().find_map(Param::as_f64);
            if mode != Some("PARAMETER")
                && let Some(pt) = vertex
            {
                return Ok((self.point(pt)?, None));
            }
            if let Some(t) = number {
                return Ok((self.basis_point(basis_id, &basis, t)?, Some(t)));
            }
            Ok((self.point(vertex.ok_or_else(|| bad("curve trim"))?)?, None))
        };
        let (a, ta) = trim(param(r, 2)?)?;
        let (b, tb) = trim(param(r, 3)?)?;
        let forward = param(r, 4)?.as_bool().ok_or_else(|| bad("curve sense"))?;
        let err = |e: cw_geom::GeomError| bad(format!("trimmed curve #{id}: {e}"));
        match &basis {
            Curve3D::InfiniteLine(_) => trim_curve(&basis, a, b, false),
            Curve3D::Circle(_) | Curve3D::Ellipse(_) => {
                // For opposite sense the first trim is still the start
                // point. Reverse the local frame so arcs cross the correct seam.
                let (x, y) = if forward { (a, b) } else { (b, a) };
                let result = trim_curve(&basis, x, y, a.distance_to(b) <= 1e-12)?;
                if forward {
                    return Ok(result);
                }
                Ok(match result {
                    Curve3D::Arc(c) => Curve3D::Arc(
                        cw_geom::Arc3D::create_by_center(
                            c.center(),
                            -c.normal(),
                            c.reference_vector(),
                            c.radius(),
                            -c.end_angle(),
                            -c.start_angle(),
                        )
                        .map_err(err)?,
                    ),
                    Curve3D::EllipticalArc(c) => Curve3D::EllipticalArc(
                        cw_geom::EllipticalArc3D::create(
                            c.center(),
                            -c.normal(),
                            c.major_axis(),
                            c.major_radius(),
                            c.minor_radius(),
                            -c.end_angle(),
                            -c.start_angle(),
                        )
                        .map_err(err)?,
                    ),
                    Curve3D::Circle(c) => Curve3D::Circle(
                        Circle3D::create_with_reference(
                            c.center(),
                            -c.normal(),
                            a - c.center(),
                            c.radius(),
                        )
                        .map_err(err)?,
                    ),
                    _ => return Err(bad("trimmed conic")),
                })
            }
            Curve3D::Nurbs(n) => {
                let parameter = |t: Option<f64>, pt| {
                    t.map_or_else(
                        || basis.parameter_at_point(pt).map_err(|_| bad("spline trim")),
                        Ok,
                    )
                };
                let (u, v) = (parameter(ta, a)?, parameter(tb, b)?);
                let range = n.parameter_range();
                if !range.contains(u) || !range.contains(v) {
                    return Err(bad("trim outside spline"));
                }
                let (start, end) = if forward { (u, v) } else { (v, u) };
                let mut part = if end > start {
                    n.extract(start, end)
                        .map_err(|e| bad(format!("spline trim: {e}")))?
                } else {
                    let (first, last) = n.end_points();
                    if first.distance_to(last) > 1e-9 {
                        return Err(bad("inconsistent spline trim direction"));
                    }
                    let (p, q) = if forward { (a, b) } else { (b, a) };
                    let Curve3D::Nurbs(segment) =
                        trim_curve(&basis, p, q, p.distance_to(q) < 1e-12)?
                    else {
                        return Err(bad("spline trim"));
                    };
                    segment
                };
                if !forward {
                    part.reverse();
                }
                Ok(Curve3D::Nurbs(part))
            }
            Curve3D::Polyline(poly) => {
                let points = poly.points();
                let locate = |t: Option<f64>, pt: Point3| -> Result<f64> {
                    if let Some(u) = t {
                        return Ok(u);
                    }
                    for (i, pair) in points.windows(2).enumerate() {
                        let (d, r) = (pair[1] - pair[0], pt - pair[0]);
                        let u = (r.dot(d) / d.dot(d)).clamp(0., 1.);
                        if pt.distance_to(pair[0] + d * u) < 1e-8 {
                            return Ok(i as f64 + u);
                        }
                    }
                    Err(bad("point off polyline"))
                };
                let (u, v) = (locate(ta, a)?, locate(tb, b)?);
                let (start, end, p, q) = if forward { (u, v, a, b) } else { (v, u, b, a) };
                // STEP gives each segment one parameter unit. Unroll a
                // closed path at most once, treating the last vertex as
                // the first so that a coincident trim spans the full loop.
                let segments = points.len() - 1;
                let mut first = start.floor() as usize + 1;
                let mut stop = end.ceil() as usize;
                if start >= end {
                    if points[0].distance_to(points[segments]) > 1e-9 {
                        return Err(bad("inconsistent polyline trim direction"));
                    }
                    if start == segments as f64 {
                        first = 1;
                        if end == 0. {
                            stop = segments;
                        }
                    } else {
                        stop += segments;
                    }
                }
                let mut out = vec![p];
                for i in first..stop {
                    out.push(points[i % segments]);
                }
                out.push(q);
                if !forward {
                    out.reverse();
                }
                Ok(Curve3D::Polyline(Polyline3D::create(out).map_err(err)?))
            }
            _ => Err(TranslatorError::unsupported(format!(
                "trimmed basis #{basis_id}"
            ))),
        }
    }

    /// The point at a STEP parameter value of a basis curve: a line's parameter runs
    /// along its vector, a conic's is an angle in the file's angle unit.
    fn basis_point(&self, id: u64, basis: &Curve3D, t: f64) -> Result<Point3> {
        if !t.is_finite() {
            return Err(bad("nonfinite curve parameter"));
        }
        if let Curve3D::Polyline(poly) = basis {
            // The file numbers segments in unit intervals. Native polyline
            // parameters measure cumulative distance instead.
            let points = poly.points();
            if t < 0. || t > (points.len() - 1) as f64 {
                return Err(bad("polyline trim range"));
            }
            let i = (t.floor() as usize).min(points.len() - 2);
            return Ok(points[i] + (points[i + 1] - points[i]) * (t - i as f64));
        }
        let [r] = self.rec(id)? else {
            return basis
                .evaluate(t, 0)
                .map(|e| e.point)
                .map_err(|_| bad("spline parameter"));
        };
        match r.name.as_str() {
            "LINE" => {
                let o = self.point(self.reference(param(r, 1)?)?)?;
                let v = self.by_name(self.reference(param(r, 2)?)?, "VECTOR")?;
                let d = self.direction(self.reference(param(v, 1)?)?)?;
                let m = Self::real(param(v, 2)?)? * self.scale;
                Ok(o + d * (t * m))
            }
            "CIRCLE" | "ELLIPSE" => {
                let f = self.placement(self.reference(param(r, 1)?)?)?;
                let a = Self::real(param(r, 2)?)? * self.scale;
                let b = if r.name == "ELLIPSE" {
                    Self::real(param(r, 3)?)? * self.scale
                } else {
                    a
                };
                let ang = t * self.angle;
                Ok(f.o + f.x * (a * ang.cos()) + f.y() * (b * ang.sin()))
            }
            _ => basis
                .evaluate(t, 0)
                .map(|d| d.point)
                .map_err(|e| bad(format!("curve #{id}: {e}"))),
        }
    }

    /// A tessellated item as a triangle mesh.
    fn mesh(&self, id: u64, events: &mut EventManager) -> Result<AtfMesh> {
        let mut result = AtfMesh::default();
        let mut todo = vec![id];
        let mut visited = std::collections::HashSet::new();
        while let Some(item) = todo.pop() {
            if !visited.insert(item) {
                continue;
            }
            let record = self.simple(item)?;
            match record.name.as_str() {
                "TESSELLATED_SOLID" | "TESSELLATED_SHELL" | "TESSELLATED_GEOMETRIC_SET" => {
                    let members = param(record, 1)?
                        .as_list()
                        .ok_or_else(|| bad("tessellated items"))?;
                    for child in members.iter().rev() {
                        todo.push(self.reference(child)?);
                    }
                }
                kind if MESH_ITEMS.contains(&kind) => {
                    let mut part = self.triangulated(item, record, events)?;
                    if part.positions.is_empty() {
                        continue;
                    }
                    if result.positions.len().saturating_add(part.positions.len())
                        > u32::MAX as usize
                    {
                        return Err(bad("too many mesh coordinates"));
                    }
                    if result.positions.is_empty() {
                        result = part;
                    } else {
                        // append keeps only complete attributes. Fill gaps
                        // only when some faces supply their own normals.
                        if result.normals.is_empty() && !part.normals.is_empty() {
                            result.normals = result.computed_normals();
                        } else if !result.normals.is_empty() && part.normals.is_empty() {
                            part.normals = part.computed_normals();
                        }
                        result.append(&part);
                    }
                }
                // Lower-dimensional members have no triangles. Unknown
                // surface types and malformed faces still fail the mesh.
                other @ ("TESSELLATED_CURVE_SET"
                | "TESSELLATED_POINT_SET"
                | "TESSELLATED_WIRE"
                | "TESSELLATED_EDGE"
                | "TESSELLATED_CONNECTING_EDGE"
                | "TESSELLATED_VERTEX") => {
                    events.object(
                        Severity::Warning,
                        None,
                        format!("item #{id}: skipped unsupported {other} #{item}"),
                    );
                }
                other => {
                    return Err(TranslatorError::unsupported(format!(
                        "tessellated item {other}"
                    )));
                }
            }
        }
        Ok(result)
    }

    fn triangulated(&self, id: u64, r: &Record, events: &mut EventManager) -> Result<AtfMesh> {
        let coords = self.by_name(self.reference(param(r, 1)?)?, "COORDINATES_LIST")?;
        let triples = |p: &Param| -> Result<Vec<[f64; 3]>> {
            p.as_list()
                .ok_or_else(|| bad("mesh vectors"))?
                .iter()
                .map(|v| {
                    let Some([a, b, c]) = v.as_list() else {
                        return Err(bad("mesh vector triple"));
                    };
                    Ok([Self::real(a)?, Self::real(b)?, Self::real(c)?])
                })
                .collect()
        };
        let points = triples(param(coords, 2)?)?;
        let off = usize::from(r.name.ends_with("_FACE"));
        let index = |p: &Param| -> Result<usize> {
            p.as_i64()
                .and_then(|n| usize::try_from(n).ok())
                .and_then(|n| n.checked_sub(1))
                .ok_or_else(|| bad("mesh indices start at one"))
        };
        // A point-normal pair has its own index. Two normals may share one
        // position at a sharp edge. Preserve both by expanding the lookup
        // once, before decoding strips, fans or individual triangles.
        let remap = match param(r, 4 + off)? {
            Param::Unset => &[][..],
            v => v.as_list().ok_or_else(|| bad("point and normal index"))?,
        };
        let n = if remap.is_empty() {
            points.len()
        } else {
            remap.len()
        };
        let mut m = AtfMesh::default();
        for i in 0..n {
            let at = if remap.is_empty() {
                i
            } else {
                index(&remap[i])?
            };
            let [x, y, z] = *points
                .get(at)
                .ok_or_else(|| bad("coordinate index out of range"))?;
            m.positions
                .push(Point3::new(x * self.scale, y * self.scale, z * self.scale));
        }
        let mut triangles = |column: usize, fan: bool| -> Result<()> {
            for row in param(r, column)?
                .as_list()
                .ok_or_else(|| bad("triangle array"))?
            {
                let poly = row.as_list().ok_or_else(|| bad("triangle indices"))?;
                if poly.len() < 3 || (!r.name.starts_with("COMPLEX_") && poly.len() != 3) {
                    return Err(bad("triangle size"));
                }
                let corner = |p: &Param| -> Result<u32> {
                    let k = index(p)?;
                    if k >= n {
                        return Err(bad("mesh index out of range"));
                    }
                    u32::try_from(k).map_err(|_| bad("mesh index"))
                };
                let first = corner(&poly[0])?;
                let (mut a, mut b) = (first, corner(&poly[1])?);
                for (i, p) in poly[2..].iter().enumerate() {
                    let c = corner(p)?;
                    if a != b && b != c && a != c {
                        m.triangles.push(if !fan && i % 2 == 1 {
                            [b, a, c]
                        } else {
                            [a, b, c]
                        });
                    }
                    a = if fan { first } else { b };
                    b = c;
                }
            }
            Ok(())
        };
        triangles(5 + off, false)?;
        if r.name.starts_with("COMPLEX_") {
            triangles(6 + off, true)?;
        }
        // The coordinate remap remains authoritative even when the optional
        // shading vectors cannot form a complete per-vertex table.
        let read_normals = |table: &Param| -> Result<Vec<Vector3>> {
            let values = triples(table)?;
            if !values.is_empty() && values.len() != 1 && values.len() != n {
                return Err(bad("normal table size"));
            }
            let mut normals = Vec::with_capacity(values.len());
            for [a, b, c] in values {
                let normal = Vector3::new(a, b, c);
                let length = normal.length();
                if !length.is_finite() || length <= 1e-15 {
                    return Err(bad("invalid mesh normal"));
                }
                normals.push(normal / length);
            }
            if normals.len() == 1 {
                normals.resize(n, normals[0]);
            }
            Ok(normals)
        };
        let table = param(r, 3)?;
        if !matches!(table, Param::Unset) {
            match read_normals(table) {
                Ok(normals) => m.normals = normals,
                Err(e) => {
                    m.normals = m.computed_normals();
                    events.object(
                        Severity::Warning,
                        None,
                        format!("item #{id}: recomputed normals: {e}"),
                    );
                }
            }
        }
        Ok(m)
    }
}

const MESH_ITEMS: [&str; 7] = [
    "TESSELLATED_SOLID",
    "TESSELLATED_SHELL",
    "TESSELLATED_GEOMETRIC_SET",
    "TRIANGULATED_FACE",
    "COMPLEX_TRIANGULATED_FACE",
    "COMPLEX_TRIANGULATED_SURFACE_SET",
    "TRIANGULATED_SURFACE_SET",
];

/// The kinds of representation item read as geometric sets.
const SET_ITEMS: [&str; 2] = ["GEOMETRIC_CURVE_SET", "GEOMETRIC_SET"];

/// The schema name prefixes the reader knows.
const KNOWN_SCHEMAS: [&str; 5] = [
    "CONFIG_CONTROL_DESIGN",
    "AUTOMOTIVE_DESIGN",
    "AP203",
    "AP214",
    "AP242",
];

/// The length unit of a unit instance, as its factor to centimetres.
fn length_factor(ex: &Exchange, id: u64) -> Option<f64> {
    length_power_factor(ex, id, 1)
}

/// Resolve a unit conversion chain. Only the SI base fixes the dimension.
/// Each conversion uses a positive multiplier, in the referenced unit.
fn conversion(ex: &Exchange, id: u64) -> Option<(f64, u64)> {
    let c = ex.record(id, "CONVERSION_BASED_UNIT")?;
    let key = c.params.get(1)?.as_ref()?;
    let measure = ex
        .get(key)?
        .iter()
        .find(|r| r.name.ends_with("MEASURE_WITH_UNIT"))?;
    let factor = measure.params.first()?.as_f64()?;
    if !factor.is_finite() || factor <= 0. {
        return None;
    }
    Some((factor, measure.params.get(1)?.as_ref()?))
}

/// The plane-angle unit factor to radians.
fn angle_factor(ex: &Exchange, mut id: u64) -> Option<f64> {
    let mut factor = 1.;
    let mut visited = std::collections::HashSet::new();
    loop {
        if let Some(si) = ex.record(id, "SI_UNIT") {
            if si.params.get(1)?.as_enum()? != "RADIAN" {
                return None;
            }
            factor *= si
                .params
                .first()
                .and_then(Param::as_enum)
                .map_or(1., si_prefix);
            return (factor > 0. && factor.is_finite()).then_some(factor);
        }
        if !visited.insert(id) {
            return None;
        }
        let (k, next) = conversion(ex, id)?;
        factor *= k;
        id = next;
    }
}

/// The file's length unit (as a unit of the unit table when it is one) and its factor
/// to centimetres, and the angle factor, from the first context that assigns units.
fn units(ex: &Exchange) -> (Option<AtfUnit>, f64, f64) {
    for id in ex.all("GLOBAL_UNIT_ASSIGNED_CONTEXT") {
        let Some(list) = ex
            .record(id, "GLOBAL_UNIT_ASSIGNED_CONTEXT")
            .and_then(|r| r.params.first())
            .and_then(Param::as_list)
        else {
            continue;
        };
        let mut len = None;
        let mut ang = 1.0;
        for u in list.iter().filter_map(Param::as_ref) {
            if ex.is(u, "LENGTH_UNIT") {
                len = length_factor(ex, u);
            } else if ex.is(u, "PLANE_ANGLE_UNIT") {
                // A unit that cannot be made out leaves the angles in radians.
                ang = angle_factor(ex, u).unwrap_or(1.0);
            }
        }
        if let Some(f) = len {
            let unit = [
                AtfUnit::Millimeter,
                AtfUnit::Centimeter,
                AtfUnit::Meter,
                AtfUnit::Inch,
                AtfUnit::Foot,
            ]
            .into_iter()
            .find(|u| (u.factor_to(AtfUnit::Centimeter) - f).abs() <= 1e-9 * f);
            return (unit, f, ang);
        }
    }
    (None, 1.0, 1.0)
}

/// The colour of a styled item, when it is a fill-area colour.
fn style_colour(ex: &Exchange, styled: &Record) -> Option<(String, Rgba)> {
    let mut stack: Vec<u64> = styled
        .params
        .get(1)?
        .as_list()?
        .iter()
        .filter_map(Param::as_ref)
        .collect();
    let mut seen = 0;
    while let Some(id) = stack.pop() {
        seen += 1;
        if seen > 64 {
            return None;
        }
        let recs = ex.get(id)?;
        for r in recs {
            match r.name.as_str() {
                "COLOUR_RGB" => {
                    let c = |i: usize| {
                        r.params
                            .get(i)
                            .and_then(Param::as_f64)
                            .map_or(0, |v| (v.clamp(0.0, 1.0) * 255.0).round() as u8)
                    };
                    let name = r.params.first().and_then(Param::as_str).unwrap_or_default();
                    return Some((
                        name.to_string(),
                        Rgba {
                            r: c(1),
                            g: c(2),
                            b: c(3),
                            a: 255,
                        },
                    ));
                }
                "DRAUGHTING_PRE_DEFINED_COLOUR" => {
                    let name = r.params.first().and_then(Param::as_str)?;
                    let (rr, g, b) = match name {
                        "red" => (255, 0, 0),
                        "green" => (0, 255, 0),
                        "blue" => (0, 0, 255),
                        "yellow" => (255, 255, 0),
                        "magenta" => (255, 0, 255),
                        "cyan" => (0, 255, 255),
                        "black" => (0, 0, 0),
                        _ => (255, 255, 255),
                    };
                    return Some((
                        name.to_string(),
                        Rgba {
                            r: rr,
                            g,
                            b,
                            a: 255,
                        },
                    ));
                }
                _ => {
                    for p in &r.params {
                        match p {
                            Param::Ref(x) => stack.push(*x),
                            Param::List(l) => stack.extend(l.iter().filter_map(Param::as_ref)),
                            _ => {}
                        }
                    }
                }
            }
        }
    }
    None
}

/// One product of the file.
#[derive(Debug, Default)]
struct ProductInfo {
    name: String,
    /// The shape representations of the product.
    reps: Vec<u64>,
    /// (child product definition, instance name, child-to-parent placement, usage occurrence)
    children: Vec<(u64, String, Matrix4, u64)>,
    material: Option<(String, Option<f64>)>,
}

/// The representations a representation reaches through plain shape-representation
/// relationships (both directions), itself included.
fn related_reps(ex: &Exchange, rep: u64) -> Vec<u64> {
    let mut out = vec![rep];
    let mut i = 0;
    while i < out.len() {
        let cur = out[i];
        for id in ex
            .all("SHAPE_REPRESENTATION_RELATIONSHIP")
            .into_iter()
            .chain(ex.all("CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP"))
        {
            if ex.is(id, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION") {
                continue;
            }
            let Some(r) = ex
                .record(id, "SHAPE_REPRESENTATION_RELATIONSHIP")
                .or_else(|| ex.record(id, "CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP"))
            else {
                continue;
            };
            let (a, b) = (
                r.params.get(2).and_then(Param::as_ref),
                r.params.get(3).and_then(Param::as_ref),
            );
            for (x, y) in [(a, b), (b, a)] {
                if x == Some(cur)
                    && let Some(y) = y
                    && !out.contains(&y)
                {
                    out.push(y);
                }
            }
        }
        i += 1;
    }
    out
}

/// The items of a representation.
fn rep_items(ex: &Exchange, rep: u64) -> Vec<u64> {
    ex.get(rep)
        .and_then(|recs| {
            recs.iter()
                .find(|r| r.name.ends_with("REPRESENTATION"))
                .and_then(|r| r.params.get(1))
                .and_then(Param::as_list)
                .map(|l| l.iter().filter_map(Param::as_ref).collect())
        })
        .unwrap_or_default()
}

/// The types of a product definition; the second one adds its documents.
const PRODUCT_DEFINITIONS: [&str; 2] = [
    "PRODUCT_DEFINITION",
    "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS",
];

/// The product definition `id` is, whichever of its types it has.
fn product_definition(ex: &Exchange, id: u64) -> Option<&Record> {
    PRODUCT_DEFINITIONS.iter().find_map(|n| ex.record(id, n))
}

/// The records that tie an assembly together: the products, their shapes, where one is
/// used in another and how it is placed there.
const STRUCTURE: [&str; 14] = [
    "PRODUCT_DEFINITION",
    "PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS",
    "PRODUCT_DEFINITION_FORMATION",
    "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE",
    "PRODUCT_DEFINITION_SHAPE",
    "SHAPE_DEFINITION_REPRESENTATION",
    "SHAPE_REPRESENTATION_RELATIONSHIP",
    "CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP",
    "REPRESENTATION_RELATIONSHIP",
    "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION",
    "NEXT_ASSEMBLY_USAGE_OCCURRENCE",
    "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
    "ITEM_DEFINED_TRANSFORMATION",
    "AXIS2_PLACEMENT_3D",
];

/// The records the assembly structure refers to and the file does not hold, each with a
/// record that refers to it.
fn missing_structure(ex: &Exchange) -> std::collections::BTreeMap<u64, u64> {
    let mut out = std::collections::BTreeMap::new();
    for kind in STRUCTURE {
        for id in ex.all(kind) {
            let mut named = Vec::new();
            for r in ex.get(id).into_iter().flatten() {
                r.params.iter().for_each(|p| references(p, &mut named));
            }
            for n in named {
                if ex.get(n).is_none() {
                    out.entry(n).or_insert(id);
                }
            }
        }
    }
    out
}

/// The nodes the reader made, by source entity.
struct Links<'l> {
    /// Product definition -> part or assembly node.
    built: &'l HashMap<u64, NodeId>,
    /// Representation item -> nodes.
    item_nodes: &'l HashMap<u64, Vec<NodeId>>,
    /// Assembly usage occurrence -> instance nodes.
    instances: &'l HashMap<u64, Vec<NodeId>>,
    /// Product definition -> the part node holding its bodies.
    parts: &'l HashMap<u64, NodeId>,
}

/// The product definition a product definition shape stands for (none when it stands
/// for an assembly usage).
fn shape_product(ex: &Exchange, pds: u64) -> Option<u64> {
    let t = ex
        .record(pds, "PRODUCT_DEFINITION_SHAPE")?
        .params
        .get(2)?
        .as_ref()?;
    product_definition(ex, t).is_some().then_some(t)
}

/// The factor taking a value in the unit `unit` to centimetres raised to `dim`; `None`
/// for units that are not lengths, areas or volumes.
fn length_power_factor(ex: &Exchange, unit: u64, dim: i32) -> Option<f64> {
    fn factor(
        ex: &Exchange,
        unit: u64,
        dim: i32,
        active: &mut Vec<u64>,
        cache: &mut HashMap<(u64, i32), f64>,
    ) -> Option<f64> {
        if let Some(&v) = cache.get(&(unit, dim)) {
            return Some(v);
        }
        if active.len() >= 64 || active.contains(&unit) {
            return None;
        }
        active.push(unit);
        let value = if let Some(si) = ex.record(unit, "SI_UNIT") {
            let power = match si.params.get(1)?.as_enum()? {
                "METRE" => 1,
                "SQUARE_METRE" => 2,
                "CUBIC_METRE" => 3,
                _ => return None,
            };
            if power != dim {
                return None;
            }
            let prefix = si
                .params
                .first()
                .and_then(Param::as_enum)
                .map_or(1., si_prefix);
            (100. * prefix).powi(power)
        } else if let Some(d) = ex.record(unit, "DERIVED_UNIT") {
            let mut scale = 1.;
            let mut sum = 0_i32;
            for e in d.params.first()?.as_list()? {
                let part = ex.record(e.as_ref()?, "DERIVED_UNIT_ELEMENT")?;
                let k = i32::try_from(part.params.get(1)?.as_i64()?).ok()?;
                sum = sum.checked_add(k)?;
                scale *= factor(ex, part.params.first()?.as_ref()?, 1, active, cache)?.powi(k);
            }
            if sum != dim {
                return None;
            }
            scale
        } else {
            let (k, base) = conversion(ex, unit)?;
            if dim > 1 && ex.is(unit, "LENGTH_UNIT") {
                (k * factor(ex, base, 1, active, cache)?).powi(dim)
            } else {
                k * factor(ex, base, dim, active, cache)?
            }
        };
        active.pop();
        if !value.is_finite() || value <= 0. {
            return None;
        }
        cache.insert((unit, dim), value);
        Some(value)
    }
    factor(ex, unit, dim, &mut Vec::new(), &mut HashMap::new())
}

/// The factor of an SI prefix.
fn si_prefix(p: &str) -> f64 {
    match p {
        "EXA" => 1e18,
        "PETA" => 1e15,
        "TERA" => 1e12,
        "GIGA" => 1e9,
        "MEGA" => 1e6,
        "KILO" => 1e3,
        "HECTO" => 1e2,
        "DECA" => 1e1,
        "DECI" => 1e-1,
        "CENTI" => 1e-2,
        "MILLI" => 1e-3,
        "MICRO" => 1e-6,
        "NANO" => 1e-9,
        "PICO" => 1e-12,
        "FEMTO" => 1e-15,
        "ATTO" => 1e-18,
        _ => 1.0,
    }
}

/// Where one validation value goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ValidationSlot {
    Volume,
    SurfaceArea,
    WettedArea,
    IndependentSurfaceArea,
    CurveLength,
    Centroid,
    CurveCentroid,
    SurfaceCentroid,
    BoxCorner,
    Children,
    NotionalCentroid,
}

/// (representation name, item name, item entity, slot) of the validation values.
const VALIDATION_ITEMS: [(&str, &str, &str, ValidationSlot); 12] = [
    (
        "volume",
        "volume measure",
        "MEASURE_REPRESENTATION_ITEM",
        ValidationSlot::Volume,
    ),
    (
        "surface area",
        "surface area measure",
        "MEASURE_REPRESENTATION_ITEM",
        ValidationSlot::SurfaceArea,
    ),
    (
        "surface area",
        "wetted area measure",
        "MEASURE_REPRESENTATION_ITEM",
        ValidationSlot::WettedArea,
    ),
    (
        "independent surface area",
        "independent surface area measure",
        "MEASURE_REPRESENTATION_ITEM",
        ValidationSlot::IndependentSurfaceArea,
    ),
    (
        "independent curve length",
        "curve length measure",
        "MEASURE_REPRESENTATION_ITEM",
        ValidationSlot::CurveLength,
    ),
    (
        "centroid",
        "centre point",
        "CARTESIAN_POINT",
        ValidationSlot::Centroid,
    ),
    (
        "independent curve centroid",
        "curve centre point",
        "CARTESIAN_POINT",
        ValidationSlot::CurveCentroid,
    ),
    (
        "independent surface centroid",
        "surface centre point",
        "CARTESIAN_POINT",
        ValidationSlot::SurfaceCentroid,
    ),
    (
        "bounding box",
        "bounding box corner point",
        "CARTESIAN_POINT",
        ValidationSlot::BoxCorner,
    ),
    (
        "number of children",
        "number of children",
        "VALUE_REPRESENTATION_ITEM",
        ValidationSlot::Children,
    ),
    (
        "number of children",
        "number of children",
        "INTEGER_REPRESENTATION_ITEM",
        ValidationSlot::Children,
    ),
    (
        "notional solids centroid",
        "centre point",
        "CARTESIAN_POINT",
        ValidationSlot::NotionalCentroid,
    ),
];

/// Curve entities a geometric validation property may measure.
const VALIDATION_CURVES: [&str; 16] = [
    "BEZIER_CURVE",
    "UNIFORM_CURVE",
    "QUASI_UNIFORM_CURVE",
    "CURVE",
    "GEOMETRIC_CURVE_SET",
    "EDGE_BASED_WIREFRAME_MODEL",
    "LINE",
    "CIRCLE",
    "ELLIPSE",
    "POLYLINE",
    "TRIMMED_CURVE",
    "COMPOSITE_CURVE",
    "BOUNDED_CURVE",
    "B_SPLINE_CURVE",
    "B_SPLINE_CURVE_WITH_KNOTS",
    "SURFACE_CURVE",
];

/// Surface entities a geometric validation property may measure.
const VALIDATION_SURFACES: [&str; 5] = [
    "ADVANCED_FACE",
    "SHELL_BASED_SURFACE_MODEL",
    "FACE_BASED_SURFACE_MODEL",
    "OPEN_SHELL",
    "CLOSED_SHELL",
];

/// The single representation item a shape aspect stands for: the item of the first
/// specific usage (in file order) naming the aspect with exactly one item, else the
/// only item of the first representation tied to a property definition of the aspect
/// whose representation holds exactly one item.
fn aspect_item(ex: &Exchange, aspect: u64) -> Option<u64> {
    for u in ex.all("GEOMETRIC_ITEM_SPECIFIC_USAGE") {
        let Some(r) = ex.record(u, "GEOMETRIC_ITEM_SPECIFIC_USAGE") else {
            continue;
        };
        if r.params.get(2).and_then(Param::as_ref) != Some(aspect) {
            continue;
        }
        match r.params.get(4) {
            Some(Param::Ref(i)) => return Some(*i),
            Some(Param::List(l)) if l.len() == 1 => return l[0].as_ref(),
            _ => {}
        }
    }
    // Property definition representations and their shape subtype, in file order.
    for &pdr in &ex.order {
        let Some(r) = ex
            .record(pdr, "PROPERTY_DEFINITION_REPRESENTATION")
            .or_else(|| ex.record(pdr, "SHAPE_DEFINITION_REPRESENTATION"))
        else {
            continue;
        };
        let on_aspect = r
            .params
            .first()
            .and_then(Param::as_ref)
            .and_then(|d| {
                ex.record(d, "PROPERTY_DEFINITION")
                    .or_else(|| ex.record(d, "PRODUCT_DEFINITION_SHAPE"))
            })
            .and_then(|d| d.params.get(2))
            .and_then(Param::as_ref)
            == Some(aspect);
        if on_aspect
            && let Some(rep) = r.params.get(1).and_then(Param::as_ref)
            && let [item] = rep_items(ex, rep).as_slice()
        {
            return Some(*item);
        }
    }
    None
}

/// The values gathered for one target; a later value wins, the first two box corners
/// are kept.
#[derive(Debug, Default)]
struct Gathered {
    volume: Option<f64>,
    area: Option<f64>,
    wetted_area: Option<f64>,
    independent_area: Option<f64>,
    curve_length: Option<f64>,
    centroid: Option<Point3>,
    curve_centroid: Option<Point3>,
    surface_centroid: Option<Point3>,
    corners: Vec<Point3>,
    children: Option<i32>,
    notional_centroid: Option<Point3>,
}

/// What a validation target is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TargetKind {
    Product,
    Solid,
    Surface,
    Curve,
    Other,
}

fn target_kind(ex: &Exchange, id: u64) -> TargetKind {
    let Some(recs) = ex.get(id) else {
        return TargetKind::Other;
    };
    let has = |names: &[&str]| recs.iter().any(|r| names.contains(&r.name.as_str()));
    if has(&PRODUCT_DEFINITIONS) {
        TargetKind::Product
    } else if has(&["MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "FACETED_BREP"]) {
        TargetKind::Solid
    } else if has(&VALIDATION_SURFACES) {
        TargetKind::Surface
    } else if has(&VALIDATION_CURVES) {
        TargetKind::Curve
    } else {
        TargetKind::Other
    }
}

/// Attaches the CAx-IF validation properties. Values are gathered per target (a
/// product definition, or the single item a shape aspect stands for) from every
/// representation of the "geometric validation property" definitions, and per product
/// definition from the "assembly validation property" ones. Each target gives, in this
/// order, a solid set (volume, centroid, area, wetted area; made when the volume or the
/// centroid is known), an independent surface set, an independent curve set and a
/// bounding box (made from two corners), as its kind allows; a product's assembly
/// values give one assembly set. Lengths, areas and volumes are converted to
/// centimetres. Geometric sets of a product go to the part holding its bodies, those
/// of an item to the item's node; assembly sets to the assembly node; each node gets
/// one extension-data object.
fn attach_validation(u: &mut Universe, rd: &Reader<'_>, links: &Links<'_>) {
    use crate::ext::step::{Bounded, ValidationPropertiesExtensionData, ValidationProperty};
    let ex = rd.ex;
    // (target, assembly table) -> gathered values, in first-seen order.
    let mut gathered: Vec<((u64, bool), Gathered)> = Vec::new();
    for pdr in ex.all("PROPERTY_DEFINITION_REPRESENTATION") {
        let Some(r) = ex.record(pdr, "PROPERTY_DEFINITION_REPRESENTATION") else {
            continue;
        };
        let (Some(def), Some(rep)) = (
            r.params.first().and_then(Param::as_ref),
            r.params.get(1).and_then(Param::as_ref),
        ) else {
            continue;
        };
        let Some(d) = ex.record(def, "PROPERTY_DEFINITION") else {
            continue;
        };
        // Definition names compare without regard to case.
        let name = d
            .params
            .first()
            .and_then(Param::as_str)
            .map(str::to_lowercase);
        let assembly = match name.as_deref() {
            Some("geometric validation property") => false,
            Some("assembly validation property") => true,
            _ => continue,
        };
        let Some(t) = d.params.get(2).and_then(Param::as_ref) else {
            continue;
        };
        // An assembly usage is no target: its properties are left out.
        let target = if product_definition(ex, t).is_some() {
            Some(t)
        } else if ex.is(t, "PRODUCT_DEFINITION_SHAPE") {
            shape_product(ex, t)
        } else if !assembly && ex.is(t, "SHAPE_ASPECT") {
            aspect_item(ex, t)
        } else {
            None
        };
        let Some(target) = target else {
            continue;
        };
        let kind = target_kind(ex, target);
        let rep_name = ex
            .get(rep)
            .and_then(|v| v.iter().find(|r| r.name.ends_with("REPRESENTATION")))
            .and_then(|r| r.params.first())
            .and_then(Param::as_str)
            .unwrap_or_default()
            .to_string();
        let gi = match gathered.iter().position(|(k, _)| *k == (target, assembly)) {
            Some(i) => i,
            None => {
                gathered.push(((target, assembly), Gathered::default()));
                gathered.len() - 1
            }
        };
        let g = &mut gathered[gi].1;
        for it in rep_items(ex, rep) {
            let Some(recs) = ex.get(it) else {
                continue;
            };
            let iname = recs
                .iter()
                .find_map(|r| r.params.first().and_then(Param::as_str))
                .unwrap_or_default();
            let Some(&(_, _, _, slot)) = VALIDATION_ITEMS.iter().find(|(rn, inm, ent, slot)| {
                let rep_ok = rep_name.is_empty()
                    || rep_name == *rn
                    || (*slot == ValidationSlot::CurveLength && kind == TargetKind::Product);
                rep_ok && iname == *inm && recs.iter().any(|r| r.name == *ent)
            }) else {
                continue;
            };
            let is_assembly_slot = matches!(
                slot,
                ValidationSlot::Children | ValidationSlot::NotionalCentroid
            );
            if is_assembly_slot != assembly {
                continue;
            }
            let measure = |dim: i32| -> Option<f64> {
                let m = ex.record(it, "MEASURE_REPRESENTATION_ITEM")?;
                let v = m.params.get(1)?.as_f64()?;
                let f = m
                    .params
                    .get(2)
                    .and_then(Param::as_ref)
                    .and_then(|u| length_power_factor(ex, u, dim))
                    .unwrap_or_else(|| rd.scale.powi(dim));
                Some(v * f)
            };
            let point = || rd.point(it).ok();
            let set = |slot: &mut Option<f64>, v: Option<f64>| {
                if v.is_some() {
                    *slot = v;
                }
            };
            let set_p = |slot: &mut Option<Point3>, v: Option<Point3>| {
                if v.is_some() {
                    *slot = v;
                }
            };
            match slot {
                ValidationSlot::Volume => set(&mut g.volume, measure(3)),
                ValidationSlot::SurfaceArea => set(&mut g.area, measure(2)),
                ValidationSlot::WettedArea => set(&mut g.wetted_area, measure(2)),
                ValidationSlot::IndependentSurfaceArea => {
                    set(&mut g.independent_area, measure(2));
                }
                ValidationSlot::CurveLength => set(&mut g.curve_length, measure(1)),
                ValidationSlot::Centroid => set_p(&mut g.centroid, point()),
                ValidationSlot::CurveCentroid => set_p(&mut g.curve_centroid, point()),
                ValidationSlot::SurfaceCentroid => set_p(&mut g.surface_centroid, point()),
                ValidationSlot::BoxCorner => {
                    if g.corners.len() < 2
                        && let Some(p) = point()
                    {
                        g.corners.push(p);
                    }
                }
                ValidationSlot::Children => {
                    if let Some(v) = recs.iter().find_map(|r| r.params.get(1)?.as_f64()) {
                        g.children = Some(v as i32);
                    }
                }
                ValidationSlot::NotionalCentroid => set_p(&mut g.notional_centroid, point()),
            }
        }
    }
    let unit = AtfUnit::Centimeter.code();
    let mut per_node: Vec<(NodeId, Vec<ValidationProperty>)> = Vec::new();
    for ((target, assembly), g) in gathered {
        let kind = target_kind(ex, target);
        let mut found = Vec::new();
        let receiver = if assembly {
            if g.children.is_some() || g.notional_centroid.is_some() {
                found.push(ValidationProperty::Assembly {
                    length_unit: unit,
                    children: g.children.unwrap_or(0),
                    notional_solids_centroid: g.notional_centroid,
                });
            }
            links
                .built
                .get(&target)
                .copied()
                .filter(|n| matches!(u.node(*n).data, AtfData::Assembly { .. }))
        } else {
            let solid = matches!(kind, TargetKind::Product | TargetKind::Solid);
            let surface = matches!(kind, TargetKind::Product | TargetKind::Surface);
            let curve = matches!(kind, TargetKind::Product | TargetKind::Curve);
            if solid && (g.volume.is_some() || g.centroid.is_some()) {
                found.push(ValidationProperty::Solid {
                    length_unit: unit,
                    bounded: Bounded {
                        centroid: g.centroid,
                        independent_geometry: false,
                    },
                    area: g.area,
                    volume: g.volume,
                    wetted_area: g.wetted_area,
                });
            }
            if surface && (g.independent_area.is_some() || g.surface_centroid.is_some()) {
                found.push(ValidationProperty::Surface {
                    length_unit: unit,
                    bounded: Bounded {
                        centroid: g.surface_centroid,
                        independent_geometry: true,
                    },
                    area: g.independent_area,
                });
            }
            if curve && (g.curve_length.is_some() || g.curve_centroid.is_some()) {
                found.push(ValidationProperty::Curve {
                    length_unit: unit,
                    bounded: Bounded {
                        centroid: g.curve_centroid,
                        independent_geometry: true,
                    },
                    length: g.curve_length,
                });
            }
            if kind != TargetKind::Other
                && let [a, b] = g.corners.as_slice()
            {
                found.push(ValidationProperty::BoundingBox {
                    length_unit: unit,
                    min: Point3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z)),
                    max: Point3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z)),
                });
            }
            if kind == TargetKind::Product {
                links.parts.get(&target).copied()
            } else {
                links
                    .item_nodes
                    .get(&target)
                    .or_else(|| {
                        // A shell of a surface model stands for the model's body.
                        ex.all("SHELL_BASED_SURFACE_MODEL")
                            .into_iter()
                            .find_map(|m| {
                                let shells = ex
                                    .record(m, "SHELL_BASED_SURFACE_MODEL")?
                                    .params
                                    .get(1)?
                                    .as_list()?;
                                shells
                                    .iter()
                                    .any(|s| s.as_ref() == Some(target))
                                    .then(|| links.item_nodes.get(&m))
                                    .flatten()
                            })
                    })
                    .and_then(|v| v.first())
                    .copied()
            }
        };
        let Some(receiver) = receiver else {
            continue;
        };
        if found.is_empty() {
            continue;
        }
        match per_node.iter_mut().find(|(n, _)| *n == receiver) {
            Some((_, v)) => v.extend(found),
            None => per_node.push((receiver, found)),
        }
    }
    for (node, mut properties) in per_node {
        // The fixed class order: solid, surface, curve, bounding box, assembly.
        properties.sort_by_key(|p| match p {
            ValidationProperty::Solid { .. } => 0,
            ValidationProperty::Surface { .. } => 1,
            ValidationProperty::Curve { .. } => 2,
            ValidationProperty::PointSet { .. } => 3,
            ValidationProperty::BoundingBox { .. } => 4,
            ValidationProperty::Assembly { .. } => 5,
        });
        let data = ValidationPropertiesExtensionData { properties };
        let mut content = crate::atf::extension::ExtensionDataContent::new(
            crate::ext::step::VALIDATION_PROPERTIES_TYPE_ID,
            crate::atf::extension::ExtensionData::to_bytes(&data),
        );
        content.length_unit = Some(AtfUnit::Centimeter);
        u.node_mut(node).extensions.push(content);
    }
}

/// The SI prefixes in schema order (exa 0 … atto 15).
const SI_PREFIXES: [&str; 16] = [
    "EXA", "PETA", "TERA", "GIGA", "MEGA", "KILO", "HECTO", "DECA", "DECI", "CENTI", "MILLI",
    "MICRO", "NANO", "PICO", "FEMTO", "ATTO",
];

/// The `UnitTypeEnum` code of a named unit, as the physical-material reading classifies
/// it: SI metres and grams by prefix, the radian, and conversion-based units by their
/// factor; 0 for anything else. An SI metre with a prefix from exa to mega is read as the
/// metre, with a warning.
fn named_unit_code(ex: &Exchange, unit: u64, events: &mut EventManager) -> i32 {
    use crate::ext::physical_material as pm;
    if let Some(si) = ex.record(unit, "SI_UNIT") {
        let prefix = si
            .params
            .first()
            .and_then(Param::as_enum)
            .and_then(|p| SI_PREFIXES.iter().position(|x| *x == p));
        return match si.params.get(1).and_then(Param::as_enum) {
            Some("METRE") => {
                if matches!(prefix, Some(0..=4)) {
                    events.warning(
                        "File units changed to Meters as the specified unit is too large.",
                    );
                }
                pm::si_length_code(prefix)
            }
            Some("GRAM") => pm::si_mass_code(prefix),
            Some("RADIAN") => 34,
            _ => 0,
        };
    }
    let Some(c) = ex.record(unit, "CONVERSION_BASED_UNIT") else {
        return 0;
    };
    let Some(mr) = c
        .params
        .get(1)
        .and_then(Param::as_ref)
        .and_then(|m| ex.get(m))
        .and_then(|recs| recs.iter().find(|r| r.name.ends_with("MEASURE_WITH_UNIT")))
    else {
        return 0;
    };
    let value = mr.params.first().and_then(Param::as_f64).unwrap_or(0.0);
    let base = match mr.params.get(1).and_then(Param::as_ref) {
        Some(b) if ex.record(b, "SI_UNIT").is_some() => named_unit_code(ex, b, events),
        _ => 0,
    };
    if base == 34 {
        if (value - std::f64::consts::PI / 180.0).abs() <= 0.001 {
            35
        } else if (value - 1.0).abs() <= 0.001 {
            34
        } else {
            0
        }
    } else if (36..=42).contains(&base) {
        pm::conversion_mass_code(base, value)
    } else {
        pm::conversion_length_code(base, value)
    }
}

/// Whether a named unit counts as a length in a derived unit: an SI length unit, or a
/// conversion-based unit whose factor is a length measure.
fn is_length_unit(ex: &Exchange, unit: u64) -> bool {
    if ex.record(unit, "SI_UNIT").is_some() {
        return ex.is(unit, "LENGTH_UNIT");
    }
    ex.record(unit, "CONVERSION_BASED_UNIT")
        .and_then(|c| c.params.get(1).and_then(Param::as_ref))
        .is_some_and(|m| ex.is(m, "LENGTH_MEASURE_WITH_UNIT"))
}

/// The unit text of a derived unit for the physical-material record: the name of the last
/// non-length element, `/`, then the volume name of the last length element (exponents
/// are not read). `None` when the unit is not a derived unit.
fn derived_unit_text(ex: &Exchange, unit: u64, events: &mut EventManager) -> Option<String> {
    use crate::ext::physical_material as pm;
    let d = ex.record(unit, "DERIVED_UNIT")?;
    let mut mass = "";
    let mut length = "";
    for e in d
        .params
        .first()
        .and_then(Param::as_list)
        .unwrap_or_default()
        .iter()
        .filter_map(Param::as_ref)
    {
        let Some(u) = ex
            .record(e, "DERIVED_UNIT_ELEMENT")
            .and_then(|el| el.params.first())
            .and_then(Param::as_ref)
        else {
            continue;
        };
        let code = named_unit_code(ex, u, events);
        let text = match pm::volume_name(code) {
            "" => pm::mass_name(code),
            v => v,
        };
        if is_length_unit(ex, u) {
            length = text;
        } else {
            mass = text;
        }
    }
    Some(format!("{mass}/{length}"))
}

/// The physical-material records of the product definitions: (name, density value,
/// density unit). Every property definition representation contributes through the first
/// item of its representation: a descriptive item with a non-empty description sets the
/// name; a measure item with a positive ratio value and a derived unit sets the property.
/// Then every make-from usage option gives the relating definition the name of the related
/// product and, when the related definition has a record, its property.
fn physical_records(
    ex: &Exchange,
    products: &HashMap<u64, ProductInfo>,
    events: &mut EventManager,
) -> HashMap<u64, (String, f64, String)> {
    let mut out: HashMap<u64, (String, f64, String)> = HashMap::new();
    let mut pdrs = ex.all("PROPERTY_DEFINITION_REPRESENTATION");
    pdrs.extend(ex.all("SHAPE_DEFINITION_REPRESENTATION"));
    pdrs.sort_unstable();
    for pdr in pdrs {
        let Some(r) = ex.get(pdr).and_then(|recs| {
            recs.iter()
                .find(|r| r.name.ends_with("DEFINITION_REPRESENTATION"))
        }) else {
            continue;
        };
        let (Some(def), Some(rep)) = (
            r.params.first().and_then(Param::as_ref),
            r.params.get(1).and_then(Param::as_ref),
        ) else {
            continue;
        };
        let Some(&item) = rep_items(ex, rep).first() else {
            continue;
        };
        let Some(pd) = ex
            .get(def)
            .and_then(|recs| recs.first())
            .filter(|d| {
                matches!(
                    d.name.as_str(),
                    "PROPERTY_DEFINITION" | "PRODUCT_DEFINITION_SHAPE"
                )
            })
            .and_then(|d| d.params.get(2))
            .and_then(Param::as_ref)
            .filter(|pd| products.contains_key(pd))
        else {
            continue;
        };
        if let Some(dri) = ex.record(item, "DESCRIPTIVE_REPRESENTATION_ITEM") {
            let text = dri
                .params
                .get(1)
                .and_then(Param::as_str)
                .unwrap_or_default();
            if !text.is_empty() {
                out.entry(pd)
                    .or_insert_with(|| (String::new(), 0.0, String::new()))
                    .0 = text.to_string();
            }
        } else if let Some(mri) = ex.record(item, "MEASURE_REPRESENTATION_ITEM") {
            let value = match mri.params.get(1) {
                Some(Param::Typed(t, v)) if t == "POSITIVE_RATIO_MEASURE" => v.as_f64(),
                _ => None,
            };
            let unit = mri
                .params
                .get(2)
                .and_then(Param::as_ref)
                .and_then(|u| derived_unit_text(ex, u, events));
            if let (Some(v), Some(u)) = (value, unit) {
                let e = out
                    .entry(pd)
                    .or_insert_with(|| (String::new(), 0.0, String::new()));
                e.1 = v;
                e.2 = u;
            }
        }
    }
    for mfuo in ex.all("MAKE_FROM_USAGE_OPTION") {
        let Some(r) = ex.record(mfuo, "MAKE_FROM_USAGE_OPTION") else {
            continue;
        };
        let (Some(relating), Some(related)) = (
            r.params.get(3).and_then(Param::as_ref),
            r.params.get(4).and_then(Param::as_ref),
        ) else {
            continue;
        };
        if !products.contains_key(&relating) || !products.contains_key(&related) {
            continue;
        }
        let name = product_definition(ex, related)
            .and_then(|p| p.params.get(2).and_then(Param::as_ref))
            .and_then(|f| ex.get(f).and_then(|recs| recs.first()))
            .and_then(|f| f.params.get(2).and_then(Param::as_ref))
            .and_then(|p| ex.record(p, "PRODUCT"))
            .and_then(|p| p.params.get(1).and_then(Param::as_str))
            .map(str::to_string);
        if let Some(n) = name {
            out.entry(relating)
                .or_insert_with(|| (String::new(), 0.0, String::new()))
                .0 = n;
        }
        if let Some((_, v, u)) = out.get(&related).cloned() {
            let e = out
                .entry(relating)
                .or_insert_with(|| (String::new(), 0.0, String::new()));
            e.1 = v;
            e.2 = u;
        }
    }
    out
}

/// The name of a length, area, volume or mass unit (`millimetre`, `square inch`,
/// `kilogram`); `None` for derived units and unknown forms.
fn unit_name(ex: &Exchange, unit: u64) -> Option<String> {
    if let Some(si) = ex.record(unit, "SI_UNIT") {
        let prefix = si
            .params
            .first()
            .and_then(Param::as_enum)
            .map(str::to_ascii_lowercase)
            .unwrap_or_default();
        let name = si.params.get(1)?.as_enum()?;
        let (power, base) = match name {
            "METRE" => ("", "metre"),
            "SQUARE_METRE" => ("square ", "metre"),
            "CUBIC_METRE" => ("cubic ", "metre"),
            "GRAM" => ("", "gram"),
            _ => return None,
        };
        return Some(format!("{power}{prefix}{base}"));
    }
    let c = ex.record(unit, "CONVERSION_BASED_UNIT")?;
    let name = c.params.first()?.as_str()?.to_ascii_lowercase();
    // A conversion-based length unit names areas and volumes by its power.
    let power = ex
        .get(unit)?
        .iter()
        .find_map(|r| match r.name.as_str() {
            "AREA_UNIT" => Some("square "),
            "VOLUME_UNIT" => Some("cubic "),
            _ => None,
        })
        .unwrap_or("");
    Some(format!("{power}{name}"))
}

/// The value of one representation item of a user-defined attribute.
fn attribute_value(ex: &Exchange, item: u64) -> Option<crate::atf::model::PropertyValue> {
    use crate::atf::model::PropertyValue;
    let recs = ex.get(item)?;
    let r = recs.first()?;
    let p1 = r.params.get(1);
    match r.name.as_str() {
        "DESCRIPTIVE_REPRESENTATION_ITEM" => Some(PropertyValue::Text(p1?.as_str()?.to_string())),
        "INTEGER_REPRESENTATION_ITEM" => Some(PropertyValue::Integer(p1?.as_f64()? as i32)),
        "REAL_REPRESENTATION_ITEM" => Some(PropertyValue::Real(p1?.as_f64()?)),
        "BOOLEAN_REPRESENTATION_ITEM" => Some(PropertyValue::Boolean(p1?.as_bool()?)),
        "VALUE_REPRESENTATION_ITEM" => match p1? {
            Param::Typed(t, v) if t == "COUNT_MEASURE" => {
                Some(PropertyValue::Integer(v.as_f64()? as i32))
            }
            Param::Typed(t, v) if t == "NUMERIC_MEASURE" || t == "PARAMETER_VALUE" => {
                Some(PropertyValue::Real(v.as_f64()?))
            }
            _ => None,
        },
        "MEASURE_REPRESENTATION_ITEM" => {
            let Param::Typed(t, v) = p1? else {
                return None;
            };
            if !matches!(
                t.as_str(),
                "LENGTH_MEASURE"
                    | "POSITIVE_LENGTH_MEASURE"
                    | "AREA_MEASURE"
                    | "VOLUME_MEASURE"
                    | "MASS_MEASURE"
            ) {
                return None;
            }
            let value = v.as_f64()?;
            Some(
                match r
                    .params
                    .get(2)
                    .and_then(Param::as_ref)
                    .and_then(|u| unit_name(ex, u))
                {
                    Some(unit) => PropertyValue::Measure { value, unit },
                    None => PropertyValue::Real(value),
                },
            )
        }
        _ => None,
    }
}

/// Reads user-defined attributes into the property database: a property definition
/// tied by a general property association to a general property is one attribute,
/// named after the definition, valued from its representation's items (several values
/// make a set). Attributes on a product definition (directly or through its shape) go
/// to the part or assembly node, those on an assembly usage to the instance node.
/// Groups (property definition relationships) come first per node, as a property
/// referring to its members; the rest are linked in file order. Property ids are the
/// file name, a hyphen and the definition's instance number.
fn attach_user_attributes(u: &mut Universe, ex: &Exchange, links: &Links<'_>, prefix: &str) {
    use crate::atf::model::{Property, PropertyValue};
    let uda: std::collections::HashSet<u64> = ex
        .all("GENERAL_PROPERTY_ASSOCIATION")
        .into_iter()
        .filter_map(|a| {
            let r = ex.record(a, "GENERAL_PROPERTY_ASSOCIATION")?;
            let gp = r.params.get(2)?.as_ref()?;
            ex.is(gp, "GENERAL_PROPERTY").then_some(())?;
            let d = r.params.get(3)?.as_ref()?;
            ex.is(d, "PROPERTY_DEFINITION").then_some(d)
        })
        .collect();
    let node_of = |d: u64| -> Option<NodeId> {
        let t = ex
            .record(d, "PROPERTY_DEFINITION")?
            .params
            .get(2)?
            .as_ref()?;
        if product_definition(ex, t).is_some() {
            links.built.get(&t).copied()
        } else if ex.is(t, "PRODUCT_DEFINITION_SHAPE") {
            links.built.get(&shape_product(ex, t)?).copied()
        } else if ex.is(t, "NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
            links.instances.get(&t)?.first().copied()
        } else {
            None
        }
    };
    let name_of = |d: u64| -> String {
        ex.record(d, "PROPERTY_DEFINITION")
            .and_then(|r| r.params.first())
            .and_then(Param::as_str)
            .unwrap_or_default()
            .to_string()
    };
    // The representations of each definition, in file order.
    let mut reps: HashMap<u64, Vec<u64>> = HashMap::new();
    for pdr in ex.all("PROPERTY_DEFINITION_REPRESENTATION") {
        if let Some(r) = ex.record(pdr, "PROPERTY_DEFINITION_REPRESENTATION")
            && let (Some(d), Some(rep)) = (
                r.params.first().and_then(Param::as_ref),
                r.params.get(1).and_then(Param::as_ref),
            )
        {
            reps.entry(d).or_default().push(rep);
        }
    }
    let value_of = |rep: u64| -> Option<PropertyValue> {
        let mut values: Vec<PropertyValue> = rep_items(ex, rep)
            .into_iter()
            .filter_map(|i| attribute_value(ex, i))
            .collect();
        let several = rep_items(ex, rep).len() > 1;
        match values.len() {
            0 => None,
            1 if !several => values.pop(),
            _ => Some(PropertyValue::Set(values)),
        }
    };
    let id_of = |d: u64| format!("{prefix}-{d}");
    // Nodes in the order their first attribute appears.
    let defs: Vec<u64> = ex
        .all("PROPERTY_DEFINITION")
        .into_iter()
        .filter(|d| uda.contains(d))
        .collect();
    let relationships: Vec<(u64, u64)> = ex
        .all("PROPERTY_DEFINITION_RELATIONSHIP")
        .into_iter()
        .filter_map(|r| {
            let r = ex.record(r, "PROPERTY_DEFINITION_RELATIONSHIP")?;
            Some((r.params.get(2)?.as_ref()?, r.params.get(3)?.as_ref()?))
        })
        .filter(|(g, m)| uda.contains(g) && uda.contains(m))
        .collect();
    let mut nodes: Vec<NodeId> = Vec::new();
    for &d in &defs {
        if let Some(n) = node_of(d)
            && !nodes.contains(&n)
        {
            nodes.push(n);
        }
    }
    for node in nodes {
        let mut members_used: std::collections::HashSet<u64> = std::collections::HashSet::new();
        let mut groups: Vec<(u64, Vec<String>)> = Vec::new();
        for &(g, m) in &relationships {
            if node_of(g) != Some(node) {
                continue;
            }
            let gi = match groups.iter().position(|(x, _)| *x == g) {
                Some(i) => i,
                None => {
                    groups.push((g, Vec::new()));
                    groups.len() - 1
                }
            };
            if node_of(m) != Some(node) {
                continue;
            }
            let Some(value) = reps
                .get(&m)
                .and_then(|v| v.first())
                .and_then(|&r| value_of(r))
            else {
                continue;
            };
            u.properties.push(Property {
                id: id_of(m),
                name: name_of(m),
                value,
            });
            groups[gi].1.push(id_of(m));
            members_used.insert(m);
        }
        let group_defs: Vec<u64> = groups.iter().map(|(g, _)| *g).collect();
        for (g, members) in groups {
            u.properties.push(Property {
                id: id_of(g),
                name: name_of(g),
                value: PropertyValue::References(members),
            });
            u.node_mut(node).property_ids.push(id_of(g));
        }
        for &d in &defs {
            if members_used.contains(&d) || group_defs.contains(&d) || node_of(d) != Some(node) {
                continue;
            }
            for &rep in reps.get(&d).map(Vec::as_slice).unwrap_or_default() {
                let Some(value) = value_of(rep) else {
                    continue;
                };
                u.properties.push(Property {
                    id: id_of(d),
                    name: name_of(d),
                    value,
                });
                u.node_mut(node).property_ids.push(id_of(d));
            }
        }
    }
}

/// What the reader attaches beyond the geometry and structure.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ReadOptions {
    /// Attach the geometric and assembly validation properties as extension data (on
    /// when the consumer accepts their type id).
    pub validation_properties: bool,
    /// Read user-defined attributes into the property database (the producer option).
    pub user_defined_attributes: bool,
    /// Read semantic PMI into the semantic extension data of each part (on when the
    /// consumer accepts it and constructive geometry is wanted).
    pub semantic_pmi: bool,
    /// Attach the physical-material extension data to each part with a material record
    /// (on when the consumer accepts its type id).
    pub physical_material: bool,
}

/// Reads a STEP file into a universe with the default options.
///
/// # Errors
/// Text that is not STEP (file error 4) or a file with no body (file error 5).
pub fn read(text: &[u8], name: &str, events: &mut EventManager) -> Result<Universe> {
    read_with_options(text, name, &ReadOptions::default(), events)
}

/// Reads a STEP file into a universe.
///
/// # Errors
/// Text that is not STEP (file error 4) or a file with no body (file error 5).
pub fn read_with_options(
    text: &[u8],
    name: &str,
    options: &ReadOptions,
    events: &mut EventManager,
) -> Result<Universe> {
    let ex = super::p21::parse(text).map_err(|e| bad(e.to_string()))?;
    let (unit, scale, angle) = units(&ex);
    let rd = Reader {
        ex: &ex,
        scale,
        angle,
    };
    // Product definitions and their names.
    let mut products: HashMap<u64, ProductInfo> = HashMap::new();
    let mut pd_order = Vec::new();
    for pd in ex
        .order
        .iter()
        .copied()
        .filter(|&id| product_definition(&ex, id).is_some())
    {
        let r = product_definition(&ex, pd).unwrap_or_else(|| unreachable!());
        let pname = r
            .params
            .get(2)
            .and_then(Param::as_ref)
            .and_then(|f| {
                ex.record(f, "PRODUCT_DEFINITION_FORMATION")
                    .or_else(|| ex.record(f, "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"))
            })
            .and_then(|f| f.params.get(2).and_then(Param::as_ref))
            .and_then(|p| ex.record(p, "PRODUCT"))
            .map(|p| {
                let n = p.params.get(1).and_then(Param::as_str).unwrap_or_default();
                let id = p.params.first().and_then(Param::as_str).unwrap_or_default();
                if n.is_empty() { id } else { n }.to_string()
            })
            .unwrap_or_default();
        products.insert(
            pd,
            ProductInfo {
                name: pname,
                ..ProductInfo::default()
            },
        );
        pd_order.push(pd);
    }
    // Shapes: product definition shape -> product definition (or an assembly usage).
    let pds_target = |pds: u64| -> Option<u64> {
        ex.record(pds, "PRODUCT_DEFINITION_SHAPE")
            .and_then(|r| r.params.get(2))
            .and_then(Param::as_ref)
    };
    for sdr in ex.all("SHAPE_DEFINITION_REPRESENTATION") {
        let Some(r) = ex.record(sdr, "SHAPE_DEFINITION_REPRESENTATION") else {
            continue;
        };
        let (Some(pds), Some(rep)) = (
            r.params.first().and_then(Param::as_ref),
            r.params.get(1).and_then(Param::as_ref),
        ) else {
            continue;
        };
        if let Some(p) = pds_target(pds).and_then(|pd| products.get_mut(&pd)) {
            p.reps.push(rep);
        }
    }
    let lost = |events: &mut EventManager, message: String| {
        events.object(Severity::Error, None, message);
    };
    for (id, by) in missing_structure(&ex) {
        lost(
            events,
            format!(
                "item #{id}: #{by} of the assembly structure refers to it and the file does not hold it"
            ),
        );
    }
    // The representation each product's placements live in.
    let mut used_as_child = Vec::new();
    let mut placed_usages = std::collections::HashSet::new();
    for cdsr in ex.all("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
        let Some(r) = ex.record(cdsr, "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") else {
            continue;
        };
        let (Some(rel), Some(pds)) = (
            r.params.first().and_then(Param::as_ref),
            r.params.get(1).and_then(Param::as_ref),
        ) else {
            continue;
        };
        let Some(nauo) = pds_target(pds) else {
            continue;
        };
        let Some(n) = ex.record(nauo, "NEXT_ASSEMBLY_USAGE_OCCURRENCE") else {
            continue;
        };
        let (Some(parent), Some(child)) = (
            n.params.get(3).and_then(Param::as_ref),
            n.params.get(4).and_then(Param::as_ref),
        ) else {
            continue;
        };
        let iname = n
            .params
            .get(1)
            .and_then(Param::as_str)
            .filter(|s| !s.is_empty())
            .or_else(|| n.params.first().and_then(Param::as_str))
            .unwrap_or_default()
            .to_string();
        // The transformation: item 1 (in the child's representation) onto item 2 (in
        // the parent's).
        let mut m = Matrix4::IDENTITY;
        if let Some(t) = ex
            .record(rel, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
            .and_then(|r| r.params.first())
            .and_then(Param::as_ref)
        {
            let between = || -> Result<Matrix4> {
                let idt = ex
                    .record(t, "ITEM_DEFINED_TRANSFORMATION")
                    .ok_or_else(|| bad("the transformation is of a kind that is not read"))?;
                let (Some(a), Some(b)) = (
                    idt.params.get(2).and_then(Param::as_ref),
                    idt.params.get(3).and_then(Param::as_ref),
                ) else {
                    return Err(bad("the transformation names no placements"));
                };
                let fa = rd.placement(a)?.matrix();
                let fb = rd.placement(b)?.matrix();
                let inv = super::super::invert(&fa)
                    .ok_or_else(|| bad("the transformation cannot be turned round"))?;
                Ok(mul(&fb, &inv))
            };
            match between() {
                Ok(t) => m = t,
                Err(e) => lost(
                    events,
                    format!("the placement of component {iname} (#{nauo}): {}", e.detail),
                ),
            }
        }
        placed_usages.insert(nauo);
        if let Some(p) = products.get_mut(&parent) {
            p.children.push((child, iname, m, nauo));
            used_as_child.push(child);
        }
    }
    // A use without a placement leaves its component beside the assembly.
    for id in ex.all("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
        let known = |k: usize| {
            ex.record(id, "NEXT_ASSEMBLY_USAGE_OCCURRENCE")
                .and_then(|n| n.params.get(k))
                .and_then(Param::as_ref)
                .is_some_and(|pd| products.contains_key(&pd))
        };
        if known(3) && known(4) && !placed_usages.contains(&id) {
            lost(
                events,
                format!("the placement of the component use #{id} is not in the file"),
            );
        }
    }
    // Materials (name and density property definitions).
    for pdef in ex.all("PROPERTY_DEFINITION_REPRESENTATION") {
        let Some(r) = ex.record(pdef, "PROPERTY_DEFINITION_REPRESENTATION") else {
            continue;
        };
        let (Some(def), Some(rep)) = (
            r.params.first().and_then(Param::as_ref),
            r.params.get(1).and_then(Param::as_ref),
        ) else {
            continue;
        };
        let Some(d) = ex.record(def, "PROPERTY_DEFINITION") else {
            continue;
        };
        if d.params.first().and_then(Param::as_str) != Some("material property") {
            continue;
        }
        let Some(pd) = d.params.get(2).and_then(Param::as_ref) else {
            continue;
        };
        let Some(p) = products.get_mut(&pd) else {
            continue;
        };
        let what = d.params.get(1).and_then(Param::as_str).unwrap_or_default();
        for item in rep_items(&ex, rep) {
            let Some(it) = ex.get(item).and_then(|v| v.first()) else {
                continue;
            };
            match (what, it.name.as_str()) {
                ("material name", "DESCRIPTIVE_REPRESENTATION_ITEM") => {
                    let n = it.params.get(1).and_then(Param::as_str).unwrap_or_default();
                    p.material.get_or_insert((String::new(), None)).0 = n.to_string();
                }
                ("density" | "density of part", "MEASURE_REPRESENTATION_ITEM") => {
                    p.material.get_or_insert((String::new(), None)).1 =
                        it.params.get(1).and_then(Param::as_f64);
                }
                _ => {}
            }
        }
    }
    // Colours by item; an over-riding style wins over a plain one.
    let mut colours: HashMap<u64, (String, Rgba)> = HashMap::new();
    for (kind, overrides) in [
        ("STYLED_ITEM", false),
        ("OVER_RIDING_STYLED_ITEM", true),
        ("CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM", true),
    ] {
        for si in ex.all(kind) {
            let Some(r) = ex.record(si, kind) else {
                continue;
            };
            let item = if r.name == "STYLED_ITEM" {
                r.params.get(2)
            } else {
                // The over-riding forms repeat the styled item's parameters first.
                ex.record(si, "STYLED_ITEM")
                    .and_then(|s| s.params.get(2))
                    .or(r.params.get(2))
            };
            let styled = ex.record(si, "STYLED_ITEM").unwrap_or(r);
            if let (Some(item), Some(c)) = (item.and_then(Param::as_ref), style_colour(&ex, styled))
            {
                if overrides {
                    colours.insert(item, c);
                } else {
                    colours.entry(item).or_insert(c);
                }
            }
        }
    }
    // The item a styled item (or the item itself) stands for.
    let styled_target = |id: u64| -> u64 {
        ex.get(id)
            .and_then(|v| v.iter().find(|r| r.name.ends_with("STYLED_ITEM")))
            .and_then(|r| r.params.get(2))
            .and_then(Param::as_ref)
            .unwrap_or(id)
    };
    // Hidden items.
    let mut hidden: std::collections::HashSet<u64> = std::collections::HashSet::new();
    for inv in ex.all("INVISIBILITY") {
        if let Some(l) = ex
            .record(inv, "INVISIBILITY")
            .and_then(|r| r.params.first())
            .and_then(Param::as_list)
        {
            hidden.extend(l.iter().filter_map(Param::as_ref).map(styled_target));
        }
    }
    // Layers: name and the items assigned.
    let mut layers: Vec<(String, Vec<u64>)> = Vec::new();
    for pla in ex.all("PRESENTATION_LAYER_ASSIGNMENT") {
        let Some(r) = ex.record(pla, "PRESENTATION_LAYER_ASSIGNMENT") else {
            continue;
        };
        let name = r.params.first().and_then(Param::as_str).unwrap_or_default();
        let items = r
            .params
            .get(2)
            .and_then(Param::as_list)
            .map(|l| {
                l.iter()
                    .filter_map(Param::as_ref)
                    .map(styled_target)
                    .collect()
            })
            .unwrap_or_default();
        layers.push((name.to_string(), items));
    }
    // The schema: an unknown one is reported (file error 14) and reading goes on.
    let schemas = ex.schemas();
    if !schemas.iter().any(|sch| {
        let up = sch.to_ascii_uppercase();
        KNOWN_SCHEMAS.iter().any(|k| up.starts_with(k))
    }) {
        events.exception(
            Severity::Warning,
            format!(
                "file error {}: schema {:?} is not supported; reading on",
                FileErrorCode::SchemaNotSupported.code(),
                schemas
            ),
        );
    }

    let file_name = name.to_string();
    let roots: Vec<u64> = pd_order
        .iter()
        .copied()
        .filter(|pd| !used_as_child.contains(pd))
        .collect();
    // Bodies no product comes to: the record that gives them to one is missing, or of a
    // kind that is not read.
    if !products.is_empty() {
        let held: std::collections::HashSet<u64> = products
            .values()
            .flat_map(|p| &p.reps)
            .flat_map(|&rep| related_reps(&ex, rep))
            .flat_map(|rep| rep_items(&ex, rep))
            .collect();
        for (id, kind) in unreached(&ex, &held) {
            lost(
                events,
                format!("item #{id} ({kind}): no component of the file holds this geometry"),
            );
        }
    }
    let any_assembly = products.values().any(|p| !p.children.is_empty());
    let mut u = Universe::new(
        file_name,
        unit.or(Some(AtfUnit::Centimeter)),
        any_assembly || roots.len() > 1,
    );
    let mut built: HashMap<u64, NodeId> = HashMap::new();
    let mut styles: HashMap<(String, [u8; 4]), NodeId> = HashMap::new();
    let mut bodies = 0usize;
    struct State<'s> {
        rd: &'s Reader<'s>,
        ex: &'s Exchange,
        products: &'s HashMap<u64, ProductInfo>,
        colours: &'s HashMap<u64, (String, Rgba)>,
        hidden: &'s std::collections::HashSet<u64>,
        built: &'s mut HashMap<u64, NodeId>,
        styles: &'s mut HashMap<(String, [u8; 4]), NodeId>,
        bodies: &'s mut usize,
        item_nodes: HashMap<u64, Vec<NodeId>>,
        instances: HashMap<u64, Vec<NodeId>>,
        /// Face entity -> (body persistent id, face sub-entity id).
        faces: HashMap<u64, (String, String)>,
        key: &'s str,
        physical: &'s HashMap<u64, (String, f64, String)>,
        parts: HashMap<u64, NodeId>,
    }
    /// The style node of a colour, made once per name and colour.
    fn style_node(u: &mut Universe, st: &mut State<'_>, name: &str, c: Rgba) -> NodeId {
        let key = (name.to_string(), [c.r, c.g, c.b, c.a]);
        if let Some(&s) = st.styles.get(&key) {
            return s;
        }
        let s = u.add(AtfNode::new(
            name,
            AtfData::RenderStyle(RenderStyle {
                color: c,
                texture: None,
            }),
        ));
        st.styles.insert(key, s);
        s
    }
    /// The node of one representation item: a body, a mesh or a geometric set; none
    /// for an item that cannot be read (reported).
    fn item_node(
        u: &mut Universe,
        st: &mut State<'_>,
        it: u64,
        events: &mut EventManager,
    ) -> Option<AtfNode> {
        let recs = st.ex.get(it)?;
        let kind = recs.first()?.name.clone();
        let name = recs
            .first()
            .and_then(|r| r.params.first())
            .and_then(Param::as_str)
            .unwrap_or_default()
            .to_string();
        let fail = |events: &mut EventManager, e: TranslatorError| {
            events.object(Severity::Error, None, format!("item #{it}: {e}"));
        };
        let mut n = if recs.iter().any(|r| BODY_ITEMS.contains(&r.name.as_str())) {
            let (x, face_ids) = match st.rd.body_with_faces(it) {
                Ok(x) => x,
                Err(e) => {
                    fail(events, e);
                    return None;
                }
            };
            let solid = x.is_solid();
            let body = match to_body(&x) {
                Ok(b) => b,
                Err(e) => {
                    fail(events, e);
                    return None;
                }
            };
            *st.bodies += 1;
            let walk = face_walk(&body);
            let mut face_styles = Vec::new();
            for (fe, fid) in face_ids.iter().zip(&walk) {
                if let Some((cname, c)) = st.colours.get(fe) {
                    face_styles.push((*fid, style_node(u, st, cname, *c)));
                }
            }
            let mut n = AtfNode::new(
                name,
                AtfData::Brep {
                    body: Box::new(body),
                    solid,
                },
            );
            n.face_styles = face_styles;
            // Sub-entity ids: the file name and the entity number of the body and faces.
            n.persistent_id = Some(format!("{}-{it}", st.key));
            for (fe, fid) in face_ids.iter().zip(&walk) {
                let sub = format!("{}-{fe}", st.key);
                n.sub_entities.push((*fid, sub.clone()));
                st.faces.insert(*fe, (format!("{}-{it}", st.key), sub));
            }
            n
        } else if MESH_ITEMS.contains(&kind.as_str()) {
            match st.rd.mesh(it, events) {
                Ok(m) if !m.triangles.is_empty() => {
                    *st.bodies += 1;
                    AtfNode::new(name, AtfData::PolygonMesh(m))
                }
                Ok(_) => return None,
                Err(e) => {
                    fail(events, e);
                    return None;
                }
            }
        } else {
            // A geometric set: curves, points and planes.
            let members: Vec<u64> = recs
                .first()
                .and_then(|r| r.params.get(1))
                .and_then(Param::as_list)
                .map(|l| l.iter().filter_map(Param::as_ref).collect())
                .unwrap_or_default();
            let mut children = Vec::new();
            for m in members {
                let Some(mr) = st.ex.get(m).and_then(|v| v.first()) else {
                    continue;
                };
                let mname = mr
                    .params
                    .first()
                    .and_then(Param::as_str)
                    .unwrap_or_default();
                let node = match mr.name.as_str() {
                    "CARTESIAN_POINT" => match st.rd.point(m) {
                        Ok(p) => AtfNode::new("Point", AtfData::Point(p)),
                        Err(e) => {
                            fail(events, e);
                            continue;
                        }
                    },
                    "PLANE" => {
                        let f = match mr
                            .params
                            .get(1)
                            .and_then(Param::as_ref)
                            .ok_or_else(|| bad("plane placement"))
                            .and_then(|pl| st.rd.placement(pl))
                        {
                            Ok(f) => f,
                            Err(e) => {
                                fail(events, e);
                                continue;
                            }
                        };
                        AtfNode::new(
                            mname,
                            AtfData::WorkPlane {
                                origin: f.o,
                                normal: f.z,
                                x_axis: f.x,
                            },
                        )
                    }
                    _ => match st.rd.free_curve(m) {
                        Ok(c) => AtfNode::new(mname, AtfData::Curve(c)),
                        Err(e) => {
                            fail(events, e);
                            continue;
                        }
                    },
                };
                let id = u.add(node);
                st.item_nodes.entry(m).or_default().push(id);
                children.push(id);
            }
            if children.is_empty() {
                return None;
            }
            *st.bodies += 1;
            AtfNode::new(name, AtfData::GeometricSet { children })
        };
        if let Some((cname, c)) = st.colours.get(&it) {
            n.style = Some(style_node(u, st, cname, *c));
        }
        if st.hidden.contains(&it) {
            n.visible = false;
        }
        Some(n)
    }
    fn build(
        u: &mut Universe,
        st: &mut State<'_>,
        pd: u64,
        events: &mut EventManager,
        depth: usize,
    ) -> Result<NodeId> {
        if let Some(&n) = st.built.get(&pd) {
            return Ok(n);
        }
        if depth > 64 {
            return Err(bad("assembly structure too deep"));
        }
        let p = &st.products[&pd];
        let mut items = Vec::new();
        // References to items the file does not hold: what they stood for is missing. The
        // representations themselves are looked for with the assembly structure.
        let mut dangling = std::collections::BTreeSet::new();
        let mut unread = std::collections::BTreeSet::new();
        let mut lost_items = Vec::new();
        for &rep in &p.reps {
            for r in related_reps(st.ex, rep) {
                for it in rep_items(st.ex, r) {
                    if st.ex.get(it).is_none() {
                        dangling.insert(it);
                    }
                    let wanted = st.ex.get(it).is_some_and(|v| {
                        v.iter().any(|x| {
                            let n = x.name.as_str();
                            BODY_ITEMS.contains(&n)
                                || MESH_ITEMS.contains(&n)
                                || SET_ITEMS.contains(&n)
                        })
                    });
                    if wanted && !items.contains(&it) {
                        items.push(it);
                    }
                    let other = st.ex.get(it).and_then(|v| v.first());
                    if let Some(other) = other
                        && !wanted
                        && !is_helper(&other.name)
                        && unread.insert(it)
                    {
                        lost_items.push(format!(
                            "item #{it}: geometry of type {} is not read",
                            other.name
                        ));
                    }
                }
            }
        }
        for message in lost_items {
            events.object(Severity::Error, None, message);
        }
        for id in dangling {
            events.object(
                Severity::Error,
                None,
                format!("item #{id}: the file refers to it and does not hold it"),
            );
        }
        let part_data = || AtfData::Part {
            children: Vec::new(),
        };
        let has_children = !p.children.is_empty();
        let node = if has_children {
            u.add(AtfNode::new(
                p.name.clone(),
                AtfData::Assembly {
                    children: Vec::new(),
                },
            ))
        } else {
            u.add(AtfNode::new(p.name.clone(), part_data()))
        };
        st.built.insert(pd, node);
        // The bodies go in the node itself (a part) or in an own part placed at the
        // identity (an assembly).
        let body_parent = if has_children && !items.is_empty() {
            let own = u.add(AtfNode::new(p.name.clone(), part_data()));
            u.add_child(
                node,
                AtfNode::new(
                    p.name.clone(),
                    AtfData::Instance {
                        target: own,
                        transform: Matrix4::IDENTITY,
                    },
                ),
            );
            own
        } else {
            node
        };
        if !has_children || body_parent != node {
            st.parts.insert(pd, body_parent);
        }
        if let Some((mname, density)) = &p.material {
            let m = u.add(AtfNode::new(
                mname.clone(),
                AtfData::Material(Material { density: *density }),
            ));
            u.node_mut(body_parent).material = Some(m);
        }
        if let Some((mname, value, unit)) = st.physical.get(&pd) {
            use crate::atf::extension::ExtensionData;
            use crate::ext::physical_material::PhysicalMaterialExtensionData2;
            let mut d = PhysicalMaterialExtensionData2::new();
            d.set_material_name(mname.clone());
            d.set_material_property(
                cw_materials::physical::prop::DENSITY,
                cw_materials::physical::PhysicalMaterialProperty {
                    value: *value,
                    unit: unit.clone(),
                },
            );
            u.node_mut(body_parent).extensions.push(d.to_content());
        }
        for it in items {
            let Some(n) = item_node(u, st, it, events) else {
                continue;
            };
            let id = u.add_child(body_parent, n);
            st.item_nodes.entry(it).or_default().push(id);
        }
        for (child, iname, m, nauo) in &p.children {
            if !st.products.contains_key(child) {
                continue;
            }
            let target = build(u, st, *child, events, depth + 1)?;
            let inst = u.add_child(
                node,
                AtfNode::new(
                    iname.clone(),
                    AtfData::Instance {
                        target,
                        transform: *m,
                    },
                ),
            );
            st.instances.entry(*nauo).or_default().push(inst);
        }
        Ok(node)
    }
    let physical = if options.physical_material {
        physical_records(&ex, &products, events)
    } else {
        HashMap::new()
    };
    let mut st = State {
        rd: &rd,
        ex: &ex,
        products: &products,
        colours: &colours,
        hidden: &hidden,
        built: &mut built,
        styles: &mut styles,
        bodies: &mut bodies,
        item_nodes: HashMap::new(),
        instances: HashMap::new(),
        parts: HashMap::new(),
        faces: HashMap::new(),
        key: name,
        physical: &physical,
    };
    let root = u.root();
    match roots.as_slice() {
        [single] => {
            let n = build(&mut u, &mut st, *single, events, 0)?;
            // The root takes the single product's content.
            let data = u.node(n).data.clone();
            let name = u.node(n).name.clone();
            let material = u.node(n).material;
            let r = u.node_mut(root);
            r.data = data;
            r.name = name;
            r.material = material;
            // The emptied product node stays unreachable.
            u.node_mut(n).data = AtfData::Part {
                children: Vec::new(),
            };
            if st.parts.get(single) == Some(&n) {
                st.parts.insert(*single, root);
            }
            st.built.insert(*single, root);
        }
        many => {
            for &pd in many {
                let n = build(&mut u, &mut st, pd, events, 0)?;
                let name = u.node(n).name.clone();
                u.add_child(
                    root,
                    AtfNode::new(
                        name,
                        AtfData::Instance {
                            target: n,
                            transform: Matrix4::IDENTITY,
                        },
                    ),
                );
            }
        }
    }
    if *st.bodies == 0 && products.is_empty() {
        // A shell and its parent solid represent the same triangles. Only
        // outermost containers and unowned items belong in the loose list.
        let owned = ex
            .order
            .iter()
            .filter_map(|&id| ex.get(id)?.first())
            .filter(|r| {
                matches!(
                    r.name.as_str(),
                    "TESSELLATED_SOLID" | "TESSELLATED_SHELL" | "TESSELLATED_GEOMETRIC_SET"
                )
            })
            .filter_map(|r| r.params.get(1)?.as_list())
            .flatten()
            .filter_map(Param::as_ref)
            .collect::<std::collections::HashSet<_>>();
        let loose: Vec<u64> = ex
            .order
            .iter()
            .copied()
            .filter(|id| !owned.contains(id))
            .filter(|&i| {
                ex.get(i).is_some_and(|v| {
                    v.iter().any(|r| {
                        let n = r.name.as_str();
                        BODY_ITEMS.contains(&n) || MESH_ITEMS.contains(&n) || SET_ITEMS.contains(&n)
                    })
                })
            })
            .collect();
        for it in loose {
            if let Some(n) = item_node(&mut u, &mut st, it, events) {
                let root = u.root();
                let id = u.add_child(root, n);
                st.item_nodes.entry(it).or_default().push(id);
            }
        }
    }
    // Layers: the nodes made from the assigned items.
    for (name, items) in &layers {
        let members: Vec<NodeId> = items
            .iter()
            .filter_map(|i| st.item_nodes.get(i))
            .flatten()
            .copied()
            .collect();
        if !members.is_empty() {
            let root = u.root();
            u.add_child(root, AtfNode::new(name.clone(), AtfData::Layer { members }));
        }
    }
    let links = Links {
        built: &*st.built,
        item_nodes: &st.item_nodes,
        instances: &st.instances,
        parts: &st.parts,
    };
    if options.validation_properties {
        attach_validation(&mut u, &rd, &links);
    }
    if options.user_defined_attributes {
        attach_user_attributes(&mut u, &ex, &links, name);
    }
    if options.semantic_pmi {
        pmi::attach(&mut u, &rd, &links, &st.faces, name);
    }
    drop(st);
    if bodies == 0 {
        return Err(TranslatorError::file(
            FileErrorCode::EmptyFile,
            "the STEP file holds no body",
        ));
    }
    Ok(u)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::settings::TessellationSettings;
    use crate::formats::step::write::{tests as wt, write};
    use crate::options::StepConsumerOptions;
    use crate::tess::{mesh_volume, tessellate_body};

    fn volume(b: &cw_brep::BRepBody) -> f64 {
        let s = TessellationSettings {
            surface_tolerance: 1e-3,
            ..TessellationSettings::default()
        };
        mesh_volume(&tessellate_body(b, &s).unwrap())
    }

    fn bodies(u: &Universe) -> Vec<(String, f64, Option<Rgba>)> {
        u.occurrences()
            .iter()
            .filter_map(|o| {
                let n = u.node(o.node);
                match &n.data {
                    AtfData::Brep { body, .. } => Some((
                        n.name.clone(),
                        volume(body),
                        n.style.and_then(|s| match &u.node(s).data {
                            AtfData::RenderStyle(r) => Some(r.color),
                            _ => None,
                        }),
                    )),
                    _ => None,
                }
            })
            .collect()
    }

    #[test]
    fn primitives_round_trip_in_each_unit() {
        let prims = wt::primitives();
        let expected: Vec<f64> = prims.iter().map(|(_, b)| volume(b)).collect();
        for unit in [
            AtfUnit::Millimeter,
            AtfUnit::Inch,
            AtfUnit::Meter,
            AtfUnit::Centimeter,
        ] {
            let u = wt::universe(wt::primitives(), unit);
            let mut ev = EventManager::default();
            let text = write(
                &u,
                "p.stp",
                &StepConsumerOptions::default(),
                Some(unit),
                "t",
                &mut ev,
            )
            .unwrap();
            let back = read(text.as_bytes(), "p", &mut ev).unwrap();
            assert!(ev.events().is_empty(), "{:?}", ev.events());
            assert_eq!(back.file.length_unit, Some(unit));
            assert_eq!(back.node(back.root()).name, "Part 1");
            let got = bodies(&back);
            assert_eq!(got.len(), prims.len());
            for ((name, v, c), ((pname, _), e)) in got.iter().zip(prims.iter().zip(&expected)) {
                assert_eq!(name, pname);
                assert!((v - e).abs() < 2e-3 * e, "{name} {unit:?}: {v} vs {e}");
                assert_eq!(
                    *c,
                    Some(Rgba {
                        r: 0,
                        g: 0,
                        b: 255,
                        a: 255
                    })
                );
            }
        }
    }

    #[test]
    fn assembly_round_trip() {
        let m = cw_brep::TemporaryBRepManager::get();
        let sphere = m.create_sphere(Point3::new(0.0, 0.0, 0.0), 1.0).unwrap();
        let mut u = Universe::new("Asm", Some(AtfUnit::Millimeter), true);
        let part = u.add(AtfNode::new("Ball", AtfData::Part { children: vec![] }));
        u.add_child(
            part,
            AtfNode::new(
                "B",
                AtfData::Brep {
                    body: Box::new(sphere),
                    solid: true,
                },
            ),
        );
        {
            use crate::atf::extension::ExtensionData;
            use crate::ext::physical_material::{
                PhysicalMaterialDefinition, PhysicalMaterialExtensionData2,
            };
            let def = PhysicalMaterialDefinition {
                id: "steel".into(),
                name: "Steel".into(),
                density: 0.00785,
                ..PhysicalMaterialDefinition::default()
            };
            let content = PhysicalMaterialExtensionData2::from_definition(&def).to_content();
            u.node_mut(part).extensions.push(content);
        }
        for (k, x) in [3.0, -4.0].into_iter().enumerate() {
            let mut t = Matrix4::IDENTITY;
            t.m[0][3] = x;
            // A quarter turn about Z for the second instance.
            if k == 1 {
                t.m[0][0] = 0.0;
                t.m[0][1] = -1.0;
                t.m[1][0] = 1.0;
                t.m[1][1] = 0.0;
            }
            let root = u.root();
            u.add_child(
                root,
                AtfNode::new(
                    format!("Ball:{}", k + 1),
                    AtfData::Instance {
                        target: part,
                        transform: t,
                    },
                ),
            );
        }
        let mut ev = EventManager::default();
        let text = write(
            &u,
            "a.stp",
            &StepConsumerOptions::default(),
            Some(AtfUnit::Millimeter),
            "t",
            &mut ev,
        )
        .unwrap();
        assert_eq!(text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(), 2);
        assert_eq!(text.matches("PRODUCT(").count(), 2);
        let back = read(text.as_bytes(), "a", &mut ev).unwrap();
        assert!(back.is_assembly());
        let occ = back.occurrences();
        assert_eq!(occ.len(), 2);
        let xs: Vec<f64> = occ.iter().map(|o| o.world.m[0][3]).collect();
        assert!(
            (xs[0] - 3.0).abs() < 1e-9 && (xs[1] + 4.0).abs() < 1e-9,
            "{xs:?}"
        );
        assert!((occ[1].world.m[0][1] + 1.0).abs() < 1e-9);
        // Both instances share one part definition.
        let parents: Vec<NodeId> = occ.iter().map(|o| *o.path.last().unwrap()).collect();
        let targets: Vec<NodeId> = parents
            .iter()
            .map(|&i| match back.node(i).data {
                AtfData::Instance { target, .. } => target,
                _ => usize::MAX,
            })
            .collect();
        assert_eq!(targets[0], targets[1]);
        let names: Vec<&str> = parents
            .iter()
            .map(|&i| back.node(i).name.as_str())
            .collect();
        assert_eq!(names, ["Ball:1", "Ball:2"]);
        let mat = back
            .node(targets[0])
            .material
            .map(|m| (back.node(m).name.clone(), &back.node(m).data));
        assert!(
            matches!(mat, Some((ref n, AtfData::Material(Material { density: Some(d) }))) if n == "Steel" && (*d - 7850.0).abs() < 1e-9)
        );
        assert!(text.contains("DERIVED_UNIT_ELEMENT("));
        assert!(text.contains("'density measure',POSITIVE_RATIO_MEASURE(7849.999999999999),"));
        // With the extension accepted, the part carries the record: name, then the
        // density with the unit text of the derived unit.
        let options = ReadOptions {
            physical_material: true,
            ..ReadOptions::default()
        };
        let back = read_with_options(text.as_bytes(), "a", &options, &mut ev).unwrap();
        use crate::atf::extension::ExtensionData as _;
        use crate::ext::physical_material::{
            PHYSICAL_MATERIAL_TYPE_ID, PhysicalMaterialExtensionData2,
        };
        let rec = back
            .nodes()
            .iter()
            .find_map(|n| n.extension(PHYSICAL_MATERIAL_TYPE_ID))
            .map(|c| PhysicalMaterialExtensionData2::from_content(c).unwrap())
            .unwrap();
        assert_eq!(rec.material_name(), "Steel");
        let (p, specified) = rec.material_property(0);
        assert!((p.value - 7850.0).abs() < 1e-9);
        assert_eq!((p.unit.as_str(), specified), ("kg/m^3", true));
        assert_eq!(rec.0.properties.len(), 1);
    }

    #[test]
    fn foreign_conventions() {
        // A unit cube written by hand in the style other systems use: inch units, a
        // face with reversed sense, edges against their curves, a degree angle unit.
        let text = br"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('x'),'2;1');
FILE_NAME('c','',(''),(''),'','','');
FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);
#3=(CONVERSION_BASED_UNIT('INCH',#2)LENGTH_UNIT()NAMED_UNIT(#4));
#4=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
#5=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#3,#5))REPRESENTATION_CONTEXT('',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(1.,0.,0.));
#12=CARTESIAN_POINT('',(0.,1.,0.));
#13=VERTEX_POINT('',#10);
#14=VERTEX_POINT('',#11);
#15=VERTEX_POINT('',#12);
#20=DIRECTION('',(1.,0.,0.));
#21=VECTOR('',#20,1.);
#22=LINE('',#10,#21);
#23=EDGE_CURVE('',#13,#14,#22,.T.);
#24=DIRECTION('',(0.,1.,0.));
#25=VECTOR('',#24,1.);
#26=LINE('',#10,#25);
#27=EDGE_CURVE('',#15,#13,#26,.F.);
#28=DIRECTION('',(-1.,1.,0.));
#29=VECTOR('',#28,1.);
#30=LINE('',#11,#29);
#31=EDGE_CURVE('',#14,#15,#30,.T.);
#32=ORIENTED_EDGE('',*,*,#23,.T.);
#33=ORIENTED_EDGE('',*,*,#31,.T.);
#34=ORIENTED_EDGE('',*,*,#27,.T.);
#35=EDGE_LOOP('',(#32,#33,#34));
#36=FACE_OUTER_BOUND('',#35,.T.);
#37=DIRECTION('',(0.,0.,-1.));
#38=AXIS2_PLACEMENT_3D('',#10,#37,#20);
#39=PLANE('',#38);
#40=ADVANCED_FACE('',(#36),#39,.F.);
#41=OPEN_SHELL('',(#40));
#42=SHELL_BASED_SURFACE_MODEL('tri',(#41));
#43=SHAPE_REPRESENTATION('',(#42),#6);
ENDSEC;
END-ISO-10303-21;
";
        let mut ev = EventManager::default();
        let u = read(text, "c", &mut ev).unwrap();
        assert_eq!(u.file.length_unit, Some(AtfUnit::Inch));
        let occ = u.occurrences();
        assert_eq!(occ.len(), 1);
        let AtfData::Brep { body, solid } = &u.node(occ[0].node).data else {
            panic!()
        };
        assert!(!solid);
        let mesh = tessellate_body(body, &TessellationSettings::default()).unwrap();
        let bb = mesh.bounding_box().unwrap();
        assert!((bb.max.x - 2.54).abs() < 1e-9 && (bb.max.y - 2.54).abs() < 1e-9);
        // The face's material normal is +Z (a plane facing down used reversed).
        let n = mesh.triangle_normal(0);
        assert!(n.z > 0.99, "{n:?}");
        assert!(
            read(
                b"ISO-10303-21;HEADER;ENDSEC;DATA;ENDSEC;END-ISO-10303-21;",
                "e",
                &mut ev
            )
            .is_err()
        );
        let e = read(b"garbage", "g", &mut ev).unwrap_err();
        assert_eq!(
            e.kind,
            crate::error::ErrorKind::File(FileErrorCode::InvalidFile)
        );
    }

    /// A unit tetrahedron as a closed, outward-facing mesh.
    fn tetra() -> AtfMesh {
        AtfMesh {
            positions: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(0.0, 0.0, 1.0),
            ],
            normals: vec![Vector3::new(0., 0., 1.); 4],
            triangles: vec![[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]],
            ..AtfMesh::default()
        }
    }

    fn wire_universe() -> (Universe, std::collections::HashSet<NodeId>) {
        use cw_geom::Arc3D;
        let m = cw_brep::TemporaryBRepManager::get();
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        let mut u = Universe::new("P", Some(AtfUnit::Millimeter), false);
        let red = u.add(AtfNode::new(
            "Red",
            AtfData::RenderStyle(RenderStyle {
                color: Rgba {
                    r: 255,
                    g: 0,
                    b: 0,
                    a: 255,
                },
                texture: None,
            }),
        ));
        let root = u.root();
        let b = m.create_box(&obb).unwrap();
        let first_face = face_walk(&b)[2];
        let mut shown = AtfNode::new(
            "Shown",
            AtfData::Brep {
                body: Box::new(b),
                solid: true,
            },
        );
        shown.face_styles = vec![(first_face, red)];
        u.add_child(root, shown);
        let mut hidden = AtfNode::new(
            "Hidden",
            AtfData::Brep {
                body: Box::new(m.create_box(&obb).unwrap()),
                solid: true,
            },
        );
        hidden.visible = false;
        u.add_child(root, hidden);
        let mut mesh = AtfNode::new("Tet", AtfData::PolygonMesh(tetra()));
        mesh.style = Some(red);
        u.add_child(root, mesh);
        let line = u.add(AtfNode::new(
            "",
            AtfData::Curve(Curve3D::Line(
                Line3D::create(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)).unwrap(),
            )),
        ));
        let arc = u.add(AtfNode::new(
            "",
            AtfData::Curve(Curve3D::Arc(
                Arc3D::create_by_center(
                    Point3::new(0.0, 0.0, 0.0),
                    Vector3::new(0.0, 0.0, 1.0),
                    Vector3::new(1.0, 0.0, 0.0),
                    2.0,
                    0.0,
                    std::f64::consts::FRAC_PI_2,
                )
                .unwrap(),
            )),
        ));
        let pt = u.add(AtfNode::new(
            "p",
            AtfData::Point(Point3::new(1.0, 1.0, 0.0)),
        ));
        u.add_child(
            root,
            AtfNode::new(
                "Sketch1",
                AtfData::GeometricSet {
                    children: vec![line, arc, pt],
                },
            ),
        );
        u.add_child(
            root,
            AtfNode::new(
                "Sketch2",
                AtfData::Sketch {
                    transform: Matrix4::IDENTITY,
                    curves: vec![Curve3D::Circle(
                        Circle3D::create_by_center(
                            Point3::new(5.0, 0.0, 0.0),
                            Vector3::new(0.0, 0.0, 1.0),
                            1.0,
                        )
                        .unwrap(),
                    )],
                    points: vec![],
                },
            ),
        );
        u.add_child(
            root,
            AtfNode::new("", AtfData::Point(Point3::new(3.0, 3.0, 3.0))),
        );
        u.add_child(
            root,
            AtfNode::new(
                "WP",
                AtfData::WorkPlane {
                    origin: Point3::new(0.0, 0.0, 1.0),
                    normal: Vector3::new(0.0, 0.0, 1.0),
                    x_axis: Vector3::new(1.0, 0.0, 0.0),
                },
            ),
        );
        let all = (0..u.nodes().len()).collect();
        (u, all)
    }

    #[test]
    fn wireframe_meshes_hidden_bodies_and_face_colours() {
        let (u, all) = wire_universe();
        let mut ev = EventManager::default();
        let ap242 = StepConsumerOptions {
            application_protocol: 3,
            ..StepConsumerOptions::default()
        };
        let text = super::super::write::write_admitted(
            &u,
            Some(&all),
            "w.stp",
            &ap242,
            u.file.length_unit,
            "t",
            &mut ev,
        )
        .unwrap();
        assert!(ev.events().is_empty(), "{:?}", ev.events());
        for e in [
            "INVISIBILITY(",
            "CONSTRUCTIVE_GEOMETRY_REPRESENTATION(",
            "CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP(",
            "GEOMETRIC_CURVE_SET('Sketch1'",
            "GEOMETRIC_CURVE_SET('Sketch2'",
            "GEOMETRIC_SET('GEOSET'",
            "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION(",
            "COMPLEX_TRIANGULATED_SURFACE_SET('Tet'",
            "TRIMMED_CURVE(",
            "PLANE('WP'",
        ] {
            assert!(text.contains(e), "{e}");
        }
        let back = read(text.as_bytes(), "w", &mut ev).unwrap();
        let root = back.root();
        let kids: Vec<&AtfNode> = back
            .node(root)
            .data
            .children()
            .iter()
            .map(|&c| back.node(c))
            .collect();
        let shown = kids.iter().find(|n| n.name == "Shown").unwrap();
        assert!(shown.visible);
        assert_eq!(shown.face_styles.len(), 1);
        let AtfData::Brep { body, .. } = &shown.data else {
            panic!()
        };
        assert_eq!(face_walk(body)[2], shown.face_styles[0].0);
        assert!(!kids.iter().find(|n| n.name == "Hidden").unwrap().visible);
        let tet = kids.iter().find(|n| n.name == "Tet").unwrap();
        let AtfData::PolygonMesh(m) = &tet.data else {
            panic!()
        };
        assert_eq!(m.triangles.len(), 4);
        assert_eq!(m.normals, tetra().normals);
        assert!((mesh_volume(m) - 1.0 / 6.0).abs() < 1e-9);
        assert!(tet.style.is_some());
        let set = |name: &str| -> Vec<&AtfData> {
            let n = kids.iter().find(|n| n.name == name).unwrap();
            let AtfData::GeometricSet { children } = &n.data else {
                panic!("{name}")
            };
            children.iter().map(|&c| &back.node(c).data).collect()
        };
        let s1 = set("Sketch1");
        assert_eq!(s1.len(), 3);
        let AtfData::Curve(Curve3D::Line(l)) = s1[0] else {
            panic!("{:?}", s1[0])
        };
        assert!(l.end_point().distance_to(Point3::new(2.0, 0.0, 0.0)) < 1e-9);
        let AtfData::Curve(Curve3D::Arc(a)) = s1[1] else {
            panic!("{:?}", s1[1])
        };
        let r = a.parameter_range();
        let end = a.evaluate(r.end, 0).unwrap().point;
        assert!(
            end.distance_to(Point3::new(0.0, 2.0, 0.0)) < 1e-9,
            "{end:?}"
        );
        assert!(matches!(s1[2], AtfData::Point(_)));
        assert!(matches!(
            set("Sketch2")[0],
            AtfData::Curve(Curve3D::Circle(_))
        ));
        let geo = set("GEOSET");
        assert!(geo.iter().any(|d| matches!(d, AtfData::WorkPlane { .. })));
        assert!(
            geo.iter()
                .any(|d| matches!(d, AtfData::Point(p) if p.x == 3.0))
        );
        // The point members read as "Point".
        let gs = kids.iter().find(|n| n.name == "Sketch1").unwrap();
        let AtfData::GeometricSet { children } = &gs.data else {
            panic!()
        };
        assert_eq!(back.node(children[2]).name, "Point");

        // AP214: wireframe in a wireframe representation, meshes left out with a warning,
        // and without a run's admitted set the hidden body is not written.
        let mut ev = EventManager::default();
        let text = write(
            &u,
            "w.stp",
            &StepConsumerOptions::default(),
            u.file.length_unit,
            "t",
            &mut ev,
        )
        .unwrap();
        assert!(text.contains("GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION("));
        assert!(!text.contains("TESSELLATED"));
        assert!(!text.contains("INVISIBILITY"));
        assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 1);
        assert_eq!(ev.events().len(), 1);
    }

    #[test]
    fn rational_sweeps_cover_trimmed_extents_and_preserve_the_surface_sense() {
        use cw_math::Point2;
        let data = br"ISO-10303-21;HEADER;FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(20.,0.,0.));
#3=DIRECTION('',(0.,0.,1.));
#4=DIRECTION('',(1.,0.,0.));
#5=AXIS1_PLACEMENT('',#1,#3);
#6=VECTOR('',#3,1.);
#7=AXIS2_PLACEMENT_3D('',#1,#3,#4);
#8=CIRCLE('',#7,20.);
#9=SURFACE_OF_LINEAR_EXTRUSION('',#8,#6);
#10=LINE('',#2,#6);
#11=SURFACE_OF_REVOLUTION('',#10,#5);
#12=CARTESIAN_POINT('',(20.,0.,-20.));
#13=CARTESIAN_POINT('',(20.,0.,40.));
#14=VERTEX_POINT('',#12);
#15=VERTEX_POINT('',#13);
#16=EDGE_CURVE('',#14,#15,#10,.T.);
#17=ORIENTED_EDGE('',*,*,#16,.T.);
#18=ORIENTED_EDGE('',*,*,#16,.F.);
#19=EDGE_LOOP('',(#17,#18));
#20=FACE_OUTER_BOUND('',#19,.T.);
#21=ADVANCED_FACE('',(#20),#11,.T.);
#22=OPEN_SHELL('',(#21));
#23=SHELL_BASED_SURFACE_MODEL('',(#22));
#24=ORIENTED_OPEN_SHELL('',*,#22,.F.);
#25=ORIENTED_OPEN_SHELL('',*,#24,.F.);
#26=SHELL_BASED_SURFACE_MODEL('',(#25));
#27=SHELL_BASED_SURFACE_MODEL('',(#24));
#28=ORIENTED_CLOSED_SHELL('',*,#28,.F.);
#29=MANIFOLD_SOLID_BREP('',#28);
ENDSEC;END-ISO-10303-21;";
        let ex = super::super::p21::parse(data).unwrap();
        let rd = Reader {
            ex: &ex,
            scale: 0.1,
            angle: 1.,
        };
        let bounds = [rd.point(12).unwrap(), rd.point(13).unwrap()];
        let (body, _) = rd.body_with_faces(23).unwrap();
        let face = &body.lumps[0][0].faces[0];
        assert!(face.same_sense);
        let (twice, _) = rd.body_with_faces(26).unwrap();
        assert_eq!(body, twice);
        let (back, _) = rd.body_with_faces(27).unwrap();
        assert!(!back.lumps[0][0].faces[0].same_sense);
        assert!(rd.body_with_faces(29).is_err());
        let spun = &face.surface;
        let straight = rd.surface(9, &bounds).unwrap();
        for (surface, rev) in [(spun, true), (&straight, false)] {
            for t in [0., 0.25, 0.5, 0.75, 1.] {
                for u in [0.1, 0.5, 0.95] {
                    let ur = surface.u_range();
                    let vr = surface.v_range();
                    let q = Point2::new(ur.start + ur.length() * u, vr.start + vr.length() * t);
                    let sample = surface.point_at(q).unwrap();
                    assert!((sample.x.hypot(sample.y) - 2.).abs() < 1e-9);
                    assert!(
                        (sample.z - (-2. + 6. * t)).abs() < 1e-8,
                        "sweep {rev} at {q:?}: {sample:?}"
                    );
                    let n = surface.normal_at_parameter(q).unwrap();
                    assert!(n.x * sample.x + n.y * sample.y > 1.999);
                }
            }
        }
    }

    #[test]
    fn trimmed_advanced_extrusions_resolve_their_step_vector_and_source_plane() {
        let data = br"ISO-10303-21;HEADER;FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=DIRECTION('',(0.,0.,1.));
#3=DIRECTION('',(1.,0.,0.));
#4=VECTOR('',#2,1.);
#5=VECTOR('',#3,2.);
#6=LINE('',#1,#5);
#7=SURFACE_OF_LINEAR_EXTRUSION('',#6,#4);
#8=SURFACE_OF_LINEAR_EXTRUSION('',#6,#5);
ENDSEC;END-ISO-10303-21;";
        let ex = super::super::p21::parse(data).unwrap();
        let rd = Reader {
            ex: &ex,
            scale: 0.1,
            angle: 1.,
        };
        let Surface::Plane(plane) = rd.surface(7, &[]).unwrap() else {
            panic!()
        };
        assert!(plane.normal().y < -0.999);
        assert!(rd.surface(8, &[]).is_err());
    }

    #[test]
    fn closed_polyline_trims_wrap_across_the_seam_in_either_direction() {
        let input = br"ISO-10303-21;HEADER;FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(4.,0.,0.));
#3=CARTESIAN_POINT('',(4.,2.,0.));
#4=POLYLINE('',(#1,#2,#3,#1));
#5=TRIMMED_CURVE('',#4,(PARAMETER_VALUE(2.5)),(PARAMETER_VALUE(0.5)),.T.,.PARAMETER.);
#6=TRIMMED_CURVE('',#4,(PARAMETER_VALUE(0.5)),(PARAMETER_VALUE(2.5)),.F.,.PARAMETER.);
#7=TRIMMED_CURVE('',#4,(#1),(#1),.F.,.CARTESIAN.);
#8=TRIMMED_CURVE('',#4,(PARAMETER_VALUE(3.)),(PARAMETER_VALUE(0.)),.T.,.PARAMETER.);
#9=POLYLINE('',(#1,#2,#3));
#10=TRIMMED_CURVE('',#9,(#3),(#1),.T.,.CARTESIAN.);
#11=TRIMMED_CURVE('',#4,(#3),(#2),.T.,.CARTESIAN.);
ENDSEC;END-ISO-10303-21;";
        let ex = super::super::p21::parse(input).unwrap();
        let rd = Reader {
            ex: &ex,
            scale: 1.,
            angle: 1.,
        };
        let points = |id| {
            let Curve3D::Polyline(p) = rd.free_curve(id).unwrap() else {
                panic!()
            };
            p.points().to_vec()
        };
        let (a, b, c) = (
            rd.point(1).unwrap(),
            rd.point(2).unwrap(),
            rd.point(3).unwrap(),
        );
        let (before, after) = (Point3::new(2., 1., 0.), Point3::new(2., 0., 0.));
        assert_eq!(points(5), [before, a, after]);
        assert_eq!(points(6), [after, a, before]);
        assert_eq!(points(7), [a, c, b, a]);
        assert_eq!(points(8), [a, b, c, a]);
        assert!(rd.free_curve(10).is_err());
        assert_eq!(points(11), [c, a, b]);
    }

    #[test]
    fn wire_trims_bound_splines_and_follow_the_sense_of_the_segment() {
        let input = br"ISO-10303-21;HEADER;FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(40.,0.,0.));
#3=CARTESIAN_POINT('',(40.,20.,0.));
#4=POLYLINE('',(#1,#2,#3));
#5=TRIMMED_CURVE('',#4,(PARAMETER_VALUE(1.5)),(PARAMETER_VALUE(0.25)),.F.,.PARAMETER.);
#6=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
#7=TRIMMED_CURVE('',#6,(PARAMETER_VALUE(0.75)),(PARAMETER_VALUE(0.25)),.F.,.PARAMETER.);
#8=DIRECTION('',(0.,0.,1.));
#9=DIRECTION('',(1.,0.,0.));
#10=AXIS2_PLACEMENT_3D('',#1,#8,#9);
#11=CIRCLE('',#10,10.);
#12=TRIMMED_CURVE('',#11,(PARAMETER_VALUE(90.)),(PARAMETER_VALUE(0.)),.F.,.PARAMETER.);
#13=VECTOR('',#9,30.);
#14=LINE('',#1,#13);
#15=TRIMMED_CURVE('',#14,(#1,PARAMETER_VALUE(2.)),(#3,PARAMETER_VALUE(1.)),.F.,.PARAMETER.);
ENDSEC;END-ISO-10303-21;";
        let ex = super::super::p21::parse(input).unwrap();
        let rd = Reader {
            ex: &ex,
            scale: 0.1,
            angle: std::f64::consts::PI / 180.,
        };
        let Curve3D::Polyline(poly) = rd.free_curve(5).unwrap() else {
            panic!()
        };
        assert_eq!(
            poly.points(),
            &[
                Point3::new(4., 1., 0.),
                Point3::new(4., 0., 0.),
                Point3::new(1., 0., 0.)
            ]
        );
        let ends = |id| {
            let c = rd.free_curve(id).unwrap();
            let r = c.parameter_range();
            [r.start, r.mid(), r.end].map(|u| c.evaluate(u, 0).unwrap().point)
        };
        let base = rd.curve(6).unwrap();
        for (pt, u) in ends(7).iter().zip([0.75, 0.5, 0.25]) {
            assert!(pt.distance_to(base.evaluate(u, 0).unwrap().point) < 1e-9);
        }
        let [start, mid, end] = ends(12);
        assert!(start.y > 0.9999 && end.x > 0.9999 && mid.x > 0.7 && mid.y > 0.7);
        let [a, _, b] = ends(15);
        assert_eq!((a.x, b.x), (6., 3.));
    }

    #[test]
    fn scaled_units_apply_prefixes_and_reject_recursive_or_fractional_definitions() {
        let bytes = br"ISO-10303-21;HEADER;FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.HECTO.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT(.MILLI.,.RADIAN.));
#3=(CONVERSION_BASED_UNIT('chain',#4)LENGTH_UNIT()NAMED_UNIT(*));
#4=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#1);
#5=(CONVERSION_BASED_UNIT('cycle',#6)LENGTH_UNIT()NAMED_UNIT(*));
#6=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.),#5);
#7=DERIVED_UNIT((#8));#8=DERIVED_UNIT_ELEMENT(#7,1.);
#9=DERIVED_UNIT((#10));#10=DERIVED_UNIT_ELEMENT(#1,1.2);
#11=(CONVERSION_BASED_UNIT('angle',#12)NAMED_UNIT(*)PLANE_ANGLE_UNIT());
#12=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(15.),#2);
#13=DERIVED_UNIT((#14,#15));#14=DERIVED_UNIT_ELEMENT(#3,2.);#15=DERIVED_UNIT_ELEMENT(#1,1.);
ENDSEC;END-ISO-10303-21;";
        let ex = super::super::p21::parse(bytes).unwrap();
        assert_eq!(length_factor(&ex, 1), Some(10000.));
        assert_eq!(length_factor(&ex, 3), Some(100.));
        assert_eq!(length_power_factor(&ex, 13, 3), Some(1e8));
        assert_eq!(angle_factor(&ex, 11), Some(0.015));
        for id in [5, 7, 9] {
            assert_eq!(length_factor(&ex, id), None);
        }
        assert_eq!(angle_factor(&ex, 5), None);
    }

    #[test]
    fn implicit_splines_keep_their_weights_and_distinct_knot_families() {
        use cw_math::Point2;
        let data=br"ISO-10303-21;HEADER;FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=CARTESIAN_POINT('',(0.,0.,0.));
#2=CARTESIAN_POINT('',(1.,2.,0.));
#3=CARTESIAN_POINT('',(2.,0.,0.));
#4=CARTESIAN_POINT('',(3.,0.,0.));
#5=BEZIER_CURVE('',2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.);
#6=QUASI_UNIFORM_CURVE('',2,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.);
#7=UNIFORM_CURVE('',2,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.);
#8=(BEZIER_CURVE()BOUNDED_CURVE()B_SPLINE_CURVE(2,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE((1.,0.5,1.))REPRESENTATION_ITEM(''));
#9=BEZIER_SURFACE('',1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.);
#10=BEZIER_CURVE('',1,(#1,#2,#3),.UNSPECIFIED.,.F.,.F.);
ENDSEC;END-ISO-10303-21;";
        let ex = super::super::p21::parse(data).unwrap();
        let rd = Reader {
            ex: &ex,
            scale: 1.,
            angle: 1.,
        };
        let at = |i, u| rd.free_curve(i).unwrap().evaluate(u, 0).unwrap().point;
        assert_eq!(at(5, 0.5), Point3::new(1., 1., 0.));
        assert!((at(8, 0.5).y - 2. / 3.).abs() < 1e-10);
        assert_eq!(at(6, 0.), rd.point(1).unwrap());
        assert!(at(6, 2.).distance_to(rd.point(4).unwrap()) < 1e-12);
        assert_eq!(at(7, 2.), Point3::new(0.5, 1., 0.));
        assert!(at(7, 4.).distance_to(Point3::new(2.5, 0., 0.)) < 1e-12);
        let patch = rd.surface(9, &[]).unwrap();
        assert_eq!(
            patch.point_at(Point2::new(0.5, 0.5)).unwrap(),
            Point3::new(1.5, 0.5, 0.)
        );
        assert!(rd.curve(10).is_err());
    }

    #[test]
    fn spline_dimensions_bound_knot_expansion_and_curve_aliases_terminate() {
        let pair = Param::List(vec![Param::Real(0.), Param::Real(1.)]);
        let mult = |x, y| Param::List(vec![Param::Int(x), Param::Int(y)]);
        assert_eq!(
            Reader::knots(&mult(2, 2), &pair, 3, 2).unwrap(),
            vec![0., 0., 0., 1., 1., 1.]
        );
        for invalid in [mult(0, 6), mult(-1, 7), mult(3, i64::MAX), mult(2, 3)] {
            assert!(Reader::knots(&invalid, &pair, 3, 2).is_err());
        }
        assert!(Reader::knots(&mult(3, 3), &pair, 3, usize::MAX).is_err());
        let input=br"ISO-10303-21;HEADER;FILE_SCHEMA(('AP242'));ENDSEC;DATA;
        #1=SURFACE_CURVE('',#2,(),.CURVE_3D.);#2=SEAM_CURVE('',#1,(),.CURVE_3D.);ENDSEC;END-ISO-10303-21;";
        let ex = super::super::p21::parse(input).unwrap();
        assert!(
            Reader {
                ex: &ex,
                scale: 1.,
                angle: 1.
            }
            .curve(1)
            .is_err()
        );
    }

    #[test]
    fn mixed_tessellated_sets_keep_their_triangles_once() {
        let bytes=br"ISO-10303-21;
HEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=COORDINATES_LIST('',3,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)));
#2=TRIANGULATED_SURFACE_SET('',#1,3,$,(),((1,2,3)));
#3=TESSELLATED_CURVE_SET('edge',#1,((1,2)));
#4=TESSELLATED_GEOMETRIC_SET('patch',(#3,#2,#5));
#5=TESSELLATED_WIRE('',(#6),$);
#6=TESSELLATED_EDGE('',#1,$,(1,2));
ENDSEC;END-ISO-10303-21;";
        let mut events = EventManager::default();
        let u = read(bytes, "Mixed", &mut events).unwrap();
        let mut count = 0;
        for occurrence in u.occurrences() {
            let node = u.node(occurrence.node);
            if let AtfData::PolygonMesh(mesh) = &node.data {
                assert_eq!(node.name, "patch");
                assert!(mesh.normals.is_empty());
                assert_eq!(mesh.triangles, [[0, 1, 2]]);
                count += 1;
            }
        }
        assert_eq!(count, 1);
        assert!(
            events
                .events()
                .iter()
                .any(|e| e.severity == Severity::Warning && e.message.contains("TESSELLATED_WIRE"))
        );
        assert!(
            events
                .events()
                .iter()
                .any(|e| e.severity == Severity::Warning
                    && e.message.contains("#3")
                    && e.message.contains("TESSELLATED_CURVE_SET"))
        );
    }

    #[test]
    fn tessellated_faces_keep_sharp_normals_and_shell_order() {
        let bytes=br"ISO-10303-21;
HEADER;FILE_DESCRIPTION((''),'2;1');FILE_NAME('','',(''),(''),'','','');FILE_SCHEMA(('AP242'));ENDSEC;DATA;
#1=COORDINATES_LIST('',4,((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(0.,0.,1.)));
#2=TRIANGULATED_FACE('elbow',#1,6,((0.,0.,1.),(0.,0.,1.),(0.,0.,1.),(0.,1.,0.),(0.,1.,0.),(1.,0.,0.)),$,(1,2,3,1,4,2),((1,2,3),(4,5,6)));
#3=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,1.)),$,(),((1,2,3,4)),((1,3,4)));
#4=TESSELLATED_SHELL('pair',(#2,#6,#3),$);
#5=TESSELLATED_SOLID('part',(#4,#7),$);
#6=TESSELLATED_EDGE('',#1,$,(1,2));
#7=TESSELLATED_VERTEX('',#1,$,1);
ENDSEC;END-ISO-10303-21;";
        let mut events = EventManager::default();
        let u = read(bytes, "Bent", &mut events).unwrap();
        for item in ["#6", "#7"] {
            assert!(
                events
                    .events()
                    .iter()
                    .any(|e| e.severity == Severity::Warning && e.message.contains(item))
            );
        }
        let parts = u
            .occurrences()
            .iter()
            .filter_map(|o| match &u.node(o.node).data {
                AtfData::PolygonMesh(m) => Some(m),
                _ => None,
            })
            .collect::<Vec<_>>();
        assert_eq!(parts.len(), 1);
        let m = parts[0];
        assert_eq!(
            m.triangles,
            [[0, 1, 2], [3, 4, 5], [6, 7, 8], [8, 7, 9], [6, 8, 9]]
        );
        assert_eq!(m.positions[0], m.positions[3]);
        assert_eq!(m.normals.len(), m.positions.len());
        assert_eq!(m.normals[0], Vector3::new(0., 0., 1.));
        assert_eq!(m.normals[3], Vector3::new(0., 1., 0.));
        assert_ne!(m.normals[5], m.computed_normals()[5]);
        // Missing or broken shading data must not lose the adjoining face
        // or change the shared point/normal index map.
        for table in [
            "$",
            "()",
            "((0.,0.,0.))",
            "((0.,0.,1.),(0.,1.,0.))",
            "((0.,1.))",
        ] {
            let broken =
                String::from_utf8_lossy(bytes).replace("4,((0.,0.,1.)),$", &format!("4,{table},$"));
            let mut log = EventManager::default();
            let imported = read(broken.as_bytes(), "Bent", &mut log).unwrap();
            let mesh = imported
                .occurrences()
                .iter()
                .find_map(|o| match &imported.node(o.node).data {
                    AtfData::PolygonMesh(mesh) => Some(mesh),
                    _ => None,
                })
                .unwrap();
            assert_eq!(mesh.positions, m.positions);
            assert_eq!(mesh.triangles, m.triangles);
            assert_eq!(mesh.normals.len(), mesh.positions.len());
            assert_eq!(&mesh.normals[..6], &m.normals[..6]);
            assert_eq!(&mesh.normals[6..], &mesh.computed_normals()[6..]);
            let reversed = broken.replace("(#2,#6,#3)", "(#3,#6,#2)");
            let ex = super::super::p21::parse(reversed.as_bytes()).unwrap();
            let reordered = Reader {
                ex: &ex,
                scale: 1.,
                angle: 1.,
            }
            .mesh(5, &mut events)
            .unwrap();
            assert_eq!(reordered.normals.len(), reordered.positions.len());
            assert_eq!(&reordered.normals[4..], &m.normals[..6]);
            assert_eq!(
                log.events().iter().any(|e| e.severity == Severity::Warning
                    && e.message.contains("#3")
                    && e.message.contains("normal")),
                !matches!(table, "$" | "()")
            );
        }
        let exchange = super::super::p21::parse(bytes).unwrap();
        let rd = Reader {
            ex: &exchange,
            scale: 1.,
            angle: 1.,
        };
        assert_eq!(rd.mesh(2, &mut events).unwrap().triangles.len(), 2);
        // A cycle in a container must never overflow the reader's stack.
        let cycle = String::from_utf8_lossy(bytes).replace("(#4,#7),$", "(#5,#4,#7),$");
        let ex = super::super::p21::parse(cycle.as_bytes()).unwrap();
        assert_eq!(
            Reader {
                ex: &ex,
                scale: 1.,
                angle: 1.
            }
            .mesh(5, &mut events)
            .unwrap()
            .triangles,
            m.triangles
        );
        let bad_index =
            String::from_utf8_lossy(bytes).replace("(4,5,6)", "(4,5,-9223372036854775808)");
        let ex = super::super::p21::parse(bad_index.as_bytes()).unwrap();
        assert!(
            Reader {
                ex: &ex,
                scale: 1.,
                angle: 1.
            }
            .mesh(5, &mut events)
            .is_err()
        );
    }

    #[test]
    fn layers_overriding_styles_and_unknown_schema() {
        let text = br"ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('c','',(''),(''),'','','');
FILE_SCHEMA(('SOMETHING_ELSE'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#5=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#6=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#5))REPRESENTATION_CONTEXT('',''));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(0.,10.,0.));
#13=COORDINATES_LIST('',3,((0.,0.,0.),(10.,0.,0.),(0.,10.,0.)));
#14=TRIANGULATED_SURFACE_SET('',#13,3,(),(),((1,2,3)));
#15=POLYLINE('',(#10,#11,#12));
#16=GEOMETRIC_CURVE_SET('wires',(#15));
#17=SHAPE_REPRESENTATION('',(#14,#16),#6);
#20=COLOUR_RGB('base',1.,0.,0.);
#21=FILL_AREA_STYLE_COLOUR('',#20);
#22=FILL_AREA_STYLE('',(#21));
#23=SURFACE_STYLE_FILL_AREA(#22);
#24=SURFACE_SIDE_STYLE('',(#23));
#25=SURFACE_STYLE_USAGE(.BOTH.,#24);
#26=PRESENTATION_STYLE_ASSIGNMENT((#25));
#27=STYLED_ITEM('',(#26),#14);
#30=COLOUR_RGB('top',0.,1.,0.);
#31=FILL_AREA_STYLE_COLOUR('',#30);
#32=FILL_AREA_STYLE('',(#31));
#33=SURFACE_STYLE_FILL_AREA(#32);
#34=SURFACE_SIDE_STYLE('',(#33));
#35=SURFACE_STYLE_USAGE(.BOTH.,#34);
#36=PRESENTATION_STYLE_ASSIGNMENT((#35));
#37=OVER_RIDING_STYLED_ITEM('',(#36),#14,#27);
#40=PRESENTATION_LAYER_ASSIGNMENT('Layer A','',(#27,#16));
ENDSEC;
END-ISO-10303-21;
";
        let mut ev = EventManager::default();
        let u = read(text, "c", &mut ev).unwrap();
        assert!(
            ev.events()
                .iter()
                .any(|e| e.message.contains("file error 14"))
        );
        let kids: Vec<NodeId> = u.node(u.root()).data.children().to_vec();
        let mesh = kids
            .iter()
            .find(|&&k| matches!(u.node(k).data, AtfData::PolygonMesh(_)))
            .copied()
            .unwrap();
        // The empty name passes through; the over-riding colour wins.
        assert_eq!(u.node(mesh).name, "");
        let st = u.node(mesh).style.unwrap();
        assert_eq!(u.node(st).name, "top");
        let layer = kids
            .iter()
            .find_map(|&k| match &u.node(k).data {
                AtfData::Layer { members } => Some((u.node(k).name.clone(), members.clone())),
                _ => None,
            })
            .unwrap();
        assert_eq!(layer.0, "Layer A");
        assert_eq!(layer.1.len(), 2);
        assert!(layer.1.contains(&mesh));
    }

    /// A part with a surface model under an assembly, with validation properties and
    /// user-defined attributes on the part, its shape, the shape aspect and the usage.
    const VALIDATION_FIXTURE: &[u8] = br"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('x'),'2;1');
FILE_NAME('f','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
#2=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
#3=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2))REPRESENTATION_CONTEXT('',''));
#4=DERIVED_UNIT((#5));
#5=DERIVED_UNIT_ELEMENT(#1,3.);
#6=(AREA_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.SQUARE_METRE.));
#7=(MASS_UNIT()NAMED_UNIT(*)SI_UNIT(.KILO.,.GRAM.));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(10.,0.,0.));
#12=CARTESIAN_POINT('',(0.,10.,0.));
#13=VERTEX_POINT('',#10);
#14=VERTEX_POINT('',#11);
#15=VERTEX_POINT('',#12);
#20=DIRECTION('',(1.,0.,0.));
#21=VECTOR('',#20,1.);
#22=LINE('',#10,#21);
#23=EDGE_CURVE('',#13,#14,#22,.T.);
#24=DIRECTION('',(0.,1.,0.));
#25=VECTOR('',#24,1.);
#26=LINE('',#10,#25);
#27=EDGE_CURVE('',#15,#13,#26,.F.);
#28=DIRECTION('',(-1.,1.,0.));
#29=VECTOR('',#28,1.);
#30=LINE('',#11,#29);
#31=EDGE_CURVE('',#14,#15,#30,.T.);
#32=ORIENTED_EDGE('',*,*,#23,.T.);
#33=ORIENTED_EDGE('',*,*,#31,.T.);
#34=ORIENTED_EDGE('',*,*,#27,.T.);
#35=EDGE_LOOP('',(#32,#33,#34));
#36=FACE_OUTER_BOUND('',#35,.T.);
#37=DIRECTION('',(0.,0.,1.));
#38=AXIS2_PLACEMENT_3D('',#10,#37,#20);
#39=PLANE('',#38);
#40=ADVANCED_FACE('',(#36),#39,.T.);
#41=OPEN_SHELL('',(#40));
#42=SHELL_BASED_SURFACE_MODEL('tri',(#41));
#100=PRODUCT('A','asm','',());
#101=PRODUCT_DEFINITION_FORMATION('','',#100);
#102=PRODUCT_DEFINITION('','',#101,$);
#103=PRODUCT_DEFINITION_SHAPE('','',#102);
#104=AXIS2_PLACEMENT_3D('',#10,#37,#20);
#105=SHAPE_REPRESENTATION('',(#104),#3);
#106=SHAPE_DEFINITION_REPRESENTATION(#103,#105);
#110=PRODUCT('P','part','',());
#111=PRODUCT_DEFINITION_FORMATION('','',#110);
#112=PRODUCT_DEFINITION('','',#111,$);
#113=PRODUCT_DEFINITION_SHAPE('','',#112);
#115=SHAPE_REPRESENTATION('',(#42,#104),#3);
#116=SHAPE_DEFINITION_REPRESENTATION(#113,#115);
#120=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','inst','',#102,#112,$);
#121=PRODUCT_DEFINITION_SHAPE('','',#120);
#122=ITEM_DEFINED_TRANSFORMATION('','',#104,#104);
#123=(REPRESENTATION_RELATIONSHIP('','',#115,#105)REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#122)SHAPE_REPRESENTATION_RELATIONSHIP());
#124=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#123,#121);
#200=PROPERTY_DEFINITION('geometric validation property','volume of P',#113);
#201=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.),#4);
#202=REPRESENTATION('volume',(#201),#3);
#203=PROPERTY_DEFINITION_REPRESENTATION(#200,#202);
#204=PROPERTY_DEFINITION('geometric validation property','area of P',#113);
#205=MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(200.),#6);
#206=REPRESENTATION('surface area',(#205),#3);
#207=PROPERTY_DEFINITION_REPRESENTATION(#204,#206);
#208=PROPERTY_DEFINITION('geometric validation property','centroid of P',#113);
#209=CARTESIAN_POINT('centre point',(10.,20.,30.));
#210=REPRESENTATION('centroid',(#209),#3);
#211=PROPERTY_DEFINITION_REPRESENTATION(#208,#210);
#212=PROPERTY_DEFINITION('geometric validation property','box of P',#113);
#213=CARTESIAN_POINT('bounding box corner point',(10.,0.,0.));
#214=CARTESIAN_POINT('bounding box corner point',(0.,10.,0.));
#215=CARTESIAN_POINT('bounding box corner point',(99.,99.,99.));
#216=REPRESENTATION('bounding box',(#213,#214,#215),#3);
#217=PROPERTY_DEFINITION_REPRESENTATION(#212,#216);
#218=MEASURE_REPRESENTATION_ITEM('wetted area measure',AREA_MEASURE(5.),#6);
#219=REPRESENTATION('volume',(#218),#3);
#220=PROPERTY_DEFINITION_REPRESENTATION(#204,#219);
#230=SHAPE_ASPECT('face','',#113,.T.);
#231=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#230,#115,#42);
#232=PROPERTY_DEFINITION('geometric validation property','model',#230);
#233=MEASURE_REPRESENTATION_ITEM('independent surface area measure',AREA_MEASURE(50.),#6);
#234=REPRESENTATION('independent surface area',(#233),#3);
#235=PROPERTY_DEFINITION_REPRESENTATION(#232,#234);
#240=PROPERTY_DEFINITION('assembly validation property','children',#103);
#241=VALUE_REPRESENTATION_ITEM('number of children',COUNT_MEASURE(1.));
#242=REPRESENTATION('number of children',(#241),#3);
#243=PROPERTY_DEFINITION_REPRESENTATION(#240,#242);
#300=GENERAL_PROPERTY('1','user defined attribute',$);
#301=PROPERTY_DEFINITION('Supplier','',#112);
#302=GENERAL_PROPERTY_ASSOCIATION('','',#300,#301);
#303=DESCRIPTIVE_REPRESENTATION_ITEM('Supplier','ACME');
#304=REPRESENTATION('',(#303),#3);
#305=PROPERTY_DEFINITION_REPRESENTATION(#301,#304);
#310=PROPERTY_DEFINITION('Shop','',#113);
#311=GENERAL_PROPERTY_ASSOCIATION('','',#300,#310);
#312=PROPERTY_DEFINITION('Qty','',#112);
#313=GENERAL_PROPERTY_ASSOCIATION('','',#300,#312);
#314=INTEGER_REPRESENTATION_ITEM('Qty',3);
#315=REAL_REPRESENTATION_ITEM('Qty',2.5);
#316=REPRESENTATION('',(#314,#315),#3);
#317=PROPERTY_DEFINITION_REPRESENTATION(#312,#316);
#318=PROPERTY_DEFINITION_RELATIONSHIP('','',#310,#312);
#320=PROPERTY_DEFINITION('Mass','',#120);
#321=GENERAL_PROPERTY_ASSOCIATION('','',#300,#320);
#322=MEASURE_REPRESENTATION_ITEM('m',MASS_MEASURE(2.5),#7);
#323=REPRESENTATION('',(#322),#3);
#324=PROPERTY_DEFINITION_REPRESENTATION(#320,#323);
#330=PROPERTY_DEFINITION('NotAnAttribute','',#112);
#331=DESCRIPTIVE_REPRESENTATION_ITEM('x','y');
#332=REPRESENTATION('',(#331),#3);
#333=PROPERTY_DEFINITION_REPRESENTATION(#330,#332);
ENDSEC;
END-ISO-10303-21;
";

    /// Validation targets: a shape aspect stands for the item of a specific usage only
    /// (a plain identified usage does not count), else of the first one-item
    /// representation on the aspect in file order; definition names compare without
    /// case; a property on an assembly usage is left out.
    #[test]
    fn validation_targets_and_names() {
        use crate::atf::extension::ExtensionData;
        use crate::ext::step::{
            VALIDATION_PROPERTIES_TYPE_ID, ValidationPropertiesExtensionData, ValidationProperty,
        };
        let options = ReadOptions {
            validation_properties: true,
            user_defined_attributes: false,
            semantic_pmi: false,
            physical_material: false,
        };
        let base = std::str::from_utf8(VALIDATION_FIXTURE).unwrap();
        let read_text = |t: &str| {
            let mut ev = EventManager::default();
            read_with_options(t.as_bytes(), "f", &options, &mut ev).unwrap()
        };
        let body_props = |u: &Universe| {
            u.nodes()
                .iter()
                .find(|n| matches!(n.data, AtfData::Brep { .. }))
                .unwrap()
                .extension(VALIDATION_PROPERTIES_TYPE_ID)
                .map(|e| {
                    ValidationPropertiesExtensionData::from_bytes(&e.data)
                        .unwrap()
                        .properties
                })
        };
        let iiru = base.replace(
            "#231=GEOMETRIC_ITEM_SPECIFIC_USAGE(",
            "#231=ITEM_IDENTIFIED_REPRESENTATION_USAGE(",
        );
        assert_eq!(body_props(&read_text(&iiru)), None);
        // The representations on the aspect count in file order, the validation
        // property's own one-item representation among them: placed after it, the
        // shape representation would lose to the area measure.
        let route = "#236=PROPERTY_DEFINITION('','',#230);\n#237=SHAPE_REPRESENTATION('',(#42),#3);\n#238=SHAPE_DEFINITION_REPRESENTATION(#236,#237);\n";
        let late = iiru.replace("ENDSEC;\nEND-ISO", &format!("{route}ENDSEC;\nEND-ISO"));
        assert_eq!(body_props(&read_text(&late)), None);
        let via_rep = iiru.replace("#232=", &format!("{route}#232="));
        let props = body_props(&read_text(&via_rep)).unwrap();
        assert!(matches!(props[0], ValidationProperty::Surface { .. }));
        // Mixed case names; a usage target gives the instance nothing.
        let mixed = base
            .replace(
                "'geometric validation property','volume of P'",
                "'Geometric Validation Property','volume of P'",
            )
            .replace(
                "ENDSEC;\nEND-ISO",
                "#250=PROPERTY_DEFINITION('geometric validation property','inst',#120);\n#251=PROPERTY_DEFINITION_REPRESENTATION(#250,#202);\nENDSEC;\nEND-ISO",
            );
        let u = read_text(&mixed);
        let part = u
            .nodes()
            .iter()
            .find(|n| n.name == "part" && matches!(n.data, AtfData::Part { .. }))
            .unwrap();
        let ValidationProperty::Solid { volume, .. } =
            ValidationPropertiesExtensionData::from_bytes(
                &part.extension(VALIDATION_PROPERTIES_TYPE_ID).unwrap().data,
            )
            .unwrap()
            .properties[0]
        else {
            panic!()
        };
        assert!((volume.unwrap() - 1.0).abs() < 1e-9);
        let inst = u
            .nodes()
            .iter()
            .find(|n| matches!(n.data, AtfData::Instance { .. }))
            .unwrap();
        assert!(inst.extension(VALIDATION_PROPERTIES_TYPE_ID).is_none());
    }

    #[test]
    fn validation_properties_and_user_attributes() {
        use crate::atf::extension::ExtensionData;
        use crate::atf::model::{Property, PropertyValue};
        use crate::ext::step::{
            Bounded, VALIDATION_PROPERTIES_TYPE_ID, ValidationPropertiesExtensionData,
            ValidationProperty,
        };
        let text = VALIDATION_FIXTURE;
        let mut ev = EventManager::default();
        // Off by default.
        let plain = read(text, "f", &mut ev).unwrap();
        assert!(plain.nodes().iter().all(|n| n.extensions.is_empty()));
        assert!(plain.properties.is_empty());

        let options = ReadOptions {
            validation_properties: true,
            user_defined_attributes: true,
            semantic_pmi: false,
            physical_material: false,
        };
        let u = read_with_options(text, "f", &options, &mut ev).unwrap();
        let find = |name: &str, part: bool| {
            u.nodes()
                .iter()
                .find(|n| {
                    n.name == name
                        && (matches!(n.data, AtfData::Part { .. }) == part
                            || matches!(n.data, AtfData::Instance { .. }) && !part)
                })
                .unwrap()
        };
        let props = |n: &AtfNode| {
            ValidationPropertiesExtensionData::from_bytes(
                &n.extension(VALIDATION_PROPERTIES_TYPE_ID).unwrap().data,
            )
            .unwrap()
            .properties
        };
        let cm = AtfUnit::Centimeter.code();
        // The part: one solid set merged from three definitions (the wetted area under
        // the wrong representation name is ignored) and the box of the first two corners.
        let part = find("part", true);
        let mut found = props(part);
        // Exact values after rounding away the unit-conversion noise.
        for p in &mut found {
            if let ValidationProperty::Solid { area, volume, .. } = p {
                *area = area.map(|a| (a * 1e9).round() / 1e9);
                *volume = volume.map(|v| (v * 1e9).round() / 1e9);
            }
        }
        assert_eq!(
            found,
            [
                ValidationProperty::Solid {
                    length_unit: cm,
                    bounded: Bounded {
                        centroid: Some(Point3::new(1.0, 2.0, 3.0)),
                        independent_geometry: false,
                    },
                    area: Some(2.0),
                    volume: Some(1.0),
                    wetted_area: None,
                },
                ValidationProperty::BoundingBox {
                    length_unit: cm,
                    min: Point3::ORIGIN,
                    max: Point3::new(1.0, 1.0, 0.0),
                },
            ]
        );
        // The surface model's body node, through the shape aspect.
        let body = u
            .nodes()
            .iter()
            .find(|n| matches!(n.data, AtfData::Brep { .. }))
            .unwrap();
        assert_eq!(body.name, "tri");
        let ValidationProperty::Surface { bounded, area, .. } = props(body)[0] else {
            panic!()
        };
        assert!(bounded.independent_geometry);
        assert!((area.unwrap() - 0.5).abs() < 1e-12);
        // The assembly (the root).
        let root = u.node(u.root());
        assert_eq!(
            props(root),
            [ValidationProperty::Assembly {
                length_unit: cm,
                children: 1,
                notional_solids_centroid: None,
            }]
        );

        // User-defined attributes: the group first, then the ungrouped attribute; the
        // assembly usage's attribute on the instance; the unassociated definition left out.
        assert_eq!(part.property_ids, ["f-310", "f-301"]);
        let inst = find("inst", false);
        assert_eq!(inst.property_ids, ["f-320"]);
        assert_eq!(
            u.properties,
            [
                Property {
                    id: "f-312".into(),
                    name: "Qty".into(),
                    value: PropertyValue::Set(vec![
                        PropertyValue::Integer(3),
                        PropertyValue::Real(2.5)
                    ]),
                },
                Property {
                    id: "f-310".into(),
                    name: "Shop".into(),
                    value: PropertyValue::References(vec!["f-312".into()]),
                },
                Property {
                    id: "f-301".into(),
                    name: "Supplier".into(),
                    value: PropertyValue::Text("ACME".into()),
                },
                Property {
                    id: "f-320".into(),
                    name: "Mass".into(),
                    value: PropertyValue::Measure {
                        value: 2.5,
                        unit: "kilogram".into(),
                    },
                },
            ]
        );
    }

    #[test]
    fn semantic_pmi_round_trip() {
        use crate::atf::extension::{ExtensionData, ExtensionDataContent};
        use crate::ext::pmi::{
            GeometricTolerance, Measure, MeasureWithTolerance, PlusMinusTolerance, PmiObject,
            PmiObjectKind, ProjectedToleranceZone, SemanticExtensionData, SubEntityRef,
            ToleranceCharacteristic, ToleranceZoneForm,
        };
        let mut prims = wt::primitives();
        prims.truncate(1);
        let mut u = wt::universe(prims, AtfUnit::Millimeter);
        let body_node = u.node(u.root()).data.children()[0];
        let walk = {
            let AtfData::Brep { body, .. } = &u.node(body_node).data else {
                panic!()
            };
            face_walk(body)
        };
        {
            let n = u.node_mut(body_node);
            n.persistent_id = Some("b1".into());
            for (k, f) in walk.iter().take(3).enumerate() {
                n.sub_entities.push((*f, format!("s{k}")));
            }
        }
        let face = |s: &str| SubEntityRef {
            path: vec!["b1".into()],
            sub_entity_id: s.into(),
        };
        let mm = |v: f64| Measure::length(v, AtfUnit::Millimeter);
        let obj = |id: &str, name: &str, kind| PmiObject {
            id: id.into(),
            name: name.into(),
            description: String::new(),
            attributes: Vec::new(),
            kind,
        };
        let mut d = SemanticExtensionData::default();
        d.add_object(obj(
            "sa1",
            "Holes",
            PmiObjectKind::ShapeAspect {
                items: vec![face("s0"), face("s1")],
                whole_component: false,
            },
        ));
        d.add_object(obj(
            "sa2",
            "Top",
            PmiObjectKind::ShapeAspect {
                items: vec![face("s2")],
                whole_component: false,
            },
        ));
        d.add_object(obj(
            "df1",
            "DF A",
            PmiObjectKind::DatumFeature {
                target_id: "sa2".into(),
            },
        ));
        d.add_object(obj(
            "dA",
            "",
            PmiObjectKind::Datum {
                label: "A".into(),
                feature_id: "df1".into(),
            },
        ));
        d.add_object(obj(
            "sz1",
            "",
            PmiObjectKind::DimensionalSize {
                subtype: Some(1),
                target_id: "sa1".into(),
                value: MeasureWithTolerance {
                    value: mm(10.0),
                    tolerance: Some(PlusMinusTolerance {
                        lower: -0.1,
                        upper: 0.2,
                    }),
                },
            },
        ));
        d.add_object(obj(
            "loc1",
            "",
            PmiObjectKind::DimensionalLocation {
                subtype: Some(4),
                relating_id: "sa1".into(),
                related_id: "sa2".into(),
                value: MeasureWithTolerance {
                    value: mm(25.4),
                    tolerance: None,
                },
                in_hole_pattern: false,
            },
        ));
        d.add_object(obj(
            "gt1",
            "Pos",
            PmiObjectKind::GeometricTolerance(GeometricTolerance {
                characteristic: ToleranceCharacteristic::Position,
                magnitude: Some(mm(0.05)),
                max_upper: None,
                displacement: None,
                length_unit: None,
                area_unit: None,
                zone_form: Some(ToleranceZoneForm::CylindricalOrCircular),
                projected: Some(ProjectedToleranceZone {
                    length: Some(mm(5.0)),
                    origin_id: "sa2".into(),
                }),
                toleranced_id: "sa1".into(),
                datum_references: vec!["dA".into()],
            }),
        ));
        d.add_object(obj(
            "gt2",
            "Flat",
            PmiObjectKind::GeometricTolerance(GeometricTolerance {
                characteristic: ToleranceCharacteristic::Flatness,
                magnitude: Some(mm(0.01)),
                max_upper: Some(mm(0.02)),
                displacement: None,
                length_unit: Some(mm(25.0)),
                area_unit: None,
                zone_form: None,
                projected: None,
                toleranced_id: "sa2".into(),
                datum_references: Vec::new(),
            }),
        ));
        d.add_object(obj(
            "n1",
            "",
            PmiObjectKind::SimpleNote {
                text: "Deburr".into(),
                target_id: "sa1".into(),
                anchor: Point3::ORIGIN,
            },
        ));
        for (id, t) in [("n2", "First"), ("n3", "Second")] {
            d.add_object(obj(
                id,
                "",
                PmiObjectKind::SimpleNote {
                    text: t.into(),
                    target_id: String::new(),
                    anchor: Point3::ORIGIN,
                },
            ));
        }
        d.add_object(obj(
            "g1",
            "",
            PmiObjectKind::GeneralNote {
                items: vec!["n2".into(), "n3".into()],
            },
        ));
        let root = u.root();
        u.node_mut(root).extensions.push(ExtensionDataContent::new(
            SemanticExtensionData::TYPE_ID,
            d.to_bytes(),
        ));
        let options = StepConsumerOptions {
            application_protocol: 3,
            want_semantic_pmi: true,
            ..StepConsumerOptions::default()
        };
        let mut ev = EventManager::default();
        let text = write(
            &u,
            "p.stp",
            &options,
            Some(AtfUnit::Millimeter),
            "t",
            &mut ev,
        )
        .unwrap();
        for needle in [
            "ID_ATTRIBUTE('sz1',",
            "DATUM_SYSTEM('DatumSystem.1','',",
            "ID_ATTRIBUTE('DatumSystem.1',",
            "SHAPE_ASPECT_RELATIONSHIP('ShapeAspectRelationship.1',",
            "DIMENSIONAL_SIZE(",
            "'diameter')",
            "DIMENSIONAL_LOCATION('linear distance outer outer',",
            "TOLERANCE_ZONE_FORM('cylindrical or circular')",
            "PROJECTED_ZONE_DEFINITION(",
            "GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE(",
            "GENERAL_PROPERTY('','semantic text','')",
            "DESCRIPTIVE_REPRESENTATION_ITEM('','Second')",
        ] {
            assert!(text.contains(needle), "{needle}");
        }
        // Without the option (or in AP214) nothing is written.
        let plain = write(
            &u,
            "p.stp",
            &StepConsumerOptions {
                application_protocol: 3,
                ..StepConsumerOptions::default()
            },
            Some(AtfUnit::Millimeter),
            "t",
            &mut ev,
        )
        .unwrap();
        assert!(!plain.contains("DIMENSIONAL_SIZE"));

        let back = read_with_options(
            text.as_bytes(),
            "k",
            &ReadOptions {
                semantic_pmi: true,
                ..ReadOptions::default()
            },
            &mut ev,
        )
        .unwrap();
        let part = back.node(back.root());
        let data = SemanticExtensionData::from_bytes(
            &part.extension(SemanticExtensionData::TYPE_ID).unwrap().data,
        )
        .unwrap();
        let body = back
            .nodes()
            .iter()
            .find(|n| matches!(n.data, AtfData::Brep { .. }))
            .unwrap();
        let pid = body.persistent_id.clone().unwrap();
        // The positions (in the face walk) of an aspect's faces.
        let positions = |id: &str| -> Vec<usize> {
            let Some(PmiObjectKind::ShapeAspect { items, .. }) =
                data.query_object(id).map(|o| &o.kind)
            else {
                panic!("{id}")
            };
            items
                .iter()
                .map(|i| {
                    assert_eq!(i.path, std::slice::from_ref(&pid));
                    body.sub_entities
                        .iter()
                        .position(|(_, s)| *s == i.sub_entity_id)
                        .unwrap()
                })
                .collect()
        };
        let find = |pred: &dyn Fn(&PmiObjectKind) -> bool| {
            data.objects()
                .filter(|o| pred(&o.kind))
                .cloned()
                .collect::<Vec<_>>()
        };
        let sizes = find(&|k| matches!(k, PmiObjectKind::DimensionalSize { .. }));
        let [size] = sizes.as_slice() else { panic!() };
        let PmiObjectKind::DimensionalSize {
            subtype,
            target_id,
            value,
        } = &size.kind
        else {
            panic!()
        };
        assert_eq!(*subtype, Some(1));
        assert_eq!(positions(target_id), [0, 1]);
        assert_eq!(value.value, mm(10.0));
        assert_eq!(
            value.tolerance,
            Some(PlusMinusTolerance {
                lower: -0.1,
                upper: 0.2
            })
        );
        let locs = find(&|k| matches!(k, PmiObjectKind::DimensionalLocation { .. }));
        let PmiObjectKind::DimensionalLocation {
            subtype,
            related_id,
            value,
            ..
        } = &locs[0].kind
        else {
            panic!()
        };
        assert_eq!(*subtype, Some(4));
        assert_eq!(positions(related_id), [2]);
        assert_eq!(value.value, mm(25.4));
        let datums = find(&|k| matches!(k, PmiObjectKind::Datum { .. }));
        let PmiObjectKind::Datum { label, feature_id } = &datums[0].kind else {
            panic!()
        };
        assert_eq!(label, "A");
        let Some(PmiObjectKind::DatumFeature { target_id }) =
            data.query_object(feature_id).map(|o| &o.kind)
        else {
            panic!()
        };
        assert_eq!(positions(target_id), [2]);
        let tols = find(&|k| matches!(k, PmiObjectKind::GeometricTolerance(_)));
        assert_eq!(tols.len(), 2);
        for t in &tols {
            let PmiObjectKind::GeometricTolerance(g) = &t.kind else {
                panic!()
            };
            match g.characteristic {
                ToleranceCharacteristic::Position => {
                    assert_eq!(t.name, "Pos");
                    assert_eq!(g.magnitude, Some(mm(0.05)));
                    assert_eq!(g.datum_references, [datums[0].id.clone()]);
                    assert_eq!(g.zone_form, Some(ToleranceZoneForm::CylindricalOrCircular));
                    let p = g.projected.as_ref().unwrap();
                    assert_eq!(p.length, Some(mm(5.0)));
                    assert_eq!(positions(&p.origin_id), [2]);
                    assert_eq!(positions(&g.toleranced_id), [0, 1]);
                }
                ToleranceCharacteristic::Flatness => {
                    assert_eq!(g.max_upper, Some(mm(0.02)));
                    assert_eq!(g.length_unit, Some(mm(25.0)));
                    assert!(g.datum_references.is_empty());
                }
                c => panic!("{c:?}"),
            }
        }
        let notes = find(&|k| matches!(k, PmiObjectKind::SimpleNote { .. }));
        let texts: Vec<(&str, &str)> = notes
            .iter()
            .map(|n| match &n.kind {
                PmiObjectKind::SimpleNote {
                    text, target_id, ..
                } => (text.as_str(), target_id.as_str()),
                _ => unreachable!(),
            })
            .collect();
        let deburr = texts.iter().find(|t| t.0 == "Deburr").unwrap();
        assert_eq!(positions(deburr.1), [0, 1]);
        let generals = find(&|k| matches!(k, PmiObjectKind::GeneralNote { .. }));
        let PmiObjectKind::GeneralNote { items } = &generals[0].kind else {
            panic!()
        };
        let general_texts: Vec<&str> = items
            .iter()
            .map(|i| texts[notes.iter().position(|n| n.id == *i).unwrap()].0)
            .collect();
        assert_eq!(general_texts, ["First", "Second"]);
    }
}
