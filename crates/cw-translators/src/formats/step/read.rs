//! The STEP reader: units, the product and assembly structure, B-Rep bodies (manifold
//! solids, solids with voids, faceted solids and shell-based surface models) on the
//! analytic, B-spline and swept surfaces, body colours and material properties.

use std::collections::HashMap;

use cw_geom::{
    Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, InfiniteLine3D, Line3D, NurbsCurve3,
    NurbsSurface, NurbsSurfaceProperties, Plane, Polyline3D, Sphere, Surface, Torus,
};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Matrix4, Point3, Vector3};

use super::p21::{Exchange, Param, Record};
use crate::atf::model::{AtfData, AtfNode, Material, NodeId, RenderStyle, Rgba, Universe, mul};
use crate::atf::processor::{EventManager, Severity};
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::formats::exchange::{XBody, XCoedge, XEdge, XFace, XShell, to_body, trim_curve};
use crate::units::AtfUnit;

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
            .filter_map(Param::as_f64)
            .collect();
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
            .filter_map(Param::as_f64)
            .collect();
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

    fn knots(mults: &Param, knots: &Param) -> Result<Vec<f64>> {
        let m = mults.as_list().ok_or_else(|| bad("knot multiplicities"))?;
        let k = knots.as_list().ok_or_else(|| bad("knots"))?;
        let mut out = Vec::new();
        for (m, k) in m.iter().zip(k) {
            let n = m.as_i64().ok_or_else(|| bad("knot multiplicity"))?;
            out.extend(std::iter::repeat_n(Self::real(k)?, n.max(0) as usize));
        }
        Ok(out)
    }

    /// The B-spline knot vector with the end knots the kernel wants (STEP lists one
    /// knot fewer at each end than the n + p + 1 of the kernel when the file follows the
    /// older convention; both are accepted).
    fn full_knots(mut k: Vec<f64>, n: usize, p: usize) -> Vec<f64> {
        while k.len() < n + p + 1 {
            if let (Some(&a), Some(&b)) = (k.first(), k.last()) {
                k.insert(0, a);
                k.push(b);
            } else {
                break;
            }
        }
        k
    }

    fn curve(&self, id: u64) -> Result<Curve3D> {
        let geom = |e: cw_geom::GeomError| bad(format!("curve #{id}: {e}"));
        let recs = self.rec(id)?;
        if let Some(b) = recs.iter().find(|r| r.name == "B_SPLINE_CURVE_WITH_KNOTS") {
            // Simple instance (all parameters) or the complex rational form.
            let (deg, pts, mults, knots, weights) = if recs.len() == 1 {
                (param(b, 1)?, param(b, 2)?, param(b, 6)?, param(b, 7)?, None)
            } else {
                let bc = self.by_name(id, "B_SPLINE_CURVE")?;
                let w = self
                    .ex
                    .record(id, "RATIONAL_B_SPLINE_CURVE")
                    .and_then(|r| r.params.first());
                (param(bc, 0)?, param(bc, 1)?, param(b, 0)?, param(b, 1)?, w)
            };
            let p = deg.as_i64().ok_or_else(|| bad("curve degree"))? as usize;
            let cps: Vec<Point3> = pts
                .as_list()
                .ok_or_else(|| bad("control points"))?
                .iter()
                .map(|q| self.point(self.reference(q)?))
                .collect::<Result<_>>()?;
            let k = Self::full_knots(Self::knots(mults, knots)?, cps.len(), p);
            let nerr = |e: cw_nurbs::NurbsError| bad(format!("curve #{id}: {e}"));
            let n = match weights.and_then(Param::as_list) {
                Some(w) => {
                    let w: Vec<f64> = w.iter().filter_map(Param::as_f64).collect();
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
            "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" | "BOUNDED_SURFACE_CURVE" => {
                self.curve(self.reference(param(r, 1)?)?)?
            }
            "TRIMMED_CURVE" => self.curve(self.reference(param(r, 1)?)?)?,
            other => {
                return Err(TranslatorError::unsupported(format!(
                    "curve {other} (#{id})"
                )));
            }
        })
    }

    fn surface(&self, id: u64) -> Result<Surface> {
        let geom = |e: cw_geom::GeomError| bad(format!("surface #{id}: {e}"));
        let recs = self.rec(id)?;
        if let Some(b) = recs
            .iter()
            .find(|r| r.name == "B_SPLINE_SURFACE_WITH_KNOTS")
        {
            let (du, dv, grid, mu, mv, ku, kv, weights) = if recs.len() == 1 {
                (
                    param(b, 1)?,
                    param(b, 2)?,
                    param(b, 3)?,
                    param(b, 8)?,
                    param(b, 9)?,
                    param(b, 10)?,
                    param(b, 11)?,
                    None,
                )
            } else {
                let bs = self.by_name(id, "B_SPLINE_SURFACE")?;
                let w = self
                    .ex
                    .record(id, "RATIONAL_B_SPLINE_SURFACE")
                    .and_then(|r| r.params.first());
                (
                    param(bs, 0)?,
                    param(bs, 1)?,
                    param(bs, 2)?,
                    param(b, 0)?,
                    param(b, 1)?,
                    param(b, 2)?,
                    param(b, 3)?,
                    w,
                )
            };
            let du = du.as_i64().ok_or_else(|| bad("degree"))? as usize;
            let dv = dv.as_i64().ok_or_else(|| bad("degree"))? as usize;
            let rows = grid.as_list().ok_or_else(|| bad("control grid"))?;
            let mut pts = Vec::new();
            let mut cv = 0;
            for row in rows {
                let row = row.as_list().ok_or_else(|| bad("control grid row"))?;
                cv = row.len();
                for q in row {
                    pts.push(self.point(self.reference(q)?)?);
                }
            }
            let cu = rows.len();
            let ku = Self::full_knots(Self::knots(mu, ku)?, cu, du);
            let kv = Self::full_knots(Self::knots(mv, kv)?, cv, dv);
            let w: Vec<f64> = weights
                .and_then(Param::as_list)
                .map(|rows| {
                    rows.iter()
                        .filter_map(Param::as_list)
                        .flatten()
                        .filter_map(Param::as_f64)
                        .collect()
                })
                .unwrap_or_default();
            let props = NurbsSurfaceProperties::NONE;
            let n = NurbsSurface::create(du, dv, cu, cv, &pts, &ku, &kv, &w, props, props)
                .map_err(|e| bad(format!("surface #{id}: {e}")))?;
            return Ok(Surface::Nurbs(n));
        }
        let r = match recs {
            [r] => r,
            _ => return Err(bad(format!("unsupported complex surface #{id}"))),
        };
        Ok(match r.name.as_str() {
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
        let same = param(r, 4)?.as_bool().unwrap_or(true);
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
        let surface = match r.params.get(2).and_then(Param::as_ref) {
            Some(s) => self.rd.surface(s)?,
            None => return Err(bad(format!("face #{id} has no surface"))),
        };
        let same_sense = r.params.get(3).and_then(Param::as_bool).unwrap_or(true);
        let mut loops: Vec<(bool, Vec<XCoedge>)> = Vec::new();
        for b in bounds {
            let bid = self.rd.reference(b)?;
            let br = self.rd.simple(bid)?;
            let outer = br.name == "FACE_OUTER_BOUND";
            let lid = self.rd.reference(param(br, 1)?)?;
            let orient = param(br, 2)?.as_bool().unwrap_or(true);
            let lr = self.rd.simple(lid)?;
            let mut cs = match lr.name.as_str() {
                "EDGE_LOOP" => {
                    let mut cs = Vec::new();
                    for oe in param(lr, 1)?.as_list().ok_or_else(|| bad("loop edges"))? {
                        let oer = self.rd.by_name(self.rd.reference(oe)?, "ORIENTED_EDGE")?;
                        let ec = self.rd.reference(param(oer, 3)?)?;
                        let o = param(oer, 4)?.as_bool().unwrap_or(true);
                        let (edge, same) = self.edge(ec)?;
                        cs.push(XCoedge {
                            edge,
                            forward: o == same,
                        });
                    }
                    cs
                }
                "VERTEX_LOOP" => {
                    if matches!(surface, Surface::Sphere(_) | Surface::Torus(_)) {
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
        let surf_id = r.params.get(2).and_then(Param::as_ref).unwrap_or_default();
        let flip = self.rd.normal_disagrees(surf_id, &surface, probe)?;
        Ok(XFace {
            surface,
            same_sense: same_sense != flip,
            loops,
        })
    }

    fn shell(&mut self, id: u64) -> Result<XShell> {
        let recs = self.rd.rec(id)?;
        if let Some(o) = recs.iter().find(|r| r.name == "ORIENTED_CLOSED_SHELL") {
            let mut s = self.shell(self.rd.reference(param(o, 2)?)?)?;
            if param(o, 3)?.as_bool() == Some(false) {
                for f in &mut s.faces {
                    f.same_sense = !f.same_sense;
                    for l in &mut f.loops {
                        l.reverse();
                        for c in l.iter_mut() {
                            c.forward = !c.forward;
                        }
                    }
                }
            }
            return Ok(s);
        }
        let r = self.rd.simple(id)?;
        let closed = r.name == "CLOSED_SHELL";
        let mut faces = Vec::new();
        for f in param(r, 1)?.as_list().ok_or_else(|| bad("shell faces"))? {
            faces.push(self.face(self.rd.reference(f)?)?);
        }
        Ok(XShell { faces, closed })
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
    /// The exchange form of a body item.
    fn body(&self, id: u64) -> Result<XBody> {
        let mut b = BodyBuilder {
            rd: self,
            x: XBody::default(),
            vertices: HashMap::new(),
            edges: HashMap::new(),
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
        Ok(b.x)
    }
}

/// The length unit of a unit instance, as its factor to centimetres.
fn length_factor(ex: &Exchange, id: u64) -> Option<f64> {
    if let Some(si) = ex.record(id, "SI_UNIT") {
        if si.params.get(1).and_then(Param::as_enum) != Some("METRE") {
            return None;
        }
        let prefix = match si.params.first().and_then(Param::as_enum) {
            Some("MILLI") => 0.1,
            Some("CENTI") => 1.0,
            Some("DECI") => 10.0,
            Some("KILO") => 100_000.0,
            Some("MICRO") => 1e-4,
            Some("NANO") => 1e-7,
            _ => 100.0,
        };
        return Some(prefix);
    }
    let c = ex.record(id, "CONVERSION_BASED_UNIT")?;
    let m = c.params.get(1)?.as_ref()?;
    let mr = ex
        .get(m)?
        .iter()
        .find(|r| r.name.ends_with("MEASURE_WITH_UNIT"))?;
    let v = mr.params.first()?.as_f64()?;
    let base = mr.params.get(1)?.as_ref()?;
    Some(v * length_factor(ex, base)?)
}

/// The plane-angle unit factor to radians.
fn angle_factor(ex: &Exchange, id: u64) -> Option<f64> {
    if let Some(si) = ex.record(id, "SI_UNIT") {
        return (si.params.get(1).and_then(Param::as_enum) == Some("RADIAN")).then_some(1.0);
    }
    let c = ex.record(id, "CONVERSION_BASED_UNIT")?;
    let m = c.params.get(1)?.as_ref()?;
    let mr = ex
        .get(m)?
        .iter()
        .find(|r| r.name.ends_with("MEASURE_WITH_UNIT"))?;
    let v = mr.params.first()?.as_f64()?;
    Some(v * angle_factor(ex, mr.params.get(1)?.as_ref()?)?)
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
    /// (child product definition, instance name, child-to-parent placement)
    children: Vec<(u64, String, Matrix4)>,
    material: Option<(String, Option<f64>)>,
}

/// The representations a representation reaches through plain shape-representation
/// relationships (both directions), itself included.
fn related_reps(ex: &Exchange, rep: u64) -> Vec<u64> {
    let mut out = vec![rep];
    let mut i = 0;
    while i < out.len() {
        let cur = out[i];
        for id in ex.all("SHAPE_REPRESENTATION_RELATIONSHIP") {
            if ex.is(id, "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION") {
                continue;
            }
            let Some(r) = ex.record(id, "SHAPE_REPRESENTATION_RELATIONSHIP") else {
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

/// Reads a STEP file into a universe.
///
/// # Errors
/// Text that is not STEP (file error 4) or a file with no body (file error 5).
pub fn read(text: &[u8], name: &str, events: &mut EventManager) -> Result<Universe> {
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
    for pd in ex.all("PRODUCT_DEFINITION") {
        let r = ex
            .record(pd, "PRODUCT_DEFINITION")
            .unwrap_or_else(|| unreachable!());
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
    // The representation each product's placements live in.
    let mut used_as_child = Vec::new();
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
            && let Some(idt) = ex.record(t, "ITEM_DEFINED_TRANSFORMATION")
            && let (Some(a), Some(b)) = (
                idt.params.get(2).and_then(Param::as_ref),
                idt.params.get(3).and_then(Param::as_ref),
            )
        {
            let fa = rd.placement(a)?.matrix();
            let fb = rd.placement(b)?.matrix();
            if let Ok(inv) = fa.inverse() {
                m = mul(&fb, &inv);
            }
        }
        if let Some(p) = products.get_mut(&parent) {
            p.children.push((child, iname, m));
            used_as_child.push(child);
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
                ("density", "MEASURE_REPRESENTATION_ITEM") => {
                    p.material.get_or_insert((String::new(), None)).1 =
                        it.params.get(1).and_then(Param::as_f64);
                }
                _ => {}
            }
        }
    }
    // Colours by item.
    let mut colours: HashMap<u64, (String, Rgba)> = HashMap::new();
    for si in ex.all("STYLED_ITEM") {
        let Some(r) = ex
            .get(si)
            .and_then(|v| v.iter().find(|r| r.name.ends_with("STYLED_ITEM")))
        else {
            continue;
        };
        if let (Some(item), Some(c)) = (
            r.params.get(2).and_then(Param::as_ref),
            style_colour(&ex, r),
        ) {
            colours.entry(item).or_insert(c);
        }
    }

    let file_name = name.to_string();
    let roots: Vec<u64> = pd_order
        .iter()
        .copied()
        .filter(|pd| !used_as_child.contains(pd))
        .collect();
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
        built: &'s mut HashMap<u64, NodeId>,
        styles: &'s mut HashMap<(String, [u8; 4]), NodeId>,
        bodies: &'s mut usize,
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
        for &rep in &p.reps {
            for r in related_reps(st.ex, rep) {
                for it in rep_items(st.ex, r) {
                    if st
                        .ex
                        .get(it)
                        .is_some_and(|v| v.iter().any(|x| BODY_ITEMS.contains(&x.name.as_str())))
                        && !items.contains(&it)
                    {
                        items.push(it);
                    }
                }
            }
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
        if let Some((mname, density)) = &p.material {
            let m = u.add(AtfNode::new(
                mname.clone(),
                AtfData::Material(Material { density: *density }),
            ));
            u.node_mut(body_parent).material = Some(m);
        }
        for it in items {
            let bname = st
                .ex
                .get(it)
                .and_then(|v| v.first())
                .and_then(|r| r.params.first())
                .and_then(Param::as_str)
                .unwrap_or_default()
                .to_string();
            let x = match st.rd.body(it) {
                Ok(x) => x,
                Err(e) => {
                    events.object(Severity::Error, None, format!("body #{it}: {e}"));
                    continue;
                }
            };
            let solid = x.is_solid();
            let body = match to_body(&x) {
                Ok(b) => b,
                Err(e) => {
                    events.object(Severity::Error, None, format!("body #{it}: {e}"));
                    continue;
                }
            };
            *st.bodies += 1;
            let mut n = AtfNode::new(
                if bname.is_empty() {
                    format!("Body{}", *st.bodies)
                } else {
                    bname
                },
                AtfData::Brep {
                    body: Box::new(body),
                    solid,
                },
            );
            if let Some((cname, c)) = st.colours.get(&it) {
                let key = (cname.clone(), [c.r, c.g, c.b, c.a]);
                let s = match st.styles.get(&key) {
                    Some(&s) => s,
                    None => {
                        let s = u.add(AtfNode::new(
                            cname.clone(),
                            AtfData::RenderStyle(RenderStyle {
                                color: *c,
                                texture: None,
                            }),
                        ));
                        st.styles.insert(key, s);
                        s
                    }
                };
                n.style = Some(s);
            }
            u.add_child(body_parent, n);
        }
        for (child, iname, m) in &p.children {
            if !st.products.contains_key(child) {
                continue;
            }
            let target = build(u, st, *child, events, depth + 1)?;
            u.add_child(
                node,
                AtfNode::new(
                    iname.clone(),
                    AtfData::Instance {
                        target,
                        transform: *m,
                    },
                ),
            );
        }
        Ok(node)
    }
    let mut st = State {
        rd: &rd,
        ex: &ex,
        products: &products,
        colours: &colours,
        built: &mut built,
        styles: &mut styles,
        bodies: &mut bodies,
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
    if bodies == 0 {
        // Files without product structure: every body item in the file.
        for it in ex
            .order
            .iter()
            .copied()
            .filter(|&i| {
                ex.get(i)
                    .is_some_and(|v| v.iter().any(|r| BODY_ITEMS.contains(&r.name.as_str())))
            })
            .collect::<Vec<_>>()
        {
            if products.is_empty() {
                let x = rd.body(it)?;
                let solid = x.is_solid();
                let body = to_body(&x)?;
                bodies += 1;
                let root = u.root();
                u.add_child(
                    root,
                    AtfNode::new(
                        format!("Body{bodies}"),
                        AtfData::Brep {
                            body: Box::new(body),
                            solid,
                        },
                    ),
                );
            }
        }
    }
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
        let mat = u.add(AtfNode::new(
            "Steel",
            AtfData::Material(Material {
                density: Some(7850.0),
            }),
        ));
        u.node_mut(part).material = Some(mat);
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
}
