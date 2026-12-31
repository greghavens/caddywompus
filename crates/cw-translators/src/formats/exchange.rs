//! The neutral B-Rep exchange form shared by the STEP and SAT translators: a body
//! flattened to vertex, edge and face arrays with face senses and loop directions
//! stated explicitly, the walk from a kernel body, and the build back into one.
//!
//! Conventions of the form: a face's material normal is its surface normal when
//! `same_sense` is true and the opposite otherwise; every loop runs with the face on its
//! left seen against the material normal (the outer loop counter-clockwise, holes
//! clockwise). The kernel marks a face whose material normal is opposite its surface's
//! normal as reversed, so `same_sense` false becomes a reversed face on the same surface;
//! a plane is turned over instead.

use std::collections::HashMap;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, PI};

use cw_brep::BRepBody;
use cw_geom::{Curve3D, Plane, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties};
use cw_topology::{EdgeId, FaceId, Topology, VertexId};

use crate::error::{Result, TranslatorError};

/// An edge: its curve and the indices of its end vertices. The edge runs from `start`
/// to `end` along the curve's increasing parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct XEdge {
    /// The curve.
    pub curve: Curve3D,
    /// The start vertex.
    pub start: usize,
    /// The end vertex.
    pub end: usize,
    /// A zero-length pole edge (the curve is a stand-in).
    pub degenerate: bool,
}

/// One use of an edge in a loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct XCoedge {
    /// The edge index.
    pub edge: usize,
    /// True when the loop runs along the edge.
    pub forward: bool,
}

/// A face.
#[derive(Clone, Debug, PartialEq)]
pub struct XFace {
    /// The surface.
    pub surface: Surface,
    /// True when the material normal is the surface normal.
    pub same_sense: bool,
    /// The loops, outer first; each runs with the face on its left.
    pub loops: Vec<Vec<XCoedge>>,
}

/// A shell.
#[derive(Clone, Debug, PartialEq)]
pub struct XShell {
    /// The faces.
    pub faces: Vec<XFace>,
    /// True for a closed shell.
    pub closed: bool,
}

/// A body in exchange form.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct XBody {
    /// The vertex positions.
    pub vertices: Vec<Point3>,
    /// The edges.
    pub edges: Vec<XEdge>,
    /// The lumps, each a list of shells (the first one outer).
    pub lumps: Vec<Vec<XShell>>,
}

impl XBody {
    /// True when every shell is closed.
    #[must_use]
    pub fn is_solid(&self) -> bool {
        !self.lumps.is_empty() && self.lumps.iter().flatten().all(|s| s.closed)
    }

    /// The points of a face for sizing a surface patch: its vertices and samples of
    /// its edges.
    #[must_use]
    pub fn face_points(&self, face: &XFace) -> Vec<Point3> {
        let mut pts = Vec::new();
        for c in face.loops.iter().flatten() {
            let e = &self.edges[c.edge];
            pts.push(self.vertices[e.start]);
            pts.push(self.vertices[e.end]);
            if !e.degenerate {
                pts.extend(sample_edge(e, &self.vertices));
            }
        }
        pts
    }
}

/// The curve parameters of an edge's start and end vertex, the end past the start (a
/// closed edge spans one period); `None` when a vertex is off the curve.
#[must_use]
pub fn edge_span(e: &XEdge, vertices: &[Point3]) -> Option<(f64, f64)> {
    let c = &e.curve;
    let (p0, p1) = (vertices[e.start], vertices[e.end]);
    let (Ok(mut t0), Ok(mut t1)) = (c.parameter_at_point(p0), c.parameter_at_point(p1)) else {
        return None;
    };
    if let Some(period) = c.period() {
        if e.start == e.end {
            t0 = c.parameter_range().start;
            t1 = t0 + period;
        } else if t1 <= t0 {
            t1 += period;
        }
    } else if e.start == e.end {
        let r = c.parameter_range();
        (t0, t1) = (r.start, r.end);
    }
    Some((t0, t1))
}

/// Points along an edge between its vertices.
fn sample_edge(e: &XEdge, vertices: &[Point3]) -> Vec<Point3> {
    let c = &e.curve;
    let Some((t0, t1)) = edge_span(e, vertices) else {
        return Vec::new();
    };
    (1..8)
        .filter_map(|k| {
            let t = t0 + (t1 - t0) * f64::from(k) / 8.0;
            c.evaluate(t, 0).ok().map(|d| d.point)
        })
        .collect()
}

/// The exchange form of a kernel body. Loops are re-oriented to have the face on their
/// left (the kernel's own loop direction is not uniform) and edges to run along their
/// curves; a face the kernel marks reversed has `same_sense` false.
///
/// # Errors
/// A dangling reference or a loop whose side cannot be found.
pub fn from_body(body: &BRepBody) -> Result<XBody> {
    let topo = body.topology();
    let b = topo
        .body(body.body_id())
        .ok_or_else(|| TranslatorError::invalid("dangling body"))?;
    let mut x = XBody::default();
    let mut vmap: HashMap<VertexId, usize> = HashMap::new();
    let mut emap: HashMap<EdgeId, usize> = HashMap::new();
    let dangling = || TranslatorError::invalid("dangling topology reference");
    for &lump in &b.lumps {
        let l = topo.lump(lump).ok_or_else(dangling)?;
        let mut shells = Vec::new();
        for &shell in &l.shells {
            let s = topo.shell(shell).ok_or_else(dangling)?;
            let mut faces = Vec::new();
            for &face in &s.faces {
                let f = topo.face(face).ok_or_else(dangling)?;
                // Left is found against the surface normal; a reversed face lies on the
                // right of that.
                let senses = crate::tess::loop_senses(body, face)?;
                let mut loops = Vec::new();
                for (k, &lp) in f.loops.iter().enumerate() {
                    let mut cs = Vec::new();
                    for &ce in topo.loop_coedges(lp) {
                        let co = topo.coedge(ce).ok_or_else(dangling)?;
                        let ei = match emap.get(&co.edge) {
                            Some(&i) => i,
                            None => {
                                let e = topo.edge(co.edge).ok_or_else(dangling)?;
                                let mut vi = |v: VertexId| -> Result<usize> {
                                    if let Some(&i) = vmap.get(&v) {
                                        return Ok(i);
                                    }
                                    let p = topo.vertex(v).ok_or_else(dangling)?.point;
                                    x.vertices.push(p);
                                    vmap.insert(v, x.vertices.len() - 1);
                                    Ok(x.vertices.len() - 1)
                                };
                                // A reversed edge starts at the high end of its curve.
                                let (low, high) = if e.reversed {
                                    (e.end, e.start)
                                } else {
                                    (e.start, e.end)
                                };
                                let (s0, s1) = (vi(low)?, vi(high)?);
                                x.edges.push(XEdge {
                                    curve: match &e.curve {
                                        Some(c) if e.range.is_some() => trim_curve(
                                            c,
                                            x.vertices[s0],
                                            x.vertices[s1],
                                            low == high,
                                        )?,
                                        Some(c) => c.clone(),
                                        // A pole edge has no curve; the neutral form keeps a stand-in line
                                        // through its vertex.
                                        None => {
                                            let q = x.vertices[s0];
                                            Curve3D::Line(
                                                cw_geom::Line3D::create(
                                                    q,
                                                    q + Vector3::new(1.0, 0.0, 0.0),
                                                )
                                                .map_err(|e| {
                                                    TranslatorError::failed(format!(
                                                        "pole edge: {e}"
                                                    ))
                                                })?,
                                            )
                                        }
                                    },
                                    start: s0,
                                    end: s1,
                                    degenerate: e.is_degenerate(),
                                });
                                emap.insert(co.edge, x.edges.len() - 1);
                                x.edges.len() - 1
                            }
                        };
                        let against = topo.edge(co.edge).is_some_and(|e| e.reversed);
                        cs.push(XCoedge {
                            edge: ei,
                            forward: co.forward != against,
                        });
                    }
                    if senses.get(k).copied().unwrap_or(true) == f.reversed {
                        cs.reverse();
                        for c in &mut cs {
                            c.forward = !c.forward;
                        }
                    }
                    loops.push(cs);
                }
                faces.push(XFace {
                    surface: f.surface.clone(),
                    same_sense: !f.reversed,
                    loops,
                });
            }
            shells.push(XShell {
                faces,
                closed: s.closed,
            });
        }
        x.lumps.push(shells);
    }
    Ok(x)
}

/// The faces of a body in the exchange walk order (lumps, their shells, their faces):
/// the order of the faces [`from_body`] produces and of the faces [`to_body`] creates.
#[must_use]
pub fn face_walk(body: &BRepBody) -> Vec<FaceId> {
    let topo = body.topology();
    let Some(b) = topo.body(body.body_id()) else {
        return Vec::new();
    };
    b.lumps
        .iter()
        .filter_map(|&l| topo.lump(l))
        .flat_map(|l| l.shells.iter())
        .filter_map(|&s| topo.shell(s))
        .flat_map(|s| s.faces.iter().copied())
        .collect()
}

/// Builds a kernel body from the exchange form, straight into a topology (the builder
/// of the definition API has no pole edges and no loop-less faces, which a full sphere
/// or a cone apex needs). Every non-degenerate edge must run along its curve from its
/// start vertex to its end vertex; the result passes the topology validity check.
///
/// # Errors
/// An index out of range, an edge whose curve ends miss its vertices, a surface that
/// cannot be reversed, or a topology the validity check refuses.
pub fn to_body(x: &XBody) -> Result<BRepBody> {
    let mut t = Topology::new();
    let body = t.add_body();
    let topo_err =
        |e: cw_topology::TopologyError| TranslatorError::failed(format!("topology: {e}"));
    let vids: Vec<VertexId> = x.vertices.iter().map(|p| t.add_vertex(*p)).collect();
    let scale = x.vertices.iter().fold(1.0f64, |m, p| {
        m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
    });
    let mut eids = Vec::with_capacity(x.edges.len());
    for (k, e) in x.edges.iter().enumerate() {
        let (Some(&a), Some(&b)) = (vids.get(e.start), vids.get(e.end)) else {
            return Err(TranslatorError::invalid("edge vertex index out of range"));
        };
        if !e.degenerate {
            let r = e.curve.parameter_range();
            let ends = (e.curve.evaluate(r.start, 0), e.curve.evaluate(r.end, 0));
            let ok = match ends {
                (Ok(s0), Ok(s1)) => {
                    s0.point.distance_to(x.vertices[e.start]) <= 1e-6 * scale
                        && s1.point.distance_to(x.vertices[e.end]) <= 1e-6 * scale
                }
                _ => false,
            };
            if !ok {
                return Err(TranslatorError::invalid(format!(
                    "edge {k} does not run between its vertices"
                )));
            }
        }
        // A pole edge has no curve in the topology.
        let id = if e.degenerate && a == b {
            t.add_degenerate_edge(a)
        } else {
            t.add_edge(e.curve.clone(), a, b)
        };
        eids.push(id.map_err(topo_err)?);
    }
    let mut points: Vec<Point3> = x.vertices.clone();
    for lump in &x.lumps {
        let l = t.add_lump(body).map_err(topo_err)?;
        for shell in lump {
            let sh = t.add_shell(l, shell.closed).map_err(topo_err)?;
            for face in &shell.faces {
                let fp = x.face_points(face);
                let turned = !face.same_sense && matches!(face.surface, Surface::Plane(_));
                let surface = if turned {
                    reversed_surface(&face.surface, &fp)?
                } else {
                    face.surface.clone()
                };
                points.extend(fp);
                let f = t.add_face(surface, sh).map_err(topo_err)?;
                t.set_face_reversed(f, !face.same_sense && !turned)
                    .map_err(topo_err)?;
                for lp in &face.loops {
                    let lid = t.add_loop(f).map_err(topo_err)?;
                    for c in lp {
                        let e = *eids.get(c.edge).ok_or_else(|| {
                            TranslatorError::invalid("coedge edge index out of range")
                        })?;
                        t.add_coedge(e, lid, c.forward).map_err(topo_err)?;
                    }
                }
            }
        }
    }
    // A face with no loops is a whole surface; that is valid for a sphere or a torus
    // (the kernel's own sphere is one) and for a NURBS surface, whose domain is bounded.
    let whole = |i: u32| {
        t.face(cw_topology::FaceId::new(i)).is_some_and(|f| {
            matches!(
                &f.surface,
                Surface::Sphere(_) | Surface::Torus(_) | Surface::Nurbs(_)
            )
        })
    };
    // A shell made only of such faces has no edges at all, which the closed-shell check
    // counts as open.
    let whole_shell = |i: u32| {
        t.shell(cw_topology::ShellId::new(i)).is_some_and(|sh| {
            !sh.faces.is_empty()
                && sh
                    .faces
                    .iter()
                    .all(|f| whole(f.index()) && t.face_loops(*f).is_empty())
        })
    };
    // A seam (an edge used both ways in one loop) is taken on a NURBS surface that
    // closes on itself without being periodic in form (a clamped closed spline): the
    // faceter treats such a surface as periodic.
    let closed_seam = |i: u32| {
        if t.edge(EdgeId::new(i)).is_none() {
            return false;
        }
        let uses: Vec<_> = t
            .edge_coedges(EdgeId::new(i))
            .iter()
            .filter_map(|c| t.coedge(*c))
            .collect();
        // The same error kind names a loop whose co-edges do not chain; such a loop
        // with this index is not exempt.
        let chain_ok = t.loop_(cw_topology::LoopId::new(i)).is_none_or(|_| {
            let ces: Vec<_> = t
                .loop_coedges(cw_topology::LoopId::new(i))
                .iter()
                .filter_map(|c| t.coedge(*c))
                .collect();
            (0..ces.len()).all(|k| {
                let (a, b) = (ces[k], ces[(k + 1) % ces.len()]);
                let (Some(ea), Some(eb)) = (t.edge(a.edge), t.edge(b.edge)) else {
                    return false;
                };
                let end = if a.forward { ea.end } else { ea.start };
                let start = if b.forward { eb.start } else { eb.end };
                end == start
            })
        });
        chain_ok
            && uses.len() == 2
            && uses[0].in_loop() == uses[1].in_loop()
            && uses[0].forward != uses[1].forward
            && uses[0].in_loop().and_then(|l| t.loop_(l))
                .and_then(|l| t.face(l.face))
                .is_some_and(|f| matches!(&f.surface, Surface::Nurbs(n) if n.is_closed_u() || n.is_closed_v()))
    };
    let problem = cw_topology::validity::check(&t).into_iter().find(|e| {
        // A periodic spline face bounded by separating loops (no seam) is taken: the
        // kernel's loop rules want a seam there, which a read file need not have.
        !matches!(
            e,
            cw_topology::TopologyError::FaceLoopError {
                problem: cw_topology::FaceLoopProblem::SeparationOnSpline,
                ..
            }
        ) && !matches!(e, cw_topology::TopologyError::FaceWithoutLoops { index } if whole(*index))
            && !matches!(e, cw_topology::TopologyError::ClosedShellWithBoundary { index } if whole_shell(*index))
            && !matches!(e, cw_topology::TopologyError::BrokenCoedgeStructure { index } if closed_seam(*index))
    });
    if let Some(e) = problem {
        return Err(TranslatorError::failed(format!("topology: {e}")));
    }
    Ok(finish_body(t, &points))
}

/// A kernel body from a topology holding one body, with its bounding box: the exact
/// extent of its geometry (curved faces that bulge past their edges included), together
/// with `points` (vertices and edge samples).
#[must_use]
pub fn finish_body(t: Topology, points: &[Point3]) -> BRepBody {
    let mut out = BRepBody::from_built_topology(t);
    let mut bb = out.exact_extent();
    for p in points {
        bb.expand(*p);
    }
    out.set_bounding_box(bb);
    out
}

/// The curve of an edge from `p0` to `p1` running along `curve` (an unbounded or full
/// curve trimmed to its vertices; the kernel wants the curve's parameter range to start
/// at the start vertex and end at the end vertex). `closed` marks an edge that starts and
/// ends at one vertex and runs once around the closed curve.
///
/// # Errors
/// A curve the vertices do not lie on, or a closed edge on an open curve.
pub fn trim_curve(curve: &Curve3D, p0: Point3, p1: Point3, closed: bool) -> Result<Curve3D> {
    let geom = |e: cw_geom::GeomError| TranslatorError::failed(format!("edge curve: {e}"));
    let angle = |center: Point3, normal: Vector3, refv: Vector3, p: Point3| {
        let d = p - center;
        let y = normal.cross(refv);
        d.dot(y).atan2(d.dot(refv)).rem_euclid(2.0 * PI)
    };
    let circle = |center: Point3, normal: Vector3, radius: f64| -> Result<Curve3D> {
        let d = p0 - center;
        let refv = d - normal * d.dot(normal);
        if refv.length() < 1e-12 {
            return Err(TranslatorError::invalid("edge vertex on the circle axis"));
        }
        let refv = refv.normalized();
        let end = if closed {
            2.0 * PI
        } else {
            angle(center, normal, refv, p1)
        };
        let end = if end <= 1e-12 { 2.0 * PI } else { end };
        Ok(Curve3D::Arc(
            cw_geom::Arc3D::create_by_center(center, normal, refv, radius, 0.0, end)
                .map_err(geom)?,
        ))
    };
    match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
            if closed {
                return Err(TranslatorError::invalid("a closed edge on a line"));
            }
            Ok(Curve3D::Line(
                cw_geom::Line3D::create(p0, p1).map_err(geom)?,
            ))
        }
        Curve3D::Circle(c) => {
            if closed
                && c.evaluate(c.parameter_range().start, 0)
                    .is_ok_and(|d| d.point.distance_to(p0) < 1e-9)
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
            let fail =
                |e: cw_nurbs::NurbsError| TranslatorError::failed(format!("edge curve: {e}"));
            let range = n.parameter_range();
            let t0 = curve
                .parameter_at_point(p0)
                .map_err(|e| TranslatorError::failed(format!("{e:?}")))?;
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
                .map_err(|e| TranslatorError::failed(format!("{e:?}")))?;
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
                Err(TranslatorError::invalid(
                    "edge vertices out of order on the curve",
                ))
            }
        }
        _ => Err(TranslatorError::unsupported("not an edge curve kind")),
    }
}

/// Two clamped NURBS curves of one degree joined end to start (C0 at the joint; the
/// second curve's weights are scaled to meet the first's).
fn join(a: &cw_geom::NurbsCurve3, b: &cw_geom::NurbsCurve3) -> Result<cw_geom::NurbsCurve3> {
    let fail = |e: cw_nurbs::NurbsError| TranslatorError::failed(format!("edge curve: {e}"));
    let p = a.degree();
    if b.degree() != p {
        return Err(TranslatorError::invalid("joined curves differ in degree"));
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

/// The surface with the opposite normal, covering at least `points`.
///
/// # Errors
/// A surface with no reversed form.
pub fn reversed_surface(surface: &Surface, points: &[Point3]) -> Result<Surface> {
    match surface {
        Surface::Plane(p) => Ok(Surface::Plane(
            Plane::create_using_directions(p.origin(), p.v_direction(), p.u_direction())
                .map_err(|e| TranslatorError::failed(format!("plane: {e}")))?,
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
    .map_err(|e| TranslatorError::failed(format!("NURBS surface: {e}")))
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
    .map_err(|e| TranslatorError::failed(format!("NURBS form: {e}")))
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
        Surface::Plane(_) => Err(TranslatorError::unsupported(
            "a plane has no closed NURBS form here",
        )),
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
        _ => Err(TranslatorError::unsupported(
            "no NURBS form for this surface kind",
        )),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::settings::TessellationSettings;
    use crate::tess::{mesh_volume, tessellate_body};
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_geom::{Cylinder, Sphere, Torus};
    use cw_math::Vector3;
    use cw_math::eval::SurfaceEvaluator;

    fn volume(b: &BRepBody) -> f64 {
        let s = TessellationSettings {
            surface_tolerance: 1e-3,
            ..TessellationSettings::default()
        };
        mesh_volume(&tessellate_body(b, &s).unwrap())
    }

    #[test]
    fn round_trip_of_the_kernel_primitives() {
        let m = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            3.0,
            4.0,
        )
        .unwrap();
        let bodies = [
            m.create_box(&obb).unwrap(),
            m.create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                1.0,
            )
            .unwrap(),
            m.create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                0.0,
            )
            .unwrap(),
            m.create_sphere(Point3::new(1.0, 2.0, 3.0), 1.5).unwrap(),
        ];
        for b in &bodies {
            let x = from_body(b).unwrap();
            assert!(x.is_solid());
            // Every manifold edge is used once in each direction.
            let mut uses: HashMap<usize, (u32, u32)> = HashMap::new();
            for f in x.lumps.iter().flatten().flat_map(|s| &s.faces) {
                for c in f.loops.iter().flatten() {
                    let e = uses.entry(c.edge).or_default();
                    if c.forward {
                        e.0 += 1;
                    } else {
                        e.1 += 1;
                    }
                }
            }
            for (k, (f, r)) in &uses {
                if !x.edges[*k].degenerate {
                    assert_eq!((*f, *r), (1, 1), "edge {k}");
                }
            }
            let back = to_body(&x).unwrap();
            // The walk order is the exchange face order in both directions.
            let xs: Vec<&Surface> = x
                .lumps
                .iter()
                .flatten()
                .flat_map(|s| &s.faces)
                .map(|f| &f.surface)
                .collect();
            for (body, same_sense_only) in [(b, true), (&back, false)] {
                let walk = face_walk(body);
                assert_eq!(walk.len(), xs.len());
                for (fid, s) in walk.iter().zip(&xs) {
                    let fs = &body.topology().face(*fid).unwrap().surface;
                    if same_sense_only {
                        assert_eq!(fs, *s);
                    } else {
                        assert!(std::mem::discriminant(fs) == std::mem::discriminant(*s));
                    }
                }
            }
            let (v0, v1) = (volume(b), volume(&back));
            // Equal up to faceting (the loops may start at another vertex).
            assert!((v0 - v1).abs() < 1e-3 * v0.abs(), "{v0} {v1}");
            assert!(v1 > 0.0);
        }
    }

    fn check_reversed(s: &Surface, n: &NurbsSurface, probe: Point3) {
        let uv = crate::tess::surface_param(s, probe).unwrap();
        let p = s.evaluate(uv, 0).unwrap().point;
        let nn = Surface::Nurbs(n.clone());
        let uv2 = nn.parameter_at_point(p).unwrap();
        let d = nn.evaluate(uv2, 1).unwrap();
        assert!(d.point.distance_to(p) < 1e-7, "{:?} {:?}", d.point, p);
        let na = s.normal_at_parameter(uv).unwrap();
        let nb = nn.normal_at_parameter(uv2).unwrap();
        assert!(na.dot(nb) < 0.0);
    }

    #[test]
    fn trimming_to_vertices() {
        use cw_geom::{Circle3D, InfiniteLine3D};
        let check = |c: &Curve3D, p0: Point3, p1: Point3| {
            let r = c.parameter_range();
            assert!(c.evaluate(r.start, 0).unwrap().point.distance_to(p0) < 1e-9);
            assert!(c.evaluate(r.end, 0).unwrap().point.distance_to(p1) < 1e-9);
        };
        let line = Curve3D::InfiniteLine(
            InfiniteLine3D::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0))
                .unwrap(),
        );
        let (a, b) = (Point3::new(2.0, 0.0, 0.0), Point3::new(-1.0, 0.0, 0.0));
        check(&trim_curve(&line, a, b, false).unwrap(), a, b);
        let circle = Curve3D::Circle(
            Circle3D::create_by_center(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                2.0,
            )
            .unwrap(),
        );
        let (a, b) = (Point3::new(0.0, 2.0, 0.0), Point3::new(2.0, 0.0, 0.0));
        let arc = trim_curve(&circle, a, b, false).unwrap();
        check(&arc, a, b);
        // Counter-clockwise from +y to +x is three quarters of a turn.
        assert!((arc.parameter_range().end - arc.parameter_range().start - 1.5 * PI).abs() < 1e-9);
        let full = trim_curve(&circle, a, a, true).unwrap();
        check(&full, a, a);
        assert!(full.is_closed());
        // A closed NURBS restarted at another point.
        let Curve3D::Circle(c) = &circle else {
            panic!()
        };
        let n = Curve3D::Nurbs(c.as_nurbs_curve().unwrap());
        let p = Point3::new(-2.0, 0.0, 0.0);
        let t = trim_curve(&n, p, p, true).unwrap();
        check(&t, p, p);
        let mid = t
            .evaluate(
                0.5 * (t.parameter_range().start + t.parameter_range().end),
                0,
            )
            .unwrap()
            .point;
        assert!((mid.distance_to(Point3::new(0.0, 0.0, 0.0)) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn a_hole_keeps_its_wall_facing_the_axis() {
        let m = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::X,
            Vector3::Y,
            4.0,
            4.0,
            2.0,
        )
        .unwrap();
        let mut plate = m.create_box(&obb).unwrap();
        let drill = m
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, -1.0),
                0.5,
                Point3::new(0.0, 0.0, 3.0),
                0.5,
            )
            .unwrap();
        assert!(
            m.boolean_operation(
                Some(&mut plate),
                Some(&drill),
                cw_brep::BooleanType::Difference as i32
            )
            .unwrap()
        );
        let want = 32.0 - PI * 0.5;
        assert!((plate.volume(1e-7).unwrap() - want).abs() < 1e-6);
        let x = from_body(&plate).unwrap();
        let mut uses: HashMap<usize, i32> = HashMap::new();
        for f in &x.lumps[0][0].faces {
            for c in f.loops.iter().flatten() {
                *uses.entry(c.edge).or_default() += if c.forward { 1 } else { -1 };
            }
            // The wall's material normal runs against the cylinder's own.
            if let Surface::Cylinder(c) = &f.surface {
                assert_eq!(f.same_sense, c.is_inward());
            }
        }
        assert!(uses.values().all(|n| *n == 0), "{uses:?}");
        let back = to_body(&x).unwrap();
        assert!(back.validate().is_empty(), "{:?}", back.validate());
        assert!((back.volume(1e-7).unwrap() - want).abs() < 1e-6);
        let kinds = |b: &BRepBody| {
            face_walk(b)
                .iter()
                .filter(|f| {
                    let face = b.topology().face(**f).unwrap();
                    matches!(face.surface, Surface::Cylinder(_))
                })
                .count()
        };
        assert_eq!((kinds(&plate), kinds(&back)), (1, 1));
    }

    #[test]
    fn exact_reversed_forms() {
        let pts = [Point3::new(0.0, 0.0, -1.0), Point3::new(0.0, 0.0, 3.0)];
        let cyl = Surface::Cylinder(
            Cylinder::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0), 2.0).unwrap(),
        );
        let n = surface_as_nurbs(&cyl, &pts, true).unwrap();
        check_reversed(&cyl, &n, Point3::new(1.0, 1.7, 0.5));
        let sph = Surface::Sphere(Sphere::create(Point3::new(1.0, 0.0, 0.0), 2.0).unwrap());
        let n = surface_as_nurbs(&sph, &[], true).unwrap();
        check_reversed(&sph, &n, Point3::new(2.0, 1.0, 1.0));
        let tor = Surface::Torus(
            Torus::create(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                3.0,
                1.0,
            )
            .unwrap(),
        );
        let n = surface_as_nurbs(&tor, &[], true).unwrap();
        check_reversed(&tor, &n, Point3::new(3.5, 0.5, 0.8));
        // The transpose flips a NURBS back.
        let t = transpose(&n).unwrap();
        check_reversed(&Surface::Nurbs(n), &t, Point3::new(3.5, 0.5, 0.8));
        // A plane swaps its directions.
        let pl = Surface::Plane(
            Plane::create(Point3::new(0.0, 0.0, 1.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        );
        let Surface::Plane(r) = reversed_surface(&pl, &[]).unwrap() else {
            panic!()
        };
        assert!((r.normal().z + 1.0).abs() < 1e-12);
    }
}
