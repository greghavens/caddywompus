//! Kernel topology to the neutral form and back.

use std::collections::HashMap;

use cw_geom::Surface;
use cw_math::Point3;
use cw_math::eval::CurveEvaluator;
use cw_topology::{BodyId, EdgeId, FaceId, Topology, VertexId};

use super::form::{XBody, XCoedge, XEdge, XFace, XShell};
use super::geometry::{closed_surface_extent, reversed_surface};
use super::senses::loop_senses;
use super::{failed, invalid};
use crate::acis::Result;

/// The neutral form of body `body` of `topo`. Loops are re-oriented to have the face on
/// their left (the kernel's own loop direction is not uniform), every face has
/// `same_sense`.
///
/// # Errors
/// A dangling reference or a loop whose side cannot be found.
pub fn from_topology(topo: &Topology, body: BodyId) -> Result<XBody> {
    let b = topo.body(body).ok_or_else(|| invalid("dangling body"))?;
    let mut x = XBody::default();
    let mut vmap: HashMap<VertexId, usize> = HashMap::new();
    let mut emap: HashMap<EdgeId, usize> = HashMap::new();
    let dangling = || invalid("dangling topology reference");
    for &lump in &b.lumps {
        let l = topo.lump(lump).ok_or_else(dangling)?;
        let mut shells = Vec::new();
        for &shell in &l.shells {
            let s = topo.shell(shell).ok_or_else(dangling)?;
            let mut faces = Vec::new();
            for &face in &s.faces {
                let f = topo.face(face).ok_or_else(dangling)?;
                let senses = loop_senses(topo, face)?;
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
                                let (s0, s1) = (vi(e.start)?, vi(e.end)?);
                                x.edges.push(XEdge {
                                    curve: e.curve.clone(),
                                    start: s0,
                                    end: s1,
                                    degenerate: e.is_degenerate(),
                                });
                                emap.insert(co.edge, x.edges.len() - 1);
                                x.edges.len() - 1
                            }
                        };
                        cs.push(XCoedge {
                            edge: ei,
                            forward: co.forward,
                        });
                    }
                    if !senses.get(k).copied().unwrap_or(true) {
                        cs.reverse();
                        for c in &mut cs {
                            c.forward = !c.forward;
                        }
                    }
                    loops.push(cs);
                }
                faces.push(XFace {
                    surface: f.surface.clone(),
                    same_sense: true,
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

/// The faces of a body in the walk order (lumps, their shells, their faces): the order
/// of the faces [`from_topology`] produces and of the faces [`to_topology`] creates.
#[must_use]
pub fn face_walk(topo: &Topology, body: BodyId) -> Vec<FaceId> {
    let Some(b) = topo.body(body) else {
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

/// A body built from the neutral form.
#[derive(Clone, Debug)]
pub struct Built {
    /// The topology holding the body.
    pub topology: Topology,
    /// The body.
    pub body: BodyId,
    /// Points the body reaches: its vertices, samples of its edges and the extent of
    /// its edgeless closed faces (a box around them bounds every edge and vertex, and
    /// the whole spheres and tori).
    pub points: Vec<Point3>,
}

/// Builds a body from the neutral form, straight into a topology (pole edges and
/// loop-less faces included, which a full sphere or a cone apex needs). Every
/// non-degenerate edge must run along its curve from its start vertex to its end
/// vertex; the result passes the topology validity check.
///
/// # Errors
/// An index out of range, an edge whose curve ends miss its vertices, a surface that
/// cannot be reversed, or a topology the validity check refuses.
pub fn to_topology(x: &XBody) -> Result<Built> {
    let mut t = Topology::new();
    let body = t.add_body();
    let topo_err = |e: cw_topology::TopologyError| failed(format!("topology: {e}"));
    let vids: Vec<VertexId> = x.vertices.iter().map(|p| t.add_vertex(*p)).collect();
    let scale = x.vertices.iter().fold(1.0f64, |m, p| {
        m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
    });
    let mut eids = Vec::with_capacity(x.edges.len());
    for (k, e) in x.edges.iter().enumerate() {
        let (Some(&a), Some(&b)) = (vids.get(e.start), vids.get(e.end)) else {
            return Err(invalid("edge vertex index out of range"));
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
                return Err(invalid(format!(
                    "edge {k} does not run between its vertices"
                )));
            }
        }
        eids.push(t.add_edge(e.curve.clone(), a, b).map_err(topo_err)?);
    }
    let mut points: Vec<Point3> = x.vertices.clone();
    for lump in &x.lumps {
        let l = t.add_lump(body).map_err(topo_err)?;
        for shell in lump {
            let sh = t.add_shell(l, shell.closed).map_err(topo_err)?;
            for face in &shell.faces {
                let fp = x.face_points(face);
                let surface = if face.same_sense {
                    face.surface.clone()
                } else {
                    reversed_surface(&face.surface, &fp)?
                };
                points.extend(fp);
                points.extend(closed_surface_extent(&face.surface));
                let f = t.add_face(surface, sh).map_err(topo_err)?;
                for lp in &face.loops {
                    let lid = t.add_loop(f).map_err(topo_err)?;
                    for c in lp {
                        let e = *eids
                            .get(c.edge)
                            .ok_or_else(|| invalid("coedge edge index out of range"))?;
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
            && uses[0].in_loop == uses[1].in_loop
            && uses[0].forward != uses[1].forward
            && t.loop_(uses[0].in_loop)
                .and_then(|l| t.face(l.face))
                .is_some_and(|f| matches!(&f.surface, Surface::Nurbs(n) if n.is_closed_u() || n.is_closed_v()))
    };
    let problem = cw_topology::validity::check(&t).into_iter().find(|e| {
        !matches!(e, cw_topology::TopologyError::FaceWithoutLoops { index } if whole(*index))
            && !matches!(e, cw_topology::TopologyError::ClosedShellWithBoundary { index } if whole_shell(*index))
            && !matches!(e, cw_topology::TopologyError::BrokenCoedgeStructure { index } if closed_seam(*index))
    });
    if let Some(e) = problem {
        return Err(failed(format!("topology: {e}")));
    }
    Ok(Built {
        topology: t,
        body,
        points,
    })
}
