//! Kernel topology to the neutral form and back.

use std::collections::HashMap;

use cw_geom::{Curve3D, Line3D, Surface};
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId, Topology, VertexId};

use super::form::{XBody, XCoedge, XEdge, XFace, XShell};
use super::geometry::reversed_surface;
use super::senses::loop_senses;
use super::{failed, invalid};
use crate::acis::Result;

/// The neutral form of body `body` of `topo`. Loops are re-oriented to have the face on
/// their left (the kernel's own loop direction is not uniform) and edges to run along
/// their curves; a face the kernel marks reversed has `same_sense` false.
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
                // Left is found against the surface normal; a reversed face lies on the
                // right of that.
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
                                // A reversed edge starts at the high end of its curve.
                                let (s0, s1) = if e.reversed {
                                    (vi(e.end)?, vi(e.start)?)
                                } else {
                                    (vi(e.start)?, vi(e.end)?)
                                };
                                // A pole edge has no curve; the neutral form keeps a
                                // stand-in line through its vertex.
                                let curve = match &e.curve {
                                    Some(c) => c.clone(),
                                    None => {
                                        let q = x.vertices[s0];
                                        Curve3D::Line(
                                            Line3D::create(q, q + Vector3::new(1.0, 0.0, 0.0))
                                                .map_err(|e| failed(format!("pole edge: {e}")))?,
                                        )
                                    }
                                };
                                x.edges.push(XEdge {
                                    curve,
                                    start: s0,
                                    end: s1,
                                    degenerate: e.is_degenerate(),
                                    params: e.stored_parameters,
                                    discontinuities: e.stored_discontinuities.clone(),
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
                    blend: f.stored_blend.as_deref().cloned(),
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
    /// Points the body reaches: its vertices and samples of its edges (a box around them
    /// bounds every edge and vertex; curved faces can bulge past it).
    pub points: Vec<Point3>,
}

/// Builds a body from the neutral form, straight into a topology (pole edges and
/// loop-less faces included, which a full sphere or a cone apex needs). Like the
/// kernel's restore, it checks nothing about the geometry or the topology it builds:
/// edges are taken as the file states them, and no validity check runs.
///
/// # Errors
/// An index out of range, a surface that cannot be reversed, or a structure the
/// topology arena refuses.
pub fn to_topology(x: &XBody) -> Result<Built> {
    let mut owned: Option<XBody> = None;
    if let Some(moved) = apex_vertices(owned.as_ref().unwrap_or(x)) {
        let mut y = owned.unwrap_or_else(|| x.clone());
        y.vertices = moved;
        owned = Some(y);
    }
    let x = owned.as_ref().unwrap_or(x);
    let mut t = Topology::new();
    let body = t.add_body();
    let topo_err = |e: cw_topology::TopologyError| failed(format!("topology: {e}"));
    let pos = &x.vertices;
    let vids: Vec<VertexId> = pos.iter().map(|p| t.add_vertex(*p)).collect();
    let ends: Vec<(usize, usize)> = x.edges.iter().map(|e| (e.start, e.end)).collect();
    let mut eids = Vec::with_capacity(x.edges.len());
    for (k, e) in x.edges.iter().enumerate() {
        let (Some(&a), Some(&b)) = (vids.get(ends[k].0), vids.get(ends[k].1)) else {
            return Err(invalid("edge vertex index out of range"));
        };
        // A pole edge has no curve in the topology.
        let id = if e.degenerate && a == b {
            t.add_degenerate_edge(a)
        } else {
            t.add_edge(e.curve.clone(), a, b)
        };
        let id = id.map_err(topo_err)?;
        t.parts_mut().edges[id.index() as usize].stored_parameters = e.params;
        t.parts_mut().edges[id.index() as usize].stored_discontinuities = e.discontinuities.clone();
        eids.push(id);
    }
    let mut points: Vec<Point3> = x.vertices.clone();
    for lump in &x.lumps {
        let l = t.add_lump(body).map_err(topo_err)?;
        for shell in lump {
            let sh = t.add_shell(l, shell.closed).map_err(topo_err)?;
            for face in &shell.faces {
                let fp = x.face_points(face);
                // A reversed plane is stored as the plane with the opposite normal, in the
                // parameters the kernel works a reversed face in; any other reversed
                // surface keeps its own form and the face is marked reversed.
                let (surface, reversed) = if face.same_sense {
                    (face.surface.clone(), false)
                } else if matches!(face.surface, Surface::Plane(_)) {
                    (reversed_surface(&face.surface, &fp)?, false)
                } else {
                    (face.surface.clone(), true)
                };
                points.extend(fp);
                let loops = if super::senses::period_u(&face.surface).is_none()
                    && super::senses::period_v(&face.surface).is_none()
                {
                    split_slits(&face.loops)
                } else {
                    face.loops.clone()
                };
                // A loop of pole edges alone marks where the surface closes to a point.
                // A spline surface states no such point to the kernel (a reversed cone
                // is one), so the loop is left out and the face ends where the spline's
                // boundary collapses.
                let loops: Vec<Vec<XCoedge>> = if matches!(surface, Surface::Nurbs(_)) {
                    loops
                        .into_iter()
                        .filter(|lp| {
                            !lp.iter()
                                .all(|c| x.edges.get(c.edge).is_some_and(|e| e.degenerate))
                        })
                        .collect()
                } else {
                    loops
                };
                let order = outer_first(x, &loops, &surface);
                let f = t.add_face(surface, sh).map_err(topo_err)?;
                if reversed {
                    t.parts_mut().faces[f.index() as usize].reversed = true;
                }
                t.parts_mut().faces[f.index() as usize].stored_blend =
                    face.blend.clone().map(Box::new);
                for lp in order.iter().map(|&k| &loops[k]) {
                    let lid = t.add_loop(f).map_err(topo_err)?;
                    for c in lp {
                        let e = *eids
                            .get(c.edge)
                            .ok_or_else(|| invalid("coedge edge index out of range"))?;
                        t.add_coedge(e, lid, c.forward).map_err(topo_err)?;
                    }
                }
                // The faceter walks the loops in the file's order, as the kernel that
                // wrote it does.
                if order.iter().enumerate().any(|(k, &j)| k != j) {
                    let mut stored = vec![0u32; order.len()];
                    for (k, &j) in order.iter().enumerate() {
                        stored[j] = k as u32;
                    }
                    t.parts_mut().faces[f.index() as usize].stored_loop_order = stored;
                }
            }
        }
    }
    Ok(Built {
        topology: t,
        body,
        points,
    })
}

/// The order the loops of a face are added in: the outer loop first, as the kernel
/// takes it. A file lists a face's loops in no particular order. On a plane the outer
/// loop is the one enclosing the largest area counter-clockwise about the material
/// normal (`surface` is the face's surface with that normal); other faces keep the file
/// order.
fn outer_first(x: &XBody, loops: &[Vec<XCoedge>], surface: &Surface) -> Vec<usize> {
    let mut order: Vec<usize> = (0..loops.len()).collect();
    let Surface::Plane(plane) = surface else {
        return order;
    };
    if loops.len() < 2 {
        return order;
    }
    let n = plane.normal();
    let area = |lp: &[XCoedge]| -> f64 {
        let mut pts: Vec<Point3> = Vec::new();
        for c in lp {
            let e = &x.edges[c.edge];
            let mut inner = if e.degenerate {
                Vec::new()
            } else {
                super::form::sample_edge(e, &x.vertices)
            };
            let first = if c.forward {
                x.vertices[e.start]
            } else {
                inner.reverse();
                x.vertices[e.end]
            };
            let mut run = vec![first];
            run.extend(inner);
            pts.extend(run);
        }
        let o = pts.first().copied().unwrap_or(Point3::ORIGIN);
        let mut sum = 0.0;
        for k in 0..pts.len() {
            let (a, b) = (pts[k] - o, pts[(k + 1) % pts.len()] - o);
            sum += a.cross(b).dot(n);
        }
        sum / 2.0
    };
    let areas: Vec<f64> = loops.iter().map(|lp| area(lp)).collect();
    let outer = (0..areas.len())
        .max_by(|&i, &j| areas[i].total_cmp(&areas[j]))
        .unwrap_or(0);
    order.remove(outer);
    order.insert(0, outer);
    order
}

/// The loops of a face on a surface that does not close on itself, with every slit
/// taken out. A slit is an edge one loop runs along both ways: on such a surface it
/// bounds no area, and the kernel only takes an edge used twice by one loop as the
/// seam of a closed surface. Taking out its two uses splits the loop in two: the part
/// between them and the rest (a slit that joins a hole to the outer boundary leaves
/// both as separate loops; a dangling slit leaves the part between empty). Empty parts
/// are dropped.
fn split_slits(loops: &[Vec<XCoedge>]) -> Vec<Vec<XCoedge>> {
    let mut done = Vec::new();
    let mut todo: Vec<Vec<XCoedge>> = loops.to_vec();
    while let Some(lp) = todo.pop() {
        let pair = (0..lp.len()).find_map(|i| {
            (i + 1..lp.len())
                .find(|&j| lp[j].edge == lp[i].edge && lp[j].forward != lp[i].forward)
                .map(|j| (i, j))
        });
        match pair {
            None => {
                if !lp.is_empty() {
                    done.push(lp);
                }
            }
            Some((i, j)) => {
                let between: Vec<XCoedge> = lp[i + 1..j].to_vec();
                let mut rest: Vec<XCoedge> = lp[j + 1..].to_vec();
                rest.extend_from_slice(&lp[..i]);
                todo.push(between);
                todo.push(rest);
            }
        }
    }
    done.reverse();
    done
}

/// The vertex positions with every cone tip on its cone's apex. A stored cone's tip
/// vertex sits on the apex only to the file's tolerance, while the kernel wants the
/// collapsed edge at a tip to lie on it. Only a vertex that no other edge ends at is
/// moved, so no edge loses its ends. `None` when no vertex moves.
fn apex_vertices(x: &XBody) -> Option<Vec<Point3>> {
    let mut pos = x.vertices.clone();
    let mut moved = false;
    let mut regular = vec![false; x.vertices.len()];
    for e in x.edges.iter().filter(|e| !e.degenerate) {
        for v in [e.start, e.end] {
            if let Some(r) = regular.get_mut(v) {
                *r = true;
            }
        }
    }
    for face in x.lumps.iter().flatten().flat_map(|sh| &sh.faces) {
        let apex = match &face.surface {
            Surface::Cone(c) => c.apex(),
            Surface::EllipticalCone(c) => c.apex(),
            _ => continue,
        };
        for c in face.loops.iter().flatten() {
            let Some(e) = x.edges.get(c.edge) else {
                continue;
            };
            if e.degenerate && !regular.get(e.start).copied().unwrap_or(true) {
                let scale = apex.distance_to(Point3::new(0.0, 0.0, 0.0)).max(1.0);
                let d = pos[e.start].distance_to(apex);
                if d > 0.0 && d <= 1e-6 * scale {
                    pos[e.start] = apex;
                    moved = true;
                }
            }
        }
    }
    moved.then_some(pos)
}
