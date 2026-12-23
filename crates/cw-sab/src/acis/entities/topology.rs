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
    let mut owned = split_shared_edges(x);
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
    let mut vids: Vec<VertexId> = pos.iter().map(|p| t.add_vertex(*p)).collect();
    let ends = split_vertex_fans(x);
    for (k, &(s0, s1)) in ends.iter().enumerate() {
        for (end, slot) in [(x.edges[k].start, s0), (x.edges[k].end, s1)] {
            if slot >= vids.len() {
                vids.resize(slot + 1, VertexId::new(0));
                vids[slot] = t.add_vertex(pos[end]);
            }
        }
    }
    let scale = x.vertices.iter().fold(1.0f64, |m, p| {
        m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
    });
    let mut eids = Vec::with_capacity(x.edges.len());
    for (k, e) in x.edges.iter().enumerate() {
        let (Some(&a), Some(&b)) = (vids.get(ends[k].0), vids.get(ends[k].1)) else {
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
                for lp in order.iter().map(|&k| &loops[k]) {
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
        !matches!(e, cw_topology::TopologyError::SelfIntersectingLoop { index } if pinched(&t, cw_topology::LoopId::new(*index)))
            &&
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

/// Whether a loop touches itself only by passing through one of its vertices (or
/// coincident ones) more than once (a pinch), each of the pieces it splits into there being a simple polygon in
/// the face's plane. A stored body may bound a face that way (a hole touching the outer
/// boundary at one vertex, written as one loop); the kernel's loop check reads the
/// repeated vertex as the loop touching itself.
fn pinched(t: &Topology, l: cw_topology::LoopId) -> bool {
    let Some(face) = t.loop_(l).and_then(|lp| t.face(lp.face)) else {
        return false;
    };
    let Surface::Plane(plane) = &face.surface else {
        return false;
    };
    // Vertices are compared by position: a vertex where the faces around it do not form
    // one fan has been split into coincident vertices, a pinch among them.
    let mut stack: Vec<(cw_topology::CoEdgeId, Point3)> = Vec::new();
    let mut pieces: Vec<Vec<cw_topology::CoEdgeId>> = Vec::new();
    for &ce in t.loop_coedges(l) {
        let Some(c) = t.coedge(ce) else { return false };
        let Some(e) = t.edge(c.edge) else {
            return false;
        };
        let Some(start) = t.vertex(if c.forward { e.start } else { e.end }) else {
            return false;
        };
        let start = start.point;
        if let Some(p) = stack
            .iter()
            .position(|(_, v)| v.distance_to(start) <= 1e-12)
        {
            pieces.push(stack.drain(p..).map(|(c, _)| c).collect());
        }
        stack.push((ce, start));
    }
    if pieces.is_empty() {
        return false;
    }
    pieces.push(stack.into_iter().map(|(c, _)| c).collect());
    pieces.iter().all(|piece| {
        let mut pts: Vec<cw_topology::planar::Pt> = Vec::new();
        for &ce in piece {
            let Some(c) = t.coedge(ce) else { return false };
            let Ok(mut run) = super::senses::edge_polyline(t, c.edge, super::senses::SENSE_CHORD)
            else {
                return false;
            };
            if !c.forward {
                run.reverse();
            }
            run.pop();
            pts.extend(run.iter().map(|p| cw_topology::planar::project(plane, *p)));
        }
        pts.len() >= 3 && !cw_topology::planar::polygon_self_intersects(&pts)
    })
}

/// The vertex slot of each edge's start and end once every vertex where faces meet
/// without sharing an edge is split, one vertex per group of faces joined across edges
/// there. A stored sheet may have faces touching at a vertex only (regions of a profile
/// meeting at a point); the kernel wants the faces around a vertex to form one fan, so
/// each further group gets a vertex of its own at the same point. Slots past the
/// body's vertex count are the added vertices, numbered in order of first use.
fn split_vertex_fans(x: &XBody) -> Vec<(usize, usize)> {
    // One node per edge end: 2k is the start of edge k, 2k + 1 its end.
    let n = x.edges.len() * 2;
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let union = |parent: &mut Vec<usize>, a: usize, b: usize| {
        let (ra, rb) = (find(parent, a), find(parent, b));
        if ra != rb {
            parent[ra] = rb;
        }
    };
    for (k, e) in x.edges.iter().enumerate() {
        if e.start == e.end {
            union(&mut parent, 2 * k, 2 * k + 1);
        }
    }
    for face in x.lumps.iter().flatten().flat_map(|sh| &sh.faces) {
        for lp in &face.loops {
            for i in 0..lp.len() {
                let (a, b) = (lp[i], lp[(i + 1) % lp.len()]);
                let out = 2 * a.edge + usize::from(a.forward);
                let into = 2 * b.edge + usize::from(!b.forward);
                if out < n && into < n {
                    union(&mut parent, out, into);
                }
            }
        }
    }
    let mut next = x.vertices.len();
    // Per vertex, the group roots seen so far and their slots; the first keeps the vertex.
    let mut groups: HashMap<usize, Vec<(usize, usize)>> = HashMap::new();
    let mut slot = |parent: &mut Vec<usize>, node: usize, vertex: usize| -> usize {
        let root = find(parent, node);
        let seen = groups.entry(vertex).or_default();
        if let Some(&(_, s)) = seen.iter().find(|(r, _)| *r == root) {
            return s;
        }
        let s = if seen.is_empty() {
            vertex
        } else {
            next += 1;
            next - 1
        };
        seen.push((root, s));
        s
    };
    x.edges
        .iter()
        .enumerate()
        .map(|(k, e)| {
            (
                slot(&mut parent, 2 * k, e.start),
                slot(&mut parent, 2 * k + 1, e.end),
            )
        })
        .collect()
}

/// The body with every edge that more than two faces use split into one edge per pair
/// of uses, or `None` when no edge is used more than twice. A stored sheet may join
/// several faces along one edge; the kernel takes at most two uses of an edge, one
/// each way. Uses along the edge are paired with uses against it in the order the
/// faces come; the first pair keeps the edge, every further pair or unpaired use gets
/// a copy of it.
/// Where a co-edge sits: lump, shell, face, loop and position in the loop.
type CoedgeAt = (usize, usize, usize, usize, usize);

fn split_shared_edges(x: &XBody) -> Option<XBody> {
    let mut uses: Vec<Vec<CoedgeAt>> = vec![Vec::new(); x.edges.len()];
    for (li, lump) in x.lumps.iter().enumerate() {
        for (si, sh) in lump.iter().enumerate() {
            for (fi, f) in sh.faces.iter().enumerate() {
                for (pi, lp) in f.loops.iter().enumerate() {
                    for (ci, c) in lp.iter().enumerate() {
                        if let Some(u) = uses.get_mut(c.edge) {
                            u.push((li, si, fi, pi, ci));
                        }
                    }
                }
            }
        }
    }
    if uses.iter().all(|u| u.len() <= 2) {
        return None;
    }
    let mut y = x.clone();
    for (k, u) in uses.iter().enumerate() {
        if u.len() <= 2 {
            continue;
        }
        let along =
            |&(li, si, fi, pi, ci): &CoedgeAt| x.lumps[li][si].faces[fi].loops[pi][ci].forward;
        let fwd: Vec<_> = u.iter().filter(|c| along(c)).copied().collect();
        let rev: Vec<_> = u.iter().filter(|c| !along(c)).copied().collect();
        let mut groups: Vec<Vec<CoedgeAt>> = Vec::new();
        for i in 0..fwd.len().max(rev.len()) {
            let mut g = Vec::new();
            g.extend(fwd.get(i).copied());
            g.extend(rev.get(i).copied());
            groups.push(g);
        }
        for g in groups.iter().skip(1) {
            y.edges.push(x.edges[k].clone());
            let copy = y.edges.len() - 1;
            for &(li, si, fi, pi, ci) in g {
                y.lumps[li][si].faces[fi].loops[pi][ci].edge = copy;
            }
        }
    }
    Some(y)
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
