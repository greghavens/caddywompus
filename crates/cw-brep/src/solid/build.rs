//! The result of the engine: the kept regions joined into faces, the pieces into edges, and
//! the faces into shells and lumps.

use std::collections::{BTreeMap, HashMap};

use cw_geom::{Arc3D, Circle3D, Curve3D, EllipticalArc3D, Line3D, Plane, Surface};
use cw_math::{BoundingBox3, Interval, Point3};
use cw_topology::{EdgeId, FaceId, LumpId, Topology, VertexId};

use super::cells::{Half, Star, find, walks};
use super::imprint::{Imprint, Piece};
use super::model::{Face, Look, RAYS, Solid, Use};
use super::sheet::{Edge, TOL};
use super::{Kept, on_one_surface};
use crate::body::BRepBody;
use crate::error::BRepError;
use crate::prism::{Op, Outcome};

fn fail(what: &str) -> BRepError {
    BRepError::internal(format!("solid engine: {what}"))
}

/// A face of the result.
struct ResultFace {
    surface: Surface,
    flip: bool,
    loops: Vec<Vec<Half>>,
    poles: Vec<usize>,
    /// Points inside the face.
    inside: Vec<Point3>,
}

pub(super) fn build(
    bodies: [&BRepBody; 2],
    solids: &[Solid; 2],
    imprint: Imprint,
    kept: Vec<Kept>,
    op: Op,
) -> Result<Outcome, BRepError> {
    let Imprint {
        vertices,
        mut pieces,
        of_edge,
        ..
    } = imprint;
    let turned = |k: &Kept| op == Op::Subtract && k.side == 1;
    // The halves each kept region bounds, seen from outside the result.
    let halves: Vec<Vec<Half>> = kept
        .iter()
        .map(|k| {
            k.cell
                .halves
                .iter()
                .map(|&(id, fwd)| (id, fwd != turned(k)))
                .collect()
        })
        .collect();
    let mut users: BTreeMap<usize, Vec<(usize, bool)>> = BTreeMap::new();
    for (k, list) in halves.iter().enumerate() {
        for &(id, fwd) in list {
            users.entry(id).or_default().push((k, fwd));
        }
    }
    // The pieces of each face's own boundary.
    let own_edge = |k: &Kept, id: usize| {
        solids[k.side].faces[k.face]
            .uses
            .iter()
            .any(|u| of_edge[k.side][u.edge].iter().any(|p| p.0 == id))
    };
    let mut group: Vec<usize> = (0..kept.len()).collect();
    let mut gone = vec![false; pieces.len()];
    for (&id, uses) in &users {
        let &[(a, fa), (b, fb)] = uses.as_slice() else {
            continue;
        };
        if fa == fb {
            continue;
        }
        let (x, y) = (&kept[a], &kept[b]);
        let same_face = x.side == y.side && x.face == y.face;
        let joins = if same_face {
            // A face's own edge used on both sides is its seam.
            !own_edge(x, id)
        } else {
            // An edge between two faces of one operand stays.
            x.side != y.side && on_one_surface(solids, x, y, op)
        };
        if joins {
            let (a, b) = (find(&mut group, a), find(&mut group, b));
            group[a] = b;
            gone[id] = true;
        }
    }
    let mut members: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for k in 0..kept.len() {
        let g = find(&mut group, k);
        members.entry(g).or_default().push(k);
    }
    let mut lists: Vec<Vec<usize>> = members.into_values().collect();
    lists.sort_by_key(|l| l[0]);

    let mut faces: Vec<ResultFace> = Vec::new();
    for list in &lists {
        let first = &kept[list[0]];
        let face = &solids[first.side].faces[first.face];
        let flip = face.sheet.flip ^ turned(first);
        let left: Vec<Half> = list
            .iter()
            .flat_map(|&k| halves[k].iter().copied())
            .filter(|h| !gone[h.0])
            .collect();
        let mut sheet = face.sheet.clone();
        sheet.flip = flip;
        let star = Star {
            sheet: &sheet,
            vertices: &vertices,
        };
        let edges: Vec<&Edge> = pieces.iter().map(|p| &p.edge).collect();
        let ends: Vec<[usize; 2]> = pieces.iter().map(|p| p.ends).collect();
        let loops = walks(&star, &edges, &ends, &left)?;
        let mut poles: Vec<usize> = list
            .iter()
            .flat_map(|&k| kept[k].cell.poles.iter().copied())
            .collect();
        // A new apex: where the pieces that met at it have all gone.
        if let Some(tip) = sheet.apex()
            && let Some(v) = vertices.iter().position(|v| v.distance_to(tip) <= TOL)
            && list
                .iter()
                .any(|&k| halves[k].iter().any(|h| pieces[h.0].ends.contains(&v)))
        {
            poles.push(v);
        }
        poles.sort_unstable();
        poles.dedup();
        poles.retain(|&v| !left.iter().any(|h| pieces[h.0].ends.contains(&v)));
        faces.push(ResultFace {
            surface: face.sheet.surface.clone(),
            flip,
            loops,
            poles,
            inside: list
                .iter()
                .flat_map(|&k| kept[k].cell.points.iter().copied().take(4))
                .collect(),
        });
    }
    join_edges(&mut pieces, &vertices, &mut faces);

    let closed = solids[0].closed && solids[1].closed;
    let mut balance: BTreeMap<usize, i64> = BTreeMap::new();
    for &(id, fwd) in faces.iter().flat_map(|f| f.loops.iter().flatten()) {
        *balance.entry(id).or_default() += if fwd { 1 } else { -1 };
    }
    if closed && balance.values().any(|&b| b != 0) {
        return Err(fail("the faces of the result do not close"));
    }
    assemble(bodies, &pieces, &vertices, &faces, &balance)
}

/// Joins the edges at every vertex where just two meet on one curve.
fn join_edges(pieces: &mut Vec<Piece>, vertices: &[Point3], faces: &mut [ResultFace]) {
    let mut settled: Vec<usize> = Vec::new();
    loop {
        let mut at: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for &(id, _) in faces.iter().flat_map(|f| f.loops.iter().flatten()) {
            for v in pieces[id].ends {
                let list = at.entry(v).or_default();
                if !list.contains(&id) {
                    list.push(id);
                }
            }
        }
        let next = at.into_iter().find_map(|(v, list)| {
            let &[a, b] = list.as_slice() else {
                return None;
            };
            if settled.contains(&v) || faces.iter().any(|f| f.poles.contains(&v)) {
                return None;
            }
            Some((v, a, b))
        });
        let Some((v, a, b)) = next else { return };
        settled.push(v);
        if pieces[a].ends[0] == pieces[a].ends[1] || pieces[b].ends[0] == pieces[b].ends[1] {
            continue;
        }
        let Some((joined, along)) = join(&pieces[a], &pieces[b], v, vertices) else {
            continue;
        };
        let new = pieces.len();
        pieces.push(joined);
        for l in faces.iter_mut().flat_map(|f| f.loops.iter_mut()) {
            // Both are always run one after the other: one use stands for the two.
            l.retain(|h| h.0 != b);
            for h in l.iter_mut().filter(|h| h.0 == a) {
                *h = (new, h.1 == along);
            }
        }
    }
}

/// The edge two pieces meeting at `v` make, when they run on along one curve, and whether
/// the first runs its way.
fn join(a: &Piece, b: &Piece, v: usize, vertices: &[Point3]) -> Option<(Piece, bool)> {
    // The far ends.
    let (va, vb) = (
        a.ends[usize::from(a.ends[0] == v)],
        b.ends[usize::from(b.ends[0] == v)],
    );
    let make = |curve: Curve3D, range: Interval, ends: [usize; 2], along: bool| {
        Edge::new(curve, range).map(|edge| {
            (
                Piece {
                    edge,
                    ends,
                    whole: None,
                    source: a.source,
                },
                along,
            )
        })
    };
    // Whether `v` is at the end of a's range: then the joined edge goes on from it.
    let after = a.ends[1] == v;
    match (&a.edge.curve, &b.edge.curve) {
        (Curve3D::Line(_), Curve3D::Line(_)) => {
            let (p, q) = (vertices[va], vertices[vb]);
            let d = (q - p).try_normalized()?;
            let w = vertices[v] - p;
            // Straight on, and not back on itself.
            let off = (w - d * w.dot(d)).length();
            if off > TOL || w.dot(d) <= 0.0 || (q - vertices[v]).dot(d) <= 0.0 {
                return None;
            }
            let turn = a.edge.tangent(a.edge.range.start);
            let other = b.edge.tangent(b.edge.range.start);
            if turn.cross(other).length() > 1e-6 {
                return None;
            }
            let line = Curve3D::Line(Line3D::create_proper(p, q).ok()?);
            make(line, Interval::new(0.0, 1.0), [va, vb], after)
        }
        (Curve3D::Circle(_) | Curve3D::Ellipse(_), Curve3D::Circle(_) | Curve3D::Ellipse(_)) => {
            let turn = std::f64::consts::TAU;
            let on = |f: f64| {
                let q = b.edge.at(b.edge.part(f));
                Edge::new(a.edge.curve.clone(), Interval::new(0.0, turn))
                    .is_some_and(|c| c.nearest(q).1 <= TOL)
            };
            if ![0.0, 0.23, 0.5, 0.81, 1.0].into_iter().all(on) {
                return None;
            }
            // The other's length as a turn of this one's parameter.
            let whole = Edge::new(a.edge.curve.clone(), Interval::new(0.0, turn))?;
            let range = a.edge.range;
            let far = whole.nearest(vertices[vb]).0;
            let more = if after {
                (far - range.end).rem_euclid(turn)
            } else {
                (range.start - far).rem_euclid(turn)
            };
            // Closing on itself, the two make the whole turn.
            let more = if va == vb {
                turn - range.length()
            } else {
                more
            };
            // It must run on, not back over the first.
            let step = 0.5 * more;
            let mid = a.edge.at(if after {
                range.end + step
            } else {
                range.start - step
            });
            if b.edge.nearest(mid).1 > TOL {
                return None;
            }
            let (range, ends) = if after {
                (Interval::new(range.start, range.end + more), [va, vb])
            } else {
                (Interval::new(range.start - more, range.end), [vb, va])
            };
            make(a.edge.curve.clone(), range, ends, true)
        }
        _ if a.source == b.source && a.edge.curve == b.edge.curve => {
            let (r, s) = (a.edge.range, b.edge.range);
            if a.ends[1] == v && b.ends[0] == v && (r.end - s.start).abs() <= 1e-9 {
                make(
                    a.edge.curve.clone(),
                    Interval::new(r.start, s.end),
                    [va, vb],
                    true,
                )
            } else if a.ends[0] == v && b.ends[1] == v && (r.start - s.end).abs() <= 1e-9 {
                make(
                    a.edge.curve.clone(),
                    Interval::new(s.start, r.end),
                    [vb, va],
                    true,
                )
            } else {
                None
            }
        }
        _ => None,
    }
}

/// The curve of a piece as an edge of the result carries it, with its range when it is a
/// part of the curve.
fn edge_curve(
    e: &Edge,
    from: Point3,
    to: Point3,
) -> Result<(Curve3D, Option<Interval>), BRepError> {
    let r = e.range;
    let turn = std::f64::consts::TAU;
    let whole = (r.length() - turn).abs() <= 1e-9;
    Ok(match &e.curve {
        Curve3D::Line(_) => (Curve3D::Line(Line3D::create_proper(from, to)?), None),
        Curve3D::Circle(c) if whole => (
            Curve3D::Circle(Circle3D::create_with_reference(
                c.center(),
                c.normal(),
                from - c.center(),
                c.radius(),
            )?),
            None,
        ),
        Curve3D::Circle(c) => (
            Curve3D::Arc(Arc3D::create_proper(
                c.center(),
                c.normal(),
                c.reference_vector(),
                c.radius(),
                r.start,
                r.end,
            )?),
            None,
        ),
        Curve3D::Ellipse(_) if whole && r.start.abs() <= 1e-9 => (e.curve.clone(), None),
        Curve3D::Ellipse(c) => (
            Curve3D::EllipticalArc(EllipticalArc3D::from_frame(
                c.center(),
                c.normal(),
                c.major_axis(),
                c.minor_axis(),
                c.major_radius(),
                c.minor_radius(),
                r.start,
                r.end,
            )),
            None,
        ),
        Curve3D::Nurbs(c) => {
            let all = c.parameter_range();
            if r == all {
                (e.curve.clone(), None)
            } else {
                match c.extract(r.start, r.end) {
                    Ok(part) => (Curve3D::Nurbs(part), None),
                    Err(_) => (e.curve.clone(), Some(r)),
                }
            }
        }
        _ => (e.curve.clone(), Some(r)),
    })
}

/// A shell: its faces, whether every edge closes, and whether it bounds a void.
struct Shell {
    faces: Vec<usize>,
    closed: bool,
    void: bool,
    lump: usize,
}

fn assemble(
    bodies: [&BRepBody; 2],
    pieces: &[Piece],
    vertices: &[Point3],
    faces: &[ResultFace],
    balance: &BTreeMap<usize, i64>,
) -> Result<Outcome, BRepError> {
    let lost = |_| fail("the result could not be assembled");
    let mut topo = Topology::new();
    let body = topo.add_body();
    if faces.is_empty() {
        topo.add_lump(body).map_err(lost)?;
        return Ok(Outcome {
            topology: topo,
            reversed: Vec::new(),
        });
    }
    // Shells: faces that share an edge.
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    let mut first: HashMap<usize, usize> = HashMap::new();
    for (fi, f) in faces.iter().enumerate() {
        for &(id, _) in f.loops.iter().flatten() {
            let other = *first.entry(id).or_insert(fi);
            let (a, b) = (find(&mut parent, fi), find(&mut parent, other));
            parent[a] = b;
        }
    }
    let mut shells: Vec<Shell> = Vec::new();
    let mut shell_of: HashMap<usize, usize> = HashMap::new();
    for (fi, f) in faces.iter().enumerate() {
        let root = find(&mut parent, fi);
        let s = *shell_of.entry(root).or_insert_with(|| {
            shells.push(Shell {
                faces: Vec::new(),
                closed: true,
                void: false,
                lump: shells.len(),
            });
            shells.len() - 1
        });
        shells[s].faces.push(fi);
        shells[s].closed &= f.loops.iter().flatten().all(|h| balance[&h.0] == 0);
    }
    place_shells(pieces, vertices, faces, &mut shells)?;

    let mut vids: HashMap<usize, VertexId> = HashMap::new();
    let mut vertex = |topo: &mut Topology, v: usize| {
        *vids
            .entry(v)
            .or_insert_with(|| topo.add_vertex(vertices[v]))
    };
    // Each edge and whether it runs its piece's way.
    let mut eids: HashMap<usize, (EdgeId, bool)> = HashMap::new();
    let mut lumps: HashMap<usize, LumpId> = HashMap::new();
    let mut reversed: Vec<FaceId> = Vec::new();
    let mut order: Vec<usize> = (0..shells.len()).collect();
    order.sort_by_key(|&s| shells[s].void);
    for s in order {
        let part = &shells[s];
        let lump = match lumps.get(&part.lump) {
            Some(&l) => l,
            None => {
                let l = topo.add_lump(body).map_err(lost)?;
                lumps.insert(part.lump, l);
                l
            }
        };
        let shell = topo.add_shell(lump, part.closed).map_err(lost)?;
        for &fi in &part.faces {
            let f = &faces[fi];
            // A plane is turned over; any other surface keeps its sense.
            let (surface, back) = match &f.surface {
                Surface::Plane(p) if f.flip => (
                    Surface::Plane(Plane::create(p.origin(), -p.unit_normal())?),
                    false,
                ),
                s => (s.clone(), f.flip),
            };
            let face = topo.add_face(surface, shell).map_err(lost)?;
            if back {
                reversed.push(face);
            }
            for l in &f.loops {
                let lp = topo.add_loop(face).map_err(lost)?;
                for &(id, fwd) in l {
                    let (edge, along) = match eids.get(&id) {
                        Some(&e) => e,
                        None => {
                            let piece = &pieces[id];
                            let (a, b) = (
                                vertex(&mut topo, piece.ends[0]),
                                vertex(&mut topo, piece.ends[1]),
                            );
                            let e = add_edge(bodies, &mut topo, piece, vertices, a, b)?;
                            eids.insert(id, e);
                            e
                        }
                    };
                    topo.add_coedge(edge, lp, fwd == along).map_err(lost)?;
                }
            }
            for &v in &f.poles {
                let v = vertex(&mut topo, v);
                let edge = topo.add_degenerate_edge(v).map_err(lost)?;
                let lp = topo.add_loop(face).map_err(lost)?;
                topo.add_coedge(edge, lp, false).map_err(lost)?;
            }
        }
        if part.void {
            topo.parts_mut().shells[shell.index() as usize].void = true;
        }
    }
    Ok(Outcome {
        topology: topo,
        reversed,
    })
}

/// Adds the edge of a piece from its first vertex to its second: an edge no cut touched as
/// its body has it, any other over its own stretch.
fn add_edge(
    bodies: [&BRepBody; 2],
    topo: &mut Topology,
    piece: &Piece,
    vertices: &[Point3],
    a: VertexId,
    b: VertexId,
) -> Result<(EdgeId, bool), BRepError> {
    let lost = |_| fail("an edge of the result could not be added");
    if let Some((side, slot)) = piece.whole {
        let mut edge = bodies[side]
            .topology()
            .edge(slot)
            .ok_or_else(|| fail("an edge is missing"))?
            .clone();
        edge.convexity = cw_topology::convexity::EdgeConvexity::Unknown;
        let along = !edge.reversed;
        let (a, b) = if along { (a, b) } else { (b, a) };
        return Ok((topo.add_edge_like(&edge, a, b).map_err(lost)?, along));
    }
    let (from, to) = (vertices[piece.ends[0]], vertices[piece.ends[1]]);
    let edge = match edge_curve(&piece.edge, from, to)? {
        (curve, None) => topo.add_edge(curve, a, b),
        (curve, Some(range)) => topo.add_edge_on_range(curve, a, b, range, false),
    }
    .map_err(lost)?;
    Ok((edge, true))
}

/// Finds the voids among the closed shells and the lump each belongs to.
fn place_shells(
    pieces: &[Piece],
    vertices: &[Point3],
    faces: &[ResultFace],
    shells: &mut [Shell],
) -> Result<(), BRepError> {
    if shells.len() < 2 {
        return Ok(());
    }
    let edges: Vec<Edge> = pieces.iter().map(|p| p.edge.clone()).collect();
    let mut solid = Solid {
        faces: Vec::with_capacity(faces.len()),
        slots: Vec::new(),
        closed: true,
        edges: Vec::new(),
    };
    for f in faces {
        let uses: Vec<Use> = f
            .loops
            .iter()
            .flatten()
            .map(|&(edge, along)| Use { edge, along })
            .collect();
        let mut face = Face::new(
            f.surface.clone(),
            f.flip,
            uses,
            &edges,
            f.poles.iter().map(|&v| vertices[v]).collect(),
            BoundingBox3::EMPTY,
        );
        face.bounds = face.extent()?;
        solid.faces.push(face);
    }
    let boxes: Vec<BoundingBox3> = shells
        .iter()
        .map(|s| {
            let mut b = BoundingBox3::EMPTY;
            for &f in &s.faces {
                b.combine(&solid.faces[f].bounds);
            }
            b
        })
        .collect();
    // Seen from outside its box, a shell around material is entered first and one around a
    // void left first.
    for (s, shell) in shells.iter_mut().enumerate().filter(|(_, s)| s.closed) {
        let b = &boxes[s];
        let reach = 3.0 * b.size().length() + 1.0;
        let mut found = None;
        'aim: for &f in &shell.faces {
            for &q in &faces[f].inside {
                for from in RAYS {
                    let d = -from.normalized();
                    let p = q - d * (1.1 * b.size().length() + 0.1);
                    found = match solid.look(p, d, reach, &shell.faces)? {
                        Look::Leaves => Some(true),
                        Look::Enters => Some(false),
                        Look::Unclear | Look::Misses => None,
                    };
                    if found.is_some() {
                        break 'aim;
                    }
                }
            }
        }
        shell.void = found.ok_or_else(|| fail("a shell could not be told from a void"))?;
    }
    let outer: Vec<usize> = (0..shells.len()).filter(|&s| !shells[s].void).collect();
    for s in 0..shells.len() {
        if !shells[s].void {
            continue;
        }
        let p = faces[shells[s].faces[0]].inside[0];
        let mut around: Option<usize> = None;
        for &o in outer.iter().filter(|&&o| shells[o].closed) {
            if solid.holds(p, &shells[o].faces)?
                && around.is_none_or(|a| boxes[o].size().length() < boxes[a].size().length())
            {
                around = Some(o);
            }
        }
        shells[s].lump = around.ok_or_else(|| fail("a void outside every solid"))?;
    }
    Ok(())
}
