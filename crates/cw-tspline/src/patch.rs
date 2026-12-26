//! The local patch behind a non-tensor control point's blend: the faces
//! round the extraordinary points near it, grown to whole rings where a
//! vertex is boxed in, with their vertices and edges.

use std::collections::BTreeSet;

use crate::face_frame::FaceFrame;
use crate::grip_walker::{GripLine, GripWalker, Groups, sector_form};
use crate::knots::KnotVectors;
use crate::repair::{has_many_knot_edges, is_creased, is_fully_clamped, is_sharp};
use crate::walker::AT_VERTEX;
use crate::walker::Links;

/// The faces, vertices and edges of a patch, and the faces added to close
/// rings (`filled`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct PatchSets {
    pub faces: BTreeSet<i32>,
    pub vertices: BTreeSet<i32>,
    pub edges: BTreeSet<i32>,
    pub filled: BTreeSet<i32>,
}

/// The faces of a face's loop, link by link from its origin link.
fn face_links(links: &Links<'_>, face: i32) -> Vec<i32> {
    let Some(Some([origin, _])) = links.surface().faces.get(face as usize).copied() else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let mut link = origin;
    loop {
        out.push(link);
        link = links.next(link);
        if link == origin || out.len() > links.surface().links.len() {
            return out;
        }
    }
}

/// How many of a vertex's ring links look onto patch faces, and whether
/// one of its edges has patch faces on both sides.
fn boxed(links: &Links<'_>, w: i32, faces: &BTreeSet<i32>) -> (usize, bool) {
    let mut count = 0;
    let mut both = false;
    for (link, _) in links.ring(w) {
        if faces.contains(&links.face(link)) {
            count += 1;
        }
        let edge = links.edge(link);
        if let Some(Some((first, _))) = links.surface().edges.get(edge as usize).copied()
            && faces.contains(&links.face(first))
            && faces.contains(&links.face(links.opp(first)))
        {
            both = true;
        }
    }
    (count, both)
}

/// Adds every face round a vertex that the patch lacks, ring order.
fn fill(links: &Links<'_>, w: i32, sets: &mut PatchSets) {
    for (link, _) in links.ring(w) {
        let face = links.face(link);
        if face != -1 && !sets.faces.contains(&face) {
            sets.faces.insert(face);
            sets.filled.insert(face);
        }
    }
}

/// The patch of grip `g`, from the irregular vertices and the others near
/// it (see [`crate::irregular::non_tensor_neighbours`]).
///
/// The faces round every listed vertex come first. Where the grip's vertex
/// is four-way and three of its ring links look onto patch faces, or two
/// with no edge between patch faces, its ring is completed. Then, for each
/// patch face round the grip's vertex, every other corner with exactly two
/// links onto patch faces and no edge between patch faces has its ring
/// completed. The vertices and edges are those of the patch faces.
pub(crate) fn collect(
    groups: &Groups<'_>,
    g: i32,
    irregular: &BTreeSet<i32>,
    other: &BTreeSet<i32>,
) -> PatchSets {
    let links = groups.links();
    let mut sets = PatchSets::default();
    for &v in irregular.iter().chain(other) {
        for (link, _) in links.ring(v) {
            let face = links.face(link);
            if face != -1 {
                sets.faces.insert(face);
            }
        }
    }
    let v = groups.owner(g);
    if links.positions(v) == 4 {
        let (count, both) = boxed(links, v, &sets.faces);
        if count == 3 || (count == 2 && !both) {
            fill(links, v, &mut sets);
        }
    }
    for (link, _) in links.ring(v) {
        let face = links.face(link);
        if face == -1 || !sets.faces.contains(&face) {
            continue;
        }
        for l in face_links(links, face) {
            let w = links.vertex(l);
            if w == v {
                continue;
            }
            let (count, both) = boxed(links, w, &sets.faces);
            if count == 2 && !both {
                fill(links, w, &mut sets);
            }
        }
    }
    let faces: Vec<i32> = sets.faces.iter().copied().collect();
    for face in faces {
        for l in face_links(links, face) {
            sets.vertices.insert(links.vertex(l));
            sets.edges.insert(links.edge(l));
        }
    }
    sets
}

/// No index.
const NONE: i32 = -1;

/// The node flag of a sharp or many-crease vertex, and of a node whose
/// blend is held at an extraordinary point.
pub(crate) const NODE_SHARP: u32 = 0x4000_0000;
/// The node flag of an irregular vertex of the surface.
pub(crate) const NODE_IRREGULAR: u32 = 0x8000_0000;
/// The node flag of a node on a face that is not four-sided.
pub(crate) const NODE_NEAR_POLYGON: u32 = 0x2000_0000;
/// The edge flag of a patch edge on a creased surface edge.
pub(crate) const EDGE_CREASED: u32 = 0x8000;
/// The low node flag bits: the number of half-edges leaving the node.
pub(crate) const VALENCE: u32 = 0x1fff_ffff;

/// One edge of the patch mesh, as a pair of half-edges: half-edge `h` is
/// side `h & 1` of pair `h >> 1`, and its twin is `h ^ 1`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PatchEdge {
    pub length: f64,
    pub face: [i32; 2],
    pub next: [i32; 2],
    pub node: [i32; 2],
    pub prev: [i32; 2],
    pub flags: u32,
}

impl PatchEdge {
    fn new() -> Self {
        Self {
            length: 0.0,
            face: [NONE; 2],
            next: [NONE; 2],
            node: [NONE; 2],
            prev: [NONE; 2],
            flags: 0x7fff_7fff,
        }
    }
}

/// One node of the patch mesh: a control point, with an outgoing
/// half-edge, its weight in the blend being built and its flags.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PatchNode {
    pub half_edge: i32,
    pub value: f64,
    pub flags: u32,
}

impl PatchNode {
    fn new() -> Self {
        Self {
            half_edge: NONE,
            value: 0.0,
            flags: 0,
        }
    }
}

/// The local mesh a non-tensor control point's blend is built on: every
/// control point of the patch, extra grips included, joined into faces.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct PatchMesh {
    /// The control point the blend belongs to.
    pub grip: i32,
    /// The ring positions round the control point's vertex.
    pub positions: i32,
    /// Each face's first half-edge.
    pub faces: Vec<i32>,
    pub edges: Vec<PatchEdge>,
    pub nodes: Vec<PatchNode>,
    /// The node of [`PatchMesh::grip`], `-1` until it is added.
    pub home: i32,
    /// The ring direction of the home node's first half-edge, `-1` for
    /// none found.
    pub slot: i32,
    /// The distinct knot intervals the patch edges index.
    pub knots: Vec<f64>,
    /// The creases held at a node: the two creased edges (pair ids)
    /// through it; or one creased edge and the complement of the spoke
    /// opposite it on the border; or, for the home node with only one of
    /// its own knots marked, `(!v, -3 - v)` with `v` whether its `v` knot
    /// is the marked one.
    pub creases: std::collections::BTreeMap<i32, (i32, i32)>,
}

/// The lookups a patch mesh is built with.
#[derive(Clone, Debug, Default)]
pub(crate) struct PatchMaps {
    /// Control point to node.
    pub nodes: std::collections::BTreeMap<i32, i32>,
    /// `(vertex, ring position, a, b)` of a grip line step to its edge.
    pub lines: std::collections::BTreeMap<(i32, i32, i32, i32), i32>,
    /// Half-edge to the knot interval across it.
    pub intervals: std::collections::BTreeMap<i32, f64>,
}

impl PatchMesh {
    pub(crate) fn new(grip: i32) -> Self {
        Self {
            grip,
            positions: 4,
            home: NONE,
            slot: NONE,
            ..Self::default()
        }
    }

    pub(crate) fn twin(h: i32) -> i32 {
        h ^ 1
    }

    fn side(&self, h: i32) -> Option<(usize, usize)> {
        let pair = usize::try_from(h >> 1).ok()?;
        (pair < self.edges.len()).then_some((pair, (h & 1) as usize))
    }

    pub(crate) fn next(&self, h: i32) -> i32 {
        self.side(h).map_or(NONE, |(p, s)| self.edges[p].next[s])
    }

    pub(crate) fn node_of(&self, h: i32) -> i32 {
        self.side(h).map_or(NONE, |(p, s)| self.edges[p].node[s])
    }

    pub(crate) fn face_of(&self, h: i32) -> i32 {
        self.side(h).map_or(NONE, |(p, s)| self.edges[p].face[s])
    }

    pub(crate) fn prev(&self, h: i32) -> i32 {
        self.side(h).map_or(NONE, |(p, s)| self.edges[p].prev[s])
    }

    /// The half-edges leaving a node, kept in its low flag bits.
    pub(crate) fn valence(&self, node: i32) -> u32 {
        usize::try_from(node)
            .ok()
            .and_then(|n| self.nodes.get(n))
            .map_or(0, |n| n.flags & VALENCE)
    }

    fn count(&mut self, node: i32, up: bool) {
        if let Some(n) = usize::try_from(node)
            .ok()
            .and_then(|n| self.nodes.get_mut(n))
        {
            let c = n.flags & VALENCE;
            let c = if up {
                c.wrapping_add(1)
            } else {
                c.wrapping_sub(1)
            } & VALENCE;
            n.flags = (n.flags & !VALENCE) | c;
        }
    }

    /// Runs a change to half-edge `h` with the node's valence and its
    /// successor's back link kept in step.
    fn hooked(&mut self, h: i32, change: impl FnOnce(&mut Self)) {
        let node = self.node_of(h);
        self.count(node, false);
        let after = self.next(h);
        if after != NONE && self.prev(after) == h {
            self.set_prev(after, NONE);
        }
        change(self);
        let node = self.node_of(h);
        self.count(node, true);
        let after = self.next(h);
        if after != NONE {
            self.set_prev(after, h);
        }
    }

    fn set_prev(&mut self, h: i32, to: i32) {
        if let Some((p, s)) = self.side(h) {
            self.edges[p].prev[s] = to;
        }
    }

    fn set_next(&mut self, h: i32, to: i32) {
        self.hooked(h, |m| {
            if let Some((p, s)) = m.side(h) {
                m.edges[p].next[s] = to;
            }
        });
    }

    fn set_node(&mut self, h: i32, node: i32) {
        self.hooked(h, |m| {
            if let Some((p, s)) = m.side(h) {
                m.edges[p].node[s] = node;
            }
        });
    }

    /// Adds a node for a control point, `home` when it is the patch's own.
    fn push_node(&mut self, maps: &mut PatchMaps, grip: i32) -> i32 {
        let index = self.nodes.len() as i32;
        self.nodes.push(PatchNode::new());
        maps.nodes.insert(grip, index);
        if grip == self.grip {
            self.home = index;
            self.nodes[index as usize].value = 1.0;
        }
        index
    }

    fn push_edge(&mut self) -> i32 {
        let index = self.edges.len() as i32;
        let mut edge = PatchEdge::new();
        edge.length = 0.0;
        self.edges.push(edge);
        index
    }
}

/// The real link standing at each ring position of a vertex, with
/// whether it sits there itself (`false` for a virtual position).
fn standing_links(links: &Links<'_>, vertex: i32) -> Vec<(i32, bool)> {
    let n = links.positions(vertex);
    let mut out = vec![(NONE, false); n.max(0) as usize];
    for (link, p) in links.ring(vertex) {
        for sub in 0..=links.turn_flags(link) {
            let q = (p + sub).rem_euclid(n.max(1)) as usize;
            if q < out.len() {
                out[q] = (link, sub == 0);
            }
        }
    }
    out
}

/// The edge at a ring position, `-1` at a virtual one.
fn edge_at(links: &Links<'_>, standing: &[(i32, bool)], p: i32) -> i32 {
    match standing.get(p as usize) {
        Some(&(link, true)) => links.edge(link),
        _ => NONE,
    }
}

/// The face of the link standing at a ring position.
fn face_at(links: &Links<'_>, standing: &[(i32, bool)], p: i32) -> i32 {
    match standing.get(p as usize) {
        Some(&(link, _)) if link != NONE => links.face(link),
        _ => NONE,
    }
}

/// The grips counted along a ring position, the rows across folded in
/// where the group's sectors line up.
fn grips_along(groups: &Groups<'_>, vertex: i32, p: i32) -> i32 {
    groups.grips_along(vertex, p, false)
}

/// The signed grip offsets `(a, b)` round ring position `k`, in sector
/// form: `b < 0` reaches back into the sector before.
fn sector_of(a: i32, b: i32, k: i32, n: i32) -> (i32, i32, i32) {
    if a == 0 && b == 0 {
        (0, 0, 0)
    } else if b < 0 {
        ((k - 1).rem_euclid(n), -b, a)
    } else if a < 1 {
        if b == 0 {
            ((k + 2).rem_euclid(n), -a, 0)
        } else {
            ((k + 1).rem_euclid(n), b, -a)
        }
    } else {
        (k, a, b)
    }
}

/// The grip at signed offsets round ring position `k`, `-1` for none.
fn grip_round(groups: &Groups<'_>, vertex: i32, k: i32, a: i32, b: i32, n: i32) -> i32 {
    let (s, a, b) = sector_of(a, b, k, n);
    if groups.grip_exists(vertex, s, a, b) {
        groups.grip_at(vertex, s, a, b)
    } else {
        NONE
    }
}

/// Adds the grip lines leaving a vertex towards each patch edge round it:
/// one patch edge per step between neighbouring grips along the line.
///
/// Where the vertex is on the patch's rim, the line keeps only as many
/// grips across as the far end has: half its grips along, plus one, on
/// the side the patch does not reach past.
fn add_lines(
    mesh: &mut PatchMesh,
    maps: &mut PatchMaps,
    groups: &Groups<'_>,
    v: i32,
    sets: &PatchSets,
    interior: &BTreeSet<i32>,
) {
    let links = groups.links();
    let surface = links.surface();
    let n = links.positions(v);
    let standing = standing_links(links, v);
    for k in 0..n {
        let edge = edge_at(links, &standing, k);
        if edge == NONE || !sets.edges.contains(&edge) {
            continue;
        }
        let kp = (k - 1).rem_euclid(n);
        let kn = (k + 1).rem_euclid(n);
        let mut ep = edge_at(links, &standing, kp);
        let fp = face_at(links, &standing, kp);
        if ep != NONE && !sets.edges.contains(&ep) {
            ep = NONE;
        }
        let mut en = edge_at(links, &standing, kn);
        if en != NONE && !sets.edges.contains(&en) {
            en = NONE;
        }
        let mut before = if ep == NONE {
            1
        } else {
            groups.line_count(v, kp)
        };
        let mut along = groups.line_count(v, k);
        let mut after = if en == NONE {
            1
        } else {
            groups.line_count(v, kn)
        };
        if !interior.contains(&v) {
            // The first face on the edge outside the patch.
            let mut outside = NONE;
            if let Some(Some((first, _))) = surface.edges.get(edge as usize).copied() {
                for link in [first, links.opp(first)] {
                    let f = links.face(link);
                    if f != NONE && !sets.faces.contains(&f) {
                        outside = f;
                        break;
                    }
                }
            }
            let (side_edge, side_pos, next_side) = if outside != NONE && outside == fp {
                (ep, kp, false)
            } else {
                (en, kn, true)
            };
            let here = grips_along(groups, v, side_pos);
            let w = links.edge_other_end(side_edge, v);
            if side_edge != NONE && w != NONE {
                let there = grips_along(
                    groups,
                    w,
                    links.ring_position(links.edge_leaving(side_edge, w)),
                );
                if here != there {
                    along = there / 2 + 1;
                }
            }
            let here = grips_along(groups, v, k);
            let u = links.edge_other_end(edge, v);
            let there = grips_along(groups, u, links.ring_position(links.edge_leaving(edge, u)));
            if here != there {
                if next_side {
                    after = there / 2 + 1;
                } else {
                    before = there / 2 + 1;
                }
            }
        }
        for b in (1 - before)..after {
            for a in 0..(along - 1) {
                let g1 = grip_round(groups, v, k, a, b, n);
                if g1 == NONE {
                    continue;
                }
                let g2 = grip_round(groups, v, k, a + 1, b, n);
                if g2 == NONE {
                    continue;
                }
                for g in [g1, g2] {
                    if !maps.nodes.contains_key(&g) {
                        mesh.push_node(maps, g);
                    }
                }
                let e = mesh.push_edge();
                if b == 0 && surface.behavior_version > 4_001_999 && is_creased(surface, edge) {
                    mesh.edges[e as usize].flags |= EDGE_CREASED;
                }
                maps.lines.insert((v, k, a, b), e);
            }
        }
    }
}

/// The interval across a patch edge on the rim of a vertex's grip group,
/// read from the surface edge at the ring position: its end condition, or
/// the interval of the next link round the face beyond it.
fn rim_interval(links: &Links<'_>, edge: i32, leaving_far: bool) -> f64 {
    let surface = links.surface();
    let Some(Some((first, _))) = surface.edges.get(edge as usize).copied() else {
        return 0.0;
    };
    let link = if leaving_far { links.opp(first) } else { first };
    let face = links.face(link);
    if face == NONE {
        return links.end_condition(edge);
    }
    let Some(mut frame) = FaceFrame::new(surface, face as usize) else {
        return 0.0;
    };
    frame.seek_edge(edge);
    frame.move_by(1);
    links.interval(frame.link as i32)
}

/// Adds the faces between the grips of a vertex's grip group: each cell
/// of each sector whose four sides are patch edges already.
fn add_cells(mesh: &mut PatchMesh, maps: &mut PatchMaps, groups: &Groups<'_>, v: i32) {
    let links = groups.links();
    let n = links.positions(v);
    let standing = standing_links(links, v);
    for k in 0..n {
        let kn = (k + 1).rem_euclid(n);
        let rows = groups.line_count(v, k);
        let cols = groups.cross_count(v, k);
        for c in 0..(cols - 1) {
            for r in 0..(rows - 1) {
                let keys = [
                    (v, k, r, c),
                    (v, kn, c, -(r + 1)),
                    (v, k, r, c + 1),
                    (v, kn, c, -r),
                ];
                let mut sides = [NONE; 4];
                let mut complete = true;
                for (i, key) in keys.iter().enumerate() {
                    match maps.lines.get(key) {
                        Some(&e) => sides[i] = e,
                        None => {
                            complete = false;
                            break;
                        }
                    }
                }
                if !complete {
                    continue;
                }
                let face = mesh.faces.len() as i32;
                mesh.faces.push(NONE);
                let corners = [(r, c), (r + 1, c), (r + 1, c + 1), (r, c + 1)];
                let mut first = NONE;
                let mut prev = NONE;
                for i in 0..4 {
                    let e = sides[i];
                    let h = if mesh.edges[e as usize].face[0] == NONE {
                        2 * e
                    } else {
                        2 * e + 1
                    };
                    if prev == NONE {
                        mesh.faces[face as usize] = h;
                        first = h;
                    } else {
                        mesh.set_next(prev, h);
                    }
                    if i == 3 {
                        mesh.set_next(h, first);
                    }
                    let (row, col) = corners[i];
                    let grip = groups.grip_at(v, k, row, col);
                    let node = maps.nodes.get(&grip).copied().unwrap_or(NONE);
                    let (p, s) = ((h >> 1) as usize, (h & 1) as usize);
                    mesh.set_node(h, node);
                    if let Some(n) = usize::try_from(node)
                        .ok()
                        .and_then(|n| mesh.nodes.get_mut(n))
                    {
                        n.half_edge = h;
                    }
                    mesh.edges[p].face[s] = face;
                    let sector = keys[i].1;
                    let (link, _) = standing[sector as usize];
                    let edge = links.edge(link);
                    let leaves_v = surface_first_leaves(links, edge, v);
                    let value = match i {
                        0 if col == 0 => links.end_condition(edge),
                        1 if row == rows - 1 => rim_interval(links, edge, leaves_v),
                        2 if col == cols - 1 => rim_interval(links, edge, !leaves_v),
                        3 if row == 0 => links.end_condition(edge),
                        _ => 0.0,
                    };
                    maps.intervals.insert(PatchMesh::twin(h), value);
                    prev = h;
                }
            }
        }
    }
}

/// Whether an edge's first link leaves `v`.
fn surface_first_leaves(links: &Links<'_>, edge: i32, v: i32) -> bool {
    match links.surface().edges.get(edge as usize).copied() {
        Some(Some((first, _))) => links.vertex(first) == v,
        _ => false,
    }
}

/// Adds every vertex of the patch: its own node, flagged where the vertex
/// is sharp or many creases meet there and it is not fully clamped, then
/// the grip lines leaving it and the cells of its grip group.
pub(crate) fn add_vertices(
    mesh: &mut PatchMesh,
    maps: &mut PatchMaps,
    groups: &Groups<'_>,
    sets: &PatchSets,
    interior: &BTreeSet<i32>,
) {
    let surface = groups.links().surface();
    for &v in &sets.vertices {
        let grip = groups.position_grip(v);
        let node = mesh.push_node(maps, grip) as usize;
        if !is_fully_clamped(groups, v)
            && ((surface.behavior_version > 4_001_999 && is_sharp(surface, v))
                || has_many_knot_edges(groups, v))
        {
            mesh.nodes[node].flags |= NODE_SHARP;
        }
        add_lines(mesh, maps, groups, v, sets, interior);
        add_cells(mesh, maps, groups, v);
    }
}

/// An edge's first link, `-1` for none.
fn first_link(links: &Links<'_>, edge: i32) -> i32 {
    match links.surface().edges.get(edge as usize).copied() {
        Some(Some((first, _))) => first,
        _ => NONE,
    }
}

/// The grips along an edge at the origin of `link`.
fn grips_at(groups: &Groups<'_>, link: i32) -> i32 {
    let links = groups.links();
    grips_along(groups, links.vertex(link), links.ring_position(link))
}

/// The patch edge joining the grip lines of a surface edge's two ends at
/// line `k`, added the first time it is asked for with the surface
/// edge's interval as its length.
fn line_edge(
    mesh: &mut PatchMesh,
    strips: &mut std::collections::BTreeMap<(i32, i32), i32>,
    links: &Links<'_>,
    edge: i32,
    k: i32,
    added: &mut bool,
) -> i32 {
    if let Some(&e) = strips.get(&(edge, k)) {
        return e;
    }
    let e = mesh.push_edge();
    strips.insert((edge, k), e);
    mesh.edges[e as usize].length = links
        .surface()
        .edges
        .get(edge as usize)
        .copied()
        .flatten()
        .map_or(0.0, |(_, interval)| interval);
    *added = true;
    e
}

/// The `(sector, a, b)` key of the grip line step between two grips of
/// one vertex given by their sector offsets, as [`add_lines`] stores it.
fn step_key(mut p: (i32, i32, i32), mut q: (i32, i32, i32), n: i32) -> (i32, i32, i32) {
    let before = |s: i32| if n == 0 { 0 } else { (s - 1).rem_euclid(n) };
    let after = |s: i32| if n == 0 { 0 } else { (s + 1).rem_euclid(n) };
    if p.1 == 0 && p.2 == 0 {
        p.0 = q.0;
    }
    if q.1 == 0 && q.2 == 0 {
        q.0 = p.0;
    }
    let q_sector = q.0;
    if before(p.0) == q.0 {
        p = (before(p.0), -p.2, p.1);
    }
    if before(q_sector) == p.0 {
        q = (before(q.0), -q.2, q.1);
    }
    let (s, b) = if p.2 == q.2 {
        (p.0, p.2)
    } else {
        p = (after(p.0), p.2, -p.1);
        q = (after(q.0), q.2, -q.1);
        (p.0, p.2)
    };
    (s, p.1.min(q.1), b)
}

/// The interval of the link after a surface edge's link round a face.
fn next_interval_in(links: &Links<'_>, face: i32, edge: i32) -> f64 {
    let Some(mut frame) = FaceFrame::new(links.surface(), face as usize) else {
        return 0.0;
    };
    frame.seek_edge(edge);
    frame.move_by(1);
    links.interval(frame.link as i32)
}

/// The face of `edge` other than `face`, `-1` for none.
fn other_face(links: &Links<'_>, edge: i32, face: i32) -> i32 {
    let first = first_link(links, edge);
    if first == NONE {
        return NONE;
    }
    let f = links.face(first);
    if f == face {
        links.face(links.opp(first))
    } else {
        f
    }
}

/// Whether one of an edge's links looks onto `face`.
fn borders(links: &Links<'_>, edge: i32, face: i32) -> bool {
    let first = first_link(links, edge);
    first != NONE && (links.face(first) == face || links.face(links.opp(first)) == face)
}

/// Adds the strips of faces along each patch surface edge: between the
/// grip lines of its two ends, joined line by line by patch edges that
/// carry the surface edge's interval.
pub(crate) fn add_strips(
    mesh: &mut PatchMesh,
    maps: &mut PatchMaps,
    strips: &mut std::collections::BTreeMap<(i32, i32), i32>,
    groups: &Groups<'_>,
    sets: &PatchSets,
    interior: &BTreeSet<i32>,
) {
    let links = groups.links();
    let surface = links.surface();
    for &e in &sets.edges {
        let first = first_link(links, e);
        if first == NONE {
            continue;
        }
        let at_first = grips_at(groups, first);
        let at_other = grips_at(groups, links.opp(first));
        let n = if (at_other as u32) < (at_first as u32) {
            at_other
        } else {
            at_first
        };
        let uneven = at_first != at_other;
        let mut added = false;
        let ends = [links.vertex(first), links.vertex(links.next(first))];
        let counts = [links.positions(ends[0]), links.positions(ends[1])];
        let pos = [
            links.ring_position(links.edge_leaving(e, ends[0])),
            links.ring_position(links.edge_leaving(e, ends[1])),
        ];
        let mut lines = [
            GripLine::new(groups, ends[0], pos[0], false),
            GripLine::new(groups, ends[1], pos[1], true),
        ];
        let mut inner = NONE;
        if interior.contains(&ends[0]) {
            inner = 0;
        }
        if interior.contains(&ends[1]) {
            inner = 1;
        }
        if inner != NONE {
            align_lines(groups, sets, e, ends, pos, inner as usize, &mut lines);
        }
        for i in 1..n {
            let g00 = lines[0].current(groups);
            let Some(&n00) = maps.nodes.get(&g00) else {
                lines[0].step(groups);
                lines[1].step(groups);
                continue;
            };
            let o00 = lines[0].cell_offsets(groups);
            let g10 = lines[1].current(groups);
            let Some(&n10) = maps.nodes.get(&g10) else {
                lines[0].step(groups);
                lines[1].step(groups);
                continue;
            };
            let o10 = lines[1].cell_offsets(groups);
            lines[0].step(groups);
            lines[1].step(groups);
            let Some(&n01) = maps.nodes.get(&lines[0].current(groups)) else {
                continue;
            };
            let o01 = lines[0].cell_offsets(groups);
            let Some(&n11) = maps.nodes.get(&lines[1].current(groups)) else {
                continue;
            };
            let o11 = lines[1].cell_offsets(groups);
            let mut sides = [NONE; 4];
            sides[0] = line_edge(mesh, strips, links, e, i, &mut added);
            sides[2] = line_edge(mesh, strips, links, e, i - 1, &mut added);
            let ka = step_key(o00, o01, counts[0]);
            let Some(&s3) = maps.lines.get(&(ends[0], ka.0, ka.1, ka.2)) else {
                continue;
            };
            sides[3] = s3;
            let kb = step_key(o10, o11, counts[1]);
            let Some(&s1) = maps.lines.get(&(ends[1], kb.0, kb.1, kb.2)) else {
                continue;
            };
            sides[1] = s1;
            let nodes = [n10, n11, n01, n00];
            let offsets = [o10, o11, o01, o00];
            let face = mesh.faces.len() as i32;
            mesh.faces.push(NONE);
            let mut first_h = NONE;
            let mut prev = NONE;
            for j in 0..4usize {
                let pe = sides[j];
                let h = if mesh.face_of(2 * pe) != NONE {
                    2 * pe + 1
                } else {
                    2 * pe
                };
                if prev == NONE {
                    first_h = h;
                    mesh.faces[face as usize] = h;
                } else {
                    mesh.set_next(prev, h);
                }
                if j == 3 {
                    mesh.set_next(h, first_h);
                }
                let c = [2usize, 1, 0, 3][j];
                let node = nodes[c];
                let (p, s) = ((h >> 1) as usize, (h & 1) as usize);
                mesh.set_node(h, node);
                mesh.nodes[node as usize].half_edge = h;
                mesh.edges[p].face[s] = face;
                if j == 0 || j == 2 {
                    let c2 = [1usize, 2, 3, 0][c];
                    let across = if offsets[c].1 == offsets[c2].1 {
                        offsets[c].2
                    } else {
                        offsets[c].1
                    };
                    if across == 0 && is_creased(surface, e) {
                        mesh.edges[pe as usize].flags |= EDGE_CREASED;
                    }
                }
                let value = match j {
                    0 if i + 1 == n => {
                        let f = links.face(links.opp(first));
                        if f == NONE {
                            links.end_condition(e)
                        } else {
                            next_interval_in(links, f, e)
                        }
                    }
                    2 if i - 1 == 0 => {
                        let f = links.face(first);
                        if f == NONE {
                            links.end_condition(e)
                        } else {
                            next_interval_in(links, f, e)
                        }
                    }
                    1 | 3 => {
                        let key = if j == 3 {
                            (ends[0], ka.0)
                        } else {
                            (ends[1], kb.0)
                        };
                        let standing = standing_links(links, key.0);
                        let side_edge = standing
                            .get(key.1 as usize)
                            .map_or(NONE, |&(link, _)| links.edge(link));
                        if side_edge != NONE && min_grips_along(groups, side_edge) == 1 {
                            let fa = links.face(first);
                            let fb = links.face(links.opp(first));
                            let mut beside = NONE;
                            if fa != NONE && borders(links, side_edge, fa) {
                                beside = fa;
                            }
                            if beside == NONE && fb != NONE && borders(links, side_edge, fb) {
                                beside = fb;
                            }
                            if beside == NONE {
                                0.0
                            } else {
                                let f = other_face(links, side_edge, beside);
                                if f == NONE {
                                    links.end_condition(side_edge)
                                } else {
                                    next_interval_in(links, f, side_edge)
                                }
                            }
                        } else {
                            0.0
                        }
                    }
                    _ => 0.0,
                };
                maps.intervals.insert(PatchMesh::twin(h), value);
                prev = h;
            }
        }
        if !added {
            close_strip(
                mesh, maps, strips, groups, e, ends, pos, n, uneven, at_first, at_other,
            );
        }
    }
}

/// The fewer of the grips along an edge at its two ends.
fn min_grips_along(groups: &Groups<'_>, edge: i32) -> i32 {
    let links = groups.links();
    let first = first_link(links, edge);
    if first == NONE {
        return 1;
    }
    grips_at(groups, first).min(grips_at(groups, links.opp(first)))
}

/// Re-seats the grip lines of a surface edge with an interior end where
/// the faces beside it carry fewer grips across than the end's group: the
/// line gets the row half the smaller count reaches, then the line of the
/// end with fewer grips along the edge is shifted across by the
/// difference.
fn align_lines(
    groups: &Groups<'_>,
    sets: &PatchSets,
    e: i32,
    ends: [i32; 2],
    pos: [i32; 2],
    inner: usize,
    lines: &mut [GripLine; 2],
) {
    let links = groups.links();
    let c = ends[inner];
    let first = first_link(links, e);
    let mut face = NONE;
    for link in [first, links.opp(first)] {
        let f = links.face(link);
        if f != NONE && sets.faces.contains(&f) {
            face = f;
            break;
        }
    }
    let along = links.edge_leaving(e, c);
    let mut beside = if links.face(along) == face {
        links.prev(along)
    } else {
        links.next(links.opp(along))
    };
    if links.vertex(beside) == c {
        beside = links.opp(beside);
    }
    let here = grips_at(groups, links.opp(beside));
    let there = grips_at(groups, beside);
    if here != there {
        let row = (here / 2).min(there / 2);
        let line = &lines[inner];
        let column = line.column();
        lines[inner] = GripLine::at_cell(groups, ends[inner], pos[inner], column, row, inner == 1);
    }
    let here = grips_at(groups, along);
    let there = grips_at(groups, links.opp(along));
    if here != there {
        let mut t = inner;
        if here < there {
            t = 1 - t;
        }
        let mut d = (here - there).abs();
        let row = lines[t].row();
        if t == 1 {
            d = -d;
        }
        let column = lines[t].column() + d;
        lines[t] = GripLine::at_cell(groups, ends[t], pos[t], column, row, t == 1);
    }
}

/// Joins the two grip lines of a surface edge where no strip face was
/// added: at the first line both of whose grips are patch nodes, and marks
/// the joining edge creased where the surface edge is creased and its
/// grips sit on the edge.
#[allow(clippy::too_many_arguments)]
fn close_strip(
    mesh: &mut PatchMesh,
    maps: &mut PatchMaps,
    strips: &mut std::collections::BTreeMap<(i32, i32), i32>,
    groups: &Groups<'_>,
    e: i32,
    ends: [i32; 2],
    pos: [i32; 2],
    n: i32,
    uneven: bool,
    at_first: i32,
    at_other: i32,
) {
    let links = groups.links();
    let surface = links.surface();
    let mut a = GripLine::new(groups, ends[0], pos[0], false);
    let mut b = GripLine::new(groups, ends[1], pos[1], true);
    let mut k = 0;
    while k < n {
        if a.is_past() || b.is_past() {
            break;
        }
        if maps.nodes.contains_key(&a.current(groups))
            && maps.nodes.contains_key(&b.current(groups))
        {
            break;
        }
        a.step(groups);
        b.step(groups);
        k += 1;
    }
    let mut added = false;
    let h0 = line_edge(
        mesh,
        strips,
        links,
        e,
        if k < n { k } else { 0 },
        &mut added,
    );
    if !is_creased(surface, e) {
        return;
    }
    let mut count = n;
    if uneven {
        let owner = groups.owner(mesh.grip);
        for (end, c) in [(ends[0], at_first), (ends[1], at_other)] {
            let standing = standing_links(links, end);
            let np = links.positions(end);
            let p = links.ring_position(links.edge_leaving(e, end));
            for q in [(p - 1).rem_euclid(np.max(1)), (p + 1).rem_euclid(np.max(1))] {
                if let Some(&(link, true)) = standing.get(q as usize)
                    && links.edge_other_end(links.edge(link), end) == owner
                {
                    count = c;
                }
            }
        }
    }
    if count == 1 {
        mesh.edges[h0 as usize].flags |= EDGE_CREASED;
        return;
    }
    if !uneven {
        let mut on_edge = 0;
        for (line, p) in [(&a, pos[0]), (&b, pos[1])] {
            let (s, ra, rb) = line.cell_offsets(groups);
            if rb == 0 && (s == p || ra == 0) {
                on_edge += 1;
            }
        }
        if on_edge == 2 {
            mesh.edges[h0 as usize].flags |= EDGE_CREASED;
        }
    }
}

/// The highest line index below `count` at which a surface edge's strip
/// has a joining edge, `-1` for none.
fn top_line(strips: &std::collections::BTreeMap<(i32, i32), i32>, edge: i32, count: i32) -> i32 {
    let mut k = count - 1;
    while k >= 0 {
        if strips.contains_key(&(edge, k)) {
            return k;
        }
        k -= 1;
    }
    k
}

/// Adds one patch face per patch surface face, through the grip nearest
/// each corner, its sides the strip edges at the face's own side of each
/// surface edge. Returns early, adding no more faces, at a face that is
/// gone, has a T-junction or misses a strip edge or corner grip.
pub(crate) fn add_faces(
    mesh: &mut PatchMesh,
    maps: &mut PatchMaps,
    strips: &std::collections::BTreeMap<(i32, i32), i32>,
    face_map: &mut std::collections::BTreeMap<i32, i32>,
    groups: &Groups<'_>,
    sets: &PatchSets,
) {
    let links = groups.links();
    let surface = links.surface();
    for &f in &sets.faces {
        if !matches!(surface.faces.get(f as usize), Some(Some(_))) {
            return;
        }
        let pf = mesh.faces.len() as i32;
        mesh.faces.push(NONE);
        face_map.insert(f, pf);
        let Some(mut frame) = FaceFrame::new(surface, f as usize) else {
            return;
        };
        let count = frame.links;
        let mut first_h = NONE;
        let mut prev = NONE;
        let mut last = NONE;
        for i in 0..count {
            frame.seek_index(i);
            let link = frame.link as i32;
            if links.turn_flags(link) != 0 {
                return;
            }
            let edge = links.edge(link);
            let c = links.vertex(link);
            let m = min_grips_along(groups, edge);
            let first = first_link(links, edge);
            let mut k = 0;
            if links.face(first) != f && m > 0 {
                k = m - 1;
                while k >= 0 && !strips.contains_key(&(edge, k)) {
                    k -= 1;
                }
            }
            let Some(&pe) = strips.get(&(edge, k)) else {
                return;
            };
            let h = if mesh.face_of(2 * pe) != NONE {
                2 * pe + 1
            } else {
                2 * pe
            };
            let np = links.positions(c);
            let u = links.ring_position(links.edge_leaving(edge, c));
            let mut cols = groups.cross_count(c, u) - 1;
            let rows = groups.line_count(c, u) - 1;
            let (mut s, mut a, mut b) = (u, rows, cols);
            if np == 4 {
                let standing = standing_links(links, c);
                let held = |p: i32| -> i32 {
                    let e = edge_at(links, &standing, p);
                    if e == NONE {
                        return 0;
                    }
                    let g = min_grips_along(groups, e);
                    if top_line(strips, e, g) >= 0 { g } else { 0 }
                };
                let p1 = (u + 1) & 3;
                let p2 = (u + 2) & 3;
                let p3 = (u + 3) & 3;
                let wide = (held(p3) as u32).max(held(p1) as u32) >> 1;
                let z = held(p2) as u32;
                let w = held(u) as u32;
                let q1 = grips_along(groups, c, p1) as u32;
                let a2 = rows.wrapping_add((wide.wrapping_sub(q1 >> 1)) as i32);
                let q0 = grips_along(groups, c, u) as u32;
                let tall = w.max(z) >> 1;
                cols = ((tall.wrapping_sub(q0 >> 1)) as i32).wrapping_add(cols);
                (s, a, b) = sector_form(u, a2, cols, np);
            }
            let grip = groups.grip_at(c, s, a, b);
            let Some(&node) = maps.nodes.get(&grip) else {
                return;
            };
            let (p, side) = ((h >> 1) as usize, (h & 1) as usize);
            mesh.set_node(h, node);
            mesh.nodes[node as usize].half_edge = h;
            mesh.edges[p].face[side] = pf;
            if prev == NONE {
                mesh.faces[pf as usize] = h;
                first_h = h;
            } else {
                mesh.set_next(prev, h);
            }
            let value = if m == 1 {
                let beyond = other_face(links, edge, f);
                if beyond == NONE {
                    links.end_condition(edge)
                } else {
                    next_interval_in(links, beyond, edge)
                }
            } else {
                0.0
            };
            maps.intervals.insert(PatchMesh::twin(h), value);
            prev = h;
            last = h;
        }
        if last != NONE {
            mesh.set_next(last, first_h);
        }
    }
}

impl PatchMesh {
    /// Closes the patch's border: every half-edge without a face takes
    /// the node its twin's successor starts at, and is linked after the
    /// border half-edge that ends there. Where several border runs meet
    /// at one node, their successors are passed round in turn. Returns
    /// whether the patch is whole: no edge without a face on either side.
    pub(crate) fn close_border(&mut self) -> bool {
        let half_edges = 2 * self.edges.len() as i32;
        let mut seen = BTreeSet::new();
        let mut repeated = Vec::new();
        for h in 0..half_edges {
            if self.face_of(h) != NONE {
                continue;
            }
            let t = PatchMesh::twin(h);
            if self.face_of(t) == NONE {
                return false;
            }
            let after = self.next(t);
            if after == NONE {
                continue;
            }
            let v = self.node_of(after);
            self.set_node(h, v);
            if seen.contains(&(v + 1)) {
                repeated.push(v);
            }
            seen.insert(v + 1);
            let mut u = after;
            for _ in 0..half_edges {
                if u == NONE {
                    break;
                }
                let w = PatchMesh::twin(u);
                if self.face_of(w) == NONE {
                    self.set_next(w, h);
                    break;
                }
                u = self.next(w);
            }
        }
        for v in repeated {
            let mut runs = Vec::new();
            for h in 0..half_edges {
                if self.face_of(h) != NONE {
                    continue;
                }
                let after = self.next(h);
                if after != NONE && self.node_of(after) == v {
                    runs.push((h, after));
                }
            }
            let k = runs.len();
            for j in 0..k {
                let (h, _) = runs[j];
                let (_, to) = runs[(j + 1) % k];
                self.set_next(h, to);
            }
        }
        true
    }
}

/// The ring of half-edges round a patch node, padded to four spokes on
/// the border: a node with fewer than four edges that is on the border
/// gets empty spokes after each border half-edge.
#[derive(Clone, Copy, Debug)]
struct NodeRing {
    start: i32,
    cur: i32,
    k: i32,
    idx: i32,
    sub: i32,
    count: i32,
    pad: i32,
}

impl NodeRing {
    fn new(mesh: &PatchMesh, node: i32) -> Self {
        let h0 = usize::try_from(node)
            .ok()
            .and_then(|n| mesh.nodes.get(n))
            .map_or(NONE, |n| n.half_edge);
        let mut ring = NodeRing {
            start: h0,
            cur: h0,
            k: 0,
            idx: 0,
            sub: 0,
            count: 0,
            pad: NONE,
        };
        if h0 == NONE {
            return ring;
        }
        let mut border = false;
        let mut h = h0;
        loop {
            if mesh.face_of(h) == NONE {
                border = true;
            }
            h = mesh.next(PatchMesh::twin(h));
            ring.count += 1;
            if h == h0 || ring.count > 2 * mesh.edges.len() as i32 {
                break;
            }
        }
        if border {
            ring.pad = if ring.count < 4 { 4 - ring.count } else { 0 };
        }
        if mesh.node_of(h0) == mesh.home {
            ring.idx = if mesh.positions == 0 {
                0
            } else {
                mesh.slot.rem_euclid(mesh.positions)
            };
        }
        ring.k = ring.idx;
        ring
    }

    fn total(&self) -> i32 {
        if self.pad < 1 {
            self.count
        } else {
            self.count + self.pad
        }
    }

    /// One spoke back round the ring.
    fn back(&mut self, mesh: &PatchMesh) {
        self.idx -= 1;
        if self.idx < 0 {
            self.idx = self.total() - 1;
        }
        if self.sub < 1 {
            self.cur = mesh.next(PatchMesh::twin(self.cur));
            if mesh.face_of(self.cur) == NONE {
                self.sub = self.pad;
            }
        } else {
            self.sub -= 1;
        }
    }

    /// Steps back to the spoke of half-edge `h`.
    fn seek(&mut self, mesh: &PatchMesh, h: i32) {
        let k = self.idx;
        self.k = k;
        loop {
            if self.cur == h && self.sub == 0 {
                break;
            }
            self.back(mesh);
            if self.idx == k {
                break;
            }
        }
        self.k = self.idx;
    }

    /// The ring at the far end of the current spoke, turned to the spoke
    /// straight on; `None` (stop) where that ring is not four spokes.
    fn across(&self, mesh: &PatchMesh) -> Option<NodeRing> {
        let (far, end) = self.across_full(mesh);
        if end { None } else { Some(far) }
    }

    /// [`NodeRing::across`], keeping the far ring (turned to the spoke
    /// back) where it is not four spokes; the flag says whether it stops.
    fn across_full(&self, mesh: &PatchMesh) -> (NodeRing, bool) {
        let t = PatchMesh::twin(self.cur);
        let mut far = NodeRing::new(mesh, mesh.node_of(t));
        far.seek(mesh, t);
        if far.total() != 4 {
            return (far, true);
        }
        far.back(mesh);
        far.back(mesh);
        far.k = far.idx;
        (far, false)
    }

    /// One spoke forward round the ring (the other way from
    /// [`NodeRing::back`]); whether the ring is back where it started.
    fn forward(&mut self, mesh: &PatchMesh) -> bool {
        self.idx += 1;
        if self.idx >= self.total() {
            self.idx = 0;
        }
        if mesh.face_of(self.cur) == NONE && self.sub < self.pad {
            self.sub += 1;
        } else {
            let p = mesh.prev(self.cur);
            self.cur = if p == NONE { NONE } else { PatchMesh::twin(p) };
            self.sub = 0;
        }
        self.idx == self.k
    }

    /// The edges either side of the current spoke at the node: the one
    /// before (where the spoke is empty, the spoke's own edge) and the
    /// one after; each `-1` where that side is an empty spoke.
    fn sides(&self, mesh: &PatchMesh) -> (i32, i32) {
        let (a, sa) = if self.sub > 0 {
            (self.cur, self.sub - 1)
        } else {
            let a = mesh.next(PatchMesh::twin(self.cur));
            (
                a,
                if mesh.face_of(a) == NONE {
                    self.pad
                } else {
                    self.sub
                },
            )
        };
        let (b, sb) = if mesh.face_of(self.cur) == NONE && self.sub < self.pad {
            (self.cur, self.sub + 1)
        } else {
            let p = mesh.prev(self.cur);
            (if p == NONE { NONE } else { PatchMesh::twin(p) }, 0)
        };
        let pa = if sa == 0 && a != NONE { a >> 1 } else { NONE };
        let pb = if sb == 0 && b != NONE { b >> 1 } else { NONE };
        (pa, pb)
    }
}

/// The line of grips of an edge a grip stands on, counted from the
/// edge's own line.
fn line_index(groups: &Groups<'_>, grip: i32, edge: i32) -> i32 {
    let links = groups.links();
    let v = groups.owner(grip);
    if !groups.has_group(v) {
        return 0;
    }
    let pos = links.ring_position(links.edge_leaving(edge, v));
    let leaves = links.vertex(first_link(links, edge)) == v;
    let (s, a, b) = groups.offsets_of(grip);
    let n = links.positions(v);
    let (before, after) = if n == 0 {
        (0, 0)
    } else {
        ((pos - 1).rem_euclid(n), (pos + 1).rem_euclid(n))
    };
    let mut t = 0;
    if (s, a, b) != (0, 0, 0) {
        if s == pos {
            t = -b;
        } else if s == after {
            t = -a;
        } else if s == before {
            t = a;
        } else if s
            == if n == 0 {
                0
            } else {
                (before - 1).rem_euclid(n)
            }
        {
            t = b;
        }
    }
    if leaves {
        groups.cross_count(v, pos) - 1 + t
    } else if groups.cross_count(v, before) == groups.line_count(v, pos) {
        groups.line_count(v, before) - t - 1
    } else {
        -t
    }
}

/// No knot interval index: a span that does not exist.
pub(crate) const NO_INTERVAL: u16 = 0x7fff;

impl PatchMesh {
    /// The index of a knot interval in the patch's table, added at the
    /// end when new; [`NO_INTERVAL`] for a negative one.
    fn knot_index(&mut self, value: f64) -> u16 {
        if value < 0.0 {
            return NO_INTERVAL;
        }
        if let Some(i) = self.knots.iter().position(|&k| k == value) {
            return i as u16;
        }
        self.knots.push(value);
        (self.knots.len() - 1) as u16
    }

    /// Walks from a border half-edge along the border past three-edge
    /// nodes and creased edges; whether it ends at a node that is not
    /// three-edged (or back where it started).
    fn border_run(&self, h: &mut i32) -> bool {
        let mut x = *h;
        if self.face_of(x) != NONE {
            x = PatchMesh::twin(x);
            *h = x;
            if self.face_of(x) != NONE {
                return false;
            }
        }
        let start = x;
        if self.valence(self.node_of(x)) == 3 {
            loop {
                x = self.prev(x);
                *h = x;
                if x == start || self.valence(self.node_of(x)) != 3 {
                    break;
                }
            }
        }
        let mut cur = x;
        let mut y = x;
        loop {
            let pair = usize::try_from(y >> 1)
                .ok()
                .filter(|&p| p < self.edges.len());
            let Some(pair) = pair else {
                return false;
            };
            if y == NONE || self.edges[pair].flags & EDGE_CREASED == 0 {
                return false;
            }
            cur = self.next(cur);
            *h = cur;
            if self.valence(self.node_of(cur)) != 3 || cur == x {
                return true;
            }
            y = cur;
        }
    }

    /// Sets the knot interval index (and, unless `mark` is `None`, the
    /// mark) of half `which` of every edge along a run from `h`: round a
    /// face's border, or across three-edge nodes.
    fn set_run(&mut self, h: i32, index: u16, mark: Option<bool>, which: u8) {
        let start = h;
        let mut h = h;
        if h == NONE {
            return;
        }
        loop {
            let pair = (h >> 1) as usize;
            let f = &mut self.edges[pair].flags;
            if which == 0 {
                *f = (*f & 0xffff_8000) | u32::from(index);
            } else {
                *f = (u32::from(index) << 16) | (*f & 0x8000_ffff);
            }
            if let Some(on) = mark {
                let bit = if which == 0 {
                    EDGE_CREASED
                } else {
                    0x8000_0000
                };
                if on {
                    *f |= bit;
                } else {
                    *f &= !bit;
                }
            }
            h = if self.face_of(h) == NONE {
                self.next(h)
            } else {
                let p = self.prev(PatchMesh::twin(h));
                if p == NONE { NONE } else { PatchMesh::twin(p) }
            };
            if h == start || h == NONE || self.valence(self.node_of(h)) != 3 {
                return;
            }
        }
    }
}

/// The walk direction of ring offset `k` (6, none, past the fourth).
fn walk_direction(k: i32) -> Option<usize> {
    const WALK: [usize; 4] = [0, 3, 2, 1];
    usize::try_from(k).ok().and_then(|k| WALK.get(k).copied())
}

/// Gives the patch edges their knot intervals: finds which ring direction
/// of the patch's grip each spoke of its node is, then walks each spoke's
/// two spans (from the grip's knot vectors at a four-way vertex, by grip
/// walk elsewhere) onto the edges along it, and evens out the edges round
/// each face corner whose node has more than three edges.
pub(crate) fn assign_knots(
    mesh: &mut PatchMesh,
    maps: &PatchMaps,
    strips: &std::collections::BTreeMap<(i32, i32), i32>,
    groups: &Groups<'_>,
    kv: Option<&KnotVectors>,
) {
    let links = groups.links();
    mesh.slot = NONE;
    let g = mesh.grip;
    let n = if groups.is_position(g) {
        links.positions(groups.owner(g))
    } else {
        4
    };
    for k in 0..n {
        let mut gw = GripWalker::new(groups, g, k);
        if !gw.inner.valid {
            continue;
        }
        let before = if gw.grouped {
            (gw.s, gw.a, gw.b)
        } else {
            (0, 0, -1)
        };
        let edge_before = if gw.inner.turn == 0 {
            links.edge(gw.inner.link)
        } else {
            NONE
        };
        gw.step(groups);
        if !gw.inner.valid {
            continue;
        }
        let mut pe = NONE;
        if gw.value == 0.0 {
            let after = if gw.grouped {
                (gw.s, gw.a, gw.b)
            } else {
                (0, 0, -1)
            };
            if after != (0, 0, -1) {
                let w = gw.inner_vertex(groups);
                let key = step_key(before, after, links.positions(w));
                if let Some(&e) = maps.lines.get(&(w, key.0, key.1, key.2)) {
                    pe = e;
                }
            }
        } else {
            let here = gw.grip_here(groups);
            if edge_before != NONE && here != NONE {
                let k2 = line_index(groups, here, edge_before);
                if let Some(&e) = strips.get(&(edge_before, k2)) {
                    pe = e;
                }
            }
        }
        if pe != NONE {
            let home = mesh.home;
            if mesh.node_of(2 * pe) == home {
                mesh.slot = k;
                mesh.nodes[home as usize].half_edge = 2 * pe;
                break;
            }
            if mesh.node_of(2 * pe + 1) == home {
                mesh.slot = k;
                mesh.nodes[home as usize].half_edge = 2 * pe + 1;
                break;
            }
        }
    }
    let mut ring = NodeRing::new(mesh, mesh.home);
    let first = ring.idx;
    while ring.idx != 0 {
        ring.back(mesh);
        if ring.idx == first {
            break;
        }
    }
    let start = ring.idx;
    let mut k = ring.idx;
    let mut cur = ring.cur;
    let mut sub = ring.sub;
    loop {
        let mut it = NodeRing {
            cur,
            sub,
            k,
            idx: k,
            ..ring
        };
        let mut gw = if n != 4 {
            Some(GripWalker::new(groups, g, k))
        } else {
            None
        };
        let f = mesh.face_of(cur);
        if f != NONE {
            even_corners(mesh, f);
        }
        let mut assigned = 0;
        for i in 0..2usize {
            let mut value = -1.0;
            let mut mark = false;
            if n == 4 {
                if let (Some(d), Some(kv)) = (walk_direction(k), kv) {
                    value = kv.spans[d][i];
                    if i == 1 {
                        mark = kv.is_marked(d, 1);
                    }
                }
            } else if let Some(gw) = gw.as_mut().filter(|w| w.inner.valid) {
                let step = i == 0 || gw.inner.param != AT_VERTEX || {
                    let w = links.vertex(gw.inner.link);
                    links.positions(w) == 4
                        && links.vertex_record(w).1 != crate::tsm::VertexDirection::Invalid
                };
                if step {
                    gw.step(groups);
                    value = gw.value;
                }
            }
            if it.sub == 0 && it.cur != NONE {
                match it.across(mesh) {
                    Some(next) => it = next,
                    None => break,
                }
                continue;
            }
            let mut blocked = false;
            if let Some(kv) = kv
                && let Some(d) = walk_direction(k)
                && kv.spans[d][1] < 0.0
            {
                blocked = true;
            }
            if assigned < i as i32 {
                blocked = true;
            }
            let flag = if assigned != 0 { Some(mark) } else { None };
            let which = assigned as u8;
            if it.pad == 2 {
                let mut target = it.cur;
                let w = if it.sub == 1 {
                    0
                } else if mesh.face_of(it.cur) == NONE && it.sub < 2 {
                    it.sub + 1
                } else {
                    let p = mesh.prev(it.cur);
                    target = if p == NONE { NONE } else { PatchMesh::twin(p) };
                    0
                };
                let chosen = if w == 0 { target } else { NONE };
                let go = !blocked || {
                    let mut probe = chosen;
                    !mesh.border_run(&mut probe)
                };
                if go {
                    let index = mesh.knot_index(value);
                    mesh.set_run(chosen, index, flag, which);
                }
            } else {
                let (first, w1) = if it.sub < 1 {
                    let x = mesh.next(PatchMesh::twin(it.cur));
                    let w = if mesh.face_of(x) == NONE {
                        it.pad
                    } else {
                        it.sub
                    };
                    (x, w)
                } else {
                    (it.cur, it.sub - 1)
                };
                let (second, w2) = if mesh.face_of(it.cur) == NONE && it.sub < it.pad {
                    (it.cur, it.sub + 1)
                } else {
                    let p = mesh.prev(it.cur);
                    (if p == NONE { NONE } else { PatchMesh::twin(p) }, 0)
                };
                let go = !blocked || {
                    let mut probe = if w2 == 0 { second } else { NONE };
                    !mesh.border_run(&mut probe)
                };
                if go {
                    let index = mesh.knot_index(value);
                    mesh.set_run(if w1 == 0 { first } else { NONE }, index, flag, which);
                    mesh.set_run(if w2 == 0 { second } else { NONE }, index, flag, which);
                }
            }
            assigned += 1;
        }
        k += 1;
        if k >= ring.total() {
            k = 0;
        }
        if mesh.face_of(cur) == NONE && sub < ring.pad {
            sub += 1;
        } else {
            let p = mesh.prev(cur);
            cur = if p == NONE { NONE } else { PatchMesh::twin(p) };
            sub = 0;
        }
        if k == start {
            return;
        }
    }
}

/// Evens out the knot intervals round each corner of patch face `f`
/// whose node has more than three edges: the edges on either side of a
/// border run there take each other's lengths.
fn even_corners(mesh: &mut PatchMesh, f: i32) {
    let h0 = mesh.faces[f as usize];
    let mut h = h0;
    loop {
        let node = mesh.node_of(h);
        if node != NONE && mesh.valence(node) > 3 {
            let s = mesh.nodes[node as usize].half_edge;
            let mut t = s;
            if s != NONE {
                loop {
                    if mesh.face_of(t) == NONE {
                        let mut probe = t;
                        if mesh.border_run(&mut probe) {
                            let mut probe = mesh.prev(t);
                            if mesh.border_run(&mut probe) {
                                break;
                            }
                        }
                        let p = mesh.prev(t);
                        let u = if p == NONE { NONE } else { PatchMesh::twin(p) };
                        let lt = mesh.edges[(t >> 1) as usize].length;
                        let lu = usize::try_from(u >> 1)
                            .ok()
                            .and_then(|i| mesh.edges.get(i))
                            .map_or(0.0, |e| e.length);
                        let it = mesh.knot_index(lt);
                        let iu = if lu.is_nan() {
                            NO_INTERVAL
                        } else {
                            mesh.knot_index(lu)
                        };
                        mesh.set_low_run(t, iu);
                        mesh.set_low_run(u, it);
                        break;
                    }
                    let p = mesh.prev(t);
                    t = if p == NONE { NONE } else { PatchMesh::twin(p) };
                    if t == s || t == NONE {
                        break;
                    }
                }
            }
        }
        h = mesh.next(h);
        if h == h0 || h == NONE {
            break;
        }
    }
}

impl PatchMesh {
    /// Sets the low knot interval index along a run from `h` (see
    /// [`PatchMesh::set_run`]), without touching the marks.
    fn set_low_run(&mut self, h: i32, index: u16) {
        let start = h;
        let mut h = h;
        while h != NONE {
            let pair = (h >> 1) as usize;
            let f = &mut self.edges[pair].flags;
            *f = (*f & 0xffff_8000) | u32::from(index);
            h = if self.face_of(h) == NONE {
                self.next(h)
            } else {
                let p = self.prev(PatchMesh::twin(h));
                if p == NONE { NONE } else { PatchMesh::twin(p) }
            };
            if h == start || h == NONE || self.valence(self.node_of(h)) != 3 {
                return;
            }
        }
    }
}

/// Flags the patch nodes and records the creases held at them: nodes of
/// the irregular vertices `irregular`, nodes on faces that are not
/// four-sided, sharp nodes (more than two creased edges), the two creased
/// edges through a node, the single crease reaching a border node, and
/// for the home node with only one of its own knots marked, which one.
pub(crate) fn mark_nodes(
    mesh: &mut PatchMesh,
    maps: &PatchMaps,
    groups: &Groups<'_>,
    irregular: impl IntoIterator<Item = i32>,
    kv: Option<&KnotVectors>,
) {
    for v in irregular {
        let g = groups.position_grip(v);
        if let Some(&n) = maps.nodes.get(&g) {
            mesh.nodes[n as usize].flags |= NODE_IRREGULAR;
        }
    }
    for f in 0..mesh.faces.len() {
        let h0 = mesh.faces[f];
        let mut count = 0;
        let mut h = h0;
        loop {
            count += 1;
            h = mesh.next(h);
            if h == h0 || h == NONE {
                break;
            }
        }
        if count != 4 {
            let mut h = h0;
            loop {
                let n = mesh.node_of(h);
                if let Some(node) = usize::try_from(n).ok().and_then(|n| mesh.nodes.get_mut(n)) {
                    node.flags |= NODE_NEAR_POLYGON;
                }
                h = mesh.next(h);
                if h == h0 || h == NONE {
                    break;
                }
            }
        }
    }
    for n in 0..mesh.nodes.len() as i32 {
        let ring = NodeRing::new(mesh, n);
        if ring.start == NONE {
            continue;
        }
        let total = ring.total();
        let (mut cur, mut sub, mut idx) = (ring.cur, ring.sub, ring.idx);
        let (mut count, mut first, mut second, mut first_idx) = (0, NONE, NONE, NONE);
        let mut border = false;
        loop {
            if sub == 0 && cur != NONE {
                let pair = cur >> 1;
                if (pair as usize) < mesh.edges.len()
                    && mesh.edges[pair as usize].flags & EDGE_CREASED != 0
                {
                    if count == 0 {
                        count = 1;
                        first = pair;
                        first_idx = idx;
                    } else {
                        if count == 1 {
                            first_idx = NONE;
                            second = pair;
                        }
                        count += 1;
                    }
                }
            } else {
                border = true;
            }
            idx += 1;
            if idx >= total {
                idx = 0;
            }
            if mesh.face_of(cur) == NONE && sub < ring.pad {
                sub += 1;
            } else {
                let p = mesh.prev(cur);
                cur = if p == NONE { NONE } else { PatchMesh::twin(p) };
                sub = 0;
            }
            if idx == ring.k {
                break;
            }
        }
        if first_idx == NONE || !border {
            if count == 2 {
                if mesh.nodes[n as usize].flags & NODE_SHARP == 0 {
                    mesh.creases.insert(n, (first, second));
                }
            } else if count > 2 {
                mesh.nodes[n as usize].flags |= NODE_SHARP;
            }
        } else {
            let target = (first_idx + 2) % 4;
            let mut r = NodeRing {
                cur,
                sub,
                idx,
                ..ring
            };
            let end = r.idx;
            loop {
                if r.idx == target {
                    break;
                }
                r.back(mesh);
                if r.idx == end {
                    break;
                }
            }
            if !(r.sub == 0 && r.cur != NONE) {
                mesh.creases.insert(n, (first, !target));
            }
        }
    }
    let home = mesh.home;
    let node = usize::try_from(home).ok().and_then(|h| mesh.nodes.get(h));
    if node.is_some_and(|n| n.flags & NODE_SHARP != 0) || mesh.creases.contains_key(&home) {
        return;
    }
    if node.is_some_and(|n| n.flags & NODE_IRREGULAR != 0) {
        return;
    }
    if let Some(kv) = kv {
        let v = i32::from(kv.marks[0][1]);
        let u = i32::from(kv.marks[1][1]);
        if v != u {
            mesh.creases.insert(home, (!v, -3 - v));
        }
    }
}

/// Builds the local patch of non-tensor control point `g`: the patch
/// faces round the irregular vertices `irregular` and the other vertices
/// `other` near it, their control points and grip lines, the strips along
/// the surface edges, the faces, the closed border, the knot intervals
/// and the node flags. `None` where the patch cannot be closed.
pub(crate) fn build(
    groups: &Groups<'_>,
    g: i32,
    irregular: &BTreeSet<i32>,
    other: &BTreeSet<i32>,
    kv: Option<&KnotVectors>,
) -> Option<PatchMesh> {
    let links = groups.links();
    let mut mesh = PatchMesh::new(g);
    let v = groups.owner(g);
    if v != NONE {
        mesh.positions = links.positions(v);
    }
    let sets = collect(groups, g, irregular, other);
    let mut maps = PatchMaps::default();
    let mut strips = std::collections::BTreeMap::new();
    let mut face_map = std::collections::BTreeMap::new();
    if sets.faces.is_empty() {
        mesh.push_node(&mut maps, g);
    } else {
        // The vertices whose patch faces are all ones added to close a
        // ring.
        let interior: BTreeSet<i32> = sets
            .vertices
            .iter()
            .copied()
            .filter(|&w| {
                links.ring(w).into_iter().all(|(link, _)| {
                    let f = links.face(link);
                    !sets.faces.contains(&f) || sets.filled.contains(&f)
                })
            })
            .collect();
        add_vertices(&mut mesh, &mut maps, groups, &sets, &interior);
        add_strips(&mut mesh, &mut maps, &mut strips, groups, &sets, &interior);
        add_faces(&mut mesh, &mut maps, &strips, &mut face_map, groups, &sets);
    }
    if !mesh.close_border() {
        return None;
    }
    assign_knots(&mut mesh, &maps, &strips, groups, kv);
    mark_nodes(&mut mesh, &maps, groups, irregular.iter().copied(), kv);
    Some(mesh)
}

impl PatchMesh {
    fn pair_flags(&self, pair: i32) -> Option<u32> {
        usize::try_from(pair)
            .ok()
            .and_then(|p| self.edges.get(p))
            .map(|e| e.flags)
    }

    fn pair_creased(&self, pair: i32) -> bool {
        self.pair_flags(pair).is_some_and(|f| f & EDGE_CREASED != 0)
    }

    /// The knot interval a pair's low (`high` false) or high index names,
    /// `-1` for none.
    fn pair_knot(&self, pair: i32, high: bool) -> f64 {
        let flags = self.pair_flags(pair).unwrap_or(0x7fff_7fff);
        let index = if high {
            (flags >> 16) & 0x7fff
        } else {
            flags & 0x7fff
        };
        if index == u32::from(NO_INTERVAL) {
            -1.0
        } else {
            self.knots.get(index as usize).copied().unwrap_or(-1.0)
        }
    }

    fn pair_length(&self, pair: i32) -> f64 {
        usize::try_from(pair)
            .ok()
            .and_then(|p| self.edges.get(p))
            .map_or(0.0, |e| e.length)
    }

    /// Whether a ring of four spokes has a crease along its current spoke
    /// (on the edge before or after it), unless the spoke's own edge is a
    /// crease ending at a node with a crease record.
    fn crease_at(&self, ring: &NodeRing) -> bool {
        if ring.total() != 4 {
            return false;
        }
        if ring.sub == 0 && ring.cur != NONE {
            let pair = ring.cur >> 1;
            if self.pair_creased(pair) && self.creases.contains_key(&self.node_of(ring.cur)) {
                return false;
            }
        }
        let (pa, pb) = ring.sides(self);
        (pb != NONE && self.pair_creased(pb)) || (pa != NONE && self.pair_creased(pa))
    }

    /// `0` where every edge round a ring from its current spoke on has no
    /// length and, on the border, no knot interval beyond; `-1` otherwise.
    fn zero_ring(&self, mut ring: NodeRing) -> f64 {
        let padded = ring.total() != ring.count;
        if ring.start == NONE {
            return 0.0;
        }
        loop {
            if ring.sub == 0 && ring.cur != NONE {
                let pair = ring.cur >> 1;
                let length = self.pair_length(pair);
                let mut beyond = 0.0;
                if padded {
                    let e = &self.edges[pair as usize];
                    if e.face[0] == NONE || e.face[1] == NONE {
                        beyond = self.pair_knot(pair, false);
                    }
                }
                if length != 0.0 || beyond != 0.0 {
                    return -1.0;
                }
            }
            if ring.forward(self) {
                return 0.0;
            }
        }
    }

    /// The two spans along a ring's current spoke and whether the knot
    /// each ends at is marked: the spoke's edge and the one straight on,
    /// or past the border the knot intervals the edges beside it carry.
    fn spoke_spans(&self, ring: &NodeRing) -> ([(i32, f64); 2], [bool; 2]) {
        let mut spans = [-1.0; 2];
        let mut ids = [NONE; 2];
        let mut marks = [false; 2];
        if ring.cur == NONE {
            return ([(NONE, -1.0); 2], marks);
        }
        marks[0] = self.crease_at(ring);
        let mut it = *ring;
        let mut first = false;
        if it.sub == 0 {
            first = true;
            ids[0] = it.cur;
            spans[0] = self.pair_length(it.cur >> 1);
            let (far, end) = it.across_full(self);
            if end {
                spans[1] = self.zero_ring(far);
                return ([(ids[0], spans[0]), (NONE, spans[1])], marks);
            }
            if far.sub == 0 && far.cur != NONE {
                spans[1] = self.pair_length(far.cur >> 1);
                marks[1] = self.crease_at(&far);
                return ([(ids[0], spans[0]), (far.cur, spans[1])], marks);
            }
            it = far;
        }
        let (pa, pb) = it.sides(self);
        let p = if pb != NONE { pb } else { pa };
        let edge_mark = |pair: i32, high: bool| -> bool {
            self.pair_flags(pair).is_some_and(|f| {
                if high {
                    f >> 31 != 0
                } else {
                    f & EDGE_CREASED != 0
                }
            })
        };
        if first {
            spans[1] = self.pair_knot(p, false);
            if pb != NONE {
                marks[1] = edge_mark(pb, false);
            }
            if !marks[1] && pa != NONE {
                marks[1] = edge_mark(pa, false);
            }
        } else {
            spans[0] = self.pair_knot(p, false);
            if pb != NONE {
                marks[0] = edge_mark(pb, false);
            }
            if !marks[0] && pa != NONE {
                marks[0] = edge_mark(pa, false);
            }
            spans[1] = self.pair_knot(p, true);
            if pb != NONE {
                marks[1] = edge_mark(pb, true);
            }
            if !marks[1] && pa != NONE {
                marks[1] = edge_mark(pa, true);
            }
        }
        ([(ids[0], spans[0]), (ids[1], spans[1])], marks)
    }

    /// The spans and marks along every spoke round the home node, from
    /// its first half-edge `h` taken as spoke `slot`: two per spoke, in
    /// spoke order.
    pub(crate) fn home_spans(&self, h: i32, slot: i32) -> (Vec<(i32, f64)>, Vec<bool>) {
        let mut ring = NodeRing::new(self, self.node_of(h));
        if ring.start == NONE {
            return (Vec::new(), Vec::new());
        }
        ring.seek(self, h);
        let total = ring.total();
        if total == 0 {
            return (Vec::new(), Vec::new());
        }
        ring.k = (ring.k + slot - ring.idx).rem_euclid(total);
        ring.idx = slot;
        let mut spans = vec![(NONE, -1.0); 2 * total as usize];
        let mut marks = vec![false; 2 * total as usize];
        loop {
            let (s, m) = self.spoke_spans(&ring);
            let i = 2 * ring.idx as usize;
            if i + 1 < spans.len() {
                spans[i] = s[0];
                spans[i + 1] = s[1];
                marks[i] = m[0];
                marks[i + 1] = m[1];
            }
            if ring.forward(self) {
                break;
            }
        }
        (spans, marks)
    }
}

impl PatchMesh {
    /// The spokes of a node, from its first half-edge, each the twin of
    /// the one before's previous half-edge.
    fn spokes_back(&self, node: i32) -> Vec<i32> {
        let mut out = Vec::new();
        let Some(h0) = usize::try_from(node)
            .ok()
            .and_then(|n| self.nodes.get(n))
            .map(|n| n.half_edge)
            .filter(|&h| h != NONE)
        else {
            return out;
        };
        let mut h = h0;
        loop {
            out.push(h);
            let p = self.prev(h);
            h = if p == NONE { NONE } else { PatchMesh::twin(p) };
            if h == h0 || h == NONE || out.len() > 2 * self.edges.len() {
                return out;
            }
        }
    }

    /// The half-edges of face `f`, from its first.
    fn face_half_edges(&self, f: i32) -> Vec<i32> {
        let mut out = Vec::new();
        let Some(&h0) = usize::try_from(f).ok().and_then(|f| self.faces.get(f)) else {
            return out;
        };
        let mut h = h0;
        loop {
            out.push(h);
            h = self.next(h);
            if h == h0 || h == NONE || out.len() > 2 * self.edges.len() {
                return out;
            }
        }
    }

    /// Adds `node` to `out` and, through edges of no length, every node
    /// joined to it.
    fn add_zero_joined(&self, node: i32, out: &mut BTreeSet<i32>) {
        out.insert(node);
        for h in self.spokes_back(node) {
            let pair = h >> 1;
            if self.pair_length(pair) != 0.0 {
                continue;
            }
            let e = &self.edges[pair as usize];
            let other = if e.node[0] == node {
                e.node[1]
            } else {
                e.node[0]
            };
            if !out.contains(&other) {
                self.add_zero_joined(other, out);
            }
        }
    }

    /// The irregular nodes and nodes next to a polygon on the faces round
    /// node `home`, with the nodes joined to them by edges of no length.
    pub(crate) fn special_nodes(&self, home: i32) -> BTreeSet<i32> {
        let mut out = BTreeSet::new();
        let Some(h0) = usize::try_from(home)
            .ok()
            .and_then(|n| self.nodes.get(n))
            .map(|n| n.half_edge)
            .filter(|&h| h != NONE)
        else {
            return out;
        };
        let mut h = h0;
        loop {
            let f = self.face_of(h);
            if f != NONE {
                for x in self.face_half_edges(f) {
                    let n = self.node_of(x);
                    let special = usize::try_from(n)
                        .ok()
                        .and_then(|n| self.nodes.get(n))
                        .is_some_and(|node| node.flags & (NODE_IRREGULAR | NODE_NEAR_POLYGON) != 0);
                    if special {
                        self.add_zero_joined(n, &mut out);
                    }
                }
            }
            h = self.next(PatchMesh::twin(h));
            if h == h0 || h == NONE {
                return out;
            }
        }
    }

    /// The faces round the nodes `nodes`.
    pub(crate) fn faces_round(&self, nodes: &BTreeSet<i32>) -> BTreeSet<i32> {
        let mut faces = BTreeSet::new();
        for &n in nodes {
            let Some(h0) = usize::try_from(n)
                .ok()
                .and_then(|n| self.nodes.get(n))
                .map(|n| n.half_edge)
                .filter(|&h| h != NONE)
            else {
                continue;
            };
            let mut h = h0;
            loop {
                let f = self.face_of(h);
                if f != NONE {
                    faces.insert(f);
                }
                h = self.next(PatchMesh::twin(h));
                if h == h0 || h == NONE {
                    break;
                }
            }
        }
        faces
    }

    /// Completes the ring of a four-edge node `home` whose faces are
    /// three of `faces`, or two without an edge between them: every face
    /// round it joins `faces`. Whether any did.
    pub(crate) fn fill_home_ring(&self, home: i32, faces: &mut BTreeSet<i32>) -> bool {
        if self.valence(home) != 4 {
            return false;
        }
        let spokes = self.spokes_back(home);
        let mut count = 0;
        let mut both = false;
        for &h in &spokes {
            if faces.contains(&self.face_of(h)) {
                count += 1;
            }
            let e = &self.edges[(h >> 1) as usize];
            if faces.contains(&e.face[0]) && faces.contains(&e.face[1]) {
                both = true;
            }
        }
        let mut changed = false;
        if count == 3 || (count == 2 && !both) {
            for &h in &spokes {
                let f = self.face_of(h);
                if f != NONE && faces.insert(f) {
                    changed = true;
                }
            }
        }
        changed
    }

    /// A new patch made of the faces `faces` of this one, with the maps
    /// from this patch's faces, edge pairs and nodes to the new one's.
    pub(crate) fn sub_patch(&self, faces: &BTreeSet<i32>) -> SubPatch {
        let mut sub = SubPatch {
            mesh: PatchMesh::new(self.grip),
            faces: std::collections::BTreeMap::new(),
            pairs: std::collections::BTreeMap::new(),
            nodes: std::collections::BTreeMap::new(),
        };
        sub.mesh.positions = self.positions;
        let r = &mut sub.mesh;
        for &f in faces {
            if sub.faces.contains_key(&f) {
                continue;
            }
            let newf = r.faces.len() as i32;
            r.faces.push(NONE);
            sub.faces.insert(f, newf);
            let mut first = NONE;
            let mut last = NONE;
            for h in self.face_half_edges(f) {
                let pair = h >> 1;
                let newp = match sub.pairs.get(&pair) {
                    Some(&p) => p,
                    None => {
                        let p = r.push_edge();
                        sub.pairs.insert(pair, p);
                        r.edges[p as usize].length = self.edges[pair as usize].length;
                        if self.edges[pair as usize].flags & EDGE_CREASED != 0 {
                            r.edges[p as usize].flags |= EDGE_CREASED;
                        }
                        p
                    }
                };
                let nh = if r.edges[newp as usize].face[0] == NONE {
                    2 * newp
                } else {
                    2 * newp + 1
                };
                let n = self.node_of(h);
                let newn = match sub.nodes.get(&n) {
                    Some(&m) => m,
                    None => {
                        let m = r.nodes.len() as i32;
                        r.nodes.push(PatchNode::new());
                        sub.nodes.insert(n, m);
                        r.nodes[m as usize].half_edge = nh;
                        let flags = self.nodes[n as usize].flags;
                        r.nodes[m as usize].flags |=
                            flags & (NODE_IRREGULAR | NODE_NEAR_POLYGON | NODE_SHARP);
                        if let Some(&c) = self.creases.get(&n) {
                            r.creases.insert(m, c);
                        }
                        m
                    }
                };
                r.set_node(nh, newn);
                r.edges[newp as usize].face[(nh & 1) as usize] = newf;
                if last == NONE {
                    r.faces[newf as usize] = nh;
                    first = nh;
                } else {
                    r.set_next(last, nh);
                }
                last = nh;
            }
            if last != NONE {
                r.set_next(last, first);
            }
        }
        r.close_border();
        sub
    }
}

/// A patch cut out of a larger one, with the maps from the larger
/// patch's faces, edge pairs and nodes to its own.
#[derive(Clone, Debug)]
pub(crate) struct SubPatch {
    pub mesh: PatchMesh,
    pub faces: std::collections::BTreeMap<i32, i32>,
    pub pairs: std::collections::BTreeMap<i32, i32>,
    pub nodes: std::collections::BTreeMap<i32, i32>,
}

impl PatchMesh {
    /// Carries the crease records copied into a sub-patch over to its own
    /// edges through `pairs` (larger patch pair to sub-patch pair): a
    /// record with both creased edges in the sub-patch is renamed; with
    /// one, it becomes that edge and the complement of the spoke opposite
    /// it round the node; with none, it goes.
    pub(crate) fn remap_creases(&mut self, pairs: &std::collections::BTreeMap<i32, i32>) {
        for n in 0..self.nodes.len() as i32 {
            let Some(&(lo, hi)) = self.creases.get(&n) else {
                continue;
            };
            let lo_new = if lo >= 0 {
                pairs.get(&lo).copied()
            } else {
                None
            };
            let hi_new = if hi >= 0 {
                pairs.get(&hi).copied()
            } else {
                None
            };
            let one = match (lo_new, hi_new) {
                (Some(a), Some(b)) => {
                    self.creases.insert(n, (a, b));
                    continue;
                }
                (Some(a), None) | (None, Some(a)) => a,
                (None, None) => {
                    self.creases.remove(&n);
                    continue;
                }
            };
            let mut ring = NodeRing::new(self, n);
            let start = ring.idx;
            loop {
                if ring.cur != NONE && ring.cur >> 1 == one && ring.sub == 0 {
                    break;
                }
                ring.back(self);
                if ring.idx == start {
                    break;
                }
            }
            let target = (ring.idx + 2).rem_euclid(4);
            self.creases.insert(n, (one, !target));
        }
    }
}

impl PatchMesh {
    /// Seats a sub-patch's home node on the first even spoke of the larger
    /// patch's home whose edge (`ids`, larger patch half-edges, two per
    /// spoke) carries over through `pairs` to an edge of the home node
    /// here; that spoke becomes the slot.
    pub(crate) fn seat_home(&mut self, ids: &[i32], pairs: &std::collections::BTreeMap<i32, i32>) {
        let home = self.home;
        for (j, &he) in ids.iter().enumerate() {
            if he == NONE || j % 2 != 0 || self.slot != NONE {
                continue;
            }
            let Some(&rp) = pairs.get(&(he >> 1)) else {
                continue;
            };
            let e = &self.edges[rp as usize];
            let h = if e.node[0] == home {
                2 * rp
            } else if e.node[1] == home {
                2 * rp + 1
            } else {
                continue;
            };
            self.slot = (j / 2) as i32;
            self.nodes[home as usize].half_edge = h;
        }
    }
}

impl PatchMesh {
    /// The home ring turned to spoke `j` (it stays where it is when there
    /// is no such spoke).
    fn home_ring_at(&self, j: i32) -> NodeRing {
        let mut ring = NodeRing::new(self, self.home);
        let start = ring.idx;
        loop {
            if ring.idx == j {
                break;
            }
            ring.back(self);
            if ring.idx == start {
                break;
            }
        }
        ring
    }

    /// Span `i` of home spoke `j`, encoded: a patch edge (pair id, `>= 0`)
    /// where the span is an edge of the patch, `-1` for none, otherwise
    /// the complement of the knot interval index, with `0x8000` for a
    /// marked knot.
    pub(crate) fn get_span(&self, j: i32, i: i32) -> i32 {
        let total = NodeRing::new(self, self.home).total();
        if j >= total {
            return !0x7fff;
        }
        let mut ring = self.home_ring_at(j);
        let mut rem = -1;
        if ring.sub == 0 && ring.cur != NONE {
            if i < 1 {
                return ring.cur >> 1;
            }
            let mut real = true;
            let mut t = 0;
            while t < i {
                if rem != -1 {
                    break;
                }
                let (far, end) = ring.across_full(self);
                t += 1;
                if far.cur == NONE || far.sub != 0 {
                    rem = i - t;
                    real = false;
                } else if end {
                    if t == i {
                        let z = self.zero_ring(NodeRing { sub: 0, ..far });
                        if z != -1.0 {
                            if let Some(k) = self.knots.iter().position(|&v| v == 0.0) {
                                return !(k as i32);
                            }
                            return if ring.sub == 0 && ring.cur != NONE {
                                ring.cur >> 1
                            } else {
                                NONE
                            };
                        }
                    }
                    real = false;
                }
                ring = far;
            }
            if real {
                return if ring.sub == 0 && ring.cur != NONE {
                    ring.cur >> 1
                } else {
                    NONE
                };
            }
            if rem < 0 {
                return !0x7fff;
            }
        } else {
            rem = i;
        }
        if ring.pad == 2 {
            if ring.sub == 1 {
                ring.sub = 0;
            } else if self.face_of(ring.cur) == NONE && ring.sub < 2 {
                ring.sub += 1;
            } else {
                let p = self.prev(ring.cur);
                ring.cur = if p == NONE { NONE } else { PatchMesh::twin(p) };
                ring.sub = 0;
            }
        } else if self.face_of(ring.cur) == NONE && ring.sub < ring.pad {
            ring.sub += 1;
        } else {
            let p = self.prev(ring.cur);
            ring.cur = if p == NONE { NONE } else { PatchMesh::twin(p) };
            ring.sub = 0;
        }
        let p = if ring.sub == 0 && ring.cur != NONE {
            ring.cur >> 1
        } else {
            NONE
        };
        let flags = self.pair_flags(p).unwrap_or(0x7fff_7fff);
        let (index, mark) = if rem < 1 {
            (flags & 0x7fff, flags & EDGE_CREASED != 0)
        } else {
            ((flags >> 16) & 0x7fff, flags >> 31 != 0)
        };
        !((index | if mark { 0x8000 } else { 0 }) as i32)
    }

    /// Sets span `i` of home spoke `j` (index `2j + i`) to the encoded
    /// knot interval `enc` (see [`PatchMesh::get_span`]): on the border
    /// edges beside the span where it is an edge of the patch, otherwise
    /// as the knot interval beyond the border.
    pub(crate) fn set_span(&mut self, index: i32, enc: i32) {
        let (j, i) = (index / 2, index % 2);
        let total = NodeRing::new(self, self.home).total();
        if j >= total {
            return;
        }
        let mut ring = self.home_ring_at(j);
        let mut t = 0;
        while ring.sub == 0 && ring.cur != NONE {
            if t >= i {
                let idx = if enc < 0 {
                    (!enc & 0x7fff) as u16
                } else {
                    NO_INTERVAL
                };
                let a = self.next(PatchMesh::twin(ring.cur));
                let sa = if self.face_of(a) == NONE { ring.pad } else { 0 };
                let skip_b = self.face_of(ring.cur) == NONE && ring.pad > 0;
                let border = |m: &PatchMesh, h: i32| {
                    let e = &m.edges[(h >> 1) as usize];
                    e.face[0] == NONE || e.face[1] == NONE
                };
                if sa == 0 && a != NONE && border(self, a) {
                    self.set_run(a, idx, None, 0);
                }
                if skip_b {
                    return;
                }
                let p = self.prev(ring.cur);
                let b = if p == NONE { NONE } else { PatchMesh::twin(p) };
                if b != NONE && border(self, b) {
                    self.set_run(b, idx, None, 0);
                }
                return;
            }
            let (far, end) = ring.across_full(self);
            t += 1;
            if end {
                return;
            }
            ring = far;
        }
        let rem = i - t;
        if rem >= 2 || enc >= 0 {
            return;
        }
        let idx = (!enc & 0x7fff) as u16;
        let mark = if rem > 0 {
            Some((!enc >> 15) & 1 != 0)
        } else {
            None
        };
        let which = rem as u8;
        if ring.pad == 2 {
            let chosen = if ring.sub == 1 {
                ring.cur
            } else if self.face_of(ring.cur) == NONE && ring.sub < 2 {
                NONE
            } else {
                let p = self.prev(ring.cur);
                if p == NONE { NONE } else { PatchMesh::twin(p) }
            };
            self.set_run(chosen, idx, mark, which);
            return;
        }
        let (y, w2) = if self.face_of(ring.cur) == NONE && ring.sub < ring.pad {
            (ring.cur, ring.sub + 1)
        } else {
            let p = self.prev(ring.cur);
            (if p == NONE { NONE } else { PatchMesh::twin(p) }, 0)
        };
        let (x, w1) = if ring.sub < 1 {
            let x = self.next(PatchMesh::twin(ring.cur));
            (
                x,
                if self.face_of(x) == NONE {
                    ring.pad
                } else {
                    ring.sub
                },
            )
        } else {
            (ring.cur, ring.sub - 1)
        };
        self.set_run(if w2 == 0 { y } else { NONE }, idx, mark, which);
        self.set_run(if w1 == 0 { x } else { NONE }, idx, mark, which);
    }

    /// Appends a knot interval and encodes it (see
    /// [`PatchMesh::get_span`]); a negative one is no interval.
    fn encode_new(&mut self, value: f64, mark: bool) -> i32 {
        let m = if mark { 0x8000 } else { 0 };
        if value < 0.0 {
            return !(0x7fff + m);
        }
        self.knots.push(value);
        !(((self.knots.len() - 1) as i32 & 0xffff) | m)
    }

    /// Sets span `i` of home spoke `j` to knot interval `value`, marked
    /// per `mark` (`-1` keeps an existing mark): a span with no interval
    /// yet or an unmarked one gets a new entry; a marked one keeps its
    /// interval when it is the same.
    pub(crate) fn set_span_value(&mut self, j: i32, i: i32, value: f64, mark: i32) {
        let e = self.get_span(j, i);
        let enc = if e < 0 && (e as u32 & 0x8000_0000 != 0) && {
            let u = e as u32;
            u < 0x8000_0000 || (!u & 0x7fff) == 0x7fff
        } {
            self.encode_new(value, mark == 1)
        } else if (e as u32) >= 0x8000_0000 && (!(e as u32) & 0x7fff) != 0x7fff {
            let old = !(e as u32);
            let keep = if mark != -1 {
                mark != 0
            } else {
                (old >> 15) & 1 != 0
            };
            if self.knots.get((old & 0x7fff) as usize) == Some(&value) {
                return;
            }
            self.encode_new(value, keep)
        } else {
            !(self.knot_index(value) as i32)
        };
        self.set_span(2 * j + i, enc);
    }
}

impl PatchMesh {
    /// Whether a border run (see [`PatchMesh::border_run`]) starts beside
    /// a ring's current spoke: from the edge after an empty spoke (before
    /// it on the last of two empty spokes), or for a real spoke from the
    /// edge before it or, unless the spoke is the border, after it.
    fn border_run_at(&self, ring: &NodeRing) -> bool {
        if ring.sub != 0 || ring.cur == NONE {
            let mut r = *ring;
            if ring.pad != 1 && ring.sub != 1 {
                r.forward(self);
            } else if r.sub < 1 {
                r.cur = self.next(PatchMesh::twin(r.cur));
                if self.face_of(r.cur) == NONE {
                    r.sub = r.pad;
                }
            } else {
                r.sub -= 1;
            }
            let mut h = if r.sub == 0 { r.cur } else { NONE };
            return self.border_run(&mut h);
        }
        let a = self.next(PatchMesh::twin(ring.cur));
        let sa = if self.face_of(a) == NONE { ring.pad } else { 0 };
        let skip_b = self.face_of(ring.cur) == NONE && ring.pad > 0;
        if sa == 0 && a != NONE {
            let mut h = a;
            if self.border_run(&mut h) {
                return true;
            }
        }
        if skip_b {
            return false;
        }
        let p = self.prev(ring.cur);
        let mut b = if p == NONE { NONE } else { PatchMesh::twin(p) };
        b != NONE && self.border_run(&mut b)
    }
}

impl PatchMesh {
    fn pair_on_border(&self, pair: i32) -> bool {
        usize::try_from(pair)
            .ok()
            .and_then(|p| self.edges.get(p))
            .is_some_and(|e| e.face[0] == NONE || e.face[1] == NONE)
    }

    /// Brings a sub-patch's home spans in line with the larger patch's
    /// (`spans`, `marks`: two per spoke, see [`PatchMesh::home_spans`]):
    /// seats the home node, then along each spoke gives the border edges
    /// the larger patch's spans where the sub-patch stops short of them.
    pub(crate) fn fix_home_spans(
        &mut self,
        pairs: &std::collections::BTreeMap<i32, i32>,
        spans: &[(i32, f64)],
        marks: &[bool],
    ) {
        let ids: Vec<i32> = spans.iter().map(|s| s.0).collect();
        self.seat_home(&ids, pairs);
        let mut ring = NodeRing::new(self, self.home);
        let first = ring.idx;
        while ring.idx != 0 {
            ring.back(self);
            if ring.idx == first {
                break;
            }
        }
        let total = ring.total();
        let mut s = 0;
        while s < total {
            let at = |k: usize| spans.get(k).map_or(-1.0, |v| v.1);
            let d0 = at(2 * s as usize);
            let d1 = at(2 * s as usize + 1);
            let mark = i32::from(marks.get(2 * s as usize + 1).copied().unwrap_or(false));
            if ring.sub == 0 && ring.cur != NONE {
                let pair = ring.cur >> 1;
                if ring.count > 3 && self.pair_on_border(pair) && !self.border_run_at(&ring) {
                    let length = self.pair_length(pair);
                    self.set_span_value(s, 0, length, -1);
                }
                let (far, end) = ring.across_full(self);
                if !end {
                    let mut tail = far.sub != 0 || far.cur == NONE;
                    if tail {
                        if !self.border_run_at(&far) {
                            self.set_span_value(s, 1, d1, 0);
                            tail = false;
                        } else {
                            tail = far.sub == 0;
                        }
                    } else {
                        tail = true;
                    }
                    if tail
                        && far.cur != NONE
                        && far.count > 3
                        && self.pair_on_border(far.cur >> 1)
                        && !self.border_run_at(&far)
                    {
                        self.set_span_value(s, 1, d1, -1);
                    }
                }
            } else if d0 >= 0.0 || d1 >= 0.0 {
                let e = self.get_span(s, 0);
                if e < 0 {
                    let idx = (!e) & 0x7fff;
                    if idx == 0x7fff || self.knots.get(idx as usize) != Some(&d0) {
                        let enc = self.encode_new(d0, false);
                        self.set_span(2 * s, enc);
                    }
                } else {
                    let enc = !(self.knot_index(d0) as i32);
                    self.set_span(2 * s, enc);
                }
                self.set_span_value(s, 1, d1, mark);
            }
            s += 1;
            ring.forward(self);
        }
    }
}

/// The record of a non-tensor control point: its spoke count, its knot
/// vectors where it has four spokes, and the sub-patch its blend is
/// evaluated on, with the knot interval across each sub-patch half-edge.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct NonTensorRecord {
    pub spokes: i32,
    pub kv: Option<KnotVectors>,
    pub patch: Option<PatchMesh>,
    pub intervals: std::collections::BTreeMap<i32, f64>,
}

/// What filling a non-tensor control point's record from its patch gives.
#[derive(Clone, Debug)]
pub(crate) enum NonTensorFill {
    /// The patch has no seated home spoke: the record keeps its knot
    /// vectors.
    Unseated,
    /// The home node carries no weight: the record is cleared.
    Cleared,
    /// The record's spoke count, knot vectors and sub-patch.
    Filled(Box<NonTensorRecord>),
}

/// Builds the record of the function of node `node_of(h)` of the patch
/// `q`, its half-edge `h` taken as spoke `slot`.
pub(crate) fn non_tensor_record(q: &PatchMesh, h: i32, slot: i32) -> NonTensorFill {
    if slot < 0 {
        return NonTensorFill::Unseated;
    }
    let home = q.node_of(h);
    let value = usize::try_from(home)
        .ok()
        .and_then(|n| q.nodes.get(n))
        .map_or(0.0, |n| n.value);
    if value == 0.0 {
        return NonTensorFill::Cleared;
    }
    let (spans, marks) = q.home_spans(h, slot);
    let spokes = (spans.len() / 2) as i32;
    let kv = if spokes == 4 {
        KnotVectors::from_spokes(&spans.iter().map(|s| s.1).collect::<Vec<_>>(), &marks)
    } else {
        None
    };
    let mut record = NonTensorRecord {
        spokes,
        kv,
        patch: None,
        intervals: std::collections::BTreeMap::new(),
    };
    let special = q.special_nodes(home);
    if special.is_empty() {
        return NonTensorFill::Filled(Box::new(record));
    }
    let mut faces = q.faces_round(&special);
    q.fill_home_ring(home, &mut faces);
    let mut sub = q.sub_patch(&faces);
    for &f in &faces {
        let newf = sub.faces[&f];
        for h in q.face_half_edges(f) {
            let pair = h >> 1;
            let newp = sub.pairs[&pair];
            let nh = if sub.mesh.edges[newp as usize].face[0] == newf {
                2 * newp
            } else {
                2 * newp + 1
            };
            if q.node_of(h) == home {
                let r = sub.nodes[&home];
                sub.mesh.home = r;
                sub.mesh.nodes[r as usize].value = 1.0;
            }
            let t = if q.edges[pair as usize].face[0] == f {
                2 * pair + 1
            } else {
                2 * pair
            };
            let value = if q.face_of(t) == NONE {
                q.pair_knot(pair, false)
            } else {
                q.pair_length(q.next(t) >> 1)
            };
            record.intervals.insert(PatchMesh::twin(nh), value);
        }
    }
    sub.mesh.fix_home_spans(&sub.pairs, &spans, &marks);
    sub.mesh.remap_creases(&sub.pairs);
    record.patch = Some(sub.mesh);
    NonTensorFill::Filled(Box::new(record))
}

impl PatchMesh {
    /// The length of span `i` of home spoke `j`: the patch edge's length,
    /// or the knot interval beyond the border, `-1` for none.
    pub(crate) fn span_value(&self, j: i32, i: i32) -> f64 {
        let e = self.get_span(j, i);
        if e >= 0 {
            return self.pair_length(e);
        }
        let idx = (!e) & 0x7fff;
        if idx == 0x7fff {
            return -1.0;
        }
        self.knots.get(idx as usize).copied().unwrap_or(-1.0)
    }
}

/// A home span of a non-tensor patch the surface no longer agrees with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct SpanDifference {
    /// The home spoke.
    pub spoke: i32,
    /// The span along it (0 or 1).
    pub span: i32,
    /// The span the patch holds.
    pub patch: f64,
    /// The span the surface walk found.
    pub surface: f64,
    /// Whether the surface walk could go no further.
    pub ended: bool,
}

impl PatchMesh {
    /// The ring directions round a grip: its vertex's ring positions for a
    /// position grip, four for any other.
    fn grip_ring(groups: &Groups<'_>, grip: i32) -> i32 {
        if groups.is_position(grip) {
            groups.links().positions(groups.owner(grip))
        } else {
            4
        }
    }

    /// Whether the patch still sits on the surface: a walk out from the
    /// home node over every spoke of every node reached, stepping a grip
    /// walker on the surface alongside, finds a grip at the end of each
    /// spoke; a zero-length spoke keeps to the grip's group and any other
    /// spoke is as long as the surface step, within `tol`.
    pub(crate) fn matches_surface(&self, groups: &Groups<'_>, tol: f64) -> bool {
        let twin_of = |h: i32| if h == NONE { NONE } else { PatchMesh::twin(h) };
        let start = usize::try_from(self.home)
            .ok()
            .and_then(|n| self.nodes.get(n))
            .map_or(NONE, |n| n.half_edge);
        let mut queue = std::collections::VecDeque::new();
        queue.push_back((self.grip, start, self.slot));
        let mut seen = BTreeSet::new();
        while let Some((grip, h, dir)) = queue.pop_front() {
            let n = Self::grip_ring(groups, grip);
            let step = |d: i32, by: i32| if n == 0 { 0 } else { (d + by).rem_euclid(n) };
            // Find `h` in its node's ring.
            let node = self.node_of(h);
            let first = usize::try_from(node)
                .ok()
                .and_then(|n| self.nodes.get(n))
                .map_or(NONE, |n| n.half_edge);
            let mut cur = first;
            while cur != h {
                cur = self.next(twin_of(cur));
                if cur == first {
                    break;
                }
            }
            // Back to the first spoke of its fan.
            let mut d = dir;
            if self.face_of(cur) != NONE {
                loop {
                    cur = twin_of(self.prev(cur));
                    d = step(d, 1);
                    if self.face_of(cur) == NONE || d == dir {
                        break;
                    }
                }
            }
            let fan = d;
            loop {
                let pair = if cur == NONE { NONE } else { cur >> 1 };
                if seen.insert(pair + 1) {
                    let length = self.pair_length(pair);
                    let mut w = GripWalker::new(groups, grip, d);
                    if length != 0.0 && w.inner.turn != 0 {
                        return false;
                    }
                    w.step(groups);
                    let next = w.grip_here(groups);
                    let fits = if length == 0.0 {
                        w.value == 0.0
                    } else {
                        let gap = w.value - length;
                        gap <= tol && -tol <= gap
                    };
                    if next == NONE || !fits {
                        return false;
                    }
                    let along = w.direction(groups, 2);
                    queue.push_back((next, twin_of(cur), along));
                }
                cur = self.next(twin_of(cur));
                d = step(d, -1);
                if self.face_of(cur) == NONE || d == fan {
                    break;
                }
            }
        }
        true
    }

    /// The home spans the surface walk from the patch's grip no longer
    /// agrees with, at most one per spoke; `true` when there are none.
    /// Where the grip's ring has another number of directions than the
    /// patch, `false` with nothing listed.
    pub(crate) fn span_differences(
        &self,
        groups: &Groups<'_>,
        tol: f64,
        out: &mut Vec<SpanDifference>,
    ) -> bool {
        let n = Self::grip_ring(groups, self.grip);
        if n != self.positions {
            return false;
        }
        let mut all = true;
        for j in 0..n {
            let mut w = GripWalker::new(groups, self.grip, j);
            for i in 0..2 {
                let d = self.span_value(j, i);
                let marked_empty = i > 0
                    && self.positions == 4
                    && self.get_span(j, i) < 0
                    && (!self.get_span(j, i)) >> 15 & 1 != 0;
                if marked_empty || !w.inner.valid {
                    break;
                }
                w.step(groups);
                let gap = d - w.value;
                if 0.0 <= d && 0.0 <= w.value && (tol < gap || (gap <= -tol && -tol != gap)) {
                    out.push(SpanDifference {
                        spoke: j,
                        span: i,
                        patch: d,
                        surface: w.value,
                        ended: !w.inner.valid,
                    });
                    all = false;
                    break;
                }
            }
        }
        all
    }
}

#[path = "subdivide.rs"]
pub(crate) mod subdivide;
