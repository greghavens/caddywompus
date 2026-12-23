//! The local patch behind a non-tensor control point's blend: the faces
//! round the extraordinary points near it, grown to whole rings where a
//! vertex is boxed in, with their vertices and edges.

use std::collections::BTreeSet;

use crate::face_frame::FaceFrame;
use crate::grip_walker::Groups;
use crate::repair::{has_many_knot_edges, is_creased, is_fully_clamped, is_sharp};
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
        if let Some(Some((first, _))) = links.surface().edges.get(edge as usize).copied() {
            if faces.contains(&links.face(first)) && faces.contains(&links.face(links.opp(first))) {
                both = true;
            }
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

/// One edge of the patch mesh, as a pair of half-edges: half-edge `h` is
/// side `h & 1` of pair `h >> 1`, and its twin is `h ^ 1`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PatchEdge {
    pub length: f64,
    pub face: [i32; 2],
    pub next: [i32; 2],
    pub node: [i32; 2],
    pub extra: [i32; 2],
    pub flags: u32,
}

impl PatchEdge {
    fn new() -> Self {
        Self {
            length: 0.0,
            face: [NONE; 2],
            next: [NONE; 2],
            node: [NONE; 2],
            extra: [NONE; 2],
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

    fn set_next(&mut self, h: i32, to: i32) {
        if let Some((p, s)) = self.side(h) {
            self.edges[p].next[s] = to;
        }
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
                    mesh.edges[p].node[s] = node;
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
