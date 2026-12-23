//! The repairs a surface gets before it joins a document: border edges are
//! creased, edges and vertices whose knots are multiple are creased, and a
//! vertex keeps its crease mark only while it is the corner of a lone face.
//!
//! Every step walks its entities in ascending record order on the mesh as
//! the previous step left it.

use crate::cage::Cage;
use crate::grip_walker::Groups;
use crate::tsm::{TsmSurface, encode_cage};
use crate::walker::Links;

/// The slots of the live edges, ascending by record.
fn edges_by_record(cage: &Cage) -> Vec<(i32, u32)> {
    let mut out: Vec<(i32, u32)> = cage
        .edges()
        .map(|e| (e.record() as i32, e.id().index()))
        .collect();
    out.sort_unstable();
    out
}

/// The slots of the live vertices, ascending by record.
fn vertices_by_record(cage: &Cage) -> Vec<(i32, u32)> {
    let mut out: Vec<(i32, u32)> = cage
        .vertices()
        .map(|v| (v.record() as i32, v.id().index()))
        .collect();
    out.sort_unstable();
    out
}

/// The links leaving a vertex, from its own link round by `opp(prev)`.
fn links_leaving(links: &Links<'_>, vertex: i32) -> Vec<i32> {
    let (first, _) = links.vertex_record(vertex);
    if first < 0 {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut link = first;
    loop {
        out.push(link);
        link = links.opp(links.prev(link));
        if link == first || out.len() > links.surface().links.len() {
            return out;
        }
    }
}

/// Whether a vertex is the corner of a lone face: it has a border link and
/// exactly one faced link, which carries no virtual positions.
pub(crate) fn is_lone_corner(links: &Links<'_>, vertex: i32) -> bool {
    let mut border = false;
    let mut faced = 0;
    for link in links_leaving(links, vertex) {
        if links.face(link) == -1 {
            border = true;
        } else {
            faced += 1;
            if faced > 1 || links.turn_flags(link) != 0 {
                return false;
            }
        }
    }
    border
}

/// The number of grip rows across ring position `p` of a vertex, a
/// clamped border edge counting its own row: at a real link the rows on
/// both sides of the link less the shared one, plus one where the link's
/// edge ends clamped (end condition 0) and the faced side has no extra
/// row; at a virtual position the rows across the position's line.
pub(crate) fn rows_across(groups: &Groups<'_>, vertex: i32, p: i32) -> i32 {
    let links = groups.links();
    if links.vertex_record(vertex).0 < 0 {
        return 1;
    }
    let n = links.positions(vertex);
    if let Some(&(link, _)) = links.ring(vertex).iter().find(|&&(_, q)| q == p) {
        let a = (p - 1).rem_euclid(n);
        let b = (p + 1).rem_euclid(n);
        let r = groups.line_count(vertex, a) + groups.line_count(vertex, b) - 1;
        let edge = links.edge(link);
        if links.surface().end_condition_records.get(&edge) == Some(&0.0) {
            let side = if links.face(link) != -1 { a } else { b };
            return if groups.line_count(vertex, side) == 1 {
                r + 1
            } else {
                r
            };
        }
        return r;
    }
    let mut c = groups.cross_count(vertex, p);
    let q = (p - 1).rem_euclid(n.max(1));
    if groups.cross_count(vertex, q) == groups.line_count(vertex, p) {
        c += groups.line_count(vertex, q) - 1;
    }
    c
}

/// Whether an edge carries multiple knots: at least three grip rows across
/// it at both ends.
fn is_multi_knot(groups: &Groups<'_>, edge: i32) -> bool {
    let links = groups.links();
    let Some(Some((first, _))) = usize::try_from(edge)
        .ok()
        .and_then(|e| links.surface().edges.get(e).copied())
    else {
        return false;
    };
    let other = links.opp(first);
    let at = |link: i32| rows_across(groups, links.vertex(link), links.ring_position(link));
    at(first) >= 3 && at(other) >= 3
}

/// Creases every border edge, ascending by record.
fn crease_border_edges(cage: &mut Cage) {
    for (_, slot) in edges_by_record(cage) {
        let border = cage.raw_edge(slot).expect("live edge").faces().len() < 2;
        if border && !cage.raw_edge(slot).expect("live edge").is_creased() {
            cage.set_edge_creased(slot, true);
        }
    }
}

/// Creases the edges that carry multiple knots, then the vertices with
/// extra grips all of whose edges carry multiple knots or are creased.
fn crease_multiple_knots(cage: &mut Cage, meta: &TsmSurface) {
    for (record, slot) in edges_by_record(cage) {
        let surface = encode_cage(cage, meta);
        let groups = Groups::new(&surface);
        if is_multi_knot(&groups, record) && !cage.raw_edge(slot).expect("live").is_creased() {
            cage.set_edge_creased(slot, true);
        }
    }
    for (record, slot) in vertices_by_record(cage) {
        let surface = encode_cage(cage, meta);
        let groups = Groups::new(&surface);
        if !groups.has_group(record) {
            continue;
        }
        let edges: Vec<i32> = cage
            .raw_vertex(slot)
            .expect("live vertex")
            .edges()
            .iter()
            .map(|e| cage.raw_edge(e.index()).expect("live edge").record() as i32)
            .collect();
        let all = edges.iter().all(|&e| {
            is_multi_knot(&groups, e)
                || cage
                    .edges()
                    .find(|x| x.record() as i32 == e)
                    .is_some_and(|x| x.is_creased())
        });
        if all && !cage.raw_vertex(slot).expect("live").is_sharp() {
            cage.set_vertex_sharp(slot, true);
        }
    }
}

/// Drops the crease mark of every sharp vertex that is no longer the
/// corner of a lone face.
fn unsharp_inner_corners(cage: &mut Cage, meta: &TsmSurface) {
    for (record, slot) in vertices_by_record(cage) {
        if !cage.raw_vertex(slot).expect("live vertex").is_sharp() {
            continue;
        }
        let surface = encode_cage(cage, meta);
        if !is_lone_corner(&Links::new(&surface), record) {
            cage.set_vertex_sharp(slot, false);
        }
    }
}

/// The repairs before a surface joins a document, on a surface whose end
/// conditions crease its borders.
pub(crate) fn prepare(cage: &mut Cage, meta: &TsmSurface) {
    if meta.end_conditions != 2 {
        return;
    }
    crease_border_edges(cage);
    crease_multiple_knots(cage, meta);
    unsharp_inner_corners(cage, meta);
}
