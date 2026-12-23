//! The repairs a surface gets before it joins a document: border edges are
//! creased, edges and vertices whose knots are multiple are creased, and a
//! vertex keeps its crease mark only while it is the corner of a lone face.
//!
//! Every step walks its entities in ascending record order on the mesh as
//! the previous step left it.

use crate::cage::Cage;
use crate::error::TsplineError;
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
pub(crate) fn prepare(cage: &mut Cage, meta: &TsmSurface) -> Result<(), TsplineError> {
    if meta.end_conditions != 2 {
        return Ok(());
    }
    crease_border_edges(cage);
    crease_multiple_knots(cage, meta);
    unsharp_inner_corners(cage, meta);
    clamp_ends(cage, meta)
}

/// Whether an edge carries the crease mark.
pub(crate) fn is_creased(surface: &TsmSurface, edge: i32) -> bool {
    surface
        .creases
        .as_ref()
        .is_some_and(|c| c.edges.binary_search(&edge).is_ok())
}

/// Whether a vertex carries the crease mark.
pub(crate) fn is_sharp(surface: &TsmSurface, vertex: i32) -> bool {
    surface
        .creases
        .as_ref()
        .is_some_and(|c| c.vertices.binary_search(&vertex).is_ok())
}

/// Whether both links of an edge look onto faces.
fn is_interior(links: &Links<'_>, edge: i32) -> bool {
    let Some(Some((first, _))) = usize::try_from(edge)
        .ok()
        .and_then(|e| links.surface().edges.get(e).copied())
    else {
        return false;
    };
    links.face(first) != -1 && links.face(links.opp(first)) != -1
}

/// Whether an edge carries multiple knots or the crease mark.
fn is_knot_edge(groups: &Groups<'_>, edge: i32) -> bool {
    is_multi_knot(groups, edge) || is_creased(groups.links().surface(), edge)
}

/// Every ring position of a vertex with the link standing on it: each
/// link's own position, then its virtual positions (`sub` 1 and up).
fn positions_of(links: &Links<'_>, vertex: i32) -> Vec<(i32, i32, i32)> {
    let n = links.positions(vertex);
    let mut out = Vec::new();
    if n == 0 {
        return out;
    }
    for (link, p) in links.ring(vertex) {
        for sub in 0..=links.turn_flags(link) {
            out.push((link, sub, (p + sub).rem_euclid(n)));
        }
    }
    out
}

/// Whether a vertex has four ring positions and a direction.
fn is_four_way(links: &Links<'_>, vertex: i32) -> bool {
    links.positions(vertex) == 4
        && links.vertex_record(vertex).1 != crate::tsm::VertexDirection::Invalid
}

/// Whether a vertex's border is fully clamped: it has extra grips, no
/// edge of its ring ends other than clamped, and every position that
/// looks onto a face has a row of extra grips.
pub(crate) fn is_fully_clamped(groups: &Groups<'_>, vertex: i32) -> bool {
    let links = groups.links();
    if links.vertex_record(vertex).1 == crate::tsm::VertexDirection::Invalid
        || !groups.has_group(vertex)
    {
        return false;
    }
    for (link, sub, p) in positions_of(links, vertex) {
        if sub == 0 {
            let edge = links.edge(link);
            if links
                .surface()
                .end_condition_records
                .get(&edge)
                .is_some_and(|&c| c != 0.0)
            {
                return false;
            }
        }
        if (sub == 0 || links.face(link) != -1) && groups.line_count(vertex, p) < 2 {
            return false;
        }
    }
    true
}

/// Whether a vertex breaks the regular grid a clamped border needs: it
/// is not four-way, or the creases and multiple knots round it do not
/// pair up across it.
pub(crate) fn is_clamp_irregular(groups: &Groups<'_>, vertex: i32) -> bool {
    let links = groups.links();
    let surface = links.surface();
    if !is_four_way(links, vertex) {
        return true;
    }
    if is_fully_clamped(groups, vertex) {
        return false;
    }
    if is_sharp(surface, vertex) {
        let ring = links.ring(vertex);
        let Some(i) = ring.iter().position(|&(l, _)| links.face(l) == -1) else {
            return true;
        };
        let link = ring[i].0;
        if links.turn_flags(link) != 2 {
            return true;
        }
        let first = links.edge(link);
        let second = links.edge(ring[(i + 1) % ring.len()].0);
        if !is_knot_edge(groups, first) && is_interior(links, first) {
            return true;
        }
        if is_knot_edge(groups, second) {
            return false;
        }
        return is_interior(links, second);
    }
    let mut marks = [-1i32; 4];
    let mut marked = false;
    for (link, sub, p) in positions_of(links, vertex) {
        let p = p as usize % 4;
        if sub == 0 {
            if groups.has_group(vertex) {
                let n = links.positions(vertex);
                let mut rows = groups.cross_count(vertex, p as i32);
                let q = (p as i32 - 1).rem_euclid(n);
                if groups.cross_count(vertex, q) == groups.line_count(vertex, p as i32) {
                    rows += groups.line_count(vertex, q) - 1;
                }
                if rows > 2 {
                    marks[p] = 1;
                    continue;
                }
            }
            let edge = links.edge(link);
            if !is_creased(surface, edge) && is_interior(links, edge) {
                marks[p] = 0;
                continue;
            }
            marked = true;
            marks[p] = 1;
        } else if links.face(link) != -1 {
            marks[p] = 0;
        }
    }
    if !marked || marks == [0; 4] {
        return false;
    }
    if marks.iter().sum::<i32>() == 0 {
        return !groups.has_group(vertex);
    }
    let across = |a: i32| a != 2 && a > 0;
    across(marks[0] + marks[2]) || across(marks[1] + marks[3])
}

/// Whether a vertex stays out of border clamping: a face round it is not
/// four-sided, or it breaks the regular grid.
fn skips_clamping(groups: &Groups<'_>, vertex: i32) -> bool {
    let links = groups.links();
    for (link, _) in links.ring(vertex) {
        let face = links.face(link);
        if face != -1
            && crate::face_frame::FaceFrame::new(links.surface(), face as usize)
                .is_some_and(|f| f.sides != 4)
        {
            return true;
        }
    }
    is_clamp_irregular(groups, vertex)
}

/// Whether a vertex is marked for clamping: fully clamped already, sharp,
/// or with more than two creased or multiple-knot edges round it.
fn is_clamp_corner(groups: &Groups<'_>, vertex: i32) -> bool {
    let links = groups.links();
    is_fully_clamped(groups, vertex)
        || is_sharp(links.surface(), vertex)
        || has_many_knot_edges(groups, vertex)
}

/// Whether more than two creased or multiple-knot edges meet at a vertex.
pub(crate) fn has_many_knot_edges(groups: &Groups<'_>, vertex: i32) -> bool {
    let links = groups.links();
    links
        .ring(vertex)
        .iter()
        .filter(|&&(l, _)| is_knot_edge(groups, links.edge(l)))
        .count()
        > 2
}

/// Clamps the border at one link: on each side of the link's ring
/// position (before, then after) that looks onto a face, the vertex gets
/// grip rows until two grips stand along it, or, with `full` unset, until
/// one does. Returns whether anything changed.
fn clamp_link(
    cage: &mut Cage,
    meta: &TsmSurface,
    link: i32,
    full: bool,
) -> Result<bool, TsplineError> {
    let mut changed = false;
    let (vertex, p) = {
        let surface = encode_cage(cage, meta);
        let links = Links::new(&surface);
        (links.vertex(link), links.ring_position(link))
    };
    for side in [-1, 1] {
        let surface = encode_cage(cage, meta);
        let groups = Groups::new(&surface);
        let links = groups.links();
        if links.vertex_record(vertex).1 == crate::tsm::VertexDirection::Invalid {
            return Ok(changed);
        }
        let n = links.positions(vertex);
        let q = (p + side).rem_euclid(n.max(1));
        let standing = positions_of(links, vertex)
            .into_iter()
            .find(|&(_, _, at)| at == q);
        let Some((at, sub, _)) = standing else {
            continue;
        };
        if sub != 0 && links.face(at) == -1 {
            continue;
        }
        let target = if full { 1 } else { 0 };
        let count = target - groups.line_count(vertex, q) + 1;
        if count < 0 {
            return Err(TsplineError::status(
                "the border could not be clamped: a vertex has more grip rows than a clamped border keeps",
            ));
        }
        if count > 0 {
            crate::grip_rows::grow_rows(cage, meta, vertex, q, count)?;
            changed = true;
        }
    }
    Ok(changed)
}

/// Clamps the border at both links of an edge, the first link's first.
fn clamp_edge(
    cage: &mut Cage,
    meta: &TsmSurface,
    edge: i32,
    full: bool,
) -> Result<(), TsplineError> {
    let (first, other) = {
        let surface = encode_cage(cage, meta);
        let Some(Some((first, _))) = surface.edges.get(edge as usize).copied() else {
            return Ok(());
        };
        (first, Links::new(&surface).opp(first))
    };
    clamp_link(cage, meta, first, full)?;
    clamp_link(cage, meta, other, full)?;
    Ok(())
}

/// The link of a four-way vertex with exactly one creased edge that runs
/// opposite that edge, `None` otherwise.
fn opposite_of_lone_crease(groups: &Groups<'_>, vertex: i32) -> Option<i32> {
    let links = groups.links();
    if !is_four_way(links, vertex) || is_clamp_corner(groups, vertex) {
        return None;
    }
    let all = positions_of(links, vertex);
    let mut found = None;
    for &(link, sub, p) in &all {
        if sub != 0 || !is_creased(links.surface(), links.edge(link)) {
            continue;
        }
        if found.is_some() {
            return None;
        }
        found = Some(p);
    }
    let opposite = (found? + 2) & 3;
    all.iter()
        .find(|&&(_, sub, p)| p == opposite && sub == 0)
        .map(|&(link, _, _)| link)
}

/// Clamps the ends of creased borders: every creased edge whose ends both
/// sit in a regular grid, then every four-way corner whose edges are all
/// creased or carry multiple knots, then the edge opposite each lone
/// crease, then edges that came to carry multiple knots or creases on the
/// way.
fn clamp_ends(cage: &mut Cage, meta: &TsmSurface) -> Result<(), TsplineError> {
    for (record, _) in edges_by_record(cage) {
        let surface = encode_cage(cage, meta);
        let groups = Groups::new(&surface);
        let links = groups.links();
        if !is_creased(&surface, record) {
            continue;
        }
        let Some(Some((first, _))) = surface.edges.get(record as usize).copied() else {
            continue;
        };
        let start = links.vertex(first);
        let end = links.vertex(links.opp(first));
        if skips_clamping(&groups, start) || skips_clamping(&groups, end) {
            continue;
        }
        clamp_edge(cage, meta, record, true)?;
    }
    for (record, _) in vertices_by_record(cage) {
        let ring: Vec<i32> = {
            let surface = encode_cage(cage, meta);
            let groups = Groups::new(&surface);
            let links = groups.links();
            let eligible = is_four_way(links, record)
                && is_clamp_corner(&groups, record)
                && !is_fully_clamped(&groups, record)
                && links
                    .ring(record)
                    .iter()
                    .all(|&(l, _)| is_knot_edge(&groups, links.edge(l)));
            if !eligible {
                continue;
            }
            links.ring(record).iter().map(|&(l, _)| l).collect()
        };
        for link in ring {
            clamp_link(cage, meta, link, true)?;
        }
    }
    let marked: Vec<i32> = {
        let surface = encode_cage(cage, meta);
        let groups = Groups::new(&surface);
        edges_by_record(cage)
            .into_iter()
            .map(|(e, _)| e)
            .filter(|&e| is_knot_edge(&groups, e))
            .collect()
    };
    for (record, _) in vertices_by_record(cage) {
        let link = {
            let surface = encode_cage(cage, meta);
            opposite_of_lone_crease(&Groups::new(&surface), record)
        };
        if let Some(link) = link {
            clamp_link(cage, meta, link, true)?;
        }
    }
    for (record, _) in edges_by_record(cage) {
        let knot = {
            let surface = encode_cage(cage, meta);
            is_knot_edge(&Groups::new(&surface), record)
        };
        if knot && marked.binary_search(&record).is_err() {
            clamp_edge(cage, meta, record, false)?;
        }
    }
    Ok(())
}
