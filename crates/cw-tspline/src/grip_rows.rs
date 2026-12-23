//! Lining up grip rows across edges after an edit.
//!
//! The grips of a vertex lie on lines through it, one line per ring
//! position. Where an edge joins two vertices, the line along the edge must
//! reach as far to either side at both ends. After a topology edit the
//! edges are checked in ascending record order; at the first edge whose
//! ends disagree, the end that falls short grows grip rows on that side,
//! and the check starts again, until every edge agrees.
//!
//! A new grip first stands on the nearest grip of its vertex, then moves to
//! its blend of the vertex and its neighbour along the row: with `d1` the
//! knot interval out to the neighbour and `d2` the one past it, the grip
//! takes `(d1 + d2) / (2·d1 + d2)` of the vertex and `d1 / (2·d1 + d2)` of
//! the neighbour, which places it on the cubic's control polygon the way a
//! clamped end row is placed. New row grips are linked: their positions
//! follow that blend.

use std::collections::{BTreeMap, HashMap};

use crate::cage::Cage;
use crate::error::TsplineError;
use crate::grip_walker::{GripLine, Groups, sector_form};
use crate::tsm::{TsmSurface, encode_cage};
use crate::walker::{AT_VERTEX, Links, Walker};

fn unsupported(what: &str) -> TsplineError {
    TsplineError::status(format!("the grip rows could not be lined up: {what}"))
}

/// Rows to grow: the vertex record, the ring position, how many rows and
/// which sectors keep their new cells empty.
type Growth = (i32, i32, i32, [bool; 4]);

fn wrap(x: i32, n: i32) -> i32 {
    if n == 0 { 0 } else { x.rem_euclid(n) }
}

/// Grows grip rows until the grips line up across every edge. Returns the
/// new grips' slots.
pub(crate) fn line_up(cage: &mut Cage, meta: &TsmSurface) -> Result<Vec<u32>, TsplineError> {
    let mut all = Vec::new();
    loop {
        let surface = encode_cage(cage, meta);
        let Some(rows) = first_fix(&surface) else {
            return Ok(all);
        };
        let slots: HashMap<u32, u32> = cage
            .vertices()
            .map(|v| (v.record(), v.id().index()))
            .collect();
        let mut created = Vec::new();
        for (vertex, pos, count, empty) in rows {
            let slot = slots[&(vertex as u32)];
            for _ in 0..count {
                created.extend(cage.grow_grip_row(slot, pos as usize, empty)?);
            }
        }
        place_linked(cage, meta, &created)?;
        all.extend(created);
    }
}

/// Moves new row grips to their blends and links them.
fn place_linked(cage: &mut Cage, meta: &TsmSurface, grips: &[u32]) -> Result<(), TsplineError> {
    let surface = encode_cage(cage, meta);
    let mut placed = Vec::new();
    for &slot in grips {
        let record = cage.raw_grip(slot).expect("live grip").record() as i32;
        let weights = expression(&surface, record)?;
        let mut sum = [0.0f64; 4];
        for (g, w) in &weights {
            let p = surface.grips[*g as usize].expect("live grip");
            for i in 0..4 {
                sum[i] += w * p[i];
            }
        }
        placed.push((slot, sum));
    }
    for (slot, [x, y, z, w]) in placed {
        cage.place_grip(slot, cw_math::Point3::new(x, y, z), w);
        cage.set_grip_linked(slot, true);
    }
    Ok(())
}

/// The first edge, in ascending record order, whose ends disagree, as the
/// rows to grow: `(vertex, ring position, rows, empty sectors)`.
fn first_fix(surface: &TsmSurface) -> Option<Vec<Growth>> {
    let groups = Groups::new(surface);
    let links = groups.links();
    for record in &surface.edges {
        let Some((first, _)) = *record else {
            continue;
        };
        let u = links.vertex(first);
        let w = links.vertex(links.next(first));
        let back = links.opp(first);
        let pu = links.ring_position(first);
        let pw = links.ring_position(back);
        if groups.grips_along(w, pw, false) == groups.grips_along(u, pu, false) {
            continue;
        }
        let fixes = fix(&groups, u, pu, w, pw);
        if !fixes.is_empty() {
            return Some(fixes);
        }
    }
    None
}

/// The rows that line up the grips of edge `u`–`w`.
fn fix(groups: &Groups<'_>, u: i32, pu: i32, w: i32, pw: i32) -> Vec<Growth> {
    let links = groups.links();
    let line_u = GripLine::new(groups, u, pu, false);
    let line_w = GripLine::new(groups, w, pw, false);
    let (hi_u, b) = (line_u.hi, -line_u.lo);
    let (c, hi_w) = (-line_w.lo, line_w.hi);
    let nu = links.positions(u);
    let nw = links.positions(w);
    let mut out = Vec::new();
    let mut grow = |v: i32, p: i32, count: i32| {
        if has_face(links, v, p) {
            out.push((v, p, count, empty_sectors(links, v, p)));
        }
    };
    if hi_u < c {
        grow(u, wrap(pu - 1, nu), c - hi_u);
    }
    if b < hi_w {
        grow(u, wrap(pu + 1, nu), hi_w - b);
    }
    if c < hi_u {
        grow(w, wrap(pw + 1, nw), hi_u - c);
    }
    if hi_w < b {
        grow(w, wrap(pw - 1, nw), b - hi_w);
    }
    out
}

/// Whether ring position `p` of a vertex looks onto a face.
fn has_face(links: &Links<'_>, v: i32, p: i32) -> bool {
    let at = Walker::at_position(links, v, p, 0, 0);
    if at.turn == 0 {
        return true;
    }
    if !at.valid || !at.more {
        return false;
    }
    let face = match (at.turn, at.mode) {
        (1, _) | (2, 2) => links.face(at.link),
        (3, _) | (2, 1) => links.face(links.opp(at.link)),
        _ => -1,
    };
    face != -1
}

/// The sectors whose new cells stay empty when a row grows along ring
/// position `p`: at a border edge, the sectors on its open side.
fn empty_sectors(links: &Links<'_>, v: i32, p: i32) -> [bool; 4] {
    let mut empty = [false; 4];
    let ring = links.ring(v);
    let Some(i) = ring.iter().position(|&(_, q)| q == p) else {
        return empty;
    };
    let link = ring[i].0;
    let opp = links.opp(link);
    let border = links.face(link) == -1 || links.face(opp) == -1;
    if !border {
        return empty;
    }
    let previous = ring[(i + ring.len() - 1) % ring.len()].0;
    let n = links.positions(v);
    if links.face(link) == -1 {
        empty[wrap(p, n) as usize % 4] = true;
    }
    if links.face(previous) == -1 {
        empty[wrap(p - 1, n) as usize % 4] = true;
    }
    empty
}

/// The blend a grip follows, as weights over grip records.
fn expression(surface: &TsmSurface, grip: i32) -> Result<BTreeMap<i32, f64>, TsplineError> {
    let groups = Groups::new(surface);
    let links = groups.links();
    let v = groups.owner(grip);
    let (s, a, b) = groups.offsets_of(grip);
    let n = links.positions(v);
    let (s, a, b) = sector_form(s, a, b, n);
    let p = groups.position_grip(v);
    let identity = BTreeMap::from([(grip, 1.0)]);
    let s = match (a, b) {
        (0, 0) => return Ok(BTreeMap::from([(p, 1.0)])),
        (1, 1) => return Err(unsupported("a corner grip")),
        (1, _) => s,
        _ => return Err(unsupported("a grip more than one row out")),
    };
    let mut walk = Walker::at_position(links, v, s, 0, 0);
    if !walk.valid {
        return Ok(identity);
    }
    walk.advance(links);
    if !walk.valid {
        return Ok(identity);
    }
    let d1 = walk.value;
    let q = point_expression(&groups, &walk)?;
    let creased = |e: i32| {
        surface
            .creases
            .as_ref()
            .is_some_and(|c| c.edges.binary_search(&e).is_ok())
    };
    let mut probe = walk;
    let d2 = if creased(probe.side_edge(links, 3)) || creased(probe.side_edge(links, 1)) {
        d1
    } else {
        let at = links.vertex(walk.link);
        if links.vertex_record(at).1 == crate::tsm::VertexDirection::Invalid {
            return Err(unsupported("a row neighbour without a direction"));
        }
        if !links.is_regular(at) {
            d1
        } else {
            let sharp = surface
                .creases
                .as_ref()
                .is_some_and(|c| c.vertices.binary_search(&at).is_ok());
            let marked = links.ring(at).iter().any(|&(l, _)| {
                creased(links.edge(l)) || links.face(l) == -1 || links.face(links.opp(l)) == -1
            });
            if sharp || marked || surface.poke_point_records.contains_key(&at) {
                return Err(unsupported(
                    "a row neighbour on a crease, a border or a poke point",
                ));
            }
            walk.advance(links);
            if !walk.valid {
                return Err(unsupported("a row that ends at its neighbour"));
            }
            walk.value
        }
    };
    if d2 == 0.0 {
        return Err(unsupported("a row with a zero second interval"));
    }
    let total = d1 + d1 + d2;
    let mut out = BTreeMap::from([(p, (d1 + d2) / total)]);
    for (g, w) in q {
        *out.entry(g).or_insert(0.0) += w * (d1 / total);
    }
    Ok(out)
}

/// The blend of the point a walker stands on: a vertex's position grip, or
/// along an edge the two end vertices in proportion, `(L − t)/L` of the
/// start and `t/L` of the end for offset `t` of interval `L` (halves on an
/// edge of interval 0).
fn point_expression(
    groups: &Groups<'_>,
    walk: &Walker,
) -> Result<BTreeMap<i32, f64>, TsplineError> {
    let links = groups.links();
    let vertex_expression = |v: i32| -> Result<BTreeMap<i32, f64>, TsplineError> {
        if groups.has_group(v) {
            return Err(unsupported("a row neighbour with extra grips"));
        }
        Ok(BTreeMap::from([(groups.position_grip(v), 1.0)]))
    };
    if walk.param == AT_VERTEX {
        return vertex_expression(links.vertex(walk.link));
    }
    let (edge, t) = crate::refiner::Refiner::edge_point(links, walk)
        .ok_or_else(|| unsupported("a row neighbour off the mesh"))?;
    let (origin, interval) = links.surface().edges[edge as usize].expect("live edge");
    let a = vertex_expression(links.vertex(origin))?;
    let b = vertex_expression(links.vertex(links.next(origin)))?;
    let mut out = BTreeMap::new();
    if interval == 0.0 {
        for (g, w) in a.into_iter().chain(b) {
            *out.entry(g).or_insert(0.0) += w;
        }
        for w in out.values_mut() {
            *w *= 0.5;
        }
        return Ok(out);
    }
    let inverse = 1.0 / interval;
    for (g, w) in a {
        *out.entry(g).or_insert(0.0) += w * (interval - t) * inverse;
    }
    for (g, w) in b {
        *out.entry(g).or_insert(0.0) += w * t * inverse;
    }
    Ok(out)
}

/// Grows `count` grip rows along ring position `pos` of the vertex with
/// record `vertex`, placing and linking the new grips. Returns the new
/// grips' slots.
pub(crate) fn grow_rows(
    cage: &mut Cage,
    meta: &TsmSurface,
    vertex: i32,
    pos: i32,
    count: i32,
) -> Result<Vec<u32>, TsplineError> {
    let surface = encode_cage(cage, meta);
    let links = Links::new(&surface);
    let empty = empty_sectors(&links, vertex, pos);
    let slot = cage
        .vertices()
        .find(|v| v.record() as i32 == vertex)
        .map(|v| v.id().index())
        .ok_or_else(|| unsupported("a vertex the mesh no longer has"))?;
    let mut created = Vec::new();
    for _ in 0..count {
        created.extend(cage.grow_grip_row(slot, pos as usize, empty)?);
    }
    place_linked(cage, meta, &created)?;
    Ok(created)
}
