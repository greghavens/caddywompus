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
    let v = groups.owner(grip);
    let (s, a, b) = groups.offsets_of(grip);
    key_expression(&groups, v, s, a, b)
}

/// The blend of the grip at offsets `(s, a, b)` of a vertex: the vertex's
/// position grip at the vertex, a row grip on the row's cubic control
/// polygon, a corner grip from the two row grips beside it and the face
/// it looks onto.
fn key_expression(
    groups: &Groups<'_>,
    v: i32,
    s: i32,
    a: i32,
    b: i32,
) -> Result<BTreeMap<i32, f64>, TsplineError> {
    let links = groups.links();
    let n = links.positions(v);
    let (s, a, b) = sector_form(s, a, b, n);
    let p = groups.position_grip(v);
    let grip = groups.grip_at(v, s, a, b);
    let identity = if grip == -1 {
        BTreeMap::from([(p, 1.0)])
    } else {
        BTreeMap::from([(grip, 1.0)])
    };
    let s = match (a, b) {
        (0, 0) => return Ok(BTreeMap::from([(p, 1.0)])),
        (1, 1) => return corner_expression(groups, v, s, identity),
        (1, _) => s,
        _ => return Err(unsupported("a grip more than one row out")),
    };
    let surface = links.surface();
    let mut walk = Walker::at_position(links, v, s, 0, 0);
    if !walk.valid {
        return Ok(identity);
    }
    walk.advance(links);
    if !walk.valid {
        return Ok(identity);
    }
    let d1 = walk.value;
    let q = point_expression(groups, &walk)?;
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
        return Ok(BTreeMap::from([(
            groups.position_grip(links.vertex(walk.link)),
            1.0,
        )]));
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

/// A blend times a factor.
fn scaled(m: &BTreeMap<i32, f64>, k: f64) -> BTreeMap<i32, f64> {
    m.iter().map(|(&g, &w)| (g, w * k)).collect()
}

/// The sum of two blends, key by key.
fn sum(a: &BTreeMap<i32, f64>, b: &BTreeMap<i32, f64>) -> BTreeMap<i32, f64> {
    let mut out = a.clone();
    for (&g, &w) in b {
        out.entry(g).and_modify(|x| *x += w).or_insert(w);
    }
    out
}

/// The first blend less the second, key by key.
fn difference(a: &BTreeMap<i32, f64>, b: &BTreeMap<i32, f64>) -> BTreeMap<i32, f64> {
    let mut out = a.clone();
    for (&g, &w) in b {
        out.entry(g).and_modify(|x| *x -= w).or_insert(-w);
    }
    out
}

/// The weight a blend gives its point: the weights of its grips times the
/// grips' own weights, summed in grip order.
fn blend_weight(surface: &TsmSurface, m: &BTreeMap<i32, f64>) -> f64 {
    let mut total = 0.0;
    for (&g, &w) in m {
        let own = usize::try_from(g)
            .ok()
            .and_then(|i| surface.grips.get(i).copied().flatten())
            .map_or(1.0, |p| p[3]);
        total += w * own;
    }
    total
}

/// The share of a corner blend taken from the row's far end: with `d1`
/// the knot interval out to the neighbour and `d2` the one past it (the
/// same again when the side edge is creased), `d1 / (2·d1 + d2)`, a third
/// when `d2` is 0 or the walk stops. `None` when the walk cannot start.
fn corner_ratio(groups: &Groups<'_>, v: i32, s: i32, turn: u8, side: usize) -> Option<f64> {
    let links = groups.links();
    let mut walk = Walker::at_position(links, v, s, turn, 0);
    if !walk.valid {
        return None;
    }
    walk.advance(links);
    if !walk.valid {
        return None;
    }
    let d1 = walk.value;
    let creased = |e: i32| {
        links
            .surface()
            .creases
            .as_ref()
            .is_some_and(|c| c.edges.binary_search(&e).is_ok())
    };
    let d2 = if creased(walk.side_edge(links, side)) {
        d1
    } else {
        walk.advance(links);
        if !walk.valid {
            return Some(1.0 / 3.0);
        }
        walk.value
    };
    Some(if d2 != 0.0 {
        d1 / (d1 + d1 + d2)
    } else {
        1.0 / 3.0
    })
}

/// The blend of a corner grip, offsets `(s, 1, 1)`: from the row grips
/// beside it, `(s, 1, 0)` and `(s, 0, 1)`, and the face the corner looks
/// onto. On a four-sided face each row blend is drawn towards the face's
/// far side by the other row's ratio and the two are averaged; on any
/// other face the corner completes the parallelogram of the two rows,
/// each normalised by its weight.
fn corner_expression(
    groups: &Groups<'_>,
    v: i32,
    s: i32,
    identity: BTreeMap<i32, f64>,
) -> Result<BTreeMap<i32, f64>, TsplineError> {
    let links = groups.links();
    let surface = links.surface();
    let along = key_expression(groups, v, s, 1, 0)?;
    let across = key_expression(groups, v, s, 0, 1)?;
    let position = BTreeMap::from([(groups.position_grip(v), 1.0)]);
    let n = links.positions(v);
    let s_at = if n == 0 { 0 } else { s.rem_euclid(n) };
    let standing = links.ring(v).into_iter().find(|&(l, q)| {
        let f = links.turn_flags(l);
        q == s_at
            || (f >= 1 && (q + 1) % n.max(1) == s_at)
            || (f >= 2 && (q + 2) % n.max(1) == s_at)
    });
    let face = standing.map_or(-1, |(l, _)| links.face(l));
    if face == -1 {
        return Ok(position);
    }
    let Some(mut frame) = crate::face_frame::FaceFrame::new(surface, face as usize) else {
        return Ok(position);
    };
    frame.seek_vertex(v);
    if frame.sides != 4 {
        let w_across = blend_weight(surface, &across);
        let w_along = blend_weight(surface, &along);
        let factor = (w_along + w_across) * 0.5;
        let w_position = blend_weight(surface, &position);
        let mut a = along.clone();
        if w_along != 0.0 {
            a = scaled(&a, 1.0 / w_along);
        }
        let mut c = across.clone();
        if w_across != 0.0 {
            c = scaled(&c, 1.0 / w_across);
        }
        let mut p = position.clone();
        if w_position != 0.0 {
            p = scaled(&p, 1.0 / w_position);
        }
        return Ok(scaled(&difference(&sum(&a, &c), &p), factor));
    }
    let Some(r1) = corner_ratio(groups, v, s, 0, 3) else {
        return Ok(identity);
    };
    let Some(r2) = corner_ratio(groups, v, s, 1, 1) else {
        return Ok(identity);
    };
    let mut corners = [0i32; 3];
    for c in &mut corners {
        frame.step_home(1);
        frame.corner(true);
        *c = links.vertex(frame.link as i32);
    }
    let [first, opposite, last] = corners.map(|c| BTreeMap::from([(groups.position_grip(c), 1.0)]));
    let near_last = sum(&scaled(&last, 1.0 - r1), &scaled(&opposite, r1));
    let near_first = sum(&scaled(&first, 1.0 - r2), &scaled(&opposite, r2));
    let one = sum(&scaled(&along, 1.0 - r2), &scaled(&near_last, r2));
    let two = sum(&scaled(&across, 1.0 - r1), &scaled(&near_first, r1));
    Ok(scaled(&sum(&one, &two), 0.5))
}
