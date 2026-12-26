//! The boolean engine for prismatic solids with curved sides (§8 `booleanOperation`).
//!
//! An operand is prismatic along a direction `d` when each of its faces is either a cap (a
//! plane at right angles to `d`) or a side running along `d` (a plane containing `d`, or a
//! cylinder whose axis is `d`). Such a solid is a stack of slabs: between two consecutive cap
//! heights its cross-section is constant, and the cross-section only changes where a cap is
//! crossed. The engine therefore works in the plane at right angles to `d`:
//!
//! 1. Every cap boundary of both operands (lines, arcs, circles) goes into one 2D
//!    arrangement. Each cell of the arrangement is classified per slab and operand by the
//!    caps below it (a downward-facing cap starts material above it, an upward-facing one
//!    ends it), and the operation's rule gives the result per cell and slab.
//! 2. A cap face of the result lies at each height where a cell's result changes between
//!    the slab below and the slab above; cells with the same change merge into one face.
//! 3. A side face piece stands on each arrangement piece whose two cells differ in a slab;
//!    the pieces on one carrier (a line or a circle) merge into faces in the carrier's
//!    unrolled (length, height) plane.
//! 4. Every vertex left between two edges of one line or one circle is removed, so the two
//!    edges merge, and the topology is assembled: edges shared by matching ends and
//!    geometry, shells by edge sharing, voids into the lump of the shell around them.

use std::collections::HashMap;
use std::f64::consts::TAU;

use cw_geom::{Arc3D, Circle3D, Curve3D, Cylinder, GeomError, Line3D, Plane, Surface};
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId, LoopId, Topology, VertexId};

use crate::body::BRepBody;
use crate::error::BRepError;

/// The tolerance of the engine's 2D and 3D point comparisons, in centimetres.
const TOL: f64 = 1e-9;

/// A 2D point in the frame at right angles to the prism direction.
type P2 = (f64, f64);

/// The three operations (§8 `BooleanType`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// `Difference`: the target without the tool.
    Subtract,
    /// `Intersection`: what both share.
    Intersect,
    /// `Union`: what either holds.
    Union,
}

/// A boolean result: the topology and the faces whose normal runs opposite their surface's.
pub struct Outcome {
    pub topology: Topology,
    pub reversed: Vec<FaceId>,
}

// ---------------------------------------------------------------------------------------
// 2D curves
// ---------------------------------------------------------------------------------------

/// A 2D curve piece: a segment from `a` to `b`, or an arc of the circle about `c` with
/// radius `r` from the angle `a0` through the signed `sweep` (positive counter-clockwise,
/// at most one turn).
#[derive(Clone, Copy, Debug)]
enum Curve2 {
    Line { a: P2, b: P2 },
    Arc { c: P2, r: f64, a0: f64, sweep: f64 },
}

fn dist(p: P2, q: P2) -> f64 {
    (p.0 - q.0).hypot(p.1 - q.1)
}

/// The angle `phi` measured from `a0` in the direction of `sweep`, in [0, 2π).
fn angle_from(a0: f64, sweep: f64, phi: f64) -> f64 {
    let raw = if sweep >= 0.0 { phi - a0 } else { a0 - phi };
    raw.rem_euclid(TAU)
}

/// `(cos φ, sin φ)`, exact at the multiples of π/2: the same quarter-turn point reached
/// through different angles (0 and −2π at a circle's seam) must give the same
/// coordinates, or the half-open crossing rule counts it twice or not at all.
fn exact_cos_sin(phi: f64) -> (f64, f64) {
    let quarters = phi / std::f64::consts::FRAC_PI_2;
    let k = quarters.round();
    if (quarters - k).abs() <= 1e-12 {
        match (k as i64).rem_euclid(4) {
            0 => (1.0, 0.0),
            1 => (0.0, 1.0),
            2 => (-1.0, 0.0),
            _ => (0.0, -1.0),
        }
    } else {
        (phi.cos(), phi.sin())
    }
}

impl Curve2 {
    fn at(&self, t: f64) -> P2 {
        match *self {
            Curve2::Line { a, b } => (a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)),
            Curve2::Arc { c, r, a0, sweep } => {
                let (cos, sin) = exact_cos_sin(a0 + t * sweep);
                (c.0 + r * cos, c.1 + r * sin)
            }
        }
    }

    fn start(&self) -> P2 {
        self.at(0.0)
    }

    fn end(&self) -> P2 {
        self.at(1.0)
    }

    fn length(&self) -> f64 {
        match *self {
            Curve2::Line { a, b } => dist(a, b),
            Curve2::Arc { r, sweep, .. } => r * sweep.abs(),
        }
    }

    /// The direction the curve leaves its start in, as an angle.
    fn start_angle(&self) -> f64 {
        match *self {
            Curve2::Line { a, b } => (b.1 - a.1).atan2(b.0 - a.0),
            Curve2::Arc { a0, sweep, .. } => {
                if sweep >= 0.0 {
                    a0 + std::f64::consts::FRAC_PI_2
                } else {
                    a0 - std::f64::consts::FRAC_PI_2
                }
            }
        }
    }

    /// The signed curvature (positive turning left).
    fn curvature(&self) -> f64 {
        match *self {
            Curve2::Line { .. } => 0.0,
            Curve2::Arc { r, sweep, .. } => sweep.signum() / r,
        }
    }

    fn reversed(&self) -> Curve2 {
        match *self {
            Curve2::Line { a, b } => Curve2::Line { a: b, b: a },
            Curve2::Arc { c, r, a0, sweep } => Curve2::Arc {
                c,
                r,
                a0: a0 + sweep,
                sweep: -sweep,
            },
        }
    }

    /// The piece between the parameters `t0 < t1`, with exact given end points.
    fn sub(&self, t0: f64, t1: f64, p0: P2, p1: P2) -> Curve2 {
        match *self {
            Curve2::Line { .. } => Curve2::Line { a: p0, b: p1 },
            Curve2::Arc { c, r, a0, sweep } => Curve2::Arc {
                c,
                r,
                a0: a0 + t0 * sweep,
                sweep: (t1 - t0) * sweep,
            },
        }
    }

    /// `½∮(x dy − y dx)` along the curve: summed over a closed cycle, its signed area.
    fn area_term(&self) -> f64 {
        match *self {
            Curve2::Line { a, b } => 0.5 * (a.0 * b.1 - b.0 * a.1),
            Curve2::Arc { c, r, a0, sweep } => {
                let a1 = a0 + sweep;
                0.5 * (r * r * sweep
                    + r * (c.0 * (a1.sin() - a0.sin()) - c.1 * (a1.cos() - a0.cos())))
            }
        }
    }

    /// The parameter of `p` on the curve when `p` lies on it within the tolerance.
    fn param_of(&self, p: P2) -> Option<f64> {
        match *self {
            Curve2::Line { a, b } => {
                let (dx, dy) = (b.0 - a.0, b.1 - a.1);
                let len2 = dx * dx + dy * dy;
                let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2;
                let len = len2.sqrt();
                if t < -TOL / len || t > 1.0 + TOL / len {
                    return None;
                }
                let foot = (a.0 + t * dx, a.1 + t * dy);
                (dist(foot, p) <= TOL).then_some(t.clamp(0.0, 1.0))
            }
            Curve2::Arc { c, r, a0, sweep } => {
                if (dist(p, c) - r).abs() > TOL {
                    return None;
                }
                let mut delta = angle_from(a0, sweep, (p.1 - c.1).atan2(p.0 - c.0));
                let tol_angle = TOL / r;
                if delta > sweep.abs() + tol_angle && TAU - delta <= tol_angle {
                    delta = 0.0; // just before the start: the start itself
                }
                (delta <= sweep.abs() + tol_angle).then(|| (delta / sweep.abs()).min(1.0))
            }
        }
    }

    /// The pieces of the curve that are monotone in y, as (start, end, curve) triples, for
    /// the crossing count.
    fn y_monotone(&self) -> Vec<Curve2> {
        match *self {
            Curve2::Line { .. } => vec![*self],
            Curve2::Arc { a0, sweep, .. } => {
                // Split at the angles π/2 + kπ (the y extremes) strictly inside the sweep.
                let mut ts: Vec<f64> = vec![0.0];
                let half = std::f64::consts::FRAC_PI_2;
                for k in -4..=4 {
                    let phi = half + k as f64 * std::f64::consts::PI;
                    let t = (phi - a0) / sweep;
                    if t > 1e-12 && t < 1.0 - 1e-12 {
                        ts.push(t);
                    }
                }
                ts.push(1.0);
                ts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
                ts.windows(2)
                    .map(|w| self.sub(w[0], w[1], self.at(w[0]), self.at(w[1])))
                    .collect()
            }
        }
    }

    /// The x where a y-monotone piece crosses the horizontal line at `y`, under the
    /// half-open rule (the lower end counts, the upper does not).
    fn crossing_x(&self, y: f64) -> Option<f64> {
        let (s, e) = (self.start(), self.end());
        if (s.1 > y) == (e.1 > y) {
            return None;
        }
        match *self {
            Curve2::Line { a, b } => Some(a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1)),
            Curve2::Arc { c, r, .. } => {
                let dy = (y - c.1).clamp(-r, r);
                let dx = (r * r - dy * dy).max(0.0).sqrt();
                // The piece is monotone in y, so it lies on one side of the centre in x:
                // its midpoint tells which.
                let mid = self.at(0.5);
                Some(if mid.0 >= c.0 { c.0 + dx } else { c.0 - dx })
            }
        }
    }

    /// The y values where the piece has a vertex or a y extreme.
    fn critical_ys(&self) -> Vec<f64> {
        self.y_monotone().iter().map(|p| p.start().1).collect()
    }
}

/// The parameters at which two curves meet (transversal crossings and tangencies), on
/// each curve.
fn crossings(p: &Curve2, q: &Curve2) -> Vec<(f64, f64)> {
    let mut points: Vec<P2> = Vec::new();
    match (*p, *q) {
        (Curve2::Line { a, b }, Curve2::Line { a: c, b: d }) => {
            let (e1, e2) = (b.0 - a.0, b.1 - a.1);
            let (f1, f2) = (d.0 - c.0, d.1 - c.1);
            let denom = e1 * f2 - e2 * f1;
            if denom.abs() > 1e-14 * (e1.hypot(e2) * f1.hypot(f2)) {
                let t = ((c.0 - a.0) * f2 - (c.1 - a.1) * f1) / denom;
                points.push((a.0 + t * e1, a.1 + t * e2));
            }
        }
        (Curve2::Line { a, b }, Curve2::Arc { c, r, .. })
        | (Curve2::Arc { c, r, .. }, Curve2::Line { a, b }) => {
            let (dx, dy) = (b.0 - a.0, b.1 - a.1);
            let len = dx.hypot(dy);
            let (ux, uy) = (dx / len, dy / len);
            // The foot of the centre on the line, and the half chord.
            let s = (c.0 - a.0) * ux + (c.1 - a.1) * uy;
            let foot = (a.0 + s * ux, a.1 + s * uy);
            let h = dist(foot, c);
            if h <= r + TOL {
                let half = (r * r - h * h).max(0.0).sqrt();
                if half <= TOL {
                    points.push(foot);
                } else {
                    points.push((foot.0 - half * ux, foot.1 - half * uy));
                    points.push((foot.0 + half * ux, foot.1 + half * uy));
                }
            }
        }
        (Curve2::Arc { c: c1, r: r1, .. }, Curve2::Arc { c: c2, r: r2, .. }) => {
            let d = dist(c1, c2);
            if d > TOL && d <= r1 + r2 + TOL && d >= (r1 - r2).abs() - TOL {
                let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
                let h = (r1 * r1 - a * a).max(0.0).sqrt();
                let (ux, uy) = ((c2.0 - c1.0) / d, (c2.1 - c1.1) / d);
                let m = (c1.0 + a * ux, c1.1 + a * uy);
                if h <= TOL {
                    points.push(m);
                } else {
                    points.push((m.0 - h * uy, m.1 + h * ux));
                    points.push((m.0 + h * uy, m.1 - h * ux));
                }
            }
        }
    }
    points
        .into_iter()
        .filter_map(|x| Some((p.param_of(x)?, q.param_of(x)?)))
        .collect()
}

// ---------------------------------------------------------------------------------------
// 2D arrangement
// ---------------------------------------------------------------------------------------

/// A planar arrangement of curve pieces: snapped vertices, pieces between them (each with
/// its geometry from `u` to `v`), and per vertex the outgoing half-edges in
/// counter-clockwise order. Half-edge `2k` runs along piece `k`, `2k + 1` against it.
struct Arr2 {
    verts: Vec<P2>,
    pieces: Vec<(usize, usize, Curve2)>,
    out: Vec<Vec<usize>>,
    pos: Vec<usize>,
}

fn snap(verts: &mut Vec<P2>, p: P2) -> usize {
    if let Some(k) = verts.iter().position(|&q| dist(p, q) <= TOL) {
        return k;
    }
    verts.push(p);
    verts.len() - 1
}

impl Arr2 {
    /// Builds the arrangement of `curves`: every curve split where another crosses,
    /// touches or ends on it, identical pieces kept once.
    fn build(curves: &[Curve2]) -> Arr2 {
        let curves: Vec<Curve2> = curves
            .iter()
            .copied()
            .filter(|c| c.length() > TOL)
            .collect();
        let mut splits: Vec<Vec<f64>> = vec![vec![0.0, 1.0]; curves.len()];
        for i in 0..curves.len() {
            for j in i + 1..curves.len() {
                for (ti, tj) in crossings(&curves[i], &curves[j]) {
                    splits[i].push(ti);
                    splits[j].push(tj);
                }
            }
        }
        for i in 0..curves.len() {
            for j in 0..curves.len() {
                if i == j {
                    continue;
                }
                for p in [curves[j].start(), curves[j].end()] {
                    if let Some(t) = curves[i].param_of(p) {
                        splits[i].push(t);
                    }
                }
            }
        }
        let mut verts: Vec<P2> = Vec::new();
        let mut pieces: Vec<(usize, usize, Curve2)> = Vec::new();
        for (curve, ts) in curves.iter().zip(&mut splits) {
            ts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            let len = curve.length();
            let mut kept: Vec<f64> = Vec::new();
            for &t in ts.iter() {
                if kept.last().is_none_or(|&last| (t - last) * len > TOL) {
                    kept.push(t);
                }
            }
            if let Some(last) = kept.last_mut() {
                *last = 1.0;
            }
            for w in kept.windows(2) {
                let u = snap(&mut verts, curve.at(w[0]));
                let v = snap(&mut verts, curve.at(w[1]));
                let piece = curve.sub(w[0], w[1], verts[u], verts[v]);
                let mid = piece.at(0.5);
                let duplicate = pieces.iter().any(|&(a, b, ref other)| {
                    ((a == u && b == v) || (a == v && b == u)) && dist(other.at(0.5), mid) <= TOL
                });
                if !duplicate && piece.length() > TOL {
                    pieces.push((u, v, piece));
                }
            }
        }
        let mut out: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
        let mut arr = Arr2 {
            verts,
            pieces,
            out: Vec::new(),
            pos: Vec::new(),
        };
        for h in 0..arr.pieces.len() * 2 {
            out[arr.from(h)].push(h);
        }
        for list in &mut out {
            list.sort_by(|&x, &y| {
                let (cx, cy) = (arr.curve(x), arr.curve(y));
                let (ax, ay) = (
                    cx.start_angle().rem_euclid(TAU),
                    cy.start_angle().rem_euclid(TAU),
                );
                if (ax - ay).abs() > 1e-12 {
                    ax.partial_cmp(&ay).unwrap_or(std::cmp::Ordering::Equal)
                } else {
                    cx.curvature()
                        .partial_cmp(&cy.curvature())
                        .unwrap_or(std::cmp::Ordering::Equal)
                }
            });
        }
        let mut pos = vec![0; arr.pieces.len() * 2];
        for list in &out {
            for (k, &h) in list.iter().enumerate() {
                pos[h] = k;
            }
        }
        arr.out = out;
        arr.pos = pos;
        arr
    }

    fn from(&self, h: usize) -> usize {
        let (u, v, _) = self.pieces[h / 2];
        if h.is_multiple_of(2) { u } else { v }
    }

    fn to(&self, h: usize) -> usize {
        self.from(h ^ 1)
    }

    fn curve(&self, h: usize) -> Curve2 {
        let c = self.pieces[h / 2].2;
        if h.is_multiple_of(2) { c } else { c.reversed() }
    }

    /// The next half-edge after `h` around the face on its left, among the half-edges
    /// `chosen` accepts: from the twin, clockwise at the arrival vertex.
    fn next(&self, h: usize, chosen: &dyn Fn(usize) -> bool) -> usize {
        let list = &self.out[self.to(h)];
        let mut p = self.pos[h ^ 1];
        loop {
            p = if p == 0 { list.len() - 1 } else { p - 1 };
            if chosen(list[p]) {
                return list[p];
            }
        }
    }

    /// The cycles of the `chosen` half-edges, each with its signed area; cycles without
    /// area are dropped.
    fn cycles(&self, chosen: &dyn Fn(usize) -> bool) -> Vec<(Vec<usize>, f64)> {
        let mut done = vec![false; self.pieces.len() * 2];
        let mut out = Vec::new();
        for start in 0..done.len() {
            if done[start] || !chosen(start) {
                continue;
            }
            let mut cycle = Vec::new();
            let mut h = start;
            loop {
                done[h] = true;
                cycle.push(h);
                h = self.next(h, chosen);
                if h == start || done[h] {
                    break;
                }
            }
            let area: f64 = cycle.iter().map(|&h| self.curve(h).area_term()).sum();
            if area.abs() > 1e-14 {
                out.push((cycle, area));
            }
        }
        out
    }

    fn ring(&self, cycle: &[usize]) -> Vec<Curve2> {
        cycle.iter().map(|&h| self.curve(h)).collect()
    }
}

/// True when `q` is inside the region bounded by `rings` (crossing parity).
fn rings_contain(rings: &[Vec<Curve2>], q: P2) -> bool {
    let mut inside = false;
    for ring in rings {
        for curve in ring {
            for piece in curve.y_monotone() {
                if piece.crossing_x(q.1).is_some_and(|x| x > q.0) {
                    inside = !inside;
                }
            }
        }
    }
    inside
}

/// A point strictly inside the region bounded by `rings`: on a horizontal line halfway
/// between two consecutive critical heights, the midpoint of the inside interval farthest
/// from the boundary.
fn region_point(rings: &[Vec<Curve2>]) -> Option<P2> {
    let pieces: Vec<Curve2> = rings
        .iter()
        .flatten()
        .flat_map(Curve2::y_monotone)
        .collect();
    let mut ys: Vec<f64> = rings
        .iter()
        .flatten()
        .flat_map(Curve2::critical_ys)
        .collect();
    ys.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut best: Option<(f64, P2)> = None;
    for w in ys.windows(2) {
        let gap = w[1] - w[0];
        if gap <= TOL {
            continue;
        }
        let y = 0.5 * (w[0] + w[1]);
        let mut xs: Vec<f64> = pieces.iter().filter_map(|p| p.crossing_x(y)).collect();
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        for pair in xs.as_chunks::<2>().0 {
            let score = (pair[1] - pair[0]).min(gap);
            if score > TOL && best.is_none_or(|(s, _)| score > s) {
                best = Some((score, (0.5 * (pair[0] + pair[1]), y)));
            }
        }
    }
    best.map(|(_, p)| p)
}

/// The faces of an arrangement: its cells (counter-clockwise cycles) with their holes,
/// an interior point per cell, and the cell on the left of every half-edge.
struct Cells {
    rings: Vec<Vec<Vec<Curve2>>>,
    points: Vec<P2>,
    left: Vec<Option<usize>>,
}

fn find(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

fn cells_of(arr: &Arr2) -> Result<Cells, BRepError> {
    let mut parent: Vec<usize> = (0..arr.verts.len()).collect();
    for &(u, v, _) in &arr.pieces {
        let (ru, rv) = (find(&mut parent, u), find(&mut parent, v));
        if ru != rv {
            parent[rv] = ru;
        }
    }
    let all = |_: usize| true;
    let mut cells: Vec<(Vec<usize>, f64)> = Vec::new();
    let mut outers: Vec<Vec<usize>> = Vec::new();
    for (cycle, area) in arr.cycles(&all) {
        if area > 0.0 {
            cells.push((cycle, area));
        } else {
            outers.push(cycle);
        }
    }
    let mut left: Vec<Option<usize>> = vec![None; arr.pieces.len() * 2];
    let mut rings: Vec<Vec<Vec<Curve2>>> = Vec::with_capacity(cells.len());
    for (ci, (cycle, _)) in cells.iter().enumerate() {
        for &h in cycle {
            left[h] = Some(ci);
        }
        rings.push(vec![arr.ring(cycle)]);
    }
    for cycle in outers {
        let component = find(&mut parent, arr.from(cycle[0]));
        let probe = arr.curve(cycle[0]).at(0.5);
        let mut container: Option<usize> = None;
        for (ci, (cell, area)) in cells.iter().enumerate() {
            if find(&mut parent, arr.from(cell[0])) == component {
                continue;
            }
            if rings_contain(&rings[ci][..1], probe)
                && container.is_none_or(|cj| *area < cells[cj].1)
            {
                container = Some(ci);
            }
        }
        for &h in &cycle {
            left[h] = container;
        }
        if let Some(ci) = container {
            rings[ci].push(arr.ring(&cycle));
        }
    }
    let points = rings
        .iter()
        .map(|r| {
            region_point(r)
                .ok_or_else(|| BRepError::internal("prism engine: cell without an interior point"))
        })
        .collect::<Result<_, _>>()?;
    Ok(Cells {
        rings,
        points,
        left,
    })
}

/// The regions where `kept` holds, merged across every piece with kept cells on both
/// sides: each region as its outer ring (counter-clockwise) and hole rings (clockwise).
fn merged(arr: &Arr2, cells: &Cells, kept: &dyn Fn(usize) -> bool) -> Vec<Vec<Vec<Curve2>>> {
    let side = |h: usize| cells.left[h].is_some_and(kept);
    let chosen = |h: usize| side(h) && !side(h ^ 1);
    let mut outers: Vec<(Vec<Curve2>, f64)> = Vec::new();
    let mut holes: Vec<Vec<Curve2>> = Vec::new();
    for (cycle, area) in arr.cycles(&chosen) {
        if area > 0.0 {
            outers.push((arr.ring(&cycle), area));
        } else {
            holes.push(arr.ring(&cycle));
        }
    }
    let mut regions: Vec<Vec<Vec<Curve2>>> = outers.iter().map(|(r, _)| vec![r.clone()]).collect();
    for hole in holes {
        let probe = hole[0].at(0.5);
        let container = (0..outers.len())
            .filter(|&k| rings_contain(std::slice::from_ref(&outers[k].0), probe))
            .min_by(|&a, &b| {
                outers[a]
                    .1
                    .partial_cmp(&outers[b].1)
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
        if let Some(k) = container {
            regions[k].push(hole);
        }
    }
    regions
}

// ---------------------------------------------------------------------------------------
// operands
// ---------------------------------------------------------------------------------------

/// The frame of the prism direction: an origin and three orthonormal axes, `d` last.
#[derive(Clone, Copy)]
struct Frame {
    o: Point3,
    e1: Vector3,
    e2: Vector3,
    d: Vector3,
}

impl Frame {
    fn to2(&self, p: Point3) -> P2 {
        let w = p - self.o;
        (w.dot(self.e1), w.dot(self.e2))
    }

    fn height(&self, p: Point3) -> f64 {
        (p - self.o).dot(self.d)
    }

    fn to3(&self, q: P2, h: f64) -> Point3 {
        self.o + self.e1 * q.0 + self.e2 * q.1 + self.d * h
    }
}

/// One cap of an operand: its height, whether it faces along `d`, and its boundary rings.
struct Cap {
    h: f64,
    up: bool,
    rings: Vec<Vec<Curve2>>,
}

/// True when `a` and `b` are parallel unit vectors (either sense).
fn parallel(a: Vector3, b: Vector3) -> bool {
    a.cross(b).length() <= 1e-12
}

/// The prism direction of a pair of operands: the axis of the first cylinder face among
/// them. `None` when no face is a cylinder (the planar engine takes those).
fn direction(bodies: [&BRepBody; 2]) -> Option<Vector3> {
    bodies.iter().find_map(|body| {
        body.topology()
            .parts()
            .faces
            .iter()
            .find_map(|f| match &f.surface {
                Surface::Cylinder(c) => Some(c.axis().normalized()),
                _ => None,
            })
    })
}

/// The 2D form of a cap edge as its co-edge runs.
fn cap_curve(
    frame: &Frame,
    topo: &Topology,
    edge: &cw_topology::Edge,
    forward: bool,
) -> Option<Curve2> {
    let start = topo.vertex(edge.start)?.point;
    let end = topo.vertex(edge.end)?.point;
    let (s, e) = if forward { (start, end) } else { (end, start) };
    match edge.curve.as_ref()? {
        Curve3D::Line(_) => Some(Curve2::Line {
            a: frame.to2(s),
            b: frame.to2(e),
        }),
        Curve3D::Circle(circle) => {
            let (center, normal, radius) = circle.get_data();
            let sense = normal.dot(frame.d).signum() * if forward { 1.0 } else { -1.0 };
            let c = frame.to2(center);
            let p = frame.to2(s);
            Some(Curve2::Arc {
                c,
                r: radius,
                a0: (p.1 - c.1).atan2(p.0 - c.0),
                sweep: sense * TAU,
            })
        }
        Curve3D::Arc(arc) => {
            let (center, normal, _, radius, a0, a1) = arc.get_data();
            let sense = normal.dot(frame.d).signum() * if forward { 1.0 } else { -1.0 };
            let c = frame.to2(center);
            let p = frame.to2(s);
            Some(Curve2::Arc {
                c,
                r: radius,
                a0: (p.1 - c.1).atan2(p.0 - c.0),
                sweep: sense * (a1 - a0),
            })
        }
        _ => None,
    }
}

/// The caps of a prismatic operand, or `None` when the operand is not prismatic along the
/// frame's direction or bounds no volume.
fn caps_of(frame: &Frame, body: &BRepBody) -> Option<Vec<Cap>> {
    let topo = body.topology();
    if topo.parts().faces.is_empty() || !topo.parts().shells.iter().all(|s| s.closed) {
        return None;
    }
    let mut caps = Vec::new();
    for (fi, face) in topo.parts().faces.iter().enumerate() {
        let id = FaceId::new(fi as u32);
        match &face.surface {
            Surface::Plane(plane) => {
                let n = plane.unit_normal();
                if n.dot(frame.d).abs() <= 1e-12 {
                    continue; // a side plane
                }
                if !parallel(n, frame.d) {
                    return None;
                }
                let up = (n.dot(frame.d) > 0.0) != body.slot_is_param_reversed(id);
                let mut rings = Vec::new();
                for &loop_id in topo.face_loops(id) {
                    let mut ring = Vec::new();
                    for &c in topo.loop_coedges(loop_id) {
                        let coedge = topo.coedge(c)?;
                        let edge = topo.edge(coedge.edge)?;
                        ring.push(cap_curve(frame, topo, edge, coedge.forward)?);
                    }
                    rings.push(ring);
                }
                caps.push(Cap {
                    h: frame.height(plane.origin()),
                    up,
                    rings,
                });
            }
            Surface::Cylinder(c) if parallel(c.axis().normalized(), frame.d) => {}
            _ => return None,
        }
    }
    Some(caps)
}

// ---------------------------------------------------------------------------------------
// result faces
// ---------------------------------------------------------------------------------------

/// The geometry from one loop point to the next: a segment, or an arc about `center`
/// turning through the signed `sweep` about the prism direction.
#[derive(Clone, Copy, Debug)]
enum Span {
    Line,
    Arc { center: Point3, sweep: f64 },
}

/// One result face: its surface, whether its normal runs opposite the surface's, and its
/// loops as (point, geometry to the next point) entries.
struct PFace {
    surface: Surface,
    reversed: bool,
    loops: Vec<Vec<(Point3, Span)>>,
}

/// A 2D ring lifted to the height `h`.
fn lift(frame: &Frame, ring: &[Curve2], h: f64) -> Vec<(Point3, Span)> {
    ring.iter()
        .map(|c| {
            let span = match *c {
                Curve2::Line { .. } => Span::Line,
                Curve2::Arc { c, sweep, .. } => Span::Arc {
                    center: frame.to3(c, h),
                    sweep,
                },
            };
            (frame.to3(c.start(), h), span)
        })
        .collect()
}

/// The carrier of a side piece: a line (unit direction `t` in canonical sense, signed
/// offset) or a circle.
#[derive(Clone, Copy, Debug)]
enum Carrier {
    Line { t: P2, offset: f64 },
    Circle { c: P2, r: f64 },
}

impl Carrier {
    fn of(curve: &Curve2) -> Carrier {
        match *curve {
            Curve2::Line { a, b } => {
                let l = dist(a, b);
                let mut t = ((b.0 - a.0) / l, (b.1 - a.1) / l);
                if t.0 < -1e-12 || (t.0.abs() <= 1e-12 && t.1 < 0.0) {
                    t = (-t.0, -t.1);
                }
                Carrier::Line {
                    t,
                    offset: t.0 * a.1 - t.1 * a.0,
                }
            }
            Curve2::Arc { c, r, .. } => Carrier::Circle { c, r },
        }
    }

    fn same(&self, other: &Carrier) -> bool {
        match (*self, *other) {
            (Carrier::Line { t, offset }, Carrier::Line { t: u, offset: v }) => {
                dist(t, u) <= 1e-12 && (offset - v).abs() <= TOL
            }
            (Carrier::Circle { c, r }, Carrier::Circle { c: d, r: s }) => {
                dist(c, d) <= TOL && (r - s).abs() <= TOL
            }
            _ => false,
        }
    }

    /// The (start, end) of a piece along the carrier: the length coordinate of a line,
    /// the angle from `theta0` of a circle; always increasing.
    fn span_of(&self, curve: &Curve2, theta0: f64) -> (f64, f64) {
        match (*self, *curve) {
            (Carrier::Line { t, .. }, Curve2::Line { a, b }) => {
                let (s0, s1) = (t.0 * a.0 + t.1 * a.1, t.0 * b.0 + t.1 * b.1);
                (s0.min(s1), s0.max(s1))
            }
            (_, Curve2::Arc { a0, sweep, .. }) => {
                let lo = if sweep >= 0.0 { a0 } else { a0 + sweep };
                let mut s = theta0 + (lo - theta0).rem_euclid(TAU);
                if s >= theta0 + TAU - 1e-12 {
                    s = theta0;
                }
                (s, s + sweep.abs())
            }
            _ => (0.0, 0.0),
        }
    }

    fn point(&self, s: f64) -> P2 {
        match *self {
            Carrier::Line { t, offset } => (s * t.0 - offset * t.1, s * t.1 + offset * t.0),
            Carrier::Circle { c, r } => (c.0 + r * s.cos(), c.1 + r * s.sin()),
        }
    }
}

/// One group of side pieces: a carrier, which side of it (in the carrier's increasing
/// sense) holds the material, and the pieces with the slab each stands in.
struct SideGroup {
    carrier: Carrier,
    material_left: bool,
    pieces: Vec<(Curve2, f64, f64)>,
}

impl SideGroup {
    /// The angle origin of a circle carrier: an arrangement vertex where no slab has
    /// pieces on both sides, so no face is cut there (any vertex when every one is
    /// crossed — a band all the way round).
    fn theta0(&self) -> f64 {
        let Carrier::Circle { c, .. } = self.carrier else {
            return 0.0;
        };
        let angle = |p: P2| (p.1 - c.1).atan2(p.0 - c.0);
        let same = |a: f64, b: f64| {
            let d = (a - b).rem_euclid(TAU);
            d <= 1e-9 || TAU - d <= 1e-9
        };
        let ends: Vec<(f64, f64, f64, f64)> = self
            .pieces
            .iter()
            .map(|(curve, h0, h1)| {
                let (a, b) = (angle(curve.start()), angle(curve.end()));
                let (lo, hi) = if matches!(curve, Curve2::Arc { sweep, .. } if *sweep < 0.0) {
                    (b, a)
                } else {
                    (a, b)
                };
                (lo, hi, *h0, *h1)
            })
            .collect();
        ends.iter()
            .map(|e| e.0)
            .find(|&theta| {
                !ends.iter().any(|a| {
                    same(a.1, theta)
                        && ends
                            .iter()
                            .any(|b| same(b.0, theta) && (a.2 - b.2).abs() <= TOL)
                })
            })
            .unwrap_or(ends[0].0)
    }

    /// The pieces as rectangles (s0, s1, h0, h1) in the carrier's (length or angle,
    /// height) plane.
    fn rects(&self, theta0: f64) -> Vec<(f64, f64, f64, f64)> {
        self.pieces
            .iter()
            .map(|(curve, h0, h1)| {
                let (s0, s1) = self.carrier.span_of(curve, theta0);
                (s0, s1, *h0, *h1)
            })
            .collect()
    }
}

/// The faces of one side group: the rectangles merged in the (s, h) plane, each merged
/// region lifted onto the carrier.
fn side_faces(frame: &Frame, group: &SideGroup) -> Result<Vec<PFace>, BRepError> {
    let rects = group.rects(group.theta0());
    let mut curves = Vec::new();
    for &(s0, s1, h0, h1) in &rects {
        let corners = [(s0, h0), (s1, h0), (s1, h1), (s0, h1)];
        for i in 0..4 {
            curves.push(Curve2::Line {
                a: corners[i],
                b: corners[(i + 1) % 4],
            });
        }
    }
    let arr = Arr2::build(&curves);
    let cells = cells_of(&arr)?;
    let inside: Vec<bool> = cells
        .points
        .iter()
        .map(|&(s, h)| {
            rects
                .iter()
                .any(|&(s0, s1, h0, h1)| s > s0 && s < s1 && h > h0 && h < h1)
        })
        .collect();
    let regions = merged(&arr, &cells, &|c| inside[c]);

    // The (s, h) frame is counter-clockwise about the carrier's left-to-right normal for a
    // line, and about the outward radial for a circle; the face normal points away from
    // the material.
    let (surface, flip, reversed) = match group.carrier {
        Carrier::Line { t, offset } => {
            let right = (t.1, -t.0);
            let normal2 = if group.material_left {
                right
            } else {
                (-right.0, -right.1)
            };
            let normal = frame.e1 * normal2.0 + frame.e2 * normal2.1;
            let origin = frame.to3(Carrier::Line { t, offset }.point(0.0), 0.0);
            (
                Surface::Plane(face_plane(origin, normal)?),
                !group.material_left,
                false,
            )
        }
        Carrier::Circle { c, r } => {
            let inside_material = group.material_left;
            (
                Surface::Cylinder(face_cylinder(frame.to3(c, 0.0), frame.d, r)?),
                !inside_material,
                !inside_material,
            )
        }
    };
    let mut faces = Vec::new();
    for region in regions {
        let mut loops: Vec<Vec<(Point3, Span)>> = Vec::new();
        let full_ring = matches!(group.carrier, Carrier::Circle { .. }) && region.len() == 1 && {
            let pts: Vec<P2> = region[0].iter().map(Curve2::start).collect();
            let (smin, smax) = pts
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |acc, p| {
                    (acc.0.min(p.0), acc.1.max(p.0))
                });
            let (hmin, hmax) = pts
                .iter()
                .fold((f64::INFINITY, f64::NEG_INFINITY), |acc, p| {
                    (acc.0.min(p.1), acc.1.max(p.1))
                });
            // Intervening slab boundaries can subdivide the two vertical
            // edges of a complete band. Only the rims survive on the cylinder.
            smax - smin >= TAU - 1e-9
                && region[0].iter().all(|edge| {
                    let (a, b) = (edge.start(), edge.end());
                    let on_boundary = |u: f64, v: f64, low: f64, high: f64| {
                        (u - v).abs() <= TOL && ((u - low).abs() <= TOL || (u - high).abs() <= TOL)
                    };
                    on_boundary(a.0, b.0, smin, smax) || on_boundary(a.1, b.1, hmin, hmax)
                })
        };
        if full_ring {
            // A whole band: its two rims as loops, no seam (the cylinder is periodic).
            let ring = &region[0];
            let hmin = ring
                .iter()
                .map(|c| c.start().1)
                .fold(f64::INFINITY, f64::min);
            for h_level in [hmin, f64::NAN] {
                let mut lp = Vec::new();
                for c in ring {
                    let (a, b) = (c.start(), c.end());
                    let horizontal = (a.1 - b.1).abs() <= TOL;
                    let at_level = if h_level.is_nan() {
                        (a.1 - hmin).abs() > TOL
                    } else {
                        (a.1 - h_level).abs() <= TOL
                    };
                    if horizontal && at_level {
                        lp.push(side_entry(frame, group, a, b));
                    }
                }
                loops.push(lp);
            }
        } else {
            for ring in &region {
                let mut lp = Vec::new();
                for c in ring {
                    lp.push(side_entry(frame, group, c.start(), c.end()));
                }
                loops.push(lp);
            }
        }
        if flip {
            for lp in &mut loops {
                reverse_loop(lp, frame);
            }
        }
        faces.push(PFace {
            surface: surface.clone(),
            reversed,
            loops,
        });
    }
    Ok(faces)
}

/// The loop entry of one (s, h) segment of a side region lifted onto its carrier.
fn side_entry(frame: &Frame, group: &SideGroup, a: P2, b: P2) -> (Point3, Span) {
    let p = frame.to3(group.carrier.point(a.0), a.1);
    let horizontal = (a.1 - b.1).abs() <= TOL;
    match group.carrier {
        Carrier::Circle { c, .. } if horizontal => (
            p,
            Span::Arc {
                center: frame.to3(c, a.1),
                sweep: b.0 - a.0,
            },
        ),
        _ => (p, Span::Line),
    }
}

/// A loop run the other way.
fn reverse_loop(lp: &mut Vec<(Point3, Span)>, frame: &Frame) {
    let n = lp.len();
    let mut out = Vec::with_capacity(n);
    for i in (0..n).rev() {
        let (_, span) = lp[i];
        let end = span_end(lp[i].0, span, lp[(i + 1) % n].0, frame);
        let span = match span {
            Span::Line => Span::Line,
            Span::Arc { center, sweep } => Span::Arc {
                center,
                sweep: -sweep,
            },
        };
        out.push((end, span));
    }
    *lp = out;
}

/// The end of a span that starts at `p` (the next loop point `next` for a segment).
fn span_end(p: Point3, span: Span, next: Point3, frame: &Frame) -> Point3 {
    match span {
        Span::Line => next,
        Span::Arc { center, sweep } => rotate(p, center, sweep, frame),
    }
}

/// `p` turned about the line through `center` along the prism direction by `angle`.
fn rotate(p: Point3, center: Point3, angle: f64, frame: &Frame) -> Point3 {
    let w = p - center;
    let along = frame.d * w.dot(frame.d);
    let radial = w - along;
    let perp = frame.d.cross(radial);
    center + along + radial * angle.cos() + perp * angle.sin()
}

// ---------------------------------------------------------------------------------------
// the engine
// ---------------------------------------------------------------------------------------

/// True when the engine takes the pair: some face is a cylinder, and both operands are
/// closed and prismatic along that cylinder's axis.
pub(crate) fn applies(target: &BRepBody, tool: &BRepBody) -> bool {
    let Some(d) = direction([target, tool]) else {
        return false;
    };
    let frame = frame_of(d);
    caps_of(&frame, target).is_some() && caps_of(&frame, tool).is_some()
}

fn frame_of(d: Vector3) -> Frame {
    let e1 = cw_geom::conventions::circle_reference_direction(d);
    let e2 = d.cross(e1).normalized();
    Frame {
        o: Point3::ORIGIN,
        e1,
        e2,
        d,
    }
}

/// The shared layout of two prismatic operands: the frame, the cap heights and slabs, the
/// arrangement of every cap boundary with its cells, and which operand holds material in
/// each cell per slab (`[target, tool]`).
struct Prepared {
    frame: Frame,
    levels: Vec<f64>,
    slabs: usize,
    arr: Arr2,
    cells: Cells,
    occupancy: Vec<Vec<[bool; 2]>>,
}

fn prepare(target: &BRepBody, tool: &BRepBody) -> Result<Prepared, BRepError> {
    let d = direction([target, tool])
        .ok_or_else(|| BRepError::internal("prism engine: no cylinder gives a direction"))?;
    let frame = frame_of(d);
    let not_prismatic = || BRepError::internal("prism engine: an operand is not prismatic");
    let caps = [
        caps_of(&frame, target).ok_or_else(not_prismatic)?,
        caps_of(&frame, tool).ok_or_else(not_prismatic)?,
    ];

    // The cap heights, in order.
    let mut levels: Vec<f64> = caps.iter().flatten().map(|c| c.h).collect();
    levels.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    levels.dedup_by(|a, b| (*a - *b).abs() <= TOL);
    let slabs = levels.len().saturating_sub(1);

    let curves: Vec<Curve2> = caps
        .iter()
        .flatten()
        .flat_map(|c| c.rings.iter().flatten().copied())
        .collect();
    let arr = Arr2::build(&curves);
    let cells = cells_of(&arr)?;
    let mut occupancy = vec![vec![[false; 2]; slabs]; cells.points.len()];
    for (ci, &q) in cells.points.iter().enumerate() {
        for (k, &level) in levels.iter().take(slabs).enumerate() {
            for side in 0..2 {
                let mut count = 0i32;
                for cap in &caps[side] {
                    if cap.h <= level + TOL && rings_contain(&cap.rings, q) {
                        count += if cap.up { -1 } else { 1 };
                    }
                }
                occupancy[ci][k][side] = count > 0;
            }
        }
    }
    Ok(Prepared {
        frame,
        levels,
        slabs,
        arr,
        cells,
        occupancy,
    })
}

/// Where two prismatic operands touch without sharing material: the faces of the
/// target that lie on a face of the tool facing the other way, as an open sheet with the
/// target's outward normals. The sheet is empty when the operands do not touch over an
/// area. Each connected piece of the sheet is its own lump.
///
/// # Errors
/// An internal error (code 2) as for [`boolean`].
pub(crate) fn contact(target: &BRepBody, tool: &BRepBody) -> Result<Outcome, BRepError> {
    let Prepared {
        frame,
        levels,
        slabs,
        arr,
        cells,
        occupancy,
    } = prepare(target, tool)?;
    let state = |cell: Option<usize>, k: Option<usize>| match (cell, k) {
        (Some(c), Some(k)) if k < slabs => occupancy[c][k],
        _ => [false, false],
    };
    // Only one operand, and which one.
    let only = |s: [bool; 2], side: usize| s[side] && !s[1 - side];

    let mut faces: Vec<PFace> = Vec::new();
    // Caps: one operand ends at the height and the other starts there.
    for (k, &h) in levels.iter().enumerate() {
        let below = k.checked_sub(1);
        for up in [true, false] {
            let kept = |c: usize| {
                let (b, a) = (state(Some(c), below), state(Some(c), Some(k)));
                // The target's outward normal points up when the target is below.
                if up {
                    only(b, 0) && only(a, 1)
                } else {
                    only(b, 1) && only(a, 0)
                }
            };
            for region in merged(&arr, &cells, &kept) {
                let mut loops: Vec<Vec<(Point3, Span)>> =
                    region.iter().map(|ring| lift(&frame, ring, h)).collect();
                if !up {
                    for lp in &mut loops {
                        reverse_loop(lp, &frame);
                    }
                }
                let normal = if up { frame.d } else { -frame.d };
                faces.push(PFace {
                    surface: Surface::Plane(face_plane(frame.to3((0.0, 0.0), h), normal)?),
                    reversed: false,
                    loops,
                });
            }
        }
    }

    // Sides: a piece with the target alone on one side and the tool alone on the other.
    let mut groups: Vec<SideGroup> = Vec::new();
    for (pi, (_, _, curve)) in arr.pieces.iter().enumerate() {
        let (l, r) = (cells.left[2 * pi], cells.left[2 * pi + 1]);
        let carrier = Carrier::of(curve);
        let increasing = match (carrier, *curve) {
            (Carrier::Line { t, .. }, Curve2::Line { a, b }) => {
                t.0 * (b.0 - a.0) + t.1 * (b.1 - a.1) > 0.0
            }
            (_, Curve2::Arc { sweep, .. }) => sweep > 0.0,
            _ => true,
        };
        for k in 0..slabs {
            let (sl, sr) = (state(l, Some(k)), state(r, Some(k)));
            let target_left = if only(sl, 0) && only(sr, 1) {
                true
            } else if only(sl, 1) && only(sr, 0) {
                false
            } else {
                continue;
            };
            let material_left = target_left == increasing;
            let index = match groups
                .iter()
                .position(|g| g.carrier.same(&carrier) && g.material_left == material_left)
            {
                Some(i) => i,
                None => {
                    groups.push(SideGroup {
                        carrier,
                        material_left,
                        pieces: Vec::new(),
                    });
                    groups.len() - 1
                }
            };
            groups[index]
                .pieces
                .push((*curve, levels[k], levels[k + 1]));
        }
    }
    for group in &groups {
        faces.extend(side_faces(&frame, group)?);
    }

    merge_two_edge_vertices(&mut faces, &frame);
    // Every shell of the sheet is a piece of its own; none bounds material.
    let next = std::cell::Cell::new(0usize);
    let mut outcome = assemble(faces, &frame, &|_| {
        next.set(next.get() + 1);
        Some(next.get())
    })?;
    for shell in &mut outcome.topology.parts_mut().shells {
        shell.closed = false;
    }
    Ok(outcome)
}

/// The boolean of two prismatic operands (see the module documentation).
///
/// # Errors
/// An internal error (code 2) when an operand is not prismatic along a common direction,
/// or when the result cannot be assembled.
pub(crate) fn boolean(target: &BRepBody, tool: &BRepBody, op: Op) -> Result<Outcome, BRepError> {
    let Prepared {
        frame,
        levels,
        slabs,
        arr,
        cells,
        occupancy,
    } = prepare(target, tool)?;
    let result: Vec<Vec<bool>> = occupancy
        .iter()
        .map(|row| {
            row.iter()
                .map(|&[x, y]| match op {
                    Op::Union => x || y,
                    Op::Intersect => x && y,
                    Op::Subtract => x && !y,
                })
                .collect()
        })
        .collect();
    let material = |cell: Option<usize>, k: Option<usize>| match (cell, k) {
        (Some(c), Some(k)) if k < slabs => result[c][k],
        _ => false,
    };

    let mut faces: Vec<PFace> = Vec::new();
    // Caps: where the result changes between the slab below and the slab above.
    for (k, &h) in levels.iter().enumerate() {
        let below = k.checked_sub(1);
        for up in [true, false] {
            let kept = |c: usize| {
                let (b, a) = (material(Some(c), below), material(Some(c), Some(k)));
                if up { b && !a } else { a && !b }
            };
            for region in merged(&arr, &cells, &kept) {
                let mut loops: Vec<Vec<(Point3, Span)>> =
                    region.iter().map(|ring| lift(&frame, ring, h)).collect();
                if !up {
                    for lp in &mut loops {
                        reverse_loop(lp, &frame);
                    }
                }
                let normal = if up { frame.d } else { -frame.d };
                faces.push(PFace {
                    surface: Surface::Plane(face_plane(frame.to3((0.0, 0.0), h), normal)?),
                    reversed: false,
                    loops,
                });
            }
        }
    }

    // Sides: every piece with material on exactly one side, per slab.
    let mut groups: Vec<SideGroup> = Vec::new();
    for (pi, (_, _, curve)) in arr.pieces.iter().enumerate() {
        let (l, r) = (cells.left[2 * pi], cells.left[2 * pi + 1]);
        let carrier = Carrier::of(curve);
        // Whether the piece runs in the carrier's increasing sense.
        let increasing = match (carrier, *curve) {
            (Carrier::Line { t, .. }, Curve2::Line { a, b }) => {
                t.0 * (b.0 - a.0) + t.1 * (b.1 - a.1) > 0.0
            }
            (_, Curve2::Arc { sweep, .. }) => sweep > 0.0,
            _ => true,
        };
        for k in 0..slabs {
            let (ml, mr) = (material(l, Some(k)), material(r, Some(k)));
            if ml == mr {
                continue;
            }
            // The material side relative to the carrier's increasing sense.
            let material_left = ml == increasing;
            let index = match groups
                .iter()
                .position(|g| g.carrier.same(&carrier) && g.material_left == material_left)
            {
                Some(i) => i,
                None => {
                    groups.push(SideGroup {
                        carrier,
                        material_left,
                        pieces: Vec::new(),
                    });
                    groups.len() - 1
                }
            };
            groups[index]
                .pieces
                .push((*curve, levels[k], levels[k + 1]));
        }
    }
    for group in &groups {
        faces.extend(side_faces(&frame, group)?);
    }

    // The connected pieces of material: (cell, slab) nodes joined across every arrangement
    // piece and every cap height where both sides hold material.
    let node = |c: usize, k: usize| c * slabs + k;
    let mut parent: Vec<usize> = (0..cells.points.len() * slabs).collect();
    let join = |parent: &mut Vec<usize>, a: usize, b: usize| {
        let (ra, rb) = (find(parent, a), find(parent, b));
        if ra != rb {
            parent[rb] = ra;
        }
    };
    for pi in 0..arr.pieces.len() {
        if let (Some(l), Some(r)) = (cells.left[2 * pi], cells.left[2 * pi + 1]) {
            for k in 0..slabs {
                if result[l][k] && result[r][k] {
                    join(&mut parent, node(l, k), node(r, k));
                }
            }
        }
    }
    for (c, row) in result.iter().enumerate() {
        for k in 1..slabs {
            if row[k - 1] && row[k] {
                join(&mut parent, node(c, k - 1), node(c, k));
            }
        }
    }

    let roots: Vec<usize> = (0..parent.len()).map(|x| find(&mut parent, x)).collect();

    merge_two_edge_vertices(&mut faces, &frame);
    assemble(faces, &frame, &|p: Point3| {
        // The material piece at a point: its cell and slab.
        let q = frame.to2(p);
        let h = frame.height(p);
        let k = levels.windows(2).position(|w| h > w[0] && h < w[1])?;
        let c = (0..cells.rings.len()).find(|&c| rings_contain(&cells.rings[c], q))?;
        result[c][k].then(|| roots[node(c, k)])
    })
}

// ---------------------------------------------------------------------------------------
// assembly
// ---------------------------------------------------------------------------------------

/// The identity of an edge: its two end vertices (unordered) and its midpoint, which tells
/// apart two curves between the same vertices (the halves of a circle, an arc and its
/// chord).
#[derive(Clone, Copy, Debug)]
struct EdgeKey {
    lo: usize,
    hi: usize,
    mid: Point3,
}

impl EdgeKey {
    fn new(a: usize, b: usize, mid: Point3) -> Self {
        Self {
            lo: a.min(b),
            hi: a.max(b),
            mid,
        }
    }

    fn same(&self, other: &EdgeKey) -> bool {
        self.lo == other.lo && self.hi == other.hi && self.mid.distance_to(other.mid) <= TOL * 10.0
    }
}

fn span_mid(p: Point3, span: Span, next: Point3, frame: &Frame) -> Point3 {
    match span {
        Span::Line => p + (next - p) * 0.5,
        Span::Arc { center, sweep } => rotate(p, center, 0.5 * sweep, frame),
    }
}

fn snap3(points: &mut Vec<Point3>, p: Point3) -> usize {
    if let Some(k) = points.iter().position(|&q| q.distance_to(p) <= TOL * 10.0) {
        return k;
    }
    points.push(p);
    points.len() - 1
}

/// Removes every vertex where exactly two edges meet that lie on one line or one circle:
/// the two edges become one. Repeats until none is left.
fn merge_two_edge_vertices(faces: &mut [PFace], frame: &Frame) {
    loop {
        let mut points: Vec<Point3> = Vec::new();
        // Per vertex: the distinct edges at it, as (key, span kind, the far point).
        let mut at: HashMap<usize, Vec<(EdgeKey, Span, Point3)>> = HashMap::new();
        for face in faces.iter() {
            for lp in &face.loops {
                let n = lp.len();
                for i in 0..n {
                    let (p, span) = lp[i];
                    let next = lp[(i + 1) % n].0;
                    let end = span_end(p, span, next, frame);
                    let (a, b) = (snap3(&mut points, p), snap3(&mut points, end));
                    let key = EdgeKey::new(a, b, span_mid(p, span, next, frame));
                    for (v, far) in [(a, end), (b, p)] {
                        let list = at.entry(v).or_default();
                        if !list.iter().any(|(k, _, _)| k.same(&key)) {
                            list.push((key, span, far));
                        }
                    }
                }
            }
        }
        let removable: Vec<usize> = at
            .iter()
            .filter(|(v, list)| {
                if list.len() != 2 {
                    return false;
                }
                let p = points[**v];
                match (list[0].1, list[1].1) {
                    (Span::Line, Span::Line) => {
                        let (u, w) = (list[0].2 - p, list[1].2 - p);
                        u.cross(w).length() <= 1e-9 * u.length() * w.length() && u.dot(w) < 0.0
                    }
                    (Span::Arc { center: c1, .. }, Span::Arc { center: c2, .. }) => {
                        c1.distance_to(c2) <= TOL * 10.0
                    }
                    _ => false,
                }
            })
            .map(|(v, _)| *v)
            .collect();
        // Collapse the same independent set on both faces of an edge.
        // Otherwise one loop can close into a circle while its neighbour
        // still needs two arcs at the seam of a partial cylindrical wall.
        let mut removable = removable;
        removable.sort_unstable();
        let mut blocked = vec![false; points.len()];
        removable.retain(|&v| {
            if blocked[v] {
                return false;
            }
            let other = |key: EdgeKey| if key.lo == v { key.hi } else { key.lo };
            let edges = &at[&v];
            let a = other(edges[0].0);
            let b = other(edges[1].0);
            if a == b && at[&a].len() > 2 {
                return false;
            }
            blocked[a] = true;
            blocked[b] = true;
            true
        });
        if removable.is_empty() {
            return;
        }
        let mut changed = false;
        for face in faces.iter_mut() {
            for lp in &mut face.loops {
                let mut i = 0;
                while lp.len() > 1 && i < lp.len() {
                    let n = lp.len();
                    let (p, span) = lp[i];
                    let v = snap3(&mut points, p);
                    if !removable.contains(&v) {
                        i += 1;
                        continue;
                    }
                    let prev = (i + n - 1) % n;
                    let merged = match (lp[prev].1, span) {
                        (Span::Line, Span::Line) => Span::Line,
                        // A whole circle only ever closes a loop of its own.
                        (Span::Arc { center, sweep: s1 }, Span::Arc { sweep: s2, .. })
                            if (s1 + s2).abs() < TAU - 1e-9 || n == 2 =>
                        {
                            Span::Arc {
                                center,
                                sweep: s1 + s2,
                            }
                        }
                        _ => {
                            i += 1;
                            continue;
                        }
                    };
                    lp[prev].1 = merged;
                    lp.remove(i);
                    changed = true;
                }
            }
        }
        if !changed {
            return;
        }
    }
}

/// Every coordinate of `p` is finite.
fn finite_point(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// Every component of `v` is finite.
fn finite_vector(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// The plane of a face. The geometry factory accepts non-finite input; a face plane
/// needs a finite origin and a finite, non-zero normal.
fn face_plane(origin: Point3, normal: Vector3) -> Result<Plane, BRepError> {
    if !finite_point(origin) {
        return Err(GeomError::InvalidArgument("argument origin is invalid").into());
    }
    if !finite_vector(normal) {
        return Err(GeomError::InvalidArgument("argument normal is invalid").into());
    }
    Ok(Plane::create(origin, normal)?)
}

/// The cylinder of a face. The geometry factory accepts non-finite input and any axis; a
/// face cylinder needs a finite origin, a finite, non-zero axis and a finite radius of at
/// least 0.
fn face_cylinder(origin: Point3, axis: Vector3, radius: f64) -> Result<Cylinder, BRepError> {
    if !finite_point(origin) {
        return Err(GeomError::InvalidArgument("argument origin is invalid").into());
    }
    if !finite_vector(axis) || axis.is_zero_length() {
        return Err(GeomError::InvalidArgument("argument axis is invalid").into());
    }
    if !(radius.is_finite() && radius >= 0.0) {
        return Err(GeomError::InternalValidation("radius must not be negative").into());
    }
    Ok(Cylinder::create(origin, axis, radius)?)
}
/// The curve of one edge from `p` to `end` along `span`.
fn edge_curve(p: Point3, span: Span, end: Point3, frame: &Frame) -> Result<Curve3D, BRepError> {
    Ok(match span {
        Span::Line => Curve3D::Line(Line3D::create_proper(p, end)?),
        Span::Arc { center, sweep } => {
            let w = p - center;
            let radius = w.length();
            let normal = if sweep >= 0.0 { frame.d } else { -frame.d };
            // A whole circle always runs counter-clockwise about the direction, from its
            // parameter-0 point; the co-edges give the sense.
            if sweep.abs() >= TAU - 1e-9 {
                Curve3D::Circle(Circle3D::create_proper(center, frame.d, radius)?)
            } else {
                Curve3D::Arc(Arc3D::create_proper(
                    center,
                    normal,
                    w.normalized(),
                    radius,
                    0.0,
                    sweep.abs(),
                )?)
            }
        }
    })
}

/// Builds the result topology: vertices snapped, edges shared by matching ends and
/// geometry, shells grouped by edge sharing, and each void shell (material just outside
/// it) put into the lump of the shell around it.
fn assemble(
    faces: Vec<PFace>,
    frame: &Frame,
    component_at: &dyn Fn(Point3) -> Option<usize>,
) -> Result<Outcome, BRepError> {
    let mut topo = Topology::new();
    let body = topo.add_body();
    if faces.is_empty() {
        topo.add_lump(body)
            .map_err(|_| BRepError::internal("prism engine: add_lump"))?;
        return Ok(Outcome {
            topology: topo,
            reversed: Vec::new(),
        });
    }
    // A full circle's vertex sits at its parameter-0 point.
    let mut faces = faces;
    for face in &mut faces {
        for lp in &mut face.loops {
            if lp.len() == 1
                && let Span::Arc { center, .. } = lp[0].1
            {
                let normal = frame.d; // every whole circle runs about +d
                let r = lp[0].0.distance_to(center);
                lp[0].0 = center + cw_geom::conventions::circle_reference_direction(normal) * r;
            }
        }
    }
    let mut points: Vec<Point3> = Vec::new();
    let mut vids: Vec<VertexId> = Vec::new();
    let mut edges: Vec<(EdgeKey, EdgeId, usize)> = Vec::new();
    // Per face, per loop: the (edge, forward) uses.
    let mut uses: Vec<Vec<Vec<(EdgeId, bool)>>> = Vec::with_capacity(faces.len());
    for face in &faces {
        let mut face_uses = Vec::new();
        for lp in &face.loops {
            let n = lp.len();
            let mut loop_uses = Vec::new();
            for i in 0..n {
                let (p, span) = lp[i];
                let next = lp[(i + 1) % n].0;
                let end = span_end(p, span, next, frame);
                let a = snap3(&mut points, p);
                let b = snap3(&mut points, end);
                while vids.len() < points.len() {
                    vids.push(topo.add_vertex(points[vids.len()]));
                }
                if a == b && matches!(span, Span::Line) {
                    continue; // a zero-length step
                }
                let key = EdgeKey::new(a, b, span_mid(p, span, next, frame));
                // A whole circle's edge runs counter-clockwise about +d.
                let (whole, counter_clockwise) = match span {
                    Span::Arc { sweep, .. } => (sweep.abs() >= TAU - 1e-9, sweep > 0.0),
                    Span::Line => (false, true),
                };
                let (edge, forward) = match edges.iter().find(|(k, _, _)| k.same(&key)) {
                    Some(&(_, edge, _)) if whole => (edge, counter_clockwise),
                    Some(&(_, edge, start)) => (edge, start == a),
                    None => {
                        let curve = edge_curve(points[a], span, points[b], frame)?;
                        let edge = topo
                            .add_edge(curve, vids[a], vids[b])
                            .map_err(|_| BRepError::internal("prism engine: add_edge"))?;
                        edges.push((key, edge, a));
                        (edge, !whole || counter_clockwise)
                    }
                };
                loop_uses.push((edge, forward));
            }
            face_uses.push(loop_uses);
        }
        uses.push(face_uses);
    }

    // Shells: faces sharing an edge.
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    let mut first_user: HashMap<EdgeId, usize> = HashMap::new();
    for (fi, face_uses) in uses.iter().enumerate() {
        for &(edge, _) in face_uses.iter().flatten() {
            match first_user.get(&edge) {
                Some(&other) => {
                    let (ra, rb) = (find(&mut parent, fi), find(&mut parent, other));
                    if ra != rb {
                        parent[rb] = ra;
                    }
                }
                None => {
                    first_user.insert(edge, fi);
                }
            }
        }
    }
    let mut shells: Vec<Vec<usize>> = Vec::new();
    let mut shell_of_root: HashMap<usize, usize> = HashMap::new();
    for fi in 0..faces.len() {
        let root = find(&mut parent, fi);
        let si = *shell_of_root.entry(root).or_insert_with(|| {
            shells.push(Vec::new());
            shells.len() - 1
        });
        shells[si].push(fi);
    }

    // Each shell bounds one piece of material, on the side its faces' normals point away
    // from: probe a little way into the face next to the middle of its first edge (the
    // loop runs counter-clockwise about the outward normal, so the face lies on the
    // edge's left), then against the normal. Of the shells around one piece, the outer
    // one holds the others inside its extent; the rest are voids.
    let mut piece: Vec<usize> = vec![usize::MAX; shells.len()];
    let mut size: Vec<f64> = vec![0.0; shells.len()];
    for (si, members) in shells.iter().enumerate() {
        let face = &faces[members[0]];
        let lp = &face.loops[0];
        let (p, span) = lp[0];
        let next = lp[1 % lp.len()].0;
        let mid = span_mid(p, span, next, frame);
        let normal = face_normal(face, mid);
        let into_face = normal.cross(span_tangent(p, span, next, frame));
        piece[si] = component_at(mid + into_face * 1e-5 - normal * 1e-5).ok_or_else(|| {
            BRepError::internal("prism engine: a shell with no material behind it")
        })?;
        let pts: Vec<Point3> = members
            .iter()
            .flat_map(|&f| faces[f].loops.iter().flatten().map(|(q, _)| *q))
            .collect();
        size[si] =
            cw_math::BoundingBox3::from_points(&pts).map_or(0.0, |b| (b.max - b.min).length());
    }
    let mut outer_of: HashMap<usize, usize> = HashMap::new();
    for si in 0..shells.len() {
        let best = outer_of.entry(piece[si]).or_insert(si);
        if size[si] > size[*best] {
            *best = si;
        }
    }
    let void: Vec<bool> = (0..shells.len())
        .map(|si| outer_of[&piece[si]] != si)
        .collect();
    // One lump per outer shell; each void joins the lump of the outer shell around the
    // same piece of material.
    let mut lumps: HashMap<usize, cw_topology::LumpId> = HashMap::new();
    for si in (0..shells.len()).filter(|&s| !void[s]) {
        let lump = topo
            .add_lump(body)
            .map_err(|_| BRepError::internal("prism engine: add_lump"))?;
        lumps.insert(piece[si], lump);
    }
    let mut reversed = Vec::new();
    for (si, members) in shells.iter().enumerate() {
        let lump = *lumps
            .get(&piece[si])
            .ok_or_else(|| BRepError::internal("prism engine: a void with no shell around it"))?;
        let shell = topo
            .add_shell(lump, true)
            .map_err(|_| BRepError::internal("prism engine: add_shell"))?;
        for &fi in members {
            let face = topo
                .add_face(faces[fi].surface.clone(), shell)
                .map_err(|_| BRepError::internal("prism engine: add_face"))?;
            if faces[fi].reversed {
                reversed.push(face);
            }
            for loop_uses in &uses[fi] {
                let loop_id: LoopId = topo
                    .add_loop(face)
                    .map_err(|_| BRepError::internal("prism engine: add_loop"))?;
                for &(edge, forward) in loop_uses {
                    topo.add_coedge(edge, loop_id, forward)
                        .map_err(|_| BRepError::internal("prism engine: add_coedge"))?;
                }
            }
        }
        if void[si] {
            topo.parts_mut().shells[shell.index() as usize].void = true;
        }
    }
    Ok(Outcome {
        topology: topo,
        reversed,
    })
}

/// The outward normal of a result face at a point on it.
fn face_normal(face: &PFace, p: Point3) -> Vector3 {
    let n = match &face.surface {
        Surface::Plane(plane) => plane.unit_normal(),
        Surface::Cylinder(c) => {
            let axis = c.axis().normalized();
            let w = p - c.origin();
            (w - axis * w.dot(axis)).normalized()
        }
        _ => Vector3::new(0.0, 0.0, 0.0),
    };
    if face.reversed { -n } else { n }
}

/// The unit direction of a span at its middle.
fn span_tangent(p: Point3, span: Span, next: Point3, frame: &Frame) -> Vector3 {
    match span {
        Span::Line => (next - p).normalized(),
        Span::Arc { center, sweep } => {
            let mid = rotate(p, center, 0.5 * sweep, frame);
            let w = mid - center;
            let radial = w - frame.d * w.dot(frame.d);
            (frame.d.cross(radial) * sweep.signum()).normalized()
        }
    }
}
