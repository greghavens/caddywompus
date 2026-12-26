//! The outline of a mesh projected onto a plane (§7.3 `silhouette`).
//!
//! The mesh is turned into the plane's frame and its coordinates are rounded onto an
//! integer grid; everything after that is exact:
//!
//! 1. Triangles that project to no area are dropped, and nodes that project to the same
//!    grid point are merged. Points are numbered in ascending (x, y) order.
//! 2. An edge is a candidate outline edge when it has one triangle, or when its triangles
//!    all lie on the same side of it. It remembers that side.
//! 3. Candidate edges are split where a point lies inside them and where two of them cross.
//!    A crossing point that is not already a point is numbered after all the others, in
//!    ascending (x, y) order.
//! 4. A piece of an edge stays only when its midpoint is not covered: it is not strictly
//!    inside any projected triangle, and no triangle it lies on reaches over to the side
//!    away from its own triangles.
//! 5. The kept pieces, each running with its triangles on its left, are linked into
//!    closed loops; points left with no way on are pruned.
//! 6. The loops are listed in order of their first edge: the remaining edge with the
//!    smallest (higher point, lower point) number pair starts the next loop, which runs
//!    the way its edges do.
//!
//! Each point goes back to 3D through the plane's frame and is stored at single precision,
//! as the outline mesh keeps its points. Each loop is returned closed, its first point
//! repeated at the end.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use num_bigint::BigInt;
use num_integer::Integer;
use num_traits::{Signed, ToPrimitive, Zero};

/// The grid the plane coordinates are rounded onto: `2^25` steps per `scale`.
const GRID: f64 = 33_554_432.0;

/// A point of the plane in homogeneous integer coordinates, `(x / w, y / w)` with `w > 0`
/// and the three numbers sharing no common factor.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Exact {
    x: BigInt,
    y: BigInt,
    w: BigInt,
}

impl Exact {
    fn grid(x: i64, y: i64) -> Self {
        Self {
            x: BigInt::from(x),
            y: BigInt::from(y),
            w: BigInt::from(1),
        }
    }

    /// `(x, y, w)` with the sign moved onto `x` and `y` and the common factor removed.
    fn reduced(mut x: BigInt, mut y: BigInt, mut w: BigInt) -> Self {
        if w.is_negative() {
            x = -x;
            y = -y;
            w = -w;
        }
        let g = x.gcd(&y).gcd(&w);
        if !g.is_zero() && g != BigInt::from(1) {
            x /= &g;
            y /= &g;
            w /= &g;
        }
        Self { x, y, w }
    }

    /// Lexicographic (x, then y) order of the points the coordinates stand for.
    fn cmp_xy(&self, other: &Self) -> Ordering {
        (&self.x * &other.w)
            .cmp(&(&other.x * &self.w))
            .then_with(|| (&self.y * &other.w).cmp(&(&other.y * &self.w)))
    }

    fn same_point(&self, other: &Self) -> bool {
        self.cmp_xy(other) == Ordering::Equal
    }
}

/// The sign of the turn `a → b → c`: `1` anticlockwise, `-1` clockwise, `0` in line.
fn orient(a: &Exact, b: &Exact, c: &Exact) -> i32 {
    let det = &a.x * (&b.y * &c.w - &c.y * &b.w) - &b.x * (&a.y * &c.w - &c.y * &a.w)
        + &c.x * (&a.y * &b.w - &b.y * &a.w);
    sign(&det)
}

fn sign(v: &BigInt) -> i32 {
    if v.is_positive() {
        1
    } else if v.is_negative() {
        -1
    } else {
        0
    }
}

/// `v` rounded to the nearest double, ties to even.
fn to_f64_nearest(v: &BigInt) -> f64 {
    if let Some(small) = v.to_i64()
        && small.unsigned_abs() < (1u64 << 53)
    {
        #[allow(clippy::cast_precision_loss)]
        return small as f64;
    }
    let negative = v.is_negative();
    let magnitude = v.magnitude();
    let bits = magnitude.bits();
    // Keep 54 bits (the 53 of the result and one rounding bit) and note whether
    // anything below them is set.
    let shift = bits - 54;
    let top: u64 = (magnitude >> shift).to_u64().unwrap_or(0);
    let sticky = magnitude.trailing_zeros().is_some_and(|tz| tz < shift);
    let mut mantissa = top >> 1;
    let round = top & 1 == 1;
    if round && (sticky || mantissa & 1 == 1) {
        mantissa += 1;
    }
    #[allow(clippy::cast_precision_loss, clippy::cast_possible_wrap)]
    let value = mantissa as f64 * 2f64.powi((shift + 1) as i32);
    if negative { -value } else { value }
}

/// A candidate outline edge: its end points, the side its triangles lie on and the
/// triangles it borders.
#[derive(Clone, Debug)]
struct Edge {
    a: usize,
    b: usize,
    side: i32,
}

/// The plane frame: unit normal `n`, and `u`, `v` across it.
struct Frame {
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    n: [f64; 3],
}

fn normalize(a: [f64; 3]) -> Option<[f64; 3]> {
    let len = ((a[0] * a[0] + a[1] * a[1]) + a[2] * a[2]).sqrt();
    (len != 0.0).then(|| [a[0] / len, a[1] / len, a[2] / len])
}

impl Frame {
    /// `u` is the first axis when the normal lies along an axis; otherwise the longest of
    /// four fixed combinations of the normal's components (the first of equals). `v` is
    /// `n × u`; both are then made unit length.
    fn new(origin: [f64; 3], normal: [f64; 3]) -> Option<Self> {
        let n = normalize(normal)?;
        let [x, y, z] = n;
        let u = if x == 0.0 && y == 0.0 {
            [1.0, 0.0, 0.0]
        } else if x == 0.0 && z == 0.0 {
            [0.0, 0.0, 1.0]
        } else if y == 0.0 && z == 0.0 {
            [0.0, 1.0, 0.0]
        } else {
            let candidates = [
                [-y - z, z + x, x - y],
                [y - z, z - x, x - y],
                [y - z, -z - x, x + y],
                [z + y, z - x, -x - y],
            ];
            let mut best = 0.0;
            let mut pick = [0.0; 3];
            for c in candidates {
                let q = c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
                if q != 0.0 && best < q {
                    best = q;
                    pick = c;
                }
            }
            pick
        };
        let v = [
            n[1] * u[2] - u[1] * n[2],
            u[0] * n[2] - u[2] * n[0],
            u[1] * n[0] - u[0] * n[1],
        ];
        Some(Self {
            origin,
            u: normalize(u)?,
            v: normalize(v)?,
            n,
        })
    }

    /// A point in the frame: `(p − origin)` against `u`, `v` and `n`, each sum in the
    /// order the reference forms it.
    fn to_frame(&self, p: [f64; 3]) -> [f64; 3] {
        let d = [
            p[0] - self.origin[0],
            p[1] - self.origin[1],
            p[2] - self.origin[2],
        ];
        let (u, v, n) = (self.u, self.v, self.n);
        [
            (d[0] * u[0] + d[1] * u[1]) + d[2] * u[2],
            (d[1] * v[1] + d[0] * v[0]) + d[2] * v[2],
            (d[0] * n[0] + d[1] * n[1]) + d[2] * n[2],
        ]
    }

    /// A plane point `(x, y)` back in space: `((y·v + x·u) + 0·n) + origin`.
    fn out_of_frame(&self, x: f64, y: f64) -> [f64; 3] {
        let (u, v, n) = (self.u, self.v, self.n);
        std::array::from_fn(|k| ((y * v[k] + x * u[k]) + 0.0 * n[k]) + self.origin[k])
    }
}

/// The `e` of `v = m·2^e` with `0.5 ≤ m < 1` (frexp); 0 for zero.
fn frexp_exponent(v: f64) -> i32 {
    if v == 0.0 || !v.is_finite() {
        return 0;
    }
    let bits = v.to_bits();
    #[allow(clippy::cast_possible_truncation)]
    let biased = ((bits >> 52) & 0x7ff) as i32;
    if biased == 0 {
        // Subnormal: scale up into the normal range first.
        return frexp_exponent(v * 2f64.powi(64)) - 64;
    }
    biased - 1022
}

/// Rounds half away from zero, as `lround` does.
#[allow(clippy::cast_possible_truncation)]
fn round_half_away(v: f64) -> i64 {
    v.round() as i64
}

/// The outline loops of the triangles `tris` over `nodes` projected onto the plane through
/// `origin` with normal `normal`, each closed (first point repeated last). `None` when the
/// normal has no length or there are no triangles.
#[must_use]
pub fn outline(
    nodes: &[[f32; 3]],
    tris: &[[usize; 3]],
    origin: [f32; 3],
    normal: [f32; 3],
) -> Option<Vec<Vec<[f32; 3]>>> {
    if tris.is_empty() {
        return None;
    }
    let frame = Frame::new(origin.map(f64::from), normal.map(f64::from))?;
    let placed: Vec<[f64; 3]> = nodes
        .iter()
        .map(|p| frame.to_frame(p.map(f64::from)))
        .collect();
    let largest = placed
        .iter()
        .flatten()
        .fold(0.0f64, |m, c| if c.abs() > m { c.abs() } else { m });
    let scale = 2f64.powi(frexp_exponent(largest));
    let grid: Vec<[i64; 3]> = placed
        .iter()
        .map(|p| p.map(|c| round_half_away(c * GRID / scale)))
        .collect();

    // 1. Drop flat triangles; merge nodes on the same grid point, numbered in (x, y) order.
    let mut order: Vec<usize> = (0..nodes.len()).collect();
    order.sort_by_key(|&i| grid[i]);
    let mut point_of = vec![0usize; nodes.len()];
    let mut points: Vec<Exact> = Vec::new();
    let mut at_grid: Vec<(i64, i64)> = Vec::new();
    for &i in &order {
        let xy = (grid[i][0], grid[i][1]);
        if at_grid.last() != Some(&xy) {
            points.push(Exact::grid(xy.0, xy.1));
            at_grid.push(xy);
        }
        point_of[i] = points.len() - 1;
    }
    let faces: Vec<[usize; 3]> = tris
        .iter()
        .map(|t| t.map(|i| point_of[i]))
        .filter(|t| orient(&points[t[0]], &points[t[1]], &points[t[2]]) != 0)
        .collect();

    // 2. Candidate edges, in ascending (lower, higher) point order.
    let mut sides: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for f in &faces {
        for (a, b, c) in [(f[0], f[1], f[2]), (f[1], f[2], f[0]), (f[2], f[0], f[1])] {
            sides.entry((a.min(b), a.max(b))).or_default().push(c);
        }
    }
    let mut edges: Vec<Edge> = Vec::new();
    for ((a, b), thirds) in &sides {
        let signs: Vec<i32> = thirds
            .iter()
            .map(|&c| orient(&points[*a], &points[*b], &points[c]))
            .collect();
        let above = signs.iter().any(|&s| s > 0);
        let below = signs.iter().any(|&s| s < 0);
        if signs.len() == 1 || above != below {
            edges.push(Edge {
                a: *a,
                b: *b,
                side: *signs.last().unwrap_or(&0),
            });
        }
    }

    // 3. Split the edges at points inside them and where they cross.
    let original = points.len();
    let mut on_edge: Vec<Vec<usize>> = vec![Vec::new(); edges.len()];
    let boxes: Vec<[i64; 4]> = edges
        .iter()
        .map(|e| {
            let (pa, pb) = (at_grid[e.a], at_grid[e.b]);
            [
                pa.0.min(pb.0),
                pa.1.min(pb.1),
                pa.0.max(pb.0),
                pa.1.max(pb.1),
            ]
        })
        .collect();
    for (p, pt) in points.iter().enumerate() {
        let (px, py) = at_grid[p];
        for (e, edge) in edges.iter().enumerate() {
            let bx = boxes[e];
            if p != edge.a
                && p != edge.b
                && (bx[0]..=bx[2]).contains(&px)
                && (bx[1]..=bx[3]).contains(&py)
                && strictly_inside(&points[edge.a], &points[edge.b], pt)
            {
                on_edge[e].push(p);
            }
        }
    }
    let mut crossings: Vec<(usize, Exact)> = Vec::new();
    for i in 0..edges.len() {
        for j in 0..i {
            let (ei, ej) = (&edges[i], &edges[j]);
            let (bi, bj) = (boxes[i], boxes[j]);
            if ei.a == ej.a
                || ei.a == ej.b
                || ei.b == ej.a
                || ei.b == ej.b
                || bi[2] < bj[0]
                || bj[2] < bi[0]
                || bi[3] < bj[1]
                || bj[3] < bi[1]
            {
                continue;
            }
            if let Some(x) = crossing(&points[ei.a], &points[ei.b], &points[ej.a], &points[ej.b]) {
                if points[..original].iter().any(|p| p.same_point(&x)) {
                    continue;
                }
                crossings.push((i, x.clone()));
                crossings.push((j, x));
            }
        }
    }
    let mut fresh: Vec<Exact> = crossings.iter().map(|(_, x)| x.clone()).collect();
    fresh.sort_by(Exact::cmp_xy);
    fresh.dedup_by(|a, b| a.same_point(b));
    for x in &fresh {
        points.push(x.clone());
    }
    for (e, x) in &crossings {
        let id = original + fresh.binary_search_by(|p| p.cmp_xy(x)).unwrap_or_default();
        on_edge[*e].push(id);
    }
    let mut pieces: Vec<Edge> = Vec::new();
    for (e, edge) in edges.iter().enumerate() {
        let mut inner = on_edge[e].clone();
        inner.sort_unstable();
        inner.dedup();
        let (pa, pb) = (&points[edge.a], &points[edge.b]);
        let along_x = !(&pa.x * &pb.w == &pb.x * &pa.w);
        let key = |p: &Exact| -> (BigInt, BigInt) {
            if along_x {
                (p.x.clone(), p.w.clone())
            } else {
                (p.y.clone(), p.w.clone())
            }
        };
        let forward = {
            let (ka, kb) = (key(pa), key(pb));
            &ka.0 * &kb.1 < &kb.0 * &ka.1
        };
        inner.sort_by(|&i, &j| {
            let (ki, kj) = (key(&points[i]), key(&points[j]));
            let o = (&ki.0 * &kj.1).cmp(&(&kj.0 * &ki.1));
            if forward { o } else { o.reverse() }
        });
        let mut chain = vec![edge.a];
        chain.extend(inner);
        chain.push(edge.b);
        for w in chain.windows(2) {
            pieces.push(Edge {
                a: w[0],
                b: w[1],
                side: edge.side,
            });
        }
    }

    // 4. Keep the pieces whose midpoint is not covered.
    let face_boxes: Vec<[i64; 4]> = faces
        .iter()
        .map(|f| {
            let c = f.map(|i| at_grid[i]);
            [
                c[0].0.min(c[1].0).min(c[2].0),
                c[0].1.min(c[1].1).min(c[2].1),
                c[0].0.max(c[1].0).max(c[2].0),
                c[0].1.max(c[1].1).max(c[2].1),
            ]
        })
        .collect();
    let kept: Vec<&Edge> = pieces
        .iter()
        .filter(|piece| !covered(piece, &points, &faces, &face_boxes))
        .collect();

    // 5. Link the pieces, each running with its triangles on its left, and prune the
    // points with no way on.
    let mut out_links: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for piece in &kept {
        let (from, to) = if piece.side == -1 {
            (piece.b, piece.a)
        } else {
            (piece.a, piece.b)
        };
        out_links.entry(from).or_default();
        out_links.entry(to).or_default();
        out_links.get_mut(&from)?.push(to);
    }
    prune_dead_ends(&mut out_links);

    // 6. Walk the loops: each starts at the remaining edge with the smallest
    // (higher, lower) point pair and runs the way its edges do.
    let mut remaining: BTreeSet<((usize, usize), usize, usize)> = BTreeSet::new();
    for (&from, tos) in &out_links {
        for &to in tos {
            remaining.insert(((from.max(to), from.min(to)), from, to));
        }
    }
    let mut loops: Vec<Vec<usize>> = Vec::new();
    while let Some(&first) = remaining.iter().next() {
        remaining.remove(&first);
        let (_, start, mut at) = first;
        let mut lp = vec![start];
        while at != start {
            lp.push(at);
            let next = remaining.iter().find(|(_, from, _)| *from == at).copied()?;
            remaining.remove(&next);
            at = next.2;
        }
        loops.push(lp);
    }

    let to_space = |p: &Exact| -> [f32; 3] {
        let w = to_f64_nearest(&p.w) * GRID;
        let x = to_f64_nearest(&p.x) * scale / w;
        let y = to_f64_nearest(&p.y) * scale / w;
        #[allow(clippy::cast_possible_truncation)]
        frame.out_of_frame(x, y).map(|c| c as f32)
    };
    Some(
        loops
            .into_iter()
            .map(|lp| {
                let mut pts: Vec<[f32; 3]> = lp.iter().map(|&i| to_space(&points[i])).collect();
                pts.push(pts[0]);
                pts
            })
            .collect(),
    )
}

/// True when `p` lies strictly between `a` and `b` on the line through them.
fn strictly_inside(a: &Exact, b: &Exact, p: &Exact) -> bool {
    if orient(a, b, p) != 0 {
        return false;
    }
    // Per coordinate: the step from a to b and from a to p, over a common positive
    // denominator.
    let steps = [(&a.x, &b.x, &p.x), (&a.y, &b.y, &p.y)];
    steps.iter().all(|(ca, cb, cp)| {
        let d = *cb * &a.w * &p.w - *ca * &b.w * &p.w;
        let e = *cp * &a.w * &b.w - *ca * &b.w * &p.w;
        if d.is_zero() {
            e.is_zero()
        } else {
            sign(&d) == sign(&e) && !e.is_zero() && e.abs() < d.abs()
        }
    })
}

/// Where the segments `a–b` and `c–d` cross strictly inside both, as
/// `a·(den − num) + b·num` over `den`.
fn crossing(a: &Exact, b: &Exact, c: &Exact, d: &Exact) -> Option<Exact> {
    // Every candidate edge runs between grid points (w = 1).
    let d1 = (&b.x - &a.x, &b.y - &a.y);
    let d2 = (&d.x - &c.x, &d.y - &c.y);
    let den = &d1.0 * &d2.1 - &d1.1 * &d2.0;
    if den.is_zero() {
        return None;
    }
    let w = (&c.x - &a.x, &c.y - &a.y);
    let num_t = &w.0 * &d2.1 - &w.1 * &d2.0;
    let num_s = &w.0 * &d1.1 - &w.1 * &d1.0;
    let inside = |num: &BigInt| {
        if den.is_positive() {
            num.is_positive() && num < &den
        } else {
            num.is_negative() && num > &den
        }
    };
    if !inside(&num_t) || !inside(&num_s) {
        return None;
    }
    let keep = &den - &num_t;
    Some(Exact::reduced(
        &a.x * &keep + &b.x * &num_t,
        &a.y * &keep + &b.y * &num_t,
        den,
    ))
}

/// True when the midpoint of `piece` is covered: strictly inside a projected triangle, or
/// on one that reaches over to the side of the piece away from its own triangles.
fn covered(piece: &Edge, points: &[Exact], faces: &[[usize; 3]], boxes: &[[i64; 4]]) -> bool {
    let (a, b) = (&points[piece.a], &points[piece.b]);
    let mid = Exact::reduced(
        &a.x * &b.w + &b.x * &a.w,
        &a.y * &b.w + &b.y * &a.w,
        BigInt::from(2) * &a.w * &b.w,
    );
    // The midpoint to within a grid step, to pass over triangles far from it.
    let w = to_f64_nearest(&mid.w);
    let (mx, my) = (to_f64_nearest(&mid.x) / w, to_f64_nearest(&mid.y) / w);
    faces.iter().zip(boxes).any(|(f, bx)| {
        #[allow(clippy::cast_precision_loss)]
        let near = mx >= bx[0] as f64 - 1.0
            && mx <= bx[2] as f64 + 1.0
            && my >= bx[1] as f64 - 1.0
            && my <= bx[3] as f64 + 1.0;
        if !near {
            return false;
        }
        let mut t = [&points[f[0]], &points[f[1]], &points[f[2]]];
        if orient(t[0], t[1], t[2]) < 0 {
            t.swap(0, 1);
        }
        let turns: Vec<i32> = (0..3).map(|k| orient(t[k], t[(k + 1) % 3], &mid)).collect();
        if turns.iter().all(|&s| s > 0) {
            return true;
        }
        if turns.iter().any(|&s| s < 0) {
            return false;
        }
        t.iter().any(|q| orient(a, b, q) == -piece.side)
    })
}

/// Removes, again and again, every point with no link out, with the links into it.
fn prune_dead_ends(links: &mut BTreeMap<usize, Vec<usize>>) {
    loop {
        let dead: Vec<usize> = links
            .iter()
            .filter(|(_, tos)| tos.is_empty())
            .map(|(&p, _)| p)
            .collect();
        if dead.is_empty() {
            return;
        }
        for p in &dead {
            links.remove(p);
        }
        for tos in links.values_mut() {
            tos.retain(|t| !dead.contains(t));
        }
    }
}
