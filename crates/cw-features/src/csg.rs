//! `csg.rs`: Boolean operations on planar polyhedral solids, for the
//! sketch-driven computes that join or cut planar bodies (M-Z §9.2 rib, §9.4
//! shell).
//!
//! The method is the binary space partition of the boundary polygons: each
//! operand's faces are triangulated into convex polygons, every polygon of one
//! operand is clipped against the partition tree of the other, and the
//! surviving pieces are the boundary of the result. Coplanar touching faces
//! (a rib standing on a wall, a cavity reaching a removed face) are handled by
//! the orientation of the coplanar pieces, so union, difference and
//! intersection all keep a closed boundary.
//!
//! The pieces are then merged back into maximal planar faces: pieces of one
//! plane are joined by cancelling the edges they share (after splitting every
//! edge at the vertices that lie on it), the remaining edges are chained into
//! loops (outer loops counter-clockwise about the outward normal, holes
//! clockwise), and a vertex that only splits a straight edge is dropped. The
//! result is built with [`build_topology`] and passes the structural checks.

use std::collections::HashMap;

use cw_brep::BRepBody;
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, Topology};

use crate::error::FeatureError;
use crate::polyhedral::{PlanarFace, ShellSpec, build_topology, newell, outward_faces};

/// Combine two planar boundary representations.
pub(crate) fn combine(a: &BRepBody, b: &BRepBody, op: CsgOp) -> Result<BRepBody, FeatureError> {
    let left = body_polygons(a.topology(), a.body_id())?;
    let right = body_polygons(b.topology(), b.body_id())?;
    let solid = polygons_to_solid(&csg(left, right, op))?;
    Ok(BRepBody::from_built_topology(solid.topology))
}

/// The distance under which a point lies on a partition plane (cm).
const EPS: f64 = 1e-9;

/// The distance under which two result vertices are merged (cm).
const MERGE_TOL: f64 = 1e-7;

/// The Boolean operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CsgOp {
    /// The union of the two solids.
    Union,
    /// The first solid minus the second.
    Subtract,
    /// The common part of the two solids.
    Intersect,
}

/// An oriented plane `n · x = w`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct CsgPlane {
    n: Vector3,
    w: f64,
}

impl CsgPlane {
    fn flipped(self) -> Self {
        Self {
            n: -self.n,
            w: -self.w,
        }
    }

    fn distance(&self, p: Point3) -> f64 {
        self.n.dot(p.as_vector()) - self.w
    }
}

/// A convex boundary polygon, counter-clockwise about its plane's normal
/// (which points out of the solid).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Polygon {
    points: Vec<Point3>,
    plane: CsgPlane,
}

impl Polygon {
    fn flip(&mut self) {
        self.points.reverse();
        self.plane = self.plane.flipped();
    }

    /// The vertices, counter-clockwise about the outward normal.
    pub(crate) fn points(&self) -> &[Point3] {
        &self.points
    }

    /// The mean of the vertices: inside the polygon, which is convex.
    pub(crate) fn center(&self) -> Point3 {
        let mut sum = Vector3::new(0.0, 0.0, 0.0);
        for p in &self.points {
            sum += p.as_vector();
        }
        Point3::ORIGIN + sum / self.points.len().max(1) as f64
    }

    /// Whether `p` lies on this polygon, within `tol` of its plane and inside
    /// its edges.
    pub(crate) fn contains(&self, p: Point3, tol: f64) -> bool {
        if self.plane.distance(p).abs() > tol {
            return false;
        }
        let n = self.plane.n;
        let m = self.points.len();
        (0..m).all(|i| {
            let a = self.points[i];
            let b = self.points[(i + 1) % m];
            (b - a).cross(p - a).dot(n) >= -tol * (b - a).length().max(1.0)
        })
    }
}

/// The boundary polygons of the box spanned by the orthonormal right-handed
/// frame `(u, v, n)` at `origin` over the ranges `ru`, `rv` and `rn`.
pub(crate) fn cuboid_polygons(
    origin: Point3,
    (u, v, n): (Vector3, Vector3, Vector3),
    ru: [f64; 2],
    rv: [f64; 2],
    rn: [f64; 2],
) -> Vec<Polygon> {
    let c = |i: usize, j: usize, k: usize| origin + u * ru[i] + v * rv[j] + n * rn[k];
    let faces = [
        (-u, [c(0, 0, 0), c(0, 0, 1), c(0, 1, 1), c(0, 1, 0)]),
        (u, [c(1, 0, 0), c(1, 1, 0), c(1, 1, 1), c(1, 0, 1)]),
        (-v, [c(0, 0, 0), c(1, 0, 0), c(1, 0, 1), c(0, 0, 1)]),
        (v, [c(0, 1, 0), c(0, 1, 1), c(1, 1, 1), c(1, 1, 0)]),
        (-n, [c(0, 0, 0), c(0, 1, 0), c(1, 1, 0), c(1, 0, 0)]),
        (n, [c(0, 0, 1), c(1, 0, 1), c(1, 1, 1), c(0, 1, 1)]),
    ];
    faces
        .into_iter()
        .flat_map(|(normal, ring)| face_polygons(normal, &[ring.to_vec()]))
        .collect()
}

/// How a polygon sits against a partition plane.
enum Split {
    CoplanarFront(Polygon),
    CoplanarBack(Polygon),
    Front(Polygon),
    Back(Polygon),
    Spanning(Option<Polygon>, Option<Polygon>),
}

const COPLANAR: u8 = 0;
const FRONT: u8 = 1;
const BACK: u8 = 2;
const SPANNING: u8 = 3;

fn split(plane: CsgPlane, polygon: Polygon) -> Split {
    let kinds: Vec<u8> = polygon
        .points
        .iter()
        .map(|p| {
            let t = plane.distance(*p);
            if t < -EPS {
                BACK
            } else if t > EPS {
                FRONT
            } else {
                COPLANAR
            }
        })
        .collect();
    let kind = kinds.iter().fold(0, |acc, k| acc | k);
    match kind {
        COPLANAR => {
            if plane.n.dot(polygon.plane.n) > 0.0 {
                Split::CoplanarFront(polygon)
            } else {
                Split::CoplanarBack(polygon)
            }
        }
        FRONT => Split::Front(polygon),
        BACK => Split::Back(polygon),
        _ => {
            let n = polygon.points.len();
            let mut f = Vec::with_capacity(n + 1);
            let mut b = Vec::with_capacity(n + 1);
            for i in 0..n {
                let j = (i + 1) % n;
                let (ti, tj) = (kinds[i], kinds[j]);
                let (vi, vj) = (polygon.points[i], polygon.points[j]);
                if ti != BACK {
                    f.push(vi);
                }
                if ti != FRONT {
                    b.push(vi);
                }
                if (ti | tj) == SPANNING {
                    let t = (plane.w - plane.n.dot(vi.as_vector())) / plane.n.dot(vj - vi);
                    let v = vi + (vj - vi) * t;
                    f.push(v);
                    b.push(v);
                }
            }
            let piece = |points: Vec<Point3>| {
                (points.len() >= 3).then_some(Polygon {
                    points,
                    plane: polygon.plane,
                })
            };
            Split::Spanning(piece(f), piece(b))
        }
    }
}

/// A node of the partition tree.
#[derive(Clone, Debug, Default)]
struct Node {
    plane: Option<CsgPlane>,
    front: Option<Box<Node>>,
    back: Option<Box<Node>>,
    polygons: Vec<Polygon>,
}

impl Node {
    fn new(polygons: Vec<Polygon>) -> Self {
        let mut node = Self::default();
        node.build(polygons);
        node
    }

    fn invert(&mut self) {
        for p in &mut self.polygons {
            p.flip();
        }
        self.plane = self.plane.map(CsgPlane::flipped);
        if let Some(f) = &mut self.front {
            f.invert();
        }
        if let Some(b) = &mut self.back {
            b.invert();
        }
        std::mem::swap(&mut self.front, &mut self.back);
    }

    /// The parts of `polygons` outside this node's solid.
    fn clip_polygons(&self, polygons: Vec<Polygon>) -> Vec<Polygon> {
        let Some(plane) = self.plane else {
            return polygons;
        };
        let mut front = Vec::new();
        let mut back = Vec::new();
        for p in polygons {
            match split(plane, p) {
                Split::CoplanarFront(p) | Split::Front(p) => front.push(p),
                Split::CoplanarBack(p) | Split::Back(p) => back.push(p),
                Split::Spanning(f, b) => {
                    front.extend(f);
                    back.extend(b);
                }
            }
        }
        let mut front = match &self.front {
            Some(node) => node.clip_polygons(front),
            None => front,
        };
        let back = match &self.back {
            Some(node) => node.clip_polygons(back),
            None => Vec::new(),
        };
        front.extend(back);
        front
    }

    fn clip_to(&mut self, other: &Self) {
        self.polygons = other.clip_polygons(std::mem::take(&mut self.polygons));
        if let Some(f) = &mut self.front {
            f.clip_to(other);
        }
        if let Some(b) = &mut self.back {
            b.clip_to(other);
        }
    }

    fn all_polygons(&self) -> Vec<Polygon> {
        let mut out = self.polygons.clone();
        if let Some(f) = &self.front {
            out.extend(f.all_polygons());
        }
        if let Some(b) = &self.back {
            out.extend(b.all_polygons());
        }
        out
    }

    fn build(&mut self, polygons: Vec<Polygon>) {
        let Some(first) = polygons.first() else {
            return;
        };
        let plane = *self.plane.get_or_insert(first.plane);
        let mut front = Vec::new();
        let mut back = Vec::new();
        for p in polygons {
            match split(plane, p) {
                Split::CoplanarFront(p) | Split::CoplanarBack(p) => self.polygons.push(p),
                Split::Front(p) => front.push(p),
                Split::Back(p) => back.push(p),
                Split::Spanning(f, b) => {
                    front.extend(f);
                    back.extend(b);
                }
            }
        }
        if !front.is_empty() {
            self.front.get_or_insert_with(Box::default).build(front);
        }
        if !back.is_empty() {
            self.back.get_or_insert_with(Box::default).build(back);
        }
    }
}

/// Applies a Boolean operation to two closed polygon sets.
pub(crate) fn csg(a: Vec<Polygon>, b: Vec<Polygon>, op: CsgOp) -> Vec<Polygon> {
    let mut a = Node::new(a);
    let mut b = Node::new(b);
    match op {
        CsgOp::Union => {
            a.clip_to(&b);
            b.clip_to(&a);
            b.invert();
            b.clip_to(&a);
            b.invert();
            a.build(b.all_polygons());
        }
        CsgOp::Subtract => {
            a.invert();
            a.clip_to(&b);
            b.clip_to(&a);
            b.invert();
            b.clip_to(&a);
            b.invert();
            a.build(b.all_polygons());
            a.invert();
        }
        CsgOp::Intersect => {
            a.invert();
            b.clip_to(&a);
            b.invert();
            a.clip_to(&b);
            b.clip_to(&a);
            a.build(b.all_polygons());
            a.invert();
        }
    }
    a.all_polygons()
}

// ---------------------------------------------------------------------------
// From faces to polygons
// ---------------------------------------------------------------------------

/// An orthonormal frame of a plane: `(u, v)` with `u × v = n`.
fn plane_frame(n: Vector3) -> (Vector3, Vector3) {
    let seed = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let u = (seed - n * seed.dot(n)).normalized();
    (u, n.cross(u))
}

type P2 = (f64, f64);

fn cross2(o: P2, a: P2, b: P2) -> f64 {
    (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
}

fn area2(points: &[P2]) -> f64 {
    let n = points.len();
    (0..n)
        .map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            a.0 * b.1 - b.0 * a.1
        })
        .sum::<f64>()
        * 0.5
}

/// Whether `p` lies inside or on the triangle `abc` (counter-clockwise).
fn in_triangle(p: P2, a: P2, b: P2, c: P2) -> bool {
    let e = 1e-12;
    cross2(a, b, p) >= -e && cross2(b, c, p) >= -e && cross2(c, a, p) >= -e
}

/// Whether `p` lies strictly inside the polygon (even-odd rule).
fn point_in_polygon2(p: P2, polygon: &[P2]) -> bool {
    let mut inside = false;
    let n = polygon.len();
    for i in 0..n {
        let (a, b) = (polygon[i], polygon[(i + 1) % n]);
        if (a.1 > p.1) != (b.1 > p.1) {
            let x = a.0 + (p.1 - a.1) / (b.1 - a.1) * (b.0 - a.0);
            if p.0 < x {
                inside = !inside;
            }
        }
    }
    inside
}

/// Joins the holes to the outer loop with bridge edges (each hole at its
/// rightmost vertex, to the nearest visible outer vertex), giving one weakly
/// simple loop. Indices refer to `points`.
fn bridge_holes(points: &[P2], outer: Vec<usize>, mut holes: Vec<Vec<usize>>) -> Vec<usize> {
    let rightmost = |h: &Vec<usize>| {
        h.iter()
            .copied()
            .max_by(|a, b| points[*a].0.total_cmp(&points[*b].0))
            .unwrap_or(0)
    };
    holes.sort_by(|a, b| points[rightmost(b)].0.total_cmp(&points[rightmost(a)].0));
    let mut ring = outer;
    for hole in holes {
        let m = rightmost(&hole);
        let mp = points[m];
        // The nearest crossing of the ray +x from M with the ring.
        let mut best: Option<(f64, usize)> = None;
        let n = ring.len();
        for i in 0..n {
            let (a, b) = (points[ring[i]], points[ring[(i + 1) % n]]);
            if (a.1 - mp.1) * (b.1 - mp.1) > 0.0 || (a.1 - b.1).abs() < 1e-15 {
                continue;
            }
            let t = (mp.1 - a.1) / (b.1 - a.1);
            if !(-1e-12..=1.0 + 1e-12).contains(&t) {
                continue;
            }
            let x = a.0 + t * (b.0 - a.0);
            if x < mp.0 - 1e-12 {
                continue;
            }
            // The endpoint of the crossed edge with the larger x.
            let candidate = if points[ring[i]].0 > points[ring[(i + 1) % n]].0 {
                i
            } else {
                (i + 1) % n
            };
            if best.is_none_or(|(bx, _)| x < bx) {
                best = Some((x, candidate));
            }
        }
        let Some((ix, mut k)) = best else {
            continue;
        };
        // A reflex ring vertex inside the triangle (M, I, P) hides P: take
        // the one closest in angle to the ray.
        let ip = (ix, mp.1);
        let p = points[ring[k]];
        let (t0, t1, t2) = if cross2(mp, ip, p) >= 0.0 {
            (mp, ip, p)
        } else {
            (mp, p, ip)
        };
        let mut best_angle = f64::INFINITY;
        for (j, &idx) in ring.iter().enumerate() {
            let q = points[idx];
            if idx == ring[k] || q == mp {
                continue;
            }
            if in_triangle(q, t0, t1, t2) {
                let angle = (q.1 - mp.1).atan2(q.0 - mp.0).abs();
                if angle < best_angle {
                    best_angle = angle;
                    k = j;
                }
            }
        }
        let start = hole.iter().position(|&h| h == m).unwrap_or(0);
        let mut spliced = Vec::with_capacity(ring.len() + hole.len() + 2);
        spliced.extend_from_slice(&ring[..=k]);
        for i in 0..=hole.len() {
            spliced.push(hole[(start + i) % hole.len()]);
        }
        spliced.push(ring[k]);
        spliced.extend_from_slice(&ring[k + 1..]);
        ring = spliced;
    }
    ring
}

/// Ear-clips a weakly simple counter-clockwise loop into triangles.
fn ear_clip(points: &[P2], ring: &[usize]) -> Vec<[usize; 3]> {
    let mut ring = ring.to_vec();
    let mut out = Vec::new();
    let mut guard = 0;
    while ring.len() > 3 && guard < 10_000 {
        guard += 1;
        let n = ring.len();
        let mut clipped = false;
        for i in 0..n {
            let (ia, ib, ic) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
            let (a, b, c) = (points[ia], points[ib], points[ic]);
            if cross2(a, b, c) <= 1e-14 {
                continue;
            }
            let blocked = ring.iter().any(|&j| {
                let q = points[j];
                q != a && q != b && q != c && in_triangle(q, a, b, c)
            });
            if blocked {
                continue;
            }
            out.push([ia, ib, ic]);
            ring.remove(i);
            clipped = true;
            break;
        }
        if !clipped {
            // Degenerate (collinear) remainder: drop the flattest vertex.
            let n = ring.len();
            let flattest = (0..n)
                .min_by(|&x, &y| {
                    let f = |i: usize| {
                        cross2(
                            points[ring[(i + n - 1) % n]],
                            points[ring[i]],
                            points[ring[(i + 1) % n]],
                        )
                        .abs()
                    };
                    f(x).total_cmp(&f(y))
                })
                .unwrap_or(0);
            ring.remove(flattest);
        }
    }
    if ring.len() == 3 && cross2(points[ring[0]], points[ring[1]], points[ring[2]]) > 1e-14 {
        out.push([ring[0], ring[1], ring[2]]);
    }
    out
}

/// Triangulates a planar face (outer loop counter-clockwise about `normal`,
/// holes clockwise) into boundary polygons.
pub(crate) fn face_polygons(normal: Vector3, loops: &[Vec<Point3>]) -> Vec<Polygon> {
    let Some(n) = normal.try_normalized() else {
        return Vec::new();
    };
    let Some(first) = loops.first().and_then(|l| l.first()) else {
        return Vec::new();
    };
    let plane = CsgPlane {
        n,
        w: n.dot(first.as_vector()),
    };
    let (u, v) = plane_frame(n);
    let mut pts3 = Vec::new();
    let mut pts2 = Vec::new();
    let mut index_loops = Vec::new();
    for l in loops {
        let mut idx = Vec::with_capacity(l.len());
        for p in l {
            idx.push(pts3.len());
            pts3.push(*p);
            pts2.push((p.as_vector().dot(u), p.as_vector().dot(v)));
        }
        index_loops.push(idx);
    }
    let mut outer = index_loops.remove(0);
    let ring_pts: Vec<P2> = outer.iter().map(|&i| pts2[i]).collect();
    if area2(&ring_pts) < 0.0 {
        outer.reverse();
    }
    let holes: Vec<Vec<usize>> = index_loops
        .into_iter()
        .map(|mut h| {
            let hp: Vec<P2> = h.iter().map(|&i| pts2[i]).collect();
            if area2(&hp) > 0.0 {
                h.reverse();
            }
            h
        })
        .collect();
    let ring = bridge_holes(&pts2, outer, holes);
    ear_clip(&pts2, &ring)
        .into_iter()
        .map(|[a, b, c]| Polygon {
            points: vec![pts3[a], pts3[b], pts3[c]],
            plane,
        })
        .collect()
}

/// The boundary polygons of a closed planar body (outward orientation).
///
/// # Errors
/// Code 2 when a face is not planar with straight edges or the body encloses
/// no volume.
pub(crate) fn body_polygons(topo: &Topology, body: BodyId) -> Result<Vec<Polygon>, FeatureError> {
    let mut out = Vec::new();
    for (_, loops) in outward_faces(topo, body)? {
        let Some(outer) = loops.first() else {
            continue;
        };
        out.extend(face_polygons(newell(outer), &loops));
    }
    Ok(out)
}

/// The boundary polygons of planar faces given with outward loops.
pub(crate) fn faces_polygons(faces: &[PlanarFace]) -> Vec<Polygon> {
    let mut out = Vec::new();
    for f in faces {
        let loops: Vec<Vec<Point3>> = f
            .loops
            .iter()
            .map(|l| l.iter().map(|(p, _)| *p).collect())
            .collect();
        out.extend(face_polygons(f.normal, &loops));
    }
    out
}

// ---------------------------------------------------------------------------
// From polygons back to faces
// ---------------------------------------------------------------------------

/// The vertex table of the merge: points merged under [`MERGE_TOL`].
struct Vertices {
    points: Vec<Point3>,
    grid: HashMap<(i64, i64, i64), Vec<usize>>,
}

impl Vertices {
    fn key(p: Point3) -> (i64, i64, i64) {
        let s = 1.0 / (MERGE_TOL * 10.0);
        (
            (p.x * s).floor() as i64,
            (p.y * s).floor() as i64,
            (p.z * s).floor() as i64,
        )
    }

    fn index(&mut self, p: Point3) -> usize {
        let (kx, ky, kz) = Self::key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = self.grid.get(&(kx + dx, ky + dy, kz + dz)) {
                        for &i in list {
                            if (self.points[i] - p).length() <= MERGE_TOL {
                                return i;
                            }
                        }
                    }
                }
            }
        }
        let i = self.points.len();
        self.points.push(p);
        self.grid.entry((kx, ky, kz)).or_default().push(i);
        i
    }
}

/// The vertices strictly inside segment `a`–`b`, ordered from `a`.
fn on_segment(points: &[Point3], a: usize, b: usize) -> Vec<usize> {
    let (pa, pb) = (points[a], points[b]);
    let d = pb - pa;
    let len2 = d.dot(d);
    if len2 <= MERGE_TOL * MERGE_TOL {
        return Vec::new();
    }
    let mut hits: Vec<(f64, usize)> = Vec::new();
    for (i, p) in points.iter().enumerate() {
        if i == a || i == b {
            continue;
        }
        let t = (*p - pa).dot(d) / len2;
        if t <= 0.0 || t >= 1.0 {
            continue;
        }
        let closest = pa + d * t;
        if (*p - closest).length() <= MERGE_TOL {
            hits.push((t, i));
        }
    }
    hits.sort_by(|x, y| x.0.total_cmp(&y.0));
    hits.into_iter().map(|(_, i)| i).collect()
}

/// One merged plane group: its plane and its pieces' vertex rings.
struct Group {
    plane: CsgPlane,
    rings: Vec<Vec<usize>>,
}

/// Merges boundary polygons into maximal planar faces, grouped into
/// connected shells (a shell whose enclosed volume is negative bounds a
/// void).
///
/// # Errors
/// Code 2 when the pieces do not close into loops.
pub(crate) fn polygons_to_shells(polygons: &[Polygon]) -> Result<Vec<ShellSpec>, FeatureError> {
    let mut vertices = Vertices {
        points: Vec::new(),
        grid: HashMap::new(),
    };
    let mut groups: Vec<Group> = Vec::new();
    for p in polygons {
        let ring: Vec<usize> = p.points.iter().map(|q| vertices.index(*q)).collect();
        let mut ring_dedup: Vec<usize> = Vec::with_capacity(ring.len());
        for i in ring {
            if ring_dedup.last() != Some(&i) {
                ring_dedup.push(i);
            }
        }
        while ring_dedup.len() > 1 && ring_dedup.first() == ring_dedup.last() {
            ring_dedup.pop();
        }
        if ring_dedup.len() < 3 {
            continue;
        }
        let group = groups.iter().position(|g| {
            g.plane.n.dot(p.plane.n) > 1.0 - 1e-9 && (g.plane.w - p.plane.w).abs() <= MERGE_TOL
        });
        match group {
            Some(i) => groups[i].rings.push(ring_dedup),
            None => groups.push(Group {
                plane: p.plane,
                rings: vec![ring_dedup],
            }),
        }
    }
    let points = vertices.points;
    // Per group: split edges at on-edge vertices, cancel shared edges, chain.
    let mut faces: Vec<(Vector3, Vec<Vec<usize>>)> = Vec::new();
    for g in &groups {
        let mut count: HashMap<(usize, usize), i32> = HashMap::new();
        for ring in &g.rings {
            let n = ring.len();
            for i in 0..n {
                let (a, b) = (ring[i], ring[(i + 1) % n]);
                let mut chain = vec![a];
                chain.extend(on_segment(&points, a, b));
                chain.push(b);
                for w in chain.windows(2) {
                    let (x, y) = (w[0], w[1]);
                    if let Some(c) = count.get_mut(&(y, x))
                        && *c > 0
                    {
                        *c -= 1;
                        continue;
                    }
                    *count.entry((x, y)).or_insert(0) += 1;
                }
            }
        }
        let mut outgoing: HashMap<usize, Vec<usize>> = HashMap::new();
        let mut remaining = 0usize;
        let mut keys: Vec<(usize, usize)> = count
            .iter()
            .filter(|(_, c)| **c > 0)
            .map(|(k, _)| *k)
            .collect();
        keys.sort_unstable();
        for (x, y) in keys {
            let c = count[&(x, y)];
            for _ in 0..c {
                outgoing.entry(x).or_default().push(y);
                remaining += 1;
            }
        }
        let (u, v) = plane_frame(g.plane.n);
        let to2 = |i: usize| (points[i].as_vector().dot(u), points[i].as_vector().dot(v));
        let mut loops: Vec<Vec<usize>> = Vec::new();
        while remaining > 0 {
            let Some((&start, _)) = outgoing
                .iter()
                .filter(|(_, l)| !l.is_empty())
                .min_by_key(|(k, _)| **k)
            else {
                break;
            };
            let mut ring = vec![start];
            let mut prev = start;
            let mut cur = outgoing.get_mut(&start).and_then(Vec::pop).ok_or(
                FeatureError::InternalValidation("a merged face lost an edge"),
            )?;
            remaining -= 1;
            let mut guard = 0;
            while cur != start {
                guard += 1;
                if guard > 100_000 {
                    return Err(FeatureError::InternalValidation(
                        "a merged face loop does not close",
                    ));
                }
                ring.push(cur);
                let list = outgoing
                    .get_mut(&cur)
                    .ok_or(FeatureError::InternalValidation(
                        "a merged face loop does not close",
                    ))?;
                if list.is_empty() {
                    return Err(FeatureError::InternalValidation(
                        "a merged face loop does not close",
                    ));
                }
                // Stay in the same region at a pinch: the outgoing edge with
                // the largest counter-clockwise turn from the way back.
                let (cp, pp) = (to2(cur), to2(prev));
                let back = (pp.0 - cp.0, pp.1 - cp.1);
                let mut best = 0;
                let mut best_angle = f64::NEG_INFINITY;
                for (k, &next) in list.iter().enumerate() {
                    let np = to2(next);
                    let out = (np.0 - cp.0, np.1 - cp.1);
                    let mut angle =
                        (back.0 * out.1 - back.1 * out.0).atan2(back.0 * out.0 + back.1 * out.1);
                    if angle <= 0.0 {
                        angle += std::f64::consts::TAU;
                    }
                    if angle > best_angle {
                        best_angle = angle;
                        best = k;
                    }
                }
                let next = list.swap_remove(best);
                remaining -= 1;
                prev = cur;
                cur = next;
            }
            if ring.len() >= 3 {
                loops.push(ring);
            }
        }
        // Outer loops (positive area about the normal) take their holes.
        let area = |l: &Vec<usize>| {
            let p2: Vec<P2> = l.iter().map(|&i| to2(i)).collect();
            area2(&p2)
        };
        let (outers, holes): (Vec<Vec<usize>>, Vec<Vec<usize>>) =
            loops.into_iter().partition(|l| area(l) > 0.0);
        let mut grouped: Vec<Vec<Vec<usize>>> = outers.into_iter().map(|o| vec![o]).collect();
        for h in holes {
            let probe = {
                // A point just inside the hole's first edge, on the material
                // side (to the left of the clockwise hole edge's reverse).
                let (a, b) = (to2(h[0]), to2(h[1]));
                ((a.0 + b.0) * 0.5, (a.1 + b.1) * 0.5)
            };
            let host = grouped
                .iter()
                .enumerate()
                .filter(|(_, f)| {
                    let p2: Vec<P2> = f[0].iter().map(|&i| to2(i)).collect();
                    point_in_polygon2(probe, &p2)
                })
                .min_by(|(_, x), (_, y)| area(&x[0]).total_cmp(&area(&y[0])))
                .map(|(i, _)| i);
            match host {
                Some(i) => grouped[i].push(h),
                None => {
                    return Err(FeatureError::InternalValidation(
                        "a merged hole has no outer loop",
                    ));
                }
            }
        }
        for f in grouped {
            faces.push((g.plane.n, f));
        }
    }
    // Drop vertices that only split a straight edge: used by at most two
    // faces and collinear in every loop that uses them.
    let mut uses: HashMap<usize, usize> = HashMap::new();
    for (_, loops) in &faces {
        let mut seen: Vec<usize> = loops.iter().flatten().copied().collect();
        seen.sort_unstable();
        seen.dedup();
        for i in seen {
            *uses.entry(i).or_insert(0) += 1;
        }
    }
    let collinear_at = |l: &[usize], k: usize| {
        let n = l.len();
        let (a, b, c) = (
            points[l[(k + n - 1) % n]],
            points[l[k]],
            points[l[(k + 1) % n]],
        );
        let (d1, d2) = (b - a, c - b);
        d1.cross(d2).length() <= MERGE_TOL * (d1.length() + d2.length()).max(1.0)
            && d1.dot(d2) > 0.0
    };
    let mut removable: HashMap<usize, bool> = HashMap::new();
    for (_, loops) in &faces {
        for l in loops {
            for k in 0..l.len() {
                let ok = uses.get(&l[k]).copied().unwrap_or(0) <= 2 && collinear_at(l, k);
                let e = removable.entry(l[k]).or_insert(true);
                *e = *e && ok;
            }
        }
    }
    let faces: Vec<(Vector3, Vec<Vec<usize>>)> = faces
        .into_iter()
        .map(|(n, loops)| {
            let loops = loops
                .into_iter()
                .map(|l| {
                    l.into_iter()
                        .filter(|i| !removable.get(i).copied().unwrap_or(false))
                        .collect::<Vec<usize>>()
                })
                .filter(|l| l.len() >= 3)
                .collect();
            (n, loops)
        })
        .collect();
    // Connected shells: faces sharing an edge.
    let mut edge_faces: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (fi, (_, loops)) in faces.iter().enumerate() {
        for l in loops {
            for k in 0..l.len() {
                let (a, b) = (l[k], l[(k + 1) % l.len()]);
                edge_faces.entry((a.min(b), a.max(b))).or_default().push(fi);
            }
        }
    }
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    fn find(parent: &mut [usize], i: usize) -> usize {
        let mut r = i;
        while parent[r] != r {
            r = parent[r];
        }
        let mut j = i;
        while parent[j] != r {
            let next = parent[j];
            parent[j] = r;
            j = next;
        }
        r
    }
    for list in edge_faces.values() {
        for w in list.windows(2) {
            let (a, b) = (find(&mut parent, w[0]), find(&mut parent, w[1]));
            if a != b {
                parent[a] = b;
            }
        }
    }
    let mut shells: Vec<(usize, Vec<PlanarFace>, f64)> = Vec::new();
    for (fi, (n, loops)) in faces.iter().enumerate() {
        if loops.is_empty() {
            continue;
        }
        let root = find(&mut parent, fi);
        let face = PlanarFace::polygon(
            *n,
            loops
                .iter()
                .map(|l| l.iter().map(|&i| points[i]).collect())
                .collect(),
        );
        let mut volume = 0.0;
        for l in loops {
            let p0 = points[l[0]].as_vector();
            for k in 1..l.len() - 1 {
                volume += p0.dot(points[l[k]].as_vector().cross(points[l[k + 1]].as_vector()));
            }
        }
        match shells.iter_mut().find(|(r, _, _)| *r == root) {
            Some((_, list, v)) => {
                list.push(face);
                *v += volume / 6.0;
            }
            None => shells.push((root, vec![face], volume / 6.0)),
        }
    }
    Ok(shells
        .into_iter()
        .map(|(_, faces, volume)| ShellSpec {
            faces,
            closed: true,
            void: volume < 0.0,
        })
        .collect())
}

/// A solid built from merged polygons: its topology, its faces and its
/// volume.
#[derive(Clone, Debug)]
pub(crate) struct CsgSolid {
    /// The built body.
    pub topology: Topology,
    /// The shells, as built.
    #[cfg(test)]
    pub shells: Vec<ShellSpec>,
    /// The enclosed volume (cm³).
    pub volume: f64,
}

#[cfg(test)]
impl CsgSolid {
    /// The face count.
    pub(crate) fn face_count(&self) -> usize {
        self.shells.iter().map(|s| s.faces.len()).sum()
    }
}

/// Merges polygons into a built solid.
///
/// # Errors
/// Code 2 when the pieces do not close or the result fails validity.
pub(crate) fn polygons_to_solid(polygons: &[Polygon]) -> Result<CsgSolid, FeatureError> {
    let shells = polygons_to_shells(polygons)?;
    if shells.is_empty() {
        return Err(FeatureError::RequestFailed("the Boolean result is empty"));
    }
    let topology = build_topology(&shells)?;
    let volume = crate::polyhedral::signed_volume(&topology)?;
    Ok(CsgSolid {
        topology,
        #[cfg(test)]
        shells,
        volume,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::polyhedral::{HalfSpace, convex_planar_faces, convex_polyhedron};

    fn block(lo: [f64; 3], hi: [f64; 3]) -> Vec<Polygon> {
        let planes = [
            HalfSpace {
                normal: Vector3::new(1.0, 0.0, 0.0),
                offset: hi[0],
            },
            HalfSpace {
                normal: Vector3::new(-1.0, 0.0, 0.0),
                offset: -lo[0],
            },
            HalfSpace {
                normal: Vector3::new(0.0, 1.0, 0.0),
                offset: hi[1],
            },
            HalfSpace {
                normal: Vector3::new(0.0, -1.0, 0.0),
                offset: -lo[1],
            },
            HalfSpace {
                normal: Vector3::new(0.0, 0.0, 1.0),
                offset: hi[2],
            },
            HalfSpace {
                normal: Vector3::new(0.0, 0.0, -1.0),
                offset: -lo[2],
            },
        ];
        let faces = convex_polyhedron(&planes).unwrap();
        faces_polygons(&convex_planar_faces(&faces, &planes))
    }

    #[test]
    fn touching_blocks_unite_into_one_box() {
        let a = block([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
        let b = block([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]);
        let solid = polygons_to_solid(&csg(a, b, CsgOp::Union)).unwrap();
        assert!((solid.volume - 2.0).abs() < 1e-9);
        assert_eq!(solid.face_count(), 6);
    }

    #[test]
    fn a_pocket_cut_from_the_top_leaves_eleven_faces() {
        let a = block([0.0, 0.0, 0.0], [4.0, 4.0, 2.0]);
        let b = block([1.0, 1.0, 1.0], [3.0, 3.0, 3.0]);
        let solid = polygons_to_solid(&csg(a, b, CsgOp::Subtract)).unwrap();
        assert!((solid.volume - 28.0).abs() < 1e-9);
        assert_eq!(solid.face_count(), 11);
    }

    #[test]
    fn an_enclosed_cut_leaves_a_void_shell() {
        let a = block([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]);
        let b = block([1.0, 1.0, 1.0], [3.0, 3.0, 3.0]);
        let solid = polygons_to_solid(&csg(a, b, CsgOp::Subtract)).unwrap();
        assert!((solid.volume - 56.0).abs() < 1e-9);
        assert_eq!(solid.shells.len(), 2);
        assert_eq!(solid.shells.iter().filter(|s| s.void).count(), 1);
    }

    #[test]
    fn overlapping_blocks_intersect_in_their_common_box() {
        let a = block([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]);
        let b = block([1.0, 1.0, 1.0], [3.0, 3.0, 3.0]);
        let solid = polygons_to_solid(&csg(a, b, CsgOp::Intersect)).unwrap();
        assert!((solid.volume - 1.0).abs() < 1e-9);
        assert_eq!(solid.face_count(), 6);
    }

    #[test]
    fn a_face_with_a_hole_triangulates_to_its_area() {
        let outer = vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 0.0, 0.0),
            Point3::new(4.0, 4.0, 0.0),
            Point3::new(0.0, 4.0, 0.0),
        ];
        let hole = vec![
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(1.0, 3.0, 0.0),
            Point3::new(3.0, 3.0, 0.0),
            Point3::new(3.0, 1.0, 0.0),
        ];
        let polys = face_polygons(Vector3::new(0.0, 0.0, 1.0), &[outer, hole]);
        let area: f64 = polys.iter().map(|p| newell(&p.points).length() * 0.5).sum();
        assert!((area - 12.0).abs() < 1e-12);
    }
}
