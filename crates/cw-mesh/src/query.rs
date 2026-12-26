//! The geometric queries of a mesh body (§7.3): surface area, enclosed
//! volume, the closed and oriented tests, the axis-aligned box, the
//! approximate minimum-surface oriented box and the ray hit search.
//!
//! The body's mesh is held in single precision; every query widens the stored
//! coordinates to `f64` and works in double precision from there, in triangle
//! order, so repeated calls give the same bits.

// The comparisons are written negated where a NaN must take the other branch.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use std::collections::HashMap;

use cw_math::{Matrix4, Point3, Vector3};

use crate::mesh_data::PolygonMesh;

/// The triangles of `mesh` as node-index triples: each triangle as stored and
/// each quad or n-gon as a fan around its first node, in face order. Triples
/// that name a node outside the mesh are left out.
pub(crate) fn triangles(mesh: &PolygonMesh) -> Vec<[usize; 3]> {
    let count = mesh.node_count();
    let mut out = Vec::new();
    for face in mesh.faces() {
        let indices = face.indices();
        for k in 1..indices.len().saturating_sub(1) {
            let t = [indices[0], indices[k], indices[k + 1]];
            if t.iter().all(|&i| i >= 0 && (i as usize) < count) {
                out.push(t.map(|i| i as usize));
            }
        }
    }
    out
}

/// The nodes of `mesh` placed by `transform` (none is the identity): each node
/// is widened to `f64`, transformed, and narrowed back to the stored single
/// precision, as the body's geometry is copied into place before a query.
pub(crate) fn placed_nodes(mesh: &PolygonMesh, transform: Option<&Matrix4>) -> Vec<[f32; 3]> {
    let nodes = mesh.node_coordinates_as_float();
    match transform {
        None => nodes.to_vec(),
        Some(m) => nodes
            .iter()
            .map(|n| {
                let p = m.transform_point(Point3::new(
                    f64::from(n[0]),
                    f64::from(n[1]),
                    f64::from(n[2]),
                ));
                [p.x as f32, p.y as f32, p.z as f32]
            })
            .collect(),
    }
}

fn wide(p: [f32; 3]) -> [f64; 3] {
    p.map(f64::from)
}

/// Half the length of the cross product of the two edges from `a`, with the
/// components formed in this order: the y-z term, the z-x term, the x-y term,
/// summed as `yz² + zx² + xy²`.
fn triangle_area(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let zx = (b[2] - a[2]) * (c[0] - a[0]) - (c[2] - a[2]) * (b[0] - a[0]);
    let yz = (b[1] - a[1]) * (c[2] - a[2]) - (c[1] - a[1]) * (b[2] - a[2]);
    let xy = (c[1] - a[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - a[0]);
    (yz * yz + zx * zx + xy * xy).sqrt() * 0.5
}

/// The surface area: the sum of the triangle areas, in triangle order.
pub(crate) fn area(nodes: &[[f32; 3]], tris: &[[usize; 3]]) -> f64 {
    let mut sum = 0.0;
    for t in tris {
        sum += triangle_area(wide(nodes[t[0]]), wide(nodes[t[1]]), wide(nodes[t[2]]));
    }
    sum
}

/// The mean of the nodes, accumulated in `f64` from zero and narrowed to
/// single precision; the origin when there is no node.
fn node_mean(nodes: &[[f32; 3]]) -> [f32; 3] {
    if nodes.is_empty() {
        return [0.0; 3];
    }
    let mut s = [0.0f64; 3];
    for n in nodes {
        for k in 0..3 {
            s[k] += f64::from(n[k]);
        }
    }
    let inv = 1.0 / nodes.len() as f64;
    [
        (inv * s[0]) as f32,
        (inv * s[1]) as f32,
        (inv * s[2]) as f32,
    ]
}

/// The signed enclosed volume of the triangles, by the divergence theorem over
/// the x component: every node is first moved by minus the node mean, then
/// each triangle adds the sum of its x coordinates times the x component of
/// its edge cross product, and the total is scaled by one sixth.
/// Outward-facing triangles give a positive volume.
pub(crate) fn signed_volume(nodes: &[[f32; 3]], tris: &[[usize; 3]]) -> f64 {
    let c = wide(node_mean(nodes)).map(|v| -v);
    let at = |i: usize| {
        let p = wide(nodes[i]);
        [p[0] + c[0], p[1] + c[1], p[2] + c[2]]
    };
    let mut sum = 0.0;
    for t in tris {
        let (p0, p1, p2) = (at(t[0]), at(t[1]), at(t[2]));
        let nx = (p2[2] - p0[2]) * (p1[1] - p0[1]) - (p2[1] - p0[1]) * (p1[2] - p0[2]);
        let sx = p1[0] + p0[0] + p2[0];
        sum += sx * nx;
    }
    sum * 0.166_666_666_666_666_66
}

/// Per undirected edge, the directions in which triangles run along it: the
/// count of triangles going from the lower node to the higher, and the count
/// going the other way.
fn edge_uses(tris: &[[usize; 3]]) -> HashMap<(usize, usize), (u32, u32)> {
    let mut uses: HashMap<(usize, usize), (u32, u32)> = HashMap::new();
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if a == b {
                continue;
            }
            let e = uses.entry((a.min(b), a.max(b))).or_default();
            if a < b {
                e.0 += 1;
            } else {
                e.1 += 1;
            }
        }
    }
    uses
}

/// Whether the triangles close: no edge has exactly one triangle on it.
pub(crate) fn is_closed(tris: &[[usize; 3]]) -> bool {
    !tris.is_empty() && edge_uses(tris).values().all(|&(f, b)| f + b != 1)
}

/// Whether the triangles are consistently oriented: no edge has three or more
/// triangles on it, and the two triangles on an inner edge run along it in
/// opposite directions.
pub(crate) fn is_oriented(tris: &[[usize; 3]]) -> bool {
    !tris.is_empty()
        && edge_uses(tris)
            .values()
            .all(|&(f, b)| f + b == 1 || (f == 1 && b == 1))
}

/// The axis-aligned box of the nodes that triangles use, widened to `f64`;
/// `None` without any.
pub(crate) fn bounding_box(
    nodes: &[[f32; 3]],
    tris: &[[usize; 3]],
) -> Option<([f64; 3], [f64; 3])> {
    let mut out: Option<([f64; 3], [f64; 3])> = None;
    for t in tris {
        for &i in t {
            let p = wide(nodes[i]);
            match &mut out {
                None => out = Some((p, p)),
                Some((lo, hi)) => {
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                }
            }
        }
    }
    out
}

/// One frame of the box fit: three axes, the half extents of the points along
/// them, and the box centre.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Frame {
    pub(crate) axes: [Vector3; 3],
    pub(crate) half: [f64; 3],
    pub(crate) center: Point3,
}

impl Frame {
    /// The surface measure the fit minimises, `8·(h₂h₁ + h₁h₀ + h₂h₀)`.
    fn measure(&self) -> f64 {
        let [h0, h1, h2] = self.half;
        (h2 * h1 + h1 * h0 + h2 * h0) * 8.0
    }
}

fn project(p: Point3, a: Vector3) -> f64 {
    p.x * a.x + p.y * a.y + p.z * a.z
}

/// The points boxed in the frame `(u, v, w)`: per axis the least and greatest
/// projection (the first point seeds both), half of their difference, and the
/// centre `Σ ((min + max)·axis)·½`.
fn box_in_frame(points: &[Point3], u: Vector3, v: Vector3, w: Vector3) -> Frame {
    let axes = [u, v, w];
    let mut lo = [0.0; 3];
    let mut hi = [0.0; 3];
    for k in 0..3 {
        let first = project(points[0], axes[k]);
        lo[k] = first;
        hi[k] = first;
    }
    for p in &points[1..] {
        for k in 0..3 {
            let d = project(*p, axes[k]);
            if !(d <= hi[k]) {
                hi[k] = d;
            }
            if !(lo[k] <= d) {
                lo[k] = d;
            }
        }
    }
    let s = [lo[0] + hi[0], lo[1] + hi[1], lo[2] + hi[2]];
    let c = |x: fn(&Vector3) -> f64| s[0] * x(&u) * 0.5 + s[1] * x(&v) * 0.5 + s[2] * x(&w) * 0.5;
    Frame {
        axes,
        half: [
            (hi[0] - lo[0]) * 0.5,
            (hi[1] - lo[1]) * 0.5,
            (hi[2] - lo[2]) * 0.5,
        ],
        center: Point3::new(c(|a| a.x), c(|a| a.y), c(|a| a.z)),
    }
}

/// The sixteen sample directions of the extremal-point search, unnormalised,
/// built from the golden ratio φ.
fn sample_directions() -> [Vector3; 16] {
    let a = f64::from_bits(0x3fe3_c6ef_372f_e951); // 1/φ
    let b = f64::from_bits(0x3ff9_e377_9b97_f4a8); // φ
    let v = Vector3::new;
    [
        v(0.0, 1.0, a),
        v(0.0, 1.0, -a),
        v(1.0, a, 0.0),
        v(1.0, -a, 0.0),
        v(a, 0.0, 1.0),
        v(a, 0.0, -1.0),
        v(0.0, a, b),
        v(0.0, a, -b),
        v(a, b, 0.0),
        v(a, -b, 0.0),
        v(b, 0.0, a),
        v(b, 0.0, -a),
        v(1.0, 1.0, 1.0),
        v(1.0, 1.0, -1.0),
        v(1.0, -1.0, 1.0),
        v(1.0, -1.0, -1.0),
    ]
}

/// Per sample direction, the point with the least projection and then the one
/// with the greatest (the earliest point wins a tie).
fn extremal_points(points: &[Point3]) -> Vec<Point3> {
    let mut out = Vec::with_capacity(32);
    for d in sample_directions() {
        let mut lo = points[0];
        let mut hi = points[0];
        let first = d.x * lo.x + d.y * lo.y + d.z * lo.z;
        let (mut lo_d, mut hi_d) = (first, first);
        for p in &points[1..] {
            let t = d.y * p.y + d.x * p.x + d.z * p.z;
            if lo_d <= t {
                if hi_d < t {
                    hi = *p;
                    hi_d = t;
                }
            } else {
                lo = *p;
                lo_d = t;
            }
        }
        out.push(lo);
        out.push(hi);
    }
    out
}

/// The distance of `p` from the line through `a` and `b`.
fn line_distance(a: Point3, b: Point3, p: Point3) -> f64 {
    let d = (a - b).normalized();
    let t = (d.y * p.y + d.x * p.x + d.z * p.z) - (a.y * d.y + a.x * d.x + a.z * d.z);
    let foot = a + d * t;
    (p - foot).length()
}

/// The base triangle: the extremal pair farthest apart (the first pair wins a
/// tie) and the extremal point farthest from their line; `None` when either
/// distance is zero.
fn base_triangle(ext: &[Point3]) -> Option<[Point3; 3]> {
    let (mut p0, mut p1) = (ext[0], ext[1]);
    let mut best = (p0 - p1).length();
    let mut i = 2;
    while i < ext.len() {
        let l = (ext[i] - ext[i + 1]).length();
        if best < l {
            best = l;
            p0 = ext[i];
            p1 = ext[i + 1];
        }
        i += 2;
    }
    if best == 0.0 {
        return None;
    }
    let mut p2 = ext[0];
    let mut far = line_distance(p0, p1, ext[0]);
    for q in &ext[1..] {
        let d = line_distance(p0, p1, *q);
        if far < d {
            far = d;
            p2 = *q;
        }
    }
    (far != 0.0).then_some([p0, p1, p2])
}

/// Tries the three edge frames of `tri` on the extremal points: per edge the
/// edge direction, the triangle normal and their cross product; a frame
/// whose measure is strictly smaller than the best so far replaces it.
fn try_triangle(ext: &[Point3], tri: &[Point3; 3], best: &mut Frame, best_measure: &mut f64) {
    let [p0, p1, p2] = *tri;
    let n = (p1 - p0).cross(p2 - p0).normalized();
    for (from, to) in [(p0, p1), (p1, p2), (p2, p0)] {
        let u = (to - from).normalized();
        let w = u.cross(n);
        let f = box_in_frame(ext, u, n, w);
        let m = f.measure();
        if m < *best_measure {
            *best = f;
            *best_measure = m;
        }
    }
}

/// The extremal point farthest from the plane of `tri` on the side `sign`
/// (+1 along its normal, −1 against it; the first point wins a tie), and the
/// three triangles it forms with the base edges; `None` when that point lies
/// on the plane.
fn apex_triangles(ext: &[Point3], tri: &[Point3; 3], sign: f64) -> Option<[[Point3; 3]; 3]> {
    let [p0, p1, p2] = *tri;
    let n = (p1 - p0).cross(p2 - p0).normalized();
    let dist = |p: Point3| (p - p0).dot(n) * sign;
    let mut q = ext[0];
    let mut far = dist(ext[0]);
    for p in &ext[1..] {
        let d = dist(*p);
        if far < d {
            far = d;
            q = *p;
        }
    }
    (far != 0.0).then_some([[p0, p1, q], [p1, p2, q], [p2, p0, q]])
}

/// The approximate minimum-surface oriented box of `points` (§7.3
/// `orientedMinimumBoundingBox`): the frame that wins the extremal-point
/// search, unless the axis-aligned box's measure is less than or equal to it,
/// in which case the axis-aligned frame. `None` without points.
pub(crate) fn fit_box(points: &[Point3]) -> Option<Frame> {
    let first = *points.first()?;
    let (mut lo, mut hi) = (first, first);
    for p in &points[1..] {
        if p.x < lo.x {
            lo.x = p.x;
        }
        if hi.x < p.x {
            hi.x = p.x;
        }
        if p.y < lo.y {
            lo.y = p.y;
        }
        if hi.y < p.y {
            hi.y = p.y;
        }
        if p.z < lo.z {
            lo.z = p.z;
        }
        if hi.z < p.z {
            hi.z = p.z;
        }
    }
    let half = [
        (hi.x - lo.x) * 0.5,
        (hi.y - lo.y) * 0.5,
        (hi.z - lo.z) * 0.5,
    ];
    let aligned = Frame {
        axes: [Vector3::X, Vector3::Y, Vector3::Z],
        half,
        center: Point3::new(lo.x + half[0], lo.y + half[1], lo.z + half[2]),
    };
    let aligned_measure = aligned.measure();
    let mut best = aligned;
    let mut best_measure = aligned_measure;
    let ext = extremal_points(points);
    if let Some(tri) = base_triangle(&ext) {
        try_triangle(&ext, &tri, &mut best, &mut best_measure);
        for sign in [1.0, -1.0] {
            if let Some(tris) = apex_triangles(&ext, &tri, sign) {
                for t in &tris {
                    try_triangle(&ext, t, &mut best, &mut best_measure);
                }
            }
        }
    }
    let [u, v, w] = best.axes;
    let fitted = box_in_frame(points, u, v, w);
    Some(if aligned_measure <= fitted.measure() {
        aligned
    } else {
        fitted
    })
}

/// The double-precision ray–triangle test of the hit search: with
/// `q = origin − v0`, `e1 = v1 − v0`, `e2 = v2 − v0` and `n = e1 × e2`, a
/// direction within `1e-8` of the triangle plane (`|d·n| <= 1e-8`) misses;
/// otherwise the barycentric tests run with the sign of `d·n` and the hit
/// parameter is `t = (−sign·q·n) / |d·n|`, which must not be negative.
fn ray_triangle(o: [f64; 3], d: [f64; 3], v0: [f64; 3], v1: [f64; 3], v2: [f64; 3]) -> Option<f64> {
    const TOLERANCE: f64 = 1e-8;
    let q = [o[0] - v0[0], o[1] - v0[1], o[2] - v0[2]];
    let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
    let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
    let nx = e2[2] * e1[1] - e2[1] * e1[2];
    let ny = e2[0] * e1[2] - e2[2] * e1[0];
    let nz = e2[1] * e1[0] - e2[0] * e1[1];
    let mut ddn = d[0] * nx + d[1] * ny + nz * d[2];
    let sign = if ddn > TOLERANCE {
        1.0
    } else if ddn < -TOLERANCE {
        ddn = -ddn;
        -1.0
    } else {
        return None;
    };
    let b1 = ((e2[2] * q[1] - e2[1] * q[2]) * d[0]
        + (e2[0] * q[2] - e2[2] * q[0]) * d[1]
        + (e2[1] * q[0] - e2[0] * q[1]) * d[2])
        * sign;
    if !(0.0 <= b1) {
        return None;
    }
    let b2 = ((e1[1] * q[2] - e1[2] * q[1]) * d[0]
        + (e1[2] * q[0] - e1[0] * q[2]) * d[1]
        + (e1[0] * q[1] - e1[1] * q[0]) * d[2])
        * sign;
    if !(0.0 <= b2) || !(b2 + b1 <= ddn) {
        return None;
    }
    let qdn = (nx * q[0] + ny * q[1] + nz * q[2]) * -sign;
    if !(0.0 <= qdn) {
        return None;
    }
    Some(1.0 / ddn * qdn)
}

/// Every point where the ray from `origin` along `direction` (both single
/// precision) meets a triangle. The triangles are searched through the
/// mesh's loose octree ([`crate::octree`]), and the hits, in search order,
/// are sorted by their projection on the direction (`d·p`, single precision).
/// Each hit is `t·d + origin` in single precision, with `t` the
/// double-precision hit parameter narrowed. Duplicates where the ray crosses
/// a shared edge or vertex are kept.
pub(crate) fn ray_hits(
    nodes: &[[f32; 3]],
    tris: &[[usize; 3]],
    origin: [f32; 3],
    direction: [f32; 3],
) -> Vec<[f32; 3]> {
    let tree = crate::octree::Octree::build(nodes, tris);
    let o = wide(origin);
    let d = wide(direction);
    let mut hits = Vec::new();
    tree.visit_ray(origin, direction, &mut |t| {
        let [a, b, c] = tris[t];
        if let Some(s) = ray_triangle(o, d, wide(nodes[a]), wide(nodes[b]), wide(nodes[c])) {
            let s = s as f32;
            hits.push([
                s * direction[0] + origin[0],
                s * direction[1] + origin[1],
                s * direction[2] + origin[2],
            ]);
        }
    });
    let key = |p: &[f32; 3]| direction[0] * p[0] + direction[1] * p[1] + direction[2] * p[2];
    cw_geom::stdsort::sort_by(&mut hits, &|a, b| key(a) < key(b));
    hits
}
