//! `polyhedral.rs`: the planar geometry the sketch-driven families compute
//! with (M-Z §9.3 scale, §9.4 shell, §9.5 ruled surface, §9.1 revolve).
//!
//! The crate's settled shapes are planar: the extrude prism, the box a
//! fixture builds, the strips of a ruled surface on straight edges, and the
//! shell of a convex planar body. This module holds the pieces those computes
//! share:
//!
//! - reading a planar face of a `cw-topology` body as loops of points
//!   ([`face_loops`]), and the signed volume / area of such a body
//!   ([`signed_volume`], [`sheet_area`]);
//! - polygon helpers in a plane: the Newell area vector, area and centroid;
//! - the convex polyhedron cut out by a set of half-spaces
//!   ([`convex_polyhedron`]), with every face tagged by the half-space it
//!   lies on;
//! - the difference of two coplanar convex polygons where the second lies in
//!   the first ([`convex_difference`]), which yields annular faces, notched
//!   faces or nothing;
//! - the topology builder ([`build_topology`]): planar faces given as loops of
//!   points (with optional circular-arc segments) become one body with
//!   shared vertices and edges, checked with `validity::check`.
//!
//! Orientation convention of everything built here: every loop runs
//! counter-clockwise about the face's outward normal (holes clockwise), so
//! the Newell vector of a face points out of the material.

use std::collections::HashMap;

use cw_geom::{Curve3D, Line3D, Plane, Surface};
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId, Topology, VertexId, validity};

use crate::error::FeatureError;

/// The distance under which two computed points are the same point (cm).
/// Coordinates here come from plane intersections and offsets of fixture-size
/// bodies, so their error is many orders below this.
pub(crate) const POINT_TOL: f64 = 1e-9;

/// One segment of a loop: the straight line to the next point, or a circular
/// arc about `center` to the next point (the arc is the shorter one, in the
/// face plane).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Segment {
    /// A straight segment.
    Line,
    /// A circular arc about this center.
    #[cfg(test)]
    Arc(Point3),
}

/// A planar face to build: the outward unit normal and its loops (the first
/// is the outer boundary, counter-clockwise about the normal; the rest are
/// holes, clockwise). Each loop entry is a point and the segment that leaves
/// it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PlanarFace {
    /// The outward unit normal.
    pub normal: Vector3,
    /// The loops: outer first, then holes.
    pub loops: Vec<Vec<(Point3, Segment)>>,
    /// The plane's origin and first direction, when the face states them; otherwise
    /// the plane starts at the outer loop's first point with the normal's own frame.
    pub frame: Option<(Point3, Vector3)>,
}

impl PlanarFace {
    /// A face whose loops are straight polygons.
    pub(crate) fn polygon(normal: Vector3, loops: Vec<Vec<Point3>>) -> Self {
        Self {
            normal,
            loops: loops
                .into_iter()
                .map(|l| l.into_iter().map(|p| (p, Segment::Line)).collect())
                .collect(),
            frame: None,
        }
    }

    /// The same face on a plane with the given origin and first direction.
    pub(crate) fn with_frame(mut self, origin: Point3, u: Vector3) -> Self {
        self.frame = Some((origin, u));
        self
    }

    /// The same face seen from the other side: the normal negated and every
    /// loop reversed (a cavity face of a shelled body).
    pub(crate) fn reversed(&self) -> Self {
        let loops = self
            .loops
            .iter()
            .map(|l| {
                // Reversing a loop moves each segment kind to the point at
                // the other end of the segment.
                let n = l.len();
                (0..n)
                    .map(|i| {
                        let point = l[(n - i) % n].0;
                        let segment = l[(2 * n - i - 1) % n].1;
                        (point, segment)
                    })
                    .collect()
            })
            .collect();
        Self {
            normal: -self.normal,
            loops,
            frame: None,
        }
    }
}

/// A shell to build: its faces, whether it is closed, and whether it bounds
/// a void (a cavity inside the material).
#[derive(Clone, Debug)]
pub(crate) struct ShellSpec {
    /// The faces.
    pub faces: Vec<PlanarFace>,
    /// Closed shell (a solid boundary) or open shell (a sheet).
    pub closed: bool,
    /// The shell bounds a void.
    pub void: bool,
}

/// A half-space `normal · x <= offset` (the normal is the outward unit
/// normal of the bounding plane).
#[cfg(test)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct HalfSpace {
    /// The outward unit normal.
    pub normal: Vector3,
    /// The plane offset along the normal.
    pub offset: f64,
}

#[cfg(test)]
impl HalfSpace {
    /// The signed distance of `p` beyond the plane (positive outside).
    pub(crate) fn excess(&self, p: Point3) -> f64 {
        self.normal.dot(p.as_vector()) - self.offset
    }
}

/// A face of a convex polyhedron: the index of the half-space it lies on and
/// its counter-clockwise boundary about that half-space's normal.
#[cfg(test)]
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ConvexFace {
    /// The index of the bounding half-space.
    pub plane: usize,
    /// The boundary, counter-clockwise about the outward normal.
    pub points: Vec<Point3>,
}

// ---------------------------------------------------------------------------
// Polygon helpers
// ---------------------------------------------------------------------------

/// The Newell vector of a closed polygon: twice its area times the unit
/// normal about which it runs counter-clockwise.
pub(crate) fn newell(points: &[Point3]) -> Vector3 {
    let mut n = Vector3::new(0.0, 0.0, 0.0);
    let m = points.len();
    for i in 0..m {
        let a = points[i];
        let b = points[(i + 1) % m];
        n += Vector3::new(
            (a.y - b.y) * (a.z + b.z),
            (a.z - b.z) * (a.x + b.x),
            (a.x - b.x) * (a.y + b.y),
        );
    }
    n
}

/// The signed area of a polygon about the unit normal `normal` (positive when
/// it runs counter-clockwise about it).
pub(crate) fn signed_area(points: &[Point3], normal: Vector3) -> f64 {
    0.5 * newell(points).dot(normal)
}

/// The area-weighted centroid of a planar polygon (any orientation). `None`
/// for a polygon of zero area.
pub(crate) fn polygon_centroid(points: &[Point3]) -> Option<Point3> {
    let m = points.len();
    if m < 3 {
        return None;
    }
    let normal = newell(points).try_normalized()?;
    let origin = points[0];
    let mut weighted = Vector3::new(0.0, 0.0, 0.0);
    let mut total = 0.0;
    for i in 1..m - 1 {
        let a = points[i] - origin;
        let b = points[i + 1] - origin;
        let area = 0.5 * a.cross(b).dot(normal);
        weighted += (a + b) * (area / 3.0);
        total += area;
    }
    if total.abs() <= f64::EPSILON {
        return None;
    }
    Some(origin + weighted * (1.0 / total))
}

/// Whether two points agree under [`POINT_TOL`].
pub(crate) fn same_point(a: Point3, b: Point3) -> bool {
    a.distance_squared_to(b) <= POINT_TOL * POINT_TOL
}

/// Whether `p` lies on the closed segment `a`–`b` (within [`POINT_TOL`]).
#[cfg(test)]
fn on_segment(p: Point3, a: Point3, b: Point3) -> bool {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 <= POINT_TOL * POINT_TOL {
        return same_point(p, a);
    }
    let t = (p - a).dot(ab) / len2;
    if !(-POINT_TOL..=1.0 + POINT_TOL).contains(&t) {
        return false;
    }
    let foot = a + ab * t;
    same_point(p, foot)
}

/// Whether `p` lies strictly between `a` and `b` on the segment.
#[cfg(test)]
fn strictly_inside_segment(p: Point3, a: Point3, b: Point3) -> bool {
    on_segment(p, a, b) && !same_point(p, a) && !same_point(p, b)
}

// ---------------------------------------------------------------------------
// Reading a body
// ---------------------------------------------------------------------------

/// The loops of a planar face of `topo` whose edges are all straight, as
/// points in traversal order. `None` when the face is not planar or one of
/// its edges is not a line segment (this module settles planar bodies only).
pub(crate) fn face_loops(topo: &Topology, face: FaceId) -> Option<Vec<Vec<Point3>>> {
    let f = topo.face(face)?;
    if !matches!(f.surface, Surface::Plane(_)) {
        return None;
    }
    let mut loops = Vec::new();
    for &loop_id in topo.face_loops(face) {
        let mut points = Vec::new();
        for &coedge_id in topo.loop_coedges(loop_id) {
            let coedge = topo.coedge(coedge_id)?;
            let edge = topo.edge(coedge.edge)?;
            if !matches!(edge.curve, Some(Curve3D::Line(_))) {
                return None;
            }
            let from = if coedge.forward { edge.start } else { edge.end };
            points.push(topo.vertex(from)?.point);
        }
        loops.push(points);
    }
    Some(loops)
}

/// The faces of `body` in kernel order (shell by shell).
pub(crate) fn body_faces(topo: &Topology, body: BodyId) -> Vec<FaceId> {
    topo.body_faces(body)
}

/// The signed volume of the planar faces of `topo`: `+V` when its loops run
/// counter-clockwise about the outward normals, `-V` for the opposite
/// convention. A void shell oriented like the rest subtracts its volume.
///
/// # Errors
/// Code 2 when a face is not planar with straight edges.
pub(crate) fn signed_volume(topo: &Topology) -> Result<f64, FeatureError> {
    let mut total = 0.0;
    for index in 0..topo.parts().faces.len() {
        let face = FaceId::new(u32::try_from(index).map_err(|_| {
            FeatureError::InternalValidation("the face arena is past the id range")
        })?);
        let loops = face_loops(topo, face).ok_or(FeatureError::InternalValidation(
            "the volume of a body with a non-planar face is not settled here",
        ))?;
        for points in loops {
            let m = points.len();
            if m < 3 {
                continue;
            }
            let p0 = points[0].as_vector();
            for i in 1..m - 1 {
                let a = points[i].as_vector();
                let b = points[i + 1].as_vector();
                total += p0.dot(a.cross(b));
            }
        }
    }
    Ok(total / 6.0)
}

/// The total area of the planar faces of `topo`: per face, the outer loop's
/// area minus the holes' areas.
///
/// # Errors
/// Code 2 when a face is not planar with straight edges.
#[cfg(test)]
pub(crate) fn sheet_area(topo: &Topology) -> Result<f64, FeatureError> {
    let mut total = 0.0;
    for index in 0..topo.parts().faces.len() {
        let face = FaceId::new(u32::try_from(index).map_err(|_| {
            FeatureError::InternalValidation("the face arena is past the id range")
        })?);
        let loops = face_loops(topo, face).ok_or(FeatureError::InternalValidation(
            "the area of a body with a non-planar face is not settled here",
        ))?;
        let mut loops = loops.into_iter();
        if let Some(outer) = loops.next() {
            total += 0.5 * newell(&outer).length();
        }
        for hole in loops {
            total -= 0.5 * newell(&hole).length();
        }
    }
    Ok(total)
}

/// A face with its loops (outer first, then holes).
pub(crate) type FaceLoops = (FaceId, Vec<Vec<Point3>>);

/// The outward-oriented loops of every face of a closed planar body, with the
/// face id: the loops are flipped when the body's own convention is inward
/// (negative signed volume).
///
/// # Errors
/// Code 2 when a face is not planar with straight edges or the body has no
/// volume.
pub(crate) fn outward_faces(topo: &Topology, body: BodyId) -> Result<Vec<FaceLoops>, FeatureError> {
    let volume = signed_volume(topo)?;
    if volume.abs() <= POINT_TOL {
        return Err(FeatureError::InternalValidation(
            "the body encloses no volume",
        ));
    }
    let flip = volume < 0.0;
    let mut out = Vec::new();
    for face in body_faces(topo, body) {
        let mut loops = face_loops(topo, face).ok_or(FeatureError::InternalValidation(
            "a face of the body is not planar with straight edges",
        ))?;
        if flip {
            for l in &mut loops {
                l.reverse();
            }
        }
        out.push((face, loops));
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// Convex polyhedra
// ---------------------------------------------------------------------------

/// Solves the 3×3 system of three planes; `None` when they do not meet in a
/// single point.
#[cfg(test)]
fn intersect_three(a: &HalfSpace, b: &HalfSpace, c: &HalfSpace) -> Option<Point3> {
    let n1 = a.normal;
    let n2 = b.normal;
    let n3 = c.normal;
    let det = n1.dot(n2.cross(n3));
    if det.abs() < 1e-12 {
        return None;
    }
    let v = n2.cross(n3) * a.offset + n3.cross(n1) * b.offset + n1.cross(n2) * c.offset;
    let v = v * (1.0 / det);
    Some(Point3::new(v.x, v.y, v.z))
}

/// The convex polyhedron `∩ planes`, as its faces. `None` when the
/// intersection is empty, unbounded or degenerate (fewer than four faces).
#[cfg(test)]
pub(crate) fn convex_polyhedron(planes: &[HalfSpace]) -> Option<Vec<ConvexFace>> {
    let n = planes.len();
    let mut vertices: Vec<Point3> = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            for k in j + 1..n {
                let Some(p) = intersect_three(&planes[i], &planes[j], &planes[k]) else {
                    continue;
                };
                if planes.iter().all(|h| h.excess(p) <= POINT_TOL)
                    && !vertices.iter().any(|q| same_point(*q, p))
                {
                    vertices.push(p);
                }
            }
        }
    }
    if vertices.len() < 4 {
        return None;
    }
    let mut faces = Vec::new();
    for (index, plane) in planes.iter().enumerate() {
        let on: Vec<Point3> = vertices
            .iter()
            .copied()
            .filter(|p| plane.excess(*p).abs() <= POINT_TOL)
            .collect();
        if on.len() < 3 {
            continue;
        }
        let points = sort_ccw(&on, plane.normal);
        let points = drop_collinear(points);
        if points.len() >= 3 && newell(&points).length() > POINT_TOL {
            faces.push(ConvexFace {
                plane: index,
                points,
            });
        }
    }
    // A bounded polyhedron is closed: every face edge has a partner face.
    // An unbounded intersection leaves an edge with one face.
    if faces.len() < 4 || !convex_faces_closed(&faces) {
        return None;
    }
    Some(faces)
}

/// Whether every directed edge of the faces has its reverse in another face.
#[cfg(test)]
fn convex_faces_closed(faces: &[ConvexFace]) -> bool {
    let mut edges = Vec::new();
    for f in faces {
        let m = f.points.len();
        for i in 0..m {
            edges.push((f.points[i], f.points[(i + 1) % m]));
        }
    }
    edges.iter().all(|(a, b)| {
        edges
            .iter()
            .any(|(c, d)| same_point(*a, *d) && same_point(*b, *c))
    })
}

/// Sorts coplanar points counter-clockwise about `normal` around their mean.
#[cfg(test)]
fn sort_ccw(points: &[Point3], normal: Vector3) -> Vec<Point3> {
    let count = points.len() as f64;
    let mut sum = Vector3::new(0.0, 0.0, 0.0);
    for p in points {
        sum += p.as_vector();
    }
    let center = Point3::new(sum.x / count, sum.y / count, sum.z / count);
    let u = normal.arbitrary_perpendicular().normalized();
    let v = normal.cross(u);
    let mut keyed: Vec<(f64, Point3)> = points
        .iter()
        .map(|p| {
            let d = *p - center;
            (d.dot(v).atan2(d.dot(u)), *p)
        })
        .collect();
    keyed.sort_by(|a, b| a.0.total_cmp(&b.0));
    keyed.into_iter().map(|(_, p)| p).collect()
}

/// Removes the points of a closed polygon that lie on the segment between
/// their neighbours.
#[cfg(test)]
fn drop_collinear(points: Vec<Point3>) -> Vec<Point3> {
    let m = points.len();
    if m < 4 {
        return points;
    }
    let keep: Vec<Point3> = (0..m)
        .filter(|&i| {
            let prev = points[(i + m - 1) % m];
            let next = points[(i + 1) % m];
            !strictly_inside_segment(points[i], prev, next)
        })
        .map(|i| points[i])
        .collect();
    keep
}

/// The volume of a convex polyhedron given by its faces.
#[cfg(test)]
pub(crate) fn convex_volume(faces: &[ConvexFace]) -> f64 {
    let mut total = 0.0;
    for f in faces {
        let p0 = f.points[0].as_vector();
        for i in 1..f.points.len() - 1 {
            total += p0.dot(f.points[i].as_vector().cross(f.points[i + 1].as_vector()));
        }
    }
    total / 6.0
}

// ---------------------------------------------------------------------------
// The difference of two coplanar convex polygons
// ---------------------------------------------------------------------------

/// The difference `outer − inner` of two coplanar convex polygons, both
/// counter-clockwise about `normal`, with `inner` inside `outer`. Returns the
/// faces of the difference: each is an outer boundary (counter-clockwise)
/// with its holes (clockwise). Empty when the two polygons coincide.
///
/// # Errors
/// Code 2 when the boundaries cannot be chained into loops (the two polygons
/// touch at a single point, which pinches the difference).
#[cfg(test)]
pub(crate) fn convex_difference(
    outer: &[Point3],
    inner: &[Point3],
    normal: Vector3,
) -> Result<Vec<Vec<Vec<Point3>>>, FeatureError> {
    let mut segments: Vec<(Point3, Point3)> = Vec::new();
    // The outer boundary pieces not covered by the inner boundary, in the
    // outer polygon's direction.
    for (a, b) in split_edges(outer, inner) {
        let mid = a.midpoint(b);
        if !boundary_contains(inner, mid) {
            segments.push((a, b));
        }
    }
    // The inner boundary pieces not lying on the outer boundary, reversed.
    for (a, b) in split_edges(inner, outer) {
        let mid = a.midpoint(b);
        if !boundary_contains(outer, mid) {
            segments.push((b, a));
        }
    }
    let loops = chain_segments(segments)?;
    let mut faces: Vec<Vec<Vec<Point3>>> = Vec::new();
    let mut holes: Vec<Vec<Point3>> = Vec::new();
    for l in loops {
        if signed_area(&l, normal) > 0.0 {
            faces.push(vec![l]);
        } else {
            holes.push(l);
        }
    }
    if !holes.is_empty() {
        // A hole appears only when the inner polygon touches nothing of the
        // outer boundary, so there is exactly one outer loop.
        if faces.len() != 1 {
            return Err(FeatureError::InternalValidation(
                "a polygon difference left holes without a single outer boundary",
            ));
        }
        faces[0].extend(holes);
    }
    Ok(faces)
}

/// The edges of `polygon`, each split at the vertices of `other` that lie
/// strictly inside it.
#[cfg(test)]
fn split_edges(polygon: &[Point3], other: &[Point3]) -> Vec<(Point3, Point3)> {
    let m = polygon.len();
    let mut out = Vec::new();
    for i in 0..m {
        let a = polygon[i];
        let b = polygon[(i + 1) % m];
        let dir = b - a;
        let mut cuts: Vec<(f64, Point3)> = other
            .iter()
            .copied()
            .filter(|p| strictly_inside_segment(*p, a, b))
            .map(|p| ((p - a).dot(dir), p))
            .collect();
        cuts.sort_by(|x, y| x.0.total_cmp(&y.0));
        let mut from = a;
        for (_, p) in cuts {
            out.push((from, p));
            from = p;
        }
        out.push((from, b));
    }
    out
}

/// Whether `p` lies on the boundary of `polygon`.
#[cfg(test)]
fn boundary_contains(polygon: &[Point3], p: Point3) -> bool {
    let m = polygon.len();
    (0..m).any(|i| on_segment(p, polygon[i], polygon[(i + 1) % m]))
}

/// Chains directed segments end to start into closed loops.
#[cfg(test)]
fn chain_segments(mut segments: Vec<(Point3, Point3)>) -> Result<Vec<Vec<Point3>>, FeatureError> {
    let mut loops = Vec::new();
    while let Some((start, mut at)) = segments.pop() {
        let mut points = vec![start];
        let mut guard = 0usize;
        while !same_point(at, start) {
            let next: Vec<usize> = segments
                .iter()
                .enumerate()
                .filter(|(_, (a, _))| same_point(*a, at))
                .map(|(i, _)| i)
                .collect();
            if next.len() != 1 {
                return Err(FeatureError::InternalValidation(
                    "the difference boundary does not chain into simple loops",
                ));
            }
            let (_, b) = segments.swap_remove(next[0]);
            points.push(at);
            at = b;
            guard += 1;
            if guard > 10_000 {
                return Err(FeatureError::InternalValidation(
                    "the difference boundary does not close",
                ));
            }
        }
        loops.push(drop_collinear(points));
    }
    Ok(loops)
}

// ---------------------------------------------------------------------------
// The topology builder
// ---------------------------------------------------------------------------

/// The key of a built edge: its two vertices (lower first) and, for an arc,
/// its center (so a line and an arc between the same two points differ).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum EdgeKey {
    Line(VertexId, VertexId),
    #[cfg(test)]
    Arc(VertexId, VertexId, [u64; 3]),
}

/// The topology builder's state: the vertex and edge tables.
struct Builder {
    topo: Topology,
    vertices: Vec<(Point3, VertexId)>,
    edges: HashMap<EdgeKey, EdgeId>,
}

impl Builder {
    fn vertex(&mut self, p: Point3) -> VertexId {
        if let Some((_, id)) = self.vertices.iter().find(|(q, _)| same_point(*q, p)) {
            return *id;
        }
        let id = self.topo.add_vertex(p);
        self.vertices.push((p, id));
        id
    }

    /// The edge from `a` to `b` along `segment`, created on first use; the
    /// flag says whether the traversal runs along the edge's own direction.
    fn edge(
        &mut self,
        a: Point3,
        b: Point3,
        segment: Segment,
        normal: Vector3,
    ) -> Result<(EdgeId, bool), FeatureError> {
        // The plane normal orients arc segments only.
        #[cfg(not(test))]
        let _ = normal;
        let va = self.vertex(a);
        let vb = self.vertex(b);
        if va == vb {
            return Err(FeatureError::InternalValidation(
                "a built face has a zero-length boundary segment",
            ));
        }
        let (lo, hi) = if va <= vb { (va, vb) } else { (vb, va) };
        let key = match segment {
            Segment::Line => EdgeKey::Line(lo, hi),
            #[cfg(test)]
            Segment::Arc(c) => EdgeKey::Arc(
                lo,
                hi,
                [
                    (c.x / POINT_TOL).round().to_bits(),
                    (c.y / POINT_TOL).round().to_bits(),
                    (c.z / POINT_TOL).round().to_bits(),
                ],
            ),
        };
        if let Some(&id) = self.edges.get(&key) {
            let edge = self.topo.edge(id).ok_or(FeatureError::InternalValidation(
                "a built edge does not resolve",
            ))?;
            return Ok((id, edge.start == va));
        }
        let curve = match segment {
            Segment::Line => Line3D::create(a, b)
                .map(Curve3D::Line)
                .map_err(|_| FeatureError::InternalValidation("a built line edge failed"))?,
            #[cfg(test)]
            Segment::Arc(c) => arc_curve(c, a, b, normal)?,
        };
        let id = self
            .topo
            .add_edge(curve, va, vb)
            .map_err(|_| FeatureError::InternalValidation("a built edge failed"))?;
        self.edges.insert(key, id);
        Ok((id, true))
    }
}

/// The shorter circular arc about `center` from `a` to `b` in the plane with
/// normal `normal`, running counter-clockwise about the normal when the turn
/// from `a` to `b` is counter-clockwise, clockwise otherwise (the arc is
/// always stored counter-clockwise about its own axis, so the axis is flipped
/// for a clockwise turn).
#[cfg(test)]
fn arc_curve(
    center: Point3,
    a: Point3,
    b: Point3,
    normal: Vector3,
) -> Result<Curve3D, FeatureError> {
    let ra = a - center;
    let rb = b - center;
    let radius = ra.length();
    let turn = ra.cross(rb).dot(normal);
    let axis = if turn >= 0.0 { normal } else { -normal };
    let reference = ra.normalized();
    let sweep = ra.angle_to(rb);
    cw_geom::Arc3D::create_by_center(center, axis, reference, radius, 0.0, sweep)
        .map(Curve3D::Arc)
        .map_err(|_| FeatureError::InternalValidation("a built arc edge failed"))
}

/// Builds one body from planar shells: shared vertices and edges are merged,
/// every loop becomes one co-edge per segment, and the result is checked with
/// `validity::check`.
///
/// # Errors
/// Code 2 when a face is degenerate, a curve cannot be built, or the result
/// fails structural validity.
pub(crate) fn build_topology(shells: &[ShellSpec]) -> Result<Topology, FeatureError> {
    build_topology_with_edges(shells, &[])
}

/// As [`build_topology`], with the straight edges `edges` made first, in that order and
/// each running from its first point to its second (the faces then reuse them).
pub(crate) fn build_topology_with_edges(
    shells: &[ShellSpec],
    edges: &[(Point3, Point3)],
) -> Result<Topology, FeatureError> {
    let mut b = Builder {
        topo: Topology::new(),
        vertices: Vec::new(),
        edges: HashMap::new(),
    };
    for &(p, q) in edges {
        b.edge(p, q, Segment::Line, Vector3::Z)?;
    }
    let body = b.topo.add_body();
    let lump = b
        .topo
        .add_lump(body)
        .map_err(|_| FeatureError::InternalValidation("the built body has no lump slot"))?;
    for spec in shells {
        let shell = b
            .topo
            .add_shell(lump, spec.closed)
            .map_err(|_| FeatureError::InternalValidation("the built lump has no shell slot"))?;
        if spec.void {
            b.topo.parts_mut().shells[shell.index() as usize].void = true;
        }
        for face in &spec.faces {
            let origin = face
                .loops
                .first()
                .and_then(|l| l.first())
                .map(|(p, _)| *p)
                .ok_or(FeatureError::InternalValidation("a built face has no loop"))?;
            let plane = match face.frame {
                Some((o, u)) => Plane::create_using_directions(o, u, face.normal.cross(u)),
                None => Plane::create(origin, face.normal),
            }
            .map_err(|_| FeatureError::InternalValidation("a built face plane failed"))?;
            let face_id = b
                .topo
                .add_face(Surface::Plane(plane), shell)
                .map_err(|_| FeatureError::InternalValidation("a built face failed"))?;
            for l in &face.loops {
                let loop_id = b
                    .topo
                    .add_loop(face_id)
                    .map_err(|_| FeatureError::InternalValidation("a built loop failed"))?;
                let m = l.len();
                for i in 0..m {
                    let (a, segment) = l[i];
                    let (next, _) = l[(i + 1) % m];
                    let (edge, forward) = b.edge(a, next, segment, face.normal)?;
                    b.topo
                        .add_coedge(edge, loop_id, forward)
                        .map_err(|_| FeatureError::InternalValidation("a built co-edge failed"))?;
                }
            }
        }
    }
    let problems = validity::check(&b.topo);
    if !problems.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the built body failed structural validity",
        ));
    }
    Ok(b.topo)
}

/// The convex faces as outward [`PlanarFace`]s.
#[cfg(test)]
pub(crate) fn convex_planar_faces(faces: &[ConvexFace], planes: &[HalfSpace]) -> Vec<PlanarFace> {
    faces
        .iter()
        .map(|f| PlanarFace::polygon(planes[f.plane].normal, vec![f.points.clone()]))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64, z: f64) -> Point3 {
        Point3::new(x, y, z)
    }

    fn v(x: f64, y: f64, z: f64) -> Vector3 {
        Vector3::new(x, y, z)
    }

    /// The axis-aligned box `[x0,x1]×[y0,y1]×[z0,z1]` as six half-spaces in
    /// the order −x, +x, −y, +y, −z, +z.
    fn box_planes(lo: [f64; 3], hi: [f64; 3]) -> Vec<HalfSpace> {
        vec![
            HalfSpace {
                normal: v(-1.0, 0.0, 0.0),
                offset: -lo[0],
            },
            HalfSpace {
                normal: v(1.0, 0.0, 0.0),
                offset: hi[0],
            },
            HalfSpace {
                normal: v(0.0, -1.0, 0.0),
                offset: -lo[1],
            },
            HalfSpace {
                normal: v(0.0, 1.0, 0.0),
                offset: hi[1],
            },
            HalfSpace {
                normal: v(0.0, 0.0, -1.0),
                offset: -lo[2],
            },
            HalfSpace {
                normal: v(0.0, 0.0, 1.0),
                offset: hi[2],
            },
        ]
    }

    #[test]
    fn newell_area_and_centroid_of_a_square() {
        let square = [
            p(0.0, 0.0, 0.0),
            p(2.0, 0.0, 0.0),
            p(2.0, 2.0, 0.0),
            p(0.0, 2.0, 0.0),
        ];
        assert!((signed_area(&square, v(0.0, 0.0, 1.0)) - 4.0).abs() < 1e-12);
        assert!((signed_area(&square, v(0.0, 0.0, -1.0)) + 4.0).abs() < 1e-12);
        let c = polygon_centroid(&square).unwrap();
        assert!(same_point(c, p(1.0, 1.0, 0.0)));
    }

    #[test]
    fn the_box_polyhedron_has_six_faces_and_its_volume() {
        let planes = box_planes([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
        let faces = convex_polyhedron(&planes).unwrap();
        assert_eq!(faces.len(), 6);
        assert!((convex_volume(&faces) - 32.0).abs() < 1e-9);
        for f in &faces {
            // Every face runs counter-clockwise about its outward normal.
            assert!(signed_area(&f.points, planes[f.plane].normal) > 0.0);
            assert_eq!(f.points.len(), 4);
        }
    }

    #[test]
    fn an_unbounded_or_empty_intersection_is_none() {
        let mut planes = box_planes([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
        planes.pop();
        assert!(convex_polyhedron(&planes).is_none(), "open towards +z");
        let empty = box_planes([1.0, 1.0, 1.0], [0.0, 0.0, 0.0]);
        assert!(convex_polyhedron(&empty).is_none());
    }

    #[test]
    fn a_built_box_is_valid_with_its_volume_and_area() {
        let planes = box_planes([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
        let faces = convex_polyhedron(&planes).unwrap();
        let topo = build_topology(&[ShellSpec {
            faces: convex_planar_faces(&faces, &planes),
            closed: true,
            void: false,
        }])
        .unwrap();
        assert_eq!(topo.parts().faces.len(), 6);
        assert_eq!(topo.parts().edges.len(), 12);
        assert_eq!(topo.parts().vertices.len(), 8);
        assert!((signed_volume(&topo).unwrap() - 32.0).abs() < 1e-9);
        assert!((sheet_area(&topo).unwrap() - 64.0).abs() < 1e-9);
        let outward = outward_faces(&topo, BodyId::new(0)).unwrap();
        assert_eq!(outward.len(), 6);
    }

    #[test]
    fn a_void_shell_subtracts_its_volume() {
        let outer_planes = box_planes([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
        let inner_planes = box_planes([-1.0, -1.0, 0.5], [1.0, 1.0, 1.5]);
        let outer = convex_polyhedron(&outer_planes).unwrap();
        let inner = convex_polyhedron(&inner_planes).unwrap();
        let cavity: Vec<PlanarFace> = convex_planar_faces(&inner, &inner_planes)
            .iter()
            .map(PlanarFace::reversed)
            .collect();
        let topo = build_topology(&[
            ShellSpec {
                faces: convex_planar_faces(&outer, &outer_planes),
                closed: true,
                void: false,
            },
            ShellSpec {
                faces: cavity,
                closed: true,
                void: true,
            },
        ])
        .unwrap();
        assert_eq!(topo.parts().faces.len(), 12);
        assert!((signed_volume(&topo).unwrap() - (32.0 - 4.0)).abs() < 1e-9);
        assert!(topo.parts().shells[1].void);
    }

    #[test]
    fn a_strictly_inner_square_leaves_an_annulus() {
        let n = v(0.0, 0.0, 1.0);
        let outer = [
            p(-2.0, -2.0, 0.0),
            p(2.0, -2.0, 0.0),
            p(2.0, 2.0, 0.0),
            p(-2.0, 2.0, 0.0),
        ];
        let inner = [
            p(-1.0, -1.0, 0.0),
            p(1.0, -1.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(-1.0, 1.0, 0.0),
        ];
        let faces = convex_difference(&outer, &inner, n).unwrap();
        assert_eq!(faces.len(), 1);
        assert_eq!(faces[0].len(), 2, "one outer boundary and one hole");
        let area = signed_area(&faces[0][0], n) + signed_area(&faces[0][1], n);
        assert!((area - 12.0).abs() < 1e-12);
    }

    #[test]
    fn an_inner_square_on_three_sides_leaves_a_strip() {
        let n = v(1.0, 0.0, 0.0);
        // The +x face of the box (y, z) and the cavity's face from z = 0.2 up.
        let outer = [
            p(2.0, -2.0, 0.0),
            p(2.0, 2.0, 0.0),
            p(2.0, 2.0, 2.0),
            p(2.0, -2.0, 2.0),
        ];
        let inner = [
            p(2.0, -2.0, 0.2),
            p(2.0, 2.0, 0.2),
            p(2.0, 2.0, 2.0),
            p(2.0, -2.0, 2.0),
        ];
        let faces = convex_difference(&outer, &inner, n).unwrap();
        assert_eq!(faces.len(), 1);
        assert_eq!(faces[0].len(), 1);
        assert_eq!(faces[0][0].len(), 4);
        assert!((signed_area(&faces[0][0], n) - 0.8).abs() < 1e-12);
    }

    #[test]
    fn coinciding_polygons_leave_nothing() {
        let n = v(0.0, 0.0, 1.0);
        let square = [
            p(0.0, 0.0, 0.0),
            p(1.0, 0.0, 0.0),
            p(1.0, 1.0, 0.0),
            p(0.0, 1.0, 0.0),
        ];
        assert!(convex_difference(&square, &square, n).unwrap().is_empty());
    }

    #[test]
    fn a_reversed_face_negates_the_normal_and_the_winding() {
        let n = v(0.0, 0.0, 1.0);
        let face = PlanarFace {
            normal: n,
            loops: vec![vec![
                (p(0.0, 0.0, 0.0), Segment::Line),
                (p(1.0, 0.0, 0.0), Segment::Arc(p(0.0, 0.0, 0.0))),
                (p(0.0, 1.0, 0.0), Segment::Line),
            ]],
            frame: None,
        };
        let r = face.reversed();
        assert_eq!(r.normal, -n);
        // The arc that ran from (1,0) to (0,1) now runs from (0,1) to (1,0):
        // it leaves (0,1).
        assert_eq!(r.loops[0][0], (p(0.0, 0.0, 0.0), Segment::Line));
        assert_eq!(
            r.loops[0][1],
            (p(0.0, 1.0, 0.0), Segment::Arc(p(0.0, 0.0, 0.0)))
        );
        assert_eq!(r.loops[0][2], (p(1.0, 0.0, 0.0), Segment::Line));
    }

    #[test]
    fn a_quarter_disc_sector_builds_as_a_valid_sheet() {
        let n = v(0.0, 0.0, 1.0);
        let face = PlanarFace {
            normal: n,
            loops: vec![vec![
                (p(0.0, 0.0, 0.0), Segment::Line),
                (p(1.0, 0.0, 0.0), Segment::Arc(p(0.0, 0.0, 0.0))),
                (p(0.0, 1.0, 0.0), Segment::Line),
            ]],
            frame: None,
        };
        let topo = build_topology(&[ShellSpec {
            faces: vec![face],
            closed: false,
            void: false,
        }])
        .unwrap();
        assert_eq!(topo.parts().edges.len(), 3);
        assert!(
            topo.parts()
                .edges
                .iter()
                .any(|e| matches!(e.curve, Some(Curve3D::Arc(_))))
        );
    }
}
