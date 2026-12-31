//! The kernel boundary (§8): the operations `TemporaryBRepManager` delegates to, as the
//! feature map specifies them. Every function here works
//! on whole topologies (the kernel's own bodies) and never mutates its inputs: the
//! manager copies first, as Fusion does.
//!
//! A wire body — the result of copying a loop or an edge, and of the wire-building
//! operations — is represented as a body whose edges are free entities (no faces, loops
//! or co-edges reference them); the body exposes them through [`BRepBody::edges`]. The
//! builder's wire definitions are inert (§7.1), so this is the only wire channel in the
//! crate's topology model.

use std::collections::{BTreeMap, HashMap, HashSet};

use cw_geom::{
    Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, EllipticalCone, EllipticalCylinder, GeomError,
    Line3D, Plane, Sphere, Surface, Torus, conventions::circle_reference_direction,
};
use cw_math::{BoundingBox3, Matrix4, OrientedBoundingBox3, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, LoopId, LoopType, LumpId, ShellId, Topology, VertexId};

use crate::body::BRepBody;
use crate::conventions::{KERNEL_POINT_TOL, POINT_EQUALITY_TOL, VECTOR_EQUALITY_TOL, points_equal};
use crate::error::BRepError;

/// The squared point-equality tolerance: two points are equal when their
/// squared distance is at most this.
const POINT_EQUALITY_TOL_SQ: f64 = POINT_EQUALITY_TOL * POINT_EQUALITY_TOL;

/// The sample count of the polyline approximation used for the wire
/// self-intersection check (64 spans per curve).
const POLYLINE_SAMPLES: usize = 65;

/// Every coordinate of `p` is finite. The geometry factories accept non-finite input; the
/// kernel never builds geometry from it.
fn finite_point(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// Every component of `v` is finite.
fn finite_vector(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Turns a missing topology entity or a failed construction step into an internal
/// error (code 2) instead of a panic: the operation fails and its partial result is
/// dropped.
trait OrInternal<T> {
    fn or_internal(self, what: &str) -> Result<T, BRepError>;
}

impl<T> OrInternal<T> for Option<T> {
    fn or_internal(self, what: &str) -> Result<T, BRepError> {
        self.ok_or_else(|| BRepError::internal(format!("kernel invariant failed: {what}")))
    }
}

impl<T, E> OrInternal<T> for Result<T, E> {
    fn or_internal(self, what: &str) -> Result<T, BRepError> {
        self.map_err(|_| BRepError::internal(format!("kernel invariant failed: {what}")))
    }
}

/// The full copy of a body (§8 `copy`). The copy is a new
/// temporary body; the input is never touched. The transient flags are forced on (a
/// copied body is temporary whatever the source was), the assembly-context transform
/// and the extent ride along.
#[must_use]
pub fn copy_body(body: &BRepBody) -> BRepBody {
    let mut copy = body.clone();
    copy.set_is_transient(true);
    copy.set_is_temporary(true);
    copy
}

/// `copy` of one face: a single-face sheet body (§8). The face keeps its surface and
/// its loops (with their co-edge directions); the edges and vertices it references are
/// copied with it. The input body is never touched.
///
/// # Errors
/// A validation failure for `bRepEntity` when the face id does not resolve in the body;
/// a copy failure (`Body copy failed`) when the face carries a dangling loop or
/// co-edge (the kernel copy fails on incomplete topology).
pub fn copy_face(body: &BRepBody, face: FaceId) -> Result<BRepBody, BRepError> {
    let src = body.topology();
    let Some(face_rec) = body.face(face) else {
        return Err(BRepError::validation("bRepEntity"));
    };
    let loops = face_rec.loops.clone();
    let surface = face_rec.surface.clone();

    let mut out = Topology::new();
    let out_body = out.add_body();
    let Ok(lump) = out.add_lump(out_body) else {
        return Err(copy_failed());
    };
    let Ok(shell) = out.add_shell(lump, false) else {
        return Err(copy_failed());
    };
    let Ok(out_face) = out.add_face(surface, shell) else {
        return Err(copy_failed());
    };

    let mut map = CopyMap::default();
    if !copy_loop_chain(src, &loops, &mut out, out_face, &mut map) {
        return Err(copy_failed());
    }
    Ok(finish(out))
}

/// `copy` of one loop: a wire body with one edge per loop edge (§8). The loop's
/// co-edge order is kept; an edge referenced twice by the loop (a seam) appears once.
/// The input body is never touched.
///
/// # Errors
/// A validation failure for `bRepEntity` when the loop id does not resolve; a copy
/// failure (`Body copy failed`) on a dangling loop or co-edge.
pub fn copy_loop(body: &BRepBody, loop_id: LoopId) -> Result<BRepBody, BRepError> {
    let src = body.topology();
    let Some(loop_rec) = src.loop_(loop_id) else {
        return Err(BRepError::validation("bRepEntity"));
    };
    let coedges = loop_rec.coedges.clone();

    let mut out = Topology::new();
    let out_body = out.add_body();
    // A wire body has no faces: the co-edges are dropped and their edges copied as
    // free entities, in loop order.
    let mut map = CopyMap::default();
    for coedge in &coedges {
        let Some(coedge_rec) = src.coedge(*coedge) else {
            return Err(copy_failed());
        };
        copy_one_edge(src, coedge_rec.edge, &mut out, &mut map);
    }
    if map.edges.is_empty() {
        return Err(copy_failed());
    }
    let _ = out_body;
    Ok(finish(out))
}

/// `copy` of one edge: a wire body with that one edge (§8). The edge's curve and its
/// two vertices are copied; the input body is never touched.
///
/// # Errors
/// A validation failure for `bRepEntity` when the edge id does not resolve; a copy
/// failure (`Body copy failed`) on a dangling edge.
pub fn copy_edge_entity(body: &BRepBody, edge: EdgeId) -> Result<BRepBody, BRepError> {
    let src = body.topology();
    let Some(edge_rec) = src.edge(edge) else {
        return Err(BRepError::validation("bRepEntity"));
    };
    let edge_copy = edge_rec.clone();
    let start = edge_rec.start;
    let end = edge_rec.end;

    let mut out = Topology::new();
    let out_body = out.add_body();
    let mut map = CopyMap::default();
    let start_vid = copy_vertex(src, start, &mut out, &mut map);
    let end_vid = copy_vertex(src, end, &mut out, &mut map);
    if out.add_edge_like(&edge_copy, start_vid, end_vid).is_err() {
        return Err(copy_failed());
    }
    let _ = out_body;
    Ok(finish(out))
}

/// Exact tensor-product images of a sphere or a ring torus. Each quadrant
/// is a rational quadratic with the tangent intersection as middle pole.
fn affine_revolution(surface: &Surface, matrix: &Matrix4) -> Result<Surface, BRepError> {
    use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties as Flags};
    let (centre, axis, x, major, minor) = match surface {
        Surface::Sphere(s) => (
            s.origin(),
            s.pole(),
            s.reference_direction(),
            0.,
            s.radius(),
        ),
        Surface::Torus(t) => (
            t.origin(),
            t.axis(),
            t.reference_direction(),
            t.major_radius(),
            t.minor_radius(),
        ),
        _ => return Err(BRepError::internal("invalid surface transform")),
    };
    let ring = [
        (1., 0.),
        (1., 1.),
        (0., 1.),
        (-1., 1.),
        (-1., 0.),
        (-1., -1.),
        (0., -1.),
        (1., -1.),
        (1., 0.),
    ];
    let knots = [0., 0., 0., 1., 1., 2., 2., 3., 3., 4., 4., 4.];

    let half = [(0., -1.), (1., -1.), (1., 0.), (1., 1.), (0., 1.)];
    let meridian = if major == 0. { &half[..] } else { &ring[..] };
    let half_knots = [0., 0., 0., 1., 1., 2., 2., 2.];
    let v_knots = if major == 0. {
        &half_knots[..]
    } else {
        &knots[..]
    };
    let weight = |i: usize| {
        if i.is_multiple_of(2) {
            1.
        } else {
            std::f64::consts::FRAC_1_SQRT_2
        }
    };
    let y = axis.cross(x);
    let mut poles = Vec::with_capacity(ring.len() * meridian.len());
    let mut weights = Vec::with_capacity(poles.capacity());
    for (i, &(a, b)) in ring.iter().enumerate() {
        let radial = x * a + y * b;
        for (j, &(r, z)) in meridian.iter().enumerate() {
            poles.push(centre + radial * (major + r * minor) + axis * (minor * z));
            weights.push(weight(i) * weight(j));
        }
    }
    let rational = Flags::OPEN | Flags::RATIONAL;
    let mut patch = NurbsSurface::create(
        2,
        2,
        ring.len(),
        meridian.len(),
        &poles,
        &knots,
        v_knots,
        &weights,
        rational,
        rational,
    )
    .map_err(|_| BRepError::internal("invalid rational revolution"))?;
    patch.transform_affine(matrix);
    Ok(Surface::Nurbs(patch))
}

/// Transform the generators of a ruled quadric. The projection along the
/// transformed axis describes the same infinite cylinder even for a shear.
/// Diagonalising the radial Gram matrix gives the new principal radii.
fn affine_ruled(surface: &Surface, m: &Matrix4) -> Result<Option<Surface>, BRepError> {
    let (centre, axis, first, a, b, angle, inside) = match surface {
        Surface::Cylinder(c) => (
            c.origin(),
            c.axis(),
            c.reference_direction(),
            c.radius(),
            c.radius(),
            0.,
            c.is_inward(),
        ),
        Surface::EllipticalCylinder(c) => (
            c.origin(),
            c.axis(),
            c.reference_direction(),
            c.major_radius(),
            c.minor_radius(),
            0.,
            c.is_inward(),
        ),
        Surface::Cone(c) => (
            c.origin(),
            c.axis(),
            c.reference_direction(),
            c.radius(),
            c.radius(),
            c.half_angle(),
            c.is_inward(),
        ),
        Surface::EllipticalCone(c) => (
            c.origin(),
            c.axis(),
            c.reference_direction(),
            c.major_radius(),
            c.minor_radius(),
            c.half_angle(),
            c.is_inward(),
        ),
        _ => return Ok(None),
    };
    let centre = centre.transformed(m);
    let axis_image = m.transform_vector(axis);
    let height = axis_image.length();
    let Some(n) = axis_image.try_normalized() else {
        return Err(BRepError::internal("collapsed axis"));
    };
    let x = m.transform_vector(first * a);
    let y = m.transform_vector(axis.cross(first) * b);
    if angle != 0. && [x, y].iter().any(|v| v.dot(n).abs() > 1e-10 * v.length()) {
        return Err(BRepError::internal(
            "an oblique cone requires a spline surface",
        ));
    }
    let x = x - n * x.dot(n);
    let y = y - n * y.dot(n);
    let phase = 0.5 * (2. * x.dot(y)).atan2(x.dot(x) - y.dot(y));
    let (s, c) = phase.sin_cos();
    let major = x * c + y * s;
    let longest = major.length();
    let shortest = (y * c - x * s).length();
    if !finite_point(centre) || !longest.is_finite() || !shortest.is_finite() || shortest <= 1e-12 {
        return Err(BRepError::internal("degenerate section"));
    }
    let opening = (angle.tan() * longest / (height * a)).atan();
    let mut mapped = if (longest - shortest).abs() <= 1e-12 * longest {
        if angle == 0. {
            Surface::Cylinder(Cylinder::create(centre, n, longest)?)
        } else {
            Surface::Cone(Cone::create(centre, n, longest, opening)?)
        }
    } else if angle == 0. {
        Surface::EllipticalCylinder(EllipticalCylinder::create(
            centre, n, major, longest, shortest,
        )?)
    } else {
        Surface::EllipticalCone(EllipticalCone::create(
            centre, n, major, longest, shortest, opening,
        )?)
    };
    match &mut mapped {
        Surface::Cylinder(c) => c.set_inward(inside),
        Surface::Cone(c) => c.set_inward(inside),
        Surface::EllipticalCylinder(c) => c.set_inward(inside),
        Surface::EllipticalCone(c) => c.set_inward(inside),
        _ => unreachable!(),
    }
    Ok(Some(mapped))
}

/// Applies the 4×4 homogeneous `matrix` to every vertex,
/// edge curve and face surface of the body, in place (§8 `transform`). The identity matrix
/// is skipped (Fusion leaves the body untouched for it). Scale, reflection and
/// shear are all accepted — the layer makes no rigidity check. The body is left unchanged
/// when any geometry rejects the matrix (the kernel transform is all-or-nothing here: the
/// parts are transformed on a clone and committed only when every piece accepts).
///
/// # Errors
/// The geometry kernel's rejection of the matrix (a NURBS curve or surface rejects a
/// non-finite one, mapped through the geometry error); the body is then untouched.
pub fn transform_body(body: &mut BRepBody, matrix: &Matrix4) -> Result<(), BRepError> {
    if *matrix == Matrix4::IDENTITY {
        return Ok(());
    }
    // Bound the squared stretch by the largest absolute row sum of MᵀM.
    // This is exact for orthogonal columns, and encloses a sheared tolerance ball.
    let axes = [Vector3::X, Vector3::Y, Vector3::Z].map(|v| matrix.transform_vector(v));
    let stretch = axes
        .iter()
        .map(|a| axes.iter().map(|b| a.dot(*b).abs()).sum::<f64>())
        .fold(0.0, f64::max)
        .sqrt();
    if !matrix.as_array().iter().all(|c| c.is_finite()) || !stretch.is_finite() {
        return Err(BRepError::internal("invalid body transform"));
    }
    let scaled = |r: f64| {
        if (stretch - 1.).abs() <= 8. * f64::EPSILON {
            r
        } else {
            r * stretch
        }
    };
    let mut parts = body.topology().parts().clone();
    for vertex in &mut parts.vertices {
        vertex.point = vertex.point.transformed(matrix);
        vertex.tolerance = vertex.tolerance.map(scaled);
    }
    for edge in &mut parts.edges {
        edge.tolerance = edge.tolerance.map(scaled);
        if let Some(curve) = &mut edge.curve {
            curve.transform_by(matrix)?;
        }
    }
    let mut remapped = HashSet::new();
    for (slot, face) in parts.faces.iter_mut().enumerate() {
        if let Surface::Nurbs(surface) = &mut face.surface {
            surface.transform_affine(matrix);
        } else if face.surface.transform_proper(matrix).is_err() {
            face.surface = match affine_ruled(&face.surface, matrix)? {
                Some(surface) => surface,
                None => affine_revolution(&face.surface, matrix)?,
            };
            remapped.insert(slot);
        }
    }
    // A different axis scale or ellipse phase changes the face coordinates.
    // The edge curves still give the exact 3-D trims.
    if !remapped.is_empty() {
        for coedge in &mut parts.coedges {
            if let cw_topology::CoEdgeOwner::Loop(l) = coedge.owner
                && let Some(lp) = parts.loops.get(l.index() as usize)
                && remapped.contains(&(lp.face.index() as usize))
            {
                coedge.pcurve = None;
            }
        }
    }
    *body.topology_mut().parts_mut() = parts;
    // The exact extent of the moved geometry.
    let extent = crate::extent::body_extent(body);
    body.set_bounding_box(extent);
    Ok(())
}

/// Mirrors a body in the plane through `origin` with unit-normalised
/// `normal`. Every point maps to its mirror image, and the body keeps its
/// sense: a face whose normal pointed out of the material still does, and
/// every face keeps its `isParamReversed` flag. A plane's U direction is the
/// mirrored U and its V direction the mirrored V reversed, so its normal is
/// the mirrored normal; the other surfaces carry the reflection in their
/// frames and keep reporting the mirrored normal. Every loop runs the other
/// way (a mirror turns the order of a loop around), and a plane face's
/// parameter-space curves are dropped, to be mapped from the edges.
///
/// # Errors
/// An internal error (code 2) for a zero normal, or a surface or curve that
/// refuses the reflection.
pub fn mirror_body(body: &mut BRepBody, origin: Point3, normal: Vector3) -> Result<(), BRepError> {
    let len = normal.length();
    if len.is_nan() || len <= 1e-12 {
        return Err(BRepError::internal("the mirror plane has no normal"));
    }
    let n = normal / len;
    let d = 2.0 * (origin - Point3::ORIGIN).dot(n);
    let mut m = [[0.0; 4]; 4];
    let nn = [n.x, n.y, n.z];
    for (i, row) in m.iter_mut().take(3).enumerate() {
        for (j, cell) in row.iter_mut().take(3).enumerate() {
            *cell = if i == j { 1.0 } else { 0.0 } - 2.0 * nn[i] * nn[j];
        }
        row[3] = d * nn[i];
    }
    m[3][3] = 1.0;
    let matrix = Matrix4::from_rows(m);
    let mut parts = body.topology().parts().clone();
    for vertex in &mut parts.vertices {
        vertex.point = vertex.point.transformed(&matrix);
    }
    for edge in &mut parts.edges {
        if let Some(curve) = &mut edge.curve {
            curve.transform_by(&matrix)?;
        }
    }
    let mut plane_faces = Vec::new();
    for (slot, face) in parts.faces.iter_mut().enumerate() {
        if let Surface::Plane(plane) = &face.surface {
            let o = plane.origin().transformed(&matrix);
            let u = matrix.transform_vector(plane.u_direction());
            let v = -matrix.transform_vector(plane.v_direction());
            face.surface = Surface::Plane(
                Plane::create_using_directions(o, u, v)
                    .map_err(|_| BRepError::internal("the mirrored plane is degenerate"))?,
            );
            plane_faces.push(slot);
        } else {
            face.surface.transform_by(&matrix)?;
        }
    }
    for coedge in &mut parts.coedges {
        if let cw_topology::CoEdgeOwner::Loop(l) = coedge.owner
            && let Some(lp) = parts.loops.get(l.index() as usize)
            && plane_faces.contains(&(lp.face.index() as usize))
        {
            coedge.pcurve = None;
        }
    }
    let mut topo = Topology::from_parts(parts);
    for l in 0..topo.parts().loops.len() {
        cw_topology::repair::reverse_loop(&mut topo, LoopId::new(l as u32));
    }
    *body.topology_mut() = Topology::from_parts(topo.parts().clone());
    let extent = crate::extent::body_extent(body);
    body.set_bounding_box(extent);
    Ok(())
}

/// The temporary solid box of §8 `createBox`. The faces are added in the recorded order
/// (+height, −height, −width, −length, +width, +length) and every edge is referenced by
/// exactly the two faces it bounds, so the single shell is closed and the body is a
/// solid. Any positive height builds the solid, however small. A height of exactly zero
/// builds only the bottom face, as a double-sided sheet: one face whose normal is
/// −height, four edges, four vertices, one open shell, zero volume.
///
/// The recorded entity numbering is flat — faces 0–5, then edges 6–17, then vertices
/// 18–25 under one counter — which per-array ids do not reproduce; the per-array order
/// and the relative orders are kept.
///
/// The extent is the box's own axis-aligned extent: the construction knows it exactly.
///
/// # Errors
/// Never for the inputs the manager passes: the oriented box validated its sizes and
/// directions at creation, the manager rejects a length or width at or below the kernel
/// point tolerance before calling in, and the topology references are created in order.
pub fn build_box(obb: &OrientedBoundingBox3) -> Result<BRepBody, BRepError> {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).or_internal("the body was just added")?;
    let sheet = if obb.height() > 0.0 {
        add_box_solid(&mut topo, lump, obb)?;
        None
    } else {
        Some(add_box_sheet(&mut topo, lump, obb)?)
    };
    let mut out = BRepBody::from_topology(topo, obb.axis_aligned());
    if let Some(face) = sheet {
        out.mark_double_sided(face);
    }
    Ok(out)
}

/// The straight edge curve between two box corners. A line segment needs its ends
/// apart under the global point tolerance; the vertical edges of a box whose height is
/// positive but below that tolerance keep a degree-1 NURBS segment between the same
/// two points instead, so the solid still builds.
fn box_edge_curve(start: Point3, end: Point3) -> Result<Curve3D, BRepError> {
    match Line3D::create_proper(start, end) {
        Ok(line) => Ok(Curve3D::Line(line)),
        Err(_) => cw_nurbs::convert::line_segment(start, end)
            .map(Curve3D::Nurbs)
            .map_err(|_| BRepError::internal("box edge construction failed")),
    }
}

/// The eight vertices, twelve edges and six faces of the closed box solid. The corner
/// indices follow `OrientedBoundingBox3::corners`: bit 0 selects +length, bit 1 +width,
/// bit 2 +height.
fn add_box_solid(
    topo: &mut Topology,
    lump: LumpId,
    obb: &OrientedBoundingBox3,
) -> Result<(), BRepError> {
    let corners = obb.corners();
    let verts: Vec<VertexId> = corners.iter().map(|c| topo.add_vertex(*c)).collect();

    // The twelve edges, stored from the lower to the higher corner index.
    let pairs: [(usize, usize); 12] = [
        (0, 1),
        (0, 2),
        (0, 4),
        (1, 3),
        (1, 5),
        (2, 3),
        (2, 6),
        (3, 7),
        (4, 5),
        (4, 6),
        (5, 7),
        (6, 7),
    ];
    let mut edges: Vec<EdgeId> = Vec::with_capacity(12);
    for &(a, b) in &pairs {
        let curve = box_edge_curve(corners[a], corners[b])?;
        edges.push(
            topo.add_edge(curve, verts[a], verts[b])
                .or_internal("vertices added")?,
        );
    }
    // The edge between two corners and whether a walk from `a` to `b` follows it.
    let edge_at = |a: usize, b: usize| -> Result<(EdgeId, bool), BRepError> {
        let (lo, hi) = (a.min(b), a.max(b));
        let i = pairs
            .iter()
            .position(|&(x, y)| x == lo && y == hi)
            .or_internal("a box edge")?;
        Ok((edges[i], lo == a))
    };

    let shell = topo
        .add_shell(lump, true)
        .or_internal("the lump was just added")?;
    let center = obb.center_point();
    let (l, w, h) = (
        obb.length_direction(),
        obb.width_direction(),
        obb.height_direction(),
    );
    // (corner winding, outward normal, plane origin), in the recorded face order.
    let faces: [([usize; 4], Vector3, Point3); 6] = [
        ([4, 5, 7, 6], h, center + h * (0.5 * obb.height())),
        ([0, 2, 3, 1], -h, center + h * (-0.5 * obb.height())),
        ([0, 1, 5, 4], -w, center + w * (-0.5 * obb.width())),
        ([0, 4, 6, 2], -l, center + l * (-0.5 * obb.length())),
        ([2, 6, 7, 3], w, center + w * (0.5 * obb.width())),
        ([1, 3, 7, 5], l, center + l * (0.5 * obb.length())),
    ];
    for (winding, normal, origin) in faces {
        let plane = Plane::create(origin, normal).or_internal("a unit normal")?;
        let face = topo
            .add_face(Surface::Plane(plane), shell)
            .or_internal("the shell exists")?;
        let loop_id = topo.add_loop(face).or_internal("the face exists")?;
        for i in 0..4 {
            let (edge, forward) = edge_at(winding[i], winding[(i + 1) % 4])?;
            topo.add_coedge(edge, loop_id, forward)
                .or_internal("the edge and loop exist")?;
        }
    }
    Ok(())
}

/// The zero-height box (§8 `createBox`): only the bottom face is built, on the plane
/// through the box centre, reversed so its normal is −height (the bottom face of the
/// solid faces down). The loop runs, in the box's own (length, width) frame,
/// (l/2, w/2) → (l/2, −w/2) → (−l/2, −w/2) → (−l/2, w/2) — counter-clockwise about the
/// face normal — and every co-edge follows its edge. Returns the face, which the caller
/// marks double-sided.
fn add_box_sheet(
    topo: &mut Topology,
    lump: LumpId,
    obb: &OrientedBoundingBox3,
) -> Result<FaceId, BRepError> {
    let corners = obb.corners();
    // Corner bits: 0 = +length, 1 = +width. The four corners of the loop.
    let winding = [3usize, 1, 0, 2];
    let verts: Vec<VertexId> = winding
        .iter()
        .map(|&i| topo.add_vertex(corners[i]))
        .collect();
    let mut edges: Vec<EdgeId> = Vec::with_capacity(4);
    for i in 0..4 {
        let a = winding[i];
        let b = winding[(i + 1) % 4];
        let curve = Curve3D::Line(Line3D::create_proper(corners[a], corners[b])?);
        edges.push(
            topo.add_edge(curve, verts[i], verts[(i + 1) % 4])
                .or_internal("vertices added")?,
        );
    }
    // A sheet is an open shell (§7.2: a sheet body has one lump with one open shell).
    let shell = topo
        .add_shell(lump, false)
        .or_internal("the lump was just added")?;
    let plane =
        Plane::create(obb.center_point(), -obb.height_direction()).or_internal("a unit normal")?;
    let face = topo
        .add_face(Surface::Plane(plane), shell)
        .or_internal("the shell exists")?;
    let loop_id = topo.add_loop(face).or_internal("the face exists")?;
    for edge in edges {
        topo.add_coedge(edge, loop_id, true)
            .or_internal("the edge and loop exist")?;
    }
    Ok(face)
}

/// The temporary solid sphere of §8 `createSphere`: one body, one lump, one closed
/// exterior shell, one face on the sphere surface and no loops at all — the recorded
/// sphere body "has no loop at index 0" (§16.1a).
///
/// The extent is the exact box of the sphere — centre ± radius on every axis. The
/// kernel's `getEntityBox` is exact (§8): the box comes from the surface, not from
/// vertices (a sphere body has none).
///
/// A face without loops is valid on a sphere (the whole closed surface), and the closed
/// shell of that one face makes the body a solid.
///
/// # Errors
/// Never in practice: the manager's entry conditions (a finite centre, a finite
/// strictly positive radius) make the surface creation total. The `Result` keeps the
/// kernel surface uniform.
pub fn build_sphere(center: Point3, radius: f64) -> Result<BRepBody, BRepError> {
    let sphere = Sphere::create(center, radius)?;
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).or_internal("the body was just added")?;
    let shell = topo
        .add_shell(lump, true)
        .or_internal("the lump was just added")?;
    topo.add_face(Surface::Sphere(sphere), shell)
        .or_internal("the shell exists")?;
    let half = Vector3::new(radius, radius, radius);
    let extent = BoundingBox3::new(center - half, center + half);
    Ok(BRepBody::from_topology(topo, extent))
}

/// The temporary solid torus of §8 `createTorus`: as the sphere, one closed exterior
/// shell and one face on the torus surface with no loops. The recorded spindle torus
/// (major 1, minor 2 around Z) succeeds (§16.1a), so no spindle rejection exists at
/// this layer.
///
/// The extent is the exact axis-aligned box of the torus: for the unit axis `a` and a
/// world axis `w`, the surface's support along `w` is `major·s + minor` with
/// `s = sqrt(1 − (w·a)²)` — the tube circle of radius `minor` swept around the path
/// circle of radius `major`. For the axis-aligned torus (axis Z) this is `major +
/// minor` in X and Y and `minor` in Z. As for the sphere, the loopless face is valid
/// and the body is a solid.
///
/// # Errors
/// The surface creation's own rejections: a non-finite centre (code 3) and radii that
/// are not finite and strictly positive (code 2). The axis is validated at the manager
/// (a validation failure for `axis`, §8) and is unit by the time it reaches here.
pub fn build_torus(
    center: Point3,
    axis: Vector3,
    major_radius: f64,
    minor_radius: f64,
) -> Result<BRepBody, BRepError> {
    // The manager rejected the zero-length and non-finite axes; the fallback keeps the
    // kernel total for any other caller.
    let axis = axis
        .try_normalized()
        .ok_or_else(|| BRepError::internal("invalid torus axis"))?;
    let torus = Torus::create(center, axis, major_radius, minor_radius)?;
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).or_internal("the body was just added")?;
    let shell = topo
        .add_shell(lump, true)
        .or_internal("the lump was just added")?;
    topo.add_face(Surface::Torus(torus), shell)
        .or_internal("the shell exists")?;
    // The support along each world axis: major * s + minor, with s the square root of
    // the squared components perpendicular to the unit axis (no cancellation).
    let (ax, ay, az) = (axis.x, axis.y, axis.z);
    let half = Vector3::new(
        major_radius * (ay * ay + az * az).sqrt() + minor_radius,
        major_radius * (ax * ax + az * az).sqrt() + minor_radius,
        major_radius * (ax * ax + ay * ay).sqrt() + minor_radius,
    );
    let extent = BoundingBox3::new(center - half, center + half);
    Ok(BRepBody::from_topology(topo, extent))
}

/// The temporary solid of §8 `createCylinderOrCone`: the solid between the two end
/// circles — a cylinder when the radii are equal, a cone (frustum) otherwise, and the
/// pointed cone when the second radius is 0 (recorded: `(1, 0)` at separation 3 gives a
/// pointed cone of volume π, §16.1a).
///
/// The recorded topology (§16.1a, unit cylinder 0→2Z): face order side, bottom, top;
/// the side face has two loops, each a single co-edge on one closed circle edge, and
/// the bottom/top planar disk faces share those circle edges. The exact face ids
/// (0, 3, 5) are the flat kernel numbering and are not reproducible with per-array
/// ids, as for `createBox`.
///
/// The pointed cone has two faces (side, base) and no top face. Its apex is a
/// degenerate edge at `point_two` with no curve, whose start and end are the one apex
/// vertex; the side face carries the base-circle loop first and then the apex loop with
/// that edge's single co-edge.
///
/// The extent is the exact axis-aligned box of the solid: at axis parameter `t` the
/// cross-section is a disk of radius `r1 + t·(r2 − r1)` perpendicular to the axis, so
/// the support along a world axis is linear in `t` and the box follows from its ends.
///
/// # Errors
/// The surface and curve factories' own rejections, propagated through
/// `From<GeomError>`. The manager's entry conditions (finite points at least the
/// kernel point tolerance apart, a first radius at least that tolerance and a
/// non-negative second radius) make the path total.
pub fn build_cylinder_or_cone(
    point_one: Point3,
    point_one_radius: f64,
    point_two: Point3,
    point_two_radius: f64,
) -> Result<BRepBody, BRepError> {
    let delta = point_two - point_one;
    let sep = delta.length();
    let axis = delta.normalized();
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).or_internal("the body was just added")?;
    // A solid: one lump with one closed exterior shell.
    let shell = topo
        .add_shell(lump, true)
        .or_internal("the lump was just added")?;

    // The outward normals of the two end disks.
    let normal_bottom = -axis;
    let normal_top = axis;

    // The vertices sit at the parameter-0 points of the end circles (the circle
    // reference direction of the normal, the rule in 5.7), so the closed edges'
    // curve-versus-vertex agreement holds.
    let v_bottom =
        topo.add_vertex(point_one + point_one_radius * circle_reference_direction(normal_bottom));
    let pointed = point_two_radius == 0.0;
    let v_top = if pointed {
        // The apex: one vertex, both ends of the pole edge.
        topo.add_vertex(point_two)
    } else {
        topo.add_vertex(point_two + point_two_radius * circle_reference_direction(normal_top))
    };

    // The end edges. The bottom circle is shared with the bottom disk face; the top
    // boundary is either the top circle (shared with the top disk) or the apex pole.
    let circle_bottom = Curve3D::Circle(Circle3D::create_proper(
        point_one,
        normal_bottom,
        point_one_radius,
    )?);
    let edge_bottom = topo
        .add_edge(circle_bottom, v_bottom, v_bottom)
        .or_internal("the vertex was just added")?;
    let edge_top = if pointed {
        // The apex: a degenerate edge, with no curve and the apex vertex at both
        // ends.
        topo.add_degenerate_edge(v_top)
            .or_internal("the vertex was just added")?
    } else {
        let circle_top = Curve3D::Circle(Circle3D::create_proper(
            point_two,
            normal_top,
            point_two_radius,
        )?);
        topo.add_edge(circle_top, v_top, v_top)
            .or_internal("the vertex was just added")?
    };

    // The side surface: a cylinder when the radii are equal, a cone otherwise. The
    // half-angle of the narrowing cone is negative (a negative half-angle narrows
    // along +axis); `atan` of the slope keeps it within (−π/2, 0).
    let side_surface = if point_one_radius == point_two_radius {
        Surface::Cylinder(Cylinder::create(point_one, axis, point_one_radius)?)
    } else {
        let half_angle = ((point_two_radius - point_one_radius) / sep).atan();
        Surface::Cone(Cone::create(point_one, axis, point_one_radius, half_angle)?)
    };

    // The faces in the recorded order: side, bottom, top.
    let side = topo
        .add_face(side_surface, shell)
        .or_internal("the shell exists")?;
    let side_bottom_loop = topo.add_loop(side).or_internal("the face exists")?;
    topo.add_coedge(edge_bottom, side_bottom_loop, false)
        .or_internal("the edge and loop exist")?;
    let side_top_loop = topo.add_loop(side).or_internal("the face exists")?;
    topo.add_coedge(edge_top, side_top_loop, false)
        .or_internal("the edge and loop exist")?;

    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(point_one, normal_bottom)?),
            shell,
        )
        .or_internal("the shell exists")?;
    let bottom_loop = topo.add_loop(bottom).or_internal("the face exists")?;
    // The cap co-edge follows the circle (the side runs it opposed): two faces of a
    // closed shell cross an edge in opposite directions.
    topo.add_coedge(edge_bottom, bottom_loop, true)
        .or_internal("the edge and loop exist")?;
    if !pointed {
        let top = topo
            .add_face(Surface::Plane(Plane::create(point_two, normal_top)?), shell)
            .or_internal("the shell exists")?;
        let top_loop = topo.add_loop(top).or_internal("the face exists")?;
        topo.add_coedge(edge_top, top_loop, true)
            .or_internal("the edge and loop exist")?;
    }

    // The exact extent: the support along each world axis is linear in the axis
    // parameter (the disk radius varies linearly), so the box takes its corners from
    // the two ends. `s` is the per-axis projection factor of the unit axis.
    let (ax, ay, az) = (axis.x, axis.y, axis.z);
    let (sx, sy, sz) = (
        (1.0 - ax * ax).max(0.0).sqrt(),
        (1.0 - ay * ay).max(0.0).sqrt(),
        (1.0 - az * az).max(0.0).sqrt(),
    );
    let dr = point_two_radius - point_one_radius;
    let max = Point3::new(
        point_one.x + point_one_radius * sx + (delta.x + dr * sx).max(0.0),
        point_one.y + point_one_radius * sy + (delta.y + dr * sy).max(0.0),
        point_one.z + point_one_radius * sz + (delta.z + dr * sz).max(0.0),
    );
    let min = Point3::new(
        point_one.x - point_one_radius * sx + (delta.x - dr * sx).min(0.0),
        point_one.y - point_one_radius * sy + (delta.y - dr * sy).min(0.0),
        point_one.z - point_one_radius * sz + (delta.z - dr * sz).min(0.0),
    );
    let extent = BoundingBox3::new(min, max);
    Ok(BRepBody::from_topology(topo, extent))
}

/// The temporary solid of §8 `createEllipticalCylinderOrCone`: the elliptical solid
/// between the two end ellipses.
///
/// The frame: z is the unit axis from `point_one` to `point_two`; x is
/// `major_axis_direction` with its axis component removed, normalised — a tilted
/// direction is projected, never rejected; y = z × x. The first major radius lies along
/// x and the first minor radius along y. At `point_two` the x radius is
/// `major_radius_two` and the y radius keeps the first end's ratio,
/// `minor · major_radius_two / major_radius_one` (the recorded rule). A minor radius
/// larger than the major is accepted: the larger radius then lies along y, and the end
/// curves and the side surface take y as their major axis.
///
/// A second major radius of 0 builds the pointed elliptical cone with the topology of
/// the pointed circular cone (side and base faces, a degenerate apex edge at
/// `point_two`). Otherwise the topology mirrors the circular primitive: side, bottom,
/// top, with the closed elliptical end edges shared between the side and the disks.
///
/// The extent is the exact box of the solid: the frustum is the convex hull of its two
/// homothetic parallel end ellipses (or base ellipse and apex), so the support along
/// each world axis is the larger of the two end supports, `w·c + sqrt(a²(w·M)² +
/// b²(w·Y)²)` for the unit major axis `M` and the in-plane perpendicular `Y`.
///
/// # Errors
/// An internal error (code 2) when the points are closer than the kernel point
/// tolerance, a first radius is below it, the second major radius is below its
/// negative, or nothing of `major_axis_direction` is left after the projection (a zero
/// direction or one along the axis). A second major radius between the negative
/// tolerance and zero is taken by its magnitude.
pub fn build_elliptical_cylinder_or_cone(
    point_one: Point3,
    major_radius_one: f64,
    minor_radius_one: f64,
    point_two: Point3,
    major_radius_two: f64,
    major_axis_direction: Vector3,
) -> Result<BRepBody, BRepError> {
    let delta = point_two - point_one;
    let sep = delta.length();
    if sep.is_nan() || sep < KERNEL_POINT_TOL {
        return Err(BRepError::internal("the two end points coincide"));
    }
    if major_radius_one.is_nan()
        || major_radius_one < KERNEL_POINT_TOL
        || minor_radius_one.is_nan()
        || minor_radius_one < KERNEL_POINT_TOL
    {
        return Err(BRepError::internal("the first end radii must be positive"));
    }
    if !major_radius_two.is_finite() || major_radius_two < -KERNEL_POINT_TOL {
        return Err(BRepError::internal("the second end radius is negative"));
    }
    let major_radius_two = major_radius_two.abs();
    let axis = delta / sep;
    let projected = major_axis_direction - axis * major_axis_direction.dot(axis);
    if projected.length().is_nan() || projected.length() < KERNEL_POINT_TOL {
        return Err(BRepError::internal(
            "the major axis direction has no component across the axis",
        ));
    }
    let x_dir = projected.normalized();
    let y_dir = axis.cross(x_dir).normalized();
    // The radii along x and y at each end; the larger one is the ellipse's major radius.
    let scale = major_radius_two / major_radius_one;
    let (a1, b1) = (major_radius_one, minor_radius_one);
    let (a2, b2) = (major_radius_two, minor_radius_one * scale);
    let (major_dir, big1, small1, big2, small2) = if a1 >= b1 {
        (x_dir, a1, b1, a2, b2)
    } else {
        (y_dir, b1, a1, b2, a2)
    };
    let pointed = major_radius_two == 0.0;

    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).or_internal("the body was just added")?;
    // A solid: one lump with one closed exterior shell.
    let shell = topo
        .add_shell(lump, true)
        .or_internal("the lump was just added")?;

    // The outward normals of the two end disks.
    let normal_bottom = -axis;
    let normal_top = axis;

    // The end curves: full ellipses, each a closed edge with the parameter-0 point
    // (on the major axis) as its single vertex; the apex for the pointed case.
    let ellipse_bottom =
        Ellipse3D::create_proper(point_one, normal_bottom, major_dir, big1, small1)?;
    let v_bottom = topo.add_vertex(point_one + big1 * ellipse_bottom.major_axis());
    let edge_bottom = topo
        .add_edge(Curve3D::Ellipse(ellipse_bottom), v_bottom, v_bottom)
        .or_internal("the vertex was just added")?;
    let edge_top = if pointed {
        // The apex: a degenerate edge, with no curve and the apex vertex at both
        // ends.
        let apex = topo.add_vertex(point_two);
        topo.add_degenerate_edge(apex)
            .or_internal("the vertex was just added")?
    } else {
        let ellipse_top = Ellipse3D::create_proper(point_two, normal_top, major_dir, big2, small2)?;
        let v_top = topo.add_vertex(point_two + big2 * ellipse_top.major_axis());
        topo.add_edge(Curve3D::Ellipse(ellipse_top), v_top, v_top)
            .or_internal("the vertex was just added")?
    };

    // The side surface: an elliptical cylinder when the end sizes are equal, an
    // elliptical cone otherwise. The half-angle is atan of the major-radius slope; the
    // proportional minor slope follows, so the surface passes through both ends.
    let side_surface = if big1 == big2 {
        Surface::EllipticalCylinder(EllipticalCylinder::create(
            point_one, axis, major_dir, big1, small1,
        )?)
    } else {
        let half_angle = ((big2 - big1) / sep).atan();
        Surface::EllipticalCone(EllipticalCone::create(
            point_one, axis, major_dir, big1, small1, half_angle,
        )?)
    };

    // The faces in the circular primitive's recorded order: side, bottom, top. The
    // side loops run each end edge opposed and the disk loops run it forward, so every
    // face has its material on the left and the two faces cross a shared edge in turn.
    let side = topo
        .add_face(side_surface, shell)
        .or_internal("the shell exists")?;
    let side_bottom_loop = topo.add_loop(side).or_internal("the face exists")?;
    topo.add_coedge(edge_bottom, side_bottom_loop, false)
        .or_internal("the edge and loop exist")?;
    let side_top_loop = topo.add_loop(side).or_internal("the face exists")?;
    topo.add_coedge(edge_top, side_top_loop, false)
        .or_internal("the edge and loop exist")?;

    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(point_one, normal_bottom)?),
            shell,
        )
        .or_internal("the shell exists")?;
    let bottom_loop = topo.add_loop(bottom).or_internal("the face exists")?;
    topo.add_coedge(edge_bottom, bottom_loop, true)
        .or_internal("the edge and loop exist")?;
    if !pointed {
        let top = topo
            .add_face(Surface::Plane(Plane::create(point_two, normal_top)?), shell)
            .or_internal("the shell exists")?;
        let top_loop = topo.add_loop(top).or_internal("the face exists")?;
        topo.add_coedge(edge_top, top_loop, true)
            .or_internal("the edge and loop exist")?;
    }

    // The exact extent: per world axis, the larger of the two end supports. The
    // support of an end ellipse (centre c, radius a along `m`, b along `y`) along a
    // direction w is w·c + sqrt(a²(w·m)² + b²(w·y)²); the apex is an ellipse of
    // radii zero.
    let m = major_dir;
    let y = axis.cross(m).normalized();
    let reach = |a: f64, b: f64, w: Vector3| -> f64 {
        let cm = w.dot(m);
        let cy = w.dot(y);
        (a * a * cm * cm + b * b * cy * cy).sqrt()
    };
    let mut min = [0.0f64; 3];
    let mut max = [0.0f64; 3];
    for (k, w) in [Vector3::X, Vector3::Y, Vector3::Z].into_iter().enumerate() {
        let c1 = Vector3::new(point_one.x, point_one.y, point_one.z).dot(w);
        let c2 = Vector3::new(point_two.x, point_two.y, point_two.z).dot(w);
        let r1 = reach(big1, small1, w);
        let r2 = reach(big2, small2, w);
        max[k] = (c1 + r1).max(c2 + r2);
        min[k] = (c1 - r1).min(c2 - r2);
    }
    let extent = BoundingBox3::new(
        Point3::new(min[0], min[1], min[2]),
        Point3::new(max[0], max[1], max[2]),
    );
    Ok(BRepBody::from_topology(topo, extent))
}

// ---------------------------------------------------------------------------
// wires (§8 `createWireFromCurves`)

/// The wire body of §8 `createWireFromCurves`: one free edge per curve — a body
/// whose edges are free entities, with no faces, loops or lumps. The body's edges
/// keep the curve order, so `edgeMap[i]` is the edge built from `curves[i]`. The
/// valid curve types are the bounded edge geometry: arc, circle, ellipse,
/// elliptical arc, line and NURBS (the record names the quadratic NURBS case); an
/// infinite line or a polyline fails validation, as does an empty list.
///
/// Edges join where their ends coincide within the kernel point tolerance: such
/// ends share one vertex, and three or more edges meeting at one point is a legal
/// branch. A closed curve carries the same vertex at both ends.
///
/// A curve no longer than the global point tolerance is degenerate and makes no
/// edge: when every curve is degenerate the kernel finds no geometry (code 3);
/// when only some are, the edge map cannot be completed (code 2).
///
/// With `allow_self_intersections` false the wire must not cross or touch itself.
/// A single line, arc, circle or ellipse is simple and is not checked; a single
/// NURBS curve is checked against itself; every pair of curves is intersected to
/// the kernel point tolerance (lines exactly, curved pairs by refining the closest
/// approaches of the two curves). A contact counts unless it lies within the
/// tolerance of an end of both curves, and a collinear overlap of positive length
/// always counts — so end-to-end chains and branches pass, while T-junctions,
/// overlaps, tangencies and crossings fail. The failure is the kernel's: code 3,
/// naming no parameter.
///
/// The extent is the exact extent of the edge curves.
///
/// # Errors
/// A validation failure for `curves` (code 3) for an empty list or an infinite
/// line or polyline entry; a code-3 kernel failure for self-intersecting input
/// (flag false) or all-degenerate input; an internal error (code 2) when some but
/// not all curves are degenerate or a curve cannot be evaluated at its ends.
pub fn build_wire_from_curves(
    curves: &[Curve3D],
    allow_self_intersections: bool,
) -> Result<BRepBody, BRepError> {
    use cw_math::eval::CurveEvaluator;
    if curves.is_empty() {
        return Err(BRepError::validation("curves"));
    }
    for curve in curves {
        if !matches!(
            curve,
            Curve3D::Arc(_)
                | Curve3D::Circle(_)
                | Curve3D::Ellipse(_)
                | Curve3D::EllipticalArc(_)
                | Curve3D::Line(_)
                | Curve3D::Nurbs(_)
        ) {
            return Err(BRepError::validation("curves"));
        }
    }
    let endpoints: Vec<(Point3, Point3)> = curves
        .iter()
        .map(curve_endpoints)
        .collect::<Result<Vec<_>, _>>()?;
    // Degenerate curves make no edge.
    let degenerate: Vec<bool> = curves
        .iter()
        .map(|c| {
            let range = c.parameter_range();
            c.length_between(range.start, range.end)
                .map_or(true, |len| len.is_nan() || len <= POINT_EQUALITY_TOL)
        })
        .collect();
    if degenerate.iter().all(|d| *d) {
        return Err(BRepError::validation_message(
            "the curves carry no valid geometry",
        ));
    }
    if degenerate.iter().any(|d| *d) {
        return Err(BRepError::internal(
            "a degenerate curve leaves the edge map incomplete",
        ));
    }
    if !allow_self_intersections && curves_self_intersect(curves, &endpoints) {
        return Err(BRepError::validation_message("the wire intersects itself"));
    }

    let mut topo = Topology::new();
    // The wire body owns the free edges; it has no lumps, but the body must
    // exist (the topology's first body is the one a `BRepBody` refers to).
    topo.add_body();
    let mut joints: Vec<(Point3, VertexId)> = Vec::new();
    let mut vertex_at = |topo: &mut Topology, p: Point3| -> VertexId {
        if let Some(&(_, v)) = joints
            .iter()
            .find(|(q, _)| q.distance_to(p) <= KERNEL_POINT_TOL)
        {
            return v;
        }
        let v = topo.add_vertex(p);
        joints.push((p, v));
        v
    };
    let mut extent = BoundingBox3::EMPTY;
    for (curve, &(start, end)) in curves.iter().zip(&endpoints) {
        let closed = start.distance_to(end) <= KERNEL_POINT_TOL;
        let v_start = vertex_at(&mut topo, start);
        let v_end = if closed {
            v_start
        } else {
            vertex_at(&mut topo, end)
        };
        topo.add_edge(curve.clone(), v_start, v_end)
            .or_internal("the vertices were just added")?;
        extent.combine(&curve_extent(curve));
    }
    Ok(BRepBody::from_topology(topo, extent))
}

/// The curve's two end points: the parameter-range ends of the evaluator.
fn curve_endpoints(curve: &Curve3D) -> Result<(Point3, Point3), BRepError> {
    use cw_math::eval::CurveEvaluator;
    let range = curve.parameter_range();
    let start = curve
        .evaluate(range.start, 0)
        .map(|d| d.point)
        .map_err(|_| BRepError::internal("curve evaluation failed"))?;
    let end = curve
        .evaluate(range.end, 0)
        .map(|d| d.point)
        .map_err(|_| BRepError::internal("curve evaluation failed"))?;
    Ok((start, end))
}

/// One contact between two curves: an isolated point, or a collinear overlap
/// interval (the two ends; equal ends is a single-point touch).
enum Contact {
    Point(Point3),
    Overlap(Point3, Point3),
}

/// Whether the input curves cross or touch each other, or one crosses itself (see
/// [`build_wire_from_curves`]): any contact that is not within the kernel point
/// tolerance of an end of both curves, and any collinear overlap of positive
/// length.
fn curves_self_intersect(curves: &[Curve3D], endpoints: &[(Point3, Point3)]) -> bool {
    let near_end = |p: Point3, i: usize| {
        let (s, e) = endpoints[i];
        p.distance_to(s) <= KERNEL_POINT_TOL || p.distance_to(e) <= KERNEL_POINT_TOL
    };
    for i in 0..curves.len() {
        for j in i + 1..curves.len() {
            for contact in pair_contacts(&curves[i], &curves[j]) {
                match contact {
                    Contact::Point(p) => {
                        if !(near_end(p, i) && near_end(p, j)) {
                            return true;
                        }
                    }
                    Contact::Overlap(u, v) => {
                        if u.distance_to(v) > KERNEL_POINT_TOL
                            || !(near_end(u, i) && near_end(u, j))
                        {
                            return true;
                        }
                    }
                }
            }
        }
    }
    // A single NURBS curve can cross itself; the analytic curve types are simple
    // by construction.
    curves
        .iter()
        .any(|c| matches!(c, Curve3D::Nurbs(_)) && nurbs_self_contacts(c))
}

/// The sample count of the polylines that seed the closest-approach search (per
/// curve, and per knot span for NURBS).
const CONTACT_SEED_SAMPLES: usize = 64;

/// The contacts of two curves to the kernel point tolerance. Line pairs are exact
/// (with the collinear overlap interval); every other pair is searched by
/// refining the closest approaches of the two curves.
fn pair_contacts(a: &Curve3D, b: &Curve3D) -> Vec<Contact> {
    if let (Curve3D::Line(la), Curve3D::Line(lb)) = (a, b) {
        return segment_contacts_3d(
            la.start_point(),
            la.end_point(),
            lb.start_point(),
            lb.end_point(),
            KERNEL_POINT_TOL,
        );
    }
    curve_contacts(a, b, false)
        .into_iter()
        .map(Contact::Point)
        .collect()
}

/// The seed parameters of a curve: evenly spaced over its range, refined per knot
/// span for a NURBS curve.
fn seed_parameters(curve: &Curve3D) -> Vec<f64> {
    use cw_math::eval::CurveEvaluator;
    let range = curve.parameter_range();
    let n = match curve {
        Curve3D::Nurbs(n) => n.knots().len().max(2) * 8,
        _ => CONTACT_SEED_SAMPLES,
    }
    .max(CONTACT_SEED_SAMPLES);
    (0..=n)
        .map(|k| range.start + (range.end - range.start) * k as f64 / n as f64)
        .collect()
}

/// The largest distance between a curve and its seed polyline, estimated at the
/// span midpoints (plus a margin): the closest-approach candidates are segment
/// pairs closer than the two sags plus the tolerance.
fn polyline_sag(curve: &Curve3D, params: &[f64], points: &[Point3]) -> f64 {
    use cw_math::eval::CurveEvaluator;
    let mut sag: f64 = 0.0;
    for k in 0..params.len().saturating_sub(1) {
        let mid = 0.5 * (params[k] + params[k + 1]);
        if let Ok(d) = curve.evaluate(mid, 0) {
            let chord_mid = points[k] + (points[k + 1] - points[k]) * 0.5;
            sag = sag.max(d.point.distance_to(chord_mid));
        }
    }
    2.0 * sag
}

/// The closest points of segments ab and cd, as segment parameters in [0, 1].
fn segment_closest_params(a: Point3, b: Point3, c: Point3, d: Point3) -> (f64, f64) {
    let d1 = b - a;
    let d2 = d - c;
    let r = a - c;
    let aa = d1.dot(d1);
    let ee = d2.dot(d2);
    let f = d2.dot(r);
    if aa <= f64::MIN_POSITIVE && ee <= f64::MIN_POSITIVE {
        return (0.0, 0.0);
    }
    if aa <= f64::MIN_POSITIVE {
        return (0.0, (f / ee).clamp(0.0, 1.0));
    }
    let cc = d1.dot(r);
    if ee <= f64::MIN_POSITIVE {
        return ((-cc / aa).clamp(0.0, 1.0), 0.0);
    }
    let bb = d1.dot(d2);
    let denom = aa * ee - bb * bb;
    let mut s = if denom > 0.0 {
        ((bb * f - cc * ee) / denom).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let mut t = (bb * s + f) / ee;
    if t < 0.0 {
        t = 0.0;
        s = (-cc / aa).clamp(0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = ((bb - cc) / aa).clamp(0.0, 1.0);
    }
    (s, t)
}

/// Refines a closest approach of curves `a` and `b` from the seed parameters by
/// Gauss–Newton on the distance, clamped to the ranges. Returns the two parameters
/// and the distance.
fn refine_contact(a: &Curve3D, b: &Curve3D, mut s: f64, mut t: f64) -> Option<(f64, f64, f64)> {
    use cw_math::eval::CurveEvaluator;
    let ra = a.parameter_range();
    let rb = b.parameter_range();
    for _ in 0..60 {
        let da = a.evaluate(s, 1).ok()?;
        let db = b.evaluate(t, 1).ok()?;
        let f = da.point - db.point;
        // J = [A'(s), −B'(t)]; solve (JᵀJ) δ = −Jᵀ f.
        let (ja, jb) = (da.d1, -db.d1);
        let (m11, m12, m22) = (ja.dot(ja), ja.dot(jb), jb.dot(jb));
        let (g1, g2) = (ja.dot(f), jb.dot(f));
        let det = m11 * m22 - m12 * m12;
        let (ds, dt) = if det.abs() > 1e-300 {
            ((-g1 * m22 + g2 * m12) / det, (g1 * m12 - g2 * m11) / det)
        } else if m11 > 0.0 {
            (-g1 / m11, 0.0)
        } else if m22 > 0.0 {
            (0.0, -g2 / m22)
        } else {
            (0.0, 0.0)
        };
        let ns = (s + ds).clamp(ra.start, ra.end);
        let nt = (t + dt).clamp(rb.start, rb.end);
        let moved = (ns - s).abs() + (nt - t).abs();
        s = ns;
        t = nt;
        if moved <= 1e-15 * (1.0 + s.abs() + t.abs()) {
            break;
        }
    }
    let pa = a.evaluate(s, 0).ok()?.point;
    let pb = b.evaluate(t, 0).ok()?.point;
    Some((s, t, pa.distance_to(pb)))
}

/// The points where curves `a` and `b` come within the kernel point tolerance of
/// each other. With `same` the two are one curve and only approaches between
/// parameter-separated pieces count (the seed segments must not be adjacent, and
/// the refined parameters must stay apart).
fn curve_contacts(a: &Curve3D, b: &Curve3D, same: bool) -> Vec<Point3> {
    use cw_math::eval::CurveEvaluator;
    let pa_params = seed_parameters(a);
    let pb_params = seed_parameters(b);
    let eval_all = |c: &Curve3D, ps: &[f64]| -> Option<Vec<Point3>> {
        ps.iter()
            .map(|&t| c.evaluate(t, 0).ok().map(|d| d.point))
            .collect()
    };
    let (Some(pa), Some(pb)) = (eval_all(a, &pa_params), eval_all(b, &pb_params)) else {
        return Vec::new();
    };
    let reach =
        polyline_sag(a, &pa_params, &pa) + polyline_sag(b, &pb_params, &pb) + KERNEL_POINT_TOL;
    let seam = same && pa[0].distance_to(pa[pa.len() - 1]) <= KERNEL_POINT_TOL;
    let mut contacts: Vec<Point3> = Vec::new();
    for i in 0..pa.len() - 1 {
        for j in 0..pb.len() - 1 {
            if same {
                if j <= i + 1 {
                    continue;
                }
                if seam && i == 0 && j == pb.len() - 2 {
                    continue;
                }
            }
            let (u, v) = segment_closest_params(pa[i], pa[i + 1], pb[j], pb[j + 1]);
            let qa = pa[i] + (pa[i + 1] - pa[i]) * u;
            let qb = pb[j] + (pb[j + 1] - pb[j]) * v;
            if qa.distance_to(qb) > reach {
                continue;
            }
            let s0 = pa_params[i] + (pa_params[i + 1] - pa_params[i]) * u;
            let t0 = pb_params[j] + (pb_params[j + 1] - pb_params[j]) * v;
            let Some((s, t, dist)) = refine_contact(a, b, s0, t0) else {
                continue;
            };
            if dist > KERNEL_POINT_TOL {
                continue;
            }
            if same {
                // The two parameters must name different pieces of the curve: the
                // stretch of curve between them must be longer than the tolerance.
                let (lo, hi) = (s.min(t), s.max(t));
                let between = a.length_between(lo, hi).unwrap_or(0.0);
                let range = a.parameter_range();
                let around = if seam {
                    a.length_between(range.start, lo).unwrap_or(0.0)
                        + a.length_between(hi, range.end).unwrap_or(0.0)
                } else {
                    f64::INFINITY
                };
                if between.min(around) <= 10.0 * KERNEL_POINT_TOL {
                    continue;
                }
            }
            let p = a.evaluate(s, 0).map(|d| d.point).unwrap_or(qa);
            if !contacts
                .iter()
                .any(|q| q.distance_to(p) <= KERNEL_POINT_TOL)
            {
                contacts.push(p);
            }
        }
    }
    contacts
}

/// Whether one NURBS curve comes within the kernel point tolerance of itself
/// between two separate pieces.
fn nurbs_self_contacts(curve: &Curve3D) -> bool {
    !curve_contacts(curve, curve, true).is_empty()
}

/// The polyline approximation of a curve: `samples` points at evenly spaced
/// parameters of its natural range (the range ends included). Sampling stops at
/// the first parameter the curve refuses to evaluate.
fn curve_polyline(curve: &Curve3D, samples: usize) -> Vec<Point3> {
    use cw_math::eval::CurveEvaluator;
    let range = curve.parameter_range();
    let mut points = Vec::with_capacity(samples);
    for k in 0..samples {
        let t = range.start + (range.end - range.start) * (k as f64) / (samples - 1) as f64;
        match curve.evaluate(t, 0) {
            Ok(d) => points.push(d.point),
            Err(_) => break,
        }
    }
    points
}

/// The contacts of two 3D segments under the distance tolerance `tol`. Segments
/// that run along one line (each end of one within `tol` of the other's line) give
/// their shared interval — an overlap when it is longer than `tol`, a single point
/// otherwise; any other pair gives its closest point when the two come within
/// `tol`. Degenerate (zero-length) segments are points.
fn segment_contacts_3d(a: Point3, b: Point3, c: Point3, d: Point3, tol: f64) -> Vec<Contact> {
    let da = b - a;
    let la = da.length();
    let line_distance = |p: Point3| -> f64 {
        if la == 0.0 {
            p.distance_to(a)
        } else {
            (p - a).cross(da).length() / la
        }
    };
    if la > tol && (d - c).length() > tol && line_distance(c) <= tol && line_distance(d) <= tol {
        // Collinear: project cd onto ab's axis and intersect the intervals.
        let u_c = (c - a).dot(da) / la;
        let u_d = (d - a).dot(da) / la;
        let lo = 0.0f64.max(u_c.min(u_d));
        let hi = la.min(u_c.max(u_d));
        if hi < lo - tol {
            return Vec::new();
        }
        let dir = da / la;
        let lo_p = a + dir * lo.clamp(0.0, la);
        let hi_p = a + dir * hi.clamp(0.0, la);
        if hi - lo > tol {
            return vec![Contact::Overlap(lo_p, hi_p)];
        }
        return vec![Contact::Point(lo_p)];
    }
    let (u, v) = segment_closest_params(a, b, c, d);
    let p = a + da * u;
    let q = c + (d - c) * v;
    if p.distance_to(q) <= tol {
        vec![Contact::Point(p)]
    } else {
        Vec::new()
    }
}

// ---------------------------------------------------------------------------
// booleans (§8 `booleanOperation`): the planar engine (polyhedral operands; the prism
// engine in `prism.rs` takes prismatic operands with cylinder faces, the solid engine in
// `solid/` every other pair)
// ---------------------------------------------------------------------------

/// The three boolean operations (§8 `booleanOperation`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum BooleanOp {
    /// `Difference`: target pieces outside the tool are kept; kept tool pieces
    /// get flipped normals (the material outside the tool is the result).
    Subtract,
    /// `Intersection`: only pieces inside both operands are kept.
    Intersect,
    /// `Union`: pieces outside the other operand are kept.
    Union,
}

// The engine's 2D arithmetic works in the face plane's (U, V) frame, in
// centimetres like every other coordinate; the point tolerance is the crate's
// global point tolerance (`POINT_EQUALITY_TOL`).

/// A cell or loop below this area is a sliver and is dropped.
const ENGINE_AREA_TOL: f64 = 1e-12;

/// The ray directions the classification parity casts use, in order: axis
/// directions first, then diagonals, so a degenerate direction (a hit landing
/// on an edge or vertex) is retried against a generic one.
const RAY_DIRECTIONS: [Vector3; 6] = [
    Vector3::new(1.0, 0.0, 0.0),
    Vector3::new(0.0, 1.0, 0.0),
    Vector3::new(0.0, 0.0, 1.0),
    Vector3::new(
        0.577_350_269_189_625_8,
        0.577_350_269_189_625_8,
        0.577_350_269_189_625_8,
    ),
    Vector3::new(
        0.577_350_269_189_625_8,
        -0.577_350_269_189_625_8,
        0.577_350_269_189_625_8,
    ),
    Vector3::new(
        0.577_350_269_189_625_8,
        0.577_350_269_189_625_8,
        -0.577_350_269_189_625_8,
    ),
];

/// One boundary loop of an [`OperandFace`]: the 3D points in loop order and
/// their (U, V) projections in the face's frame.
struct FaceLoop {
    poly: Vec<Point3>,
    pts: Vec<(f64, f64)>,
}

/// One operand face of the engine: its plane frame, outward normal and its
/// loops (the first is the outer boundary, the rest are holes).
struct OperandFace {
    plane: Plane,
    normal: Vector3,
    origin: Point3,
    u: Vector3,
    v: Vector3,
    loops: Vec<FaceLoop>,
}

/// One operand: the faces extracted from it, and whether it bounds a volume
/// (every shell closed).
struct Operand {
    faces: Vec<OperandFace>,
    closed: bool,
}

impl OperandFace {
    /// The (U, V) coordinates of `p` in this face's frame.
    fn to2d(&self, p: Point3) -> (f64, f64) {
        let w = p - self.origin;
        (w.dot(self.u), w.dot(self.v))
    }

    /// Lifts a (U, V) point back to 3D in this face's frame.
    fn to3d(&self, q: (f64, f64)) -> Point3 {
        self.origin + self.u * q.0 + self.v * q.1
    }

    /// True when `q` (a (U, V) point) is inside the face: strictly inside the
    /// outer loop and outside every hole.
    fn contains2d(&self, q: (f64, f64)) -> bool {
        point_in_polygon_2d(q, &self.loops[0].pts)
            && !self
                .loops
                .iter()
                .skip(1)
                .any(|h| point_in_polygon_2d(q, &h.pts))
    }

    /// True when `q` lies within the point tolerance of one of the face's
    /// loop edges — a ray-cast hit here is degenerate (on the boundary).
    fn near_boundary2d(&self, q: (f64, f64)) -> bool {
        self.loops.iter().any(|loop_| {
            loop_
                .pts
                .iter()
                .enumerate()
                .any(|(i, &a)| segment_near(q, a, loop_.pts[(i + 1) % loop_.pts.len()]))
        })
    }
}

/// True when `p` lies within the point tolerance of the segment `ab`.
fn segment_near(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> bool {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    if len2 <= f64::EPSILON {
        return points_equal_2d(p, a);
    }
    let t = ((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2;
    let t = t.clamp(0.0, 1.0);
    let (cx, cy) = (a.0 + t * dx - p.0, a.1 + t * dy - p.1);
    cx * cx + cy * cy <= POINT_EQUALITY_TOL_SQ
}

/// True when two 2D points are equal under the point tolerance.
fn points_equal_2d(p: (f64, f64), q: (f64, f64)) -> bool {
    (p.0 - q.0).powi(2) + (p.1 - q.1).powi(2) <= POINT_EQUALITY_TOL_SQ
}

/// True when `p` lies strictly inside the closed polygon (ray casting; a point
/// on an edge or at a vertex is outside). A local copy of the loop-check
/// geometry (`cw-topology`'s `planar::point_in_polygon`), kept here because the
/// engine runs before that module is exposed.
fn point_in_polygon_2d(p: (f64, f64), polygon: &[(f64, f64)]) -> bool {
    if polygon.len() < 3 {
        return false;
    }
    let eps = 1e-12;
    for i in 0..polygon.len() {
        let a = polygon[i];
        let b = polygon[(i + 1) % polygon.len()];
        let cross = (b.0 - a.0) * (p.1 - a.1) - (b.1 - a.1) * (p.0 - a.0);
        if cross.abs() <= eps {
            let dot = (p.0 - a.0) * (b.0 - a.0) + (p.1 - a.1) * (b.1 - a.1);
            let len2 = (b.0 - a.0).powi(2) + (b.1 - a.1).powi(2);
            if dot >= -eps && dot <= len2 + eps {
                return false;
            }
        }
    }
    let mut inside = false;
    let mut j = polygon.len() - 1;
    for i in 0..polygon.len() {
        let (xi, yi) = polygon[i];
        let (xj, yj) = polygon[j];
        if (yi > p.1) != (yj > p.1) {
            let x_cross = (xj - xi) * (p.1 - yi) / (yj - yi) + xi;
            if p.0 < x_cross {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Extracts the operand faces of a topology (§8 preamble: planar faces with
/// `Line3D` boundary edges, any number of loops). The outer loop of each face
/// (the one of largest area) is put first. A non-planar face, a non-line
/// boundary edge or a degenerate loop is outside the planar engine's class
/// and fails as an engine error. The operand is closed when it has faces and
/// every shell is closed: only a closed operand has an inside.
fn extract_operand(body: &BRepBody) -> Result<Operand, BRepError> {
    let topo = body.topology();
    let mut faces = Vec::new();
    for (fi, face) in topo.parts().faces.iter().enumerate() {
        let plane = match face.surface {
            // A reversed face bounds the material on the other side of its plane.
            Surface::Plane(plane) if body.slot_is_param_reversed(FaceId::new(fi as u32)) => {
                // The geometry factory accepts non-finite input; the flipped plane must not
                // carry it.
                if !finite_point(plane.origin()) {
                    return Err(GeomError::InvalidArgument("argument origin is invalid").into());
                }
                if !finite_vector(plane.unit_normal()) {
                    return Err(GeomError::InvalidArgument("argument normal is invalid").into());
                }
                Plane::create(plane.origin(), -plane.unit_normal())?
            }
            Surface::Plane(plane) => plane,
            _ => {
                return Err(BRepError::internal(format!(
                    "boolean engine: face {fi} is not planar"
                )));
            }
        };
        let frame = OperandFace {
            plane,
            normal: plane.unit_normal(),
            origin: plane.origin(),
            u: plane.u_direction(),
            v: plane.v_direction(),
            loops: Vec::new(),
        };
        let mut loops: Vec<FaceLoop> = Vec::new();
        for &loop_id in topo.face_loops(FaceId::new(fi as u32)) {
            let mut poly: Vec<Point3> = Vec::new();
            for &coedge_id in topo.loop_coedges(loop_id) {
                let coedge = topo.coedge(coedge_id).or_internal("the co-edge exists")?;
                let edge = topo.edge(coedge.edge).or_internal("the edge exists")?;
                if !matches!(edge.curve, Some(Curve3D::Line(_))) {
                    return Err(BRepError::internal(format!(
                        "boolean engine: face {fi} has a non-line boundary edge"
                    )));
                }
                let start = topo
                    .vertex(edge.start)
                    .or_internal("the vertex exists")?
                    .point;
                let end = topo
                    .vertex(edge.end)
                    .or_internal("the vertex exists")?
                    .point;
                let (a, b) = if coedge.forward {
                    (start, end)
                } else {
                    (end, start)
                };
                // A repeated point (the loop seam or a degenerate step) is
                // skipped; the polygon stores each vertex once.
                if poly.last().is_none_or(|last| !points_equal(*last, a)) {
                    poly.push(a);
                }
                poly.push(b);
            }
            if poly.len() >= 2
                && points_equal(
                    *poly.first().or_internal("non-empty")?,
                    *poly.last().or_internal("non-empty")?,
                )
            {
                poly.pop();
            }
            if poly.len() < 3 {
                return Err(BRepError::internal(format!(
                    "boolean engine: face {fi} has a degenerate loop"
                )));
            }
            let pts: Vec<(f64, f64)> = poly.iter().map(|&p| frame.to2d(p)).collect();
            loops.push(FaceLoop { poly, pts });
        }
        if loops.is_empty() {
            return Err(BRepError::internal(format!(
                "boolean engine: face {fi} has no loops"
            )));
        }
        // The outer boundary is the loop enclosing the largest area.
        let outer = (0..loops.len())
            .max_by(|&a, &b| {
                let aa = cw_topology::planar::signed_area(&loops[a].pts).abs();
                let ab = cw_topology::planar::signed_area(&loops[b].pts).abs();
                aa.partial_cmp(&ab).unwrap_or(std::cmp::Ordering::Equal)
            })
            .or_internal("at least one loop")?;
        loops.swap(0, outer);
        faces.push(OperandFace { loops, ..frame });
    }
    let closed = !faces.is_empty() && topo.parts().shells.iter().all(|shell| shell.closed);
    Ok(Operand { faces, closed })
}
/// The pairwise intersection lines of `planes` that lie in `plane`, as
/// (origin, unit direction) pairs, deduplicated. These are the lines the
/// arrangement of `plane` is cut by: the chords from every other plane of
/// either operand, plus the lines of same-operand plane pairs that lie in
/// `plane`, so triple points and T-junctions become vertices on both sides of
/// every shared cut.
fn cut_lines(plane: &Plane, all: &[Plane]) -> Vec<(Point3, Vector3)> {
    let n = plane.unit_normal();
    let mut out: Vec<(Point3, Vector3)> = Vec::new();
    for i in 0..all.len() {
        for j in i + 1..all.len() {
            let Some(line) = all[i].intersect_with_plane(&all[j]) else {
                continue; // parallel: no line
            };
            let raw = line.raw_direction();
            let len = raw.length();
            if len <= f64::EPSILON {
                continue;
            }
            let d = raw * (1.0 / len);
            // The line lies in `plane` when its direction is parallel to the
            // plane and its origin is on it, under the global tolerances.
            if d.dot(n).abs() > crate::conventions::VECTOR_EQUALITY_TOL {
                continue;
            }
            if plane.distance_to(line.origin()) > crate::conventions::POINT_EQUALITY_TOL {
                continue;
            }
            let o = line.origin();
            let dup = out.iter().any(|&(o2, d2)| {
                d2.dot(d).abs() > 1.0 - crate::conventions::VECTOR_EQUALITY_TOL && {
                    let w = o - o2;
                    let foot = d2 * w.dot(d2);
                    (w - foot).length_squared() <= crate::conventions::POINT_EQUALITY_TOL.powi(2)
                }
            });
            if !dup {
                out.push((o, d));
            }
        }
    }
    out
}

// --- arrangement -------------------------------------------------------------

/// One face's arrangement in its (U, V) frame: the snapped vertices and the
/// deduplicated undirected segments between them.
struct Arrangement {
    verts: Vec<(f64, f64)>,
    segs: Vec<(usize, usize)>,
}

/// Clips the infinite 2D line `o + t·d` to the box with a Liang–Barsky
/// slab walk. Returns `None` when the line misses the box.
fn clip_line_to_box(
    o: (f64, f64),
    d: (f64, f64),
    xmin: f64,
    xmax: f64,
    ymin: f64,
    ymax: f64,
) -> Option<((f64, f64), (f64, f64))> {
    let mut tmin = f64::NEG_INFINITY;
    let mut tmax = f64::INFINITY;
    for (oc, dc, lo, hi) in [(o.0, d.0, xmin, xmax), (o.1, d.1, ymin, ymax)] {
        if dc.abs() <= f64::EPSILON {
            if oc < lo || oc > hi {
                return None; // parallel to the slab and outside it
            }
        } else {
            let (t1, t2) = ((lo - oc) / dc, (hi - oc) / dc);
            tmin = tmin.max(t1.min(t2));
            tmax = tmax.min(t1.max(t2));
            if tmin > tmax {
                return None;
            }
        }
    }
    Some((
        (o.0 + tmin * d.0, o.1 + tmin * d.1),
        (o.0 + tmax * d.0, o.1 + tmax * d.1),
    ))
}

/// One 2D segment of an arrangement's input, in a face frame's (U, V)
/// coordinates.
type Seg2 = ((f64, f64), (f64, f64));

/// Builds one plane's arrangement in `frame`'s (U, V) coordinates: the edges
/// of `rings` (closed polygons), the `extra` segments, and every cut line
/// clipped to a box around them; every segment split at the points where
/// another segment crosses it or ends on it (transversal crossings,
/// T-junctions and collinear overlaps alike), endpoints snapped to shared
/// vertices within the point tolerance, degenerate and duplicate segments
/// dropped.
fn build_arrangement(
    frame: &OperandFace,
    rings: &[Vec<(f64, f64)>],
    extra: &[Seg2],
    cuts: &[(Point3, Vector3)],
) -> Arrangement {
    let mut raw: Vec<Seg2> = Vec::new();
    for pts in rings {
        for i in 0..pts.len() {
            raw.push((pts[i], pts[(i + 1) % pts.len()]));
        }
    }
    raw.extend_from_slice(extra);
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    for &(a, b) in &raw {
        for (x, y) in [a, b] {
            xmin = xmin.min(x);
            xmax = xmax.max(x);
            ymin = ymin.min(y);
            ymax = ymax.max(y);
        }
    }
    // The clip box holds the input strictly (the margin is positive), so
    // clipping the cut lines never changes a cell inside a face.
    const CLIP_MARGIN: f64 = 1.0;
    for &(o, d) in cuts {
        let o2 = frame.to2d(o);
        let d2 = (d.dot(frame.u), d.dot(frame.v));
        if let Some(seg) = clip_line_to_box(
            o2,
            d2,
            xmin - CLIP_MARGIN,
            xmax + CLIP_MARGIN,
            ymin - CLIP_MARGIN,
            ymax + CLIP_MARGIN,
        ) {
            raw.push(seg);
        }
    }

    // Split points per raw segment: the proper crossing of each pair plus
    // every endpoint that lies in the interior of the other segment.
    let mut split: Vec<Vec<(f64, f64)>> = vec![Vec::new(); raw.len()];
    for i in 0..raw.len() {
        for j in i + 1..raw.len() {
            let (a, b) = raw[i];
            let (c, d) = raw[j];
            let (e1, e2) = (b.0 - a.0, b.1 - a.1);
            let (f1, f2) = (d.0 - c.0, d.1 - c.1);
            let denom = e1 * f2 - e2 * f1;
            if denom.abs() > f64::EPSILON {
                let (w1, w2) = (c.0 - a.0, c.1 - a.1);
                let t = (w1 * f2 - w2 * f1) / denom;
                let s = (w1 * e2 - w2 * e1) / denom;
                let li = (e1 * e1 + e2 * e2).sqrt();
                let lj = (f1 * f1 + f2 * f2).sqrt();
                if li > f64::EPSILON
                    && lj > f64::EPSILON
                    && t > POINT_EQUALITY_TOL / li
                    && t < 1.0 - POINT_EQUALITY_TOL / li
                    && s > POINT_EQUALITY_TOL / lj
                    && s < 1.0 - POINT_EQUALITY_TOL / lj
                {
                    split[i].push((a.0 + t * e1, a.1 + t * e2));
                    split[j].push((c.0 + s * f1, c.1 + s * f2));
                }
            }
            // An endpoint in the interior of the other segment: T-junctions
            // and collinear overlaps split the segment that contains them.
            for &(p, other) in &[(a, j), (b, j), (c, i), (d, i)] {
                let (q, r) = raw[other];
                let (g1, g2) = (r.0 - q.0, r.1 - q.1);
                let lg = (g1 * g1 + g2 * g2).sqrt();
                if lg <= f64::EPSILON {
                    continue;
                }
                let cross = (p.0 - q.0) * g2 - (p.1 - q.1) * g1;
                if cross.abs() / lg > POINT_EQUALITY_TOL {
                    continue;
                }
                let t = ((p.0 - q.0) * g1 + (p.1 - q.1) * g2) / (lg * lg);
                if t > POINT_EQUALITY_TOL / lg && t < 1.0 - POINT_EQUALITY_TOL / lg {
                    split[other].push(p);
                }
            }
        }
    }

    // Subdivide, snap and deduplicate.
    let mut verts: Vec<(f64, f64)> = Vec::new();
    let mut segs: Vec<(usize, usize)> = Vec::new();
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    for (idx, &(a, b)) in raw.iter().enumerate() {
        let (e1, e2) = (b.0 - a.0, b.1 - a.1);
        let len2 = e1 * e1 + e2 * e2;
        let mut ts: Vec<f64> = vec![0.0, 1.0];
        if len2 > f64::EPSILON {
            for &p in &split[idx] {
                ts.push(((p.0 - a.0) * e1 + (p.1 - a.1) * e2) / len2);
            }
        }
        ts.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
        // Drop parameters closer together than the point tolerance.
        let mut dedup: Vec<f64> = Vec::new();
        for &t in &ts {
            let t = t.clamp(0.0, 1.0);
            let far = dedup.last().is_none_or(|&last| {
                let dx = (t - last) * e1;
                let dy = (t - last) * e2;
                dx * dx + dy * dy > POINT_EQUALITY_TOL_SQ
            });
            if far {
                dedup.push(t);
            }
        }
        for w in dedup.windows(2) {
            let (t0, t1) = (w[0], w[1]);
            let i = snap2d(&mut verts, (a.0 + t0 * e1, a.1 + t0 * e2));
            let j = snap2d(&mut verts, (a.0 + t1 * e1, a.1 + t1 * e2));
            if i != j && seen.insert((i.min(j), i.max(j))) {
                segs.push((i.min(j), i.max(j)));
            }
        }
    }
    Arrangement { verts, segs }
}

/// Snaps a 2D point to the vertex list: reuses a vertex within the point
/// tolerance, otherwise appends one. Returns its index.
fn snap2d(verts: &mut Vec<(f64, f64)>, p: (f64, f64)) -> usize {
    for (k, &q) in verts.iter().enumerate() {
        if points_equal_2d(p, q) {
            return k;
        }
    }
    verts.push(p);
    verts.len() - 1
}

/// The closed cycles of an arrangement as vertex-index loops with their
/// signed shoelace areas (positive counter-clockwise in the (U, V) frame).
/// From a half-edge, the next half-edge of the face on its left is the
/// predecessor of the twin among the outgoing half-edges at the arrival
/// vertex, sorted by ascending angle, wrapping cyclically.
fn arrangement_cells(arr: &Arrangement) -> Vec<(Vec<usize>, f64)> {
    let mut outgoing: Vec<Vec<(usize, f64)>> = vec![Vec::new(); arr.verts.len()];
    for &(i, j) in &arr.segs {
        let (xi, yi) = arr.verts[i];
        let (xj, yj) = arr.verts[j];
        outgoing[i].push((j, (yj - yi).atan2(xj - xi)));
        outgoing[j].push((i, (yi - yj).atan2(xi - xj)));
    }
    for list in &mut outgoing {
        list.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
    }
    // The position of each neighbour in its vertex's sorted outgoing list.
    let mut pos: Vec<HashMap<usize, usize>> = vec![HashMap::new(); arr.verts.len()];
    for (v, list) in outgoing.iter().enumerate() {
        for (k, &(u, _)) in list.iter().enumerate() {
            pos[v].insert(u, k);
        }
    }
    // Half-edge slots: segment k gives slots 2k (i→j) and 2k+1 (j→i).
    let mut slot_of: HashMap<(usize, usize), usize> = HashMap::new();
    for (k, &(i, j)) in arr.segs.iter().enumerate() {
        slot_of.insert((i, j), 2 * k);
        slot_of.insert((j, i), 2 * k + 1);
    }
    let mut cells = Vec::new();
    let mut done = vec![false; arr.segs.len() * 2];
    for k in 0..arr.segs.len() {
        for dir in [0usize, 1] {
            let start = 2 * k + dir;
            if done[start] {
                continue;
            }
            let mut cycle = Vec::new();
            let mut cur = start;
            loop {
                done[cur] = true;
                let (i, j) = arr.segs[cur / 2];
                let (from, to) = if cur % 2 == 0 { (i, j) } else { (j, i) };
                cycle.push(from);
                let list = &outgoing[to];
                let p = pos[to][&from];
                let next = if p == 0 { list.len() - 1 } else { p - 1 };
                let next_to = list[next].0;
                cur = slot_of[&(to, next_to)];
                if cur == start {
                    break;
                }
            }
            let pts: Vec<(f64, f64)> = cycle.iter().map(|&i| arr.verts[i]).collect();
            let area = cw_topology::planar::signed_area(&pts);
            if area.abs() > ENGINE_AREA_TOL {
                cells.push((cycle, area));
            }
        }
    }
    cells
}

/// A point strictly inside a simple polygon: the centroid of the largest
/// triangle over consecutive vertex triples whose centroid lies strictly
/// inside the polygon. A simple polygon has at least two ears (the two-ears
/// theorem), so some triple always qualifies; `None` only for polygons with
/// fewer than three vertices.
fn interior_rep(pts: &[(f64, f64)]) -> Option<(f64, f64)> {
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let mut best: Option<(f64, f64)> = None;
    let mut best_area = f64::NEG_INFINITY;
    for i in 0..n {
        let (a, b, c) = (pts[i], pts[(i + 1) % n], pts[(i + 2) % n]);
        let area = ((b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)).abs() / 2.0;
        if area <= ENGINE_AREA_TOL {
            continue;
        }
        let g = ((a.0 + b.0 + c.0) / 3.0, (a.1 + b.1 + c.1) / 3.0);
        if area > best_area && cw_topology::planar::point_in_polygon(g, pts) {
            best_area = area;
            best = Some(g);
        }
    }
    best
}

/// The faces of an arrangement: its bounded cells (the counter-clockwise
/// cycles), the hole cycles each cell directly encloses (the clockwise outer
/// boundaries of the components nested in it), and the region on the left of
/// every directed segment (`None` outside every cell).
struct Regions {
    cells: Vec<Vec<usize>>,
    holes: Vec<Vec<Vec<usize>>>,
    left: HashMap<(usize, usize), Option<usize>>,
}

impl Regions {
    /// The region on the left of the directed segment `from → to`. A segment
    /// whose cycle has no area (a dangling cut) reports `None` on both sides.
    fn left_of(&self, from: usize, to: usize) -> Option<usize> {
        self.left.get(&(from, to)).copied().flatten()
    }
}

/// The cells of an arrangement with their holes. Each connected component of
/// the segment graph has one clockwise cycle, its outer boundary; that cycle
/// is a hole of the smallest cell of another component that contains it, or
/// borders the outside when no cell does.
fn arrangement_regions(arr: &Arrangement) -> Regions {
    let mut parent: Vec<usize> = (0..arr.verts.len()).collect();
    for &(i, j) in &arr.segs {
        let (ri, rj) = (find_root(&mut parent, i), find_root(&mut parent, j));
        if ri != rj {
            parent[rj] = ri;
        }
    }
    let mut cells: Vec<Vec<usize>> = Vec::new();
    let mut areas: Vec<f64> = Vec::new();
    let mut outers: Vec<Vec<usize>> = Vec::new();
    for (cycle, area) in arrangement_cells(arr) {
        if area > 0.0 {
            cells.push(cycle);
            areas.push(area);
        } else {
            outers.push(cycle);
        }
    }
    let polys: Vec<Vec<(f64, f64)>> = cells
        .iter()
        .map(|c| c.iter().map(|&i| arr.verts[i]).collect())
        .collect();
    let mut left: HashMap<(usize, usize), Option<usize>> = HashMap::new();
    for (ci, cycle) in cells.iter().enumerate() {
        for k in 0..cycle.len() {
            left.insert((cycle[k], cycle[(k + 1) % cycle.len()]), Some(ci));
        }
    }
    let mut holes: Vec<Vec<Vec<usize>>> = vec![Vec::new(); cells.len()];
    for cycle in outers {
        let component = find_root(&mut parent, cycle[0]);
        let probe = arr.verts[cycle[0]];
        let mut container: Option<usize> = None;
        for (ci, cell) in cells.iter().enumerate() {
            if find_root(&mut parent, cell[0]) == component {
                continue;
            }
            if point_in_polygon_2d(probe, &polys[ci])
                && container.is_none_or(|cj| areas[ci] < areas[cj])
            {
                container = Some(ci);
            }
        }
        for k in 0..cycle.len() {
            left.insert((cycle[k], cycle[(k + 1) % cycle.len()]), container);
        }
        if let Some(ci) = container {
            holes[ci].push(cycle);
        }
    }
    Regions { cells, holes, left }
}

/// A point strictly inside the region bounded by `outer` and outside every
/// ring of `holes`: a horizontal scan line halfway between two consecutive
/// vertex heights crosses the rings at clean points, and the midpoint of the
/// inside interval that stays farthest from the boundary (the smaller of its
/// width and the height gap) is the representative. `None` when the region
/// has no area.
fn region_rep(outer: &[(f64, f64)], holes: &[Vec<(f64, f64)>]) -> Option<(f64, f64)> {
    let rings: Vec<&[(f64, f64)]> = std::iter::once(outer)
        .chain(holes.iter().map(Vec::as_slice))
        .collect();
    let mut ys: Vec<f64> = rings.iter().flat_map(|r| r.iter().map(|p| p.1)).collect();
    ys.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut best: Option<(f64, (f64, f64))> = None;
    for w in ys.windows(2) {
        let gap = w[1] - w[0];
        if gap <= POINT_EQUALITY_TOL {
            continue;
        }
        let y = 0.5 * (w[0] + w[1]);
        let mut xs: Vec<f64> = Vec::new();
        for ring in &rings {
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                if (a.1 > y) != (b.1 > y) {
                    xs.push(a.0 + (y - a.1) * (b.0 - a.0) / (b.1 - a.1));
                }
            }
        }
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        for pair in xs.as_chunks::<2>().0 {
            let score = (pair[1] - pair[0]).min(gap);
            if score > POINT_EQUALITY_TOL && best.is_none_or(|(s, _)| score > s) {
                best = Some((score, (0.5 * (pair[0] + pair[1]), y)));
            }
        }
    }
    best.map(|(_, p)| p)
}

/// The representative point of every cell of `regions`, inside the cell and
/// outside its holes.
fn cell_reps(arr: &Arrangement, regions: &Regions) -> Result<Vec<(f64, f64)>, BRepError> {
    let ring =
        |cycle: &[usize]| -> Vec<(f64, f64)> { cycle.iter().map(|&i| arr.verts[i]).collect() };
    regions
        .cells
        .iter()
        .zip(&regions.holes)
        .map(|(cell, holes)| {
            let hole_rings: Vec<Vec<(f64, f64)>> = holes.iter().map(|h| ring(h)).collect();
            region_rep(&ring(cell), &hole_rings)
                .ok_or_else(|| BRepError::internal("planar engine: cell without an interior point"))
        })
        .collect()
}

/// One region of a plane as rings in the plane frame's (U, V) coordinates:
/// the outer ring first, then the holes.
type Region2 = Vec<Vec<(f64, f64)>>;

/// The kept cells of an arrangement merged into regions: every segment with a
/// kept cell on exactly one side bounds a region, and a segment with kept
/// cells on both sides is dissolved unless `dividing` keeps it as an edge
/// between two faces. Each region comes back with its outer ring
/// counter-clockwise and its holes clockwise.
fn merged_regions(
    arr: &Arrangement,
    regions: &Regions,
    kept: &[bool],
    dividing: impl Fn((f64, f64), (f64, f64)) -> bool,
) -> Vec<Region2> {
    let is_kept = |r: Option<usize>| r.is_some_and(|c| kept[c]);
    // The boundary half-edges, each with a kept region on its left.
    let mut bounding: HashSet<(usize, usize)> = HashSet::new();
    for &(i, j) in &arr.segs {
        let (li, lj) = (regions.left_of(i, j), regions.left_of(j, i));
        match (is_kept(li), is_kept(lj)) {
            (true, false) => {
                bounding.insert((i, j));
            }
            (false, true) => {
                bounding.insert((j, i));
            }
            (true, true) if li != lj && dividing(arr.verts[i], arr.verts[j]) => {
                bounding.insert((i, j));
                bounding.insert((j, i));
            }
            _ => {}
        }
    }
    let mut segs: Vec<(usize, usize)> = bounding
        .iter()
        .map(|&(i, j)| (i.min(j), i.max(j)))
        .collect();
    segs.sort_unstable();
    segs.dedup();
    let reduced = Arrangement {
        verts: arr.verts.clone(),
        segs,
    };
    let merged = arrangement_regions(&reduced);
    let ring =
        |cycle: &[usize]| -> Vec<(f64, f64)> { cycle.iter().map(|&i| arr.verts[i]).collect() };
    let mut out = Vec::new();
    for (ci, cell) in merged.cells.iter().enumerate() {
        if !bounding.contains(&(cell[0], cell[1 % cell.len()])) {
            continue; // a region outside the kept set (a hole's interior)
        }
        let mut rings = vec![ring(cell)];
        for hole in &merged.holes[ci] {
            if bounding.contains(&(hole[0], hole[1 % hole.len()])) {
                rings.push(ring(hole));
            }
        }
        out.push(rings);
    }
    out
}

/// True when `rep` lies inside the region bounded by `faces`, by ray-cast
/// parity: each face the generic ray crosses transversally contributes one
/// to the count when the crossing point lies inside the face (a 2D
/// point-in-polygon test in the face's frame), and an odd count is inside.
/// A direction that produces a degenerate crossing (the ray starting on a
/// face, or crossing one on its boundary) is retried against the next
/// candidate direction; when every direction degenerates the classification
/// fails as an engine error.
fn ray_inside(rep: Point3, faces: &[OperandFace]) -> Result<bool, BRepError> {
    for d in RAY_DIRECTIONS {
        let mut count = 0usize;
        let mut degenerate = false;
        'directions: for face in faces {
            let w = rep - face.origin;
            let wn = face.normal.dot(w);
            // A ray starting on a face (in its plane, inside or on its
            // boundary) has undefined parity.
            if wn.abs() <= POINT_EQUALITY_TOL {
                let q = (w.dot(face.u), w.dot(face.v));
                if face.near_boundary2d(q) || face.contains2d(q) {
                    degenerate = true;
                    break 'directions;
                }
                // In the plane but outside the face: no crossing.
                continue;
            }
            let denom = d.dot(face.normal);
            if denom.abs() <= crate::conventions::VECTOR_EQUALITY_TOL {
                continue; // parallel: the ray never crosses this face
            }
            // (rep + t·d − origin)·normal = 0.
            let t = -wn / denom;
            if t < -POINT_EQUALITY_TOL {
                continue; // behind the ray
            }
            if t <= POINT_EQUALITY_TOL {
                // The crossing sits at the representative itself.
                degenerate = true;
                break 'directions;
            }
            let q3 = w + d * t;
            let q = (q3.dot(face.u), q3.dot(face.v));
            if face.near_boundary2d(q) {
                degenerate = true; // the crossing grazes the face's boundary
                break 'directions;
            }
            if face.contains2d(q) {
                count += 1;
            }
        }
        if !degenerate {
            return Ok(count % 2 == 1);
        }
    }
    Err(BRepError::internal(
        "boolean engine: ray classification degenerate in every direction",
    ))
}

// --- rebuild -------------------------------------------------------------------

/// One kept face of the result: its final plane and its loops as 3D point
/// lists, oriented so the outer loop is counter-clockwise (positive signed
/// area) in the plane's (U, V) frame and the holes wind the opposite way.
struct ResultFace {
    plane: Plane,
    loops: Vec<Vec<Point3>>,
}

/// Orients the loops of a result face in the final plane's (U, V) frame.
/// `Plane::create` may re-pick (U, V) when the normal is flipped, so the
/// orientation is decided from the projected signed areas, not from the
/// input winding: the outer loop ends counter-clockwise, every hole with
/// the opposite sign.
fn orient_loops(plane: &Plane, mut loops: Vec<Vec<Point3>>) -> Vec<Vec<Point3>> {
    let (o, u, v) = (plane.origin(), plane.u_direction(), plane.v_direction());
    for (i, loop_) in loops.iter_mut().enumerate() {
        let pts2: Vec<(f64, f64)> = loop_
            .iter()
            .map(|&p| {
                let w = p - o;
                (w.dot(u), w.dot(v))
            })
            .collect();
        let area = cw_topology::planar::signed_area(&pts2);
        if (i == 0 && area < 0.0) || (i > 0 && area > 0.0) {
            loop_.reverse();
        }
    }
    loops
}

/// The result faces as the parity tester's operand view.
fn operand_view(faces: &[ResultFace]) -> Vec<OperandFace> {
    faces
        .iter()
        .map(|f| {
            let (normal, origin) = (f.plane.unit_normal(), f.plane.origin());
            let (u, v) = (f.plane.u_direction(), f.plane.v_direction());
            let loops = f
                .loops
                .iter()
                .map(|poly| FaceLoop {
                    pts: poly
                        .iter()
                        .map(|&p| {
                            let w = p - origin;
                            (w.dot(u), w.dot(v))
                        })
                        .collect(),
                    poly: poly.clone(),
                })
                .collect();
            OperandFace {
                plane: f.plane,
                normal,
                origin,
                u,
                v,
                loops,
            }
        })
        .collect()
}

/// Snaps `p` to the topology's vertex list: reuses a vertex within the point
/// tolerance, otherwise appends one to the topology.
fn snap_vertex(topo: &mut Topology, p: Point3) -> VertexId {
    // The topology stores the points, so the scan runs over its vertices.
    for (k, v) in topo.parts().vertices.iter().enumerate() {
        if points_equal(p, v.point) {
            return VertexId::new(k as u32);
        }
    }
    topo.add_vertex(p)
}

/// The representative of `x`'s union-find set, with path halving.
fn find_root(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

/// A point on the boundary of the shell built by `members`: the
/// ear-triangle centroid of the shell's largest face, lifted to 3D. `None`
/// when no face has an interior point.
fn shell_boundary_rep(members: &[usize], kept: &[ResultFace]) -> Option<Point3> {
    let mut best: Option<(f64, Point3)> = None;
    for &fi in members {
        let face = &kept[fi];
        let (o, u, v) = (
            face.plane.origin(),
            face.plane.u_direction(),
            face.plane.v_direction(),
        );
        let pts2: Vec<(f64, f64)> = face
            .loops
            .first()?
            .iter()
            .map(|&p| {
                let w = p - o;
                (w.dot(u), w.dot(v))
            })
            .collect();
        let area = cw_topology::planar::signed_area(&pts2).abs();
        if best.as_ref().is_some_and(|(a, _)| area <= *a) {
            continue;
        }
        if let Some(rep2) = interior_rep(&pts2) {
            best = Some((area, o + u * rep2.0 + v * rep2.1));
        }
    }
    best.map(|(_, p)| p)
}

/// Where a point of one operand's face lies relative to the other operand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PointState {
    /// Strictly inside the other operand's volume.
    In,
    /// Outside it (always, for an operand that bounds no volume).
    Out,
    /// On a coplanar face of the other operand whose normal agrees.
    OnSame,
    /// On a coplanar face of the other operand whose normal is opposite.
    OnOpposite,
}

/// True when two face planes are the same plane with the same normal side,
/// under the point tolerance.
fn same_oriented_plane(a: &Plane, b: &Plane) -> bool {
    let (na, nb) = (a.unit_normal(), b.unit_normal());
    na.dot(nb) > 0.0
        && na.cross(nb).length() <= POINT_EQUALITY_TOL
        && a.distance_to(b.origin()) <= POINT_EQUALITY_TOL
}

/// The state of `p` (a point on a face with unit normal `normal`) relative to
/// `other`: on a coplanar face of it first, then inside or outside by ray
/// parity.
fn point_state(p: Point3, normal: Vector3, other: &Operand) -> Result<PointState, BRepError> {
    for g in &other.faces {
        if g.normal.cross(normal).length() > POINT_EQUALITY_TOL
            || g.plane.distance_to(p) > POINT_EQUALITY_TOL
        {
            continue;
        }
        if g.contains2d(g.to2d(p)) {
            return Ok(if g.normal.dot(normal) > 0.0 {
                PointState::OnSame
            } else {
                PointState::OnOpposite
            });
        }
    }
    if other.closed && ray_inside(p, &other.faces)? {
        Ok(PointState::In)
    } else {
        Ok(PointState::Out)
    }
}

/// The keep rule of an operation for a piece of the target (`side` 0) or the
/// tool (`side` 1) in the given state. Coincident pieces are kept once, from
/// the target: Union and Intersection keep a piece on a same-facing tool face,
/// Difference keeps a piece on an opposite-facing tool face (the material
/// there is the target's alone).
fn keeps(op: BooleanOp, side: usize, state: PointState) -> bool {
    use PointState::{In, OnOpposite, OnSame, Out};
    match (op, side == 0) {
        (BooleanOp::Union, true) => matches!(state, Out | OnSame),
        (BooleanOp::Union, false) => state == Out,
        (BooleanOp::Intersect, true) => matches!(state, In | OnSame),
        (BooleanOp::Intersect, false) => state == In,
        (BooleanOp::Subtract, true) => matches!(state, Out | OnOpposite),
        (BooleanOp::Subtract, false) => state == In,
    }
}

/// Inserts into every loop segment the loop points of all `faces` that lie
/// strictly inside it, so two faces sharing a boundary share every vertex
/// on it.
fn insert_t_vertices(faces: &mut [ResultFace]) {
    let points: Vec<Point3> = faces
        .iter()
        .flat_map(|f| f.loops.iter().flatten().copied())
        .collect();
    for face in faces.iter_mut() {
        for loop_ in &mut face.loops {
            let n = loop_.len();
            let mut out: Vec<Point3> = Vec::with_capacity(n);
            for i in 0..n {
                let (a, b) = (loop_[i], loop_[(i + 1) % n]);
                out.push(a);
                let d = b - a;
                let len2 = d.length_squared();
                if len2 <= POINT_EQUALITY_TOL_SQ {
                    continue;
                }
                let mut inner: Vec<(f64, Point3)> = Vec::new();
                for &p in &points {
                    let t = (p - a).dot(d) / len2;
                    if t <= 0.0 || t >= 1.0 || points_equal(p, a) || points_equal(p, b) {
                        continue;
                    }
                    if (a + d * t - p).length_squared() > POINT_EQUALITY_TOL_SQ {
                        continue;
                    }
                    if !inner.iter().any(|&(_, q)| points_equal(p, q)) {
                        inner.push((t, p));
                    }
                }
                inner.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap_or(std::cmp::Ordering::Equal));
                out.extend(inner.into_iter().map(|(_, p)| p));
            }
            *loop_ = out;
        }
    }
}

/// Removes every vertex used by exactly two edges that lie on one line: the
/// two edges merge into one. Repeats until no such vertex is left.
fn drop_collinear_vertices(faces: &mut [ResultFace]) {
    loop {
        let mut points: Vec<Point3> = Vec::new();
        let index = |p: Point3, points: &mut Vec<Point3>| -> usize {
            if let Some(k) = points.iter().position(|&q| points_equal(p, q)) {
                return k;
            }
            points.push(p);
            points.len() - 1
        };
        let mut ids: Vec<Vec<Vec<usize>>> = Vec::with_capacity(faces.len());
        for face in faces.iter() {
            ids.push(
                face.loops
                    .iter()
                    .map(|l| l.iter().map(|&p| index(p, &mut points)).collect())
                    .collect(),
            );
        }
        let mut neighbours: Vec<HashSet<usize>> = vec![HashSet::new(); points.len()];
        for loops in &ids {
            for l in loops {
                for k in 0..l.len() {
                    let (a, b) = (l[k], l[(k + 1) % l.len()]);
                    if a != b {
                        neighbours[a].insert(b);
                        neighbours[b].insert(a);
                    }
                }
            }
        }
        let removable: HashSet<usize> = (0..points.len())
            .filter(|&v| {
                let ns: Vec<usize> = neighbours[v].iter().copied().collect();
                if ns.len() != 2 {
                    return false;
                }
                let (a, b, p) = (points[ns[0]], points[ns[1]], points[v]);
                let d = b - a;
                let len2 = d.length_squared();
                if len2 <= POINT_EQUALITY_TOL_SQ {
                    return false;
                }
                let t = (p - a).dot(d) / len2;
                t > 0.0 && t < 1.0 && (a + d * t - p).length_squared() <= POINT_EQUALITY_TOL_SQ
            })
            .collect();
        if removable.is_empty() {
            return;
        }
        for (face, loops) in faces.iter_mut().zip(&ids) {
            for (loop_, l) in face.loops.iter_mut().zip(loops) {
                let kept: Vec<Point3> = loop_
                    .iter()
                    .zip(l)
                    .filter(|(_, id)| !removable.contains(id))
                    .map(|(&p, _)| p)
                    .collect();
                if kept.len() >= 3 {
                    *loop_ = kept;
                }
            }
        }
    }
}

/// The planar boolean engine. The faces of both operands are grouped by their
/// result plane (same plane, same normal side; Difference flips the tool's
/// faces). Each group is arranged once — its members' loops plus the cut
/// lines of every operand plane pair lying in the plane — and every cell is
/// classified against the other operand: on a coincident face (same or
/// opposite facing), else inside or outside by ray parity. The operation's
/// keep rules select the cells; kept cells merge into one face across every
/// new edge (an edge between two faces of one operand stays), and every
/// vertex left between two collinear edges is removed so the edges merge.
/// The result is rebuilt with shells grouped by edge sharing and lumps by
/// containment.
fn planar_boolean(
    target: &BRepBody,
    tool: &BRepBody,
    op: BooleanOp,
) -> Result<Topology, BRepError> {
    let x = extract_operand(target)?;
    let y = extract_operand(tool)?;
    let operands = [&x, &y];
    let mut planes: Vec<Plane> = Vec::with_capacity(x.faces.len() + y.faces.len());
    planes.extend(x.faces.iter().map(|f| f.plane));
    planes.extend(y.faces.iter().map(|f| f.plane));

    // The result plane of every face, and the groups of faces sharing one.
    let mut groups: Vec<(Plane, Vec<(usize, usize)>)> = Vec::new();
    for (side, operand) in operands.iter().enumerate() {
        for (fi, face) in operand.faces.iter().enumerate() {
            let plane = if op == BooleanOp::Subtract && side == 1 {
                if !finite_point(face.origin) || !finite_vector(face.normal) {
                    return Err(BRepError::internal("boolean engine: flipped plane"));
                }
                Plane::create(face.origin, -face.normal)
                    .map_err(|_| BRepError::internal("boolean engine: flipped plane"))?
            } else {
                face.plane
            };
            match groups
                .iter_mut()
                .find(|(p, _)| same_oriented_plane(p, &plane))
            {
                Some((_, members)) => members.push((side, fi)),
                None => groups.push((plane, vec![(side, fi)])),
            }
        }
    }

    let mut kept: Vec<ResultFace> = Vec::new();
    for (plane, members) in &groups {
        let frame = OperandFace {
            plane: *plane,
            normal: plane.unit_normal(),
            origin: plane.origin(),
            u: plane.u_direction(),
            v: plane.v_direction(),
            loops: Vec::new(),
        };
        let rings: Vec<Vec<(f64, f64)>> = members
            .iter()
            .flat_map(|&(side, fi)| operands[side].faces[fi].loops.iter())
            .map(|l| l.poly.iter().map(|&p| frame.to2d(p)).collect())
            .collect();
        let cuts = cut_lines(plane, &planes);
        let arr = build_arrangement(&frame, &rings, &[], &cuts);
        let regions = arrangement_regions(&arr);
        let reps = cell_reps(&arr, &regions)?;
        let mut keep = vec![false; reps.len()];
        for (ci, &rep) in reps.iter().enumerate() {
            let p = frame.to3d(rep);
            for &(side, fi) in members {
                let face = &operands[side].faces[fi];
                if !face.contains2d(face.to2d(p)) {
                    continue;
                }
                let state = point_state(p, face.normal, operands[1 - side])?;
                if keeps(op, side, state) {
                    keep[ci] = true;
                    break;
                }
            }
        }
        // An edge two faces of one operand share stays an edge; every other
        // edge between kept cells is new and dissolves.
        let dividing = |a: (f64, f64), b: (f64, f64)| {
            let mid = (0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1));
            (0..2).any(|side| {
                members
                    .iter()
                    .filter(|&&(s, fi)| {
                        s == side && {
                            let face = &operands[s].faces[fi];
                            face.near_boundary2d(face.to2d(frame.to3d(mid)))
                        }
                    })
                    .count()
                    >= 2
            })
        };
        for rings in merged_regions(&arr, &regions, &keep, dividing) {
            let loops: Vec<Vec<Point3>> = rings
                .iter()
                .map(|r| r.iter().map(|&q| frame.to3d(q)).collect())
                .collect();
            kept.push(ResultFace {
                plane: *plane,
                loops: orient_loops(plane, loops),
            });
        }
    }

    if kept.is_empty() {
        // The recorded disjoint-intersection probe: zero faces, one body,
        // one lump, no shells.
        let mut topo = Topology::new();
        let body = topo.add_body();
        topo.add_lump(body)
            .map_err(|_| BRepError::internal("boolean engine: add_lump"))?;
        return Ok(topo);
    }
    insert_t_vertices(&mut kept);
    drop_collinear_vertices(&mut kept);
    rebuild_topology(&kept)
}

/// Rebuilds one result topology from the kept faces: vertices and merged
/// edges first (identical 3D segments across faces become one edge with two
/// co-edges), shells grouped by edge sharing and lumps by containment.
fn rebuild_topology(kept: &[ResultFace]) -> Result<Topology, BRepError> {
    let mut topo = Topology::new();
    // Vertices and merged edges first: identical 3D segments across faces
    // become one edge with two co-edges.
    let mut edge_map: HashMap<(u32, u32), EdgeId> = HashMap::new();
    let mut face_segs: Vec<Vec<Vec<(EdgeId, bool)>>> = Vec::with_capacity(kept.len());
    for face in kept {
        let mut loops_segs: Vec<Vec<(EdgeId, bool)>> = Vec::with_capacity(face.loops.len());
        for loop_ in &face.loops {
            let mut segs: Vec<(EdgeId, bool)> = Vec::with_capacity(loop_.len());
            let n = loop_.len();
            for i in 0..n {
                let a = loop_[i];
                let b = loop_[(i + 1) % n];
                let va = snap_vertex(&mut topo, a);
                let vb = snap_vertex(&mut topo, b);
                if va == vb {
                    continue; // a zero-length step: the loop repeats a vertex
                }
                let (lo, hi) = (va.index().min(vb.index()), va.index().max(vb.index()));
                match edge_map.get(&(lo, hi)) {
                    Some(&edge) => {
                        let start = topo.edge(edge).or_internal("the edge exists")?.start;
                        segs.push((edge, start == va));
                    }
                    None => {
                        // The edge's curve runs between the stored vertex
                        // positions, so the endpoints match the vertices
                        // exactly (the loop points may differ within the
                        // point tolerance).
                        let pa = topo.parts().vertices[va.index() as usize].point;
                        let pb = topo.parts().vertices[vb.index() as usize].point;
                        let curve = Curve3D::Line(Line3D::create_proper(pa, pb).map_err(|_| {
                            BRepError::internal("boolean engine: zero-length edge")
                        })?);
                        let edge = topo
                            .add_edge(curve, va, vb)
                            .map_err(|_| BRepError::internal("boolean engine: add_edge"))?;
                        edge_map.insert((lo, hi), edge);
                        segs.push((edge, true));
                    }
                }
            }
            loops_segs.push(segs);
        }
        face_segs.push(loops_segs);
    }

    // Faces sharing an edge belong to one shell.
    let mut parent: Vec<usize> = (0..kept.len()).collect();
    let mut edge_users: BTreeMap<EdgeId, Vec<usize>> = BTreeMap::new();
    for (fi, loops) in face_segs.iter().enumerate() {
        for segs in loops {
            for &(edge, _) in segs {
                edge_users.entry(edge).or_default().push(fi);
            }
        }
    }
    for users in edge_users.values() {
        if users.len() < 2 {
            continue;
        }
        let root = find_root(&mut parent, users[0]);
        for &other in &users[1..] {
            let rb = find_root(&mut parent, other);
            if rb != root {
                parent[rb] = root;
            }
        }
    }
    let mut comp_faces: Vec<Vec<usize>> = Vec::new();
    let mut comp_of_face: HashMap<usize, usize> = HashMap::new();
    for fi in 0..kept.len() {
        let r = find_root(&mut parent, fi);
        match comp_of_face.get(&r) {
            Some(&ci) => comp_faces[ci].push(fi),
            None => {
                comp_of_face.insert(r, comp_faces.len());
                comp_faces.push(vec![fi]);
            }
        }
    }

    // A shell is closed when every edge incident to its faces is used by an
    // even number of face uses, at least two: two at a manifold edge, four
    // where two pieces of the solid meet along the edge.
    let mut closed: Vec<bool> = Vec::with_capacity(comp_faces.len());
    for members in &comp_faces {
        let mut ok = true;
        let mut seen: HashSet<EdgeId> = HashSet::new();
        for &fi in members {
            for segs in &face_segs[fi] {
                for &(edge, _) in segs {
                    if seen.insert(edge) {
                        let users = edge_users.get(&edge).map_or(0, Vec::len);
                        if users < 2 || !users.is_multiple_of(2) {
                            ok = false;
                        }
                    }
                }
            }
        }
        closed.push(ok);
    }

    // A closed shell strictly inside another closed shell is a void of the
    // container's lump. The containment test uses a point on the shell's
    // boundary (shells of one result are disjoint, so it is never on the
    // other shell's boundary) and ray-cast parity against the container's
    // faces.
    let mut comp_views: Vec<Vec<OperandFace>> = Vec::with_capacity(comp_faces.len());
    for members in &comp_faces {
        let faces: Vec<ResultFace> = members
            .iter()
            .map(|&fi| ResultFace {
                plane: kept[fi].plane,
                loops: kept[fi].loops.clone(),
            })
            .collect();
        comp_views.push(operand_view(&faces));
    }
    let mut parents: Vec<Option<usize>> = vec![None; comp_faces.len()];
    for ci in 0..comp_faces.len() {
        if !closed[ci] {
            continue;
        }
        let Some(rep) = shell_boundary_rep(&comp_faces[ci], kept) else {
            continue;
        };
        for cj in 0..comp_faces.len() {
            if cj == ci || !closed[cj] {
                continue;
            }
            if ray_inside(rep, &comp_views[cj])? {
                if parents[ci].is_some() {
                    return Err(BRepError::internal(
                        "boolean engine: shell inside two shells",
                    ));
                }
                parents[ci] = Some(cj);
            }
        }
    }

    // One lump per root shell; voids join their container's lump. A
    // non-closed shell gets a lump of its own.
    let body = topo.add_body();
    let mut lump_of: Vec<LumpId> = vec![LumpId::new(u32::MAX); comp_faces.len()];
    let mut lump_cache: HashMap<usize, LumpId> = HashMap::new();
    for (ci, slot) in lump_of.iter_mut().enumerate() {
        // The containment chain's root: the component this one nests in.
        let mut root = ci;
        let mut guard = 0;
        while let Some(p) = parents[root] {
            root = p;
            guard += 1;
            if guard > comp_faces.len() {
                return Err(BRepError::internal(
                    "boolean engine: shell containment cycle",
                ));
            }
        }
        if !lump_cache.contains_key(&root) {
            let lump = topo
                .add_lump(body)
                .map_err(|_| BRepError::internal("boolean engine: add_lump"))?;
            lump_cache.entry(root).or_insert(lump);
        }
        *slot = lump_cache[&root];
    }
    for (ci, members) in comp_faces.iter().enumerate() {
        let shell = topo
            .add_shell(lump_of[ci], closed[ci])
            .map_err(|_| BRepError::internal("boolean engine: add_shell"))?;
        for &fi in members {
            let face = topo
                .add_face(Surface::Plane(kept[fi].plane), shell)
                .map_err(|_| BRepError::internal("boolean engine: add_face"))?;
            for segs in &face_segs[fi] {
                let loop_id = topo
                    .add_loop(face)
                    .map_err(|_| BRepError::internal("boolean engine: add_loop"))?;
                for &(edge, forward) in segs {
                    topo.add_coedge(edge, loop_id, forward)
                        .map_err(|_| BRepError::internal("boolean engine: add_coedge"))?;
                }
            }
        }
        if parents[ci].is_some() && closed[ci] {
            topo.parts_mut().shells[shell.index() as usize].void = true;
        }
    }
    Ok(topo)
}

/// For an axial drill entering prismatic stock the cylindrical shank
/// determines the arrangement on every slab. Its blind cap becomes a
/// conical wall if the entire tip fits in the last slab.
fn drill_difference(target: &BRepBody, tool: &BRepBody) -> Option<crate::prism::Outcome> {
    if tool.faces().len() != 3 || tool.edges().len() != 3 {
        return None;
    }
    let mut radius = None;
    let mut cone = None;
    for id in tool.faces() {
        match &tool.face(id)?.surface {
            Surface::Cylinder(c) => radius = Some(c.radius()),
            Surface::Cone(c) => cone = Some(c),
            Surface::Plane(_) => {}
            _ => return None,
        }
    }
    let (radius, cone) = (radius?, cone?);
    let mut rings = Vec::new();
    let mut apex = None;
    for id in tool.edges() {
        let edge = tool.edge(id)?;
        match &edge.curve {
            Some(Curve3D::Circle(c)) if (c.radius() - radius).abs() <= KERNEL_POINT_TOL => {
                rings.push(c.center())
            }
            Some(Curve3D::Arc(c))
                if edge.start == edge.end && (c.radius() - radius).abs() <= KERNEL_POINT_TOL =>
            {
                rings.push(c.center())
            }
            None if edge.start == edge.end => apex = Some(tool.vertex(edge.start)?.point),
            _ => return None,
        }
    }
    let apex = apex?;
    let [mut top, mut shoulder] = *rings.as_slice() else {
        return None;
    };
    if (top - apex).length() < (shoulder - apex).length() {
        std::mem::swap(&mut top, &mut shoulder);
    }
    let drill = (shoulder - top).normalized();
    let height = (apex - shoulder).dot(drill);
    if height <= KERNEL_POINT_TOL
        || !points_equal(shoulder + drill * height, apex)
        || (height * (cone.half_angle().tan()).abs() - radius).abs() > KERNEL_POINT_TOL
    {
        return None;
    }
    let flat = build_cylinder_or_cone(top, radius, shoulder, radius).ok()?;
    if !crate::prism::applies(target, &flat) {
        return None;
    }
    let mut cut = crate::prism::boolean(target, &flat, crate::prism::Op::Subtract).ok()?;
    // No material behind the cylindrical section means a clean through bore.
    let mut clearance = f64::INFINITY;
    for face in target.faces() {
        if let Surface::Plane(plane) = &target.face(face)?.surface
            && plane.normal().dot(drill).abs() > 1. - VECTOR_EQUALITY_TOL
        {
            let gap = (plane.origin() - shoulder).dot(drill);
            if gap > KERNEL_POINT_TOL {
                clearance = clearance.min(gap);
            }
        }
    }
    if !clearance.is_finite() {
        return Some(cut);
    }
    if height > clearance + KERNEL_POINT_TOL {
        // The point breaks out of the far plane before the full-diameter
        // shoulder reaches it. Resolve the exit using the pilot cylinder and
        // trim back its last circular rim to the cone's intersection.
        let through = build_cylinder_or_cone(top, radius, apex, radius).ok()?;
        cut = crate::prism::boolean(target, &through, crate::prism::Op::Subtract).ok()?;
        let exit = shoulder + drill * clearance;
        let opening = radius * (1. - clearance / height);
        taper_cut(
            &mut cut,
            exit,
            -drill,
            radius,
            opening,
            2. * radius.atan2(height),
        )?;
        return Some(cut);
    }
    let side = Cone::create(shoulder, drill, radius, -radius.atan2(height)).ok()?;
    add_drill_point(&mut cut, shoulder, radius, apex, side)?;
    Some(cut)
}

fn add_drill_point(
    cut: &mut crate::prism::Outcome,
    shoulder: Point3,
    radius: f64,
    apex: Point3,
    side: Cone,
) -> Option<()> {
    let topo = &mut cut.topology;
    let slot = topo.parts().faces.iter().position(|face| {
        if !matches!(face.surface, Surface::Plane(_)) || face.loops.len() != 1 {
            return false;
        }
        let [co] = topo.loop_coedges(face.loops[0]) else {
            return false;
        };
        let Some(edge) = topo.coedge(*co).and_then(|c| topo.edge(c.edge)) else {
            return false;
        };
        matches!(&edge.curve, Some(Curve3D::Circle(c))
            if points_equal(c.center(),shoulder) && (c.radius()-radius).abs() < KERNEL_POINT_TOL)
    })?;
    let id = FaceId::new(u32::try_from(slot).ok()?);

    topo.parts_mut().faces[slot].surface = Surface::Cone(side);
    let pole = topo.add_vertex(apex);
    let edge = topo.add_degenerate_edge(pole).ok()?;
    let ring = topo.add_loop(id).ok()?;
    topo.add_coedge(edge, ring, false).ok()?;
    if !cut.reversed.contains(&id) {
        cut.reversed.push(id);
    }
    Some(())
}

/// End cases of an otherwise axial bore. The prism arrangement can work
/// with the straight wall and its circular cap when the new cutter's
/// footprint is disjoint. Reattach each analytic trim to the solved rings.
enum DrillEnd {
    Point {
        shoulder: Point3,
        radius: f64,
        apex: Point3,
        cone: Cone,
    },
    Seat {
        entry: Point3,
        direction: Vector3,
        shaft: f64,
        mouth: f64,
        angle: f64,
    },
}

fn profile_drill_wall(stock: &mut BRepBody, slot: usize, tool: &BRepBody) -> Option<DrillEnd> {
    let topo = stock.topology_mut();
    let cap = &topo.parts().faces[slot];
    let Surface::Cone(ref surface) = cap.surface else {
        return None;
    };
    let cone = *surface;
    let [a, b] = *cap.loops.as_slice() else {
        return None;
    };
    let rim = |id| {
        let [co] = topo.loop_coedges(id) else {
            return None;
        };
        let e = topo.coedge(*co)?.edge;
        let edge = topo.edge(e)?;
        if edge.start != edge.end {
            return None;
        }
        match &edge.curve {
            Some(Curve3D::Circle(c)) => Some((e, c.center(), c.radius())),
            None => Some((e, topo.vertex(edge.start)?.point, 0.)),
            _ => None,
        }
    };
    let (first, second) = (rim(a)?, rim(b)?);
    let ((edge, center, large), (_, end, r)) = if first.2 > second.2 {
        (first, second)
    } else {
        (second, first)
    };
    let delta = end - center;
    let axis = delta.try_normalized()?;
    if !cap.reversed
        || large - r <= KERNEL_POINT_TOL
        || cone.axis().cross(axis).length() > VECTOR_EQUALITY_TOL
    {
        return None;
    }
    // A disjoint bounding box in the section is sufficient; for cylindrical
    // tools use the actual radial distance even along diagonal patterns.
    let other = tool
        .faces()
        .into_iter()
        .find_map(|id| match &tool.face(id)?.surface {
            Surface::Cylinder(c) if c.axis().cross(axis).length() <= VECTOR_EQUALITY_TOL => Some(c),
            _ => None,
        })?;
    if (other.origin() - center).cross(axis).length() <= large + other.radius() + KERNEL_POINT_TOL {
        return None;
    }
    if r <= KERNEL_POINT_TOL {
        // The private profile copy feeds only the prism cap extractor. Drop
        // the pole loop from that face; the output gets fresh incidence ids.
        let floor = Plane::create(center, axis).ok()?;
        let parts = topo.parts_mut();
        let face = &mut parts.faces[slot];
        face.surface = Surface::Plane(floor);
        face.loops
            .retain(|&q| q == if first.2 > second.2 { a } else { b });
        return Some(DrillEnd::Point {
            shoulder: center,
            radius: large,
            apex: end,
            cone,
        });
    }
    let item = topo.edge(edge)?;
    let vertex = item.start;
    let radial = (topo.vertex(vertex)?.point - center).try_normalized()?;
    let cylinder = Cylinder::create(center, axis, r).ok()?;
    let parts = topo.parts_mut();
    let Some(Curve3D::Circle(c)) = &mut parts.edges[edge.index() as usize].curve else {
        return None;
    };
    c.set_radius(r).ok()?;
    parts.vertices[vertex.index() as usize].point = center + radial * r;
    parts.faces[slot].surface = Surface::Cylinder(cylinder);
    Some(DrillEnd::Seat {
        entry: center,
        direction: axis,
        shaft: r,
        mouth: large,
        angle: 2. * (large - r).atan2(delta.length()),
    })
}

fn next_drill(target: &BRepBody, tool: &BRepBody) -> Option<crate::prism::Outcome> {
    let solids = &target.topology().parts().faces;
    let candidates = solids
        .iter()
        .enumerate()
        .filter(|(_, face)| matches!(face.surface, Surface::Cone(_)));
    let mut stock = target.clone();
    let ends = candidates
        .map(|(i, _)| profile_drill_wall(&mut stock, i, tool))
        .collect::<Option<Vec<_>>>()?;
    if ends.is_empty() {
        return None;
    }
    let mut cut = if crate::prism::applies(&stock, tool) {
        crate::prism::boolean(&stock, tool, crate::prism::Op::Subtract).ok()?
    } else {
        drill_difference(&stock, tool)?
    };
    for e in &ends {
        if let DrillEnd::Point {
            shoulder,
            radius,
            apex,
            cone,
        } = e
        {
            add_drill_point(&mut cut, *shoulder, *radius, *apex, *cone)?;
        }
    }
    for e in ends {
        if let DrillEnd::Seat {
            entry,
            direction,
            shaft,
            mouth,
            angle,
        } = e
        {
            taper_cut(&mut cut, entry, direction, shaft, mouth, angle)?;
        }
    }
    Some(cut)
}

fn taper_cut(
    cut: &mut crate::prism::Outcome,
    entry: Point3,
    direction: Vector3,
    shaft: f64,
    mouth: f64,
    angle: f64,
) -> Option<()> {
    let mut body = BRepBody::from_built_topology(std::mem::take(&mut cut.topology));
    for &face in &cut.reversed {
        body.mark_param_reversed(face);
    }
    let result = body.taper_bore(entry, direction, shaft, mouth, angle)?;
    cut.reversed = result
        .faces()
        .into_iter()
        .filter(|&id| result.is_param_reversed(id))
        .collect();
    cut.topology = result.topology().clone();
    Some(())
}

/// Whether every face is a plane bounded by straight edges: the planar engine's class.
fn is_polyhedral(body: &BRepBody) -> bool {
    let topo = body.topology();
    let flat = |face: &cw_topology::Face| matches!(face.surface, Surface::Plane(_));
    topo.parts().faces.iter().enumerate().all(|(fi, face)| {
        flat(face)
            && topo
                .face_loops(FaceId::new(fi as u32))
                .iter()
                .flat_map(|&l| topo.loop_coedges(l))
                .filter_map(|&c| topo.coedge(c))
                .filter_map(|c| topo.edge(c.edge))
                .all(|e| matches!(e.curve, Some(Curve3D::Line(_))))
    })
}

/// The engine for an operand pair: the prism engine when a face is a cylinder and both
/// operands are prismatic along its axis, the planar engine when both are polyhedral, the
/// solid engine for any other faces.
fn boolean_impl(
    target: &BRepBody,
    tool: &BRepBody,
    op: BooleanOp,
) -> Result<crate::prism::Outcome, BRepError> {
    if matches!(op, BooleanOp::Subtract)
        && let Some(result) = drill_difference(target, tool).or_else(|| next_drill(target, tool))
    {
        return Ok(result);
    }
    let engine_op = match op {
        BooleanOp::Subtract => crate::prism::Op::Subtract,
        BooleanOp::Intersect => crate::prism::Op::Intersect,
        BooleanOp::Union => crate::prism::Op::Union,
    };
    if crate::prism::applies(target, tool) {
        return crate::prism::boolean(target, tool, engine_op);
    }
    if !(is_polyhedral(target) && is_polyhedral(tool)) {
        return crate::solid::boolean(target, tool, engine_op);
    }
    Ok(crate::prism::Outcome {
        topology: planar_boolean(target, tool, op)?,
        reversed: Vec::new(),
    })
}

/// §8 `booleanOperation` with `BooleanType::Difference`: the target without the tool.
pub fn boolean_subtract(
    target: &BRepBody,
    tool: &BRepBody,
) -> Result<crate::prism::Outcome, BRepError> {
    boolean_impl(target, tool, BooleanOp::Subtract)
}

/// §8 `booleanOperation` with `BooleanType::Intersection`.
pub fn boolean_intersect(
    target: &BRepBody,
    tool: &BRepBody,
) -> Result<crate::prism::Outcome, BRepError> {
    boolean_impl(target, tool, BooleanOp::Intersect)
}

/// §8 `booleanOperation` with `BooleanType::Union`.
pub fn boolean_union(
    target: &BRepBody,
    tool: &BRepBody,
) -> Result<crate::prism::Outcome, BRepError> {
    boolean_impl(target, tool, BooleanOp::Union)
}

// ---------------------------------------------------------------------------
// helix (§8 `createHelixWire`)

/// The longest angular span of one quintic piece of the helix curve (radians). Each
/// piece matches the helix's position, first and second derivative at both of its
/// ends, so the interpolation error is about `r·Δ⁶/46080`: below 1e-11 cm per unit of
/// radius at this span. Larger radii get proportionally shorter spans (see
/// [`helix_span_count`]).
const HELIX_MAX_SPAN: f64 = std::f64::consts::TAU / 64.0;

/// The worst helix deviation allowed per piece (cm).
const HELIX_MAX_DEVIATION: f64 = 1e-11;

/// The number of quintic pieces for a helix sweeping `total_angle` with the largest
/// radius `max_radius`: spans no longer than [`HELIX_MAX_SPAN`], and short enough that
/// `max_radius·Δ⁶/46080` stays within [`HELIX_MAX_DEVIATION`].
fn helix_span_count(total_angle: f64, max_radius: f64) -> usize {
    let by_error = if max_radius > 0.0 {
        (46080.0 * HELIX_MAX_DEVIATION / max_radius).powf(1.0 / 6.0)
    } else {
        HELIX_MAX_SPAN
    };
    let span = HELIX_MAX_SPAN.min(by_error);
    ((total_angle / span).ceil() as usize).max(1)
}

/// The wire body of §8 `createHelixWire`: one edge around the axis through
/// `axis_point` along `axis_vector`, starting at `start_point`, advancing `turns` turns
/// counter-clockwise about the unit axis with `pitch` centimetres of axial travel per
/// turn — a negative pitch descends. The start radius is the start point's distance
/// from the axis; the radius changes linearly with the angle, reaching
/// `r0 + tan(taper_angle)·pitch·turns` at the far end, so a positive taper with a
/// positive pitch widens as the helix rises. The radius is not bounded: it may reach
/// zero (the end lies on the axis) or pass through it.
///
/// The curve's parameter is the angle in radians. It starts at `2π·h/pitch`, where `h`
/// is the start point's offset along the axis from `axis_point`, and spans
/// `2π·turns`. The edge is a quintic NURBS through the helix: every piece matches the
/// helix's position and first two derivatives at its ends, which holds it to the
/// helix within 1e-11 cm per unit radius. The wire body has the one edge and its two
/// end vertices; its extent is the exact extent of the curve.
///
/// # Errors
/// A validation failure naming the parameter (code 3) for a non-finite `startPoint`,
/// `axisPoint`, `axisVector` or `taperAngle`. The kernel's refusals, in order, each a
/// code-3 failure that names no parameter: an axis vector no longer than 1e-10; a
/// start point within the kernel point tolerance of the axis; a pitch whose magnitude
/// is at most that tolerance (or not a number); fewer turns than that tolerance (zero
/// and negative turns included).
pub fn build_helix_wire(
    axis_point: Point3,
    axis_vector: Vector3,
    start_point: Point3,
    pitch: f64,
    turns: f64,
    taper_angle: f64,
) -> Result<BRepBody, BRepError> {
    let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    if !finite(axis_point) {
        return Err(BRepError::validation("axisPoint"));
    }
    if !axis_vector.x.is_finite() || !axis_vector.y.is_finite() || !axis_vector.z.is_finite() {
        return Err(BRepError::validation("axisVector"));
    }
    if !finite(start_point) {
        return Err(BRepError::validation("startPoint"));
    }
    if !taper_angle.is_finite() {
        return Err(BRepError::validation("taperAngle"));
    }
    if axis_vector.length().is_nan() || axis_vector.length() <= POINT_EQUALITY_TOL {
        return Err(BRepError::validation_message(
            "the helix axis has no direction",
        ));
    }
    let axis = axis_vector.normalized();
    let w = start_point - axis_point;
    let w_perp = w - axis * w.dot(axis);
    let r0 = w_perp.length();
    if r0.is_nan() || r0 <= KERNEL_POINT_TOL {
        return Err(BRepError::validation_message(
            "the helix start point lies on its axis",
        ));
    }
    if pitch.is_nan() || pitch.abs() <= KERNEL_POINT_TOL {
        return Err(BRepError::validation_message("the helix pitch is zero"));
    }
    if !turns.is_finite() || turns < KERNEL_POINT_TOL {
        return Err(BRepError::validation_message(
            "the helix needs a positive number of turns",
        ));
    }

    // The frame: u points from the axis to the start point, v = axis × u.
    let u = w_perp / r0;
    let v = axis.cross(u);
    let h = w.dot(axis);
    let tau = std::f64::consts::TAU;
    let t0 = tau * h / pitch;
    let total = tau * turns;
    // dr/ds: the radius grows by tan(taper)·pitch per turn.
    let k = taper_angle.tan() * pitch / tau;
    // Position, first and second derivative at angle travelled s.
    let frame = |s: f64| -> (Point3, Vector3, Vector3) {
        let (sin, cos) = s.sin_cos();
        let radial = u * cos + v * sin;
        let tangential = v * cos - u * sin;
        let r = r0 + k * s;
        let p = axis_point + axis * (h + pitch * s / tau) + radial * r;
        let d1 = axis * (pitch / tau) + radial * k + tangential * r;
        let d2 = tangential * (2.0 * k) - radial * r;
        (p, d1, d2)
    };

    let max_radius = r0.abs().max((r0 + k * total).abs());
    let spans = helix_span_count(total, max_radius);
    let mut points: Vec<Point3> = Vec::with_capacity(5 * spans + 1);
    let mut knots: Vec<f64> = Vec::with_capacity(5 * spans + 7);
    knots.extend([t0; 6]);
    for i in 0..spans {
        let sa = total * i as f64 / spans as f64;
        let sb = if i + 1 == spans {
            total
        } else {
            total * (i + 1) as f64 / spans as f64
        };
        let dh = sb - sa;
        let (pa, da, aa) = frame(sa);
        let (pb, db, ab) = frame(sb);
        // The quintic Bézier with the given ends and end derivatives (in the angle).
        let p1 = pa + da * (dh / 5.0);
        let p2 = p1 + (p1 - pa) + aa * (dh * dh / 20.0);
        let p4 = pb - db * (dh / 5.0);
        let p3 = p4 + (p4 - pb) + ab * (dh * dh / 20.0);
        if i == 0 {
            points.push(pa);
        }
        points.extend([p1, p2, p3, p4, pb]);
        if i + 1 < spans {
            knots.extend([t0 + sb; 5]);
        }
    }
    knots.extend([t0 + total; 6]);
    // The exact ends: the start point itself, and the helix point after the turns.
    let start = start_point;
    let end = frame(total).0;
    points[0] = start;
    let last = points.len() - 1;
    points[last] = end;
    let curve = cw_nurbs::NurbsCurve::create_non_rational(&points, 5, &knots, false)
        .map_err(|_| BRepError::internal("helix curve construction failed"))?;
    let curve = Curve3D::Nurbs(curve);

    let mut topo = Topology::new();
    topo.add_body();
    let v_start = topo.add_vertex(start);
    let v_end = topo.add_vertex(end);
    let extent = curve_extent(&curve);
    topo.add_edge(curve, v_start, v_end)
        .or_internal("the vertices were just added")?;
    Ok(BRepBody::from_topology(topo, extent))
}

// ---------------------------------------------------------------------------
// exact extents

/// The exact axis-aligned extent of a bounded curve over its parameter range: the end
/// points plus every interior point where a coordinate's derivative vanishes. The
/// range is cut into small intervals; an interval whose ends disagree in the sign of
/// a coordinate's derivative holds an extreme of that coordinate, found by bisection
/// to the parameter's resolution. An unbounded curve, or one that cannot be
/// evaluated, gives the empty box.
pub(crate) fn curve_extent(curve: &Curve3D) -> BoundingBox3 {
    use cw_math::eval::CurveEvaluator;
    let range = curve.parameter_range();
    if !range.start.is_finite() || !range.end.is_finite() {
        return BoundingBox3::EMPTY;
    }
    let (a, b) = (range.start, range.end);
    let mut points: Vec<Point3> = Vec::new();
    let eval = |t: f64| curve.evaluate(t.clamp(a, b), 1).ok();
    let (Some(da), Some(db)) = (eval(a), eval(b)) else {
        return BoundingBox3::EMPTY;
    };
    points.push(da.point);
    points.push(db.point);
    if let Curve3D::Line(_) = curve {
        return BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    }
    // Enough intervals that no coordinate turns twice within one: 64 per unit of
    // parameter-per-radian scale is far finer than any curve this layer builds, with
    // a floor of 256 and per-knot-span sampling for NURBS.
    let pieces = match curve {
        Curve3D::Nurbs(n) => (n.knots().len().saturating_sub(1)).max(1) * 16,
        _ => 256,
    }
    .max(256);
    let coord = |v: Vector3, k: usize| match k {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    };
    let mut prev_t = a;
    let mut prev = da;
    for i in 1..=pieces {
        let t = if i == pieces {
            b
        } else {
            a + (b - a) * i as f64 / pieces as f64
        };
        let Some(cur) = eval(t) else {
            continue;
        };
        for k in 0..3 {
            let (fa, fb) = (coord(prev.d1, k), coord(cur.d1, k));
            if fa == 0.0 {
                points.push(prev.point);
            }
            if fa * fb < 0.0 {
                let (mut lo, mut hi) = (prev_t, t);
                let mut flo = fa;
                for _ in 0..80 {
                    let mid = 0.5 * (lo + hi);
                    if mid <= lo || mid >= hi {
                        break;
                    }
                    let Some(dm) = eval(mid) else { break };
                    let fm = coord(dm.d1, k);
                    if (fm < 0.0) == (flo < 0.0) {
                        lo = mid;
                        flo = fm;
                    } else {
                        hi = mid;
                    }
                }
                if let Some(d) = eval(0.5 * (lo + hi)) {
                    points.push(d.point);
                }
            }
        }
        prev_t = t;
        prev = cur;
    }
    BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY)
}

// ---------------------------------------------------------------------------
// plane section (§8 `planeIntersection`)

/// The plane section of §8 `planeIntersection`: the section curves of `body`
/// with `plane`, as a wire body (free edges, no faces). The kernel slices the
/// body with a planar disk centred on the plane point nearest the centre of the
/// body's box and as wide as the box's whole diagonal, so the disk always covers
/// the body's cross-section and the result is the section by the infinite plane.
///
/// Per face, in the body's face order: a planar face crossing the plane is cut
/// along the line where the two planes meet — the crossings of its loop edges
/// with the section plane, sorted along that line and paired into consecutive
/// segments; a planar face lying in the plane contributes its boundary edges; a
/// curved face contributes the surface-intersection curves. A section edge
/// already produced by an earlier face is not repeated. Every edge runs along
/// `plane normal × outward face normal`, so the section loops run
/// counter-clockwise about the plane normal around the material.
///
/// Contact is judged at the global point tolerance, strictly: on the recorded
/// unit box the plane x = −9e−11 still sections the face at x = 0 while
/// x = −1e−10 is separated.
///
/// # Errors
/// A validation failure for `body` (code 3) for a body with no geometry at all
/// and for `plane` when its normal has zero length; an internal error (code 2)
/// when the section has no edges — a plane separated from the body or touching
/// it only at a point (the recorded separated-plane case).
pub fn plane_intersection(body: &BRepBody, plane: &Plane) -> Result<BRepBody, BRepError> {
    use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
    if body.faces().is_empty() && body.edges().is_empty() {
        return Err(BRepError::validation("body"));
    }
    let n = plane.normal();
    if n.is_zero_length() {
        return Err(BRepError::validation("plane"));
    }
    let n = n / n.length();
    // The body's extent along the unit normal, relative to the plane origin: a
    // plane at or beyond the global point tolerance from it is separated.
    let bbox = body.bounding_box();
    if !bbox.is_empty() {
        let support = 0.5
            * ((bbox.max.x - bbox.min.x).abs() * n.x.abs()
                + (bbox.max.y - bbox.min.y).abs() * n.y.abs()
                + (bbox.max.z - bbox.min.z).abs() * n.z.abs());
        let mid = (bbox.center() - plane.origin()).dot(n);
        let distance = (mid.abs() - support).max(0.0);
        if distance >= POINT_EQUALITY_TOL {
            return Err(BRepError::internal("the plane does not section the body"));
        }
    }
    let mut topo = Topology::new();
    // The wire body owns the free edges; it has no lumps, but the body must
    // exist (the topology's first body is the one a `BRepBody` refers to).
    topo.add_body();
    let mut extent = BoundingBox3::EMPTY;
    let mut emitted: Vec<(Point3, Point3, Point3)> = Vec::new();
    let mut emit = |topo: &mut Topology, curve: Curve3D| -> Result<(), BRepError> {
        let (start, end) = curve_endpoints(&curve)?;
        let Some(mid) = curve_midpoint(&curve) else {
            return Ok(());
        };
        let same = |p: Point3, q: Point3| p.distance_to(q) <= KERNEL_POINT_TOL;
        if emitted.iter().any(|&(s, e, m)| {
            same(m, mid) && ((same(s, start) && same(e, end)) || (same(s, end) && same(e, start)))
        }) {
            return Ok(());
        }
        emitted.push((start, end, mid));
        extent.combine(&curve_extent(&curve));
        add_curve_edge(topo, &curve)
    };
    for face_id in body.faces() {
        let Some(face) = body.face(face_id) else {
            continue;
        };
        let face_edges = || -> Vec<(Curve3D, bool)> {
            let mut out = Vec::new();
            for &loop_id in &face.loops {
                let Some(loop_rec) = body.topology().loop_(loop_id) else {
                    continue;
                };
                for &coedge_id in &loop_rec.coedges {
                    let Some(coedge) = body.topology().coedge(coedge_id) else {
                        continue;
                    };
                    let Some(edge) = body.topology().edge(coedge.edge) else {
                        continue;
                    };
                    if let Some(curve) = &edge.curve {
                        out.push((curve.clone(), coedge.forward));
                    }
                }
            }
            out
        };
        match &face.surface {
            Surface::Plane(face_plane) => {
                let m = face_plane.unit_normal();
                let Some(line) = plane.intersect_with_plane(face_plane) else {
                    // Parallel: a face lying in the plane gives its boundary,
                    // each edge run so the loop turns counter-clockwise about the
                    // section normal.
                    if (face_plane.origin() - plane.origin()).dot(n).abs() < POINT_EQUALITY_TOL {
                        let along = m.dot(n) > 0.0;
                        for (curve, forward) in face_edges() {
                            let curve = if forward == along {
                                curve
                            } else {
                                reverse_curve(&curve)?
                            };
                            emit(&mut topo, curve)?;
                        }
                    }
                    continue;
                };
                let dir = n.cross(m);
                // The loop edges' crossings with the section plane, projected
                // onto the section line's parameter.
                let mut params: Vec<(f64, Point3)> = Vec::new();
                for (curve, _) in face_edges() {
                    for &p in plane.intersect_with_curve(&curve).as_slice() {
                        let t = (p - line.origin()).dot(dir);
                        params.push((t, p));
                    }
                }
                params.sort_by(|a, b| a.0.total_cmp(&b.0));
                params.dedup_by(|a, b| a.1.distance_to(b.1) <= KERNEL_POINT_TOL);
                // Pair consecutive crossings into segments that run along `dir`.
                for pair in params.chunks(2) {
                    let [a, b] = pair else { continue };
                    if a.1.distance_to(b.1) <= KERNEL_POINT_TOL {
                        continue;
                    }
                    let segment = Line3D::create_proper(a.1, b.1)
                        .map_err(|_| BRepError::internal("section segment"))?;
                    emit(&mut topo, Curve3D::Line(segment))?;
                }
            }
            surface => {
                // A curved face: the surface-intersection curves.
                let Ok(hits) = plane.intersect_with_surface(surface) else {
                    continue;
                };
                for hit in hits.as_slice() {
                    let cw_geom::SurfaceIntersection::Curve(curve) = hit else {
                        // A tangency point: not an edge.
                        continue;
                    };
                    if curve_endpoints(curve).is_err() {
                        continue;
                    }
                    // Orient along n × outward normal at the curve's midpoint.
                    let range = curve.parameter_range();
                    let mid = 0.5 * (range.start + range.end);
                    let mut oriented = curve.clone();
                    if let Ok(d) = curve.evaluate(mid, 1)
                        && let Ok(m) = surface.normal_at_point(d.point)
                        && d.d1.dot(n.cross(m)) < 0.0
                    {
                        oriented = reverse_curve(curve)?;
                    }
                    emit(&mut topo, oriented)?;
                }
            }
        }
    }
    if topo.parts().edges.is_empty() {
        return Err(BRepError::internal("the plane does not section the body"));
    }
    Ok(BRepBody::from_topology(topo, extent))
}

/// The same point set traced the other way: a line swaps its ends, circles,
/// ellipses and their arcs flip their normal (the angles mirror), a NURBS curve
/// reverses its control polygon.
fn reverse_curve(curve: &Curve3D) -> Result<Curve3D, BRepError> {
    let failed = || BRepError::internal("curve reversal failed");
    Ok(match curve {
        Curve3D::Line(l) => Curve3D::Line(Line3D::create_proper(l.end_point(), l.start_point())?),
        Curve3D::Circle(c) => {
            let (center, normal, radius) = c.get_data();
            Curve3D::Circle(Circle3D::create_proper(center, -normal, radius)?)
        }
        Curve3D::Arc(a) => {
            let (center, normal, reference, radius, start, end) = a.get_data();
            Curve3D::Arc(cw_geom::Arc3D::create_proper(
                center, -normal, reference, radius, -end, -start,
            )?)
        }
        Curve3D::Ellipse(e) => {
            let (center, normal, major, a, b) = e.get_data();
            Curve3D::Ellipse(Ellipse3D::create_proper(center, -normal, major, a, b)?)
        }
        Curve3D::EllipticalArc(e) => {
            let (center, normal, major, a, b, start, end) = e.get_data();
            Curve3D::EllipticalArc(cw_geom::EllipticalArc3D::create_proper(
                center, -normal, major, a, b, -end, -start,
            )?)
        }
        Curve3D::Nurbs(nc) => {
            let mut r = nc.clone();
            r.reverse();
            Curve3D::Nurbs(r)
        }
        _ => return Err(failed()),
    })
}

/// One edge from a curve: its parameter-range ends become its end vertices (a
/// closed curve carries one vertex at both ends, the topology's own rule for
/// closed edge geometry, and an end meeting an earlier edge's end shares its
/// vertex).
fn add_curve_edge(topo: &mut Topology, curve: &Curve3D) -> Result<(), BRepError> {
    let (start, end) = curve_endpoints(curve)?;
    let v_start = shared_vertex_at(topo, start);
    let v_end = if points_equal(start, end) {
        v_start
    } else {
        shared_vertex_at(topo, end)
    };
    topo.add_edge(curve.clone(), v_start, v_end)
        .map_err(|_| BRepError::internal("section edge"))?;
    Ok(())
}

/// The vertex at `point`: an existing one closer than the modelling
/// resolution (two such vertices would be duplicates of each other), or a new
/// one.
fn shared_vertex_at(topo: &mut Topology, point: Point3) -> cw_topology::VertexId {
    let resolution = cw_topology::validity::RESOLUTION;
    let existing = topo
        .parts()
        .vertices
        .iter()
        .position(|v| v.point.distance_squared_to(point) < resolution * resolution);
    match existing {
        Some(index) => cw_topology::VertexId::new(index as u32),
        None => topo.add_vertex(point),
    }
}

// ---------------------------------------------------------------------------
// createFaceFromPlanarWires (§8)
// ---------------------------------------------------------------------------

/// One closed planar wire collected from the input bodies, in loop order.
struct PlanarWire {
    /// The edge curves in loop order, each with the co-edge direction it gets
    /// when the loop is walked (`true` = along the curve's own start→end).
    edges: Vec<(Curve3D, bool)>,
    /// The wire's points in loop order (3D); the closing duplicate removed.
    points: Vec<Point3>,
    /// The same points projected onto the shared plane (2D, loop order).
    plane_points: Vec<(f64, f64)>,
}

/// The closed wire of each input body (§8 `createFaceFromPlanarWires`), in input
/// order. Each body must hold exactly one connected wire, and that wire must be a
/// single closed loop — every one of its junctions has degree two. An open chain,
/// a branch or a second wire in the body is the kernel's code-3 refusal; a body
/// without edges fails validation on `wireBodies`. Ends within the kernel point
/// tolerance are one junction.
fn collect_planar_wires(bodies: &[BRepBody]) -> Result<Vec<PlanarWire>, BRepError> {
    let not_one_closed_wire =
        || BRepError::validation_message("a wire body does not hold exactly one closed wire");
    let mut wires = Vec::new();
    for body in bodies {
        let mut edge_list: Vec<(Curve3D, Point3, Point3)> = Vec::new();
        let mut positions: Vec<Point3> = Vec::new();
        let mut parent: Vec<usize> = Vec::new();
        let mut adjacency: Vec<Vec<usize>> = Vec::new();
        for &edge_id in &body.edges() {
            let Some(edge) = body.edge(edge_id) else {
                continue;
            };
            // a degenerate edge has no curve to join into a wire
            let Some(curve) = edge.curve.clone() else {
                continue;
            };
            let s = body
                .vertex(edge.start)
                .map(|v| v.point)
                .ok_or_else(|| BRepError::internal("wire edge vertex"))?;
            let e = body
                .vertex(edge.end)
                .map(|v| v.point)
                .ok_or_else(|| BRepError::internal("wire edge vertex"))?;
            let si = position_index(&mut positions, &mut parent, &mut adjacency, s);
            let ei = position_index(&mut positions, &mut parent, &mut adjacency, e);
            adjacency[si].push(edge_list.len());
            adjacency[ei].push(edge_list.len());
            edge_list.push((curve, s, e));
        }
        if edge_list.is_empty() {
            return Err(BRepError::validation("wireBodies"));
        }
        for (_, s, e) in &edge_list {
            let ra = find_root(&mut parent, position_of(&positions, *s)?);
            let rb = find_root(&mut parent, position_of(&positions, *e)?);
            if ra != rb {
                parent[rb] = ra;
            }
        }
        let roots = edge_list
            .iter()
            .map(|(_, s, _)| Ok(find_root(&mut parent, position_of(&positions, *s)?)))
            .collect::<Result<HashSet<usize>, BRepError>>()?;
        if roots.len() != 1 {
            return Err(not_one_closed_wire());
        }
        for (_, s, e) in &edge_list {
            if adjacency[position_of(&positions, *s)?].len() != 2
                || adjacency[position_of(&positions, *e)?].len() != 2
            {
                return Err(not_one_closed_wire());
            }
        }
        // Walk the loop: start at the first edge and leave each edge at the
        // junction the walk arrives at; the co-edge direction records whether
        // the walk runs the edge forwards or backwards.
        let mut used = vec![false; edge_list.len()];
        used[0] = true;
        let mut ordered: Vec<(usize, bool)> = vec![(0, true)];
        let mut cur = position_of(&positions, edge_list[0].2)?;
        while let Some(e) = adjacency[cur].iter().copied().find(|&e| !used[e]) {
            used[e] = true;
            let (s, t) = (edge_list[e].1, edge_list[e].2);
            if position_of(&positions, s)? == cur {
                ordered.push((e, true));
                cur = position_of(&positions, t)?;
            } else {
                ordered.push((e, false));
                cur = position_of(&positions, s)?;
            }
        }
        if ordered.len() != edge_list.len() {
            return Err(not_one_closed_wire());
        }
        // Sample the loop in walk order: each edge's polyline, reversed when the
        // walk runs the edge backwards, junction duplicates removed, the closing
        // duplicate removed at the end.
        let mut edges: Vec<(Curve3D, bool)> = Vec::with_capacity(ordered.len());
        let mut points: Vec<Point3> = Vec::new();
        for (ei, forward) in &ordered {
            let curve = &edge_list[*ei].0;
            edges.push((curve.clone(), *forward));
            let mut seg = curve_polyline(curve, POLYLINE_SAMPLES);
            if seg.is_empty() {
                continue;
            }
            if !*forward {
                seg.reverse();
            }
            if points
                .last()
                .is_some_and(|last| last.distance_to(seg[0]) <= KERNEL_POINT_TOL)
            {
                seg.remove(0);
            }
            points.extend(seg);
        }
        if points.len() > 1
            && points[0].distance_to(*points.last().or_internal("non-empty")?) <= KERNEL_POINT_TOL
        {
            points.pop();
        }
        if points.len() < 3 {
            return Err(BRepError::validation_message("a wire has no plane"));
        }
        wires.push(PlanarWire {
            edges,
            points,
            plane_points: Vec::new(),
        });
    }
    Ok(wires)
}

/// The local index of the junction position `p`, creating it when absent
/// (positions within the kernel point tolerance are the one junction).
fn position_index(
    positions: &mut Vec<Point3>,
    parent: &mut Vec<usize>,
    adjacency: &mut Vec<Vec<usize>>,
    p: Point3,
) -> usize {
    if let Some(i) = positions
        .iter()
        .position(|&q| q.distance_to(p) <= KERNEL_POINT_TOL)
    {
        return i;
    }
    let i = positions.len();
    positions.push(p);
    parent.push(i);
    adjacency.push(Vec::new());
    i
}

/// The local index of `p` among the junction positions registered with the
/// wire's edges (every position an edge carries is registered by
/// [`position_index`]).
fn position_of(positions: &[Point3], p: Point3) -> Result<usize, BRepError> {
    positions
        .iter()
        .position(|&q| q.distance_to(p) <= KERNEL_POINT_TOL)
        .or_internal("the edge's junction position was registered")
}

/// The plane of one closed wire: its centroid and its unit normal by Newell's
/// method, oriented so the wire runs counter-clockwise about it. `None` when the
/// wire encloses no area (a collinear chain) or a sample lies farther than the
/// kernel point tolerance from that plane (a non-planar wire).
fn wire_plane(points: &[Point3]) -> Option<(Point3, Vector3)> {
    let n = points.len();
    let mut normal = Vector3::ZERO;
    let mut sum = Vector3::ZERO;
    for i in 0..n {
        let p = points[i];
        let q = points[(i + 1) % n];
        normal += Vector3::new(
            (p.y - q.y) * (p.z + q.z),
            (p.z - q.z) * (p.x + q.x),
            (p.x - q.x) * (p.y + q.y),
        );
        sum += Vector3::new(p.x, p.y, p.z);
    }
    let normal = normal.try_normalized()?;
    let c = sum / n as f64;
    let origin = Point3::new(c.x, c.y, c.z);
    if points
        .iter()
        .any(|&p| (p - origin).dot(normal).abs() > KERNEL_POINT_TOL)
    {
        return None;
    }
    Some((origin, normal))
}

/// The temporary sheet body of §8 `createFaceFromPlanarWires`: the input wire
/// bodies' closed planar wires, nested wires alternating filled regions and
/// holes, one face per filled region — a filled island inside a hole becomes
/// another face (§16.1a). The recorded concentric pair (radii 2 and 1) gives
/// one face with two loops and area 3π; the recorded triple (radii 1, 2, 3)
/// gives the radius-one disk first, then the annulus of inner radius 2 and
/// outer radius 3 (area 5π), the annulus listing the inner loop first
/// (§16.1a).
///
/// Every face lies on the first wire's plane, with that wire's normal (the one
/// about which it runs counter-clockwise). The loops are taken in input order and
/// grouped into faces by containment. Face order: descending nesting depth of the
/// face's outer wire, then input order — the rule that reproduces the recorded
/// (3, 2, 1) and (3, 1, 2) outcomes. Within a face the hole loops come first, in
/// input order, and the outer loop last (recorded).
///
/// The result is a sheet — one lump with one open shell (§7.2) — and every face
/// is double-sided. The extent is the exact extent of the wires' curves.
///
/// # Errors
/// A validation failure for `wireBodies` (code 3) for an empty list or a body
/// without edges. The kernel's refusals, each code 3 naming no parameter, in
/// order: a body that does not hold exactly one closed, unbranched wire; a wire
/// with no plane (collinear or non-planar beyond the kernel point tolerance);
/// wires that are not coplanar (normals not parallel within the tolerance, or
/// plane offset beyond it); a wire that crosses or touches itself; two wires that
/// cross or touch each other (the recorded centre separations 1 and 2).
pub fn build_face_from_planar_wires(wire_bodies: &[BRepBody]) -> Result<BRepBody, BRepError> {
    if wire_bodies.is_empty() {
        return Err(BRepError::validation("wireBodies"));
    }
    let mut wires = collect_planar_wires(wire_bodies)?;
    let mut planes: Vec<(Point3, Vector3)> = Vec::with_capacity(wires.len());
    for wire in &wires {
        planes.push(
            wire_plane(&wire.points)
                .ok_or_else(|| BRepError::validation_message("a wire has no plane"))?,
        );
    }
    let (origin, normal) = planes[0];
    for &(o, n) in &planes[1..] {
        let parallel = (n.dot(normal).abs() - 1.0).abs() <= KERNEL_POINT_TOL;
        if !parallel || (o - origin).dot(normal).abs() > KERNEL_POINT_TOL {
            return Err(BRepError::validation_message("the wires are not coplanar"));
        }
    }
    for wire in &wires {
        let curves: Vec<Curve3D> = wire.edges.iter().map(|(c, _)| c.clone()).collect();
        let ends: Vec<(Point3, Point3)> = curves
            .iter()
            .map(curve_endpoints)
            .collect::<Result<Vec<_>, _>>()?;
        if curves_self_intersect(&curves, &ends) {
            return Err(BRepError::validation_message("a wire crosses itself"));
        }
    }
    // Any contact between two wires — a crossing or a touch — is refused.
    for i in 0..wires.len() {
        for j in i + 1..wires.len() {
            let touching = wires[i].edges.iter().any(|(a, _)| {
                wires[j]
                    .edges
                    .iter()
                    .any(|(b, _)| !pair_contacts(a, b).is_empty())
            });
            if touching {
                return Err(BRepError::validation_message("two wires touch"));
            }
        }
    }
    // The 2D frame of the plane: the seed choice keeps the cross product
    // away from degenerate (the helix frame's rule).
    let seed = if normal.x.abs() < 0.9 {
        Vector3::X
    } else {
        Vector3::Y
    };
    let u = seed.cross(normal).normalized();
    let v = normal.cross(u);
    for wire in &mut wires {
        wire.plane_points = wire
            .points
            .iter()
            .map(|&p| {
                let d = p - origin;
                (d.dot(u), d.dot(v))
            })
            .collect();
    }
    // Nesting: the wires are disjoint, so each pair is nested or separate.
    // The containers of a wire form a chain; its depth is the container count
    // and its parent the innermost container.
    let n = wires.len();
    let mut depth = vec![0usize; n];
    let mut containers: Vec<Vec<usize>> = vec![Vec::new(); n];
    for i in 0..n {
        for j in 0..n {
            if i != j && point_in_polygon_2d(wires[i].plane_points[0], &wires[j].plane_points) {
                depth[i] += 1;
                containers[i].push(j);
            }
        }
    }
    let mut parent: Vec<Option<usize>> = vec![None; n];
    for i in 0..n {
        parent[i] = containers[i].iter().max_by_key(|&&j| depth[j]).copied();
    }
    // One face per even-depth wire (a filled region): outer wire = the wire,
    // holes = its direct children. Order: descending depth, then input.
    let mut face_order: Vec<usize> = (0..n).filter(|&i| depth[i] % 2 == 0).collect();
    face_order.sort_by(|&a, &b| depth[b].cmp(&depth[a]).then(a.cmp(&b)));
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).or_internal("the body was just added")?;
    // A sheet is an open shell (§7.2).
    let shell = topo
        .add_shell(lump, false)
        .or_internal("the lump was just added")?;
    if !finite_point(origin) || !finite_vector(normal) {
        return Err(BRepError::internal("sheet plane"));
    }
    let plane = Plane::create(origin, normal).map_err(|_| BRepError::internal("sheet plane"))?;
    let mut faces: Vec<FaceId> = Vec::with_capacity(face_order.len());
    let mut extent = BoundingBox3::EMPTY;
    for &i in &face_order {
        let face = topo
            .add_face(Surface::Plane(plane), shell)
            .map_err(|_| BRepError::internal("sheet face"))?;
        faces.push(face);
        // The holes first, then the outer loop (recorded: the annulus lists
        // the inner loop first).
        let holes: Vec<usize> = (0..n).filter(|&j| parent[j] == Some(i)).collect();
        for &wire_idx in holes.iter().chain(std::iter::once(&i)) {
            let want = if wire_idx == i {
                LoopType::Outer
            } else {
                LoopType::Hole
            };
            let loop_id = topo
                .add_loop(face)
                .map_err(|_| BRepError::internal("sheet loop"))?;
            let mut verts: Vec<(Point3, VertexId)> = Vec::new();
            for (curve, forward) in &wires[wire_idx].edges {
                let (start, end) =
                    curve_endpoints(curve).map_err(|_| BRepError::internal("sheet wire curve"))?;
                let v_start = vertex_at(&mut verts, &mut topo, start);
                let v_end = vertex_at(&mut verts, &mut topo, end);
                let edge = topo
                    .add_edge(curve.clone(), v_start, v_end)
                    .map_err(|_| BRepError::internal("sheet wire edge"))?;
                topo.add_coedge(edge, loop_id, *forward)
                    .map_err(|_| BRepError::internal("sheet coedge"))?;
                extent.combine(&curve_extent(curve));
            }
            if cw_topology::loops::loop_type(&topo, loop_id) != want {
                // Run the wire the other way round.
                let parts = topo.parts_mut();
                let coedges = &mut parts.loops[loop_id.index() as usize].coedges;
                coedges.reverse();
                for &c in coedges.iter() {
                    let coedge = &mut parts.coedges[c.index() as usize];
                    coedge.forward = !coedge.forward;
                }
                topo.rebuild_index();
            }
        }
    }
    let mut out = BRepBody::from_topology(topo, extent);
    for face in faces {
        out.mark_double_sided(face);
    }
    Ok(out)
}

/// The vertex at `p`, creating it when the wire does not carry it yet (the
/// loop's consecutive edges share their junction positions).
fn vertex_at(verts: &mut Vec<(Point3, VertexId)>, topo: &mut Topology, p: Point3) -> VertexId {
    if let Some(&(_, vid)) = verts
        .iter()
        .find(|&&(q, _)| q.distance_to(p) <= KERNEL_POINT_TOL)
    {
        return vid;
    }
    let vid = topo.add_vertex(p);
    verts.push((p, vid));
    vid
}

/// One section of a ruled surface: its curves in chain order, each running
/// along the chain, and whether the chain closes on itself.
struct Section {
    curves: Vec<Curve3D>,
    closed: bool,
}

impl Section {
    /// The chain's vertices: the start of every curve, then the end of the
    /// last one for an open chain.
    fn vertices(&self) -> Result<Vec<Point3>, BRepError> {
        let mut out = Vec::with_capacity(self.curves.len() + 1);
        for c in &self.curves {
            out.push(curve_endpoints(c)?.0);
        }
        if !self.closed {
            let last = self.curves.last().or_internal("a section has curves")?;
            out.push(curve_endpoints(last)?.1);
        }
        Ok(out)
    }

    /// The chain run the other way.
    fn reversed(&self) -> Result<Section, BRepError> {
        let curves = self
            .curves
            .iter()
            .rev()
            .map(reverse_curve)
            .collect::<Result<_, _>>()?;
        Ok(Section {
            curves,
            closed: self.closed,
        })
    }
}

/// The length of a curve over its whole range.
fn curve_length(curve: &Curve3D) -> Result<f64, BRepError> {
    use cw_math::eval::CurveEvaluator;
    let r = curve.parameter_range();
    curve
        .length_between(r.start, r.end)
        .map_err(|_| BRepError::internal("ruled engine: curve length"))
}

/// The section a wire body holds: its edges ordered into one chain (each
/// curve turned to run along it), open or closed. The chain follows the
/// direction of the body's first edge.
///
/// # Errors
/// An internal error (code 2) for a body with faces (not a wire); a
/// validation failure naming `param` (code 3) for a wire seen through an
/// occurrence or one without edges; a kernel failure (code 3) for edges that
/// branch or do not form one connected chain.
fn wire_section(body: &BRepBody, param: &str) -> Result<Section, BRepError> {
    if !body.faces().is_empty() {
        return Err(BRepError::internal(format!("`{param}` is not a wire")));
    }
    if body.assembly_transform() != Matrix4::IDENTITY {
        return Err(BRepError::validation(param));
    }
    let edges: Vec<(VertexId, VertexId, Curve3D)> = body
        .edges()
        .iter()
        .filter_map(|&id| body.edge(id))
        .filter_map(|e| e.curve.clone().map(|c| (e.start, e.end, c)))
        .collect();
    if edges.is_empty() {
        return Err(BRepError::validation(param));
    }
    let not_a_chain = || {
        BRepError::validation_message("ruled surface failed: a section is not one unbranched chain")
    };
    let mut uses: HashMap<VertexId, usize> = HashMap::new();
    for (s, e, _) in &edges {
        *uses.entry(*s).or_default() += 1;
        *uses.entry(*e).or_default() += 1;
    }
    if uses.values().any(|&n| n > 2) {
        return Err(not_a_chain());
    }
    // Grow the chain from the first edge in both directions.
    let mut used = vec![false; edges.len()];
    used[0] = true;
    let mut chain: std::collections::VecDeque<(usize, bool)> = std::collections::VecDeque::new();
    chain.push_back((0, true));
    let (mut head, mut tail) = (edges[0].0, edges[0].1);
    while tail != head {
        let Some(k) =
            (0..edges.len()).find(|&k| !used[k] && (edges[k].0 == tail || edges[k].1 == tail))
        else {
            break;
        };
        used[k] = true;
        let forward = edges[k].0 == tail;
        tail = if forward { edges[k].1 } else { edges[k].0 };
        chain.push_back((k, forward));
    }
    if tail != head {
        while let Some(k) =
            (0..edges.len()).find(|&k| !used[k] && (edges[k].0 == head || edges[k].1 == head))
        {
            used[k] = true;
            let forward = edges[k].1 == head;
            head = if forward { edges[k].0 } else { edges[k].1 };
            chain.push_front((k, forward));
        }
    }
    if used.iter().any(|u| !u) {
        return Err(not_a_chain());
    }
    let curves = chain
        .iter()
        .map(|&(k, forward)| {
            if forward {
                Ok(edges[k].2.clone())
            } else {
                reverse_curve(&edges[k].2)
            }
        })
        .collect::<Result<_, _>>()?;
    Ok(Section {
        curves,
        closed: head == tail,
    })
}

/// The area vector of a closed chain (half the sum of `pᵢ × pᵢ₊₁` over
/// points sampled along it): its direction is the chain's winding axis.
fn chain_area_vector(section: &Section) -> Result<Vector3, BRepError> {
    use cw_math::eval::CurveEvaluator;
    let mut pts: Vec<Point3> = Vec::new();
    for c in &section.curves {
        let r = c.parameter_range();
        for k in 0..16 {
            let t = r.start + (r.end - r.start) * (k as f64 / 16.0);
            pts.push(
                c.point_at(t)
                    .map_err(|_| BRepError::internal("ruled engine: curve evaluation"))?,
            );
        }
    }
    let mut acc = Vector3::new(0.0, 0.0, 0.0);
    let o = pts[0];
    for i in 0..pts.len() {
        acc += (pts[i] - o).cross(pts[(i + 1) % pts.len()] - o);
    }
    Ok(acc * 0.5)
}

/// Turns the second section so the rulings twist least: an open chain runs
/// the way that makes its end rulings shorter; a closed chain winds the same
/// way as the first and starts at its vertex nearest the first's start.
fn align_sections(a: &Section, b: Section) -> Result<Section, BRepError> {
    let va = a.vertices()?;
    if !a.closed {
        let vb = b.vertices()?;
        let (a0, a1) = (va[0], va[va.len() - 1]);
        let (b0, b1) = (vb[0], vb[vb.len() - 1]);
        let same = a0.distance_to(b0) + a1.distance_to(b1);
        let swapped = a0.distance_to(b1) + a1.distance_to(b0);
        return if swapped < same { b.reversed() } else { Ok(b) };
    }
    let b = if chain_area_vector(a)?.dot(chain_area_vector(&b)?) < 0.0 {
        b.reversed()?
    } else {
        b
    };
    let vb = b.vertices()?;
    let start = (0..vb.len())
        .min_by(|&i, &j| {
            va[0]
                .distance_to(vb[i])
                .partial_cmp(&va[0].distance_to(vb[j]))
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .unwrap_or(0);
    let mut curves = b.curves;
    curves.rotate_left(start);
    Ok(Section {
        curves,
        closed: true,
    })
}

/// The cumulative arc-length fractions at a section's curve joints, from 0
/// to 1 (one more entry than curves).
fn joint_fractions(section: &Section) -> Result<(Vec<f64>, Vec<f64>), BRepError> {
    let lengths: Vec<f64> = section
        .curves
        .iter()
        .map(curve_length)
        .collect::<Result<_, _>>()?;
    if lengths.iter().any(|&l| l <= KERNEL_POINT_TOL) {
        return Err(BRepError::validation_message(
            "ruled surface failed: a section edge has no length",
        ));
    }
    let total: f64 = lengths.iter().sum();
    let mut fractions = vec![0.0];
    let mut acc = 0.0;
    for l in &lengths {
        acc += l;
        fractions.push(acc / total);
    }
    *fractions.last_mut().or_internal("non-empty")? = 1.0;
    Ok((fractions, lengths))
}

/// The interior joints of `many` that no joint of `few` is matched to: the
/// order-preserving matching of `few`'s interior joints to `many`'s that
/// moves the fractions least (dynamic programming over both lists).
fn unmatched_joints(few: &[f64], many: &[f64]) -> Vec<f64> {
    let (k, m) = (few.len(), many.len());
    // cost[i][j]: the best matching of the first i of `few` into the first j
    // of `many`.
    let mut cost = vec![vec![f64::INFINITY; m + 1]; k + 1];
    for row in cost[0].iter_mut() {
        *row = 0.0;
    }
    for i in 1..=k {
        for j in i..=m {
            let skip = cost[i][j - 1];
            let take = cost[i - 1][j - 1] + (few[i - 1] - many[j - 1]).abs();
            cost[i][j] = skip.min(take);
        }
    }
    let mut matched = vec![false; m];
    let (mut i, mut j) = (k, m);
    while i > 0 {
        if cost[i][j] == cost[i][j - 1] && j > i {
            j -= 1;
        } else {
            matched[j - 1] = true;
            i -= 1;
            j -= 1;
        }
    }
    many.iter()
        .zip(&matched)
        .filter(|(_, m)| !**m)
        .map(|(&f, _)| f)
        .collect()
}

/// Splits a section's curves at the given chain fractions (by arc length).
/// A line splits into lines; any other curve into pieces of its NURBS form.
fn split_section(section: &Section, at: &[f64]) -> Result<Section, BRepError> {
    use cw_math::eval::CurveEvaluator;
    let (fractions, lengths) = joint_fractions(section)?;
    let total: f64 = lengths.iter().sum();
    let mut curves = Vec::new();
    for (ci, curve) in section.curves.iter().enumerate() {
        let (f0, f1) = (fractions[ci], fractions[ci + 1]);
        let inside: Vec<f64> = at
            .iter()
            .copied()
            .filter(|&f| f > f0 && f < f1)
            .map(|f| (f - f0) * total)
            .collect();
        if inside.is_empty() {
            curves.push(curve.clone());
            continue;
        }
        if let Curve3D::Line(line) = curve {
            let (a, b) = (line.start_point(), line.end_point());
            let mut points = vec![a];
            points.extend(inside.iter().map(|&s| a + (b - a) * (s / lengths[ci])));
            points.push(b);
            for w in points.windows(2) {
                curves.push(Curve3D::Line(Line3D::create_proper(w[0], w[1])?));
            }
            continue;
        }
        let nurbs = curve.as_nurbs_curve()?.to_clamped();
        let start = nurbs.parameter_range().start;
        let mut params = Vec::with_capacity(inside.len());
        for &s in &inside {
            params.push(
                nurbs
                    .parameter_at_length(start, s)
                    .map_err(|_| BRepError::internal("ruled engine: arc-length split"))?,
            );
        }
        let mut rest = nurbs;
        for t in params {
            let (before, after) = rest
                .split_at(t)
                .map_err(|_| BRepError::internal("ruled engine: curve split"))?;
            curves.push(Curve3D::Nurbs(before));
            rest = after;
        }
        curves.push(Curve3D::Nurbs(rest));
    }
    Ok(Section {
        curves,
        closed: section.closed,
    })
}

/// A curve's NURBS form, clamped, over the parameter range [0, 1].
fn unit_nurbs(curve: &Curve3D) -> Result<cw_nurbs::NurbsCurve3, BRepError> {
    let failed = |_| BRepError::internal("ruled engine: NURBS form");
    let d = curve.as_nurbs_curve()?.to_clamped().get_data();
    let (k0, k1) = (d.knots[0], d.knots[d.knots.len() - 1]);
    let knots: Vec<f64> = d
        .knots
        .iter()
        .map(|&k| {
            if k == k0 {
                0.0
            } else if k == k1 {
                1.0
            } else {
                (k - k0) / (k1 - k0)
            }
        })
        .collect();
    if d.is_rational {
        cw_nurbs::NurbsCurve3::create_rational(
            &d.control_points,
            d.degree,
            &knots,
            &d.weights,
            false,
        )
        .map_err(failed)
    } else {
        cw_nurbs::NurbsCurve3::create_non_rational(&d.control_points, d.degree, &knots, false)
            .map_err(failed)
    }
}

/// The distinct interior knots of a clamped curve with their multiplicities.
fn interior_knots(curve: &cw_nurbs::NurbsCurve3) -> Vec<(f64, usize)> {
    let knots = curve.knots();
    let p = curve.degree();
    let mut out: Vec<(f64, usize)> = Vec::new();
    for &k in &knots[p + 1..knots.len() - p - 1] {
        match out.last_mut() {
            Some((v, m)) if (*v - k).abs() <= 1e-12 => *m += 1,
            _ => out.push((k, 1)),
        }
    }
    out
}

/// Two curves made compatible — the same degree and knot vector over
/// [0, 1] — without changing their geometry.
fn compatible_pair(
    a: &Curve3D,
    b: &Curve3D,
) -> Result<(cw_nurbs::NurbsCurve3, cw_nurbs::NurbsCurve3), BRepError> {
    let failed = |_| BRepError::internal("ruled engine: compatible sections");
    let mut a = unit_nurbs(a)?;
    let mut b = unit_nurbs(b)?;
    if a.degree() < b.degree() {
        a.elevate_degree(b.degree() - a.degree());
    } else if b.degree() < a.degree() {
        b.elevate_degree(a.degree() - b.degree());
    }
    for _ in 0..2 {
        let (ka, kb) = (interior_knots(&a), interior_knots(&b));
        for &(v, m) in &ka {
            let have = kb
                .iter()
                .find(|(w, _)| (w - v).abs() <= 1e-12)
                .map_or(0, |&(_, n)| n);
            if m > have {
                b.insert_knot(v, m - have).map_err(failed)?;
            }
        }
        std::mem::swap(&mut a, &mut b);
    }
    // Snap the knot values together (inserted knots may differ by rounding).
    let knots = a.knots().to_vec();
    let d = b.get_data();
    if d.knots.len() != knots.len() || d.control_points.len() != a.control_point_count() {
        return Err(BRepError::internal("ruled engine: incompatible sections"));
    }
    let b = if d.is_rational {
        cw_nurbs::NurbsCurve3::create_rational(
            &d.control_points,
            d.degree,
            &knots,
            &d.weights,
            false,
        )
    } else {
        cw_nurbs::NurbsCurve3::create_non_rational(&d.control_points, d.degree, &knots, false)
    }
    .map_err(failed)?;
    Ok((a, b))
}

/// The ruled surface between two section curves: degree 1 across, the
/// sections' common NURBS form along. When the two curves are each a whole
/// closed section (`seam`), their matching end rows and parallel end tangents
/// make the surface periodic along the sections, so the seam ruling can bound
/// the face on both sides.
fn ruled_patch(a: &Curve3D, b: &Curve3D, seam: bool) -> Result<Surface, BRepError> {
    let failed = |_| BRepError::internal("ruled engine: ruled surface");
    let (na, nb) = compatible_pair(a, b)?;
    let degree = na.degree();
    let m = na.control_point_count();
    let wa = na.weights().unwrap_or_else(|| vec![1.0; m]);
    let wb = nb.weights().unwrap_or_else(|| vec![1.0; m]);
    let rational = na.is_rational() || nb.is_rational();
    // A closed section gives matching end rows with parallel end tangents, from which the
    // surface detects its periodicity; the clamped form serves both cases.
    let rows: Vec<usize> = (0..m).collect();
    let knots = na.knots().to_vec();
    let properties = if seam {
        cw_nurbs::NurbsSurfaceProperties::PERIODIC
    } else {
        cw_nurbs::NurbsSurfaceProperties::OPEN
    };
    let mut points = Vec::with_capacity(2 * rows.len());
    let mut weights = Vec::with_capacity(if rational { 2 * rows.len() } else { 0 });
    for &i in &rows {
        points.push(na.control_points()[i]);
        points.push(nb.control_points()[i]);
        if rational {
            weights.push(wa[i]);
            weights.push(wb[i]);
        }
    }
    // A rational patch carries the Rational flag in both directions.
    let flag = if rational {
        cw_nurbs::NurbsSurfaceProperties::RATIONAL
    } else {
        cw_nurbs::NurbsSurfaceProperties::NONE
    };
    let surface = cw_nurbs::NurbsSurface::create(
        degree,
        1,
        rows.len(),
        2,
        &points,
        &knots,
        &[0.0, 0.0, 1.0, 1.0],
        &weights,
        properties | flag,
        cw_nurbs::NurbsSurfaceProperties::OPEN | flag,
    )
    .map_err(failed)?;
    Ok(Surface::Nurbs(surface))
}

/// §8 `createRuledSurface(sectionOne, sectionTwo)`: the ruled sheet between
/// two wires, each taken as its whole chain of edges. The two chains are
/// turned to twist least (see [`align_sections`]); when their edge counts
/// differ, the chain with fewer edges is split, by arc-length proportion, at
/// the points matching the other chain's joints, so no edge is dropped. Each
/// pair of matched curves becomes one face — the ruled surface between them
/// — bounded by the two curves and the two straight rulings joining their
/// ends. Curved sections are ruled the same way; two closed sections give a
/// closed band whose seam ruling bounds its face on both sides. The sheet is
/// one open shell in one lump.
///
/// # Errors
/// A validation failure naming the section (code 3) for a section seen
/// through an occurrence or without edges; an internal error (code 2) for a
/// section that is not a wire; a kernel failure (code 3) when a section
/// branches or is not connected, when one section is closed and the other
/// open, or when a section edge has no length.
pub fn ruled_surface(
    section_one: &BRepBody,
    section_two: &BRepBody,
) -> Result<BRepBody, BRepError> {
    let a = wire_section(section_one, "sectionOne")?;
    let b = wire_section(section_two, "sectionTwo")?;
    if a.closed != b.closed {
        return Err(BRepError::validation_message(
            "ruled surface failed: one section is closed and the other open",
        ));
    }
    let b = align_sections(&a, b)?;
    let (fa, _) = joint_fractions(&a)?;
    let (fb, _) = joint_fractions(&b)?;
    let interior = |f: &[f64]| f[1..f.len() - 1].to_vec();
    let (a, b) = match a.curves.len().cmp(&b.curves.len()) {
        std::cmp::Ordering::Equal => (a, b),
        std::cmp::Ordering::Less => {
            let at = unmatched_joints(&interior(&fa), &interior(&fb));
            (split_section(&a, &at)?, b)
        }
        std::cmp::Ordering::Greater => {
            let at = unmatched_joints(&interior(&fb), &interior(&fa));
            let b = split_section(&b, &at)?;
            (a, b)
        }
    };
    if a.curves.len() != b.curves.len() {
        return Err(BRepError::internal("ruled engine: unmatched sections"));
    }

    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo
        .add_lump(body)
        .map_err(|_| BRepError::internal("ruled lump"))?;
    // A sheet is an open shell (§7.2).
    let shell = topo
        .add_shell(lump, false)
        .map_err(|_| BRepError::internal("ruled shell"))?;
    let mut verts: Vec<(Point3, VertexId)> = Vec::new();
    // The rulings, shared by the faces on either side.
    let mut rulings: HashMap<(u32, u32), EdgeId> = HashMap::new();
    let mut add_ruling = |topo: &mut Topology,
                          verts: &mut Vec<(Point3, VertexId)>,
                          loop_id: LoopId,
                          from: Point3,
                          to: Point3|
     -> Result<(), BRepError> {
        let va = vertex_at(verts, topo, from);
        let vb = vertex_at(verts, topo, to);
        if va == vb {
            return Ok(()); // the sections meet here: no ruling
        }
        let key = (va.index().min(vb.index()), va.index().max(vb.index()));
        let (edge, forward) = match rulings.get(&key) {
            Some(&edge) => (
                edge,
                topo.edge(edge).or_internal("the edge exists")?.start == va,
            ),
            None => {
                let pa = topo.parts().vertices[va.index() as usize].point;
                let pb = topo.parts().vertices[vb.index() as usize].point;
                let edge = topo
                    .add_edge(Curve3D::Line(Line3D::create_proper(pa, pb)?), va, vb)
                    .map_err(|_| BRepError::internal("ruled edge"))?;
                rulings.insert(key, edge);
                (edge, true)
            }
        };
        topo.add_coedge(edge, loop_id, forward)
            .map_err(|_| BRepError::internal("ruled coedge"))?;
        Ok(())
    };
    // A closed section of one curve: the face closes on itself across the
    // seam ruling.
    let seam = a.closed && a.curves.len() == 1;
    for (ca, cb) in a.curves.iter().zip(&b.curves) {
        let surface = match (ca, cb) {
            (Curve3D::Line(la), Curve3D::Line(lb)) => {
                // The bilinear patch: U along the first section, V along the
                // ruling; U-major control points.
                let points = [
                    la.start_point(),
                    lb.start_point(),
                    la.end_point(),
                    lb.end_point(),
                ];
                let knots = [0.0, 0.0, 1.0, 1.0];
                Surface::Nurbs(
                    cw_nurbs::NurbsSurface::create(
                        1,
                        1,
                        2,
                        2,
                        &points,
                        &knots,
                        &knots,
                        &[],
                        cw_nurbs::NurbsSurfaceProperties::OPEN,
                        cw_nurbs::NurbsSurfaceProperties::OPEN,
                    )
                    .map_err(|_| BRepError::internal("ruled surface"))?,
                )
            }
            _ => ruled_patch(ca, cb, seam)?,
        };
        let face = topo
            .add_face(surface, shell)
            .map_err(|_| BRepError::internal("ruled face"))?;
        let loop_id = topo
            .add_loop(face)
            .map_err(|_| BRepError::internal("ruled loop"))?;
        let (a0, a1) = curve_endpoints(ca)?;
        let (b0, b1) = curve_endpoints(cb)?;
        // The boundary walk: along the first section, across the end ruling,
        // back along the second section, across the start ruling.
        let va0 = vertex_at(&mut verts, &mut topo, a0);
        let va1 = vertex_at(&mut verts, &mut topo, a1);
        let edge_a = topo
            .add_edge(ca.clone(), va0, va1)
            .map_err(|_| BRepError::internal("ruled edge"))?;
        topo.add_coedge(edge_a, loop_id, true)
            .map_err(|_| BRepError::internal("ruled coedge"))?;
        add_ruling(&mut topo, &mut verts, loop_id, a1, b1)?;
        let vb0 = vertex_at(&mut verts, &mut topo, b0);
        let vb1 = vertex_at(&mut verts, &mut topo, b1);
        let edge_b = topo
            .add_edge(cb.clone(), vb0, vb1)
            .map_err(|_| BRepError::internal("ruled edge"))?;
        topo.add_coedge(edge_b, loop_id, false)
            .map_err(|_| BRepError::internal("ruled coedge"))?;
        add_ruling(&mut topo, &mut verts, loop_id, b0, a0)?;
    }
    let extent = crate::extent::topology_extent(&topo, &|_| false);
    Ok(BRepBody::from_topology(topo, extent))
}

// ---------------------------------------------------------------------------
// imprintOverlapBodies (§8)
// ---------------------------------------------------------------------------

/// One split cell of an imprinted face: its loops (the outer boundary first)
/// as oriented 3D point lists, and a point inside it.
struct SplitCell {
    loops: Vec<Vec<Point3>>,
    rep: Point3,
}

/// True when the faces `f` and `g` lie on one surface within `tol`: every
/// vertex of each is within `tol` of the other's plane. Either facing counts.
fn coincident_planes(f: &OperandFace, g: &OperandFace, tol: f64) -> bool {
    let near = |a: &OperandFace, b: &OperandFace| {
        a.loops
            .iter()
            .flat_map(|l| l.poly.iter())
            .all(|&p| b.plane.distance_to(p) <= tol)
    };
    near(f, g) && near(g, f)
}

/// True when `p`, projected onto `face`'s plane, is inside the face.
fn face_covers(face: &OperandFace, p: Point3) -> bool {
    face.contains2d(face.to2d(p))
}

/// The cells of one operand face split along the boundaries of its
/// coincident partner faces: the arrangement of the face's loops with every
/// partner loop edge, each cell inside the face kept with its holes. A face
/// without partners is its own single cell.
fn imprint_face(
    face: &OperandFace,
    partners: &[&OperandFace],
) -> Result<Vec<SplitCell>, BRepError> {
    let rings: Vec<Vec<(f64, f64)>> = face.loops.iter().map(|l| l.pts.clone()).collect();
    let mut extra: Vec<Seg2> = Vec::new();
    for g in partners {
        for l in &g.loops {
            let n = l.poly.len();
            for i in 0..n {
                extra.push((face.to2d(l.poly[i]), face.to2d(l.poly[(i + 1) % n])));
            }
        }
    }
    let arr = build_arrangement(face, &rings, &extra, &[]);
    let regions = arrangement_regions(&arr);
    let reps = cell_reps(&arr, &regions)?;
    let mut cells = Vec::new();
    for (ci, cell) in regions.cells.iter().enumerate() {
        if !face.contains2d(reps[ci]) {
            continue; // a cell between the face's boundary and a partner's
        }
        let mut loops: Vec<Vec<Point3>> =
            vec![cell.iter().map(|&i| face.to3d(arr.verts[i])).collect()];
        for hole in &regions.holes[ci] {
            loops.push(hole.iter().map(|&i| face.to3d(arr.verts[i])).collect());
        }
        cells.push(SplitCell {
            loops: orient_loops(&face.plane, loops),
            rep: face.to3d(reps[ci]),
        });
    }
    if cells.is_empty() {
        return Err(BRepError::internal(
            "imprint engine: face produced no cells",
        ));
    }
    Ok(cells)
}

/// The result topology of one imprinted body: the input's lumps and shells
/// (same order, same closed flags), every input face replaced by its split
/// cells, and vertices and edges merged across faces — identical 3D segments
/// become one edge with two co-edges, and a vertex one face gains on a shared
/// boundary is inserted into its neighbour too.
fn imprint_body(
    topo_in: &Topology,
    operand: &Operand,
    split: &[Vec<SplitCell>],
) -> Result<(Topology, Vec<Vec<FaceId>>), BRepError> {
    // The cells as result faces, so shared boundaries get every vertex.
    let mut faces: Vec<ResultFace> = Vec::new();
    for (fi, cells) in split.iter().enumerate() {
        for cell in cells {
            faces.push(ResultFace {
                plane: operand.faces[fi].plane,
                loops: cell.loops.clone(),
            });
        }
    }
    insert_t_vertices(&mut faces);

    let mut topo = Topology::new();
    let body = topo.add_body();
    let mut lump_map: Vec<LumpId> = Vec::with_capacity(topo_in.parts().lumps.len());
    for _ in 0..topo_in.parts().lumps.len() {
        lump_map.push(
            topo.add_lump(body)
                .map_err(|_| BRepError::internal("imprint engine: add_lump"))?,
        );
    }
    let mut shell_map: Vec<ShellId> = Vec::with_capacity(topo_in.parts().shells.len());
    for shell in &topo_in.parts().shells {
        shell_map.push(
            topo.add_shell(lump_map[shell.lump.index() as usize], shell.closed)
                .map_err(|_| BRepError::internal("imprint engine: add_shell"))?,
        );
    }
    let mut edge_map: HashMap<(u32, u32), EdgeId> = HashMap::new();
    let mut face_ids: Vec<Vec<FaceId>> = Vec::with_capacity(split.len());
    let mut next = 0usize;
    for (fi, cells) in split.iter().enumerate() {
        let shell = shell_map[topo_in.parts().faces[fi].shell.index() as usize];
        let mut ids: Vec<FaceId> = Vec::with_capacity(cells.len());
        for _ in cells {
            let face = topo
                .add_face(Surface::Plane(operand.faces[fi].plane), shell)
                .map_err(|_| BRepError::internal("imprint engine: add_face"))?;
            for loop_ in &faces[next].loops {
                let loop_id = topo
                    .add_loop(face)
                    .map_err(|_| BRepError::internal("imprint engine: add_loop"))?;
                let n = loop_.len();
                for i in 0..n {
                    let va = snap_vertex(&mut topo, loop_[i]);
                    let vb = snap_vertex(&mut topo, loop_[(i + 1) % n]);
                    if va == vb {
                        continue; // a zero-length step: the loop repeats a vertex
                    }
                    let key = (va.index().min(vb.index()), va.index().max(vb.index()));
                    let (edge, forward) = match edge_map.get(&key) {
                        Some(&edge) => (
                            edge,
                            topo.edge(edge).or_internal("the edge exists")?.start == va,
                        ),
                        None => {
                            let pa = topo.parts().vertices[va.index() as usize].point;
                            let pb = topo.parts().vertices[vb.index() as usize].point;
                            let curve =
                                Curve3D::Line(Line3D::create_proper(pa, pb).map_err(|_| {
                                    BRepError::internal("imprint engine: zero-length edge")
                                })?);
                            let edge = topo
                                .add_edge(curve, va, vb)
                                .map_err(|_| BRepError::internal("imprint engine: add_edge"))?;
                            edge_map.insert(key, edge);
                            (edge, true)
                        }
                    };
                    topo.add_coedge(edge, loop_id, forward)
                        .map_err(|_| BRepError::internal("imprint engine: add_coedge"))?;
                }
            }
            ids.push(face);
            next += 1;
        }
        face_ids.push(ids);
    }
    Ok((topo, face_ids))
}

/// The line segments of a topology's edges, with their ids: curved edges are
/// skipped (the engine's operands are planar, so the rebuild only makes line
/// edges).
fn edge_segments(topo: &Topology) -> Vec<(EdgeId, Point3, Point3)> {
    topo.parts()
        .edges
        .iter()
        .enumerate()
        .filter_map(|(i, edge)| {
            let Some(Curve3D::Line(_)) = &edge.curve else {
                return None;
            };
            let a = topo.parts().vertices[edge.start.index() as usize].point;
            let b = topo.parts().vertices[edge.end.index() as usize].point;
            Some((EdgeId::new(i as u32), a, b))
        })
        .collect()
}

/// The edges bounding a face of a topology.
fn face_edge_set(topo: &Topology, face: FaceId) -> HashSet<EdgeId> {
    let mut out = HashSet::new();
    for &loop_id in topo.face_loops(face) {
        for &coedge in topo.loop_coedges(loop_id) {
            if let Some(c) = topo.coedge(coedge) {
                out.insert(c.edge);
            }
        }
    }
    out
}

/// The kernel result of `imprintOverlapBodies`: the two result bodies and the
/// four parallel entity arrays (the faces of each body, then the coincident
/// edges of each body).
type ImprintResult = (
    BRepBody,
    BRepBody,
    Vec<FaceId>,
    Vec<FaceId>,
    Vec<EdgeId>,
    Vec<EdgeId>,
);

/// §8 `imprintOverlapBodies(bodyOne, bodyTwo, imprintCoincidentEdges, out
/// resultBodyOne, out resultBodyTwo, out bodyOneOverlappingFaces, out
/// bodyTwoOverlappingFaces, out bodyOneOverlappingEdges, out
/// bodyTwoOverlappingEdges, tolerance = 0.0)`: both bodies are copied (the
/// inputs are never modified) and carry their assembly-context transform
/// into the results. Only coincident faces imprint: two faces on one surface
/// within the tolerance (facing either way) that share area are split along
/// each other's boundaries. A face that merely passes through the other
/// body's volume, or touches it along an edge, is not imprinted.
///
/// The four entity arrays are parallel — index `i` of one array overlaps
/// index `i` of the other. The face arrays hold every shared region once, as
/// the pair of result faces covering it, body one's faces in order on the
/// outside and body two's inside. The edge arrays hold the pairs of result
/// edges that coincide within the tolerance: with `imprintCoincidentEdges`
/// every such pair, without it only the pairs bounding an overlapping face
/// pair. No overlap gives four empty arrays.
///
/// The tolerance is the coincidence tolerance, never below the kernel point
/// tolerance (1e-6 cm): a smaller value, zero, a negative value or NaN uses
/// 1e-6.
///
/// # Errors
/// A kernel failure (code 3) when an operand has no faces to imprint; an
/// engine error (code 2) for an operand outside the planar engine's class.
pub fn imprint_overlap_bodies(
    body_one: &BRepBody,
    body_two: &BRepBody,
    imprint_coincident_edges: bool,
    tolerance: f64,
) -> Result<ImprintResult, BRepError> {
    let ptol = if tolerance.is_finite() && tolerance > KERNEL_POINT_TOL {
        tolerance
    } else {
        KERNEL_POINT_TOL
    };
    let mut one = copy_body(body_one);
    transform_body(&mut one, &body_one.assembly_transform())?;
    let mut two = copy_body(body_two);
    transform_body(&mut two, &body_two.assembly_transform())?;
    if one.topology().parts().faces.is_empty() || two.topology().parts().faces.is_empty() {
        return Err(BRepError::validation_message(
            "imprint failed: an operand has no faces to imprint",
        ));
    }
    let x = extract_operand(&one)?;
    let y = extract_operand(&two)?;

    // The coincident face pairs, and each face's partners.
    let mut partners_one: Vec<Vec<&OperandFace>> = vec![Vec::new(); x.faces.len()];
    let mut partners_two: Vec<Vec<&OperandFace>> = vec![Vec::new(); y.faces.len()];
    let mut coincident: Vec<(usize, usize)> = Vec::new();
    for (i, f) in x.faces.iter().enumerate() {
        for (j, g) in y.faces.iter().enumerate() {
            if coincident_planes(f, g, ptol) {
                partners_one[i].push(g);
                partners_two[j].push(f);
                coincident.push((i, j));
            }
        }
    }
    let split_one: Vec<Vec<SplitCell>> = x
        .faces
        .iter()
        .zip(&partners_one)
        .map(|(f, p)| imprint_face(f, p))
        .collect::<Result<_, _>>()?;
    let split_two: Vec<Vec<SplitCell>> = y
        .faces
        .iter()
        .zip(&partners_two)
        .map(|(f, p)| imprint_face(f, p))
        .collect::<Result<_, _>>()?;
    let (topo_one, ids_one) = imprint_body(one.topology(), &x, &split_one)?;
    let (topo_two, ids_two) = imprint_body(two.topology(), &y, &split_two)?;

    // One entry per shared region: a cell of body one's face inside the
    // partner, paired with the partner's cell that covers the same point.
    let mut faces_one: Vec<FaceId> = Vec::new();
    let mut faces_two: Vec<FaceId> = Vec::new();
    for &(i, j) in &coincident {
        let g = &y.faces[j];
        for (ci, cell) in split_one[i].iter().enumerate() {
            if !face_covers(g, cell.rep) {
                continue;
            }
            let q = g.to2d(cell.rep);
            let partner = split_two[j].iter().position(|c2| {
                let rings: Vec<Vec<(f64, f64)>> = c2
                    .loops
                    .iter()
                    .map(|l| l.iter().map(|&p| g.to2d(p)).collect())
                    .collect();
                point_in_polygon_2d(q, &rings[0])
                    && !rings[1..].iter().any(|h| point_in_polygon_2d(q, h))
            });
            if let Some(cj) = partner {
                faces_one.push(ids_one[i][ci]);
                faces_two.push(ids_two[j][cj]);
            }
        }
    }

    // The coincident edge pairs; without the flag, only those bounding an
    // overlapping face pair.
    let pair_edges: Vec<(HashSet<EdgeId>, HashSet<EdgeId>)> = faces_one
        .iter()
        .zip(&faces_two)
        .map(|(&a, &b)| (face_edge_set(&topo_one, a), face_edge_set(&topo_two, b)))
        .collect();
    let mut edges_one: Vec<EdgeId> = Vec::new();
    let mut edges_two: Vec<EdgeId> = Vec::new();
    let segs_two = edge_segments(&topo_two);
    for (id1, a1, b1) in edge_segments(&topo_one) {
        for &(id2, a2, b2) in &segs_two {
            let fwd = a1.distance_to(a2) <= ptol && b1.distance_to(b2) <= ptol;
            let rev = a1.distance_to(b2) <= ptol && b1.distance_to(a2) <= ptol;
            if !(fwd || rev) {
                continue;
            }
            if !imprint_coincident_edges
                && !pair_edges
                    .iter()
                    .any(|(e1, e2)| e1.contains(&id1) && e2.contains(&id2))
            {
                continue;
            }
            edges_one.push(id1);
            edges_two.push(id2);
        }
    }

    let result_one = BRepBody::from_topology(topo_one, one.bounding_box());
    let result_two = BRepBody::from_topology(topo_two, two.bounding_box());
    Ok((
        result_one, result_two, faces_one, faces_two, edges_one, edges_two,
    ))
}

// ---------------------------------------------------------------------------
// helpers

/// The source→copy maps of one kernel copy: vertices and edges keyed by their source
/// index, so a vertex or edge referenced twice (a seam) is copied once.
#[derive(Default)]
struct CopyMap {
    vertices: HashMap<usize, VertexId>,
    edges: HashMap<usize, EdgeId>,
}

/// The copy-failure message (§15.2, `Body copy failed`). The code the layer raises it
/// with is the internal-validation code (2): the kernel produced no body.
fn copy_failed() -> BRepError {
    BRepError::internal("Body copy failed")
}

/// Copies the vertex `vertex` into `out` under `map`, returning the new id. A dangling
/// source vertex copies as the origin (the kernel copy fails later on the chain check).
fn copy_vertex(
    src: &Topology,
    vertex: VertexId,
    out: &mut Topology,
    map: &mut CopyMap,
) -> VertexId {
    if let Some(&id) = map.vertices.get(&(vertex.index() as usize)) {
        return id;
    }
    let point = src
        .vertex(vertex)
        .map(|v| v.point)
        .unwrap_or(Point3::ORIGIN);
    let id = out.add_vertex(point);
    out.parts_mut().vertices[id.index() as usize].tolerance =
        src.vertex(vertex).and_then(|v| v.tolerance);
    map.vertices.insert(vertex.index() as usize, id);
    id
}

/// Copies the edge `edge` (curve + both end vertices, reusing `map`) into `out`. A
/// dangling source edge copies nothing; the caller decides when that fails.
fn copy_one_edge(
    src: &Topology,
    edge: EdgeId,
    out: &mut Topology,
    map: &mut CopyMap,
) -> Option<EdgeId> {
    if let Some(&id) = map.edges.get(&(edge.index() as usize)) {
        return Some(id);
    }
    let edge_rec = src.edge(edge)?;
    let start = copy_vertex(src, edge_rec.start, out, map);
    let end = copy_vertex(src, edge_rec.end, out, map);
    let new_edge = out.add_edge_like(edge_rec, start, end).ok()?;
    map.edges.insert(edge.index() as usize, new_edge);
    Some(new_edge)
}

/// Copies the co-edge chains of `loops` into `out` under `face`, keeping the co-edge
/// order and directions. Returns false when any loop or co-edge dangles.
fn copy_loop_chain(
    src: &Topology,
    loops: &[LoopId],
    out: &mut Topology,
    face: FaceId,
    map: &mut CopyMap,
) -> bool {
    for loop_id in loops {
        let Some(loop_rec) = src.loop_(*loop_id) else {
            return false;
        };
        let coedges = loop_rec.coedges.clone();
        let Ok(new_loop) = out.add_loop(face) else {
            return false;
        };
        for coedge in &coedges {
            let Some(coedge_rec) = src.coedge(*coedge) else {
                return false;
            };
            let Some(new_edge) = copy_one_edge(src, coedge_rec.edge, out, map) else {
                return false;
            };
            if out
                .add_coedge(new_edge, new_loop, coedge_rec.forward)
                .is_err()
            {
                return false;
            }
        }
    }
    true
}

/// Wraps a finished topology into a temporary body with its exact extent (the extremes
/// of its edge curves and of its faces within their trims).
fn finish(topo: Topology) -> BRepBody {
    let extent = crate::extent::topology_extent(&topo, &|_| false);
    BRepBody::from_topology(topo, extent)
}

// ---------------------------------------------------------------------------
// silhouette curves (§8 createSilhouetteCurves) and the projected body outline
// (§8 createProjectedBodyOutline)

/// The kernel silhouette tolerance `resabs`. A view direction of length L with
/// `1e-12 < L ≤ resabs` (inclusive) passes the API check and fails the kernel silhouette
/// tolerance check (§8, §17 #30).
const SILHOUETTE_KERNEL_MIN_LENGTH: f64 = 1e-6;

/// The parallel-view silhouette of one face (§8 `createSilhouetteCurves`): the
/// curves on the face where the surface normal is at right angles to the view. The
/// face is checked first, then the kernel silhouette tolerance (the API's gTol check
/// is the manager's).
///
/// Per surface:
/// - a plane has no silhouette, whatever the view (an edge-on plane included);
/// - a cylinder, cone, elliptical cylinder or elliptical cone gives the generator
///   lines where its normal is at right angles to the view, trimmed to the face's
///   axial range and running along the surface axis — none when the view has less
///   than the kernel point tolerance left across the axis (a view along the axis),
///   one when the two lines graze within 1e-10 rad. The line on the side of
///   `axis × view` comes first, then its opposite;
/// - a sphere gives the great circle at right angles to the view;
/// - a torus gives its two silhouette loops: viewed along the axis the circles of
///   radius major + minor and major − minor in the centre plane; viewed across the
///   axis the top and bottom circles plus the two tube circles facing the view; any
///   other view the two closed curves where the tube normal turns perpendicular to
///   the view, as quintic NURBS within 1e-9 cm of the exact locus;
/// - a NURBS surface gives the traced locus as curves through its points.
///
/// Pieces shorter than the kernel point tolerance are dropped. When
/// `returnCoincident` is false, curves that lie on the face's own edges are dropped
/// (§8).
pub fn silhouette_curves(
    body: &BRepBody,
    face_id: FaceId,
    view_direction: Vector3,
    return_coincident: bool,
) -> Result<Vec<Curve3D>, BRepError> {
    if body.face(face_id).is_none() {
        return Err(BRepError::validation("face"));
    }
    if view_direction.length() <= SILHOUETTE_KERNEL_MIN_LENGTH {
        return Err(BRepError::validation_message(
            "the view direction is within the kernel silhouette tolerance",
        ));
    }
    let v = view_direction.normalized();
    silhouette_curves_inner(body, face_id, v, return_coincident, false)
}

/// The silhouette computation on a unit view direction, without the kernel checks.
/// With `outline` set (the projected-outline path) the faces seen edge-on — a plane
/// parallel to the view, a cylinder or cone viewed along its axis — contribute their
/// boundary edges, which bound the body's projected shadow.
fn silhouette_curves_inner(
    body: &BRepBody,
    face_id: FaceId,
    v: Vector3,
    return_coincident: bool,
    outline: bool,
) -> Result<Vec<Curve3D>, BRepError> {
    let Some(face) = body.face(face_id) else {
        return Err(BRepError::validation("face"));
    };
    let mut curves = match &face.surface {
        Surface::Plane(p) => {
            if outline && p.unit_normal().dot(v).abs() <= VECTOR_EQUALITY_TOL {
                face_edge_curves(body, face_id)
            } else {
                Vec::new()
            }
        }
        Surface::Cylinder(c) => {
            let (origin, axis, radius) = c.get_data();
            let axis = axis.normalized();
            let (m, y) = ruled_frame(axis);
            ruled_silhouette(
                body, face_id, v, outline, origin, axis, m, y, radius, radius, 0.0,
            )
        }
        Surface::Cone(c) => {
            let (origin, axis, radius, half_angle) = c.get_data();
            let axis = axis.normalized();
            let (m, y) = ruled_frame(axis);
            let k = half_angle.tan() / radius;
            ruled_silhouette(
                body, face_id, v, outline, origin, axis, m, y, radius, radius, k,
            )
        }
        Surface::EllipticalCylinder(c) => {
            let (origin, axis, major_dir, major, minor) = c.get_data();
            let axis = axis.normalized();
            let m = major_dir.normalized();
            let y = axis.cross(m).normalized();
            ruled_silhouette(
                body, face_id, v, outline, origin, axis, m, y, major, minor, 0.0,
            )
        }
        Surface::EllipticalCone(c) => {
            let (origin, axis, major_dir, major, minor, half_angle) = c.get_data();
            let axis = axis.normalized();
            let m = major_dir.normalized();
            let y = axis.cross(m).normalized();
            let k = half_angle.tan() / major;
            ruled_silhouette(
                body, face_id, v, outline, origin, axis, m, y, major, minor, k,
            )
        }
        Surface::Sphere(s) => {
            // The great circle at right angles to the view, trimmed only by the
            // face: the crate's sphere faces carry no loops, so it comes back whole.
            vec![Curve3D::Circle(Circle3D::create_proper(
                s.origin(),
                v,
                s.radius(),
            )?)]
        }
        Surface::Torus(t) => torus_silhouette(t, v)?,
        surface => surface_silhouette_traced(surface, v)?,
    };
    curves.retain(|c| {
        use cw_math::eval::CurveEvaluator;
        let r = c.parameter_range();
        c.length_between(r.start, r.end)
            .is_ok_and(|len| len > KERNEL_POINT_TOL)
    });
    if !return_coincident {
        let edges = face_edge_curves(body, face_id);
        curves.retain(|c| !curve_coincident_with_edges(c, &edges));
    }
    Ok(curves)
}

/// A unit frame (m, y) across a unit axis, right-handed with the axis.
fn ruled_frame(axis: Vector3) -> (Vector3, Vector3) {
    let seed = if axis.x.abs() < 0.9 {
        Vector3::X
    } else {
        Vector3::Y
    };
    let m = (seed - axis * seed.dot(axis)).normalized();
    (m, axis.cross(m))
}

/// The silhouette generator lines of a cylinder or cone, circular or elliptical:
/// the surface `origin + t·axis + (1 + k·t)(A cos θ m + B sin θ y)`. Its normal
/// along the generator at angle θ is `B cos θ m + A sin θ y − k·A·B axis`, so the
/// silhouette generators solve `P cos θ + Q sin θ = R` with `P = B(m·v)`,
/// `Q = A(y·v)`, `R = k·A·B(axis·v)`. The lines span the face's axial range and
/// run along the axis; the one on the `axis × v` side comes first.
#[allow(clippy::too_many_arguments)]
fn ruled_silhouette(
    body: &BRepBody,
    face_id: FaceId,
    v: Vector3,
    outline: bool,
    origin: Point3,
    axis: Vector3,
    m: Vector3,
    y: Vector3,
    a: f64,
    b: f64,
    k: f64,
) -> Vec<Curve3D> {
    let v_perp = v - axis * v.dot(axis);
    if v_perp.length() < KERNEL_POINT_TOL {
        // A view along the axis: no silhouette line. The outline path takes the
        // face's boundary (the end curves bound the shadow).
        return if outline {
            face_edge_curves(body, face_id)
        } else {
            Vec::new()
        };
    }
    let Some((t_min, t_max)) = face_axial_range(body, face_id, origin, axis) else {
        return Vec::new();
    };
    let p = b * m.dot(v);
    let q = a * y.dot(v);
    let r = k * a * b * axis.dot(v);
    let rho = p.hypot(q);
    if rho <= f64::MIN_POSITIVE {
        return Vec::new();
    }
    let c = r / rho;
    if c.abs() > 1.0 {
        return Vec::new();
    }
    let theta0 = q.atan2(p);
    let spread = c.acos();
    let mut thetas = vec![theta0 + spread];
    if spread > 1e-10 && (std::f64::consts::PI - spread) > 1e-10 {
        thetas.push(theta0 - spread);
    }
    let point = |theta: f64, t: f64| {
        let s = 1.0 + k * t;
        origin + axis * t + (m * (a * theta.cos()) + y * (b * theta.sin())) * s
    };
    // The line on the `axis × v` side first.
    let side = axis.cross(v_perp);
    thetas.sort_by(|&t1, &t2| {
        let d1 = (point(t1, t_min) - origin).dot(side);
        let d2 = (point(t2, t_min) - origin).dot(side);
        d2.total_cmp(&d1)
    });
    thetas
        .into_iter()
        .filter_map(|theta| {
            Line3D::create_proper(point(theta, t_min), point(theta, t_max))
                .ok()
                .map(Curve3D::Line)
        })
        .collect()
}

/// The silhouette of a whole torus. With unit axis `a`, tube centre
/// `C(φ) = O + R·d(φ)` and tube normal `cos ψ·d(φ) + sin ψ·a`, the normal is at
/// right angles to `v` where `cos ψ (d·v) + sin ψ (a·v) = 0`.
fn torus_silhouette(t: &Torus, v: Vector3) -> Result<Vec<Curve3D>, BRepError> {
    let (origin, axis, major, minor) = t.get_data();
    let a = axis.normalized();
    let v_perp = v - a * v.dot(a);
    let av = v.dot(a);
    if v_perp.length() < KERNEL_POINT_TOL {
        // Along the axis: ψ = 0 and π for every φ — the outer and inner equators.
        let mut out = vec![Curve3D::Circle(Circle3D::create_proper(
            origin,
            a,
            major + minor,
        )?)];
        if major - minor > KERNEL_POINT_TOL {
            out.push(Curve3D::Circle(Circle3D::create_proper(
                origin,
                a,
                major - minor,
            )?));
        }
        return Ok(out);
    }
    if av.abs() < KERNEL_POINT_TOL {
        // Across the axis: ψ = ±π/2 for every φ — the top and bottom circles —
        // plus the whole tube circles where d ⟂ v.
        let e = v_perp.normalized();
        let side = a.cross(e);
        let mut out = vec![
            Curve3D::Circle(Circle3D::create_proper(origin + a * minor, a, major)?),
            Curve3D::Circle(Circle3D::create_proper(origin - a * minor, a, major)?),
        ];
        for sign in [1.0, -1.0] {
            out.push(Curve3D::Circle(Circle3D::create_proper(
                origin + side * (sign * major),
                e,
                minor,
            )?));
        }
        return Ok(out);
    }
    // The general view: two closed loops ψ₁(φ) = atan(−(d·v)/(a·v)) and ψ₁ + π.
    let (e1, e2) = ruled_frame(a);
    let mut out = Vec::with_capacity(2);
    for branch in [0.0, std::f64::consts::PI] {
        let f = |phi: f64| -> Point3 {
            let d = e1 * phi.cos() + e2 * phi.sin();
            let psi = (-(d.dot(v)) / av).atan() + branch;
            origin + d * (major + minor * psi.cos()) + a * (minor * psi.sin())
        };
        out.push(Curve3D::Nurbs(hermite_curve(
            &f,
            0.0,
            std::f64::consts::TAU,
            major + minor,
        )?));
    }
    Ok(out)
}

/// The silhouette locus of a NURBS surface, traced on a grid: along each of the
/// v iso-lines the roots of `normal·view` in u are found by bisection, and the
/// roots chain from one iso-line to the next into curves (a root starts a new
/// curve where no root of the previous line lies within a grid step). Each chain
/// of at least two points becomes a degree-1 curve through its points.
fn surface_silhouette_traced(surface: &Surface, view: Vector3) -> Result<Vec<Curve3D>, BRepError> {
    use cw_math::Point2;
    use cw_math::eval::SurfaceEvaluator;
    const GRID: usize = 64;
    let ur = surface.u_range();
    let vr = surface.v_range();
    if !ur.start.is_finite() || !ur.end.is_finite() || !vr.start.is_finite() || !vr.end.is_finite()
    {
        return Ok(Vec::new());
    }
    let g = |u: f64, w: f64| -> Option<f64> {
        surface
            .normal_at_parameter(Point2::new(u, w))
            .ok()
            .map(|n| n.dot(view))
    };
    let du = (ur.end - ur.start) / GRID as f64;
    let mut chains: Vec<Vec<(f64, Point3)>> = Vec::new();
    let mut open: Vec<usize> = Vec::new();
    for j in 0..=GRID {
        let w = vr.start + (vr.end - vr.start) * j as f64 / GRID as f64;
        let mut roots: Vec<f64> = Vec::new();
        for i in 0..GRID {
            let (u0, u1) = (ur.start + du * i as f64, ur.start + du * (i + 1) as f64);
            let (Some(g0), Some(g1)) = (g(u0, w), g(u1, w)) else {
                continue;
            };
            if g0 == 0.0 {
                roots.push(u0);
                continue;
            }
            if g0 * g1 < 0.0 {
                let (mut lo, mut hi, mut glo) = (u0, u1, g0);
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    let Some(gm) = g(mid, w) else { break };
                    if (gm < 0.0) == (glo < 0.0) {
                        lo = mid;
                        glo = gm;
                    } else {
                        hi = mid;
                    }
                }
                roots.push(0.5 * (lo + hi));
            }
        }
        let mut next_open = Vec::new();
        for u in roots {
            let Ok(p) = surface.point_at(Point2::new(u, w)) else {
                continue;
            };
            let near = open
                .iter()
                .copied()
                .filter(|&c| chains[c].last().is_some_and(|l| (l.0 - u).abs() <= du))
                .min_by(|&c1, &c2| {
                    let d1 = chains[c1].last().map_or(f64::INFINITY, |l| (l.0 - u).abs());
                    let d2 = chains[c2].last().map_or(f64::INFINITY, |l| (l.0 - u).abs());
                    d1.total_cmp(&d2)
                });
            match near {
                Some(c) if !next_open.contains(&c) => {
                    chains[c].push((u, p));
                    next_open.push(c);
                }
                _ => {
                    chains.push(vec![(u, p)]);
                    next_open.push(chains.len() - 1);
                }
            }
        }
        open = next_open;
    }
    let mut out = Vec::new();
    for chain in chains {
        if chain.len() < 2 {
            continue;
        }
        let points: Vec<Point3> = chain.iter().map(|(_, p)| *p).collect();
        if let Ok(curve) = cw_nurbs::convert::polyline(&points) {
            out.push(Curve3D::Nurbs(curve));
        }
    }
    Ok(out)
}

/// The largest distance (cm) of a fitted silhouette from the exact one.
const HERMITE_DEVIATION: f64 = 1e-9;
/// The most times a span of a fitted silhouette is halved.
const HERMITE_MOST_HALVINGS: u32 = 24;

/// A quintic NURBS through the parametric curve `f` over `[t0, t1]`: each piece
/// matches `f`'s position and first two derivatives (by central differences) at its
/// ends. `scale` is the curve's size, which sets the piece count for a deviation
/// within 1e-9 cm.
fn hermite_curve(
    f: &dyn Fn(f64) -> Point3,
    t0: f64,
    t1: f64,
    scale: f64,
) -> Result<cw_nurbs::NurbsCurve<Point3>, BRepError> {
    let total = t1 - t0;
    let spans = helix_span_count(total, scale.max(1.0) * 4.0).max(8);
    let even = total / spans as f64;
    let h = 1e-4 * total.abs().max(1.0);
    let derivs = |t: f64, h: f64| -> (Point3, Vector3, Vector3) {
        let p = f(t);
        let (pm2, pm1, pp1, pp2) = (f(t - 2.0 * h), f(t - h), f(t + h), f(t + 2.0 * h));
        let d1 = ((pm2 - pp2) + (pp1 - pm1) * 8.0) / (12.0 * h);
        let d2 = ((pp1 - p) + (pm1 - p)) * 16.0 - ((pp2 - p) + (pm2 - p));
        (p, d1, d2 / (12.0 * h * h))
    };
    // The six control points of the piece over a span, and its distance from the curve.
    let piece = |ta: f64, tb: f64| -> ([Point3; 6], f64) {
        let dh = tb - ta;
        let h = h * (dh / even).min(1.0);
        let (pa, da, aa) = derivs(ta, h);
        let (pb, db, ab) = derivs(tb, h);
        let p1 = pa + da * (dh / 5.0);
        let p2 = p1 + (p1 - pa) + aa * (dh * dh / 20.0);
        let p4 = pb - db * (dh / 5.0);
        let p3 = p4 + (p4 - pb) + ab * (dh * dh / 20.0);
        let own = [pa, p1, p2, p3, p4, pb];
        let off = [0.25, 0.5, 0.75]
            .map(|t| {
                let mut c = own;
                for n in (1..6).rev() {
                    for i in 0..n {
                        c[i] = c[i] + (c[i + 1] - c[i]) * t;
                    }
                }
                c[0].distance_to(f(ta + dh * t))
            })
            .into_iter()
            .fold(0.0, f64::max);
        (own, off)
    };
    let mut points: Vec<Point3> = Vec::with_capacity(5 * spans + 1);
    let mut knots: Vec<f64> = Vec::with_capacity(5 * spans + 7);
    knots.extend([t0; 6]);
    // The spans still to do, the next one last. One the curve bends too sharply in (the
    // silhouette of a torus seen almost across its axis turns within a small angle) is
    // halved.
    let mut left: Vec<(f64, f64, u32)> = (0..spans)
        .rev()
        .map(|i| {
            let at = |i: usize| {
                if i == spans {
                    t1
                } else {
                    t0 + total * i as f64 / spans as f64
                }
            };
            (at(i), at(i + 1), 0)
        })
        .collect();
    while let Some((ta, tb, halved)) = left.pop() {
        let (own, off) = piece(ta, tb);
        if off > HERMITE_DEVIATION && halved < HERMITE_MOST_HALVINGS {
            let mid = 0.5 * (ta + tb);
            left.push((mid, tb, halved + 1));
            left.push((ta, mid, halved + 1));
            continue;
        }
        if points.is_empty() {
            points.push(own[0]);
        }
        points.extend(&own[1..]);
        if !left.is_empty() {
            knots.extend([tb; 5]);
        }
    }
    knots.extend([t1; 6]);
    cw_nurbs::NurbsCurve::create_non_rational(&points, 5, &knots, false)
        .map_err(|_| BRepError::internal("silhouette curve construction failed"))
}

/// The axial parameter range of a face against the axis through `origin`: the
/// smallest and largest axial positions of its edges (the height of a rim square to
/// the axis, the extremes of any other curve). `None` when the face carries no edge.
fn face_axial_range(
    body: &BRepBody,
    face_id: FaceId,
    origin: Point3,
    a: Vector3,
) -> Option<(f64, f64)> {
    let mut params: Vec<f64> = Vec::new();
    for curve in face_edge_curves(body, face_id) {
        match curve {
            Curve3D::Line(line) => {
                params.push((line.start_point() - origin).dot(a));
                params.push((line.end_point() - origin).dot(a));
            }
            // A rim square to the axis is at one height.
            Curve3D::Circle(circle) if circle.normal().cross(a).length() <= VECTOR_EQUALITY_TOL => {
                params.push((circle.center() - origin).dot(a));
            }
            curve => params.extend(axial_extremes(&curve, origin, a)),
        }
    }
    // A pointed apex bounds the face too (its degenerate edge carries no curve).
    for v in face_degenerate_vertices(body, face_id) {
        params.push((v - origin).dot(a));
    }
    if params.is_empty() {
        return None;
    }
    let min = params.iter().copied().fold(f64::INFINITY, f64::min);
    let max = params.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    if max - min <= 0.0 {
        None
    } else {
        Some((min, max))
    }
}

/// The lowest and highest heights of a curve along the axis through `origin`: the ends, and
/// where the height turns back between samples.
fn axial_extremes(curve: &Curve3D, origin: Point3, a: Vector3) -> Vec<f64> {
    use cw_math::eval::CurveEvaluator;
    let range = curve.parameter_range();
    if !range.is_bounded() {
        return Vec::new();
    }
    let height = |t: f64| curve.evaluate(t, 0).ok().map(|d| (d.point - origin).dot(a));
    let n = match curve {
        Curve3D::Nurbs(c) => (4 * c.knots().len()).max(64),
        _ => 64,
    };
    let at = |k: usize| range.start + range.length() * k as f64 / n as f64;
    let heights: Vec<f64> = (0..=n).filter_map(|k| height(at(k))).collect();
    if heights.len() != n + 1 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(2);
    for sign in [1.0, -1.0] {
        let Some(k) = (0..=n).max_by(|&i, &j| (sign * heights[i]).total_cmp(&(sign * heights[j])))
        else {
            continue;
        };
        let (mut lo, mut hi) = (at(k.saturating_sub(1)), at((k + 1).min(n)));
        let up = |t: f64| height(t).map_or(f64::NEG_INFINITY, |h| sign * h);
        for _ in 0..80 {
            let (c, d) = (lo + (hi - lo) * 0.382, lo + (hi - lo) * 0.618);
            if up(c) > up(d) {
                hi = d;
            } else {
                lo = c;
            }
        }
        let best = up(0.5 * (lo + hi)).max(sign * heights[k]);
        out.push(sign * best);
    }
    out
}

/// The vertices of a face's degenerate (pole) edges.
fn face_degenerate_vertices(body: &BRepBody, face_id: FaceId) -> Vec<Point3> {
    let mut out = Vec::new();
    let Some(face) = body.face(face_id) else {
        return out;
    };
    let topo = body.topology();
    for &loop_id in &face.loops {
        let Some(loop_rec) = topo.loop_(loop_id) else {
            continue;
        };
        for &coedge_id in &loop_rec.coedges {
            let Some(edge) = topo.coedge(coedge_id).and_then(|c| topo.edge(c.edge)) else {
                continue;
            };
            if edge.is_degenerate()
                && let Some(v) = topo.vertex(edge.start)
            {
                out.push(v.point);
            }
        }
    }
    out
}

/// Every edge curve of a face, in loop order and coedge order within a loop.
fn face_edge_curves(body: &BRepBody, face_id: FaceId) -> Vec<Curve3D> {
    let mut curves = Vec::new();
    let Some(face) = body.face(face_id) else {
        return curves;
    };
    for &loop_id in &face.loops {
        let Some(loop_rec) = body.topology().loop_(loop_id) else {
            continue;
        };
        for &coedge_id in &loop_rec.coedges {
            let Some(coedge) = body.topology().coedge(coedge_id) else {
                continue;
            };
            let Some(edge) = body.topology().edge(coedge.edge) else {
                continue;
            };
            if let Some(curve) = &edge.curve {
                curves.push(curve.clone());
            }
        }
    }
    curves
}

/// The curve's point at the middle of its parameter range.
fn curve_midpoint(curve: &Curve3D) -> Option<Point3> {
    use cw_math::eval::CurveEvaluator;
    let range = curve.parameter_range();
    let mid = 0.5 * (range.start + range.end);
    curve.evaluate(mid, 0).ok().map(|d| d.point)
}

/// A curve lies on the face's own edges when some edge shares both its ends (up
/// to orientation) and its parameter-midpoint (the whole curve is
/// classified; partial overlaps are not split).
fn curve_coincident_with_edges(curve: &Curve3D, edge_curves: &[Curve3D]) -> bool {
    let (Ok((cs, ce)), Some(cm)) = (curve_endpoints(curve), curve_midpoint(curve)) else {
        return false;
    };
    for edge in edge_curves {
        let (Ok((es, ee)), Some(em)) = (curve_endpoints(edge), curve_midpoint(edge)) else {
            continue;
        };
        if !points_equal(cm, em) {
            continue;
        }
        if (points_equal(cs, es) && points_equal(ce, ee))
            || (points_equal(cs, ee) && points_equal(ce, es))
        {
            return true;
        }
    }
    false
}

/// The silhouette curves as a wire body: free edges, no faces.
pub fn silhouette_wire_body(curves: Vec<Curve3D>) -> Result<BRepBody, BRepError> {
    let mut topo = Topology::new();
    // The wire body owns the free edges; it has no lumps, but the body must
    // exist (the topology's first body is the one a `BRepBody` refers to).
    topo.add_body();
    for curve in &curves {
        add_curve_edge(&mut topo, curve)?;
    }
    Ok(finish(topo))
}

/// The tolerance the outline approximation works to (§8
/// `createProjectedBodyOutline`), from the caller's `tolerance` and the length of
/// the body's box diagonal `diagonal` (both in the body's own space). The floor is
/// the larger of 2e-6 and 1e-5 of the diagonal; a tolerance at or below zero, or
/// positive but below the floor, selects the default — a thousandth of the
/// diagonal — and anything else is used as given. Nothing is clamped to the floor.
pub(crate) fn outline_effective_tolerance(tolerance: f64, diagonal: f64) -> f64 {
    let floor = 2e-6f64.max(1e-5 * diagonal);
    let default = diagonal / 1000.0;
    if tolerance.is_nan() || tolerance <= 0.0 || tolerance < floor {
        default
    } else {
        tolerance
    }
}

/// The body edges on the outline of the view along `view`: the sharp silhouette
/// edges, whose two faces turn one toward the view and one away from it (outward
/// normals at the edge's midpoint on opposite sides of the view, each beyond the
/// vector tolerance), and the free boundary edges of sheets, used by one face only.
fn outline_edge_curves(body: &BRepBody, view: Vector3) -> Vec<Curve3D> {
    use cw_math::eval::SurfaceEvaluator;
    let topo = body.topology();
    let facing = |face: FaceId, at: Point3| -> Option<f64> {
        let surface = &topo.face(face)?.surface;
        let mut normal = surface.normal_at_point(at).ok()?;
        if body.slot_is_param_reversed(face) {
            normal = -normal;
        }
        Some(normal.dot(view))
    };
    let mut curves = Vec::new();
    for (ei, edge) in topo.parts().edges.iter().enumerate() {
        let Some(curve) = &edge.curve else {
            continue;
        };
        let faces = topo.edge_faces(EdgeId::new(ei as u32));
        let on_outline = match faces.as_slice() {
            [_] => true,
            [a, b] if a != b => {
                let Some(mid) = curve_midpoint(curve) else {
                    continue;
                };
                match (facing(*a, mid), facing(*b, mid)) {
                    (Some(da), Some(db)) => {
                        (da > VECTOR_EQUALITY_TOL && db < -VECTOR_EQUALITY_TOL)
                            || (da < -VECTOR_EQUALITY_TOL && db > VECTOR_EQUALITY_TOL)
                    }
                    _ => false,
                }
            }
            _ => false,
        };
        if on_outline {
            curves.push(curve.clone());
        }
    }
    curves
}

/// The approximate body outline (§8 `createProjectedBodyOutline`): the
/// silhouette curves of the body — together with the boundaries of the faces seen
/// edge-on and the body edges on the outline ([`outline_edge_curves`]) — projected
/// onto the plane, as the boundary loops of a planar-face body.
/// The tolerance passes through to the kernel unchanged, which applies
/// [`outline_effective_tolerance`]. A projected curve that is not exactly a line or
/// a circle is replaced by straight segments within that tolerance, and the
/// approximation flag reports the replacement (§8).
///
/// For a body seen through an occurrence, the plane moves into the body's native
/// space by the inverse of the assembly transform, the outline is computed there,
/// and the result moves back by the assembly transform.
pub fn projected_body_outline(
    body: &BRepBody,
    plane: &Plane,
    tolerance: f64,
) -> Result<(BRepBody, bool), BRepError> {
    let n_world = plane.unit_normal();
    if n_world.is_zero_length() {
        return Err(BRepError::validation("projectionPlane"));
    }
    let bbox = body.bounding_box();
    let diagonal = if bbox.is_empty() {
        0.0
    } else {
        (bbox.max - bbox.min).length()
    };
    let tol = outline_effective_tolerance(tolerance, diagonal).max(KERNEL_POINT_TOL);
    // The occurrence move-in: the plane into the body's native space.
    let assembly = body.assembly_transform();
    let native_plane = if assembly == Matrix4::IDENTITY {
        *plane
    } else {
        let inv = assembly.inverse();
        let mut native = *plane;
        native.transform_by(&inv).map_err(BRepError::from)?;
        native
    };
    // The projection direction is the native plane's own normal.
    let view = native_plane.unit_normal();
    let mut projected: Vec<(Curve3D, bool)> = Vec::new();
    for face_id in body.faces() {
        // The outline needs the edge-on face boundaries too: on the recorded box
        // they are the whole outline.
        let curves = silhouette_curves_inner(body, face_id, view, true, true)?;
        for curve in curves {
            if let Projected::Curves(cs, approximated) =
                project_curve_onto_plane(&curve, &native_plane, tol)
            {
                projected.extend(cs.into_iter().map(|c| (c, approximated)));
            }
        }
    }
    for curve in outline_edge_curves(body, view) {
        if let Projected::Curves(cs, approximated) =
            project_curve_onto_plane(&curve, &native_plane, tol)
        {
            projected.extend(cs.into_iter().map(|c| (c, approximated)));
        }
    }
    let contains_approximation = projected.iter().any(|(_, a)| *a);
    let loops = outline_loops(projected)?;
    if loops.is_empty() {
        // No curves: an empty body, as the silhouette rule gives (§8).
        return Ok((BRepBody::new_empty(), contains_approximation));
    }
    let mut topo = Topology::new();
    let body_id = topo.add_body();
    let lump = topo
        .add_lump(body_id)
        .map_err(|_| BRepError::internal("outline lump"))?;
    // An open sheet: the outline body is a planar face set, not a solid.
    let shell = topo
        .add_shell(lump, false)
        .map_err(|_| BRepError::internal("outline shell"))?;
    for loop_curves in loops {
        let face = topo
            .add_face(Surface::Plane(native_plane), shell)
            .map_err(|_| BRepError::internal("outline face"))?;
        let loop_id = topo
            .add_loop(face)
            .map_err(|_| BRepError::internal("outline loop"))?;
        let mut verts: Vec<(Point3, VertexId)> = Vec::new();
        for curve in &loop_curves {
            let (start, end) = curve_endpoints(curve)?;
            let (v_start, v_end) = if points_equal(start, end) {
                let v = vertex_at(&mut verts, &mut topo, start);
                (v, v)
            } else {
                (
                    vertex_at(&mut verts, &mut topo, start),
                    vertex_at(&mut verts, &mut topo, end),
                )
            };
            let edge = topo
                .add_edge(curve.clone(), v_start, v_end)
                .map_err(|_| BRepError::internal("outline edge"))?;
            topo.add_coedge(edge, loop_id, true)
                .map_err(|_| BRepError::internal("outline coedge"))?;
        }
    }
    let mut result = finish(topo);
    if assembly != Matrix4::IDENTITY {
        // The move back by the occurrence transform.
        transform_body(&mut result, &assembly)?;
    }
    Ok((result, contains_approximation))
}

/// One projected silhouette curve: exact when it is a line or a circle parallel to
/// the plane; straight segments within the outline tolerance otherwise (§8's
/// approximation, reported through `containsApproximation`); dropped when it
/// degenerates to a point under the projection.
enum Projected {
    Curves(Vec<Curve3D>, bool),
    Dropped,
}

fn project_curve_onto_plane(curve: &Curve3D, plane: &Plane, tol: f64) -> Projected {
    use cw_math::eval::CurveEvaluator;
    let n = plane.unit_normal();
    let o = plane.origin();
    let project = |p: Point3| p - n * (p - o).dot(n);
    match curve {
        Curve3D::Line(line) => {
            // A segment projects to a segment exactly; only a segment
            // perpendicular to the plane degenerates (dropped).
            let (a, b) = (project(line.start_point()), project(line.end_point()));
            match Line3D::create_proper(a, b) {
                Ok(l) if !points_equal(a, b) => Projected::Curves(vec![Curve3D::Line(l)], false),
                _ => Projected::Dropped,
            }
        }
        Curve3D::Circle(circle) if circle.normal().dot(n).abs() >= 1.0 - VECTOR_EQUALITY_TOL => {
            // Parallel to the projection plane: the circle projects to itself
            // shifted onto the plane.
            let center = project(circle.center());
            match Circle3D::create_proper(center, circle.normal(), circle.radius()) {
                Ok(shifted) => Projected::Curves(vec![Curve3D::Circle(shifted)], false),
                Err(_) => Projected::Dropped,
            }
        }
        _ => {
            // Straight segments through the projected curve, each span halved
            // until its midpoint lies within the tolerance of the chord.
            let range = curve.parameter_range();
            let at = |t: f64| curve.evaluate(t, 0).ok().map(|d| project(d.point));
            let mut params: Vec<f64> = (0..=8)
                .map(|k| range.start + (range.end - range.start) * k as f64 / 8.0)
                .collect();
            let mut i = 0;
            while i + 1 < params.len() {
                let (t0, t1) = (params[i], params[i + 1]);
                let mid = 0.5 * (t0 + t1);
                let (Some(a), Some(b), Some(m)) = (at(t0), at(t1), at(mid)) else {
                    return Projected::Dropped;
                };
                let chord_mid = a + (b - a) * 0.5;
                if m.distance_to(chord_mid) > tol && (t1 - t0) > 1e-9 * (range.end - range.start) {
                    params.insert(i + 1, mid);
                } else {
                    i += 1;
                }
            }
            let points: Vec<Point3> = params.iter().filter_map(|&t| at(t)).collect();
            let segments: Vec<Curve3D> = points
                .windows(2)
                .filter_map(|w| Line3D::create_proper(w[0], w[1]).ok().map(Curve3D::Line))
                .collect();
            if segments.is_empty() {
                Projected::Dropped
            } else {
                Projected::Curves(segments, true)
            }
        }
    }
}

/// The projected curves as closed loops: closed curves are their own loops; open
/// curves chain through shared endpoints (within the point tolerance) and close
/// into a loop only when the chain returns to its start. At a branching vertex
/// the chain keeps the first unused segment, and a chain that cannot close is
/// dropped.
fn outline_loops(projected: Vec<(Curve3D, bool)>) -> Result<Vec<Vec<Curve3D>>, BRepError> {
    let mut closed: Vec<Curve3D> = Vec::new();
    let mut open: Vec<Curve3D> = Vec::new();
    for (curve, _) in projected {
        let (start, end) = curve_endpoints(&curve)?;
        if points_equal(start, end) {
            closed.push(curve);
        } else {
            open.push(curve);
        }
    }
    // Duplicate open curves (the same edge collected from both faces it bounds,
    // or the two rims of a side face projecting onto one segment) collapse.
    let mut ends: Vec<(Point3, Point3)> = Vec::with_capacity(open.len());
    let mut unique: Vec<Curve3D> = Vec::with_capacity(open.len());
    for curve in open {
        let (start, end) = curve_endpoints(&curve)?;
        let dup = ends.iter().any(|&(s, e)| {
            (points_equal(start, s) && points_equal(end, e))
                || (points_equal(start, e) && points_equal(end, s))
        });
        if !dup {
            ends.push((start, end));
            unique.push(curve);
        }
    }
    let mut loops: Vec<Vec<Curve3D>> = closed.into_iter().map(|c| vec![c]).collect();
    let mut used = vec![false; unique.len()];
    for start_idx in 0..unique.len() {
        if used[start_idx] {
            continue;
        }
        used[start_idx] = true;
        let mut chain = vec![unique[start_idx].clone()];
        let start_pt = ends[start_idx].0;
        let mut current = ends[start_idx].1;
        'walk: loop {
            let mut progressed = false;
            for i in 0..unique.len() {
                if used[i] {
                    continue;
                }
                let (s, e) = ends[i];
                let oriented = if points_equal(s, current) {
                    current = e;
                    true
                } else if points_equal(e, current) {
                    current = s;
                    true
                } else {
                    false
                };
                if !oriented {
                    continue;
                }
                used[i] = true;
                progressed = true;
                chain.push(unique[i].clone());
                if points_equal(current, start_pt) {
                    loops.push(chain);
                    break 'walk;
                }
            }
            if !progressed {
                // No unused curve touches the chain's end: an open chain, dropped.
                break;
            }
        }
    }
    Ok(loops)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An axis-aligned box: extents `size` centred on `center`.
    fn box_topology(center: Point3, size: (f64, f64, f64)) -> BRepBody {
        let obb = OrientedBoundingBox3::new(center, Vector3::X, Vector3::Y, size.0, size.1, size.2)
            .expect("valid box");
        build_box(&obb).expect("the box builds")
    }

    #[test]
    fn copied_geometry_keeps_and_scales_its_tolerances() {
        let mut body = box_topology(Point3::ORIGIN, (2., 2., 2.));
        let edge = body.edges()[0];
        let start = body.edge(edge).unwrap().start;
        let parts = body.topology_mut().parts_mut();
        parts.edges[edge.index() as usize].tolerance = Some(0.01);
        parts.vertices[start.index() as usize].tolerance = Some(0.02);
        let mut wire = copy_edge_entity(&body, edge).unwrap();
        let scale = Matrix4::from_rows([
            [2., 0., 0., 1.],
            [0., 2., 0., 2.],
            [0., 0., 2., 3.],
            [0., 0., 0., 1.],
        ]);
        transform_body(&mut wire, &scale).unwrap();
        let copied = wire.edge(wire.edges()[0]).unwrap();
        assert_eq!(copied.tolerance, Some(0.02));
        assert_eq!(wire.vertex(copied.start).unwrap().tolerance, Some(0.04));
        assert_eq!(wire.vertex(copied.end).unwrap().tolerance, None);
        assert_eq!(body.vertex(start).unwrap().tolerance, Some(0.02));
    }

    /// The recorded §16.1a probe: intersecting the 2×4×6 box at the origin
    /// with an identical box far away leaves zero faces — one body, one
    /// lump, no shells. The two boxes do carry coplanar face pairs (the
    /// y = ±2 and z = ±3 planes), which the engine must accept because the
    /// polygons do not overlap.
    #[test]
    fn disjoint_boxes_intersect_is_empty() {
        let target = box_topology(Point3::ORIGIN, (2.0, 4.0, 6.0));
        let tool = box_topology(Point3::new(10.0, 0.0, 0.0), (2.0, 4.0, 6.0));
        let out = boolean_intersect(&target, &tool)
            .expect("disjoint boxes are valid operands")
            .topology;
        assert_eq!(out.parts().bodies.len(), 1);
        assert_eq!(out.parts().lumps.len(), 1);
        assert_eq!(out.parts().shells.len(), 0);
        assert_eq!(out.parts().faces.len(), 0);
        // the empty lump is the checker's one finding
        assert_eq!(
            cw_topology::validity::check(&out),
            vec![cw_topology::TopologyError::LumpWithoutShells { index: 0 }]
        );
    }

    /// Two overlapping boxes with no coplanar face pairs: A at the origin
    /// and B at (1, 1, 1), both 2×4×6. Their intersection is the box
    /// x ∈ [0, 1], y ∈ [−1, 2], z ∈ [−2, 3]: six faces, twelve edges,
    /// eight vertices, one closed shell.
    #[test]
    fn overlap_boxes_intersect_is_the_overlap_box() {
        let target = box_topology(Point3::ORIGIN, (2.0, 4.0, 6.0));
        let tool = box_topology(Point3::new(1.0, 1.0, 1.0), (2.0, 4.0, 6.0));
        let out = boolean_intersect(&target, &tool)
            .expect("the operands are valid")
            .topology;
        assert!(
            cw_topology::validity::check(&out).is_empty(),
            "the result must be a valid topology"
        );
        assert_eq!(out.parts().faces.len(), 6);
        assert_eq!(out.parts().edges.len(), 12);
        assert_eq!(out.parts().vertices.len(), 8);
        assert_eq!(out.parts().lumps.len(), 1);
        assert_eq!(out.parts().shells.len(), 1);
        assert!(out.parts().shells[0].closed);
        // The result's extent is exactly the overlap box.
        let points: Vec<Point3> = out.parts().vertices.iter().map(|v| v.point).collect();
        let bbox = BoundingBox3::from_points(&points).expect("finite");
        assert!(
            bbox.contains(Point3::new(0.0, -1.0, -2.0))
                && bbox.contains(Point3::new(1.0, 2.0, 3.0)),
            "expected extent [0,1]×[−1,2]×[−2,3], got {:?}",
            bbox
        );
    }

    /// The same pair under Difference: the target with the corner block
    /// x ∈ [0, 1], y ∈ [−1, 2], z ∈ [−2, 3] cut away. The three faces the
    /// notch reaches become L-shaped faces (the pieces split by the tool's
    /// planes merge back), the three others stay whole, and the tool
    /// contributes its three inside faces flipped: 9 faces, 14 vertices,
    /// 21 edges, one closed shell.
    #[test]
    fn overlap_boxes_subtract_keeps_the_expected_pieces() {
        let target = box_topology(Point3::ORIGIN, (2.0, 4.0, 6.0));
        let tool = box_topology(Point3::new(1.0, 1.0, 1.0), (2.0, 4.0, 6.0));
        let out = boolean_subtract(&target, &tool)
            .expect("the operands are valid")
            .topology;
        assert!(
            cw_topology::validity::check(&out).is_empty(),
            "the result must be a valid topology"
        );
        assert_eq!(out.parts().faces.len(), 9);
        assert_eq!(out.parts().vertices.len(), 14);
        assert_eq!(out.parts().edges.len(), 21);
        assert_eq!(out.parts().shells.len(), 1);
        assert!(out.parts().shells[0].closed);
    }

    /// The same pair under Union: each box keeps its three faces away from
    /// the other whole and its three others as L-shaped faces: 12 faces,
    /// 20 vertices (seven corners of each box plus the six points where an
    /// edge of one box pierces a face of the other), 30 edges, one closed
    /// shell.
    #[test]
    fn overlap_boxes_union_keeps_the_expected_pieces() {
        let target = box_topology(Point3::ORIGIN, (2.0, 4.0, 6.0));
        let tool = box_topology(Point3::new(1.0, 1.0, 1.0), (2.0, 4.0, 6.0));
        let out = boolean_union(&target, &tool)
            .expect("the operands are valid")
            .topology;
        assert!(
            cw_topology::validity::check(&out).is_empty(),
            "the result must be a valid topology"
        );
        assert_eq!(out.parts().faces.len(), 12);
        assert_eq!(out.parts().vertices.len(), 20);
        assert_eq!(out.parts().edges.len(), 30);
        assert_eq!(out.parts().shells.len(), 1);
        assert!(out.parts().shells[0].closed);
    }

    /// A face-less operand (a wire body) has nothing to imprint: the kernel
    /// refuses it with a code-3 failure, and the inputs are untouched.
    #[test]
    fn imprint_wire_body_is_refused() {
        let wire_curve = Curve3D::Line(
            Line3D::create_proper(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))
                .expect("a valid segment"),
        );
        let wire = build_wire_from_curves(&[wire_curve], false).expect("the wire builds");
        let box_body = build_box(
            &OrientedBoundingBox3::new(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0)
                .expect("valid box"),
        )
        .expect("the box builds");
        let wire_edges_before = wire.edges().len();
        for (one, two) in [(&wire, &box_body), (&box_body, &wire)] {
            let err = imprint_overlap_bodies(one, two, false, 0.0)
                .expect_err("a face-less operand is refused");
            assert_eq!(err.code(), cw_geom::ErrorCode::BadApiCallError);
        }
        assert_eq!(wire.edges().len(), wire_edges_before);
        assert_eq!(box_body.faces().len(), 6);
    }

    #[test]
    fn silhouette_lines_reach_a_slanted_rim() {
        // a cylinder cut off by a slanting block: its top rim is an ellipse
        let mut post = build_cylinder_or_cone(
            Point3::new(0.0, 0.0, 0.0),
            1.0,
            Point3::new(0.0, 0.0, 4.0),
            1.0,
        )
        .expect("a cylinder");
        let mut slab = box_topology(Point3::new(0.0, 0.0, 4.0), (6.0, 6.0, 4.0));
        let turn = Matrix4::rotation(0.5, Vector3::X, Point3::new(0.0, 0.0, 2.0));
        transform_body(&mut slab, &turn).expect("the turn");
        let out = boolean_subtract(&post, &slab).expect("the cut");
        post.replace_topology(out.topology);
        let side = post
            .faces()
            .into_iter()
            .find(|&f| matches!(post.face(f).expect("a face").surface, Surface::Cylinder(_)))
            .expect("the side");
        let lines = silhouette_curves(&post, side, Vector3::X, true).expect("the lines");
        assert_eq!(lines.len(), 2);
        // the rim's highest and lowest points lie on the two lines, 2 tan 0.5 apart, and
        // both lines run over the face's whole height
        let top = 2.0 + 0.5_f64.tan();
        for l in lines {
            let Curve3D::Line(l) = l else {
                panic!("not a line")
            };
            let (a, b) = (l.start_point().z, l.end_point().z);
            assert!(
                a.min(b).abs() < 1e-9 && (a.max(b) - top).abs() < 1e-6,
                "{a} {b} {top}"
            );
        }
    }

    #[test]
    fn a_torus_seen_almost_across_its_axis_keeps_its_silhouette() {
        use cw_math::eval::CurveEvaluator;
        for tilt in [0.3, 1e-2, 1e-4] {
            let v = Vector3::new(1.0, 0.0, tilt).normalized();
            let t = Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.35).expect("a torus");
            for c in torus_silhouette(&t, v).expect("the curves") {
                let Curve3D::Nurbs(c) = c else {
                    panic!("not a spline")
                };
                let r = c.parameter_range();
                for k in 0..=3000 {
                    let q = c
                        .point_at(r.start + (r.end - r.start) * f64::from(k) / 3000.0)
                        .expect("a point");
                    // On the tube, where its normal lies across the view.
                    let ring = Vector3::new(q.x, q.y, 0.0).normalized();
                    let n = (q - (Point3::ORIGIN + ring)) / 0.35;
                    assert!((n.length() - 1.0).abs() < 1e-7, "{tilt}: {q:?}");
                    assert!(n.dot(v).abs() < 1e-5, "{tilt}: {q:?} {}", n.dot(v));
                }
            }
        }
    }

    #[test]
    fn outline_tolerance_floor_selects_the_default() {
        // The 2×4×6 box: diagonal √56, floor 1e-5·√56 ≈ 7.483e-5, default √56/1000.
        let diagonal = 56f64.sqrt();
        let default = diagonal / 1000.0;
        for t in [-1.0, 0.0, 1e-9, 7e-5, f64::NAN] {
            assert!((outline_effective_tolerance(t, diagonal) - default).abs() < 1e-15);
        }
        assert!((default - 7.483e-3).abs() < 1e-6);
        assert_eq!(outline_effective_tolerance(8e-5, diagonal), 8e-5);
        // The absolute floor of 2e-6 governs a tiny body.
        assert_eq!(outline_effective_tolerance(1.5e-6, 1e-3), 1e-3 / 1000.0);
        assert_eq!(outline_effective_tolerance(3e-6, 1e-3), 3e-6);
    }
}
