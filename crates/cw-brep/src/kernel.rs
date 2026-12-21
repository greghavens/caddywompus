//! The kernel boundary (§8): the operations `TemporaryBRepManager` delegates to, read
//! from the decompiled `Ns::ASMInterface` / `SMI_*` call sets. Every function here works
//! on whole topologies (the kernel's own bodies) and never mutates its inputs: the
//! manager copies first (`copyBody`) exactly as the implementation does.
//!
//! A wire body — the result of copying a loop or an edge, and of the wire-building
//! operations — is represented as a body whose edges are free entities (no faces, loops
//! or co-edges reference them); the body exposes them through [`BRepBody::edges`]. The
//! builder's wire definitions are inert (§7.1), so this is the only wire channel in the
//! crate's topology model.

use std::collections::HashMap;

use cw_geom::{
    Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, EllipticalCone, EllipticalCylinder, Line3D,
    Plane, Sphere, Surface, Torus, conventions::circle_reference_direction,
};
use cw_math::{BoundingBox3, Matrix4, OrientedBoundingBox3, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, LoopId, LumpId, Topology, VertexId};

use crate::body::BRepBody;
use crate::conventions::{POINT_EQUALITY_TOL, points_equal};
use crate::error::BRepError;

/// The squared point-equality tolerance: two points are equal when their
/// squared distance is at most this.
const POINT_EQUALITY_TOL_SQ: f64 = POINT_EQUALITY_TOL * POINT_EQUALITY_TOL;

/// The sample count of the polyline approximation used for the wire
/// self-intersection check (64 spans per curve).
const POLYLINE_SAMPLES: usize = 65;

/// `ASMInterface::copyBody`: the full copy of a body (§8 `copy`). The copy is a new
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
    let Some(face_rec) = src.face(face) else {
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
    let curve = edge_rec.curve.clone();
    let start = edge_rec.start;
    let end = edge_rec.end;

    let mut out = Topology::new();
    let out_body = out.add_body();
    let mut map = CopyMap::default();
    let start_vid = copy_vertex(src, start, &mut out, &mut map);
    let end_vid = copy_vertex(src, end, &mut out, &mut map);
    if out.add_edge(curve, start_vid, end_vid).is_err() {
        return Err(copy_failed());
    }
    let _ = out_body;
    Ok(finish(out))
}

/// `ASMInterface::transformBody`: applies the 4×4 homogeneous `matrix` to every vertex,
/// edge curve and face surface of the body, in place (§8 `transform`). The identity matrix
/// is skipped (the interface layer skips it before the kernel call). Scale, reflection and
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
    let mut parts = body.topology().parts().clone();
    for vertex in &mut parts.vertices {
        vertex.point = vertex.point.transformed(matrix);
    }
    for edge in &mut parts.edges {
        edge.curve.transform_by(matrix)?;
    }
    for face in &mut parts.faces {
        face.surface.transform_by(matrix)?;
    }
    // The extent follows the transformed vertices (the crate's sampling rule; see
    // `UNCERTAIN.md`).
    let points: Vec<Point3> = parts.vertices.iter().map(|v| v.point).collect();
    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    *body.topology_mut().parts_mut() = parts;
    body.set_bounding_box(extent);
    Ok(())
}

/// `ASMInterface::createBlock` (then transform, which here is the oriented box itself):
/// the temporary solid box of §8 `createBox`. The faces are added in the recorded order
/// (+height, −height, −width, −length, +width, +length) and every edge is referenced by
/// exactly the two faces it bounds, so the single shell is closed and the body is a
/// solid. A zero height collapses the box to its mid-plane rectangle: one planar face,
/// four edges, four vertices, one open shell (only "zero volume" is recorded; the
/// topology is pinned in `UNCERTAIN.md`).
///
/// The recorded entity numbering is flat — faces 0–5, then edges 6–17, then vertices
/// 18–25 under one counter — which per-array ids do not reproduce; the per-array order
/// and the relative orders are kept (a divergence, not an open question).
///
/// The extent is the box's own axis-aligned extent: the construction knows it exactly,
/// so the vertex-sampling rule does not apply.
///
/// # Errors
/// A geometry rejection of an edge curve when a dimension is below the global point
/// tolerance: such an edge has coincident ends under it, which the crate's
/// edge-validity rule rejects (the same rule the builder's curve check applies; the
/// recorded behaviour for sub-tolerance dimensions is open, `UNCERTAIN.md`). Recorded
/// inputs (dimensions above the tolerance) never fail: the oriented box validated its
/// sizes and directions at creation, the manager rejects a zero length or width before
/// calling in, and the topology references are created in order.
pub fn build_box(obb: &OrientedBoundingBox3) -> Result<BRepBody, BRepError> {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).expect("the body was just added");
    if obb.height() > 0.0 {
        add_box_solid(&mut topo, lump, obb)?;
    } else {
        add_box_sheet(&mut topo, lump, obb)?;
    }
    Ok(BRepBody::from_topology(topo, obb.axis_aligned()))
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
        let curve = Curve3D::Line(Line3D::create(corners[a], corners[b])?);
        edges.push(
            topo.add_edge(curve, verts[a], verts[b])
                .expect("vertices added"),
        );
    }
    // The edge between two corners and whether a walk from `a` to `b` follows it.
    let edge_at = |a: usize, b: usize| -> (EdgeId, bool) {
        let (lo, hi) = (a.min(b), a.max(b));
        let i = pairs
            .iter()
            .position(|&(x, y)| x == lo && y == hi)
            .expect("a box edge");
        (edges[i], lo == a)
    };

    let shell = topo.add_shell(lump, true).expect("the lump was just added");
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
        let plane = Plane::create(origin, normal).expect("a unit normal");
        let face = topo
            .add_face(Surface::Plane(plane), shell)
            .expect("the shell exists");
        let loop_id = topo.add_loop(face).expect("the face exists");
        for i in 0..4 {
            let (edge, forward) = edge_at(winding[i], winding[(i + 1) % 4]);
            topo.add_coedge(edge, loop_id, forward)
                .expect("the edge and loop exist");
        }
    }
    Ok(())
}

/// The zero-height collapse (§8 `createBox`): the box becomes its mid-plane rectangle —
/// one planar face (normal +height), four edges, four vertices. Only "zero volume" is
/// recorded; the topology is pinned in `UNCERTAIN.md`.
fn add_box_sheet(
    topo: &mut Topology,
    lump: LumpId,
    obb: &OrientedBoundingBox3,
) -> Result<(), BRepError> {
    let corners = obb.corners();
    // With zero height the eight corners pair up; the rectangle keeps the −height
    // half's winding (0, 1, 3, 2).
    let winding = [0usize, 1, 3, 2];
    let verts: Vec<VertexId> = winding
        .iter()
        .map(|&i| topo.add_vertex(corners[i]))
        .collect();
    let mut edges: Vec<EdgeId> = Vec::with_capacity(4);
    for i in 0..4 {
        let a = winding[i];
        let b = winding[(i + 1) % 4];
        let curve = Curve3D::Line(Line3D::create(corners[a], corners[b])?);
        edges.push(
            topo.add_edge(curve, verts[i], verts[(i + 1) % 4])
                .expect("vertices added"),
        );
    }
    // A sheet is an open shell (§7.2: a sheet body has one lump with one open shell).
    let shell = topo
        .add_shell(lump, false)
        .expect("the lump was just added");
    let plane = Plane::create(obb.center_point(), obb.height_direction()).expect("a unit normal");
    let face = topo
        .add_face(Surface::Plane(plane), shell)
        .expect("the shell exists");
    let loop_id = topo.add_loop(face).expect("the face exists");
    for edge in edges {
        topo.add_coedge(edge, loop_id, true)
            .expect("the edge and loop exist");
    }
    Ok(())
}

/// The temporary solid sphere of §8 `createSphere`: one body, one lump, one closed
/// exterior shell, one face on the sphere surface and no loops at all — the recorded
/// sphere body "has no loop at index 0" (§16.1a).
///
/// The extent is the exact box of the sphere — centre ± radius on every axis. The
/// kernel's `getEntityBox` is exact (§8) and the vertex-sampling rule cannot apply: a
/// sphere body has no vertices (`UNCERTAIN.md` item 6 registers the open comparison).
///
/// Two divergences follow from the loopless recorded representation and are accepted:
/// cw-topology's validity flags the face (`FaceWithoutLoops`, outcome code 33 — the
/// check is advisory), and `is_solid` is false because its shell-closure rule requires
/// at least one co-edge. Fusion gives the sphere a volume (§16.1a); the query-layer gap
/// is noted here rather than registered, because the representation is the recorded one.
///
/// # Errors
/// Never in practice: the manager's entry conditions (a finite centre, a finite
/// strictly positive radius) make the surface creation total. The `Result` keeps the
/// kernel surface uniform.
pub fn build_sphere(center: Point3, radius: f64) -> Result<BRepBody, BRepError> {
    let sphere = Sphere::create(center, radius)?;
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).expect("the body was just added");
    let shell = topo.add_shell(lump, true).expect("the lump was just added");
    topo.add_face(Surface::Sphere(sphere), shell)
        .expect("the shell exists");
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
/// minor` in X and Y and `minor` in Z. The two divergences of [`build_sphere`] apply.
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
    let lump = topo.add_lump(body).expect("the body was just added");
    let shell = topo.add_shell(lump, true).expect("the lump was just added");
    topo.add_face(Surface::Torus(torus), shell)
        .expect("the shell exists");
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
/// pointed cone of volume π, §16.1a — the volume itself cannot be asserted, the crate
/// has no volume computation).
///
/// The recorded topology (§16.1a, unit cylinder 0→2Z): face order side, bottom, top;
/// the side face has two loops, each a single co-edge on one closed circle edge, and
/// the bottom/top planar disk faces share those circle edges. The exact face ids
/// (0, 3, 5) are the flat kernel numbering and are not reproducible with per-array
/// ids — the divergence already registered for `createBox`. The two side loops are
/// both reported outer there; in this model the first loop is the outer one and the
/// question of which reports outer on a periodic face is already open in
/// cw-topology (`Face::loops`). The loop order bottom-then-top along the axis is not
/// recorded.
///
/// The pointed cone's apex follows the recorded degenerate-edge example (the apex
/// "edge" of a cone, §6 edge table): a pole edge at `point_two` with the same vertex
/// at both ends and a stand-in curve, one co-edge in its own loop of the side face.
/// That placement is not recorded — `UNCERTAIN.md` registers it.
///
/// The extent is the exact axis-aligned box of the solid: at axis parameter `t` the
/// cross-section is a disk of radius `r1 + t·(r2 − r1)` perpendicular to the axis, so
/// the support along a world axis is linear in `t` and the box follows from its ends
/// (the kernel's `getEntityBox` is exact, §8). The vertex-sampling rule cannot apply:
/// the closed circle edges carry one vertex each.
///
/// # Errors
/// The surface and curve factories' own rejections (a non-finite or zero-length axis
/// after the subtraction, codes 2/3), propagated through `From<GeomError>`. The
/// manager's entry conditions (finite distinct points, a strictly positive first
/// radius and a non-negative second radius) make the common path total.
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
    let lump = topo.add_lump(body).expect("the body was just added");
    // A solid: one lump with one closed exterior shell.
    let shell = topo.add_shell(lump, true).expect("the lump was just added");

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
    let circle_bottom = Curve3D::Circle(Circle3D::create_by_center(
        point_one,
        normal_bottom,
        point_one_radius,
    )?);
    let edge_bottom = topo
        .add_edge(circle_bottom, v_bottom, v_bottom)
        .expect("the vertex was just added");
    let edge_top = if pointed {
        // The pole: a zero-length edge with a stand-in curve (the geometry factories
        // reject coincident points, so no real curve exists — the same pattern the
        // topology's own pole tests use).
        let stand_in = Curve3D::Line(Line3D::create(point_two, point_two + axis)?);
        topo.add_edge(stand_in, v_top, v_top)
            .expect("the vertex was just added")
    } else {
        let circle_top = Curve3D::Circle(Circle3D::create_by_center(
            point_two,
            normal_top,
            point_two_radius,
        )?);
        topo.add_edge(circle_top, v_top, v_top)
            .expect("the vertex was just added")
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
        .expect("the shell exists");
    let side_bottom_loop = topo.add_loop(side).expect("the face exists");
    topo.add_coedge(edge_bottom, side_bottom_loop, true)
        .expect("the edge and loop exist");
    let side_top_loop = topo.add_loop(side).expect("the face exists");
    topo.add_coedge(edge_top, side_top_loop, true)
        .expect("the edge and loop exist");

    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(point_one, normal_bottom)?),
            shell,
        )
        .expect("the shell exists");
    let bottom_loop = topo.add_loop(bottom).expect("the face exists");
    // The cap co-edge runs backwards along the shared circle: two faces of a
    // closed shell cross an edge in opposite directions.
    topo.add_coedge(edge_bottom, bottom_loop, false)
        .expect("the edge and loop exist");
    if !pointed {
        let top = topo
            .add_face(Surface::Plane(Plane::create(point_two, normal_top)?), shell)
            .expect("the shell exists");
        let top_loop = topo.add_loop(top).expect("the face exists");
        topo.add_coedge(edge_top, top_loop, false)
            .expect("the edge and loop exist");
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
/// between the two end ellipses. The recorded rule (§8 table): the minor radius at point
/// two is derived so that minor/major is the same as at point one. An elliptical
/// cylinder when the two major radii are equal, an elliptical cone otherwise; the
/// topology mirrors the circular primitive (side, bottom, top; closed elliptical end
/// edges shared with the planar disk faces) — the elliptical topology itself is not
/// recorded, and the pointed case (second major radius 0) is not recorded either: the
/// end-ellipse factory rejects a zero major radius (code 3), so no pole is built.
///
/// `major_axis_direction` is passed through unchanged; the surface and curve factories
/// check it against the axis under the global tolerance and reject a tilted direction
/// (code 3). Whether Fusion projects or rejects is open (`UNCERTAIN.md` item 12).
///
/// The extent is the exact box of the solid: the frustum is the convex hull of its two
/// homothetic parallel end ellipses, so the support along each world axis is the larger
/// of the two end-ellipse supports, `w·c + sqrt(a²(w·M)² + b²(w·Y)²)` for the unit
/// major axis `M` and the in-plane perpendicular `Y`. The vertex-sampling rule cannot
/// apply: the closed elliptical edges carry one vertex each.
///
/// # Errors
/// The surface and curve factories' own rejections, propagated through
/// `From<GeomError>`: a non-finite or tolerance-zero axis (coincident or sub-tolerance
/// points), a tilted `major_axis_direction`, and the radius rules of each factory (the
/// cylinder admits radii ≥ 0, the cone strictly positive; the end-ellipse factory also
/// requires minor ≤ major, so a minor larger than the major fails at the edges).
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
    let axis = delta.normalized();
    // The recorded derivation: the minor radius at point two keeps the minor/major
    // ratio of point one. A zero major radius one divides by zero; the factories
    // reject the resulting non-finite radius with code 2.
    let minor_radius_two = major_radius_two * (minor_radius_one / major_radius_one);

    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).expect("the body was just added");
    // A solid: one lump with one closed exterior shell.
    let shell = topo.add_shell(lump, true).expect("the lump was just added");

    // The outward normals of the two end disks.
    let normal_bottom = -axis;
    let normal_top = axis;

    // The end curves: full ellipses, each a closed edge with the parameter-0 point
    // (on the major axis) as its single vertex.
    let ellipse_bottom = Ellipse3D::create(
        point_one,
        normal_bottom,
        major_axis_direction,
        major_radius_one,
        minor_radius_one,
    )?;
    let ellipse_top = Ellipse3D::create(
        point_two,
        normal_top,
        major_axis_direction,
        major_radius_two,
        minor_radius_two,
    )?;
    let v_bottom = topo.add_vertex(point_one + major_radius_one * ellipse_bottom.major_axis());
    let v_top = topo.add_vertex(point_two + major_radius_two * ellipse_top.major_axis());
    let edge_bottom = topo
        .add_edge(Curve3D::Ellipse(ellipse_bottom), v_bottom, v_bottom)
        .expect("the vertex was just added");
    let edge_top = topo
        .add_edge(Curve3D::Ellipse(ellipse_top), v_top, v_top)
        .expect("the vertex was just added");

    // The side surface: an elliptical cylinder when the major radii are equal, an
    // elliptical cone otherwise. The half-angle is atan of the major-radius slope; the
    // proportional minor slope follows (ka, kb of the elliptical cone), so the surface
    // passes through both end ellipses.
    let side_surface = if major_radius_one == major_radius_two {
        Surface::EllipticalCylinder(EllipticalCylinder::create(
            point_one,
            axis,
            major_axis_direction,
            major_radius_one,
            minor_radius_one,
        )?)
    } else {
        let half_angle = ((major_radius_two - major_radius_one) / sep).atan();
        Surface::EllipticalCone(EllipticalCone::create(
            point_one,
            axis,
            major_axis_direction,
            major_radius_one,
            minor_radius_one,
            half_angle,
        )?)
    };

    // The faces in the circular primitive's recorded order: side, bottom, top. The
    // side loops run each end edge forward; the disk loops run it opposed, as the two
    // faces of a closed shell crossing a shared edge require.
    let side = topo
        .add_face(side_surface, shell)
        .expect("the shell exists");
    let side_bottom_loop = topo.add_loop(side).expect("the face exists");
    topo.add_coedge(edge_bottom, side_bottom_loop, true)
        .expect("the edge and loop exist");
    let side_top_loop = topo.add_loop(side).expect("the face exists");
    topo.add_coedge(edge_top, side_top_loop, true)
        .expect("the edge and loop exist");

    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(point_one, normal_bottom)?),
            shell,
        )
        .expect("the shell exists");
    let bottom_loop = topo.add_loop(bottom).expect("the face exists");
    topo.add_coedge(edge_bottom, bottom_loop, false)
        .expect("the edge and loop exist");
    let top = topo
        .add_face(Surface::Plane(Plane::create(point_two, normal_top)?), shell)
        .expect("the shell exists");
    let top_loop = topo.add_loop(top).expect("the face exists");
    topo.add_coedge(edge_top, top_loop, false)
        .expect("the edge and loop exist");

    // The exact extent: the support along each world axis is the larger (or smaller)
    // of the two end-ellipse supports. `m` is the unit major axis, `y` the unit
    // in-plane perpendicular; the support of an end ellipse along a direction `w` is
    // w·c + sqrt(a²(w·m)² + b²(w·y)²), and the extent's lower bound is the negated
    // support along the opposite direction (the same sqrt term).
    let m = ellipse_bottom.major_axis();
    let y = axis.cross(m).normalized();
    let (mx, my, mz) = (m.x, m.y, m.z);
    let (yx, yy, yz) = (y.x, y.y, y.z);
    let support = |center: Point3, a: f64, b: f64, wx: f64, wy: f64, wz: f64| -> f64 {
        let cm = wx * mx + wy * my + wz * mz;
        let cy = wx * yx + wy * yy + wz * yz;
        center.x * wx + center.y * wy + center.z * wz + (a * a * cm * cm + b * b * cy * cy).sqrt()
    };
    let back = |center: Point3, a: f64, b: f64, wx: f64, wy: f64, wz: f64| -> f64 {
        let cm = wx * mx + wy * my + wz * mz;
        let cy = wx * yx + wy * yy + wz * yz;
        -(center.x * wx + center.y * wy + center.z * wz)
            + (a * a * cm * cm + b * b * cy * cy).sqrt()
    };
    let max = Point3::new(
        support(point_one, major_radius_one, minor_radius_one, 1.0, 0.0, 0.0).max(support(
            point_two,
            major_radius_two,
            minor_radius_two,
            1.0,
            0.0,
            0.0,
        )),
        support(point_one, major_radius_one, minor_radius_one, 0.0, 1.0, 0.0).max(support(
            point_two,
            major_radius_two,
            minor_radius_two,
            0.0,
            1.0,
            0.0,
        )),
        support(point_one, major_radius_one, minor_radius_one, 0.0, 0.0, 1.0).max(support(
            point_two,
            major_radius_two,
            minor_radius_two,
            0.0,
            0.0,
            1.0,
        )),
    );
    let min = Point3::new(
        -(back(point_one, major_radius_one, minor_radius_one, 1.0, 0.0, 0.0).max(back(
            point_two,
            major_radius_two,
            minor_radius_two,
            1.0,
            0.0,
            0.0,
        ))),
        -(back(point_one, major_radius_one, minor_radius_one, 0.0, 1.0, 0.0).max(back(
            point_two,
            major_radius_two,
            minor_radius_two,
            0.0,
            1.0,
            0.0,
        ))),
        -(back(point_one, major_radius_one, minor_radius_one, 0.0, 0.0, 1.0).max(back(
            point_two,
            major_radius_two,
            minor_radius_two,
            0.0,
            0.0,
            1.0,
        ))),
    );
    let extent = BoundingBox3::new(min, max);
    Ok(BRepBody::from_topology(topo, extent))
}

// ---------------------------------------------------------------------------
// wires (§8 `createWireFromCurves`)

/// The wire body of §8 `createWireFromCurves`: one free edge per curve — a body
/// whose edges are free entities, with no faces, loops or lumps. The body's edges
/// keep the curve order, so `edgeMap[i]` is the edge built from `curves[i]`. The
/// valid curve types are the bounded edge geometry the topology itself admits:
/// arc, circle, ellipse, elliptical arc, line and NURBS; an infinite line or a
/// polyline fails validation. The record names the quadratic NURBS curve as
/// succeeding as a single edge; every NURBS curve is accepted as a single edge
/// (the record does not single out a degree). An empty input builds an empty
/// wire body.
///
/// With `allow_self_intersections` false, self-intersecting input is rejected
/// (code 3 on `curves`; the failure code is not recorded). The contact rule:
/// two curves intersect when they share a point that is not a shared endpoint
/// of both — a shared endpoint is a legitimate junction (a chain of curves
/// joined end to end is not a self-intersection) — and a collinear overlap of
/// positive length is an intersection even where the curves would otherwise
/// meet at a junction. Line-line pairs are intersected exactly, a line against
/// any other curve through the geometry library's exact curve intersection,
/// and every other pair through a dense polyline approximation of the two
/// curves (a tangential crossing of two curved curves can fall between
/// samples; `UNCERTAIN.md` item 24). A single Nurbs curve that crosses itself
/// is caught by the same approximation; the analytic curve types are simple by
/// construction.
///
/// The extent is sampled from the vertices (curved geometry is not sampled, the
/// builder's pinned precedent).
///
/// # Errors
/// `a validation failure for `curves`` (code 3) for an infinite line or polyline
/// input, or for self-intersecting input when `allow_self_intersections` is
/// false; an internal failure if a curve cannot be evaluated at its ends (input
/// the record does not contemplate).
pub fn build_wire_from_curves(
    curves: &[Curve3D],
    allow_self_intersections: bool,
) -> Result<BRepBody, BRepError> {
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
    // The endpoint lists double as the junction sets of the self-intersection
    // rule; evaluating them first lets an unevaluable curve fail here rather
    // than silently skip its junctions.
    let endpoints: Vec<(Point3, Point3)> = curves
        .iter()
        .map(curve_endpoints)
        .collect::<Result<Vec<_>, _>>()?;
    let junctions: Vec<Vec<Point3>> = endpoints
        .iter()
        .map(|&(start, end)| {
            if points_equal(start, end) {
                vec![start]
            } else {
                vec![start, end]
            }
        })
        .collect();
    if !allow_self_intersections && curves_self_intersect(curves, &junctions) {
        return Err(BRepError::validation("curves"));
    }

    let mut topo = Topology::new();
    // The wire body owns the free edges; it has no lumps, but the body must
    // exist (the topology's first body is the one a `BRepBody` refers to).
    topo.add_body();
    for (curve, &(start, end)) in curves.iter().zip(&endpoints) {
        // A closed curve carries the same vertex at both ends (the topology's
        // own rule for closed edge geometry).
        let (v_start, v_end) = if points_equal(start, end) {
            let v = topo.add_vertex(start);
            (v, v)
        } else {
            (topo.add_vertex(start), topo.add_vertex(end))
        };
        topo.add_edge(curve.clone(), v_start, v_end)
            .expect("the vertices were just added");
    }
    let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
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

/// Whether the input curves cross or touch each other, or one crosses itself:
/// any contact that is not a shared endpoint of the two curves (`junctions`,
/// one endpoint list per curve, in curve order).
fn curves_self_intersect(curves: &[Curve3D], junctions: &[Vec<Point3>]) -> bool {
    for i in 0..curves.len() {
        for j in i + 1..curves.len() {
            let mut any = false;
            for contact in pair_contacts(&curves[i], &curves[j]) {
                match contact {
                    Contact::Point(p) => {
                        if !is_junction(p, &junctions[i], &junctions[j]) {
                            any = true;
                        }
                    }
                    Contact::Overlap(u, v) => {
                        // A positive-length overlap is an intersection even at a
                        // shared endpoint: the curves lie on top of each other.
                        let sq = u.distance_squared_to(v);
                        if sq > POINT_EQUALITY_TOL_SQ
                            || !is_junction(u, &junctions[i], &junctions[j])
                        {
                            any = true;
                        }
                    }
                }
            }
            if any {
                return true;
            }
        }
    }
    // A single Nurbs curve can cross itself; the analytic curve types are simple
    // by construction.
    curves.iter().any(|c| {
        matches!(c, Curve3D::Nurbs(_))
            && polyline_self_crosses(&curve_polyline(c, POLYLINE_SAMPLES))
    })
}

/// Whether a point is an endpoint of both curves (a legitimate junction).
fn is_junction(p: Point3, a: &[Point3], b: &[Point3]) -> bool {
    a.iter().any(|e| points_equal(*e, p)) && b.iter().any(|e| points_equal(*e, p))
}

/// The contacts of two curves. Line-line pairs are exact; a line against any
/// other curve goes through the geometry library's exact segment-curve
/// intersection (parallel and overlapping geometry report no points there, so a
/// line lying along a curved curve's collinear piece would be missed — an input
/// the record does not contemplate); every other pair goes through a dense
/// polyline approximation of the two curves.
fn pair_contacts(a: &Curve3D, b: &Curve3D) -> Vec<Contact> {
    match (a, b) {
        (Curve3D::Line(la), Curve3D::Line(lb)) => segment_contacts_3d(
            la.start_point(),
            la.end_point(),
            lb.start_point(),
            lb.end_point(),
        ),
        (Curve3D::Line(la), other) => la
            .intersect_with_curve(other)
            .as_slice()
            .iter()
            .map(|&p| Contact::Point(p))
            .collect(),
        (other, Curve3D::Line(lb)) => lb
            .intersect_with_curve(other)
            .as_slice()
            .iter()
            .map(|&p| Contact::Point(p))
            .collect(),
        _ => {
            let pa = curve_polyline(a, POLYLINE_SAMPLES);
            let pb = curve_polyline(b, POLYLINE_SAMPLES);
            let mut contacts = Vec::new();
            for wa in pa.windows(2) {
                for wb in pb.windows(2) {
                    contacts.extend(segment_contacts_3d(wa[0], wa[1], wb[0], wb[1]));
                }
            }
            contacts
        }
    }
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

/// Whether a polyline crosses or touches itself: two non-adjacent segments
/// contact. Adjacent segments meet only at their shared sample; when the first
/// and last samples coincide (a closed curve) the first and last segments also
/// share the seam sample, so that pair is adjacent too.
fn polyline_self_crosses(points: &[Point3]) -> bool {
    let n = points.len();
    if n < 4 {
        return false;
    }
    let seam = points_equal(points[0], points[n - 1]);
    let n_segments = n - 1;
    for i in 0..n_segments {
        for j in i + 2..n_segments {
            if seam && i == 0 && j == n_segments - 1 {
                continue;
            }
            if !segment_contacts_3d(points[i], points[i + 1], points[j], points[j + 1]).is_empty() {
                return true;
            }
        }
    }
    false
}

/// The contacts of two 3D segments. Non-parallel segments give their crossing
/// point (within a point tolerance of each segment); parallel segments give a
/// contact only when they lie on one line, as a single point or as the
/// collinear overlap interval. Degenerate (zero-length) segments are points:
/// they contact when the point lies on the other segment.
fn segment_contacts_3d(a: Point3, b: Point3, c: Point3, d: Point3) -> Vec<Contact> {
    let da = b - a;
    let dc = d - c;
    let w = c - a;
    let n = da.cross(dc);
    let scale = da.length() * dc.length();
    // The parallel test is scale-invariant: the cross-product length against the
    // vector equality tolerance times the two lengths.
    if n.length() > cw_math::Tolerance::GLOBAL.equal_vector * scale {
        // Non-parallel: solve a + t·da = c + s·dc. The parameter windows widen
        // the exact segment bounds by a point tolerance, so a crossing at an
        // endpoint is found under the same tolerance as a point equality.
        let nn = n.length_squared();
        let t = w.cross(dc).dot(n) / nn;
        let s = w.cross(da).dot(n) / nn;
        let eps_t = cw_math::Tolerance::GLOBAL.equal_point / da.length();
        let eps_s = cw_math::Tolerance::GLOBAL.equal_point / dc.length();
        if (-eps_t..=1.0 + eps_t).contains(&t) && (-eps_s..=1.0 + eps_s).contains(&s) {
            return vec![Contact::Point(a + t * da)];
        }
        return Vec::new();
    }
    // Parallel or degenerate.
    let (la, lc) = (da.length_squared(), dc.length_squared());
    if la == 0.0 && lc == 0.0 {
        if points_equal(a, c) {
            return vec![Contact::Point(a)];
        }
        return Vec::new();
    }
    if la == 0.0 || lc == 0.0 {
        // One segment is a point: it contacts when it lies on the other.
        let (p, q, r) = if la == 0.0 { (a, c, dc) } else { (c, a, da) };
        let u = (p - q).dot(r);
        let s = u / r.dot(r);
        let eps = cw_math::Tolerance::GLOBAL.equal_point / r.length();
        let proj = q + s * r;
        if (-eps..=1.0 + eps).contains(&s) && points_equal(p, proj) {
            return vec![Contact::Point(p)];
        }
        return Vec::new();
    }
    // Collinear? The offset from a to c must be parallel to the direction (or
    // zero: the segments share the start point).
    let cross = w.cross(da);
    if cross.length() > cw_math::Tolerance::GLOBAL.equal_vector * w.length() * da.length() {
        return Vec::new();
    }
    // Project both segments onto the line axis: ab spans [0, da·da], cd spans
    // the projections of c and d.
    let u_b = da.dot(da);
    let u_c = w.dot(da);
    let u_d = (d - a).dot(da);
    let lo = 0.0f64.max(u_c.min(u_d));
    let hi = u_b.min(u_c.max(u_d));
    if hi < lo {
        return Vec::new();
    }
    let at = |u: f64| a + (u / u_b) * da;
    if hi - lo > cw_math::Tolerance::GLOBAL.equal_point * da.length() {
        vec![Contact::Overlap(at(lo), at(hi))]
    } else {
        vec![Contact::Point(at(lo))]
    }
}

// ---------------------------------------------------------------------------
// helix (§8 `createHelixWire`)

/// Samples per turn of the helix's polyline approximation. The helix edge is a
/// degree-1 NURBS through these samples: the two ends are exact, the interior
/// is chordal within the sampling error (the representation is not recorded —
/// `UNCERTAIN.md` item 25).
const HELIX_SAMPLES_PER_TURN: f64 = 256.0;

/// The wire body of §8 `createHelixWire`: one edge around the axis through
/// `axis_point` along `axis_vector`, starting at `start_point` — whose distance
/// from the axis is the start radius — advancing `turns` turns (fractional turns
/// included) with `pitch` centimetres of axial rise per turn. The radius tapers
/// by `tan(taper_angle)` per unit of axial rise measured from the start (the
/// taper sign convention is not recorded — `UNCERTAIN.md` item 25). Recorded:
/// pitch 0, turns 0 and turns −1 raise a code-3 validation failure; the
/// parameter names and the non-finite checks are the crate's mapping of
/// "raises 3" onto this layer. A negative pitch runs the formula (descends) and
/// is allowed; where the taper reaches the axis mid-helix the radius continues
/// linearly through zero.
///
/// The edge is a degree-1 NURBS through a polyline approximation of the helix:
/// the start vertex is `start_point` exactly, the far vertex the helix point
/// after `turns` turns. The extent is the bounding box of the samples — the
/// builder's vertex-sampling precedent does not apply to a wire body, whose
/// only vertices are the two ends.
///
/// # Errors
/// A code-3 validation failure for `pitch`, `turns`, `taperAngle`, `axisVector`
/// or `startPoint` as described above.
pub fn build_helix_wire(
    axis_point: Point3,
    axis_vector: Vector3,
    start_point: Point3,
    pitch: f64,
    turns: f64,
    taper_angle: f64,
) -> Result<BRepBody, BRepError> {
    if !start_point.x.is_finite() || !start_point.y.is_finite() || !start_point.z.is_finite() {
        return Err(BRepError::validation("startPoint"));
    }
    // Recorded: pitch 0 raises 3. A negative pitch is not recorded either way;
    // the formula runs, so the crate allows it.
    if !pitch.is_finite() || pitch == 0.0 {
        return Err(BRepError::validation("pitch"));
    }
    // Recorded: turns 0 and turns -1 raise 3; fractional positive turns work.
    if !turns.is_finite() || turns <= 0.0 {
        return Err(BRepError::validation("turns"));
    }
    if !taper_angle.is_finite() {
        return Err(BRepError::validation("taperAngle"));
    }
    if !axis_vector.x.is_finite() || !axis_vector.y.is_finite() || !axis_vector.z.is_finite() {
        return Err(BRepError::validation("axisVector"));
    }
    let axis = axis_vector
        .try_normalized()
        .ok_or_else(|| BRepError::validation("axisVector"))?;

    // The start frame: the perpendicular offset of the start point from the
    // axis is the start radius, and its direction is the u axis, so the helix
    // starts at the parameter-0 angle. A start point on (or within a tolerance
    // of) the axis leaves u arbitrary (not recorded; the crate picks the first
    // perpendicular direction).
    let w = start_point - axis_point;
    let w_perp = w - axis * w.dot(axis);
    let r0 = w_perp.length();
    let u = w_perp.try_normalized().unwrap_or_else(|| {
        let seed = if axis.x.abs() < 0.9 {
            Vector3::X
        } else {
            Vector3::Y
        };
        (seed - axis * seed.dot(axis)).normalized()
    });
    let v = axis.cross(u);

    // The samples. Parameter t is the angle travelled; the axial rise is
    // pitch·t/2π on top of the start point's own axial offset, and the radius
    // tapers by tan(taper_angle) per unit of rise.
    let n = ((turns * HELIX_SAMPLES_PER_TURN) as usize).max(1) + 1;
    let total_angle = turns * std::f64::consts::TAU;
    let taper = taper_angle.tan();
    let z0 = w.dot(axis);
    let mut samples = Vec::with_capacity(n);
    for k in 0..n {
        let t = total_angle * (k as f64) / (n - 1) as f64;
        let rise = pitch * t / std::f64::consts::TAU;
        let radius = r0 - taper * rise;
        samples.push(
            axis_point + axis * (z0 + rise) + u * (radius * t.cos()) + v * (radius * t.sin()),
        );
    }

    let nurbs = cw_nurbs::convert::polyline(&samples)
        .map_err(|_| BRepError::internal("helix curve construction failed"))?;
    let mut topo = Topology::new();
    topo.add_body();
    let v_start = topo.add_vertex(samples[0]);
    let v_end = topo.add_vertex(samples[n - 1]);
    topo.add_edge(Curve3D::Nurbs(nurbs), v_start, v_end)
        .expect("the samples' ends match the vertices just added");
    let extent = BoundingBox3::from_points(&samples).unwrap_or(BoundingBox3::EMPTY);
    Ok(BRepBody::from_topology(topo, extent))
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
/// with is not recorded (§17 #1); the crate uses `OperationFailed`.
fn copy_failed() -> BRepError {
    BRepError::operation_failed("Body copy failed")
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
    let new_edge = out.add_edge(edge_rec.curve.clone(), start, end).ok()?;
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

/// Wraps a finished topology into a temporary body. The extent follows the crate's
/// sampling rule (from the vertices; curved geometry is not sampled, `UNCERTAIN.md`).
fn finish(topo: Topology) -> BRepBody {
    let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    BRepBody::from_topology(topo, extent)
}
