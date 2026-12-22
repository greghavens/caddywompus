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
    Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, EllipticalCone, EllipticalCylinder, Line3D,
    Plane, Sphere, Surface, Torus, conventions::circle_reference_direction,
};
use cw_math::{BoundingBox3, Matrix4, OrientedBoundingBox3, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, LoopId, LoopType, LumpId, ShellId, Topology, VertexId};

use crate::body::BRepBody;
use crate::conventions::{POINT_EQUALITY_TOL, VECTOR_EQUALITY_TOL, points_equal};
use crate::error::BRepError;

/// The squared point-equality tolerance: two points are equal when their
/// squared distance is at most this.
const POINT_EQUALITY_TOL_SQ: f64 = POINT_EQUALITY_TOL * POINT_EQUALITY_TOL;

/// The sample count of the polyline approximation used for the wire
/// self-intersection check (64 spans per curve).
const POLYLINE_SAMPLES: usize = 65;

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
    let mut parts = body.topology().parts().clone();
    for vertex in &mut parts.vertices {
        vertex.point = vertex.point.transformed(matrix);
    }
    for edge in &mut parts.edges {
        if let Some(curve) = &mut edge.curve {
            curve.transform_by(matrix)?;
        }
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

/// The temporary solid box of §8 `createBox`. The faces are added in the recorded order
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
/// ids — the divergence already registered for `createBox`. The two side loops each
/// cross the periodic seam once, so both separate the side face and both report outer.
/// The loop order bottom-then-top along the axis is not recorded.
///
/// The pointed cone's apex follows the recorded degenerate-edge example (the apex
/// "edge" of a cone, §6 edge table): a degenerate edge at `point_two`, with no curve
/// and the apex vertex at both ends, one co-edge in its own loop of the side face.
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
        // The apex: a degenerate edge, with no curve and the apex vertex at both
        // ends.
        topo.add_degenerate_edge(v_top)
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
    topo.add_coedge(edge_bottom, side_bottom_loop, false)
        .expect("the edge and loop exist");
    let side_top_loop = topo.add_loop(side).expect("the face exists");
    topo.add_coedge(edge_top, side_top_loop, false)
        .expect("the edge and loop exist");

    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(point_one, normal_bottom)?),
            shell,
        )
        .expect("the shell exists");
    let bottom_loop = topo.add_loop(bottom).expect("the face exists");
    // Each end circle runs anticlockwise about its cap's outward normal, so the
    // cap co-edge runs along it (the cap's outer loop) and the side co-edge
    // against it, keeping the side's material between the two rims: two faces
    // of a closed shell cross an edge in opposite directions.
    topo.add_coedge(edge_bottom, bottom_loop, true)
        .expect("the edge and loop exist");
    if !pointed {
        let top = topo
            .add_face(Surface::Plane(Plane::create(point_two, normal_top)?), shell)
            .expect("the shell exists");
        let top_loop = topo.add_loop(top).expect("the face exists");
        topo.add_coedge(edge_top, top_loop, true)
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
    // disk loops run each end edge forward (anticlockwise about the disk's outward
    // normal, the outer loop); the side loops run it opposed, as the two faces of a
    // closed shell crossing a shared edge require.
    let side = topo
        .add_face(side_surface, shell)
        .expect("the shell exists");
    let side_bottom_loop = topo.add_loop(side).expect("the face exists");
    topo.add_coedge(edge_bottom, side_bottom_loop, false)
        .expect("the edge and loop exist");
    let side_top_loop = topo.add_loop(side).expect("the face exists");
    topo.add_coedge(edge_top, side_top_loop, false)
        .expect("the edge and loop exist");

    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(point_one, normal_bottom)?),
            shell,
        )
        .expect("the shell exists");
    let bottom_loop = topo.add_loop(bottom).expect("the face exists");
    topo.add_coedge(edge_bottom, bottom_loop, true)
        .expect("the edge and loop exist");
    let top = topo
        .add_face(Surface::Plane(Plane::create(point_two, normal_top)?), shell)
        .expect("the shell exists");
    let top_loop = topo.add_loop(top).expect("the face exists");
    topo.add_coedge(edge_top, top_loop, true)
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
        // own rule for closed edge geometry), and curves meeting end to end
        // share the vertex there.
        let v_start = shared_vertex_at(&mut topo, start);
        let v_end = if points_equal(start, end) {
            v_start
        } else {
            shared_vertex_at(&mut topo, end)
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
// booleans (§8 `booleanOperation`): the M1 engine, planar-polygon faces only
// ---------------------------------------------------------------------------

/// The three boolean operations the M1 engine runs (§8 `booleanOperation`).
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
/// loops (the first is the outer boundary, the rest are holes — extraction
/// only ever produces one loop; the rebuild can produce more).
struct OperandFace {
    plane: Plane,
    normal: Vector3,
    origin: Point3,
    u: Vector3,
    v: Vector3,
    loops: Vec<FaceLoop>,
}

/// One operand: the faces extracted from it.
struct Operand {
    faces: Vec<OperandFace>,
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

/// True when segments `ab` and `cd` intersect, including touching and
/// collinear overlap (a local copy of `cw-topology`'s
/// `planar::segments_intersect`).
fn segments_intersect_2d(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    fn orient(ax: f64, ay: f64, bx: f64, by: f64, cx: f64, cy: f64) -> i32 {
        let v = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
        if v > 0.0 {
            1
        } else if v < 0.0 {
            -1
        } else {
            0
        }
    }
    fn between(a: f64, b: f64, c: f64) -> bool {
        a.min(b) <= c && c <= a.max(b)
    }
    let o1 = orient(a.0, a.1, b.0, b.1, c.0, c.1);
    let o2 = orient(a.0, a.1, b.0, b.1, d.0, d.1);
    let o3 = orient(c.0, c.1, d.0, d.1, a.0, a.1);
    let o4 = orient(c.0, c.1, d.0, d.1, b.0, b.1);
    if o1 != o2 && o3 != o4 {
        return true;
    }
    (o1 == 0 && between(a.0, b.0, c.0) && between(a.1, b.1, c.1))
        || (o2 == 0 && between(a.0, b.0, d.0) && between(a.1, b.1, d.1))
        || (o3 == 0 && between(c.0, d.0, a.0) && between(c.1, d.1, a.1))
        || (o4 == 0 && between(c.0, d.0, b.0) && between(c.1, d.1, b.1))
}

/// True when two closed polygons intersect: any edge pair crosses or touches,
/// or one polygon's vertices sit inside the other (a local copy of
/// `cw-topology`'s `planar::polygons_intersect`).
fn polygons_intersect_2d(a: &[(f64, f64)], b: &[(f64, f64)]) -> bool {
    if a.len() < 3 || b.len() < 3 {
        return false;
    }
    let n = a.len();
    let m = b.len();
    for i in 0..n {
        for j in 0..m {
            if segments_intersect_2d(a[i], a[(i + 1) % n], b[j], b[(j + 1) % m]) {
                return true;
            }
        }
    }
    a.iter().any(|&p| point_in_polygon_2d(p, b)) || b.iter().any(|&p| point_in_polygon_2d(p, a))
}

/// Extracts the operand faces of a topology (§8 preamble: planar faces with
/// `Line3D` boundary edges). The M1 scope refuses anything else — a non-planar
/// or curved face, a face with more than one loop, a non-line boundary edge or
/// a degenerate boundary — as an engine error; the refusals are pinned in
/// `UNCERTAIN.md`.
fn extract_operand(topo: &Topology) -> Result<Operand, BRepError> {
    let mut faces = Vec::new();
    for (fi, face) in topo.parts().faces.iter().enumerate() {
        let plane = match face.surface {
            Surface::Plane(plane) => plane,
            _ => {
                return Err(BRepError::internal(format!(
                    "boolean engine: face {fi} is not planar"
                )));
            }
        };
        let loop_ids = topo.face_loops(FaceId::new(fi as u32));
        if loop_ids.len() != 1 {
            return Err(BRepError::internal(format!(
                "boolean engine: face {fi} has {} loops; the M1 engine takes one",
                loop_ids.len()
            )));
        }
        let mut poly = Vec::new();
        for &coedge_id in topo.loop_coedges(loop_ids[0]) {
            let coedge = topo.coedge(coedge_id).expect("the co-edge exists");
            let edge = topo.edge(coedge.edge).expect("the edge exists");
            if !matches!(edge.curve, Some(Curve3D::Line(_))) {
                return Err(BRepError::internal(format!(
                    "boolean engine: face {fi} has a non-line boundary edge"
                )));
            }
            let start = topo.vertex(edge.start).expect("the vertex exists").point;
            let end = topo.vertex(edge.end).expect("the vertex exists").point;
            let (a, b) = if coedge.forward {
                (start, end)
            } else {
                (end, start)
            };
            // A repeated point (the loop seam or a degenerate step) is skipped;
            // the polygon stores each vertex once.
            if poly.last().is_some_and(|last| points_equal(*last, a)) {
                continue;
            }
            poly.push(a);
            poly.push(b);
        }
        if poly.len() >= 2
            && points_equal(
                *poly.first().expect("non-empty"),
                *poly.last().expect("non-empty"),
            )
        {
            poly.pop();
        }
        if poly.len() < 3 {
            return Err(BRepError::internal(format!(
                "boolean engine: face {fi} has a degenerate boundary"
            )));
        }
        let face_2d = OperandFace {
            plane,
            normal: plane.unit_normal(),
            origin: plane.origin(),
            u: plane.u_direction(),
            v: plane.v_direction(),
            loops: Vec::new(),
        };
        let pts: Vec<(f64, f64)> = poly.iter().map(|&p| face_2d.to2d(p)).collect();
        faces.push(OperandFace {
            loops: vec![FaceLoop { poly, pts }],
            ..face_2d
        });
    }
    Ok(Operand { faces })
}

/// Refuses coplanar faces whose polygons overlap (§8 preamble): two faces of
/// one operand on the same plane that intersect, or a face of each operand on
/// the same plane that intersect, leave the cut ambiguous. Coplanar faces that
/// do not overlap (the recorded disjoint-box probe shares the y = ±2 and
/// z = ±3 planes) pass and are handled naturally by the arrangement.
fn check_coplanar_overlaps(x: &Operand, y: &Operand) -> Result<(), BRepError> {
    let all: Vec<&OperandFace> = x.faces.iter().chain(y.faces.iter()).collect();
    for i in 0..all.len() {
        for j in i + 1..all.len() {
            let (a, b) = (all[i], all[j]);
            if !a.plane.is_coplanar_to(&b.plane) {
                continue;
            }
            let b_pts: Vec<(f64, f64)> = b.loops[0].poly.iter().map(|&p| a.to2d(p)).collect();
            if polygons_intersect_2d(&a.loops[0].pts, &b_pts) {
                return Err(BRepError::internal(
                    "boolean engine: coplanar faces overlap",
                ));
            }
        }
    }
    Ok(())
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

/// Builds one face's arrangement: the face's loop edges plus every cut line
/// clipped to a box around the face, every segment split at the points where
/// another segment crosses it or ends on it (transversal crossings,
/// T-junctions and collinear overlaps alike), endpoints snapped to shared
/// vertices within the point tolerance, degenerate and duplicate segments
/// dropped.
fn build_arrangement(face: &OperandFace, cuts: &[(Point3, Vector3)]) -> Arrangement {
    let pts = &face.loops[0].pts;
    let mut raw: Vec<((f64, f64), (f64, f64))> = Vec::new();
    for i in 0..pts.len() {
        raw.push((pts[i], pts[(i + 1) % pts.len()]));
    }
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    for &(x, y) in pts {
        xmin = xmin.min(x);
        xmax = xmax.max(x);
        ymin = ymin.min(y);
        ymax = ymax.max(y);
    }
    // The clip box holds the face strictly (the margin is positive), so
    // clipping the cut lines never changes a cell inside the face.
    const CLIP_MARGIN: f64 = 1.0;
    for &(o, d) in cuts {
        let o2 = face.to2d(o);
        let d2 = (d.dot(face.u), d.dot(face.v));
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

/// The M1 boolean engine: every face of both operands is arranged against
/// the cut lines of all operand planes lying in its plane, the arrangement's
/// cells are classified by ray-cast parity against the other operand, the
/// keep rules of the operation select the kept cells, and the result is
/// rebuilt with merged edges, shells grouped by edge sharing and lumps
/// grouped by containment.
fn boolean_impl(target: &Topology, tool: &Topology, op: BooleanOp) -> Result<Topology, BRepError> {
    let x = extract_operand(target)?;
    let y = extract_operand(tool)?;
    check_coplanar_overlaps(&x, &y)?;
    let mut planes: Vec<Plane> = Vec::with_capacity(x.faces.len() + y.faces.len());
    planes.extend(x.faces.iter().map(|f| f.plane));
    planes.extend(y.faces.iter().map(|f| f.plane));

    let mut kept: Vec<ResultFace> = Vec::new();
    for (side, operand, other) in [(0usize, &x, &y), (1, &y, &x)] {
        for face in &operand.faces {
            let cuts = cut_lines(&face.plane, &planes);
            let arr = build_arrangement(face, &cuts);
            let mut cells: Vec<(Vec<usize>, f64)> = Vec::new();
            let mut holes: Vec<(Vec<usize>, f64)> = Vec::new();
            for (cycle, area) in arrangement_cells(&arr) {
                if area > 0.0 {
                    cells.push((cycle, area));
                } else {
                    holes.push((cycle, area));
                }
            }
            // Classify every counter-clockwise cell against the other
            // operand and apply the operation's keep rule.
            let mut keep = vec![false; cells.len()];
            for (ci, (cycle, _)) in cells.iter().enumerate() {
                let pts2: Vec<(f64, f64)> = cycle.iter().map(|&i| arr.verts[i]).collect();
                let rep = interior_rep(&pts2).ok_or_else(|| {
                    BRepError::internal("boolean engine: cell without an interior point")
                })?;
                // A cell between the face's own boundary and an extended
                // cut line is not part of the face: it never survives,
                // whatever the operation's keep rule says.
                let in_face = face.contains2d(rep);
                let inside = in_face && ray_inside(face.to3d(rep), &other.faces)?;
                keep[ci] = in_face
                    && match (op, side) {
                        (BooleanOp::Subtract, 0) | (BooleanOp::Union, 0) => !inside,
                        (BooleanOp::Intersect, 0) => inside,
                        (BooleanOp::Subtract, 1) | (BooleanOp::Intersect, 1) => inside,
                        (BooleanOp::Union, 1) => !inside,
                        // The loop only iterates sides 0 and 1; the arms below
                        // keep the match exhaustive.
                        (BooleanOp::Subtract | BooleanOp::Union, _) => !inside,
                        (BooleanOp::Intersect, _) => inside,
                    };
            }
            // Every kept cell becomes a face; the clockwise cycles pair with
            // their container cell and ride along as holes.
            for (ci, (cycle, _)) in cells.iter().enumerate() {
                if !keep[ci] {
                    continue;
                }
                let mut loops: Vec<Vec<Point3>> =
                    vec![cycle.iter().map(|&i| face.to3d(arr.verts[i])).collect()];
                for (hole_cycle, _) in &holes {
                    let hole2: Vec<(f64, f64)> = hole_cycle.iter().map(|&i| arr.verts[i]).collect();
                    let Some(rep) = interior_rep(&hole2) else {
                        continue; // a hole without an interior point: degenerate
                    };
                    // The innermost (smallest-area) cell that strictly
                    // contains the hole's representative point.
                    let mut container: Option<(usize, f64)> = None;
                    for (cj, (cyc, area)) in cells.iter().enumerate() {
                        let pts: Vec<(f64, f64)> = cyc.iter().map(|&i| arr.verts[i]).collect();
                        if cw_topology::planar::point_in_polygon(rep, &pts)
                            && container.is_none_or(|(_, a)| *area < a)
                        {
                            container = Some((cj, *area));
                        }
                    }
                    if container.is_some_and(|(cj, _)| cj == ci) {
                        loops.push(
                            hole_cycle
                                .iter()
                                .map(|&i| face.to3d(arr.verts[i]))
                                .collect(),
                        );
                    }
                }
                // Difference keeps the tool's pieces inside the target with
                // flipped normals: the kept material faces away from the tool.
                let plane = if op == BooleanOp::Subtract && side == 1 {
                    Plane::create(face.origin, -face.normal)
                        .map_err(|_| BRepError::internal("boolean engine: flipped plane"))?
                } else {
                    face.plane
                };
                kept.push(ResultFace {
                    plane,
                    loops: orient_loops(&plane, loops),
                });
            }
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
                        let start = topo.edge(edge).expect("the edge exists").start;
                        segs.push((edge, start == va));
                    }
                    None => {
                        // The edge's curve runs between the stored vertex
                        // positions, so the endpoints match the vertices
                        // exactly (the loop points may differ within the
                        // point tolerance).
                        let pa = topo.parts().vertices[va.index() as usize].point;
                        let pb = topo.parts().vertices[vb.index() as usize].point;
                        let curve = Curve3D::Line(Line3D::create(pa, pb).map_err(|_| {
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

    // A shell is closed when every edge incident to its faces is used by
    // exactly two faces (here: two face uses).
    let mut closed: Vec<bool> = Vec::with_capacity(comp_faces.len());
    for members in &comp_faces {
        let mut ok = true;
        let mut seen: HashSet<EdgeId> = HashSet::new();
        for &fi in members {
            for segs in &face_segs[fi] {
                for &(edge, _) in segs {
                    if seen.insert(edge) {
                        let users = edge_users.get(&edge).map_or(0, Vec::len);
                        if users != 2 {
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

/// §8 `booleanOperation` with `BooleanType::Difference`: the target's pieces
/// outside the tool, plus the tool's pieces inside the target with flipped
/// normals.
pub fn boolean_subtract(target: &Topology, tool: &Topology) -> Result<Topology, BRepError> {
    boolean_impl(target, tool, BooleanOp::Subtract)
}

/// §8 `booleanOperation` with `BooleanType::Intersection`.
pub fn boolean_intersect(target: &Topology, tool: &Topology) -> Result<Topology, BRepError> {
    boolean_impl(target, tool, BooleanOp::Intersect)
}

/// §8 `booleanOperation` with `BooleanType::Union`.
pub fn boolean_union(target: &Topology, tool: &Topology) -> Result<Topology, BRepError> {
    boolean_impl(target, tool, BooleanOp::Union)
}

// ---------------------------------------------------------------------------
// helix (§8 `createHelixWire`)

/// Samples per turn of the helix's polyline approximation. The helix edge is a
/// degree-1 NURBS through these samples: the two ends are exact, the interior
/// is chordal within the sampling error (the representation is not recorded —
/// `UNCERTAIN.md` item 15).
const HELIX_SAMPLES_PER_TURN: f64 = 256.0;

/// The wire body of §8 `createHelixWire`: one edge around the axis through
/// `axis_point` along `axis_vector`, starting at `start_point` — whose distance
/// from the axis is the start radius — advancing `turns` turns (fractional turns
/// included) with `pitch` centimetres of axial rise per turn. The radius tapers
/// by `tan(taper_angle)` per unit of axial rise measured from the start (the
/// taper sign convention is not recorded — `UNCERTAIN.md` item 15). Recorded:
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
// plane section (§8 `planeIntersection`)

/// The plane section of §8 `planeIntersection`: the section curves of `body`
/// with `plane`, as a wire body (free edges, no faces). A planar face is cut
/// along the line where the two planes meet: the crossings of its loop edges
/// with the section plane are projected onto that line, sorted, deduplicated
/// and paired into consecutive segments — the pairing convention is open
/// (`UNCERTAIN.md` item 10). A non-planar face keeps the geometry library's
/// surface-intersection curves as edges (their trimming is open). Hits that
/// cannot become bounded edges — a tangency point, a line along a cylinder
/// axis — are skipped. The separation boundary from the unit-box records: the
/// section succeeds iff the distance from the plane to the body's extent is
/// below [`POINT_EQUALITY_TOL`] (strict).
///
/// # Errors
/// Code 2 ([`BRepError::internal`]) when the plane is separated from the
/// body's extent; code 3 ([`BRepError::validation`]) for `plane` when its
/// normal has zero length; internal errors when a section curve cannot
/// become an edge.
pub fn plane_intersection(body: &BRepBody, plane: &Plane) -> Result<BRepBody, BRepError> {
    if body.bounding_box().is_empty() {
        // No extent to section: the wire body comes back empty.
        return Ok(BRepBody::new_empty());
    }
    let n = plane.normal();
    if n.is_zero_length() {
        return Err(BRepError::validation("plane"));
    }
    let n = n / n.length();
    // The extent's projection interval along the unit normal, relative to the
    // plane origin: the section succeeds iff the interval comes within the
    // point tolerance of the plane (the unit-box records, strict below).
    let extent = body.bounding_box();
    let support = 0.5
        * ((extent.max.x - extent.min.x).abs() * n.x.abs()
            + (extent.max.y - extent.min.y).abs() * n.y.abs()
            + (extent.max.z - extent.min.z).abs() * n.z.abs());
    let mid = (extent.center() - plane.origin()).dot(n);
    let dmin = mid - support;
    let dmax = mid + support;
    let distance = if dmax < 0.0 {
        -dmax
    } else if dmin > 0.0 {
        dmin
    } else {
        0.0
    };
    if distance >= POINT_EQUALITY_TOL {
        return Err(BRepError::internal("plane separated from the body"));
    }
    let mut topo = Topology::new();
    // The wire body owns the free edges; it has no lumps, but the body must
    // exist (the topology's first body is the one a `BRepBody` refers to).
    topo.add_body();
    let mut section_points: Vec<Point3> = Vec::new();
    for face_id in body.faces() {
        let Some(face) = body.face(face_id) else {
            continue;
        };
        match &face.surface {
            Surface::Plane(face_plane) => {
                let Some(line) = plane.intersect_with_plane(face_plane) else {
                    // Parallel (or coplanar): the face gives no section line.
                    continue;
                };
                // The loop edges' crossings with the section plane, projected
                // onto the section line's parameter.
                let mut params: Vec<(f64, Point3)> = Vec::new();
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
                        let Some(curve) = edge.curve.as_ref() else {
                            continue;
                        };
                        for &p in plane.intersect_with_curve(curve).as_slice() {
                            let t = (p - line.origin()).dot(line.direction());
                            params.push((t, p));
                        }
                    }
                }
                params.sort_by(|a, b| a.0.total_cmp(&b.0));
                params.dedup_by(|a, b| points_equal(a.1, b.1));
                // Pair consecutive points into segments (item 10).
                for pair in params.windows(2) {
                    let (a, b) = (pair[0].1, pair[1].1);
                    if points_equal(a, b) {
                        continue;
                    }
                    let segment =
                        Line3D::create(a, b).map_err(|_| BRepError::internal("section segment"))?;
                    add_curve_edge(&mut topo, &Curve3D::Line(segment))?;
                    section_points.push(a);
                    section_points.push(b);
                }
            }
            _ => {
                // A non-planar face: the surface-intersection curves.
                let Ok(hits) = plane.intersect_with_surface(&face.surface) else {
                    // Parallel planes fail here, as in Fusion.
                    continue;
                };
                for hit in hits.as_slice() {
                    let cw_geom::SurfaceIntersection::Curve(curve) = hit else {
                        // A tangency point: not an edge.
                        continue;
                    };
                    if let Ok((start, end)) = curve_endpoints(curve) {
                        add_curve_edge(&mut topo, curve)?;
                        section_points.push(start);
                        section_points.push(end);
                    }
                }
            }
        }
    }
    let extent = BoundingBox3::from_points(&section_points).unwrap_or(BoundingBox3::EMPTY);
    Ok(BRepBody::from_topology(topo, extent))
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
    /// The wire's circle, when the wire is exactly one closed circle edge —
    /// a pair of circle wires gets the exact overlap test.
    circle: Option<(Point3, f64)>,
}

/// The smallest cross-product length that counts as three non-collinear
/// points when fitting the shared plane (world-scale; the recorded wires are
/// unit-scale circles).
const PLANE_FIT_MIN_CROSS: f64 = 1e-9;

/// The closed planar wires of the input bodies (§8 `createFaceFromPlanarWires`):
/// every edge of every body, grouped into connected components. Each component
/// must be a single closed loop — every one of its vertices has degree two —
/// the recorded "closed wire" requirement; an open chain or a higher-degree
/// vertex is rejected as a code-3 validation failure for `wireBodies`.
fn collect_planar_wires(bodies: &[BRepBody]) -> Result<Vec<PlanarWire>, BRepError> {
    let mut wires = Vec::new();
    for body in bodies {
        // Junction positions: the wire body's edges may carry separate
        // vertices at the same point (the wire builder gives every curve its
        // own end vertices), so edges are grouped by their end positions,
        // not by vertex ids.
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
        for (_, s, e) in &edge_list {
            let ra = find_root(&mut parent, position_of(&positions, *s));
            let rb = find_root(&mut parent, position_of(&positions, *e));
            if ra != rb {
                parent[rb] = ra;
            }
        }
        let mut components: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (ei, (_, s, _)) in edge_list.iter().enumerate() {
            let root = find_root(&mut parent, position_of(&positions, *s));
            components.entry(root).or_default().push(ei);
        }
        for comp in components.values() {
            // Every junction of the component must have degree two: a single
            // closed loop (a closed edge contributes twice at its one
            // junction).
            for &ei in comp {
                let (_, s, e) = &edge_list[ei];
                if adjacency[position_of(&positions, *s)].len() != 2
                    || adjacency[position_of(&positions, *e)].len() != 2
                {
                    return Err(BRepError::validation("wireBodies"));
                }
            }
            // Walk the loop: start at the first edge and leave each edge at
            // the junction the walk arrives at; the co-edge direction records
            // whether the walk runs the edge forwards or backwards.
            let mut used = vec![false; edge_list.len()];
            used[comp[0]] = true;
            let mut ordered: Vec<(usize, bool)> = vec![(comp[0], true)];
            let mut cur = position_of(&positions, edge_list[comp[0]].2);
            while let Some(e) = adjacency[cur].iter().copied().find(|&e| !used[e]) {
                used[e] = true;
                let (s, t) = (edge_list[e].1, edge_list[e].2);
                if position_of(&positions, s) == cur {
                    ordered.push((e, true));
                    cur = position_of(&positions, t);
                } else {
                    ordered.push((e, false));
                    cur = position_of(&positions, s);
                }
            }
            if ordered.len() != comp.len() {
                // Degree two and connected, so the walk covers the component;
                // a mismatch would mean it is not one loop.
                return Err(BRepError::validation("wireBodies"));
            }
            // Sample the loop in walk order: each edge's polyline, reversed
            // when the walk runs the edge backwards, junction duplicates
            // removed, the closing duplicate removed at the end.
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
                if !points.is_empty() && points_equal(*points.last().expect("non-empty"), seg[0]) {
                    seg.remove(0);
                }
                points.extend(seg);
            }
            if points.len() > 1 && points_equal(points[0], *points.last().expect("non-empty")) {
                points.pop();
            }
            if points.is_empty() {
                return Err(BRepError::validation("wireBodies"));
            }
            let circle = match (edges.len(), edges.first()) {
                (1, Some((Curve3D::Circle(c), _))) => Some((c.center(), c.radius())),
                _ => None,
            };
            wires.push(PlanarWire {
                edges,
                points,
                plane_points: Vec::new(),
                circle,
            });
        }
    }
    Ok(wires)
}

/// The local index of the junction position `p`, creating it when absent
/// (positions equal within the point tolerance are the one junction).
fn position_index(
    positions: &mut Vec<Point3>,
    parent: &mut Vec<usize>,
    adjacency: &mut Vec<Vec<usize>>,
    p: Point3,
) -> usize {
    if let Some(i) = positions.iter().position(|&q| points_equal(q, p)) {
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
fn position_of(positions: &[Point3], p: Point3) -> usize {
    positions
        .iter()
        .position(|&q| points_equal(q, p))
        .expect("the edge's junction position was registered")
}

/// The shared plane of the wires: the first wire with three non-collinear
/// sample points gives it (origin, unit normal). `None` when no wire carries
/// such a triple — the wires are degenerate and no plane can be fitted.
fn fit_plane(wires: &[PlanarWire]) -> Option<(Point3, Vector3)> {
    for wire in wires {
        let pts = &wire.points;
        for i in 1..pts.len() {
            for j in i + 1..pts.len() {
                let cross = (pts[i] - pts[0]).cross(pts[j] - pts[0]);
                if cross.length() > PLANE_FIT_MIN_CROSS {
                    return Some((pts[0], cross.normalized()));
                }
            }
        }
    }
    None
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
/// Face order: descending nesting depth of the face's outer wire, then input
/// order — the order-independent rule that reproduces the recorded (3, 2, 1)
/// and (3, 1, 2) outcomes. Within a face the hole loops come first and the
/// outer loop last (recorded), holes in input order.
///
/// The result is a sheet: one lump with one open shell (§7.2). Fusion also
/// marks it double-sided (`makeSheetDoubleSided`); cw-brep has no
/// double-sided representation, a divergence noted rather than pinned.
///
/// Overlap is exact for two circle wires (centre distance against the radius
/// sum and difference, within the vector tolerance) and goes through the 2D
/// polyline approximation otherwise, so a tangency of two non-circle wires can
/// be missed. The extent samples the wires' points: for circle wires the
/// 65-sample polygon reaches the extreme coordinates the samples cover, but
/// the rule is approximate in general.
///
/// # Errors
/// Code 3 (`wireBodies`) when a wire is not a single closed loop, when the
/// wires are not coplanar, or when two wires cross or touch — the recorded
/// centre separations 1 and 2 both raise 3. A self-crossing wire is also
/// rejected (unrecorded; pinned in `UNCERTAIN.md`), as is a wire whose curves
/// cannot be sampled. No wires at all gives the empty body (unrecorded;
/// pinned).
pub fn build_face_from_planar_wires(wire_bodies: &[BRepBody]) -> Result<BRepBody, BRepError> {
    let mut wires = collect_planar_wires(wire_bodies)?;
    if wires.is_empty() {
        return Ok(BRepBody::new_empty());
    }
    // A wire that crosses itself is rejected: the faces it would bound are
    // not well-defined (the record does not say; pinned in `UNCERTAIN.md`).
    for wire in &wires {
        let mut closed = wire.points.clone();
        if let Some(&first) = closed.first() {
            closed.push(first);
        }
        if polyline_self_crosses(&closed) {
            return Err(BRepError::validation("wireBodies"));
        }
    }
    let (origin, normal) = fit_plane(&wires).ok_or_else(|| BRepError::validation("wireBodies"))?;
    // Coplanarity: every sample within the point tolerance of the plane.
    for wire in &wires {
        for &p in &wire.points {
            if (p - origin).dot(normal).abs() > POINT_EQUALITY_TOL {
                return Err(BRepError::validation("wireBodies"));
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
    // Non-overlap: exact for circle pairs, the 2D polygons otherwise. Any
    // contact — crossing or tangency — is the recorded raise-3 case.
    for i in 0..wires.len() {
        for j in i + 1..wires.len() {
            let overlap = match (&wires[i].circle, &wires[j].circle) {
                (Some((c1, r1)), Some((c2, r2))) => {
                    let d = (*c1 - *c2).length();
                    let m = VECTOR_EQUALITY_TOL;
                    d <= r1 + r2 + m && d >= (r1 - r2).abs() - m
                }
                _ => polygons_intersect_2d(&wires[i].plane_points, &wires[j].plane_points),
            };
            if overlap {
                return Err(BRepError::validation("wireBodies"));
            }
        }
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
    let lump = topo.add_lump(body).expect("the body was just added");
    // A sheet is an open shell (§7.2).
    let shell = topo
        .add_shell(lump, false)
        .expect("the lump was just added");
    let plane = Plane::create(origin, normal).map_err(|_| BRepError::internal("sheet plane"))?;
    for &i in &face_order {
        let face = topo
            .add_face(Surface::Plane(plane), shell)
            .map_err(|_| BRepError::internal("sheet face"))?;
        // The holes first, then the outer loop (recorded: the annulus lists
        // the inner loop first). A loop's role comes from its winding, so each
        // wire is run anticlockwise about the plane normal for the outer loop
        // and clockwise for a hole, whatever its own direction.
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
    let all_points: Vec<Point3> = wires
        .iter()
        .flat_map(|w| w.points.iter().copied())
        .collect();
    let extent = BoundingBox3::from_points(&all_points).unwrap_or(BoundingBox3::EMPTY);
    Ok(BRepBody::from_topology(topo, extent))
}

/// The vertex at `p`, creating it when the wire does not carry it yet (the
/// loop's consecutive edges share their junction positions).
fn vertex_at(verts: &mut Vec<(Point3, VertexId)>, topo: &mut Topology, p: Point3) -> VertexId {
    if let Some(&(_, vid)) = verts.iter().find(|&&(q, _)| points_equal(q, p)) {
        return vid;
    }
    let vid = topo.add_vertex(p);
    verts.push((p, vid));
    vid
}

/// §8 `createRuledSurface(sectionOne, sectionTwo)`: the ruled sheet between
/// two wire bodies. The edges of the two wires are matched by index — pairs
/// up to the smaller count, the surplus edges dropped (the matching rule is
/// not recorded; pinned in `UNCERTAIN.md`) — and each matched pair becomes
/// one bilinear face: the NURBS surface with the two section segments as
/// control-point rows and the two rulings as the V-direction. The sheet is
/// one open shell in one lump; the sections and the rulings are its boundary
/// edges (merged across faces, like the boolean engine's rebuild).
///
/// The M1 engine takes straight section edges; any other curve type is an
/// internal error (code 2), as are zero-length sections (pinned).
pub fn ruled_surface(
    section_one: &BRepBody,
    section_two: &BRepBody,
) -> Result<BRepBody, BRepError> {
    let edges_one: Vec<Curve3D> = section_one
        .edges()
        .iter()
        .filter_map(|&id| section_one.edge(id).and_then(|edge| edge.curve.clone()))
        .collect();
    let edges_two: Vec<Curve3D> = section_two
        .edges()
        .iter()
        .filter_map(|&id| section_two.edge(id).and_then(|edge| edge.curve.clone()))
        .collect();
    if edges_one.is_empty() {
        return Err(BRepError::validation("sectionOne"));
    }
    if edges_two.is_empty() {
        return Err(BRepError::validation("sectionTwo"));
    }
    let pairs = edges_one.len().min(edges_two.len());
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
    // Identical segments across faces become one edge (the engine's merge).
    let mut edge_map: HashMap<(u32, u32), EdgeId> = HashMap::new();
    for i in 0..pairs {
        let Curve3D::Line(one) = &edges_one[i] else {
            return Err(BRepError::internal(
                "ruled engine: the M1 section edges must be straight",
            ));
        };
        let Curve3D::Line(two) = &edges_two[i] else {
            return Err(BRepError::internal(
                "ruled engine: the M1 section edges must be straight",
            ));
        };
        let (a_start, a_end) =
            curve_endpoints(&Curve3D::Line(*one)).map_err(|_| BRepError::internal("ruled ends"))?;
        let (b_start, b_end) =
            curve_endpoints(&Curve3D::Line(*two)).map_err(|_| BRepError::internal("ruled ends"))?;
        if points_equal(a_start, a_end) || points_equal(b_start, b_end) {
            return Err(BRepError::internal(
                "ruled engine: the section edges must not be degenerate",
            ));
        }
        // The bilinear patch: U runs along the first section, V along the
        // ruling. U-major control points: [a_start, b_start, a_end, b_end].
        let points = [a_start, b_start, a_end, b_end];
        let knots = [0.0, 0.0, 1.0, 1.0];
        let surface = cw_nurbs::NurbsSurface::create(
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
        .map_err(|_| BRepError::internal("ruled surface"))?;
        let face = topo
            .add_face(Surface::Nurbs(surface), shell)
            .map_err(|_| BRepError::internal("ruled face"))?;
        let loop_id = topo
            .add_loop(face)
            .map_err(|_| BRepError::internal("ruled loop"))?;
        // The boundary walk: along the first section, across the end ruling,
        // back along the second section, across the start ruling.
        for (from, to) in [
            (a_start, a_end),
            (a_end, b_end),
            (b_end, b_start),
            (b_start, a_start),
        ] {
            let va = vertex_at(&mut verts, &mut topo, from);
            let vb = vertex_at(&mut verts, &mut topo, to);
            if va == vb {
                // A zero-length step (coincident sections): the loop repeats
                // the vertex, as in the engine's rebuild.
                continue;
            }
            let (lo, hi) = (va.index().min(vb.index()), va.index().max(vb.index()));
            match edge_map.get(&(lo, hi)) {
                Some(&edge) => {
                    let start = topo.edge(edge).expect("the edge exists").start;
                    topo.add_coedge(edge, loop_id, start == va)
                        .map_err(|_| BRepError::internal("ruled coedge"))?;
                }
                None => {
                    let pa = topo.parts().vertices[va.index() as usize].point;
                    let pb = topo.parts().vertices[vb.index() as usize].point;
                    let curve = Curve3D::Line(
                        Line3D::create(pa, pb)
                            .map_err(|_| BRepError::internal("ruled engine: zero-length edge"))?,
                    );
                    let edge = topo
                        .add_edge(curve, va, vb)
                        .map_err(|_| BRepError::internal("ruled edge"))?;
                    edge_map.insert((lo, hi), edge);
                    topo.add_coedge(edge, loop_id, true)
                        .map_err(|_| BRepError::internal("ruled coedge"))?;
                }
            }
        }
    }
    let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    Ok(BRepBody::from_topology(topo, extent))
}

// ---------------------------------------------------------------------------
// imprintOverlapBodies (§8)
// ---------------------------------------------------------------------------

/// One overlapping face pair of the two operands, with the cut lines that
/// split each side's face: the intersection line of the two planes for a
/// transverse pair, the partner's boundary edges for a coplanar pair.
struct OverlapPair {
    /// The operand face index in the first body.
    one: usize,
    /// The operand face index in the second body.
    two: usize,
    /// The cuts that split the first body's face.
    cuts_one: Vec<(Point3, Vector3)>,
    /// The cuts that split the second body's face.
    cuts_two: Vec<(Point3, Vector3)>,
}

/// One split cell of an imprinted face: its loops (the outer boundary first)
/// as oriented 3D point lists, like the boolean rebuild's kept faces.
struct SplitCell {
    loops: Vec<Vec<Point3>>,
}

/// The parameter interval (along the line `o + t·d`, `d` unit) in which the
/// line lies inside the face's polygon: the parameters of the line's
/// crossings with the polygon's boundary edges, from the first to the last.
/// `None` when the line misses the polygon. The interval is exact for a
/// convex polygon (the engine's operands are boxes and planes); for a
/// concave one the first-to-last crossing span over-approximates the
/// interior.
fn line_polygon_interval(face: &OperandFace, o: Point3, d: Vector3) -> Option<(f64, f64)> {
    let (ox, oy) = face.to2d(o);
    let (dx, dy) = (d.dot(face.u), d.dot(face.v));
    let mut ts: Vec<f64> = Vec::new();
    for loop_ in &face.loops {
        let n = loop_.poly.len();
        for i in 0..n {
            let a = loop_.poly[i];
            let b = loop_.poly[(i + 1) % n];
            let (ax, ay) = face.to2d(a);
            let (bx, by) = face.to2d(b);
            // The 2D crossing of the line with the edge: `t` along the line,
            // `s` along the edge (kept when the edge holds the crossing).
            let cross = dx * (by - ay) - dy * (bx - ax);
            if cross.abs() <= f64::EPSILON {
                continue; // a parallel edge: no crossing
            }
            let t = ((ax - ox) * (by - ay) - (ay - oy) * (bx - ax)) / cross;
            let s = ((ax - ox) * dy - (ay - oy) * dx) / cross;
            if (0.0..=1.0).contains(&s) {
                ts.push(t);
            }
        }
    }
    if ts.len() < 2 {
        return None;
    }
    ts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    Some((ts[0], ts[ts.len() - 1]))
}

/// True when the 3D point `p` lies on the operand face `g`: within the
/// tolerance of its plane and inside or on its boundary polygon.
fn point_on_face(p: Point3, g: &OperandFace, ptol: f64) -> bool {
    if g.plane.distance_to(p) > ptol {
        return false;
    }
    let q = g.to2d(p);
    point_in_polygon_2d(q, &g.loops[0].pts) || g.near_boundary2d(q)
}

/// The overlapping face pairs of the two operands: a transverse pair whose
/// planes cross inside both polygons, and — with `imprint_coincident_edges` —
/// a coplanar pair whose polygons intersect. Each pair carries the cut lines
/// that split its faces.
fn overlap_pairs(
    x: &Operand,
    y: &Operand,
    imprint_coincident_edges: bool,
    ptol: f64,
) -> Vec<OverlapPair> {
    let mut pairs = Vec::new();
    for (i, f) in x.faces.iter().enumerate() {
        for (j, g) in y.faces.iter().enumerate() {
            let Some(line) = f.plane.intersect_with_plane(&g.plane) else {
                // Parallel planes: the coplanar case, gated by the flag.
                if !imprint_coincident_edges || f.plane.distance_to(g.origin) > ptol {
                    continue;
                }
                let g_poly: Vec<(f64, f64)> = g.loops[0].poly.iter().map(|&p| f.to2d(p)).collect();
                if !polygons_intersect_2d(&f.loops[0].pts, &g_poly) {
                    continue;
                }
                pairs.push(OverlapPair {
                    one: i,
                    two: j,
                    cuts_one: loop_cut_lines(g),
                    cuts_two: loop_cut_lines(f),
                });
                continue;
            };
            let raw = line.raw_direction();
            let len = raw.length();
            if len <= f64::EPSILON {
                continue;
            }
            let d = raw * (1.0 / len);
            let o = line.origin();
            // The pair overlaps when the line crosses both polygons inside
            // them: the two crossing intervals have a common span.
            let (Some(iv_f), Some(iv_g)) = (
                line_polygon_interval(f, o, d),
                line_polygon_interval(g, o, d),
            ) else {
                continue;
            };
            let lo = iv_f.0.max(iv_g.0);
            let hi = iv_f.1.min(iv_g.1);
            if hi - lo <= ptol {
                continue;
            }
            // The overlap must reach into at least one face's interior: a
            // pair whose crossing span only runs along both polygons'
            // boundaries is a grazing contact (two bodies sharing a face),
            // not an overlap. The midpoint of the common span decides.
            let mid = o + d * ((lo + hi) * 0.5);
            if !point_in_polygon_2d(f.to2d(mid), &f.loops[0].pts)
                && !point_in_polygon_2d(g.to2d(mid), &g.loops[0].pts)
            {
                continue;
            }
            let cut = (o, d);
            pairs.push(OverlapPair {
                one: i,
                two: j,
                cuts_one: vec![cut],
                cuts_two: vec![cut],
            });
        }
    }
    pairs
}

/// The boundary edges of a face's loops as cut lines: each polygon edge, so
/// a coplanar partner splits this face along them.
fn loop_cut_lines(face: &OperandFace) -> Vec<(Point3, Vector3)> {
    let mut out = Vec::new();
    for loop_ in &face.loops {
        let n = loop_.poly.len();
        for i in 0..n {
            let a = loop_.poly[i];
            let b = loop_.poly[(i + 1) % n];
            out.push((a, b - a));
        }
    }
    out
}

/// The split cells of one operand face: its arrangement under the cuts, every
/// cell whose interior point lies inside the face kept, each as a single
/// oriented loop. Imprint splits the face and removes nothing, so no holes
/// arise; only the counter-clockwise (bounded) cycles are cells — the
/// clockwise cycles are the unbounded face traced over the same vertices.
/// A cut line coinciding with the face's boundary clips to a segment partly
/// outside it, and the walk can trace degenerate cycles over those stubs:
/// cycles without an interior point are not regions of the face and are
/// dropped, never cells.
fn imprint_face(
    face: &OperandFace,
    cuts: &[(Point3, Vector3)],
) -> Result<Vec<SplitCell>, BRepError> {
    let arr = build_arrangement(face, cuts);
    let mut kept = Vec::new();
    for (cycle, area) in arrangement_cells(&arr) {
        if area <= 0.0 {
            continue; // the unbounded face's mirror cycle
        }
        let pts2: Vec<(f64, f64)> = cycle.iter().map(|&i| arr.verts[i]).collect();
        let Some(rep) = interior_rep(&pts2) else {
            continue; // a degenerate cycle over the stubs: not a cell
        };
        if !face.contains2d(rep) {
            continue; // a cell between the face's boundary and the cuts
        }
        let loop3: Vec<Point3> = cycle.iter().map(|&i| face.to3d(arr.verts[i])).collect();
        kept.push(SplitCell {
            loops: orient_loops(&face.plane, vec![loop3]),
        });
    }
    if kept.is_empty() {
        return Err(BRepError::internal(
            "imprint engine: face produced no cells",
        ));
    }
    Ok(kept)
}

/// The cell of a split face the arrays report: the first cell whose centroid
/// lies strictly inside the other operand — or, with the coincident-edge
/// imprint, the first cell with a vertex on the other operand's boundary —
/// else the face's first cell (the pair still reports a face).
fn choice_of(
    cells: &[SplitCell],
    other: &[OperandFace],
    imprint_coincident_edges: bool,
    ptol: f64,
) -> Result<usize, BRepError> {
    for (ci, cell) in cells.iter().enumerate() {
        let mut inside = false;
        let mut touching = false;
        for loop_ in &cell.loops {
            let n = loop_.len();
            if n == 0 {
                continue;
            }
            // The cell's centroid as its interior representative.
            let first = loop_[0];
            let mut acc = Vector3::new(0.0, 0.0, 0.0);
            for &p in loop_ {
                acc += p - first;
            }
            let rep = first + acc * (1.0 / n as f64);
            // A representative on a face of the other operand has undefined
            // ray parity (the coplanar-face instability): it is not strictly
            // inside; the touching check below covers the coincident case.
            let on_other = other.iter().any(|g| point_on_face(rep, g, ptol));
            if !on_other && ray_inside(rep, other)? {
                inside = true;
            }
            if imprint_coincident_edges && !touching {
                touching = loop_
                    .iter()
                    .any(|&v| other.iter().any(|g| point_on_face(v, g, ptol)));
            }
        }
        if inside || touching {
            return Ok(ci);
        }
    }
    Ok(0)
}

/// The (edge, forward) segments of one split cell's boundary loops: per cell,
/// per loop, the segments the loops trace on the merged edge set.
type CellSegments = Vec<Vec<(EdgeId, bool)>>;

/// The result topology of one imprinted body: the input's lumps and shells
/// (same order, same closed flags), every input face replaced by its split
/// cells, and vertices and edges merged across faces exactly as the boolean
/// rebuild does — identical 3D segments become one edge with two co-edges.
fn imprint_body(
    topo_in: &Topology,
    operand: &Operand,
    split: &[Vec<SplitCell>],
) -> Result<(Topology, Vec<Vec<FaceId>>), BRepError> {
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
    // Vertices and merged edges first: identical 3D segments across faces
    // become one edge with two co-edges (the boolean rebuild's pass).
    let mut edge_map: HashMap<(u32, u32), EdgeId> = HashMap::new();
    // Per input face, per split cell, per loop: the (edge, forward) segments.
    let mut face_segs: Vec<Vec<CellSegments>> = Vec::with_capacity(split.len());
    for cells in split {
        let mut face_cells: Vec<CellSegments> = Vec::with_capacity(cells.len());
        for cell in cells {
            let mut cell_loops: Vec<Vec<(EdgeId, bool)>> = Vec::with_capacity(cell.loops.len());
            for loop_ in &cell.loops {
                let mut segs: Vec<(EdgeId, bool)> = Vec::new();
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
                            let start = topo.edge(edge).expect("the edge exists").start;
                            segs.push((edge, start == va));
                        }
                        None => {
                            let pa = topo.parts().vertices[va.index() as usize].point;
                            let pb = topo.parts().vertices[vb.index() as usize].point;
                            let curve = Curve3D::Line(Line3D::create(pa, pb).map_err(|_| {
                                BRepError::internal("imprint engine: zero-length edge")
                            })?);
                            let edge = topo
                                .add_edge(curve, va, vb)
                                .map_err(|_| BRepError::internal("imprint engine: add_edge"))?;
                            edge_map.insert((lo, hi), edge);
                            segs.push((edge, true));
                        }
                    }
                }
                cell_loops.push(segs);
            }
            face_cells.push(cell_loops);
        }
        face_segs.push(face_cells);
    }
    // One face per split cell, in its input face's shell.
    let mut face_ids: Vec<Vec<FaceId>> = Vec::with_capacity(split.len());
    for (fi, cells) in split.iter().enumerate() {
        let shell = shell_map[topo_in.parts().faces[fi].shell.index() as usize];
        let mut ids: Vec<FaceId> = Vec::with_capacity(cells.len());
        for (ci, _cell) in cells.iter().enumerate() {
            let face = topo
                .add_face(Surface::Plane(operand.faces[fi].plane), shell)
                .map_err(|_| BRepError::internal("imprint engine: add_face"))?;
            for loop_segs in &face_segs[fi][ci] {
                let loop_id = topo
                    .add_loop(face)
                    .map_err(|_| BRepError::internal("imprint engine: add_loop"))?;
                for &(edge, forward) in loop_segs {
                    topo.add_coedge(edge, loop_id, forward)
                        .map_err(|_| BRepError::internal("imprint engine: add_coedge"))?;
                }
            }
            ids.push(face);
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

/// The pairs of edges of the two result bodies whose segments coincide within
/// the tolerance — the overlapping-edge arrays, parallel by construction.
fn coincident_edges(
    segs_one: &[(EdgeId, Point3, Point3)],
    segs_two: &[(EdgeId, Point3, Point3)],
    ptol: f64,
) -> (Vec<EdgeId>, Vec<EdgeId>) {
    let mut one = Vec::new();
    let mut two = Vec::new();
    for &(id1, a1, b1) in segs_one {
        for &(id2, a2, b2) in segs_two {
            let fwd = (a1 - a2).length() <= ptol && (b1 - b2).length() <= ptol;
            let rev = (a1 - b2).length() <= ptol && (b1 - a2).length() <= ptol;
            if fwd || rev {
                one.push(id1);
                two.push(id2);
            }
        }
    }
    (one, two)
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
/// into the results; their faces are split along the boundaries of the
/// regions where they overlap. The four entity arrays are parallel — index
/// `i` of one array overlaps index `i` of the other.
///
/// The face arrays hold one result face per overlapping operand-face pair:
/// the first split cell of the pair's face that lies inside (or, with the
/// coincident-edge imprint, touches) the other operand, else the face's
/// first cell. The edge arrays hold the pairs of result edges whose segments
/// coincide across the two bodies. The tolerance selects the coincidence
/// tolerance: the recorded default `0.0` uses the kernel's point tolerance;
/// a positive finite value replaces it (how Fusion applies a non-zero
/// tolerance is unrecorded — `UNCERTAIN.md`).
///
/// The M1 planar engine takes the boolean engine's operand classes (planar,
/// single-loop faces with line boundaries); anything else is a code-2
/// internal error.
pub fn imprint_overlap_bodies(
    body_one: &BRepBody,
    body_two: &BRepBody,
    imprint_coincident_edges: bool,
    tolerance: f64,
) -> Result<ImprintResult, BRepError> {
    let ptol = if tolerance.is_finite() && tolerance > 0.0 {
        tolerance
    } else {
        POINT_EQUALITY_TOL
    };
    // The inputs are never modified: both bodies are copied and carry their
    // assembly-context transform into the results (§8).
    let mut one = copy_body(body_one);
    transform_body(&mut one, &body_one.assembly_transform())?;
    let mut two = copy_body(body_two);
    transform_body(&mut two, &body_two.assembly_transform())?;
    let x = extract_operand(one.topology())?;
    let y = extract_operand(two.topology())?;
    let pairs = overlap_pairs(&x, &y, imprint_coincident_edges, ptol);

    // Each face collects the cuts of every pair it belongs to, then splits
    // once: an unpaired face keeps its single cell.
    let mut cuts_one: Vec<Vec<(Point3, Vector3)>> = vec![Vec::new(); x.faces.len()];
    let mut cuts_two: Vec<Vec<(Point3, Vector3)>> = vec![Vec::new(); y.faces.len()];
    for pair in &pairs {
        cuts_one[pair.one].extend(pair.cuts_one.iter().copied());
        cuts_two[pair.two].extend(pair.cuts_two.iter().copied());
    }
    let mut split_one: Vec<Vec<SplitCell>> = Vec::with_capacity(x.faces.len());
    for (fi, face) in x.faces.iter().enumerate() {
        split_one.push(imprint_face(face, &cuts_one[fi])?);
    }
    let mut split_two: Vec<Vec<SplitCell>> = Vec::with_capacity(y.faces.len());
    for (fi, face) in y.faces.iter().enumerate() {
        split_two.push(imprint_face(face, &cuts_two[fi])?);
    }

    // A face-less operand (a wire body) has nothing to split: it rides
    // through as the copied, transformed topology, unchanged (§8 copies both
    // bodies; there are no faces to imprint).
    let (topo_one, face_ids_one) = if x.faces.is_empty() {
        (one.topology().clone(), Vec::new())
    } else {
        imprint_body(one.topology(), &x, &split_one)?
    };
    let (topo_two, face_ids_two) = if y.faces.is_empty() {
        (two.topology().clone(), Vec::new())
    } else {
        imprint_body(two.topology(), &y, &split_two)?
    };

    let mut faces_one: Vec<FaceId> = Vec::with_capacity(pairs.len());
    let mut faces_two: Vec<FaceId> = Vec::with_capacity(pairs.len());
    for pair in &pairs {
        let ci = choice_of(
            &split_one[pair.one],
            &y.faces,
            imprint_coincident_edges,
            ptol,
        )?;
        faces_one.push(face_ids_one[pair.one][ci]);
        let cj = choice_of(
            &split_two[pair.two],
            &x.faces,
            imprint_coincident_edges,
            ptol,
        )?;
        faces_two.push(face_ids_two[pair.two][cj]);
    }

    let segs_one = edge_segments(&topo_one);
    let segs_two = edge_segments(&topo_two);
    let (edges_one, edges_two) = coincident_edges(&segs_one, &segs_two, ptol);

    let extent_one = one.bounding_box();
    let result_one = BRepBody::from_topology(topo_one, extent_one);
    let extent_two = two.bounding_box();
    let result_two = BRepBody::from_topology(topo_two, extent_two);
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

/// Wraps a finished topology into a temporary body. The extent follows the crate's
/// sampling rule (from the vertices; curved geometry is not sampled, `UNCERTAIN.md`).
fn finish(topo: Topology) -> BRepBody {
    let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    BRepBody::from_topology(topo, extent)
}

// ---------------------------------------------------------------------------
// silhouette curves (§8 createSilhouetteCurves) and the projected body outline
// (§8 createProjectedBodyOutline)

/// The kernel silhouette tolerance `resabs`. A view direction of length L with
/// `1e-12 < L ≤ resabs` (inclusive) passes the API check and fails the kernel silhouette
/// tolerance check (§8, §17 #30).
const SILHOUETTE_KERNEL_MIN_LENGTH: f64 = 1e-6;

/// The parallel-view silhouette of one face, as untrimmed curves. The face is checked
/// first (a face without a kernel face has no representation at this layer: every face
/// carries its surface), then the kernel silhouette tolerance (the API's gTol check is the
/// manager's). The sign of the direction does not matter (the silhouette is always taken
/// for the parallel view).
///
/// The analytic curve sets are the plane, the cylinder and the sphere; every other
/// surface gives none (`UNCERTAIN.md` item 11). When `returnCoincident` is false,
/// curves that lie on the face's own edges are dropped (§8).
pub fn silhouette_curves(
    body: &BRepBody,
    face_id: FaceId,
    view_direction: Vector3,
    return_coincident: bool,
) -> Result<Vec<Curve3D>, BRepError> {
    let Some(face) = body.face(face_id) else {
        return Err(BRepError::validation("face"));
    };
    let _ = face;
    if view_direction.length() <= SILHOUETTE_KERNEL_MIN_LENGTH {
        return Err(BRepError::validation_message(
            "the view direction is within the kernel silhouette tolerance",
        ));
    }
    let v = view_direction.normalized();
    silhouette_curves_inner(body, face_id, v, return_coincident)
}

/// The silhouette computation on a unit view direction, without the kernel checks:
/// the outline path calls it directly (the projected body outline does not apply the
/// kernel silhouette tolerance check).
fn silhouette_curves_inner(
    body: &BRepBody,
    face_id: FaceId,
    v: Vector3,
    return_coincident: bool,
) -> Result<Vec<Curve3D>, BRepError> {
    let Some(face) = body.face(face_id) else {
        return Err(BRepError::validation("face"));
    };
    let mut curves = match &face.surface {
        Surface::Plane(p) => {
            let n = p.unit_normal();
            if n.dot(v).abs() <= VECTOR_EQUALITY_TOL {
                // The view is edge-on: every point of the plane satisfies the
                // locus equation, and the face's boundary edges are the curve
                // form of the whole-surface locus (item 11).
                face_edge_curves(body, face_id)
            } else {
                Vec::new()
            }
        }
        Surface::Cylinder(c) => cylinder_silhouette_curves(c, v, body, face_id),
        Surface::Sphere(s) => {
            // The great circle at right angles to the view, trimmed only by the
            // face: the crate's sphere faces carry no loops, so it comes back whole.
            vec![Curve3D::Circle(Circle3D::create_by_center(
                s.origin(),
                v,
                s.radius(),
            )?)]
        }
        // Cone, torus, the elliptical surfaces and NURBS have no analytic
        // silhouette at this layer (item 11).
        _ => Vec::new(),
    };
    if !return_coincident {
        let edges = face_edge_curves(body, face_id);
        curves.retain(|c| !curve_coincident_with_edges(c, &edges));
    }
    Ok(curves)
}

/// The two silhouette lines of a cylindrical face, trimmed to the face's axial
/// range. A view along the axis makes every radial normal at right angles: the
/// degenerate locus takes the face's boundary edges, as the edge-on plane does.
fn cylinder_silhouette_curves(
    c: &Cylinder,
    v: Vector3,
    body: &BRepBody,
    face_id: FaceId,
) -> Vec<Curve3D> {
    let (origin, axis, radius) = c.get_data();
    let a = axis.normalized();
    let v_perp = v - a * v.dot(a);
    let len = v_perp.length();
    if len <= VECTOR_EQUALITY_TOL {
        return face_edge_curves(body, face_id);
    }
    // The radial directions at right angles to the view: the in-plane rotation of
    // `v_perp` by a quarter turn, and its opposite.
    let m = a.cross(v_perp) / len;
    let Some((t_min, t_max)) = face_axial_range(body, face_id, origin, a) else {
        // The face carries no edge geometry to trim against: no curves.
        return Vec::new();
    };
    let mut curves = Vec::with_capacity(2);
    for sign in [1.0, -1.0] {
        let start = origin + m * (sign * radius) + a * t_min;
        let end = origin + m * (sign * radius) + a * t_max;
        if let Ok(line) = Line3D::create(start, end) {
            curves.push(Curve3D::Line(line));
        }
    }
    curves
}

/// The axial parameter range of a face against the axis through `origin`: the
/// smallest and largest axial positions of its edge geometry (line ends and the
/// centres of the closed circular/elliptical edges). `None` when the face carries
/// no such edge.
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
                let Ok((start, end)) = curve_endpoints(&Curve3D::Line(line)) else {
                    continue;
                };
                params.push((start - origin).dot(a));
                params.push((end - origin).dot(a));
            }
            Curve3D::Circle(circle) => params.push((circle.center() - origin).dot(a)),
            Curve3D::Ellipse(ellipse) => params.push((ellipse.center() - origin).dot(a)),
            _ => {}
        }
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
/// to orientation) and its parameter-midpoint (item 11: the whole curve is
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

/// The silhouette curves as a wire body: free edges, no faces (`UNCERTAIN.md`
/// item 10 registers the wire-body representation).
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

/// The approximate body outline (§8 `createProjectedBodyOutline`): the
/// non-occluded silhouette curves of the body, projected onto the plane, as the
/// boundary loops of a planar-face body. The tolerance passes through unchanged
/// (item 14); this layer performs no occlusion analysis and no tolerance-driven
/// approximation — a curve it cannot project exactly is replaced by a straight
/// segment and the approximation flag reports it (§8).
///
/// For a body seen through an occurrence, the plane moves into the body's native
/// space by the inverse of the assembly transform, the outline is computed there,
/// and the result moves back by the assembly transform (a failed move raises an
/// error-3 exception in Fusion; the crate's move is [`transform_body`]).
pub fn projected_body_outline(
    body: &BRepBody,
    plane: &Plane,
    tolerance: f64,
) -> Result<(BRepBody, bool), BRepError> {
    let _ = tolerance;
    let n_world = plane.unit_normal();
    if n_world.is_zero_length() {
        return Err(BRepError::validation("projectionPlane"));
    }
    // The occurrence move-in: the plane into the body's native space.
    let assembly = body.assembly_transform();
    let native_plane = if assembly == Matrix4::IDENTITY {
        *plane
    } else {
        let inv = assembly.inverse().map_err(|_| {
            BRepError::validation_message("the outline occurrence transform is not invertible")
        })?;
        let mut native = *plane;
        native.transform_by(&inv).map_err(BRepError::from)?;
        native
    };
    // The projection direction is the native plane's own normal.
    let view = native_plane.unit_normal();
    let mut projected: Vec<(Curve3D, bool)> = Vec::new();
    for face_id in body.faces() {
        // The outline needs the coincident curves too: on the recorded box they
        // are the whole outline.
        let curves = silhouette_curves_inner(body, face_id, view, true)?;
        for curve in curves {
            match project_curve_onto_plane(&curve, &native_plane) {
                Projected::Curve(c, approximated) => projected.push((c, approximated)),
                Projected::Dropped => {}
            }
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

/// One projected silhouette curve: exact when it is a line on the plane or a
/// circle parallel to it; a straight-segment replacement otherwise (§8's
/// approximation, reported through `containsApproximation`); dropped when it
/// degenerates to a point under the projection.
enum Projected {
    Curve(Curve3D, bool),
    Dropped,
}

fn project_curve_onto_plane(curve: &Curve3D, plane: &Plane) -> Projected {
    let n = plane.unit_normal();
    let o = plane.origin();
    let project = |p: Point3| p - n * (p - o).dot(n);
    // The straight-segment replacement of a curve: exact when the curve is a
    // line (a segment projects to a segment), an approximation otherwise.
    let chord = |curve: &Curve3D, approx: bool| {
        let Ok((start, end)) = curve_endpoints(curve) else {
            return Projected::Dropped;
        };
        let (a, b) = (project(start), project(end));
        if points_equal(a, b) {
            return Projected::Dropped;
        }
        match Line3D::create(a, b) {
            Ok(line) => Projected::Curve(Curve3D::Line(line), approx),
            Err(_) => Projected::Dropped,
        }
    };
    match curve {
        Curve3D::Line(_) => {
            // A segment projects to a segment exactly; only a segment
            // perpendicular to the plane degenerates (dropped).
            chord(curve, false)
        }
        Curve3D::Circle(circle) => {
            let cn = circle.normal();
            if (cn.dot(n)).abs() >= 1.0 - VECTOR_EQUALITY_TOL {
                // Parallel to the projection plane: the circle projects to itself
                // shifted onto the plane.
                let center = project(circle.center());
                match Circle3D::create_by_center(center, cn, circle.radius()) {
                    Ok(shifted) => Projected::Curve(Curve3D::Circle(shifted), false),
                    Err(_) => Projected::Dropped,
                }
            } else {
                chord(curve, true)
            }
        }
        // Every other curve: the straight-segment replacement, an approximation.
        _ => chord(curve, true),
    }
}

/// The projected curves as closed loops: closed curves are their own loops; open
/// curves chain through shared endpoints (within the point tolerance) and close
/// into a loop only when the chain returns to its start. Open chains and
/// branching vertices are not recorded; the chain keeps the first unused segment
/// at each step and drops a chain that cannot close (item 11).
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

    /// An axis-aligned box topology: extents `size` centred on `center`.
    fn box_topology(center: Point3, size: (f64, f64, f64)) -> Topology {
        let obb = OrientedBoundingBox3::new(center, Vector3::X, Vector3::Y, size.0, size.1, size.2)
            .expect("valid box");
        build_box(&obb).expect("the box builds").topology().clone()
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
        let out = boolean_intersect(&target, &tool).expect("disjoint boxes are valid operands");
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
        let out = boolean_intersect(&target, &tool).expect("the operands are valid");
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

    /// The same pair under Difference: the target's pieces outside the tool
    /// (every target face, split where the tool's planes cut it) plus the
    /// tool's pieces inside the target with flipped normals. The exact face
    /// count follows from the arrangement: each target face is cut by the
    /// tool's planes lying in it, so the three fully-outside faces carry
    /// four cells each and the three cut faces carry three kept cells each,
    /// and the tool contributes its three inside pieces.
    #[test]
    fn overlap_boxes_subtract_keeps_the_expected_pieces() {
        let target = box_topology(Point3::ORIGIN, (2.0, 4.0, 6.0));
        let tool = box_topology(Point3::new(1.0, 1.0, 1.0), (2.0, 4.0, 6.0));
        let out = boolean_subtract(&target, &tool).expect("the operands are valid");
        assert!(
            cw_topology::validity::check(&out).is_empty(),
            "the result must be a valid topology"
        );
        assert_eq!(out.parts().faces.len(), 24);
        assert_eq!(out.parts().shells.len(), 1);
        assert!(out.parts().shells[0].closed);
    }

    /// The same pair under Union: the target's pieces outside the tool plus
    /// the tool's pieces outside the target — 21 + 21 faces, one closed
    /// shell.
    #[test]
    fn overlap_boxes_union_keeps_the_expected_pieces() {
        let target = box_topology(Point3::ORIGIN, (2.0, 4.0, 6.0));
        let tool = box_topology(Point3::new(1.0, 1.0, 1.0), (2.0, 4.0, 6.0));
        let out = boolean_union(&target, &tool).expect("the operands are valid");
        assert!(
            cw_topology::validity::check(&out).is_empty(),
            "the result must be a valid topology"
        );
        assert_eq!(out.parts().faces.len(), 42);
        assert_eq!(out.parts().shells.len(), 1);
        assert!(out.parts().shells[0].closed);
    }

    /// A face-less operand (a wire body) rides through unchanged (§8 copies
    /// both bodies; there are no faces to imprint): its edges and vertices
    /// survive, and all four arrays are empty.
    #[test]
    fn imprint_wire_body_passes_through_unchanged() {
        let wire_curve = Curve3D::Line(
            Line3D::create(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)).expect("a valid segment"),
        );
        let wire = build_wire_from_curves(&[wire_curve], false).expect("the wire builds");
        let box_body = build_box(
            &OrientedBoundingBox3::new(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0, 2.0, 2.0)
                .expect("valid box"),
        )
        .expect("the box builds");
        let wire_edges_before = wire.edges().len();

        let (one, two, faces_one, faces_two, edges_one, edges_two) =
            imprint_overlap_bodies(&wire, &box_body, false, 0.0).expect("the imprint builds");

        // The wire keeps its geometry; the box keeps its six faces.
        assert_eq!(one.edges().len(), wire_edges_before);
        assert_eq!(one.topology().parts().faces.len(), 0);
        assert_eq!(two.faces().len(), 6);
        // Nothing overlaps a face-less operand: every array is empty.
        assert!(faces_one.is_empty());
        assert!(faces_two.is_empty());
        assert!(edges_one.is_empty());
        assert!(edges_two.is_empty());
        // The inputs are never modified.
        assert_eq!(wire.edges().len(), wire_edges_before);
        assert_eq!(box_body.faces().len(), 6);
    }
}
