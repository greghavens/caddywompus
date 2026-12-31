//! [`TemporaryBRepManager`]: the singleton utility for kernel operations on temporary
//! bodies, outside any document (§8): no parametrics, persistence, transactions or
//! graphics. `get()` always returns the same object. Every result body is a new
//! temporary body; inputs are never changed except where the method states it
//! (`booleanOperation` target, `deleteFaces`, `transform`).
//!
//! The methods that build a new body from an input copy that input first, so persisted
//! bodies passed to them are not modified. The three in-place methods each have their
//! own entry conditions (§8): `booleanOperation` refuses a target whose `isTemporary`
//! is false, `transform` refuses a body whose `isTransient` is false, and `deleteFaces`
//! has no such guard at this layer.

use std::path::Path;

use cw_geom::{Curve3D, Plane};
use cw_math::{Matrix4, Point3, Vector3};
use cw_topology::{EdgeId, FaceId};

use crate::bbox::OrientedBoundingBox3D;
use crate::body::{BRepBody, BRepEntity, BooleanType, FaceRef};
use crate::conventions::KERNEL_POINT_TOL;
use crate::error::BRepError;
use crate::kernel;

/// The singleton (§8): `get()` always returns the same object. The manager carries no
/// per-call state — every operation takes its inputs and returns new bodies.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TemporaryBRepManager;

/// The one manager object (§8): every `get()` is the same object.
static MANAGER: TemporaryBRepManager = TemporaryBRepManager;

impl TemporaryBRepManager {
    /// The singleton (§8): always the same object.
    #[must_use]
    pub fn get() -> &'static Self {
        &MANAGER
    }

    /// `copy(bRepEntity)` (§8): a new temporary body from one of the four entity kinds.
    ///
    /// - body: the full copy;
    /// - face: a body with that single face (a sheet);
    /// - loop: a body with a wire with one edge per loop edge;
    /// - edge: a body with a wire with that one edge.
    ///
    /// The input is never changed (it is copied first).
    ///
    /// # Errors
    /// A validation failure for `bRepEntity` when the entity does not resolve (a dangling
    /// face, loop or edge id); a copy failure (`Body copy failed`, code 2) when the kernel
    /// copy fails.
    pub fn copy(&self, entity: BRepEntity<'_>) -> Result<BRepBody, BRepError> {
        match entity {
            BRepEntity::Body(body) => Ok(kernel::copy_body(body)),
            BRepEntity::Face(body, face) => kernel::copy_face(body, face),
            BRepEntity::Loop(body, loop_id) => kernel::copy_loop(body, loop_id),
            BRepEntity::Edge(body, edge) => kernel::copy_edge_entity(body, edge),
        }
    }

    /// `transform(body, transform)` (§8): applies the 4×4 homogeneous transform to the
    /// body's geometry, in place. Scale, reflection and shear succeed (the layer makes no
    /// rigidity check); the identity matrix is skipped. The extent follows the transformed
    /// vertices.
    ///
    /// # Errors
    /// A validation failure for `body` (code 3) when the body is null or its `isTransient`
    /// flag is false; a validation failure for `transform` (code 3) when the matrix is
    /// null. A geometry rejection of the matrix (a NURBS curve or surface with a non-finite
    /// matrix) leaves the body unchanged.
    pub fn transform(
        &self,
        body: Option<&mut BRepBody>,
        transform: Option<Matrix4>,
    ) -> Result<bool, BRepError> {
        let Some(body) = body else {
            return Err(BRepError::validation("body"));
        };
        if !body.is_transient() {
            return Err(BRepError::validation("body"));
        }
        let Some(matrix) = transform else {
            return Err(BRepError::validation("transform"));
        };
        kernel::transform_body(body, &matrix)?;
        Ok(true)
    }

    /// Mirrors a temporary body in the plane through `origin` with `normal`,
    /// in place: every point maps to its mirror image and the body keeps its
    /// sense (a solid stays a solid with outward normals). See
    /// [`crate::kernel`]'s `mirror_body` for how each surface is carried.
    ///
    /// # Errors
    /// An internal error (code 2) for a zero normal or a surface or curve
    /// that refuses the reflection.
    pub fn mirror(
        &self,
        body: &mut BRepBody,
        origin: Point3,
        normal: Vector3,
    ) -> Result<(), BRepError> {
        kernel::mirror_body(body, origin, normal)
    }

    /// `deleteFaces(faces, deleteSpecifiedFaces)` (§8), the validation half: checks the
    /// array and returns the ids of the faces to delete from the single owning body. An
    /// element that is not a face cannot be expressed at this layer (the array carries
    /// faces); a null element and a face without a resolvable owning body share the one
    /// message.
    ///
    /// # Errors
    /// A validation failure for `faces` (code 3) for a null or empty array; a null element;
    /// a face whose id does not resolve in its owning body; or faces of two different
    /// bodies (the owning bodies are compared).
    pub fn plan_face_deletion(
        &self,
        faces: &[Option<FaceRef<'_>>],
        delete_specified_faces: bool,
    ) -> Result<Vec<FaceId>, BRepError> {
        if faces.is_empty() {
            return Err(BRepError::validation("faces"));
        }
        let mut owner: Option<&BRepBody> = None;
        let mut listed: Vec<FaceId> = Vec::new();
        for entry in faces {
            let Some(face_ref) = entry else {
                return Err(BRepError::validation("faces"));
            };
            if face_ref.body.face(face_ref.id).is_none() {
                // A face without an owning body: the id does not resolve.
                return Err(BRepError::validation("faces"));
            }
            match owner {
                None => owner = Some(face_ref.body),
                Some(current) if std::ptr::eq(current, face_ref.body) => {}
                Some(_) => return Err(BRepError::validation("faces")),
            }
            listed.push(face_ref.id);
        }
        let Some(owner) = owner else {
            return Err(BRepError::validation("faces"));
        };
        if delete_specified_faces {
            Ok(listed)
        } else {
            // Every OTHER face of the owning body is collected and deleted.
            Ok(owner
                .faces()
                .into_iter()
                .filter(|face| !listed.contains(face))
                .collect())
        }
    }

    /// `deleteFaces` (§8), the application half: removes the planned faces from the body
    /// in place, without healing — the body becomes open where faces were removed, and the
    /// edges and vertices survive as free entities. Faces of a persisted body are accepted:
    /// neither temporariness nor the transient flag is checked.
    ///
    /// # Errors
    /// Never fails at this layer (the removal is total); the `Result` mirrors the API's
    /// `bool` return.
    pub fn delete_faces(
        &self,
        body: &mut BRepBody,
        face_ids: &[FaceId],
    ) -> Result<bool, BRepError> {
        body.remove_faces(face_ids);
        Ok(true)
    }

    /// `booleanOperation(targetBody, toolBody, booleanType)` (§8): the boolean of
    /// two temporary bodies. The tool is copied and the copy is
    /// moved by the tool's assembly-context transform; Difference subtracts the
    /// tool copy from the target, Intersection takes the operands as (tool copy,
    /// target) — the operand order the implementation swaps to — and Union
    /// unites the target with the tool copy. The target is modified in place and the
    /// tool is not changed. The result has its exact extent. Multi-loop faces,
    /// sheets and coplanar or touching faces are handled; faces on one surface
    /// across a new edge merge, and so do edges on one curve. Operands with
    /// cylinder faces that are prismatic along one axis run through the prism
    /// engine, polyhedra through the planar one, and every other pair (cones,
    /// spheres, tori, elliptical and spline faces, crossing cylinders) through
    /// the solid engine.
    ///
    /// # Errors
    /// A validation failure for `targetBody` (code 3) when the target is null
    /// or its `isTemporary` flag is false; a validation failure for `toolBody`
    /// when the tool is null; a validation failure for `booleanType` (code 3)
    /// when the raw value is unknown. An internal error (code 2) when the
    /// curve in which two faces meet cannot be followed, or the result does
    /// not close: the target is then left as it was.
    pub fn boolean_operation(
        &self,
        target_body: Option<&mut BRepBody>,
        tool_body: Option<&BRepBody>,
        boolean_type: i32,
    ) -> Result<bool, BRepError> {
        let Some(target_body) = target_body else {
            return Err(BRepError::validation("targetBody"));
        };
        if !target_body.is_temporary() {
            return Err(BRepError::validation("targetBody"));
        }
        let Some(tool_body) = tool_body else {
            return Err(BRepError::validation("toolBody"));
        };
        let Some(boolean_type) = BooleanType::from_raw(boolean_type) else {
            return Err(BRepError::validation("booleanType"));
        };
        // The tool is copied into the target's history, and the copy carries
        // the tool's assembly-context transform (§8).
        let mut tool_copy = kernel::copy_body(tool_body);
        kernel::transform_body(&mut tool_copy, &tool_body.assembly_transform())?;
        let result = match boolean_type {
            BooleanType::Difference => kernel::boolean_subtract(target_body, &tool_copy)?,
            BooleanType::Intersection => kernel::boolean_intersect(&tool_copy, target_body)?,
            BooleanType::Union => kernel::boolean_union(target_body, &tool_copy)?,
        };
        target_body.replace_topology(result.topology);
        for face in result.reversed {
            target_body.mark_param_reversed(face);
        }
        let extent = crate::extent::body_extent(target_body);
        target_body.set_bounding_box(extent);
        Ok(true)
    }

    /// The non-regularized part of an intersection of two solids that only touch: the
    /// faces of `body_one` lying on a face of `body_two` that faces the other way, as a
    /// temporary open sheet with `body_one`'s outward normals. Each body is taken under
    /// its assembly-context transform. `None` when the bodies do not touch over an area.
    ///
    /// Pairs the prismatic engine covers (both prismatic along the axis of a cylinder face
    /// of one of them) go through it; every other pair goes through the general sheet of
    /// touching faces.
    ///
    /// # Errors
    /// An internal error (code 2) when an edge or the sheet's topology cannot be built.
    pub fn contact_sheet(
        &self,
        body_one: &BRepBody,
        body_two: &BRepBody,
    ) -> Result<Option<BRepBody>, BRepError> {
        let mut one = kernel::copy_body(body_one);
        kernel::transform_body(&mut one, &body_one.assembly_transform())?;
        let mut two = kernel::copy_body(body_two);
        kernel::transform_body(&mut two, &body_two.assembly_transform())?;
        let result = if crate::prism::applies(&one, &two) {
            crate::prism::contact(&one, &two)?
        } else {
            crate::contact::contact(&one, &two)?
        };
        one.replace_topology(result.topology);
        for face in result.reversed {
            one.mark_param_reversed(face);
        }
        if one.faces().is_empty() {
            return Ok(None);
        }
        one.set_assembly_transform(cw_math::Matrix4::IDENTITY);
        let extent = crate::extent::body_extent(&one);
        one.set_bounding_box(extent);
        Ok(Some(one))
    }

    /// `createBox(box)` (§8): the temporary solid box from the oriented box
    /// (block then transform, done here in one construction).
    /// The faces are added in the recorded order (+height, −height, −width, −length,
    /// +width, +length). A length or width at or below the kernel point tolerance
    /// (1e-6 cm, boundary included) raises 3 on `box` before anything is built. The
    /// height is not checked: exactly zero builds the double-sided bottom sheet (zero
    /// volume) and any positive height builds the six-face solid, however small.
    ///
    /// # Errors
    /// A validation failure for `box` (code 3) when the length or the width is at most
    /// the kernel point tolerance. A negative size cannot reach this layer: the oriented
    /// box rejects it at creation (and at every setter) with its own message.
    pub fn create_box(&self, obb: &OrientedBoundingBox3D) -> Result<BRepBody, BRepError> {
        if obb.length() <= KERNEL_POINT_TOL || obb.width() <= KERNEL_POINT_TOL {
            return Err(BRepError::validation("box"));
        }
        kernel::build_box(obb.storage())
    }

    /// `createSphere(center, radius)` (§8): the temporary solid sphere — one face on
    /// the sphere surface with no loops, the recorded body "has no loop at index 0"
    /// (§16.1a). Temporary solids differ from transient surfaces: a sphere radius of
    /// 0 or −1 fails with code 2 (§16.1a), while the surface class accepts a zero
    /// radius. The §8 row puts the validation on `center`: a non-finite centre raises
    /// a validation failure for `center` (code 3). A radius that is not finite and
    /// strictly positive fails with code 2 as well (the torus radii rule).
    ///
    /// # Errors
    /// A validation failure for `center` (code 3) for a non-finite centre; an internal
    /// error (code 2) for a radius that is not finite and strictly positive.
    pub fn create_sphere(&self, center: Point3, radius: f64) -> Result<BRepBody, BRepError> {
        if !center.x.is_finite() || !center.y.is_finite() || !center.z.is_finite() {
            return Err(BRepError::validation("center"));
        }
        if !(radius.is_finite() && radius > 0.0) {
            return Err(BRepError::internal("invalid sphere radius"));
        }
        kernel::build_sphere(center, radius)
    }

    /// `createTorus(center, axis, majorRadius, minorRadius)` (§8): the temporary solid
    /// torus; `majorRadius` is the path-circle radius and `minorRadius` the tube
    /// radius. The §8 row puts the validation on `axis`: a zero-length or non-finite
    /// axis raises a validation failure for `axis` (code 3). Both radii must be finite
    /// and strictly positive — minor 0 or −1 at major 1, and major −1, −1e−15 or 0 at
    /// minor 1, all fail with code 2 (§16.1a); the spindle torus (major 1, minor 2
    /// around Z) succeeds, so no spindle rejection exists. The radii and the centre
    /// reach the surface creation, whose own rejections pass through: code 2 for a
    /// radius that is not finite and strictly positive, code 3 for a non-finite
    /// centre (the torus row names no centre validation).
    ///
    /// # Errors
    /// A validation failure for `axis` (code 3); the surface layer's rejections — an
    /// internal error (code 2) for a non-positive-or-non-finite radius and a geometry
    /// rejection (code 3) for a non-finite centre.
    pub fn create_torus(
        &self,
        center: Point3,
        axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<BRepBody, BRepError> {
        if !axis.x.is_finite()
            || !axis.y.is_finite()
            || !axis.z.is_finite()
            || axis.is_zero_length()
        {
            return Err(BRepError::validation("axis"));
        }
        // The torus surface accepts any centre and some non-finite radii; the solid needs
        // all of them finite.
        if !center.x.is_finite() || !center.y.is_finite() || !center.z.is_finite() {
            return Err(BRepError::validation_message("argument origin is invalid"));
        }
        if !(major_radius.is_finite() && major_radius > 0.0) {
            return Err(BRepError::internal(
                "internal validation failed: majorRadius must be positive",
            ));
        }
        if !(minor_radius.is_finite() && minor_radius > 0.0) {
            return Err(BRepError::internal(
                "internal validation failed: minorRadius must be positive",
            ));
        }
        kernel::build_torus(center, axis, major_radius, minor_radius)
    }

    /// `createCylinderOrCone(pointOne, pointOneRadius, pointTwo, pointTwoRadius)` (§8):
    /// the temporary solid between the two end circles — a cylinder when the radii are
    /// equal, a cone (frustum) otherwise; the recorded face order is side, bottom, top
    /// with two single-co-edge outer loops on the side (§16.1a, unit cylinder 0→2Z). It
    /// is the elliptical primitive with equal major and minor radii.
    ///
    /// The kernel refuses, and no body is produced, when the points are closer than the
    /// kernel point tolerance (strictly — coincident points included), when the first
    /// radius is below that tolerance, or when the second radius is below its negative;
    /// each refusal is an internal error, code 2 (the documented "null" for coincident
    /// points is the scripting layer's view of that failure). A second radius between
    /// the negative tolerance and zero is taken by its magnitude, and a second radius of
    /// 0 builds the pointed cone (recorded: `(1, 0)` at separation 3, volume π).
    /// Non-finite points map to a validation failure for `pointOne`/`pointTwo`.
    ///
    /// # Errors
    /// A validation failure for `pointOne` or `pointTwo` (code 3) for a non-finite
    /// point; an internal error (code 2) for the kernel refusals above.
    pub fn create_cylinder_or_cone(
        &self,
        point_one: Point3,
        point_one_radius: f64,
        point_two: Point3,
        point_two_radius: f64,
    ) -> Result<BRepBody, BRepError> {
        if !point_one.x.is_finite() || !point_one.y.is_finite() || !point_one.z.is_finite() {
            return Err(BRepError::validation("pointOne"));
        }
        if !point_two.x.is_finite() || !point_two.y.is_finite() || !point_two.z.is_finite() {
            return Err(BRepError::validation("pointTwo"));
        }
        if (point_two - point_one).length().is_nan()
            || (point_two - point_one).length() < KERNEL_POINT_TOL
        {
            return Err(BRepError::internal("the two end points coincide"));
        }
        if !(point_one_radius.is_finite() && point_one_radius >= KERNEL_POINT_TOL) {
            return Err(BRepError::internal("invalid pointOneRadius"));
        }
        if !(point_two_radius.is_finite() && point_two_radius >= -KERNEL_POINT_TOL) {
            return Err(BRepError::internal("invalid pointTwoRadius"));
        }
        kernel::build_cylinder_or_cone(
            point_one,
            point_one_radius,
            point_two,
            point_two_radius.abs(),
        )
    }

    /// `createEllipticalCylinderOrCone(pointOne, pointOneMajorRadius,
    /// pointOneMinorRadius, pointTwo, pointTwoMajorRadius, majorAxisDirection)` (§8):
    /// the temporary elliptical solid between the two end ellipses. The minor radius at
    /// point two keeps the minor/major ratio of point one (the recorded rule).
    /// `majorAxisDirection` is projected onto the plane across the axis, so a tilted
    /// direction builds the same body as its projection. A minor radius larger than the
    /// major is accepted (the larger radius then lies across the projected direction),
    /// and a second major radius of 0 builds the pointed elliptical cone. Non-finite
    /// points map to a validation failure for `pointOne`/`pointTwo` (code 3), as for the
    /// circular primitive.
    ///
    /// # Errors
    /// A validation failure for `pointOne` or `pointTwo` (code 3) for a non-finite
    /// point; an internal error (code 2) when the points are closer than the kernel
    /// point tolerance, a first radius is below it, the second major radius is below its
    /// negative, or the direction has nothing left across the axis.
    pub fn create_elliptical_cylinder_or_cone(
        &self,
        point_one: Point3,
        point_one_major_radius: f64,
        point_one_minor_radius: f64,
        point_two: Point3,
        point_two_major_radius: f64,
        major_axis_direction: Vector3,
    ) -> Result<BRepBody, BRepError> {
        if !point_one.x.is_finite() || !point_one.y.is_finite() || !point_one.z.is_finite() {
            return Err(BRepError::validation("pointOne"));
        }
        if !point_two.x.is_finite() || !point_two.y.is_finite() || !point_two.z.is_finite() {
            return Err(BRepError::validation("pointTwo"));
        }
        kernel::build_elliptical_cylinder_or_cone(
            point_one,
            point_one_major_radius,
            point_one_minor_radius,
            point_two,
            point_two_major_radius,
            major_axis_direction,
        )
    }

    /// `createWireFromCurves(curves, out edgeMap, allowSelfIntersections = false)`
    /// (§8): the wire body of the input curves — one free edge per curve, no
    /// faces, loops or lumps. `edgeMap[i]` is the edge built from `curves[i]`
    /// (the edges come back in curve order). The valid curve types are the
    /// bounded edge geometry — arc, circle, ellipse, elliptical arc, line and
    /// NURBS; an infinite line or a polyline fails validation. With
    /// `allowSelfIntersections` false, self-intersecting input fails with a
    /// kernel failure (code 3, no parameter named): a contact within the kernel
    /// point tolerance of a vertex of both curves is a junction, so chains and
    /// branches succeed, while T-junctions, overlaps, tangencies and crossings
    /// fail. Two separated collinear segments on the X axis produce two wires
    /// in one body.
    ///
    /// # Errors
    /// A validation failure for `curves` (code 3) for an empty list or an
    /// invalid curve type; a kernel failure (code 3) for self-intersecting input
    /// (flag false) or all-degenerate input; an internal error (code 2) when
    /// only some curves are degenerate.
    pub fn create_wire_from_curves(
        &self,
        curves: &[Curve3D],
        allow_self_intersections: bool,
    ) -> Result<(BRepBody, Vec<EdgeId>), BRepError> {
        let body = kernel::build_wire_from_curves(curves, allow_self_intersections)?;
        // edgeMap[i] ↔ curves[i]: the body's edges keep the curve order.
        let edge_map = body.edges();
        Ok((body, edge_map))
    }

    /// `createHelixWire(axisPoint, axisVector, startPoint, pitch, turns,
    /// taperAngle)` (§8): the helix wire body — one edge around the axis
    /// through `axis_point` along `axis_vector`, starting at `start_point`,
    /// whose distance from the axis is the start radius. `pitch` is the axial
    /// distance per turn (negative descends); fractional turns work. A +Z axis
    /// through zero with start (1,0,0), zero taper, pitch 1 and .25 turn gives
    /// (0,1,.25). The radius changes linearly to `r0 + tan(taperAngle)·pitch·turns`
    /// at the far end. The curve's parameter is the angle in radians.
    ///
    /// # Errors
    /// A code-3 validation failure naming `axisPoint`, `axisVector`, `startPoint`
    /// or `taperAngle` for a non-finite value; a code-3 kernel failure for an
    /// axis without direction, a start point within the kernel point tolerance
    /// of the axis, a pitch magnitude at most that tolerance, or fewer turns
    /// than it (pitch 0, turns 0 and turns −1 are the recorded cases).
    pub fn create_helix_wire(
        &self,
        axis_point: Point3,
        axis_vector: Vector3,
        start_point: Point3,
        pitch: f64,
        turns: f64,
        taper_angle: f64,
    ) -> Result<BRepBody, BRepError> {
        kernel::build_helix_wire(
            axis_point,
            axis_vector,
            start_point,
            pitch,
            turns,
            taper_angle,
        )
    }

    /// `planeIntersection(body, plane)` (§8): the wire body holding the section
    /// curves of `body` with `plane` — free edges only, no faces. A plane
    /// separated from the body's extent raises code 2; the separation boundary
    /// (strictly below the crate's point equality tolerance) comes from the
    /// unit-box records.
    ///
    /// # Errors
    /// Code 2 when the plane is separated from the body; code 3 for `plane`
    /// when its normal has zero length.
    pub fn plane_intersection(
        &self,
        body: &BRepBody,
        plane: &Plane,
    ) -> Result<BRepBody, BRepError> {
        kernel::plane_intersection(body, plane)
    }

    /// `createSilhouetteCurves(face, viewDirection, returnCoincident)` (§8): the
    /// locus on the face at which the surface normal is at right angles to the
    /// view, as wire edges. The checks run in the recorded order — an unresolvable
    /// face (Fusion: a null face or a face without a kernel face, which has no
    /// representation at this layer) gives a validation failure for `face`; a
    /// non-finite or zero-length (`≤ 1e-12`, the gTol inclusive) direction gives
    /// one for `viewDirection`. A direction of length L with `1e-12 < L ≤ 1e-6`
    /// passes the API and then fails in the kernel with an error-3 exception
    /// carrying the mapped kernel message.
    /// The view is always parallel (the sign of the direction does not matter),
    /// and no curves give an empty body, not null.
    ///
    /// # Errors
    /// A validation failure for `face` (code 3) when the id does not resolve; a
    /// validation failure for `viewDirection` (code 3) for a non-finite or
    /// sub-gTol direction; an error-3 kernel failure for a direction within the
    /// kernel silhouette tolerance (resabs); the curve factories' own rejections.
    pub fn create_silhouette_curves(
        &self,
        body: &BRepBody,
        face_id: FaceId,
        view_direction: Vector3,
        return_coincident: bool,
    ) -> Result<BRepBody, BRepError> {
        if !view_direction.x.is_finite()
            || !view_direction.y.is_finite()
            || !view_direction.z.is_finite()
        {
            return Err(BRepError::validation("viewDirection"));
        }
        if view_direction.length() <= crate::conventions::POINT_EQUALITY_TOL {
            return Err(BRepError::validation("viewDirection"));
        }
        let curves = kernel::silhouette_curves(body, face_id, view_direction, return_coincident)?;
        if curves.is_empty() {
            // No curves: an empty body is made and returned, not null (§8).
            return Ok(BRepBody::new_empty());
        }
        kernel::silhouette_wire_body(curves)
    }

    /// `createProjectedBodyOutline(body, projectionPlane, tolerance)` (§8): the
    /// non-occluded silhouette curves of the body, projected onto the plane, as
    /// the boundary loops of a planar-face body. The tolerance passes through
    /// this layer unchanged; the kernel uses it when it is at least the floor
    /// (the larger of 2e-6 and 1e-5 × the body's box diagonal) and the default
    /// (1/1000 of the diagonal) otherwise, zero and negative values included.
    /// `containsApproximation` reports the straight-segment
    /// replacements, which this layer makes only for curves it cannot project
    /// exactly. A null body or plane has no representation at this layer (the
    /// arguments are references); a degenerate projection plane (zero normal)
    /// gives a validation failure for `projectionPlane`.
    ///
    /// # Errors
    /// A validation failure for `projectionPlane` (code 3) for a zero-normal
    /// plane or an uninvertible occurrence transform; the kernel failure messages
    /// of the outline computation.
    pub fn create_projected_body_outline(
        &self,
        body: &BRepBody,
        projection_plane: &Plane,
        tolerance: f64,
    ) -> Result<(BRepBody, bool), BRepError> {
        kernel::projected_body_outline(body, projection_plane, tolerance)
    }

    /// `createRuledSurface(sectionOne, sectionTwo)` (§8): the ruled sheet
    /// between two wire bodies, each taken as its whole chain of edges. When
    /// the edge counts differ, the chain with fewer edges is split by
    /// arc-length proportion at the points matching the other chain's joints,
    /// so no edge is dropped; each matched pair becomes one face bounded by the
    /// two curves and the two rulings. Curved sections are ruled the same way.
    /// The sheet is one open shell.
    ///
    /// # Errors
    /// A validation failure for `sectionOne`/`sectionTwo` (code 3) when a
    /// section is seen through an occurrence or carries no edges; an internal
    /// error (code 2) for a section that is not a wire; a kernel failure
    /// (code 3) when a section branches or is not connected, when one section
    /// is closed and the other open, or when a section edge has no length.
    pub fn create_ruled_surface(
        &self,
        section_one: &BRepBody,
        section_two: &BRepBody,
    ) -> Result<BRepBody, BRepError> {
        kernel::ruled_surface(section_one, section_two)
    }

    /// §8 `createFromFile(filename)`: reads a `.sat`, `.smt`, `.sab` or `.smb` file
    /// (the extension compared without regard to case). Either text extension reads
    /// either text version, either binary extension either binary version. Each body in
    /// the file becomes one temporary body, in file order, solids and wires alike, each
    /// with the identity transform; a `.smb` file in another unit is rescaled to the
    /// centimetre. A readable file holding no bodies gives an empty list.
    ///
    /// # Errors
    /// A code-3 validation failure for `filename` for an extension outside the four, a
    /// missing, unreadable, corrupt or truncated file, or a text file under a binary
    /// extension or the reverse; nothing is returned from a file that fails.
    pub fn create_from_file(&self, filename: &Path) -> Result<Vec<BRepBody>, BRepError> {
        crate::file_io::read_bodies(filename)
    }

    /// §8 `exportToFile(bodies, filename)`: writes the bodies, in the given order, as a
    /// `.sat` (text 7.0), `.smt` (text 232.0), `.sab` (binary 7.0) or `.smb` (binary
    /// 232.0) file — the format comes from the extension. A body seen through an
    /// occurrence is written with its transform applied. An existing file is
    /// overwritten.
    ///
    /// # Errors
    /// In order: a code-3 validation failure for `bodies` for an empty list; a code-2
    /// internal error when a body cannot be moved by its occurrence transform; a code-3
    /// validation failure for `filename` for an extension outside the four (no file is
    /// created) and for a failed write.
    pub fn export_to_file(&self, bodies: &[BRepBody], filename: &Path) -> Result<bool, BRepError> {
        crate::file_io::write_bodies(bodies, filename)?;
        Ok(true)
    }

    /// The temporary sheet body of §8 `createFaceFromPlanarWires`: the input
    /// wire bodies hold closed planar wires; nested wires alternate filled
    /// regions and holes, and a filled island inside a hole becomes another
    /// face (§16.1a). The recorded concentric radii (2, 1) give one face with
    /// two loops and area 3π; the recorded triple (radii 1, 2, 3) gives the
    /// radius-one disk first, then the annulus of area 5π, the annulus
    /// listing the inner loop first.
    ///
    /// # Errors
    /// Code 3 (`wireBodies`) when a wire is not closed, the wires are not
    /// coplanar, or two wires cross or touch (the recorded centre separations
    /// 1 and 2).
    pub fn create_face_from_planar_wires(
        &self,
        wire_bodies: &[BRepBody],
    ) -> Result<BRepBody, BRepError> {
        kernel::build_face_from_planar_wires(wire_bodies)
    }

    /// §8 `imprintOverlapBodies(bodyOne, bodyTwo, imprintCoincidentEdges,
    /// out resultBodyOne, out resultBodyTwo, out bodyOneOverlappingFaces,
    /// out bodyTwoOverlappingFaces, out bodyOneOverlappingEdges, out
    /// bodyTwoOverlappingEdges, tolerance = 0.0)`: copies both bodies and
    /// splits their coincident faces (one surface within the tolerance, facing
    /// either way, sharing area) along each other's boundaries. The four out
    /// arrays are parallel — index `i` of one body overlaps index `i` of the
    /// other — and the input bodies are never modified. `imprintCoincidentEdges`
    /// filters the edge arrays only: with it every coincident edge pair, without
    /// it only the pairs bounding an overlapping face pair. The tolerance is
    /// never below the kernel point tolerance: a smaller value, zero, a
    /// negative value or NaN uses 1e-6.
    ///
    /// # Errors
    /// A code-3 validation failure for `bodyOne` or `bodyTwo` when that
    /// operand is null; a kernel failure (code 3) when an operand has no faces;
    /// an internal error (code 2) for an operand outside the planar engine's
    /// class (a non-planar face or a curved boundary).
    pub fn imprint_overlap_bodies(
        &self,
        body_one: Option<&BRepBody>,
        body_two: Option<&BRepBody>,
        imprint_coincident_edges: bool,
        tolerance: f64,
    ) -> Result<ImprintOutput, BRepError> {
        let Some(body_one) = body_one else {
            return Err(BRepError::validation("bodyOne"));
        };
        let Some(body_two) = body_two else {
            return Err(BRepError::validation("bodyTwo"));
        };
        let (body_one, body_two, faces_one, faces_two, edges_one, edges_two) =
            kernel::imprint_overlap_bodies(
                body_one,
                body_two,
                imprint_coincident_edges,
                tolerance,
            )?;
        Ok(ImprintOutput {
            body_one,
            body_two,
            overlapping_faces_one: faces_one,
            overlapping_faces_two: faces_two,
            overlapping_edges_one: edges_one,
            overlapping_edges_two: edges_two,
        })
    }
}

/// The out parameters of §8 `imprintOverlapBodies`: the two imprinted bodies
/// and the four parallel entity arrays — index `i` of one array overlaps
/// index `i` of the other.
#[derive(Debug)]
pub struct ImprintOutput {
    /// `resultBodyOne`: the first body, copied and split.
    pub body_one: BRepBody,
    /// `resultBodyTwo`: the second body, copied and split.
    pub body_two: BRepBody,
    /// `bodyOneOverlappingFaces`: the faces of `body_one` that overlap, in
    /// the pairs' order.
    pub overlapping_faces_one: Vec<FaceId>,
    /// `bodyTwoOverlappingFaces`: the faces of `body_two` overlapping the
    /// entries of `overlapping_faces_one`.
    pub overlapping_faces_two: Vec<FaceId>,
    /// `bodyOneOverlappingEdges`: the edges of `body_one` whose segments
    /// coincide with an edge of `body_two`.
    pub overlapping_edges_one: Vec<EdgeId>,
    /// `bodyTwoOverlappingEdges`: the edges of `body_two` overlapping the
    /// entries of `overlapping_edges_one`.
    pub overlapping_edges_two: Vec<EdgeId>,
}

// The manager methods of §8 are added step by step (the primitive builders
// and the file I/O follow).

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bbox::OrientedBoundingBox3D;
    use crate::builder::BRepBodyDefinition;
    use cw_geom::{Circle3D, Curve3D, InfiniteLine3D, Line3D, Plane, Surface};
    use cw_math::{BoundingBox3, Point3, Vector3};
    use cw_nurbs::NurbsCurve3;
    use cw_topology::{EdgeId, FaceId, LoopId, Topology, VertexId};

    fn segment_line(from: Point3, to: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create_proper(from, to).expect("a valid segment"))
    }

    fn unit_plane() -> Surface {
        Plane::create(Point3::ORIGIN, Vector3::Z)
            .map(Surface::Plane)
            .expect("valid plane")
    }

    fn line(start: Point3, end: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create_proper(start, end).expect("valid line"))
    }

    /// A square sheet on the XY plane: four vertices, four line edges, one
    /// planar face with one loop of four co-edges.
    fn square_sheet(def: &BRepBodyDefinition) -> BRepBody {
        let v00 = def.create_vertex_definition(Point3::new(0.0, 0.0, 0.0));
        let v10 = def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0));
        let v11 = def.create_vertex_definition(Point3::new(1.0, 1.0, 0.0));
        let v01 = def.create_vertex_definition(Point3::new(0.0, 1.0, 0.0));
        let e00 = def.create_edge_definition_by_curve(
            v00.clone(),
            v10.clone(),
            line(v00.position(), v10.position()),
        );
        let e10 = def.create_edge_definition_by_curve(
            v10.clone(),
            v11.clone(),
            line(v10.position(), v11.position()),
        );
        let e11 = def.create_edge_definition_by_curve(
            v11.clone(),
            v01.clone(),
            line(v11.position(), v01.position()),
        );
        let e01 = def.create_edge_definition_by_curve(
            v01.clone(),
            v00.clone(),
            line(v01.position(), v00.position()),
        );
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let face = shell.face_definitions().add(unit_plane(), false);
        let loop_def = face.loop_definitions().add();
        loop_def.b_rep_co_edge_definitions().add(e00, false);
        loop_def.b_rep_co_edge_definitions().add(e10, false);
        loop_def.b_rep_co_edge_definitions().add(e11, false);
        loop_def.b_rep_co_edge_definitions().add(e01, false);
        def.create_body().expect("square sheet builds")
    }

    #[test]
    fn get_returns_the_same_object() {
        let a = TemporaryBRepManager::get();
        let b = TemporaryBRepManager::get();
        assert!(std::ptr::eq(a, b));
    }

    #[test]
    fn copy_body_is_a_full_new_temporary_copy() {
        let def = BRepBodyDefinition::create();
        let body = square_sheet(&def);
        let out = TemporaryBRepManager::get()
            .copy(BRepEntity::Body(&body))
            .expect("body copies");
        assert_eq!(out.faces().len(), body.faces().len());
        assert_eq!(out.edges().len(), body.edges().len());
        assert_eq!(out.vertices().len(), body.vertices().len());
        assert!(out.is_transient() && out.is_temporary());
        assert!(out.validate().is_empty());
        // The input is unchanged.
        assert_eq!(body.faces().len(), 1);
        assert_eq!(body.edges().len(), 4);
    }

    #[test]
    fn copy_face_gives_a_single_face_sheet() {
        let def = BRepBodyDefinition::create();
        let body = square_sheet(&def);
        let face = body.faces()[0];
        let out = TemporaryBRepManager::get()
            .copy(BRepEntity::Face(&body, face))
            .expect("face copies");
        assert_eq!(out.faces().len(), 1);
        assert_eq!(out.face(face).expect("face kept").loops.len(), 1);
        assert_eq!(out.loops().len(), 1);
        assert_eq!(out.edges().len(), 4);
        assert_eq!(out.vertices().len(), 4);
        assert!(out.validate().is_empty());
    }

    #[test]
    fn copy_loop_gives_a_wire_body() {
        let def = BRepBodyDefinition::create();
        let body = square_sheet(&def);
        let loop_id = body.loops()[0];
        let out = TemporaryBRepManager::get()
            .copy(BRepEntity::Loop(&body, loop_id))
            .expect("loop copies");
        assert_eq!(out.faces().len(), 0);
        assert_eq!(out.edges().len(), 4);
        assert!(out.is_transient() && out.is_temporary());
        assert!(out.validate().is_empty());
    }

    #[test]
    fn copy_edge_gives_a_one_edge_wire_body() {
        let def = BRepBodyDefinition::create();
        let body = square_sheet(&def);
        let edge = body.edges()[0];
        let out = TemporaryBRepManager::get()
            .copy(BRepEntity::Edge(&body, edge))
            .expect("edge copies");
        assert_eq!(out.faces().len(), 0);
        assert_eq!(out.edges().len(), 1);
        assert_eq!(out.vertices().len(), 2);
    }

    #[test]
    fn copy_rejects_a_dangling_entity() {
        let def = BRepBodyDefinition::create();
        let body = square_sheet(&def);
        let err = TemporaryBRepManager::get()
            .copy(BRepEntity::Face(&body, FaceId::new(99)))
            .expect_err("dangling face fails");
        assert_eq!(err.message(), "a validation failure for `bRepEntity`");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);

        let err = TemporaryBRepManager::get()
            .copy(BRepEntity::Loop(&body, LoopId::new(99)))
            .expect_err("dangling loop fails");
        assert_eq!(err.message(), "a validation failure for `bRepEntity`");

        let err = TemporaryBRepManager::get()
            .copy(BRepEntity::Edge(&body, EdgeId::new(99)))
            .expect_err("dangling edge fails");
        assert_eq!(err.message(), "a validation failure for `bRepEntity`");
    }

    /// A temporary body with two planar square faces (two lumps, one shell and one
    /// face each), at z = 0 and z = 1: enough faces for the `deleteFaces` cases.
    fn two_face_body() -> BRepBody {
        let def = BRepBodyDefinition::create();
        for z in [0.0, 1.0] {
            let corners = [
                Point3::new(0.0, 0.0, z),
                Point3::new(1.0, 0.0, z),
                Point3::new(1.0, 1.0, z),
                Point3::new(0.0, 1.0, z),
            ];
            let verts: Vec<_> = corners
                .iter()
                .map(|c| def.create_vertex_definition(*c))
                .collect();
            let mut edges = Vec::new();
            for i in 0..4 {
                let edge = def.create_edge_definition_by_curve(
                    verts[i].clone(),
                    verts[(i + 1) % 4].clone(),
                    line(corners[i], corners[(i + 1) % 4]),
                );
                edges.push(edge);
            }
            let lump = def.lump_definitions().add();
            let shell = lump.shell_definitions().add();
            let plane = Plane::create(Point3::new(0.0, 0.0, z), Vector3::Z)
                .map(Surface::Plane)
                .expect("valid plane");
            let face = shell.face_definitions().add(plane, false);
            let loop_def = face.loop_definitions().add();
            for edge in edges {
                loop_def.b_rep_co_edge_definitions().add(edge, false);
            }
        }
        def.create_body().expect("two-face body builds")
    }

    #[test]
    fn transform_rejects_a_null_body() {
        let err = TemporaryBRepManager::get()
            .transform(None, Some(Matrix4::IDENTITY))
            .expect_err("null body fails");
        assert_eq!(err.message(), "a validation failure for `body`");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
    }

    #[test]
    fn transform_rejects_a_non_transient_body() {
        let mut body = two_face_body();
        body.set_is_transient(false);
        let err = TemporaryBRepManager::get()
            .transform(Some(&mut body), Some(Matrix4::IDENTITY))
            .expect_err("non-transient body fails");
        assert_eq!(err.message(), "a validation failure for `body`");
    }

    #[test]
    fn transform_rejects_a_null_matrix() {
        let mut body = two_face_body();
        let err = TemporaryBRepManager::get()
            .transform(Some(&mut body), None)
            .expect_err("null matrix fails");
        assert_eq!(err.message(), "a validation failure for `transform`");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
    }

    #[test]
    fn transform_identity_is_a_no_op() {
        let mut body = two_face_body();
        let before = body.topology().parts().clone();
        assert!(
            TemporaryBRepManager::get()
                .transform(Some(&mut body), Some(Matrix4::IDENTITY))
                .expect("identity succeeds")
        );
        assert_eq!(body.topology().parts(), &before);
    }

    #[test]
    fn transform_scale_succeeds_without_a_rigidity_check() {
        let mut body = two_face_body();
        // Diagonal scale (2, 1, 1): the x coordinates double.
        let m = Matrix4::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        assert!(
            TemporaryBRepManager::get()
                .transform(Some(&mut body), Some(m))
                .expect("scale succeeds")
        );
        let points: Vec<Point3> = body
            .topology()
            .parts()
            .vertices
            .iter()
            .map(|v| v.point)
            .collect();
        // The z = 0 square's (1, 0, 0) corner moved to (2, 0, 0).
        assert!(points.contains(&Point3::new(2.0, 0.0, 0.0)));
        // The extent follows the transformed vertices.
        assert_eq!(body.bounding_box().max.x, 2.0);
    }

    #[test]
    fn affine_scale_maps_complete_spheres_and_tori_to_exact_rational_surfaces() {
        let manager = TemporaryBRepManager::get();
        let centre = Point3::new(1., 2., -1.);
        for (mut body, half) in [
            (manager.create_sphere(centre, 2.).unwrap(), [2., 2., 2.]),
            (
                manager.create_torus(centre, Vector3::Z, 3., 1.).unwrap(),
                [4., 4., 1.],
            ),
        ] {
            let v = body.volume(1e-6).unwrap();
            let m = Matrix4::from_rows([
                [2., 0., 0., 1.],
                [0., 3., 0., 1.],
                [0., 0., 4., 1.],
                [0., 0., 0., 1.],
            ]);
            manager.transform(Some(&mut body), Some(m)).unwrap();
            let bb = body.bounding_box();
            assert!((bb.min.x - (3. - 2. * half[0])).abs() < 1e-6, "{bb:?}");
            assert!((bb.max.y - (7. + 3. * half[1])).abs() < 1e-6, "{bb:?}");
            assert!((bb.max.z - (-3. + 4. * half[2])).abs() < 1e-6, "{bb:?}");
            let actual = body.volume(1e-6).unwrap();
            assert!(
                (actual - v * 24.).abs() < 1e-5 * v,
                "expected {}, got {actual}",
                v * 24.
            );
        }
    }

    #[test]
    fn affine_scale_changes_the_side_surface_and_volume_of_round_stock() {
        let manager = TemporaryBRepManager::get();
        for end in [1., 2.] {
            let source = manager
                .create_cylinder_or_cone(Point3::new(1., 2., 1.), 1., Point3::new(1., 2., 5.), end)
                .unwrap();
            let v = source.volume(1e-7).unwrap();
            for (x, y) in [(2., 2.), (2., 4.), (4., 2.)] {
                let mut body = source.clone();
                let m = Matrix4::from_rows([
                    [x, 0., 0., -1.],
                    [0., y, 0., 2.],
                    [0., 0., 3., -5.],
                    [0., 0., 0., 1.],
                ]);
                manager.transform(Some(&mut body), Some(m)).unwrap();
                let actual = body.volume(1e-7).unwrap();
                let expected = v * x * y * 3.;
                assert!(
                    (actual - expected).abs() < 1e-6 * expected,
                    "r={end} x={x} y={y} volume {actual}, expected {expected}"
                );
                let bb = body.bounding_box();
                assert!((bb.min.z + 2.).abs() < 1e-6 && (bb.max.z - 10.).abs() < 1e-6);
                assert!((bb.max.y - (y * (2. + end) + 2.)).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn transform_shear_and_reflection_succeed() {
        let mut body = two_face_body();
        // Shear: cell (0, 1) = 1 maps (x, y, z) to (x + y, y, z).
        let shear = Matrix4::from_rows([
            [1.0, 1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        assert!(
            TemporaryBRepManager::get()
                .transform(Some(&mut body), Some(shear))
                .expect("shear succeeds")
        );
        let points: Vec<Point3> = body
            .topology()
            .parts()
            .vertices
            .iter()
            .map(|v| v.point)
            .collect();
        // The (1, 1, 0) corner moved to (2, 1, 0).
        assert!(points.contains(&Point3::new(2.0, 1.0, 0.0)));

        // Reflection: scale (−1, 1, 1) negates the x coordinates.
        let reflect = Matrix4::from_rows([
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        assert!(
            TemporaryBRepManager::get()
                .transform(Some(&mut body), Some(reflect))
                .expect("reflection succeeds")
        );
        let points: Vec<Point3> = body
            .topology()
            .parts()
            .vertices
            .iter()
            .map(|v| v.point)
            .collect();
        assert!(points.contains(&Point3::new(-2.0, 1.0, 0.0)));
    }

    #[test]
    fn delete_faces_rejects_an_empty_array() {
        let err = TemporaryBRepManager::get()
            .plan_face_deletion(&[], true)
            .expect_err("empty array fails");
        assert_eq!(err.message(), "a validation failure for `faces`");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
    }

    #[test]
    fn delete_faces_rejects_a_null_element() {
        let body = two_face_body();
        // A valid entry first, then a null element: the null fails the array.
        let faces: Vec<Option<FaceRef>> = vec![
            Some(FaceRef {
                body: &body,
                id: FaceId::new(0),
            }),
            None,
        ];
        let err = TemporaryBRepManager::get()
            .plan_face_deletion(&faces, true)
            .expect_err("null element fails");
        assert_eq!(err.message(), "a validation failure for `faces`");
    }

    #[test]
    fn delete_faces_rejects_a_face_without_an_owning_body() {
        let body = two_face_body();
        let faces = [Some(FaceRef {
            body: &body,
            id: FaceId::new(99),
        })];
        let err = TemporaryBRepManager::get()
            .plan_face_deletion(&faces, true)
            .expect_err("dangling face fails");
        assert_eq!(err.message(), "a validation failure for `faces`");
    }

    #[test]
    fn delete_faces_rejects_faces_of_two_bodies() {
        let body_one = two_face_body();
        let body_two = two_face_body();
        let faces = [
            Some(FaceRef {
                body: &body_one,
                id: FaceId::new(0),
            }),
            Some(FaceRef {
                body: &body_two,
                id: FaceId::new(0),
            }),
        ];
        let err = TemporaryBRepManager::get()
            .plan_face_deletion(&faces, true)
            .expect_err("two bodies fail");
        assert_eq!(err.message(), "a validation failure for `faces`");
    }

    #[test]
    fn delete_faces_deletes_the_specified_faces_without_healing() {
        let mut body = two_face_body();
        let ids = body.faces();
        assert_eq!(ids.len(), 2);
        let faces = [Some(FaceRef {
            body: &body,
            id: ids[0],
        })];
        let planned = TemporaryBRepManager::get()
            .plan_face_deletion(&faces, true)
            .expect("plan succeeds");
        assert_eq!(planned, vec![ids[0]]);
        assert!(
            TemporaryBRepManager::get()
                .delete_faces(&mut body, &planned)
                .expect("delete succeeds")
        );
        assert_eq!(body.faces().len(), 1);
        // No healing: the edges and vertices survive as free entities.
        assert_eq!(body.edges().len(), 8);
        assert_eq!(body.vertices().len(), 8);
    }

    #[test]
    fn delete_faces_false_deletes_every_other_face() {
        let mut body = two_face_body();
        let ids = body.faces();
        let faces = [Some(FaceRef {
            body: &body,
            id: ids[0],
        })];
        let planned = TemporaryBRepManager::get()
            .plan_face_deletion(&faces, false)
            .expect("plan succeeds");
        // Every OTHER face of the owning body: the one not listed.
        assert_eq!(planned, vec![ids[1]]);
        assert!(
            TemporaryBRepManager::get()
                .delete_faces(&mut body, &planned)
                .expect("delete succeeds")
        );
        assert_eq!(body.faces().len(), 1);
    }

    #[test]
    fn delete_faces_deletes_all_faces() {
        let mut body = two_face_body();
        let ids = body.faces();
        let faces: Vec<Option<FaceRef>> = ids
            .iter()
            .map(|id| {
                Some(FaceRef {
                    body: &body,
                    id: *id,
                })
            })
            .collect();
        let planned = TemporaryBRepManager::get()
            .plan_face_deletion(&faces, true)
            .expect("plan succeeds");
        assert_eq!(planned.len(), 2);
        // Deleting every face of a temporary body returns true (§16.1a).
        assert!(
            TemporaryBRepManager::get()
                .delete_faces(&mut body, &planned)
                .expect("delete succeeds")
        );
        assert_eq!(body.faces().len(), 0);
    }

    fn obb_box(length: f64, width: f64, height: f64) -> OrientedBoundingBox3D {
        OrientedBoundingBox3D::create(
            Point3::ORIGIN,
            Vector3::X,
            Vector3::Y,
            length,
            width,
            height,
        )
        .expect("valid oriented box")
    }

    #[test]
    fn create_box_builds_the_recorded_six_face_solid() {
        let obb = obb_box(2.0, 4.0, 6.0);
        let body = TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("box builds");
        // Six faces, twelve shared edges, eight vertices. The recorded flat numbering
        // (faces 0–5, edges 6–17, vertices 18–25 under one counter, §16.1a) is not
        // reproducible with per-array ids; the relative order is kept (see
        // `kernel::build_box`).
        assert_eq!(body.faces().len(), 6);
        assert_eq!(body.edges().len(), 12);
        assert_eq!(body.vertices().len(), 8);
        assert_eq!(body.loops().len(), 6);
        assert!(body.is_transient() && body.is_temporary());
        // One lump with one closed exterior shell: the body is a solid.
        assert_eq!(body.shells().len(), 1);
        let shell = body.shell(body.shells()[0]).expect("shell resolves");
        assert!(shell.closed && !shell.void);
        assert!(
            body.topology()
                .is_solid(body.body_id())
                .expect("the solid query succeeds"),
            "the closed box is a solid"
        );
        // The extent is the box's own axis-aligned extent.
        assert_eq!(body.bounding_box().min, Point3::new(-1.0, -2.0, -3.0));
        assert_eq!(body.bounding_box().max, Point3::new(1.0, 2.0, 3.0));
        assert!(body.validate().is_empty(), "the closed box is valid");
    }

    #[test]
    fn a_face_region_follows_the_part_of_a_circle_its_edge_uses() {
        use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
        // A half disc: the upper half of a unit circle (an edge over half of
        // a full circle's range) closed by its diameter.
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = Circle3D::create_by_center(Point3::ORIGIN, z, 1.0).unwrap();
        let p0 = circle.evaluate(0.0, 0).unwrap().point;
        let p1 = circle.evaluate(std::f64::consts::PI, 0).unwrap().point;
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).unwrap();
        let shell = topo.add_shell(lump, false).unwrap();
        let (v0, v1) = (topo.add_vertex(p0), topo.add_vertex(p1));
        let arc = topo.add_edge(Curve3D::Circle(circle), v0, v1).unwrap();
        topo.parts_mut().edges[arc.index() as usize].range =
            Some(cw_math::Interval::new(0.0, std::f64::consts::PI));
        let line = topo
            .add_edge(Curve3D::Line(Line3D::create(p1, p0).unwrap()), v1, v0)
            .unwrap();
        let face = topo
            .add_face(
                Surface::Plane(Plane::create(Point3::ORIGIN, z).unwrap()),
                shell,
            )
            .unwrap();
        let lp = topo.add_loop(face).unwrap();
        topo.add_coedge(arc, lp, true).unwrap();
        topo.add_coedge(line, lp, true).unwrap();
        topo.parts_mut().faces[face.index() as usize].sides = cw_topology::FaceSides::Sheet;
        topo.rebuild_index();
        let body = BRepBody::from_built_topology(topo);
        let eval = body.face_evaluator(body.faces()[0]).unwrap();
        let mid = circle
            .evaluate(0.5 * std::f64::consts::PI, 0)
            .unwrap()
            .point;
        let on = |p: Point3| eval.is_parameter_on_face(eval.parameter_at_point(p).unwrap());
        assert!(on(Point3::ORIGIN + (mid - Point3::ORIGIN) * 0.5));
        assert!(!on(Point3::ORIGIN - (mid - Point3::ORIGIN) * 0.5));
        assert!((eval.area().unwrap() - 0.5 * std::f64::consts::PI).abs() < 1e-6);
    }

    #[test]
    fn an_edited_topology_keeps_the_face_handles_and_numbers_new_faces_on() {
        let mut body = TemporaryBRepManager::get()
            .create_box(&obb_box(2.0, 4.0, 6.0))
            .expect("box builds");
        body.remove_faces(&[FaceId::new(1)]);
        let handles = body.faces();
        assert_eq!(handles.len(), 5);
        assert!(!handles.contains(&FaceId::new(1)));
        // The same topology with one face appended (a copy of the first).
        let mut topo = body.topology().clone();
        let first = topo.parts().faces[0].clone();
        let shell = first.shell;
        let slot = FaceId::new(topo.parts().faces.len() as u32);
        topo.parts_mut().faces.push(cw_topology::Face {
            loops: Vec::new(),
            ..first
        });
        topo.parts_mut().shells[shell.index() as usize]
            .faces
            .push(slot);
        topo.rebuild_index();
        let edited = body.with_edited_topology(topo);
        let mut want = handles.clone();
        want.push(FaceId::new(6));
        assert_eq!(edited.faces(), want);
        assert_eq!(edited.face_slot(FaceId::new(6)), Some(slot));
        for h in handles {
            assert_eq!(edited.face_slot(h), body.face_slot(h));
        }
    }

    #[test]
    fn create_box_faces_follow_the_recorded_order() {
        let obb = obb_box(2.0, 4.0, 6.0);
        let body = TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("box builds");
        // §16.1a: faces in order +Z, −Z, −Y, −X, +Y, +X, each with pointOnFace at its
        // center. For the axis-aligned box the plane origins are the face centers.
        let expected: [(Vector3, Point3); 6] = [
            (Vector3::Z, Point3::new(0.0, 0.0, 3.0)),
            (-Vector3::Z, Point3::new(0.0, 0.0, -3.0)),
            (-Vector3::Y, Point3::new(0.0, -2.0, 0.0)),
            (-Vector3::X, Point3::new(-1.0, 0.0, 0.0)),
            (Vector3::Y, Point3::new(0.0, 2.0, 0.0)),
            (Vector3::X, Point3::new(1.0, 0.0, 0.0)),
        ];
        for (face_id, (normal, origin)) in body.faces().into_iter().zip(expected) {
            let face = body.face(face_id).expect("face resolves");
            let Surface::Plane(plane) = &face.surface else {
                panic!("box faces are planar");
            };
            assert_eq!(plane.normal(), normal);
            assert_eq!(plane.origin(), origin);
        }
    }

    #[test]
    fn create_box_rejects_a_zero_length_or_width() {
        let mgr = TemporaryBRepManager::get();
        let err = mgr
            .create_box(&obb_box(0.0, 2.0, 6.0))
            .expect_err("zero length fails");
        assert_eq!(err.message(), "a validation failure for `box`");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        let err = mgr
            .create_box(&obb_box(2.0, 0.0, 6.0))
            .expect_err("zero width fails");
        assert_eq!(err.message(), "a validation failure for `box`");
    }

    #[test]
    fn create_box_zero_height_collapses_to_a_sheet() {
        let obb = obb_box(2.0, 4.0, 0.0);
        let body = TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("zero height returns a body");
        // The double-sided bottom sheet: one face, four edges, four vertices.
        // The extent keeps the positive X and Y extent of the box.
        assert_eq!(body.faces().len(), 1);
        assert_eq!(body.edges().len(), 4);
        assert_eq!(body.vertices().len(), 4);
        let bb = body.bounding_box();
        assert!(bb.max.x > bb.min.x && bb.max.y > bb.min.y);
        assert_eq!(bb.max.z, bb.min.z);
    }

    #[test]
    fn create_sphere_builds_the_recorded_one_face_body() {
        let body = TemporaryBRepManager::get()
            .create_sphere(Point3::ORIGIN, 2.0)
            .expect("the sphere builds");
        // §16.1a: "A sphere has no loop at index 0" — one face, no loops, no edges or
        // vertices. The recorded volume (33.510321638291124 cm³) cannot be asserted:
        // the crate has no volume computation.
        assert_eq!(body.faces().len(), 1);
        assert!(body.loops().is_empty());
        assert!(body.edges().is_empty());
        assert!(body.vertices().is_empty());
        assert!(body.is_transient() && body.is_temporary());
        let face = body.face(body.faces()[0]).expect("the face resolves");
        match &face.surface {
            Surface::Sphere(sphere) => {
                assert_eq!(sphere.origin(), Point3::ORIGIN);
                assert_eq!(sphere.radius(), 2.0);
            }
            _ => panic!("the sphere face carries the sphere surface"),
        }
        // One lump with one closed exterior shell.
        assert_eq!(body.shells().len(), 1);
        let shell = body.shell(body.shells()[0]).expect("the shell resolves");
        assert!(shell.closed && !shell.void);
        // A loopless face is valid on a sphere, and its closed shell is a solid.
        assert!(
            body.topology()
                .is_solid(body.body_id())
                .expect("the solid query succeeds")
        );
        let problems = body.validate();
        assert!(problems.is_empty(), "{problems:?}");
        // The extent is the exact box: centre ± radius (the kernel's
        // getEntityBox is exact per §8).
        assert_eq!(body.bounding_box().min, Point3::new(-2.0, -2.0, -2.0));
        assert_eq!(body.bounding_box().max, Point3::new(2.0, 2.0, 2.0));
    }

    #[test]
    fn create_sphere_rejects_a_non_positive_radius_with_code_2() {
        // §16.1a: sphere radius 0 or −1 fails with 2 — temporary solids differ from
        // transient surfaces, where a zero radius succeeds.
        let mgr = TemporaryBRepManager::get();
        for radius in [0.0, -1.0] {
            let err = mgr
                .create_sphere(Point3::ORIGIN, radius)
                .expect_err("the radius fails");
            assert_eq!(
                err.code(),
                crate::error::GenericErrorCode::InternalValidationError
            );
        }
        // Not recorded: a non-finite radius fails the same way (the torus radii rule).
        for radius in [f64::NAN, f64::INFINITY] {
            let err = mgr
                .create_sphere(Point3::ORIGIN, radius)
                .expect_err("the radius fails");
            assert_eq!(
                err.code(),
                crate::error::GenericErrorCode::InternalValidationError
            );
        }
    }

    #[test]
    fn create_sphere_rejects_a_non_finite_center() {
        // §8: the validation parameter of createSphere is `center`.
        let mgr = TemporaryBRepManager::get();
        for center in [
            Point3::new(f64::NAN, 0.0, 0.0),
            Point3::new(0.0, f64::INFINITY, 0.0),
        ] {
            let err = mgr
                .create_sphere(center, 2.0)
                .expect_err("the centre fails");
            assert_eq!(err.message(), "a validation failure for `center`");
            assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        }
    }

    #[test]
    fn create_torus_builds_the_recorded_spindle_solid() {
        // §16.1a: a major 1, minor 2 torus around Z succeeds (the spindle torus; its
        // recorded volume 85.28627869535917 cm³ cannot be asserted — the crate has no
        // volume computation). The loopless-face divergences are the sphere's (see
        // `kernel::build_torus`).
        let body = TemporaryBRepManager::get()
            .create_torus(Point3::ORIGIN, Vector3::Z, 1.0, 2.0)
            .expect("the spindle torus builds");
        assert_eq!(body.faces().len(), 1);
        assert!(body.loops().is_empty());
        assert!(body.is_transient() && body.is_temporary());
        let face = body.face(body.faces()[0]).expect("the face resolves");
        match &face.surface {
            Surface::Torus(torus) => {
                assert_eq!(torus.axis(), Vector3::Z);
                assert_eq!(torus.major_radius(), 1.0);
                assert_eq!(torus.minor_radius(), 2.0);
            }
            _ => panic!("the torus face carries the torus surface"),
        }
        // The exact extent: major + minor in X and Y, minor along the axis.
        assert_eq!(body.bounding_box().min, Point3::new(-3.0, -3.0, -2.0));
        assert_eq!(body.bounding_box().max, Point3::new(3.0, 3.0, 2.0));
    }

    #[test]
    fn create_torus_rejects_non_positive_radii_with_code_2() {
        // §16.1a: minor 0 or −1 at major 1 fails with 2; major −1, −1e−15 or 0 at
        // minor 1 fails with 2. The rejections come from the surface layer's radii
        // check (majorRadius > 0 / minorRadius > 0, code 2).
        let mgr = TemporaryBRepManager::get();
        for (major, minor) in [
            (1.0, 0.0),
            (1.0, -1.0),
            (-1.0, 1.0),
            (-1e-15, 1.0),
            (0.0, 1.0),
        ] {
            let err = mgr
                .create_torus(Point3::ORIGIN, Vector3::Z, major, minor)
                .expect_err("the radii fail");
            assert_eq!(
                err.code(),
                crate::error::GenericErrorCode::InternalValidationError,
                "major {major}, minor {minor}"
            );
        }
    }

    #[test]
    fn create_torus_rejects_a_bad_axis() {
        // §8: validation applies to `axis` — a zero-length or non-finite axis raises
        // a validation failure for `axis` (code 3).
        let mgr = TemporaryBRepManager::get();
        for axis in [Vector3::ZERO, Vector3::new(f64::NAN, 0.0, 1.0)] {
            let err = mgr
                .create_torus(Point3::ORIGIN, axis, 1.0, 1.0)
                .expect_err("the axis fails");
            assert_eq!(err.message(), "a validation failure for `axis`");
            assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        }
    }

    #[test]
    fn create_torus_extent_follows_the_tilted_axis() {
        // The support along each world axis is major·s + minor with s the projection
        // factor sqrt(1 − (w·a)²) of the unit axis; for the 45° XY axis that is
        // sqrt(1/2) in X and Y and 1 in Z.
        let axis = Vector3::new(1.0, 1.0, 0.0).normalized();
        let body = TemporaryBRepManager::get()
            .create_torus(Point3::ORIGIN, axis, 1.0, 1.0)
            .expect("the torus builds");
        let s = 0.5f64.sqrt();
        let bb = body.bounding_box();
        assert!((bb.max.x - (s + 1.0)).abs() < 1e-12, "x: {}", bb.max.x);
        assert!((bb.max.y - (s + 1.0)).abs() < 1e-12, "y: {}", bb.max.y);
        assert!((bb.max.z - 2.0).abs() < 1e-12, "z: {}", bb.max.z);
        assert!((bb.min.x + (s + 1.0)).abs() < 1e-12);
    }

    #[test]
    fn create_cylinder_or_cone_builds_the_recorded_solid() {
        // §16.1a: a unit-radius solid cylinder from 0 to 2Z — face order side, bottom,
        // top; the side has two single-co-edge loops; the disk faces share the circle
        // edges. The recorded face ids (0, 3, 5) are flat kernel numbering and not
        // reproducible (the createBox divergence).
        let body = TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 1.0)
            .expect("the cylinder builds");
        assert!(body.is_transient() && body.is_temporary());
        assert_eq!(body.faces().len(), 3);
        // The recorded order: side, bottom, top.
        let faces: Vec<_> = body
            .faces()
            .iter()
            .map(|f| body.face(*f).expect("the face resolves"))
            .collect();
        match &faces[0].surface {
            Surface::Cylinder(cyl) => {
                assert_eq!(cyl.radius(), 1.0);
                assert_eq!(cyl.axis(), Vector3::Z);
            }
            _ => panic!("the first face is the cylindrical side"),
        }
        assert!(matches!(&faces[1].surface, Surface::Plane(_)));
        assert!(matches!(&faces[2].surface, Surface::Plane(_)));
        // The side face: two loops, each a single co-edge on a closed circle edge.
        let side = faces[0];
        assert_eq!(side.loops.len(), 2);
        for &loop_id in &side.loops {
            let lp = body.loop_(loop_id).expect("the loop resolves");
            assert_eq!(lp.coedges.len(), 1);
        }
        // The two side loops use different edges, and each is shared with a disk face.
        let side_edges: Vec<_> = side
            .loops
            .iter()
            .map(|&l| {
                let c = body
                    .topology()
                    .coedge(body.loop_(l).unwrap().coedges[0])
                    .unwrap();
                c.edge
            })
            .collect();
        assert_ne!(side_edges[0], side_edges[1]);
        for &e in &side_edges {
            let edge = body.edge(e).expect("the edge resolves");
            assert!(edge.is_closed(), "the end edges are closed circles");
            // Shared with one disk face: two co-edges in total.
            let uses = body
                .coedges()
                .iter()
                .filter(|&&c| body.topology().coedge(c).is_some_and(|co| co.edge == e))
                .count();
            assert_eq!(uses, 2, "each end edge is shared by side and disk");
            match edge.curve.as_ref().expect("the edge has a curve") {
                Curve3D::Circle(c) => {
                    assert_eq!(c.radius(), 1.0);
                }
                _ => panic!("the end edges are circles"),
            }
        }
        // Two vertices (one per closed circle) and the exact extent.
        assert_eq!(body.vertices().len(), 2);
        let bb = body.bounding_box();
        assert_eq!(bb.min, Point3::new(-1.0, -1.0, 0.0));
        assert_eq!(bb.max, Point3::new(1.0, 1.0, 2.0));
        // A closed solid shell.
        assert_eq!(body.shells().len(), 1);
        let shell = body.shell(body.shells()[0]).expect("the shell resolves");
        assert!(shell.closed && !shell.void);
        assert!(
            body.topology()
                .is_solid(body.body_id())
                .expect("the solid query succeeds")
        );
        let problems = body.validate();
        assert!(
            problems.is_empty(),
            "unexpected validity problems: {problems:?}"
        );
    }

    #[test]
    fn create_cylinder_or_cone_frustum_uses_a_cone_surface() {
        // Different radii give a cone (frustum, §8): the side surface is the Cone and
        // the face order stays side, bottom, top.
        let body = TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 2.0)
            .expect("the frustum builds");
        assert_eq!(body.faces().len(), 3);
        let side = body.face(body.faces()[0]).expect("the face resolves");
        match &side.surface {
            Surface::Cone(cone) => {
                assert_eq!(cone.radius(), 1.0);
                // Widening along +Z: the half-angle is atan((2 − 1) / 2).
                assert!((cone.half_angle() - 0.5f64.atan()).abs() < 1e-15);
            }
            _ => panic!("the frustum side is conical"),
        }
        let bb = body.bounding_box();
        assert_eq!(bb.min, Point3::new(-2.0, -2.0, 0.0));
        assert_eq!(bb.max, Point3::new(2.0, 2.0, 2.0));
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_cylinder_or_cone_pointed_cone_has_an_apex_pole() {
        // §16.1a: reversing the radius pair to (1, 0) produces a pointed cone (of
        // volume π — not assertable, the crate has no volume computation). The apex
        // is a degenerate edge at pointTwo whose start and end vertex are the apex.
        let body = TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 3.0), 0.0)
            .expect("the pointed cone builds");
        // Side and base only — the apex is a point, not a disk.
        assert_eq!(body.faces().len(), 2);
        let side = body.face(body.faces()[0]).expect("the face resolves");
        match &side.surface {
            Surface::Cone(cone) => {
                assert_eq!(cone.radius(), 1.0);
                // Narrowing along +Z to the apex at z = 3: half-angle −atan(1/3).
                assert!((cone.half_angle() + (1.0f64 / 3.0).atan()).abs() < 1e-15);
            }
            _ => panic!("the pointed cone side is conical"),
        }
        // The apex pole: a degenerate edge (the same vertex at both ends) with one
        // co-edge in its own loop of the side face.
        assert_eq!(body.edges().len(), 2);
        let poles: Vec<_> = body
            .edges()
            .iter()
            .map(|e| body.edge(*e).expect("the edge resolves"))
            .filter(|e| e.is_degenerate())
            .collect();
        assert_eq!(poles.len(), 1, "exactly one apex pole");
        assert_eq!(poles[0].start, poles[0].end);
        // The extent: the base disk at z = 0, the apex at (0, 0, 3).
        let bb = body.bounding_box();
        assert_eq!(bb.min, Point3::new(-1.0, -1.0, 0.0));
        assert_eq!(bb.max, Point3::new(1.0, 1.0, 3.0));
        // The pole is exempt from the two-use rule, so the shell still closes.
        assert!(
            body.topology()
                .is_solid(body.body_id())
                .expect("the solid query succeeds")
        );
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_cylinder_or_cone_rejects_the_recorded_radius_cases() {
        // §8: first radius 0 or −1 with second radius 1 and separation 3 fails with
        // code 2. The generalization (the first radius finite and strictly positive)
        // covers both recorded values; the second radius may be 0 (the recorded
        // pointed cone) but not negative or non-finite.
        let mgr = TemporaryBRepManager::get();
        let p1 = Point3::ORIGIN;
        let p2 = Point3::new(0.0, 0.0, 3.0);
        for r1 in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let err = mgr
                .create_cylinder_or_cone(p1, r1, p2, 1.0)
                .expect_err("the first radius fails");
            assert_eq!(
                err.code(),
                crate::error::GenericErrorCode::InternalValidationError,
                "r1 {r1}"
            );
        }
        for r2 in [-1.0, f64::NAN, f64::NEG_INFINITY] {
            let err = mgr
                .create_cylinder_or_cone(p1, 1.0, p2, r2)
                .expect_err("the second radius fails");
            assert_eq!(
                err.code(),
                crate::error::GenericErrorCode::InternalValidationError,
                "r2 {r2}"
            );
        }
    }

    #[test]
    fn create_cylinder_or_cone_kernel_refusals_are_internal_errors() {
        // The kernel refuses points closer than its point tolerance (strictly —
        // identical points and 1e-15 apart alike), a first radius below the
        // tolerance and a second radius below its negative: code 2, never a null.
        let mgr = TemporaryBRepManager::get();
        let code = |r: Result<BRepBody, BRepError>| r.expect_err("the kernel refuses").code();
        let internal = crate::error::GenericErrorCode::InternalValidationError;
        let p = Point3::new(1.0, 2.0, 3.0);
        assert_eq!(code(mgr.create_cylinder_or_cone(p, 1.0, p, 2.0)), internal);
        assert_eq!(
            code(mgr.create_cylinder_or_cone(
                Point3::ORIGIN,
                1.0,
                Point3::new(0.0, 0.0, 1e-15),
                1.0
            )),
            internal
        );
        assert_eq!(
            code(mgr.create_cylinder_or_cone(
                Point3::ORIGIN,
                1e-7,
                Point3::new(0.0, 0.0, 1.0),
                1.0
            )),
            internal
        );
        assert_eq!(
            code(mgr.create_cylinder_or_cone(
                Point3::ORIGIN,
                1.0,
                Point3::new(0.0, 0.0, 1.0),
                -1.0
            )),
            internal
        );
        // Just past the tolerance builds: a 2e-6 tall cylinder.
        let thin = mgr
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2e-6), 1.0)
            .expect("a separation of 2e-6 builds");
        assert_eq!(thin.faces().len(), 3);
        assert!((thin.bounding_box().max.z - 2e-6).abs() < 1e-18);
        // A second radius between the negative tolerance and zero is taken by its
        // magnitude: the top circle has radius 5e-7.
        let narrow = mgr
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 1.0), -5e-7)
            .expect("a second radius of -5e-7 builds");
        assert_eq!(narrow.faces().len(), 3);
        let top_radius = narrow
            .edges()
            .iter()
            .filter_map(|e| narrow.edge(*e))
            .find_map(|edge| match &edge.curve {
                Some(Curve3D::Circle(c)) if c.center().z == 1.0 => Some(c.radius()),
                _ => None,
            })
            .expect("the top circle");
        assert!((top_radius - 5e-7).abs() < 1e-20);
    }

    #[test]
    fn create_cylinder_or_cone_rejects_non_finite_points() {
        // §8: a validation failure for `pointOne`/`pointTwo`. The trigger is not
        // recorded; the non-finite coordinates map to it (the createSphere `center`
        // row and the finite-coordinate rule).
        let mgr = TemporaryBRepManager::get();
        let err = mgr
            .create_cylinder_or_cone(
                Point3::new(f64::NAN, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 3.0),
                1.0,
            )
            .expect_err("pointOne fails");
        assert_eq!(err.message(), "a validation failure for `pointOne`");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        let err = mgr
            .create_cylinder_or_cone(
                Point3::ORIGIN,
                1.0,
                Point3::new(0.0, f64::INFINITY, 0.0),
                1.0,
            )
            .expect_err("pointTwo fails");
        assert_eq!(err.message(), "a validation failure for `pointTwo`");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
    }

    #[test]
    fn create_elliptical_cylinder_or_cone_builds_the_analogous_solid() {
        // The elliptical analogue of the circular primitive: face order side, bottom,
        // top; the side has two single-co-edge loops; the closed elliptical end edges
        // are shared with the planar disk faces. The elliptical topology itself is not
        // recorded — it mirrors the recorded circular order.
        let body = TemporaryBRepManager::get()
            .create_elliptical_cylinder_or_cone(
                Point3::ORIGIN,
                2.0,
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                2.0,
                Vector3::X,
            )
            .expect("the elliptical solid builds");
        assert!(body.is_transient() && body.is_temporary());
        assert_eq!(body.faces().len(), 3);
        let faces: Vec<_> = body
            .faces()
            .iter()
            .map(|f| body.face(*f).expect("the face resolves"))
            .collect();
        match &faces[0].surface {
            Surface::EllipticalCylinder(ec) => {
                assert_eq!(ec.major_radius(), 2.0);
                assert_eq!(ec.minor_radius(), 1.0);
                assert_eq!(ec.major_axis(), Vector3::X);
            }
            _ => panic!("the first face is the elliptical cylinder side"),
        }
        assert!(matches!(&faces[1].surface, Surface::Plane(_)));
        assert!(matches!(&faces[2].surface, Surface::Plane(_)));
        // The side: two loops, each a single co-edge on a closed elliptical edge; each
        // edge is shared with one disk face.
        let side = faces[0];
        assert_eq!(side.loops.len(), 2);
        let side_edges: Vec<_> = side
            .loops
            .iter()
            .map(|&l| {
                let c = body
                    .topology()
                    .coedge(body.loop_(l).unwrap().coedges[0])
                    .unwrap();
                c.edge
            })
            .collect();
        assert_ne!(side_edges[0], side_edges[1]);
        for &e in &side_edges {
            let edge = body.edge(e).expect("the edge resolves");
            assert!(edge.is_closed(), "the end edges are closed ellipses");
            let uses = body
                .coedges()
                .iter()
                .filter(|&&c| body.topology().coedge(c).is_some_and(|co| co.edge == e))
                .count();
            assert_eq!(uses, 2, "each end edge is shared by side and disk");
            match edge.curve.as_ref().expect("the edge has a curve") {
                Curve3D::Ellipse(el) => {
                    assert!(el.major_radius() > el.minor_radius());
                }
                _ => panic!("the end edges are ellipses"),
            }
        }
        // Two vertices (one per closed ellipse) and the exact extent: the cross-section
        // spans x ∈ [−2, 2], y ∈ [−1, 1].
        assert_eq!(body.vertices().len(), 2);
        let bb = body.bounding_box();
        assert_eq!(bb.min, Point3::new(-2.0, -1.0, 0.0));
        assert_eq!(bb.max, Point3::new(2.0, 1.0, 2.0));
        assert!(
            body.topology()
                .is_solid(body.body_id())
                .expect("the solid query succeeds")
        );
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_elliptical_cylinder_or_cone_derives_the_minor_radius() {
        // The recorded derivation (§8 table): the minor radius at point two keeps the
        // minor/major ratio of point one. major 2 → 4 with minor 1 at separation 2
        // gives minor 2 at the top, and the side is an elliptical cone.
        let body = TemporaryBRepManager::get()
            .create_elliptical_cylinder_or_cone(
                Point3::ORIGIN,
                2.0,
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                4.0,
                Vector3::X,
            )
            .expect("the elliptical frustum builds");
        let side = body.face(body.faces()[0]).expect("the face resolves");
        match &side.surface {
            Surface::EllipticalCone(ec) => {
                assert_eq!(ec.major_radius(), 2.0);
                assert_eq!(ec.minor_radius(), 1.0);
                // The major-radius slope: atan((4 − 2) / 2).
                assert!((ec.half_angle() - 1.0f64.atan()).abs() < 1e-15);
            }
            _ => panic!("the frustum side is an elliptical cone"),
        }
        // The derived minor radius shows up on the top end edge.
        let top = body
            .edges()
            .iter()
            .filter_map(|e| body.edge(*e))
            .find_map(
                |edge| match edge.curve.as_ref().expect("the edge has a curve") {
                    Curve3D::Ellipse(el) if el.get_data().0.z == 2.0 => Some(el),
                    _ => None,
                },
            )
            .expect("the top ellipse edge");
        assert_eq!(top.major_radius(), 4.0);
        assert_eq!(top.minor_radius(), 2.0, "minor2 = 4 · (1 / 2)");
        // The extent: the top ellipse dominates, x ∈ [−4, 4], y ∈ [−2, 2].
        let bb = body.bounding_box();
        assert_eq!(bb.min, Point3::new(-4.0, -2.0, 0.0));
        assert_eq!(bb.max, Point3::new(4.0, 2.0, 2.0));
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_elliptical_cylinder_or_cone_projects_a_tilted_major_axis() {
        // The direction is projected across the axis: (1, 0, 1) on a +Z axis builds
        // the same body as (1, 0, 0). A direction along the axis, or a zero one,
        // leaves nothing after the projection: an internal error.
        let mgr = TemporaryBRepManager::get();
        let build = |dir: Vector3| {
            mgr.create_elliptical_cylinder_or_cone(
                Point3::ORIGIN,
                2.0,
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                2.0,
                dir,
            )
        };
        let tilted = build(Vector3::new(1.0, 0.0, 1.0)).expect("the tilted direction builds");
        let straight = build(Vector3::X).expect("the perpendicular direction builds");
        assert_eq!(tilted, straight);
        let bb = tilted.bounding_box();
        assert!((bb.min - Point3::new(-2.0, -1.0, 0.0)).length() < 1e-12);
        assert!((bb.max - Point3::new(2.0, 1.0, 2.0)).length() < 1e-12);
        for dir in [Vector3::Z, Vector3::ZERO] {
            let err = build(dir).expect_err("nothing is left across the axis");
            assert_eq!(
                err.code(),
                crate::error::GenericErrorCode::InternalValidationError
            );
        }
    }

    #[test]
    fn create_elliptical_cylinder_or_cone_radius_cases() {
        let mgr = TemporaryBRepManager::get();
        let top = Point3::new(0.0, 0.0, 2.0);
        // A second major radius of 0: the pointed elliptical cone — side and base,
        // a degenerate apex edge at pointTwo.
        let pointed = mgr
            .create_elliptical_cylinder_or_cone(Point3::ORIGIN, 2.0, 1.0, top, 0.0, Vector3::X)
            .expect("major2 = 0 builds the pointed cone");
        assert_eq!(pointed.faces().len(), 2);
        assert_eq!(pointed.edges().len(), 2);
        assert_eq!(pointed.vertices().len(), 2);
        let apex = pointed
            .edges()
            .iter()
            .filter_map(|e| pointed.edge(*e))
            .find(|e| e.is_degenerate())
            .expect("the apex edge");
        assert_eq!(
            pointed.vertex(apex.start).expect("the apex vertex").point,
            top
        );
        assert!(matches!(
            pointed.face(pointed.faces()[0]).expect("the side").surface,
            Surface::EllipticalCone(_)
        ));
        let bb = pointed.bounding_box();
        assert!((bb.min - Point3::new(-2.0, -1.0, 0.0)).length() < 1e-12);
        assert!((bb.max - Point3::new(2.0, 1.0, 2.0)).length() < 1e-12);

        // A minor larger than the major: accepted, the larger radius lies across the
        // direction — x spans ±1 and y spans ±2.
        let swapped = mgr
            .create_elliptical_cylinder_or_cone(Point3::ORIGIN, 1.0, 2.0, top, 1.0, Vector3::X)
            .expect("minor > major builds");
        let bb = swapped.bounding_box();
        assert!((bb.min - Point3::new(-1.0, -2.0, 0.0)).length() < 1e-12);
        assert!((bb.max - Point3::new(1.0, 2.0, 2.0)).length() < 1e-12);
        match &swapped.face(swapped.faces()[0]).expect("the side").surface {
            Surface::EllipticalCylinder(ec) => {
                assert_eq!(ec.major_radius(), 2.0);
                assert_eq!(ec.minor_radius(), 1.0);
                assert!((ec.major_axis() - Vector3::Y).length() < 1e-12);
            }
            _ => panic!("the side is an elliptical cylinder"),
        }

        // Kernel refusals: coincident points, first radii below the tolerance, a
        // second major radius below its negative — code 2 each.
        let internal = crate::error::GenericErrorCode::InternalValidationError;
        for (p2, a1, b1, a2) in [
            (Point3::ORIGIN, 2.0, 1.0, 2.0),
            (top, 0.0, 1.0, 2.0),
            (top, -1.0, 1.0, 2.0),
            (top, f64::NAN, 1.0, 2.0),
            (top, 2.0, 0.0, 2.0),
            (top, 2.0, 1.0, -1.0),
        ] {
            let err = mgr
                .create_elliptical_cylinder_or_cone(Point3::ORIGIN, a1, b1, p2, a2, Vector3::X)
                .expect_err("the kernel refuses");
            assert_eq!(err.code(), internal, "{p2:?} {a1} {b1} {a2}");
        }
    }

    #[test]
    fn create_wire_from_curves_two_separated_segments() {
        // Recorded: the separated collinear segments [0,1] and [5,7] on X
        // produce two wires in one body.
        let curves = [
            segment_line(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
            segment_line(Point3::new(5.0, 0.0, 0.0), Point3::new(7.0, 0.0, 0.0)),
        ];
        let (body, edge_map) = TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, false)
            .expect("the wire body builds");
        assert!(body.is_transient() && body.is_temporary());
        // edgeMap[i] ↔ curves[i]: one edge per curve, in curve order.
        assert_eq!(edge_map, body.edges());
        assert_eq!(body.edges().len(), 2);
        // A wire body: free edges only — no faces, loops or lumps.
        assert!(body.faces().is_empty());
        assert!(body.loops().is_empty());
        assert!(body.shells().is_empty());
        // Two wires: four distinct vertices, extent x ∈ [0, 7].
        assert_eq!(body.vertices().len(), 4);
        let bb = body.bounding_box();
        assert_eq!(bb.min, Point3::new(0.0, 0.0, 0.0));
        assert_eq!(bb.max, Point3::new(7.0, 0.0, 0.0));
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_wire_from_curves_quadratic_nurbs_is_a_single_edge() {
        // Recorded: a quadratic NurbsCurve3D also succeeds as a single edge.
        let curve = NurbsCurve3::create_non_rational(
            &[
                Point3::ORIGIN,
                Point3::new(0.5, 1.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
            ],
            2,
            &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            false,
        )
        .expect("the quadratic curve builds");
        let (body, edge_map) = TemporaryBRepManager::get()
            .create_wire_from_curves(&[Curve3D::Nurbs(curve)], false)
            .expect("the wire body builds");
        assert_eq!(edge_map.len(), 1);
        assert_eq!(body.edges().len(), 1);
        // An open curve: two distinct end vertices.
        assert_eq!(body.vertices().len(), 2);
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_wire_from_curves_chain_sharing_an_endpoint_is_not_self_intersection() {
        // A shared endpoint is a legitimate junction: a chain of curves joined
        // end to end is not a self-intersection.
        let curves = [
            segment_line(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
            segment_line(Point3::new(1.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)),
        ];
        let (body, _) = TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, false)
            .expect("the chain builds");
        assert_eq!(body.edges().len(), 2);
        // The joined ends share one vertex.
        assert_eq!(body.vertices().len(), 3);
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_wire_from_curves_self_intersection_respects_the_flag() {
        // Two segments crossing at right angles: the flag off fails with the
        // kernel's code-3 failure (no parameter named), the flag on builds.
        let curves = [
            segment_line(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0)),
            segment_line(Point3::new(1.0, -1.0, 0.0), Point3::new(1.0, 1.0, 0.0)),
        ];
        let err = TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, false)
            .expect_err("the self-intersection fails");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        assert!(!err.message().starts_with("a validation failure"));
        let (body, _) = TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, true)
            .expect("the flag admits the self-intersection");
        assert_eq!(body.edges().len(), 2);
    }

    #[test]
    fn create_wire_from_curves_collinear_overlap_is_a_self_intersection() {
        // [0,2] and [1,3] overlap on [1,2]: a positive-length collinear
        // overlap is an intersection even where the curves would meet at a
        // junction.
        let curves = [
            segment_line(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0)),
            segment_line(Point3::new(1.0, 0.0, 0.0), Point3::new(3.0, 0.0, 0.0)),
        ];
        let err = TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, false)
            .expect_err("the overlap fails");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, true)
            .expect("the flag admits the overlap");
    }

    #[test]
    fn create_wire_from_curves_rejects_an_invalid_curve_type() {
        // An infinite line is not valid bounded edge geometry (the record lists
        // the valid curve types; the topology's own edge rule agrees).
        let curves = [Curve3D::InfiniteLine(
            InfiniteLine3D::create(Point3::ORIGIN, Vector3::X).expect("valid line"),
        )];
        let err = TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, false)
            .expect_err("the infinite line fails");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `curves`");
    }

    #[test]
    fn create_wire_from_curves_closed_curve_has_one_vertex() {
        // A full circle is one closed edge carrying the same vertex at both
        // ends (the topology's rule for closed edge geometry).
        let circle =
            Circle3D::create_proper(Point3::ORIGIN, Vector3::Z, 1.0).expect("valid circle");
        let (body, _) = TemporaryBRepManager::get()
            .create_wire_from_curves(&[Curve3D::Circle(circle)], false)
            .expect("the wire body builds");
        assert_eq!(body.edges().len(), 1);
        assert_eq!(body.vertices().len(), 1);
        let edge = body.edge(body.edges()[0]).expect("the edge resolves");
        assert!(edge.is_closed());
        assert!(body.validate().is_empty());
    }

    #[test]
    fn create_helix_wire_recorded_quarter_turn() {
        // Recorded: a +Z axis through zero, start (1,0,0), zero taper, pitch 1
        // and .25 turn gives (0,1,.25).
        let body = TemporaryBRepManager::get()
            .create_helix_wire(
                Point3::ORIGIN,
                Vector3::Z,
                Point3::new(1.0, 0.0, 0.0),
                1.0,
                0.25,
                0.0,
            )
            .expect("the helix builds");
        // One wire, one edge, no faces, loops or lumps.
        assert_eq!(body.edges().len(), 1);
        assert_eq!(body.vertices().len(), 2);
        assert!(body.faces().is_empty());
        assert!(body.loops().is_empty());
        assert!(body.shells().is_empty());
        // The start vertex is the start point exactly.
        let edge = body.edge(body.edges()[0]).expect("the edge resolves");
        let start = body.vertex(edge.start).expect("the start vertex resolves");
        assert!(crate::conventions::points_equal(
            start.point,
            Point3::new(1.0, 0.0, 0.0)
        ));
        // The far end of the edge is the recorded point (0,1,.25).
        use cw_math::eval::CurveEvaluator;
        let range = edge
            .curve
            .as_ref()
            .expect("the edge has a curve")
            .parameter_range();
        let end = edge
            .curve
            .as_ref()
            .expect("the edge has a curve")
            .evaluate(range.end, 0)
            .expect("the curve evaluates at its end")
            .point;
        assert!(crate::conventions::points_equal(
            end,
            Point3::new(0.0, 1.0, 0.25)
        ));
        let end_vertex = body.vertex(edge.end).expect("the end vertex resolves");
        assert!(crate::conventions::points_equal(end_vertex.point, end));
        assert!(body.validate().is_empty());
        // The extent covers the quarter turn: x ∈ [0,1], y ∈ [0,1], z ∈ [0,.25].
        let bb = body.bounding_box();
        assert!(bb.min.x.abs() < 1e-9 && bb.min.y.abs() < 1e-9 && bb.min.z.abs() < 1e-9);
        assert!((bb.max.x - 1.0).abs() < 1e-9);
        assert!((bb.max.y - 1.0).abs() < 1e-9);
        assert!((bb.max.z - 0.25).abs() < 1e-9);
    }

    #[test]
    fn create_helix_wire_recorded_rejections() {
        // Recorded: pitch 0, turns 0 and turns -1 raise 3. They are kernel refusals:
        // code 3 without a parameter name.
        let mgr = TemporaryBRepManager::get();
        let start = Point3::new(1.0, 0.0, 0.0);
        for (pitch, turns) in [(0.0, 0.25), (1.0, 0.0), (1.0, -1.0)] {
            let err = mgr
                .create_helix_wire(Point3::ORIGIN, Vector3::Z, start, pitch, turns, 0.0)
                .expect_err("the recorded case fails");
            assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
            assert!(!err.message().starts_with("a validation failure"));
        }
    }

    #[test]
    fn plane_intersection_sections_a_box() {
        // The unit box from zero to (1,1,1) (§16.1a), sectioned at x = 0.5:
        // the four side faces are cut along the plane-plane lines (the two
        // faces parallel to the section plane give none), each face's two
        // edge crossings pair into one segment — four free edges, no faces.
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.5, 0.5, 0.5),
            Vector3::X,
            Vector3::Y,
            1.0,
            1.0,
            1.0,
        )
        .expect("valid oriented box");
        let box_body = TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("the box builds");
        let plane = Plane::create(Point3::new(0.5, 0.0, 0.0), Vector3::X).expect("valid plane");
        let section = TemporaryBRepManager::get()
            .plane_intersection(&box_body, &plane)
            .expect("the section builds");
        assert_eq!(section.edges().len(), 4);
        assert!(section.faces().is_empty());
        assert!(section.loops().is_empty());
        assert!(section.shells().is_empty());
        assert!(section.validate().is_empty());
        // The section lies in the plane x = 0.5 and spans the box in y and z.
        let bb = section.bounding_box();
        assert!((bb.min.x - 0.5).abs() < 1e-9 && (bb.max.x - 0.5).abs() < 1e-9);
        assert!(bb.min.y.abs() < 1e-9 && (bb.max.y - 1.0).abs() < 1e-9);
        assert!(bb.min.z.abs() < 1e-9 && (bb.max.z - 1.0).abs() < 1e-9);
    }

    #[test]
    fn plane_intersection_separation_boundary() {
        // §16.1a: for the unit box from zero to (1,1,1), planes x = 0 and
        // x = −9e−11 section successfully; x = −1e−10 and x = −1.1e−10 fail
        // (the boundary is strictly below the point equality tolerance); a
        // separated plane (x = 10) raises code 2.
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.5, 0.5, 0.5),
            Vector3::X,
            Vector3::Y,
            1.0,
            1.0,
            1.0,
        )
        .expect("valid oriented box");
        let box_body = TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("the box builds");
        let mgr = TemporaryBRepManager::get();
        for x in [0.0, -9e-11] {
            let plane = Plane::create(Point3::new(x, 0.0, 0.0), Vector3::X).expect("valid plane");
            mgr.plane_intersection(&box_body, &plane)
                .unwrap_or_else(|e| panic!("x = {x} sections (got {e})"));
        }
        for x in [-1e-10, -1.1e-10, 10.0] {
            let plane = Plane::create(Point3::new(x, 0.0, 0.0), Vector3::X).expect("valid plane");
            let err = mgr
                .plane_intersection(&box_body, &plane)
                .expect_err(&format!("x = {x} is separated"));
            assert_eq!(
                err.code(),
                crate::error::GenericErrorCode::InternalValidationError
            );
        }
    }

    #[test]
    fn plane_intersection_sections_a_sphere() {
        // A non-planar face keeps the geometry library's section curve: the
        // sphere sectioned at z = 0.5 gives one closed circular edge (the
        // extent is exact: the circle of radius √0.75 at z = 0.5).
        let sphere = TemporaryBRepManager::get()
            .create_sphere(Point3::ORIGIN, 1.0)
            .expect("the sphere builds");
        let plane = Plane::create(Point3::new(0.0, 0.0, 0.5), Vector3::Z).expect("valid plane");
        let section = TemporaryBRepManager::get()
            .plane_intersection(&sphere, &plane)
            .expect("the section builds");
        assert_eq!(section.edges().len(), 1);
        assert_eq!(section.vertices().len(), 1);
        let edge = section.edge(section.edges()[0]).expect("the edge resolves");
        assert!(matches!(edge.curve, Some(Curve3D::Circle(_))));
        assert!(edge.is_closed());
        let r = 0.75f64.sqrt();
        let bb = section.bounding_box();
        assert!(bb.min.distance_to(Point3::new(-r, -r, 0.5)) < 1e-9);
        assert!(bb.max.distance_to(Point3::new(r, r, 0.5)) < 1e-9);
    }

    fn circle_wire(radius: f64, center: Point3) -> BRepBody {
        let curve = Curve3D::Circle(
            Circle3D::create_proper(center, Vector3::Z, radius).expect("a valid circle"),
        );
        TemporaryBRepManager::get()
            .create_wire_from_curves(&[curve], false)
            .expect("the circle wire builds")
            .0
    }

    fn loop_radius(body: &BRepBody, loop_id: LoopId) -> f64 {
        let loop_rec = body.topology().loop_(loop_id).expect("the loop resolves");
        let coedge = body
            .topology()
            .coedge(loop_rec.coedges[0])
            .expect("the coedge resolves");
        let edge = body.edge(coedge.edge).expect("the edge resolves");
        match edge.curve.as_ref().expect("the edge has a curve") {
            Curve3D::Circle(c) => c.radius(),
            other => panic!("the loop edge is not a circle: {other:?}"),
        }
    }

    #[test]
    fn create_face_from_planar_wires_concentric_annulus() {
        // Recorded: concentric XY circle wires of radii (1, 2) give one face
        // with two loops, the inner loop first (area 3π; the crate has no
        // area computation, so the loops carry the recorded structure).
        let outer = circle_wire(2.0, Point3::ORIGIN);
        let inner = circle_wire(1.0, Point3::ORIGIN);
        let body = TemporaryBRepManager::get()
            .create_face_from_planar_wires(&[outer, inner])
            .expect("the concentric wires make the sheet");
        assert_eq!(body.faces().len(), 1);
        let face = body.face(body.faces()[0]).expect("the face resolves");
        assert_eq!(face.loops.len(), 2);
        assert_eq!(loop_radius(&body, face.loops[0]), 1.0);
        assert_eq!(loop_radius(&body, face.loops[1]), 2.0);
        // The sheet: transient and temporary, one open shell, not a solid.
        assert!(body.is_transient() && body.is_temporary());
        assert_eq!(body.shells().len(), 1);
        let shell = body.shell(body.shells()[0]).expect("the shell resolves");
        assert!(!shell.closed);
        // A loop's role comes from its winding, not its place in the list:
        // the inner-first annulus is valid.
        let problems = body.validate();
        assert!(problems.is_empty(), "{problems:?}");
    }

    #[test]
    fn create_face_from_planar_wires_islands_first() {
        // Recorded: for concentric wires of radii (1, 2, 3), the orders
        // (3, 2, 1) and (3, 1, 2) both produce the radius-one disk first,
        // then the annulus of area 5π with inner radius 2 before outer
        // radius 3.
        for order in [[3.0, 2.0, 1.0], [3.0, 1.0, 2.0]] {
            let bodies: Vec<BRepBody> = order
                .iter()
                .map(|&r| circle_wire(r, Point3::ORIGIN))
                .collect();
            let body = TemporaryBRepManager::get()
                .create_face_from_planar_wires(&bodies)
                .expect("the concentric triple makes the sheet");
            assert_eq!(body.faces().len(), 2);
            // The radius-one disk first: one loop, radius 1.
            let disk = body.face(body.faces()[0]).expect("the face resolves");
            assert_eq!(disk.loops.len(), 1);
            assert_eq!(loop_radius(&body, disk.loops[0]), 1.0);
            // Then the annulus: inner radius 2 before outer radius 3.
            let annulus = body.face(body.faces()[1]).expect("the face resolves");
            assert_eq!(annulus.loops.len(), 2);
            assert_eq!(loop_radius(&body, annulus.loops[0]), 2.0);
            assert_eq!(loop_radius(&body, annulus.loops[1]), 3.0);
        }
        // One body holding all three wires is refused: each body must hold
        // exactly one closed wire (the kernel's code-3 failure).
        let curves: Vec<Curve3D> = [3.0, 2.0, 1.0]
            .iter()
            .map(|&r| {
                Curve3D::Circle(
                    Circle3D::create_proper(Point3::ORIGIN, Vector3::Z, r).expect("a valid circle"),
                )
            })
            .collect();
        let body = TemporaryBRepManager::get()
            .create_wire_from_curves(&curves, false)
            .expect("the circle wires build")
            .0;
        let err = TemporaryBRepManager::get()
            .create_face_from_planar_wires(&[body])
            .expect_err("a body with three wires is refused");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
    }

    #[test]
    fn create_face_from_planar_wires_overlapping_raises() {
        // Recorded: with center separation 1 or 2 the call raises 3 — the
        // kernel's refusal of touching or crossing wires, naming no parameter.
        let mgr = TemporaryBRepManager::get();
        for sep in [1.0, 2.0] {
            let a = circle_wire(2.0, Point3::ORIGIN);
            let b = circle_wire(1.0, Point3::new(sep, 0.0, 0.0));
            let err = mgr
                .create_face_from_planar_wires(&[a, b])
                .expect_err("the touching/overlapping wires raise 3");
            assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
            assert!(!err.message().starts_with("a validation failure"));
        }
    }

    /// The §8 entry conditions of `booleanOperation`: a null or non-temporary
    /// target, a null tool and an unknown boolean type each raise the code-3
    /// validation failure for the matching parameter.
    #[test]
    fn boolean_operation_entry_conditions() {
        let mgr = TemporaryBRepManager::get();
        let box_body = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::ORIGIN,
                    Vector3::X,
                    Vector3::Y,
                    2.0,
                    4.0,
                    6.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");

        // A null target and a non-temporary target share the one message.
        let err = mgr
            .boolean_operation(None, Some(&box_body), 0)
            .expect_err("a null target raises 3");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `targetBody`");
        let mut persisted = box_body.clone();
        persisted.set_is_temporary(false);
        let err = mgr
            .boolean_operation(Some(&mut persisted), Some(&box_body), 0)
            .expect_err("a non-temporary target raises 3");
        assert_eq!(err.message(), "a validation failure for `targetBody`");

        // A null tool raises for `toolBody`.
        let mut target = box_body.clone();
        let err = mgr
            .boolean_operation(Some(&mut target), None, 0)
            .expect_err("a null tool raises 3");
        assert_eq!(err.message(), "a validation failure for `toolBody`");

        // An unknown boolean type raises for `booleanType`.
        let err = mgr
            .boolean_operation(Some(&mut target), Some(&box_body), 3)
            .expect_err("raw 3 is unknown");
        assert_eq!(err.message(), "a validation failure for `booleanType`");
    }

    /// Overlapping boxes through the manager: Difference modifies the target
    /// in place (the box with its corner notched away: nine faces once the
    /// split pieces merge) and leaves the tool
    /// unchanged; the call returns true.
    #[test]
    fn boolean_operation_subtract_modifies_target_in_place() {
        let mgr = TemporaryBRepManager::get();
        let mut target = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::ORIGIN,
                    Vector3::X,
                    Vector3::Y,
                    2.0,
                    4.0,
                    6.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");
        let tool = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::new(1.0, 1.0, 1.0),
                    Vector3::X,
                    Vector3::Y,
                    2.0,
                    4.0,
                    6.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");
        let tool_faces_before = tool.faces().len();

        let ok = mgr
            .boolean_operation(Some(&mut target), Some(&tool), 0)
            .expect("the operands are valid");
        assert!(ok);
        assert_eq!(target.faces().len(), 9);
        assert!(target.validate().is_empty());
        // The tool is not changed.
        assert_eq!(tool.faces().len(), tool_faces_before);
        assert_eq!(tool_faces_before, 6);
    }

    /// The recorded §16.1a probe through the manager: intersecting with an
    /// identical box far away returns true and leaves zero faces.
    #[test]
    fn boolean_operation_disjoint_intersect_is_empty() {
        let mgr = TemporaryBRepManager::get();
        let mut target = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::ORIGIN,
                    Vector3::X,
                    Vector3::Y,
                    2.0,
                    4.0,
                    6.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");
        let tool = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::new(10.0, 0.0, 0.0),
                    Vector3::X,
                    Vector3::Y,
                    2.0,
                    4.0,
                    6.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");

        let ok = mgr
            .boolean_operation(Some(&mut target), Some(&tool), 1)
            .expect("the recorded probe");
        assert!(ok);
        assert_eq!(target.faces().len(), 0);
        // the empty lump is the checker's one finding
        assert_eq!(
            target.validate(),
            vec![cw_topology::TopologyError::LumpWithoutShells { index: 0 }]
        );
    }

    /// A sheet face with a hole is a valid operand: a box that meets the
    /// sheet's plane only inside the hole removes nothing, so Difference
    /// returns true and leaves the target as it was — one face with two
    /// loops, eight edges, area 12. The tool's planes cut the sheet while
    /// the engine works; those pieces merge back into one face and the split
    /// edges merge back into one edge each.
    #[test]
    fn boolean_difference_keeps_a_sheet_with_a_hole() {
        // One planar sheet face: an outer ±2 square with an inner ±1 hole.
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).expect("the body was just added");
        let shell = topo
            .add_shell(lump, false)
            .expect("the lump was just added");
        let surface = Surface::Plane(
            Plane::create(Point3::ORIGIN, Vector3::Z).expect("the z = 0 plane is valid"),
        );
        let face = topo
            .add_face(surface, shell)
            .expect("the shell was just added");
        let outer_loop = topo.add_loop(face).expect("the face was just added");
        let inner_loop = topo.add_loop(face).expect("the face was just added");
        let rings = [[-2.0, -2.0], [2.0, -2.0], [2.0, 2.0], [-2.0, 2.0]];
        let hole = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let mut points = Vec::new();
        for (loop_id, ring) in [(outer_loop, rings), (inner_loop, hole)] {
            let base = topo.parts().vertices.len();
            for &[x, y] in &ring {
                let p = Point3::new(x, y, 0.0);
                points.push(p);
                topo.add_vertex(p);
            }
            for i in 0..4 {
                let a = VertexId::new((base + i) as u32);
                let b = VertexId::new((base + (i + 1) % 4) as u32);
                let curve = Curve3D::Line(
                    Line3D::create_proper(points[a.index() as usize], points[b.index() as usize])
                        .expect("a valid segment"),
                );
                let edge = topo.add_edge(curve, a, b).expect("the vertices exist");
                topo.add_coedge(edge, loop_id, true)
                    .expect("the loop was just added");
            }
        }
        let extent = BoundingBox3::from_points(&points).expect("finite");
        let sheet = BRepBody::from_topology(topo, extent);

        let mgr = TemporaryBRepManager::get();
        let mut target = sheet;
        let tool = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::ORIGIN,
                    Vector3::X,
                    Vector3::Y,
                    1.0,
                    1.0,
                    1.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");
        let ok = mgr
            .boolean_operation(Some(&mut target), Some(&tool), 0)
            .expect("a multi-loop sheet is a valid operand");
        assert!(ok);
        assert!(target.validate().is_empty());
        assert_eq!(target.faces().len(), 1);
        assert_eq!(target.loops().len(), 2);
        assert_eq!(target.edges().len(), 8);
        assert_eq!(target.vertices().len(), 8);
        let face = target.faces()[0];
        let topo = target.topology();
        let mut area = 0.0;
        for &loop_id in topo.face_loops(face) {
            let ring: Vec<(f64, f64)> = topo
                .loop_coedges(loop_id)
                .iter()
                .map(|&c| {
                    let coedge = topo.coedge(c).expect("the co-edge exists");
                    let edge = topo.edge(coedge.edge).expect("the edge exists");
                    let v = if coedge.forward { edge.start } else { edge.end };
                    let p = topo.vertex(v).expect("the vertex exists").point;
                    (p.x, p.y)
                })
                .collect();
            area += cw_topology::planar::signed_area(&ring);
        }
        assert!((area.abs() - 12.0).abs() <= 1e-9, "area {area}");
    }

    /// The volume of a solid whose faces are all caps at right angles to Z or sides along
    /// Z: the flux of `z·ẑ` through its caps, each cap's loops sampled densely along
    /// their edges (the signed XY area of a loop is the cap's area times its normal's Z
    /// sign, as the loops run counter-clockwise about the outward normal).
    fn z_prism_volume(body: &BRepBody) -> f64 {
        use cw_math::eval::CurveEvaluator;
        let topo = body.topology();
        let mut volume = 0.0;
        for face in body.faces() {
            let Surface::Plane(plane) = &body.face(face).expect("the face resolves").surface else {
                continue;
            };
            if plane.unit_normal().z.abs() < 0.5 {
                continue;
            }
            let z = plane.origin().z;
            for &l in topo.face_loops(face) {
                let mut pts: Vec<Point3> = Vec::new();
                for &c in topo.loop_coedges(l) {
                    let coedge = topo.coedge(c).expect("the co-edge exists");
                    let curve = topo
                        .edge(coedge.edge)
                        .expect("the edge exists")
                        .curve
                        .as_ref()
                        .expect("the edge has a curve");
                    let r = curve.parameter_range();
                    let n = 4000;
                    for k in 0..n {
                        let f = k as f64 / n as f64;
                        let t = if coedge.forward {
                            r.start + f * (r.end - r.start)
                        } else {
                            r.end - f * (r.end - r.start)
                        };
                        pts.push(curve.point_at(t).expect("evaluates"));
                    }
                }
                let ring: Vec<(f64, f64)> = pts.iter().map(|p| (p.x, p.y)).collect();
                volume += z * cw_topology::planar::signed_area(&ring);
            }
        }
        volume
    }

    fn z_cylinder(center: Point3, radius: f64, height: f64) -> BRepBody {
        TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                center,
                radius,
                center + Vector3::new(0.0, 0.0, height),
                radius,
            )
            .expect("the cylinder builds")
    }

    /// Two cylinders of radius 1 and height 2 along Z with axes 1 apart unite into one
    /// solid of 4 faces (the two remaining side strips and the two caps), volume
    /// 2·(2π − (2π/3 − √3/2)) ≈ 10.1096.
    #[test]
    fn boolean_union_of_overlapping_cylinders() {
        let mgr = TemporaryBRepManager::get();
        let mut target = z_cylinder(Point3::ORIGIN, 1.0, 2.0);
        let tool = z_cylinder(Point3::new(1.0, 0.0, 0.0), 1.0, 2.0);
        assert!(
            mgr.boolean_operation(Some(&mut target), Some(&tool), 2)
                .expect("the cylinders unite")
        );
        assert!(target.validate().is_empty(), "{:?}", target.validate());
        assert_eq!(target.faces().len(), 4);
        assert_eq!(target.edges().len(), 6);
        assert_eq!(target.vertices().len(), 4);
        let lens = 2.0 * std::f64::consts::FRAC_PI_3 - 3f64.sqrt() / 2.0;
        let expected = 2.0 * (std::f64::consts::TAU - lens);
        let volume = z_prism_volume(&target);
        assert!((volume - expected).abs() <= 1e-4, "volume {volume}");
        assert!((expected - 10.1096).abs() <= 1e-4);
        // The extent is exact: x ∈ [−1, 2], y ∈ [−1, 1], z ∈ [0, 2].
        let bbox = target.bounding_box();
        assert!(bbox.min.distance_to(Point3::new(-1.0, -1.0, 0.0)) <= 1e-9);
        assert!(bbox.max.distance_to(Point3::new(2.0, 1.0, 2.0)) <= 1e-9);
    }

    /// A box with a cylinder through it: Difference leaves the box with a round hole —
    /// the top and bottom faces each with a circular hole loop, the four sides, and the
    /// hole's wall as one reversed cylindrical face; volume 4·4·2 − 2π.
    #[test]
    fn boolean_difference_drills_a_hole_through_a_box() {
        let mgr = TemporaryBRepManager::get();
        let mut target = mgr
            .create_box(&obb_box(4.0, 4.0, 2.0))
            .expect("the box builds");
        let tool = z_cylinder(Point3::new(0.0, 0.0, -2.0), 1.0, 4.0);
        assert!(
            mgr.boolean_operation(Some(&mut target), Some(&tool), 0)
                .expect("the hole is drilled")
        );
        assert!(target.validate().is_empty(), "{:?}", target.validate());
        assert_eq!(target.faces().len(), 7);
        assert_eq!(target.shells().len(), 1);
        let wall: Vec<FaceId> = target
            .faces()
            .into_iter()
            .filter(|&f| {
                matches!(
                    target.face(f).expect("resolves").surface,
                    Surface::Cylinder(_)
                )
            })
            .collect();
        assert_eq!(wall.len(), 1);
        assert!(target.is_param_reversed(wall[0]));
        let volume = z_prism_volume(&target);
        assert!(
            (volume - (32.0 - std::f64::consts::TAU)).abs() <= 1e-4,
            "volume {volume}"
        );
    }

    /// A cylinder wholly inside a box: Difference leaves a closed cavity — the box's
    /// six faces in the outer shell, the cavity's three faces in a void shell of the
    /// same lump; volume 64 − 2π.
    #[test]
    fn boolean_difference_leaves_a_cylindrical_cavity() {
        let mgr = TemporaryBRepManager::get();
        let mut target = mgr
            .create_box(&obb_box(4.0, 4.0, 4.0))
            .expect("the box builds");
        let tool = z_cylinder(Point3::new(0.0, 0.0, -1.0), 1.0, 2.0);
        assert!(
            mgr.boolean_operation(Some(&mut target), Some(&tool), 0)
                .expect("the cavity is cut")
        );
        assert!(target.validate().is_empty(), "{:?}", target.validate());
        assert_eq!(target.faces().len(), 9);
        let topo = target.topology();
        assert_eq!(topo.parts().lumps.len(), 1);
        assert_eq!(topo.parts().shells.len(), 2);
        assert_eq!(topo.parts().shells.iter().filter(|s| s.void).count(), 1);
        let volume = z_prism_volume(&target);
        assert!(
            (volume - (64.0 - std::f64::consts::TAU)).abs() <= 1e-4,
            "volume {volume}"
        );
    }

    /// Intersection keeps what both hold: a unit cylinder cut by the box x ∈ [0, 2] is
    /// the half cylinder — the half strip, the cutting plane x = 0 and two half disks;
    /// volume π for height 2.
    #[test]
    fn boolean_intersection_halves_a_cylinder() {
        let mgr = TemporaryBRepManager::get();
        let mut target = z_cylinder(Point3::ORIGIN, 1.0, 2.0);
        let tool = mgr
            .create_box(&obb_box_at(Point3::new(1.0, 0.0, 1.0), 2.0, 4.0, 4.0))
            .expect("the box builds");
        assert!(
            mgr.boolean_operation(Some(&mut target), Some(&tool), 1)
                .expect("the half cylinder builds")
        );
        assert!(target.validate().is_empty(), "{:?}", target.validate());
        assert_eq!(target.faces().len(), 4);
        let volume = z_prism_volume(&target);
        assert!(
            (volume - std::f64::consts::PI).abs() <= 1e-4,
            "volume {volume}"
        );
    }

    /// Two boxes touching face to face unite into one block: the two
    /// coincident x = 1 faces face opposite ways and both go, and the
    /// coplanar side faces of the two boxes merge across the new edge, so
    /// the result spans x ∈ [−1, 3], y ∈ [−2, 2], z ∈ [−3, 3] with 6 faces,
    /// 12 edges and 8 vertices.
    #[test]
    fn boolean_union_of_touching_boxes_is_one_block() {
        let mgr = TemporaryBRepManager::get();
        let mut target = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::ORIGIN,
                    Vector3::X,
                    Vector3::Y,
                    2.0,
                    4.0,
                    6.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");
        // The tool touches the target's +x face: the two faces share the x = 1
        // plane and their polygons coincide exactly.
        let tool = mgr
            .create_box(
                &OrientedBoundingBox3D::create(
                    Point3::new(2.0, 0.0, 0.0),
                    Vector3::X,
                    Vector3::Y,
                    2.0,
                    4.0,
                    6.0,
                )
                .expect("a valid box"),
            )
            .expect("the box builds");
        let ok = mgr
            .boolean_operation(Some(&mut target), Some(&tool), 2)
            .expect("touching boxes unite");
        assert!(ok);
        assert!(target.validate().is_empty());
        assert_eq!(target.faces().len(), 6);
        assert_eq!(target.edges().len(), 12);
        assert_eq!(target.vertices().len(), 8);
        assert_eq!(target.shells().len(), 1);
        let bbox = target.bounding_box();
        assert!(bbox.min.distance_to(Point3::new(-1.0, -2.0, -3.0)) <= 1e-12);
        assert!(bbox.max.distance_to(Point3::new(3.0, 2.0, 3.0)) <= 1e-12);
        // Volume 96 and area 128, from the faces' rectangles.
        let mut area = 0.0;
        for face in target.faces() {
            let topo = target.topology();
            let pts: Vec<Point3> = topo.face_loops(face)[..1]
                .iter()
                .flat_map(|&l| topo.loop_coedges(l).iter())
                .map(|&c| {
                    let coedge = topo.coedge(c).expect("the co-edge exists");
                    let edge = topo.edge(coedge.edge).expect("the edge exists");
                    let v = if coedge.forward { edge.start } else { edge.end };
                    topo.vertex(v).expect("the vertex exists").point
                })
                .collect();
            assert_eq!(pts.len(), 4);
            area += (pts[1] - pts[0]).cross(pts[2] - pts[1]).length();
        }
        assert!((area - 128.0).abs() <= 1e-9, "area {area}");
        let size = bbox.max - bbox.min;
        assert!((size.x * size.y * size.z - 96.0).abs() <= 1e-9);
    }

    /// The endpoints of every edge of a body, as unordered pairs.
    fn edge_endpoint_pairs(body: &BRepBody) -> Vec<(Point3, Point3)> {
        use cw_math::eval::CurveEvaluator;
        let mut pairs = Vec::new();
        for id in body.edges() {
            let edge = body.edge(id).expect("the edge resolves");
            let range = edge
                .curve
                .as_ref()
                .expect("the edge has a curve")
                .parameter_range();
            let start = edge
                .curve
                .as_ref()
                .expect("the edge has a curve")
                .evaluate(range.start, 0)
                .expect("evaluates")
                .point;
            let end = edge
                .curve
                .as_ref()
                .expect("the edge has a curve")
                .evaluate(range.end, 0)
                .expect("evaluates")
                .point;
            pairs.push((start, end));
        }
        pairs
    }

    fn same_endpoints(a: (Point3, Point3), b: (Point3, Point3)) -> bool {
        let near = |p: Point3, q: Point3| (p - q).length_squared() <= 1e-20;
        (near(a.0, b.0) && near(a.1, b.1)) || (near(a.0, b.1) && near(a.1, b.0))
    }

    #[test]
    fn silhouette_cylinder_viewed_across_the_axis() {
        // The cylinder viewed across its axis: the two silhouette lines sit at
        // ±Y (the radial directions at right angles to the view), run along the
        // axis and are trimmed to the face's axial range — the two rim circles.
        let mgr = TemporaryBRepManager::get();
        let cyl = mgr
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                1.0,
            )
            .expect("the cylinder builds");
        let side = cyl.faces()[0]; // the recorded face order: side, bottom, top
        let out = mgr
            .create_silhouette_curves(&cyl, side, Vector3::X, true)
            .expect("the silhouette builds");
        assert_eq!(out.edges().len(), 2);
        let pairs = edge_endpoint_pairs(&out);
        // One segment per sign of Y, running from z = 0 to z = 2 at y = ±1.
        for sign in [1.0, -1.0] {
            let y = sign * 1.0;
            let found = pairs.iter().any(|(s, e)| {
                (s.y - y).abs() < 1e-12
                    && (e.y - y).abs() < 1e-12
                    && ((s.z - 0.0).abs() < 1e-12 && (e.z - 2.0).abs() < 1e-12
                        || (s.z - 2.0).abs() < 1e-12 && (e.z - 0.0).abs() < 1e-12)
            });
            assert!(found, "the y = {y} silhouette line is missing");
        }
    }

    #[test]
    fn silhouette_view_sign_does_not_matter() {
        // The kernel always asks for the parallel view: the sign of the
        // direction is irrelevant (§8, round 4).
        let mgr = TemporaryBRepManager::get();
        let cyl = mgr
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                1.0,
            )
            .expect("the cylinder builds");
        let side = cyl.faces()[0];
        let pos = mgr
            .create_silhouette_curves(&cyl, side, Vector3::X, true)
            .expect("the +X view builds");
        let neg = mgr
            .create_silhouette_curves(&cyl, side, Vector3::new(-1.0, 0.0, 0.0), true)
            .expect("the −X view builds");
        let pos_pairs = edge_endpoint_pairs(&pos);
        let neg_pairs = edge_endpoint_pairs(&neg);
        assert_eq!(pos_pairs.len(), neg_pairs.len());
        for p in &pos_pairs {
            assert!(
                neg_pairs.iter().any(|n| same_endpoints(*p, *n)),
                "the −X view misses a +X silhouette"
            );
        }
    }

    #[test]
    fn silhouette_sphere_is_the_great_circle() {
        let mgr = TemporaryBRepManager::get();
        let sphere = mgr
            .create_sphere(Point3::new(0.5, 0.0, 0.0), 2.0)
            .expect("the sphere builds");
        let face = sphere.faces()[0];
        let out = mgr
            .create_silhouette_curves(&sphere, face, Vector3::Z, true)
            .expect("the silhouette builds");
        assert_eq!(out.edges().len(), 1);
        let edge = out.edge(out.edges()[0]).expect("the edge resolves");
        let Some(Curve3D::Circle(circle)) = edge.curve else {
            panic!("the sphere silhouette is a circle");
        };
        assert!((circle.radius() - 2.0).abs() < 1e-12);
        assert!(circle.center().is_equal_to(Point3::new(0.5, 0.0, 0.0)));
        assert!(circle.normal().is_equal_to(Vector3::Z));
    }

    #[test]
    fn silhouette_plane_edge_on_and_face_on() {
        // A plane has no silhouette whatever the view: edge-on or face-on, with
        // or without the coincident curves, the result is an empty body.
        let mgr = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.5, 0.5, 0.5),
            Vector3::X,
            Vector3::Y,
            1.0,
            1.0,
            1.0,
        )
        .expect("valid oriented box");
        let box_body = mgr.create_box(&obb).expect("the box builds");
        let x_face = box_body.faces()[5]; // the recorded order ends with +length
        for (view, coincident) in [(Vector3::Y, true), (Vector3::Y, false), (Vector3::X, true)] {
            let out = mgr
                .create_silhouette_curves(&box_body, x_face, view, coincident)
                .expect("the plane silhouette builds");
            assert_eq!(out.edges().len(), 0);
            assert!(out.faces().is_empty());
        }
    }

    #[test]
    fn silhouette_two_stage_view_direction() {
        let mgr = TemporaryBRepManager::get();
        let sphere = mgr
            .create_sphere(Point3::ORIGIN, 1.0)
            .expect("the sphere builds");
        let face = sphere.faces()[0];
        // L ≤ 1e-12 (the gTol stage, inclusive) fails at the API, naming the
        // parameter.
        for l in [0.0, 1e-13, 1e-12] {
            let err = mgr
                .create_silhouette_curves(&sphere, face, Vector3::new(l, 0.0, 0.0), true)
                .expect_err("the sub-gTol direction fails");
            assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
            assert_eq!(err.message(), "a validation failure for `viewDirection`");
        }
        // 1e-12 < L ≤ 1e-6 passes the API and fails in the kernel: code 3 with
        // the mapped kernel message (not a validation-parameter message).
        for l in [1e-9, 1e-6] {
            let err = mgr
                .create_silhouette_curves(&sphere, face, Vector3::new(l, 0.0, 0.0), true)
                .expect_err("the kernel-stage direction fails");
            assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
            assert_ne!(err.message(), "a validation failure for `viewDirection`");
        }
        // L > 1e-6 proceeds.
        let out = mgr
            .create_silhouette_curves(&sphere, face, Vector3::new(1e-3, 0.0, 0.0), true)
            .expect("the above-threshold direction builds");
        assert_eq!(out.edges().len(), 1);
        // An unresolvable face gives the `face` validation failure first.
        let err = mgr
            .create_silhouette_curves(&sphere, FaceId::new(99), Vector3::X, true)
            .expect_err("the dangling face fails");
        assert_eq!(err.message(), "a validation failure for `face`");
    }

    #[test]
    fn silhouette_cone_and_torus_give_curves() {
        let mgr = TemporaryBRepManager::get();
        // The cone (radius 1 at z=0, 0.5 at z=2) viewed along +X: two generator
        // lines, the +Y one first, running from the base towards the top.
        let cone = mgr
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 0.5)
            .expect("the cone builds");
        let out = mgr
            .create_silhouette_curves(&cone, cone.faces()[0], Vector3::X, true)
            .expect("the cone call builds");
        let lines: Vec<(Point3, Point3)> = out
            .edges()
            .iter()
            .map(|&e| {
                let Some(Curve3D::Line(l)) = out.edge(e).expect("edge").curve.clone() else {
                    panic!("the cone silhouette is straight");
                };
                (l.start_point(), l.end_point())
            })
            .collect();
        assert_eq!(lines.len(), 2);
        assert!(lines[0].0.distance_to(Point3::new(0.0, 1.0, 0.0)) < 1e-9);
        assert!(lines[0].1.distance_to(Point3::new(0.0, 0.5, 2.0)) < 1e-9);
        assert!(lines[1].0.distance_to(Point3::new(0.0, -1.0, 0.0)) < 1e-9);
        assert!(lines[1].1.distance_to(Point3::new(0.0, -0.5, 2.0)) < 1e-9);
        // The torus (major 2, minor 0.5) viewed along its axis: the circles of
        // radius 2.5 and 1.5.
        let torus = mgr
            .create_torus(Point3::ORIGIN, Vector3::Z, 2.0, 0.5)
            .expect("the torus builds");
        let out = mgr
            .create_silhouette_curves(&torus, torus.faces()[0], Vector3::Z, true)
            .expect("the torus call builds");
        let mut radii: Vec<f64> = out
            .edges()
            .iter()
            .map(|&e| {
                let Some(Curve3D::Circle(c)) = out.edge(e).expect("edge").curve.clone() else {
                    panic!("the axial torus silhouette is circular");
                };
                c.radius()
            })
            .collect();
        radii.sort_by(f64::total_cmp);
        assert_eq!(radii.len(), 2);
        assert!((radii[0] - 1.5).abs() < 1e-12 && (radii[1] - 2.5).abs() < 1e-12);
        // A general view gives two closed loops.
        let out = mgr
            .create_silhouette_curves(&torus, torus.faces()[0], Vector3::new(1.0, 0.0, 1.0), true)
            .expect("the oblique torus call builds");
        assert_eq!(out.edges().len(), 2);
    }

    #[test]
    fn outline_box_projected_onto_xy() {
        // The recorded case (§16.1a scratch run): the 2×4×6 box projected onto
        // XY gives one face at every tolerance probed: each is below the floor
        // (7.48e-5 for this box) or not positive, so each selects the default, and a
        // straight outline needs no approximation anyway.
        let mgr = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::X,
            Vector3::Y,
            2.0,
            4.0,
            6.0,
        )
        .expect("valid oriented box");
        let box_body = mgr.create_box(&obb).expect("the box builds");
        let plane = Plane::create(Point3::ORIGIN, Vector3::Z).expect("valid plane");
        for tol in [-1.0, 0.0, 1e-9, 1e-6, 2e-6] {
            let (outline, approximation) = mgr
                .create_projected_body_outline(&box_body, &plane, tol)
                .expect("the outline builds");
            assert!(
                !approximation,
                "a straight outline carries no approximation"
            );
            assert_eq!(outline.faces().len(), 1);
            let face = outline.face(outline.faces()[0]).expect("the face resolves");
            assert_eq!(face.loops.len(), 1);
            // One rectangular loop: the four sides of the box footprint. The
            // side faces' vertical edges project to points and drop; the two
            // rims of each side face project onto the same segment.
            let pairs = edge_endpoint_pairs(&outline);
            assert_eq!(pairs.len(), 4);
            for corner in [
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(2.0, 0.0, 0.0),
                Point3::new(2.0, 4.0, 0.0),
                Point3::new(0.0, 4.0, 0.0),
            ] {
                let touches = pairs
                    .iter()
                    .any(|(s, e)| s.is_equal_to(corner) || e.is_equal_to(corner));
                assert!(touches, "the outline misses the corner {corner:?}");
            }
        }
    }

    #[test]
    fn outline_generic_view_of_a_box_is_the_hexagonal_projection() {
        // A view along the cube diagonal turns three faces toward the view and
        // three away: the six edges between them are the outline, a hexagon.
        let mgr = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.5, 0.5, 0.5),
            Vector3::X,
            Vector3::Y,
            1.0,
            1.0,
            1.0,
        )
        .expect("valid oriented box");
        let box_body = mgr.create_box(&obb).expect("the box builds");
        let plane =
            Plane::create(Point3::ORIGIN, Vector3::new(1.0, 1.0, 1.0)).expect("valid plane");
        let (outline, approximation) = mgr
            .create_projected_body_outline(&box_body, &plane, 0.0)
            .expect("the outline builds");
        assert!(!approximation);
        assert_eq!(outline.faces().len(), 1);
        assert_eq!(outline.edges().len(), 6);
        assert_eq!(outline.vertices().len(), 6);
        // The two corners on the diagonal project to the centre; the other six
        // project to the hexagon's corners, each √(2/3) from it.
        let centre = Point3::new(0.0, 0.0, 0.0);
        for vertex in outline.vertices() {
            let p = outline.vertex(vertex).expect("the vertex resolves").point;
            assert!((p.distance_to(centre) - (2.0f64 / 3.0).sqrt()).abs() < 1e-9);
        }
    }

    /// The §8 entry conditions of `createRuledSurface`: a section without
    /// edges raises the code-3 validation failure for the matching parameter
    /// (the crate's mapping of Fusion's null-wire check).
    #[test]
    fn create_ruled_surface_entry_conditions() {
        let mgr = TemporaryBRepManager::get();
        let seg = |a: Point3, b: Point3| {
            Curve3D::Line(Line3D::create_proper(a, b).expect("a valid segment"))
        };
        let one = mgr
            .create_wire_from_curves(&[seg(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))], false)
            .expect("the wire builds")
            .0;
        let err = mgr
            .create_ruled_surface(&BRepBody::new_empty(), &one)
            .expect_err("an empty section raises 3");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `sectionOne`");
        let err = mgr
            .create_ruled_surface(&one, &BRepBody::new_empty())
            .expect_err("an empty section raises 3");
        assert_eq!(err.message(), "a validation failure for `sectionTwo`");
    }

    /// Two parallel segments give one bilinear face bounded by the two
    /// sections and the two rulings: 1 face, 4 edges, 4 vertices.
    #[test]
    fn create_ruled_surface_parallel_segments() {
        let mgr = TemporaryBRepManager::get();
        let seg = |a: Point3, b: Point3| {
            Curve3D::Line(Line3D::create_proper(a, b).expect("a valid segment"))
        };
        let one = mgr
            .create_wire_from_curves(
                &[seg(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        let two = mgr
            .create_wire_from_curves(
                &[seg(Point3::new(0.0, 1.0, 0.0), Point3::new(1.0, 1.0, 0.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        let sheet = mgr
            .create_ruled_surface(&one, &two)
            .expect("the sheet builds");
        assert_eq!(sheet.faces().len(), 1);
        assert_eq!(sheet.edges().len(), 4);
        assert_eq!(sheet.vertices().len(), 4);
        let face = sheet.face(sheet.faces()[0]).expect("the face resolves");
        assert!(matches!(face.surface, Surface::Nurbs(_)));
        assert!(sheet.validate().is_empty());
    }

    /// A twisted pair (the second section raised in Z) keeps the same
    /// topology: the bilinear patch is a hyperbolic paraboloid, still one
    /// face.
    #[test]
    fn create_ruled_surface_twisted_segments() {
        let mgr = TemporaryBRepManager::get();
        let seg = |a: Point3, b: Point3| {
            Curve3D::Line(Line3D::create_proper(a, b).expect("a valid segment"))
        };
        let one = mgr
            .create_wire_from_curves(
                &[seg(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        let two = mgr
            .create_wire_from_curves(
                &[seg(Point3::new(0.0, 1.0, 1.0), Point3::new(1.0, 1.0, 1.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        let sheet = mgr
            .create_ruled_surface(&one, &two)
            .expect("the sheet builds");
        assert_eq!(sheet.faces().len(), 1);
        assert_eq!(sheet.edges().len(), 4);
        assert_eq!(sheet.vertices().len(), 4);
        assert!(sheet.validate().is_empty());
    }

    /// Sections with different edge counts: the segment is split, by
    /// arc-length proportion, at the point matching the L's corner, so no
    /// edge is dropped — 2 faces, 7 edges (two pieces of the segment, the
    /// L's two edges, three rulings), 6 vertices, a valid sheet.
    #[test]
    fn create_ruled_surface_splits_the_shorter_section() {
        let mgr = TemporaryBRepManager::get();
        let seg = |a: Point3, b: Point3| {
            Curve3D::Line(Line3D::create_proper(a, b).expect("a valid segment"))
        };
        let one = mgr
            .create_wire_from_curves(
                &[seg(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        let two = mgr
            .create_wire_from_curves(
                &[
                    seg(Point3::new(0.0, 1.0, 1.0), Point3::new(1.0, 1.0, 1.0)),
                    seg(Point3::new(1.0, 1.0, 1.0), Point3::new(1.0, 2.0, 1.0)),
                ],
                false,
            )
            .expect("the wire builds")
            .0;
        for (first, second) in [(&one, &two), (&two, &one)] {
            let sheet = mgr
                .create_ruled_surface(first, second)
                .expect("the sheet builds");
            assert_eq!(sheet.faces().len(), 2);
            assert_eq!(sheet.edges().len(), 7);
            assert_eq!(sheet.vertices().len(), 6);
            assert!(sheet.validate().is_empty());
            // The split point sits halfway along the segment.
            assert!(sheet.vertices().iter().any(|&v| {
                sheet
                    .vertex(v)
                    .expect("the vertex resolves")
                    .point
                    .distance_to(Point3::new(0.5, 0.0, 0.0))
                    <= 1e-12
            }));
        }
    }

    /// A closed section against an open one is a kernel failure (code 3).
    #[test]
    fn create_ruled_surface_refuses_a_closed_and_an_open_section() {
        let mgr = TemporaryBRepManager::get();
        let seg = |a: Point3, b: Point3| {
            Curve3D::Line(Line3D::create_proper(a, b).expect("a valid segment"))
        };
        let curved = circle_wire(1.0, Point3::ORIGIN);
        let straight = mgr
            .create_wire_from_curves(
                &[seg(Point3::new(0.0, 1.0, 0.0), Point3::new(1.0, 1.0, 0.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        for (first, second) in [(&curved, &straight), (&straight, &curved)] {
            let err = mgr
                .create_ruled_surface(first, second)
                .expect_err("closure must match");
            assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        }
    }

    /// Curved sections are ruled too: two coaxial unit circles one apart give
    /// one face — the band between them, area 2π — bounded by the two circles
    /// and the seam ruling used on both sides.
    #[test]
    fn create_ruled_surface_between_coaxial_circles() {
        use cw_math::eval::SurfaceEvaluator;
        let mgr = TemporaryBRepManager::get();
        let bottom = circle_wire(1.0, Point3::ORIGIN);
        let top = circle_wire(1.0, Point3::new(0.0, 0.0, 1.0));
        let sheet = mgr
            .create_ruled_surface(&bottom, &top)
            .expect("the band builds");
        assert_eq!(sheet.faces().len(), 1);
        assert_eq!(sheet.edges().len(), 3);
        assert!(sheet.validate().is_empty(), "{:?}", sheet.validate());
        let face = sheet.face(sheet.faces()[0]).expect("the face resolves");
        // The area by Gauss–Legendre quadrature over the surface's domain.
        let (nodes, weights) = gauss_legendre_16();
        let (ur, vr) = (face.surface.u_range(), face.surface.v_range());
        let spans = 64;
        let mut area = 0.0;
        for s in 0..spans {
            let (u0, u1) = (
                ur.start + ur.length() * s as f64 / spans as f64,
                ur.start + ur.length() * (s + 1) as f64 / spans as f64,
            );
            for (&xu, &wu) in nodes.iter().zip(&weights) {
                let u = 0.5 * (u0 + u1) + 0.5 * (u1 - u0) * xu;
                for (&xv, &wv) in nodes.iter().zip(&weights) {
                    let v = 0.5 * (vr.start + vr.end) + 0.5 * vr.length() * xv;
                    let d = face
                        .surface
                        .evaluate(cw_math::Point2::new(u, v), 1)
                        .expect("evaluates");
                    area += wu * wv * d.du.cross(d.dv).length() * 0.25 * (u1 - u0) * vr.length();
                }
            }
        }
        assert!((area - std::f64::consts::TAU).abs() <= 1e-9, "area {area}");
    }

    /// The 16-point Gauss–Legendre nodes and weights on [−1, 1].
    fn gauss_legendre_16() -> ([f64; 16], [f64; 16]) {
        let half_nodes = [
            0.095_012_509_837_637_44,
            0.281_603_550_779_258_9,
            0.458_016_777_657_227_4,
            0.617_876_244_402_643_8,
            0.755_404_408_355_003,
            0.865_631_202_387_831_8,
            0.944_575_023_073_232_6,
            0.989_400_934_991_649_9,
        ];
        let half_weights = [
            0.189_450_610_455_068_5,
            0.182_603_415_044_923_6,
            0.169_156_519_395_002_5,
            0.149_595_988_816_576_7,
            0.124_628_971_255_533_9,
            0.095_158_511_682_492_78,
            0.062_253_523_938_647_89,
            0.027_152_459_411_754_1,
        ];
        let mut nodes = [0.0; 16];
        let mut weights = [0.0; 16];
        for i in 0..8 {
            nodes[i] = -half_nodes[i];
            weights[i] = half_weights[i];
            nodes[8 + i] = half_nodes[i];
            weights[8 + i] = half_weights[i];
        }
        (nodes, weights)
    }

    /// A box of the given dimensions centred at `center` (the same convention
    /// as `obb_box`, which is this with the origin as centre).
    fn obb_box_at(center: Point3, length: f64, width: f64, height: f64) -> OrientedBoundingBox3D {
        OrientedBoundingBox3D::create(center, Vector3::X, Vector3::Y, length, width, height)
            .expect("valid oriented box")
    }

    #[test]
    fn imprint_overlap_bodies_rejects_null_bodies() {
        let mgr = TemporaryBRepManager::get();
        let obb = obb_box(2.0, 2.0, 2.0);
        let box_body = mgr.create_box(&obb).expect("the box builds");
        let err = mgr
            .imprint_overlap_bodies(None, Some(&box_body), false, 0.0)
            .expect_err("a null first body fails");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `bodyOne`");
        let err = mgr
            .imprint_overlap_bodies(Some(&box_body), None, false, 0.0)
            .expect_err("a null second body fails");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `bodyTwo`");
    }

    #[test]
    fn imprint_overlap_bodies_splits_overlapping_boxes() {
        let mgr = TemporaryBRepManager::get();
        // Two unit-half boxes with a volume overlap: A spans x ∈ [-1, 1],
        // B spans x ∈ [0, 2] (both 2×2×2, y and z ∈ [-1, 1]).
        let a = mgr
            .create_box(&obb_box_at(Point3::ORIGIN, 2.0, 2.0, 2.0))
            .expect("the first box builds");
        let b = mgr
            .create_box(&obb_box_at(Point3::new(1.0, 0.0, 0.0), 2.0, 2.0, 2.0))
            .expect("the second box builds");

        for flag in [false, true] {
            let out = mgr
                .imprint_overlap_bodies(Some(&a), Some(&b), flag, 0.0)
                .expect("the imprint builds");
            // The ±Y and ±Z faces of the two boxes coincide over x ∈ [0, 1]:
            // four face pairs. A's +X face and B's -X face only pass through
            // the other box, so they do not pair.
            assert_eq!(out.overlapping_faces_one.len(), 4);
            assert_eq!(out.overlapping_faces_two.len(), 4);
            for (&f1, &f2) in out
                .overlapping_faces_one
                .iter()
                .zip(&out.overlapping_faces_two)
            {
                // Each pair is the same 1×2 rectangle on both sides.
                let r1 = face_points(&out.body_one, f1);
                let r2 = face_points(&out.body_two, f2);
                assert_eq!(r1.len(), 4);
                assert_eq!(r2.len(), 4);
                assert!(
                    r1.iter()
                        .all(|p| r2.iter().any(|q| p.distance_to(*q) <= 1e-12))
                );
                assert!(r1.iter().all(|p| (0.0..=1.0).contains(&p.x)));
            }
            // Each coincident face splits in two: 10 faces per body.
            assert_eq!(out.body_one.faces().len(), 10);
            assert_eq!(out.body_two.faces().len(), 10);
            assert!(out.body_one.validate().is_empty());
            assert!(out.body_two.validate().is_empty());
            // The shells carry over: one closed solid shell per body.
            assert_eq!(out.body_one.shells().len(), 1);
            assert!(
                out.body_one
                    .shell(out.body_one.shells()[0])
                    .expect("shell")
                    .closed
            );
            // The coincident edges: the four along x ∈ [0, 1] and the two
            // squares at x = 0 and x = 1.
            assert_eq!(out.overlapping_edges_one.len(), 12);
            assert_eq!(out.overlapping_edges_two.len(), 12);
        }
        // The inputs are never modified.
        assert_eq!(a.faces().len(), 6);
        assert_eq!(b.faces().len(), 6);
    }

    /// The distinct points of a face's loops.
    fn face_points(body: &BRepBody, face: FaceId) -> Vec<Point3> {
        let topo = body.topology();
        let mut out: Vec<Point3> = Vec::new();
        for &l in topo.face_loops(face) {
            for &c in topo.loop_coedges(l) {
                let coedge = topo.coedge(c).expect("the co-edge exists");
                let edge = topo.edge(coedge.edge).expect("the edge exists");
                for v in [edge.start, edge.end] {
                    let p = topo.vertex(v).expect("the vertex exists").point;
                    if !out.iter().any(|q| q.distance_to(p) <= 1e-12) {
                        out.push(p);
                    }
                }
            }
        }
        out
    }

    #[test]
    fn imprint_overlap_bodies_shared_face_coincident_flag() {
        let mgr = TemporaryBRepManager::get();
        // Two boxes sharing one face: A spans x ∈ [-1, 1], B spans x ∈ [1, 3]
        // (both 2×2×2). They touch on the square x = 1 but share no volume.
        let a = mgr
            .create_box(&obb_box_at(Point3::ORIGIN, 2.0, 2.0, 2.0))
            .expect("the first box builds");
        let b = mgr
            .create_box(&obb_box_at(Point3::new(2.0, 0.0, 0.0), 2.0, 2.0, 2.0))
            .expect("the second box builds");

        // The two x = 1 squares are coincident faces (facing opposite ways):
        // one face pair whichever way the flag is set, with the square's four
        // edges as the coincident edge pairs. The side faces only touch along
        // edges, so they do not pair, and nothing splits.
        for flag in [false, true] {
            let out = mgr
                .imprint_overlap_bodies(Some(&a), Some(&b), flag, 0.0)
                .expect("the imprint builds");
            assert_eq!(out.overlapping_faces_one.len(), 1);
            assert_eq!(out.overlapping_faces_two.len(), 1);
            assert_eq!(out.overlapping_edges_one.len(), 4);
            assert_eq!(out.overlapping_edges_two.len(), 4);
            assert_eq!(out.body_one.faces().len(), 6);
            assert_eq!(out.body_two.faces().len(), 6);
        }
    }

    #[test]
    fn imprint_overlap_bodies_accepts_a_positive_tolerance() {
        let mgr = TemporaryBRepManager::get();
        let a = mgr
            .create_box(&obb_box_at(Point3::ORIGIN, 2.0, 2.0, 2.0))
            .expect("the first box builds");
        let b = mgr
            .create_box(&obb_box_at(Point3::new(2.0, 0.0, 0.0), 2.0, 2.0, 2.0))
            .expect("the second box builds");
        // A positive finite tolerance replaces the kernel point tolerance;
        // the shared-face case still reports the four coincident edges.
        let out = mgr
            .imprint_overlap_bodies(Some(&a), Some(&b), true, 1e-6)
            .expect("the imprint builds");
        assert_eq!(out.overlapping_edges_one.len(), 4);
        // The default 0.0 selects the kernel point tolerance (same result).
        let out = mgr
            .imprint_overlap_bodies(Some(&a), Some(&b), true, 0.0)
            .expect("the imprint builds");
        assert_eq!(out.overlapping_edges_one.len(), 4);
    }

    /// The planar engine refuses the operand classes it cannot represent — the
    /// same classes `booleanOperation` refuses, through the shared operand
    /// extraction: a non-planar operand face (here the ruled sheet's bilinear
    /// NURBS face) is a code-2 internal error.
    #[test]
    fn imprint_overlap_bodies_rejects_non_planar_operand() {
        let mgr = TemporaryBRepManager::get();
        let line = |from: Point3, to: Point3| -> Curve3D {
            Curve3D::Line(Line3D::create_proper(from, to).expect("a valid segment"))
        };
        let section_one = mgr
            .create_wire_from_curves(&[line(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0))], false)
            .expect("the first section builds");
        let section_two = mgr
            .create_wire_from_curves(
                &[line(Point3::new(0.0, 0.0, 1.0), Point3::new(1.0, 0.0, 1.0))],
                false,
            )
            .expect("the second section builds");
        let sheet = mgr
            .create_ruled_surface(&section_one.0, &section_two.0)
            .expect("the ruled surface builds");
        let box_body = mgr
            .create_box(&obb_box(2.0, 2.0, 2.0))
            .expect("the box builds");
        let err = mgr
            .imprint_overlap_bodies(Some(&sheet), Some(&box_body), false, 0.0)
            .expect_err("the NURBS face is not planar");
        assert_eq!(
            err.code(),
            crate::error::GenericErrorCode::InternalValidationError
        );
        assert!(
            err.message().contains("not planar"),
            "got: {}",
            err.message()
        );
    }
}
