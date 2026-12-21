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

use crate::body::{BRepBody, BRepEntity};
use crate::error::BRepError;
use crate::kernel;

/// The singleton (§8): `get()` always returns the same object. The manager carries no
/// per-call state — every operation takes its inputs and returns new bodies.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TemporaryBRepManager;

/// The one manager object (§8): the decompiled client stub asks the class factory for
/// the server object of this class type and narrows it, so every `get()` is the same
/// object.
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
    /// The input is never changed (`copyBody` first).
    ///
    /// # Errors
    /// A validation failure for `bRepEntity` when the entity does not resolve (a dangling
    /// face, loop or edge id); a copy failure (`Body copy failed`, code 5 — the recorded
    /// code is open, §17 #1) when the kernel copy fails.
    pub fn copy(&self, entity: BRepEntity<'_>) -> Result<BRepBody, BRepError> {
        match entity {
            BRepEntity::Body(body) => Ok(kernel::copy_body(body)),
            BRepEntity::Face(body, face) => kernel::copy_face(body, face),
            BRepEntity::Loop(body, loop_id) => kernel::copy_loop(body, loop_id),
            BRepEntity::Edge(body, edge) => kernel::copy_edge_entity(body, edge),
        }
    }
}

// The manager methods of §8 are added step by step (transform, deleteFaces,
// booleanOperation, the primitive builders and the file I/O).

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builder::BRepBodyDefinition;
    use cw_geom::{Curve3D, Line3D, Plane, Surface};
    use cw_math::{Point3, Vector3};
    use cw_topology::{EdgeId, FaceId, LoopId};

    fn unit_plane() -> Surface {
        Plane::create(Point3::ORIGIN, Vector3::Z)
            .map(Surface::Plane)
            .expect("valid plane")
    }

    fn line(start: Point3, end: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create(start, end).expect("valid line"))
    }

    /// A square sheet on the XY plane: four vertices, four line edges, one
    /// planar face with one loop of four co-edges.
    fn square_sheet(def: &BRepBodyDefinition) -> BRepBody {
        let v00 = def.create_vertex_definition(Point3::new(0.0, 0.0, 0.0));
        let v10 = def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0));
        let v11 = def.create_vertex_definition(Point3::new(1.0, 1.0, 0.0));
        let v01 = def.create_vertex_definition(Point3::new(0.0, 1.0, 0.0));
        let e00 = def
            .create_edge_definition_by_curve(
                v00.clone(),
                v10.clone(),
                line(v00.position(), v10.position()),
            )
            .expect("valid edge");
        let e10 = def
            .create_edge_definition_by_curve(
                v10.clone(),
                v11.clone(),
                line(v10.position(), v11.position()),
            )
            .expect("valid edge");
        let e11 = def
            .create_edge_definition_by_curve(
                v11.clone(),
                v01.clone(),
                line(v11.position(), v01.position()),
            )
            .expect("valid edge");
        let e01 = def
            .create_edge_definition_by_curve(
                v01.clone(),
                v00.clone(),
                line(v01.position(), v00.position()),
            )
            .expect("valid edge");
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
}
