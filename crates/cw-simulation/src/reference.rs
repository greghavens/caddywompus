//! Entity-tracking references to B-Rep geometry (§24) and the health re-resolution
//! rules of §1.2.
//!
//! The Simulations product is not on the timeline: no setup object creates a timeline
//! feature, and their geometric inputs are entity-tracking references to B-Rep, which is
//! why the simulation modules need entity tracking. When the referenced geometry
//! changes, the references re-resolve against the document's geometry registry; when
//! they cannot, the owning object's health status changes:
//!
//! * all references lost (e.g. after the only body is deleted) → `InvalidHealthStatus`;
//! * some references lost (e.g. a load spanning two bodies of which one is deleted) →
//!   `LostReferenceHealthStatus`;
//! * a suppressed object reports `ExcludedHealthStatus`.
//!
//! The reference type is the port's own entity-tracking reference: the design crate is
//! not part of this workspace, so bodies and their entities are tracked here by
//! `(body, entity)` identity and liveness.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use cw_brep::BRepBody;
use cw_topology::{EdgeId, FaceId, VertexId};

use cw_math::Vector3;

pub(crate) mod naming;

use crate::enums::HealthStatuses;
use crate::materials::Material;
use crate::tetmesh::Surface;

/// The kind of a tracked geometry entity (§7, §8, §9, §11, §12).
///
/// Constraints accept faces, edges and vertices but never whole bodies; point masses
/// accept bodies/components and faces/edges/vertices; contacts and mesh controls use
/// faces and bodies. The kind is kept on the reference so every collection can validate
/// what it accepts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum EntityKind {
    /// A face of a body.
    Face,
    /// An edge of a body.
    Edge,
    /// A vertex of a body.
    Vertex,
    /// A whole body (§11 point masses; constraints never accept it).
    Body,
}

/// An entity-tracking reference to a B-Rep entity (§24).
///
/// Identity is the pair `(body, entity)`: the entity id is unique within its body, and
/// deleting a body deletes all of its entities, which is what makes a load on the
/// deleted body report `InvalidHealthStatus` (§24).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct EntityRef {
    /// The tracked body the entity belongs to (itself for [`EntityKind::Body`]).
    pub body: u32,
    /// The entity id within the body (0 for [`EntityKind::Body`]).
    pub entity: u64,
    /// The entity kind.
    pub kind: EntityKind,
}

impl EntityRef {
    /// A reference to a whole body.
    #[must_use]
    pub const fn body(body: u32) -> Self {
        Self {
            body,
            entity: 0,
            kind: EntityKind::Body,
        }
    }

    /// A reference to an entity of a body.
    #[must_use]
    pub const fn entity(body: u32, entity: u64, kind: EntityKind) -> Self {
        Self { body, entity, kind }
    }
}

/// The surface kind of a face, as the constraint rules of §7.1 classify it
/// (frictionless accepts planar, cylindrical and spherical faces; pin requires
/// cylindrical faces) and as the bolt-head shape rule of §10.1 classifies it
/// (a conical face counts as the non-planar side of the head location).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FaceSurface {
    /// A planar face.
    Planar,
    /// A cylindrical face.
    Cylindrical,
    /// A spherical face.
    Spherical,
    /// A conical face; §10.1 accepts it beside cylindrical ones for the
    /// non-planar side of a bolt head, and §7.1 refuses it for the
    /// surface-restricted constraint kinds.
    Conical,
    /// Any other face; unclassified faces are refused by the surface-restricted
    /// constraint kinds.
    Other,
}

/// The curve kind of an edge, as the load reference rules of §8.3 classify it
/// (forces and moments accept linear edges but not circular ones; angular global
/// loads accept both; a circular edge fails for linear global loads).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum EdgeCurve {
    /// A linear edge.
    Linear,
    /// A circular edge.
    Circular,
    /// A planar edge that is neither linear nor circular.
    Planar,
    /// Any other edge; unclassified edges are refused where the rules accept
    /// only linear or only circular edges.
    Other,
}

/// The closed triangulation of one body: the surface the local mesher fills.
/// Each triangle's tag in [`Surface::face_of`] indexes [`BodyTessellation::faces`],
/// the face entity the triangle belongs to.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BodyTessellation {
    /// The triangulated surface; its face tags index `faces`.
    pub surface: Surface,
    /// The face entity id of each tag.
    pub faces: Vec<u64>,
    /// The polyline of each edge entity (cm), for loads, supports and bolt
    /// locations placed on edges.
    pub edges: BTreeMap<u64, Vec<[f64; 3]>>,
    /// The point of each vertex entity (cm).
    pub vertices: BTreeMap<u64, [f64; 3]>,
}

impl BodyTessellation {
    /// The tag of face entity `entity`, if the tessellation carries it.
    #[must_use]
    pub fn tag_of(&self, entity: u64) -> Option<u32> {
        self.faces
            .iter()
            .position(|&f| f == entity)
            .and_then(|i| u32::try_from(i).ok())
    }
}

/// The CAD geometry of a body: its B-Rep and the topology handle of each tracked
/// face, edge and vertex entity. The local mesher meshes the faces and edges
/// themselves (lengths in cm).
#[derive(Debug, Clone, PartialEq)]
pub struct BodyGeometry {
    /// The B-Rep body.
    pub brep: Arc<BRepBody>,
    /// The face handle of each face entity.
    pub faces: BTreeMap<u64, FaceId>,
    /// The edge handle of each edge entity.
    pub edges: BTreeMap<u64, EdgeId>,
    /// The vertex handle of each vertex entity.
    pub vertices: BTreeMap<u64, VertexId>,
}

impl BodyGeometry {
    /// The face entity of face handle `face`, if one is tracked.
    #[must_use]
    pub fn face_entity(&self, face: FaceId) -> Option<u64> {
        self.faces
            .iter()
            .find(|(_, f)| **f == face)
            .map(|(e, _)| *e)
    }

    /// The edge entity of edge handle `edge`, if one is tracked.
    #[must_use]
    pub fn edge_entity(&self, edge: EdgeId) -> Option<u64> {
        self.edges
            .iter()
            .find(|(_, e)| **e == edge)
            .map(|(e, _)| *e)
    }

    /// The vertex entity of vertex handle `vertex`, if one is tracked.
    #[must_use]
    pub fn vertex_entity(&self, vertex: VertexId) -> Option<u64> {
        self.vertices
            .iter()
            .find(|(_, v)| **v == vertex)
            .map(|(e, _)| *e)
    }
}

/// The entities [`EntityRegistry::add_brep_body`] created: the body and one
/// entity per face, edge and vertex, in the B-Rep's handle order.
#[derive(Debug, Clone, PartialEq)]
pub struct BrepEntities {
    /// The body id.
    pub body: u32,
    /// The face entities, in [`BRepBody::faces`] order.
    pub faces: Vec<EntityRef>,
    /// The edge entities, in [`BRepBody::edges`] order.
    pub edges: Vec<EntityRef>,
    /// The vertex entities, in [`BRepBody::vertices`] order.
    pub vertices: Vec<EntityRef>,
}

/// The curve kind of B-Rep edge `edge` (§8.3): a line is linear, a circle or
/// circular arc circular, an ellipse or elliptical arc planar, and any other
/// curve planar when its sampled points lie in one plane. `None` for a
/// degenerate edge.
fn edge_curve_kind(brep: &BRepBody, edge: EdgeId) -> Option<EdgeCurve> {
    use cw_geom::Curve3D;
    use cw_math::eval::CurveEvaluator;
    let curve = brep.edge(edge)?.curve.as_ref()?;
    Some(match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => EdgeCurve::Linear,
        Curve3D::Arc(_) | Curve3D::Circle(_) => EdgeCurve::Circular,
        Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_) => EdgeCurve::Planar,
        Curve3D::Polyline(_) | Curve3D::Nurbs(_) => {
            let range = brep
                .edge(edge)?
                .range
                .unwrap_or_else(|| curve.parameter_range());
            if !range.is_bounded() {
                return Some(EdgeCurve::Other);
            }
            const SAMPLES: usize = 33;
            let pts: Vec<[f64; 3]> = (0..SAMPLES)
                .filter_map(|i| {
                    let t =
                        range.start + (range.end - range.start) * i as f64 / (SAMPLES - 1) as f64;
                    curve
                        .evaluate(t, 0)
                        .ok()
                        .map(|d| [d.point.x, d.point.y, d.point.z])
                })
                .collect();
            if is_planar(&pts) {
                EdgeCurve::Planar
            } else {
                EdgeCurve::Other
            }
        }
        _ => EdgeCurve::Other,
    })
}

/// Whether `pts` lie in one plane within the model point tolerance (fewer
/// than four points, or collinear points, always do).
fn is_planar(pts: &[[f64; 3]]) -> bool {
    let tol = cw_math::Tolerance::GLOBAL.equal_point;
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let Some(&p0) = pts.first() else { return true };
    // The normal of the widest triangle through the first point.
    let mut best = [0.0; 3];
    let mut best_len = 0.0;
    for &a in pts {
        for &b in pts {
            let n = cross(sub(a, p0), sub(b, p0));
            let len = dot(n, n).sqrt();
            if len > best_len {
                best_len = len;
                best = n;
            }
        }
    }
    if best_len <= tol * tol {
        return true;
    }
    let n = best.map(|c| c / best_len);
    pts.iter().all(|&p| dot(sub(p, p0), n).abs() <= tol)
}

/// The document's geometry registry: which tracked bodies and entities exist (§24).
///
/// Deleting a body removes the body and every entity of it, which is the geometry
/// change the references re-resolve against. An entity can also be marked
/// unsupported (geometry the mesher cannot use). Bodies record the simulation model
/// they belong to (§7.1: every entity of a constraint must belong to this
/// simulation model) and faces record their surface kind (§7.1).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct EntityRegistry {
    /// Persistent design key to reserved body number and last geometry revision.
    pub(crate) bindings: BTreeMap<String, (u32, u64)>,
    /// Last selection identities, retained through deletion for undo.
    pub(crate) names: BTreeMap<u32, naming::Names>,
    /// Live undo history for exact source geometry that lost a selection.
    /// Undo history is session-local, like the design history stack.
    pub(crate) retired: BTreeMap<(u32, u64), Arc<[u64]>>,
    /// The alive bodies.
    pub(crate) bodies: BTreeSet<u32>,
    /// The bodies that were alive and have been deleted (§12: a reference to a
    /// deleted entity fails with code 4, distinct from a reference that never
    /// existed, which fails with code 3).
    pub(crate) deleted_bodies: BTreeSet<u32>,
    /// The simulation model each body belongs to.
    pub(crate) models: BTreeMap<u32, u32>,
    /// The alive entities, by `(body, entity)`, with the kind each was added
    /// as; the job writer's `bodyInfo` counts read it (the local solve
    /// pipeline's model-attributes file).
    pub(crate) entities: BTreeMap<(u32, u64), EntityKind>,
    /// The unsupported entities, by `(body, entity)`.
    pub(crate) unsupported: BTreeSet<(u32, u64)>,
    /// The surface kind of each face, by `(body, entity)`.
    pub(crate) surfaces: BTreeMap<(u32, u64), FaceSurface>,
    /// The curve kind of each edge, by `(body, entity)`.
    pub(crate) curves: BTreeMap<(u32, u64), EdgeCurve>,
    /// The axis of each cylindrical face — a point on the axis and the direction,
    /// by `(body, entity)` — the bearing coaxiality rule of §8.1 compares them.
    pub(crate) axes: BTreeMap<(u32, u64), (Vector3, Vector3)>,
    /// The faces each edge is shared by (§10.1: the bolt-head location is a
    /// closed circular edge shared by a planar face and a cylindrical or
    /// conical face), by edge `(body, entity)`.
    pub(crate) edge_faces: BTreeMap<(u32, u64), Vec<(u32, u64)>>,
    /// The engagement range of each threaded cylindrical face (§10.4: the
    /// inference runs against the selected thread location), by
    /// `(body, entity)`; the range is `(start, end)` measured along the bolt
    /// axis from the head plane.
    pub(crate) thread_ranges: BTreeMap<(u32, u64), (f64, f64)>,
    /// The next entity id handed out per body.
    pub(crate) next_entity: BTreeMap<u32, u64>,
    /// The simulation models marked as assemblies (§6.3: a study created on an
    /// assembly model resets `isCreatingCurvedMeshElements` to false at
    /// creation).
    pub(crate) assembly_models: BTreeSet<u32>,
    /// Bodies that are sheet (surface) bodies rather than solids.
    pub(crate) sheet_bodies: BTreeSet<u32>,
    /// The closed triangulation of each body the local solver meshes.
    pub(crate) tessellations: BTreeMap<u32, BodyTessellation>,
    /// The design material of each body: what a material assignment without a
    /// study override resolves to in the local solver.
    pub(crate) design_materials: BTreeMap<u32, Material>,
    /// The CAD geometry of each body the local solver meshes.
    pub(crate) geometry: BTreeMap<u32, BodyGeometry>,
}

impl EntityRegistry {
    /// An empty registry.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a body to model 0 and returns its id; body ids are handed out in
    /// increasing order.
    pub fn add_body(&mut self) -> u32 {
        self.add_body_in_model(0)
    }

    /// Adds a body to the given simulation model and returns its id.
    pub fn add_body_in_model(&mut self, model: u32) -> u32 {
        let mut id = self.bodies.iter().last().map_or(0, |b| b + 1);
        while self.bindings.values().any(|&(reserved, _)| reserved == id) {
            id += 1;
        }
        self.bodies.insert(id);
        // A reused id is alive again: it is no longer a deleted body (the
        // references to the old body resolve to the new one, the same
        // ambiguity a reused id carries in the document itself).
        self.deleted_bodies.remove(&id);
        self.models.insert(id, model);
        self.next_entity.entry(id).or_insert(1);
        id
    }

    /// The simulation model a body belongs to; `None` when the body does not exist.
    #[must_use]
    pub fn model_of(&self, body: u32) -> Option<u32> {
        self.models.get(&body).copied()
    }

    /// Marks a simulation model as an assembly (§6.3: a study created on an
    /// assembly model resets `isCreatingCurvedMeshElements` to false at
    /// creation).
    /// Marks a body as a sheet (non-solid) body.
    pub fn mark_body_sheet(&mut self, body: u32) {
        self.sheet_bodies.insert(body);
    }

    /// Whether a body is a sheet (non-solid) body; unknown bodies are solids.
    #[must_use]
    pub fn is_sheet_body(&self, body: u32) -> bool {
        self.sheet_bodies.contains(&body)
    }

    pub fn mark_model_assembly(&mut self, model: u32) {
        self.assembly_models.insert(model);
    }

    /// Whether the simulation model is marked as an assembly.
    #[must_use]
    pub fn is_assembly_model(&self, model: u32) -> bool {
        self.assembly_models.contains(&model)
    }

    /// Every alive body id, in increasing order (§9.3: isolate hides every
    /// body a contact does not reference).
    pub fn bodies(&self) -> impl Iterator<Item = u32> + '_ {
        self.bodies.iter().copied()
    }

    /// Every distinct simulation model that has at least one alive body, in
    /// increasing order (§4.3: `SimulationModels::count` is the number of
    /// distinct models of living bodies).
    pub fn models(&self) -> impl Iterator<Item = u32> {
        self.models
            .values()
            .copied()
            .collect::<BTreeSet<u32>>()
            .into_iter()
    }

    /// Deletes a body and every entity of it (§24: deleting the only body makes the
    /// constraints, loads and the load case report `InvalidHealthStatus`).
    pub fn remove_body(&mut self, body: u32) {
        if self.bodies.remove(&body) {
            self.deleted_bodies.insert(body);
        }
        self.models.remove(&body);
        self.sheet_bodies.remove(&body);
        self.tessellations.remove(&body);
        self.geometry.remove(&body);
        self.design_materials.remove(&body);
        self.entities.retain(|(b, _), _| *b != body);
        self.unsupported.retain(|(b, _)| *b != body);
        self.surfaces.retain(|&(b, _), _| b != body);
        self.curves.retain(|&(b, _), _| b != body);
        self.axes.retain(|&(b, _), _| b != body);
        self.edge_faces.retain(|&(b, _), _| b != body);
        self.thread_ranges.retain(|&(b, _), _| b != body);
        self.next_entity.remove(&body);
    }

    /// Whether a body is alive.
    #[must_use]
    pub fn has_body(&self, body: u32) -> bool {
        self.bodies.contains(&body)
    }

    /// Records the closed triangulation of `body`: `vertices` (cm),
    /// outward-wound `triangles`, and the face entity each triangle belongs
    /// to. Returns false (and records nothing) when the body is not alive, a
    /// triangle index is out of range, the per-triangle list has the wrong
    /// length, a vertex is not finite, or a face entity is not a live face of
    /// the body.
    pub fn set_body_tessellation(
        &mut self,
        body: u32,
        vertices: Vec<[f64; 3]>,
        triangles: Vec<[usize; 3]>,
        triangle_faces: &[u64],
    ) -> bool {
        if !self.bodies.contains(&body)
            || triangles.len() != triangle_faces.len()
            || triangles.iter().flatten().any(|&i| i >= vertices.len())
            || vertices.iter().flatten().any(|c| !c.is_finite())
        {
            return false;
        }
        let mut faces: Vec<u64> = Vec::new();
        let mut face_of = Vec::with_capacity(triangles.len());
        for &f in triangle_faces {
            if self.entities.get(&(body, f)) != Some(&EntityKind::Face) {
                return false;
            }
            let tag = faces.iter().position(|&g| g == f).unwrap_or_else(|| {
                faces.push(f);
                faces.len() - 1
            });
            let Ok(tag) = u32::try_from(tag) else {
                return false;
            };
            face_of.push(tag);
        }
        self.tessellations.insert(
            body,
            BodyTessellation {
                surface: Surface {
                    vertices,
                    triangles,
                    face_of,
                },
                faces,
                edges: BTreeMap::new(),
                vertices: BTreeMap::new(),
            },
        );
        true
    }

    /// Records the polyline of edge `edge` in its body's tessellation; false
    /// when the edge is not a live edge, its body has no tessellation, the
    /// polyline is empty or a point is not finite.
    pub fn set_edge_polyline(&mut self, edge: EntityRef, points: Vec<[f64; 3]>) -> bool {
        if edge.kind != EntityKind::Edge
            || self.entities.get(&(edge.body, edge.entity)) != Some(&EntityKind::Edge)
            || points.is_empty()
            || points.iter().flatten().any(|c| !c.is_finite())
        {
            return false;
        }
        let Some(t) = self.tessellations.get_mut(&edge.body) else {
            return false;
        };
        t.edges.insert(edge.entity, points);
        true
    }

    /// Records the point of vertex `vertex` in its body's tessellation; false
    /// when the vertex is not a live vertex, its body has no tessellation or
    /// the point is not finite.
    pub fn set_vertex_point(&mut self, vertex: EntityRef, point: [f64; 3]) -> bool {
        if vertex.kind != EntityKind::Vertex
            || self.entities.get(&(vertex.body, vertex.entity)) != Some(&EntityKind::Vertex)
            || point.iter().any(|c| !c.is_finite())
        {
            return false;
        }
        let Some(t) = self.tessellations.get_mut(&vertex.body) else {
            return false;
        };
        t.vertices.insert(vertex.entity, point);
        true
    }

    /// Records the CAD geometry of `body`: its B-Rep and the handle of each
    /// tracked face, edge and vertex entity. Returns false (and records
    /// nothing) when the body is not alive, an entity is not a live entity of
    /// the body of the matching kind, or a handle does not resolve in the
    /// B-Rep.
    pub fn set_body_geometry(
        &mut self,
        body: u32,
        brep: BRepBody,
        faces: BTreeMap<u64, FaceId>,
        edges: BTreeMap<u64, EdgeId>,
        vertices: BTreeMap<u64, VertexId>,
    ) -> bool {
        if !self.bodies.contains(&body) {
            return false;
        }
        let live = |e: &u64, kind: EntityKind| self.entities.get(&(body, *e)) == Some(&kind);
        if !faces
            .iter()
            .all(|(e, f)| live(e, EntityKind::Face) && brep.face(*f).is_some())
            || !edges
                .iter()
                .all(|(e, h)| live(e, EntityKind::Edge) && brep.edge(*h).is_some())
            || !vertices
                .iter()
                .all(|(e, v)| live(e, EntityKind::Vertex) && brep.vertex(*v).is_some())
        {
            return false;
        }
        self.geometry.insert(
            body,
            BodyGeometry {
                brep: Arc::new(brep),
                faces,
                edges,
                vertices,
            },
        );
        true
    }

    /// Adds `brep` as a new body of simulation model `model`, with one tracked
    /// entity per face, edge and vertex, and records it as the body's CAD
    /// geometry.
    pub fn add_brep_body(&mut self, model: u32, brep: BRepBody) -> BrepEntities {
        let body = self.add_body_in_model(model);
        self.attach_brep(body, brep)
    }

    pub(crate) fn attach_brep(&mut self, body: u32, brep: BRepBody) -> BrepEntities {
        let mut names = self.names.get(&body).map(|v| v.entries.iter());
        let mut add = |kind: EntityKind| {
            let id = if let Some(names) = names.as_mut() {
                let entry = names.next().expect("one selection ID per B-rep entity");
                debug_assert_eq!(entry.kind, kind);
                entry.id
            } else {
                let next = self.next_entity.get_mut(&body).expect("registered body");
                let id = *next;
                *next += 1;
                id
            };
            self.entities.insert((body, id), kind);
            EntityRef::entity(body, id, kind)
        };
        let faces: Vec<(EntityRef, FaceId)> = brep
            .faces()
            .into_iter()
            .map(|f| (add(EntityKind::Face), f))
            .collect();
        let edges: Vec<(EntityRef, EdgeId)> = brep
            .edges()
            .into_iter()
            .map(|e| (add(EntityKind::Edge), e))
            .collect();
        let vertices: Vec<(EntityRef, VertexId)> = brep
            .vertices()
            .into_iter()
            .map(|v| (add(EntityKind::Vertex), v))
            .collect();
        // The classification the setup rules read: each face's surface kind
        // (and a cylinder's axis), each edge's curve kind and the faces at
        // each edge.
        for (r, f) in &faces {
            let Some(face) = brep.face(*f) else { continue };
            let kind = match &face.surface {
                cw_geom::Surface::Plane(_) => FaceSurface::Planar,
                cw_geom::Surface::Cylinder(c) => {
                    let o = c.origin();
                    let a = c.axis();
                    self.axes.insert(
                        (r.body, r.entity),
                        (Vector3::new(o.x, o.y, o.z), Vector3::new(a.x, a.y, a.z)),
                    );
                    FaceSurface::Cylindrical
                }
                cw_geom::Surface::Cone(_) => FaceSurface::Conical,
                cw_geom::Surface::Sphere(_) => FaceSurface::Spherical,
                _ => FaceSurface::Other,
            };
            self.surfaces.insert((r.body, r.entity), kind);
        }
        for (r, e) in &edges {
            if let Some(kind) = edge_curve_kind(&brep, *e) {
                self.curves.insert((r.body, r.entity), kind);
            }
            let slots = brep.topology().edge_faces(*e);
            let at: Vec<(u32, u64)> = faces
                .iter()
                .filter(|(_, f)| brep.face_slot(*f).is_some_and(|s| slots.contains(&s)))
                .map(|(fr, _)| (fr.body, fr.entity))
                .collect();
            self.edge_faces.insert((r.body, r.entity), at);
        }
        let entities = BrepEntities {
            body,
            faces: faces.iter().map(|(r, _)| *r).collect(),
            edges: edges.iter().map(|(r, _)| *r).collect(),
            vertices: vertices.iter().map(|(r, _)| *r).collect(),
        };
        let recorded = self.set_body_geometry(
            body,
            brep,
            faces.into_iter().map(|(r, f)| (r.entity, f)).collect(),
            edges.into_iter().map(|(r, e)| (r.entity, e)).collect(),
            vertices.into_iter().map(|(r, v)| (r.entity, v)).collect(),
        );
        debug_assert!(recorded);
        entities
    }

    /// The CAD geometry of `body`, if one was recorded.
    #[must_use]
    pub fn geometry(&self, body: u32) -> Option<&BodyGeometry> {
        self.geometry.get(&body)
    }

    /// The triangulation of `body`, if one was recorded.
    #[must_use]
    pub fn tessellation(&self, body: u32) -> Option<&BodyTessellation> {
        self.tessellations.get(&body)
    }

    /// Records the design material of `body`; false when the body is not
    /// alive or the material has no valid definition.
    pub fn set_design_material(&mut self, body: u32, material: Material) -> bool {
        if !self.bodies.contains(&body) || !material.has_valid_definition() {
            return false;
        }
        self.design_materials.insert(body, material);
        true
    }

    /// The design material of `body`, if one was recorded.
    #[must_use]
    pub fn design_material(&self, body: u32) -> Option<&Material> {
        self.design_materials.get(&body)
    }

    /// Whether a body was alive and has been deleted (§12: references to it
    /// fail with code 4 instead of the code 3 of a reference that never
    /// resolved). A body id reused by [`EntityRegistry::add_body_in_model`]
    /// stops being a deleted body.
    #[must_use]
    pub fn was_deleted_body(&self, body: u32) -> bool {
        self.deleted_bodies.contains(&body)
    }

    /// Adds an entity of a body and returns its reference; the entity id is unique
    /// within the body. Fails with `None` when the body does not exist.
    pub fn add_entity(&mut self, body: u32, kind: EntityKind) -> Option<EntityRef> {
        if !self.bodies.contains(&body) {
            return None;
        }
        let id = *self.next_entity.get(&body)?;
        let next = id.checked_add(1)?;
        self.next_entity.insert(body, next);
        if let Some(names) = self.names.get_mut(&body) {
            names.next = next;
        }
        self.entities.insert((body, id), kind);
        Some(EntityRef::entity(body, id, kind))
    }

    /// Adds a face with a known surface kind (§7.1 classification); the reference
    /// resolves like [`EntityRegistry::add_entity`]'s.
    pub fn add_face_with_surface(&mut self, body: u32, surface: FaceSurface) -> Option<EntityRef> {
        let r = self.add_entity(body, EntityKind::Face)?;
        self.surfaces.insert((r.body, r.entity), surface);
        Some(r)
    }

    /// The surface kind of a face reference; `None` for anything that is not an
    /// alive face with a recorded surface.
    #[must_use]
    pub fn surface_of(&self, r: &EntityRef) -> Option<FaceSurface> {
        if r.kind != EntityKind::Face || !self.contains(r) {
            return None;
        }
        self.surfaces.get(&(r.body, r.entity)).copied()
    }

    /// Adds an edge with a known curve kind (§8.3 classification); the reference
    /// resolves like [`EntityRegistry::add_entity`]'s.
    pub fn add_edge_with_curve(&mut self, body: u32, curve: EdgeCurve) -> Option<EntityRef> {
        let r = self.add_entity(body, EntityKind::Edge)?;
        self.curves.insert((r.body, r.entity), curve);
        Some(r)
    }

    /// The curve kind of an edge reference; `None` for anything that is not an
    /// alive edge with a recorded curve.
    #[must_use]
    pub fn curve_of(&self, r: &EntityRef) -> Option<EdgeCurve> {
        if r.kind != EntityKind::Edge || !self.contains(r) {
            return None;
        }
        self.curves.get(&(r.body, r.entity)).copied()
    }

    /// Adds a cylindrical face with a recorded axis (point on the axis, direction),
    /// the geometry the bearing coaxiality rule of §8.1 compares.
    pub fn add_cylindrical_face_with_axis(
        &mut self,
        body: u32,
        point: Vector3,
        direction: Vector3,
    ) -> Option<EntityRef> {
        let r = self.add_face_with_surface(body, FaceSurface::Cylindrical)?;
        self.axes.insert((r.body, r.entity), (point, direction));
        Some(r)
    }

    /// The recorded axis of a cylindrical face reference; `None` when the face is
    /// not an alive cylindrical face with a recorded axis.
    #[must_use]
    pub fn axis_of(&self, r: &EntityRef) -> Option<(Vector3, Vector3)> {
        if self.surface_of(r) != Some(FaceSurface::Cylindrical) || !self.contains(r) {
            return None;
        }
        self.axes.get(&(r.body, r.entity)).copied()
    }

    /// Records that an edge is shared by a face (§10.1: the bolt-head location is
    /// a closed circular edge shared by a planar face and a cylindrical or
    /// conical face). Both must be alive entities of the same body; returns
    /// false otherwise.
    pub fn link_edge_face(&mut self, edge: EntityRef, face: EntityRef) -> bool {
        if edge.kind != EntityKind::Edge || face.kind != EntityKind::Face {
            return false;
        }
        if edge.body != face.body || !self.contains(&edge) || !self.contains(&face) {
            return false;
        }
        self.edge_faces
            .entry((edge.body, edge.entity))
            .or_default()
            .push((face.body, face.entity));
        true
    }

    /// The alive faces the edge is shared by (§10.1), in insertion order.
    pub fn faces_of_edge(&self, edge: EntityRef) -> impl Iterator<Item = EntityRef> + '_ {
        self.edge_faces
            .get(&(edge.body, edge.entity))
            .into_iter()
            .flatten()
            .map(|&(b, e)| EntityRef::entity(b, e, EntityKind::Face))
            .filter(|f| self.contains(f))
    }

    /// The alive edges that bound the face, in edge order.
    pub fn edges_of_face(&self, face: EntityRef) -> impl Iterator<Item = EntityRef> + '_ {
        self.edge_faces
            .iter()
            .filter(move |(_, faces)| faces.contains(&(face.body, face.entity)))
            .map(|(&(b, e), _)| EntityRef::entity(b, e, EntityKind::Edge))
            .filter(|e| self.contains(e))
    }

    /// Records the engagement range of a threaded cylindrical face (§10.4): the
    /// range `(start, end)` measured along the bolt axis from the head plane.
    /// The face must be alive; returns false otherwise.
    pub fn set_thread_engagement(&mut self, face: EntityRef, start: f64, end: f64) -> bool {
        if face.kind != EntityKind::Face || !self.contains(&face) {
            return false;
        }
        self.thread_ranges
            .insert((face.body, face.entity), (start, end));
        true
    }

    /// The recorded engagement range of a face (§10.4); `None` when the face is
    /// not alive or has no recorded range.
    #[must_use]
    pub fn thread_engagement(&self, face: EntityRef) -> Option<(f64, f64)> {
        if !self.contains(&face) {
            return None;
        }
        self.thread_ranges.get(&(face.body, face.entity)).copied()
    }

    /// Whether a body has at least one planar face — the normal-mode direction
    /// reference rule of §8.2 accepts a body with one or more planar faces.
    #[must_use]
    pub fn has_planar_face(&self, body: u32) -> bool {
        self.bodies.contains(&body)
            && self
                .surfaces
                .iter()
                .any(|(&(b, _), s)| b == body && *s == FaceSurface::Planar)
    }

    /// Whether a reference resolves: its body and entity are alive.
    #[must_use]
    pub fn contains(&self, r: &EntityRef) -> bool {
        match r.kind {
            EntityKind::Body => r.entity == 0 && self.bodies.contains(&r.body),
            _ => self.entities.get(&(r.body, r.entity)) == Some(&r.kind),
        }
    }

    /// The alive-entity counts of a body per [`EntityKind`], in declaration
    /// order (Face, Edge, Vertex, Body); the job writer's `bodyInfo` counts
    /// read them (the local solve pipeline's model-attributes file).
    #[must_use]
    pub fn kind_counts(&self, body: u32) -> [usize; 4] {
        let mut counts = [0; 4];
        for ((b, _), kind) in &self.entities {
            if *b == body {
                counts[*kind as usize] += 1;
            }
        }
        counts
    }

    /// Marks an alive entity unsupported (geometry the mesher cannot use).
    pub fn mark_unsupported(&mut self, r: &EntityRef) {
        if self.contains(r) {
            self.unsupported.insert((r.body, r.entity));
        }
    }

    /// Whether a reference resolves but its entity is unsupported.
    #[must_use]
    pub fn is_unsupported(&self, r: &EntityRef) -> bool {
        self.unsupported.contains(&(r.body, r.entity))
    }
}

/// The health a reference list re-resolves to (§24, §1.2).
///
/// * no references: `UpToDateHealthStatus` (the object owns no geometry);
/// * all references lost: `InvalidHealthStatus`;
/// * some references lost: `LostReferenceHealthStatus`;
/// * all resolve but any entity is unsupported: `UnsupportedGeometryHealthStatus`;
/// * all resolve: `UpToDateHealthStatus`.
#[must_use]
pub fn resolve_health(refs: &[EntityRef], registry: &EntityRegistry) -> HealthStatuses {
    if refs.is_empty() {
        return HealthStatuses::UpToDateHealthStatus;
    }
    let alive = refs.iter().filter(|r| registry.contains(r)).count();
    if alive == 0 {
        return HealthStatuses::InvalidHealthStatus;
    }
    if alive < refs.len() {
        return HealthStatuses::LostReferenceHealthStatus;
    }
    if refs.iter().any(|r| registry.is_unsupported(r)) {
        return HealthStatuses::UnsupportedGeometryHealthStatus;
    }
    HealthStatuses::UpToDateHealthStatus
}

/// The health of an object that may be suppressed: a suppressed object reports
/// `ExcludedHealthStatus` (§1.2); otherwise the re-resolution rule of
/// [`resolve_health`].
#[must_use]
pub fn object_health(
    refs: &[EntityRef],
    registry: &EntityRegistry,
    suppressed: bool,
) -> HealthStatuses {
    if suppressed {
        HealthStatuses::ExcludedHealthStatus
    } else {
        resolve_health(refs, registry)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deleting the only body makes every reference on it lost: the object reports
    /// `InvalidHealthStatus` (§24 test).
    #[test]
    fn all_lost_is_invalid() {
        let mut reg = EntityRegistry::new();
        let body = reg.add_body();
        let face = reg.add_entity(body, EntityKind::Face).unwrap();
        assert_eq!(
            resolve_health(&[face], &reg),
            HealthStatuses::UpToDateHealthStatus
        );
        reg.remove_body(body);
        assert_eq!(
            resolve_health(&[face], &reg),
            HealthStatuses::InvalidHealthStatus
        );
        // The reference no longer resolves and the body is gone.
        assert!(!reg.contains(&face));
        assert!(!reg.has_body(body));
    }

    /// §12: a deleted body is remembered as deleted (the code-4 path for a
    /// reference to a deleted entity), an unknown body never is, and a reused
    /// body id stops being deleted.
    #[test]
    fn deleted_body_tombstones() {
        let mut reg = EntityRegistry::new();
        let b0 = reg.add_body();
        assert!(!reg.was_deleted_body(b0));
        reg.remove_body(b0);
        assert!(!reg.has_body(b0));
        assert!(reg.was_deleted_body(b0));
        // Removing an unknown body records nothing.
        reg.remove_body(77);
        assert!(!reg.was_deleted_body(77));
        // A reused id is alive again.
        let b1 = reg.add_body();
        assert_eq!(b1, b0);
        assert!(reg.has_body(b1));
        assert!(!reg.was_deleted_body(b1));
    }

    /// A load spanning two bodies of which one is deleted reports
    /// `LostReferenceHealthStatus`; the load on the deleted body alone reports
    /// `InvalidHealthStatus` (§24 test).
    #[test]
    fn some_lost_is_lost_reference() {
        let mut reg = EntityRegistry::new();
        let b1 = reg.add_body();
        let b2 = reg.add_body();
        let f1 = reg.add_entity(b1, EntityKind::Face).unwrap();
        let f2 = reg.add_entity(b2, EntityKind::Face).unwrap();
        assert_eq!(
            resolve_health(&[f1, f2], &reg),
            HealthStatuses::UpToDateHealthStatus
        );
        reg.remove_body(b2);
        assert_eq!(
            resolve_health(&[f1, f2], &reg),
            HealthStatuses::LostReferenceHealthStatus
        );
        // A load only on the deleted body: all lost.
        let body_ref = EntityRef::body(b2);
        assert_eq!(
            resolve_health(&[body_ref], &reg),
            HealthStatuses::InvalidHealthStatus
        );
        // The surviving body's reference still resolves.
        assert_eq!(
            resolve_health(&[f1], &reg),
            HealthStatuses::UpToDateHealthStatus
        );
    }

    /// A suppressed object reports `ExcludedHealthStatus` (§1.2), even when its
    /// references are all lost.
    #[test]
    fn suppressed_reports_excluded() {
        let mut reg = EntityRegistry::new();
        let body = reg.add_body();
        let face = reg.add_entity(body, EntityKind::Face).unwrap();
        assert_eq!(
            object_health(&[face], &reg, true),
            HealthStatuses::ExcludedHealthStatus
        );
        reg.remove_body(body);
        assert_eq!(
            object_health(&[face], &reg, true),
            HealthStatuses::ExcludedHealthStatus
        );
        assert_eq!(
            object_health(&[face], &reg, false),
            HealthStatuses::InvalidHealthStatus
        );
    }

    /// Deleting a body deletes all of its entities; entity ids are unique within the
    /// body and handed out in increasing order.
    #[test]
    fn entity_identity_and_deletion() {
        let mut reg = EntityRegistry::new();
        let b1 = reg.add_body();
        let b2 = reg.add_body();
        assert_eq!(b1, 0);
        assert_eq!(b2, 1);
        let e1 = reg.add_entity(b1, EntityKind::Face).unwrap();
        let e2 = reg.add_entity(b1, EntityKind::Edge).unwrap();
        let other_b2 = reg.add_entity(b2, EntityKind::Face).unwrap();
        assert_ne!(e1, e2, "distinct entities of the same body");
        assert!(reg.contains(&e1) && reg.contains(&e2) && reg.contains(&other_b2));
        // Deleting body 1 removes its entities but not body 2's.
        reg.remove_body(b1);
        assert!(!reg.contains(&e1));
        assert!(!reg.contains(&e2));
        assert!(reg.contains(&other_b2));
        // Adding an entity to a deleted body fails.
        assert!(reg.add_entity(b1, EntityKind::Face).is_none());
    }

    /// An unsupported but alive entity reports `UnsupportedGeometryHealthStatus`.
    #[test]
    fn unsupported_geometry() {
        let mut reg = EntityRegistry::new();
        let body = reg.add_body();
        let face = reg.add_entity(body, EntityKind::Face).unwrap();
        reg.mark_unsupported(&face);
        assert!(reg.is_unsupported(&face));
        assert_eq!(
            resolve_health(&[face], &reg),
            HealthStatuses::UnsupportedGeometryHealthStatus
        );
        // Unsupported marking is ignored for a reference that does not resolve.
        let gone = EntityRef::entity(body, 999, EntityKind::Face);
        reg.mark_unsupported(&gone);
        assert!(!reg.is_unsupported(&gone));
        assert_eq!(
            resolve_health(&[gone], &reg),
            HealthStatuses::InvalidHealthStatus
        );
    }

    /// An object with no geometry references reports `UpToDateHealthStatus`.
    #[test]
    fn no_references_is_up_to_date() {
        let reg = EntityRegistry::new();
        assert_eq!(
            resolve_health(&[], &reg),
            HealthStatuses::UpToDateHealthStatus
        );
        assert_eq!(
            object_health(&[], &reg, false),
            HealthStatuses::UpToDateHealthStatus
        );
    }

    /// The entity kinds carry their settled identity: body references never collide
    /// with entity references of the same number.
    #[test]
    fn body_and_entity_refs_are_distinct() {
        let body_ref = EntityRef::body(0);
        let face_ref = EntityRef::entity(0, 0, EntityKind::Face);
        assert_ne!(body_ref, face_ref);
        assert_eq!(body_ref.kind, EntityKind::Body);
        assert_eq!(face_ref.kind, EntityKind::Face);
    }

    /// Bodies record their simulation model (§7.1) and faces record their surface
    /// kind; deleting a body clears both.
    #[test]
    fn model_ownership_and_face_surfaces() {
        let mut reg = EntityRegistry::new();
        let b1 = reg.add_body_in_model(7);
        let b2 = reg.add_body_in_model(8);
        assert_eq!(reg.model_of(b1), Some(7));
        assert_eq!(reg.model_of(b2), Some(8));
        assert_eq!(reg.model_of(99), None);
        // add_body is model 0.
        let b3 = reg.add_body();
        assert_eq!(reg.model_of(b3), Some(0));
        // Faces carry their surface; a plain add_entity face has none recorded.
        let cyl = reg
            .add_face_with_surface(b1, FaceSurface::Cylindrical)
            .unwrap();
        let plain = reg.add_entity(b1, EntityKind::Face).unwrap();
        assert_eq!(reg.surface_of(&cyl), Some(FaceSurface::Cylindrical));
        assert_eq!(reg.surface_of(&plain), None);
        // Non-face references have no surface.
        let edge = reg.add_entity(b1, EntityKind::Edge).unwrap();
        assert_eq!(reg.surface_of(&edge), None);
        // Deleting the body clears its surfaces and model.
        reg.remove_body(b1);
        assert_eq!(reg.model_of(b1), None);
        assert_eq!(reg.surface_of(&cyl), None);
        assert!(reg.has_body(b2));
    }

    /// Edge-face adjacency (§10.1): a linked edge reports its alive faces;
    /// wrong kinds, dead entities and other bodies are refused; deleting the
    /// body clears the links.
    #[test]
    fn edge_face_adjacency() {
        let mut reg = EntityRegistry::new();
        let body = reg.add_body();
        let edge = reg.add_edge_with_curve(body, EdgeCurve::Circular).unwrap();
        let planar = reg
            .add_face_with_surface(body, FaceSurface::Planar)
            .unwrap();
        let conical = reg
            .add_face_with_surface(body, FaceSurface::Conical)
            .unwrap();

        assert!(reg.link_edge_face(edge, planar));
        assert!(reg.link_edge_face(edge, conical));
        let faces: Vec<EntityRef> = reg.faces_of_edge(edge).collect();
        assert_eq!(faces.len(), 2);
        assert!(faces.contains(&planar));
        assert!(faces.contains(&conical));

        // A face not linked to the edge is not reported; an unlinked edge has none.
        let other = reg
            .add_face_with_surface(body, FaceSurface::Planar)
            .unwrap();
        assert!(!reg.faces_of_edge(edge).any(|f| f == other));
        let other_edge = reg.add_edge_with_curve(body, EdgeCurve::Linear).unwrap();
        assert!(!reg.faces_of_edge(other_edge).next().is_some());

        // Wrong kinds and dead entities are refused.
        assert!(!reg.link_edge_face(planar, edge), "face as edge");
        assert!(
            !reg.link_edge_face(edge, EntityRef::body(planar.body)),
            "body as face"
        );
        let dead = reg.add_entity(body, EntityKind::Edge).unwrap();
        assert!(reg.link_edge_face(dead, other));
        reg.remove_body(body);
        assert!(
            !reg.faces_of_edge(dead).next().is_some(),
            "links cleared with the body"
        );
    }

    /// Thread engagement ranges (§10.4): recorded per face, read back, cleared
    /// with the body; dead faces carry none.
    #[test]
    fn thread_engagement_ranges() {
        let mut reg = EntityRegistry::new();
        let body = reg.add_body();
        let face = reg
            .add_face_with_surface(body, FaceSurface::Cylindrical)
            .unwrap();
        assert_eq!(reg.thread_engagement(face), None);
        assert!(reg.set_thread_engagement(face, 1.0, 3.0));
        assert_eq!(reg.thread_engagement(face), Some((1.0, 3.0)));
        // Overwriting replaces the range.
        assert!(reg.set_thread_engagement(face, 0.5, 2.5));
        assert_eq!(reg.thread_engagement(face), Some((0.5, 2.5)));
        // Dead faces carry none; a non-face is refused.
        let edge = reg.add_edge_with_curve(body, EdgeCurve::Linear).unwrap();
        assert!(!reg.set_thread_engagement(edge, 0.0, 1.0));
        reg.remove_body(body);
        assert_eq!(reg.thread_engagement(face), None);
    }

    #[test]
    fn body_tessellation_maps_face_entities_to_tags() {
        let mut reg = EntityRegistry::new();
        let body = reg.add_body();
        let f0 = reg.add_entity(body, EntityKind::Face).unwrap();
        let f1 = reg.add_entity(body, EntityKind::Face).unwrap();
        let edge = reg.add_entity(body, EntityKind::Edge).unwrap();
        let verts = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let tris = vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
        let faces = [f1.entity, f0.entity, f1.entity, f0.entity];
        assert!(reg.set_body_tessellation(body, verts.clone(), tris.clone(), &faces));
        let t = reg.tessellation(body).unwrap();
        // Tags follow first appearance.
        assert_eq!(t.faces, vec![f1.entity, f0.entity]);
        assert_eq!(t.surface.face_of, vec![0, 1, 0, 1]);
        assert_eq!(t.tag_of(f0.entity), Some(1));
        assert_eq!(t.tag_of(edge.entity), None);

        // Refusals: an edge tag, a short tag list, an index out of range, a
        // non-finite vertex, an unknown body.
        let bad_faces = [edge.entity, f0.entity, f0.entity, f0.entity];
        assert!(!reg.set_body_tessellation(body, verts.clone(), tris.clone(), &bad_faces));
        assert!(!reg.set_body_tessellation(body, verts.clone(), tris.clone(), &faces[..3]));
        let mut out_of_range = tris.clone();
        out_of_range[0][0] = 4;
        assert!(!reg.set_body_tessellation(body, verts.clone(), out_of_range, &faces));
        let mut nan = verts.clone();
        nan[0][1] = f64::NAN;
        assert!(!reg.set_body_tessellation(body, nan, tris.clone(), &faces));
        assert!(!reg.set_body_tessellation(body + 1, verts, tris, &faces));

        // Edge polylines and vertex points go into the body's tessellation.
        let vertex = reg.add_entity(body, EntityKind::Vertex).unwrap();
        assert!(reg.set_edge_polyline(edge, vec![[0.0; 3], [1.0, 0.0, 0.0]]));
        assert!(reg.set_vertex_point(vertex, [0.0, 1.0, 0.0]));
        assert!(!reg.set_edge_polyline(edge, Vec::new()));
        assert!(!reg.set_edge_polyline(f0, vec![[0.0; 3]]));
        assert!(!reg.set_vertex_point(edge, [0.0; 3]));
        assert!(!reg.set_vertex_point(vertex, [f64::INFINITY, 0.0, 0.0]));
        let t = reg.tessellation(body).unwrap();
        assert_eq!(t.edges[&edge.entity].len(), 2);
        assert_eq!(t.vertices[&vertex.entity], [0.0, 1.0, 0.0]);
        let other = reg.add_body();
        let lone = reg.add_entity(other, EntityKind::Vertex).unwrap();
        assert!(!reg.set_vertex_point(lone, [0.0; 3]), "no tessellation yet");

        // Deleting the body drops its tessellation and design material.
        let steel = Material::new("Steel".into(), "Metal".into(), 7.85e-3, 2.0e9, 2.5e6, 4.0e6);
        assert!(reg.set_design_material(body, steel.clone()));
        assert_eq!(reg.design_material(body), Some(&steel));
        reg.remove_body(body);
        assert!(reg.tessellation(body).is_none());
        assert!(reg.design_material(body).is_none());
        assert!(!reg.set_design_material(body, steel));
    }

    /// A B-Rep body added to the registry tracks every face, edge and vertex,
    /// classifies them, and is removed with its body.
    #[test]
    fn brep_body_is_tracked_and_classified() {
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3 as V3};
        let mgr = TemporaryBRepManager::get();
        let obb =
            OrientedBoundingBox3D::create(Point3::ORIGIN, V3::X, V3::Y, 4.0, 2.0, 1.0).unwrap();
        let brep = mgr.create_box(&obb).unwrap();
        let mut reg = EntityRegistry::new();
        let e = reg.add_brep_body(0, brep);
        assert_eq!((e.faces.len(), e.edges.len(), e.vertices.len()), (6, 12, 8));
        let geometry = reg.geometry(e.body).unwrap();
        assert_eq!(geometry.faces.len(), 6);
        for f in &e.faces {
            assert!(reg.contains(f));
            assert_eq!(reg.surface_of(f), Some(FaceSurface::Planar));
        }
        for edge in &e.edges {
            assert_eq!(
                reg.curves.get(&(edge.body, edge.entity)),
                Some(&EdgeCurve::Linear)
            );
            assert_eq!(reg.edge_faces[&(edge.body, edge.entity)].len(), 2);
        }
        reg.remove_body(e.body);
        assert!(reg.geometry(e.body).is_none());

        let cyl = mgr
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 3.0), 1.0)
            .unwrap();
        let e = reg.add_brep_body(0, cyl);
        let kinds: Vec<FaceSurface> = e.faces.iter().filter_map(|f| reg.surface_of(f)).collect();
        assert_eq!(
            kinds
                .iter()
                .filter(|k| **k == FaceSurface::Cylindrical)
                .count(),
            1
        );
        assert_eq!(
            kinds.iter().filter(|k| **k == FaceSurface::Planar).count(),
            2
        );
        assert!(
            e.edges
                .iter()
                .any(|r| reg.curves.get(&(r.body, r.entity)) == Some(&EdgeCurve::Circular))
        );
    }

    /// Geometry for entities that are not live faces, edges or vertices of the
    /// body, or for a body that is not alive, is refused.
    #[test]
    fn body_geometry_needs_live_entities() {
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::{Point3, Vector3 as V3};
        let obb =
            OrientedBoundingBox3D::create(Point3::ORIGIN, V3::X, V3::Y, 1.0, 1.0, 1.0).unwrap();
        let brep = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let mut reg = EntityRegistry::new();
        let body = reg.add_body();
        let edge = reg.add_entity(body, EntityKind::Edge).unwrap();
        let face_handle = brep.faces()[0];
        let bad = BTreeMap::from([(edge.entity, face_handle)]);
        assert!(!reg.set_body_geometry(body, brep.clone(), bad, BTreeMap::new(), BTreeMap::new()));
        assert!(!reg.set_body_geometry(
            99,
            brep.clone(),
            BTreeMap::new(),
            BTreeMap::new(),
            BTreeMap::new()
        ));
        let face = reg.add_entity(body, EntityKind::Face).unwrap();
        let good = BTreeMap::from([(face.entity, face_handle)]);
        assert!(reg.set_body_geometry(body, brep, good, BTreeMap::new(), BTreeMap::new()));
        assert_eq!(
            reg.geometry(body).unwrap().face_entity(face_handle),
            Some(face.entity)
        );
    }
}
