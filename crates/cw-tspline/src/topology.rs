//! The cage topology objects of §4.2-§4.6: `TSplineFace`, `TSplineEdge`,
//! `TSplineVertex` and `TSplineGrip`, and their collections.
//!
//! Each object is a read handle on one entity of a [`TsplineBody`], either
//! native or seen through an occurrence (an assembly-context proxy, §2). The
//! handle is resolved on every read: an entity that no longer exists (after
//! an edit removed it) gives the neutral value (`None`, empty, `false`).
//!
//! **Proxies.** A proxy reports its geometry in the occurrence's space: cage
//! and limit points, edge curves and face patches are mapped through the
//! occurrence transform, and a bounding box maps all eight corners of the
//! body-space box and bounds the results (as the body's own box does, §4.1).
//! Topology queries return handles in the same context. `nativeObject` is
//! `None` on a native handle and `createForAssemblyContext` is `None` on a
//! proxy or for an occurrence the design does not have.
//!
//! **Edits.** `move`, `transform`, `isCreased` and `isLinked` change the body,
//! so they run on the body through the handle's [`Entity`]
//! ([`TsplineBody::transform_entity`], [`TsplineBody::move_entity`],
//! [`TsplineBody::set_edge_is_creased`], [`TsplineBody::set_grip_is_linked`]).
//!
//! **Collections** (§2, §4.6): `item(index)` is 0-based and `None` out of
//! range; `count()` is the number of live entities. Items come in the cage's
//! own order, which is stable while the body is unchanged; any edit can
//! re-index.

use cw_math::{Matrix4, Point3};
use cw_nurbs::{NurbsCurve3, NurbsSurface};

use crate::body::TsplineBody;
use crate::cage::{CageBox, CageEdgeId, CageFaceId, CageGripId, CageVertexId};
use crate::design::OccurrenceId;
use crate::manager::{Entity, EntityTarget};

/// The members every topology object shares: the parent body, the entity
/// handle and the proxy trio of §2.
macro_rules! proxy_members {
    ($ty:ident, $id:ty, $target:ident) => {
        impl<'a> $ty<'a> {
            /// The body the entity belongs to (`parentBody`).
            #[must_use]
            pub const fn parent_body(&self) -> &'a TsplineBody {
                self.body
            }

            /// The entity id inside the body's cage.
            #[must_use]
            pub const fn id(&self) -> $id {
                self.id
            }

            /// The entity handle, for the body's edit paths and the manager.
            #[must_use]
            pub const fn entity(&self) -> Entity {
                Entity {
                    target: EntityTarget::$target(self.id),
                    occurrence: self.occurrence,
                }
            }

            /// Whether the entity still exists in the body.
            #[must_use]
            pub fn is_valid(&self) -> bool {
                self.raw().is_some()
            }

            /// The occurrence the entity is seen through (`assemblyContext`),
            /// `None` on a native handle.
            #[must_use]
            pub const fn assembly_context(&self) -> Option<OccurrenceId> {
                self.occurrence
            }

            /// The native handle of a proxy (`nativeObject`); `None` when the
            /// handle already is native.
            #[must_use]
            pub fn native_object(&self) -> Option<Self> {
                self.occurrence.map(|_| Self {
                    occurrence: None,
                    ..*self
                })
            }

            /// A proxy of this entity seen through an occurrence
            /// (`createForAssemblyContext`). `None` when called on a proxy or
            /// for an occurrence the design does not have.
            #[must_use]
            pub fn create_for_assembly_context(&self, occurrence: OccurrenceId) -> Option<Self> {
                if self.occurrence.is_some() || self.body.occurrence_matrix(occurrence).is_err() {
                    return None;
                }
                Some(Self {
                    occurrence: Some(occurrence),
                    ..*self
                })
            }
        }
    };
}

/// A cage face (§4.2 `TSplineFace`).
#[derive(Clone, Copy, Debug)]
pub struct TsplineFace<'a> {
    body: &'a TsplineBody,
    id: CageFaceId,
    occurrence: Option<OccurrenceId>,
}

/// A cage edge (§4.3 `TSplineEdge`).
#[derive(Clone, Copy, Debug)]
pub struct TsplineEdge<'a> {
    body: &'a TsplineBody,
    id: CageEdgeId,
    occurrence: Option<OccurrenceId>,
}

/// A cage vertex (§4.4 `TSplineVertex`).
#[derive(Clone, Copy, Debug)]
pub struct TsplineVertex<'a> {
    body: &'a TsplineBody,
    id: CageVertexId,
    occurrence: Option<OccurrenceId>,
}

/// A cage grip (§4.5 `TSplineGrip`).
#[derive(Clone, Copy, Debug)]
pub struct TsplineGrip<'a> {
    body: &'a TsplineBody,
    id: CageGripId,
    occurrence: Option<OccurrenceId>,
}

proxy_members!(TsplineFace, CageFaceId, Face);
proxy_members!(TsplineEdge, CageEdgeId, Edge);
proxy_members!(TsplineVertex, CageVertexId, Vertex);
proxy_members!(TsplineGrip, CageGripId, Grip);

/// The occurrence transform of a handle's context: the identity for a native
/// handle, `None` for an occurrence the design no longer has.
fn context_matrix(body: &TsplineBody, occurrence: Option<OccurrenceId>) -> Option<Matrix4> {
    match occurrence {
        None => Some(Matrix4::IDENTITY),
        Some(o) => body.occurrence_matrix(o).ok(),
    }
}

/// A body-space point in the handle's context.
fn point_in(body: &TsplineBody, occurrence: Option<OccurrenceId>, p: Point3) -> Option<Point3> {
    Some(context_matrix(body, occurrence)?.transform_point(p))
}

/// A body-space box in the handle's context: all eight corners mapped.
fn box_in(body: &TsplineBody, occurrence: Option<OccurrenceId>, b: CageBox) -> Option<CageBox> {
    match occurrence {
        None => Some(b),
        Some(_) => Some(b.transformed(&context_matrix(body, occurrence)?)),
    }
}

impl<'a> TsplineFace<'a> {
    fn raw(&self) -> Option<&'a crate::cage::CageFace> {
        self.body.face(self.id)
    }

    fn edge(&self, id: CageEdgeId) -> TsplineEdge<'a> {
        TsplineEdge {
            body: self.body,
            id,
            occurrence: self.occurrence,
        }
    }

    fn vertex(&self, id: CageVertexId) -> TsplineVertex<'a> {
        TsplineVertex {
            body: self.body,
            id,
            occurrence: self.occurrence,
        }
    }

    /// The edges bounding the face, in loop order (`edges`).
    #[must_use]
    pub fn edges(&self) -> Vec<TsplineEdge<'a>> {
        self.raw()
            .map(|f| f.edges().into_iter().map(|e| self.edge(e)).collect())
            .unwrap_or_default()
    }

    /// The corner vertices, in loop order (`vertices`).
    #[must_use]
    pub fn vertices(&self) -> Vec<TsplineVertex<'a>> {
        self.raw()
            .map(|f| f.vertices().into_iter().map(|v| self.vertex(v)).collect())
            .unwrap_or_default()
    }

    /// The number of sides (`sideCount`); 0 for a face that no longer exists.
    #[must_use]
    pub fn side_count(&self) -> usize {
        self.raw().map_or(0, crate::cage::CageFace::side_count)
    }

    /// The bounding box of the face's cage vertices (`boundingBox`).
    #[must_use]
    pub fn bounding_box(&self) -> Option<CageBox> {
        let b = self.body.entity_bounding_box(EntityTarget::Face(self.id))?;
        box_in(self.body, self.occurrence, b)
    }

    /// The patches of the face's region of the limit surface (`patches`).
    #[must_use]
    pub fn patches(&self) -> Vec<NurbsSurface> {
        let Some(mut patches) = self.body.face_patches(self.id) else {
            return Vec::new();
        };
        if self.occurrence.is_some() {
            let Some(m) = context_matrix(self.body, self.occurrence) else {
                return Vec::new();
            };
            for patch in &mut patches {
                if patch.transform_by(&m).is_err() {
                    return Vec::new();
                }
            }
        }
        patches
    }
}

impl<'a> TsplineEdge<'a> {
    fn raw(&self) -> Option<&'a crate::cage::CageEdge> {
        self.body.edge(self.id)
    }

    fn vertex(&self, id: CageVertexId) -> TsplineVertex<'a> {
        TsplineVertex {
            body: self.body,
            id,
            occurrence: self.occurrence,
        }
    }

    /// The vertex at the low parameter end (`startVertex`).
    #[must_use]
    pub fn start_vertex(&self) -> Option<TsplineVertex<'a>> {
        self.raw().map(|e| self.vertex(e.start()))
    }

    /// The vertex at the high parameter end (`endVertex`).
    #[must_use]
    pub fn end_vertex(&self) -> Option<TsplineVertex<'a>> {
        self.raw().map(|e| self.vertex(e.end()))
    }

    /// The adjacent faces: one on a boundary, two in the interior (`faces`).
    #[must_use]
    pub fn faces(&self) -> Vec<TsplineFace<'a>> {
        self.raw()
            .map(|e| {
                e.faces()
                    .into_iter()
                    .map(|id| TsplineFace {
                        body: self.body,
                        id,
                        occurrence: self.occurrence,
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// Whether the edge is collapsed geometry, such as a pole (`isDegenerate`).
    #[must_use]
    pub fn is_degenerate(&self) -> bool {
        self.raw().is_some() && self.body.cage().is_degenerate(self.id)
    }

    /// The crease flag (`isCreased`); set it with
    /// [`TsplineBody::set_edge_is_creased`].
    #[must_use]
    pub fn is_creased(&self) -> bool {
        self.raw().is_some_and(crate::cage::CageEdge::is_creased)
    }

    /// The edge's curve on the limit surface, from the start vertex to the
    /// end vertex (`smoothGeometry`).
    #[must_use]
    pub fn smooth_geometry(&self) -> Option<NurbsCurve3> {
        let mut curve = self.body.edge_smooth_geometry(self.id)?;
        if self.occurrence.is_some() {
            curve
                .transform_by(&context_matrix(self.body, self.occurrence)?)
                .ok()?;
        }
        Some(curve)
    }

    /// The bounding box of the edge's two cage vertices (`boundingBox`).
    #[must_use]
    pub fn bounding_box(&self) -> Option<CageBox> {
        let b = self.body.entity_bounding_box(EntityTarget::Edge(self.id))?;
        box_in(self.body, self.occurrence, b)
    }
}

impl<'a> TsplineVertex<'a> {
    fn raw(&self) -> Option<&'a crate::cage::CageVertex> {
        self.body.vertex(self.id)
    }

    /// The faces that use an edge incident to the vertex (`faces`).
    #[must_use]
    pub fn faces(&self) -> Vec<TsplineFace<'a>> {
        if self.raw().is_none() {
            return Vec::new();
        }
        self.body
            .cage()
            .vertex_faces(self.id)
            .into_iter()
            .map(|id| TsplineFace {
                body: self.body,
                id,
                occurrence: self.occurrence,
            })
            .collect()
    }

    /// The incident edges (`edges`).
    #[must_use]
    pub fn edges(&self) -> Vec<TsplineEdge<'a>> {
        self.raw()
            .map(|v| {
                v.edges()
                    .into_iter()
                    .map(|id| TsplineEdge {
                        body: self.body,
                        id,
                        occurrence: self.occurrence,
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The grips owned by the vertex: its position grip, then the tangency
    /// handles (`grips`).
    #[must_use]
    pub fn grips(&self) -> Vec<TsplineGrip<'a>> {
        self.raw()
            .map(|v| {
                v.grips()
                    .into_iter()
                    .map(|id| TsplineGrip {
                        body: self.body,
                        id,
                        occurrence: self.occurrence,
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The cage (control point) position (`geometry`).
    #[must_use]
    pub fn geometry(&self) -> Option<Point3> {
        point_in(self.body, self.occurrence, self.raw()?.position())
    }

    /// Where the vertex lands on the limit surface (`smoothGeometry`).
    #[must_use]
    pub fn smooth_geometry(&self) -> Option<Point3> {
        let p = self.body.vertex_smooth_geometry(self.id)?;
        point_in(self.body, self.occurrence, p)
    }

    /// The bounding box of the vertex position (`boundingBox`).
    #[must_use]
    pub fn bounding_box(&self) -> Option<CageBox> {
        let b = self
            .body
            .entity_bounding_box(EntityTarget::Vertex(self.id))?;
        box_in(self.body, self.occurrence, b)
    }
}

impl<'a> TsplineGrip<'a> {
    fn raw(&self) -> Option<&'a crate::cage::CageGrip> {
        self.body.grip(self.id)
    }

    /// The grip position in the cage (`geometry`).
    #[must_use]
    pub fn geometry(&self) -> Option<Point3> {
        point_in(self.body, self.occurrence, self.raw()?.position())
    }

    /// The vertex that owns the grip (`parentVertex`).
    #[must_use]
    pub fn parent_vertex(&self) -> Option<TsplineVertex<'a>> {
        self.raw().map(|g| TsplineVertex {
            body: self.body,
            id: g.vertex(),
            occurrence: self.occurrence,
        })
    }

    /// Whether the grip is a tangency handle (`isTangency`).
    #[must_use]
    pub fn is_tangency(&self) -> bool {
        self.raw().is_some_and(crate::cage::CageGrip::is_tangency)
    }

    /// Whether the grip is linked to adjacent grips (`isLinked`); set it with
    /// [`TsplineBody::set_grip_is_linked`].
    #[must_use]
    pub fn is_linked(&self) -> bool {
        self.raw().is_some_and(crate::cage::CageGrip::is_linked)
    }
}

/// A collection of a body's cage entities (§4.6), native or seen through an
/// occurrence.
macro_rules! collection {
    ($name:ident, $item:ident, $iter:ident, $doc:literal) => {
        #[doc = $doc]
        #[derive(Clone, Copy, Debug)]
        pub struct $name<'a> {
            body: &'a TsplineBody,
            occurrence: Option<OccurrenceId>,
        }

        impl<'a> $name<'a> {
            /// The number of entities (`count`).
            #[must_use]
            pub fn count(&self) -> usize {
                self.body.cage().$iter().count()
            }

            /// The entity at a 0-based index (`item`); `None` out of range.
            #[must_use]
            pub fn item(&self, index: usize) -> Option<$item<'a>> {
                self.body.cage().$iter().nth(index).map(|e| $item {
                    body: self.body,
                    id: e.id(),
                    occurrence: self.occurrence,
                })
            }

            /// Every entity, `item(0)` to `item(count() - 1)` (`copyTo`).
            #[must_use]
            pub fn to_vec(&self) -> Vec<$item<'a>> {
                self.body
                    .cage()
                    .$iter()
                    .map(|e| $item {
                        body: self.body,
                        id: e.id(),
                        occurrence: self.occurrence,
                    })
                    .collect()
            }
        }
    };
}

collection!(TsplineFaces, TsplineFace, faces, "`TSplineFaces` (§4.6).");
collection!(TsplineEdges, TsplineEdge, edges, "`TSplineEdges` (§4.6).");
collection!(
    TsplineVertices,
    TsplineVertex,
    vertices,
    "`TSplineVertices` (§4.6)."
);
collection!(TsplineGrips, TsplineGrip, grips, "`TSplineGrips` (§4.6).");

impl TsplineBody {
    /// The cage faces (§4.1 `faces`).
    #[must_use]
    pub fn faces(&self) -> TsplineFaces<'_> {
        TsplineFaces {
            body: self,
            occurrence: None,
        }
    }

    /// The cage edges (§4.1 `edges`).
    #[must_use]
    pub fn edges(&self) -> TsplineEdges<'_> {
        TsplineEdges {
            body: self,
            occurrence: None,
        }
    }

    /// The cage vertices (§4.1 `vertices`).
    #[must_use]
    pub fn vertices(&self) -> TsplineVertices<'_> {
        TsplineVertices {
            body: self,
            occurrence: None,
        }
    }

    /// The cage grips (§4.1 `grips`).
    #[must_use]
    pub fn grips(&self) -> TsplineGrips<'_> {
        TsplineGrips {
            body: self,
            occurrence: None,
        }
    }

    /// The cage faces of the body seen through an occurrence (the faces of
    /// a body proxy); `None` for an occurrence the design does not have.
    #[must_use]
    pub fn faces_in(&self, occurrence: OccurrenceId) -> Option<TsplineFaces<'_>> {
        self.occurrence_matrix(occurrence).ok()?;
        Some(TsplineFaces {
            body: self,
            occurrence: Some(occurrence),
        })
    }

    /// The cage edges of the body seen through an occurrence.
    #[must_use]
    pub fn edges_in(&self, occurrence: OccurrenceId) -> Option<TsplineEdges<'_>> {
        self.occurrence_matrix(occurrence).ok()?;
        Some(TsplineEdges {
            body: self,
            occurrence: Some(occurrence),
        })
    }

    /// The cage vertices of the body seen through an occurrence.
    #[must_use]
    pub fn vertices_in(&self, occurrence: OccurrenceId) -> Option<TsplineVertices<'_>> {
        self.occurrence_matrix(occurrence).ok()?;
        Some(TsplineVertices {
            body: self,
            occurrence: Some(occurrence),
        })
    }

    /// The cage grips of the body seen through an occurrence.
    #[must_use]
    pub fn grips_in(&self, occurrence: OccurrenceId) -> Option<TsplineGrips<'_>> {
        self.occurrence_matrix(occurrence).ok()?;
        Some(TsplineGrips {
            body: self,
            occurrence: Some(occurrence),
        })
    }
}
