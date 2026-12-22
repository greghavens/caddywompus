//! `ConstructionSnapPoint`: a transient snap location on a host entity.
//!
//! A snap point is never stored itself. A construction input that takes one stores its
//! host entity, its optional reference entity, its point and its type, and a parametric
//! feature re-derives a default point from the host on every recompute.

use super::compute::Geo;
use super::entity::{ConstructionEntity, ConstructionKind, SnapPointType};
use super::geometry::{SurfaceGeometry, SurfaceKind, p3, v3};
use super::record::snap_default_point;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};

const METHOD: &str = "ConstructionSnapPoint.create";

/// The distance within which a point counts as being on a surface or an axis (cm).
const ON_TOLERANCE: f64 = 1e-6;

/// A snap point (`ConstructionSnapPoint`).
#[derive(Clone, Debug, PartialEq)]
pub struct ConstructionSnapPoint {
    pub(crate) design: u64,
    pub(crate) entity: ConstructionEntity,
    pub(crate) reference: Option<ConstructionEntity>,
    pub(crate) point: [f64; 3],
    pub(crate) explicit: bool,
    pub(crate) snap_type: SnapPointType,
}

impl ConstructionSnapPoint {
    /// `entity`: the host.
    #[must_use]
    pub const fn entity(&self) -> &ConstructionEntity {
        &self.entity
    }

    /// `referenceEntity`.
    #[must_use]
    pub const fn reference_entity(&self) -> Option<&ConstructionEntity> {
        self.reference.as_ref()
    }

    /// `point`.
    #[must_use]
    pub const fn point(&self) -> [f64; 3] {
        self.point
    }

    /// `snapPointType`.
    #[must_use]
    pub const fn snap_point_type(&self) -> SnapPointType {
        self.snap_type
    }
}

fn fail<T>(text: &str) -> DesignResult<T> {
    Err(DesignError::bad_call(super::messages::snap(METHOD, text)))
}

/// Whether an entity is one of the eight snap hosts.
fn is_host(e: &ConstructionEntity) -> bool {
    matches!(
        e,
        ConstructionEntity::Edge(_)
            | ConstructionEntity::Face(_)
            | ConstructionEntity::Vertex(_)
            | ConstructionEntity::SketchPoint(_)
            | ConstructionEntity::SketchCurve(_)
            | ConstructionEntity::Construction(_)
    )
}

impl Design {
    /// `ConstructionSnapPoint.create`.
    ///
    /// # Errors
    /// Code 3 with a message that starts with the method name: a missing or unsupported
    /// host, a host of the wrong kind for the snap type, a point that is not finite, no
    /// point where none can be derived, a default snap at an ordinary place on a curved
    /// face, or a tangent point that does not lie on the face.
    pub fn create_snap_point(
        &self,
        entity: Option<&ConstructionEntity>,
        reference: Option<&ConstructionEntity>,
        point: Option<[f64; 3]>,
        snap_type: SnapPointType,
    ) -> DesignResult<ConstructionSnapPoint> {
        api(|| {
            let Some(entity) = entity else {
                return fail(
                    "the entity argument is null; give a BRepEdge, BRepFace, BRepVertex, SketchPoint, SketchCurve, ConstructionPoint, ConstructionAxis or ConstructionPlane",
                );
            };
            if !is_host(entity) || self.check_handle(entity, "entity").is_err() {
                return fail(
                    "the entity must be a BRepEdge, BRepFace, BRepVertex, SketchPoint, SketchCurve, ConstructionPoint, ConstructionAxis or ConstructionPlane",
                );
            }
            if let Some(r) = reference {
                self.check_handle(r, "referenceEntity").map_err(|_| {
                    DesignError::bad_call(super::messages::snap(
                        METHOD,
                        "the reference entity is not valid",
                    ))
                })?;
            }
            check_type(entity, snap_type)?;
            if let Some(p) = point
                && !super::geometry::finite(p)
            {
                return fail("the point coordinates must be finite (no NaN or infinity)");
            }
            let host = self.snap_host_geometry(entity)?;
            let resolved = match point {
                Some(p) => {
                    check_explicit(&host, snap_type, p)?;
                    p
                }
                None => default_point(&host, entity, snap_type)?,
            };
            Ok(ConstructionSnapPoint {
                design: self.state.uid,
                entity: entity.clone(),
                reference: reference.cloned(),
                point: resolved,
                explicit: point.is_some(),
                snap_type,
            })
        })
    }

    /// The geometry of a snap host, in its own component's space.
    fn snap_host_geometry(&self, e: &ConstructionEntity) -> DesignResult<Geo> {
        let spec = self.ref_spec(e)?;
        self.state.resolve_ref(&spec, None).ok_or_else(|| {
            DesignError::bad_call(super::messages::snap(
                METHOD,
                "the geometry of the entity could not be read",
            ))
        })
    }
}

/// The host kind each snap type needs.
fn check_type(e: &ConstructionEntity, t: SnapPointType) -> DesignResult<()> {
    let face = |kind: Option<SurfaceKind>, what: &str| -> DesignResult<()> {
        let ConstructionEntity::Face(f) = e else {
            return fail(&format!(
                "the entity must be a BRepFace for the {what} snap type"
            ));
        };
        if let Some(k) = kind
            && !(f.surface.kind() == k
                || (k == SurfaceKind::Cylinder && f.surface.kind() == SurfaceKind::Cone))
        {
            let shape = match k {
                SurfaceKind::Cylinder => "cylindrical or conical",
                SurfaceKind::Sphere => "spherical",
                SurfaceKind::Torus => "toroidal",
                _ => "a spline",
            };
            return fail(&format!(
                "the face must be {shape} for the {what} snap type"
            ));
        }
        Ok(())
    };
    match t {
        SnapPointType::Default => Ok(()),
        SnapPointType::EdgeMid | SnapPointType::EdgeStart | SnapPointType::EdgeEnd => {
            if matches!(e, ConstructionEntity::Edge(_)) {
                Ok(())
            } else {
                fail("the entity must be a BRepEdge for the edge snap types")
            }
        }
        SnapPointType::ArcCenter => match e {
            ConstructionEntity::Edge(edge) if edge.curve.is_conic() => Ok(()),
            ConstructionEntity::Edge(_) => {
                fail("the edge must be circular or elliptical for the arc centre snap type")
            }
            _ => fail("the entity must be a BRepEdge for the arc centre snap type"),
        },
        SnapPointType::FaceCenter => face(None, "face centre"),
        SnapPointType::TangentOnCylinderOrCone => {
            face(Some(SurfaceKind::Cylinder), "cylinder or cone tangent")
        }
        SnapPointType::TangentOnSphere => face(Some(SurfaceKind::Sphere), "sphere tangent"),
        SnapPointType::TangentOnTorus => face(Some(SurfaceKind::Torus), "torus tangent"),
        SnapPointType::TangentOnSpline => face(Some(SurfaceKind::Nurbs), "spline tangent"),
    }
}

/// The point a snap derives from its host when none is given.
fn default_point(host: &Geo, e: &ConstructionEntity, t: SnapPointType) -> DesignResult<[f64; 3]> {
    if t.is_tangent() {
        return fail(
            "the tangent snap types need a point: the snap lies at an arbitrary place on the face surface",
        );
    }
    let derived = match (t, e) {
        (
            SnapPointType::Default,
            ConstructionEntity::Vertex(_) | ConstructionEntity::SketchPoint(_),
        ) => snap_default_point(host, t),
        (SnapPointType::Default, ConstructionEntity::Construction(k))
            if k.kind == ConstructionKind::Point =>
        {
            snap_default_point(host, t)
        }
        (SnapPointType::Default, _) => None,
        _ => snap_default_point(host, t),
    };
    match derived {
        Some(p) => Ok(p),
        None => match (t, host) {
            (SnapPointType::EdgeStart, Geo::Curve(_)) => fail("the edge has no start point"),
            (SnapPointType::EdgeEnd, Geo::Curve(_)) => fail("the edge has no end point"),
            (SnapPointType::EdgeMid, Geo::Curve(_)) => {
                fail("the edge needs a start and an end point for its midpoint")
            }
            (SnapPointType::FaceCenter, _) => fail("the centre of the face could not be computed"),
            _ => fail("no default point can be derived from the entity; give a point"),
        },
    }
}

/// Checks an explicit point: a default snap on a curved face only at its special places,
/// a tangent snap only on the face surface.
fn check_explicit(host: &Geo, t: SnapPointType, p: [f64; 3]) -> DesignResult<()> {
    let Geo::Face { surface, .. } = host else {
        return Ok(());
    };
    match t {
        SnapPointType::Default => match surface {
            SurfaceGeometry::Plane(_) => Ok(()),
            SurfaceGeometry::Torus { center, .. } => {
                if p3(p).distance_to(p3(*center)) <= ON_TOLERANCE {
                    Ok(())
                } else {
                    fail(
                        "a default snap on a torus is only allowed at its centre; use the torus tangent snap type",
                    )
                }
            }
            SurfaceGeometry::Sphere { center, .. } => {
                if p3(p).distance_to(p3(*center)) <= ON_TOLERANCE {
                    Ok(())
                } else {
                    fail(
                        "a default snap on a sphere is only allowed at its centre; use the sphere tangent snap type",
                    )
                }
            }
            SurfaceGeometry::Cylinder { .. } | SurfaceGeometry::Cone { .. } => {
                let on_axis = surface
                    .axis()
                    .is_some_and(|a| a.distance_to(p) <= ON_TOLERANCE);
                if on_axis {
                    Ok(())
                } else if surface.kind() == SurfaceKind::Cylinder {
                    fail(
                        "a default snap on a cylinder is only allowed on its axis; use the cylinder or cone tangent snap type",
                    )
                } else {
                    fail(
                        "a default snap on a cone is only allowed on its axis; use the cylinder or cone tangent snap type",
                    )
                }
            }
            SurfaceGeometry::Nurbs { .. } => fail(
                "a default snap is not supported on a spline face; use the spline tangent snap type",
            ),
        },
        _ if t.is_tangent() => {
            let on = surface
                .closest_point(p)
                .is_some_and(|(q, _)| (v3(q) - v3(p)).length().is_finite());
            if on {
                Ok(())
            } else {
                let kind = match surface.kind() {
                    SurfaceKind::Cylinder | SurfaceKind::Cone => "cylindrical or conical",
                    SurfaceKind::Sphere => "spherical",
                    SurfaceKind::Torus => "toroidal",
                    _ => "spline",
                };
                fail(&format!(
                    "the point could not be projected onto the {kind} face; give a point on the face surface"
                ))
            }
        }
        _ => Ok(()),
    }
}
