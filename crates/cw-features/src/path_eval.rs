//! `path_eval.rs`: the model-space geometry of path entities, shared by the
//! computes that read paths and boundaries.

use cw_geom::Curve3D;

use crate::component::Component;
use crate::loft::PathEntity;

/// The model-space curve of a path entity: a sketch curve's registered
/// geometry, an edge's curve, or the path-geometry registry's curve.
pub(crate) fn entity_curve(comp: &Component, entity: &PathEntity) -> Option<Curve3D> {
    match entity {
        PathEntity::SketchCurve(id) => comp
            .sketch_curve_geometry(*id)
            .cloned()
            .or_else(|| crate::paths::registered_curve(entity)),
        PathEntity::BRepEdge(edge) => comp
            .edge_owner(*edge)
            .and_then(|(_, body)| body.edge(*edge).and_then(|e| e.curve.clone()))
            .or_else(|| crate::paths::registered_curve(entity)),
    }
}
