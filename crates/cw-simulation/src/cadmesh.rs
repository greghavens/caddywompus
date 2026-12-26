//! Mesh inputs built from the registered CAD body and its tracked entities.

use crate::edgemesh::{EdgeMeshParams, discretise_edge, edge_length, fillet_deviation_limit};
use crate::reference::{BodyGeometry, BodyTessellation};
use crate::tetmesh::{MAX_LATTICE_NODES, MeshError};
use cw_brep::facet::face::{FaceSettings, facet_body};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};

pub(crate) fn tessellate(
    geometry: &BodyGeometry,
    p: &EdgeMeshParams,
) -> Result<BodyTessellation, MeshError> {
    if !p.size.is_finite() || p.size <= 0. {
        return Err(MeshError::BadInput);
    }
    let body = &geometry.brep;
    let bounds = body.bounding_box();
    let mut spans = (bounds.max - bounds.min).as_array();
    spans.sort_by(f64::total_cmp);
    if (spans[2] / p.size) * (spans[1] / p.size).max(1.) > MAX_LATTICE_NODES as f64 {
        return Err(MeshError::TooManyNodes);
    }
    let mut out = BodyTessellation::default();
    for (&entity, &vertex) in &geometry.vertices {
        let v = body.vertex(vertex).ok_or(MeshError::BadInput)?;
        out.vertices.insert(entity, v.point.as_array());
    }
    for (&entity, &id) in &geometry.edges {
        let edge = body.edge(id).ok_or(MeshError::BadInput)?;
        let Some(curve) = &edge.curve else { continue };
        let range = edge.parameter_range().ok_or(MeshError::BadInput)?;
        let length = edge_length(curve, range.start, range.end).map_err(|_| MeshError::BadInput)?;
        if !length.is_finite() || range.start == range.end {
            return Err(MeshError::BadInput);
        }
        if length / p.size > MAX_LATTICE_NODES as f64 {
            return Err(MeshError::TooManyNodes);
        }
        let topo = body.topology();
        let mut surfaces = Vec::<&dyn SurfaceEvaluator>::new();
        let mut torus = Vec::new();
        for face in topo.edge_faces(id) {
            let surface = &topo.face(face).ok_or(MeshError::BadInput)?.surface;
            surfaces.push(surface);
            torus.push(matches!(surface, cw_geom::Surface::Torus(_)));
        }
        let ts = discretise_edge(curve, range.start, range.end, p, 0, |ts| {
            fillet_deviation_limit(curve, p.size, ts, &surfaces, &torus)
        })
        .map_err(|_| MeshError::BadInput)?;
        let mut points = ts
            .into_iter()
            .map(|t| {
                curve
                    .point_at(t)
                    .map(|q| q.as_array())
                    .map_err(|_| MeshError::BadInput)
            })
            .collect::<Result<Vec<_>, _>>()?;
        if edge.reversed {
            points.reverse();
        }
        out.edges.insert(entity, points);
    }
    let settings = FaceSettings {
        surface_tol: p.size * p.min_size_fraction * 0.25,
        normal_tol: p.max_turn_deg,
        max_edge_length: p.size,
        grid_aspect_ratio: 0.,
    };
    let meshes = facet_body(body, &settings).map_err(|_| MeshError::BadInput)?;
    for (face, mesh) in body.faces().into_iter().zip(meshes) {
        let tag = out.faces.len() as u32;
        out.faces
            .push(geometry.face_entity(face).ok_or(MeshError::BadInput)?);
        let start = out.surface.vertices.len();
        out.surface
            .vertices
            .extend(mesh.positions.iter().map(|p| p.as_array()));
        for triangle in mesh.triangles {
            out.surface
                .triangles
                .push(triangle.map(|i| start + i as usize));
            out.surface.face_of.push(tag);
        }
    }
    if out.surface.triangles.is_empty() {
        return Err(MeshError::BadInput);
    }
    Ok(out)
}
