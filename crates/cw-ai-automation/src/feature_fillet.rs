//! The fillet feature of the validation library (§11.3): which faces can be fillet
//! faces.

use crate::feature_validation_geometry::{
    biparallel, circular_edge_definition, curve_type, surface_type,
};
use crate::recognition_geometry::Kernel;
use std::f64::consts::PI;

/// `isValidFace`: whether `face` can be a fillet face.
#[must_use]
pub fn is_valid_face(k: &dyn Kernel, face: usize) -> bool {
    is_valid_face_with_edges(k, face, &k.face_edges(face))
}

/// `isValidFace` over the face's edges.
#[must_use]
pub fn is_valid_face_with_edges(k: &dyn Kernel, face: usize, edges: &[usize]) -> bool {
    if k.is_face_spherical(face) {
        if edges.len() > 2 {
            let tangent_arcs = edges
                .iter()
                .filter(|e| curve_type(k, **e) == 3 && k.is_edge_tangent(**e))
                .count();
            return tangent_arcs > 2;
        }
        return false;
    }
    if k.is_face_toroidal(face) {
        let Some(torus) = k.torus_info(face) else {
            return false;
        };
        let mut along_axis = 0;
        for e in edges {
            let Some((_, normal, _)) = circular_edge_definition(k, *e) else {
                continue;
            };
            if biparallel(torus.axis, normal, 1e-6) {
                along_axis += 1;
            } else {
                match curve_type(k, *e) {
                    3 => {
                        if k.ellipse_arc_sweep_angle(*e) - PI >= 1e-6 {
                            return false;
                        }
                    }
                    2 => return false,
                    _ => {}
                }
            }
        }
        return along_axis > 1;
    }
    if k.is_face_cylindrical(face) {
        let mut tangent_lines = 0;
        for e in edges {
            match curve_type(k, *e) {
                7 | 2 => return false,
                3 => {
                    if k.ellipse_arc_sweep_angle(*e) - PI >= -1e-6 {
                        return false;
                    }
                }
                1 if k.is_edge_tangent(*e) => tangent_lines += 1,
                _ => {}
            }
        }
        return tangent_lines > 1;
    }
    if k.is_face_conical(face) {
        let mut tangent_lines = 0;
        for e in edges {
            match curve_type(k, *e) {
                7 => return false,
                1 => {
                    if k.is_edge_tangent(*e) {
                        tangent_lines += 1;
                    }
                }
                2 | 3 => {
                    let faces = k.edge_faces(*e);
                    if faces.len() != 2 {
                        return false;
                    }
                    let other = if faces[0] == face { faces[1] } else { faces[0] };
                    if surface_type(k, other) == 1 {
                        return false;
                    }
                }
                _ => {}
            }
        }
        return tangent_lines > 1;
    }
    k.is_face_spline(face) && is_valid_bspline_fillet(k, face)
}

/// `isValidBSplineFillet`: whether a spline face can be a fillet face.
#[must_use]
pub fn is_valid_bspline_fillet(k: &dyn Kernel, face: usize) -> bool {
    if surface_type(k, face) != 7 {
        return false;
    }
    let edges = k.face_edges(face);
    let mut tangent = 0;
    let mut arcs = 0;
    for e in &edges {
        let c = curve_type(k, *e);
        if k.is_edge_tangent(*e) {
            tangent += 1;
        }
        if c == 3 || c == 5 {
            if k.ellipse_arc_sweep_angle(*e) - PI >= 1e-6 {
                return false;
            }
            arcs += 1;
        }
    }
    if tangent < 2 {
        return false;
    }
    if arcs != 0 {
        return true;
    }
    let mut smooth = 0;
    for e in &edges {
        if curve_type(k, *e) != 6 {
            return false;
        }
        if !k.is_edge_concave(*e) && !k.is_edge_convex(*e) {
            smooth += 1;
        }
    }
    smooth > 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_testkit::{TEdge, TableKernel};

    #[test]
    fn a_cylinder_needs_two_tangent_lines_and_arcs_under_a_half_turn() {
        let mut k = TableKernel::default();
        let tangent = |k: &mut TableKernel| {
            k.edge(TEdge {
                curve: 0,
                tangent: true,
                ..TEdge::default()
            })
        };
        let a = tangent(&mut k);
        let b = tangent(&mut k);
        let arc = k.edge(TEdge {
            curve: 1,
            sweep: PI / 2.0,
            ..TEdge::default()
        });
        let f = k.face(1, &[a, b, arc]);
        assert!(is_valid_face(&k, f));
        k.edges[arc].sweep = PI;
        assert!(!is_valid_face(&k, f));
        k.edges[arc].sweep = PI / 2.0;
        k.edges[b].tangent = false;
        assert!(!is_valid_face(&k, f));
    }
}
