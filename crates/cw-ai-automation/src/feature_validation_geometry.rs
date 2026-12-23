//! The geometry helpers of the feature validation library (§11.3), which the
//! recognised features use to measure themselves. They sit beside the recogniser's
//! own helpers and keep their own rules.

use crate::recognition_geometry::{
    EQUAL_POINT, EQUAL_VECTOR, Kernel, V3, dot, essentially_zero, is_parallel_to, length,
    normalize, points_equal, scale, sub,
};

/// The surface type of a face: 0 plane, 1 cylinder, 2 elliptical cylinder, 3 cone,
/// 4 elliptical cone, 5 torus, 6 sphere, 7 spline, 8 other.
#[must_use]
pub fn surface_type(k: &dyn Kernel, face: usize) -> i32 {
    if k.is_face_planar(face) {
        0
    } else if k.is_face_cylindrical(face) {
        1
    } else if k.is_face_elliptical_cylindrical(face) {
        2
    } else if k.is_face_strongly_conical(face) {
        3
    } else if k.is_face_strongly_elliptical_conical(face) {
        4
    } else if k.is_face_spherical(face) {
        6
    } else if k.is_face_toroidal(face) {
        5
    } else if k.is_face_spline(face) {
        7
    } else {
        8
    }
}

/// The curve type of an edge: 0 closed line, 1 open line, 2 full circle, 3 circular
/// arc, 4 full ellipse, 5 elliptical arc, 6 intersection curve, 7 other.
#[must_use]
pub fn curve_type(k: &dyn Kernel, edge: usize) -> i32 {
    let open = i32::from(!k.is_edge_closed_curve(edge));
    if k.is_edge_linear(edge) {
        open
    } else if k.is_edge_circular(edge) {
        open + 2
    } else if k.is_edge_elliptical(edge) {
        open + 4
    } else if k.is_edge_intcurve(edge) {
        6
    } else {
        7
    }
}

/// `biparallel`: both vectors non-zero and parallel within the vector tolerance `tol`.
#[must_use]
pub fn biparallel(a: V3, b: V3, tol: f64) -> bool {
    !essentially_zero(length(a)) && !essentially_zero(length(b)) && is_parallel_to(a, b, tol)
}

/// `getCircularEdgeDefinition`: the centre, normal and radius of a circular edge.
#[must_use]
pub fn circular_edge_definition(k: &dyn Kernel, edge: usize) -> Option<(V3, V3, f64)> {
    if !k.is_edge_circular(edge) {
        return None;
    }
    let p = k.ellipse_parameters(edge);
    Some((p.centre, p.normal, length(p.major_axis)))
}

/// `getConeBasePointAndAxis`: the base point and axis of a cylinder or cone.
#[must_use]
pub fn cone_base_point_and_axis(k: &dyn Kernel, face: usize) -> Option<(V3, V3)> {
    k.cone_info(face).map(|c| (c.base, c.axis))
}

/// `getCylinderRadius`: the base radius of a cylinder or cone.
#[must_use]
pub fn cylinder_radius(k: &dyn Kernel, face: usize) -> Option<f64> {
    k.cone_info(face).map(|c| length(c.major_axis))
}

/// `getConeHalfAngle`: the half angle of a cone, from the sine of its half angle.
#[must_use]
pub fn cone_half_angle(k: &dyn Kernel, face: usize) -> Option<f64> {
    k.cone_info(face).map(|c| c.sine.asin())
}

/// `getProjectPointOnLine`: the projection of `point` onto the line through `origin`
/// along `direction`.
#[must_use]
pub fn project_point_on_line(point: V3, origin: V3, direction: V3) -> V3 {
    if points_equal(point, origin, EQUAL_POINT) {
        return origin;
    }
    let v = sub(point, origin);
    let dist = length(v);
    let u = normalize(v);
    let c = dot(direction, u);
    let mut t = c.abs() * dist;
    if c <= 1e-6 {
        if c.abs() <= 1e-6 {
            return origin;
        }
        t = -t;
    }
    [
        origin[0] + t * direction[0],
        origin[1] + t * direction[1],
        origin[2] + t * direction[2],
    ]
}

/// `getExtremePointsProjectToAxis`: the lowest and highest points of the faces' edges
/// along the axis through `origin` along `axis`, projected onto it.
#[must_use]
pub fn extreme_points_project_to_axis(
    k: &dyn Kernel,
    faces: &[usize],
    origin: V3,
    axis: V3,
) -> (V3, V3) {
    let mut low = [0.0; 3];
    let mut high = [0.0; 3];
    let mut first = true;
    for f in faces {
        for e in k.face_edges(*f) {
            let top = k.entity_extrema(e, axis);
            let bottom = k.entity_extrema(e, scale(axis, -1.0));
            let top = project_point_on_line(top, origin, axis);
            let bottom = project_point_on_line(bottom, origin, axis);
            if first {
                low = bottom;
                high = top;
                first = false;
            } else {
                if dot(sub(low, bottom), axis) > 1e-6 {
                    low = bottom;
                }
                if dot(sub(high, top), axis) < -1e-6 {
                    high = top;
                }
            }
        }
    }
    (low, high)
}

/// `isTwoConesCoAxis`: whether two cylinders or cones share their axis line.
#[must_use]
pub fn is_two_cones_co_axis(k: &dyn Kernel, a: usize, b: usize) -> bool {
    let (pa, da) = cone_base_point_and_axis(k, a).unwrap_or_default();
    let (pb, db) = cone_base_point_and_axis(k, b).unwrap_or_default();
    if points_equal(pa, pb, EQUAL_POINT) {
        is_parallel_to(da, db, EQUAL_VECTOR)
    } else {
        is_parallel_to(da, db, EQUAL_VECTOR) && is_parallel_to(sub(pa, pb), db, EQUAL_VECTOR)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn projection_keeps_the_side_of_the_point() {
        let o = [0.0, 0.0, 0.0];
        let z = [0.0, 0.0, 1.0];
        assert_eq!(
            project_point_on_line([1.0, 0.0, 2.0], o, z),
            [0.0, 0.0, 2.0]
        );
        assert_eq!(
            project_point_on_line([1.0, 0.0, -2.0], o, z),
            [0.0, 0.0, -2.0]
        );
        assert_eq!(project_point_on_line([1.0, 0.0, 0.0], o, z), o);
    }
}
