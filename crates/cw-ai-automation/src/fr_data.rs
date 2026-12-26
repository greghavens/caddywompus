//! The profile data objects of the validation library (§11.3): the geometry an
//! extrude profile runs along, captured from its edges, and the comparison that
//! decides whether one profile is another moved by a transform.

use crate::recognition_geometry::{
    Affine, EQUAL_POINT, EQUAL_VECTOR, Kernel, V3, curve_type, edge_middle_position,
    equivalent_double_values, length, normalize, points_equal, vectors_equal,
};

/// Data object kinds.
pub mod kinds {
    /// A line segment.
    pub const SEGMENT: i32 = 2;
    /// A full circle.
    pub const CIRCLE: i32 = 3;
    /// A circular arc.
    pub const ARC: i32 = 4;
    /// A full ellipse.
    pub const ELLIPSE: i32 = 5;
    /// An elliptical arc.
    pub const ELLIPTICAL_ARC: i32 = 6;
}

/// A profile data object: an edge the profile runs along and the geometry read
/// from it when it was made.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileData {
    /// The edge's curve type (1 open line, 2 full circle, 3 circular arc, 4 full
    /// ellipse, 5 elliptical arc).
    pub curve_type: i32,
    /// The edge the data was made from.
    pub edge: usize,
    /// The centre of a circle, arc or ellipse.
    pub centre: V3,
    /// The plane normal of a circle, arc or ellipse, as read.
    pub normal: V3,
    /// The major axis of an ellipse.
    pub major_axis: V3,
    /// The radius of a circle or arc.
    pub radius: f64,
    /// The radius ratio of an ellipse.
    pub ratio: f64,
    /// The start point of a segment or arc.
    pub start: V3,
    /// The end point of a segment or arc.
    pub end: V3,
    /// The middle point of a circular arc.
    pub mid: V3,
}

impl ProfileData {
    /// The data object kind.
    #[must_use]
    pub fn kind(&self) -> i32 {
        self.curve_type + 1
    }
}

/// `convertEdgeToFRData`: profile data for an edge whose curve is an open line, a
/// circle, a circular arc, an ellipse or an elliptical arc; none otherwise.
#[must_use]
pub fn convert_edge_to_data(k: &dyn Kernel, edge: usize) -> Option<ProfileData> {
    let t = curve_type(k, edge);
    if !(1..=5).contains(&t) {
        return None;
    }
    let mut d = ProfileData {
        curve_type: t,
        edge,
        centre: [0.0; 3],
        normal: [0.0; 3],
        major_axis: [0.0; 3],
        radius: 0.0,
        ratio: 0.0,
        start: [0.0; 3],
        end: [0.0; 3],
        mid: [0.0; 3],
    };
    if t == 1 || t == 3 || t == 5 {
        d.start = k.edge_start(edge);
        d.end = k.edge_end(edge);
    }
    if t >= 2 {
        let e = k.ellipse_parameters(edge);
        d.centre = e.centre;
        d.normal = e.normal;
        d.major_axis = e.major_axis;
        d.ratio = e.ratio;
        if t == 2 || t == 3 {
            d.radius = length(e.major_axis);
        }
    }
    if t == 3 {
        d.mid = edge_middle_position(k, edge);
    }
    Some(d)
}

/// Whether two point pairs are the same pair, in either order.
fn same_ends(a: (V3, V3), b: (V3, V3)) -> bool {
    (points_equal(b.0, a.0, EQUAL_POINT) && points_equal(b.1, a.1, EQUAL_POINT))
        || (points_equal(b.1, a.0, EQUAL_POINT) && points_equal(b.0, a.1, EQUAL_POINT))
}

/// `findFRDataObject`: whether `list` holds `object` moved by `m`. Segments match
/// on their ends in either order; arcs on their middle point and their ends in
/// either order; elliptical arcs on their centre or major axis and their ends in
/// either order. An object of any other kind is never found.
#[must_use]
pub fn find_data_object(list: &[ProfileData], object: &ProfileData, m: &Affine) -> bool {
    for x in list.iter().filter(|x| x.kind() == object.kind()) {
        match x.kind() {
            kinds::SEGMENT => {
                if same_ends(
                    (m.point(object.start), m.point(object.end)),
                    (x.start, x.end),
                ) {
                    return true;
                }
            }
            kinds::ARC => {
                if points_equal(x.mid, m.point(object.mid), EQUAL_POINT)
                    && same_ends(
                        (m.point(object.start), m.point(object.end)),
                        (x.start, x.end),
                    )
                {
                    return true;
                }
            }
            kinds::ELLIPTICAL_ARC => {
                let centre = points_equal(m.point(object.centre), x.centre, EQUAL_POINT);
                let axis = vectors_equal(m.vector(object.major_axis), x.major_axis, EQUAL_POINT);
                if (centre || axis)
                    && same_ends(
                        (m.point(object.start), m.point(object.end)),
                        (x.start, x.end),
                    )
                {
                    return true;
                }
            }
            _ => return false,
        }
    }
    false
}

/// `compareFRDataList`: whether profile `b` is profile `a` moved by `m`. A
/// one-object profile matches only a circle onto a circle (centre, normal and
/// radius) or an ellipse onto an ellipse (centre and major axis; the ratio is
/// compared with itself); a longer profile matches when every object of `a` is
/// found in `b`.
#[must_use]
pub fn compare_data_list(a: &[ProfileData], b: &[ProfileData], m: &Affine) -> bool {
    if a.len() == 1 {
        let (a0, Some(b0)) = (&a[0], b.first()) else {
            return false;
        };
        if a0.kind() == kinds::CIRCLE {
            return b0.kind() == kinds::CIRCLE
                && points_equal(m.point(a0.centre), b0.centre, EQUAL_POINT)
                && vectors_equal(
                    normalize(m.vector(a0.normal)),
                    normalize(b0.normal),
                    EQUAL_VECTOR,
                )
                && equivalent_double_values(b0.radius, a0.radius);
        }
        if a0.kind() == kinds::ELLIPSE && b0.kind() == kinds::ELLIPSE {
            return points_equal(m.point(a0.centre), b0.centre, EQUAL_POINT)
                && vectors_equal(m.vector(a0.major_axis), b0.major_axis, EQUAL_POINT)
                && equivalent_double_values(a0.ratio, a0.ratio);
        }
        return false;
    }
    if a.len() < 2 {
        return false;
    }
    a.iter().all(|o| find_data_object(b, o, m))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_geometry::EllipseParameters;
    use crate::recognition_testkit::{TEdge, TableKernel};
    use std::f64::consts::FRAC_PI_2;

    fn line(k: &mut TableKernel, s: V3, e: V3) -> usize {
        k.line(s, e)
    }

    #[test]
    fn a_rotated_square_profile_is_found_in_its_copy() {
        let mut k = TableKernel::default();
        let sq = |k: &mut TableKernel, o: V3| {
            let p = [
                o,
                [o[0] + 1.0, o[1], 0.0],
                [o[0] + 1.0, o[1] + 1.0, 0.0],
                [o[0], o[1] + 1.0, 0.0],
            ];
            (0..4)
                .map(|i| {
                    let e = line(k, p[i], p[(i + 1) % 4]);
                    convert_edge_to_data(k, e).expect("line")
                })
                .collect::<Vec<_>>()
        };
        let a = sq(&mut k, [2.0, 0.0, 0.0]);
        let b = sq(&mut k, [-1.0, 2.0, 0.0]);
        let quarter = Affine::rotation(FRAC_PI_2, [0.0, 0.0, 1.0], [0.0; 3]);
        assert!(compare_data_list(&a, &b, &quarter));
        assert!(!compare_data_list(&a, &b, &Affine::identity()));
    }

    #[test]
    fn a_single_circle_matches_on_centre_normal_and_radius() {
        let mut k = TableKernel::default();
        let mut circle = |c: V3, r: f64| {
            let e = k.edge(TEdge {
                curve: 1,
                closed: true,
                ellipse: EllipseParameters {
                    centre: c,
                    normal: [0.0, 0.0, 1.0],
                    major_axis: [r, 0.0, 0.0],
                    ratio: 1.0,
                    start: 0.0,
                    end: 0.0,
                },
                ..TEdge::default()
            });
            convert_edge_to_data(&k, e).expect("circle")
        };
        let a = circle([1.0, 0.0, 0.0], 0.5);
        let b = circle([0.0, 1.0, 0.0], 0.5);
        let c = circle([0.0, 1.0, 0.0], 0.25);
        let quarter = Affine::rotation(FRAC_PI_2, [0.0, 0.0, 1.0], [0.0; 3]);
        assert!(compare_data_list(&[a], &[b], &quarter));
        assert!(!compare_data_list(&[a], &[c], &quarter));
        assert!(!compare_data_list(&[], &[b], &quarter));
    }
}
