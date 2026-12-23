//! The chamfer feature of the validation library (§11.3): its parameters, its
//! chamfer edges, and the distance between the two edges a chamfer face runs along.

use crate::fr_feature::FrFeature;
use crate::recognition::flags;
use crate::recognition_geometry::{
    EQUAL_POINT, Kernel, biparallel, circular_edge_definition, curve_type, dot,
    edge_middle_position, line_direction, normalize, points_equal, sub, two_lines_distance,
};

/// Chamfer types.
pub mod chamfer_types {
    /// Equal distances.
    pub const EQUAL_DISTANCE: i32 = 0;
    /// Two distances.
    pub const TWO_DISTANCES: i32 = 2;
}

/// A chamfer edge: the two faces the chamfer face joins, and the chamfer face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ChamferEdge {
    /// The first face; none when built from an edge that is not two-sided.
    pub face1: Option<usize>,
    /// The second face.
    pub face2: Option<usize>,
    /// The chamfer face.
    pub chamfer_face: Option<usize>,
}

/// A recognised chamfer.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureChamfer {
    /// The feature base.
    pub base: FrFeature,
    /// The flag the copy constructor carries; false when new.
    pub flag: bool,
    /// The chamfer type.
    pub chamfer_type: i32,
    /// The chamfer edges, in insertion order.
    pub chamfer_edges: Vec<ChamferEdge>,
    /// The face the major distance is measured on.
    pub major_face: Option<usize>,
    /// The face the minor distance is measured on.
    pub minor_face: Option<usize>,
    /// The major distance.
    pub major_dist: f64,
    /// The minor distance.
    pub minor_dist: f64,
    /// The major angle.
    pub major_angle: f64,
    /// The minor angle.
    pub minor_angle: f64,
}

impl Default for FeatureChamfer {
    fn default() -> Self {
        Self::new()
    }
}

impl FeatureChamfer {
    /// An empty two-distance chamfer with the next feature id.
    #[must_use]
    pub fn new() -> Self {
        Self {
            base: FrFeature::new(flags::CHAMFER as i32),
            flag: false,
            chamfer_type: chamfer_types::TWO_DISTANCES,
            chamfer_edges: Vec::new(),
            major_face: None,
            minor_face: None,
            major_dist: 0.0,
            minor_dist: 0.0,
            major_angle: 0.0,
            minor_angle: 0.0,
        }
    }

    /// `setChamferType`.
    pub fn set_chamfer_type(&mut self, chamfer_type: i32) -> bool {
        self.chamfer_type = chamfer_type;
        true
    }

    /// `setChamferFaces`: the major and minor faces; both must be given.
    pub fn set_chamfer_faces(&mut self, major: Option<usize>, minor: Option<usize>) -> bool {
        let (Some(a), Some(b)) = (major, minor) else {
            return false;
        };
        self.major_face = Some(a);
        self.minor_face = Some(b);
        true
    }

    /// `setTwoDists`.
    pub fn set_two_dists(&mut self, major: f64, minor: f64) {
        self.major_dist = major;
        self.minor_dist = minor;
    }

    /// `setChamferAngles`.
    pub fn set_chamfer_angles(&mut self, major: f64, minor: f64) {
        self.major_angle = major;
        self.minor_angle = minor;
    }

    /// `insertChamferEdge` from the two faces and the chamfer face; both faces must
    /// be given.
    pub fn insert_chamfer_edge(
        &mut self,
        face1: Option<usize>,
        face2: Option<usize>,
        chamfer_face: Option<usize>,
    ) -> bool {
        if face1.is_none() || face2.is_none() {
            return false;
        }
        self.chamfer_edges.push(ChamferEdge {
            face1,
            face2,
            chamfer_face,
        });
        true
    }

    /// `insertChamferEdge` from an edge: the two faces of a two-sided edge, without
    /// a chamfer face. The edge is recorded even when it is not two-sided.
    pub fn insert_chamfer_edge_from_edge(&mut self, k: &dyn Kernel, edge: usize) -> bool {
        let faces = k.edge_faces(edge);
        let (face1, face2) = if faces.len() == 2 {
            (Some(faces[0]), Some(faces[1]))
        } else {
            (None, None)
        };
        self.chamfer_edges.push(ChamferEdge {
            face1,
            face2,
            chamfer_face: None,
        });
        true
    }

    /// `getTwoSideEdgesDist`: the distance between the two edges a chamfer face runs
    /// along. Two straight edges give the distance between their lines. Two full
    /// circles, or two circular arcs, with parallel normals give the radius
    /// difference when their centres coincide, or the slant distance when the
    /// centres lie along the normal. Anything else gives 0.
    #[must_use]
    pub fn two_side_edges_dist(k: &dyn Kernel, a: usize, b: usize) -> f64 {
        let ca = curve_type(k, a);
        let cb = curve_type(k, b);
        if ca < 2 && cb < 2 {
            let da = line_direction(k, a).map_or([0.0; 3], normalize);
            let ma = edge_middle_position(k, a);
            let db = line_direction(k, b).map_or([0.0; 3], normalize);
            let mb = edge_middle_position(k, b);
            return two_lines_distance(ma, da, mb, db);
        }
        let same_kind = (ca == 2 && cb == 2) || (ca == 3 && cb == 3);
        if !same_kind {
            return 0.0;
        }
        let (c1, n1, r1) = circular_edge_definition(k, a).unwrap_or(([0.0; 3], [0.0; 3], 0.0));
        let (c2, n2, r2) = circular_edge_definition(k, b).unwrap_or(([0.0; 3], [0.0; 3], 0.0));
        if !biparallel(n1, n2, 1e-6) {
            return 0.0;
        }
        if points_equal(c1, c2, EQUAL_POINT) {
            return (r1 - r2).abs();
        }
        let dc = sub(c1, c2);
        if biparallel(dc, n1, 1e-6) {
            return (dot(dc, dc) + (r1 - r2) * (r1 - r2)).sqrt();
        }
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_geometry::EllipseParameters;
    use crate::recognition_testkit::{TEdge, TableKernel};

    fn circle(k: &mut TableKernel, centre: [f64; 3], r: f64) -> usize {
        k.edge(TEdge {
            curve: 1,
            closed: true,
            ellipse: EllipseParameters {
                centre,
                normal: [0.0, 0.0, 1.0],
                major_axis: [r, 0.0, 0.0],
                ratio: 1.0,
                ..EllipseParameters::default()
            },
            ..TEdge::default()
        })
    }

    #[test]
    fn side_edge_distance_of_lines_and_circles() {
        let mut k = TableKernel::default();
        let a = k.line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
        let b = k.line([0.0, 3.0, 4.0], [1.0, 3.0, 4.0]);
        assert!((FeatureChamfer::two_side_edges_dist(&k, a, b) - 5.0).abs() < 1e-12);
        let c1 = circle(&mut k, [0.0, 0.0, 0.0], 2.0);
        let c2 = circle(&mut k, [0.0, 0.0, 0.0], 5.0);
        assert!((FeatureChamfer::two_side_edges_dist(&k, c1, c2) - 3.0).abs() < 1e-12);
        let c3 = circle(&mut k, [0.0, 0.0, 4.0], 5.0);
        assert!((FeatureChamfer::two_side_edges_dist(&k, c1, c3) - 5.0).abs() < 1e-12);
        let c4 = circle(&mut k, [1.0, 0.0, 4.0], 5.0);
        assert_eq!(FeatureChamfer::two_side_edges_dist(&k, c1, c4), 0.0);
        assert_eq!(FeatureChamfer::two_side_edges_dist(&k, a, c1), 0.0);
    }

    #[test]
    fn a_new_chamfer_has_two_distances_and_needs_both_faces() {
        let mut f = FeatureChamfer::new();
        assert_eq!(f.chamfer_type, chamfer_types::TWO_DISTANCES);
        assert_eq!(f.base.feature_type, 0x20);
        assert!(!f.set_chamfer_faces(Some(1), None));
        assert!(f.set_chamfer_faces(Some(1), Some(2)));
        assert!(!f.insert_chamfer_edge(None, Some(2), Some(3)));
        assert!(f.insert_chamfer_edge(Some(1), Some(2), Some(3)));
        assert_eq!(f.chamfer_edges.len(), 1);
    }
}
