//! The extrude feature of the validation library (§11.3): its profile, extent,
//! direction, operation and taper, and the profile centre it measures.

use std::cmp::Ordering;

use crate::fr_feature::{FrFeature, types};
use crate::recognition_geometry::{
    EQUAL_VECTOR, Kernel, V3, curve_type, dot, edge_middle_position, is_codirectional_to, sub,
};

/// Extrude operations.
pub mod operations {
    /// Join.
    pub const JOIN: i32 = 0;
    /// Cut.
    pub const CUT: i32 = 1;
}

/// A profile data object: an edge the profile runs along, with its curve type
/// (1 open line, 2 full circle, 3 circular arc, 4 full ellipse, 5 elliptical arc).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ProfileData {
    /// The curve type.
    pub curve_type: i32,
    /// The edge the data was made from.
    pub edge: usize,
}

/// `convertEdgeToFRData`: profile data for an edge whose curve is an open line, a
/// circle, a circular arc, an ellipse or an elliptical arc; none otherwise.
#[must_use]
pub fn convert_edge_to_data(k: &dyn Kernel, edge: usize) -> Option<ProfileData> {
    let t = curve_type(k, edge);
    (1..=5).contains(&t).then_some(ProfileData {
        curve_type: t,
        edge,
    })
}

/// A recognised extrude.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureExtrude {
    /// The feature base.
    pub base: FrFeature,
    /// The profile face.
    pub profile_face: Option<usize>,
    /// The profile data, in insertion order.
    pub profile: Vec<ProfileData>,
    /// The operation.
    pub operation: i32,
    /// The distance.
    pub distance: f64,
    /// The extent direction.
    pub direction: V3,
    /// The taper angle.
    pub taper_angle: f64,
    /// The face a to-next extrude runs to.
    pub to_next_face: Option<usize>,
    /// Whether the extrude runs to the next face.
    pub to_next: bool,
    /// The face an extent-from extrude starts from.
    pub extent_from_face: Option<usize>,
    /// Whether the extrude starts from a face.
    pub extent_from: bool,
}

impl Default for FeatureExtrude {
    fn default() -> Self {
        Self::new()
    }
}

impl FeatureExtrude {
    /// `compare`: by type code; then, for extrudes along the same direction at
    /// different heights, by the direction's Z, and for extrudes along different
    /// directions, by profile face; then by distance, operation, taper and the number
    /// of profile edges.
    #[must_use]
    pub fn compare(&self, other: &Self) -> Ordering {
        let by_type = self.base.feature_type.cmp(&other.base.feature_type);
        if by_type != Ordering::Equal {
            return by_type;
        }
        if is_codirectional_to(self.direction, other.direction, EQUAL_VECTOR) {
            let height = dot(
                sub(self.base.profile_center, other.base.profile_center),
                self.direction,
            );
            if height.abs() > 1e-6 {
                let e = self.direction[2] - other.direction[2];
                if e < -1e-6 {
                    return Ordering::Less;
                }
                if e > 1e-6 {
                    return Ordering::Greater;
                }
            }
        } else {
            let by_face = self.profile_face.cmp(&other.profile_face);
            if by_face != Ordering::Equal {
                return by_face;
            }
        }
        let within = |a: f64, b: f64| {
            let d = a - b;
            if d < -1e-6 {
                Ordering::Less
            } else if d > 1e-6 {
                Ordering::Greater
            } else {
                Ordering::Equal
            }
        };
        within(self.distance, other.distance)
            .then(self.operation.cmp(&other.operation))
            .then(within(self.taper_angle, other.taper_angle))
            .then(self.profile.len().cmp(&other.profile.len()))
    }

    /// An empty join extrude with the next feature id.
    #[must_use]
    pub fn new() -> Self {
        Self {
            base: FrFeature::new(types::EXTRUDE),
            profile_face: None,
            profile: Vec::new(),
            operation: operations::JOIN,
            distance: 0.0,
            direction: [0.0; 3],
            taper_angle: 0.0,
            to_next_face: None,
            to_next: false,
            extent_from_face: None,
            extent_from: false,
        }
    }

    /// `setToNextFace`: kept unless a face is given.
    pub fn set_to_next_face(&mut self, face: Option<usize>) {
        if face.is_some() {
            self.to_next_face = face;
        }
    }

    /// `setExtentFromFace`: kept unless a face is given.
    pub fn set_extent_from_face(&mut self, face: Option<usize>) {
        if face.is_some() {
            self.extent_from_face = face;
        }
    }

    /// `calculateProfileCenter`: the mean of each profile edge's centre (closed
    /// circular or elliptical edges) or middle position; the origin for an empty
    /// profile. The centre becomes the feature's profile centre.
    pub fn calculate_profile_center(&mut self, k: &dyn Kernel) {
        let mut sum = [0.0; 3];
        for d in &self.profile {
            let p = if k.is_edge_closed_curve(d.edge) {
                if k.is_edge_elliptical(d.edge) || k.is_edge_circular(d.edge) {
                    k.ellipse_parameters(d.edge).centre
                } else {
                    [0.0; 3]
                }
            } else {
                edge_middle_position(k, d.edge)
            };
            for i in 0..3 {
                sum[i] += p[i];
            }
        }
        let n = self.profile.len();
        self.base.profile_center = if n == 0 {
            [0.0; 3]
        } else {
            let s = 1.0 / n as f64;
            [sum[0] * s, sum[1] * s, sum[2] * s]
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_testkit::TableKernel;

    #[test]
    fn profile_centre_is_the_mean_of_the_edge_middles() {
        let mut k = TableKernel::default();
        let a = k.line([0.0, 0.0, 0.0], [2.0, 0.0, 0.0]);
        let b = k.line([0.0, 2.0, 0.0], [2.0, 2.0, 0.0]);
        let mut f = FeatureExtrude::new();
        assert_eq!(f.base.feature_type, 1);
        for e in [a, b] {
            f.profile
                .push(convert_edge_to_data(&k, e).expect("open line"));
        }
        f.calculate_profile_center(&k);
        assert_eq!(f.base.profile_center, [1.0, 1.0, 0.0]);
        k.edges[a].closed = true;
        assert!(convert_edge_to_data(&k, a).is_none());
        f.set_to_next_face(Some(3));
        f.set_to_next_face(None);
        assert_eq!(f.to_next_face, Some(3));
    }
}
