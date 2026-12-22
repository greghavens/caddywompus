//! The measurement seam for the geometry Read queries (§3.2, §3.3).
//!
//! The design layer (`cw-design`) exposes the timeline, the features and the
//! parameters, but no body, face or edge measurement: `cw-brep` has no volume, area or
//! mass-properties kernel, and the design layer has no public geometry access at all.
//! The six polymorphic queries (`volume`, `area`, `length`, `edges`, `centroid`,
//! `similar`) and the list queries (`faces`, `bodies`, `edges`, `edgesByType`) therefore
//! run against this trait, which the compute/geometry layer implements when it exists.
//! The pin is recorded in the crate report: until a kernel lands, every geometry query
//! fails with the seam's absence, and the handler logic (token resolution, batch shape,
//! pagination, TokenBuffer compression, similarity comparison) is complete and tested
//! against a stub implementation.

/// One measured face: its API token and area in cm².
#[derive(Clone, Debug, PartialEq)]
pub struct FaceMeasure {
    /// The API token of the face.
    pub token: String,
    /// The face area in cm².
    pub area_cm2: f64,
}

/// One measured body: its API token, name and volume in cm³.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyMeasure {
    /// The API token of the body.
    pub token: String,
    /// The body name.
    pub name: String,
    /// The body volume in cm³.
    pub volume_cm3: f64,
}

/// One measured edge: its API token and length in cm.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeMeasure {
    /// The API token of the edge.
    pub token: String,
    /// The edge length in cm.
    pub length_cm: f64,
}

/// The kernel body the seam resolves to once `cw-brep` grows a volume and area kernel:
/// `cw-brep` has no volume, area or mass-properties surface today, so the seam stays
/// token-keyed (pin).
pub type KernelBody = cw_brep::BRepBody;

/// The convexity classification of an edge (§3.3): concave or convex by the dihedral
/// angle between its two faces. Open-sheet and tangent edges are classified by the
/// seam; the classification rule is UNCERTAIN U-22.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeConvexity {
    /// The edge is concave.
    Concave,
    /// The edge is convex.
    Convex,
    /// The edge is neither (open sheet, tangent or smooth): U-22.
    Other,
}

/// The measurement seam (§3.2, §3.3): volumes, areas, lengths, centroids and the
/// model-wide face, body and edge lists. All values are in the design's internal units
/// (cm for length, cm² for area, cm³ for volume, cm for coordinates) (§2.6).
pub trait GeometrySeam: Send + Sync {
    /// The volume of the body in cm³; `None` when the token is not a body.
    fn body_volume(&self, token: &str) -> Option<f64>;

    /// The area of the face in cm²; `None` when the token is not a face.
    fn face_area(&self, token: &str) -> Option<f64>;

    /// The total surface area of the body in cm²; `None` when the token is not a body.
    fn body_surface_area(&self, token: &str) -> Option<f64>;

    /// The length of the edge in cm; `None` when the token is not an edge.
    fn edge_length(&self, token: &str) -> Option<f64>;

    /// The centroid: a point on the face, or the centre of mass of the body, in cm.
    /// `None` when the token is neither a face nor a body. The point a face reports is
    /// UNCERTAIN U-20.
    fn centroid(&self, token: &str) -> Option<[f64; 3]>;

    /// Every face of the model in the API's natural order (body order).
    fn list_faces(&self) -> Vec<FaceMeasure>;

    /// Every body of the model in the API's natural order (component order).
    fn list_bodies(&self) -> Vec<BodyMeasure>;

    /// Every edge of the model in the API's natural order.
    fn list_edges(&self) -> Vec<EdgeMeasure>;

    /// The edges of the body in its natural order; empty when the token is not a body.
    fn body_edges(&self, token: &str) -> Vec<EdgeMeasure>;

    /// The bounding edges of the face in their natural order; empty when the token is
    /// not a face.
    fn face_edges(&self, token: &str) -> Vec<EdgeMeasure>;

    /// The convexity of the edge; `None` when the token is not an edge.
    fn edge_convexity(&self, token: &str) -> Option<EdgeConvexity>;
}

/// Whether two measurements are similar (§3.2): two zeroes match; otherwise the
/// absolute difference divided by the larger absolute magnitude must be ≤ the
/// tolerance. Zero tolerance accepts exact equality, and a single zero needs tolerance
/// at least 1. The documented default tolerance is 0.01.
#[must_use]
pub fn are_measurements_similar(a: f64, b: f64, tolerance: f64) -> bool {
    if a == 0.0 && b == 0.0 {
        return true;
    }
    let diff = (a - b).abs();
    let larger = a.abs().max(b.abs());
    if larger == 0.0 {
        // Unreachable after the zero-zero check, but keep the division safe.
        return true;
    }
    diff / larger <= tolerance
}

/// The documented default similarity tolerance (§3.1, §3.2).
#[must_use]
pub const fn default_tolerance() -> f64 {
    0.01
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_zeroes_match() {
        assert!(are_measurements_similar(0.0, 0.0, 0.0));
        assert!(are_measurements_similar(0.0, 0.0, 1.0));
    }

    #[test]
    fn single_zero_needs_tolerance_at_least_one() {
        // |1 - 0| / max(1, 0) = 1; tolerance 0.9 rejects, 1.0 accepts (§3.2).
        assert!(!are_measurements_similar(1.0, 0.0, 0.9));
        assert!(are_measurements_similar(1.0, 0.0, 1.0));
    }

    #[test]
    fn relative_difference_over_larger_magnitude() {
        // 99 and 100: |1|/100 = 0.01 ≤ 0.01 in both orders.
        assert!(are_measurements_similar(99.0, 100.0, 0.01));
        assert!(are_measurements_similar(100.0, 99.0, 0.01));
        // 98 and 100: |2|/100 = 0.02 > 0.01.
        assert!(!are_measurements_similar(98.0, 100.0, 0.01));
        // Negative values: |−99 − (−100)| / 100 = 0.01 ≤ 0.01; the difference is over
        // the raw values, so opposite signs are far apart.
        assert!(are_measurements_similar(-99.0, -100.0, 0.01));
        assert!(!are_measurements_similar(-99.0, 100.0, 0.01));
    }

    #[test]
    fn zero_tolerance_is_exact_equality() {
        assert!(are_measurements_similar(5.0, 5.0, 0.0));
        assert!(!are_measurements_similar(5.0, 5.000_000_1, 0.0));
    }

    #[test]
    fn default_tolerance_is_documented() {
        assert_eq!(default_tolerance(), 0.01);
    }
}
