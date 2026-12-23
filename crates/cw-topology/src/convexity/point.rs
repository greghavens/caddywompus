//! The convexity information at one point of an edge, and how it resolves
//! into convexity flags under a tolerance.

use super::cvty::Cvty;
use crate::loops::NORMAL_RESOLUTION;
use crate::validity::RESOLUTION;

/// The across-curvature tolerance: curvatures (and curvature differences)
/// below it count as zero.
pub const CURVATURE_TOL: f64 = 1e-4;

/// The angle value marking a point whose convexity is unknown.
const UNKNOWN_ANGLE: f64 = 99.0;
/// The angle value marking a point with no convexity information.
const UNSET_ANGLE: f64 = -99.0;
/// The tolerance value meaning "use the point's own default tolerance".
pub const USE_DEFAULT: f64 = -1.0;

/// The convexity information at a point of an edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointCvty {
    /// The signed measure of the angle between the faces (positive convex).
    pub angle: f64,
    /// The absolute difference of the faces' across-curvatures.
    pub abs_curvature: f64,
    /// That difference relative to the larger curvature.
    pub rel_curvature: f64,
    /// The flags the curvatures decide where the faces meet tangentially.
    pub cvty: Cvty,
    /// The tolerance to resolve with when none is given (`USE_DEFAULT`
    /// when the point has none).
    pub default_tol: f64,
}

impl PointCvty {
    /// A point of unknown convexity (`unknown`), or with no information
    /// yet (the marker each evaluation starts from).
    #[must_use]
    pub const fn marker(unknown: bool) -> Self {
        Self {
            angle: if unknown { UNKNOWN_ANGLE } else { UNSET_ANGLE },
            abs_curvature: 0.0,
            rel_curvature: 0.0,
            cvty: Cvty::UNSET,
            default_tol: USE_DEFAULT,
        }
    }

    /// The flags at this point: convex or concave by the angle when it
    /// exceeds `tangent_tol`; otherwise the curvature flags when the
    /// curvature difference exceeds both tolerances, and smooth to second
    /// order (or, at a knife, with agreeing curvatures) when it does not.
    /// A `tangent_tol` of `USE_DEFAULT` takes the point's default tolerance
    /// for all three.
    #[must_use]
    pub fn resolve(&self, tangent_tol: f64, abs_tol: f64, rel_tol: f64) -> Cvty {
        if self.angle == UNKNOWN_ANGLE {
            return Cvty(Cvty::UNKNOWN);
        }
        if self.angle == UNSET_ANGLE {
            return Cvty::UNSET;
        }
        let (tangent_tol, abs_tol, rel_tol) = if tangent_tol == USE_DEFAULT {
            if self.default_tol == USE_DEFAULT {
                return Cvty(Cvty::UNKNOWN);
            }
            (self.default_tol, self.default_tol, self.default_tol)
        } else {
            (tangent_tol, abs_tol, rel_tol)
        };
        if tangent_tol <= self.angle.abs() {
            return Cvty(if self.angle <= 0.0 {
                Cvty::CONCAVE
            } else {
                Cvty::CONVEX
            });
        }
        if abs_tol <= self.abs_curvature.abs() && rel_tol <= self.rel_curvature.abs() {
            return self.cvty;
        }
        let mut c = self.cvty;
        if c.has(Cvty::KNIFE) {
            c.set(Cvty::EQUAL_CURVATURES, true);
        } else {
            c.set_g2(true);
        }
        c
    }

    /// The information at a point from the angle measure `angle` and
    /// whether the faces' normals point the same way (`aligned`; otherwise
    /// the faces fold back, a knife), with the faces' across-curvatures
    /// `curvatures` (first face, second face) when they were evaluated.
    #[must_use]
    pub fn evaluated(angle: f64, aligned: bool, curvatures: Option<(f64, f64)>) -> Self {
        let mut c = Cvty(if aligned { Cvty::TANGENT } else { Cvty::KNIFE });
        let Some((k1, k2)) = curvatures else {
            return Self {
                angle,
                abs_curvature: 0.0,
                rel_curvature: 0.0,
                cvty: c,
                default_tol: CURVATURE_TOL,
            };
        };
        let larger = if k2.abs() <= k1.abs() { k1 } else { k2 };
        let diff = (k1 - k2).abs();
        let rel = if larger.abs() == 0.0 {
            0.0
        } else {
            diff / larger.abs()
        };
        if aligned {
            if diff < CURVATURE_TOL || rel < CURVATURE_TOL {
                c.set(Cvty::EQUAL_CURVATURES, true);
            }
            if k1.abs() < CURVATURE_TOL || k2.abs() < CURVATURE_TOL || 0.0 <= k2 * k1 {
                let lower = if k1 <= k2 { k1 } else { k2 };
                if lower <= -CURVATURE_TOL {
                    c.set(Cvty::CONCAVE, true);
                } else {
                    let upper = if k2 <= k1 { k1 } else { k2 };
                    if CURVATURE_TOL <= upper {
                        c.set(Cvty::CONVEX, true);
                    }
                }
            } else {
                c.set(Cvty::INFLECT, true);
            }
        } else {
            let dominant = if k1.abs() < k2.abs() || k1.abs() == k2.abs() {
                k2
            } else {
                k1
            };
            if dominant < CURVATURE_TOL {
                if dominant <= -CURVATURE_TOL {
                    c.set(Cvty::CONVEX, true);
                }
            } else {
                c.set(Cvty::CONCAVE, true);
            }
        }
        let spread = (RESOLUTION * 0.5 * (k2.abs() + k1.abs())).sqrt();
        // The larger of the spread and the normal resolution, at most 0.1.
        let floor = if NORMAL_RESOLUTION <= spread {
            spread
        } else {
            NORMAL_RESOLUTION
        };
        let default_tol = if floor <= 0.1 { floor } else { 0.1 };
        Self {
            angle,
            abs_curvature: diff,
            rel_curvature: rel,
            cvty: c,
            default_tol,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{CURVATURE_TOL, Cvty, PointCvty, USE_DEFAULT};

    #[test]
    fn markers_resolve_to_unknown_and_unset() {
        assert_eq!(
            PointCvty::marker(true).resolve(0.1, 0.1, 0.1),
            Cvty(Cvty::UNKNOWN)
        );
        assert_eq!(PointCvty::marker(false).resolve(0.1, 0.1, 0.1), Cvty::UNSET);
    }

    #[test]
    fn an_angle_past_the_tolerance_is_convex_or_concave() {
        let p = PointCvty::evaluated(0.5, true, None);
        assert_eq!(p.resolve(0.1, -1.0, -1.0), Cvty(Cvty::CONVEX));
        let q = PointCvty::evaluated(-0.5, true, None);
        assert_eq!(q.resolve(0.1, -1.0, -1.0), Cvty(Cvty::CONCAVE));
        // Exactly the tolerance already counts.
        let r = PointCvty::evaluated(0.1, true, None);
        assert_eq!(r.resolve(0.1, -1.0, -1.0), Cvty(Cvty::CONVEX));
    }

    #[test]
    fn a_tangent_point_without_curvatures_keeps_its_flags_at_no_curvature_tolerance() {
        let p = PointCvty::evaluated(0.0, true, None);
        assert_eq!(p.default_tol, CURVATURE_TOL);
        assert_eq!(p.resolve(0.1, -1.0, -1.0), Cvty(Cvty::TANGENT));
        // With tolerances the zero difference cannot exceed, it is smooth.
        assert_eq!(
            p.resolve(0.1, 1e-3, 1e-3),
            Cvty(Cvty::TANGENT | Cvty::EQUAL_CURVATURES)
        );
        // A knife only gains equal curvatures.
        let k = PointCvty::evaluated(0.0, false, None);
        assert_eq!(
            k.resolve(0.1, 1e-3, 1e-3),
            Cvty(Cvty::KNIFE | Cvty::EQUAL_CURVATURES)
        );
    }

    #[test]
    fn the_default_tolerance_stands_in_for_all_three() {
        let p = PointCvty::evaluated(0.5e-4, true, None);
        // The default (1e-4) exceeds the angle: tangent, and the zero
        // curvature difference is below it: smooth.
        assert_eq!(
            p.resolve(USE_DEFAULT, 0.0, 0.0),
            Cvty(Cvty::TANGENT | Cvty::EQUAL_CURVATURES)
        );
    }

    #[test]
    fn curvatures_decide_the_flags_of_a_tangent_point() {
        // Both bending one way past the tolerance.
        let convex = PointCvty::evaluated(0.0, true, Some((0.5, 0.2)));
        assert!(convex.cvty.has(Cvty::CONVEX) && !convex.cvty.has(Cvty::CONCAVE));
        let concave = PointCvty::evaluated(0.0, true, Some((-0.5, -0.2)));
        assert!(concave.cvty.has(Cvty::CONCAVE));
        // Opposite signs, both significant: an inflection.
        let inflect = PointCvty::evaluated(0.0, true, Some((0.5, -0.2)));
        assert!(inflect.cvty.has(Cvty::INFLECT));
        assert!(!inflect.cvty.has(Cvty::CONVEX | Cvty::CONCAVE));
        // Nearly equal: equal curvatures.
        let equal = PointCvty::evaluated(0.0, true, Some((0.3, 0.3 + 1e-5)));
        assert!(equal.cvty.has(Cvty::EQUAL_CURVATURES));
        assert!((equal.rel_curvature - 1e-5 / (0.3 + 1e-5)).abs() < 1e-15);
        // A knife takes the dominant curvature with the sign reversed.
        let knife = PointCvty::evaluated(0.0, false, Some((0.1, -0.5)));
        assert!(knife.cvty.has(Cvty::KNIFE | Cvty::CONVEX));
    }

    #[test]
    fn the_curvature_default_tolerance_is_bounded() {
        let tiny = PointCvty::evaluated(0.0, true, Some((0.0, 0.0)));
        assert_eq!(tiny.default_tol, 1e-10);
        let huge = PointCvty::evaluated(0.0, true, Some((1e12, 1e12)));
        assert_eq!(huge.default_tol, 0.1);
        let mid = PointCvty::evaluated(0.0, true, Some((1.0, 1.0)));
        assert!((mid.default_tol - 1e-3).abs() < 1e-15);
    }
}
