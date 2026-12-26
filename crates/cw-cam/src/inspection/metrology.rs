//! Metrology entity fitting of probed points: circles on a given plane, planes and cylinders,
//! with probe-radius compensation, failure reasons and fit statistics.

use cw_math::Point3;

/// Why a fit did not succeed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FailureReason {
    /// Fewer points than the fit needs, or fewer distinct probe centres than its minimum.
    TooFewPoints = 1,
    /// The solver did not converge.
    SolverFailed = 2,
}

/// Interface error code raised when the failure reason of a successful fit is asked for.
pub const ERROR_NO_FAILURE: i32 = 1020;

/// Fit statistics over the signed deviations of every point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FitStatistics {
    /// Number of points.
    pub sample_size: usize,
    /// Mean signed deviation.
    pub mean: f64,
    /// Smallest signed deviation (0 when none is below 0).
    pub min_value: f64,
    /// Largest signed deviation (0 when none is above 0).
    pub max_value: f64,
    /// Mean absolute deviation.
    pub average_error: f64,
    /// Largest absolute deviation.
    pub max_error: f64,
    /// Root mean square of the deviations about zero (not about the mean).
    pub one_sigma_error: f64,
    /// `max_value - min_value`.
    pub profile: f64,
}

impl FitStatistics {
    /// Statistics of signed deviations. Everything is 0 for no deviations; the extremes start
    /// at 0, so a set of positive deviations has `min_value == 0`.
    #[must_use]
    pub fn from_deviations(d: &[f64]) -> Self {
        if d.is_empty() {
            return FitStatistics::default();
        }
        #[allow(clippy::cast_precision_loss)]
        let n = d.len() as f64;
        let mut s = FitStatistics {
            sample_size: d.len(),
            ..FitStatistics::default()
        };
        let (mut sum, mut abs, mut sq) = (0.0, 0.0, 0.0);
        for &v in d {
            sum += v;
            abs += v.abs();
            sq += v * v;
            s.max_error = s.max_error.max(v.abs());
            s.max_value = s.max_value.max(v);
            s.min_value = s.min_value.min(v);
        }
        s.mean = sum / n;
        s.average_error = abs / n;
        s.one_sigma_error = (sq / n).sqrt();
        s.profile = s.max_value - s.min_value;
        s
    }
}

/// Whether at least `minimum` distinct positions occur among `centres`. Positions are
/// compared exactly (lexicographically on x, y, z), so equal positions with different probe
/// radii still count once.
#[must_use]
pub fn has_distinct_centres(centres: &[Point3], minimum: usize) -> bool {
    if centres.len() < minimum {
        return false;
    }
    let mut seen: Vec<[f64; 3]> = Vec::with_capacity(minimum);
    for c in centres {
        let key = [c.x, c.y, c.z];
        if !seen.contains(&key) {
            seen.push(key);
            if seen.len() >= minimum {
                return true;
            }
        }
    }
    false
}

/// The failure reason of a fit outcome (`failurereason`). Only a failed fit has one; asking
/// a successful fit is an interface error.
///
/// # Errors
/// [`ERROR_NO_FAILURE`] when the fit succeeded.
pub fn failure_reason(outcome: Result<(), FailureReason>) -> Result<FailureReason, i32> {
    match outcome {
        Ok(()) => Err(ERROR_NO_FAILURE),
        Err(r) => Ok(r),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn statistics_use_population_rms_about_zero() {
        let s = FitStatistics::from_deviations(&[1.0, -3.0, 2.0]);
        assert_eq!(s.sample_size, 3);
        assert_eq!(s.mean, 0.0);
        assert_eq!(s.average_error, 2.0);
        assert_eq!(s.max_error, 3.0);
        assert_eq!(s.max_value, 2.0);
        assert_eq!(s.min_value, -3.0);
        assert_eq!(s.profile, 5.0);
        assert!((s.one_sigma_error - (14.0_f64 / 3.0).sqrt()).abs() < 1e-15);
        let p = FitStatistics::from_deviations(&[0.5, 1.5]);
        assert_eq!(p.min_value, 0.0);
        assert_eq!(p.profile, 1.5);
        assert_eq!(
            FitStatistics::from_deviations(&[]),
            FitStatistics::default()
        );
    }

    #[test]
    fn distinct_centres_are_compared_exactly() {
        let p = |x: f64| Point3::new(x, 0.0, 0.0);
        assert!(!has_distinct_centres(&[p(0.0), p(1.0)], 3));
        assert!(!has_distinct_centres(&[p(0.0), p(1.0), p(1.0)], 3));
        assert!(has_distinct_centres(
            &[p(0.0), p(1.0), p(1.0), p(1.0 + 1e-15)],
            3
        ));
        assert!(has_distinct_centres(&[p(0.0), p(1.0), p(2.0)], 3));
    }

    #[test]
    fn asking_a_success_for_its_reason_is_an_interface_error() {
        assert_eq!(failure_reason(Ok(())), Err(1020));
        assert_eq!(
            failure_reason(Err(FailureReason::SolverFailed)),
            Ok(FailureReason::SolverFailed)
        );
    }
}
