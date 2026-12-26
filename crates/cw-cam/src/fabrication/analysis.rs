//! Planar fibre-placement analysis. Lengths in cm, angles in degrees.

use super::{composites::Ply, courses::Course};
use crate::{CamError, CamResult};

/// Classification in increasing severity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// Inside the warning threshold.
    Pass,
    /// Beyond warning but within the hard limit.
    Warning,
    /// Outside the allowed range.
    Fail,
}

/// One-sided upper thresholds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thresholds {
    /// Highest passing value.
    pub warning: f64,
    /// Highest non-failing value.
    pub limit: f64,
}

impl Thresholds {
    /// Classify a measurement with inclusive upper bounds.
    ///
    /// # Errors
    /// Rejects nonfinite values and reversed thresholds.
    pub fn classify(self, value: f64) -> CamResult<Severity> {
        if ![self.warning, self.limit, value]
            .into_iter()
            .all(f64::is_finite)
            || self.warning > self.limit
        {
            return Err(CamError::bad_call("invalid analysis thresholds or value"));
        }
        Ok(if value > self.limit {
            Severity::Fail
        } else if value > self.warning {
            Severity::Warning
        } else {
            Severity::Pass
        })
    }
}

/// Signed gap acceptance bands. Negative values represent overlap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GapLimits {
    /// Lowest permitted value.
    pub minimum: f64,
    /// Lowest passing value.
    pub low_warning: f64,
    /// Highest passing value.
    pub high_warning: f64,
    /// Highest permitted value.
    pub maximum: f64,
}

impl GapLimits {
    /// Classify both excessive gap and excessive overlap.
    ///
    /// # Errors
    /// Rejects nonfinite inputs and unordered bands.
    pub fn classify(self, gap: f64) -> CamResult<Severity> {
        if self.low_warning > self.high_warning {
            return Err(CamError::bad_call("overlapping gap bands"));
        }
        let low = Thresholds {
            warning: -self.low_warning,
            limit: -self.minimum,
        }
        .classify(-gap)?;
        let high = Thresholds {
            warning: self.high_warning,
            limit: self.maximum,
        }
        .classify(gap)?;
        Ok(low.max(high))
    }
}

/// A particular continuous tow interval.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Location {
    /// Index in the input course list.
    pub course: usize,
    /// Interval within that course.
    pub interval: usize,
}

/// Measured minimum length and angular deviation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TowResult {
    /// Interval under examination.
    pub location: Location,
    /// Deposited length.
    pub length: f64,
    /// Whether the minimum length was met.
    pub length_status: Severity,
    /// Deviation from the assigned orientation, modulo 180 degrees.
    pub angle: f64,
    /// Classification of that deviation.
    pub angle_status: Severity,
}

/// Shared longitudinal span of neighbouring tow intervals.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GapResult {
    /// Lower lateral position.
    pub left: Location,
    /// Higher lateral position.
    pub right: Location,
    /// Shared length along the fibre direction.
    pub span: f64,
    /// Centre spacing less the tow width.
    pub gap: f64,
    /// Gap or overlap severity.
    pub status: Severity,
}

/// Results on each deposited interval and adjacent interval pair.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct Report {
    /// In path order.
    pub tows: Vec<TowResult>,
    /// Increasing transverse coordinate within each region.
    pub gaps: Vec<GapResult>,
}

#[derive(Clone, Copy)]
struct Interval {
    location: Location,
    region: usize,
    u: f64,
    lo: f64,
    hi: f64,
}

impl Ply {
    /// Measure straight parallel courses, including alternately reversed tows.
    /// Gap analysis compares adjacent rows over their shared longitudinal
    /// extent. It does not span voids along a row or compare distinct regions.
    ///
    /// # Errors
    /// Rejects malformed intervals, geometry, or acceptance settings.
    pub fn analyze_courses(
        &self,
        courses: &[Course],
        width: f64,
        min_length: f64,
        angle_limits: Thresholds,
        gap_limits: GapLimits,
    ) -> CamResult<Report> {
        if !width.is_finite() || width <= 0. || !min_length.is_finite() || min_length < 0. {
            return Err(CamError::bad_call("invalid tow dimensions"));
        }
        angle_limits.classify(0.)?;
        gap_limits.classify(0.)?;
        let direction = self.direction()?;
        let axes = self
            .rosette
            .ok_or_else(|| CamError::bad_call("missing rosette"))?;
        let across = axes.z.cross(direction);
        let mut report = Report::default();
        let mut intervals = Vec::new();
        for (i, course) in courses.iter().enumerate() {
            if course.region >= self.regions().len() {
                return Err(CamError::bad_call("unknown ply region"));
            }
            for (j, tow) in course.tows.iter().enumerate() {
                let location = Location {
                    course: i,
                    interval: j,
                };
                let [a, b] = tow.ends.map(|p| p - axes.origin);
                let v = b - a;
                let length = v.length();
                if !length.is_finite() || length <= 1e-12 {
                    return Err(CamError::bad_call("invalid tow length"));
                }
                let angle = v
                    .cross(direction)
                    .length()
                    .atan2(v.dot(direction).abs())
                    .to_degrees();
                report.tows.push(TowResult {
                    location,
                    length,
                    length_status: if length < min_length {
                        Severity::Fail
                    } else {
                        Severity::Pass
                    },
                    angle,
                    angle_status: angle_limits.classify(angle)?,
                });
                let (x, y) = (a.dot(direction), b.dot(direction));
                let u = (a + v * 0.5).dot(across);
                if !u.is_finite() || !x.is_finite() || !y.is_finite() {
                    return Err(CamError::bad_call("nonfinite tow projection"));
                }
                intervals.push(Interval {
                    location,
                    region: course.region,
                    u,
                    lo: x.min(y),
                    hi: x.max(y),
                });
            }
        }
        intervals.sort_by(|a, b| a.region.cmp(&b.region).then(a.u.total_cmp(&b.u)));
        let mut rows = Vec::new();
        let mut rest = intervals.as_slice();
        while let Some(first) = rest.first() {
            let n = rest.partition_point(|p| p.region == first.region && p.u - first.u <= 1e-9);
            rows.push(&rest[..n]);
            rest = &rest[n..];
        }
        let mut measure = |a: &Interval, b: &Interval| -> CamResult<()> {
            let span = a.hi.min(b.hi) - a.lo.max(b.lo);
            if span > 1e-10 {
                let gap = b.u - a.u - width;
                report.gaps.push(GapResult {
                    left: a.location,
                    right: b.location,
                    span,
                    gap,
                    status: gap_limits.classify(gap)?,
                });
            }
            Ok(())
        };
        for (i, row) in rows.iter().enumerate() {
            for (j, a) in row.iter().enumerate() {
                // Disjoint portions of a trimmed row do not conflict, but
                // placing material twice on the same span is a full overlap.
                for b in &row[j + 1..] {
                    measure(a, b)?;
                }
                if let Some(next) = rows.get(i + 1).filter(|r| r[0].region == a.region) {
                    for b in *next {
                        measure(a, b)?;
                    }
                }
            }
        }
        Ok(report)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fabrication::{
        composites::{Material, Shape},
        courses::Tow,
        wireframe::Axes,
    };
    use cw_math::{Point3, Vector3};
    #[test]
    fn signed_overlap_and_bidirectional_courses() -> CamResult<()> {
        let ply = Ply {
            shape: Shape::default(),
            subplies: Vec::new(),
            rosette: Some(Axes::new(Point3::ORIGIN, Vector3::Z, Vector3::X, false)?),
            orientation: 0.,
            material: Material {
                name: String::new(),
                id: String::new(),
                thickness: 0.1,
                density: 1.,
            },
        };
        let limits = GapLimits {
            minimum: -0.25,
            low_warning: -0.125,
            high_warning: 0.125,
            maximum: 0.25,
        };
        assert_eq!(limits.classify(-0.25)?, Severity::Warning);
        assert_eq!(limits.classify(0.125)?, Severity::Pass);
        assert_eq!(limits.classify(0.26)?, Severity::Fail);
        let row = |x, y, z| {
            let path = [Point3::new(x, y, 0.), Point3::new(z, y, 0.)];
            Course {
                region: 0,
                path,
                normal: Vector3::Z,
                tows: vec![Tow {
                    slot: 0,
                    ends: path,
                }],
            }
        };
        let report = ply.analyze_courses(
            &[row(0., 0., 5.), row(3., 0.5, 1.), row(2., 1.75, 6.)],
            1.,
            3.,
            Thresholds {
                warning: 1.,
                limit: 2.,
            },
            limits,
        )?;
        assert!(report.tows.iter().all(|t| t.angle_status == Severity::Pass));
        assert_eq!(report.tows[1].length_status, Severity::Fail);
        assert_eq!(report.gaps[0].status, Severity::Fail);
        assert_eq!(report.gaps[1].span, 1.);
        assert_eq!(report.gaps[1].status, Severity::Warning);
        let repeated = ply.analyze_courses(
            &[row(0., 0., 5.), row(3., 0., 1.)],
            1.,
            0.,
            Thresholds {
                warning: 1.,
                limit: 2.,
            },
            limits,
        )?;
        assert_eq!(repeated.gaps[0].gap, -1.);
        assert_eq!(repeated.gaps[0].span, 2.);
        assert_eq!(repeated.gaps[0].status, Severity::Fail);
        Ok(())
    }
}
