//! The root finder's bounded curve: a curve and the parameter range searched on it.

use super::bbox::Bbox;
use super::curve::KernelCurve;
use super::cvec::{RESABS, RESNOR};
use super::interval::Interval;

/// A curve with the range of parameters to search.
#[derive(Clone, Debug)]
pub(crate) struct BoundedCurve<'a> {
    pub curve: &'a KernelCurve,
    pub range: Interval,
    /// Whether the range is one whole period of a periodic curve, within the absolute
    /// resolution.
    pub periodic: bool,
}

impl<'a> BoundedCurve<'a> {
    /// The curve over `range`; an empty `range` stands for the curve's own range inside the
    /// cube `±10·resabs/resnor` about the origin.
    pub(crate) fn new(curve: &'a KernelCurve, range: Interval) -> Self {
        let mut range = range;
        if range.empty() {
            let v = (RESABS * 10.0) / RESNOR;
            let cube = Bbox::from_points([-v, -v, -v], [v, v, v]);
            range = curve.param_range_in(Some(&cube));
        }
        let periodic = curve.periodic() && (range.length() - curve.param_period()).abs() <= RESABS;
        Self {
            curve,
            range,
            periodic,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point3, Vector3};

    #[test]
    fn infinite_lines_are_searched_inside_the_cube() {
        let l = KernelCurve::Straight {
            root: Point3::new(1.0, 0.0, 0.0),
            direction: Vector3::new(0.6, 0.8, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        let b = BoundedCurve::new(&l, Interval::empty_interval());
        let v = (RESABS * 10.0) / RESNOR;
        let tol = Interval::new(-RESABS, RESABS);
        let mut want = Interval::new(-v, v).add(&tol).sub_scalar(1.0).div(0.6);
        want.intersect(&Interval::new(-v, v).add(&tol).sub_scalar(0.0).div(0.8));
        assert_eq!(b.range.lo, want.lo);
        assert_eq!(b.range.hi, want.hi);
        assert!(!b.periodic);
    }

    #[test]
    fn a_full_circle_is_periodic() {
        let c = KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        };
        let b = BoundedCurve::new(&c, Interval::empty_interval());
        assert!(b.periodic);
        assert_eq!(
            (b.range.lo, b.range.hi),
            (-std::f64::consts::PI, std::f64::consts::PI)
        );
    }
}
