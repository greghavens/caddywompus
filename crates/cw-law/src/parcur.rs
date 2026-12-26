//! The kernel's curve on a surface (`par_int_cur`): a parameter-space curve carried onto a
//! surface, and its cubic approximation.
//!
//! - **Evaluation** (`par_int_cur::evaluate_surfs`): see
//!   [`cw_geom::kernel::par_curve::evaluate`].
//! - **Approximation** (`int_cur::build_approx`, the path taken on any surface that is not a
//!   spline): the general approximation with the custom-curve settings.

use cw_geom::kernel::spline_curve::Bs3;
use cw_geom::kernel::surface::KernelSurface;

use crate::Result;
use crate::approx::{ApproxCurve, make_approx};
use crate::lawcur::Evaluated;
use crate::lawfit::CUSTOM_CUR;
use crate::problem::{Problems, Session};

/// A parameter-space curve (held as a spline with `z = 0`) on a surface.
#[derive(Clone, Debug)]
pub struct ParCurve<'a> {
    surface: KernelSurface<'a>,
    bs2: Bs3,
}

impl<'a> ParCurve<'a> {
    /// The curve `bs2` (its points' `z` ignored) on `surface`.
    pub fn new(surface: KernelSurface<'a>, bs2: Bs3) -> Self {
        Self { surface, bs2 }
    }

    /// The point and its first `nd` (at most 2) derivatives at `t`, from `side` (`-1`, `0`
    /// or `1`).
    pub fn evaluate_at(&self, t: f64, side: i32, nd: usize) -> Option<Evaluated> {
        cw_geom::kernel::par_curve::evaluate(&self.surface, &self.bs2, t, side, nd)
            .map(|(point, derivs)| Evaluated { point, derivs })
    }

    /// The parameter range: that of the parameter-space curve.
    pub fn range(&self) -> (f64, f64) {
        let p = self.bs2.degree;
        (self.bs2.knots[p], self.bs2.knots[self.bs2.points.len()])
    }

    /// The kernel's cubic approximation of the curve to `tol` (open, as the curve is), with
    /// the largest distance it found between the two; none when the approximation fails.
    pub fn approximate(&self, tol: f64) -> Result<Option<(Bs3, f64)>> {
        let s = &mut { Session::STOP };
        let a = make_approx(self, s, self.range(), tol, CUSTOM_CUR)?;
        Ok(a.spline.map(|(bs, _)| (bs, a.max_err)))
    }
}

impl ApproxCurve for ParCurve<'_> {
    fn evaluate(
        &self,
        _p: &mut dyn Problems,
        t: f64,
        side: i32,
        nd: usize,
    ) -> Result<Option<Evaluated>> {
        Ok(self.evaluate_at(t, side, nd))
    }

    fn param_range(&self) -> (f64, f64) {
        self.range()
    }

    fn closed(&self) -> bool {
        false
    }

    fn periodic(&self) -> bool {
        false
    }

    fn discontinuities(&self, _p: &mut dyn Problems) -> Result<Vec<f64>> {
        let degree = self.bs2.degree;
        let inner = &self.bs2.knots[degree + 1..self.bs2.points.len()];
        Ok(inner
            .chunk_by(|a, b| a == b)
            .filter(|group| (degree + 1).saturating_sub(group.len()) < 5)
            .map(|group| group[0])
            .collect())
    }

    fn has_illegal_points(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sphere(oridir: [f64; 3]) -> KernelSurface<'static> {
        KernelSurface::Sphere {
            centre: [2.0, 0.0, 0.0],
            radius: 0.9999999999999999,
            uv_oridir: oridir,
            pole_dir: [0.0, -0.0, 1.0],
            reverse_v: false,
        }
    }

    fn line(v1: f64, hi: f64) -> Bs3 {
        Bs3 {
            degree: 1,
            knots: vec![0.0, 0.0, hi, hi],
            points: vec![[0.0, -std::f64::consts::PI, 0.0], [0.0, v1, 0.0]],
            weights: None,
            periodic: false,
        }
    }

    fn check(c: &ParCurve<'_>, knots: &[f64], pts: &[[f64; 3]], fitol: f64) {
        let (bs, err) = c.approximate(1e-3).unwrap().unwrap();
        assert_eq!(bs.degree, 3);
        let mut want = vec![knots[0]; 4];
        for k in &knots[1..knots.len() - 1] {
            want.extend([*k; 3]);
        }
        want.extend([*knots.last().unwrap(); 4]);
        assert_eq!(bs.knots, want);
        assert_eq!(bs.points, pts);
        // The kernel's stored tolerance adds the parameter-space fit's own error.
        assert!((fitol - err).abs() < 1e-7, "{err} {fitol}");
    }

    /// Two recorded rounded corners of a tangent sheet extend (60° and 120°, radius 1): the
    /// kernel's stored spline of each.
    #[test]
    fn rounded_corners_match_the_recorded_fits() {
        let hex = ParCurve::new(
            sphere([-0.8660254037844386, 0.5000000000000001, 0.0]),
            line(-2.0943951023931957, 1.0),
        );
        check(
            &hex,
            &[0.0, 0.7190616954372253, 1.0],
            &[
                [2.8660254037844384, -0.49999999999999994, 0.0],
                [2.991525344887961, -0.28262772566179706, 0.0],
                [3.0308787082571707, -0.017030259245778695, 0.0],
                [2.9738028081862313, 0.22739413090185537, 0.0],
                [2.9515031825782034, 0.3228910461145519, 0.0],
                [2.915058387880349, 0.4150723802991664, 0.0],
                [2.866025403784439, 0.49999999999999967, 0.0],
            ],
            0.0008293756654614241,
        );
        let tri = ParCurve::new(
            sphere([-0.5000000000000001, 0.8660254037844387, 0.0]),
            line(-std::f64::consts::FRAC_PI_3, 1.7320508075688772),
        );
        check(
            &tri,
            &[
                0.0,
                0.6227256951369465,
                1.248221300017784,
                1.7320508075688772,
            ],
            &[
                [2.5, -0.8660254037844385, 0.0],
                [2.717372274338203, -0.7405254626809157, 0.0],
                [2.8842520199483075, -0.5301879912684639, 0.0],
                [2.957035035616829, -0.28997231006062424, 0.0],
                [3.0301417931605683, -0.048688139530424585, 0.0],
                [3.0075077113725723, 0.22020640424793847, 0.0],
                [2.895095441353491, 0.44587459096499155, 0.0],
                [2.8081429946510172, 0.620432056752558, 0.0],
                [2.6688883585013867, 0.7685176645406688, 0.0],
                [2.5, 0.8660254037844386, 0.0],
            ],
            0.0008441532088455664,
        );
    }
}
