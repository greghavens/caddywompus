//! A point on a kernel curve with its derivatives, evaluated on demand.
//!
//! The root finder asks a curve point for its position, derivatives, unit tangent and
//! curvature many times; the point evaluates the curve once for as many derivatives as have
//! been asked for so far (at most five) and keeps them.
//!
//! - **Unit vectors** are the vector divided by its length when the squared length,
//!   `x² + y² + z²`, is at least `1e-20`, and the zero vector otherwise.
//! - **Tangent:** the unit first derivative. Where the first derivative vanishes, the unit
//!   second derivative, negated when looking from below; a point with no side looks from below
//!   when it lies above the middle of the curve's range.
//! - **Curvature:** `((P′ × P″) × P′) / |P′|⁴`, each component formed from the cross product's
//!   components as written below, and zero when `|P′|²` is below `1e-11`.

use super::curve::{CurveDerivs, KernelCurve};
use super::interval::{Bounds, Interval};

/// The smallest squared length a vector can be scaled to unit length from.
const UNIT_LENGTH_SQ_MIN: f64 = 1e-20;
/// The kernel's machine resolution.
pub(crate) const RESMCH: f64 = 1e-11;
/// The most derivatives a curve point evaluates.
const MAX_DERIVS: usize = 5;
/// The kernel's angular resolution.
pub(crate) const RESNOR: f64 = 1e-10;
/// The kernel's absolute resolution; the application reports this same value at run time.
pub(crate) const RESABS: f64 = 1e-6;
/// The kernel's "no value" marker.
pub(crate) const NULL_VALUE: f64 = 1e37;
/// The kernel's large value, `√1e37`.
const LARGE_VALUE: f64 = f64::from_bits(0x43C5_F155_6383_BEAE);
/// The range length point inversion assumes on a curve without a bounded range.
const UNBOUNDED_RANGE_LENGTH: f64 = 100.0;
/// The most Newton steps of point inversion before it hands over to the tangent search.
const RELAX_STEPS: i32 = 5;
/// The most Newton steps of the tangent search.
const TANGENT_SEARCH_STEPS: i32 = 100;
/// The most times the tangent search shortens a step that made things worse.
const DAMPING_TRIES: i32 = 10;

/// Whether every component of `v` lies within `tol` of zero and `|v|² ≤ tol²`.
pub(crate) fn is_zero(v: [f64; 3], tol: f64) -> bool {
    -tol <= v[0]
        && -tol <= v[1]
        && -tol <= v[2]
        && v[0] <= tol
        && v[1] <= tol
        && v[2] <= tol
        && (v[1] * v[1] + v[0] * v[0]) + v[2] * v[2] <= tol * tol
}

/// How point inversion ends a loop.
enum Exit {
    /// Stop; undo the last step if it made things worse, when a step was taken.
    Stop,
    /// Undo the last step if it made things worse.
    Undo,
    /// Go back to the start and hand over to the tangent search.
    Restart,
}

/// Whether the unit vectors `a` and `b` lie along one line, either way, within `tol`: their
/// dot product squared at least `0.999` and `|a × b|² ≤ tol²`.
pub(crate) fn biparallel(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    let d = b[0] * a[0] + b[1] * a[1] + b[2] * a[2];
    if d * d < 0.999 {
        return false;
    }
    let x = b[2] * a[1] - a[2] * b[1];
    let y = a[2] * b[0] - b[2] * a[0];
    let z = a[0] * b[1] - b[0] * a[1];
    x * x + y * y + z * z <= tol * tol
}

/// `x² + y² + z²` in that order.
pub(crate) fn len_sq(a: [f64; 3]) -> f64 {
    a[0] * a[0] + a[1] * a[1] + a[2] * a[2]
}

/// The kernel's unit vector of `a`.
pub(crate) fn normalise(a: [f64; 3]) -> [f64; 3] {
    let l2 = len_sq(a);
    if l2 >= UNIT_LENGTH_SQ_MIN {
        let l = l2.sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0; 3]
    }
}

/// A point on a kernel curve.
#[derive(Clone, Debug)]
pub(crate) struct Cvec<'a> {
    pub curve: &'a KernelCurve,
    /// The parameter.
    pub t: f64,
    /// The side the curve is looked at from: `1` above, `-1` below, `0` neither.
    pub side: i8,
    /// The curve's parameter range, for choosing a side when there is none.
    pub range: Interval,
    data: Option<CurveDerivs>,
}

impl<'a> Cvec<'a> {
    pub(crate) fn new(curve: &'a KernelCurve, t: f64, side: i8) -> Self {
        Self {
            curve,
            t,
            side,
            range: curve.param_range(),
            data: None,
        }
    }

    /// Moves the point to `t` on the same side, dropping what was evaluated.
    pub(crate) fn overwrite(&mut self, t: f64, side: i8) {
        self.t = t;
        self.side = side;
        self.data = None;
    }

    /// The number of derivatives evaluated so far, `None` before the first evaluation.
    pub(crate) fn evaluated(&self) -> Option<usize> {
        self.data.as_ref().map(|d| d.derivs.len())
    }

    /// Makes sure at least `n` derivatives (at most five) have been evaluated; returns how
    /// many there are, `None` when the curve cannot be evaluated.
    pub(crate) fn prepare(&mut self, n: usize) -> Option<usize> {
        let n = n.min(MAX_DERIVS);
        if self.evaluated().is_none_or(|have| have < n) {
            self.data = Some(self.curve.evaluate(self.t, n, self.side)?);
        }
        self.evaluated()
    }

    /// The position.
    pub(crate) fn p(&mut self) -> [f64; 3] {
        self.prepare(0);
        self.data.as_ref().map_or([0.0; 3], |d| d.point)
    }

    /// The `k`-th derivative (`k ≥ 1`), zero when it cannot be evaluated.
    pub(crate) fn d(&mut self, k: usize) -> [f64; 3] {
        self.prepare(k);
        self.data
            .as_ref()
            .and_then(|d| d.derivs.get(k - 1).copied())
            .unwrap_or([0.0; 3])
    }

    /// The unit tangent.
    pub(crate) fn tangent(&mut self) -> [f64; 3] {
        let t1 = normalise(self.d(1));
        if t1 != [0.0; 3] {
            return t1;
        }
        let d2 = self.d(2);
        let side = if self.side == 0 {
            let mid = self.range.mid_pt();
            if mid < self.t { -1 } else { 1 }
        } else {
            self.side
        };
        if side == -1 {
            normalise([-d2[0], -d2[1], -d2[2]])
        } else {
            normalise(d2)
        }
    }

    /// The curvature vector.
    pub(crate) fn curvature(&mut self) -> [f64; 3] {
        if self.prepare(2).is_none_or(|n| n < 2) {
            return [0.0; 3];
        }
        let p1 = self.d(1);
        let l2 = len_sq(p1);
        if l2 < RESMCH {
            return [0.0; 3];
        }
        let p2 = self.d(2);
        let (x, y, z) = (p1[0], p1[1], p1[2]);
        let cx = y * p2[2] - z * p2[1];
        let cy = z * p2[0] - x * p2[2];
        let cz = x * p2[1] - y * p2[0];
        let d4 = l2 * l2;
        [
            (cy * z - cz * y) / d4,
            (cz * x - cx * z) / d4,
            (cx * y - cy * x) / d4,
        ]
    }

    /// The number of derivatives held, `-1` before the first evaluation or after a failed one.
    fn count(&self) -> i32 {
        self.data.as_ref().map_or(-1, |d| d.derivs.len() as i32)
    }

    /// Evaluates the curve for `n` derivatives (at most five) and returns how many there are.
    fn get_data(&mut self, n: usize) -> i32 {
        self.data = self.curve.evaluate(self.t, n.min(MAX_DERIVS), self.side);
        self.count()
    }

    /// Evaluates for `n` derivatives unless at least that many are held.
    fn ensure(&mut self, n: i32) -> i32 {
        if self.count() < n {
            self.get_data(n as usize)
        } else {
            n
        }
    }

    /// The position held, zero when none.
    fn held_p(&self) -> [f64; 3] {
        self.data.as_ref().map_or([0.0; 3], |d| d.point)
    }

    /// The `k`-th derivative held, zero when not held.
    fn held_d(&self, k: usize) -> [f64; 3] {
        self.data
            .as_ref()
            .and_then(|d| d.derivs.get(k - 1).copied())
            .unwrap_or([0.0; 3])
    }

    /// The length of the curve's range: `hi − lo` when bounded (`-1` when reversed), and 100
    /// when not bounded.
    fn range_length(&self) -> f64 {
        if self.range.bounds == Bounds::Both {
            self.range.length()
        } else {
            UNBOUNDED_RANGE_LENGTH
        }
    }

    /// The rate of change of the unit tangent with the parameter.
    ///
    /// - With `|P′| > 1e-10`: `(P″ − k·P′) / |P′|`, where `k = (P″·P′) / |P′|²`.
    /// - Otherwise from the higher derivatives (see [`Self::tangents`]), zero when they give
    ///   none.
    pub(crate) fn tangent_rate(&mut self) -> [f64; 3] {
        self.ensure(2);
        let p1 = self.held_d(1);
        let s2 = (p1[0] * p1[0] + p1[1] * p1[1]) + p1[2] * p1[2];
        let s = s2.sqrt();
        if s > RESNOR {
            let p2 = self.held_d(2);
            let k = ((p2[0] * p1[0] + p2[1] * p1[1]) + p2[2] * p1[2]) / s2;
            return [
                (p2[0] - k * p1[0]) / s,
                (p2[1] - k * p1[1]) / s,
                (p2[2] - k * p1[2]) / s,
            ];
        }
        match self.tangents() {
            (1, [_, rate]) => rate,
            _ => [0.0; 3],
        }
    }

    /// The unit tangent and its rate of change, with the number of rates found (`-1` when the
    /// curve has no tangent here, `0` when only the tangent was found).
    ///
    /// - **Regular point** (`P′` not within `1e-10` of zero): `T = P′/|P′|` and
    ///   `T′ = (P″ − k·T)/|P′|` with `k = P″·T`.
    /// - **Stopped point:** `T = ±P″/|P″|`, negated above the middle of the range, and
    ///   `T′ = (P‴ − m·T)/(2k)` with `k = P″·T` and `m = P‴·T`, when `|2k| > 1e-10`.
    fn tangents(&mut self) -> (i32, [[f64; 3]; 2]) {
        let mut out = [[0.0; 3]; 2];
        let mut n = self.ensure(2) - 1;
        if n < 0 {
            return (-1, out);
        }
        let p1 = self.held_d(1);
        if !is_zero(p1, RESNOR) {
            let l = ((p1[0] * p1[0] + p1[1] * p1[1]) + p1[2] * p1[2]).sqrt();
            let t = [p1[0] / l, p1[1] / l, p1[2] / l];
            out[0] = t;
            if n > 0 {
                let p2 = self.held_d(2);
                let k = (p2[1] * t[1] + t[0] * p2[0]) + t[2] * p2[2];
                out[1] = [
                    (p2[0] - k * t[0]) / l,
                    (p2[1] - k * t[1]) / l,
                    (p2[2] - t[2] * k) / l,
                ];
            }
            return (n, out);
        }
        if n == 0 {
            if self.count() < 2 {
                n = self.get_data(2) - 2;
                if n < 0 {
                    return (-1, out);
                }
            } else {
                n = 0;
            }
        }
        let p2 = self.held_d(2);
        if is_zero(p2, RESNOR) {
            return (-1, out);
        }
        let l = ((p2[0] * p2[0] + p2[1] * p2[1]) + p2[2] * p2[2]).sqrt();
        n += 2;
        if self.count() < n {
            n = self.get_data(n as usize);
        }
        let mut t = [p2[0] / l, p2[1] / l, p2[2] / l];
        // The kernel multiplies by -1 rather than negating, which differs for NaN.
        #[allow(clippy::neg_multiply)]
        if self.range.mid_pt() < self.t {
            t = [t[0] * -1.0, t[1] * -1.0, t[2] * -1.0];
        }
        out[0] = t;
        if n != 2 {
            let k = (p2[1] * t[1] + t[0] * p2[0]) + t[2] * p2[2];
            let k2 = k + k;
            if k2.abs() > RESNOR {
                let p3 = self.held_d(3);
                let m = (p3[0] * t[0] + p3[1] * t[1]) + p3[2] * t[2];
                out[1] = [
                    (p3[0] - m * t[0]) / k2,
                    (p3[1] - m * t[1]) / k2,
                    (p3[2] - m * t[2]) / k2,
                ];
                return (1, out);
            }
        }
        (0, out)
    }

    /// Moves the point to the parameter of the curve point nearest `x`, starting from where it
    /// is, and returns whether `|(x − P)·P′|` ended below the absolute resolution.
    ///
    /// - **Straight lines** are solved directly, `t = ((x − R)·D)/s`, and always succeed; the
    ///   point then has no side.
    /// - **Other curves:** Newton steps on `f = (x − P)·P′`, with `f′ = (x − P)·P″ − |P′|²`.
    ///   A step is `−f/f′`, or a tenth of the range length against the sign of `f·f′` when that
    ///   would be longer. It stops when `f` is zero, when the last step was no longer than
    ///   `1e-10` times the range length, or when both `|f|` and `|f′|` are below `1e-11`, and
    ///   then undoes a last step that made `|f|` worse.
    /// - **Hand-over:** after five steps, when a step makes `|f|` worse, or where `P′`
    ///   vanishes, it goes back to the start and runs the tangent search instead; it also runs
    ///   the tangent search, from where it stopped, when `|f|` did not end below the absolute
    ///   resolution.
    // The negated comparisons keep the kernel's outcome for NaN.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub(crate) fn relax(&mut self, x: [f64; 3]) -> bool {
        if let KernelCurve::Straight {
            root,
            direction,
            scale,
            ..
        } = self.curve
        {
            let t = (((x[1] - root.y) * direction.y + (x[0] - root.x) * direction.x)
                + (x[2] - root.z) * direction.z)
                / scale;
            self.overwrite(t, 0);
            return true;
        }
        let l = self.range_length();
        let max_step = l * 0.1;
        let t0 = self.t;
        let mut step = NULL_VALUE;
        let mut af = LARGE_VALUE;
        let mut prev;
        let mut iter = 0;
        let exit = loop {
            prev = af;
            if self.count() < 2 && self.get_data(2) < 2 {
                break Exit::Stop;
            }
            let p1 = self.held_d(1);
            if is_zero(p1, RESMCH) {
                break Exit::Restart;
            }
            self.ensure(0);
            let p = self.held_p();
            let d = [x[0] - p[0], x[1] - p[1], x[2] - p[2]];
            let f = (d[1] * p1[1] + d[0] * p1[0]) + d[2] * p1[2];
            af = f.abs();
            if af == 0.0 {
                break Exit::Stop;
            }
            if iter > 0 && !(step.abs() > (RESNOR * l).abs()) {
                break Exit::Undo;
            }
            if iter == RELAX_STEPS || (iter > 0 && af > prev) {
                break Exit::Restart;
            }
            let s2 = (p1[0] * p1[0] + p1[1] * p1[1]) + p1[2] * p1[2];
            let p2 = self.held_d(2);
            let g = ((d[1] * p2[1] + d[0] * p2[0]) + d[2] * p2[2]) - s2;
            if RESMCH > g.abs() && RESMCH > af {
                break Exit::Stop;
            }
            step = if af > g.abs() * max_step {
                if 0.0 > g * f { max_step } else { -max_step }
            } else {
                -f / g
            };
            let t = self.t + step;
            self.overwrite(t, self.side);
            iter += 1;
        };
        match exit {
            Exit::Restart => {
                self.overwrite(t0, self.side);
                return self.tangent_search(x);
            }
            Exit::Stop if iter == 0 => {}
            Exit::Stop | Exit::Undo => {
                if af > prev {
                    let t = self.t - step;
                    self.overwrite(t, self.side);
                }
            }
        }
        if RESABS > af {
            true
        } else {
            self.tangent_search(x)
        }
    }

    /// Point inversion's fallback: Newton steps on `f = (x − P)·T` with the unit tangent `T`,
    /// `f′ = (x − P)·T′ − T·P′`, for at most a hundred steps. A step that makes `|f|` worse is
    /// shortened by `|f_prev| / (|f_prev| + |f|)` up to ten times; where only one derivative can
    /// be evaluated the last step is halved instead. Returns whether `|f|` ended below the
    /// absolute resolution.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    fn tangent_search(&mut self, x: [f64; 3]) -> bool {
        let l = self.range_length();
        let max_step = l * 0.1;
        let mut step = max_step;
        let mut af = LARGE_VALUE;
        let mut prev;
        let mut iter = 0;
        let exit = 'search: loop {
            prev = af;
            let mut navail = if self.count() < 2 {
                let n = self.get_data(2);
                if n < 1 {
                    break Exit::Stop;
                }
                n
            } else {
                2
            };
            let mut tu = self.tangent();
            self.ensure(0);
            let p = self.held_p();
            let mut d = [x[0] - p[0], x[1] - p[1], x[2] - p[2]];
            let mut f = (d[1] * tu[1] + d[0] * tu[0]) + d[2] * tu[2];
            af = f.abs();
            if af == 0.0 {
                break Exit::Stop;
            }
            if iter > 0 && !(step.abs() > (RESNOR * l).abs()) {
                break Exit::Undo;
            }
            if iter == TANGENT_SEARCH_STEPS {
                break Exit::Undo;
            }
            if iter > 0 && af > prev {
                let t_prev = self.t - step;
                let mut tries = 0;
                while af > prev {
                    step *= prev / (prev + af);
                    if !(step.abs() > RESNOR) {
                        self.overwrite(t_prev, self.side);
                        break;
                    }
                    self.overwrite(t_prev + step, self.side);
                    if self.count() < 2 {
                        navail = self.get_data(2);
                        if navail < 1 {
                            break;
                        }
                    } else {
                        navail = 2;
                    }
                    self.ensure(0);
                    let p = self.held_p();
                    d = [x[0] - p[0], x[1] - p[1], x[2] - p[2]];
                    tu = self.tangent();
                    tries += 1;
                    f = (d[1] * tu[1] + d[0] * tu[0]) + d[2] * tu[2];
                    af = f.abs();
                    if tries >= DAMPING_TRIES {
                        break;
                    }
                }
                if af > prev {
                    self.overwrite(t_prev, self.side);
                    af = prev;
                    break 'search Exit::Undo;
                }
                if af == 0.0 || !(step.abs() > RESNOR) {
                    break 'search Exit::Undo;
                }
            }
            if navail <= 1 {
                step *= 0.5;
            } else {
                let tt = self.tangent_rate();
                self.ensure(1);
                let p1 = self.held_d(1);
                let g = ((d[1] * tt[1] + d[0] * tt[0]) + d[2] * tt[2])
                    - ((tu[1] * p1[1] + tu[0] * p1[0]) + tu[2] * p1[2]);
                if af > g.abs() * max_step {
                    if !(af > RESNOR) {
                        break Exit::Stop;
                    }
                    step = if 0.0 > g * f { max_step } else { -max_step };
                } else {
                    step = -f / g;
                }
            }
            let t = self.t + step;
            self.overwrite(t, self.side);
            iter += 1;
        };
        match exit {
            Exit::Stop if iter == 0 => {}
            _ => {
                if af > prev {
                    let t = self.t - step;
                    self.overwrite(t, self.side);
                }
            }
        }
        RESABS > af
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kernel::interval::Interval;
    use cw_math::{Point3, Vector3};

    fn circle() -> KernelCurve {
        KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        }
    }

    #[test]
    fn circle_tangent_and_curvature() {
        let c = circle();
        let mut v = Cvec::new(&c, 0.0, 0);
        assert_eq!(v.p(), [2.0, 0.0, 0.0]);
        assert_eq!(v.tangent(), [0.0, 1.0, 0.0]);
        let k = v.curvature();
        assert!((k[0] + 0.5).abs() < 1e-15 && k[1].abs() < 1e-15 && k[2] == 0.0);
        assert_eq!(v.evaluated(), Some(2));
    }

    #[test]
    fn stopped_line_takes_its_tangent_from_the_second_derivative() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 0.0,
            subset: Interval::unbounded(),
        };
        let mut v = Cvec::new(&l, 0.5, -1);
        assert_eq!(v.tangent(), [0.0; 3]);
        assert_eq!(v.curvature(), [0.0; 3]);
    }

    #[test]
    fn circle_tangent_rate_points_to_the_centre() {
        let c = circle();
        let t = 0.7f64;
        let mut v = Cvec::new(&c, t, 0);
        let r = v.tangent_rate();
        assert!((r[0] + t.cos()).abs() < 1e-15 && (r[1] + t.sin()).abs() < 1e-15);
        assert_eq!(r[2], 0.0);
    }

    #[test]
    fn relax_finds_the_nearest_circle_point() {
        let c = circle();
        let x = [3.0 * 0.7f64.cos(), 3.0 * 0.7f64.sin(), 0.5];
        let mut v = Cvec::new(&c, 0.3, 0);
        assert!(v.relax(x));
        assert!((v.t - 0.7).abs() < 1e-12);
        let mut w = Cvec::new(&c, 0.3, 0);
        assert!(w.tangent_search(x));
        assert!((w.t - 0.7).abs() < 1e-9);
    }

    #[test]
    fn relax_solves_straight_lines_directly() {
        let l = KernelCurve::Straight {
            root: Point3::new(1.0, 0.0, 0.0),
            direction: Vector3::new(0.0, 1.0, 0.0),
            scale: 2.0,
            subset: Interval::unbounded(),
        };
        let mut v = Cvec::new(&l, 0.0, 1);
        assert!(v.relax([5.0, 3.0, 1.0]));
        assert_eq!((v.t, v.side), (1.5, 0));
    }

    #[test]
    fn stopped_line_has_no_tangent_rate() {
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 0.0,
            subset: Interval::unbounded(),
        };
        let mut v = Cvec::new(&l, 0.5, 0);
        assert_eq!(v.tangent_rate(), [0.0; 3]);
        assert_eq!(v.tangents().0, -1);
    }

    #[test]
    fn unit_vectors_need_a_squared_length_of_1e_20() {
        assert_eq!(normalise([1e-10, 0.0, 0.0]), [1.0, 0.0, 0.0]);
        assert_eq!(normalise([9e-11, 0.0, 0.0]), [0.0; 3]);
    }
}
