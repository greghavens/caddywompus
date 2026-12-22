//! Shared evaluation of circles, arcs, ellipses and elliptical arcs in 2D and 3D.
//!
//! Every circular or elliptical curve is evaluated as `C(t) = c + cos(t)·A + sin(t)·B`, where
//! `A` and `B` are the scaled first and second axes (the major and minor axis for an ellipse,
//! the reference direction and its quarter turn times the radius for a circle).

use std::f64::consts::TAU;

use cw_math::eval::CurveDerivatives;
use cw_math::{EuclideanPoint, EuclideanVector};

/// A parametric conic `c + cos(t)·a + sin(t)·b`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Conic<P: EuclideanPoint> {
    pub center: P,
    pub a: P::Vector,
    pub b: P::Vector,
}

impl<P: EuclideanPoint> Conic<P> {
    /// Point and derivatives up to `order` at `t`.
    #[inline]
    pub fn eval(&self, t: f64, order: usize) -> CurveDerivatives<P, P::Vector> {
        let (s, c) = t.sin_cos();
        let pc = self.a * c + self.b * s;
        let mut d = CurveDerivatives::at(self.center + pc);
        if order >= 1 {
            let d1 = self.b * c - self.a * s;
            d.d1 = d1;
            if order >= 2 {
                d.d2 = -pc;
                if order >= 3 {
                    d.d3 = -d1;
                }
            }
        }
        d
    }

    /// Point at `t`.
    #[inline]
    pub fn point(&self, t: f64) -> P {
        let (s, c) = t.sin_cos();
        self.center + (self.a * c + self.b * s)
    }

    /// True when the two axes are perpendicular (every conic except the image of one under a
    /// shear or a non-uniform scale).
    #[inline]
    fn axes_perpendicular(&self) -> bool {
        let (la, lb) = (self.a.length(), self.b.length());
        self.a.dot(self.b).abs() <= 1e-12 * la * lb
    }

    /// Local coordinates of `p` along the unit first and second axes (the projection onto the
    /// conic's plane).
    #[inline]
    fn local(&self, p: P) -> (f64, f64, f64, f64) {
        let ra = self.a.length();
        let rb = self.b.length();
        let d = p - self.center;
        let x = if ra > 0.0 { d.dot(self.a) / ra } else { 0.0 };
        let y = if rb > 0.0 { d.dot(self.b) / rb } else { 0.0 };
        (ra, rb, x, y)
    }

    /// Angle in `[0, 2π)` of the closest point of the full conic to `p`. Perpendicular axes
    /// use the closed-form ellipse projection; oblique axes (the image of a conic under a
    /// shear) search the whole turn.
    #[inline]
    pub fn closest_angle(&self, p: P) -> f64 {
        if !self.axes_perpendicular() {
            let t = self.closest_parameter_in(p, 0.0, TAU);
            return crate::conventions::normalize_angle(t);
        }
        let (ra, rb, x, y) = self.local(p);
        let t = ellipse_closest_angle(ra, rb, x, y);
        crate::conventions::normalize_angle(t)
    }

    /// Parameter in `[lo, hi]` (with `hi − lo <= 2π`) of the closest point of the arc to `p`.
    pub fn closest_parameter_in(&self, p: P, lo: f64, hi: f64) -> f64 {
        if self.axes_perpendicular() {
            let global = self.closest_angle(p);
            let mapped = lo + (global - lo).rem_euclid(TAU);
            if mapped <= hi {
                return mapped;
            }
        }
        // The global closest point is outside the arc: compare both ends with the local minima
        // found from seeds spread over the arc.
        let mut best = lo;
        let mut best_d = p.distance_squared_to(self.point(lo));
        let mut consider = |t: f64| {
            let d = p.distance_squared_to(self.point(t));
            if d < best_d {
                best_d = d;
                best = t;
            }
        };
        consider(hi);
        const SEEDS: usize = 8;
        for i in 0..=SEEDS {
            let t0 = lo + (hi - lo) * (i as f64) / (SEEDS as f64);
            consider(self.newton_closest(p, t0, lo, hi));
        }
        best
    }

    /// Newton iteration on `(C(t) − p)·C'(t) = 0`, clamped to `[lo, hi]`.
    fn newton_closest(&self, p: P, mut t: f64, lo: f64, hi: f64) -> f64 {
        for _ in 0..40 {
            let d = self.eval(t, 2);
            let r = d.point - p;
            let f = r.dot(d.d1);
            let fp = d.d1.length_squared() + r.dot(d.d2);
            if fp.is_nan() || fp <= 0.0 {
                break;
            }
            let next = (t - f / fp).clamp(lo, hi);
            if (next - t).abs() <= 4.0 * f64::EPSILON * t.abs().max(1.0) {
                return next;
            }
            t = next;
        }
        t
    }
}

/// Angle `t` of the point `(ra cos t, rb sin t)` of an axis-aligned ellipse closest to `(x, y)`.
///
/// Robust bisection on the stationarity condition (after Eberly), exact for points on the
/// axes and at the centre. Works for any non-negative radii; a degenerate ellipse (a radius of
/// zero) is treated as a segment.
pub(crate) fn ellipse_closest_angle(ra: f64, rb: f64, x: f64, y: f64) -> f64 {
    if ra <= 0.0 && rb <= 0.0 {
        return 0.0;
    }
    if rb <= 0.0 {
        // Segment along the first axis.
        return (x / ra).clamp(-1.0, 1.0).acos();
    }
    if ra <= 0.0 {
        return (y / rb).clamp(-1.0, 1.0).asin();
    }
    // Work in the first quadrant with e0 >= e1.
    let swap = rb > ra;
    let (e0, e1, y0, y1) = if swap {
        (rb, ra, y.abs(), x.abs())
    } else {
        (ra, rb, x.abs(), y.abs())
    };
    let (x0, x1) = closest_first_quadrant(e0, e1, y0, y1);
    let (px, py) = if swap { (x1, x0) } else { (x0, x1) };
    let px = px.copysign(x);
    let py = py.copysign(y);
    (py / rb).atan2(px / ra)
}

/// Closest point `(x0, x1)` on `x0²/e0² + x1²/e1² = 1` to `(y0, y1)`, all in the first quadrant,
/// `e0 >= e1 > 0`.
fn closest_first_quadrant(e0: f64, e1: f64, y0: f64, y1: f64) -> (f64, f64) {
    if y1 > 0.0 {
        if y0 > 0.0 {
            let z0 = y0 / e0;
            let z1 = y1 / e1;
            let g = z0 * z0 + z1 * z1 - 1.0;
            if g != 0.0 {
                let r0 = (e0 / e1) * (e0 / e1);
                let sbar = root_of_stationarity(r0, z0, z1, g);
                (r0 * y0 / (sbar + r0), y1 / (sbar + 1.0))
            } else {
                (y0, y1)
            }
        } else {
            (0.0, e1)
        }
    } else {
        let numer0 = e0 * y0;
        let denom0 = e0 * e0 - e1 * e1;
        if numer0 < denom0 {
            let xde0 = numer0 / denom0;
            (e0 * xde0, e1 * (1.0 - xde0 * xde0).max(0.0).sqrt())
        } else {
            (e0, 0.0)
        }
    }
}

fn root_of_stationarity(r0: f64, z0: f64, z1: f64, g: f64) -> f64 {
    let n0 = r0 * z0;
    let mut s0 = z1 - 1.0;
    let mut s1 = if g < 0.0 { 0.0 } else { n0.hypot(z1) - 1.0 };
    let mut s = 0.0;
    for _ in 0..1100 {
        s = 0.5 * (s0 + s1);
        if s == s0 || s == s1 {
            break;
        }
        let ratio0 = n0 / (s + r0);
        let ratio1 = z1 / (s + 1.0);
        let gs = ratio0 * ratio0 + ratio1 * ratio1 - 1.0;
        if gs > 0.0 {
            s0 = s;
        } else if gs < 0.0 {
            s1 = s;
        } else {
            break;
        }
    }
    s
}

/// The orientation test of the circular arc length: the component of `a × b` along the
/// conic's normal `A × B` (first axis cross second axis). Only its sign is used; a negative
/// value means `b` lies clockwise of `a` about the normal.
pub(crate) trait ConicTurn: Sized {
    /// `(a × b)·(axis_a × axis_b)`.
    fn turn(a: Self, b: Self, axis_a: Self, axis_b: Self) -> f64;
}

impl ConicTurn for cw_math::Vector2 {
    #[inline]
    fn turn(a: Self, b: Self, axis_a: Self, axis_b: Self) -> f64 {
        a.cross(b) * axis_a.cross(axis_b)
    }
}

impl ConicTurn for cw_math::Vector3 {
    #[inline]
    fn turn(a: Self, b: Self, axis_a: Self, axis_b: Self) -> f64 {
        a.cross(b).dot(axis_a.cross(axis_b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point2, Vector2};
    use std::f64::consts::{FRAC_PI_2, PI};

    #[test]
    fn closest_angles() {
        assert_eq!(ellipse_closest_angle(2.0, 1.0, 5.0, 0.0), 0.0);
        assert_eq!(ellipse_closest_angle(2.0, 1.0, 0.0, 5.0), FRAC_PI_2);
        assert_eq!(ellipse_closest_angle(2.0, 1.0, -5.0, 0.0), PI);
        assert_eq!(ellipse_closest_angle(1.0, 1.0, 1.0, 1.0), PI / 4.0);
        // Point on the ellipse.
        let t = 0.7f64;
        let got = ellipse_closest_angle(3.0, 1.5, 3.0 * t.cos(), 1.5 * t.sin());
        assert!((got - t).abs() < 1e-14);
        // Minor larger than major works too.
        let got = ellipse_closest_angle(1.5, 3.0, 1.5 * t.cos(), 3.0 * t.sin());
        assert!((got - t).abs() < 1e-14);
        // Inside, near the centre on the major axis.
        let got = ellipse_closest_angle(2.0, 1.0, 0.1, 0.0);
        let c = Conic {
            center: Point2::ORIGIN,
            a: Vector2::new(2.0, 0.0),
            b: Vector2::new(0.0, 1.0),
        };
        let p = c.point(got);
        // Brute force check.
        let q = Point2::new(0.1, 0.0);
        let mut best = f64::MAX;
        for i in 0..100_000 {
            let tt = TAU * i as f64 / 100_000.0;
            best = best.min(q.distance_to(c.point(tt)));
        }
        assert!((q.distance_to(p) - best).abs() < 1e-9);
    }

    #[test]
    fn arc_closest() {
        let c = Conic {
            center: Point2::ORIGIN,
            a: Vector2::new(1.0, 0.0),
            b: Vector2::new(0.0, 1.0),
        };
        // Arc over [0, π/2]: the point at angle π is nearer the end at π/2 than the start.
        let t = c.closest_parameter_in(Point2::new(-1.0, 0.0), 0.0, FRAC_PI_2);
        assert_eq!(t, FRAC_PI_2);
        let t = c.closest_parameter_in(Point2::new(1.0, -0.1), 0.0, FRAC_PI_2);
        assert_eq!(t, 0.0);
        let t = c.closest_parameter_in(Point2::new(0.0, 2.0), 0.0, FRAC_PI_2);
        assert_eq!(t, FRAC_PI_2);
        // Oblique axes: the closest point is found by search.
        let sheared = Conic {
            center: Point2::ORIGIN,
            a: Vector2::new(1.0, 0.0),
            b: Vector2::new(1.0, 1.0),
        };
        let q = sheared.point(1.0);
        assert!((sheared.closest_angle(q) - 1.0).abs() < 1e-9);
    }
}
