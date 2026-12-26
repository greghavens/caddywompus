//! The exact parameterization of a rolling-ball blend: a ball of fixed radius rolled
//! along two support surfaces. Its surface is stored as a fitted spline, which is what
//! points are evaluated on; this gives the true parameters of a point instead, as the
//! kernel that wrote the blend computes them.
//!
//! - The spine is the path of the ball's centre: the curve where the two supports,
//!   each offset by the radius, meet. A spine point at parameter `t` is the fitted spine's
//!   point there, moved onto both offset supports within the plane normal to the fitted
//!   spine's tangent.
//! - The section at `t` is the circular arc about the spine point from its foot on the
//!   first support to its foot on the second.
//! - A point's `v` is the spine parameter whose section plane holds it; its `u` is its
//!   angle about the spine point from the first foot, as a fraction of the arc's angle.
//! - A point on the blend (within the absolute tolerance of its foot) has its `u` held
//!   to the arc and, unless the blend is periodic along the spine, its `v` held to the
//!   spine's range. A point off the blend takes the parameters of its closest point,
//!   neither held: a point just past an edge gets a `u` just below 0 or above 1.

use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::Surface;

/// The kernel's parameter tolerance.
const RESNOR: f64 = 1e-10;
/// The kernel's machine-resolution tolerance.
const RESMCH: f64 = 1e-11;
/// The kernel's absolute (distance) tolerance.
const RESABS: f64 = 1e-6;

/// A rolling-ball blend: its two supports, the ball's radius on each, and the fitted
/// spine (the curve the ball's centre runs along).
#[derive(Clone, Debug, PartialEq)]
pub struct RollingBall {
    /// The supports; `u = 0` lies on the first, `u = 1` on the second.
    pub supports: [Surface; 2],
    /// The ball's radius measured from each support (its magnitude; the side is the
    /// side the spine lies on).
    pub radii: [f64; 2],
    /// The fitted spine. A periodic spine is evaluated with its parameter wrapped into its
    /// range, and a spine parameter found past an end is kept as found.
    pub spine: NurbsCurve3,
    /// The blend is periodic along the spine: a point's `v` is never held to the
    /// spine's range.
    pub v_periodic: bool,
    /// The spine's stored safe range, each end `None` when unbounded.
    pub spine_safe_range: (Option<f64>, Option<f64>),
}

/// A point's section: the spine point and the feet on the two supports.
struct Section {
    centre: Point3,
    feet: [Point3; 2],
}

/// The closest point on `s` to `p` and the surface's unit normal there.
fn foot(s: &Surface, p: Point3) -> Option<(Point3, Vector3)> {
    let uv = match s {
        Surface::Nurbs(n) => n.closest_parameters(p),
        other => other.parameter_at_point(p).ok()?,
    };
    let q = s.evaluate(uv, 0).ok()?.point;
    let n = s.normal_at_parameter(uv).ok()?;
    (n.length() > 0.0).then(|| (q, n.normalized()))
}

/// Solves the 3×3 system with rows `a` for `x`.
fn solve(a: [Vector3; 3], b: [f64; 3]) -> Option<Vector3> {
    let det = a[0].dot(a[1].cross(a[2]));
    if det.abs() < 1e-300 {
        return None;
    }
    // Cramer's rule through the adjugate: x = (b0 (a1×a2) + b1 (a2×a0) + b2 (a0×a1)) / det.
    Some((a[1].cross(a[2]) * b[0] + a[2].cross(a[0]) * b[1] + a[0].cross(a[1]) * b[2]) / det)
}

impl RollingBall {
    /// The fitted spine's point and derivatives up to `n` at `t`, wrapped into the
    /// spine's range by whole periods when it is periodic.
    fn spine_at(
        &self,
        t: f64,
        n: usize,
    ) -> Option<cw_math::eval::CurveDerivatives<Point3, Vector3>> {
        let r = self.spine.parameter_range();
        let t = match self.spine.period() {
            Some(period) if period > 0.0 && !(r.start..=r.end).contains(&t) => {
                r.start + (t - r.start).rem_euclid(period)
            }
            _ => t,
        };
        self.spine.evaluate(t, n).ok()
    }

    /// The true spine point at parameter `t`: the fitted point moved onto both offset
    /// supports within the plane normal to the fitted tangent.
    #[must_use]
    pub fn spine_point(&self, t: f64) -> Option<Point3> {
        let d = self.spine_at(t, 1)?;
        let a = d.point;
        let tangent = d.d1;
        if tangent.length() == 0.0 {
            return None;
        }
        let tangent = tangent.normalized();
        // The side of each support the spine lies on.
        let mut target = [0.0; 2];
        for k in 0..2 {
            let (f, n) = foot(&self.supports[k], a)?;
            let side = if (a - f).dot(n) < 0.0 { -1.0 } else { 1.0 };
            target[k] = side * self.radii[k].abs();
        }
        let mut x = a;
        for _ in 0..50 {
            let (f0, n0) = foot(&self.supports[0], x)?;
            let (f1, n1) = foot(&self.supports[1], x)?;
            let r = [
                target[0] - (x - f0).dot(n0),
                target[1] - (x - f1).dot(n1),
                -(x - a).dot(tangent),
            ];
            let step = solve([n0, n1, tangent], r)?;
            x += step;
            if step.length() <= 1e-15 * (1.0 + x.as_vector().length()) {
                break;
            }
        }
        Some(x)
    }

    /// The true spine point at `t` and its first derivative. The point stays on both
    /// offset supports, so its derivative is along the cross of their normals; its part
    /// along the fitted tangent follows from keeping the point in the fitted normal plane.
    fn spine_d1(&self, t: f64) -> Option<(Point3, Vector3)> {
        let c = self.spine_point(t)?;
        let d = self.spine_at(t, 2)?;
        let speed = d.d1.length();
        if speed == 0.0 {
            return None;
        }
        let tan = d.d1 / speed;
        let tan_dot = (d.d2 - tan * tan.dot(d.d2)) / speed;
        let (_, n0) = foot(&self.supports[0], c)?;
        let (_, n1) = foot(&self.supports[1], c)?;
        let dir = n0.cross(n1);
        let along = dir.dot(tan);
        if along == 0.0 {
            return None;
        }
        // d/dt [(C − A)·T] = 0: C'·T = A'·T − (C − A)·T'.
        let want = speed - (c - d.point).dot(tan_dot);
        Some((c, dir * (want / along)))
    }

    /// The spine parameter of the section plane through `p`, relaxed from `start`.
    fn relax(&self, p: Point3, start: f64) -> Option<f64> {
        let mut t = start;
        let r = self.spine.parameter_range();
        let length = (r.end - r.start).abs();
        let h2 = 1e-5 * length.max(1e-12);
        // The kernel's relaxation along a curve: Newton on g(t) = (p − C(t))·C'(t) with
        // g' = (p − C)·C'' − |C'|², each step at most a tenth of the range; it stops once
        // the last step was within the parameter tolerance of the range's length, after
        // five steps, or when |g| grows, and takes back a last step that did not lower |g|.
        let max_step = 0.1 * length;
        let mut prev_abs = f64::MAX;
        let mut step: f64 = 0.0;
        let mut steps = 0;
        let mut cur_abs;
        loop {
            let (c, d1) = self.spine_d1(t)?;
            let g = (p - c).dot(d1);
            cur_abs = g.abs();
            if g == 0.0 {
                break;
            }
            if steps > 0 && step.abs() <= RESNOR * length {
                break;
            }
            if steps == 5 || (steps > 0 && cur_abs > prev_abs) {
                t = start;
                steps = 0;
                break;
            }
            let d2 = (self.spine_d1(t + h2)?.1 - self.spine_d1(t - h2)?.1) / (2.0 * h2);
            let dg = (p - c).dot(d2) - d1.dot(d1);
            if dg.abs() < RESMCH && cur_abs < RESMCH {
                break;
            }
            step = if cur_abs <= dg.abs() * max_step {
                -g / dg
            } else if dg * g >= 0.0 {
                -max_step
            } else {
                max_step
            };
            t += step;
            steps += 1;
            prev_abs = cur_abs;
        }
        if steps > 0 && prev_abs <= cur_abs {
            t -= step;
        }
        Some(t)
    }

    /// The section at spine parameter `t`.
    fn section(&self, t: f64) -> Option<Section> {
        let centre = self.spine_point(t)?;
        let (l, _) = foot(&self.supports[0], centre)?;
        let (r, _) = foot(&self.supports[1], centre)?;
        Some(Section {
            centre,
            feet: [l, r],
        })
    }

    /// The exact point of the blend at `(u, v)`: the section at spine parameter `v`, turned
    /// from the first foot about the spine point by `u` of the arc's angle. `None` when the
    /// section cannot be found.
    #[must_use]
    pub fn point_at(&self, uv: Point2) -> Option<Point3> {
        let s = self.section(uv.y)?;
        let a = s.feet[0] - s.centre;
        let b = s.feet[1] - s.centre;
        let axis = a.cross(b);
        if axis.length() == 0.0 {
            return None;
        }
        let axis = axis.normalized();
        let total = axis.dot(a.cross(b)).atan2(a.dot(b));
        let angle = uv.x * total;
        // Rodrigues' rotation of `a` about `axis` (perpendicular to it).
        let turned = a * angle.cos() + axis.cross(a) * angle.sin();
        Some(s.centre + turned)
    }

    /// `p`'s angle about the section's centre from the first foot, mapped into the arc
    /// where a whole turn brings it there, and the arc's angle; `None` when the feet are
    /// in line with the centre.
    fn angles(s: &Section, p: Point3) -> Option<(f64, f64)> {
        let a = s.feet[0] - s.centre;
        let b = s.feet[1] - s.centre;
        let axis = a.cross(b);
        if axis.length() == 0.0 {
            return None;
        }
        let axis = axis.normalized();
        let total = axis.dot(a.cross(b)).atan2(a.dot(b));
        let q = p - s.centre;
        let mut angle = axis.dot(a.cross(q)).atan2(a.dot(q));
        let turn = std::f64::consts::TAU;
        if angle > 0.5 * total + std::f64::consts::PI {
            angle -= turn;
        }
        if angle < 0.0 && angle + turn <= total {
            angle += turn;
        } else if angle > total && angle - turn >= 0.0 {
            angle -= turn;
        }
        Some((angle, total))
    }

    /// The spine parameter where it starts its search for `p`: `guess`'s `v`, or the
    /// fitted spine's closest point without one.
    fn start(&self, p: Point3, guess: Option<Point2>) -> Option<f64> {
        match guess {
            Some(g) => Some(g.y),
            None => self.spine.parameter_at_point(p).ok(),
        }
    }

    /// The parameters of `p`'s foot on the blend and the foot: `v` held to the spine's
    /// range unless the blend is periodic along it, `u` held to the arc (a point within
    /// the parameter tolerance of an edge's angle, or past it, gets that edge's `u` and
    /// its support foot).
    fn held_foot(&self, p: Point3, guess: Option<Point2>) -> Option<(Point2, Point3)> {
        let mut t = self.relax(p, self.start(p, guess)?)?;
        if !self.v_periodic {
            let r = self.spine.parameter_range();
            if self.spine.period().is_some() {
                // A whole number of periods towards the range's middle.
                let period = r.end - r.start;
                let mid = 0.5 * (r.start + r.end);
                if period > 0.0 {
                    t -= ((t - mid) / period).round() * period;
                }
            }
            if t <= r.start {
                t = r.start;
            } else if t >= r.end {
                t = r.end;
            }
        }
        let s = self.section(t)?;
        let (angle, total) = Self::angles(&s, p)?;
        if total <= RESNOR {
            return Some((Point2::new(guess.map_or(0.0, |g| g.x), t), s.feet[0]));
        }
        if angle >= RESNOR {
            if angle <= total - RESNOR {
                // The arc point at `p`'s angle: `p` moved to the ball's radius within the
                // section plane.
                let mut q = p - s.centre;
                if let Some((_, d)) = self.spine_d1(t)
                    && d.length() > 0.0
                {
                    let tan = d.normalized();
                    q -= tan * q.dot(tan);
                }
                let radius = self.radii[0].abs();
                let q = if q.length() * radius <= RESNOR {
                    s.feet[0] - s.centre
                } else {
                    q.normalized() * radius
                };
                return Some((Point2::new(angle / total, t), s.centre + q));
            }
            return Some((Point2::new(1.0, t), s.feet[1]));
        }
        Some((Point2::new(0.0, t), s.feet[0]))
    }

    /// The true parameters `(u, v)` of `p`, starting the spine search from `guess`'s `v`
    /// (from the fitted spine's closest point without one). A point on the blend, within
    /// the absolute tolerance of its held foot, takes the held parameters; a point off it
    /// takes its closest point's, neither held (unless that spine parameter lies outside
    /// the spine's safe range). `None` when the search fails.
    #[must_use]
    pub fn parameters(&self, p: Point3, guess: Option<Point2>) -> Option<Point2> {
        let (held, foot) = self.held_foot(p, guess)?;
        let d = p - foot;
        let on = d.x.abs() <= RESABS
            && d.y.abs() <= RESABS
            && d.z.abs() <= RESABS
            && d.dot(d) <= RESABS * RESABS;
        if on {
            return Some(held);
        }
        let (lo, hi) = self.spine_safe_range;
        let tol = 1e-11;
        if lo.is_some_and(|l| held.y < l - tol) || hi.is_some_and(|h| held.y > h + tol) {
            return Some(held);
        }
        // The closest point: the section plane through `p` and its angle there, unheld.
        let t = self.relax(p, self.start(p, guess)?)?;
        let s = self.section(t)?;
        let (angle, total) = Self::angles(&s, p)?;
        if total == 0.0 {
            return None;
        }
        Some(Point2::new(angle / total, t))
    }
}
