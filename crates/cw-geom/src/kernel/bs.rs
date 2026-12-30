//! The kernel's B-spline forms of its curves, as it makes them to hand a curve to the spline
//! code: a straight becomes one degree-1 span, an ellipse a chain of rational quadratic arcs,
//! and a spline curve its own spline cut to the range.
//!
//! - **Short ranges:** a range whose length times the curve's speed at its middle is under
//!   `10 · resabs` is widened about its middle to `10 · resabs` of length (the spline curve
//!   under `1.1 · resabs`).
//! - **Ellipse arcs:** a turn of at most π/2 (to `1e-10`) is one arc, at most π two, at most
//!   3π/2 three, and more four, cut at equal angles. Each arc runs from `P₀` to `P₁` through
//!   the meeting point `X` of the unit end tangents, which must exist (tangents not parallel to
//!   `1e-10`, nearest points under `1e-6` apart). With `S` the point at the middle angle and
//!   `n` the unit normal of the three control points, the middle weight is
//!   `|d₂| / (2·√(|d₀|·|d₁|))` for the determinants `d₀ = [n, P₁−S, X−S]`,
//!   `d₁ = [n, X−S, P₀−S]` and `d₂ = [n, P₀−S, P₁−S]`; 1 when the denominator is 0 or not over
//!   `|d₂|·1e-10`, and exactly 1 within `1e-10` of it. The arcs' knots are their angles.

use super::curve::KernelCurve;
use super::cvec::RESABS;

/// A point or vector of three components; a parameter-space curve keeps z at 0.
type V = [f64; 3];

/// A B-spline curve in the kernel's form: clamped knots, control points and, when rational,
/// one weight per control point.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BsCurve {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub ctrl: Vec<V>,
    pub weights: Option<Vec<f64>>,
    pub closed: bool,
    pub periodic: bool,
}

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `b + a`, component by component, as the kernel adds.
fn add(a: V, b: V) -> V {
    [b[0] + a[0], b[1] + a[1], b[2] + a[2]]
}

/// `s₂·v₂ + s₁·v₁`.
fn lin(s1: f64, v1: V, s2: f64, v2: V) -> V {
    [
        s2 * v2[0] + s1 * v1[0],
        s2 * v2[1] + s1 * v1[1],
        s2 * v2[2] + s1 * v1[2],
    ]
}

/// `a + s·b`.
fn axpy(a: V, s: f64, b: V) -> V {
    [a[0] + s * b[0], a[1] + s * b[1], a[2] + s * b[2]]
}

fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The distance from `a` to `b`, squares summed `x, y, z`.
fn dist(a: V, b: V) -> f64 {
    let d = sub(b, a);
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// The unit vector along `a`; `None` for the zero vector.
fn unit(a: V) -> Option<V> {
    let l2 = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    if l2 == 0.0 {
        return None;
    }
    let r = 1.0 / l2.sqrt();
    Some([r * a[0], r * a[1], r * a[2]])
}

/// `a × b`.
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        b[1] * a[0] - a[1] * b[0],
    ]
}

/// The determinant of the rows `a, b, c`, summed as the kernel sums it.
fn det(a: V, b: V, c: V) -> f64 {
    (c[0] * b[2] - b[0] * c[2]) * a[1]
        + (c[2] * b[1] - c[1] * b[2]) * a[0]
        + (b[0] * c[1] - c[0] * b[1]) * a[2]
}

/// The point midway between the nearest points of the lines `p₀ + s·t₀` and `p₁ + u·t₁` (unit
/// directions), when the lines are not parallel to `1e-10` and pass under `1e-6` apart.
fn tangent_meet(p0: V, t0: V, p1: V, t1: V) -> Option<V> {
    let c = dot(t0, t1);
    let den = 1.0 - c * c;
    let parallel = den.abs() < 1e-10;
    let (s, u) = if !parallel {
        (
            dot(sub(p1, p0), axpy(t0, -c, t1)) / den,
            dot(sub(p0, p1), axpy(t1, -c, t0)) / den,
        )
    } else {
        (dot(sub(p1, p0), t0) * 0.5, dot(sub(p0, p1), t1) * 0.5)
    };
    let q0 = axpy(p0, s, t0);
    let q1 = axpy(p1, u, t1);
    let d = dist(q0, q1);
    (!parallel && d < 1e-6).then(|| {
        [
            (q1[0] + q0[0]) * 0.5,
            (q1[1] + q0[1]) * 0.5,
            (q1[2] + q0[2]) * 0.5,
        ]
    })
}

/// The middle weight of the conic arc from `p0` to `p1` with tangents meeting at `x` and
/// passing through `s`.
fn conic_weight(p0: V, x: V, p1: V, s: V) -> f64 {
    let c = cross(sub(p0, x), sub(p1, x));
    // Zero when the squares, summed in turn onto −1e-22, never pass 0.
    let mut acc = -1e-11 * 1e-11;
    let zero = c.iter().all(|v| {
        acc += v * v;
        acc <= 0.0
    });
    let n = if zero {
        [0.0, 0.0, 1.0]
    } else {
        unit(c).unwrap_or([0.0, 0.0, 1.0])
    };
    let a = sub(p1, s);
    let b = sub(x, s);
    let c = sub(p0, s);
    let d0 = det(n, a, b);
    let d1 = det(n, b, c);
    let d2 = det(n, c, a);
    let q = (d1.abs() * d0.abs()).sqrt();
    let q = q + q;
    let w = if q != 0.0 && d2.abs() * 1e-10 < q {
        d2.abs() / q
    } else {
        1.0
    };
    if (0.9999999999..=1.0000000001).contains(&w) {
        1.0
    } else {
        w
    }
}

/// One rational quadratic arc of the ellipse with centre `c`, major axis `m` and minor axis
/// `n` over the angles `a` to `b`.
fn ellipse_arc(c: V, m: V, n: V, a: f64, b: f64) -> Option<(V, V, V, f64)> {
    let (sa, ca) = (cw_math::libm::sin(a), cw_math::libm::cos(a));
    let p0 = add(c, lin(ca, m, sa, n));
    let (sb, cb) = (cw_math::libm::sin(b), cw_math::libm::cos(b));
    let p1 = add(c, lin(cb, m, sb, n));
    let t0 = unit(lin(-sa, m, ca, n))?;
    let t1 = unit(lin(-sb, m, cb, n))?;
    let x = tangent_meet(p0, t0, p1, t1)?;
    let h = (b + a) * 0.5;
    let s = add(c, lin(cw_math::libm::cos(h), m, cw_math::libm::sin(h), n));
    Some((p0, x, p1, conic_weight(p0, x, p1, s)))
}

/// The arcs' break angles from `a` to `b`.
fn arc_breaks(a: f64, b: f64) -> Option<Vec<f64>> {
    let d = (a - b).abs();
    if d <= 1e-10 {
        return None;
    }
    Some(if d <= 1.5707963268948966 {
        vec![a, b]
    } else if d <= 3.141592653689793 {
        vec![a, (a + b) * 0.5, b]
    } else if d <= 4.71238898048469 {
        vec![a, (a + a + b) / 3.0, (b + b + a) / 3.0, b]
    } else {
        let b = if d > std::f64::consts::TAU {
            if b <= a {
                a - std::f64::consts::TAU
            } else {
                a + std::f64::consts::TAU
            }
        } else {
            b
        };
        vec![
            a,
            (a * 3.0 + b) * 0.25,
            (a + b) * 0.5,
            (b * 3.0 + a) * 0.25,
            b,
        ]
    })
}

/// Widens `[t0, t1]` about its middle to `10 · resabs` of length at `speed` when shorter.
fn widen(t0: f64, t1: f64, speed: f64) -> (f64, f64) {
    let mid = (t1 + t0) * 0.5;
    if speed.abs() <= 1e-11 || (RESABS * 10.0) / speed <= t1 - t0 {
        return (t0, t1);
    }
    if std::f64::consts::PI <= (RESABS * 10.0 * 0.5) / speed {
        return (t0, t1);
    }
    let h = (RESABS * 10.0 * 0.5) / speed;
    (mid - h, h + mid)
}

impl BsCurve {
    /// The kernel's spline form of `curve` over `[t0, t1]`; `None` where it makes none.
    pub(crate) fn make_cur(curve: &KernelCurve, t0: f64, t1: f64) -> Option<Self> {
        match curve {
            KernelCurve::Straight {
                root,
                direction,
                scale,
                ..
            } => {
                let speed = scale * direction.length();
                let (mut a, mut b) = (t0, t1);
                if 1e-11 <= speed && b - a < (RESABS * 10.0) / speed {
                    let mid = (b + a) * 0.5;
                    let h = (RESABS * 10.0 * 0.5) / speed;
                    a = mid - h;
                    b = h + mid;
                }
                let at = |t: f64| {
                    let ts = t * scale;
                    [
                        ts * direction.x + root.x,
                        ts * direction.y + root.y,
                        ts * direction.z + root.z,
                    ]
                };
                Some(Self {
                    degree: 1,
                    knots: vec![a, a, b, b],
                    ctrl: vec![at(a), at(b)],
                    weights: None,
                    closed: false,
                    periodic: false,
                })
            }
            KernelCurve::Ellipse {
                centre,
                normal,
                major,
                ratio,
                ..
            } => {
                let mid = (t0 + t1) * 0.5;
                let speed = {
                    let (_, d) = curve.eval(mid)?;
                    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
                };
                let (a, b) = widen(t0, t1, speed);
                let c = [centre.x, centre.y, centre.z];
                let m = [major.x, major.y, major.z];
                let (nn, mm) = ([normal.x, normal.y, normal.z], m);
                let minor = [
                    (nn[1] * mm[2] - nn[2] * mm[1]) * ratio,
                    (nn[2] * mm[0] - nn[0] * mm[2]) * ratio,
                    (nn[0] * mm[1] - nn[1] * mm[0]) * ratio,
                ];
                let breaks = arc_breaks(a, b)?;
                let mut knots = vec![breaks[0]; 3];
                let mut ctrl = Vec::new();
                let mut weights = Vec::new();
                for w in breaks.windows(2) {
                    let (p0, x, p1, wt) = ellipse_arc(c, m, minor, w[0], w[1])?;
                    if ctrl.is_empty() {
                        ctrl.push(p0);
                        weights.push(1.0);
                    }
                    ctrl.extend([x, p1]);
                    weights.extend([wt, 1.0]);
                    knots.extend([w[1], w[1]]);
                }
                knots.push(*breaks.last()?);
                let (first, last) = (ctrl[0], *ctrl.last()?);
                let d = sub(last, first);
                let closed = d.iter().all(|v| v.abs() <= 1e-12) && dot(d, d) <= 1e-24;
                Some(Self {
                    degree: 2,
                    knots,
                    ctrl,
                    weights: Some(weights),
                    closed,
                    periodic: closed,
                })
            }
            KernelCurve::Evaluated { .. } => None,
            KernelCurve::Spline { curve: nc, .. } => {
                let mid = (t0 + t1) * 0.5;
                let d = nc.eval_at(mid, 1);
                let speed = (d[1][0] * d[1][0] + d[1][1] * d[1][1] + d[1][2] * d[1][2]).sqrt();
                let (mut a, mut b) = (t0, t1);
                if (b - a) * speed < RESABS * 1.1 && speed > (RESABS * 10.0) / 100.0 {
                    let h = (RESABS * 10.0 * 0.5) / speed;
                    a = mid - h;
                    b = h + mid;
                }
                if b < a {
                    std::mem::swap(&mut a, &mut b);
                }
                let r = nc.parameter_range();
                let cut = if a <= r.start && r.end <= b {
                    nc.clone()
                } else {
                    nc.extract(a.max(r.start), b.min(r.end)).ok()?
                };
                let data = cut.get_data();
                Some(Self {
                    degree: data.degree,
                    knots: data.knots.clone(),
                    ctrl: data
                        .control_points
                        .iter()
                        .map(|p| [p.x, p.y, p.z])
                        .collect(),
                    weights: data.is_rational.then(|| data.weights.clone()),
                    closed: cut.is_closed(),
                    periodic: cut.is_periodic(),
                })
            }
        }
    }

    /// Maps every control point through `f`; weights stay.
    pub(crate) fn transform(&mut self, f: impl Fn(V) -> V) {
        for p in &mut self.ctrl {
            *p = f(*p);
        }
    }

    /// The parameter range `[first knot, last knot]` of the clamped knots.
    pub(crate) fn range(&self) -> (f64, f64) {
        (
            self.knots[self.degree],
            self.knots[self.knots.len() - 1 - self.degree],
        )
    }

    /// The point at `t`, by de Boor's algorithm on the weighted points.
    pub(crate) fn eval(&self, t: f64) -> V {
        let p = self.degree;
        let n = self.ctrl.len();
        let (lo, hi) = self.range();
        let t = t.clamp(lo, hi);
        let mut k = p;
        while k + 1 < n && self.knots[k + 1] <= t {
            k += 1;
        }
        let w = |i: usize| self.weights.as_ref().map_or(1.0, |w| w[i]);
        let mut d: Vec<[f64; 4]> = (0..=p)
            .map(|j| {
                let i = k - p + j;
                let wi = w(i);
                let c = self.ctrl[i];
                [c[0] * wi, c[1] * wi, c[2] * wi, wi]
            })
            .collect();
        for r in 1..=p {
            for j in (r..=p).rev() {
                let i = k - p + j;
                let den = self.knots[i + p + 1 - r] - self.knots[i];
                let al = if den == 0.0 {
                    0.0
                } else {
                    (t - self.knots[i]) / den
                };
                for c in 0..4 {
                    d[j][c] = (1.0 - al) * d[j - 1][c] + al * d[j][c];
                }
            }
        }
        let h = d[p];
        [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kernel::interval::Interval;
    use cw_math::{Point3, Vector3};

    fn circle() -> KernelCurve {
        KernelCurve::Ellipse {
            centre: Point3::new(1.0, 2.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        }
    }

    #[test]
    fn arcs_split_by_quarter_turns() {
        let pi = std::f64::consts::PI;
        assert_eq!(arc_breaks(0.0, 1.0).map(|b| b.len()), Some(2));
        assert_eq!(arc_breaks(0.0, pi).map(|b| b.len()), Some(3));
        assert_eq!(arc_breaks(0.0, 4.0).map(|b| b.len()), Some(4));
        assert_eq!(arc_breaks(-pi, pi).map(|b| b.len()), Some(5));
        assert_eq!(arc_breaks(0.0, 0.0), None);
    }

    #[test]
    fn full_circle_is_four_exact_arcs() {
        let pi = std::f64::consts::PI;
        let c = circle();
        let bs = BsCurve::make_cur(&c, -pi, pi).unwrap();
        assert_eq!(bs.ctrl.len(), 9);
        assert!(bs.closed);
        let w = bs.weights.as_ref().unwrap();
        assert!((w[1] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-12);
        for k in 0..=40 {
            let t = -pi + 2.0 * pi * f64::from(k) / 40.0;
            let p = bs.eval(t);
            let r = ((p[0] - 1.0).powi(2) + (p[1] - 2.0).powi(2)).sqrt();
            assert!((r - 2.0).abs() < 1e-12, "{t} {r}");
        }
        let p = bs.eval(pi / 2.0);
        assert!((p[0] - 1.0).abs() < 1e-12 && (p[1] - 4.0).abs() < 1e-12);
    }

    #[test]
    fn straight_is_one_span_over_its_range() {
        let s = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 2.0,
            subset: Interval::unbounded(),
        };
        let bs = BsCurve::make_cur(&s, 1.0, 3.0).unwrap();
        assert_eq!(bs.ctrl, vec![[2.0, 0.0, 0.0], [6.0, 0.0, 0.0]]);
        assert_eq!(bs.eval(2.0), [4.0, 0.0, 0.0]);
    }
}
