//! Power-form evaluation of one knot span of a NURBS curve.
//!
//! A [`SpanPoly`] holds one span of a curve's evaluation layout. It expands the span's
//! polynomial about a centre `c` into power coefficients `a[q]` (so the homogeneous curve is
//! `Σ a[q]·(t − c)^q`) and evaluates points and derivatives from them, or evaluates a point
//! directly by de Boor's algorithm. A rational curve works on the weighted control points
//! `(w·x, w·y, w·z, w)`; a non-rational one on `(x, y, z)` with no weight.
//!
//! The centre is the span-selection parameter (see
//! [`curve_span_parameter`](crate::basis::curve_span_parameter)) of the first parameter
//! evaluated after the span was loaded or after a de Boor evaluation, so repeated evaluation
//! through the same object can differ in the last bit from evaluation through a fresh one.

use crate::basis::{curve_span_parameter, find_span};
use crate::curve::{KNOT_TOLERANCE, NurbsCurve};
use crate::point::{ControlPoint, Homogeneous};

/// `n` as a double, computed as an exact integer product while it fits.
fn int_product(factors: impl Iterator<Item = u64>) -> f64 {
    let mut exact: Option<u128> = Some(1);
    let mut approx = 1.0f64;
    for f in factors {
        exact = exact.and_then(|e| e.checked_mul(u128::from(f)));
        approx *= f as f64;
    }
    exact.map_or(approx, |e| e as f64)
}

/// The binomial coefficients `C(n, q)` for `q = 0..=n` built by the running integer rule
/// `f ← f·(n − q + 1) / q`.
fn binomials(n: usize) -> Vec<f64> {
    let mut out = Vec::with_capacity(n + 1);
    let mut f: u128 = 1;
    let mut approx = 1.0f64;
    let mut exact = true;
    out.push(1.0);
    for q in 1..=n {
        let num = (n - q + 1) as u128;
        if exact {
            match f.checked_mul(num) {
                Some(v) => f = v / q as u128,
                None => {
                    exact = false;
                    approx = f as f64;
                }
            }
        }
        if !exact {
            approx = approx * num as f64 / q as f64;
        }
        out.push(if exact { f as f64 } else { approx });
    }
    out
}

/// One cached span of a curve.
#[derive(Clone, Debug, Default)]
pub(crate) struct SpanPoly {
    /// Evaluation-layout span index, `None` before the first load.
    span: Option<usize>,
    /// Centre of the power expansion.
    centre: f64,
    /// True while the power coefficients are valid.
    expanded: bool,
    /// Power coefficients `a[q]`.
    a: Vec<Homogeneous>,
    /// Coefficients of the first, second and third derivative polynomials.
    d: [Vec<Homogeneous>; 3],
}

/// Number of coordinates a curve's spans work on: 4 with the weight, 3 without.
#[inline]
fn coords<P: ControlPoint>(curve: &NurbsCurve<P>) -> usize {
    if curve.ev_rational() { 4 } else { 3 }
}

impl SpanPoly {
    /// Loads the span containing the span-selection parameter `s` unless the cached one
    /// already contains it.
    fn ensure<P: ControlPoint>(&mut self, curve: &NurbsCurve<P>, s: f64) -> usize {
        let k = curve.ev_knots();
        if let Some(i) = self.span
            && k[i] <= s
            && s < k[i + 1]
        {
            return i;
        }
        let i = find_span(curve.degree(), k, curve.ev_count(), s);
        if self.span != Some(i) {
            self.expanded = false;
        }
        self.span = Some(i);
        i
    }

    /// Expands span `i` about `c`: divided differences of the control points, a shift to the
    /// centre, binomial scaling of the last row, then the derivative coefficient tables.
    fn expand<P: ControlPoint>(&mut self, curve: &NurbsCurve<P>, i: usize, c: f64) {
        let p = curve.degree();
        let k = p + 1;
        let knots = curve.ev_knots();
        let cps = curve.ev_points();
        let u = |j: usize| knots[i - p + j];
        let nc = coords(curve);
        let mut t = vec![vec![[0.0f64; 4]; k]; k];
        for j in 0..k {
            t[0][j] = cps[i - p + j];
        }
        for r in 1..k {
            for j in r..k {
                let dk = u(j + k - r) - u(j);
                for d in 0..nc {
                    t[r][j][d] = if dk.abs() >= KNOT_TOLERANCE {
                        (t[r - 1][j][d] - t[r - 1][j - 1][d]) / dk
                    } else {
                        0.0
                    };
                }
            }
        }
        for m in 1..k {
            for j in m..k {
                let f = c - u(j);
                for d in 0..nc {
                    t[j][j - m][d] = f * t[j][j - m + 1][d] + t[j - 1][j - m][d];
                }
            }
        }
        let bin = binomials(k - 1);
        for q in 1..k.saturating_sub(1) {
            for d in 0..nc {
                t[k - 1][q][d] *= bin[q];
            }
        }
        self.a = t[k - 1].clone();
        let mut prev = self.a.clone();
        for level in 0..3 {
            let next: Vec<Homogeneous> = (0..prev.len().saturating_sub(1))
                .map(|q| {
                    let f = (q + 1) as f64;
                    let mut v = [0.0; 4];
                    for d in 0..nc {
                        v[d] = f * prev[q + 1][d];
                    }
                    v
                })
                .collect();
            self.d[level] = next.clone();
            prev = next;
        }
        self.centre = c;
        self.expanded = true;
    }

    /// Loads and expands as needed for the parameter `t` (already wrapped).
    fn prepare<P: ControlPoint>(&mut self, curve: &NurbsCurve<P>, t: f64) {
        let s = curve_span_parameter(curve.degree(), curve.ev_knots(), t);
        let i = self.ensure(curve, s);
        if !self.expanded {
            self.expand(curve, i, s);
        }
    }

    /// Horner evaluation of `e` at `dt`.
    fn horner(e: &[Homogeneous], dt: f64, nc: usize) -> Homogeneous {
        let mut v = [0.0; 4];
        let Some(last) = e.last() else {
            return v;
        };
        v = *last;
        for q in (0..e.len() - 1).rev() {
            for d in 0..nc {
                v[d] = v[d] * dt + e[q][d];
            }
        }
        v
    }

    /// Point and first derivative at `t` from the stored coefficient tables (the evaluation
    /// used by stroking, arc length and closest-point searches).
    pub(crate) fn point_d1<P: ControlPoint>(
        &mut self,
        curve: &NurbsCurve<P>,
        t: f64,
    ) -> ([f64; 3], [f64; 3]) {
        let t = curve.wrap(t);
        self.prepare(curve, t);
        let nc = coords(curve);
        let dt = t - self.centre;
        let h0 = Self::horner(&self.a, dt, nc);
        let h1 = Self::horner(&self.d[0], dt, nc);
        if nc == 3 {
            return ([h0[0], h0[1], h0[2]], [h1[0], h1[1], h1[2]]);
        }
        let inv = 1.0 / h0[3];
        let pt = [inv * h0[0], inv * h0[1], inv * h0[2]];
        let q1 = inv * h1[3];
        let d1 = [
            (h1[0] - q1 * h0[0]) * inv,
            (h1[1] - q1 * h0[1]) * inv,
            (h1[2] - q1 * h0[2]) * inv,
        ];
        (pt, d1)
    }

    /// Homogeneous derivative of order `m` at `t` from the power coefficients, the integer
    /// factors applied term by term (the curve's own evaluation).
    fn own_order<P: ControlPoint>(&self, curve: &NurbsCurve<P>, t: f64, m: usize) -> Homogeneous {
        let k = self.a.len();
        let nc = coords(curve);
        let mut v = [0.0; 4];
        if m >= k {
            return v;
        }
        if t == self.centre {
            let f = int_product(1..=m as u64);
            for d in 0..nc {
                v[d] = f * self.a[m][d];
            }
            return v;
        }
        let dt = t - self.centre;
        let top = int_product(((k - m) as u64..=(k - 1) as u64).rev());
        for d in 0..nc {
            v[d] = top * self.a[k - 1][d];
        }
        for q in (m..k - 1).rev() {
            let e = int_product(((q - m + 1) as u64..=q as u64).rev());
            for d in 0..nc {
                v[d] = e * self.a[q][d] + v[d] * dt;
            }
        }
        v
    }

    /// Cartesian point and derivatives up to `order` at `t` (already wrapped) from the power
    /// coefficients (the curve's own evaluation).
    pub(crate) fn own_derivatives<P: ControlPoint>(
        &mut self,
        curve: &NurbsCurve<P>,
        t: f64,
        order: usize,
    ) -> [[f64; 3]; 4] {
        self.prepare(curve, t);
        let nc = coords(curve);
        let mut h = [[0.0; 4]; 4];
        for (m, hm) in h.iter_mut().enumerate().take(order.min(3) + 1) {
            *hm = self.own_order(curve, t, m);
        }
        let mut out = [[0.0; 3]; 4];
        if nc == 3 {
            for m in 0..=order.min(3) {
                out[m] = [h[m][0], h[m][1], h[m][2]];
            }
            return out;
        }
        let inv = 1.0 / h[0][3];
        let p = [inv * h[0][0], inv * h[0][1], inv * h[0][2]];
        out[0] = p;
        if order >= 1 {
            let q1 = h[1][3] * inv;
            let mut d1 = [0.0; 3];
            for d in 0..3 {
                d1[d] = inv * h[1][d] - q1 * p[d];
            }
            out[1] = d1;
            if order >= 2 {
                let q2 = h[2][3] * inv;
                let mut d2 = [0.0; 3];
                for d in 0..3 {
                    d2[d] = (inv * h[2][d] - (q1 + q1) * d1[d]) - q2 * p[d];
                }
                out[2] = d2;
                if order >= 3 {
                    // Both weighted terms use the first derivative (the second-derivative
                    // term of the quotient rule is replaced by a first-derivative one), and
                    // the whole sum is multiplied by the inverted weight at the end.
                    let (w1, w2, w3) = (h[1][3], h[2][3], h[3][3]);
                    let mut d3 = [0.0; 3];
                    for d in 0..3 {
                        d3[d] = (((h[3][d] - (w1 * 3.0) * d1[d]) - (w2 * 3.0) * d1[d])
                            - w3 * p[d])
                            * inv;
                    }
                    out[3] = d3;
                }
            }
        }
        out
    }

    /// The point at `t` (already wrapped) by de Boor's algorithm on the homogeneous control
    /// points, divided by the weight. Invalidates the power coefficients.
    pub(crate) fn de_boor<P: ControlPoint>(&mut self, curve: &NurbsCurve<P>, t: f64) -> [f64; 3] {
        let p = curve.degree();
        let k = p + 1;
        let s = curve_span_parameter(p, curve.ev_knots(), t);
        let i = self.ensure(curve, s);
        let knots = curve.ev_knots();
        let cps = curve.ev_points();
        let u = |j: usize| knots[i - p + j];
        let nc = coords(curve);
        let mut row: Vec<Homogeneous> = cps[i - p..=i].to_vec();
        for r in 1..k {
            for j in (r..k).rev() {
                let alpha = (t - u(j)) / (u(j + k - r) - u(j));
                for d in 0..nc {
                    row[j][d] = (1.0 - alpha) * row[j - 1][d] + alpha * row[j][d];
                }
            }
        }
        self.expanded = false;
        let h = row[k - 1];
        if nc == 3 {
            [h[0], h[1], h[2]]
        } else {
            [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
        }
    }
}
