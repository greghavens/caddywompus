//! B-spline basis functions and knot-vector utilities.
//!
//! Basis computations use fixed-size stack buffers: small ones for degrees up to
//! [`SMALL_DEGREE_LIMIT`] (the common case) and larger ones up to [`LARGE_DEGREE_LIMIT`].
//! Higher degrees (accepted for curves, which have no degree limit) use heap buffers.

/// Highest degree evaluated with the small stack buffers.
pub const SMALL_DEGREE_LIMIT: usize = 7;

/// Highest degree evaluated with the large stack buffers; higher degrees allocate.
pub const LARGE_DEGREE_LIMIT: usize = 25;

/// Buffer length for the small tier (`SMALL_DEGREE_LIMIT + 1`).
pub(crate) const SMALL_ORDER: usize = SMALL_DEGREE_LIMIT + 1;

/// Buffer length for the large tier (`LARGE_DEGREE_LIMIT + 1`).
pub(crate) const MAX_ORDER: usize = LARGE_DEGREE_LIMIT + 1;

/// Absolute parameter offset used to choose the knot span at the ends of a curve's range.
pub const END_SPAN_OFFSET: f64 = 1e-8;

/// The parameter at which a curve picks its knot span for an evaluation at `t`.
///
/// With `a = knots[degree]` and `b = knots[len − 1 − degree]` (the curve's range) and
/// `δ = min(END_SPAN_OFFSET, (b − a) / 2)`: a parameter at or after `b` picks its span at
/// `b − δ`, one before `a` picks it at `a + δ`, and every other parameter at itself. When the
/// offset is lost to rounding (`b − δ == b`), the midpoint between `b` and the last knot
/// below it is used instead (mirrored at the start). The curve is then evaluated at `t`
/// itself with the polynomial of that span, so a parameter outside the range extrapolates
/// the end piece and a final span narrower than `δ` is passed over at the range end.
#[must_use]
pub fn curve_span_parameter(degree: usize, knots: &[f64], t: f64) -> f64 {
    let len = knots.len();
    if len < 2 * degree + 1 {
        return t;
    }
    let a = knots[degree];
    let b = knots[len - 1 - degree];
    let half = (b - a) / 2.0;
    let delta = if half > END_SPAN_OFFSET {
        END_SPAN_OFFSET
    } else {
        half
    };
    if t >= b {
        let s = b - delta;
        if s != b {
            return s;
        }
        match knots.iter().rev().find(|&&k| k < b) {
            Some(&below) => 0.5 * (below + b),
            None => b,
        }
    } else if t < a {
        let s = a + delta;
        if s != a {
            return s;
        }
        match knots.iter().find(|&&k| k > a) {
            Some(&above) => 0.5 * (a + above),
            None => a,
        }
    } else {
        t
    }
}

/// Index of the knot span used for `t`: the `s` in `[degree, n − 1]` with
/// `knots[s] <= t < knots[s + 1]` (`n` = number of control points), found by bisection.
///
/// `t` at or beyond `knots[n]` gives `n − 1`, `t` before `knots[degree]` gives `degree`.
/// Interior knots therefore select the span to their right. Knot vectors that decrease
/// still give an index in `[degree, max(degree, n − 1)]`.
///
/// # Panics
/// When `knots.len() <= n` or `knots.len() <= degree`.
#[inline]
#[must_use]
pub fn find_span(degree: usize, knots: &[f64], n: usize, t: f64) -> usize {
    let (mut lo, mut hi) = (degree, n.max(degree));
    if hi <= lo {
        return lo;
    }
    if t < knots[lo] {
        return lo;
    }
    if !(t < knots[hi]) {
        return hi - 1;
    }
    // Invariant: knots[lo] <= t < knots[hi].
    while hi - lo > 1 {
        let mid = (lo + hi) / 2;
        if knots[mid] <= t {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}
/// [`find_span`] that first tries `hint` and the span after it, which makes sorted batch
/// evaluation close to constant time per parameter.
#[inline]
#[must_use]
pub fn find_span_hinted(degree: usize, knots: &[f64], n: usize, t: f64, hint: usize) -> usize {
    if hint >= degree && hint < n {
        if knots[hint] <= t && t < knots[hint + 1] {
            return hint;
        }
        let next = hint + 1;
        if next < n && knots[next] <= t && t < knots[next + 1] {
            return next;
        }
    }
    find_span(degree, knots, n, t)
}

#[inline(always)]
fn basis_core<const K: usize>(degree: usize, knots: &[f64], span: usize, t: f64, out: &mut [f64]) {
    let mut left = [0.0f64; K];
    let mut right = [0.0f64; K];
    basis_scratch(degree, knots, span, t, out, &mut left, &mut right);
}

/// The basis recurrence on caller-provided scratch (`left`, `right` longer than `degree`).
#[inline(always)]
fn basis_scratch(
    degree: usize,
    knots: &[f64],
    span: usize,
    t: f64,
    out: &mut [f64],
    left: &mut [f64],
    right: &mut [f64],
) {
    out[0] = 1.0;
    for j in 1..=degree {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let temp = out[r] / (right[r + 1] + left[j - r]);
            out[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        out[j] = saved;
    }
}

/// The `degree + 1` non-zero basis functions `N[span − degree ..= span]` at `t`, written to
/// `out[0..=degree]`. They are non-negative and sum to 1 inside the parameter range.
///
/// # Panics
/// When `out.len() <= degree` or the knot indices are out of bounds.
#[inline]
pub fn basis_functions(degree: usize, knots: &[f64], span: usize, t: f64, out: &mut [f64]) {
    assert!(out.len() > degree);
    if degree <= SMALL_DEGREE_LIMIT {
        basis_core::<SMALL_ORDER>(degree, knots, span, t, out);
    } else if degree <= LARGE_DEGREE_LIMIT {
        basis_core::<MAX_ORDER>(degree, knots, span, t, out);
    } else {
        let mut left = vec![0.0f64; degree + 1];
        let mut right = vec![0.0f64; degree + 1];
        basis_scratch(degree, knots, span, t, out, &mut left, &mut right);
    }
}

/// Basis functions and their derivatives up to order `n` (Piegl & Tiller's algorithm A2.3),
/// written row by row into `out` with row stride `stride`: `out[k * stride + j]` is the `k`-th
/// derivative of `N[span − degree + j]`. Rows above `degree` are zero.
#[inline(always)]
pub(crate) fn ders_core<const K: usize>(
    degree: usize,
    knots: &[f64],
    span: usize,
    t: f64,
    n: usize,
    out: &mut [f64],
    stride: usize,
) {
    let p = degree;
    let mut ndu = [[0.0f64; K]; K];
    let mut left = [0.0f64; K];
    let mut right = [0.0f64; K];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    for j in 0..=p {
        out[j] = ndu[j][p];
    }
    let nn = n.min(p);
    let mut a = [[0.0f64; K]; 2];
    for r in 0..=p {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for k in 1..=nn {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = p - k;
            if r >= k {
                let rk = rk as usize;
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                d = a[s2][0] * ndu[rk][pk];
            }
            let j1: usize = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2: usize = if r as isize - 1 <= pk as isize {
                k - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                let idx = (rk + j as isize) as usize;
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][idx];
                d += a[s2][j] * ndu[idx][pk];
            }
            if r <= pk {
                a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r];
                d += a[s2][k] * ndu[r][pk];
            }
            out[k * stride + r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut factor = p as f64;
    for k in 1..=nn {
        for j in 0..=p {
            out[k * stride + j] *= factor;
        }
        factor *= (p - k) as f64;
    }
    for k in nn + 1..=n {
        for j in 0..=p {
            out[k * stride + j] = 0.0;
        }
    }
}

/// [`ders_core`] with heap buffers, for degrees above [`LARGE_DEGREE_LIMIT`].
fn ders_heap(
    degree: usize,
    knots: &[f64],
    span: usize,
    t: f64,
    n: usize,
    out: &mut [f64],
    stride: usize,
) {
    let p = degree;
    let mut ndu = vec![vec![0.0f64; p + 1]; p + 1];
    let mut left = vec![0.0f64; p + 1];
    let mut right = vec![0.0f64; p + 1];
    ndu[0][0] = 1.0;
    for j in 1..=p {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    for j in 0..=p {
        out[j] = ndu[j][p];
    }
    let nn = n.min(p);
    let mut a = vec![vec![0.0f64; p + 1]; 2];
    for r in 0..=p {
        let (mut s1, mut s2) = (0usize, 1usize);
        a[0][0] = 1.0;
        for k in 1..=nn {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = p - k;
            if r >= k {
                let rk = rk as usize;
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                d = a[s2][0] * ndu[rk][pk];
            }
            let j1: usize = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2: usize = if r as isize - 1 <= pk as isize {
                k - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                let idx = (rk + j as isize) as usize;
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][idx];
                d += a[s2][j] * ndu[idx][pk];
            }
            if r <= pk {
                a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r];
                d += a[s2][k] * ndu[r][pk];
            }
            out[k * stride + r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut factor = p as f64;
    for k in 1..=nn {
        for j in 0..=p {
            out[k * stride + j] *= factor;
        }
        factor *= (p - k) as f64;
    }
    for k in nn + 1..=n {
        for j in 0..=p {
            out[k * stride + j] = 0.0;
        }
    }
}

/// Basis functions and their derivatives up to order `n` at `t`, written row by row into `out`:
/// `out[k * (degree + 1) + j]` is the `k`-th derivative of `N[span − degree + j]`. Derivative
/// orders above `degree` are zero.
///
/// # Panics
/// When `out.len() < (n + 1) * (degree + 1)`.
#[inline]
pub fn basis_function_derivatives(
    degree: usize,
    knots: &[f64],
    span: usize,
    t: f64,
    n: usize,
    out: &mut [f64],
) {
    assert!(out.len() >= (n + 1) * (degree + 1));
    ders_dispatch(degree, knots, span, t, n, out, degree + 1);
}

/// [`ders_core`] at the buffer tier that fits `degree` (heap buffers above
/// [`LARGE_DEGREE_LIMIT`]).
#[inline]
pub(crate) fn ders_dispatch(
    degree: usize,
    knots: &[f64],
    span: usize,
    t: f64,
    n: usize,
    out: &mut [f64],
    stride: usize,
) {
    if degree <= SMALL_DEGREE_LIMIT {
        ders_core::<SMALL_ORDER>(degree, knots, span, t, n, out, stride);
    } else if degree <= LARGE_DEGREE_LIMIT {
        ders_core::<MAX_ORDER>(degree, knots, span, t, n, out, stride);
    } else {
        ders_heap(degree, knots, span, t, n, out, stride);
    }
}

/// Number of knots exactly equal to `t`.
#[inline]
#[must_use]
pub fn knot_multiplicity(knots: &[f64], t: f64) -> usize {
    knots.iter().filter(|&&k| k == t).count()
}

/// A clamped uniform knot vector for `n` control points of degree `degree` over `[0, 1]`:
/// `degree + 1` zeros, `n − degree − 1` equally spaced interior knots, `degree + 1` ones.
///
/// # Panics
/// When `n <= degree`.
#[must_use]
pub fn clamped_uniform_knots(degree: usize, n: usize) -> Vec<f64> {
    assert!(n > degree);
    let interior = n - degree - 1;
    let mut k = Vec::with_capacity(n + degree + 1);
    k.extend(std::iter::repeat_n(0.0, degree + 1));
    for i in 1..=interior {
        k.push(i as f64 / (interior + 1) as f64);
    }
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    k
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spans() {
        let k = [0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 5.0, 5.0, 5.0];
        // Piegl & Tiller example 2.3: n = 8, p = 2.
        assert_eq!(find_span(2, &k, 8, 2.5), 4);
        assert_eq!(find_span(2, &k, 8, 0.0), 2);
        assert_eq!(find_span(2, &k, 8, 4.0), 7);
        assert_eq!(find_span(2, &k, 8, 5.0), 7);
        assert_eq!(find_span(2, &k, 8, 3.999), 5);
        assert_eq!(find_span_hinted(2, &k, 8, 2.5, 4), 4);
        assert_eq!(find_span_hinted(2, &k, 8, 3.5, 4), 5);
        assert_eq!(find_span_hinted(2, &k, 8, 0.5, 6), 2);
        // The last span is found from its own hint and from the one before it.
        assert_eq!(find_span_hinted(2, &k, 8, 4.5, 7), 7);
        assert_eq!(find_span_hinted(2, &k, 8, 4.5, 5), 7);
        assert_eq!(find_span_hinted(2, &k, 8, 5.0, 7), 7);
    }

    #[test]
    fn basis_example() {
        // Piegl & Tiller example 2.3 at u = 5/2: N(2,2) = 1/8, N(3,2) = 6/8, N(4,2) = 1/8.
        let k = [0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0, 5.0, 5.0, 5.0];
        let mut n = [0.0; 3];
        basis_functions(2, &k, 4, 2.5, &mut n);
        assert_eq!(n, [0.125, 0.75, 0.125]);
        let mut d = [0.0; 12];
        basis_function_derivatives(2, &k, 4, 2.5, 3, &mut d);
        assert_eq!(&d[0..3], &[0.125, 0.75, 0.125]);
        // Derivatives: N'(2,2) = -(3 - u) = -0.5, N'(3,2) = 0, N'(4,2) = u - 2 = 0.5.
        assert_eq!(&d[3..6], &[-0.5, 0.0, 0.5]);
        assert_eq!(&d[6..9], &[1.0, -2.0, 1.0]);
        assert_eq!(&d[9..12], &[0.0, 0.0, 0.0]);
    }

    #[test]
    fn end_spans_and_uniform_knots() {
        // The range end picks its span 1e-8 before the end, so a narrower last span is
        // passed over; the start and interior parameters pick their own span.
        let k = [0.0, 0.0, 1.0, 1.0 + 5e-9, 1.0 + 5e-9];
        assert_eq!(curve_span_parameter(1, &k, 1.0 + 5e-9), 1.0 + 5e-9 - 1e-8);
        assert_eq!(
            find_span(1, &k, 3, curve_span_parameter(1, &k, 1.0 + 5e-9)),
            1
        );
        assert_eq!(curve_span_parameter(1, &k, 0.0), 0.0);
        assert_eq!(curve_span_parameter(1, &k, -1.0), 1e-8);
        // Half the range is used when the range is shorter than twice the offset.
        let short = [0.0, 0.0, 1e-8, 1e-8];
        assert_eq!(curve_span_parameter(1, &short, 1e-8), 5e-9);
        assert_eq!(
            clamped_uniform_knots(3, 5),
            vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0]
        );
    }
}
