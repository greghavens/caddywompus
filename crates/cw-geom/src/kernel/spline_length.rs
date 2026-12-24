//! The length of a spline curve between two parameters, in the kernel's arithmetic.
//!
//! - **Pieces.** The curve is cut at the lower and the upper parameter ([`Bs3::kernel_split`]);
//!   only the middle piece is measured, and its length is negated when the parameters were
//!   given in decreasing order.
//! - **Spans.** A piece of `n` control points and degree `p` has `n − p` span slots; the
//!   tolerance `resabs` is shared out evenly over all of them (empty ones included) and the
//!   spans wider than `1e-10` are measured in knot order and added up.
//! - **One span.** A degree-1 span is the distance between its two control points. A higher
//!   degree span is cut out as a Bézier piece by inserting its end knot from the top and then
//!   its start knot from the bottom (each insertion `(1 − α)·Q′ + α·Q` with `Q′` the
//!   neighbour towards the span), turned into power form `aₖ = C(p, k)·Δᵏ Q₀` (differences
//!   taken from the top down, binomials exact), and its speed `|P′(t)|` integrated over the
//!   span by Romberg's rule.
//! - **Speed.** With `s = (t − t₀)/(t₁ − t₀)` (the plain parameter when the span is within
//!   `1e-11` wide), `P′ = ((((p·aₚ)·s + (p−1)·aₚ₋₁)·s + …)·s + a₁)/(t₁ − t₀)`, and
//!   `|P′| = √(Σ P′ᵢ·P′ᵢ)` summed in coordinate order.
//! - **Romberg.** Row 0 is `(f(a) + f(b))·((b − a)·0.5)`; row `k` adds `2^(k−1)` midpoints
//!   `(i − 0.5)·h + a` and extrapolates `R[k][j] = (4^j·R[k][j−1] − R[k−1][j−1])/(4^j − 1)`.
//!   From row 2 the result is `R[k][k]` once `|R[k][k] − R[k][k−1]|` is below the tolerance
//!   (at least `1e-11`); a span that has not settled by row 19 is an error.

use super::cvec::{RESABS, RESMCH};
use super::spline_curve::Bs3;

/// The narrowest span the length measures.
const SPAN_WIDTH: f64 = 1e-10;
/// The narrowest span whose parameter is normalised.
const NORMALISE_WIDTH: f64 = 1e-11;
/// The smallest Romberg tolerance.
const ROMBERG_FLOOR: f64 = 1e-11;
/// The last Romberg row (counted from 0).
const ROMBERG_LAST_ROW: usize = 19;

type V = [f64; 3];

/// The binomial coefficient `C(n, k)`, exact.
fn binomial(n: usize, k: usize) -> f64 {
    let mut c: u128 = 1;
    for i in 0..k {
        c = c * (n - i) as u128 / (i as u128 + 1);
    }
    c as f64
}

/// Romberg's rule over `[a, b]` with tolerance `tol`; `None` when row 19 has not settled.
fn romberg(f: impl Fn(f64) -> f64, a: f64, b: f64, tol: f64) -> Option<f64> {
    let tol = if ROMBERG_FLOOR <= tol {
        tol
    } else {
        ROMBERG_FLOOR
    };
    let mut h = b - a;
    let fb = f(b);
    let fa = f(a);
    let mut prev = vec![(fa + fb) * (h * 0.5)];
    let mut n = 1usize;
    for k in 1..=ROMBERG_LAST_ROW {
        let mut sum = 0.0;
        for i in 1..=n {
            sum += f((i as f64 - 0.5) * h + a);
        }
        let mut row = Vec::with_capacity(k + 1);
        row.push((sum * h + prev[0]) * 0.5);
        let mut four = 1.0;
        for j in 1..=k {
            four *= 4.0;
            row.push((four * row[j - 1] - prev[j - 1]) / (four - 1.0));
        }
        if k >= 2 && (row[k] - row[k - 1]).abs() < tol {
            return Some(row[k]);
        }
        n *= 2;
        h *= 0.5;
        prev = row;
    }
    None
}

/// The power-form coefficients `a₀ … aₚ` of the span that starts at control point `k` of a
/// non-rational curve, over `[t₀, t₁] = [knots[k+p], knots[k+p+1]]`.
pub(super) fn span_power(c: &Bs3, k: usize) -> Vec<V> {
    bezier_power(span_bezier(c, k))
}

/// The Bézier control points of the span that starts at control point `k` of a non-rational
/// curve, cut out by inserting its end knot from the top and then its start knot from the
/// bottom.
pub(super) fn span_bezier(c: &Bs3, k: usize) -> Vec<V> {
    let p = c.degree;
    let u = |node: isize| c.knots[(node + p as isize) as usize];
    let (t0, t1) = (u(k as isize), u(k as isize + 1));
    let mut q: Vec<V> = c.points[k..=k + p].to_vec();
    let blend = |alpha: f64, near: V, own: V| -> V {
        let beta = 1.0 - alpha;
        [
            beta * near[0] + alpha * own[0],
            beta * near[1] + alpha * own[1],
            beta * near[2] + alpha * own[2],
        ]
    };
    // The end knot, from the top: the outer node runs down from k + p while its knot is not
    // the span's end.
    let mut outer = (k + p) as isize;
    while u(outer) != t1 {
        let (mut hi, mut lo, mut dst) = (outer, k as isize, p);
        loop {
            let alpha = (t1 - u(lo)) / (u(hi) - u(lo));
            q[dst] = blend(alpha, q[dst - 1], q[dst]);
            hi -= 1;
            lo -= 1;
            dst -= 1;
            if u(hi) == t1 {
                break;
            }
        }
        outer -= 1;
    }
    // The start knot, from the bottom: the outer node runs up from k − (p − 1) while its knot
    // is not the span's start.
    let mut outer = k as isize - (p as isize - 1);
    while u(outer) != t0 {
        let (mut node, mut dst) = (outer, 0usize);
        loop {
            let alpha = (t1 - t0) / (t1 - u(node));
            q[dst] = blend(alpha, q[dst + 1], q[dst]);
            node += 1;
            dst += 1;
            if u(node) == t0 {
                break;
            }
        }
        outer += 1;
    }
    q
}

/// The power form `a₀ … aₚ` of the Bézier control points `q` (over `s ∈ [0, 1]`): differences
/// taken from the top down, then the binomials.
pub(super) fn bezier_power(mut q: Vec<V>) -> Vec<V> {
    let p = q.len() - 1;
    for r in 1..=p {
        for j in (r..=p).rev() {
            let (a, b) = (q[j], q[j - 1]);
            q[j] = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        }
        if r >= 2 {
            let s = binomial(p, r - 1);
            q[r - 1] = [s * q[r - 1][0], s * q[r - 1][1], s * q[r - 1][2]];
        }
    }
    q
}

/// The speed of a power-form span at `t`.
fn power_speed(a: &[V], t0: f64, t1: f64, t: f64) -> f64 {
    let p = a.len() - 1;
    let width = t1 - t0;
    let (scale, s) = if width.abs() > NORMALISE_WIDTH {
        let inv = 1.0 / width;
        (inv, (t - t0) * inv)
    } else {
        (1.0, t)
    };
    let d: V = if p < 2 {
        [a[1][0] * scale, a[1][1] * scale, a[1][2] * scale]
    } else {
        let fp = p as f64;
        let mut out = [a[p][0] * fp, a[p][1] * fp, a[p][2] * fp];
        for k in (2..p).rev() {
            let fk = k as f64;
            for i in 0..3 {
                out[i] = a[k][i] * fk + s * out[i];
            }
        }
        [
            (s * out[0] + a[1][0]) * scale,
            (s * out[1] + a[1][1]) * scale,
            (s * out[2] + a[1][2]) * scale,
        ]
    };
    let sq = 0.0 + d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    sq.sqrt()
}

/// The length of a whole curve, its spans measured with tolerance `tol` shared out over
/// its span slots. `None` for a rational span (not yet measured here) or a span the
/// integration does not settle.
fn whole_length(c: &Bs3, tol: f64) -> Option<f64> {
    let p = c.degree;
    let n = c.points.len();
    if n <= p {
        return Some(0.0);
    }
    let slots = n - p;
    let span_tol = tol / slots as f64;
    let mut total = 0.0;
    for k in 0..slots {
        let (t0, t1) = (c.knots[k + p], c.knots[k + p + 1]);
        if t0 == t1 || (t1 - t0).abs() < SPAN_WIDTH {
            continue;
        }
        let len = if p == 1 {
            let (a, b) = (c.points[k], c.points[k + 1]);
            let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            (0.0 + d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
        } else if c.weights.is_some() {
            return None;
        } else {
            let a = span_power(c, k);
            romberg(|t| power_speed(&a, t0, t1, t), t0, t1, span_tol)?
        };
        total += len;
    }
    Some(total)
}

/// The length along a non-periodic spline from parameter `a` to `b` (negative when
/// `b < a`). `None` where the kernel reports an error, or for the parts not measured here.
pub(crate) fn param_length(c: &Bs3, a: f64, b: f64) -> Option<f64> {
    if c.periodic {
        return None;
    }
    let (lo, hi, swapped) = if b < a { (b, a, true) } else { (a, b, false) };
    let (_, rest) = c.clone().kernel_split(lo);
    let middle = rest.and_then(|r| r.kernel_split(hi).0);
    let len = match middle {
        Some(m) => whole_length(&m, RESABS)?,
        None => 0.0,
    };
    Some(if swapped { -len } else { len })
}

/// The speed `|C′(t)|` of a non-rational curve, evaluated on span `i`.
fn span_speed(c: &Bs3, i: usize, t: f64) -> f64 {
    let d = c.evaluate_in_span(i, t, 1)[1];
    (0.0 + d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// The length of span `i` of a non-rational curve between `a` and `b`, integrated with
/// tolerance `tol` on that span's own polynomial. `None` when the integration does not settle.
fn span_part_length(c: &Bs3, i: usize, a: f64, b: f64, tol: f64) -> Option<f64> {
    romberg(|t| span_speed(c, i, t), a, b, tol)
}

/// The non-empty spans of a non-rational curve with their lengths, each measured with
/// tolerance `tol` shared out over the span slots: a degree-1 span is the distance between
/// its control points, a higher-degree span is measured in power form, as
/// [`param_length`] measures it. Returns the spans (knot index of their start, length) and their sum.
fn span_lengths(c: &Bs3, tol: f64) -> Option<(Vec<(usize, f64)>, f64)> {
    let p = c.degree;
    let n = c.points.len();
    let slots = n - p;
    let span_tol = tol / slots as f64;
    let mut out = Vec::new();
    let mut total = 0.0;
    for k in 0..slots {
        let i = k + p;
        let (t0, t1) = (c.knots[i], c.knots[i + 1]);
        if t0 == t1 || (t1 - t0).abs() < SPAN_WIDTH {
            continue;
        }
        let len = if p == 1 {
            let (a, b) = (c.points[k], c.points[k + 1]);
            let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            (0.0 + d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
        } else {
            let a = span_power(c, k);
            romberg(|t| power_speed(&a, t0, t1, t), t0, t1, span_tol)?
        };
        out.push((i, len));
        total += len;
    }
    Some((out, total))
}

/// The parameter at length `l` into span `i` (of length `span_len`), as the kernel finds
/// it: the span's start below the tolerance, its end within the tolerance of the whole
/// span, by proportion for degree 1, and otherwise by false position — each trial
/// parameter measured from the nearer end, the bracket narrowed to the side the length
/// falls on, until the length is met within `tol` or the bracket or step falls below
/// `1e-10`.
#[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
fn span_length_param(c: &Bs3, i: usize, mut l: f64, mut span_len: f64, tol: f64) -> Option<f64> {
    let (mut a, mut b) = (c.knots[i], c.knots[i + 1]);
    if !(tol <= l) {
        return Some(a);
    }
    if span_len - l < tol {
        return Some(b);
    }
    if c.degree == 1 {
        let f = l / span_len;
        return Some(f * b + (1.0 - f) * a);
    }
    loop {
        let t = ((b - a) * l) / span_len + a;
        let m = if span_len * 0.5 <= l {
            span_len - span_part_length(c, i, t, b, tol)?
        } else {
            span_part_length(c, i, a, t, tol)?
        };
        let diff = l - m;
        if diff.abs() < tol {
            return Some(t);
        }
        let step;
        let next_len;
        if diff <= 0.0 {
            step = t - (((t - a) * l) / m + a);
            b = t;
            next_len = m;
        } else {
            let rest = span_len - m;
            if (((b - t) * diff) / rest).abs() < 1e-10 {
                return Some(t);
            }
            step = t - a;
            a = t;
            l = diff;
            next_len = rest;
        }
        if step.abs() < 1e-10 || next_len < 1e-10 {
            return Some(t);
        }
        span_len = next_len;
    }
}

/// The parameter `len` along a non-periodic, non-rational spline from `start` (backwards
/// for a negative length), as the kernel finds it.
///
/// - A length below the machine resolution leaves `start`.
/// - The length is counted from the start of the range: `d = len + length(t₀, start)`.
/// - Each non-empty span is measured with `resabs` shared out over the span slots, with
///   the speed from the curve's own evaluator on that span. When `d` is negative or beyond
///   the whole length `L`, `q = ⌊d/L⌋` whole lengths are taken off it and `q` whole
///   parameter ranges added to the answer.
/// - `d` within `resabs` of 0 or of `L` gives the start or end of the range; otherwise
///   the spans are walked to the one `d` falls in, and the parameter found there
///   ([`span_length_param`]).
/// - A parameter that lands behind `start` for the length's direction is `start`.
///
/// `None` for the curves not handled here and where the kernel reports an error.
pub(crate) fn length_param(c: &Bs3, start: f64, len: f64) -> Option<f64> {
    if c.periodic || c.weights.is_some() {
        return None;
    }
    if len.abs() < RESMCH {
        return Some(start);
    }
    let p = c.degree;
    let n = c.points.len();
    if n <= p {
        return None;
    }
    let (t0, t1) = (c.knots[p], c.knots[n]);
    let mut d = len + param_length(c, t0, start)?;
    let (spans, total) = span_lengths(c, RESABS)?;
    let mut shift = 0.0;
    if total < d || d < 0.0 {
        let q = (d / total).floor();
        shift = q * (t1 - t0);
        d -= q * total;
    }
    let tol = RESABS;
    let found = if d < tol {
        t0
    } else if total - tol < d {
        t1
    } else {
        let mut acc = 0.0;
        let mut at = 0;
        while at + 1 < spans.len() && acc + spans[at].1 < d {
            acc += spans[at].1;
            at += 1;
        }
        let (i, span_len) = spans[at];
        span_length_param(c, i, d - acc, span_len, tol)?
    };
    let mut t = found + shift;
    if (0.0 < len && t < start) || (len < 0.0 && start < t) {
        t = start;
    }
    Some(t)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Recorded lengths: (degree, control points, knots, [(a, b, length bits)]).
    #[allow(clippy::type_complexity)]
    const RECORDED: &[(usize, &[[f64; 3]], &[f64], &[(f64, f64, u64)])] = &[
        (
            3,
            &[
                [-1.762, -3.492, 1.509],
                [-4.276, 0.359, -1.343],
                [-4.42, 0.074, -4.625],
                [-0.664, -4.301, -4.093],
            ],
            &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            &[
                (0.0, 1.0, 0x402549b9a81d0d9c),
                (0.0, 0.5, 0x4015c4859c89d705),
                (0.25, 0.75, 0x400fd1786be8b461),
                (0.8, 0.1, 0xc019532d7218f7a2),
            ],
        ),
        (
            2,
            &[
                [-0.755, 3.269, -3.762],
                [-2.768, 1.274, 4.477],
                [0.771, -1.033, 4.763],
            ],
            &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[
                (0.0, 1.0, 0x40257e867f2c0082),
                (0.3, 0.9, 0x4015e2284683303a),
            ],
        ),
        (
            3,
            &[
                [-4.534, 3.585, -2.104],
                [-3.557, -3.822, -1.915],
                [3.161, -3.193, 0.816],
                [1.389, -1.276, 0.477],
                [-4.372, -4.404, -2.94],
                [1.804, -0.724, -1.859],
                [0.856, -0.468, -2.002],
            ],
            &[0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0],
            &[
                (0.0, 1.0, 0x4034e5ed8d2946b0),
                (0.1, 0.6, 0x4021ce35598be1b2),
                (0.5, 0.75, 0x400dbb9538beacae),
                (0.9, 0.2, 0xc024bd9c3bb1a461),
            ],
        ),
        (
            2,
            &[
                [2.944, 1.99, -2.559],
                [0.744, 0.252, 3.751],
                [2.294, -2.121, 4.802],
                [-3.819, -0.819, 2.571],
                [-3.48, -0.11, -4.608],
                [1.682, 2.646, 0.73],
            ],
            &[0.0, 0.0, 0.0, 0.2, 0.2, 0.7, 1.0, 1.0, 1.0],
            &[
                (0.0, 1.0, 0x403a89f8945fabdb),
                (0.1, 0.9, 0x4030cb89446ba484),
                (0.2, 0.7, 0x40239c4c1d871444),
            ],
        ),
        (
            5,
            &[
                [3.755, -1.863, 1.953],
                [0.944, 0.799, -0.438],
                [3.4, 4.447, -0.259],
                [1.642, -4.393, 2.015],
                [1.471, 4.931, 3.219],
                [-2.154, -1.142, 1.687],
                [-4.774, -0.383, -3.32],
                [-3.829, -4.41, 2.682],
            ],
            &[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.6, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            ],
            &[
                (0.0, 1.0, 0x4032a834ec087a66),
                (0.3, 0.5, 0x3fff11ecfe0944d2),
                (0.05, 0.95, 0x402a6ff2fe1d9b96),
            ],
        ),
        (
            3,
            &[
                [-3.707, -2.524, -1.091],
                [3.714, -4.194, -0.508],
                [0.494, 3.834, 3.193],
                [3.64, -2.216, -0.847],
                [-1.412, 3.842, 4.577],
                [-3.491, -3.238, -2.68],
            ],
            &[0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 4.0, 4.0, 4.0, 4.0],
            &[
                (0.0, 4.0, 0x4035acd5aa219165),
                (1.0, 3.0, 0x400e830b631b4ebb),
                (0.5, 3.7, 0x40257944919ce978),
            ],
        ),
        (
            4,
            &[
                [-2.667, -0.15, 0.891],
                [-2.373, -4.959, -0.811],
                [-1.307, 0.663, 4.531],
                [1.905, 0.155, 1.176],
                [1.762, -4.46, 3.995],
                [2.8, 3.745, 2.979],
                [-1.076, -1.01, -3.965],
                [1.343, -4.378, -4.327],
                [-2.912, -3.377, -1.599],
            ],
            &[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.1, 0.3, 0.3, 0.8, 1.0, 1.0, 1.0, 1.0, 1.0,
            ],
            &[
                (0.0, 1.0, 0x4038f59fe612232d),
                (0.2, 0.31, 0x3ff9b3dbf7c3bbc2),
                (0.0, 0.3, 0x40245ee5175ef3f8),
            ],
        ),
    ];

    #[test]
    fn lengths_match_the_recorded_values_bit_for_bit() {
        let mut wrong = Vec::new();
        for (degree, points, knots, ranges) in RECORDED {
            let c = Bs3 {
                degree: *degree,
                knots: knots.to_vec(),
                points: points.to_vec(),
                weights: None,
                periodic: false,
            };
            for &(a, b, bits) in *ranges {
                let got = param_length(&c, a, b);
                if got.map(f64::to_bits) != Some(bits) {
                    wrong.push((degree, a, b, got, f64::from_bits(bits)));
                }
            }
        }
        assert!(wrong.is_empty(), "{wrong:#?}");
    }

    /// Recorded length-to-parameter answers for the same curves: (start, length, parameter
    /// bits).
    const RECORDED_PARAMS: &[&[(f64, f64, u64)]] = &[
        &[
            (0.0, 1.0, 0x3fb085243fdda53b),
            (0.0, 5.0, 0x3fdbf453966c384f),
            (0.3, 2.5, 0x3fe4481def60349e),
            (0.6, -3.0, 0x3fcd3a1f5ad97636),
            (1.0, -4.0, 0x3fe57e15993cade8),
            (0.5, 0.0, 0x3fe0000000000000),
            (0.5, 1e-07, 0x3fe0000000000000),
            (0.0, 1000.0, 0x40577df5f7f209d1),
            (1.0, -1000.0, 0xc0573dd6638b3a32),
            (0.2, -0.7619, 0x3fc1bb59cf1a4b83),
            (0.9, 0.9564, 0x3feed6bdad168f7b),
        ],
        &[
            (0.0, 1.0, 0x3fae464f6680e338),
            (0.0, 5.0, 0x3fd605d1d73d3a05),
            (0.3, 2.5, 0x3fe102794d0cde67),
            (0.6, -3.0, 0x3fd3c7adf58605c9),
            (1.0, -4.0, 0x3fe044af7d44527c),
            (0.5, 0.0, 0x3fe0000000000000),
            (0.5, 1e-07, 0x3fe0000010dbc645),
            (0.0, 1000.0, 0x405741ee5a15c527),
            (1.0, -1000.0, 0xc0570407a653253d),
            (0.2, 6.7874, 0x3fecc59700c08ad5),
            (0.9, -0.5496, 0x3fea83762dfdac76),
        ],
        &[
            (0.0, 1.0, 0x3f87e751f52b36bf),
            (0.0, 5.0, 0x3fb2fab10253ae98),
            (0.3, 2.5, 0x3fe10a967520fa4b),
            (0.6, -3.0, 0x3fdad24663072d93),
            (1.0, -4.0, 0x3fe82ecab8a62500),
            (0.5, 0.0, 0x3fe0000000000000),
            (0.5, 1e-07, 0x3fe0000000000000),
            (0.0, 1000.0, 0x4047e7d95bf62f1a),
            (1.0, -1000.0, 0xc0477acbd473abea),
            (0.2, 0.1255, 0x3fca38c9c9c0f682),
            (0.9, 1.3982, 0x3ff00985607b77af),
        ],
        &[
            (0.0, 1.0, 0x3f8e9faf136192a7),
            (0.0, 5.0, 0x3fb6942936823ad7),
            (0.3, 2.5, 0x3fdaf4bb01469847),
            (0.6, -3.0, 0x3fdb5cae8b869a6f),
            (1.0, -4.0, 0x3fed063530bb37ca),
            (0.5, 0.0, 0x3fe0000000000000),
            (0.5, 1e-07, 0x3fe000001b59a62d),
            (0.0, 1000.0, 0x4042d4c3de17f67f),
            (1.0, -1000.0, 0xc0426847dcc88368),
            (0.2, -5.0454, 0x3fb0966c5075a902),
            (0.9, 0.1905, 0x3fecfccaa13e8721),
        ],
        &[
            (0.0, 1.0, 0x3f93a668f4ce84a8),
            (0.0, 5.0, 0x3fd0523b5746886a),
            (0.3, 2.5, 0x3fe1ee5e4944df0a),
            (0.6, -3.0, 0x3fd29293f22ee4c9),
            (1.0, -4.0, 0x3fed9646e1ecb04b),
            (0.5, 0.0, 0x3fe0000000000000),
            (0.5, 1e-07, 0x3fe00000020c28a9),
            (0.0, 1000.0, 0x404ae26def3492d5),
            (1.0, -1000.0, 0xc04a3f2ebc74ea15),
            (0.2, 2.0781, 0x3fda89f609bdaaed),
            (0.9, 4.6876, 0x3ff0097f28f88626),
        ],
        &[
            (0.0, 1.0, 0x3fa7b41993ea82df),
            (0.0, 5.0, 0x3fd54c92522e7c36),
            (1.2, 2.5, 0x40069a408cc7a9ef),
            (2.4, -3.0, 0x3fe9ef075cb5d740),
            (4.0, -4.0, 0x400e1219035ab30f),
            (2.0, 0.0, 0x4000000000000000),
            (2.0, 1e-07, 0x400000039f0d7a8d),
            (0.0, 1000.0, 0x40670504d3bccfc6),
            (4.0, -1000.0, 0xc066854a31533948),
            (0.8, -6.494, 0x3fb3942b46a4d433),
            (3.6, -3.1456, 0x4007adcaf4451e4b),
        ],
        &[
            (0.0, 1.0, 0x3f76a99155c810dd),
            (0.0, 5.0, 0x3fb3128754aecfdf),
            (0.3, 2.5, 0x3fe0fccb3176e282),
            (0.6, -3.0, 0x3fd8e00d01ca1b21),
            (1.0, -4.0, 0x3fed845d042a9574),
            (0.5, 0.0, 0x3fe0000000000000),
            (0.5, 1e-07, 0x3fe00000900eefd3),
            (0.0, 1000.0, 0x40440144e9b2b710),
            (1.0, -1000.0, 0xc043825ed08e3b42),
            (0.2, -6.5493, 0x3f8da55712fbb4d2),
            (0.9, 4.9543, 0x3ff00cca46359e38),
        ],
    ];

    #[test]
    fn length_params_match_the_recorded_values_bit_for_bit() {
        let mut wrong = Vec::new();
        for ((degree, points, knots, _), queries) in RECORDED.iter().zip(RECORDED_PARAMS) {
            let c = Bs3 {
                degree: *degree,
                knots: knots.to_vec(),
                points: points.to_vec(),
                weights: None,
                periodic: false,
            };
            for &(start, len, bits) in *queries {
                let got = length_param(&c, start, len);
                if got.map(f64::to_bits) != Some(bits) {
                    wrong.push((degree, start, len, got, f64::from_bits(bits)));
                }
            }
        }
        assert!(wrong.is_empty(), "{} wrong: {wrong:#?}", wrong.len());
    }
}
