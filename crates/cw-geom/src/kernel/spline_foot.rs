//! The starting parameter for the foot of a perpendicular on a spline curve when no guess is
//! given, as the kernel chooses it.
//!
//! - **Ends.** A point within `resabs` of the start point (in each coordinate and in distance)
//!   starts at the start; else one within `resabs` of the end point starts at the end.
//! - **Span search.** Otherwise every span is boxed by its control points and the spans are
//!   taken in order of the squared distance from the point to their box (a heap sort,
//!   ascending). The search stops at the first span whose box is farther than the best
//!   squared distance found so far. A span narrower than `1e-10` is passed over; any other
//!   is cut out as a Bézier piece and searched when the box of the piece's own control points
//!   is no farther than the best so far.
//! - **One piece.** In power form over `s ∈ [0, 1]`, the feet are the roots of
//!   `(P(s) − pos)·P′(s)`, a polynomial of degree `2p − 1` built coefficient by coefficient as
//!   dot products. The candidates are `s = 0`, those roots and `s = 1` (only `s = 0` when the
//!   root finder reports the polynomial as zero), and the one at the least squared distance
//!   (strictly less) is kept, mapped back as `(t₁ − t₀)·s + t₀`.
//! - **Roots.** Real roots on `[a, b]` with the tolerance `(|a| + |b|)·(n + 1)·1e-11`: the
//!   coefficients are scaled by the inverse of the sum of their sizes and their top ones
//!   under the tolerance dropped; a line is solved directly; higher degrees bracket the roots
//!   between the roots of the derivative (found the same way, ends excluded) and refine each
//!   bracket whose ends differ in sign by Brent's method, merging roots closer than the
//!   tolerance.
//! - **No hit.** When no piece gives a candidate, the nearer end is taken (the start on a tie).

// The negated comparisons keep the kernel's outcome when a value is NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::cvec::RESABS;
use super::spline_curve::Bs3;
use super::spline_length::{
    V4, bezier_power, bezier_power_rational, rational_power_eval, span_bezier, span_bezier_rational,
};

type V = [f64; 3];

/// The narrowest span the search cuts out.
const SPAN_WIDTH: f64 = 1e-10;
/// The relative size under which a polynomial coefficient or value counts as zero.
const ROOT_TOL: f64 = 1e-11;

/// The kernel's starting parameter for the foot of the perpendicular from `pos` to the
/// non-periodic curve `c` when no guess is given. `None` for a periodic curve (not worked
/// out here yet).
pub(crate) fn start_param(c: &Bs3, pos: V) -> Option<f64> {
    if c.periodic {
        return None;
    }
    let p = c.degree;
    let n = c.points.len();
    let (t0, t1) = (c.knots[p], c.knots[n]);
    let p0 = c.evaluate_sided(t0, 0, 0)[0];
    let p1 = c.evaluate_sided(t1, 0, 0)[0];
    if near(pos, p0) {
        return Some(t0);
    }
    if near(pos, p1) {
        return Some(t1);
    }
    if let Some(t) = span_search(c, pos) {
        return Some(t);
    }
    let d0 = len_sq(sub(pos, p0));
    let d1 = len_sq(sub(pos, p1));
    Some(if d1 < d0 { t1 } else { t0 })
}

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn len_sq(v: V) -> f64 {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
}

/// Whether `pos` lies within `resabs` of `q`, in each coordinate and in distance.
fn near(pos: V, q: V) -> bool {
    let r = RESABS;
    let dx = pos[0] - q[0];
    if r < dx || dx < -r {
        return false;
    }
    let dy = pos[1] - q[1];
    if r < dy || dy < -r {
        return false;
    }
    let dz = pos[2] - q[2];
    if r < dz || dz < -r {
        return false;
    }
    !(r * r < dy * dy + dx * dx + dz * dz)
}

/// The box of `pts`: (least, greatest) in each coordinate.
pub(super) fn bbox(pts: &[V]) -> (V, V) {
    let mut lo = pts[0];
    let mut hi = pts[0];
    for q in &pts[1..] {
        for i in 0..3 {
            if q[i] <= lo[i] {
                lo[i] = q[i];
            }
            if hi[i] <= q[i] {
                hi[i] = q[i];
            }
        }
    }
    (lo, hi)
}

/// The squared distance from `pos` to the box `(lo, hi)`.
pub(super) fn box_dist(b: &(V, V), pos: V) -> f64 {
    let mut sum = 0.0;
    for i in 0..3 {
        let d = if b.0[i] <= pos[i] {
            if b.1[i] < pos[i] {
                pos[i] - b.1[i]
            } else {
                continue;
            }
        } else {
            b.0[i] - pos[i]
        };
        if d != 0.0 {
            sum += d * d;
        }
    }
    sum
}

/// The heap sort's sift-down of entry `i` in a heap of `n` indices into `key`.
fn sift_down(n: usize, mut i: usize, key: &[f64], idx: &mut [usize]) {
    loop {
        let mut c = 2 * i + 1;
        if c + 1 < n && key[idx[c + 1]] > key[idx[c]] {
            c += 1;
        } else if c >= n {
            return;
        }
        if key[idx[c]] > key[idx[i]] {
            idx.swap(i, c);
            i = c;
        } else {
            return;
        }
    }
}

/// The indices of `key` in ascending order, as the kernel's heap sort leaves them.
pub(super) fn heap_order(key: &[f64]) -> Vec<usize> {
    let mut n = key.len();
    let mut idx: Vec<usize> = (0..n).collect();
    if n < 2 {
        return idx;
    }
    for i in (0..=(n - 2) / 2).rev() {
        sift_down(n, i, key, &mut idx);
    }
    loop {
        idx.swap(0, n - 1);
        n -= 1;
        let c = if n > 2 && key[idx[2]] > key[idx[1]] {
            2
        } else if n <= 1 {
            break;
        } else {
            1
        };
        if key[idx[c]] > key[idx[0]] {
            idx.swap(0, c);
            sift_down(n, c, key, &mut idx);
        }
        if n <= 1 {
            break;
        }
    }
    idx
}

/// The search over the spans: the parameter of the best candidate, or `None` when no span
/// was searched.
fn span_search(c: &Bs3, pos: V) -> Option<f64> {
    let p = c.degree;
    let n = c.points.len();
    let spans: Vec<usize> = (0..n - p)
        .filter(|&k| c.knots[k + p] != c.knots[k + p + 1])
        .collect();
    let dist: Vec<f64> = spans
        .iter()
        .map(|&k| box_dist(&bbox(&c.points[k..=k + p]), pos))
        .collect();
    let mut best = -2.0_f64;
    let mut found = None;
    for &j in &heap_order(&dist) {
        if -1.0 < best && best < dist[j] {
            break;
        }
        let k = spans[j];
        let (k0, k1) = (c.knots[k + p], c.knots[k + p + 1]);
        if (k1 - k0).abs() < SPAN_WIDTH {
            continue;
        }
        let hit = if c.weights.is_some() {
            let q = span_bezier_rational(c, k);
            let cart: Vec<V> = q.iter().map(|v| [v[0], v[1], v[2]]).collect();
            if !(best <= -1.0 || box_dist(&bbox(&cart), pos) <= best) {
                continue;
            }
            piece_search_rational(&bezier_power_rational(q), pos, &mut best)
        } else {
            let q = span_bezier(c, k);
            if !(best <= -1.0 || box_dist(&bbox(&q), pos) <= best) {
                continue;
            }
            piece_search(&bezier_power(q), pos, &mut best)
        };
        if let Some(s) = hit {
            found = Some((k1 - k0) * s + k0);
        }
    }
    found
}

/// The search over one piece in power form: updates `best` and returns the local parameter
/// of a candidate nearer than it was.
pub(super) fn piece_search(a: &[V], pos: V, best: &mut f64) -> Option<f64> {
    let first = *best < -1.0;
    let mut cands = vec![0.0];
    let roots = feet(a, pos);
    if let Some(r) = roots {
        cands.extend(r);
        cands.push(1.0);
    }
    let mut out = None;
    let mut take = first;
    for s in cands {
        let e = horner_v(a, s);
        let d = 0.0
            + (e[0] - pos[0]) * (e[0] - pos[0])
            + (e[1] - pos[1]) * (e[1] - pos[1])
            + (e[2] - pos[2]) * (e[2] - pos[2]);
        if take || *best > d {
            *best = d;
            take = false;
            out = Some(s);
        }
    }
    out
}

/// [`piece_search`] for a rational piece in homogeneous power form: the candidates' points
/// from the rational evaluation, the feet from [`feet_rational`].
pub(super) fn piece_search_rational(a: &[V4], pos: V, best: &mut f64) -> Option<f64> {
    let first = *best < -1.0;
    let mut cands = vec![0.0];
    if let Some(r) = feet_rational(a, pos) {
        cands.extend(r);
        cands.push(1.0);
    }
    let mut out = None;
    let mut take = first;
    for s in cands {
        let e = rational_power_eval(a, 0.0, 1.0, s).0;
        let d = 0.0
            + (e[0] - pos[0]) * (e[0] - pos[0])
            + (e[1] - pos[1]) * (e[1] - pos[1])
            + (e[2] - pos[2]) * (e[2] - pos[2]);
        if take || *best > d {
            *best = d;
            take = false;
            out = Some(s);
        }
    }
    out
}

/// `Σ aᵢ·bⱼ` into coefficient `i + j`, the dot product over the three coordinates.
fn dot_poly(a: &[V4], b: &[V4]) -> Vec<f64> {
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, u) in a.iter().enumerate() {
        for (j, w) in b.iter().enumerate() {
            let dot = 0.0 + u[0] * w[0] + u[1] * w[1] + u[2] * w[2];
            out[i + j] += dot;
        }
    }
    out
}

/// The product of two polynomials, `bⱼ·aᵢ` added into coefficient `i + j`, `a` outermost.
fn mul_poly(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += y * x;
        }
    }
    out
}

/// `a − b` coefficient by coefficient; a coefficient only one of them has is kept (negated
/// for `b`).
fn sub_poly(a: &[f64], b: &[f64]) -> Vec<f64> {
    (0..a.len().max(b.len()))
        .map(|k| match (a.get(k), b.get(k)) {
            (Some(x), Some(y)) => x - y,
            (Some(x), None) => *x,
            (None, Some(y)) => -y,
            (None, None) => unreachable!(),
        })
        .collect()
}

/// The roots on `[0, 1]` of the foot condition for a rational piece `N/w` in homogeneous
/// power form, as the kernel builds it: `N ← N − w·pos` (each coefficient as
/// `(−wₖ)·pos + Nₖ`), then `[(N − w·pos)·N′]·w − [(N − w·pos)·N]·w′` with the derivative
/// `N′, w′` of the piece. `None` when the root finder reports the polynomial as zero.
fn feet_rational(a: &[V4], pos: V) -> Option<Vec<f64>> {
    let p = a.len() - 1;
    if p < 1 {
        return None;
    }
    let shifted: Vec<V4> = a
        .iter()
        .map(|v| {
            let m = -v[3];
            [
                m * pos[0] + v[0],
                m * pos[1] + v[1],
                m * pos[2] + v[2],
                v[3],
            ]
        })
        .collect();
    let der: Vec<V4> = (1..=p)
        .map(|j| {
            if j == 1 {
                a[1]
            } else {
                let f = j as f64;
                [f * a[j][0], f * a[j][1], f * a[j][2], f * a[j][3]]
            }
        })
        .collect();
    let w: Vec<f64> = a.iter().map(|v| v[3]).collect();
    let dw: Vec<f64> = der.iter().map(|v| v[3]).collect();
    let first = mul_poly(&dot_poly(&shifted, &der), &w);
    let second = mul_poly(&dot_poly(&shifted, a), &dw);
    let poly = sub_poly(&first, &second);
    let mut out = Vec::new();
    let deg = poly.len() as i64 - 1;
    if real_roots(&poly, deg, 0.0, true, 1.0, true, &mut out) < 0 {
        return None;
    }
    Some(out)
}

/// The power form evaluated at `s`, coordinate by coordinate from the top coefficient.
pub(super) fn horner_v(a: &[V], s: f64) -> V {
    let p = a.len() - 1;
    let mut v = a[p];
    for k in (0..p).rev() {
        for i in 0..3 {
            v[i] = v[i] * s + a[k][i];
        }
    }
    v
}

/// The roots on `[0, 1]` of `(P(s) − pos)·P′(s)`, or `None` when the root finder reports the
/// polynomial as zero.
fn feet(a: &[V], pos: V) -> Option<Vec<f64>> {
    let p = a.len() - 1;
    if p < 1 {
        return None;
    }
    let mut d0 = a.to_vec();
    d0[0] = sub(a[0], pos);
    // The derivative: a₁, then j·aⱼ.
    let der: Vec<V> = (1..=p)
        .map(|j| {
            if j == 1 {
                a[1]
            } else {
                let f = j as f64;
                [f * a[j][0], f * a[j][1], f * a[j][2]]
            }
        })
        .collect();
    let mut poly = vec![0.0; d0.len() + der.len() - 1];
    for (i, u) in d0.iter().enumerate() {
        for (j, w) in der.iter().enumerate() {
            let dot = 0.0 + u[0] * w[0] + u[1] * w[1] + u[2] * w[2];
            poly[i + j] += dot;
        }
    }
    let mut out = Vec::new();
    let deg = poly.len() as i64 - 1;
    if real_roots(&poly, deg, 0.0, true, 1.0, true, &mut out) < 0 {
        return None;
    }
    Some(out)
}

/// A polynomial `c[0] + c[1]·x + … + c[m]·xᵐ` at `x`, from the top coefficient.
fn horner(c: &[f64], m: usize, x: f64) -> f64 {
    let mut v = c[m];
    for j in (0..m).rev() {
        v = v * x + c[j];
    }
    v
}

/// The real roots of the degree-`n` polynomial `c` on `[a, b]`, each end counted only when
/// asked for, appended to `out` (which it clears). Returns the count, or −1 when the
/// polynomial is zero to within the tolerance.
fn real_roots(
    c: &[f64],
    n: i64,
    a: f64,
    inc_a: bool,
    b: f64,
    inc_b: bool,
    out: &mut Vec<f64>,
) -> i64 {
    out.clear();
    let terms = (n + 1).max(0) as usize;
    let mut s = 0.0;
    for x in &c[..terms] {
        s += x.abs();
    }
    let tol = (a.abs() + b.abs()) * ((n + 1) as f64) * ROOT_TOL;
    if !(tol < s) {
        return -1;
    }
    let inv = 1.0 / s;
    let pn: Vec<f64> = c[..terms].iter().map(|x| inv * x).collect();
    let mut m = n as usize;
    while m > 0 && tol > pn[m].abs() {
        m -= 1;
    }
    if m == 0 {
        return 0;
    }
    if m == 1 {
        let x = -pn[0] / pn[1];
        let low = if inc_a { x + tol > a } else { x - tol > a };
        let high = if inc_b { b > x - tol } else { b > x + tol };
        if !(low && high) {
            return 0;
        }
        let r = if inc_a && a > x {
            a
        } else if inc_b && x > b {
            b
        } else {
            x
        };
        out.push(r);
        return 1;
    }
    let der: Vec<f64> = (1..=m).map(|i| (i as f64) * pn[i]).collect();
    let mut dr = Vec::new();
    let k = real_roots(&der, m as i64 - 1, a, false, b, false, &mut dr);
    if k == -1 {
        return 0;
    }
    let k = k as usize;
    let f = |x: f64| horner(&pn, m, x);
    let (mut hi, mut fhi) = (a, 0.0);
    let mut pending = false;
    // The brackets end at the derivative's roots and then at `b`.
    for (i, end) in dr.iter().copied().chain(std::iter::once(b)).enumerate() {
        if out.len() > m {
            break;
        }
        let (lo, flo) = if i == 0 {
            let fa = f(a);
            if tol >= fa.abs() && inc_a {
                out.push(a);
            }
            (a, fa)
        } else {
            (hi, fhi)
        };
        hi = end;
        fhi = f(hi);
        let root = if (0.0 > flo && fhi > 0.0) || (flo > 0.0 && 0.0 > fhi) {
            pending = false;
            brent_bracket(lo, hi, 0.0, &f)
        } else if pending {
            pending = false;
            lo
        } else if tol > fhi.abs() {
            if i != k {
                pending = true;
                continue;
            } else if inc_b {
                hi
            } else {
                continue;
            }
        } else {
            continue;
        };
        out.push(root);
        let c = out.len();
        if c > 1 && out[c - 2] >= out[c - 1] - tol {
            out[c - 2] = (out[c - 2] + out[c - 1]) * 0.5;
            out.pop();
        }
    }
    out.len() as i64
}

/// Brent's method on a bracket, taking either end whose value is under `1e-11` in size.
fn brent_bracket(a: f64, b: f64, xtol: f64, f: &impl Fn(f64) -> f64) -> f64 {
    let fa = f(a);
    if ROOT_TOL > fa.abs() {
        return a;
    }
    let fb = f(b);
    if ROOT_TOL > fb.abs() {
        return b;
    }
    brent(a, b, fa, fb, xtol, f)
}

/// Brent's root finding on `[a, b]` with `f(a) = fa`, `f(b) = fb`, in the kernel's order of
/// operations; `tol1 = 2e-11·|b| + xtol/2`, and no limit on the number of steps.
fn brent(
    mut a: f64,
    mut b: f64,
    mut fa: f64,
    mut fb: f64,
    xtol: f64,
    f: &impl Fn(f64) -> f64,
) -> f64 {
    let half_xtol = xtol * 0.5;
    let eps2 = ROOT_TOL + ROOT_TOL;
    'outer: loop {
        let mut c = a;
        let mut fc = fa;
        let mut d = b - a;
        let mut e = d;
        loop {
            if fb.abs() > fc.abs() {
                a = b;
                fa = fb;
                b = c;
                fb = fc;
                c = a;
                fc = fa;
            }
            let tol1 = b.abs() * eps2 + half_xtol;
            let xm = (c - b) * 0.5;
            if !(xm.abs() > tol1) || fb == 0.0 {
                return b;
            }
            let interpolate = !(tol1 > e.abs()) && !(fb.abs() >= fa.abs());
            let mut bisect = true;
            if interpolate {
                let s = fb / fa;
                let two_xm = xm + xm;
                let (mut pp, mut qq);
                if a == c {
                    qq = 1.0 - s;
                    pp = two_xm;
                } else {
                    let r = fb / fc;
                    let q = fa / fc;
                    let r1 = r - 1.0;
                    let qr = q - r;
                    let q1 = q - 1.0;
                    let q2 = q * two_xm;
                    qq = q1 * r1;
                    qq *= s - 1.0;
                    pp = qr * q2 - (b - a) * r1;
                }
                pp *= s;
                if pp > 0.0 {
                    qq = -qq;
                } else {
                    pp = -pp;
                }
                let e_old = e;
                let min1 = xm * 3.0 * qq - (qq * tol1).abs();
                e = d;
                if min1 > pp + pp && (e_old * 0.5 * qq).abs() > pp {
                    d = pp / qq;
                    bisect = false;
                }
            }
            if bisect {
                e = xm;
                d = xm;
            }
            a = b;
            fa = fb;
            if d.abs() > tol1 {
                b += d;
            } else if xm > 0.0 {
                b += tol1;
            } else {
                b -= tol1;
            }
            fb = f(b);
            if (fc / fc.abs()) * fb > 0.0 {
                continue 'outer;
            }
        }
    }
}
