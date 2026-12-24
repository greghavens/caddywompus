//! Spline surface evaluation in the kernel's exact form.
//!
//! The kernel does not evaluate a B-spline surface with de Boor's algorithm. For the span that
//! holds the parameter it builds a one-span patch, converts that patch to power form and runs a
//! Taylor shift on it. Every rounding step below follows that order, so points and derivatives
//! come out bit for bit as the kernel's:
//!
//! 1. **Span choice.** The span is the one with `t0 ≤ t < t1`, moved one span towards the side
//!    the evaluation looks from when the parameter is within `1e-10` of the near end. The side is
//!    the one facing the middle of the parameter range: from above below the middle, from below
//!    at or above it.
//! 2. **Bézier extraction.** The window of `p + 1` control points per direction gets `t1`
//!    inserted at its right end, first along u then along v, then `t0` at its left end, first
//!    along u then along v. A right insertion writes `(1 − d)·P[j−1] + d·P[j]` with
//!    `d = (t1 − T[i−m]) / (T[i+p−r−m] − T[i−m])` at point `j = p − m`; a left insertion writes
//!    `(1 − d)·P[j+1] + d·P[j]` with `d = (t1 − t0) / (t1 − T[i+m])`.
//! 3. **Power form.** Repeated backward differences along u, then along v; each coefficient is
//!    then multiplied by `C(p_v, j)·C(p_u, i)`.
//! 4. **Taylor shift.** The local parameters are `s = (t − t0)·(1 / (t1 − t0))`. Along v each row
//!    is shifted in place, `c[j] ← s·c[j+1] + c[j]`, once per derivative order; then along u.
//! 5. **Scaling.** The `(a, b)` derivative is multiplied by `(a!·b!)·(((1/Δv)^b)·(1/Δu)^a)`, the
//!    powers formed by repeated multiplication.
//!
//! 6. **Rational surfaces** run step 2 on the weighted points `(w·x, w·y, w·z, w)`, store the
//!    extracted patch unweighted (`· (1/w)`) and weight it again (`· w`) for steps 3–4. The
//!    Taylor coefficients of the point then follow from those of the weighted point `A` and of
//!    the weight `w` by `S[a][b] = (A[a][b] − Σ w[k][l]·S[a−k][b−l])·(1/w[0][0])`, the sum over
//!    `(k, l) ≠ (0, 0)` with `k` outer, `l` inner, taken in order of total order `a + b` and,
//!    within it, of rising `a`; step 5 then scales them.

use cw_nurbs::NurbsSurface;

/// The kernel's tolerance for "at the end of a span".
const SPAN_END_TOLERANCE: f64 = 1e-10;

/// Point and partial derivatives up to second order, in the kernel's arithmetic.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct KernelSurfaceDerivs {
    pub point: [f64; 3],
    pub du: [f64; 3],
    pub dv: [f64; 3],
    pub duu: [f64; 3],
    pub duv: [f64; 3],
    pub dvv: [f64; 3],
}

/// Side the evaluation looks from: `+1` from above, `−1` from below.
pub(super) fn side_towards_middle(t: f64, lo: f64, hi: f64) -> i8 {
    let mid = 0.5 * (lo + hi);
    if t < mid { 1 } else { -1 }
}

/// The side a surface evaluation given no side looks from: `+1` (from above) within `1e-10`
/// of the range start, `−1` (from below) everywhere else.
pub(super) fn side_from_start(t: f64, lo: f64) -> i8 {
    if lo + 1e-10 > t { 1 } else { -1 }
}

/// The span index `i` (`T[i] ≤ t < T[i+1]`, `p ≤ i < n`) the kernel evaluates in.
pub(super) fn kernel_span(knots: &[f64], p: usize, n: usize, t: f64, side: i8) -> usize {
    // The search: the last span starting at or below `t`, clamped to the valid spans; a
    // parameter exactly on an interior knot lands in the span starting there.
    let mut i = p;
    while i + 1 < n && knots[i + 1] <= t {
        i += 1;
    }
    // Skip zero-length spans.
    while i + 1 < n && knots[i + 1] == knots[i] {
        i += 1;
    }
    if side < 0 {
        if t < knots[i] + SPAN_END_TOLERANCE {
            let mut j = i;
            while j > p && knots[j] == knots[i] {
                j -= 1;
            }
            if knots[j] < knots[i] {
                i = j;
            }
        }
    } else if t > knots[i + 1] - SPAN_END_TOLERANCE {
        let mut j = i + 1;
        while j + 1 < n && knots[j + 1] == knots[j] {
            j += 1;
        }
        if j < n {
            i = j;
        }
    }
    i
}

pub(super) fn binomial(n: usize, k: usize) -> f64 {
    let mut r: u64 = 1;
    for q in 1..=k {
        r = r * (n - q + 1) as u64 / q as u64;
    }
    r as f64
}

fn factorial(n: usize) -> i64 {
    (1..=n as i64).product::<i64>().max(1)
}

/// Inserts `t1` at the right end of a window of `p + 1` points. Each insertion `r` walks
/// back from the last window point; its knots walk back from `T[i+p−r]` and `T[i]`.
pub(super) fn insert_right<const D: usize>(w: &mut [[f64; D]], knots: &[f64], i: usize, p: usize) {
    let t1 = knots[i + 1];
    let mut r = 0;
    while knots[i + p - r] != t1 {
        let mut m = 0;
        while knots[i + p - r - m] != t1 {
            let j = p - m;
            let lo = knots[i - m];
            let d = (t1 - lo) / (knots[i + p - r - m] - lo);
            let e = 1.0 - d;
            for c in 0..D {
                w[j][c] = e * w[j - 1][c] + d * w[j][c];
            }
            m += 1;
        }
        r += 1;
    }
}

/// Inserts `t0` at the left end of a window of `p + 1` points.
pub(super) fn insert_left<const D: usize>(w: &mut [[f64; D]], knots: &[f64], i: usize, p: usize) {
    let t0 = knots[i];
    let t1 = knots[i + 1];
    let num = t1 - t0;
    // The left neighbours are walked by their knot index `m` relative to `i`.
    let mut m0 = 1 - p as isize;
    while knots[(i as isize + m0) as usize] != t0 {
        let mut m = m0;
        let mut j = 0usize;
        loop {
            let d = num / (t1 - knots[(i as isize + m) as usize]);
            let e = 1.0 - d;
            for c in 0..D {
                w[j][c] = e * w[j + 1][c] + d * w[j][c];
            }
            m += 1;
            j += 1;
            if knots[(i as isize + m) as usize] == t0 {
                break;
            }
        }
        m0 += 1;
    }
}

/// Backward differences in place, `r` passes.
pub(super) fn differences<const D: usize>(w: &mut [[f64; D]], p: usize) {
    for r in 0..p {
        for j in (r + 1..=p).rev() {
            for c in 0..D {
                w[j][c] -= w[j - 1][c];
            }
        }
    }
}

/// One Taylor-shift pass set: `passes` passes of `c[j] ← s·c[j+1] + c[j]`.
fn taylor<const D: usize>(w: &mut [[f64; D]], p: usize, s: f64, passes: usize) {
    for r in 0..passes.min(p + 1) {
        for j in (r..p).rev() {
            for c in 0..D {
                // `c[j] + s·c[j+1]` rounds the same as the kernel's `s·c[j+1] + c[j]`.
                w[j][c] += s * w[j + 1][c];
            }
        }
    }
}

/// One direction's net while the kernel clamps it: the full knot vector and, for each
/// control-point index along the direction, the row of Cartesian points `[x, y, z, w]` across.
struct ClampNet {
    knots: Vec<f64>,
    rows: Vec<Vec<[f64; 4]>>,
}

impl ClampNet {
    /// Inserts `a` once (it must lie within the range), as the kernel's clamp does: each
    /// affected point `P_i` (in slot `i`, the slots before it unchanged, those after shifted
    /// on) becomes `α·P_i + (1 − α)·P_{i−1}` with `α = (a − k_i)/(k_{i+p} − k_i)`; a rational
    /// direction blends its weights `w = (1 − α)·w_{i−1} + α·w_i` and its points with the ratio
    /// `α·w_i / w` (otherwise [`clamp`](Self::clamp) puts every weight back in its slot).
    fn insert(&mut self, p: usize, a: f64, rational: bool) {
        let k = &self.knots;
        let s = (0..k.len() - 1).rev().find(|&j| k[j] <= a).unwrap_or(0);
        let m = k.iter().filter(|&&x| x == a).count();
        let old = &self.rows;
        let mut q = old.clone();
        q.insert(s + 1 - m, old[s - m].clone());
        for i in (s + 1 - p..=s - m).rev() {
            let al = (a - k[i]) / (k[i + p] - k[i]);
            let c0 = 1.0 - al;
            for r in 0..old[i].len() {
                let (y, x) = (old[i][r], old[i - 1][r]);
                q[i][r] = if rational {
                    let wy = al * y[3];
                    let w = c0 * x[3] + wy;
                    let ratio = wy / w;
                    let rest = 1.0 - ratio;
                    [
                        ratio * y[0] + rest * x[0],
                        ratio * y[1] + rest * x[1],
                        ratio * y[2] + rest * x[2],
                        w,
                    ]
                } else {
                    [
                        al * y[0] + c0 * x[0],
                        al * y[1] + c0 * x[1],
                        al * y[2] + c0 * x[2],
                        0.0,
                    ]
                };
            }
        }
        self.knots.insert(s + 1, a);
        self.rows = q;
    }

    /// Clamps the direction (degree `p`) at both ends of its range: the range start inserted
    /// as often as it falls short of `p` copies at or before the range start, and as many
    /// points dropped before it, then likewise at the end; the outer knots are then set to the
    /// range ends.
    fn clamp(&mut self, p: usize, rational: bool) {
        // A direction that is not rational is clamped in place: each slot keeps its weight.
        let kept: Vec<Vec<f64>> = self
            .rows
            .iter()
            .map(|r| r.iter().map(|c| c[3]).collect())
            .collect();
        // The insertions at an end are counted from the copies of its knot outside the range
        // (at or before the start, at or after the end), not from any repeated inside it.
        let a = self.knots[p];
        let outside = self.knots[..=p].iter().filter(|&&x| x == a).count();
        let drop = p.saturating_sub(outside);
        for _ in 0..drop {
            self.insert(p, a, rational);
        }
        self.knots.drain(..drop);
        self.rows.drain(..drop);
        let e = self.knots.len() - 1 - p;
        let b = self.knots[e];
        let outside = self.knots[e..].iter().filter(|&&x| x == b).count();
        let drop = p.saturating_sub(outside);
        for _ in 0..drop {
            self.insert(p, b, rational);
        }
        let (nk, nr) = (self.knots.len(), self.rows.len());
        self.knots.truncate(nk - drop);
        self.rows.truncate(nr - drop);
        for x in &mut self.knots[..=p] {
            *x = a;
        }
        let l = self.knots.len();
        for x in &mut self.knots[l - 1 - p..] {
            *x = b;
        }
        if !rational {
            for (row, ws) in self.rows.iter_mut().zip(&kept) {
                for (c, &w) in row.iter_mut().zip(ws) {
                    c[3] = w;
                }
            }
        }
    }
}

/// Whether the full knot vector `k` of degree `p` is clamped: its first and last `p + 1`
/// knots equal the range ends.
fn knots_clamped(k: &[f64], p: usize) -> bool {
    let n = k.len();
    k[..=p].iter().all(|&x| x == k[p]) && k[n - 1 - p..].iter().all(|&x| x == k[n - 1 - p])
}

/// The surface the kernel holds for `s`: the kernel builds every spline surface clamped, so a
/// direction given unclamped knots is clamped by knot insertion at its range ends (U first,
/// then V), changing the control points but not the shape. `None` when `s` is already
/// clamped in both directions (the kernel holds it as given) or empty.
pub(crate) fn kernel_clamped(s: &NurbsSurface) -> Option<NurbsSurface> {
    if s.is_empty() {
        return None;
    }
    let (pu, pv) = (s.degree_u(), s.degree_v());
    let (ku, kv) = (s.evaluation_knots_u(), s.evaluation_knots_v());
    let (cu, cv) = (knots_clamped(ku, pu), knots_clamped(kv, pv));
    if cu && cv {
        return None;
    }
    let rational = s.is_rational();
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let w = s.weights();
    let at = |i: usize, j: usize| {
        let p = s.control_point(i, j);
        [p.x, p.y, p.z, w.map_or(1.0, |w| w[i * nv + j])]
    };
    // Rows along U: rows[i][j].
    let mut net = ClampNet {
        knots: ku.to_vec(),
        rows: (0..nu)
            .map(|i| (0..nv).map(|j| at(i, j)).collect())
            .collect(),
    };
    let [ru, rv] = s.rational_directions();
    if !cu {
        net.clamp(pu, rational && ru);
    }
    let ku = net.knots;
    let nu = net.rows.len();
    // Rows along V: rows[j][i].
    let mut net = ClampNet {
        knots: kv.to_vec(),
        rows: (0..nv)
            .map(|j| (0..nu).map(|i| net.rows[i][j]).collect())
            .collect(),
    };
    if !cv {
        net.clamp(pv, rational && rv);
    }
    let kv = net.knots;
    let nv = net.rows.len();
    let mut points = Vec::with_capacity(nu * nv);
    let mut weights = Vec::new();
    for i in 0..nu {
        for row in &net.rows {
            let c = row[i];
            points.push(cw_math::Point3::new(c[0], c[1], c[2]));
            if rational {
                weights.push(c[3]);
            }
        }
    }
    let out = NurbsSurface::from_kernel_net(
        [pu, pv],
        [nu, nv],
        points,
        rational.then_some(weights),
        [&ku, &kv],
    );
    Some(
        out.with_kernel_forms(s.kernel_forms())
            .with_singularity(s.singularity())
            .with_rational_directions(s.rational_directions()),
    )
}

/// The surface evaluator's own wrap of a periodic direction's parameter `t` (range `[a, b]`),
/// looking from `side`: mapped by whole periods into the range moved `1e-10` up (from below,
/// `side < 0`) or down (from above, `side > 0`), then taken back one period when at or past
/// the moved range's end.
pub(crate) fn periodic_surface_parameter(a: f64, b: f64, t: f64, side: i8) -> f64 {
    let per = b - a;
    let (mut lo, mut hi) = (a, b);
    if side < 0 {
        lo += 1e-10;
        hi += 1e-10;
    } else if side > 0 {
        lo -= 1e-10;
        hi -= 1e-10;
    }
    let mut t = t;
    let _ = super::periodic::map_into_interval(lo, hi, &mut t, per);
    if t >= hi {
        t -= per;
    }
    t
}

/// Evaluates a non-rational surface at `(u, v)` in the kernel's arithmetic, with derivatives up
/// to `order` (at most 2), from the side the product's surface evaluator takes at a knot (facing
/// the middle of the range). `None` for an empty surface.
pub(crate) fn evaluate(
    s: &NurbsSurface,
    u: f64,
    v: f64,
    order: usize,
) -> Option<KernelSurfaceDerivs> {
    evaluate_from(s, u, v, order, false)
}

/// [`evaluate`] as the spline routines' own evaluation given no side takes it: from above
/// within `1e-10` of the range start, from below everywhere else (`from_start`), or facing the
/// middle.
pub(crate) fn evaluate_from(
    s: &NurbsSurface,
    u: f64,
    v: f64,
    order: usize,
    from_start: bool,
) -> Option<KernelSurfaceDerivs> {
    if s.is_empty() {
        return None;
    }
    let rational = s.is_rational();
    let hom = s.homogeneous_points();
    let (pu, pv) = (s.degree_u(), s.degree_v());
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let ku = s.evaluation_knots_u();
    let kv = s.evaluation_knots_v();
    let ur = s.u_range();
    let vr = s.v_range();
    // A periodic direction takes its parameter into the range first.
    let forms = s.kernel_forms();
    let u = if forms[0] == 2 {
        periodic_surface_parameter(ur.start, ur.end, u, 0)
    } else {
        u
    };
    let v = if forms[1] == 2 {
        periodic_surface_parameter(vr.start, vr.end, v, 0)
    } else {
        v
    };
    let (su, sv) = if from_start {
        (side_from_start(u, ur.start), side_from_start(v, vr.start))
    } else {
        (
            side_towards_middle(u, ur.start, ur.end),
            side_towards_middle(v, vr.start, vr.end),
        )
    };
    let iu = kernel_span(ku, pu, nu, u, su);
    let iv = kernel_span(kv, pv, nv, v, sv);
    // The window, indexed [a][b] with a along u, b along v.
    let mut q: Vec<Vec<[f64; 4]>> = (0..=pu)
        .map(|a| {
            (0..=pv)
                .map(|b| hom[(iu - pu + a) * nv + iv - pv + b])
                .collect()
        })
        .collect();
    let mut col = vec![[0.0f64; 4]; pu + 1];
    let along_u =
        |q: &mut Vec<Vec<[f64; 4]>>, col: &mut Vec<[f64; 4]>, f: &dyn Fn(&mut [[f64; 4]])| {
            for b in 0..=pv {
                for a in 0..=pu {
                    col[a] = q[a][b];
                }
                f(col);
                for a in 0..=pu {
                    q[a][b] = col[a];
                }
            }
        };
    along_u(&mut q, &mut col, &|w| insert_right(w, ku, iu, pu));
    for row in q.iter_mut() {
        insert_right(row, kv, iv, pv);
    }
    along_u(&mut q, &mut col, &|w| insert_left(w, ku, iu, pu));
    for row in q.iter_mut() {
        insert_left(row, kv, iv, pv);
    }
    if rational {
        // The extracted patch is stored unweighted and re-weighted for the power form.
        for row in q.iter_mut() {
            for c in row.iter_mut() {
                let inv = 1.0 / c[3];
                for x in c.iter_mut().take(3) {
                    *x *= inv;
                }
                let w = c[3];
                for x in c.iter_mut().take(3) {
                    *x *= w;
                }
            }
        }
    }
    along_u(&mut q, &mut col, &|w| differences(w, pu));
    for row in q.iter_mut() {
        differences(row, pv);
    }
    for (a, row) in q.iter_mut().enumerate() {
        for (b, c) in row.iter_mut().enumerate() {
            let f = binomial(pv, b) * binomial(pu, a);
            for x in c.iter_mut() {
                *x *= f;
            }
        }
    }
    let (t0u, t1u) = (ku[iu], ku[iu + 1]);
    let (t0v, t1v) = (kv[iv], kv[iv + 1]);
    let inv_u = 1.0 / (t1u - t0u);
    let inv_v = 1.0 / (t1v - t0v);
    let su = inv_u * (u - t0u);
    let sv = inv_v * (v - t0v);
    for row in q.iter_mut() {
        taylor(row, pv, sv, order + 1);
    }
    along_u(&mut q, &mut col, &|w| taylor(w, pu, su, order + 1));
    if rational {
        // A rational derivative past the degree is not zero: the quotient runs to the order
        // asked for, with the weighted coefficients past the degree taken as zero.
        let inv_w = 1.0 / q[0][0][3];
        let mut out = vec![vec![[0.0f64; 4]; order + 1]; order + 1];
        for d in 0..=order {
            for a in 0..=d {
                let b = d - a;
                let mut acc = if a <= pu && b <= pv {
                    q[a][b]
                } else {
                    [0.0; 4]
                };
                for k in 0..=a.min(pu) {
                    for l in 0..=b.min(pv) {
                        if k == 0 && l == 0 {
                            continue;
                        }
                        let wk = q[k][l][3];
                        let sv = out[a - k][b - l];
                        for c in 0..3 {
                            acc[c] -= wk * sv[c];
                        }
                    }
                }
                for x in acc.iter_mut().take(3) {
                    *x *= inv_w;
                }
                out[a][b] = acc;
            }
        }
        q = out;
    }
    let at = |a: usize, b: usize| -> [f64; 3] {
        if !rational && (a > pu || b > pv) {
            return [0.0; 3];
        }
        let mut pv_pow = 1.0;
        for _ in 0..b {
            pv_pow *= inv_v;
        }
        let mut sc = pv_pow;
        for _ in 0..a {
            sc *= inv_u;
        }
        let f = (factorial(a) * factorial(b)) as f64 * sc;
        let c = q[a][b];
        if a == 0 && b == 0 {
            [c[0], c[1], c[2]]
        } else {
            [c[0] * f, c[1] * f, c[2] * f]
        }
    };
    Some(KernelSurfaceDerivs {
        point: at(0, 0),
        du: if order >= 1 { at(1, 0) } else { [0.0; 3] },
        dv: if order >= 1 { at(0, 1) } else { [0.0; 3] },
        duu: if order >= 2 { at(2, 0) } else { [0.0; 3] },
        duv: if order >= 2 { at(1, 1) } else { [0.0; 3] },
        dvv: if order >= 2 { at(0, 2) } else { [0.0; 3] },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;
    use cw_nurbs::NurbsSurfaceProperties;

    /// The degree-2 test surface: 40 uniform spans each way, `x = j/41`, `y = ±1` alternating
    /// along u, `z = ±1` alternating along v.
    fn surface() -> NurbsSurface {
        let mut knots = vec![0.0, 0.0, 0.0];
        for i in 1..40 {
            knots.push(i as f64 / 40.0);
        }
        knots.extend([1.0, 1.0, 1.0]);
        let n = knots.len() - 3;
        let alt = |k: usize| if k.is_multiple_of(2) { 1.0 } else { -1.0 };
        let mut cps = Vec::new();
        for i in 0..n {
            for j in 0..n {
                cps.push(Point3::new(j as f64 / (n as f64 - 1.0), alt(i), alt(j)));
            }
        }
        NurbsSurface::create(
            2,
            2,
            n,
            n,
            &cps,
            &knots,
            &knots,
            &[],
            NurbsSurfaceProperties::OPEN,
            NurbsSurfaceProperties::OPEN,
        )
        .unwrap()
    }

    fn h(s: &str) -> f64 {
        let (neg, s) = s.strip_prefix('-').map_or((false, s), |r| (true, r));
        let v = if s == "0x0.0p+0" {
            0.0
        } else {
            let s = s.strip_prefix("0x1.").unwrap();
            let (m, e) = s.split_once('p').unwrap();
            let m = u64::from_str_radix(m, 16).unwrap();
            let e: i32 = e.parse().unwrap();
            f64::from_bits((((e + 1023) as u64) << 52) | m)
        };
        if neg { -v } else { v }
    }

    fn v3(a: [&str; 3]) -> [f64; 3] {
        [h(a[0]), h(a[1]), h(a[2])]
    }

    fn bits(a: [f64; 3]) -> [u64; 3] {
        a.map(f64::to_bits)
    }

    /// Points and first derivatives recorded from the product's evaluator.
    #[test]
    fn matches_recorded_points_and_first_derivatives() {
        let s = surface();
        type Row = (
            (f64, f64),
            [&'static str; 3],
            [&'static str; 3],
            [&'static str; 3],
        );
        let rows: [Row; 6] = [
            (
                (0.5, 0.0375),
                [
                    "0x1.8f9c18f9c18fap-5",
                    "0x1.0000000000000p-52",
                    "0x1.0000000000000p-1",
                ],
                ["0x0.0p+0", "-0x1.3fffffffffffap+6", "0x0.0p+0"],
                ["0x1.f3831f3831f36p-1", "0x0.0p+0", "0x1.4000000000000p-46"],
            ),
            (
                (0.5, 0.0612345),
                [
                    "0x1.26a67726d1f16p-4",
                    "0x1.0000000000000p-52",
                    "-0x1.fac092966af22p-2",
                ],
                ["0x0.0p+0", "-0x1.3fffffffffffap+6", "0x0.0p+0"],
                ["0x1.f3831f3831f38p-1", "0x0.0p+0", "-0x1.032ca57a786d7p+3"],
            ),
            (
                (0.1, 0.9),
                ["0x1.c7ce0c7ce0c7dp-1", "-0x1.0000000000000p-52", "0x0.0p+0"],
                ["0x0.0p+0", "-0x1.4000000000000p+6", "0x0.0p+0"],
                ["0x1.f3831f3831f38p-1", "0x0.0p+0", "-0x1.3fffffffffffbp+6"],
            ),
            (
                (0.333, 0.777),
                [
                    "0x1.8a5d68a5d68a6p-1",
                    "0x1.bda5119ce0774p-2",
                    "0x1.2d77318fc5048p-3",
                ],
                ["0x0.0p+0", "0x1.cccccccccccaep+4", "0x0.0p+0"],
                ["0x1.f3831f3831f38p-1", "0x0.0p+0", "0x1.0ccccccccccc8p+6"],
            ),
            (
                (0.0125, 0.0125),
                [
                    "0x1.5da895da895dbp-6",
                    "-0x1.0000000000000p-2",
                    "-0x1.0000000000000p-2",
                ],
                ["0x0.0p+0", "-0x1.4000000000000p+5", "0x0.0p+0"],
                ["0x1.76a2576a2576bp+0", "0x0.0p+0", "-0x1.4000000000000p+5"],
            ),
            (
                (0.71, 0.29),
                [
                    "0x1.2e3472e3472e3p-2",
                    "-0x1.eb851eb851eaap-2",
                    "0x1.eb851eb851ec8p-2",
                ],
                ["0x0.0p+0", "-0x1.0000000000019p+4", "0x0.0p+0"],
                ["0x1.f3831f3831f3dp-1", "0x0.0p+0", "-0x1.fffffffffffbbp+3"],
            ),
        ];
        for ((u, v), p, du, dv) in rows {
            let d = evaluate(&s, u, v, 1).unwrap();
            assert_eq!(bits(d.point), bits(v3(p)), "point at ({u}, {v})");
            assert_eq!(bits(d.du), bits(v3(du)), "du at ({u}, {v})");
            assert_eq!(bits(d.dv), bits(v3(dv)), "dv at ({u}, {v})");
        }
    }

    /// At an interior knot the span is the one facing the middle of the range.
    #[test]
    fn knot_side_faces_the_middle() {
        let s = surface();
        let rows: [(usize, &str, &str); 8] = [
            (1, "0x1.4000000000000p+6", "0x0.0p+0"),
            (4, "-0x1.4000000000000p+6", "-0x1.0000000000000p-52"),
            (8, "-0x1.3fffffffffffep+6", "-0x1.2000000000000p-51"),
            (12, "-0x1.4000000000001p+6", "0x1.4000000000000p-50"),
            (20, "-0x1.3fffffffffffap+6", "0x1.0000000000000p-52"),
            (30, "-0x1.3fffffffffffbp+6", "0x0.0p+0"),
            (36, "-0x1.3fffffffffffbp+6", "0x0.0p+0"),
            (39, "0x1.3fffffffffffbp+6", "0x0.0p+0"),
        ];
        for (k, du_y, p_y) in rows {
            let t = k as f64 / 40.0;
            let d = evaluate(&s, t, 0.33, 1).unwrap();
            assert_eq!(d.du[1].to_bits(), h(du_y).to_bits(), "du.y at knot {k}");
            assert_eq!(d.point[1].to_bits(), h(p_y).to_bits(), "y at knot {k}");
            let d = evaluate(&s, 0.33, t, 1).unwrap();
            assert_eq!(d.dv[2].to_bits(), h(du_y).to_bits(), "dv.z at knot {k}");
        }
    }

    /// A rational degree-(2, 3) surface with uneven knots, and the same net unweighted: points,
    /// first and second derivatives (`uu`, `uv`, `vv`) recorded from the product's evaluator.
    #[test]
    fn matches_recorded_rational_and_uneven() {
        let ku = [0.0, 0.0, 0.0, 0.3, 0.55, 1.0, 1.0, 1.0];
        let kv = [0.0, 0.0, 0.0, 0.0, 0.4, 0.7, 1.3, 1.3, 1.3, 1.3];
        let (nu, nv) = (5usize, 6usize);
        let mut cps = Vec::new();
        let mut ws = Vec::new();
        for i in 0..nu {
            for j in 0..nv {
                let (fi, fj) = (i as f64, j as f64);
                cps.push(Point3::new(
                    fi * 0.7 + 0.1 * fj,
                    fj * 0.45 - 0.05 * fi * fi,
                    ((i * 7 + j * 3) % 5) as f64 * 0.3 - 0.6,
                ));
                ws.push(1.0 + ((i * 5 + j * 2) % 7) as f64 * 0.15);
            }
        }
        let rp = NurbsSurfaceProperties::OPEN | NurbsSurfaceProperties::RATIONAL;
        let rat = NurbsSurface::create(2, 3, nu, nv, &cps, &ku, &kv, &ws, rp, rp).unwrap();
        let open = NurbsSurfaceProperties::OPEN;
        let plain = NurbsSurface::create(2, 3, nu, nv, &cps, &ku, &kv, &[], open, open).unwrap();
        type Row = (f64, f64, [[&'static str; 3]; 12]);
        let rows: [Row; 6] = [
            (
                0.1,
                0.2,
                [
                    [
                        "0x1.1678638f1027bp-1",
                        "0x1.0c3ddf25938bep-1",
                        "-0x1.516388b9753c9p-4",
                    ],
                    [
                        "0x1.0797dec381fd1p+2",
                        "-0x1.78f930510e148p-1",
                        "-0x1.81b4fc0da0c9bp-1",
                    ],
                    [
                        "0x1.aed1fe9132737p-3",
                        "0x1.385f6abc68df0p+1",
                        "0x1.809f3db4f3766p-2",
                    ],
                    [
                        "-0x1.3650a3024a736p+1",
                        "-0x1.a6d0e6661dad9p-1",
                        "0x1.83649d789a2b3p+2",
                    ],
                    [
                        "-0x1.281f9adbbbe0bp-3",
                        "0x1.00f2ce4eede43p+1",
                        "-0x1.1301c97c0eb7ep-1",
                    ],
                    [
                        "0x1.46ec2c8cbed55p-1",
                        "-0x1.93eba0a0fdd08p+2",
                        "0x1.3add836f466e6p-5",
                    ],
                    [
                        "0x1.1af419a557d73p-1",
                        "0x1.04ab29736bfe5p-1",
                        "-0x1.f9aad3322fd12p-4",
                    ],
                    [
                        "0x1.fad40a57eb504p+1",
                        "-0x1.9dbcc48676f30p-2",
                        "-0x1.0322cb1c122c1p+0",
                    ],
                    [
                        "0x1.ec350c75599edp-2",
                        "0x1.14ddd70202696p+1",
                        "0x1.185764371837fp-1",
                    ],
                    [
                        "-0x1.c48676f31219fp+2",
                        "-0x1.6a052bf5a813ap-1",
                        "0x1.fc546b829042cp+2",
                    ],
                    [
                        "-0x1.0aaaaaaaaaaabp-50",
                        "-0x1.4d55555555556p-52",
                        "-0x1.7b8196da42701p+0",
                    ],
                    [
                        "-0x1.160da9ff323c7p+0",
                        "-0x1.38cf5f3f1883ep+2",
                        "-0x1.397829cbc15f0p-4",
                    ],
                ],
            ),
            (
                0.3,
                0.4,
                [
                    [
                        "0x1.442cb175849ffp+0",
                        "0x1.89ca62a82a3bbp-1",
                        "-0x1.e64e796cac5d5p-4",
                    ],
                    [
                        "0x1.409978bc0a40fp+1",
                        "-0x1.9a1d2ca921c66p-1",
                        "-0x1.20339b9bbcc45p+0",
                    ],
                    [
                        "0x1.71cc5f506ad70p-4",
                        "0x1.af84d4cfa6c0bp+0",
                        "0x1.4d71feded8a31p-2",
                    ],
                    [
                        "0x1.65cf7ad8d1115p+1",
                        "-0x1.2191fe1af7d85p+0",
                        "0x1.e768c2e036238p+2",
                    ],
                    [
                        "0x1.2bbc0defd4fa0p-1",
                        "0x1.bba954ad53510p+0",
                        "-0x1.04cdecfa7a945p+1",
                    ],
                    [
                        "0x1.4124bb060e8cbp+0",
                        "-0x1.77069879a1bf1p+1",
                        "0x1.f0710290b22cap-4",
                    ],
                    [
                        "0x1.47f1cb94697bcp+0",
                        "0x1.87802837b55a1p-1",
                        "-0x1.5731b599b00c0p-3",
                    ],
                    [
                        "0x1.45d1745d1745fp+1",
                        "-0x1.1745d1745d16fp-1",
                        "-0x1.4fd4287b0cad7p+0",
                    ],
                    [
                        "0x1.431d5667afa19p-2",
                        "0x1.6b810134a5934p+0",
                        "0x1.c0809a52c9bedp-2",
                    ],
                    [
                        "-0x1.1745d1745d17ep+1",
                        "-0x1.59c427e56711dp-1",
                        "0x1.22e40d01a4e1ap+3",
                    ],
                    [
                        "-0x1.4000000000000p-46",
                        "0x1.4000000000000p-47",
                        "-0x1.69b208d768e3bp+1",
                    ],
                    [
                        "-0x1.215b3a45ed8d1p-1",
                        "-0x1.4586a18eab324p+1",
                        "0x1.bf2fe5b1e36bcp-2",
                    ],
                ],
            ),
            (
                0.42,
                0.95,
                [
                    [
                        "0x1.b6aa8990e94b6p+0",
                        "0x1.7148e3bf71f28p+0",
                        "0x1.a74e6b50bdf8ap-7",
                    ],
                    [
                        "0x1.26b51603677a8p+1",
                        "-0x1.223bd9039c1b1p-1",
                        "-0x1.1ca0aa12c8837p-1",
                    ],
                    [
                        "0x1.820e036dbd7adp-2",
                        "0x1.8071267bc7612p+0",
                        "0x1.2c08894b02d45p-2",
                    ],
                    [
                        "-0x1.6ab290b4e4d46p+1",
                        "-0x1.4f7325a77924bp+0",
                        "0x1.5e0258aa3c802p+1",
                    ],
                    [
                        "-0x1.6763c4a40592bp-1",
                        "0x1.0a5157357ade7p+0",
                        "-0x1.d92362993927ap-1",
                    ],
                    [
                        "0x1.7eb04ed1c92f8p-1",
                        "0x1.0251f5ab07999p+0",
                        "0x1.c3e7e8feac724p+1",
                    ],
                    [
                        "0x1.ba08507f9fff5p+0",
                        "0x1.655bb75d80256p+0",
                        "0x1.1a2d20fd61500p-10",
                    ],
                    [
                        "0x1.244e3244e3242p+1",
                        "-0x1.40c3c1c31789ap-1",
                        "-0x1.0602b91facdf7p-1",
                    ],
                    [
                        "0x1.5b23406cea5c8p-2",
                        "0x1.8687a87a87a86p+0",
                        "0x1.ebc830e025486p-3",
                    ],
                    [
                        "-0x1.1745d1745d174p+1",
                        "-0x1.59c427e56710cp-1",
                        "0x1.96441417e1d01p+0",
                    ],
                    [
                        "0x1.9c71c71c71c69p-50",
                        "-0x1.338e38e38e38bp-49",
                        "-0x1.e441a8f3c5896p-2",
                    ],
                    [
                        "0x1.752e6f58bca72p-2",
                        "0x1.a3d43d43d43ccp+0",
                        "0x1.3730e76b8dfeap+1",
                    ],
                ],
            ),
            (
                0.77,
                1.21,
                [
                    [
                        "0x1.4797e92bc33ebp+1",
                        "0x1.9d1b6343bc5dep+0",
                        "-0x1.9644887be0ae8p-8",
                    ],
                    [
                        "0x1.3f61d0e23eeccp+1",
                        "-0x1.1dbfed27c3fdap+0",
                        "-0x1.a791cb9e9412ep-2",
                    ],
                    [
                        "0x1.74ceb5f4f08dap-2",
                        "0x1.eb940b03a0127p+0",
                        "0x1.3e8c5d2387ce3p-3",
                    ],
                    [
                        "0x1.dc3ac586e44d4p+1",
                        "-0x1.55363ea499f6cp+1",
                        "0x1.0642b1fa9e59bp+2",
                    ],
                    [
                        "-0x1.7b5d32cb04ad1p-2",
                        "0x1.0e46f4218f149p+0",
                        "0x1.cefcda7a11614p-1",
                    ],
                    [
                        "0x1.0ff12a5c239c0p+0",
                        "-0x1.da5d9195ec7cdp-1",
                        "-0x1.c755943c7f7b6p+0",
                    ],
                    [
                        "0x1.4db01a651769cp+1",
                        "0x1.90ced90f3e93ep+0",
                        "-0x1.58f8a4b3efc08p-6",
                    ],
                    [
                        "0x1.4587e6b74f032p+1",
                        "-0x1.20259091ecacfp+0",
                        "-0x1.81ad09bf8ae6ap-2",
                    ],
                    [
                        "0x1.cf108aa243be5p-2",
                        "0x1.04794dfb461aap+1",
                        "0x1.1dae0e141475dp-2",
                    ],
                    [
                        "0x1.3c0ca4587e6c3p+1",
                        "-0x1.de96ccfb08946p+0",
                        "0x1.9f0e4639b8f0ap+1",
                    ],
                    [
                        "-0x1.7333333333329p-51",
                        "0x1.57dc9a3b6ad31p-49",
                        "0x1.6ccbccbccbcd3p+1",
                    ],
                    [
                        "0x1.0348348348352p-1",
                        "0x1.23b13b13b13a9p+1",
                        "-0x1.ff69f69f69f5dp+0",
                    ],
                ],
            ),
            (
                0.55,
                0.7,
                [
                    [
                        "0x1.ef5d6cd0152d6p+0",
                        "0x1.f52ff13a4d078p-1",
                        "-0x1.7d60670ba83d1p-4",
                    ],
                    [
                        "0x1.f3711acbebcfdp+0",
                        "-0x1.f899416344f54p-1",
                        "-0x1.55deaca398b16p-1",
                    ],
                    [
                        "0x1.56e17e6e82d3ap-4",
                        "0x1.637b32de03f09p+0",
                        "0x1.699ec6d4a73d9p-2",
                    ],
                    [
                        "-0x1.767e229a52632p+2",
                        "-0x1.b753d3dcf5730p-1",
                        "-0x1.428dde5741d8bp+1",
                    ],
                    [
                        "-0x1.3473998889833p-1",
                        "0x1.8f6290ac44d2ap-1",
                        "-0x1.1d3227e1a582bp+0",
                    ],
                    [
                        "0x1.0f3aa2129c6c0p+0",
                        "0x1.1481b3e0ab697p+0",
                        "-0x1.70d7765fcab9dp+1",
                    ],
                    [
                        "0x1.ee2ae2ae2ae2ap+0",
                        "0x1.f1cb1cb1cb1ccp-1",
                        "-0x1.2012012012013p-3",
                    ],
                    [
                        "0x1.ffffffffffff6p+0",
                        "-0x1.6db6db6db6dafp-1",
                        "-0x1.8d98d98d98d96p-1",
                    ],
                    [
                        "0x1.0f50f50f50f41p-2",
                        "0x1.313b13b13b13dp+0",
                        "0x1.f4bf4bf4bf4c6p-2",
                    ],
                    [
                        "-0x1.1745d1745d17ep+1",
                        "-0x1.59c427e5670fdp-1",
                        "-0x1.5915915915911p+1",
                    ],
                    [
                        "-0x1.4000000000000p-46",
                        "0x0.0p+0",
                        "-0x1.d4dd4dd4dd4dap+0",
                    ],
                    [
                        "0x1.d2c7d7281d2adp-3",
                        "0x1.0690690690681p+0",
                        "-0x1.2c12c12c12c0fp+1",
                    ],
                ],
            ),
            (
                0.9,
                0.05,
                [
                    [
                        "0x1.498031540dd40p+1",
                        "-0x1.12208cbac32b1p-1",
                        "0x1.1df8082e9bdd1p-3",
                    ],
                    [
                        "0x1.59d5fa602ec03p+1",
                        "-0x1.8ab0addcfc6ffp+0",
                        "0x1.116e52e32b04ap-2",
                    ],
                    [
                        "-0x1.808e20a813204p-7",
                        "0x1.9881ddfad819cp+1",
                        "-0x1.0c166a2c0f022p-3",
                    ],
                    [
                        "-0x1.8facc3576a86ep+1",
                        "0x1.ae93a1b113ae0p-2",
                        "0x1.819767045e756p+1",
                    ],
                    [
                        "0x1.5ed2652e9df4fp+1",
                        "-0x1.15a60207c020cp+2",
                        "-0x1.03c2bfd2c29e4p+4",
                    ],
                    [
                        "0x1.9af59f617ab24p+1",
                        "0x1.715e1beb1b75ap-1",
                        "0x1.5f05d5fdca788p+2",
                    ],
                    [
                        "0x1.44b5343ef2aa1p+1",
                        "-0x1.f9b0a101ef9d0p-2",
                        "0x1.4b4552cf148f2p-4",
                    ],
                    [
                        "0x1.6e9e06522c3f5p+1",
                        "-0x1.5e5d0241eb3b2p+0",
                        "0x1.e1315008cfc89p-3",
                    ],
                    [
                        "0x1.58863aaccf5fcp-1",
                        "0x1.83970202694b2p+1",
                        "-0x1.f10a7e5ec1780p-6",
                    ],
                    [
                        "0x1.3c0ca4587e6c2p+1",
                        "-0x1.de96ccfb08940p+0",
                        "0x1.fd86d6e75613bp+1",
                    ],
                    [
                        "0x1.284bda12f684bp-51",
                        "-0x1.54bda12f684c1p-54",
                        "-0x1.350b4c2279032p+4",
                    ],
                    [
                        "-0x1.7a15b3a45ed72p+0",
                        "-0x1.a9586a18eab30p+2",
                        "0x1.a931c9f80d35bp+2",
                    ],
                ],
            ),
        ];
        for (u, v, r) in rows {
            for (s, o, name) in [(&plain, 6, "plain"), (&rat, 0, "rational")] {
                let d = evaluate(s, u, v, 2).unwrap();
                assert_eq!(bits(d.point), bits(v3(r[o])), "{name} point at ({u}, {v})");
                assert_eq!(bits(d.du), bits(v3(r[o + 1])), "{name} du at ({u}, {v})");
                assert_eq!(bits(d.dv), bits(v3(r[o + 2])), "{name} dv at ({u}, {v})");
                assert_eq!(bits(d.duu), bits(v3(r[o + 3])), "{name} duu at ({u}, {v})");
                assert_eq!(bits(d.duv), bits(v3(r[o + 4])), "{name} duv at ({u}, {v})");
                assert_eq!(bits(d.dvv), bits(v3(r[o + 5])), "{name} dvv at ({u}, {v})");
            }
        }
    }
}
