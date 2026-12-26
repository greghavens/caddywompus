//! The starting parameters for the foot of a perpendicular on a spline surface when no guess
//! is given, as the kernel chooses them.
//!
//! - **Patch order.** Every span pair (u spans outer, v spans inner, distinct knot values only)
//!   is boxed by its `(p_u + 1) × (p_v + 1)` stored control points, and the pairs are taken in
//!   order of the squared distance from the point to their box (the heap sort the curve search
//!   uses). The search stops at the first pair whose box is farther than the best squared
//!   distance found so far.
//! - **One patch.** The pair is cut out as a Bézier patch (the insertions of
//!   [`super::spline_surface`]'s step 2) and searched when the box of the patch's own control
//!   points is no farther than the best so far. A searched patch counts as found even when it
//!   is not nearer; a nearer one (strictly) sets the result, mapped back as
//!   `(t₁ − t₀)·s + t₀` in each direction.
//! - **Grid.** In power form over `[0, 1]²`, `2p_u + 1` u-isocurves at `i/(2p_u)` and then
//!   `2p_v + 1` v-isocurves give feet by the curve piece search; the nearest (strictly) is the
//!   start.
//! - **Newton.** From the start, mapped onto the patch's own parameters, at most 11 rounds on
//!   the patch: `N = S_u × S_v` (failing when `|N·N| < 1e-11`), the point projected onto the
//!   tangent plane, `out = pos − ((pos − P)·N / N·N)·N`, and the step solving
//!   `[S_u·S_u  S_u·S_v; S_u·S_v  S_v·S_v]·δ = [(out − P)·S_u; (out − P)·S_v]` by Cramer's rule
//!   (failing when `|det|·1e10` is no greater than a numerator), clamped to the patch. It
//!   converges when `|out − P|² ≤ 1e-12` and the distance is no longer below a quarter of the
//!   last converged one; its distance is `|pos − out|²`.
//! - **Fallback.** When the Newton fails, alternating isocurve feet (u-isocurve then v-isocurve)
//!   for at most 10 rounds, until the point moves less than `(1e-6·0.25)·1e-6` squared; its
//!   distance is to the last point.
//! - **Rational surfaces.** The boxes are over the Cartesian control points. A patch is cut
//!   out of the weighted window (`w·P`) and stored unweighted again (`P·(1/w)`, weight kept).
//!   The power form re-weights it; an isocurve is rational when the direction it runs along is
//!   rational, and when only the fixed direction is, the weight's value at the isocurve (from
//!   the first row) divides its coefficients. The Newton evaluates the re-weighted patch and
//!   takes `S = (1/w)·A`, `S_u = (1/w)·A_u − ((1/w)·w_u)·S` (and the same along v).

// The negated comparisons keep the kernel's outcome when a value is NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use cw_nurbs::NurbsSurface;

use super::curve_function::{minsd, vlen};
use super::cvec::{RESABS, RESNOR, normalise};
use super::spline_foot::{
    bbox, box_dist, heap_order, horner_v, piece_search, piece_search_rational,
};
use super::spline_length::{V4, rational_power_eval};
use super::spline_surface::{
    binomial, differences, evaluate, evaluate_from, insert_left, insert_right,
};
use super::surface::surf_deriv_to_curv;

type V = [f64; 3];

/// The tolerance the start search hands the patch Newton (negative: keep going while the
/// distance still falls).
const NEWTON_TOL: f64 = -1e-6;

fn dot(a: V, b: V) -> f64 {
    0.0 + a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn dist_sq(a: V, b: V) -> f64 {
    let mut s = 0.0;
    for i in 0..3 {
        let d = b[i] - a[i];
        s += d * d;
    }
    s
}

fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        b[1] * a[0] - a[1] * b[0],
    ]
}

/// The kernel's starting `(u, v)` for the foot of the perpendicular from `pos` to the surface
/// `s` when no guess is given, `None` when no patch was searched. The search reads only the
/// knots and control points: a closed or periodic surface is searched over its stored spans
/// like an open one.
pub(crate) fn start_param(s: &NurbsSurface, pos: V) -> Option<[f64; 2]> {
    if s.is_empty() {
        return None;
    }
    if s.is_rational() {
        return start_param_rational(s, pos);
    }
    let (pu, pv) = (s.degree_u(), s.degree_v());
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let ku = s.evaluation_knots_u();
    let kv = s.evaluation_knots_v();
    let hom = s.homogeneous_points();
    let spans_u: Vec<usize> = (pu..nu).filter(|&i| ku[i] != ku[i + 1]).collect();
    let spans_v: Vec<usize> = (pv..nv).filter(|&i| kv[i] != kv[i + 1]).collect();
    let window = |iu: usize, iv: usize| -> Vec<Vec<V>> {
        (0..=pu)
            .map(|a| {
                (0..=pv)
                    .map(|b| {
                        let h = hom[(iu - pu + a) * nv + iv - pv + b];
                        [h[0], h[1], h[2]]
                    })
                    .collect()
            })
            .collect()
    };
    let mut pairs = Vec::new();
    let mut key = Vec::new();
    for &iu in &spans_u {
        for &iv in &spans_v {
            let w = window(iu, iv);
            let flat: Vec<V> = w.iter().flatten().copied().collect();
            key.push(box_dist(&bbox(&flat), pos));
            pairs.push((iu, iv));
        }
    }
    let mut best = -2.0_f64;
    let mut have = -1.0 < best;
    let mut found = None;
    for &j in &heap_order(&key) {
        if have && best <= key[j] && key[j] != best {
            break;
        }
        let (iu, iv) = pairs[j];
        let patch = extract(window(iu, iv), ku, kv, iu, iv, pu, pv);
        let flat: Vec<V> = patch.iter().flatten().copied().collect();
        let k2 = box_dist(&bbox(&flat), pos);
        if !have || k2 <= best {
            let (u0, u1) = (ku[iu], ku[iu + 1]);
            let (v0, v1) = (kv[iv], kv[iv + 1]);
            let (st, d) = patch_foot(&patch, pu, pv, [u0, u1], [v0, v1], pos)?;
            if !have || d < best {
                found = Some([(u1 - u0) * st[0] + u0, (v1 - v0) * st[1] + v0]);
                best = d;
            }
            have = true;
        }
    }
    found
}

/// [`start_param`] for a rational surface. The kernel keeps a rational surface's points
/// Cartesian with their weights, so the boxes are over the Cartesian points. A patch is cut out
/// of the weighted window (`w·P`) and stored unweighted again (`P·(1/w)`, weight kept); its
/// power form, isocurves and Newton work on the re-weighted points.
fn start_param_rational(s: &NurbsSurface, pos: V) -> Option<[f64; 2]> {
    let flags = rational_flags(s);
    let (pu, pv) = (s.degree_u(), s.degree_v());
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let ku = s.evaluation_knots_u();
    let kv = s.evaluation_knots_v();
    let cart = s.control_points();
    let w = s.weights().expect("a rational surface");
    let spans_u: Vec<usize> = (pu..nu).filter(|&i| ku[i] != ku[i + 1]).collect();
    let spans_v: Vec<usize> = (pv..nv).filter(|&i| kv[i] != kv[i + 1]).collect();
    let at = |i: usize| -> (V, f64) {
        let p = cart[i];
        ([p.x, p.y, p.z], w[i])
    };
    let mut pairs = Vec::new();
    let mut key = Vec::new();
    for &iu in &spans_u {
        for &iv in &spans_v {
            let mut flat = Vec::with_capacity((pu + 1) * (pv + 1));
            for a in 0..=pu {
                for b in 0..=pv {
                    flat.push(at((iu - pu + a) * nv + iv - pv + b).0);
                }
            }
            key.push(box_dist(&bbox(&flat), pos));
            pairs.push((iu, iv));
        }
    }
    let mut best = -2.0_f64;
    let mut have = -1.0 < best;
    let mut found = None;
    for &j in &heap_order(&key) {
        if have && best <= key[j] && key[j] != best {
            break;
        }
        let (iu, iv) = pairs[j];
        let window: Vec<Vec<V4>> = (0..=pu)
            .map(|a| {
                (0..=pv)
                    .map(|b| {
                        let (p, wt) = at((iu - pu + a) * nv + iv - pv + b);
                        [wt * p[0], wt * p[1], wt * p[2], wt]
                    })
                    .collect()
            })
            .collect();
        let mut patch = extract(window, ku, kv, iu, iv, pu, pv);
        for row in patch.iter_mut() {
            for c in row.iter_mut() {
                let inv = 1.0 / c[3];
                for x in c.iter_mut().take(3) {
                    *x *= inv;
                }
            }
        }
        let flat: Vec<V> = patch.iter().flatten().map(|c| [c[0], c[1], c[2]]).collect();
        let k2 = box_dist(&bbox(&flat), pos);
        if !have || k2 <= best {
            let (u0, u1) = (ku[iu], ku[iu + 1]);
            let (v0, v1) = (kv[iv], kv[iv + 1]);
            let (st, d) = patch_foot_rational(&patch, pu, pv, flags, [u0, u1], [v0, v1], pos)?;
            if !have || d < best {
                found = Some([(u1 - u0) * st[0] + u0, (v1 - v0) * st[1] + v0]);
                best = d;
            }
            have = true;
        }
    }
    found
}

/// Which directions of a rational surface the kernel counts as rational.
fn rational_flags(s: &NurbsSurface) -> [bool; 2] {
    s.rational_directions()
}

/// The weighted power form of an unweighted rational patch: each point weighted again
/// (`w·P`), then differenced and scaled as [`power_form`] does, in all four coordinates.
fn power_form_rational(patch: &[Vec<V4>], pu: usize, pv: usize) -> Vec<Vec<V4>> {
    let mut q: Vec<Vec<V4>> = patch
        .iter()
        .map(|row| {
            row.iter()
                .map(|c| [c[3] * c[0], c[3] * c[1], c[3] * c[2], c[3]])
                .collect()
        })
        .collect();
    let mut col = vec![[0.0f64; 4]; pu + 1];
    for b in 0..=pv {
        for a in 0..=pu {
            col[a] = q[a][b];
        }
        differences(&mut col, pu);
        for a in 0..=pu {
            q[a][b] = col[a];
        }
    }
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
    q
}

/// An isocurve of a rational power form: rational (weighted, four coordinates) when the
/// direction it runs along is rational, otherwise plain.
enum Iso {
    Plain(Vec<V>),
    Rational(Vec<V4>),
}

impl Iso {
    /// The curve piece search started with no best.
    fn foot(&self, pos: V) -> f64 {
        let mut best = -2.0;
        match self {
            Iso::Plain(a) => piece_search(a, pos, &mut best),
            Iso::Rational(a) => piece_search_rational(a, pos, &mut best),
        }
        .unwrap_or(0.0)
    }

    fn point(&self, s: f64) -> V {
        match self {
            Iso::Plain(a) => horner_v(a, s),
            Iso::Rational(a) => rational_power_eval(a, 0.0, 1.0, s).0,
        }
    }
}

/// The isocurve of the weighted power form with the first direction (`along_first`: u, else
/// v) fixed at `s`. Each coefficient is Horner's rule over the fixed direction from the top. When
/// only the fixed direction is rational, the weight is constant along the curve: its value at
/// `s` (from the first row) divides the coefficients, which leaves a plain curve.
fn iso_rational(power: &[Vec<V4>], s: f64, along_first: bool, flags: [bool; 2]) -> Iso {
    let (pu, pv) = (power.len() - 1, power[0].len() - 1);
    let coef = |a: usize, b: usize| power[a][b];
    let (fixed_rat, kept_rat) = if along_first {
        (flags[0], flags[1])
    } else {
        (flags[1], flags[0])
    };
    let (n_fixed, n_kept) = if along_first { (pu, pv) } else { (pv, pu) };
    let get = |f: usize, k: usize| if along_first { coef(f, k) } else { coef(k, f) };
    let horner = |k: usize| -> V4 {
        let mut acc = get(n_fixed, k);
        for f in (0..n_fixed).rev() {
            let c = get(f, k);
            for i in 0..4 {
                acc[i] = s * acc[i] + c[i];
            }
        }
        acc
    };
    if kept_rat {
        return Iso::Rational((0..=n_kept).map(horner).collect());
    }
    if fixed_rat {
        let mut wsum = get(n_fixed, 0)[3];
        for f in (0..n_fixed).rev() {
            wsum = wsum * s + get(f, 0)[3];
        }
        let inv = 1.0 / wsum;
        return Iso::Plain(
            (0..=n_kept)
                .map(|k| {
                    let h = horner(k);
                    [inv * h[0], inv * h[1], inv * h[2]]
                })
                .collect(),
        );
    }
    Iso::Plain(
        (0..=n_kept)
            .map(|k| {
                let h = horner(k);
                [h[0], h[1], h[2]]
            })
            .collect(),
    )
}

/// The weighted power form's point at `(s, t)`: one Taylor pass along v for each row, then
/// along u, in all four coordinates, then divided by the weight (`·(1/w)`).
fn power_point_rational(power: &[Vec<V4>], s: f64, t: f64) -> V {
    let row_at = |row: &[V4], x: f64| -> V4 {
        let p = row.len() - 1;
        let mut v = row[p];
        for k in (0..p).rev() {
            for i in 0..4 {
                v[i] = x * v[i] + row[k][i];
            }
        }
        v
    };
    let col: Vec<V4> = power.iter().map(|row| row_at(row, t)).collect();
    let h = row_at(&col, s);
    let inv = 1.0 / h[3];
    [inv * h[0], inv * h[1], inv * h[2]]
}

/// [`grid_start`] on a weighted power form.
fn grid_start_rational(
    power: &[Vec<V4>],
    pos: V,
    nu: usize,
    nv: usize,
    flags: [bool; 2],
) -> [f64; 2] {
    let at = |i: usize, n: usize| -> f64 {
        if i == 0 {
            0.0
        } else if i == n - 1 {
            1.0
        } else {
            i as f64 / (n - 1) as f64
        }
    };
    let mut best = 999.9_f64;
    let mut first = true;
    let mut st = [0.0, 0.0];
    for i in 0..nu {
        let s = at(i, nu);
        let iso = iso_rational(power, s, true, flags);
        let t = iso.foot(pos);
        let d = dist_sq(pos, iso.point(t));
        if first || best > d {
            st = [s, t];
            best = d;
            first = false;
        }
    }
    for i in 0..nv {
        let t = at(i, nv);
        let iso = iso_rational(power, t, false, flags);
        let s = iso.foot(pos);
        let d = dist_sq(pos, iso.point(s));
        if first || best > d {
            st = [s, t];
            best = d;
            first = false;
        }
    }
    st
}

/// [`patch_foot`] on an unweighted rational patch.
#[allow(clippy::too_many_arguments)]
fn patch_foot_rational(
    patch: &[Vec<V4>],
    pu: usize,
    pv: usize,
    flags: [bool; 2],
    ur: [f64; 2],
    vr: [f64; 2],
    pos: V,
) -> Option<([f64; 2], f64)> {
    let power = power_form_rational(patch, pu, pv);
    let st = grid_start_rational(&power, pos, 2 * pu + 1, 2 * pv + 1, flags);
    let (du, dv) = (ur[1] - ur[0], vr[1] - vr[0]);
    let mut uv = [du * st[0] + ur[0], dv * st[1] + vr[0]];
    let eval = |u: f64, v: f64| patch_eval_rational(patch, pu, pv, ur, vr, u, v);
    let out = newton_with(&eval, pos, &mut uv, ur, vr, NEWTON_TOL);
    let mut s = (uv[0] - ur[0]) / du;
    let mut t = (uv[1] - vr[0]) / dv;
    if let Some(out) = out {
        return Some(([s, t], dist_sq(out, pos)));
    }
    let thr = (1e-6 * 0.25) * 1e-6;
    let mut prev = power_point_rational(&power, s, t);
    let mut rounds = 10;
    loop {
        t = iso_rational(&power, s, true, flags).foot(pos);
        let iv = iso_rational(&power, t, false, flags);
        s = iv.foot(pos);
        let cur = iv.point(s);
        let moved = dist_sq(prev, cur);
        prev = cur;
        if thr >= moved {
            break;
        }
        rounds -= 1;
        if rounds <= 0 {
            break;
        }
    }
    Some(([s, t], dist_sq(pos, prev)))
}

/// [`patch_eval`] on an unweighted rational patch: the evaluator runs on the weighted points
/// (`w·P`) in four coordinates, then the point and first derivatives come from the quotient
/// rule as `S = (1/w)·A`, `S_u = (1/w)·A_u − ((1/w)·w_u)·S` and the same along v.
fn patch_eval_rational(
    patch: &[Vec<V4>],
    pu: usize,
    pv: usize,
    ur: [f64; 2],
    vr: [f64; 2],
    u: f64,
    v: f64,
) -> (V, V, V) {
    let hom: Vec<Vec<V4>> = patch
        .iter()
        .map(|row| {
            row.iter()
                .map(|c| [c[3] * c[0], c[3] * c[1], c[3] * c[2], c[3]])
                .collect()
        })
        .collect();
    let e = patch_eval_n(&hom, pu, pv, ur, vr, u, v);
    let inv = 1.0 / e[0][0][3];
    let s = [inv * e[0][0][0], inv * e[0][0][1], inv * e[0][0][2]];
    let quot = |a: V4| -> V {
        let r = inv * a[3];
        [
            inv * a[0] - r * s[0],
            inv * a[1] - r * s[1],
            inv * a[2] - r * s[2],
        ]
    };
    let sv = quot(e[0][1]);
    let su = quot(e[1][0]);
    (s, su, sv)
}

/// The Bézier patch of the span pair `(iu, iv)` from its window, indexed `[a][b]` with `a`
/// along u: `t₁` inserted at the right end along u then v, then `t₀` at the left end along u
/// then v.
fn extract<const D: usize>(
    mut q: Vec<Vec<[f64; D]>>,
    ku: &[f64],
    kv: &[f64],
    iu: usize,
    iv: usize,
    pu: usize,
    pv: usize,
) -> Vec<Vec<[f64; D]>> {
    let mut col = vec![[0.0f64; D]; pu + 1];
    type Col<const D: usize> = Vec<[f64; D]>;
    let along_u = |q: &mut Vec<Col<D>>, col: &mut Col<D>, f: &dyn Fn(&mut [[f64; D]])| {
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
    q
}

/// The patch's power form over `[0, 1]²`: backward differences along u, then along v, each
/// coefficient then multiplied by `C(p_v, b)·C(p_u, a)`.
fn power_form(patch: &[Vec<V>], pu: usize, pv: usize) -> Vec<Vec<V>> {
    let mut q = patch.to_vec();
    let mut col = vec![[0.0f64; 3]; pu + 1];
    for b in 0..=pv {
        for a in 0..=pu {
            col[a] = q[a][b];
        }
        differences(&mut col, pu);
        for a in 0..=pu {
            q[a][b] = col[a];
        }
    }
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
    q
}

/// The u-isocurve at `s` of the power form: for each v coefficient, Horner along u from the top.
fn iso_u(power: &[Vec<V>], s: f64) -> Vec<V> {
    let pu = power.len() - 1;
    (0..power[0].len())
        .map(|b| {
            let mut acc = power[pu][b];
            for a in (0..pu).rev() {
                for c in 0..3 {
                    acc[c] = s * acc[c] + power[a][b][c];
                }
            }
            acc
        })
        .collect()
}

/// The v-isocurve at `t` of the power form: for each u coefficient, Horner along v from the top.
fn iso_v(power: &[Vec<V>], t: f64) -> Vec<V> {
    power
        .iter()
        .map(|row| {
            let pv = row.len() - 1;
            let mut acc = row[pv];
            for b in (0..pv).rev() {
                for c in 0..3 {
                    acc[c] = t * acc[c] + row[b][c];
                }
            }
            acc
        })
        .collect()
}

/// The foot on a power-form isocurve: the curve piece search started with no best.
fn iso_foot(iso: &[V], pos: V) -> f64 {
    let mut best = -2.0;
    piece_search(iso, pos, &mut best).unwrap_or(0.0)
}

/// The power form's point at `(s, t)`: one Taylor pass along v for each row, then along u.
fn power_point(power: &[Vec<V>], s: f64, t: f64) -> V {
    let col: Vec<V> = power.iter().map(|row| horner_v(row, t)).collect();
    horner_v(&col, s)
}

/// The grid start: the nearest isocurve foot over `2p_u + 1` u-isocurves, then `2p_v + 1`
/// v-isocurves, as `(s, t)` over `[0, 1]²`.
fn grid_start(power: &[Vec<V>], pos: V, nu: usize, nv: usize) -> [f64; 2] {
    let at = |i: usize, n: usize| -> f64 {
        if i == 0 {
            0.0
        } else if i == n - 1 {
            1.0
        } else {
            i as f64 / (n - 1) as f64
        }
    };
    let mut best = 999.9_f64;
    let mut first = true;
    let mut st = [0.0, 0.0];
    for i in 0..nu {
        let s = at(i, nu);
        let iso = iso_u(power, s);
        let t = iso_foot(&iso, pos);
        let d = dist_sq(pos, horner_v(&iso, t));
        if first || best > d {
            st = [s, t];
            best = d;
            first = false;
        }
    }
    for i in 0..nv {
        let t = at(i, nv);
        let iso = iso_v(power, t);
        let s = iso_foot(&iso, pos);
        let d = dist_sq(pos, horner_v(&iso, s));
        if first || best > d {
            st = [s, t];
            best = d;
            first = false;
        }
    }
    st
}

/// The patch search: `(s, t)` over `[0, 1]²` and the squared distance it reaches. `None` when
/// the patch cannot be built as a surface.
fn patch_foot(
    patch: &[Vec<V>],
    pu: usize,
    pv: usize,
    ur: [f64; 2],
    vr: [f64; 2],
    pos: V,
) -> Option<([f64; 2], f64)> {
    let power = power_form(patch, pu, pv);
    let st = grid_start(&power, pos, 2 * pu + 1, 2 * pv + 1);
    let (du, dv) = (ur[1] - ur[0], vr[1] - vr[0]);
    let mut uv = [du * st[0] + ur[0], dv * st[1] + vr[0]];
    let out = newton(patch, pu, pv, pos, &mut uv, ur, vr, NEWTON_TOL);
    let mut s = (uv[0] - ur[0]) / du;
    let mut t = (uv[1] - vr[0]) / dv;
    if let Some(out) = out {
        return Some(([s, t], dist_sq(out, pos)));
    }
    let thr = (1e-6 * 0.25) * 1e-6;
    let mut prev = power_point(&power, s, t);
    let mut rounds = 10;
    loop {
        t = iso_foot(&iso_u(&power, s), pos);
        let iv = iso_v(&power, t);
        s = iso_foot(&iv, pos);
        let cur = horner_v(&iv, s);
        let moved = dist_sq(prev, cur);
        prev = cur;
        if thr >= moved {
            break;
        }
        rounds -= 1;
        if rounds <= 0 {
            break;
        }
    }
    Some(([s, t], dist_sq(pos, prev)))
}

/// The kernel's Newton for the point of `surf` nearest `pos`, from `uv` (updated in place):
/// the point projected onto the last tangent plane when it converges.
#[allow(clippy::too_many_arguments)]
fn newton(
    patch: &[Vec<V>],
    pu: usize,
    pv: usize,
    pos: V,
    uv: &mut [f64; 2],
    ur: [f64; 2],
    vr: [f64; 2],
    tol: f64,
) -> Option<V> {
    let eval = |u: f64, v: f64| {
        let e = patch_eval(patch, pu, pv, ur, vr, u, v);
        (e[0][0], e[1][0], e[0][1])
    };
    newton_with(&eval, pos, uv, ur, vr, tol)
}

/// [`newton`] with the patch's point and first derivatives from `eval`.
fn newton_with(
    eval: &dyn Fn(f64, f64) -> (V, V, V),
    pos: V,
    uv: &mut [f64; 2],
    ur: [f64; 2],
    vr: [f64; 2],
    tol: f64,
) -> Option<V> {
    let tol = if 0.0 < tol {
        tol.max(1e-6)
    } else {
        (-1e-6f64).min(tol)
    };
    let tol2 = tol * tol;
    let mut last = 1e10_f64;
    let mut iter = 0;
    let mut conv = false;
    let mut out = [0.0; 3];
    loop {
        if conv {
            return Some(out);
        }
        iter += 1;
        let (p, su, sv) = eval(uv[0], uv[1]);
        let n = cross(su, sv);
        let nn = dot(n, n);
        if 1e-11 > nn.abs() {
            return None;
        }
        let r = [pos[0] - p[0], pos[1] - p[1], pos[2] - p[2]];
        let k = dot(r, n) / nn;
        out = [pos[0] - k * n[0], pos[1] - k * n[1], pos[2] - k * n[2]];
        let rr = [out[0] - p[0], out[1] - p[1], out[2] - p[2]];
        let a = dot(su, sv);
        let b = dot(rr, sv);
        let c = dot(sv, sv);
        let d = dot(rr, su);
        let e2 = dot(su, su);
        let d1 = d * c - a * b;
        let det = e2 * c - a * a;
        let d4 = e2 * b - d * a;
        if det.abs() * 1e10 <= d1.abs() || det.abs() * 1e10 <= d4.abs() {
            return None;
        }
        uv[0] += d1 / det;
        uv[1] += d4 / det;
        if uv[0] < ur[0] {
            uv[0] = ur[0];
        } else if ur[1] < uv[0] {
            uv[0] = ur[1];
        }
        if uv[1] < vr[0] {
            uv[1] = vr[0];
        } else if vr[1] < uv[1] {
            uv[1] = vr[1];
        }
        conv = within(out, p, tol2);
        if conv && 0.0 >= tol {
            let dd = dist_sq(out, p);
            if last > dd {
                conv = false;
            }
            last = dd * 0.25;
        }
        if iter > 10 {
            return conv.then_some(out);
        }
    }
}

/// A knot gap or distance under this counts as zero in the de Boor evaluator.
const GAP: f64 = 1e-20;

fn gap_ok(x: f64) -> bool {
    GAP < x.abs() || x.abs() == GAP
}

/// The patch's point and first derivatives at `(u, v)` by the kernel's de Boor evaluator for a
/// one-span patch with knots `u₀ × (p_u + 1), u₁ × (p_u + 1)` (and the same along v), indexed
/// `[a][b]` for the `(a, b)` derivative.
///
/// In each direction the local knots and points are taken from the nearer end: from the left
/// (`T[j] = k[i + j]`) unless the parameter is in the right half of the span
/// (`k[i+1] − t ≤ t − k[i]`), then mirrored (`T[j] = k[i + 1 − j]`, points from the right).
/// The full triangle runs along u over every column, then along v over the rows the
/// derivatives need; each level forms `a·P[i+1] + (1 − a)·P[i]` with
/// `a = (t − T[i+s−p]) / (T[i+1] − T[i+s−p])` (`1` across a zero gap). The derivatives are the
/// differences of the triangle's last points, `(P[j] − P[j−1])·(deg / (T[j−e+1] − t))` (zero
/// across a zero gap), along u and then along v.
fn patch_eval(
    patch: &[Vec<V>],
    pu: usize,
    pv: usize,
    ur: [f64; 2],
    vr: [f64; 2],
    u: f64,
    v: f64,
) -> Vec<Vec<V>> {
    patch_eval_n(patch, pu, pv, ur, vr, u, v)
}

/// [`patch_eval`] in `D` coordinates.
fn patch_eval_n<const D: usize>(
    patch: &[Vec<[f64; D]>],
    pu: usize,
    pv: usize,
    ur: [f64; 2],
    vr: [f64; 2],
    u: f64,
    v: f64,
) -> Vec<Vec<[f64; D]>> {
    let (ndu, ndv) = (1usize, 1usize);
    let full = |p: usize, r: [f64; 2]| -> Vec<f64> {
        let mut k = vec![r[0]; p + 1];
        k.extend(std::iter::repeat_n(r[1], p + 1));
        k
    };
    let (ku, kv) = (full(pu, ur), full(pv, vr));
    let (iu, iv) = (pu, pv);
    let right_u = ku[iu + 1] - u <= u - ku[iu];
    let right_v = kv[iv + 1] - v <= v - kv[iv];
    // T[j] for j in 1 − p ..= p, stored at j + p − 1.
    let local = |k: &[f64], i: usize, p: usize, right: bool| -> Vec<f64> {
        (0..2 * p)
            .map(|x| {
                let j = x as isize + 1 - p as isize;
                if right {
                    k[(i as isize + 1 - j) as usize]
                } else {
                    k[(i as isize + j) as usize]
                }
            })
            .collect()
    };
    let tu = local(&ku, iu, pu, right_u);
    let tv = local(&kv, iv, pv, right_v);
    let t_u = |j: isize| tu[(j + pu as isize - 1) as usize];
    let t_v = |j: isize| tv[(j + pv as isize - 1) as usize];
    let mut q: Vec<Vec<[f64; D]>> = (0..=pu)
        .map(|a| {
            let ia = if right_u { pu - a } else { a };
            (0..=pv)
                .map(|b| {
                    let ib = if right_v { pv - b } else { b };
                    patch[ia][ib]
                })
                .collect()
        })
        .collect();
    for s in 1..=pu {
        let r = pu - s;
        for i in 0..=r {
            let lo = t_u(i as isize + s as isize - pu as isize);
            let hi = t_u(i as isize + 1);
            let g = hi - lo;
            let a = if gap_ok(g) { (u - lo) / g } else { 1.0 };
            let b = 1.0 - a;
            for col in 0..=pv {
                for c in 0..D {
                    q[i][col][c] = a * q[i + 1][col][c] + b * q[i][col][c];
                }
            }
        }
    }
    let mu = ndu.min(pu);
    for s in 1..=pv {
        let r = pv - s;
        for i in 0..=r {
            let lo = t_v(i as isize + s as isize - pv as isize);
            let hi = t_v(i as isize + 1);
            let g = hi - lo;
            let a = if gap_ok(g) { (v - lo) / g } else { 1.0 };
            let b = 1.0 - a;
            for row in q.iter_mut().take(mu + 1) {
                for c in 0..D {
                    row[i][c] = a * row[i + 1][c] + b * row[i][c];
                }
            }
        }
    }
    let maxnd = ndu.max(ndv);
    for e in 1..=mu {
        let deg = (pu - (e - 1)) as i32;
        for j in (e..=mu).rev() {
            let d = t_u(j as isize - e as isize + 1) - u;
            let f = if gap_ok(d) { f64::from(deg) / d } else { 0.0 };
            for col in 0..=(maxnd - j).min(pv) {
                for c in 0..D {
                    q[j][col][c] = (q[j][col][c] - q[j - 1][col][c]) * f;
                }
            }
        }
    }
    let mv = ndv.min(pv);
    for e in 1..=mv {
        let deg = (pv - (e - 1)) as i32;
        for k in (e..=mv).rev() {
            let d = t_v(k as isize - e as isize + 1) - v;
            let f = if gap_ok(d) { f64::from(deg) / d } else { 0.0 };
            for row in q.iter_mut().take((maxnd - k).min(pu) + 1) {
                for c in 0..D {
                    row[k][c] = (row[k][c] - row[k - 1][c]) * f;
                }
            }
        }
    }
    q
}

/// Whether `|p − out|² ≤ tol2`, summed coordinate by coordinate and stopping at the first
/// partial sum over it.
fn within(out: V, p: V, tol2: f64) -> bool {
    let mut s = 0.0;
    for i in 0..3 {
        let d = p[i] - out[i];
        s += d * d;
        if tol2 < s {
            return false;
        }
    }
    true
}

/// The kernel's two-sided range of one direction: unbounded when the direction is periodic.
#[derive(Clone, Copy)]
struct Range1 {
    lo: f64,
    hi: f64,
    bounded: bool,
}

impl Range1 {
    /// The bound `t` falls past, if any: below first, then above.
    fn passed(&self, t: f64) -> Option<f64> {
        if !self.bounded {
            None
        } else if self.lo > t {
            Some(self.lo)
        } else if t > self.hi {
            Some(self.hi)
        } else {
            None
        }
    }
}

/// The kernel's ranges of `s` for the foot iteration, unbounded in a periodic direction.
fn ranges(s: &NurbsSurface) -> [Range1; 2] {
    let (ur, vr) = (s.u_range(), s.v_range());
    [
        Range1 {
            lo: ur.start,
            hi: ur.end,
            bounded: s.kernel_forms()[0] != 2,
        },
        Range1 {
            lo: vr.start,
            hi: vr.end,
            bounded: s.kernel_forms()[1] != 2,
        },
    ]
}

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `((a·b)` summed `y, x, z`, the order the iteration's projections use.
fn dot_yxz(a: V, b: V) -> f64 {
    (a[1] * b[1] + a[0] * b[0]) + a[2] * b[2]
}

/// The parameter step `(δu, δv)` that moves the surface point by `w` in the tangent plane of
/// `S_u`, `S_v`, by Cramer's rule on the normal equations. A direction whose length squared,
/// times `resnor²·100`, exceeds the other's is degenerate: when exactly one is, the step lies
/// along the other alone; when both are, the Cramer step stands (zero for a singular system).
fn tangent_step(w: V, su: V, sv: V) -> [f64; 2] {
    let suw = (su[0] * w[0] + su[1] * w[1]) + su[2] * w[2];
    let svw = (sv[0] * w[0] + sv[1] * w[1]) + sv[2] * w[2];
    let e = (su[0] * su[0] + su[1] * su[1]) + su[2] * su[2];
    let g = (sv[0] * sv[0] + sv[1] * sv[1]) + sv[2] * sv[2];
    let f = (sv[0] * su[0] + sv[1] * su[1]) + sv[2] * su[2];
    let det = g * e - f * f;
    let c = RESNOR * RESNOR * 100.0;
    let u_degenerate = g * c > e;
    let v_degenerate = e * c > g;
    let mut out = [0.0, 0.0];
    if det != 0.0 {
        out = [(g * suw - f * svw) / det, (e * svw - f * suw) / det];
    }
    if u_degenerate {
        if !v_degenerate {
            out = [0.0, svw / g];
        }
    } else if v_degenerate {
        out = [suw / e, 0.0];
    }
    out
}

/// One direction's step along a boundary isocurve, where the other parameter is held at its
/// bound: `t + (S'·D) / (d·|S'|²)` with `d = 1 − R·D`, `R = ((S' × S'') × S') / |S'|⁴` (the
/// isocurve's curvature vector), `d` replaced by `1` when negative under `flag` and kept at
/// least `0.1` in size (its sign, `+` for NaN).
fn edge_step(t: f64, d1: V, d2: V, diff: V, flag: bool) -> f64 {
    let g = (d1[0] * d1[0] + d1[1] * d1[1]) + d1[2] * d1[2];
    let q = [
        d2[2] * d1[1] - d2[1] * d1[2],
        d2[0] * d1[2] - d2[2] * d1[0],
        d2[1] * d1[0] - d2[0] * d1[1],
    ];
    let g2 = g * g;
    let r = [
        (d1[2] * q[1] - d1[1] * q[2]) / g2,
        (d1[0] * q[2] - d1[2] * q[0]) / g2,
        (d1[1] * q[0] - d1[0] * q[1]) / g2,
    ];
    let kd = (r[0] * diff[0] + r[1] * diff[1]) + r[2] * diff[2];
    let mut den = 1.0 - kd;
    if flag && 0.0 > den {
        den = 1.0;
    }
    if !(den.abs() > 0.1) {
        den = if 0.0 > den { -0.1 } else { 0.1 };
    }
    ((d1[1] * diff[1] + d1[0] * diff[0]) + d1[2] * diff[2]) / (den * g) + t
}

/// The foot the kernel's iteration ends at: its point, unit normal and parameters, and whether
/// it converged.
#[derive(Clone, Copy, Debug)]
pub(crate) struct IterFoot {
    pub foot: V,
    pub normal: V,
    pub uv: [f64; 2],
    pub converged: bool,
}

/// The kernel's curvature-guided iteration for the foot of the perpendicular from `pos` to `s`
/// from `start`, at most 50 rounds. `flag` is the kernel's second attempt: progress measured by
/// the distance itself rather than its part off the normal, and the step's denominators forced
/// towards a step that approaches.
///
/// - **Each round:** `S` and its first and second derivatives at `(u, v)`, `D = P − S`,
///   `N = unit(S_u × S_v)`. Four rounds running whose `S` moves no more than `tol = resabs·1e-3`
///   (the first compared with `P`) end it as converged, as does `|N × D| < tol`.
/// - **Getting worse** (no edge step taken yet, a later round, the measure above the last):
///   when the last step met a bound and the rise is under `1e-11`, three such rises in all are
///   let through; otherwise the step is halved back towards the last parameters, ending it as
///   failed when that half step moves `S` by less than `tol`.
/// - **The step:** in the principal frame `(t₁, κ₁)`, `(t₂, κ₂)` (infinite curvatures taken as
///   zero), `A = κ₁D + N`, `B = κ₂D + N`, `d₁ = (t₁ × A)·t₂`, `d₂ = (t₂ × B)·t₁` (each moved
///   out to at least `0.1` in size, then under `flag` to `−1` when positive, `1` when
///   negative), `C = D × N`, `W = ((t₂·C)/d₁)·t₁ + ((t₁·C)/d₂)·t₂`, turned into a parameter
///   step by [`tangent_step`].
/// - **Bounds:** a new parameter past a bound goes to it, and stays stuck when it was already
///   there. Both stuck end it as converged; one stuck steps the other along the boundary
///   isocurve ([`edge_step`]), ending it as converged when that too sticks or the part of `D`
///   along the free direction is under `tol`.
pub(crate) fn iterate(s: &NurbsSurface, pos: V, start: [f64; 2], flag: bool) -> IterFoot {
    let rg = ranges(s);
    let tol = RESABS * 0.001;
    let (mut u, mut v) = (start[0], start[1]);
    if let Some(b) = rg[0].passed(u) {
        u = b;
    }
    if let Some(b) = rg[1].passed(v) {
        v = b;
    }
    let mut reference = pos;
    let mut near = 0;
    let mut rises = 3;
    let mut prev_e = 0.0;
    let mut prev = [0.0, 0.0];
    let mut edge_stepped = false;
    let mut met_bound = false;
    let mut normal = [0.0; 3];
    let mut curv = (([0.0; 3], 0.0), ([0.0; 3], 0.0));
    let mut iter = 0;
    loop {
        let Some(d) = evaluate_from(s, u, v, 2, true) else {
            return IterFoot {
                foot: [0.0; 3],
                normal: [0.0; 3],
                uv: [u, v],
                converged: false,
            };
        };
        let p = d.point;
        let here = [u, v];
        // The kernel reports the parameters it holds, which after a step (or a halving) are the
        // new ones while the point is still the one evaluated here.
        let report = move |normal: V, uv: [f64; 2], converged: bool| IterFoot {
            foot: p,
            normal,
            uv,
            converged,
        };
        let done = move |normal: V, converged: bool| report(normal, here, converged);
        let moved = sub(p, reference);
        let within = moved.iter().all(|&x| !(tol < x) && !(x < -tol))
            && !(tol * tol < (moved[1] * moved[1] + moved[0] * moved[0]) + moved[2] * moved[2]);
        if within {
            if near > 2 {
                return done(normal, true);
            }
            near += 1;
        } else {
            near = 0;
        }
        let diff = sub(pos, p);
        let (su, sv) = (d.du, d.dv);
        normal = normalise([
            sv[2] * su[1] - sv[1] * su[2],
            sv[0] * su[2] - su[0] * sv[2],
            su[0] * sv[1] - sv[0] * su[1],
        ]);
        let n = normal;
        if let Some(c) = surf_deriv_to_curv(su, sv, d.duu, d.duv, d.dvv) {
            curv = ((c.dir1, c.cur1), (c.dir2, c.cur2));
        }
        let off = vlen([
            diff[2] * n[1] - diff[1] * n[2],
            diff[0] * n[2] - diff[2] * n[0],
            diff[1] * n[0] - diff[0] * n[1],
        ]);
        if tol > off {
            return done(n, true);
        }
        let mut e = off;
        if !edge_stepped {
            if flag {
                e = vlen(diff);
            }
            if iter >= 1 && e > prev_e {
                let let_through = met_bound && e - prev_e < 1e-11 && {
                    rises -= 1;
                    rises > 0
                };
                if !let_through {
                    let du = u - prev[0];
                    let dv = v - prev[1];
                    let j = [
                        dv * sv[0] + du * su[0],
                        dv * sv[1] + du * su[1],
                        dv * sv[2] + du * su[2],
                    ];
                    if tol > vlen(j) {
                        return done(n, false);
                    }
                    u = du * 0.5 + prev[0];
                    v = dv * 0.5 + prev[1];
                    iter += 1;
                    if iter >= 50 {
                        return report(n, [u, v], false);
                    }
                    continue;
                }
            }
        }
        prev_e = e;
        prev = [u, v];
        let ((t1, mut k1), (t2, mut k2)) = curv;
        if k1.is_infinite() {
            k1 = 0.0;
        }
        if k2.is_infinite() {
            k2 = 0.0;
        }
        let a = [
            diff[0] * k1 + n[0],
            diff[1] * k1 + n[1],
            diff[2] * k1 + n[2],
        ];
        let ta = [
            a[2] * t1[1] - a[1] * t1[2],
            a[0] * t1[2] - a[2] * t1[0],
            a[1] * t1[0] - a[0] * t1[1],
        ];
        let d1 = (ta[1] * t2[1] + ta[0] * t2[0]) + ta[2] * t2[2];
        let b = [
            diff[0] * k2 + n[0],
            diff[1] * k2 + n[1],
            diff[2] * k2 + n[2],
        ];
        let tb = [
            b[2] * t2[1] - b[1] * t2[2],
            b[0] * t2[2] - b[2] * t2[0],
            b[1] * t2[0] - b[0] * t2[1],
        ];
        let d2 = (tb[0] * t1[0] + tb[1] * t1[1]) + tb[2] * t1[2];
        let widen = |x: f64| {
            if 0.0 > x {
                minsd(-0.1, x)
            } else if 0.1 > x {
                0.1
            } else {
                x
            }
        };
        let (mut d1, mut d2) = (widen(d1), widen(d2));
        if flag {
            if d1 > 0.0 {
                d1 = -1.0;
            }
            if 0.0 > d2 {
                d2 = 1.0;
            }
        }
        let c = [
            diff[1] * n[2] - diff[2] * n[1],
            diff[2] * n[0] - diff[0] * n[2],
            diff[0] * n[1] - diff[1] * n[0],
        ];
        let s1 = dot_yxz(t2, c) / d1;
        let s2 = dot_yxz(t1, c) / d2;
        let w = [
            s1 * t1[0] + s2 * t2[0],
            s1 * t1[1] + s2 * t2[1],
            s1 * t1[2] + s2 * t2[2],
        ];
        let step = tangent_step(w, su, sv);
        let mut nu = step[0] + u;
        let mut nv = step[1] + v;
        let mu = dot_yxz(diff, normalise(su));
        let mv = dot_yxz(diff, normalise(sv));
        let (mut u_stuck, mut v_stuck) = (false, false);
        met_bound = false;
        if let Some(bd) = rg[0].passed(nu) {
            u_stuck = u == bd;
            met_bound = true;
            nu = bd;
        }
        if let Some(bd) = rg[1].passed(nv) {
            v_stuck = v == bd;
            met_bound = true;
            nv = bd;
        }
        if u_stuck || v_stuck {
            if u_stuck && v_stuck {
                return done(n, true);
            }
            let (m, fixed_ok) = if u_stuck {
                nv = edge_step(v, sv, d.dvv, diff, flag);
                let mut stuck = false;
                if let Some(bd) = rg[1].passed(nv) {
                    stuck = v == bd;
                    nv = bd;
                }
                (mv, stuck)
            } else {
                nu = edge_step(u, su, d.duu, diff, flag);
                let mut stuck = false;
                if let Some(bd) = rg[0].passed(nu) {
                    stuck = u == bd;
                    nu = bd;
                }
                (mu, stuck)
            };
            if fixed_ok || tol > m.abs() {
                return done(n, true);
            }
            edge_stepped = true;
        }
        reference = p;
        u = nu;
        v = nv;
        iter += 1;
        if iter >= 50 {
            return report(n, [u, v], false);
        }
    }
}

/// Whether the parameter `t` of the range `[lo, hi]` lies on a collapsed end: within `1e-11`
/// of the low end when bit 0 of `singular` is set, else of the high end when bit 1 is.
pub(crate) fn edge_singular(singular: u8, lo: f64, hi: f64, t: f64) -> bool {
    if (t - lo).abs() < 1e-11 {
        singular & 1 != 0
    } else if (t - hi).abs() < 1e-11 {
        singular & 2 != 0
    } else {
        false
    }
}

/// The kernel's foot of the perpendicular from `pos` to the spline surface `s`: its point,
/// unit normal and parameters. `singular` holds the surface's recorded singularities (bit 0 at
/// the low end, bit 1 at the high end) in u and v, `closed` whether each direction is closed
/// (not periodic).
///
/// - **With a guess:** the guess is moved into the range of each non-periodic direction, to
///   `resabs` inside an end that is singular. The iteration runs from it, and on failure again
///   with the kernel's second-attempt flag. Should both fail, the start search's parameters are
///   taken instead, unless a closed direction (u first, else v) puts them more than `0.9` of its
///   range from the guess, and the two attempts run from there.
/// - **Without one:** the start search ([`start_param`]), then the two attempts.
///
/// The result is the last attempt's, converged or not. `None` where the start search has no
/// answer.
pub(crate) fn perp(
    s: &NurbsSurface,
    singular: [u8; 2],
    closed: [bool; 2],
    pos: V,
    guess: Option<[f64; 2]>,
) -> Option<IterFoot> {
    let attempts = |start: [f64; 2]| {
        let f = iterate(s, pos, start, false);
        if f.converged {
            f
        } else {
            iterate(s, pos, start, true)
        }
    };
    let Some(g) = guess else {
        return Some(attempts(start_param(s, pos)?));
    };
    let mut uv = g;
    let periodic = s.kernel_forms().map(|f| f == 2);
    let ranges = [s.u_range(), s.v_range()];
    for k in 0..2 {
        if periodic[k] {
            continue;
        }
        let (lo, hi) = (ranges[k].start, ranges[k].end);
        let singular_at = |t: f64| edge_singular(singular[k], lo, hi, t);
        if lo > uv[k] {
            uv[k] = if singular_at(lo) { lo + RESABS } else { lo };
        } else if uv[k] > hi {
            uv[k] = if singular_at(hi) { hi - RESABS } else { hi };
        }
    }
    let first = attempts(uv);
    if first.converged {
        return Some(first);
    }
    let start = start_param(s, pos)?;
    let far = |k: usize| (start[k] - g[k]).abs() > (ranges[k].end - ranges[k].start) * 0.9;
    if closed[0] {
        if far(0) {
            return Some(first);
        }
    } else if closed[1] && far(1) {
        return Some(first);
    }
    Some(attempts(start))
}

/// The kernel's foot of the perpendicular from `pos` to an exact spline surface, as its spline
/// surface data finds it: a guess that already lies on the perpendicular stands, otherwise
/// [`perp`] on the spline itself.
///
/// The guess stands when `S` and its first derivatives there give `|D × N| < resabs·1e-3`
/// (`D = P − S`, `N = unit(S_u × S_v)`); a guess beyond `±1e33` in one direction is measured by
/// `D` along the unit derivative of the other instead (signed, as the kernel compares it), and
/// one beyond it in both stands at once.
pub(crate) fn spline_point_perp(
    s: &NurbsSurface,
    singular: [u8; 2],
    pos: V,
    guess: Option<[f64; 2]>,
) -> Option<IterFoot> {
    if let Some(g) = guess
        && let Some(d) = evaluate(s, g[0], g[1], 1)
    {
        let (su, sv) = (d.du, d.dv);
        let n = normalise([
            sv[2] * su[1] - sv[1] * su[2],
            sv[0] * su[2] - su[0] * sv[2],
            su[0] * sv[1] - sv[0] * su[1],
        ]);
        let off = |t: f64| -1e33 >= t || t >= 1e33;
        let (eu, ev) = (off(g[0]), off(g[1]));
        let diff = sub(pos, d.point);
        let stands = (eu && ev) || {
            let e = if eu {
                dot_yxz(diff, normalise(sv))
            } else if ev {
                dot_yxz(diff, normalise(su))
            } else {
                vlen([
                    diff[1] * n[2] - diff[2] * n[1],
                    diff[2] * n[0] - diff[0] * n[2],
                    diff[0] * n[1] - diff[1] * n[0],
                ])
            };
            RESABS * 0.001 > e
        };
        if stands {
            return Some(IterFoot {
                foot: d.point,
                normal: n,
                uv: g,
                converged: true,
            });
        }
    }
    perp(s, singular, closed_dirs(s), pos, guess)
}

/// Whether the kernel holds each direction of `s` closed but not periodic.
fn closed_dirs(s: &NurbsSurface) -> [bool; 2] {
    s.kernel_forms().map(|f| f == 1)
}

/// The kernel's parameters of `pos` on an exact spline surface: those of the foot [`perp`]
/// finds, without [`spline_point_perp`]'s check of the guess. `None` where the start search
/// has no answer.
pub(crate) fn spline_param(
    s: &NurbsSurface,
    singular: [u8; 2],
    pos: V,
    guess: Option<[f64; 2]>,
) -> Option<[f64; 2]> {
    Some(perp(s, singular, closed_dirs(s), pos, guess)?.uv)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;
    use cw_nurbs::NurbsSurfaceProperties;

    /// The kernel's test surfaces: degrees, control point counts, knots and control points
    /// (v fastest), as bit patterns.
    /// Degrees, control point counts, knots and control points of one test surface.
    type SurfData = (
        usize,
        usize,
        usize,
        usize,
        &'static [u64],
        &'static [u64],
        &'static [u64],
    );

    const SURFS: &[SurfData] = &[
        (
            3,
            2,
            5,
            4,
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fe0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fe0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fe3333333333333,
                0x3fc8bceae4ba8543,
                0x0000000000000000,
                0x3ff3333333333333,
                0x3fd2ebaeb92953ce,
                0x0000000000000000,
                0x3ffccccccccccccc,
                0x3fd092d8bff3ab64,
                0x3fe0000000000000,
                0x0000000000000000,
                0x3fd28014c90fdefa,
                0x3fe0000000000000,
                0x3fe3333333333333,
                0x3fd17560f34a9f5d,
                0x3fe0000000000000,
                0x3ff3333333333333,
                0x3fc06950af493107,
                0x3fe0000000000000,
                0x3ffccccccccccccc,
                0xbfb3a0247acbf545,
                0x3ff0000000000000,
                0x0000000000000000,
                0x3fc3cb95adf3d3ad,
                0x3ff0000000000000,
                0x3fe3333333333333,
                0xbfa83ad02675423b,
                0x3ff0000000000000,
                0x3ff3333333333333,
                0xbfcd0fabd70824d0,
                0x3ff0000000000000,
                0x3ffccccccccccccc,
                0xbfd332d2a2bb2764,
                0x3ff8000000000000,
                0x0000000000000000,
                0xbfca690436260af7,
                0x3ff8000000000000,
                0x3fe3333333333333,
                0xbfd31430a5385ad6,
                0x3ff8000000000000,
                0x3ff3333333333333,
                0xbfcff58598e1af75,
                0x3ff8000000000000,
                0x3ffccccccccccccc,
                0xbfb57588400729b3,
                0x4000000000000000,
                0x0000000000000000,
                0xbfd0f65b3809494e,
                0x4000000000000000,
                0x3fe3333333333333,
                0xbfbcb6b6de747c87,
                0x4000000000000000,
                0x3ff3333333333333,
                0x3fb7ed27064ad837,
                0x4000000000000000,
                0x3ffccccccccccccc,
                0x3fd05410ea781290,
            ],
        ),
        (
            3,
            3,
            6,
            6,
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fd5555555555555,
                0x3fe5555555555555,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fd5555555555555,
                0x3fe5555555555555,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fd999999999999a,
                0x0000000000000000,
                0x0000000000000000,
                0x3fe999999999999a,
                0x8000000000000000,
                0x0000000000000000,
                0x3ff3333333333334,
                0x8000000000000000,
                0x0000000000000000,
                0x3ff999999999999a,
                0x8000000000000000,
                0x0000000000000000,
                0x4000000000000000,
                0x8000000000000000,
                0x3fd999999999999a,
                0x0000000000000000,
                0x3fd91103985da841,
                0x3fd999999999999a,
                0x3fd999999999999a,
                0x3fd176c6d850890e,
                0x3fd999999999999a,
                0x3fe999999999999a,
                0xbf876bf5b764f092,
                0x3fd999999999999a,
                0x3ff3333333333334,
                0xbfd27bdda6ed1859,
                0x3fd999999999999a,
                0x3ff999999999999a,
                0xbfd90612541d7bef,
                0x3fd999999999999a,
                0x4000000000000000,
                0xbfd06270b7263654,
                0x3fe999999999999a,
                0x0000000000000000,
                0x3fdf29c281bd15f0,
                0x3fe999999999999a,
                0x3fd999999999999a,
                0x3fd5b628a554c954,
                0x3fe999999999999a,
                0x3fe999999999999a,
                0xbf8d1e4bfb031897,
                0x3fe999999999999a,
                0x3ff3333333333334,
                0xbfd6fabffbbaaa1a,
                0x3fe999999999999a,
                0x3ff999999999999a,
                0xbfdf1c27ea92bd1b,
                0x3fe999999999999a,
                0x4000000000000000,
                0xbfd45e9c9eb9237a,
                0x3ff3333333333334,
                0x0000000000000000,
                0x3fcb5a312424a70c,
                0x3ff3333333333334,
                0x3fd999999999999a,
                0x3fc30e795fbd0745,
                0x3ff3333333333334,
                0x3fe999999999999a,
                0xbf798ebdba84dde1,
                0x3ff3333333333334,
                0x3ff3333333333334,
                0xbfc42b5f51fac5a1,
                0x3ff3333333333334,
                0x3ff999999999999a,
                0xbfcb4e406c2b6186,
                0x3ff3333333333334,
                0x4000000000000000,
                0xbfc1e0f027aa59cd,
                0x3ff999999999999a,
                0x0000000000000000,
                0xbfcc524143f0d1f1,
                0x3ff999999999999a,
                0x3fd999999999999a,
                0xbfc3bb4d1f96360d,
                0x3ff999999999999a,
                0x3fe999999999999a,
                0x3f7a768702f1edcf,
                0x3ff999999999999a,
                0x3ff3333333333334,
                0x3fc4e24adcc20468,
                0x3ff999999999999a,
                0x3ff999999999999a,
                0x3fcc45e4420abc36,
                0x3ff999999999999a,
                0x4000000000000000,
                0x3fc28315387b445a,
                0x4000000000000000,
                0x0000000000000000,
                0xbfdf47ed3dc74080,
                0x4000000000000000,
                0x3fd999999999999a,
                0xbfd5cb2d207516bc,
                0x4000000000000000,
                0x3fe999999999999a,
                0x3f8d3a7bfc50d5db,
                0x4000000000000000,
                0x3ff3333333333334,
                0x3fd710feade1c6de,
                0x4000000000000000,
                0x3ff999999999999a,
                0x3fdf3a457b59b951,
                0x4000000000000000,
                0x4000000000000000,
                0x3fd472548942ae7a,
            ],
        ),
        (
            2,
            2,
            5,
            5,
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fd999999999999a,
                0x3fd999999999999a,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fd3333333333333,
                0x3fe6666666666666,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fa999999999999a,
                0x3fd6666666666666,
                0x3fc70a3d70a3d70b,
                0x3fb999999999999a,
                0x3fe6666666666666,
                0x3fceb851eb851eb8,
                0x3fc3333333333334,
                0x3ff0cccccccccccc,
                0x3fc70a3d70a3d70b,
                0x3fc999999999999a,
                0x3ff6666666666666,
                0x0000000000000000,
                0x3fd3333333333333,
                0x0000000000000000,
                0xbfc70a3d70a3d70b,
                0x3fd6666666666666,
                0x3fd6666666666666,
                0x0000000000000000,
                0x3fd999999999999a,
                0x3fe6666666666666,
                0x3faeb851eb851eb8,
                0x3fdccccccccccccd,
                0x3ff0cccccccccccc,
                0x0000000000000000,
                0x3fe0000000000000,
                0x3ff6666666666666,
                0xbfc70a3d70a3d70b,
                0x3fe3333333333333,
                0x0000000000000000,
                0xbfceb851eb851eb8,
                0x3fe4cccccccccccd,
                0x3fd6666666666666,
                0xbfaeb851eb851eb8,
                0x3fe6666666666666,
                0x3fe6666666666666,
                0x0000000000000000,
                0x3fe8000000000000,
                0x3ff0cccccccccccc,
                0xbfaeb851eb851eb8,
                0x3fe999999999999a,
                0x3ff6666666666666,
                0xbfceb851eb851eb8,
                0x3feccccccccccccc,
                0x0000000000000000,
                0xbfc70a3d70a3d70b,
                0x3fee666666666666,
                0x3fd6666666666666,
                0x0000000000000000,
                0x3fefffffffffffff,
                0x3fe6666666666666,
                0x3faeb851eb851eb8,
                0x3ff0cccccccccccc,
                0x3ff0cccccccccccc,
                0x0000000000000000,
                0x3ff1999999999999,
                0x3ff6666666666666,
                0xbfc70a3d70a3d70b,
                0x3ff3333333333333,
                0x0000000000000000,
                0x0000000000000000,
                0x3ff4000000000000,
                0x3fd6666666666666,
                0x3fc70a3d70a3d70b,
                0x3ff4cccccccccccd,
                0x3fe6666666666666,
                0x3fceb851eb851eb8,
                0x3ff599999999999a,
                0x3ff0cccccccccccc,
                0x3fc70a3d70a3d70b,
                0x3ff6666666666666,
                0x3ff6666666666666,
                0x0000000000000000,
            ],
        ),
        (
            1,
            3,
            3,
            5,
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x3fe0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3fe0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x3fd999999999999a,
                0x0000000000000000,
                0x3fe0000000000000,
                0x3fcba9d9b2bb3dad,
                0x0000000000000000,
                0x3ff0000000000000,
                0xbfc54e8512a92804,
                0x0000000000000000,
                0x3ff8000000000000,
                0xbfd95803cb9e5175,
                0x0000000000000000,
                0x4000000000000000,
                0xbfd0bbb8057c1d67,
                0x3ff0000000000000,
                0x0000000000000000,
                0x3fe0000000000000,
                0x3ff0000000000000,
                0x3fe0000000000000,
                0x3fd43b533fc4053d,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0xbfb103708bb8b66e,
                0x3ff0000000000000,
                0x3ff8000000000000,
                0xbfd2f19d6537eb0e,
                0x3ff0000000000000,
                0x4000000000000000,
                0xbfc4aaa33e2b6e01,
                0x4000000000000000,
                0x0000000000000000,
                0x3fe3333333333334,
                0x4000000000000000,
                0x3fe0000000000000,
                0x3fdaa1b9a62a6ba4,
                0x4000000000000000,
                0x3ff0000000000000,
                0x3fa12c521bc1c658,
                0x4000000000000000,
                0x3ff8000000000000,
                0xbfc9166dfda30950,
                0x4000000000000000,
                0x4000000000000000,
                0xbfaf7759c57a84d0,
            ],
        ),
        (
            2,
            2,
            3,
            3,
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x0000000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
            ],
            &[
                0x0000000000000000,
                0x0000000000000000,
                0x3fe999999999999a,
                0x0000000000000000,
                0x3ff0000000000000,
                0x8000000000000000,
                0x0000000000000000,
                0x4000000000000000,
                0xbfe999999999999a,
                0x3ff0000000000000,
                0x0000000000000000,
                0x8000000000000000,
                0x3ff0000000000000,
                0x3ff0000000000000,
                0x0000000000000000,
                0x3ff0000000000000,
                0x4000000000000000,
                0x0000000000000000,
                0x4000000000000000,
                0x0000000000000000,
                0xbfe999999999999a,
                0x4000000000000000,
                0x3ff0000000000000,
                0x0000000000000000,
                0x4000000000000000,
                0x4000000000000000,
                0x3fe999999999999a,
            ],
        ),
    ];

    /// Point → the kernel's start `(u, v)`, as bit patterns.
    const CASES: &[(usize, [u64; 3], [u64; 2])] = &[
        (
            0,
            [0x3fd999999999999a, 0x3fe0000000000000, 0x3ff8000000000000],
            [0x3fc164af8bc9afc4, 0x3fd031325c04e6f1],
        ),
        (
            0,
            [0x3ff0000000000000, 0x3feccccccccccccd, 0xbfd3333333333333],
            [0x3fe189c95f472922, 0x3fe0b394ee80efaf],
        ),
        (
            0,
            [0xbfe0000000000000, 0xbfd999999999999a, 0x3fc999999999999a],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            0,
            [0x4004000000000000, 0x4000000000000000, 0x0000000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            0,
            [0x3fe6666666666666, 0x3fc999999999999a, 0x3fa999999999999a],
            [0x3fd4f10e4b3f6c6b, 0x3fb836fdc7691fad],
        ),
        (
            0,
            [0x3ff199999999999a, 0x3ff4cccccccccccd, 0x3fe3333333333333],
            [0x3fd7cb328acabf47, 0x3fe60e47ca4185fa],
        ),
        (
            0,
            [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            0,
            [0x3ffe666666666666, 0x3fb999999999999a, 0xbff0000000000000],
            [0x3fefe36258ff2540, 0x0000000000000000],
        ),
        (
            0,
            [0x3fd3333333333333, 0x3ff999999999999a, 0xbfc999999999999a],
            [0x3fc508ea506ddec6, 0x3fededa8ed7093ce],
        ),
        (
            0,
            [0x4014000000000000, 0x4014000000000000, 0x4014000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            0,
            [0x3fee666666666666, 0x3fee666666666666, 0x3f847ae147ae147b],
            [0x3fdc8540c13c3f19, 0x3fe0f53c57fba111],
        ),
        (
            0,
            [0x3fe0000000000000, 0x3ff0000000000000, 0x3fc999999999999a],
            [0x3fc860dd5446b14e, 0x3fe238d8aebf9e52],
        ),
        (
            0,
            [0xbff0000000000000, 0x3ff0000000000000, 0x4008000000000000],
            [0x0000000000000000, 0x3fe581351fa9ae42],
        ),
        (
            0,
            [0x3ff4cccccccccccd, 0x3fd999999999999a, 0xbfd999999999999a],
            [0x3fe7562a411087d4, 0x3fc9817b6cffbdad],
        ),
        (
            1,
            [0x3fd999999999999a, 0x3fe0000000000000, 0x3ff8000000000000],
            [0x3fce654532ac1326, 0x3f9ec23363a87621],
        ),
        (
            1,
            [0x3ff0000000000000, 0x3feccccccccccccd, 0xbfd3333333333333],
            [0x3fde6e18c6124ccc, 0x3fdfd8686b10f389],
        ),
        (
            1,
            [0xbfe0000000000000, 0xbfd999999999999a, 0x3fc999999999999a],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            1,
            [0x4004000000000000, 0x4000000000000000, 0x0000000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            1,
            [0x3fe6666666666666, 0x3fc999999999999a, 0x3fa999999999999a],
            [0x3fd28649defe24ed, 0x3fba45ae8c97f5c4],
        ),
        (
            1,
            [0x3ff199999999999a, 0x3ff4cccccccccccd, 0x3fe3333333333333],
            [0x3fe9efac51e04611, 0x3fe766e623f85744],
        ),
        (
            1,
            [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            1,
            [0x3ffe666666666666, 0x3fb999999999999a, 0xbff0000000000000],
            [0x3ff0000000000000, 0x0000000000000000],
        ),
        (
            1,
            [0x3fd3333333333333, 0x3ff999999999999a, 0xbfc999999999999a],
            [0x3fb78564ad9ca5b6, 0x3febab1c03203737],
        ),
        (
            1,
            [0x4014000000000000, 0x4014000000000000, 0x4014000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            1,
            [0x3fee666666666666, 0x3fee666666666666, 0x3f847ae147ae147b],
            [0x3fde086a6f542a7e, 0x3fdb454da104574c],
        ),
        (
            1,
            [0x3fe0000000000000, 0x3ff0000000000000, 0x3fc999999999999a],
            [0x3fc66bb956358b3e, 0x3fd8ae1307f6f8e0],
        ),
        (
            1,
            [0xbff0000000000000, 0x3ff0000000000000, 0x4008000000000000],
            [0x0000000000000000, 0x3fdfffffffffffff],
        ),
        (
            1,
            [0x3ff4cccccccccccd, 0x3fd999999999999a, 0xbfd999999999999a],
            [0x3fea348ef6d4b42c, 0x3fbe91f7f51b0510],
        ),
        (
            2,
            [0x3fd999999999999a, 0x3fe0000000000000, 0x3ff8000000000000],
            [0x0000000000000000, 0x3fdb3fe763f11b8c],
        ),
        (
            2,
            [0x3ff0000000000000, 0x3feccccccccccccd, 0xbfd3333333333333],
            [0x3fe2323a431b34b7, 0x3fe94a037d052313],
        ),
        (
            2,
            [0xbfe0000000000000, 0xbfd999999999999a, 0x3fc999999999999a],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            2,
            [0x4004000000000000, 0x4000000000000000, 0x0000000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            2,
            [0x3fe6666666666666, 0x3fc999999999999a, 0x3fa999999999999a],
            [0x3fe00d9f3cbf2d0c, 0x3fbff54dd0bba894],
        ),
        (
            2,
            [0x3ff199999999999a, 0x3ff4cccccccccccd, 0x3fe3333333333333],
            [0x3ff0000000000000, 0x3feadc64290b854c],
        ),
        (
            2,
            [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            2,
            [0x3ffe666666666666, 0x3fb999999999999a, 0xbff0000000000000],
            [0x3ff0000000000000, 0x0000000000000000],
        ),
        (
            2,
            [0x3fd3333333333333, 0x3ff999999999999a, 0xbfc999999999999a],
            [0x3fbaba1d422661e4, 0x3ff0000000000000],
        ),
        (
            2,
            [0x4014000000000000, 0x4014000000000000, 0x4014000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            2,
            [0x3fee666666666666, 0x3fee666666666666, 0x3f847ae147ae147b],
            [0x3fe3a19193addcf1, 0x3fe7df0aec03216c],
        ),
        (
            2,
            [0x3fe0000000000000, 0x3ff0000000000000, 0x3fc999999999999a],
            [0x3fc97f9a578c7201, 0x3fe830b8ea821439],
        ),
        (
            2,
            [0xbff0000000000000, 0x3ff0000000000000, 0x4008000000000000],
            [0x0000000000000000, 0x3fe1580db2955fe7],
        ),
        (
            2,
            [0x3ff4cccccccccccd, 0x3fd999999999999a, 0xbfd999999999999a],
            [0x3feb2ef27697f10e, 0x3fbd8950136b8655],
        ),
        (
            3,
            [0x3fd999999999999a, 0x3fe0000000000000, 0x3ff8000000000000],
            [0x3fd040eedc5a7033, 0x3f9bd7bd21655f35],
        ),
        (
            3,
            [0x3ff0000000000000, 0x3feccccccccccccd, 0xbfd3333333333333],
            [0x3fdf38bc023b59c0, 0x3fe0ece0a8bb56d2],
        ),
        (
            3,
            [0xbfe0000000000000, 0xbfd999999999999a, 0x3fc999999999999a],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            3,
            [0x4004000000000000, 0x4000000000000000, 0x0000000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            3,
            [0x3fe6666666666666, 0x3fc999999999999a, 0x3fa999999999999a],
            [0x3fd5820e7809fec4, 0x3fbff95d85accc56],
        ),
        (
            3,
            [0x3ff199999999999a, 0x3ff4cccccccccccd, 0x3fe3333333333333],
            [0x3fe28487c2c6d3f8, 0x3fdd577d369b3fa1],
        ),
        (
            3,
            [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0x0000000000000000, 0x3fa942998e671a24],
        ),
        (
            3,
            [0x3ffe666666666666, 0x3fb999999999999a, 0xbff0000000000000],
            [0x3fec8e3207c1d358, 0x3fd92ecf57272baf],
        ),
        (
            3,
            [0x3fd3333333333333, 0x3ff999999999999a, 0xbfc999999999999a],
            [0x3fc3c6cd80500d55, 0x3feb0bfc695b3252],
        ),
        (
            3,
            [0x4014000000000000, 0x4014000000000000, 0x4014000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            3,
            [0x3fee666666666666, 0x3fee666666666666, 0x3f847ae147ae147b],
            [0x3fde6d787c1d74a0, 0x3fdda38b4dc631d8],
        ),
        (
            3,
            [0x3fe0000000000000, 0x3ff0000000000000, 0x3fc999999999999a],
            [0x3fd0a13d5e7506a3, 0x3fdaac1deb1c7fb5],
        ),
        (
            3,
            [0xbff0000000000000, 0x3ff0000000000000, 0x4008000000000000],
            [0x0000000000000000, 0x3f806c331ff16a11],
        ),
        (
            3,
            [0x3ff4cccccccccccd, 0x3fd999999999999a, 0xbfd999999999999a],
            [0x3fe3e9289a3c8a01, 0x3fd59d5d0d8498a6],
        ),
        (
            4,
            [0x3fd999999999999a, 0x3fe0000000000000, 0x3ff8000000000000],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            4,
            [0x3ff0000000000000, 0x3feccccccccccccd, 0xbfd3333333333333],
            [0x3fe0677a32afe01c, 0x3fdc9b7c52882dc5],
        ),
        (
            4,
            [0xbfe0000000000000, 0xbfd999999999999a, 0x3fc999999999999a],
            [0x0000000000000000, 0x3f98f9c18f9c18ff],
        ),
        (
            4,
            [0x4004000000000000, 0x4000000000000000, 0x0000000000000000],
            [0x3ff0000000000000, 0x3fe9c18f9c18f9c1],
        ),
        (
            4,
            [0x3fe6666666666666, 0x3fc999999999999a, 0x3fa999999999999a],
            [0x3fd8608a61fbf4f3, 0x3fbc02fe1ea3c793],
        ),
        (
            4,
            [0x3ff199999999999a, 0x3ff4cccccccccccd, 0x3fe3333333333333],
            [0x3fe44951b2d8ac00, 0x3fe68e6b1075cbf2],
        ),
        (
            4,
            [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            [0x3fc09e98ea320027, 0x3fc09e9878199fca],
        ),
        (
            4,
            [0x3ffe666666666666, 0x3fb999999999999a, 0xbff0000000000000],
            [0x3ff0000000000000, 0x0000000000000000],
        ),
        (
            4,
            [0x3fd3333333333333, 0x3ff999999999999a, 0xbfc999999999999a],
            [0x3fc5c733d8eb2324, 0x3fe8d45849f2b99f],
        ),
        (
            4,
            [0x4014000000000000, 0x4014000000000000, 0x4014000000000000],
            [0x3ff0000000000000, 0x3ff0000000000000],
        ),
        (
            4,
            [0x3fee666666666666, 0x3fee666666666666, 0x3f847ae147ae147b],
            [0x3fde63c52d86f699, 0x3fde63c52d86f699],
        ),
        (
            4,
            [0x3fe0000000000000, 0x3ff0000000000000, 0x3fc999999999999a],
            [0x3fcf62d765895cfa, 0x3fddc341921e9442],
        ),
        (
            4,
            [0xbff0000000000000, 0x3ff0000000000000, 0x4008000000000000],
            [0x0000000000000000, 0x0000000000000000],
        ),
        (
            4,
            [0x3ff4cccccccccccd, 0x3fd999999999999a, 0xbfd999999999999a],
            [0x3fe6655faf6a21f7, 0x3fc5bc4f6fb53240],
        ),
    ];

    fn surface(k: usize) -> NurbsSurface {
        let (du, dv, nu, nv, ku, kv, pts) = SURFS[k];
        let f = |b: &[u64]| -> Vec<f64> { b.iter().map(|&x| f64::from_bits(x)).collect() };
        let c = f(pts);
        let cps: Vec<Point3> = c.chunks(3).map(|p| Point3::new(p[0], p[1], p[2])).collect();
        NurbsSurface::create(
            du,
            dv,
            nu,
            nv,
            &cps,
            &f(ku),
            &f(kv),
            &[],
            NurbsSurfaceProperties::OPEN,
            NurbsSurfaceProperties::OPEN,
        )
        .unwrap()
    }

    /// Recorded from the kernel's start search: every start matches bit for bit, including the
    /// ones settled by the patch Newton (mirrored de Boor evaluation in the far half of a span)
    /// and the ones on an edge of the surface.
    #[test]
    fn starts_match_the_kernel() {
        let surfs: Vec<NurbsSurface> = (0..SURFS.len()).map(surface).collect();
        let mut bad = Vec::new();
        for (k, &(s, p, want)) in CASES.iter().enumerate() {
            let pos = p.map(f64::from_bits);
            let got = start_param(&surfs[s], pos).map(|g| g.map(f64::to_bits));
            if got != Some(want) {
                bad.push((k, got, want));
            }
        }
        assert!(bad.is_empty(), "{bad:x?}");
    }

    /// The parameter search takes the foot's parameters: the recorded `(u, v)` of every case.
    #[test]
    fn params_match_the_kernel() {
        let surfs: Vec<NurbsSurface> = (0..SURFS.len()).map(surface).collect();
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        for line in include_str!("testdata/surface_perp.txt").lines() {
            let w: Vec<&str> = line.split_whitespace().collect();
            let si: usize = w[0].parse().unwrap();
            let pos = [hx(w[1]), hx(w[2]), hx(w[3])];
            let guess = (w[4] == "g").then(|| [hx(w[5]), hx(w[6])]);
            let got = spline_param(&surfs[si], [0, 0], pos, guess).unwrap();
            assert_eq!(
                got.map(f64::to_bits),
                [hx(w[7]).to_bits(), hx(w[8]).to_bits()],
                "{line}"
            );
        }
    }

    /// Surfaces with collapsed ends (low u; high v; both u ends), their recorded singularity
    /// set, and the kernel's feet from 8 points without a guess and from 7 guesses, several
    /// outside the range next to a collapsed end: every parameter, foot and normal matches bit
    /// for bit, as do the kernel's answers to which parameters lie on a collapsed end.
    #[test]
    fn feet_by_collapsed_ends_match_the_kernel() {
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        let mut surfs = Vec::new();
        let mut bad = Vec::new();
        for (k, line) in include_str!("testdata/surface_perp_singular.txt")
            .lines()
            .enumerate()
        {
            if let Some(rest) = line.strip_prefix("surf ") {
                let parts: Vec<&str> = rest.split(" | ").collect();
                let head: Vec<usize> = parts[0]
                    .split_whitespace()
                    .take(6)
                    .map(|t| t.parse().unwrap())
                    .collect();
                let first: Vec<f64> = parts[0].split_whitespace().skip(6).map(hx).collect();
                let kv: Vec<f64> = parts[1].split_whitespace().map(hx).collect();
                let c: Vec<f64> = parts[2].split_whitespace().map(hx).collect();
                let cps: Vec<Point3> = c.chunks(3).map(|p| Point3::new(p[0], p[1], p[2])).collect();
                let s = NurbsSurface::create(
                    head[0],
                    head[1],
                    head[2],
                    head[3],
                    &cps,
                    &first,
                    &kv,
                    &[],
                    NurbsSurfaceProperties::OPEN,
                    NurbsSurfaceProperties::OPEN,
                )
                .unwrap()
                .with_singularity([head[4] as u8, head[5] as u8]);
                surfs.push(s);
                continue;
            }
            let w: Vec<&str> = line.split_whitespace().collect();
            let s = &surfs[w[0].parse::<usize>().unwrap()];
            let pos = [hx(w[1]), hx(w[2]), hx(w[3])];
            let guess = (w[4] == "g").then(|| [hx(w[5]), hx(w[6])]);
            let want: Vec<u64> = w[7..].iter().map(|t| hx(t).to_bits()).collect();
            let got: Vec<u64> = perp(s, s.singularity(), [false, false], pos, guess)
                .map(|f| {
                    f.uv.iter()
                        .chain(&f.foot)
                        .chain(&f.normal)
                        .map(|x| x.to_bits())
                        .collect()
                })
                .unwrap_or_default();
            if got != want {
                bad.push(k);
            }
        }
        assert!(bad.is_empty(), "{bad:?}");
        let s = &surfs[2];
        for (t, want) in [
            (0.0, true),
            (1.0, true),
            (1e-12, true),
            (0.5, false),
            (1.0 - 1e-12, true),
            (2e-11, false),
        ] {
            assert_eq!(edge_singular(s.singularity()[0], 0.0, 1.0, t), want, "{t}");
        }
    }

    /// Reads a rational surface from its recorded definition: `surf du dv R nu nv fu fv`, the
    /// points (v fastest), one weight per point, then each direction's knot count and knots,
    /// all as bit patterns. `R` is 1 for rational in both directions, 2 for u only, 3 for v
    /// only.
    fn recorded_rational_surface(t: &[&str]) -> NurbsSurface {
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        let n = |i: usize| t[i].parse::<usize>().unwrap();
        let (du, dv, rat, nu, nv) = (n(1), n(2), n(3), n(4), n(5));
        let mut k = 8;
        let cps: Vec<Point3> = (0..nu * nv)
            .map(|i| Point3::new(hx(t[k + 3 * i]), hx(t[k + 3 * i + 1]), hx(t[k + 3 * i + 2])))
            .collect();
        k += 3 * nu * nv;
        let w: Vec<f64> = t[k..k + nu * nv].iter().map(|x| hx(x)).collect();
        k += nu * nv;
        let nk = n(k);
        let ku: Vec<f64> = t[k + 1..k + 1 + nk].iter().map(|x| hx(x)).collect();
        k += 1 + nk;
        let nk = n(k);
        let kv: Vec<f64> = t[k + 1..k + 1 + nk].iter().map(|x| hx(x)).collect();
        let pr = NurbsSurfaceProperties::OPEN | NurbsSurfaceProperties::RATIONAL;
        NurbsSurface::create(du, dv, nu, nv, &cps, &ku, &kv, &w, pr, pr)
            .unwrap()
            .with_rational_directions([rat != 3, rat != 2])
    }

    /// Reads a surface as the kernel's builder takes it: `surf du dv R nu nv fu fv`, the points
    /// (v fastest), one weight per point when `R` is not 0, then each direction's knot count and
    /// knots, all as bit patterns. `R` is 1 for rational in both directions, 2 for u only, 3 for
    /// v only; `fu fv` are the kernel forms. The net is taken as given, unclamped knots included.
    fn recorded_net(t: &[&str]) -> NurbsSurface {
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        let n = |i: usize| t[i].parse::<usize>().unwrap();
        let (du, dv, rat, nu, nv) = (n(1), n(2), n(3), n(4), n(5));
        let forms = [n(6) as u8, n(7) as u8];
        let mut k = 8;
        let cps: Vec<Point3> = (0..nu * nv)
            .map(|i| Point3::new(hx(t[k + 3 * i]), hx(t[k + 3 * i + 1]), hx(t[k + 3 * i + 2])))
            .collect();
        k += 3 * nu * nv;
        let w: Option<Vec<f64>> = (rat > 0).then(|| {
            let w = t[k..k + nu * nv].iter().map(|x| hx(x)).collect();
            k += nu * nv;
            w
        });
        let nk = n(k);
        let ku: Vec<f64> = t[k + 1..k + 1 + nk].iter().map(|x| hx(x)).collect();
        k += 1 + nk;
        let nk = n(k);
        let kv: Vec<f64> = t[k + 1..k + 1 + nk].iter().map(|x| hx(x)).collect();
        NurbsSurface::from_kernel_net([du, dv], [nu, nv], cps, w, [&ku, &kv])
            .with_rational_directions([rat == 1 || rat == 2, rat == 1 || rat == 3])
            .with_kernel_forms(forms)
    }

    /// The bit patterns after the first `skip` words of a recorded line.
    fn recorded_bits(line: &str, skip: usize) -> Vec<u64> {
        line.split_whitespace()
            .skip(skip)
            .map(|x| u64::from_str_radix(x, 16).unwrap())
            .collect()
    }

    /// The kernel's clamp of nets given unclamped knots: degrees 1 to 4, uniform, non-uniform
    /// and partly clamped knots, knots repeated at a range end and inside, rational in both,
    /// one or neither direction. The knots, control points and weights the kernel holds after
    /// building each net match bit for bit.
    #[test]
    fn unclamped_nets_are_clamped_as_the_kernel_builds_them() {
        let lines: Vec<&str> = include_str!("testdata/surface_clamp.txt").lines().collect();
        let mut bad = Vec::new();
        for (c, rec) in lines.chunks(5).enumerate() {
            let t: Vec<&str> = rec[0].split_whitespace().collect();
            let net = recorded_net(&t);
            let held = crate::kernel::kernel_spline_surface(&net);
            let ku: Vec<u64> = held
                .evaluation_knots_u()
                .iter()
                .map(|x| x.to_bits())
                .collect();
            let kv: Vec<u64> = held
                .evaluation_knots_v()
                .iter()
                .map(|x| x.to_bits())
                .collect();
            let (cu, cv) = (held.control_point_count_u(), held.control_point_count_v());
            let pts: Vec<u64> = (0..cu)
                .flat_map(|a| (0..cv).map(move |b| (a, b)))
                .flat_map(|(a, b)| {
                    let p = held.control_point(a, b);
                    [p.x, p.y, p.z]
                })
                .map(f64::to_bits)
                .collect();
            let w: Vec<u64> = held
                .weights()
                .map(|w| w.iter().map(|x| x.to_bits()).collect())
                .unwrap_or_default();
            if ku != recorded_bits(rec[1], 2)
                || kv != recorded_bits(rec[2], 2)
                || pts != recorded_bits(rec[3], 3)
                || w != recorded_bits(rec[4], 3)
            {
                bad.push(c);
            }
        }
        assert!(bad.is_empty(), "nets clamped unlike the kernel: {bad:?}");
    }

    /// On unclamped nets, the kernel's surface evaluation (no side given) and its start points
    /// for the foot search match bit for bit once the net is clamped as the kernel holds it.
    #[test]
    fn unclamped_nets_evaluate_and_start_as_the_kernel() {
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        let mut s = None;
        let mut bad = Vec::new();
        for (k, line) in include_str!("testdata/surface_unclamped.txt")
            .lines()
            .enumerate()
        {
            let (q, want) = line.split_once(" = ").unwrap_or((line, ""));
            let t: Vec<&str> = q.split_whitespace().collect();
            match t[0] {
                "surf" => {
                    s = Some(crate::kernel::kernel_spline_surface(&recorded_net(&t)).into_owned())
                }
                "seval" => {
                    let e = super::super::spline_surface::evaluate_from(
                        s.as_ref().unwrap(),
                        hx(t[1]),
                        hx(t[2]),
                        2,
                        true,
                    )
                    .unwrap();
                    let got: Vec<u64> = [e.point, e.du, e.dv, e.duu, e.duv, e.dvv]
                        .iter()
                        .flatten()
                        .map(|x| x.to_bits())
                        .collect();
                    if got != recorded_bits(want, 0) {
                        bad.push(k);
                    }
                }
                "sstart" => {
                    let got = start_param(s.as_ref().unwrap(), [hx(t[1]), hx(t[2]), hx(t[3])])
                        .map(|g| g.map(f64::to_bits).to_vec());
                    if got != Some(recorded_bits(want, 0)) {
                        bad.push(k);
                    }
                }
                _ => {}
            }
        }
        assert!(bad.is_empty(), "lines unlike the kernel: {bad:?}");
    }

    /// The kernel's feet on nets held open, closed and periodic in each direction (the same
    /// nets, only the form differing), with and without guesses, guesses outside the range
    /// included: a periodic direction leaves the foot in the guess's period and evaluates its
    /// parameter wrapped into the range. Every foot's parameters, point and normal match bit
    /// for bit.
    #[test]
    fn feet_on_closed_and_periodic_nets_match_the_kernel() {
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        let mut s = None;
        let mut bad = Vec::new();
        for (k, line) in include_str!("testdata/surface_perp_forms.txt")
            .lines()
            .enumerate()
        {
            let (q, want) = line.split_once(" = ").unwrap_or((line, ""));
            let t: Vec<&str> = q.split_whitespace().collect();
            match t[0] {
                "surf" => s = Some(recorded_net(&t)),
                "sperp" => {
                    let sf = s.as_ref().unwrap();
                    let pos = [hx(t[1]), hx(t[2]), hx(t[3])];
                    let guess = (t[4] == "g").then(|| [hx(t[5]), hx(t[6])]);
                    let got: Vec<u64> = perp(sf, [0, 0], closed_dirs(sf), pos, guess)
                        .map(|f| {
                            f.uv.iter()
                                .chain(&f.foot)
                                .chain(&f.normal)
                                .map(|x| x.to_bits())
                                .collect()
                        })
                        .unwrap_or_default();
                    if got != recorded_bits(want, 0) {
                        bad.push(k);
                    }
                }
                _ => {}
            }
        }
        assert!(bad.is_empty(), "feet unlike the kernel: {bad:?}");
    }

    /// The kernel's start points and feet on the five test nets made rational (weights varying
    /// over the net), marked rational in both directions, in u only and in v only: every start
    /// `(u, v)` and every foot's parameters, point and normal match bit for bit. When only one
    /// direction is rational the kernel takes the weight as constant along the other one in its
    /// isocurves, so the three markings give different answers on the same net.
    #[test]
    fn rational_starts_and_feet_match_the_kernel() {
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        let mut s = None;
        let mut bad = Vec::new();
        for (k, line) in include_str!("testdata/surface_perp_rational.txt")
            .lines()
            .enumerate()
        {
            let t: Vec<&str> = line.split_whitespace().collect();
            let want: Vec<u64> = line
                .split(" -> ")
                .nth(1)
                .map(|r| r.split_whitespace().map(|x| hx(x).to_bits()).collect())
                .unwrap_or_default();
            let got: Vec<u64> = match t[0] {
                "surf" => {
                    s = Some(recorded_rational_surface(&t));
                    continue;
                }
                "start" => {
                    let pos = [hx(t[1]), hx(t[2]), hx(t[3])];
                    start_param(s.as_ref().unwrap(), pos)
                        .map(|g| g.iter().map(|x| x.to_bits()).collect())
                        .unwrap_or_default()
                }
                _ => {
                    let pos = [hx(t[1]), hx(t[2]), hx(t[3])];
                    let guess = (t[4] == "g").then(|| [hx(t[5]), hx(t[6])]);
                    perp(s.as_ref().unwrap(), [0, 0], [false, false], pos, guess)
                        .map(|f| {
                            f.uv.iter()
                                .chain(&f.foot)
                                .chain(&f.normal)
                                .map(|x| x.to_bits())
                                .collect()
                        })
                        .unwrap_or_default()
                }
            };
            if got != want {
                bad.push(k);
            }
        }
        assert!(bad.is_empty(), "{bad:?}");
    }

    /// The kernel's feet on the five test surfaces, 14 points each, without a guess and from
    /// seven guesses (some outside the range): `surface point… n|g guess… → u v foot… normal…`,
    /// as bit patterns. Every parameter, foot and normal matches bit for bit.
    #[test]
    fn feet_match_the_kernel() {
        let surfs: Vec<NurbsSurface> = (0..SURFS.len()).map(surface).collect();
        let hx = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).unwrap());
        let mut bad = Vec::new();
        for (k, line) in include_str!("testdata/surface_perp.txt")
            .lines()
            .enumerate()
        {
            let w: Vec<&str> = line.split_whitespace().collect();
            let si: usize = w[0].parse().unwrap();
            let pos = [hx(w[1]), hx(w[2]), hx(w[3])];
            let guess = (w[4] == "g").then(|| [hx(w[5]), hx(w[6])]);
            let want: Vec<u64> = w[7..].iter().map(|t| hx(t).to_bits()).collect();
            let got: Vec<u64> = perp(&surfs[si], [0, 0], [false, false], pos, guess)
                .map(|f| {
                    f.uv.iter()
                        .chain(&f.foot)
                        .chain(&f.normal)
                        .map(|x| x.to_bits())
                        .collect()
                })
                .unwrap_or_default();
            if got != want {
                bad.push(k);
            }
        }
        assert!(bad.is_empty(), "{bad:?}");
    }
}
