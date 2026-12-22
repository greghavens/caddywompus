//! Allocation-free evaluation kernels for homogeneous B-spline curves and surfaces.
//!
//! The kernels compute derivatives of the homogeneous (weighted) curve or surface and then
//! apply the quotient rule for rational geometry (Piegl & Tiller A4.2 and A4.4). All
//! intermediate storage is on the stack, sized by the degree tier (see
//! [`SMALL_DEGREE_LIMIT`]).

use crate::basis::{
    LARGE_DEGREE_LIMIT, MAX_ORDER, SMALL_DEGREE_LIMIT, SMALL_ORDER, basis_functions, ders_core,
    ders_dispatch,
};
use crate::point::{Homogeneous, axpy, divide_by_weight};

/// Highest derivative order the evaluators compute.
pub const MAX_DERIVATIVE_ORDER: usize = 3;

/// Homogeneous curve derivatives `A^(k)` for `k = 0..=order` (order ≤ 3) at `t` in `span`.
#[inline(always)]
fn curve_hders_k<const K: usize>(
    degree: usize,
    knots: &[f64],
    cps: &[Homogeneous],
    span: usize,
    t: f64,
    order: usize,
) -> [Homogeneous; 4] {
    let mut out = [[0.0; 4]; 4];
    let base = span - degree;
    if order == 0 {
        let mut n = [0.0f64; K];
        basis_functions(degree, knots, span, t, &mut n);
        let mut acc = [0.0; 4];
        for (j, &nj) in n.iter().enumerate().take(degree + 1) {
            acc = axpy(acc, nj, cps[base + j]);
        }
        out[0] = acc;
        return out;
    }
    let mut ders = [[0.0f64; K]; 4];
    {
        // Rows of `ders` are contiguous, so view them as one flat buffer with stride K.
        let flat: &mut [f64] = ders.as_flattened_mut();
        ders_core::<K>(degree, knots, span, t, order, flat, K);
    }
    let top = order.min(degree);
    for (k, row) in ders.iter().enumerate().take(top + 1) {
        let mut acc = [0.0; 4];
        for (j, &d) in row.iter().enumerate().take(degree + 1) {
            acc = axpy(acc, d, cps[base + j]);
        }
        out[k] = acc;
    }
    out
}


/// [`curve_hders_k`] with heap buffers, for degrees above the stack tiers.
fn curve_hders_heap(
    degree: usize,
    knots: &[f64],
    cps: &[Homogeneous],
    span: usize,
    t: f64,
    order: usize,
) -> [Homogeneous; 4] {
    let mut out = [[0.0; 4]; 4];
    let base = span - degree;
    let stride = degree + 1;
    let mut ders = vec![0.0f64; 4 * stride];
    ders_dispatch(degree, knots, span, t, order, &mut ders, stride);
    for (k, o) in out.iter_mut().enumerate().take(order.min(degree) + 1) {
        let mut acc = [0.0; 4];
        for j in 0..=degree {
            acc = axpy(acc, ders[k * stride + j], cps[base + j]);
        }
        *o = acc;
    }
    out
}
/// Homogeneous curve derivatives up to `order` (≤ 3; higher orders are zero).
#[inline]
pub(crate) fn curve_hders(
    degree: usize,
    knots: &[f64],
    cps: &[Homogeneous],
    span: usize,
    t: f64,
    order: usize,
) -> [Homogeneous; 4] {
    let order = order.min(MAX_DERIVATIVE_ORDER);
    if degree <= SMALL_DEGREE_LIMIT {
        curve_hders_k::<SMALL_ORDER>(degree, knots, cps, span, t, order)
    } else if degree <= LARGE_DEGREE_LIMIT {
        curve_hders_k::<MAX_ORDER>(degree, knots, cps, span, t, order)
    } else {
        curve_hders_heap(degree, knots, cps, span, t, order)
    }
}

/// Cartesian derivatives from homogeneous ones (quotient rule for rational geometry).
#[inline]
pub(crate) fn rational_curve_ders(
    h: &[Homogeneous; 4],
    order: usize,
    rational: bool,
) -> [[f64; 3]; 4] {
    let mut c = [[0.0; 3]; 4];
    if !rational {
        for k in 0..=order.min(3) {
            c[k] = [h[k][0], h[k][1], h[k][2]];
        }
        return c;
    }
    // The weight is inverted once and every component multiplied by the inverse.
    let inv = 1.0 / h[0][3];
    c[0] = [h[0][0] * inv, h[0][1] * inv, h[0][2] * inv];
    // C_k = (A_k − Σ_{i=1..k} C(k,i) w_i C_{k−i}) / w0
    const BIN: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];
    for k in 1..=order.min(3) {
        let mut v = [h[k][0], h[k][1], h[k][2]];
        for i in 1..=k {
            let f = BIN[k][i] * h[i][3];
            for d in 0..3 {
                v[d] -= f * c[k - i][d];
            }
        }
        c[k] = [v[0] * inv, v[1] * inv, v[2] * inv];
    }
    c
}

/// Homogeneous surface derivatives `S[k][l]` (∂^(k+l)/∂u^k ∂v^l) for `k + l <= order`.
#[allow(clippy::too_many_arguments)]
#[inline(always)]
fn surface_hders_k<const K: usize>(
    pu: usize,
    pv: usize,
    knots_u: &[f64],
    knots_v: &[f64],
    cps: &[Homogeneous],
    count_v: usize,
    span_u: usize,
    span_v: usize,
    u: f64,
    v: f64,
    order: usize,
) -> [[Homogeneous; 4]; 4] {
    let mut out = [[[0.0; 4]; 4]; 4];
    let mut nu = [[0.0f64; K]; 4];
    let mut nv = [[0.0f64; K]; 4];
    let du = order.min(pu);
    let dv = order.min(pv);
    if order == 0 {
        basis_functions(pu, knots_u, span_u, u, &mut nu[0]);
        basis_functions(pv, knots_v, span_v, v, &mut nv[0]);
    } else {
        ders_core::<K>(pu, knots_u, span_u, u, du, nu.as_flattened_mut(), K);
        ders_core::<K>(pv, knots_v, span_v, v, dv, nv.as_flattened_mut(), K);
    }
    let bu = span_u - pu;
    let bv = span_v - pv;
    let mut temp = [[0.0f64; 4]; K];
    for (k, nuk) in nu.iter().enumerate().take(du + 1) {
        // temp[s] = Σ_r Nu[k][r] · P[bu + r][bv + s]
        for (s, ts) in temp.iter_mut().enumerate().take(pv + 1) {
            let mut acc = [0.0; 4];
            for (r, &n) in nuk.iter().enumerate().take(pu + 1) {
                acc = axpy(acc, n, cps[(bu + r) * count_v + bv + s]);
            }
            *ts = acc;
        }
        let dd = (order - k).min(dv);
        for (l, nvl) in nv.iter().enumerate().take(dd + 1) {
            let mut acc = [0.0; 4];
            for (s, &n) in nvl.iter().enumerate().take(pv + 1) {
                acc = axpy(acc, n, temp[s]);
            }
            out[k][l] = acc;
        }
    }
    out
}

/// Homogeneous surface derivatives for `k + l <= order` (order ≤ 3). The control points are
/// stored U-major (`i * count_v + j`).
#[allow(clippy::too_many_arguments)]
#[inline]
pub(crate) fn surface_hders(
    pu: usize,
    pv: usize,
    knots_u: &[f64],
    knots_v: &[f64],
    cps: &[Homogeneous],
    count_v: usize,
    span_u: usize,
    span_v: usize,
    u: f64,
    v: f64,
    order: usize,
) -> [[Homogeneous; 4]; 4] {
    let order = order.min(MAX_DERIVATIVE_ORDER);
    if pu.max(pv) <= SMALL_DEGREE_LIMIT {
        surface_hders_k::<SMALL_ORDER>(
            pu, pv, knots_u, knots_v, cps, count_v, span_u, span_v, u, v, order,
        )
    } else {
        surface_hders_k::<MAX_ORDER>(
            pu, pv, knots_u, knots_v, cps, count_v, span_u, span_v, u, v, order,
        )
    }
}

/// Cartesian surface derivatives from homogeneous ones (Piegl & Tiller A4.4).
#[inline]
pub(crate) fn rational_surface_ders(
    a: &[[Homogeneous; 4]; 4],
    order: usize,
    rational: bool,
) -> [[[f64; 3]; 4]; 4] {
    let mut s = [[[0.0; 3]; 4]; 4];
    let order = order.min(3);
    if !rational {
        for k in 0..=order {
            for l in 0..=order - k {
                s[k][l] = [a[k][l][0], a[k][l][1], a[k][l][2]];
            }
        }
        return s;
    }
    const BIN: [[f64; 4]; 4] = [
        [1.0, 0.0, 0.0, 0.0],
        [1.0, 1.0, 0.0, 0.0],
        [1.0, 2.0, 1.0, 0.0],
        [1.0, 3.0, 3.0, 1.0],
    ];
    let w = |k: usize, l: usize| a[k][l][3];
    for k in 0..=order {
        for l in 0..=order - k {
            let mut v = [a[k][l][0], a[k][l][1], a[k][l][2]];
            for j in 1..=l {
                let f = BIN[l][j] * w(0, j);
                for d in 0..3 {
                    v[d] -= f * s[k][l - j][d];
                }
            }
            for i in 1..=k {
                let f = BIN[k][i] * w(i, 0);
                for d in 0..3 {
                    v[d] -= f * s[k - i][l][d];
                }
                let mut v2 = [0.0; 3];
                for j in 1..=l {
                    let g = BIN[l][j] * w(i, j);
                    for d in 0..3 {
                        v2[d] += g * s[k - i][l - j][d];
                    }
                }
                for d in 0..3 {
                    v[d] -= BIN[k][i] * v2[d];
                }
            }
            s[k][l] = divide_by_weight(v, w(0, 0));
        }
    }
    s
}
