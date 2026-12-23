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
//!    `d = (t1 − T[i+j−p+r]) / (T[i+j] − T[i+j−p+r])`; a left insertion writes
//!    `(1 − d)·P[j+1] + d·P[j]` with `d = (t1 − t0) / (t1 − T[i+m])`.
//! 3. **Power form.** Repeated backward differences along u, then along v; each coefficient is
//!    then multiplied by `C(p_v, j)·C(p_u, i)`.
//! 4. **Taylor shift.** The local parameters are `s = (t − t0)·(1 / (t1 − t0))`. Along v each row
//!    is shifted in place, `c[j] ← s·c[j+1] + c[j]`, once per derivative order; then along u.
//! 5. **Scaling.** The `(a, b)` derivative is multiplied by `(a!·b!)·(((1/Δv)^b)·(1/Δu)^a)`, the
//!    powers formed by repeated multiplication.
//!
//! Rational surfaces are not covered yet and return `None`.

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
fn side_towards_middle(t: f64, lo: f64, hi: f64) -> i8 {
    let mid = 0.5 * (lo + hi);
    if t < mid { 1 } else { -1 }
}

/// The span index `i` (`T[i] ≤ t < T[i+1]`, `p ≤ i < n`) the kernel evaluates in.
fn kernel_span(knots: &[f64], p: usize, n: usize, t: f64, side: i8) -> usize {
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

fn binomial(n: usize, k: usize) -> f64 {
    let mut r: u64 = 1;
    for q in 1..=k {
        r = r * (n - q + 1) as u64 / q as u64;
    }
    r as f64
}

fn factorial(n: usize) -> i64 {
    (1..=n as i64).product::<i64>().max(1)
}

/// Inserts `t1` at the right end of a window of `p + 1` points (`get`/`set` by index `j`).
fn insert_right<const D: usize>(w: &mut [[f64; D]], knots: &[f64], i: usize, p: usize) {
    let t1 = knots[i + 1];
    let mut r = 0;
    while knots[i + p - r] != t1 {
        let mut j = p - r;
        while knots[i + j] != t1 {
            let lo = knots[i + j + r - p];
            let d = (t1 - lo) / (knots[i + j] - lo);
            let e = 1.0 - d;
            for c in 0..D {
                w[j][c] = e * w[j - 1][c] + d * w[j][c];
            }
            j -= 1;
        }
        r += 1;
    }
}

/// Inserts `t0` at the left end of a window of `p + 1` points.
fn insert_left<const D: usize>(w: &mut [[f64; D]], knots: &[f64], i: usize, p: usize) {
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
fn differences<const D: usize>(w: &mut [[f64; D]], p: usize) {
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

/// Evaluates a non-rational surface at `(u, v)` in the kernel's arithmetic, with derivatives up
/// to `order` (at most 2). `None` for a rational or empty surface.
pub(crate) fn evaluate(
    s: &NurbsSurface,
    u: f64,
    v: f64,
    order: usize,
) -> Option<KernelSurfaceDerivs> {
    if s.is_empty() || s.is_rational() {
        return None;
    }
    let (pu, pv) = (s.degree_u(), s.degree_v());
    let (nu, nv) = (s.control_point_count_u(), s.control_point_count_v());
    let ku = s.evaluation_knots_u();
    let kv = s.evaluation_knots_v();
    let ur = s.u_range();
    let vr = s.v_range();
    let iu = kernel_span(ku, pu, nu, u, side_towards_middle(u, ur.start, ur.end));
    let iv = kernel_span(kv, pv, nv, v, side_towards_middle(v, vr.start, vr.end));
    // The window, indexed [a][b] with a along u, b along v.
    let mut q: Vec<Vec<[f64; 3]>> = (0..=pu)
        .map(|a| {
            (0..=pv)
                .map(|b| {
                    let p = s.control_point(iu - pu + a, iv - pv + b);
                    [p.x, p.y, p.z]
                })
                .collect()
        })
        .collect();
    let mut col = vec![[0.0f64; 3]; pu + 1];
    let along_u =
        |q: &mut Vec<Vec<[f64; 3]>>, col: &mut Vec<[f64; 3]>, f: &dyn Fn(&mut [[f64; 3]])| {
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
    let at = |a: usize, b: usize| -> [f64; 3] {
        if a > pu || b > pv {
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
            c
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
}
