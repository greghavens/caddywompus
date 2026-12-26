//! The kernel's polynomial roots, which laws use to invert themselves.
//!
//! Coefficients come constant term first. A root that does not exist is `f64::MAX` (the
//! kernel's marker). The arithmetic is the kernel's, in its order, complex products included.

// The kernel tests "not at least" in places, and NaN goes where that sends it.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::problem::{LawError, Result};

/// The tolerance the root finders compare against (the kernel's default resabs).
const RESABS: f64 = 1e-6;
const RESABS_SQUARED: f64 = 1e-12;

/// The code the kernel raises taking a root of zero.
pub(crate) const ZERO_ROOT_CODE: u32 = 5000;

/// A complex number, real part first.
pub(crate) type Complex = (f64, f64);

/// The `n` `n`th roots of `z`; a root of zero is the kernel's error 5000.
pub(crate) fn root(z: Complex, n: i32) -> Result<Vec<Complex>> {
    let (re, im) = z;
    let modulus = (im * im + re * re).sqrt();
    if im == 0.0 && re == 0.0 {
        return Err(LawError::Hard(ZERO_ROOT_CODE));
    }
    let arg = im.atan2(re);
    let fn_ = f64::from(n);
    let r = modulus.powf(1.0 / fn_);
    Ok((0..n)
        .map(|i| {
            let x = (f64::from(i) * std::f64::consts::TAU) / fn_ + arg / fn_;
            (x.cos() * r, x.sin() * r)
        })
        .collect())
}

/// The roots of `c + b x + a x²`.
pub(crate) fn quadratic(c: f64, b: f64, a: f64) -> Result<[Complex; 2]> {
    if RESABS <= a.abs() {
        let r = root((b * b - a * 4.0 * c, 0.0), 2)?;
        let d = a + a;
        let den = d * d + 0.0;
        let one = |(re, im): Complex| {
            (
                ((-b + re) * d + (im + 0.0) * 0.0) / den,
                (d * (im + 0.0) - (-b + re) * 0.0) / den,
            )
        };
        return Ok([one(r[0]), one(r[1])]);
    }
    let first = if RESABS <= b.abs() { -c / b } else { f64::MAX };
    Ok([(first, 0.0), (f64::MAX, 0.0)])
}

/// The roots of `d + c x + b x² + a x³`.
pub(crate) fn cubic(d: f64, c: f64, b: f64, a: f64) -> Result<[Complex; 3]> {
    if !(RESABS <= a.abs()) {
        let q = quadratic(d, c, b)?;
        return Ok([q[0], q[1], (f64::MAX, 0.0)]);
    }
    let p = b / a;
    let q = (p * p - (c / a) * 3.0) / 9.0;
    let r = (((p + p) * p * p - p * 9.0 * (c / a)) + (d / a) * 27.0) / 54.0;
    let third = p / 3.0;
    let q3 = q * q * q;
    if q3 <= r * r {
        let s = (r * r - q3).sqrt();
        let mut big = (s + r.abs()).powf(0.3333333333333333);
        if 0.0 < r {
            big *= -1.0;
        }
        let small = if RESABS < big.abs() { q / big } else { 0.0 };
        let re = (small + big) * -0.5 - third;
        let h = 3.0f64.sqrt() * 0.5;
        let im_re = (big - small) * 0.0 - h * 0.0;
        let im = (big - small) * h + 0.0;
        Ok([
            ((small + big) - third, 0.0),
            (im_re + re, im + 0.0),
            (re - im_re, 0.0 - im),
        ])
    } else {
        let s = q3.sqrt();
        let t = r / s;
        let theta = if t <= 1.0 {
            if -1.0 <= t {
                t.acos()
            } else {
                std::f64::consts::PI
            }
        } else {
            0.0
        };
        let m = q.sqrt() * -2.0;
        Ok([
            ((theta / 3.0).cos() * m - third, 0.0),
            (
                ((theta + std::f64::consts::TAU) / 3.0).cos() * m - third,
                0.0,
            ),
            (
                ((theta - std::f64::consts::TAU) / 3.0).cos() * m - third,
                0.0,
            ),
        ])
    }
}

/// The roots of `e + d x + c x² + b x³ + a x⁴`.
pub(crate) fn quartic(e: f64, d: f64, c: f64, b: f64, a: f64) -> Result<[Complex; 4]> {
    let tol = RESABS_SQUARED;
    let small = |v: f64| v.abs() <= tol && tol != v.abs();
    if tol <= e.abs() {
        if small(d) && small(b) {
            let q = quadratic(e, c, a)?;
            let r0 = root(q[0], 2)?;
            let r1 = root(q[1], 2)?;
            return Ok([r0[0], r0[1], r1[0], r1[1]]);
        }
        if tol <= a.abs() {
            let p3 = b / a;
            let p2 = c / a;
            let p1 = d / a;
            let p0 = e / a;
            let sq = p3 * p3;
            let cr = cubic(
                (p2 * 4.0 * p0 - sq * p0) - p1 * p1,
                p1 * p3 - p0 * 4.0,
                -p2,
                1.0,
            )?;
            let (y_re, y_im) = cr[0];
            let rr = root(((sq * 0.25 - p2) + y_re, y_im + 0.0), 2)?;
            let (r_re, r_im) = rr[0];
            let (first, second): (Complex, Complex);
            if RESABS <= r_im.abs() || RESABS <= r_re.abs() {
                let k = ((p3 * 4.0 * p2 - p1 * 8.0) - sq * p3) * 0.25;
                let base = (p3 * 3.0 * p3 * 0.25 - (p2 + p2)) - (r_re * r_re - r_im * r_im);
                let base_im = 0.0 - (r_re * r_im + r_re * r_im);
                let den = r_im * r_im + r_re * r_re;
                let q_re = (r_re * k + r_im * 0.0) / den;
                let q_im = (r_re * 0.0 - r_im * k) / den;
                first = (q_re + base, base_im + q_im);
                second = (base - q_re, base_im - q_im);
            } else {
                let s = root(
                    (
                        (y_re * y_re - y_im * y_im) - p0 * 4.0,
                        (y_im * y_re + y_im * y_re) - 0.0,
                    ),
                    2,
                )?;
                let v = (
                    (p3 * 3.0 * p3 * 0.25 - (p2 + p2)) + (s[0].0 * 2.0 - s[0].1 * 0.0),
                    s[0].1 * 2.0 + s[0].0 * 0.0 + 0.0,
                );
                first = v;
                second = v;
            }
            let (d_re, d_im) = root(first, 2)?[0];
            let (e_re, e_im) = root(second, 2)?[0];
            let h_re = (r_re + r_re + r_im * 0.0) * 0.25;
            let h_im = ((r_im + r_im) - r_re * 0.0) * 0.25;
            let base_re = h_re + -p3 * 0.25;
            let base_im = h_im + 0.0;
            let dd_re = (d_re + d_re + d_im * 0.0) * 0.25;
            let dd_im = ((d_im + d_im) - d_re * 0.0) * 0.25;
            let low_re = -p3 * 0.25 - h_re;
            let low_im = 0.0 - h_im;
            let ee_re = (e_re + e_re + e_im * 0.0) * 0.25;
            let ee_im = ((e_im + e_im) - e_re * 0.0) * 0.25;
            return Ok([
                (dd_re + base_re, dd_im + base_im),
                (base_re - dd_re, base_im - dd_im),
                (ee_re + low_re, ee_im + low_im),
                (low_re - ee_re, low_im - ee_im),
            ]);
        }
        let c3 = cubic(e, d, c, b)?;
        return Ok([c3[0], c3[1], c3[2], (f64::MAX, 0.0)]);
    }
    if tol <= d.abs() {
        let c3 = cubic(d, c, b, a)?;
        return Ok([c3[0], c3[1], c3[2], (0.0, 0.0)]);
    }
    if tol <= c.abs() {
        let q = quadratic(c, b, a)?;
        return Ok([q[0], q[1], (0.0, 0.0), (0.0, 0.0)]);
    }
    if tol <= b.abs() {
        return Ok([(-b / a, 0.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0)]);
    }
    if small(a) {
        return Ok([(f64::MAX, 0.0); 4]);
    }
    Ok([(0.0, 0.0); 4])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn quadratic_and_cubic_roots() {
        // x² - 3x + 2
        let q = quadratic(2.0, -3.0, 1.0).unwrap();
        assert!(close(q[0].0, 2.0) && close(q[1].0, 1.0));
        // (x-1)(x-2)(x-3) = x³ - 6x² + 11x - 6
        let c = cubic(-6.0, 11.0, -6.0, 1.0).unwrap();
        let mut r: Vec<f64> = c.iter().map(|z| z.0).collect();
        r.sort_by(f64::total_cmp);
        assert!(close(r[0], 1.0) && close(r[1], 2.0) && close(r[2], 3.0));
        // A linear "quadratic" and a constant one.
        assert_eq!(quadratic(4.0, 2.0, 0.0).unwrap()[0], (-2.0, 0.0));
        assert_eq!(quadratic(4.0, 0.0, 0.0).unwrap()[0], (f64::MAX, 0.0));
    }

    #[test]
    fn quartic_roots() {
        // (x²-1)(x²-4) = x⁴ - 5x² + 4: the biquadratic branch.
        let r = quartic(4.0, 0.0, -5.0, 0.0, 1.0).unwrap();
        let mut re: Vec<f64> = r.iter().map(|z| z.0).collect();
        re.sort_by(f64::total_cmp);
        assert!(close(re[0], -2.0) && close(re[3], 2.0));
        // (x-1)(x-2)(x-3)(x-5) = x⁴ - 11x³ + 41x² - 61x + 30
        let r = quartic(30.0, -61.0, 41.0, -11.0, 1.0).unwrap();
        let mut re: Vec<f64> = r.iter().map(|z| z.0).collect();
        re.sort_by(f64::total_cmp);
        for (got, want) in re.iter().zip([1.0, 2.0, 3.0, 5.0]) {
            assert!(close(*got, want), "{got} vs {want}");
        }
    }

    #[test]
    fn a_root_of_zero_is_an_error() {
        assert_eq!(root((0.0, 0.0), 2), Err(LawError::Hard(ZERO_ROOT_CODE)));
    }
}

/// CONIC_LINE: the parameters where a line (a point `p` and a direction `v`) meets a conic of
/// the two scalars `e` and `f`, as the four roots of its quartic.
#[allow(
    unused_parens,
    unused_assignments,
    unused_mut,
    non_snake_case,
    clippy::all
)]
pub(crate) fn conic_line(p: [f64; 3], v: [f64; 3], e: f64, f: f64) -> Result<[f64; 4]> {
    let (p0, p1, p2) = (p[0], p[1], p[2]);
    let (v0, v1, v2) = (v[0], v[1], v[2]);
    let mut dVar5: f64 = e;
    let mut dVar6: f64 = f;
    let mut dVar1: f64 = 0.0;
    let mut dVar10: f64 = 0.0;
    let mut dVar11: f64 = 0.0;
    let mut dVar12: f64 = 0.0;
    let mut dVar13: f64 = 0.0;
    let mut dVar2: f64 = 0.0;
    let mut dVar3: f64 = 0.0;
    let mut dVar7: f64 = 0.0;
    let mut dVar8: f64 = 0.0;
    let mut dVar9: f64 = 0.0;
    let mut out = [0.0f64; 4];
    dVar12 = p0 + p0;
    dVar13 = p1 + p1;
    dVar5 = 1.0 / dVar5;
    dVar2 = v0 * v0;
    dVar7 = -(dVar6 + 1.0) * dVar5 * dVar5;
    dVar3 = v1 * v1;
    dVar6 = v2 * v2;
    dVar8 = p0 * p0;
    dVar9 = p1 * p1;
    dVar10 = p2 * p2;
    dVar11 = dVar5 * dVar5;
    dVar1 = (((((-(dVar2 * v2 * dVar5) - dVar3 * v2 * dVar5)
        + dVar12 * v0 * dVar2 * dVar11
        + dVar13 * dVar2 * v1 * dVar11
        + dVar12 * v0 * dVar3 * dVar11
        + dVar13 * v1 * dVar3 * dVar11)
        - dVar2 * p2 * v2 * dVar7)
        - dVar3 * p2 * v2 * dVar7)
        - v0 * p0 * dVar6 * dVar7)
        - v1 * p1 * dVar6 * dVar7;
    dVar12 = (((((((p0 * -2.0 * p2 * v0 * dVar5 - dVar13 * p2 * v1 * dVar5)
        - dVar8 * v2 * dVar5)
        - dVar9 * v2 * dVar5)
        + dVar12 * dVar8 * v0 * dVar11
        + dVar12 * dVar9 * v0 * dVar11
        + (dVar8 + dVar8) * p1 * v1 * dVar11
        + dVar13 * dVar9 * v1 * dVar11)
        - dVar10 * p0 * v0 * dVar7)
        - dVar10 * p1 * v1 * dVar7)
        - dVar8 * p2 * v2 * dVar7)
        - dVar9 * p2 * v2 * dVar7;
    let r = quartic(
        (((dVar8 * dVar11 - (p2 + p2) * dVar5) + dVar9 * dVar11) - dVar10 * dVar7)
            * (dVar9 + dVar8),
        dVar12 + dVar12,
        (((((((((p2 * -2.0 * dVar2 * dVar5 - (p2 + p2) * dVar3 * dVar5)
            - p0 * 4.0 * v0 * v2 * dVar5)
            - p1 * 4.0 * v1 * v2 * dVar5)
            + dVar8 * 6.0 * dVar2 * dVar11
            + (dVar9 + dVar9) * dVar2 * dVar11
            + p0 * 8.0 * p1 * v0 * v1 * dVar11
            + (dVar8 + dVar8) * dVar3 * dVar11
            + dVar9 * 6.0 * dVar3 * dVar11)
            - dVar2 * dVar10 * dVar7)
            - dVar3 * dVar10 * dVar7)
            - p0 * 4.0 * p2 * v0 * v2 * dVar7)
            - p1 * 4.0 * p2 * v1 * v2 * dVar7)
            - dVar6 * dVar8 * dVar7)
            - dVar6 * dVar9 * dVar7,
        dVar1 + dVar1,
        ((dVar3 * dVar11 + dVar2 * dVar11) - dVar6 * dVar7) * (dVar3 + dVar2),
    )?;
    out[0] = r[0].0;
    out[1] = r[1].0;
    out[2] = r[2].0;
    out[3] = r[3].0;
    Ok(out)
}
