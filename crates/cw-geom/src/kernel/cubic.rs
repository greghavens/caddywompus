//! The kernel's cubic solver.

use super::cvec::RESNOR;

/// The real roots of `x³ + a·x² + b·x + c = 0`, as the kernel finds them: three roots (some
/// possibly repeated) when the discriminant does not clearly favour one, otherwise one. Returns
/// how many entries of `roots` were set.
pub(crate) fn solve_cubic(roots: &mut [f64; 3], a: f64, b: f64, c: f64) -> usize {
    let shift = a / 3.0;
    let q = (a * a - b * 3.0) / 9.0;
    let q3 = q * q * q;
    let r = (((a + a) * a * a - a * 9.0 * b) + c * 27.0) / 54.0;
    let r2 = r * r;
    let disc = r2 - q3;
    let tol = (RESNOR * r2).abs();
    // A NaN discriminant or tolerance takes the three-root branch.
    if tol.partial_cmp(&disc.abs()) != Some(std::cmp::Ordering::Less) || r2 <= q3 {
        let sq = q.sqrt();
        let theta = if tol < disc.abs() {
            let ratio = r / (sq * q);
            let ang = if ratio <= 1.0 {
                if -1.0 <= ratio {
                    cw_math::libm::acos(ratio)
                } else {
                    std::f64::consts::PI
                }
            } else {
                0.0
            };
            ang / 3.0
        } else if r <= 0.0 {
            std::f64::consts::PI
        } else {
            0.0
        };
        let mut third = 0.0;
        let s = cw_math::libm::sin(theta);
        let co = cw_math::libm::cos(theta);
        let m = sq * -2.0;
        let first = m * co - shift;
        roots[0] = first;
        if 1e-6 < s.abs() || first == 0.0 {
            third = (s * 0.8660254037844386 + co * -0.5) * m - shift;
            roots[1] = (co * -0.5 - s * 0.8660254037844386) * m - shift;
        } else {
            let p = first + a;
            let d = p * p - (-c / first) * 4.0;
            let mut sd = 0.0;
            if 0.0 < d {
                sd = d.sqrt();
            }
            let second = if p <= 0.0 {
                (sd - p) * 0.5
            } else {
                (sd + p) * -0.5
            };
            roots[1] = second;
            if second != 0.0 {
                third = (-c / first) / second;
            }
        }
        roots[2] = third;
        3
    } else {
        let mut w = (disc.sqrt() + r.abs()).ln();
        w = (w / 3.0).exp();
        let mut v = 0.0;
        if 0.0 < r {
            w = -w;
        }
        if w != 0.0 {
            v = q / w;
        }
        roots[0] = (v + w) - shift;
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-12
    }

    #[test]
    fn three_distinct_roots() {
        // (x − 1)(x − 2)(x − 3) = x³ − 6x² + 11x − 6.
        let mut r = [0.0; 3];
        assert_eq!(solve_cubic(&mut r, -6.0, 11.0, -6.0), 3);
        let mut s = r;
        s.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!(close(s[0], 1.0) && close(s[1], 2.0) && close(s[2], 3.0));
    }

    #[test]
    fn one_real_root() {
        // x³ + x − 2 = (x − 1)(x² + x + 2).
        let mut r = [0.0; 3];
        assert_eq!(solve_cubic(&mut r, 0.0, 1.0, -2.0), 1);
        assert!(close(r[0], 1.0));
    }
}
