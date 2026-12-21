//! Root finding and the candidate filter shared by every intersection.
//!
//! Each intersection first proposes candidate parameters from the unbounded geometry (the real
//! roots of a polynomial along a line, or the angles where a conic meets a plane) together with
//! the critical points between them (where two roots merge at a tangency). Every candidate is
//! then checked against the real, bounded geometry with a distance test, and runs of accepted
//! candidates that are not separated by a gap (the geometry stays within tolerance between
//! them) are merged into one tangent point.

use crate::conventions::INTERSECTION_TOLERANCE;
use crate::intersect::hits::Hits;

/// A candidate parameter; `critical` marks an extremum of the defining function.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Cand {
    pub t: f64,
    pub critical: bool,
}

/// Candidate list (roots and critical points of a polynomial of degree at most 4).
pub(crate) type Cands = Hits<Cand, 8>;

/// Accepted parameters.
pub(crate) type Params = Hits<f64, 4>;

/// Horner evaluation of `Σ c[i]·x^i`.
#[inline]
pub(crate) fn horner(c: &[f64], x: f64) -> f64 {
    c.iter().rev().fold(0.0, |acc, &ci| acc * x + ci)
}

/// Pushes the real roots of `c0 + c1·x + c2·x²` (numerically stable form) and the vertex.
pub(crate) fn quadratic_candidates(c0: f64, c1: f64, c2: f64, out: &mut Cands) {
    if c2 == 0.0 {
        if c1 != 0.0 {
            out.push(Cand {
                t: -c0 / c1,
                critical: false,
            });
        }
        return;
    }
    let vertex = -c1 / (2.0 * c2);
    out.push(Cand {
        t: vertex,
        critical: true,
    });
    let disc = c1 * c1 - 4.0 * c2 * c0;
    if disc < 0.0 || !disc.is_finite() {
        return;
    }
    let q = -0.5 * (c1 + disc.sqrt().copysign(c1));
    let r1 = q / c2;
    out.push(Cand {
        t: r1,
        critical: false,
    });
    if q != 0.0 {
        out.push(Cand {
            t: c0 / q,
            critical: false,
        });
    }
}

/// Bisects a sign change of `c` on `[a, b]` to full precision.
fn bisect(c: &[f64], mut a: f64, mut b: f64) -> f64 {
    let mut fa = horner(c, a);
    for _ in 0..2200 {
        let m = 0.5 * (a + b);
        if m == a || m == b {
            break;
        }
        let fm = horner(c, m);
        if fm == 0.0 {
            return m;
        }
        if (fm < 0.0) == (fa < 0.0) {
            a = m;
            fa = fm;
        } else {
            b = m;
        }
    }
    0.5 * (a + b)
}

/// Real roots of `Σ c[i]·x^i` (degree `c.len() − 1`, at most 4) in `[lo, hi]`, ascending,
/// found by isolating monotone pieces between the roots of the derivative.
pub(crate) fn real_roots(c: &[f64], lo: f64, hi: f64) -> Params {
    let mut out = Params::new();
    let deg = c.len() - 1;
    if deg == 0 {
        return out;
    }
    if deg == 1 {
        if c[1] != 0.0 {
            let x = -c[0] / c[1];
            if lo <= x && x <= hi {
                out.push(x);
            }
        }
        return out;
    }
    let mut d = [0.0; 4];
    for i in 1..=deg {
        d[i - 1] = c[i] * i as f64;
    }
    let crit = real_roots(&d[..deg], lo, hi);
    let mut prev = lo;
    let mut f_prev = horner(c, lo);
    if f_prev == 0.0 {
        out.push(lo);
    }
    for &x in crit.iter().chain(std::iter::once(&hi)) {
        let fx = horner(c, x);
        if fx == 0.0 {
            if out.last() != Some(&x) {
                out.push(x);
            }
        } else if f_prev != 0.0 && (fx < 0.0) != (f_prev < 0.0) {
            out.push(bisect(c, prev, x));
        }
        prev = x;
        f_prev = fx;
    }
    out
}

/// Pushes the real roots and the critical points of a polynomial of degree 3 or 4 with a
/// non-zero leading coefficient, searching inside the Cauchy bound.
pub(crate) fn polynomial_candidates(c: &[f64], out: &mut Cands) {
    let n = c.len() - 1;
    let lead = c[n];
    let bound = 1.0 + c[..n].iter().map(|x| (x / lead).abs()).fold(0.0, f64::max);
    for &t in real_roots(c, -bound, bound).iter() {
        out.push(Cand { t, critical: false });
    }
    let mut d = [0.0; 4];
    for i in 1..=n {
        d[i - 1] = c[i] * i as f64;
    }
    for &t in real_roots(&d[..n], -bound, bound).iter() {
        out.push(Cand { t, critical: true });
    }
}

/// Sorts the candidates and keeps those where `dist(t) <= tolerance`; consecutive accepted
/// candidates with `dist` within tolerance at their midpoint are merged (preferring a critical
/// point, otherwise the nearer candidate).
pub(crate) fn accept(cands: &mut Cands, dist: impl Fn(f64) -> f64) -> Params {
    let tol = INTERSECTION_TOLERANCE;
    let list = cands.as_mut_slice();
    list.sort_by(|a, b| a.t.total_cmp(&b.t));
    let mut out = Params::new();
    let mut group: Option<(Cand, f64, f64)> = None; // (representative, its distance, last t)
    for &c in list.iter() {
        if !c.t.is_finite() {
            continue;
        }
        let d = dist(c.t);
        if d.is_nan() || d > tol {
            continue;
        }
        match group {
            Some((rep, rd, last)) if dist(0.5 * (last + c.t)) <= tol => {
                let better = (c.critical && !rep.critical)
                    || (c.critical == rep.critical && d < rd);
                group = Some(if better { (c, d, c.t) } else { (rep, rd, c.t) });
            }
            Some((rep, _, _)) => {
                out.push(rep.t);
                group = Some((c, d, c.t));
            }
            None => group = Some((c, d, c.t)),
        }
    }
    if let Some((rep, _, _)) = group {
        out.push(rep.t);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roots() {
        // (x − 1)(x − 2)(x + 3)(x − 0.5)
        let r = real_roots(&expand(&[1.0, 2.0, -3.0, 0.5]), -10.0, 10.0);
        assert_eq!(r.len(), 4);
        for (got, want) in r.iter().zip([-3.0, 0.5, 1.0, 2.0]) {
            assert!((got - want).abs() < 1e-13, "{got} {want}");
        }
        // Double root: (x − 1)² has no sign change; the critical point finds it.
        let mut cands = Cands::new();
        polynomial_candidates(&expand(&[1.0, 1.0, 4.0]), &mut cands);
        let p = accept(&mut cands, |t| horner(&expand(&[1.0, 1.0, 4.0]), t).abs());
        assert_eq!(p.as_slice().len(), 2);
        assert!((p[0] - 1.0).abs() < 1e-12 && (p[1] - 4.0).abs() < 1e-12);
    }

    #[test]
    fn quadratic() {
        let mut c = Cands::new();
        quadratic_candidates(2.0, -3.0, 1.0, &mut c);
        let p = accept(&mut c, |t| (t * t - 3.0 * t + 2.0).abs());
        assert_eq!(p.as_slice(), &[1.0, 2.0]);
        let mut c = Cands::new();
        // Nearly tangent: roots 1 ± 1e-6 are merged into the vertex.
        quadratic_candidates(1.0 - 1e-12, -2.0, 1.0, &mut c);
        let p = accept(&mut c, |t| ((t - 1.0) * (t - 1.0) - 1e-12).abs());
        assert_eq!(p.as_slice(), &[1.0]);
    }

    /// Monic polynomial with the given roots, ascending coefficients.
    fn expand(roots: &[f64]) -> Vec<f64> {
        let mut c = vec![1.0];
        for &r in roots {
            let mut next = vec![0.0; c.len() + 1];
            for (i, &ci) in c.iter().enumerate() {
                next[i + 1] += ci;
                next[i] -= r * ci;
            }
            c = next;
        }
        c
    }
}
