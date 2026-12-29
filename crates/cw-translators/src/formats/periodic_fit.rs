//! A closed spline through fit points, built as the reference reader's solid-modeling
//! host builds a periodic spline stored by its fit points.
//!
//! **Interpolation.** Neighbouring points closer than the modeler's absolute resolution
//! (1e-6) are merged, the earlier kept. The points get parameters by chord length, square
//! roots of chord lengths (scaled back to the total chord length) or uniformly. The knots
//! are those parameters, extended at each end by the degree, periodically. The control
//! points solve the interpolation of every point but the last (which closes the loop) with
//! the first `degree` control points repeated at the end; the system is solved by LU
//! factorization with partial pivoting, and a singular one fails the fit.
//!
//! **Clamping.** Each end of the domain is then inserted as a knot `degree` times, the
//! start working back from the end of the reversed curve, so the curve keeps its control
//! points and its knots become clamped.
//!
//! **Reading it back.** The modeler copies the curve whole only when its parameter range is
//! longer than the range less the modeler's normal resolution (1e-10); on a range so long
//! that subtracting the resolution changes nothing, it splits the curve at its ends, which
//! moves the last control point onto the first.

type V3 = [f64; 3];

/// The modeler's absolute resolution.
const RESABS: f64 = 1e-6;
/// The modeler's normal resolution.
const RESNOR: f64 = 1e-10;

/// How fit points are given their parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Spacing {
    Chord,
    SquareRootChord,
    Uniform,
}

fn distance(a: V3, b: V3) -> f64 {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    ((dy * dy + dx * dx) + dz * dz).sqrt()
}

/// `points` with each one closer than the absolute resolution to the one kept before it
/// dropped.
fn merged(points: &[V3]) -> Vec<V3> {
    let mut p = points.to_vec();
    let mut i = 0;
    while i + 1 < p.len() {
        if distance(p[i], p[i + 1]) < RESABS {
            p.remove(i + 1);
        } else {
            i += 1;
        }
    }
    p
}

fn parameters(points: &[V3], spacing: Spacing) -> Vec<f64> {
    if spacing == Spacing::Uniform {
        return (0..points.len()).map(|i| i as f64).collect();
    }
    let mut out = vec![0.0];
    let mut total = 0.0;
    for i in 1..points.len() {
        let d = distance(points[i - 1], points[i]);
        total += d;
        let step = if spacing == Spacing::SquareRootChord {
            d.sqrt()
        } else {
            d
        };
        out.push(step + out[i - 1]);
    }
    if spacing == Spacing::SquareRootChord {
        let last = out[out.len() - 1];
        for v in out.iter_mut().skip(1) {
            *v *= total / last;
        }
    }
    out
}

/// The parameters `u` extended by `p` knots at each end, periodically.
fn periodic_knots(u: &[f64], p: usize) -> Vec<f64> {
    let n = u.len();
    let mut k = vec![0.0; n + 2 * p];
    k[p..p + n].copy_from_slice(u);
    for m in 0..p {
        k[p - 1 - m] = k[p - m] - (k[n - 1 + p - m] - k[n - 2 + p - m]);
    }
    for j in 0..p {
        k[p + n + j] = (k[p + 1 + j] - k[p + j]) + k[p + n - 1 + j];
    }
    k
}

/// The `ncp` basis functions of degree `p` on `k` at `u`.
fn basis_row(k: &[f64], p: usize, u: f64, ncp: usize) -> Vec<f64> {
    let mut span = ncp - 1;
    for i in p..ncp {
        if k[i] <= u && u < k[i + 1] {
            span = i;
        }
    }
    let mut n = vec![1.0];
    for r in 1..=p {
        let mut next = vec![0.0; r + 1];
        for (j, slot) in next.iter_mut().enumerate() {
            let idx = span + j - r;
            let left = (j >= 1).then(|| n[j - 1] * ((u - k[idx]) / (k[idx + r] - k[idx])));
            let right =
                (j < r).then(|| n[j] * (1.0 - (u - k[idx + 1]) / (k[idx + 1 + r] - k[idx + 1])));
            *slot = match (left, right) {
                (Some(a), Some(b)) => a + b,
                (Some(a), None) | (None, Some(a)) => a,
                (None, None) => 0.0,
            };
        }
        n = next;
    }
    let mut row = vec![0.0; ncp];
    row[span - p..=span].copy_from_slice(&n);
    row
}

/// `a x = b` solved by LU factorization with partial pivoting, each column of `b` in turn,
/// or `None` when `a` is singular.
fn solve(mut a: Vec<Vec<f64>>, mut b: Vec<V3>) -> Option<Vec<V3>> {
    const SAFE_MIN: f64 = f64::MIN_POSITIVE;
    let n = a.len();
    let mut pivots = Vec::with_capacity(n);
    for j in 0..n {
        let mut pmax = j;
        let mut m = a[j][j].abs();
        for (i, row) in a.iter().enumerate().skip(j + 1) {
            if row[j].abs() > m {
                m = row[j].abs();
                pmax = i;
            }
        }
        pivots.push(pmax);
        if a[pmax][j] == 0.0 {
            return None;
        }
        a.swap(j, pmax);
        if j + 1 < n {
            if a[j][j].abs() >= SAFE_MIN {
                let r = 1.0 / a[j][j];
                for row in a.iter_mut().skip(j + 1) {
                    row[j] *= r;
                }
            } else {
                for i in j + 1..n {
                    a[i][j] /= a[j][j];
                }
            }
        }
        for jj in j + 1..n {
            if a[j][jj] != 0.0 {
                let t = -a[j][jj];
                for row in a.iter_mut().skip(j + 1) {
                    row[jj] += row[j] * t;
                }
            }
        }
    }
    for (j, &p) in pivots.iter().enumerate() {
        b.swap(j, p);
    }
    for c in 0..3 {
        for k in 0..n {
            if b[k][c] != 0.0 {
                for i in k + 1..n {
                    b[i][c] -= b[k][c] * a[i][k];
                }
            }
        }
        for k in (0..n).rev() {
            if b[k][c] != 0.0 {
                b[k][c] /= a[k][k];
                for i in 0..k {
                    b[i][c] -= b[k][c] * a[i][k];
                }
            }
        }
    }
    Some(b)
}

/// The knot at `at` in `knots` inserted `p` times, the points `points[at - p - 1..at]`
/// blended in place as the insertion moves along.
fn clamp_at(knots: &[f64], points: &mut [V3], at: usize, p: usize) {
    let u = knots[at];
    // t[j + p] is the knot at `at + j`, j from -p; b[j + 1] the point at `at - p + j`, j from -1.
    let mut t: Vec<f64> = knots[at - p..at + p].to_vec();
    let mut b: Vec<V3> = points[at - p - 1..at].to_vec();
    for _ in 0..p {
        for i in (0..p).rev() {
            let a = (u - t[i]) / (t[i + p] - t[i]);
            let (x, y) = (b[i], b[i + 1]);
            b[i + 1] = [
                (1.0 - a) * x[0] + a * y[0],
                (1.0 - a) * x[1] + a * y[1],
                (1.0 - a) * x[2] + a * y[2],
            ];
            t[i + p] = t[i + p - 1];
        }
        t[p] = u;
    }
    points[at - p - 1..at].copy_from_slice(&b);
}

/// The clamped knots and control points of the closed degree-`p` spline through `points`
/// (the last closing the loop), or `None` when the modeler's fit fails.
pub(crate) fn interpolate(
    points: &[V3],
    p: usize,
    spacing: Spacing,
) -> Option<(Vec<f64>, Vec<V3>)> {
    let q = merged(points);
    let n = q.len();
    if n < 2 || p == 0 {
        return None;
    }
    let u = parameters(&q, spacing);
    let k = periodic_knots(&u, p);
    let ncp = k.len() - (p + 1);
    let mut a = Vec::with_capacity(ncp);
    let mut b = Vec::with_capacity(ncp);
    for i in 0..n - 1 {
        a.push(basis_row(&k, p, u[i], ncp));
        b.push(q[i]);
    }
    for r in n - 1..ncp {
        let mut row = vec![0.0; ncp];
        row[r - (n - 1)] = 1.0;
        row[r] = -1.0;
        a.push(row);
        b.push([0.0; 3]);
    }
    let mut poles = solve(a, b)?;
    let (u0, u1) = (k[p], k[k.len() - 1 - p]);
    let mut reversed: Vec<V3> = poles.iter().rev().copied().collect();
    let rk: Vec<f64> = k.iter().rev().copied().collect();
    let at = rk.iter().position(|&x| x == u0)?;
    clamp_at(&rk, &mut reversed, at, p);
    poles = reversed.into_iter().rev().collect();
    let at = k.iter().position(|&x| x == u1)?;
    clamp_at(&k, &mut poles, at, p);
    let mut knots = vec![u0; p + 1];
    knots.extend(k.iter().copied().filter(|&x| u0 < x && x < u1));
    knots.extend(std::iter::repeat_n(u1, p + 1));
    let range = knots[knots.len() - 1] - knots[0];
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    let whole = range - RESNOR < range;
    if !whole {
        let first = poles[0];
        let last = poles.len() - 1;
        poles[last] = first;
    }
    Some((knots, poles))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Closed fits the modeler made, recorded by calling its own curve fit and reading the
    /// curve back as the reader's host does: each line the parameterization asked for (0
    /// chord, 1 square-root chord, any other uniform), the points, then the knots and the
    /// control points, each value as 64 hexadecimal bits.
    const VECTORS: &str = include_str!("periodic_fit_vectors.txt");

    fn bits(t: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(t, 16).unwrap())
    }

    fn spacing(kp: i32) -> Spacing {
        match kp {
            0 => Spacing::Chord,
            1 => Spacing::SquareRootChord,
            _ => Spacing::Uniform,
        }
    }

    #[test]
    fn recorded_fits_come_out_as_the_modeler_made_them() {
        let mut bad = Vec::new();
        let mut moved = 0;
        for (i, line) in VECTORS.lines().enumerate() {
            let t: Vec<&str> = line.split(' ').collect();
            let kp: i32 = t[1].parse().unwrap();
            let n: usize = t[2].parse().unwrap();
            let points: Vec<V3> = t[3..3 + 3 * n]
                .chunks(3)
                .map(|c| [bits(c[0]), bits(c[1]), bits(c[2])])
                .collect();
            let mut at = 3 + 3 * n;
            assert_eq!(t[at], "K");
            let nk: usize = t[at + 1].parse().unwrap();
            let knots: Vec<f64> = t[at + 2..at + 2 + nk].iter().map(|v| bits(v)).collect();
            at += 2 + nk;
            assert_eq!(t[at], "P");
            let np: usize = t[at + 1].parse().unwrap();
            let poles: Vec<V3> = t[at + 2..at + 2 + 3 * np]
                .chunks(3)
                .map(|c| [bits(c[0]), bits(c[1]), bits(c[2])])
                .collect();
            if poles[np - 1] == poles[0] && poles[np - 2] != poles[0] {
                moved += 1;
            }
            let got = interpolate(&points, 3, spacing(kp));
            let same = got.as_ref().is_some_and(|(k, p)| {
                k.iter()
                    .map(|x| x.to_bits())
                    .eq(knots.iter().map(|x| x.to_bits()))
                    && p.iter()
                        .flatten()
                        .map(|x| x.to_bits())
                        .eq(poles.iter().flatten().map(|x| x.to_bits()))
            });
            if !same {
                bad.push(i);
            }
        }
        assert!(bad.is_empty(), "{bad:?}");
        assert!(
            moved >= 30,
            "{moved} fits with the last control point moved"
        );
    }

    #[test]
    fn a_range_too_long_to_lose_the_resolution_moves_the_last_control_point_onto_the_first() {
        // A square, scaled so its chord range is about 4e6, then about 4.
        let square = |s: f64| {
            [
                [s, 0.0, 0.0],
                [0.0, s, 0.0],
                [-s, 0.0, 0.0],
                [0.0, -s, 0.0],
                [s, 0.0, 0.0],
            ]
        };
        let (k, p) = interpolate(&square(1e6), 3, Spacing::Chord).unwrap();
        let range = k[k.len() - 1] - k[0];
        assert_eq!(range - RESNOR, range);
        assert_eq!(p[p.len() - 1], p[0]);
        let (k, p) = interpolate(&square(1.0), 3, Spacing::Chord).unwrap();
        let range = k[k.len() - 1] - k[0];
        assert!(range - RESNOR < range);
        assert_ne!(p[p.len() - 1], p[0]);
    }

    #[test]
    fn points_merged_to_one_fail_the_fit() {
        let p = [1.0, 2.0, 3.0];
        let near = [1.0 + 1e-7, 2.0, 3.0];
        assert!(interpolate(&[p, near, p], 3, Spacing::Chord).is_none());
    }
}
