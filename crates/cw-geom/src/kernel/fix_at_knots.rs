//! The modeler's repair of a spline at its knots: the spline is cut where it turns a
//! corner, at a cusp, or where its tangent vanishes, and the pieces are tidied.
//!
//! The steps, in the modeler's order:
//!
//! 1. **Seam.** A spline that closes on itself (its ends within the absolute tolerance
//!    `1e-6`) and whose end tangents are both nonzero but not the same direction
//!    ([`direction_breaks`]) has its seam smoothed when it can be ([`smoothing`] with the
//!    first point as the corner, the point before the last and the second point as its
//!    neighbours).
//! 2. **Breaks.** Every inner distinct knot repeated at least `degree` times is looked at on
//!    the original spline: a zero tangent on either side (within `1e-6`) breaks it there,
//!    and so does a change of direction.
//! 3. **Smoothing.** Unless the spline is of degree 1, each change of direction is smoothed
//!    away when the corner point lies within `1e-6` of the line through its two neighbours:
//!    both neighbours are moved by the corner's offset from that line, and the spline is not
//!    cut there.
//! 4. **Cuts.** The spline is cut at the remaining breaks, each piece clamped at its ends.
//!    A piece whose control points all lie within `1e-6` of its first is dropped.
//! 5. **Ends.** At each end of a piece, a run of control points within `(i + 1) · 5e-6` of
//!    the end point (the `i`-th after it) is spread out along the direction to the first
//!    point beyond the run, `5e-6` apart. The point at index `degree − 1` is put on the
//!    line through the next two points when the direction to them is the same as the
//!    direction from the end ([`same_direction`] within `1e-6`).
//!
//! A spline with no breaks is kept as it is (unless its seam was smoothed).

use super::knot_removal::SplineData;

/// The modeler's absolute tolerance.
const RESABS: f64 = 1e-6;

/// The modeler's normal tolerance.
const RESNOR: f64 = 1e-10;

/// The knot tolerance below which two knots are the same knot.
const KNOT_TOLERANCE: f64 = 1e-10;

/// What the repair made of a spline.
#[derive(Clone, Debug, PartialEq)]
pub enum FixAtKnots {
    /// The spline is kept as it is.
    Unchanged,
    /// The spline is replaced by these pieces, in order (one when only its seam changed;
    /// none when every piece was degenerate).
    Pieces(Vec<SplineData>),
    /// A piece needed the end repair that removes control points, which is not ported.
    Unsupported,
}

type V = [f64; 3];

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn is_zero(v: V, t: f64) -> bool {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2] <= t * t
}

/// Whether `q` lies within `t` of `a`: each coordinate first, then the distance.
fn within(a: V, q: V, t: f64) -> bool {
    let dx = a[0] - q[0];
    let dy = a[1] - q[1];
    let dz = a[2] - q[2];
    !(t < dx
        || dx < -t
        || t < dy
        || dy < -t
        || t < dz
        || dz < -t
        || t * t < dy * dy + dx * dx + dz * dz)
}

/// The first derivative of the spline at the knot `u`, from the left (`side < 0`) or the
/// right, in homogeneous form and divided back by the weight.
fn deriv(s: &SplineData, u: f64, side: i32) -> V {
    let p = s.degree;
    let n = s.points.len();
    let knots = &s.knots;
    let k = if side > 0 {
        (p..n).rev().find(|&i| knots[i] <= u).unwrap_or(p)
    } else {
        (p..n).find(|&i| knots[i + 1] >= u).unwrap_or(n - 1)
    };
    let w = |i: usize| s.weights.as_ref().map_or(1.0, |w| w[i]);
    let h: Vec<[f64; 4]> = (0..n)
        .map(|i| {
            let pt = s.points[i];
            [pt[0] * w(i), pt[1] * w(i), pt[2] * w(i), w(i)]
        })
        .collect();
    let mut cp: Vec<[f64; 4]> = (k - p..=k).map(|i| h[i]).collect();
    for r in 1..=p {
        for i in (r..=p).rev() {
            let ii = k - p + i;
            let a = (u - knots[ii]) / (knots[ii + p + 1 - r] - knots[ii]);
            for j in 0..4 {
                cp[i][j] = (1.0 - a) * cp[i - 1][j] + a * cp[i][j];
            }
        }
    }
    let point = cp[p];
    let mut q: Vec<[f64; 4]> = (k - p + 1..=k)
        .map(|i| {
            let d = knots[i + p] - knots[i];
            let mut v = [0.0; 4];
            for j in 0..4 {
                v[j] = p as f64 * (h[i][j] - h[i - 1][j]) / d;
            }
            v
        })
        .collect();
    let d = if p == 1 {
        q[0]
    } else {
        for r in 1..p {
            for i in (r..p).rev() {
                let ii = k - p + 1 + i;
                let a = (u - knots[ii]) / (knots[ii + p - r] - knots[ii]);
                for j in 0..4 {
                    q[i][j] = (1.0 - a) * q[i - 1][j] + a * q[i][j];
                }
            }
        }
        q[p - 1]
    };
    let wv = point[3];
    let wd = d[3];
    [
        (d[0] - wd * point[0] / wv) / wv,
        (d[1] - wd * point[1] / wv) / wv,
        (d[2] - wd * point[2] / wv) / wv,
    ]
}

/// Whether the nonzero directions `a` and `b` break: not the same direction within
/// `100 · 1e-10`. (The modeler's test also breaks when exactly one is zero; both callers
/// here test for zero first.)
pub fn direction_breaks(a: V, b: V) -> bool {
    let x = b[2] * a[1] - b[1] * a[2];
    let y = b[0] * a[2] - a[0] * b[2];
    let z = a[0] * b[1] - b[0] * a[1];
    let la = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    let lb = b[0] * b[0] + b[1] * b[1] + b[2] * b[2];
    let t = 100.0 * RESNOR;
    !(y * y + x * x + z * z <= t * t * la * lb && 0.0 <= a[0] * b[0] + b[1] * a[1] + a[2] * b[2])
}

fn normalise(v: V) -> Option<V> {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    #[allow(clippy::float_cmp)]
    if l == 0.0 {
        return None;
    }
    Some([v[0] / l, v[1] / l, v[2] / l])
}

/// The offset that moves the neighbours `b` and `c` so the line through them passes
/// through the corner `a`, when it is within `1e-6`.
pub fn smoothing(a: V, b: V, c: V) -> Option<V> {
    let e = normalise(sub(c, b))?;
    let m = [
        (c[0] + b[0]) * 0.5,
        (c[1] + b[1]) * 0.5,
        (c[2] + b[2]) * 0.5,
    ];
    let d = (m[1] - a[1]) * e[1] + (m[0] - a[0]) * e[0] + (m[2] - a[2]) * e[2];
    let v = [
        (a[0] - m[0]) + d * e[0],
        (a[1] - m[1]) + d * e[1],
        (a[2] - m[2]) + d * e[2],
    ];
    (v[1] * v[1] + v[0] * v[0] + v[2] * v[2] <= RESABS * RESABS).then_some(v)
}

fn shift(q: &mut V, v: V) {
    q[0] += v[0];
    q[1] += v[1];
    q[2] += v[2];
}

/// Whether `u` and `v` run the same way within the relative tolerance `t`.
pub fn same_direction(u: V, v: V, t: f64) -> bool {
    let d = v[0] * u[0] + u[1] * v[1] + u[2] * v[2];
    let a = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
    let b = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if d < 0.0 || d * d < a * 0.999 * b {
        return false;
    }
    let c = [
        u[1] * v[2] - u[2] * v[1],
        v[0] * u[2] - u[0] * v[2],
        u[0] * v[1] - v[0] * u[1],
    ];
    c[0] * c[0] + c[1] * c[1] + c[2] * c[2] <= t * t * a * b
}

/// The foot of `x` on the line from `a` through `b`; `a` when the two coincide.
fn project(a: V, b: V, x: V) -> V {
    if within(a, b, RESABS) {
        return a;
    }
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    let l = (dx * dx + dy * dy + dz * dz).sqrt();
    let d = [dx / l, dy / l, dz / l];
    let t = (x[1] - a[1]) * d[1] + (x[0] - a[0]) * d[0] + (x[2] - a[2]) * d[2];
    [t * d[0] + a[0], t * d[1] + a[1], t * d[2] + a[2]]
}

/// The end repair of one end: the points spread out from the first. `None` when the run
/// reaches the degree (the unported removal).
fn spread(points: &mut [V], p: usize) -> Option<()> {
    let tol = RESABS * 5.0;
    let a = points[0];
    let mut k = 0usize;
    let mut beyond = None;
    for (i, &q) in points.iter().enumerate().skip(1) {
        let t = (k as f64 + 1.0) * tol;
        if !within(a, q, t) {
            beyond = Some(i);
            break;
        }
        k += 1;
    }
    let Some(f) = beyond else {
        return Some(());
    };
    if k == 0 {
        return Some(());
    }
    if k + 1 > p {
        return None;
    }
    let e = normalise(sub(points[f], a))?;
    for i in 1..=k {
        let fi = i as f64;
        let mut x = [
            fi * e[0] * tol + a[0],
            fi * e[1] * tol + a[1],
            fi * e[2] * tol + a[2],
        ];
        if i + 1 == p && p + 1 < points.len() {
            let pa = points[p];
            let pb = points[p + 1];
            if same_direction(sub(pa, a), sub(pb, pa), 1e-6) {
                x = project(pa, pb, x);
            }
        }
        points[i] = x;
    }
    Some(())
}

/// The modeler's repair of the spline `s` at its knots (see the module documentation).
#[must_use]
pub fn fix_at_knots(s: &SplineData) -> FixAtKnots {
    let p = s.degree;
    let n = s.points.len();
    if p == 0 || n < 2 || s.knots.len() != n + p + 1 {
        return FixAtKnots::Unchanged;
    }
    let mut points = s.points.clone();
    let mut seam = false;
    if within(points[n - 1], points[0], RESABS) {
        let a = deriv(s, s.knots[p], 1);
        let b = deriv(s, s.knots[n], -1);
        if !is_zero(a, RESABS)
            && !is_zero(b, RESABS)
            && direction_breaks(b, a)
            && let Some(v) = smoothing(points[0], points[n - 2], points[1])
        {
            shift(&mut points[n - 2], v);
            shift(&mut points[1], v);
            seam = true;
        }
    }
    // Breaks, on the original spline.
    let knots = &s.knots;
    let mut breaks: Vec<(f64, bool)> = Vec::new();
    let mut last = f64::NAN;
    for &u in &knots[p + 1..n] {
        #[allow(clippy::float_cmp)]
        if u == last {
            continue;
        }
        last = u;
        #[allow(clippy::float_cmp)]
        let m = knots.iter().filter(|&&x| x == u).count();
        if m < p {
            continue;
        }
        let l = deriv(s, u, -1);
        let r = deriv(s, u, 1);
        if is_zero(l, RESABS) || is_zero(r, RESABS) {
            breaks.push((u, false));
        } else if direction_breaks(l, r) {
            breaks.push((u, true));
        }
    }
    if breaks.is_empty() {
        if seam {
            return FixAtKnots::Pieces(vec![SplineData {
                points,
                ..s.clone()
            }]);
        }
        return FixAtKnots::Unchanged;
    }
    // The control point a knot holds: the last whose knot `knots[i + p]` is not past it.
    let holder = |u: f64| {
        (0..n)
            .rev()
            .find(|&i| knots[i + p] - u < KNOT_TOLERANCE)
            .unwrap_or(0)
    };
    let mut cuts = Vec::new();
    for (u, turn) in breaks {
        let j = holder(u);
        if turn
            && p != 1
            && j > 0
            && j + 1 < n
            && let Some(v) = smoothing(points[j], points[j - 1], points[j + 1])
        {
            shift(&mut points[j - 1], v);
            shift(&mut points[j + 1], v);
            continue;
        }
        cuts.push(j);
    }
    let mut pieces = Vec::new();
    let mut start = 0usize;
    for j in cuts.into_iter().chain(std::iter::once(n - 1)) {
        let mut pts = points[start..=j].to_vec();
        let a = pts[0];
        if pts.iter().skip(1).all(|&q| within(a, q, RESABS)) {
            start = j;
            continue;
        }
        if spread(&mut pts, p).is_none() {
            return FixAtKnots::Unsupported;
        }
        pts.reverse();
        if spread(&mut pts, p).is_none() {
            return FixAtKnots::Unsupported;
        }
        pts.reverse();
        let mut piece_knots = Vec::with_capacity(pts.len() + p + 1);
        piece_knots.push(knots[start + p]);
        piece_knots.extend_from_slice(&knots[start + 1..j + p + 1]);
        piece_knots.push(knots[j + p]);
        pieces.push(SplineData {
            degree: p,
            knots: piece_knots,
            points: pts,
            weights: s.weights.as_ref().map(|w| w[start..=j].to_vec()),
        });
        start = j;
    }
    FixAtKnots::Pieces(pieces)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    fn same(a: &SplineData, b: &SplineData) -> bool {
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
        a.degree == b.degree
            && bits(&a.knots) == bits(&b.knots)
            && a.points.len() == b.points.len()
            && a.points
                .iter()
                .zip(&b.points)
                .all(|(p, q)| bits(p) == bits(q))
            && a.weights.as_deref().map(bits) == b.weights.as_deref().map(bits)
    }

    /// Splines the modeler's own repair was run on: random splines, corners, cusps, runs of
    /// coincident control points, collapsed segments and closed seams, each with the pieces the
    /// modeler returned (none when it changed nothing).
    #[test]
    fn repairs_match_the_recorded_modeler() {
        let text = include_str!("fix_at_knots_vectors.txt");
        let mut cases = 0;
        let mut cut = 0;
        for line in text
            .lines()
            .filter(|l| !l.starts_with('#') && !l.is_empty())
        {
            let t: Vec<&str> = line.split(' ').collect();
            let mut i = 1;
            let mut take = || {
                i += 1;
                t[i - 1]
            };
            let degree: usize = take().parse().unwrap();
            let n: usize = take().parse().unwrap();
            let nk: usize = take().parse().unwrap();
            let rational = take() == "1";
            let points = (0..n)
                .map(|_| [hex(take()), hex(take()), hex(take())])
                .collect();
            let weights = rational.then(|| (0..n).map(|_| hex(take())).collect());
            let knots = (0..nk).map(|_| hex(take())).collect();
            let input = SplineData {
                degree,
                knots,
                points,
                weights,
            };
            assert_eq!(take(), "=>");
            assert_eq!(take(), "N");
            let pieces: usize = take().parse().unwrap();
            let mut expected = Vec::new();
            for _ in 0..pieces {
                assert_eq!(take(), "|");
                assert_eq!(take(), "D");
                let degree: usize = take().parse().unwrap();
                assert_eq!(take(), "R");
                let rational = take() == "1";
                assert_eq!(take(), "C");
                let n: usize = take().parse().unwrap();
                let points = (0..n)
                    .map(|_| [hex(take()), hex(take()), hex(take())])
                    .collect();
                let weights = rational.then(|| {
                    assert_eq!(take(), "W");
                    let m: usize = take().parse().unwrap();
                    (0..m).map(|_| hex(take())).collect()
                });
                assert_eq!(take(), "K");
                let m: usize = take().parse().unwrap();
                let knots = (0..m).map(|_| hex(take())).collect();
                expected.push(SplineData {
                    degree,
                    knots,
                    points,
                    weights,
                });
            }
            match fix_at_knots(&input) {
                FixAtKnots::Unchanged => {
                    assert_eq!(pieces, 0, "kept a spline the modeler changed: {line}");
                }
                FixAtKnots::Pieces(got) => {
                    assert_eq!(got.len(), pieces, "{line}");
                    assert!(got.iter().zip(&expected).all(|(g, e)| same(g, e)), "{line}");
                    cut += usize::from(pieces > 1);
                }
                FixAtKnots::Unsupported => panic!("unsupported: {line}"),
            }
            cases += 1;
        }
        assert!(cases > 300 && cut > 100, "{cases} {cut}");
    }
}
