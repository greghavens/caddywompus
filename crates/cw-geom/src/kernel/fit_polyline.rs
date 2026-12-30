//! The modeler's smoothing of a degree-1 spline: when a spline import meets an open
//! polyline-like spline of degree 1 with more than two control points that are not all on
//! one line, it replaces the spline by a cubic through its control points and maps that
//! cubic back onto the original parameter range.
//!
//! The cubic is built run by run. The control points are cut into runs wherever the polygon
//! turns by more than 10° or its edge length jumps by more than a factor of three. Each run
//! is interpolated by a clamped C² cubic at chord-length parameters, and the runs are joined
//! end to end with a triple knot at each junction. A run of only two points becomes a cubic
//! straight segment. The arithmetic follows the kernel's own routines step for step; each
//! intermediate value matches the kernel's bit for bit on its recorded results.

use super::knot_removal::SplineData;

/// The kernel's absolute resolution.
const RESABS: f64 = 1e-6;

/// The kernel's test for two equal positions: within [`RESABS`] on every axis and in
/// distance.
fn is_equal(p: &[f64; 3], q: &[f64; 3]) -> bool {
    let a = p[0] - q[0];
    if !(-RESABS..=RESABS).contains(&a) {
        return false;
    }
    let b = p[1] - q[1];
    if !(-RESABS..=RESABS).contains(&b) {
        return false;
    }
    let c = p[2] - q[2];
    if !(-RESABS..=RESABS).contains(&c) {
        return false;
    }
    b * b + a * a + c * c <= RESABS * RESABS
}

/// The kernel's zero-vector test at [`RESABS`].
fn is_zero(v: &[f64; 3]) -> bool {
    v.iter().all(|x| (-RESABS..=RESABS).contains(x))
        && (v[1] * v[1] + v[0] * v[0]) + v[2] * v[2] <= RESABS * RESABS
}

/// Whether each point equals the one before it.
fn all_equal(p: &[[f64; 3]]) -> bool {
    p.windows(2).all(|w| is_equal(&w[0], &w[1]))
}

fn sub(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// The kernel's collinearity test of a point sequence: trailing points equal to the first
/// are ignored, then every point must lie within [`RESABS`] of the line from the first
/// point to the last remaining one.
pub fn collinear(p: &[[f64; 3]]) -> bool {
    let q0 = p[0];
    let mut m = p.len();
    while m > 2 && is_equal(&p[m - 1], &q0) {
        m -= 1;
    }
    if m <= 2 {
        return true;
    }
    let d = sub(&p[m - 1], &q0);
    let dd = (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2];
    for q in &p[1..m - 1] {
        if is_zero(&d) {
            return true;
        }
        let w = sub(q, &q0);
        let t = (w[1] * d[1] + w[0] * d[0]) + w[2] * d[2];
        let h = ((w[1] * w[1] + w[0] * w[0]) + w[2] * w[2]) - (t / dd) * t;
        let h = if h <= 0.0 { 0.0 } else { h.sqrt() };
        if RESABS < h {
            return false;
        }
    }
    true
}

/// `s·y + x`, the kernel's per-coordinate step.
fn axpy(x: &[f64; 3], s: f64, y: &[f64; 3]) -> [f64; 3] {
    [s * y[0] + x[0], s * y[1] + x[1], s * y[2] + x[2]]
}

/// `q·b + p·a`, the kernel's blend of two points.
fn blend(p: f64, a: &[f64; 3], q: f64, b: &[f64; 3]) -> [f64; 3] {
    [
        q * b[0] + p * a[0],
        q * b[1] + p * a[1],
        q * b[2] + p * a[2],
    ]
}

/// The clamped C² cubic through `q` at the parameters `u`, with the kernel's free end
/// conditions; its control points. `None` where the kernel's interpolation fails.
fn interpolate(q: &[[f64; 3]], u: &[f64]) -> Option<Vec<[f64; 3]>> {
    let n = q.len();
    if n == 2 {
        // The end tangents of two points are their chord. The last tangent control point
        // is a third of the chord back from the end; the free end conditions then put the
        // first one halfway between the start and it, and the last one halfway between the
        // new first one and the end. (The first tangent control point is overwritten.)
        let v = sub(&q[1], &q[0]);
        let sq = ((0.0 + v[0] * v[0]) + v[1] * v[1]) + v[2] * v[2];
        let il = 1.0 / sq.sqrt();
        let t = [il * v[0], il * v[1], il * v[2]];
        let d = (u[1] - u[0]) / 3.0;
        let p2 = axpy(&q[1], -d, &t);
        let r = 0.5;
        let p1 = blend(r, &q[0], 1.0 - r, &p2);
        let p2 = blend(r, &q[1], 1.0 - r, &p1);
        return Some(vec![q[0], p1, p2, q[1]]);
    }
    let m = n - 2;
    // The knot vector with the end values tripled; the tridiagonal rows read it from its
    // third entry.
    let mut t = vec![u[0]; 3];
    t.extend_from_slice(u);
    t.extend_from_slice(&[u[n - 1]; 3]);
    let (mut a_, mut b_, mut c_) = (vec![0.0; m], vec![0.0; m], vec![0.0; m]);
    let (mut z, mut a, mut b, mut c) = (t[2], t[3], t[4], t[5]);
    for i in 0..m {
        let d = t[6 + i];
        let d13 = c - a;
        let d15 = c - b;
        let d14 = b - a;
        let d12 = (c - z) * d13;
        let d16 = (d - a) * d13;
        if d12.abs() < 9.999999999999999e-23 || d16.abs() < 9.999999999999999e-23 {
            return None;
        }
        a_[i] = (d15 * d15) / d12;
        b_[i] = ((b - z) * d15) / d12 + ((d - b) * d14) / d16;
        c_[i] = (d14 * d14) / d16;
        if i == 0 {
            let s = d14 + d13;
            if s.abs() < 1e-11 {
                return None;
            }
            b_[0] += (d14 * a_[0]) / s;
            a_[0] = (d13 * a_[0]) / s;
        }
        if i == m - 1 {
            let s = d13 + d15;
            if s.abs() < 1e-11 {
                return None;
            }
            b_[i] += (d15 * c_[i]) / s;
            c_[i] = (d13 * c_[i]) / s;
        }
        (z, a, b, c) = (a, b, c, d);
    }
    let p1 = q[0];
    let pn = q[n - 1];
    let x: Vec<[f64; 3]> = if m == 1 {
        if b_[0] == 0.0 {
            return None;
        }
        let inv = 1.0 / b_[0];
        vec![std::array::from_fn(|j| {
            ((q[1][j] - p1[j] * a_[0]) - pn[j] * c_[0]) * inv
        })]
    } else {
        let mut r: Vec<[f64; 3]> = Vec::with_capacity(m);
        r.push(axpy(&q[1], -a_[0], &p1));
        r.extend_from_slice(&q[2..n - 2]);
        r.push(axpy(&q[n - 2], -c_[m - 1], &pn));
        for k in 0..m - 1 {
            if b_[k].abs() < 1e-11 {
                return None;
            }
            let f = -a_[k + 1] / b_[k];
            b_[k + 1] += f * c_[k];
            r[k + 1] = axpy(&r[k + 1], f, &r[k]);
        }
        if b_[m - 1].abs() < 1e-11 {
            return None;
        }
        let inv = 1.0 / b_[m - 1];
        r[m - 1] = r[m - 1].map(|v| inv * v);
        for k in (0..m - 1).rev() {
            let dv = 1.0 / b_[k];
            r[k] = blend(dv, &r[k], -dv * c_[k], &r[k + 1]);
        }
        r
    };
    let mut p = Vec::with_capacity(n + 2);
    p.push(q[0]);
    p.push(p1);
    p.extend(x);
    p.push(pn);
    p.push(q[n - 1]);
    // The free end conditions place each tangent control point on the line through its
    // neighbours, at the ratio the first (last) two parameter steps give.
    let (u0, u1, u2) = (u[0], u[1], u[2]);
    let dv = u2 - u0;
    let r = dv / ((u1 - u0) + dv);
    p[1] = blend(r, &p[0], 1.0 - r, &p[2]);
    let (w0, w1, w2) = (u[n - 1], u[n - 2], u[n - 3]);
    let dv = w0 - w2;
    let r = dv / ((w0 - w1) + dv);
    let l = p.len();
    p[l - 2] = blend(r, &p[l - 1], 1.0 - r, &p[l - 3]);
    Some(p)
}

/// The cubic the kernel fits through a polygon (its `fit_polyline` with no straight-line
/// output): `None` when every point is equal or an interpolation fails, and, unless `keep`
/// is set, when no run of the polygon has more than two points.
pub fn fit_polyline(q: &[[f64; 3]], keep: bool) -> Option<SplineData> {
    let n = q.len();
    if n < 2 || all_equal(q) {
        return None;
    }
    let mut runs = Vec::new();
    let mut start = 0;
    let unit = |v: [f64; 3], l: f64| {
        if l == 0.0 {
            [0.0; 3]
        } else {
            let s = l.sqrt();
            [v[0] / s, v[1] / s, v[2] / s]
        }
    };
    for i in 1..n - 1 {
        let a = sub(&q[i], &q[i - 1]);
        let b = sub(&q[i + 1], &q[i]);
        let la = (a[0] * a[0] + a[1] * a[1]) + a[2] * a[2];
        let lb = (b[0] * b[0] + b[1] * b[1]) + b[2] * b[2];
        let (ua, ub) = (unit(a, la), unit(b, lb));
        let dot = (ua[0] * ub[0] + ua[1] * ub[1]) + ua[2] * ub[2];
        if lb * 9.0 < la || la * 9.0 < lb || dot < 0.9848077786116991 {
            runs.push((start, i));
            start = i;
        }
    }
    if start < n - 1 {
        runs.push((start, n - 1));
    }
    let mut cps: Vec<[f64; 3]> = Vec::new();
    let mut knots: Vec<f64> = Vec::new();
    let mut u0 = 0.0;
    let mut long_run = keep;
    for (s, e) in runs {
        let raw = &q[s..=e];
        if all_equal(raw) {
            continue;
        }
        if raw.len() > 2 {
            long_run = true;
        }
        let mut r: Vec<[f64; 3]> = vec![raw[0]];
        for p in &raw[1..] {
            if !is_equal(r.last()?, p) {
                r.push(*p);
            }
        }
        if r.len() < 2 {
            continue;
        }
        let mut u = vec![0.0];
        for i in 1..r.len() {
            let d = sub(&r[i - 1], &r[i]);
            let last = u[u.len() - 1];
            u.push(last + (((0.0 + d[0] * d[0]) + d[1] * d[1]) + d[2] * d[2]).sqrt());
        }
        let c = interpolate(&r, &u)?;
        if cps.is_empty() {
            knots = vec![u[0]; 4];
            knots.extend_from_slice(&u[1..u.len() - 1]);
            knots.extend_from_slice(&[u[u.len() - 1]; 4]);
            cps = c;
        } else {
            let u: Vec<f64> = u.iter().map(|x| x + u0).collect();
            knots.pop();
            knots.extend_from_slice(&u[1..u.len() - 1]);
            knots.extend_from_slice(&[u[u.len() - 1]; 4]);
            cps.extend_from_slice(&c[1..]);
            u0 = u[u.len() - 1];
            continue;
        }
        u0 = u[u.len() - 1];
    }
    if !long_run || cps.is_empty() {
        return None;
    }
    Some(SplineData {
        degree: 3,
        knots,
        points: cps,
        weights: None,
    })
}

/// The kernel's reparametrization of a spline onto `[t0, t1]`: each knot `k` becomes
/// `s·k + (t0 − k₀·s)` with `s = (t1 − t0)/(k_last − k₀)`. Nothing changes unless
/// `t0 < t1`.
pub fn reparam(s: &mut SplineData, t0: f64, t1: f64) {
    if t0.partial_cmp(&t1) != Some(std::cmp::Ordering::Less) {
        return;
    }
    let p = s.degree;
    let k0 = s.knots[p];
    let k1 = s.knots[s.knots.len() - 1 - p];
    let f = (t1 - t0) / (k1 - k0);
    let off = t0 - k0 * f;
    for k in &mut s.knots {
        *k = f * *k + off;
    }
}

/// The spline import's smoothing of a degree-1 spline: an open spline of degree 1 with
/// other than two control points, not all on a line, becomes the cubic of [`fit_polyline`]
/// mapped onto the original range. `None` when the spline is kept as it is. Weights play
/// no part: the kernel reads the control points (not weighted) and the cubic it fits
/// through them is not rational.
pub fn smooth_degree1(s: &SplineData) -> Option<SplineData> {
    let n = s.points.len();
    if s.degree != 1 || n == 2 || n == 0 {
        return None;
    }
    if is_equal(&s.points[0], &s.points[n - 1]) || collinear(&s.points) {
        return None;
    }
    let (t0, t1) = (s.knots[1], s.knots[s.knots.len() - 2]);
    let mut c = fit_polyline(&s.points, false)?;
    reparam(&mut c, t0, t1);
    Some(c)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse_hex(t: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(t, 16).unwrap())
    }

    /// Recorded results of the kernel's `fit_polyline`, one case per line:
    /// `N n <points> C m <control points> K k <knots>`, `S <root> <direction> <scale>` for a
    /// straight, or `Z` for no curve. Values are IEEE-754 bit patterns in hex.
    const VECTORS: &str = include_str!("fit_polyline_vectors.txt");

    struct Case {
        points: Vec<[f64; 3]>,
        expect: Expect,
    }
    enum Expect {
        Cubic(Vec<[f64; 3]>, Vec<f64>),
        Straight([f64; 3], [f64; 3], f64),
        Nothing,
    }

    fn cases() -> Vec<Case> {
        let mut out = Vec::new();
        for line in VECTORS
            .lines()
            .filter(|l| !l.starts_with('#') && !l.is_empty())
        {
            let t: Vec<&str> = line.split_whitespace().collect();
            let mut i = 1;
            let np: usize = t[i].parse().unwrap();
            i += 1;
            let pt = |i: usize| [parse_hex(t[i]), parse_hex(t[i + 1]), parse_hex(t[i + 2])];
            let points: Vec<[f64; 3]> = (0..np).map(|k| pt(i + 3 * k)).collect();
            i += 3 * np;
            let expect = match t[i] {
                "Z" => Expect::Nothing,
                "S" => Expect::Straight(pt(i + 1), pt(i + 4), parse_hex(t[i + 7])),
                "C" => {
                    let m: usize = t[i + 1].parse().unwrap();
                    let c: Vec<[f64; 3]> = (0..m).map(|k| pt(i + 2 + 3 * k)).collect();
                    let j = i + 2 + 3 * m;
                    assert_eq!(t[j], "K");
                    let nk: usize = t[j + 1].parse().unwrap();
                    let k = (0..nk).map(|k| parse_hex(t[j + 2 + k])).collect();
                    Expect::Cubic(c, k)
                }
                x => panic!("unknown record {x}"),
            };
            out.push(Case { points, expect });
        }
        out
    }

    /// The straight the kernel's `fit_polyline` makes of collinear points: from the first
    /// point towards the last, scaled by their distance.
    fn straight(q: &[[f64; 3]]) -> ([f64; 3], [f64; 3], f64) {
        let v = sub(&q[q.len() - 1], &q[0]);
        let l = ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt();
        (q[0], [v[0] / l, v[1] / l, v[2] / l], l)
    }

    #[test]
    fn matches_recorded_kernel_fits() {
        let cases = cases();
        assert!(cases.len() > 300, "{}", cases.len());
        let mut seen = [0usize; 3];
        for (n, c) in cases.iter().enumerate() {
            let q = &c.points;
            let nothing = q.len() < 2 || all_equal(q);
            match &c.expect {
                Expect::Nothing => {
                    seen[2] += 1;
                    assert!(nothing || fit_polyline(q, true).is_none(), "case {n}");
                }
                Expect::Straight(root, dir, scale) => {
                    seen[1] += 1;
                    assert!(!nothing && collinear(q) && !is_equal(&q[0], &q[q.len() - 1]));
                    assert_eq!(straight(q), (*root, *dir, *scale), "case {n}");
                }
                Expect::Cubic(cps, knots) => {
                    seen[0] += 1;
                    assert!(
                        !(collinear(q) && !is_equal(&q[0], &q[q.len() - 1])),
                        "case {n}"
                    );
                    let s = fit_polyline(q, true).unwrap_or_else(|| panic!("case {n} not fitted"));
                    assert_eq!(&s.points, cps, "case {n} control points");
                    assert_eq!(&s.knots, knots, "case {n} knots");
                }
            }
        }
        assert!(seen.iter().all(|&s| s > 0), "{seen:?}");
    }

    #[test]
    fn two_point_runs_only_make_nothing() {
        // A right-angle zigzag: every run has two points, so the kernel keeps the spline.
        let q = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [2.0, 1.0, 0.0],
        ];
        assert!(fit_polyline(&q, false).is_none());
        assert!(fit_polyline(&q, true).is_some());
        let s = SplineData {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 2.0, 3.0, 3.0],
            points: q.to_vec(),
            weights: None,
        };
        assert!(smooth_degree1(&s).is_none());
    }

    #[test]
    fn smoothing_maps_the_cubic_onto_the_original_range() {
        let q = [
            [0.0, 0.0, 0.0],
            [1.0, 0.1, 0.0],
            [2.0, 0.3, 0.0],
            [3.0, 0.6, 0.0],
        ];
        let s = SplineData {
            degree: 1,
            knots: vec![2.0, 2.0, 3.0, 4.0, 5.0, 5.0],
            points: q.to_vec(),
            weights: None,
        };
        let c = smooth_degree1(&s).expect("smoothed");
        assert_eq!(c.degree, 3);
        assert_eq!(c.knots[0], 2.0);
        assert_eq!(c.knots[c.knots.len() - 1], 5.0);
        assert_eq!(c.points[0], q[0]);
        assert_eq!(c.points[c.points.len() - 1], q[3]);
        // Closed, collinear, two-point and higher-degree splines are kept.
        let mut closed = s.clone();
        closed.points[3] = q[0];
        assert!(smooth_degree1(&closed).is_none());
        let line = SplineData {
            points: vec![[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            knots: vec![0.0, 0.0, 1.0, 2.0, 2.0],
            ..s.clone()
        };
        assert!(smooth_degree1(&line).is_none());
        // A rational spline is smoothed too, through its control points: the weights play
        // no part and the cubic is not rational.
        let rational = SplineData {
            weights: Some(vec![1.0, 4.0, 0.5, 2.0]),
            ..s.clone()
        };
        assert_eq!(smooth_degree1(&rational), Some(c));
    }
}
