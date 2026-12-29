//! The bounding boxes the reference CAD geometry library gives a NURBS curve
//! ([`span_eval::Curve`]), to the bit.
//!
//! **Samples.** The curve is sampled at nine evenly spaced parameters across its domain
//! (each the last plus an eighth of the domain), each sample its point and first derivative
//! (the second derivative when the first is shorter than 1e-12, the X axis when that is
//! too). A rational curve's derivatives come from its weighted point by the quotient rule in
//! the library's point-on-curve order. A refinement puts a new sample at the middle of each
//! pair of neighbours.
//!
//! **Oriented box.** The samples' centroid and the principal axes of their points (the
//! eigenvectors with positive eigenvalue of the scatter matrix, found by Householder
//! tridiagonalization and the implicit QL method) span the box. Along each axis the samples
//! give a range; a sample at either end of a range that is neither the first nor the last
//! sample is stepped twice the sampling interval each way along its derivative, which may
//! widen the range. Each range then widens by a hundredth of its length each way. When a
//! range grew by more than an eighth of the samples' range (plus 1e-12) the samples are
//! refined, the interval halved and the box built again, unless there are more than a
//! thousand samples. The box's corner is the centroid moved to each range's start, its edges
//! the axes scaled to each range's length.
//!
//! **Swelling** moves a box's corner back by its unit edge directions times the distance
//! and lengthens each edge by twice it; a direction of an edge shorter than the point
//! tolerance is made from the others.
//!
//! The **box** ([`bound_block`]) is the oriented box swelled by 1e-8. The **orthogonal
//! box** ([`ortho_bound_block`]) is the axis-aligned box of the oriented box's corners,
//! swelled by 1e-8 twice, cut to the box of the stored control points. Either is given as
//! its lowest and highest corner along each axis.
//!
//! **Degenerate curves** are boxed without sampling. The library calls a curve degenerate
//! when it has no knots or control points, when its first derivative is zero at any knot,
//! or when its control polygon has a run of coincident points as long as the degree (or
//! one shorter, with the polygon turning straight back somewhere); every degree-1 curve is
//! degenerate by that rule. Such a curve's box is the box of its stored control points: the
//! centroid, the eigenvectors of their covariance as axes, the offsets along each (ranges
//! starting from zero) giving an edge where longer than the point tolerance, unswelled; its
//! orthogonal box is the axis-aligned box of that box's corners.

use crate::span_eval::{Curve, Evaluator};

type V3 = [f64; 3];

/// The point tolerance below which a box edge has no direction of its own.
const POINT_TOLERANCE: f64 = 1e-10;
/// The vector tolerance of normalization.
const VECTOR_TOLERANCE: f64 = 1e-12;
/// The distance the boxes are swelled by.
const SWELL: f64 = 1e-8;
/// Above this many samples a box is taken without further refinement.
const MAX_SAMPLES: usize = 1000;
/// The most QL iterations per eigenvalue.
const MAX_QL_ITERATIONS: u32 = 66;

/// A box: a corner and three edge vectors (zero for missing edges).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Block {
    base: V3,
    dirs: [V3; 3],
}

fn length(v: V3) -> f64 {
    (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt()
}

fn cross(a: V3, b: V3) -> V3 {
    [
        b[2] * a[1] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        a[0] * b[1] - b[0] * a[1],
    ]
}

/// `v` scaled to unit length when longer than the vector tolerance.
fn normalize(v: V3) -> V3 {
    let l = length(v);
    if VECTOR_TOLERANCE < l {
        let r = 1.0 / l;
        [r * v[0], r * v[1], r * v[2]]
    } else {
        v
    }
}

/// A unit vector perpendicular to `v`.
fn perpendicular(v: V3) -> V3 {
    let o = if 0.015625 <= v[0].abs() || 0.015625 <= v[1].abs() {
        [-v[1], v[0], 0.0]
    } else {
        let r = [v[2], 0.0, -v[0]];
        if r[1] * r[1] + r[0] * r[0] + r[2] * r[2] <= VECTOR_TOLERANCE * VECTOR_TOLERANCE {
            [-v[1], v[0], 0.0]
        } else {
            r
        }
    };
    normalize(o)
}

/// A sample: the point then the derivative.
type Sample = [f64; 6];

/// The `d`th derivative (0 to 2) at `t` as the reference library's point-on-curve
/// evaluation gives it: for a rational curve the quotient rule in its own order, on the
/// weighted point.
fn point_on_curve(ev: &mut Evaluator, t: f64, d: usize) -> V3 {
    let h = ev.homogeneous(t, 0);
    if !ev.is_rational() {
        let v = ev.homogeneous(t, d);
        return [v[0], v[1], v[2]];
    }
    let r = 1.0 / h[3];
    match d {
        0 => [r * h[0], r * h[1], r * h[2]],
        1 => {
            let h1 = ev.homogeneous(t, 1);
            let w1 = r * h1[3];
            std::array::from_fn(|c| (h1[c] - w1 * h[c]) * r)
        }
        _ => {
            let h1 = ev.homogeneous(t, 1);
            let h2 = ev.homogeneous(t, 2);
            let w1 = r * h1[3];
            let twice = w1 + w1;
            let w2 = (w1 * w1 + w1 * w1) - r * h2[3];
            std::array::from_fn(|c| ((h2[c] - twice * h1[c]) + w2 * h[c]) * r)
        }
    }
}

fn sample_at(ev: &mut Evaluator, t: f64) -> Sample {
    let mut d = point_on_curve(ev, t, 1);
    let p = point_on_curve(ev, t, 0);
    if length(d) < 1e-12 {
        d = point_on_curve(ev, t, 2);
        if length(d) < 1e-12 {
            d = [1.0, 0.0, 0.0];
        }
    }
    [p[0], p[1], p[2], d[0], d[1], d[2]]
}

/// Householder reduction of the symmetric `a` (row-major) to tridiagonal form: the diagonal
/// in `d`, the subdiagonal in `e[1..]`, the transformation left in `a`.
fn tridiagonalize(a: &mut [f64; 9], d: &mut V3, e: &mut V3) {
    const N: usize = 3;
    let at = |i: usize, j: usize| i * N + j;
    for i in (1..N).rev() {
        let l = i - 1;
        let mut h = 0.0;
        if l > 0 {
            let mut scale = 0.0;
            for k in 0..=l {
                scale += a[at(i, k)].abs();
            }
            if 1e-12 <= scale {
                for k in 0..=l {
                    a[at(i, k)] /= scale;
                    h += a[at(i, k)] * a[at(i, k)];
                }
                let f = a[at(i, l)];
                let mut g = h.sqrt();
                if 0.0 <= f {
                    g = -g;
                }
                e[i] = g * scale;
                h -= g * f;
                a[at(i, l)] = f - g;
                let mut f = 0.0;
                for j in 0..=l {
                    a[at(j, i)] = a[at(i, j)] / h;
                    let mut g = 0.0;
                    for k in 0..=j {
                        g += a[at(j, k)] * a[at(i, k)];
                    }
                    for k in j + 1..=l {
                        g += a[at(k, j)] * a[at(i, k)];
                    }
                    e[j] = g / h;
                    f += (g / h) * a[at(i, j)];
                }
                let hh = (f * 0.5) / h;
                for j in 0..=l {
                    let f = a[at(i, j)];
                    let g = e[j] - hh * f;
                    e[j] = g;
                    for k in 0..=j {
                        a[at(j, k)] -= g * a[at(i, k)] + f * e[k];
                    }
                }
            } else {
                e[i] = a[at(i, l)];
            }
        } else {
            e[i] = a[at(i, l)];
        }
        d[i] = h;
    }
    d[0] = 0.0;
    e[0] = 0.0;
    for i in 0..N {
        if d[i] != 0.0 && i > 0 {
            let l = i - 1;
            for j in 0..=l {
                let mut g = 0.0;
                for k in 0..=l {
                    g += a[at(k, j)] * a[at(i, k)];
                }
                for k in 0..=l {
                    a[at(k, j)] -= g * a[at(k, i)];
                }
            }
        }
        d[i] = a[at(i, i)];
        a[at(i, i)] = 1.0;
        for j in 0..i {
            a[at(j, i)] = 0.0;
            a[at(i, j)] = 0.0;
        }
    }
}

/// The implicit QL method on the tridiagonal `d`, `e`, accumulating the eigenvectors into
/// the columns of `z` (row-major). `false` when an eigenvalue takes too many iterations.
fn ql(d: &mut V3, e: &mut V3, z: &mut [f64; 9]) -> bool {
    const N: usize = 3;
    for i in 1..N {
        e[i - 1] = e[i];
    }
    e[N - 1] = 0.0;
    for l in 0..N {
        let mut iter = 0;
        loop {
            let mut m = l;
            while m < N - 1 {
                let dd = d[m].abs() + d[m + 1].abs();
                if e[m].abs() + dd == dd {
                    break;
                }
                m += 1;
            }
            if m == l {
                break;
            }
            if iter == MAX_QL_ITERATIONS {
                return false;
            }
            iter += 1;
            let mut g = (d[l + 1] - d[l]) / (e[l] + e[l]);
            let mut r = (g * g + 1.0).sqrt();
            let signed = if g < 0.0 { -r.abs() } else { r.abs() };
            g = e[l] / (signed + g) + (d[m] - d[l]);
            let (mut s, mut c, mut p) = (1.0, 1.0, 0.0);
            let mut i = m as isize - 1;
            let mut early = false;
            while i >= l as isize {
                let iu = i as usize;
                let f = s * e[iu];
                let b = e[iu] * c;
                r = (f * f + g * g).sqrt();
                e[iu + 1] = r;
                let g2 = d[iu + 1] - p;
                if r == 0.0 {
                    d[iu + 1] = g2;
                    e[m] = 0.0;
                    early = true;
                    break;
                }
                s = f / r;
                c = g / r;
                r = (c + c) * b + (d[iu] - g2) * s;
                p = r * s;
                d[iu + 1] = g2 + p;
                g = r * c - b;
                for k in 0..N {
                    let f = z[k * N + iu + 1];
                    z[k * N + iu + 1] = s * z[k * N + iu] + f * c;
                    z[k * N + iu] = c * z[k * N + iu] - f * s;
                }
                i -= 1;
            }
            if r != 0.0 || !early {
                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }
    }
    true
}

fn dot(a: V3, b: V3) -> f64 {
    let mut s = 0.0;
    for i in 0..3 {
        s += a[i] * b[i];
    }
    s
}

/// The oriented box of `samples` taken at parameter interval `h`, or `None` when the
/// samples must be refined first.
fn oriented(samples: &[Sample], h: f64) -> Option<Block> {
    let n = samples.len();
    let mut c = [0.0; 3];
    for s in samples {
        for i in 0..3 {
            c[i] += s[i];
        }
    }
    for v in &mut c {
        *v /= n as f64;
    }
    let mut m = [0.0; 9];
    for s in samples {
        let d: V3 = std::array::from_fn(|i| s[i] - c[i]);
        for i in 0..3 {
            for j in 0..=i {
                m[3 * j + i] += d[j] * d[i];
            }
        }
    }
    for i in 0..3 {
        for j in 0..i {
            m[i * 3 + j] = m[j * 3 + i];
        }
    }
    let (mut ev, mut e) = ([0.0; 3], [0.0; 3]);
    tridiagonalize(&mut m, &mut ev, &mut e);
    if !ql(&mut ev, &mut e, &mut m) {
        return None;
    }
    let mut axes: Vec<V3> = (0..3)
        .filter(|&k| 0.0 < ev[k])
        .map(|k| [m[k], m[3 + k], m[6 + k]])
        .collect();
    if axes.is_empty() {
        return Some(Block {
            base: c,
            dirs: [[0.0; 3]; 3],
        });
    }
    let rel = |s: &Sample| -> V3 { std::array::from_fn(|i| s[i] - c[i]) };
    let first = rel(&samples[0]);
    let mut lo: Vec<f64> = axes.iter().map(|a| dot(*a, first)).collect();
    let mut hi = lo.clone();
    let mut lo_at = vec![0; axes.len()];
    let mut hi_at = vec![0; axes.len()];
    for (idx, s) in samples.iter().enumerate().skip(1) {
        let v = rel(s);
        for (k, a) in axes.iter().enumerate() {
            let x = dot(*a, v);
            if x < lo[k] {
                lo[k] = x;
                lo_at[k] = idx;
            }
            if hi[k] < x {
                hi[k] = x;
                hi_at[k] = idx;
            }
        }
    }
    let (old_lo, old_hi) = (lo.clone(), hi.clone());
    let step = |s: &Sample, sign: f64| -> V3 {
        std::array::from_fn(|i| {
            if sign > 0.0 {
                (s[i] - c[i]) + (h + h) * s[3 + i]
            } else {
                (s[i] - c[i]) - (h + h) * s[3 + i]
            }
        })
    };
    let last = n - 1;
    for (k, a) in axes.iter().enumerate() {
        if lo_at[k] != 0 && lo_at[k] != last {
            let s = &samples[lo_at[k]];
            for sign in [1.0, -1.0] {
                let x = dot(*a, step(s, sign));
                if x < lo[k] {
                    lo[k] = x;
                }
            }
        }
        if hi_at[k] != 0 && hi_at[k] != last {
            let s = &samples[hi_at[k]];
            for sign in [1.0, -1.0] {
                let x = dot(*a, step(s, sign));
                if hi[k] < x {
                    hi[k] = x;
                }
            }
        }
    }
    for k in 0..axes.len() {
        let d = (hi[k] - lo[k]) * 0.01;
        lo[k] -= d;
        hi[k] += d;
    }
    for k in 0..axes.len() {
        if n > MAX_SAMPLES {
            break;
        }
        if (old_hi[k] - old_lo[k]) * 0.125 + 1e-12 < ((old_lo[k] - lo[k]) + hi[k]) - old_hi[k] {
            return None;
        }
    }
    let mid: Vec<f64> = (0..axes.len()).map(|k| 0.5 * (lo[k] + hi[k])).collect();
    let mut base = c;
    for (k, a) in axes.iter_mut().enumerate() {
        for i in 0..3 {
            base[i] += mid[k] * a[i];
        }
        let len = hi[k] - lo[k];
        for v in a.iter_mut() {
            *v *= len;
        }
        for i in 0..3 {
            base[i] -= 0.5 * a[i];
        }
    }
    let mut dirs = [[0.0; 3]; 3];
    for (k, a) in axes.iter().enumerate() {
        let t: V3 = std::array::from_fn(|i| 0.0 * a[i]);
        for i in 0..3 {
            base[i] -= t[i];
        }
        dirs[k] = std::array::from_fn(|i| a[i] + 2.0 * t[i]);
    }
    Some(Block { base, dirs })
}

/// The block's unit edge directions and edge lengths, directions of edges shorter than the
/// point tolerance made from the others.
fn units(b: &Block) -> ([V3; 3], V3) {
    let l: V3 = std::array::from_fn(|k| length(b.dirs[k]));
    let mut u = [[0.0; 3]; 3];
    let mut lo = if l[0] < l[2] { 0 } else { 2 };
    if l[1] < l[lo] {
        lo = 1;
    }
    let mut hi = usize::from(l[0] < l[1]);
    if l[2] < l[lo] {
        lo = 2;
    }
    if l[hi] < l[2] {
        hi = 2;
    }
    for k in 0..3 {
        if POINT_TOLERANCE <= l[k] {
            u[k] = std::array::from_fn(|i| b.dirs[k][i] / l[k]);
        }
    }
    if l[lo] < POINT_TOLERANCE {
        if l[hi] < POINT_TOLERANCE {
            u = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        } else {
            let other = 3 - lo - hi;
            if l[other] < POINT_TOLERANCE {
                u[other] = normalize(perpendicular(u[hi]));
            }
            u[lo] = normalize(cross(u[hi], u[other]));
        }
    }
    (u, l)
}

fn swell(b: &mut Block, s: f64) {
    let (u, l) = units(b);
    for i in 0..3 {
        b.base[i] -= (u[0][i] + u[1][i] + u[2][i]) * s;
    }
    let s2 = s + s;
    for k in 0..3 {
        let len = s2 + l[k];
        b.dirs[k] = std::array::from_fn(|i| len * u[k][i]);
    }
}

/// The lowest and highest corner of the block along each axis.
fn min_max(b: &Block) -> (V3, V3) {
    let [d1, d2, d3] = b.dirs;
    let p = b.base;
    let p1: V3 = std::array::from_fn(|i| p[i] + d1[i]);
    let p2: V3 = std::array::from_fn(|i| d2[i] + p[i]);
    let p12: V3 = std::array::from_fn(|i| d2[i] + p1[i]);
    let p3: V3 = std::array::from_fn(|i| p[i] + d3[i]);
    let p13: V3 = std::array::from_fn(|i| d3[i] + p1[i]);
    let p23: V3 = std::array::from_fn(|i| d3[i] + p2[i]);
    let p123: V3 = std::array::from_fn(|i| d3[i] + p12[i]);
    let (mut lo, mut hi) = (p, p);
    for q in [p1, p2, p12, p3, p13, p23, p123] {
        for i in 0..3 {
            if q[i] < lo[i] {
                lo[i] = q[i];
            }
            if hi[i] < q[i] {
                hi[i] = q[i];
            }
        }
    }
    (lo, hi)
}

/// The axis-aligned block between two corners.
fn aligned(a: V3, b: V3) -> Block {
    let lo: V3 = std::array::from_fn(|i| if b[i] < a[i] { b[i] } else { a[i] });
    let hi: V3 = std::array::from_fn(|i| if a[i] < b[i] { b[i] } else { a[i] });
    let mut dirs = [[0.0; 3]; 3];
    for i in 0..3 {
        dirs[i][i] = hi[i] - lo[i];
    }
    Block { base: lo, dirs }
}

/// Two points equal within the point tolerance (the library's absolute test: squared
/// distance, summed y, x then z, against the squared tolerance).
fn points_equal(a: V3, b: V3) -> bool {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    dy * dy + dx * dx + dz * dz <= POINT_TOLERANCE * POINT_TOLERANCE
}

/// A vector equal to zero within the vector tolerance.
fn vector_is_zero(v: V3) -> bool {
    v[1] * v[1] + v[0] * v[0] + v[2] * v[2] <= VECTOR_TOLERANCE * VECTOR_TOLERANCE
}

/// Two vectors pointing the same way: their unit vectors (vectors no longer than the vector
/// tolerance kept as they are) within the vector tolerance of each other.
fn codirectional(a: V3, b: V3) -> bool {
    let unit = |v: V3| {
        let l = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
        if VECTOR_TOLERANCE < l {
            let r = 1.0 / l;
            [v[0] * r, v[1] * r, v[2] * r]
        } else {
            v
        }
    };
    let (a, b) = (unit(a), unit(b));
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    (dy * dy + dx * dx + dz * dz).sqrt() <= VECTOR_TOLERANCE
}

/// What the reference library's degeneracy test finds the curve to be.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Degenerate {
    /// Not degenerate.
    No,
    /// A point: its ends coincide over a domain shorter than a ten-thousandth of the knot
    /// span, as the test is written (the knot span is taken first minus last, so a curve
    /// with increasing knots never qualifies).
    Point(V3),
    /// Degenerate otherwise: no knots or control points, a zero first derivative at a
    /// knot, a run of coincident control points as long as the degree, or one a single
    /// point shorter with the control polygon turning back on itself.
    Curve,
}

fn degeneracy(curve: &Curve) -> Degenerate {
    let points = &curve.stored;
    if curve.knots.is_empty() || points.is_empty() {
        return Degenerate::Curve;
    }
    let mut ev = Evaluator::new(curve);
    let (lo, hi) = (ev.start_param(), ev.end_param());
    let start = ev.position(lo);
    let end = ev.position(hi);
    let span = curve.knots[0] - curve.knots[curve.knots.len() - 1];
    // As compiled, the point case needs the scaled span to compare greater than the domain;
    // a NaN on either side leaves it.
    let shorter = matches!(
        (span * 0.0001).partial_cmp(&(hi - lo)),
        Some(std::cmp::Ordering::Greater)
    );
    if shorter && points_equal(start, end) {
        return Degenerate::Point(start);
    }
    let mut on_curve = Evaluator::new(curve);
    for &k in &curve.knots {
        if vector_is_zero(point_on_curve(&mut on_curve, k, 1)) {
            return Degenerate::Curve;
        }
    }
    let (mut longest, mut run) = (1usize, 1usize);
    let mut first = true;
    let mut turns_back = false;
    let mut previous = [0.0; 3];
    for pair in points.windows(2) {
        if points_equal(pair[0], pair[1]) {
            run += 1;
            longest = longest.max(run);
            continue;
        }
        let d = [
            pair[1][0] - pair[0][0],
            pair[1][1] - pair[0][1],
            pair[1][2] - pair[0][2],
        ];
        if !first && codirectional(previous, [-d[0], -d[1], -d[2]]) {
            turns_back = true;
        }
        first = false;
        run = 1;
        previous = d;
    }
    let left = curve.degree as i64 - longest as i64;
    if left < 1 || (left == 1 && turns_back) {
        Degenerate::Curve
    } else {
        Degenerate::No
    }
}

/// The library's box of a point set: the centroid, the eigenvectors of the points'
/// covariance as axes, each axis's range of offsets (starting from zero) giving an edge when
/// longer than the point tolerance.
fn points_block(points: &[V3]) -> Block {
    let n = points.len() as f64;
    let mut sum = [0.0; 3];
    for p in points {
        for i in 0..3 {
            sum[i] += p[i];
        }
    }
    let c: V3 = std::array::from_fn(|i| sum[i] / n);
    let (mut xx, mut yy, mut zz, mut xy, mut xz, mut yz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for p in points {
        let dx = p[0] - sum[0] / n;
        let dz = p[2] - sum[2] / n;
        let dy = p[1] - sum[1] / n;
        xx += dx * dx;
        yy += dy * dy;
        zz += dz * dz;
        xy += dx * dy;
        xz += dz * dx;
        yz += dz * dy;
    }
    let mut m = [xx, xy, xz, xy, yy, yz, xz, yz, zz];
    let (mut ev, mut e) = ([0.0; 3], [0.0; 3]);
    tridiagonalize(&mut m, &mut ev, &mut e);
    let mut block = Block {
        base: c,
        dirs: [[0.0; 3]; 3],
    };
    if !ql(&mut ev, &mut e, &mut m) {
        return block;
    }
    let axes: [V3; 3] = std::array::from_fn(|k| [m[k], m[3 + k], m[6 + k]]);
    let (mut lo, mut hi) = ([0.0; 3], [0.0; 3]);
    for p in points {
        let d = [p[0] - c[0], p[1] - c[1], p[2] - c[2]];
        for k in 0..3 {
            let a = axes[k];
            let x = a[0] * d[0] + a[1] * d[1] + a[2] * d[2];
            if x < lo[k] {
                lo[k] = x;
            }
            if hi[k] < x {
                hi[k] = x;
            }
        }
    }
    let mut slot = 0;
    for k in 0..3 {
        let len = hi[k] - lo[k];
        if POINT_TOLERANCE < len {
            let a = axes[k];
            for i in 0..3 {
                block.base[i] += lo[k] * a[i];
            }
            block.dirs[slot] = [a[0] * len, a[1] * len, a[2] * len];
            slot += 1;
        }
    }
    block
}

/// The curve's sampled oriented box, swelled when `ortho` is off, or its axis-aligned box
/// swelled when on.
fn curve_block(curve: &Curve, ortho: bool) -> Block {
    let mut ev = Evaluator::new(curve);
    let (lo, hi) = (ev.start_param(), ev.end_param());
    let mut samples = Vec::with_capacity(9);
    let step = (hi - lo) * 0.125;
    let mut t = lo;
    for _ in 0..9 {
        samples.push(sample_at(&mut ev, t));
        t += step;
    }
    let mut h = (hi - lo) / (samples.len() - 1) as f64;
    let mut block = oriented(&samples, h);
    while block.is_none() {
        let segments = samples.len() - 1;
        let mut step = hi - lo;
        if segments > 1 {
            step /= segments as f64;
        }
        let mut t = step * 0.5 + lo;
        let mut refined = Vec::with_capacity(samples.len() + segments);
        for (i, s) in samples.iter().enumerate() {
            refined.push(*s);
            if i < segments {
                refined.push(sample_at(&mut ev, t));
                t += step;
            }
        }
        samples = refined;
        h *= 0.5;
        block = oriented(&samples, h);
    }
    let mut block = block.unwrap_or(Block {
        base: [0.0; 3],
        dirs: [[0.0; 3]; 3],
    });
    if ortho {
        let (a, b) = min_max(&block);
        block = aligned(a, b);
    }
    swell(&mut block, SWELL);
    block
}

/// The box the reference library gives the curve (its `boundBlock`), as its lowest and
/// highest corner along each axis.
pub fn bound_block(curve: &Curve) -> (V3, V3) {
    match degeneracy(curve) {
        Degenerate::No => min_max(&curve_block(curve, false)),
        Degenerate::Point(p) => min_max(&aligned(p, p)),
        Degenerate::Curve if curve.stored.is_empty() => ([0.0; 3], [0.0; 3]),
        Degenerate::Curve => min_max(&points_block(&curve.stored)),
    }
}

/// The orthogonal box the reference library gives the curve (its `orthoBoundBlock`), as its
/// lowest and highest corner.
pub fn ortho_bound_block(curve: &Curve) -> (V3, V3) {
    match degeneracy(curve) {
        Degenerate::No => {}
        Degenerate::Point(p) => return min_max(&aligned(p, p)),
        Degenerate::Curve if curve.stored.is_empty() => return ([0.0; 3], [0.0; 3]),
        Degenerate::Curve => {
            let (a, b) = min_max(&points_block(&curve.stored));
            return min_max(&aligned(a, b));
        }
    }
    let mut block = curve_block(curve, true);
    swell(&mut block, SWELL);
    let (lo, hi) = min_max(&block);
    let Some(first) = curve.stored.first() else {
        return (lo, hi);
    };
    let (mut cmin, mut cmax) = (*first, *first);
    for p in &curve.stored[1..] {
        for i in 0..3 {
            if p[i] < cmin[i] {
                cmin[i] = p[i];
            }
            if cmax[i] < p[i] {
                cmax[i] = p[i];
            }
        }
    }
    for i in 0..3 {
        if cmin[i] < lo[i] {
            cmin[i] = lo[i];
        }
        if hi[i] < cmax[i] {
            cmax[i] = hi[i];
        }
    }
    min_max(&aligned(cmin, cmax))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).expect("hex bits"))
    }

    fn curve(line: &str) -> Curve {
        let f: Vec<&str> = line.split_whitespace().collect();
        let (deg, nk, ncp): (usize, usize, usize) = (
            f[1].parse().expect("degree"),
            f[2].parse().expect("knot count"),
            f[3].parse().expect("control point count"),
        );
        let v: Vec<f64> = f[4..].iter().map(|s| bits(s)).collect();
        let points: Vec<V3> = (0..ncp)
            .map(|i| [v[nk + 3 * i], v[nk + 3 * i + 1], v[nk + 3 * i + 2]])
            .collect();
        let weights = v[nk + 3 * ncp..].to_vec();
        let rational = weights.iter().any(|w| *w != 1.0);
        let stored = if rational {
            points
                .iter()
                .zip(&weights)
                .map(|(p, w)| [p[0] * w, p[1] * w, p[2] * w])
                .collect()
        } else {
            points
        };
        Curve {
            degree: deg,
            knots: v[..nk].to_vec(),
            knot_tolerance: 1e-9,
            stored,
            weights: if rational { weights } else { Vec::new() },
            rational,
            periodic: false,
        }
    }

    fn corners(line: &str) -> Vec<u64> {
        line.split_whitespace()
            .skip(1)
            .map(|s| u64::from_str_radix(s, 16).expect("hex bits"))
            .collect()
    }

    fn got((lo, hi): (V3, V3)) -> Vec<u64> {
        lo.iter().chain(&hi).map(|x| x.to_bits()).collect()
    }

    #[test]
    fn boxes_match_the_recorded_reference_boxes() {
        let text = include_str!("bound_block_vectors.txt");
        let lines: Vec<&str> = text.lines().filter(|l| !l.starts_with('#')).collect();
        let (mut cases, mut degree_one, mut degenerate, mut rational) = (0, 0, 0, 0);
        for case in lines.chunks(3) {
            let c = curve(case[0]);
            assert_eq!(got(bound_block(&c)), corners(case[1]), "box of {}", case[0]);
            assert_eq!(
                got(ortho_bound_block(&c)),
                corners(case[2]),
                "orthogonal box of {}",
                case[0]
            );
            cases += 1;
            if c.degree == 1 {
                degree_one += 1;
            } else if degeneracy(&c) == Degenerate::Curve {
                degenerate += 1;
            }
            if c.rational {
                rational += 1;
            }
        }
        assert!(cases > 200 && degree_one > 20 && degenerate > 20 && rational > 50);
    }

    #[test]
    fn a_run_of_coincident_control_points_as_long_as_the_degree_is_degenerate() {
        let line = |pts: &[V3]| Curve {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            knot_tolerance: 1e-9,
            stored: pts.to_vec(),
            weights: Vec::new(),
            rational: false,
            periodic: false,
        };
        let p = [1.0, 2.0, 0.0];
        let three = [[0.0, 0.0, 0.0], p, p, p, [5.0, 1.0, 0.0]];
        let two = [[0.0, 0.0, 0.0], p, p, [3.0, 7.0, 0.0], [5.0, 1.0, 0.0]];
        let mut back = two;
        back[3] = [-2.0, -4.0, 0.0];
        assert_eq!(degeneracy(&line(&three)), Degenerate::Curve);
        assert_eq!(degeneracy(&line(&two)), Degenerate::No);
        // Two coincident points (one short of the degree) with the polygon turning straight
        // back: from (1, 2) to (-2, -4) runs back along the way it came from the origin.
        back[1] = [1.0, 2.0, 0.0];
        back[0] = [-1.0, -2.0, 0.0];
        assert_eq!(degeneracy(&line(&back)), Degenerate::Curve);
    }

    #[test]
    fn a_degenerate_box_is_unswelled_and_flat_for_flat_control_points() {
        let c = Curve {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 2.0, 2.0],
            knot_tolerance: 1e-9,
            stored: vec![[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 3.0, 0.0]],
            weights: Vec::new(),
            rational: false,
            periodic: false,
        };
        let (lo, hi) = bound_block(&c);
        assert_eq!((lo[2], hi[2]), (0.0, 0.0));
        let (lo, hi) = ortho_bound_block(&c);
        assert_eq!((lo[2], hi[2]), (0.0, 0.0));
    }
}
