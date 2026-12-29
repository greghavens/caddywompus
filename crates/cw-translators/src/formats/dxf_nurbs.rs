//! A DXF spline given by control points, built as the reference reader builds it: the knot
//! vector is repaired, checked against the control points and weights, and stored, an
//! unclamped one clamped to its domain by knot insertion.
//!
//! **Repair.** The knots are grouped into distinct values, two neighbours being one value
//! when they differ by no more than the knot tolerance (group 42, at least the global knot
//! tolerance of 1e-9 when given, else zero). A file with fewer than two distinct values is
//! refused. When an end value repeats more than degree + 1 times (or the last at least
//! degree + 1 times after another), the knots past degree + 1 at the start become the mean
//! of the first two values, those at the end the mean of the last two; an interior value
//! repeated more than the degree has its extra copies moved up by multiples of the smaller
//! of a share of the gap to the next value and ten times the tolerance.
//!
//! **Checks.** Knots are compared with their tolerance (the knot tolerance if positive, else
//! 1e-9). The knot count must be control points + degree + 1, or, for a periodic spline,
//! the control point count or one more. A rational spline needs one weight per control
//! point, none smaller in size than 1e-10. Knots may not decrease, and no interior value may
//! repeat more than degree + 1 times. A closed, periodic, non-rational spline of more than
//! three control points whose knots are clamped at both ends (degree + 1 repeats) and number
//! 2 · degree + 1 + control points loses degree knots from each end first. When every knot
//! is one value the spline becomes the line of degree one from the first control point one
//! unit up in Z.
//!
//! **Storage.** Rational control points are kept multiplied by their weights. With one knot
//! more than control points the spline is kept in its periodic form; with as many, the last
//! control point is dropped and it is kept periodic. Otherwise a clamped vector (degree + 1
//! repeats at both ends) is kept as given, and an unclamped one is padded and has its domain
//! ends inserted degree times each, then the padding removed.

pub(crate) use cw_geom::span_eval::{Curve, EvalCache, Evaluator};

/// The global knot tolerance.
pub(crate) const GLOBAL_KNOT_TOLERANCE: f64 = 1e-9;

/// The point tolerance of the reader's equality tests.
pub(crate) const POINT_TOLERANCE: f64 = 1e-10;

/// Two points equal within the point tolerance, as the reader compares them.
pub(crate) fn points_equal(a: [f64; 3], b: [f64; 3]) -> bool {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dy * dy + dx * dx + dz * dz <= POINT_TOLERANCE * POINT_TOLERANCE
}

/// How many knots next to the `i`th are within the tolerance of it, the `i`th included.
fn multiplicity_at(knots: &[f64], tolerance: f64, i: usize) -> usize {
    let k = knots[i];
    let mut m = 0;
    for &x in &knots[i..] {
        if tolerance <= (k - x).abs() {
            break;
        }
        m += 1;
    }
    for &x in knots[..i].iter().rev() {
        if tolerance <= (k - x).abs() {
            return m;
        }
        m += 1;
    }
    m
}

/// The distinct knot values (the last of each run) and how many times each repeats.
fn distinct(knots: &[f64], tolerance: f64) -> (Vec<f64>, Vec<usize>) {
    let mut values = Vec::new();
    let mut counts = Vec::new();
    let mut run = 1;
    for i in 1..knots.len() {
        // Neighbours are one value only when their difference is ordered within the
        // tolerance: a NaN difference or tolerance starts a new value.
        if tolerance >= (knots[i] - knots[i - 1]).abs() {
            run += 1;
        } else {
            values.push(knots[i - 1]);
            counts.push(run);
            run = 1;
        }
    }
    values.push(knots[knots.len() - 1]);
    counts.push(run);
    (values, counts)
}

/// The knot repair; false when the knots are refused.
pub(crate) fn repair_knots(degree: usize, knots: &mut [f64], tolerance: f64) -> bool {
    if degree < 1 || knots.is_empty() {
        return false;
    }
    let p = degree;
    let (mut values, mut counts) = distinct(knots, tolerance);
    if values.len() < 2 {
        return false;
    }
    let last = counts.len() - 1;
    let over = (0..counts.len()).any(|j| {
        (j == 0 && p + 1 < counts[0])
            || (j == last && p + 1 < counts[j])
            || (j != 0 && j == last && p < counts[j])
    });
    if !over {
        return true;
    }
    let mut moved = false;
    if p + 1 < counts[0] {
        moved = true;
        let mid = (values[1] + values[0]) * 0.5;
        for k in &mut knots[p + 1..counts[0]] {
            *k = mid;
        }
    }
    let n = values.len();
    let len = knots.len();
    if p + 1 < counts[last] {
        let mid = (values[n - 2] + values[n - 1]) * 0.5;
        for u in p + 1..counts[last] {
            knots[len - 1 - u] = mid;
        }
        (values, counts) = distinct(knots, tolerance);
    } else if moved {
        (values, counts) = distinct(knots, tolerance);
    }
    let mut start = counts[0];
    if values.len() > 2 {
        for j in 1..values.len() - 1 {
            let m = counts[j];
            if p < m {
                let share = (values[j + 1] - values[j]) / ((m - p + 1) as f64);
                let step = if share <= tolerance * 10.0 {
                    share
                } else {
                    tolerance * 10.0
                };
                for t in p..m {
                    knots[start + t] += ((t - p + 1) as f64) * step;
                }
            }
            start += m;
        }
    }
    true
}

/// The spline's curve, or `None` when the reader refuses its data.
#[allow(clippy::too_many_arguments)]
pub(crate) fn build(
    degree: usize,
    rational: bool,
    closed: bool,
    periodic: bool,
    points: &[[f64; 3]],
    knots: &[f64],
    knot_tolerance: f64,
    weights: &[f64],
) -> Option<Curve> {
    let p = degree;
    let tol = if 0.0 < knot_tolerance {
        knot_tolerance
    } else {
        GLOBAL_KNOT_TOLERANCE
    };
    let ncp = points.len();
    let mut n = knots.len();
    if n == 0 {
        return None;
    }
    let mut first = multiplicity_at(knots, tol, 0);
    let mut last = multiplicity_at(knots, tol, n - 1);
    let mut stripped: Option<Vec<f64>> = None;
    if closed
        && periodic
        && !rational
        && first == p + 1
        && first == last
        && 3 < ncp
        && n == 2 * p + 1 + ncp
    {
        stripped = Some(knots[p..n - p].to_vec());
        n -= 2 * p;
        first = 1;
        last = 1;
    }
    let counts_fit = n == ncp + 1 + p || (periodic && ncp <= n && n <= ncp + 1);
    if !counts_fit || (rational && weights.len() != ncp) {
        return None;
    }
    if first == n {
        if ncp == 0 {
            return None;
        }
        let a = points[0];
        let line = [
            [a[0] + 0.0, a[1] + 0.0, a[2] + 0.0],
            [a[0] + 0.0, a[1] + 0.0, a[2] + 1.0],
        ];
        return build(
            1,
            false,
            false,
            false,
            &line,
            &[0.0, 0.0, 1.0, 1.0],
            0.0,
            &[],
        );
    }
    for i in 0..n {
        if (first <= i && i + last < n && multiplicity_at(knots, tol, i) > p + 1)
            || (i != 0 && knots[i] < knots[i - 1])
        {
            return None;
        }
    }
    if rational {
        if weights.iter().any(|w| w.abs() < POINT_TOLERANCE) {
            return None;
        }
        Some(define(p, knots, tol, points, Some(weights), periodic))
    } else {
        let k = stripped.as_deref().unwrap_or(knots);
        Some(define(p, k, tol, points, None, periodic))
    }
}

/// The curve's data stored as the reader's curve stores it.
fn define(
    p: usize,
    knots: &[f64],
    tol: f64,
    points: &[[f64; 3]],
    weights: Option<&[f64]>,
    periodic_flag: bool,
) -> Curve {
    let _ = periodic_flag;
    let ncp = points.len();
    let weights = weights.filter(|w| w.len() == ncp);
    let premultiplied = |pts: &[[f64; 3]], w: &[f64]| -> Vec<[f64; 3]> {
        pts.iter()
            .zip(w)
            .map(|(q, &w)| [q[0] * w, q[1] * w, q[2] * w])
            .collect()
    };
    let n = knots.len();
    let mut curve = Curve {
        degree: p,
        knots: knots.to_vec(),
        knot_tolerance: tol,
        stored: points.to_vec(),
        weights: weights.map(<[f64]>::to_vec).unwrap_or_default(),
        rational: weights.is_some(),
        periodic: false,
    };
    if ncp + 1 == n {
        curve.periodic = true;
    } else if ncp == n {
        curve.stored.pop();
        curve.weights.pop();
        curve.periodic = true;
    } else if p + 1 + ncp == n {
        let clamped = 2 * (p + 1) <= n
            && p < multiplicity_at(knots, tol, 0)
            && p < multiplicity_at(knots, tol, n - 1);
        if !clamped {
            return unclamped(p, knots, points, weights, GLOBAL_KNOT_TOLERANCE);
        }
    }
    if curve.rational() {
        curve.stored = premultiplied(&curve.stored, &curve.weights);
    }
    curve
}

/// An unclamped curve clamped to its domain: padded with degree + 1 knots and zero points
/// (weights of one) at each end, its domain ends inserted degree times, the padding cut.
fn unclamped(
    p: usize,
    knots: &[f64],
    points: &[[f64; 3]],
    weights: Option<&[f64]>,
    tol: f64,
) -> Curve {
    let n = knots.len();
    let mut k = Vec::with_capacity(n + 2 * (p + 1));
    k.extend(std::iter::repeat_n(knots[0] - 1.0, p + 1));
    k.extend_from_slice(knots);
    k.extend(std::iter::repeat_n(knots[n - 1] + 1.0, p + 1));
    let mut pts: Vec<[f64; 4]> = Vec::with_capacity(points.len() + 2 * (p + 1));
    pts.extend(std::iter::repeat_n([0.0; 4], p + 1));
    for (i, q) in points.iter().enumerate() {
        pts.push([q[0], q[1], q[2], weights.map_or(1.0, |w| w[i])]);
    }
    pts.extend(std::iter::repeat_n([0.0; 4], p + 1));
    if weights.is_some() {
        for q in pts.iter_mut().take(p + 1) {
            q[3] = 1.0;
        }
        let len = pts.len();
        for q in pts.iter_mut().skip(len - (p + 1)) {
            q[3] = 1.0;
        }
    }
    let mut c = Work {
        p,
        knots: k,
        tol,
        pts,
    };
    let start = knots[p];
    let end = knots[n - 1 - p];
    let before = c.knots.len();
    c.insert(start, p);
    let mid = c.knots.len();
    c.insert(end, p);
    let head = mid - before + p;
    let tail = c.knots.len() + p - mid;
    let len = c.knots.len();
    c.knots.drain(len - tail - 1..len);
    c.knots.drain(0..=head);
    let np = c.pts.len();
    c.pts.drain(np - tail - 1..np);
    c.pts.drain(0..=head);
    Curve {
        degree: p,
        knots: c.knots,
        knot_tolerance: GLOBAL_KNOT_TOLERANCE,
        stored: c.pts.iter().map(|q| [q[0], q[1], q[2]]).collect(),
        weights: if weights.is_some() {
            c.pts.iter().map(|q| q[3]).collect()
        } else {
            Vec::new()
        },
        rational: weights.is_some(),
        periodic: false,
    }
}

/// A curve being refined: its knots and its points with their weights.
struct Work {
    p: usize,
    knots: Vec<f64>,
    tol: f64,
    pts: Vec<[f64; 4]>,
}

impl Work {
    /// The span the reader's search finds for a parameter.
    fn span(&self, u: f64) -> usize {
        let k = &self.knots;
        let order = self.p as i64 + 1;
        let mut lo = order - 1;
        let mut hi = k.len() as i64 - order;
        let mut mid = (hi + lo) / 2;
        while lo < hi {
            if k[mid as usize] <= u {
                if u < k[mid as usize + 1] {
                    break;
                }
                lo = mid + 1;
            } else {
                hi = mid - 1;
            }
            mid = (hi + lo) / 2;
        }
        (mid.max(0) as usize).min(k.len() - 2)
    }

    /// Inserts a knot `r` times (fewer when it would repeat more than the order).
    fn insert(&mut self, u: f64, r: usize) {
        let p = self.p;
        let order = p + 1;
        let span = self.span(u);
        let k = &self.knots;
        let s = if (u - k[span]).abs() <= self.tol {
            multiplicity_at(k, self.tol, span)
        } else if (u - k[span + 1]).abs() <= self.tol {
            multiplicity_at(k, self.tol, span + 1)
        } else {
            0
        };
        if order <= s {
            return;
        }
        let r = r.min(order - s);
        let times = if r == order { p } else { r };
        self.pts = boehm(&self.pts, &self.knots, p, span, 0, u, times);
        self.knots
            .splice(span + 1..span + 1, std::iter::repeat_n(u, times));
        if r == order {
            let q = self.pts[span];
            self.pts.insert(span + 1, q);
            self.knots.insert(span + 1, u);
        }
    }
}

/// The points after inserting `u`, already `s` times a knot, `r` times into span `k` (the
/// NURBS Book's A5.1).
fn boehm(
    pts: &[[f64; 4]],
    knots: &[f64],
    p: usize,
    k: usize,
    s: usize,
    u: f64,
    r: usize,
) -> Vec<[f64; 4]> {
    let np = pts.len();
    let mut q = vec![[0.0; 4]; np + r];
    q[..=k - p].copy_from_slice(&pts[..=k - p]);
    q[k - s + r..np + r].copy_from_slice(&pts[k - s..np]);
    let mut rw: Vec<[f64; 4]> = pts[k - p..=k - s].to_vec();
    let mut l = k - p;
    for j in 1..=r {
        l = k - p + j;
        for i in 0..=p - j - s {
            let alpha = (u - knots[l + i]) / (knots[i + k + 1] - knots[l + i]);
            let a = rw[i];
            let b = rw[i + 1];
            rw[i] = [
                (1.0 - alpha) * a[0] + alpha * b[0],
                (1.0 - alpha) * a[1] + alpha * b[1],
                (1.0 - alpha) * a[2] + alpha * b[2],
                (1.0 - alpha) * a[3] + alpha * b[3],
            ];
        }
        q[l] = rw[0];
        q[k + r - j - s] = rw[p - j - s];
    }
    if l + 1 < k - s {
        q[l + 1..k - s].copy_from_slice(&rw[1..k - s - l]);
    }
    q
}

/// Two vectors equal within the vector tolerance, as the reader compares them.
fn vectors_equal(a: [f64; 3], b: [f64; 3], tolerance: f64) -> bool {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    dy * dy + dx * dx + dz * dz <= tolerance * tolerance
}

/// The vector tolerance of the reader's comparisons.
const VECTOR_TOLERANCE: f64 = 1e-12;

/// Two vectors pointing the same way: each scaled to unit length (when longer than the
/// vector tolerance), and the scaled vectors equal within it.
fn codirectional(a: [f64; 3], b: [f64; 3]) -> bool {
    let unit = |v: [f64; 3]| {
        let len = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
        if len > VECTOR_TOLERANCE {
            let r = 1.0 / len;
            [v[0] * r, v[1] * r, v[2] * r]
        } else {
            v
        }
    };
    let (a, b) = (unit(a), unit(b));
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dy * dy + dx * dx + dz * dz).sqrt() <= VECTOR_TOLERANCE
}

/// Whether the reader takes the curve for degenerate: no knots or control points; a zero
/// first derivative at any knot; or control points that, counting the longest run of
/// equal neighbours, leave the curve with less than one degree of freedom, or exactly one
/// where it doubles back on itself.
fn is_degenerate(curve: &Curve) -> bool {
    if curve.knots.is_empty() || curve.stored.is_empty() {
        return true;
    }
    let mut ev = Evaluator::new(curve);
    let (a, b) = (ev.start_param(), ev.end_param());
    let pa = ev.point(a);
    let pb = ev.point(b);
    let k = &curve.knots;
    // Not at least that long, a NaN length included.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    let short = !((k[0] - k[k.len() - 1]) * 0.0001 <= b - a);
    if short && points_equal(pa, pb) {
        return true;
    }
    let mut d = Evaluator::new(curve);
    for &u in k {
        if vectors_equal(d.derivative(u), [0.0; 3], VECTOR_TOLERANCE) {
            return true;
        }
    }
    let pts = &curve.stored;
    let (mut run, mut longest) = (1usize, 1usize);
    let mut first = true;
    let mut reverses = false;
    let mut prev = [0.0; 3];
    for i in 0..pts.len() - 1 {
        if points_equal(pts[i], pts[i + 1]) {
            run += 1;
            longest = longest.max(run);
            continue;
        }
        let v = [
            pts[i + 1][0] - pts[i][0],
            pts[i + 1][1] - pts[i][1],
            pts[i + 1][2] - pts[i][2],
        ];
        if !first && codirectional(prev, [-v[0], -v[1], -v[2]]) {
            reverses = true;
        }
        first = false;
        run = 1;
        prev = v;
    }
    let free = curve.degree as isize - longest as isize;
    free < 1 || (free == 1 && reverses)
}

/// The clamped curve's knots and points extended past both ends into the unclamped form
/// (the NURBS Book's A12.1, with the reader's indexing at the far end).
fn unclamp(p: usize, u: &mut [f64], pts: &mut [[f64; 3]], w: &mut [f64]) {
    let ncp = pts.len();
    let n = ncp - 1;
    let rational = !w.is_empty();
    for i in 0..p.saturating_sub(1) {
        u[p - 1 - i] = u[p - i] - (u[n - i + 1] - u[n - i]);
        let mut k = p - 1;
        for j in (0..=i).rev() {
            let a = (u[p] - u[k]) / (u[k + i + 2] - u[k]);
            let b = 1.0 - a;
            for c in 0..3 {
                pts[j][c] = (pts[j][c] - a * pts[j + 1][c]) / b;
            }
            if rational {
                w[j] = (w[j] - a * w[j + 1]) / b;
            }
            k = k.wrapping_sub(1);
        }
    }
    u[0] = u[1] - (u[n - p + 2] - u[n - p + 1]);
    for i in 0..p.saturating_sub(1) {
        u[n + i + 2] = (u[i + 1 + p] - u[i + p]) + u[n + i + 1];
        for m in n - i..=n {
            let a = (u[n + 1] - u[m]) / (u[m + i + 2] - u[m]);
            let b = 1.0 - a;
            for c in 0..3 {
                pts[m][c] = (pts[m][c] - b * pts[m - 1][c]) / a;
            }
            if rational {
                w[m] = (w[m] - b * w[m - 1]) / a;
            }
        }
    }
    u[p + ncp] = (u[2 * p] - u[2 * p - 1]) + u[ncp - 1 + p];
}

/// The reader's conversion of a curve to its periodic form. A degenerate or periodic curve
/// is left as it is. One whose ends do not meet is first closed as [`make_closed`] closes
/// it. A closed curve becomes periodic when its unclamped form repeats its first `degree`
/// control points at its end; otherwise it is left as it is.
///
/// A curve with fewer control points than its order is left as it is: there the reader's
/// unclamping reads and writes outside its arrays.
pub(crate) fn make_periodic(curve: &mut Curve) {
    if curve.periodic || is_degenerate(curve) {
        return;
    }
    if !is_closed(curve) {
        make_closed(curve);
    }
    if curve.periodic || curve.stored.len() <= curve.degree {
        return;
    }
    let p = curve.degree;
    let mut u = curve.knots.clone();
    let mut pts = curve.stored.clone();
    let mut w = curve.weights.clone();
    unclamp(p, &mut u, &mut pts, &mut w);
    let ncp = pts.len();
    if (0..p).any(|i| !points_equal(pts[i], pts[ncp - p + i])) {
        return;
    }
    pts.drain(..p);
    if !w.is_empty() {
        w.drain(..p);
    }
    u.truncate(u.len() - p);
    u.drain(..p);
    curve.knots = u;
    curve.stored = pts;
    curve.weights = w;
    curve.periodic = true;
}

/// Whether the reader takes the curve as closed: when it has no control points, is periodic,
/// its start and end points are equal, or, clamped at both ends, its first and last stored
/// control points are.
fn is_closed(curve: &Curve) -> bool {
    let ncp = curve.stored.len();
    if ncp == 0 || curve.periodic {
        return true;
    }
    let (a, b) = Evaluator::new(curve).ends();
    if points_equal(a, b) {
        return true;
    }
    let (k, tol, order) = (&curve.knots, curve.knot_tolerance, curve.degree + 1);
    !k.is_empty()
        && order <= multiplicity_at(k, tol, 0)
        && order <= multiplicity_at(k, tol, k.len() - 1)
        && points_equal(curve.stored[0], curve.stored[ncp - 1])
}

/// The reader's closing of a curve whose ends do not meet: the control points equal to the
/// first are dropped from the start (after the first) and from the end, and when at least
/// the degree and at least three remain, the curve keeps those control points and becomes
/// periodic over the knots 0, 1, ..., one more than their count. Otherwise it is left as it
/// is.
fn make_closed(curve: &mut Curve) {
    let ncp = curve.stored.len();
    if ncp == 0 {
        return;
    }
    let first = curve.stored[0];
    let lead = (1..ncp.saturating_sub(1))
        .take_while(|&i| points_equal(curve.stored[i], first))
        .count();
    let trail = (1..ncp)
        .rev()
        .take_while(|&i| points_equal(curve.stored[i], first))
        .count();
    let left = ncp as i64 - trail as i64 - lead as i64;
    if left < curve.degree as i64 || left < 3 {
        return;
    }
    curve.stored.drain(..lead);
    curve.stored.truncate(curve.stored.len() - trail);
    if curve.rational() {
        curve.weights.drain(..lead);
        curve.weights.truncate(curve.weights.len() - trail);
    }
    curve.knots = (0..=curve.stored.len()).map(|i| i as f64).collect();
    curve.periodic = true;
}

/// A periodic curve in its ordinary clamped form: its knot vector extended by the knot
/// spans a period away and its last `degree` control points repeated at its start, then
/// clamped to its domain. Any other curve is given back as it is.
///
/// The reader repeats the control points by putting a copy of the point at index m - 1 of
/// its growing array (m the control point count) in front, `degree` times, so with fewer
/// control points than the degree they repeat cyclically.
/// Its knot spans then come from outside its knot array; here they repeat cyclically too,
/// which gives the reader's result whenever that does not depend on them, as with a single
/// control point.
pub(crate) fn make_non_periodic(curve: &Curve) -> Curve {
    let p = curve.degree;
    let k = &curve.knots;
    let n = k.len();
    if !curve.periodic
        || curve.stored.is_empty()
        || n < 2
        || (2 * (p + 1) <= n
            && p < multiplicity_at(k, curve.knot_tolerance, 0)
            && p < multiplicity_at(k, curve.knot_tolerance, n - 1))
    {
        return curve.clone();
    }
    let spans = n - 1;
    let span = |j: isize| {
        let j = j.rem_euclid(spans as isize) as usize;
        k[j + 1] - k[j]
    };
    let mut long: Vec<f64> = k.clone();
    for i in 0..p {
        long.insert(0, long[0] - span(n as isize - 2 - i as isize));
    }
    for i in 0..p {
        let end = long[long.len() - 1];
        long.push(end + span(i as isize));
    }
    let m = curve.stored.len();
    let at = |i: usize| (m as isize - p as isize + i as isize).rem_euclid(m as isize) as usize;
    let mut pts: Vec<[f64; 3]> = (0..p).map(|i| curve.stored[at(i)]).collect();
    pts.extend_from_slice(&curve.stored);
    let weights = if curve.rational() {
        let mut w: Vec<f64> = (0..p).map(|i| curve.weights[at(i)]).collect();
        w.extend_from_slice(&curve.weights);
        Some(w)
    } else {
        None
    };
    let mut out = unclamped(p, &long, &pts, weights.as_deref(), curve.knot_tolerance);
    out.knot_tolerance = curve.knot_tolerance;
    out
}
