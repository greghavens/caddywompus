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

/// The global knot tolerance.
pub(crate) const GLOBAL_KNOT_TOLERANCE: f64 = 1e-9;

/// The point tolerance of the reader's equality tests.
pub(crate) const POINT_TOLERANCE: f64 = 1e-10;

/// A NURBS curve as the reader stores it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Curve {
    pub degree: usize,
    pub knots: Vec<f64>,
    /// The tolerance its knots are compared with.
    pub knot_tolerance: f64,
    /// The control points as stored: multiplied by their weights when rational.
    pub stored: Vec<[f64; 3]>,
    /// The weights (empty when not rational).
    pub weights: Vec<f64>,
    /// Rational: weights kept with the control points (a rational curve of no control
    /// points has none).
    pub rational: bool,
    /// Kept in the periodic form.
    pub periodic: bool,
}

impl Curve {
    pub(crate) fn rational(&self) -> bool {
        self.rational
    }

    /// A control point as the reader gives it back: divided by its weight when rational.
    pub(crate) fn control_point(&self, i: usize) -> [f64; 3] {
        let p = self.stored[i];
        if self.rational() {
            let w = self.weights[i];
            [p[0] / w, p[1] / w, p[2] / w]
        } else {
            p
        }
    }
}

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

/// A knot or a stored value, or NaN outside the array, where the reader reads whatever lies
/// beside it.
fn at(v: &[f64], i: isize) -> f64 {
    let got = usize::try_from(i).ok().and_then(|i| v.get(i).copied());
    #[cfg(test)]
    if got.is_none() {
        READ_OUTSIDE.set(true);
    }
    got.unwrap_or(f64::NAN)
}

#[cfg(test)]
thread_local! {
    /// Set when an evaluation reads outside the curve's arrays, where the reader's result
    /// depends on whatever memory lies there.
    pub(crate) static READ_OUTSIDE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// The curve evaluated the reader's way. The span holding the parameter is loaded into an
/// order × order table per coordinate (the weighted coordinates and, when rational, the
/// weight). At a parameter the span lookup leaves unmoved the point comes from de Boor's
/// triangle; otherwise the span is converted to powers of the distance from the parameter
/// the lookup gave, and evaluated there by Horner's rule.
pub(crate) struct Evaluator<'a> {
    curve: &'a Curve,
    order: usize,
    dims: usize,
    span: Option<usize>,
    table: Vec<f64>,
    centre: f64,
    converted: bool,
}

/// What an evaluator keeps between evaluations: its loaded span and that span's table,
/// converted or not. The reference curve keeps this with the curve, so a later evaluation
/// of the same curve starts from where the last one left it.
#[derive(Clone, Debug)]
pub(crate) struct EvalCache {
    span: Option<usize>,
    table: Vec<f64>,
    centre: f64,
    converted: bool,
}

impl<'a> Evaluator<'a> {
    /// What this evaluator has loaded, to carry on with later on the same curve.
    pub(crate) fn into_cache(self) -> EvalCache {
        EvalCache {
            span: self.span,
            table: self.table,
            centre: self.centre,
            converted: self.converted,
        }
    }

    /// An evaluator of `curve` that starts from what an earlier one on it had loaded.
    pub(crate) fn resume(curve: &'a Curve, cache: EvalCache) -> Self {
        let mut ev = Evaluator::new(curve);
        if cache.table.len() == ev.table.len() {
            ev.span = cache.span;
            ev.table = cache.table;
            ev.centre = cache.centre;
            ev.converted = cache.converted;
        }
        ev
    }

    pub(crate) fn new(curve: &'a Curve) -> Self {
        let order = curve.degree + 1;
        let dims = if curve.rational() { 4 } else { 3 };
        Evaluator {
            curve,
            order,
            dims,
            span: None,
            table: vec![0.0; dims * order * order],
            centre: 0.0,
            converted: false,
        }
    }

    fn knot(&self, i: isize) -> f64 {
        at(&self.curve.knots, i)
    }

    /// The first parameter of the curve's domain.
    pub(crate) fn start_param(&self) -> f64 {
        if self.curve.periodic {
            self.curve.knots[0]
        } else {
            self.curve.knots[self.order - 1]
        }
    }

    /// The last parameter of the curve's domain.
    pub(crate) fn end_param(&self) -> f64 {
        let k = &self.curve.knots;
        if self.curve.periodic {
            k[k.len() - 1]
        } else {
            k[k.len() - self.order]
        }
    }

    /// The parameter the span lookup uses: `u`, or just inside the domain's ends.
    fn interval_param(&self, u: f64) -> f64 {
        let k = &self.curve.knots;
        let (i8, i6) = if self.curve.periodic {
            (0, k.len() - 1)
        } else {
            (self.order - 1, k.len() - self.order)
        };
        let (lo, hi) = (k[i8], k[i6]);
        let half = (hi - lo) * 0.5;
        let step = if half <= 1e-8 { half } else { 1e-8 };
        if lo <= u {
            if hi <= u {
                let v = hi - step;
                if v == hi {
                    for j in (0..i6).rev() {
                        if k[j] != hi {
                            return (hi + k[j]) * 0.5;
                        }
                    }
                }
                return v;
            }
            u
        } else {
            let v = step + lo;
            if v == lo {
                for &kj in &k[i8 + 1..] {
                    if kj != lo {
                        return (lo + kj) * 0.5;
                    }
                }
            }
            v
        }
    }

    /// The span `u` falls in: the reader's binary search over the knots, clamped.
    fn interval(&self, u: f64) -> usize {
        let k = &self.curve.knots;
        let order = if self.curve.periodic {
            1
        } else {
            self.order as isize
        };
        let mut lo = order - 1;
        let mut hi = k.len() as isize - order;
        let mut mid = (hi + lo).div_euclid(2);
        while lo < hi {
            if self.knot(mid) <= u {
                if u < self.knot(mid + 1) {
                    break;
                }
                lo = mid + 1;
            } else {
                hi = mid - 1;
            }
            mid = (hi + lo).div_euclid(2);
        }
        (mid.max(0) as usize).min(k.len().saturating_sub(2))
    }

    fn outside(&self, v: f64) -> bool {
        match self.span {
            None => true,
            Some(s) => v < self.knot(s as isize) || self.knot(s as isize + 1) <= v,
        }
    }

    /// The local knot `j` of the loaded span: past either end of a periodic curve's knots,
    /// the knot a period away, shifted by the period.
    fn local(&self, j: usize) -> f64 {
        let s = self.span.expect("a span is loaded");
        let g = s as isize - self.curve.degree as isize + j as isize;
        let k = &self.curve.knots;
        let last = k.len() as isize - 1;
        if self.curve.periodic {
            if g < 0 {
                return (k[0] + self.knot(last + g)) - k[last as usize];
            }
            if g > last {
                return (self.knot(g - last) - k[0]) + k[last as usize];
            }
        }
        self.knot(g)
    }

    fn set_span(&mut self, u: f64) {
        let s = self.interval(u);
        self.span = Some(s);
        let k = self.order;
        let kk = k * k;
        let base = s as isize - self.curve.degree as isize;
        self.table.iter_mut().for_each(|x| *x = 0.0);
        let count = self.curve.stored.len() as isize;
        for j in 0..k {
            let mut i = base + j as isize;
            if self.curve.periodic && i < 0 {
                i += count;
            }
            let pole = usize::try_from(i)
                .ok()
                .and_then(|i| self.curve.stored.get(i).copied());
            #[cfg(test)]
            if pole.is_none() {
                READ_OUTSIDE.set(true);
            }
            for c in 0..3 {
                self.table[c * kk + j] = pole.map_or(0.0, |q| q[c]);
            }
            if self.dims == 4 {
                self.table[3 * kk + j] = at(&self.curve.weights, i);
            }
        }
        self.converted = false;
    }

    /// De Boor's triangle at `u`; its last entry is the point.
    fn de_boor(&mut self, u: f64) {
        let k = self.order;
        let kk = k * k;
        for c in 0..self.dims {
            let m = c * kk;
            for r in 1..k {
                for j in r..k {
                    let t = self.local(j);
                    let a = (u - t) / (self.local(j + k - r) - t);
                    self.table[m + r * k + j] = (1.0 - a) * self.table[m + (r - 1) * k + j - 1]
                        + a * self.table[m + (r - 1) * k + j];
                }
            }
        }
        self.converted = false;
    }

    /// The span converted to powers of the distance from `centre`.
    fn convert(&mut self, centre: f64) {
        let k = self.order;
        let kk = k * k;
        for c in 0..self.dims {
            let m = c * kk;
            for r in 1..k {
                for j in r..k {
                    let d = self.local(j + k - r) - self.local(j);
                    self.table[m + r * k + j] = if 1e-8 <= d.abs() {
                        (self.table[m + (r - 1) * k + j] - self.table[m + (r - 1) * k + j - 1]) / d
                    } else {
                        0.0
                    };
                }
            }
        }
        for r in 1..k {
            for j in r..k {
                let t = self.local(j);
                for c in 0..self.dims {
                    let m = c * kk;
                    self.table[m + j * k + j - r] = (centre - t)
                        * self.table[m + j * k + j - r + 1]
                        + self.table[m + (j - 1) * k + j - r];
                }
            }
        }
        if k >= 3 {
            let mut mult = (k - 1) as i32;
            let mut i6 = (k - 1) as i32 - (k - 2) as i32;
            for i22 in (1..=k - 2).rev() {
                i6 += 1;
                for c in 0..self.dims {
                    self.table[c * kk + (k - 1) * k + i22] *= f64::from(mult);
                }
                mult = mult * i22 as i32 / i6;
            }
        }
        self.centre = centre;
        self.converted = true;
    }

    /// Derivative `d` of each coordinate of the converted span at `u`.
    fn horner(&self, u: f64, d: usize) -> [f64; 4] {
        let k = self.order;
        let kk = k * k;
        let n = k - 1;
        let mut out = [0.0; 4];
        if d >= k {
            return out;
        }
        for (c, o) in out.iter_mut().enumerate().take(self.dims) {
            let row = &self.table[c * kk + n * k..c * kk + n * k + k];
            if u == self.centre {
                let f: i32 = (2..=d as i32).product();
                *o = f64::from(f) * row[d];
                continue;
            }
            let x = u - self.centre;
            let mut f: i32 = (0..d as i32).map(|i| n as i32 - i).product();
            let mut acc = f64::from(f) * row[n];
            let mut i17 = n as i32;
            for j in (d..n).rev() {
                f = (i17 - d as i32) * f / i17;
                i17 -= 1;
                acc = f64::from(f) * row[j] + acc * x;
            }
            *o = acc;
        }
        out
    }

    /// A periodic curve's parameter brought within a period of its domain.
    fn bring_to_bounds(&self, mut u: f64) -> f64 {
        if self.curve.periodic {
            let (lo, hi) = (self.start_param(), self.end_param());
            let period = hi - lo;
            // the domain must have length for the period to bring anything within it
            if period.is_nan() || period <= 0.0 || !u.is_finite() {
                return u;
            }
            while hi.abs() * 5.0 * f64::EPSILON + hi < u {
                u -= period;
            }
            while u < lo - lo.abs() * 5.0 * f64::EPSILON {
                u += period;
            }
        }
        u
    }

    /// The point at `u`.
    pub(crate) fn point(&mut self, u: f64) -> [f64; 3] {
        let u = self.bring_to_bounds(u);
        let w = self.interval_param(u);
        if self.outside(w) {
            self.set_span(w);
        }
        let k = self.order;
        let kk = k * k;
        if u == w {
            self.de_boor(u);
            let last = (k - 1) * (k + 1);
            let wt = if self.dims == 4 {
                self.table[3 * kk + last]
            } else {
                1.0
            };
            return std::array::from_fn(|c| self.table[c * kk + last] / wt);
        }
        if !self.converted {
            self.convert(w);
        }
        let h = self.horner(u, 0);
        if self.dims == 4 {
            let r = 1.0 / h[3];
            [r * h[0], r * h[1], r * h[2]]
        } else {
            [h[0], h[1], h[2]]
        }
    }

    /// The curve's start and end points.
    pub(crate) fn ends(&mut self) -> ([f64; 3], [f64; 3]) {
        let a = self.point(self.start_param());
        let b = self.point(self.end_param());
        (a, b)
    }

    /// The point at `u` from the span's power form (converted, when it is not yet, about
    /// the parameter the span lookup gives), as the evaluation that can also give
    /// derivatives computes it: no shortcut through the knot table at a span's start.
    pub(crate) fn position(&mut self, u: f64) -> [f64; 3] {
        let u = self.bring_to_bounds(u);
        let w = self.interval_param(u);
        if self.outside(w) {
            self.set_span(w);
        }
        if !self.converted {
            self.convert(w);
        }
        let h = self.horner(u, 0);
        if self.dims == 4 {
            let r = 1.0 / h[3];
            [r * h[0], r * h[1], r * h[2]]
        } else {
            [h[0], h[1], h[2]]
        }
    }

    /// The first derivative at `u`, from the span's power form (converted, when it is not
    /// yet, about the parameter the span lookup gives).
    pub(crate) fn derivative(&mut self, u: f64) -> [f64; 3] {
        let u = self.bring_to_bounds(u);
        let w = self.interval_param(u);
        if self.outside(w) {
            self.set_span(w);
        }
        if !self.converted {
            self.convert(w);
        }
        let h = self.horner(u, 0);
        let hd = self.horner(u, 1);
        if self.dims == 4 {
            // The point divided by its weight first, then the quotient rule in that order.
            let r = 1.0 / h[3];
            let p: [f64; 3] = std::array::from_fn(|c| r * h[c]);
            std::array::from_fn(|c| r * hd[c] - hd[3] * r * p[c])
        } else {
            [hd[0], hd[1], hd[2]]
        }
    }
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
