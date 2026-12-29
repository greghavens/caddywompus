//! A NURBS curve stored and evaluated span by span, as the reference CAD geometry library
//! stores and evaluates it, and its adaptive polyline sampling.
//!
//! The evaluation loads the span holding a parameter into an order × order table per
//! coordinate and converts it to powers of the distance from a span parameter; the results
//! match the reference library to the bit, which the DXF and DWG spline readers and the
//! drawing renderer rely on.
//!
//! **Sampling.** The curve is sampled between two parameters to a tolerance: starting from
//! the two end points, a parameter interval is split at its middle unless the curve's point
//! there lies within the tolerance of the chord's middle, and the points at 0.6897362819287
//! of the way from each end within the tolerance of the chord's points there. Splitting
//! stops twenty levels down. A [`SampleCache`] keeps the last sampling of a curve and gives
//! it back for a request over the same parameters (each within 1e-10) whose tolerance is
//! between that sampling's and a hundred times it.

/// A NURBS curve as the reader stores it.
#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    /// The degree.
    pub degree: usize,
    /// The knots.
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
    /// Rational: weights kept with the control points.
    pub fn rational(&self) -> bool {
        self.rational
    }

    /// A control point as the reader gives it back: divided by its weight when rational.
    pub fn control_point(&self, i: usize) -> [f64; 3] {
        let p = self.stored[i];
        if self.rational() {
            let w = self.weights[i];
            [p[0] / w, p[1] / w, p[2] / w]
        } else {
            p
        }
    }
}

/// A knot or a stored value, or NaN outside the array, where the reader reads whatever lies
/// beside it.
fn at(v: &[f64], i: isize) -> f64 {
    usize::try_from(i)
        .ok()
        .and_then(|i| v.get(i).copied())
        .unwrap_or(f64::NAN)
}

/// The curve evaluated the reader's way. The span holding the parameter is loaded into an
/// order × order table per coordinate (the weighted coordinates and, when rational, the
/// weight). At a parameter the span lookup leaves unmoved the point comes from de Boor's
/// triangle; otherwise the span is converted to powers of the distance from the parameter
/// the lookup gave, and evaluated there by Horner's rule.
#[derive(Debug)]
pub struct Evaluator<'a> {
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
pub struct EvalCache {
    span: Option<usize>,
    table: Vec<f64>,
    centre: f64,
    converted: bool,
}

impl<'a> Evaluator<'a> {
    /// What this evaluator has loaded, to carry on with later on the same curve.
    pub fn into_cache(self) -> EvalCache {
        EvalCache {
            span: self.span,
            table: self.table,
            centre: self.centre,
            converted: self.converted,
        }
    }

    /// An evaluator of `curve` that starts from what an earlier one on it had loaded.
    pub fn resume(curve: &'a Curve, cache: EvalCache) -> Self {
        let mut ev = Evaluator::new(curve);
        if cache.table.len() == ev.table.len() {
            ev.span = cache.span;
            ev.table = cache.table;
            ev.centre = cache.centre;
            ev.converted = cache.converted;
        }
        ev
    }

    /// An evaluator of `curve` with nothing loaded.
    pub fn new(curve: &'a Curve) -> Self {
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
    pub fn start_param(&self) -> f64 {
        if self.curve.periodic {
            self.curve.knots[0]
        } else {
            self.curve.knots[self.order - 1]
        }
    }

    /// The last parameter of the curve's domain.
    pub fn end_param(&self) -> f64 {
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
    pub fn point(&mut self, u: f64) -> [f64; 3] {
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
    pub fn ends(&mut self) -> ([f64; 3], [f64; 3]) {
        let a = self.point(self.start_param());
        let b = self.point(self.end_param());
        (a, b)
    }

    /// The point at `u` from the span's power form (converted, when it is not yet, about
    /// the parameter the span lookup gives), as the evaluation that can also give
    /// derivatives computes it: no shortcut through the knot table at a span's start.
    pub fn position(&mut self, u: f64) -> [f64; 3] {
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
    pub fn derivative(&mut self, u: f64) -> [f64; 3] {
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

    /// The curve's homogeneous coordinates (`d` = 0) or their `d`th derivative at `u`, from
    /// the span's power form: the weighted point and weight for a rational curve, the point
    /// alone otherwise (the fourth entry then zero).
    pub fn homogeneous(&mut self, u: f64, d: usize) -> [f64; 4] {
        let u = self.bring_to_bounds(u);
        let w = self.interval_param(u);
        if self.outside(w) {
            self.set_span(w);
        }
        if !self.converted {
            self.convert(w);
        }
        self.horner(u, d)
    }

    /// Whether the curve carries weights in its homogeneous coordinates.
    pub fn is_rational(&self) -> bool {
        self.dims == 4
    }
}

/// Where the chord's inner test points lie, as a share of the chord from its nearer end.
const NEAR: f64 = 0.6897362819287;
/// The rest of the chord: 1 − [`NEAR`] as the reference library stores it.
const FAR: f64 = 0.31026371807130004;
/// How many levels an interval is split at most.
const MAX_DEPTH: usize = 20;

/// The distance between two points, summed in the reference library's order.
fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dy * dy + dx * dx + dz * dz).sqrt()
}

/// Samples the curve strictly between `(t1, p1)` and `(t2, p2)` into `out`, in order: the
/// middle is kept, and both halves sampled the same way, unless the curve keeps within the
/// tolerance of the chord there. The points are evaluated in the order the reference
/// library evaluates them, as the evaluator's loaded span carries from one to the next.
fn split(
    ev: &mut Evaluator,
    out: &mut Vec<Sample>,
    (t1, p1): Sample,
    (t2, p2): Sample,
    tolerance: f64,
    depth: usize,
) {
    if depth > MAX_DEPTH {
        return;
    }
    let tm = (t2 + t1) * 0.5;
    let pm = ev.position(tm);
    let chord = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] {
        std::array::from_fn(|c| (a[c] - b[c]) * NEAR + b[c])
    };
    let mid = std::array::from_fn(|c| (p2[c] + p1[c]) * 0.5);
    let flat = distance(pm, mid) < tolerance
        && distance(ev.position(t2 * FAR + t1 * NEAR), chord(p1, p2)) < tolerance
        && distance(ev.position(t1 * FAR + t2 * NEAR), chord(p2, p1)) < tolerance;
    if flat {
        return;
    }
    split(ev, out, (t1, p1), (tm, pm), tolerance, depth + 1);
    out.push((tm, pm));
    split(ev, out, (tm, pm), (t2, p2), tolerance, depth + 1);
}

/// The curve sampled from parameter `a` to `b` to `tolerance`: each sample's parameter and
/// point, in order, `a` first and `b` last.
pub fn sample(curve: &Curve, a: f64, b: f64, tolerance: f64) -> Vec<Sample> {
    let mut ev = Evaluator::new(curve);
    let first = (a, ev.position(a));
    let last = (b, ev.position(b));
    let mut out = vec![first];
    split(&mut ev, &mut out, first, last, tolerance, 1);
    out.push(last);
    out
}

/// A sample: its parameter and point.
pub type Sample = (f64, [f64; 3]);

/// A sampling kept: its parameters, its tolerance and its samples.
#[derive(Clone, Debug)]
struct Kept {
    a: f64,
    b: f64,
    tolerance: f64,
    samples: Vec<Sample>,
}

/// The last sampling of a curve, kept to answer later requests close enough to it.
#[derive(Clone, Debug, Default)]
pub struct SampleCache {
    kept: Option<Kept>,
}

impl SampleCache {
    /// The curve sampled from `a` to `b` to `tolerance`: the kept sampling when it covers
    /// the same parameters (each within 1e-10) and was made to a tolerance between
    /// `tolerance` / 100 and `tolerance`, otherwise a new sampling, which is kept instead.
    pub fn sample(&mut self, curve: &Curve, a: f64, b: f64, tolerance: f64) -> &[Sample] {
        let reuse = matches!(&self.kept, Some(k)
            if (k.a - a).abs() < 1e-10
                && (k.b - b).abs() < 1e-10
                && !(k.tolerance * 100.0 < tolerance || tolerance < k.tolerance));
        if !reuse {
            let samples = sample(curve, a, b, tolerance);
            self.kept = Some(Kept {
                a,
                b,
                tolerance,
                samples,
            });
        }
        self.kept.as_ref().map_or(&[], |k| &k.samples)
    }
    /// The kept sampling's samples (none before the first sampling).
    #[must_use]
    pub fn kept(&self) -> &[Sample] {
        self.kept.as_ref().map_or(&[], |k| &k.samples)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    /// A curve as the reference constructor keeps it: rational only when a weight differs
    /// from one, its control points then multiplied by their weights.
    fn curve(degree: usize, knots: Vec<f64>, points: Vec<[f64; 3]>, weights: Vec<f64>) -> Curve {
        let rational = weights.iter().any(|&w| w != 1.0);
        Curve {
            degree,
            knots,
            knot_tolerance: 1e-9,
            stored: if rational {
                points
                    .iter()
                    .zip(&weights)
                    .map(|(p, &w)| [p[0] * w, p[1] * w, p[2] * w])
                    .collect()
            } else {
                points
            },
            weights: if rational { weights } else { Vec::new() },
            rational,
            periodic: false,
        }
    }

    #[test]
    fn samplings_match_the_recorded_reference_samplings() {
        let text = include_str!("span_sample_vectors.txt");
        let mut lines = text.lines().filter(|l| !l.starts_with('#'));
        let mut cases = 0;
        while let Some(c) = lines.next() {
            let t: Vec<&str> = c.split(' ').collect();
            assert_eq!(t[0], "C");
            let degree: usize = t[1].parse().unwrap();
            let nk: usize = t[2].parse().unwrap();
            let n: usize = t[3].parse().unwrap();
            let v: Vec<f64> = t[4..].iter().map(|s| hex(s)).collect();
            let knots = v[..nk].to_vec();
            let points = (0..n)
                .map(|i| [v[nk + 3 * i], v[nk + 3 * i + 1], v[nk + 3 * i + 2]])
                .collect();
            let weights = v[nk + 3 * n..nk + 4 * n].to_vec();
            let c = curve(degree, knots.clone(), points, weights);
            let mut cache = SampleCache::default();
            for _ in 0..2 {
                let s: Vec<&str> = lines.next().unwrap().split(' ').collect();
                assert_eq!(s[0], "S");
                let tolerance = hex(s[1]);
                let count: usize = s[2].parse().unwrap();
                let r: Vec<f64> = s[3..].iter().map(|x| hex(x)).collect();
                let got = cache.sample(&c, knots[degree], knots[n], tolerance);
                assert_eq!(got.len(), count, "case {cases}");
                for (i, (u, p)) in got.iter().enumerate() {
                    assert_eq!(u.to_bits(), r[i].to_bits(), "case {cases} sample {i}");
                    for k in 0..3 {
                        assert_eq!(
                            p[k].to_bits(),
                            r[count + 3 * i + k].to_bits(),
                            "case {cases} sample {i}"
                        );
                    }
                }
            }
            cases += 1;
        }
        assert_eq!(cases, 99);
    }

    fn line() -> Curve {
        curve(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![[0.0, 0.0, 0.0], [4.0, 0.0, 0.0]],
            vec![1.0, 1.0],
        )
    }

    #[test]
    fn a_curve_within_tolerance_of_its_chord_keeps_its_ends() {
        let got = sample(&line(), 0.0, 1.0, 1e-9);
        assert_eq!(got.len(), 2);
        assert_eq!(got[0], (0.0, [0.0, 0.0, 0.0]));
        assert_eq!(got[1], (1.0, [4.0, 0.0, 0.0]));
    }

    #[test]
    fn splitting_stops_twenty_levels_down() {
        // No distance is below a zero tolerance, so every interval splits to the limit.
        let got = sample(&line(), 0.0, 1.0, 0.0);
        assert_eq!(got.len(), (1 << 20) + 1);
        assert!(got.windows(2).all(|w| w[0].0 < w[1].0));
        assert_eq!(got[1].0, 1.0 / f64::from(1 << 20));
    }

    /// A parabolic arc, whose chord strays most at its middle.
    fn parabola(top: [f64; 3]) -> Curve {
        curve(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![[0.0, 0.0, 0.0], top, [1.0, 0.0, 0.0]],
            vec![1.0, 1.0, 1.0],
        )
    }

    /// How far the arc's middle lies from its chord's middle, computed as the sampler does.
    fn middle_offset(c: &Curve) -> ([f64; 3], [f64; 3]) {
        let mut ev = Evaluator::new(c);
        let a = ev.position(0.0);
        let b = ev.position(1.0);
        let m = ev.position(0.5);
        (m, std::array::from_fn(|k| (b[k] + a[k]) * 0.5))
    }

    #[test]
    fn a_middle_exactly_at_the_tolerance_splits() {
        let c = parabola([0.5, 0.8, 0.0]);
        let (m, mid) = middle_offset(&c);
        let at = distance(m, mid);
        assert!(sample(&c, 0.0, 1.0, at).len() > 2);
        assert_eq!(sample(&c, 0.0, 1.0, at.next_up()).len(), 2);
    }

    #[test]
    fn distances_add_x_to_y_before_z() {
        // Find an arc whose middle offset rounds differently when z is added to x first,
        // and take the larger rounding as the tolerance: the arc splits only when the
        // sampler's own sum is the larger.
        let found = (1..20000).find_map(|i| {
            let f = f64::from(i);
            let c = parabola([0.5 + f * 0.0137, 0.3 + f * 0.0291, f * 0.0173]);
            let (m, mid) = middle_offset(&c);
            let (dx, dy, dz) = (m[0] - mid[0], m[1] - mid[1], m[2] - mid[2]);
            let ours = (dy * dy + dx * dx + dz * dz).sqrt();
            let other = (dy * dy + (dx * dx + dz * dz)).sqrt();
            (ours != other).then_some((c, ours, other))
        });
        let (c, ours, other) = found.expect("an arc whose two sums round apart");
        let got = sample(&c, 0.0, 1.0, ours.max(other)).len();
        if ours < other {
            assert_eq!(got, 2);
        } else {
            assert!(got > 2);
        }
    }

    #[test]
    fn the_cache_answers_tolerances_up_to_a_hundred_times_its_own() {
        // A quarter circle as a rational quadratic.
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let arc = curve(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            vec![1.0, h, 1.0],
        );
        let mut cache = SampleCache::default();
        let fine = cache.sample(&arc, 0.0, 1.0, 1e-4).to_vec();
        assert!(fine.len() > 3);
        assert_eq!(cache.sample(&arc, 0.0, 1.0, 1e-2), &fine[..]);
        assert_eq!(cache.sample(&arc, 5e-11, 1.0, 1e-4), &fine[..]);
        // A hundred times and a bit more, a finer tolerance, and other ends sample anew.
        let coarse = cache.sample(&arc, 0.0, 1.0, 1e-2 * 1.0001).to_vec();
        assert_eq!(coarse, sample(&arc, 0.0, 1.0, 1e-2 * 1.0001));
        assert_ne!(coarse, fine);
        let finer = cache.sample(&arc, 0.0, 1.0, 1e-2).to_vec();
        assert_eq!(finer, sample(&arc, 0.0, 1.0, 1e-2));
        let shifted = cache.sample(&arc, 1e-10, 1.0, 1e-2).to_vec();
        assert_eq!(shifted, sample(&arc, 1e-10, 1.0, 1e-2));
    }
}
