//! Splines: how the reader takes a `<spline>`, the curve it describes, and the polyline
//! the board writer and the board outline sample from it.
//!
//! A spline lies on the dimension layer whatever layer the file gives it. Its control
//! points are its `<vertex>` children, read as plain millimetre numbers: a vertex
//! without a readable `x` is left out, and one without a readable `y` keeps the
//! reader's unset value. A spline left with no vertex is not read at all. Without
//! knots the curve is the cubic Bézier of its four vertices, with unit weights; with
//! knots it is the NURBS of its `degree`, `knots` and `weights`, periodic unless
//! `periodic` is exactly `no`. The counts of knots and points decide what is made: as
//! many of each, a periodic curve as given; the degree and one more knots than points,
//! the curve between its outer knots, closed if periodic and its ends apart by a cubic
//! joined on along the end tangents; one knot more than points, a periodic curve
//! through its points round again; any other count, none.
//!
//! The curve is sampled by halving its parameter range until the curve lies within
//! 0.01 mm of each chord at its middle and at the two points 31 % and 69 % along it;
//! more than 512 samples are replaced by 512 evenly spaced in the parameter. Samples
//! are rounded to whole internal units, halves away from zero.

use super::number::{UNITS_PER_MM, local_mm_text_to_units, mm_text_to_units, units_to_mm_text};
use super::xml::{Element, Node};

/// The layer the reader puts every spline on: dimension.
pub const LAYER: &str = "20";

/// The width a spline keeps when the file gives none the reader takes: 0.1524 mm.
pub const DEFAULT_WIDTH: &str = "0.1524";

/// The value a vertex coordinate keeps when the file gives none the reader takes.
const UNSET: f64 = 2_147_483_647.0;

/// The chord tolerance of the sampling, in mm: a single-precision 0.01.
const TOLERANCE_MM: f64 = 0.009_999_999_776_482_582;

/// The most samples kept before the curve is sampled evenly instead.
const MOST_SAMPLES: usize = 512;

/// The most levels the sampling halves a range.
const MOST_LEVELS: u32 = 20;

/// Where along a chord the two further checks lie, from either end, and the weight
/// the nearer end's parameter takes with the other's weighted by `NEAR`.
const CHECK_AT: f64 = 0.689_736_281_928_7;
const NEAR: f64 = 0.310_263_718_071_300_04;

/// How near two points must be to count as one, in mm: whether a curve is closed, and
/// whether it is continuous across a knot that may be taken out.
const SAME_POINT: f64 = 1e-10;

/// The tolerance two knots are the same within; a span's polynomial treats a smaller
/// knot difference as none, and the sampling halves no range shorter than it.
const KNOT_TOL: f64 = 1e-9;

/// The pivots and eigenvalues the closing segment's least squares treats as zero.
const SOLVE_TOL: f64 = 1e-12;

/// What a control point being worked out by knot insertion holds until then.
const PLACEHOLDER: f64 = -133.0;

/// Applies the reader's rules to a `<spline>`: width, layer and vertices. `false` when
/// no vertex is left and the spline is not read.
pub(crate) fn read(e: &mut Element) -> bool {
    // The width is a length, read with a comma for the decimals too, and kept in the
    // form it is written.
    match e
        .attr("width")
        .and_then(local_mm_text_to_units)
        .filter(|u| (0..=crate::units::WIDTH_LIMIT_U).contains(u))
    {
        Some(u) => e.set_attr("width", units_to_mm_text(u)),
        None => e.set_attr("width", DEFAULT_WIDTH),
    }
    e.set_attr("layer", LAYER);
    e.children.retain(|n| match n {
        Node::Element(v) if v.name == "vertex" => number(v.attr("x")).is_some(),
        _ => true,
    });
    for v in e.elements_mut().filter(|v| v.name == "vertex") {
        if number(v.attr("y")).is_none() {
            v.set_attr("y", "2147483647");
        }
    }
    e.elements().any(|v| v.name == "vertex")
}

/// A number as the reader takes it from attribute text.
fn number(text: Option<&str>) -> Option<f64> {
    text?.trim().parse::<f64>().ok()
}

/// A list of numbers separated by blanks; text that is not a number counts as zero.
fn numbers(text: &str) -> Vec<f64> {
    text.split(' ')
        .filter(|s| !s.is_empty())
        .map(|s| s.trim().parse::<f64>().unwrap_or(0.0))
        .collect()
}

/// A B-spline curve in the plane, in millimetres, as the reference's geometry keeps it.
///
/// The control points of a rational curve are kept multiplied by their weights. A
/// periodic curve keeps as many knots as points, its last point repeating its first;
/// its spans carry on round the end, the knots before the first and after the last
/// being those a period away.
#[derive(Clone, Debug, PartialEq)]
pub struct Curve {
    degree: usize,
    knots: Vec<f64>,
    points: Vec<[f64; 2]>,
    /// One weight per control point for a rational curve, which may keep more; empty
    /// for a non-rational one.
    weights: Vec<f64>,
    rational: bool,
    periodic: bool,
    /// The parameter range, as last set.
    interval: (f64, f64),
}

impl Curve {
    /// The curve of a `<spline>` already read; `None` when its knots, degree and
    /// vertices make no curve, or one whose evaluation would read outside its points,
    /// knots or weights.
    pub fn of(e: &Element) -> Option<Self> {
        let points: Vec<[f64; 2]> = e
            .elements()
            .filter(|v| v.name == "vertex")
            .map(|v| {
                [
                    number(v.attr("x")).unwrap_or(UNSET),
                    number(v.attr("y")).unwrap_or(UNSET),
                ]
            })
            .collect();
        let knots = e.attr("knots").map(numbers).unwrap_or_default();
        if knots.is_empty() {
            // Without knots: the cubic over [0, 1] with four unit weights, never periodic.
            let knots = [0., 0., 0., 0., 1., 1., 1., 1.];
            return Self::build(3, &knots, &points, Some(&[1.0; 4]), false);
        }
        let degree = e.attr("degree")?.trim().parse::<usize>().ok()?;
        let weights = e.attr("weights").map(numbers).unwrap_or_default();
        // `yes` or `no` exactly; anything else keeps the default, periodic.
        let periodic = e.attr("periodic") != Some("no");
        let weights = (!weights.is_empty()).then_some(&weights[..]);
        Self::build(degree, &knots, &points, weights, periodic)
    }

    /// A curve that is not periodic from its degree, knots, points and weights (none for
    /// a non-rational curve), made as [`of`](Self::of) makes one.
    pub fn new(
        degree: usize,
        knots: Vec<f64>,
        points: Vec<(f64, f64)>,
        weights: Vec<f64>,
    ) -> Option<Self> {
        let points: Vec<[f64; 2]> = points.into_iter().map(|(x, y)| [x, y]).collect();
        let weights = (!weights.is_empty()).then_some(&weights[..]);
        Self::build(degree, &knots, &points, weights, false)
    }

    /// The curve the counts of knots and points make, as the reference's constructor
    /// makes it:
    ///
    /// - as many knots as points: a periodic curve as given, or none if not periodic;
    /// - as many knots as points and the degree and one more: the curve as given if its
    ///   knots are clamped (each end knot repeated degree and one times), else the
    ///   curve over the range between its first and last `degree + 1` knots; then, if
    ///   periodic, closed and made periodic;
    /// - one knot more than points: a periodic curve, whatever `periodic` says, built
    ///   from the open curve of its points with the first `degree` repeated and its
    ///   knots carried on a period before and after;
    /// - otherwise none.
    fn build(
        p: usize,
        knots: &[f64],
        pts: &[[f64; 2]],
        weights: Option<&[f64]>,
        periodic: bool,
    ) -> Option<Self> {
        let (n, kc) = (pts.len(), knots.len());
        // A degree this large reads past the knots or points whichever way it is made.
        if p >= kc || weights.is_some_and(|w| w.len() < n) {
            return None;
        }
        let at = |i: usize| -> [f64; 2] {
            match weights {
                Some(w) => [pts[i][0] * w[i], pts[i][1] * w[i]],
                None => pts[i],
            }
        };
        let mut w = Work::new(Self {
            degree: p,
            knots: Vec::new(),
            points: Vec::new(),
            weights: Vec::new(),
            rational: weights.is_some(),
            periodic: false,
            interval: (0.0, 0.0),
        });
        let k = p + 1;
        if n == kc {
            if !periodic {
                return None;
            }
            w.c.knots = knots.to_vec();
            w.c.points = (0..n).map(at).collect();
            w.c.weights = weights.map_or_else(Vec::new, |v| v[..n].to_vec());
            w.c.periodic = true;
            w.c.set_interval()?;
        } else if kc == n + k {
            if kc < 2 * k || multiplicity(knots, 0)? < k || multiplicity(knots, kc - 1)? < k {
                // The points go in as they are given, not times their weights.
                w.set_unclamped(p, knots, pts, weights)?;
            } else {
                w.c.knots = knots.to_vec();
                w.c.points = (0..n).map(at).collect();
                w.c.weights = weights.map_or_else(Vec::new, |v| v[..n].to_vec());
                w.c.set_interval()?;
            }
            if periodic {
                w.make_periodic()?;
            }
        } else if n + 1 == kc {
            if p > n {
                return None;
            }
            let ext_points: Vec<[f64; 2]> = (0..n).chain(0..p).map(at).collect();
            let ext_weights: Option<Vec<f64>> =
                weights.map(|v| (0..n).chain(0..p).map(|i| v[i]).collect());
            let (k0, kl) = (knots[0], knots[kc - 1]);
            let mut ext = vec![0.0; kc + 2 * p];
            ext[p..p + kc].copy_from_slice(knots);
            for j in 1..=p {
                ext[p - j] = ext[p] - (kl - knots[kc - 1 - j]);
                ext[kc + p - 1 + j] = (knots[j] - k0) + kl;
            }
            w.set_unclamped(p, &ext, &ext_points, ext_weights.as_deref())?;
            w.make_periodic()?;
        } else {
            return None;
        }
        Some(w.c)
    }

    fn order(&self) -> usize {
        self.degree + 1
    }

    /// Where the curve's knots put its start: its `degree + 1`-th knot, or a periodic
    /// curve's first.
    fn start_domain(&self) -> Option<f64> {
        if self.periodic {
            self.knots.first().copied()
        } else {
            self.knots.get(self.order() - 1).copied()
        }
    }

    /// Where the curve's knots put its end: its `degree + 1`-th knot from the end, or a
    /// periodic curve's last.
    fn end_domain(&self) -> Option<f64> {
        if self.periodic {
            self.knots.last().copied()
        } else {
            let i = self.knots.len().checked_sub(self.order())?;
            self.knots.get(i).copied()
        }
    }

    fn set_interval(&mut self) -> Option<()> {
        self.interval = (self.start_domain()?, self.end_domain()?);
        Some(())
    }

    /// A parameter of a periodic curve brought into its knots' range by whole periods;
    /// any parameter of another curve as it is.
    fn bring(&self, mut t: f64) -> f64 {
        if !self.periodic {
            return t;
        }
        let (Some(s), Some(e)) = (self.start_domain(), self.end_domain()) else {
            return t;
        };
        let period = self.interval.1 - self.interval.0;
        // Where a period moves `t` no more, the reference would go round for ever.
        while e.abs() * 5.0 * f64::EPSILON + e < t && t - period != t {
            t -= period;
        }
        while t < s - s.abs() * 5.0 * f64::EPSILON && t + period != t {
            t += period;
        }
        t
    }

    /// The parameter that picks the span for `t`: `t` itself inside the range, else just
    /// inside the end it passed (the middle of the span there if that is shorter).
    fn interval_param(&self, t: f64) -> Option<f64> {
        let k = &self.knots;
        let n = k.len();
        let (first, last) = if self.periodic {
            (0, n.checked_sub(1)?)
        } else {
            (self.order() - 1, n.checked_sub(self.order())?)
        };
        let (lo, hi) = (*k.get(first)?, *k.get(last)?);
        let half = (hi - lo) * 0.5;
        let eps = if half <= 1e-8 { half } else { 1e-8 };
        if t < lo {
            let v = eps + lo;
            if v == lo
                && let Some(&u) = k[first + 1..].iter().find(|&&u| u != lo)
            {
                return Some((lo + u) * 0.5);
            }
            Some(v)
        } else if hi <= t {
            let v = hi - eps;
            if v == hi
                && let Some(&u) = k[..last].iter().rev().find(|&&u| u != hi)
            {
                return Some((hi + u) * 0.5);
            }
            Some(v)
        } else {
            Some(t)
        }
    }

    /// The knots of the span picked for `s`, `2 * degree + 1` of them from the span's
    /// first control point's, carried on a period past either end of a periodic curve.
    fn span_knots(&self, s: f64) -> Option<(usize, Vec<f64>)> {
        let b = self.bring(s);
        let p = self.degree;
        let o = if self.periodic { 1 } else { p + 1 };
        let i = interval_index(&self.knots, o, b)?;
        let first = i as isize - p as isize;
        let top = first + 2 * p as isize;
        let last = self.knots.len() as isize - 1;
        let (k0, kl) = (self.knots[0], self.knots[last as usize]);
        let direct = !self.periodic || (first >= 0 && top - last < 1);
        let knot = |j: isize| -> Option<f64> {
            if direct || (0..=last).contains(&j) {
                usize::try_from(j)
                    .ok()
                    .and_then(|j| self.knots.get(j).copied())
            } else if j < 0 {
                let j = usize::try_from(j + last).ok()?;
                Some((k0 + *self.knots.get(j)?) - kl)
            } else {
                let j = usize::try_from(j - last).ok()?;
                Some((*self.knots.get(j)? - k0) + kl)
            }
        };
        let u = (first..=top).map(knot).collect::<Option<Vec<f64>>>()?;
        Some((i, u))
    }

    /// The span picked for `s` with its polynomial in powers of the distance from `s`.
    fn load(&self, s: f64) -> Option<Span> {
        let p = self.degree;
        let (i, u) = self.span_knots(s)?;
        let first = i as isize - p as isize;
        let last = self.knots.len() as isize - 1;
        let row = (0..=p as isize)
            .map(|j| {
                let mut idx = first + j;
                if self.periodic && idx < 0 {
                    idx += last;
                }
                let idx = usize::try_from(idx).ok()?;
                let q = self.points.get(idx)?;
                let w = if self.rational {
                    *self.weights.get(idx)?
                } else {
                    1.0
                };
                Some([q[0], q[1], w])
            })
            .collect::<Option<Vec<[f64; 3]>>>()?;
        Some(Span {
            lo: self.knots[i],
            hi: self.knots[i + 1],
            about: s,
            coefficients: power_basis(row, &u, s),
        })
    }

    /// The parameter range.
    pub fn interval(&self) -> (f64, f64) {
        self.interval
    }

    /// The point at parameter `t`, worked out afresh; not numbers where the curve
    /// cannot be evaluated there.
    pub fn point(&self, t: f64) -> (f64, f64) {
        Evaluator::default()
            .point(self, t)
            .unwrap_or((f64::NAN, f64::NAN))
    }

    /// The sample parameters, in order, at most 512 of them.
    pub fn sample_parameters(&self) -> Vec<f64> {
        self.sampled(true)
            .unwrap_or_default()
            .into_iter()
            .map(|(t, _)| t)
            .collect()
    }

    /// The samples as parameters and points, taken in the order the reference takes
    /// them so that every span's polynomial is built where the reference builds it;
    /// `None` where the curve cannot be evaluated.
    fn sampled(&self, capped: bool) -> Option<Vec<(f64, (f64, f64))>> {
        let (t0, t1) = self.interval;
        let mut ev = Evaluator::default();
        let p0 = ev.point(self, t0)?;
        let p1 = ev.point(self, t1)?;
        let mut out = vec![(t0, p0)];
        self.halve(&mut ev, (t0, p0), (t1, p1), 1, &mut out)?;
        out.push((t1, p1));
        if capped && out.len() > MOST_SAMPLES {
            // Evenly in the parameter, each step added to the last; a periodic curve
            // leaves out the last sample, its first again.
            let mut even = Evaluator::default();
            let last = MOST_SAMPLES - 1;
            let step = (t1 - t0) / last as f64;
            let mut t = t0;
            out.clear();
            for i in 0..MOST_SAMPLES {
                if i == last {
                    t = t1;
                }
                if !self.periodic || i < last {
                    out.push((t, even.point(self, t)?));
                }
                t += step;
            }
        }
        Some(out)
    }

    /// Splits `[a, b]` at its middle while the curve strays from the chord by the
    /// tolerance or more at the middle, or at either point a little less than a third
    /// of the way in; twenty levels at most, and no range shorter than the knot
    /// tolerance.
    fn halve(
        &self,
        ev: &mut Evaluator,
        a: (f64, (f64, f64)),
        b: (f64, (f64, f64)),
        depth: u32,
        out: &mut Vec<(f64, (f64, f64))>,
    ) -> Option<()> {
        if depth > MOST_LEVELS {
            return Some(());
        }
        let ((t0, p0), (t1, p1)) = (a, b);
        if t1 - t0 < KNOT_TOL || (t1 - t0).is_nan() {
            return Some(());
        }
        let tm = (t1 + t0) * 0.5;
        let pm = ev.point(self, tm)?;
        let off = |p: (f64, f64), x: f64, y: f64| {
            let (dx, dy) = (p.0 - x, p.1 - y);
            (dy * dy + dx * dx).sqrt()
        };
        let flat = if off(pm, (p1.0 + p0.0) * 0.5, (p1.1 + p0.1) * 0.5) < TOLERANCE_MM {
            let pa = ev.point(self, t1 * NEAR + t0 * CHECK_AT)?;
            if off(
                pa,
                (p0.0 - p1.0) * CHECK_AT + p1.0,
                p1.1 + (p0.1 - p1.1) * CHECK_AT,
            ) < TOLERANCE_MM
            {
                let pb = ev.point(self, t0 * NEAR + t1 * CHECK_AT)?;
                off(
                    pb,
                    p0.0 + (p1.0 - p0.0) * CHECK_AT,
                    (p1.1 - p0.1) * CHECK_AT + p0.1,
                ) < TOLERANCE_MM
            } else {
                false
            }
        } else {
            false
        };
        if flat {
            return Some(());
        }
        self.halve(ev, a, (tm, pm), depth + 1, out)?;
        out.push((tm, pm));
        self.halve(ev, (tm, pm), b, depth + 1, out)
    }

    /// The samples in whole internal units, at most 512 of them: what the board writer
    /// and the board shape take. None where the curve cannot be evaluated.
    pub fn samples(&self) -> Vec<(i32, i32)> {
        self.units(true)
    }

    /// Every sample in whole internal units: what the drawing takes.
    pub fn drawn_samples(&self) -> Vec<(i32, i32)> {
        self.units(false)
    }

    fn units(&self, capped: bool) -> Vec<(i32, i32)> {
        self.sampled(capped)
            .unwrap_or_default()
            .into_iter()
            .map(|(_, (x, y))| (to_units(x), to_units(y)))
            .collect()
    }
}

/// The span picked for `t` among knots read with order `o`: a binary search
/// between the `o`-th knot and the `o`-th from the end, kept to a real span.
fn interval_index(k: &[f64], o: usize, t: f64) -> Option<usize> {
    let n = k.len() as isize;
    if n < 2 || o < 1 {
        return None;
    }
    let (mut lo, mut hi) = (o as isize - 1, n - o as isize);
    let mut mid = (hi + lo) / 2;
    while lo < hi {
        let (a, b) = (*k.get(mid as usize)?, *k.get(mid as usize + 1)?);
        if a <= t {
            if t < b {
                break;
            }
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
        mid = (hi + lo) / 2;
    }
    Some(mid.max(0).min(n - 2) as usize)
}

/// How many knots lie within the knot tolerance of knot `i`, counting it, on either
/// side up to the first that does not.
fn multiplicity(k: &[f64], i: usize) -> Option<usize> {
    let v = *k.get(i)?;
    let mut m = 0;
    for u in &k[i..] {
        if KNOT_TOL <= (v - u).abs() {
            break;
        }
        m += 1;
    }
    for u in k[..i].iter().rev() {
        if KNOT_TOL <= (v - u).abs() {
            break;
        }
        m += 1;
    }
    Some(m)
}

/// Removes entries `start` to `end` of `v` the way the reference's arrays do: an `end`
/// at or past the last entry cuts the array to `start` entries. `None` where the
/// reference would make a count it cannot keep.
fn remove_range<T>(v: &mut Vec<T>, start: isize, end: isize) -> Option<()> {
    let count = v.len() as isize;
    if count - 1 <= end {
        v.truncate(usize::try_from(start).ok()?);
        return Some(());
    }
    if start < 0 || start > end + 1 {
        return None;
    }
    v.drain(start as usize..(end + 1) as usize);
    Some(())
}

/// Removes entry `i`; `None` where there is none.
fn remove_at<T>(v: &mut Vec<T>, i: isize) -> Option<()> {
    let i = usize::try_from(i).ok().filter(|&i| i < v.len())?;
    v.remove(i);
    Some(())
}

/// The knots of a curve raised `t` degrees: each run of equal knots repeated `t` more
/// times, in as many knots as the runs between distinct knots allow for.
fn elevated_knots(t: usize, k: &[f64]) -> Option<Vec<f64>> {
    let intervals = (1..k.len())
        .filter(|&i| {
            let d = (k[i] - k[i - 1]).abs();
            d > KNOT_TOL || d.is_nan()
        })
        .count();
    let len = (intervals + 1) * t + k.len();
    let mut out = Vec::with_capacity(len);
    let mut i = 0;
    while i < k.len() {
        let m = multiplicity(k, i)?;
        if m == 0 {
            return None;
        }
        out.extend(std::iter::repeat_n(k[i], m + t));
        i += m;
    }
    if out.len() < len {
        return None;
    }
    out.truncate(len);
    Some(out)
}

/// A span's polynomial in powers of the distance from `s`, lowest first, each term in
/// homogeneous coordinates (x and y as kept, then the weight), from the span's control
/// points `row` and its knots `u`: divided differences, a knot difference under the
/// knot tolerance counting as none, then expanded about `s`.
fn power_basis(row: Vec<[f64; 3]>, u: &[f64], s: f64) -> Vec<[f64; 3]> {
    let k = row.len();
    let mut a = vec![vec![[0.0f64; 3]; k]; k];
    a[0] = row;
    for r in 1..k {
        for j in r..k {
            let du = u[j + k - r] - u[j];
            for d in 0..3 {
                a[r][j][d] = if KNOT_TOL <= du.abs() {
                    (a[r - 1][j][d] - a[r - 1][j - 1][d]) / du
                } else {
                    0.0
                };
            }
        }
    }
    for r in 1..k {
        for j in r..k {
            for d in 0..3 {
                a[j][j - r][d] = (s - u[j]) * a[j][j - r + 1][d] + a[j - 1][j - r][d];
            }
        }
    }
    if k >= 3 {
        let (mut mult, mut div, mut col) = (k - 1, 1usize, k - 2);
        while col >= 1 {
            for v in &mut a[k - 1][col] {
                *v *= mult as f64;
            }
            div += 1;
            let prod = mult * col;
            col -= 1;
            mult = prod / div;
        }
    }
    a.pop().unwrap_or_default()
}

/// The control points of the span whose knots are `u`, of order `k`, from its
/// polynomial `power` in powers of the distance from `mid` (of order `k` or less):
/// the first row of the conversion, in homogeneous coordinates.
fn control_points(power: &[[f64; 3]], k: usize, u: &[f64], mid: f64) -> Vec<[f64; 3]> {
    let mut m = vec![vec![[0.0f64; 3]; k]; k];
    for (c, v) in power.iter().take(k).enumerate() {
        m[k - 1][c] = *v;
    }
    if k > 2 {
        let mut div = (k - 1) as f64;
        let mut col = k - 2;
        let mut by = 2.0;
        let mut left = k - 2;
        while left > 0 {
            for v in &mut m[k - 1][col] {
                *v /= div;
            }
            col -= 1;
            div = (div * left as f64) / by;
            by += 1.0;
            left -= 1;
        }
    }
    for r in (0..k.saturating_sub(1)).rev() {
        let du = u[r + 1];
        for c in (0..=r).rev() {
            for d in 0..3 {
                m[r][c][d] = m[r + 1][c][d] - (mid - du) * m[r + 1][c + 1][d];
            }
        }
    }
    for i in 1..k {
        for c in i..k {
            let (a, b) = (u[k + i - 1], u[c]);
            let r = c - i;
            for d in 0..3 {
                m[r][c][d] = (a - b) * m[r + 1][c][d] + m[r][c - 1][d];
            }
        }
    }
    m.swap_remove(0)
}

/// The span an evaluator last worked in: its knots, the parameter its polynomial is
/// expanded about and the polynomial's coefficients, lowest power first.
struct Span {
    lo: f64,
    hi: f64,
    about: f64,
    coefficients: Vec<[f64; 3]>,
}

impl Span {
    /// The `q`-th derivative of the polynomial at `t` in homogeneous coordinates, each
    /// power's coefficient taken times the factor the derivative gives it; at the
    /// parameter it is expanded about, the term of power `q` alone.
    fn value(&self, t: f64, q: usize) -> [f64; 3] {
        let c = &self.coefficients;
        let k = c.len();
        if q >= k {
            return [0.0; 3];
        }
        if t == self.about {
            let f = (2..=q).product::<usize>() as f64;
            return c[q].map(|x| f * x);
        }
        let h = t - self.about;
        let mut m: usize = (0..q).map(|i| k - 1 - i).product();
        let mut v = c[k - 1].map(|x| m as f64 * x);
        let mut i21 = k - 1;
        for j in (q..k - 1).rev() {
            m = ((i21 - q) * m) / i21;
            i21 -= 1;
            for d in 0..3 {
                v[d] = m as f64 * c[j][d] + v[d] * h;
            }
        }
        v
    }
}

/// Evaluates a curve the way the reference does: a span's polynomial is built in powers
/// of the distance from the parameter that first reached the span, and kept while the
/// parameters asked for stay in that span. The sampling and the closing test each use
/// one of their own; a curve being made keeps one of its own too.
#[derive(Default)]
struct Evaluator {
    span: Option<Span>,
}

impl Evaluator {
    /// The span for `t` and `t` brought into the range. `own` is the curve's own
    /// evaluation, which also loads anew for a parameter that is not a number.
    fn span(&mut self, c: &Curve, t: f64, own: bool) -> Option<(f64, &Span)> {
        let b = c.bring(t);
        let s = c.interval_param(b)?;
        let stale = match &self.span {
            None => true,
            Some(sp) if own => !(sp.lo <= s && s < sp.hi),
            Some(sp) => s < sp.lo || sp.hi <= s,
        };
        if stale {
            self.span = Some(c.load(s)?);
        }
        Some((b, self.span.as_ref()?))
    }

    /// The point at `t`, as the sampling takes it.
    fn point(&mut self, c: &Curve, t: f64) -> Option<(f64, f64)> {
        let rational = c.rational;
        let (b, span) = self.span(c, t, false)?;
        let h = b - span.about;
        let co = &span.coefficients;
        let mut v = *co.last()?;
        for j in (0..co.len() - 1).rev() {
            for d in 0..3 {
                v[d] = v[d] * h + co[j][d];
            }
        }
        Some(if rational {
            let r = 1.0 / v[2];
            (r * v[0], r * v[1])
        } else {
            (v[0], v[1])
        })
    }

    /// The point, the first derivative if asked for, and the weight at `t`, as the
    /// curve's own evaluation takes them.
    fn point_derivative(
        &mut self,
        c: &Curve,
        t: f64,
        derivative: bool,
    ) -> Option<([f64; 2], [f64; 2], f64)> {
        let rational = c.rational;
        let (b, span) = self.span(c, t, true)?;
        let x = span.value(b, 0);
        let (p, w, r) = if rational {
            let r = 1.0 / x[2];
            ([r * x[0], r * x[1]], x[2], r)
        } else {
            ([x[0], x[1]], 1.0, 1.0)
        };
        let mut d = [0.0; 2];
        if derivative {
            let dx = span.value(b, 1);
            d = if rational {
                let dw = dx[2];
                [r * dx[0] - dw * r * p[0], r * dx[1] - dw * r * p[1]]
            } else {
                [dx[0], dx[1]]
            };
        }
        Some((p, d, w))
    }
}

/// A curve being made, with its own evaluation.
struct Work {
    c: Curve,
    own: Evaluator,
}

impl Work {
    fn new(c: Curve) -> Self {
        Self {
            c,
            own: Evaluator::default(),
        }
    }

    fn free(&mut self) {
        self.own.span = None;
    }

    /// Whether the curve ends within [`SAME_POINT`] of where it starts.
    fn is_closed(&self) -> Option<bool> {
        let mut ev = Evaluator::default();
        let a = ev.point(&self.c, self.c.interval.0)?;
        let b = ev.point(&self.c, self.c.interval.1)?;
        let (dx, dy) = (a.0 - b.0, a.1 - b.1);
        Some(dy * dy + dx * dx <= SAME_POINT * SAME_POINT)
    }

    /// The curve of degree `p` over the range between the first and last `p + 1` of
    /// `knots`: the knots and points padded by `p + 1` each end, knots inserted to make
    /// both ends of that range clamped, and the padding cut away.
    fn set_unclamped(
        &mut self,
        p: usize,
        knots: &[f64],
        pts: &[[f64; 2]],
        weights: Option<&[f64]>,
    ) -> Option<()> {
        self.c.degree = p;
        let (first, last) = (*knots.first()?, *knots.last()?);
        let pad = p + 1;
        let mut k = vec![first - 1.0; pad];
        k.extend_from_slice(knots);
        k.extend(std::iter::repeat_n(last + 1.0, pad));
        let mut q = vec![[0.0; 2]; pad];
        q.extend_from_slice(pts);
        q.extend(std::iter::repeat_n([0.0; 2], pad));
        self.c.knots = k;
        self.c.points = q;
        if let Some(w) = weights {
            let mut v = vec![1.0; pad];
            v.extend_from_slice(w);
            v.extend(std::iter::repeat_n(1.0, pad));
            self.c.weights = v;
        }
        self.free();
        let c0 = self.c.knots.len() as isize;
        let end = *knots.get(knots.len().checked_sub(1 + p)?)?;
        self.insert_knot(*knots.get(p)?, p)?;
        let c1 = self.c.knots.len() as isize;
        self.insert_knot(end, p)?;
        let c2 = self.c.knots.len() as isize;
        let p = p as isize;
        let head = (c1 - c0) + p;
        let tail = c2 + p - c1;
        remove_range(&mut self.c.knots, c1 - p - 1, c2 - 1)?;
        remove_range(&mut self.c.knots, 0, head)?;
        let count = self.c.points.len() as isize - tail - 1;
        self.c.points.truncate(usize::try_from(count).ok()?);
        if head < count - 1 {
            self.c.points.drain(..=head as usize);
        } else {
            self.c.points.clear();
        }
        if self.c.rational {
            let wc = self.c.weights.len() as isize;
            remove_range(&mut self.c.weights, wc - tail - 1, wc - 1)?;
            remove_range(&mut self.c.weights, 0, head)?;
        }
        self.c.set_interval()
    }

    /// Inserts knot `t` up to `r` times, short of making it more than `degree + 1`
    /// times over; the new control points by de Boor's corner cutting. Only for a
    /// curve that is not periodic.
    fn insert_knot(&mut self, t: f64, r: usize) -> Option<()> {
        if self.c.periodic {
            return None;
        }
        let p = self.c.degree;
        let k = p + 1;
        let i = interval_index(&self.c.knots, k, t)?;
        let kn = &self.c.knots;
        let m = if KNOT_TOL < (t - kn[i]).abs() {
            if KNOT_TOL < (t - kn[i + 1]).abs() {
                0
            } else {
                multiplicity(kn, i + 1)?
            }
        } else {
            multiplicity(kn, i)?
        };
        if m >= k {
            return Some(());
        }
        let req = if k < m + r { k - m } else { r };
        let ins = if req == k { p } else { req };
        for _ in 0..ins {
            self.c.points.insert(i + 1, [PLACEHOLDER; 2]);
            if self.c.rational {
                self.c.weights.insert(i + 1, PLACEHOLDER);
            }
        }
        // The span's points and knots, cut `ins` times toward `t`.
        let first = i.checked_sub(p)?;
        let mut a = vec![vec![[0.0f64; 3]; k]; k];
        for (j, v) in a[0].iter_mut().enumerate() {
            let q = self.c.points[first + j];
            let w = if self.c.rational {
                self.c.weights[first + j]
            } else {
                1.0
            };
            *v = [q[0], q[1], w];
        }
        let u: Vec<f64> = (0..=2 * p)
            .map(|j| self.c.knots.get(first + j).copied())
            .collect::<Option<_>>()?;
        for s in 1..=ins {
            for j in s..k {
                let alpha = (t - u[j]) / (u[j + k - s] - u[j]);
                for d in 0..3 {
                    a[s][j][d] = (1.0 - alpha) * a[s - 1][j - 1][d] + alpha * a[s - 1][j][d];
                }
            }
        }
        for mm in 0..k + ins {
            let v = if mm < ins {
                a[mm][mm]
            } else if mm + 1 < k {
                a[ins][mm]
            } else {
                a[ins - (mm + 1 - k)][k - 1]
            };
            self.c.points[first + mm] = [v[0], v[1]];
            if self.c.rational {
                self.c.weights[first + mm] = v[2];
            }
        }
        self.free();
        for _ in 0..ins {
            self.c.knots.insert(i + 1, t);
        }
        if req == k {
            let q = self.c.points[i];
            self.c.points.insert(i + 1, q);
            if self.c.rational {
                let w = self.c.weights[i];
                self.c.weights.insert(i + 1, w);
            }
            self.c.knots.insert(i + 1, t);
        }
        Some(())
    }

    /// Takes out knot `t` where the curve is continuous across it: first any repeats of
    /// it beyond `degree + 1`, with a control point each, then, if the points just
    /// before and just after it are within [`SAME_POINT`], one more with the control
    /// point there.
    fn remove_knot(&mut self, t: f64) -> Option<()> {
        if self.c.knots.is_empty()
            || !self.c.knots.iter().any(|u| {
                let d = (u - t).abs();
                d < KNOT_TOL || d.is_nan()
            })
        {
            return Some(());
        }
        let b = self.c.bring(t);
        let periodic = self.c.periodic;
        let p = self.c.degree;
        let k = p + 1;
        let o = if periodic { 1 } else { k };
        let mut i = interval_index(&self.c.knots, o, b + KNOT_TOL)? as isize;
        let mut m = multiplicity(&self.c.knots, i as usize)?;
        if k < m {
            for _ in 0..m - k {
                remove_at(&mut self.c.knots, i)?;
                let at = i - p as isize - 1;
                remove_at(&mut self.c.points, at)?;
                if self.c.rational {
                    remove_at(&mut self.c.weights, at)?;
                }
                i -= 1;
            }
            m = k;
        }
        if m == k {
            let mut dl = 1e-20;
            while b - dl == b {
                dl += dl;
            }
            let left = self.own.point_derivative(&self.c, b - dl, false)?.0;
            let mut dr = 1e-20;
            while dr + b == b {
                dr += dr;
            }
            let right = self.own.point_derivative(&self.c, dr + b, false)?.0;
            let (dx, dy) = (left[0] - right[0], left[1] - right[1]);
            if SAME_POINT * SAME_POINT < dy * dy + dx * dx {
                return Some(());
            }
            remove_at(&mut self.c.knots, i)?;
            let mut at = i - p as isize;
            if periodic && at < 0 {
                at += self.c.points.len() as isize - 1;
            }
            remove_at(&mut self.c.points, at)?;
            if self.c.rational {
                remove_at(&mut self.c.weights, at)?;
            }
        }
        self.free();
        if periodic {
            let q = *self.c.points.first()?;
            *self.c.points.last_mut()? = q;
            if self.c.rational {
                let w = *self.c.weights.first()?;
                *self.c.weights.last_mut()? = w;
            }
        }
        Some(())
    }

    /// Raises the degree by `t`, keeping the curve: each span's polynomial, worked out
    /// about the middle of a span of the new knots, turned into the new control points.
    /// Only for a curve that is not periodic.
    fn elevate_degree(&mut self, t: usize) -> Option<()> {
        if t == 0 {
            return Some(());
        }
        if self.c.periodic {
            return None;
        }
        let old = self.c.clone();
        self.c.degree += t;
        self.free();
        let k = self.c.degree + 1;
        self.c.knots = elevated_knots(t, &old.knots)?;
        let count = self.c.knots.len() as isize - k as isize;
        let n = usize::try_from(count).unwrap_or(0);
        self.c.points.resize(n, [0.0; 2]);
        if self.c.rational {
            self.c.weights.resize(n, 0.0);
        }
        if n == 0 {
            return Some(());
        }
        let (mut acc7, mut filled, mut i6) = (0usize, 0usize, k);
        loop {
            let i9 = i6.checked_sub(1)?;
            let m = multiplicity(&self.c.knots, i9)?;
            let mut acc = acc7 + m;
            if k <= acc || n <= i6 {
                if k < acc {
                    i6 = (i9 + 1).checked_sub(m)?;
                } else {
                    acc7 = acc;
                }
                let idx = if acc <= k { i9 } else { i9.checked_sub(m)? };
                let kn = &self.c.knots;
                let mid = (*kn.get(idx)? + *kn.get(i6)?) * 0.5;
                let (_, u) = self.c.span_knots(mid)?;
                let power = old.load(mid)?.coefficients;
                let row = control_points(&power, k, &u, mid);
                for (j, v) in row[k.checked_sub(acc7)?..].iter().enumerate() {
                    let at = filled + j;
                    *self.c.points.get_mut(at)? = [v[0], v[1]];
                    if self.c.rational {
                        *self.c.weights.get_mut(at)? = v[2];
                    }
                }
                filled += acc7;
                acc = 0;
            }
            acc7 = acc;
            let next = multiplicity(&self.c.knots, i6);
            if filled >= n {
                break;
            }
            i6 += next?;
        }
        Some(())
    }

    /// Makes a curve that is not rational rational with every weight `w`.
    fn make_rational(&mut self, w: f64) {
        if self.c.rational {
            return;
        }
        self.c.weights = vec![w; self.c.points.len()];
        if w != 1.0 {
            for q in &mut self.c.points {
                *q = [q[0] * w, q[1] * w];
            }
        }
        self.c.rational = true;
    }

    /// The cubic from `p0` with tangent `d0` to `p1` with tangent `d1` over `[a, b]`,
    /// its inner control points along the tangents by the length a least squares fit
    /// of `p1 - p0` to the two tangents gives, times 0.64.
    fn hermite(
        p0: [f64; 2],
        d0: [f64; 2],
        p1: [f64; 2],
        d1: [f64; 2],
        a: f64,
        b: f64,
    ) -> Option<Self> {
        let s = tangent_length(p0, d0, p1, d1);
        let s = if s < 0.0 { 4.0 } else { s * 0.64 };
        let mut c = Curve {
            degree: 3,
            knots: vec![a, a, a, a, b, b, b, b],
            points: vec![
                p0,
                [s * d0[0] + p0[0], s * d0[1] + p0[1]],
                [p1[0] - s * d1[0], p1[1] - s * d1[1]],
                p1,
            ],
            weights: Vec::new(),
            rational: false,
            periodic: false,
            interval: (0.0, 0.0),
        };
        c.set_interval()?;
        Some(Self::new(c))
    }

    /// Closes the curve if it is not closed: an end within a hundred times
    /// [`SAME_POINT`] of the start is moved onto it; otherwise the cubic from the end
    /// to the start with the curve's tangents there is joined on, a quadratic curve
    /// raised to a cubic first and the cubic raised to a higher degree.
    fn make_closed(&mut self) -> Option<()> {
        if self.is_closed()? {
            return Some(());
        }
        self.free();
        let (pe, de, _) = self
            .own
            .point_derivative(&self.c, self.c.end_domain()?, true)?;
        let (ps, ds, _) = self
            .own
            .point_derivative(&self.c, self.c.start_domain()?, true)?;
        let (dx, dy) = (pe[0] - ps[0], pe[1] - ps[1]);
        let dist = (dy * dy + dx * dx).sqrt();
        if SAME_POINT * 100.0 <= dist || self.c.points.is_empty() {
            if self.c.degree == 2 {
                self.elevate_degree(1)?;
            }
            let mut h = Self::hermite(pe, de, ps, ds, 0.0, dist)?;
            if self.c.degree > 3 {
                h.elevate_degree(self.c.degree - 3)?;
            }
            self.join_with(h)
        } else {
            let q = self.c.points[0];
            *self.c.points.last_mut()? = q;
            Some(())
        }
    }

    /// Joins `other` on after the curve's end: weights and degrees matched, its knots
    /// after its first `degree + 1` carried on from the curve's last, its points after
    /// the curve's, then the knot at the join taken out where the curve is continuous.
    fn join_with(&mut self, mut other: Work) -> Option<()> {
        // The cubic joined on is never rational.
        if other.c.rational {
            return None;
        }
        if self.c.rational {
            let w = self
                .own
                .point_derivative(&self.c, self.c.end_domain()?, false)?
                .2;
            other.make_rational(w);
        }
        if other.c.degree < self.c.degree {
            other.elevate_degree(self.c.degree - other.c.degree)?;
        } else if self.c.degree < other.c.degree {
            self.elevate_degree(other.c.degree - self.c.degree)?;
        }
        let k = self.c.degree + 1;
        let nk = self.c.knots.len();
        let total = (other.c.knots.len() as isize - k as isize) + nk as isize;
        let total = usize::try_from(total).unwrap_or(0);
        let last = *self.c.knots.last()?;
        let shift = last - *other.c.knots.first()?;
        for idx in nk..total {
            self.c.knots.push(shift + other.c.knots[k + idx - nk]);
        }
        self.c.points.extend_from_slice(&other.c.points);
        if self.c.rational {
            self.c.weights.extend_from_slice(&other.c.weights);
        }
        self.free();
        self.remove_knot(last)?;
        self.c.set_interval()
    }

    /// Makes the curve periodic: closed first, its last `degree` knots dropped, its
    /// first point repeated at the end, and its first knot taken out where it can be.
    fn make_periodic(&mut self) -> Option<()> {
        if self.c.periodic {
            return Some(());
        }
        self.free();
        if !self.is_closed()? {
            self.make_closed()?;
        }
        let keep = self.c.knots.len().saturating_sub(self.c.degree);
        self.c.knots.truncate(keep);
        let q = *self.c.points.first()?;
        self.c.points.push(q);
        if self.c.rational {
            let w = *self.c.weights.first()?;
            self.c.weights.push(w);
        }
        self.c.periodic = true;
        self.free();
        let k0 = *self.c.knots.first()?;
        self.remove_knot(k0)?;
        self.c.set_interval()
    }
}

/// How far along each tangent the closing cubic's inner control points go: the least
/// squares solution `(a, b)` of `a·d0 + b·d1 = p1 - p0`, the smaller of those within
/// [0, 1] if any is, else the smaller of those above 1, else 1 (or -1 when both are
/// negative).
fn tangent_length(p0: [f64; 2], d0: [f64; 2], p1: [f64; 2], d1: [f64; 2]) -> f64 {
    // The normal equations of the three rows x, y and z (z being nought).
    let cols = [[d0[0], d0[1], 0.0], [d1[0], d1[1], 0.0]];
    let rhs = [p1[0] - p0[0], p1[1] - p0[1], 0.0];
    let dot = |a: &[f64; 3], b: &[f64; 3]| {
        let mut s = 0.0;
        for r in 0..3 {
            s += a[r] * b[r];
        }
        s
    };
    let mut n = [[0.0; 2]; 2];
    let mut v = [0.0; 2];
    for i in 0..2 {
        for j in 0..=i {
            n[i][j] = dot(&cols[i], &cols[j]);
            n[j][i] = n[i][j];
        }
        v[i] = dot(&cols[i], &rhs);
    }
    let x = solve(n, v);
    let (a, b) = (x[0], x[1]);
    let (mut lo, mut hi) = (1.0, 1.0);
    if !(a < 0.0 || 1.0 < a) {
        lo = a;
    } else if 1.0 < a {
        hi = a;
    }
    let mut hi2 = hi;
    if !(b < 0.0 || 1.0 < b) {
        lo = if lo <= b { lo } else { b };
    } else if 1.0 < b {
        hi2 = if hi <= b { hi } else { b };
    }
    if 1.0 <= lo {
        if hi2 <= 1.0 {
            if 0.0 <= a || 0.0 <= b { 1.0 } else { -1.0 }
        } else {
            hi2
        }
    } else {
        lo
    }
}

/// Solves the 2×2 system `n·x = v` by LU decomposition with partial pivoting; where a
/// pivot is below [`SOLVE_TOL`], by the eigenvectors of `nᵀn`, those of eigenvalues at
/// or below it left out.
fn solve(n: [[f64; 2]; 2], v: [f64; 2]) -> [f64; 2] {
    if let Some((lu, idx)) = decompose_lu(n) {
        let mut b = v;
        for i in 0..2 {
            let mut sum = b[idx[i]];
            b[idx[i]] = b[i];
            for k in 0..i {
                sum -= lu[i][k] * b[k];
            }
            b[i] = sum / lu[i][i];
        }
        for i in (0..1).rev() {
            let mut sum = b[i];
            for k in i + 1..2 {
                sum -= lu[i][k] * b[k];
            }
            b[i] = sum;
        }
        return b;
    }
    // m = nᵀn and c = nᵀv, column by column.
    let col = |j: usize| [n[0][j], n[1][j]];
    let mut m = [[0.0; 2]; 2];
    let mut c = [0.0; 2];
    for i in 0..2 {
        let ci = col(i);
        m[i][i] = ci[0] * ci[0] + ci[1] * ci[1];
        for j in i + 1..2 {
            let cj = col(j);
            let mut s = 0.0;
            for r in 0..2 {
                s += ci[r] * cj[r];
            }
            m[i][j] = s;
            m[j][i] = s;
        }
        let mut s = 0.0;
        for r in 0..2 {
            s += v[r] * ci[r];
        }
        c[i] = s;
    }
    // The tridiagonal form of a 2×2 matrix is itself: its diagonal, its one
    // off-diagonal element, and no rotation.
    let mut d = [m[0][0], m[1][1]];
    let mut e = [0.0, m[1][0]];
    let mut z = [[1.0, 0.0], [0.0, 1.0]];
    eigen(&mut d, &mut e, &mut z);
    let mut x = [0.0; 2];
    for i in 0..2 {
        if SOLVE_TOL < d[i] {
            let vi = [z[0][i], z[1][i]];
            let mut s = 0.0;
            for r in 0..2 {
                s += c[r] * vi[r];
            }
            let f = s / d[i];
            for r in 0..2 {
                x[r] += f * vi[r];
            }
        }
    }
    x
}

/// The LU decomposition of `a` column by column, the upper part divided by the
/// diagonal, rows swapped to the largest pivot; `None` when a pivot is below
/// [`SOLVE_TOL`].
fn decompose_lu(mut a: [[f64; 2]; 2]) -> Option<([[f64; 2]; 2], [usize; 2])> {
    let mut idx = [0usize; 2];
    let mut imax = 0;
    for j in 0..2 {
        for i in 0..j {
            let mut v = a[i][j];
            for k in 0..i {
                v -= a[i][k] * a[k][j];
            }
            a[i][j] = v / a[i][i];
        }
        let mut max = 0.0f64;
        for i in j..2 {
            let mut v = a[i][j];
            for k in 0..j {
                v -= a[i][k] * a[k][j];
            }
            a[i][j] = v;
            if !(v.abs() < max || v.abs() == max) {
                max = v.abs();
                imax = i;
            }
        }
        if max <= SOLVE_TOL && SOLVE_TOL != max {
            return None;
        }
        idx[j] = imax;
        if j < imax {
            a.swap(j, imax);
        }
    }
    Some((a, idx))
}

/// The eigenvalues `d` and eigenvectors (the columns of `z`) of the symmetric
/// tridiagonal matrix of diagonal `d` and off-diagonal `e[1..]`, by the implicit QL
/// method; gives up after 66 rotations for one eigenvalue.
fn eigen(d: &mut [f64; 2], e: &mut [f64; 2], z: &mut [[f64; 2]; 2]) {
    let n = 2;
    for i in 1..n {
        e[i - 1] = e[i];
    }
    e[n - 1] = 0.0;
    for l in 0..n {
        let mut iter = 0;
        if l + 1 >= n {
            continue;
        }
        loop {
            let mut m = l;
            while m < n - 1 {
                let dd = d[m].abs() + d[m + 1].abs();
                if e[m].abs() + dd == dd {
                    break;
                }
                m += 1;
            }
            if m == l {
                break;
            }
            if iter == 66 {
                return;
            }
            iter += 1;
            let mut g = (d[l + 1] - d[l]) / (e[l] + e[l]);
            let mut r = (g * g + 1.0).sqrt();
            let sr = if g < 0.0 { -r.abs() } else { r.abs() };
            g = e[l] / (sr + g) + (d[m] - d[l]);
            let (mut s, mut c, mut p) = (1.0, 1.0, 0.0);
            let mut i = m as isize - 1;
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
                    break;
                }
                s = f / r;
                c = g / r;
                r = (d[iu] - g2) * s + (c + c) * b;
                p = r * s;
                g = r * c - b;
                d[iu + 1] = g2 + p;
                for row in z.iter_mut() {
                    let fz = row[iu + 1];
                    row[iu + 1] = s * row[iu] + fz * c;
                    row[iu] = c * row[iu] - fz * s;
                }
                i -= 1;
            }
            if r != 0.0 || i < l as isize {
                d[l] -= p;
                e[l] = g;
                e[m] = 0.0;
            }
        }
    }
}

/// Millimetres to whole internal units, halves away from zero; a value beyond the
/// integer range becomes the integer the conversion gives for it, the smallest one.
fn to_units(mm: f64) -> i32 {
    let v = mm * UNITS_PER_MM;
    let r = if v >= 0.0 {
        (v + 0.5).floor()
    } else {
        (v - 0.5).ceil()
    };
    if r >= f64::from(i32::MIN) && r <= f64::from(i32::MAX) {
        r as i32
    } else {
        i32::MIN
    }
}

/// The first and last vertices of a spline in whole internal units: the ends it keeps.
pub fn ends(e: &Element) -> Option<((i32, i32), (i32, i32))> {
    let mut v = e.elements().filter(|v| v.name == "vertex").map(|v| {
        (
            to_units(number(v.attr("x")).unwrap_or(UNSET)),
            to_units(number(v.attr("y")).unwrap_or(UNSET)),
        )
    });
    let first = v.next()?;
    Some((first, v.last().unwrap_or(first)))
}

/// The wires the board writer puts in place of a spline: one per pair of successive
/// samples that differ, with the spline's width and layer.
pub fn wires(e: &Element) -> Vec<Element> {
    let Some(curve) = Curve::of(e) else {
        return Vec::new();
    };
    let width = e
        .attr("width")
        .and_then(mm_text_to_units)
        .unwrap_or_default();
    let layer = e.attr("layer").unwrap_or(LAYER);
    curve
        .samples()
        .windows(2)
        .filter(|s| s[0] != s[1])
        .map(|s| {
            Element::new("wire")
                .with_attr("x1", units_to_mm_text(s[0].0))
                .with_attr("y1", units_to_mm_text(s[0].1))
                .with_attr("x2", units_to_mm_text(s[1].0))
                .with_attr("y2", units_to_mm_text(s[1].1))
                .with_attr("width", units_to_mm_text(width))
                .with_attr("layer", layer)
        })
        .collect()
}

/// Replaces every spline below `e` by its wires, as the board writer does.
pub(crate) fn write_as_wires(e: &mut Element) {
    let old = std::mem::take(&mut e.children);
    for n in old {
        match n {
            Node::Element(s) if s.name == "spline" => {
                e.children.extend(wires(&s).into_iter().map(Node::Element));
            }
            Node::Element(mut c) => {
                write_as_wires(&mut c);
                e.children.push(Node::Element(c));
            }
            other => e.children.push(other),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spline(attrs: &[(&str, &str)], vertices: &[(&str, &str)]) -> Element {
        let mut e = Element::new("spline");
        for (k, v) in attrs {
            e.set_attr(k, *v);
        }
        for (x, y) in vertices {
            e = e.with_child(Element::new("vertex").with_attr("x", *x).with_attr("y", *y));
        }
        e
    }

    #[test]
    fn the_reader_puts_a_spline_on_the_dimension_layer_with_a_width_it_takes() {
        let four = [("80", "1"), ("81", "2"), ("82", "1"), ("83", "2")];
        let mut e = spline(&[("width", "250"), ("layer", "21")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.1524"));
        assert_eq!(e.attr("layer"), Some("20"));
        let mut e = spline(&[("width", "200"), ("layer", "21")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("200"));
        let mut e = spline(&[("layer", "1")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.1524"));
        let mut e = spline(&[("width", "-1")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.1524"));
        let mut e = spline(&[("width", "0")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0"));
        // a comma decimal is read too, and the width is kept as it is written
        let mut e = spline(&[("width", "0,2")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.2"));
        let mut e = spline(&[("width", "0.20")], &four);
        assert!(read(&mut e));
        assert_eq!(e.attr("width"), Some("0.2"));
    }

    #[test]
    fn a_vertex_without_x_is_left_out_and_one_without_y_keeps_the_unset_value() {
        let mut e = spline(&[], &[("a", "1"), ("1", "b"), ("2", "3")]);
        assert!(read(&mut e));
        let v: Vec<_> = e
            .elements()
            .map(|v| (v.attr("x").unwrap(), v.attr("y").unwrap()))
            .collect();
        assert_eq!(v, [("1", "2147483647"), ("2", "3")]);
        let mut e = spline(&[], &[("x", "1")]);
        assert!(!read(&mut e));
        let mut e = spline(&[], &[]);
        assert!(!read(&mut e));
    }

    #[test]
    fn a_spline_is_written_as_the_wires_the_reference_writes() {
        // The recorded export of a board with this spline on layer 21, width 250.
        let mut e = spline(
            &[("width", "250"), ("layer", "21")],
            &[("80", "1"), ("81", "2"), ("82", "1"), ("83", "2")],
        );
        read(&mut e);
        let got: Vec<String> = wires(&e)
            .iter()
            .map(|w| {
                w.attrs
                    .iter()
                    .map(|(k, v)| format!("{k}={v}"))
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect();
        let pts = [
            ("80", "1"),
            ("80.1875", "1.165040625"),
            ("80.375", "1.2890625"),
            ("80.5625", "1.37793125"),
            ("80.75", "1.4375"),
            ("81.125", "1.4921875"),
            ("81.5", "1.5"),
            ("81.875", "1.5078125"),
            ("82.25", "1.5625"),
            ("82.4375", "1.622071875"),
            ("82.625", "1.7109375"),
            ("82.8125", "1.8349625"),
            ("83", "2"),
        ];
        let want: Vec<String> = pts
            .windows(2)
            .map(|p| {
                format!(
                    "x1={} y1={} x2={} y2={} width=0.1524 layer=20",
                    p[0].0, p[0].1, p[1].0, p[1].1
                )
            })
            .collect();
        assert_eq!(got, want);
    }

    #[test]
    fn knots_degree_and_weights_make_the_curve() {
        // A quadratic arc of a unit circle: weights 1, √2/2, 1.
        let h = std::f64::consts::FRAC_1_SQRT_2;
        let c = Curve::new(
            2,
            vec![0., 0., 0., 1., 1., 1.],
            vec![(1., 0.), (1., 1.), (0., 1.)],
            vec![1., h, 1.],
        )
        .unwrap();
        for t in [0.0, 0.25, 0.5, 0.9, 1.0] {
            let (x, y) = c.point(t);
            assert!((x.hypot(y) - 1.0).abs() < 1e-12, "{t}");
        }
        let e = spline(
            &[
                ("degree", "2"),
                ("periodic", "no"),
                ("knots", "0 0 0 1 1 1"),
                ("weights", &format!("1 {h} 1")),
            ],
            &[("1", "0"), ("1", "1"), ("0", "1")],
        );
        assert_eq!(Curve::of(&e), Some(c.clone()));
        // Every sample is on the arc and every chord is within the tolerance.
        let s = c.sample_parameters();
        assert!(s.len() > 2);
        for w in s.windows(2) {
            let m = c.point((w[0] + w[1]) / 2.0);
            let (a, b) = (c.point(w[0]), c.point(w[1]));
            let mid = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
            assert!((m.0 - mid.0).hypot(m.1 - mid.1) < TOLERANCE_MM);
        }
        // Two spans: the knot in the middle is honoured.
        let two = Curve::new(
            1,
            vec![0., 0., 1., 2., 2.],
            vec![(0., 0.), (1., 1.), (2., 0.)],
            vec![],
        )
        .unwrap();
        assert_eq!(two.point(0.5), (0.5, 0.5));
        assert_eq!(two.point(1.5), (1.5, 0.5));
        assert_eq!(two.samples(), [(0, 0), (320_000, 320_000), (640_000, 0)]);
        // At a knot the span to its right is taken: across a break the curve starts anew.
        let broken = Curve::new(
            1,
            vec![0., 0., 1., 1., 2., 2.],
            vec![(0., 0.), (1., 0.), (5., 5.), (6., 5.)],
            vec![],
        )
        .unwrap();
        assert_eq!(broken.point(1.0), (5., 5.));
    }

    #[test]
    fn the_chord_is_checked_at_both_further_points() {
        // Straight lines through the chord's middle with a bump at only one of the two
        // further points: each check alone finds it.
        for (bump, other) in [(CHECK_AT, 1.0 - CHECK_AT), (1.0 - CHECK_AT, CHECK_AT)] {
            let (a, b) = if bump < 0.5 { (0.2, bump) } else { (bump, 0.8) };
            let mut points = vec![(0., 0.), (0.5, 0.)];
            let mut knots = vec![0., 0., 0.5];
            if bump < 0.5 {
                points = vec![(0., 0.), (a, 0.), (b, 1.), (0.5, 0.)];
                knots = vec![0., 0., a, b, 0.5];
            } else {
                points.extend([(a, 1.), (b, 0.)]);
                knots.extend([a, b]);
            }
            points.push((1., 0.));
            knots.extend([1., 1.]);
            let c = Curve::new(1, knots, points, vec![]).unwrap();
            assert_eq!(c.point(0.5), (0.5, 0.));
            assert_eq!(c.point(other).1, 0.);
            assert!(c.sample_parameters().len() > 2, "{bump}");
        }
    }

    #[test]
    fn the_counts_of_knots_and_points_choose_the_curve() {
        let four = [("0", "0"), ("1", "1"), ("2", "0"), ("3", "1")];
        let of = |a: &[(&str, &str)], v: &[(&str, &str)]| Curve::of(&spline(a, v));
        // Without knots: the cubic of four points, never periodic; other counts make none.
        let bezier = of(&[], &four).unwrap();
        assert!(bezier.rational && !bezier.periodic);
        assert_eq!(bezier.weights, [1.0; 4]);
        assert_eq!(of(&[("periodic", "yes")], &four), Some(bezier));
        assert!(of(&[], &four[..3]).is_none());
        // Knots without a degree make none.
        assert!(of(&[("knots", "0 0 1 1")], &four).is_none());
        // As many knots as points: periodic unless it says exactly `no`.
        let same = [("degree", "1"), ("knots", "0 1 2 3")];
        assert!(of(&same, &four).unwrap().periodic);
        assert!(
            of(&[same[0], same[1], ("periodic", "No")], &four)
                .unwrap()
                .periodic
        );
        assert!(of(&[same[0], same[1], ("periodic", "no")], &four).is_none());
        // One knot more than points: periodic whatever it says.
        let more = [("degree", "1"), ("knots", "0 1 2 3 4"), ("periodic", "no")];
        assert!(of(&more, &four).unwrap().periodic);
        // As many as points and the degree and one more: periodic only if asked.
        let open = [
            ("degree", "1"),
            ("knots", "0 0 1 2 3 3"),
            ("periodic", "no"),
        ];
        assert!(!of(&open, &four).unwrap().periodic);
        assert!(of(&open[..2], &four).unwrap().periodic);
        // Any other count, a degree the knots cannot hold, or fewer weights than points
        // make none.
        assert!(of(&[("degree", "1"), ("knots", "0 0 1 2 3 3 4")], &four).is_none());
        assert!(of(&[("degree", "9"), ("knots", "0 1 2 3")], &four).is_none());
        assert!(of(&[open[0], open[1], ("weights", "1 1")], &four).is_none());
        // Blanks between knots are skipped; a knot that is not a number counts as zero.
        assert_eq!(
            of(&[open[0], ("knots", " 0  0 1 2 3 3 "), open[2]], &four),
            of(&open, &four)
        );
        assert_eq!(
            of(&[open[0], ("knots", "x 0 1 2 3 3"), open[2]], &four),
            Curve::new(
                1,
                vec![0., 0., 1., 2., 3., 3.],
                vec![(0., 0.), (1., 1.), (2., 0.), (3., 1.)],
                vec![]
            )
        );
    }

    #[test]
    fn periodic_and_closed_splines_are_written_as_the_reference_writes_them() {
        let ring = [
            ("10", "10"),
            ("20", "10"),
            ("25", "18"),
            ("20", "26"),
            ("10", "26"),
            ("5", "18"),
        ];
        let line = |w: &Element| ["x1", "y1", "x2", "y2"].map(|a| w.attr(a).unwrap().to_string());
        // One knot more than points: the points go round, from where the knots start.
        let mut e = spline(
            &[
                ("degree", "3"),
                ("knots", "0 1 2 3 4 5 6"),
                ("periodic", "yes"),
            ],
            &ring,
        );
        read(&mut e);
        let w = wires(&e);
        assert_eq!(w.len(), 82);
        assert_eq!(
            line(&w[0]),
            ["19.166665625", "11.333334375", "19.51265", "11.529484375"]
        );
        assert_eq!(
            line(&w[81]),
            [
                "18.80978125",
                "11.154621875",
                "19.166665625",
                "11.333334375"
            ]
        );
        // A clamped quadratic that ends where it starts: periodic by default, and closed
        // already.
        let mut e = spline(
            &[("degree", "2"), ("knots", "0 0 0 1 2 3 3 3")],
            &[
                ("10", "10"),
                ("20", "10"),
                ("25", "18"),
                ("15", "24"),
                ("10", "10"),
            ],
        );
        read(&mut e);
        let c = Curve::of(&e).unwrap();
        assert!(c.periodic && c.degree == 2);
        let w = wires(&e);
        assert_eq!(w.len(), 64);
        assert_eq!(line(&w[0]), ["10", "10", "10.921021875", "10.008790625"]);
        assert_eq!(line(&w[63]), ["10.46875", "11.275146875", "10", "10"]);
        // Open ends: closed by a cubic from the end back to the start, the quadratic
        // raised to a cubic first and a rational curve's weight given to the cubic.
        let open = [("10", "10"), ("15", "20"), ("25", "12"), ("30", "26")];
        for (attrs, degree, count, first, last) in [
            (
                [("degree", "2"), ("knots", "0 0 0 1 2 2 2"), ("weights", "")],
                3,
                179,
                ["10", "10", "10.269653125", "10.529128125"],
                ["9.531284375", "9.060728125", "10", "10"],
            ),
            (
                [
                    ("degree", "3"),
                    ("knots", "0 0 0 0 1 1 1 1"),
                    ("weights", "1 2 1 1"),
                ],
                3,
                183,
                ["10", "10", "10.190615625", "10.377771875"],
                ["9.53815", "9.075871875", "10", "10"],
            ),
        ] {
            let mut e = spline(&attrs, &open);
            read(&mut e);
            let c = Curve::of(&e).unwrap();
            assert!(c.periodic && c.degree == degree);
            let w = wires(&e);
            assert_eq!(w.len(), count);
            assert_eq!(line(&w[0]), first);
            assert_eq!(line(&w[count - 1]), last);
        }
    }

    #[test]
    fn units_are_rounded_halves_away_and_the_ends_are_the_outer_vertices() {
        assert_eq!(to_units(1.1650390625), 372_813);
        assert_eq!(to_units(-1.1650390625), -372_813);
        // 0.49999999999999994 units: adding a half rounds it up, as the reference does.
        assert_eq!(to_units(0.499_999_999_999_999_94 / UNITS_PER_MM), 1);
        assert_eq!(to_units(-0.499_999_999_999_999_94 / UNITS_PER_MM), -1);
        assert_eq!(to_units(UNSET), i32::MIN);
        assert_eq!(to_units(-UNSET), i32::MIN);
        assert_eq!(to_units(6710.8863), 2_147_483_616);
        let e = spline(&[], &[("1", "2"), ("5", "5"), ("3", "4")]);
        assert_eq!(ends(&e), Some(((320_000, 640_000), (960_000, 1_280_000))));
        let e = spline(&[], &[("1", "2")]);
        assert_eq!(ends(&e), Some(((320_000, 640_000), (320_000, 640_000))));
        assert_eq!(ends(&spline(&[], &[])), None);
    }

    #[test]
    fn more_than_512_samples_become_512_even_ones() {
        // A long wavy curve: many control points of degree 1 make many samples.
        let n = 600;
        let points: Vec<(f64, f64)> = (0..n)
            .map(|i| (i as f64, if i % 2 == 0 { 0.0 } else { 1.0 }))
            .collect();
        // The range ends at 15.97, which 511 even steps miss by a rounding error.
        let end = 15.97;
        assert_ne!(end / 511.0 * 511.0, end);
        let mut knots = vec![0.0];
        knots.extend((0..n - 1).map(|i| i as f64 * end / (n - 1) as f64));
        knots.extend([end, end]);
        let c = Curve::new(1, knots, points, vec![]).unwrap();
        assert!(c.sampled(false).unwrap().len() > 1000);
        assert!(c.drawn_samples().len() > 1000);
        assert_eq!(c.samples().len(), 512);
        let s = c.sample_parameters();
        assert_eq!(s.len(), 512);
        assert_eq!(s[0], 0.0);
        assert_eq!(s[511], end);
        assert!((s[1] - end / 511.0).abs() < 1e-12);
    }

    #[test]
    fn a_spline_is_drawn_as_a_path_through_all_its_samples() {
        let f = super::super::EagleFile::parse(
            r#"<eagle version="9.7.0"><drawing><board><plain>
<spline width="0.5" layer="21"><vertex x="80" y="1"/><vertex x="81" y="2"/><vertex x="82" y="1"/><vertex x="83" y="2"/></spline>
</plain></board></drawing></eagle>"#,
        )
        .unwrap();
        let b = f.board().unwrap();
        let plot = super::super::plot::flatten(b, b, b);
        let [(20, super::super::plot::Shape::Path(v, w, false))] = &plot[..] else {
            panic!("{plot:?}")
        };
        assert_eq!(*w, 0.5);
        assert_eq!(v.len(), 13);
        assert_eq!(
            (v[0], v[1], v[12]),
            ((80., 1.), (80.1875, 1.165040625), (83., 2.))
        );
    }

    #[test]
    fn splines_anywhere_are_written_as_wires() {
        let mut plain = Element::new("plain")
            .with_child(Element::new("wire").with_attr("x1", "0"))
            .with_child(spline(
                &[("width", "1"), ("layer", "20")],
                &[("0", "0"), ("0", "0"), ("0", "0"), ("0", "0")],
            ))
            .with_child(Element::new("text"));
        let mut root = Element::new("board").with_child(plain.clone());
        write_as_wires(&mut root);
        let names: Vec<_> = root
            .child("plain")
            .unwrap()
            .elements()
            .map(|e| e.name.clone())
            .collect();
        // A spline whose samples all coincide leaves no wire.
        assert_eq!(names, ["wire", "text"]);
        plain.children.remove(1);
        assert_eq!(root.child("plain").unwrap(), &plain);
    }
}
