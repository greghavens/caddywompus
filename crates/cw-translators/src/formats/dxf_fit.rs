//! The cubic a DXF `SPLINE` given by fit points stands for.
//!
//! A DXF reader rebuilds such a spline from its fit points, whatever control points
//! the entity also carries: an interpolating cubic with chord-length knots, its end
//! tangents those of groups 12 and 13 where they are not zero. A positive fit tolerance
//! (group 44) first draws each interior fit point toward a cubic Bézier through the end
//! points, by at most that tolerance. Each step keeps the reader's order of operations, so
//! the knots and control points agree with its to the last bit.

type V3 = [f64; 3];

/// The tolerance a point or vector is compared with when no fit tolerance is given.
const EQUAL_POINT: f64 = 1e-10;
const EQUAL_VECTOR: f64 = 1e-12;

/// The knots and control points of the cubic the reader builds through `points`,
/// parameterized as `parameterization` says ([`parameters`]), or `None` where it refuses
/// them: fewer than two points, two equal points, or a point more than 1e15 from their
/// centroid in some coordinate.
pub(crate) fn spline_through(
    points: &[V3],
    start_tangent: V3,
    end_tangent: V3,
    fit_tolerance: f64,
    parameterization: i32,
) -> Option<(Vec<f64>, Vec<V3>)> {
    if points.len() < 2 {
        return None;
    }
    let n = points.len() as f64;
    let mut centroid = [0.0; 3];
    for p in points {
        for c in 0..3 {
            centroid[c] += p[c];
        }
    }
    for value in &mut centroid {
        *value /= n;
    }
    if points
        .iter()
        .any(|p| (0..3).any(|c| (p[c] - centroid[c]).abs() > 1e15))
    {
        return None;
    }
    // Only the point tolerance reaches the construction.
    let equal_point = kept_tolerance(fit_tolerance);
    let start = (!is_zero(start_tangent)).then_some(start_tangent);
    let end = (!is_zero(end_tangent)).then_some(end_tangent);
    Some(build(FitData::new(
        points,
        start,
        end,
        equal_point,
        parameterization as u32,
    )))
}

/// The point tolerance the curve built with `fit_tolerance` keeps in its fit data: the fit
/// tolerance, or the default point tolerance when it is zero.
pub(crate) fn kept_tolerance(fit_tolerance: f64) -> f64 {
    if fit_tolerance == 0.0 {
        EQUAL_POINT
    } else {
        fit_tolerance
    }
}

/// The fit points the curve built through `points` (at least two) keeps in its fit data:
/// the points as given where its fit tolerance draws them toward a Bézier (more than two
/// points, and a tolerance above the default point tolerance); else the points left after
/// dropping each within the smaller of the two tolerances of the last one kept, the end
/// point replacing a kept point it lies that close to.
pub(crate) fn kept_points(points: &[V3], fit_tolerance: f64) -> Vec<V3> {
    let equal_point = kept_tolerance(fit_tolerance);
    if points.len() > 2 && equal_point > EQUAL_POINT {
        return points.to_vec();
    }
    let mut fit = FitData::new(points, None, None, equal_point, CUSTOM);
    fit.compress(fit.tolerance.min(EQUAL_POINT));
    fit.points
}

/// A vector within the default vector tolerance of zero.
fn is_zero(v: V3) -> bool {
    (v[1] * v[1] + v[0] * v[0]) + v[2] * v[2] <= EQUAL_VECTOR * EQUAL_VECTOR
}

fn equal_points(a: V3, b: V3) -> bool {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    (dy * dy + dx * dx) + dz * dz <= EQUAL_POINT * EQUAL_POINT
}

fn distance(a: V3, b: V3) -> f64 {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    ((dy * dy + dx * dx) + dz * dz).sqrt()
}

/// The custom parameterization: the parameters are left as they are.
const CUSTOM: u32 = 15;

/// Chord-length parameters, each the running sum of the distances between neighbours.
fn chord_parameters(points: &[V3]) -> Vec<f64> {
    let mut t = Vec::with_capacity(points.len());
    t.push(0.0);
    for i in 1..points.len() {
        let d = distance(points[i], points[i - 1]);
        let last = t[i - 1];
        t.push(d + last);
    }
    t
}

/// The parameters of `points` under `parameterization`, each the running sum of a step
/// from zero: the distance between neighbours for chord (0), its square root for
/// square-root chord (1), one for uniform (2), and zero for any other value. `None` for
/// custom (15), which leaves the parameters as they were.
fn parameters(points: &[V3], parameterization: u32) -> Option<Vec<f64>> {
    if parameterization == CUSTOM {
        return None;
    }
    let mut t = Vec::with_capacity(points.len());
    t.push(0.0);
    for i in 1..points.len() {
        let step = match parameterization {
            0 => distance(points[i], points[i - 1]),
            1 => distance(points[i], points[i - 1]).sqrt(),
            2 => 1.0,
            _ => 0.0,
        };
        let last = t[i - 1];
        t.push(step + last);
    }
    Some(t)
}

/// The fit points, their parameters, the tolerance, the end tangents in force and the
/// parameterization. The parameters start as chord lengths and follow the
/// parameterization each time the points change; a custom parameterization keeps them,
/// so after points are dropped only the leading ones are read.
#[derive(Clone)]
struct FitData {
    points: Vec<V3>,
    params: Vec<f64>,
    tolerance: f64,
    start: Option<V3>,
    end: Option<V3>,
    parameterization: u32,
}

impl FitData {
    fn new(
        points: &[V3],
        start: Option<V3>,
        end: Option<V3>,
        tolerance: f64,
        parameterization: u32,
    ) -> Self {
        let params = chord_parameters(points);
        FitData {
            points: points.to_vec(),
            params,
            tolerance,
            start: start.filter(|v| !is_zero(*v)),
            end: end.filter(|v| !is_zero(*v)),
            parameterization,
        }
    }

    /// The parameters recomputed from the points as the parameterization says.
    fn set_parameters(&mut self) {
        if let Some(t) = parameters(&self.points, self.parameterization) {
            self.params = t;
        }
    }

    /// Drops each point within `tolerance` of the last one kept (or at a NaN distance from
    /// it); the end point replaces a kept point it lies within `tolerance` of (or at a NaN
    /// distance from).
    fn compress(&mut self, tolerance: f64) {
        let pts = &self.points;
        let mut out = vec![pts[0]];
        let mut last = pts[0];
        for &q in &pts[1..pts.len() - 1] {
            if tolerance < distance(last, q) {
                out.push(q);
                last = q;
            }
        }
        let end = pts[pts.len() - 1];
        // An end point at a NaN distance replaces the last kept point too.
        #[allow(clippy::neg_cmp_op_on_partial_ord)]
        if !(distance(last, end) > tolerance) {
            *out.last_mut().expect("the first point is kept") = end;
        } else {
            out.push(end);
        }
        self.points = out;
        self.set_parameters();
    }
}

/// The curve through the fit data, after drawing its points toward a Bézier where it has
/// a fit tolerance.
fn build(mut fit: FitData) -> (Vec<f64>, Vec<V3>) {
    if fit.points.len() > 2 && fit.tolerance > EQUAL_POINT {
        relax(&mut fit);
    }
    let tolerance = fit.tolerance.min(EQUAL_POINT);
    fit.compress(tolerance);
    interpolate(&fit.points, &fit.params, fit.start, fit.end)
}

/// Draws each interior point toward the cubic Bézier whose end points are the fit data's
/// and whose end tangents are its own or, where it has none, those of the curve through
/// its points. No point moves further than the tolerance, nor, where the points close on
/// themselves, than 0.9 of the furthest point's distance from the first.
fn relax(fit: &mut FitData) {
    let n = fit.points.len();
    let tolerance = fit.tolerance;
    fit.tolerance = 0.0;
    let mut reach = tolerance;
    if equal_points(fit.points[0], fit.points[n - 1]) && n > 1 {
        let mut furthest = -1.0;
        for i in 1..n {
            let d = distance(fit.points[0], fit.points[i]);
            furthest = if d > furthest { d } else { furthest };
        }
        let capped = furthest * 0.9;
        reach = if capped < tolerance {
            capped
        } else {
            tolerance
        };
    }
    let mut start = fit.start.unwrap_or([0.0; 3]);
    let mut end = fit.end.unwrap_or([0.0; 3]);
    if fit.start.is_none() || fit.end.is_none() {
        let inner = FitData::new(&fit.points, fit.start, fit.end, 0.0, fit.parameterization);
        let (knots, poles) = build(inner);
        let mut curve = PowerBasis::new(knots, poles);
        let first = curve.knots[3];
        let last = curve.knots[curve.knots.len() - 4];
        start = curve.derivative(first + 1e-10);
        end = curve.derivative(last - 1e-10);
        fit.start = (!is_zero(start)).then_some(start);
        fit.end = (!is_zero(end)).then_some(end);
    }
    let t = &fit.params;
    let third = (t[n - 1] - t[0]) / 3.0;
    let p0 = fit.points[0];
    let p3 = fit.points[n - 1];
    let p1 = [
        third * start[0] + p0[0],
        third * start[1] + p0[1],
        third * start[2] + p0[2],
    ];
    let p2 = [
        p3[0] - end[0] * third,
        p3[1] - end[1] * third,
        p3[2] - end[2] * third,
    ];
    let mut bezier = PowerBasis::new(
        vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        vec![p0, p1, p2, p3],
    );
    let scale = (1.0 - 0.0) / (t[n - 1] - t[0]);
    for i in 1..n - 1 {
        let u = (t[i] - t[0]) * scale + 0.0;
        let on = bezier.point(u);
        let q = fit.points[i];
        let off = [on[0] - q[0], on[1] - q[1], on[2] - q[2]];
        let length = ((off[1] * off[1] + off[0] * off[0]) + off[2] * off[2]).sqrt();
        fit.points[i] = if reach >= length {
            on
        } else {
            let s = reach / length;
            [s * off[0] + q[0], s * off[1] + q[1], s * off[2] + q[2]]
        };
    }
    fit.set_parameters();
}

/// A knot, or NaN outside the vector, where the reader reads whatever lies beside it.
fn at(v: &[f64], i: usize) -> f64 {
    v.get(i).copied().unwrap_or(f64::NAN)
}

/// The eight knots from three before span `s`.
fn window(knots: &[f64], s: usize) -> [f64; 8] {
    std::array::from_fn(|j| match (s + j).checked_sub(3) {
        Some(i) => at(knots, i),
        None => f64::NAN,
    })
}

/// The span `u` falls in: the reader's binary search over the knots, clamped.
fn interval(knots: &[f64], order: usize, u: f64) -> usize {
    let mut lo = order as isize - 1;
    let mut hi = knots.len() as isize - order as isize;
    let mut mid = (hi + lo).div_euclid(2);
    while lo < hi {
        let k = at(knots, mid.max(0) as usize);
        if k <= u {
            if u < at(knots, (mid + 1).max(0) as usize) {
                break;
            }
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
        mid = (hi + lo).div_euclid(2);
    }
    (mid.max(0) as usize).min(knots.len().saturating_sub(2))
}

/// The value at `u` of basis function `p` of order `k` on the span between `t[k - 1]` and
/// `t[k]`, by the reader's triangle.
fn basis(t: &[f64], k: usize, p: usize, u: f64) -> f64 {
    let mut m = vec![0.0; k * k];
    let left = if p == 0 {
        1.0
    } else {
        (u - at(t, p)) / (at(t, k + p - 1) - at(t, p))
    };
    let right = if p >= k - 1 {
        1.0
    } else {
        1.0 - (u - at(t, p + 1)) / (at(t, k + p) - at(t, p + 1))
    };
    if p == 0 {
        m[k + 1] = right;
    } else {
        let i = k + p;
        if p < k - 1 {
            m[i] = left;
            m[i + 1] = right;
        } else {
            m[i] = left;
        }
        if p > 1 {
            m[i - 1] = 0.0;
        }
    }
    if p + 2 < k {
        m[k + p + 2] = 0.0;
    }
    let mut reach = k - 2;
    let mut row = k;
    for s in 2..k {
        let (lo, mut i) = if s < p {
            m[k + p + row - 1] = 0.0;
            (p, p)
        } else {
            (s, s)
        };
        let mut hi = k - 1;
        if s + p < k - 1 {
            m[(k + 1) * s + p + 1] = 0.0;
            hi = s + p;
        }
        i += row;
        for l in lo..=hi {
            let d = (u - at(t, l)) / (at(t, l + reach) - at(t, l));
            m[i + k] = (1.0 - d) * m[i - 1] + d * m[i];
            i += 1;
        }
        row += k;
        reach -= 1;
    }
    m[(k - 1) * (k + 1)]
}

/// The first three cubic basis values at `u` on the span holding it.
fn cubic_basis(knots: &[f64], u: f64) -> (f64, f64, f64) {
    let t = window(knots, interval(knots, 4, u));
    (basis(&t, 4, 0, u), basis(&t, 4, 1, u), basis(&t, 4, 2, u))
}

/// `a - s b`, the back substitution's step.
fn lerp_rows(a: V3, s: f64, b: V3) -> V3 {
    [a[0] - s * b[0], a[1] - s * b[1], a[2] - s * b[2]]
}

/// The C2 cubic through `points` at parameters `t`, clamped at both ends, with the given
/// end tangents where there are any and free ends otherwise.
fn interpolate(
    points: &[V3],
    t: &[f64],
    start: Option<V3>,
    end: Option<V3>,
) -> (Vec<f64>, Vec<V3>) {
    let n = points.len();
    let mut u = vec![0.0; n + 6];
    for k in u.iter_mut().take(4) {
        *k = t[0];
    }
    if n > 2 {
        u[4..n + 2].copy_from_slice(&t[1..n - 1]);
    }
    for j in [n + 5, n + 4, n + 3, n + 2] {
        u[j] = t[n - 1];
    }
    let mut p = vec![[0.0; 3]; n + 2];
    p[0] = points[0];
    p[n + 1] = points[n - 1];
    let mut g = vec![0.0; n + 2];
    let (mut num, mut den);
    let first;
    if let Some(tan) = start {
        let d = (u[4] - t[0]) / 3.0;
        p[1] = [
            d * tan[0] + p[0][0],
            d * tan[1] + p[0][1],
            d * tan[2] + p[0][2],
        ];
        if n > 2 {
            let (a, b, c) = cubic_basis(&u, t[1]);
            let q = points[1];
            p[2] = [
                (q[0] - a * p[1][0]) / b,
                (q[1] - a * p[1][1]) / b,
                (q[2] - a * p[1][2]) / b,
            ];
            num = c;
            den = b;
        } else {
            num = 0.0;
            den = 1.0;
        }
        first = 3;
    } else {
        let e46 = u[5] - u[2];
        let e13 = u[4] - u[1];
        let e48 = e13 + e46;
        den = -e48;
        num = e13;
        if n == 2 && end.is_some() {
            let (q0, q1) = (points[0], points[1]);
            p[1] = [
                (q1[0] - q0[0]) * 0.333_333_333_333_333_3 + q0[0],
                (q1[1] - q0[1]) * 0.333_333_333_333_333_3 + q0[1],
                (q1[2] - q0[2]) * 0.333_333_333_333_333_3 + q0[2],
            ];
        } else {
            let r = -e46 / -e48;
            p[1] = [r * p[0][0], r * p[0][1], r * p[0][2]];
        }
        first = 2;
    }
    let last = if end.is_some() { n - 1 } else { n };
    let mut i = first;
    while i < last {
        g[i] = num / den;
        let (a, b, c) = cubic_basis(&u, t[i - 1]);
        den = b - a * g[i];
        let q = points[i - 1];
        let prev = p[i - 1];
        p[i] = [
            (q[0] - a * prev[0]) / den,
            (q[1] - a * prev[1]) / den,
            (q[2] - a * prev[2]) / den,
        ];
        num = c;
        i += 1;
    }
    g[last] = if start.is_none() || n > 2 {
        if last < first { 0.0 } else { num / den }
    } else {
        0.0
    };
    if let Some(tan) = end {
        let d = (t[n - 1] - u[n + 1]) / 3.0;
        let e = p[n + 1];
        p[n] = [e[0] - d * tan[0], e[1] - d * tan[1], e[2] - d * tan[2]];
        if n > 2 {
            let (a, b, c) = cubic_basis(&u, t[n - 2]);
            let den = b - a * g[last];
            let q = points[n - 2];
            let (next, prev) = (p[n], p[last - 1]);
            p[last] = [
                ((q[0] - c * next[0]) - a * prev[0]) / den,
                ((q[1] - c * next[1]) - a * prev[1]) / den,
                ((q[2] - c * next[2]) - a * prev[2]) / den,
            ];
        }
    } else {
        let e51 = u[n + 3] - u[n + 1];
        let e48 = u[n + 2] - u[n];
        let den = -(e48 + e51) - e51 * g[last];
        let (next, prev) = (p[last + 1], p[last - 1]);
        p[last] = [
            (-e48 * next[0] - e51 * prev[0]) / den,
            (-e48 * next[1] - e51 * prev[1]) / den,
            (-e48 * next[2] - e51 * prev[2]) / den,
        ];
    }
    for i in (first - 1..last).rev() {
        p[i] = lerp_rows(p[i], g[i + 1], p[i + 1]);
    }
    (u, p)
}

/// A cubic evaluated the reader's way: its current span converted to powers of the
/// distance from the parameter that first reached it, and evaluated there by Horner's rule.
struct PowerBasis {
    knots: Vec<f64>,
    poles: Vec<V3>,
    span: Option<usize>,
    /// Per coordinate, the 4 × 4 table whose first row holds the span's control points and
    /// whose last row ends up holding the power coefficients.
    table: [[[f64; 4]; 4]; 3],
    centre: f64,
    converted: bool,
}

impl PowerBasis {
    fn new(knots: Vec<f64>, poles: Vec<V3>) -> Self {
        PowerBasis {
            knots,
            poles,
            span: None,
            table: [[[0.0; 4]; 4]; 3],
            centre: 0.0,
            converted: false,
        }
    }

    /// The parameter the span lookup uses: `u`, or just inside the curve's ends.
    fn interval_param(&self, u: f64) -> f64 {
        let k = &self.knots;
        let (i8, i6) = (3, k.len() - 4);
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

    fn outside(&self, v: f64) -> bool {
        match self.span {
            None => true,
            Some(s) => v < self.knots[s] || at(&self.knots, s + 1) <= v,
        }
    }

    fn set_span(&mut self, u: f64) {
        let s = interval(&self.knots, 4, u);
        self.span = Some(s);
        let base = s as isize - 3;
        for c in 0..3 {
            self.table[c] = [[0.0; 4]; 4];
            for j in 0..4 {
                let i = base + j as isize;
                self.table[c][0][j] = if i >= 0 && (i as usize) < self.poles.len() {
                    self.poles[i as usize][c]
                } else {
                    f64::NAN
                };
            }
        }
        self.converted = false;
    }

    fn convert(&mut self, centre: f64) {
        let s = self.span.expect("a span is set before converting");
        let t = window(&self.knots, s);
        for m in &mut self.table {
            for r in 1..4 {
                for j in r..4 {
                    let d = t[j + 4 - r] - t[j];
                    m[r][j] = if d.abs() >= 1e-8 {
                        (m[r - 1][j] - m[r - 1][j - 1]) / d
                    } else {
                        0.0
                    };
                }
            }
        }
        for r in 1..4 {
            for j in r..4 {
                for m in &mut self.table {
                    m[j][j - r] = (centre - t[j]) * m[j][j - r + 1] + m[j - 1][j - r];
                }
            }
        }
        let (mut i22, mut mult, mut i6) = (2usize, 3i32, 1i32);
        while i22 > 0 {
            i6 += 1;
            for m in &mut self.table {
                m[3][i22] *= f64::from(mult);
            }
            mult = mult * i22 as i32 / i6;
            i22 -= 1;
        }
        self.centre = centre;
        self.converted = true;
    }

    /// Derivative `d` of the converted span at `u`.
    fn horner(&self, u: f64, d: usize) -> V3 {
        let mut out = [0.0; 3];
        for (c, m) in self.table.iter().enumerate() {
            let row = &m[3];
            if u == self.centre {
                let f: i32 = (2..=d as i32).product();
                out[c] = f64::from(f) * row[d];
                continue;
            }
            let x = u - self.centre;
            let mut f: i32 = (0..d as i32).map(|i| 3 - i).product();
            let mut acc = f64::from(f) * row[3];
            let mut i17 = 3i32;
            for j in (d..3).rev() {
                f = (i17 - d as i32) * f / i17;
                i17 -= 1;
                acc = f64::from(f) * row[j] + acc * x;
            }
            out[c] = acc;
        }
        out
    }

    fn evaluate(&mut self, u: f64, d: usize) -> V3 {
        let v = self.interval_param(u);
        if self.outside(v) {
            self.set_span(v);
        }
        if !self.converted {
            self.convert(v);
        }
        self.horner(u, d)
    }

    /// The point at `u`; the span is looked up before the parameter is moved inside it.
    fn point(&mut self, u: f64) -> V3 {
        let v = self.interval_param(u);
        if self.outside(v) {
            self.set_span(v);
        }
        self.evaluate(u, 0)
    }

    fn derivative(&mut self, u: f64) -> V3 {
        self.evaluate(u, 1)
    }
}

#[cfg(test)]
mod tests {
    use super::spline_through;

    struct Case {
        points: &'static [[u64; 3]],
        start: [u64; 3],
        end: [u64; 3],
        tolerance: u64,
        knots: &'static [u64],
        poles: &'static [[u64; 3]],
    }

    fn v(bits: [u64; 3]) -> [f64; 3] {
        bits.map(f64::from_bits)
    }

    /// Constructions the reader's own geometry library made, recorded by calling it: free
    /// and given end tangents, two points, coincident points, a fit tolerance that draws
    /// the points toward the Bézier, one capped by a closed loop's size, and a negative one.
    #[test]
    fn matches_recorded_constructions() {
        let cases = [
            // Two points and an end tangent.
            Case {
                points: &[
                    [0x3f45092474871916, 0xbf47beff6aeaebad, 0xbf4d1e2adac1797e],
                    [0x3f36379c45e8b9df, 0x3f263d47f8d6dab1, 0xbf37f3333558f4b0],
                ],
                start: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                end: [0x40841e4fdf3b645a, 0x4084a4d4fdf3b646, 0xc08406f5c28f5c29],
                tolerance: 0x0000000000000000,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x3f51afc4563e40ee,
                    0x3f51afc4563e40ee,
                    0x3f51afc4563e40ee,
                    0x3f51afc4563e40ee,
                ],
                poles: &[
                    [0x3f45092474871916, 0xbf47beff6aeaebad, 0xbf4d1e2adac1797e],
                    [0x3f41ba07aeab8509, 0xbf3bf4733a6ac074, 0xbf47674fc5652472],
                    [0xbfcd9bd88fed7ff1, 0xbfce67a950871c4c, 0x3fcd788fbba2f180],
                    [0x3f36379c45e8b9df, 0x3f263d47f8d6dab1, 0xbf37f3333558f4b0],
                ],
            },
            // Five coincident points with both tangents.
            Case {
                points: &[
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                ],
                start: [0x408a2b8b43958106, 0xc05903126e978d50, 0xc08adaac083126e9],
                end: [0x408a71fdf3b645a2, 0x407fad78d4fdf3b6, 0x4080df3126e978d5],
                tolerance: 0x0000000000000000,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                ],
                poles: &[
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                    [0xbfe2e2845996744b, 0xbfd4728a6117720c, 0x3feaecacd184c272],
                ],
            },
            // A negative fit tolerance.
            Case {
                points: &[
                    [0x408e8bc6a7ef9db2, 0x409e8bc6a7ef9db2, 0x0000000000000000],
                    [0x406836d916872b02, 0x407836d916872b02, 0x0000000000000000],
                    [0x4072b326e978d4fe, 0x4082b326e978d4fe, 0x0000000000000000],
                    [0x408d590e56041893, 0x409d590e56041893, 0x0000000000000000],
                ],
                start: [0xc08513d4fdf3b646, 0xc06bb8bc6a7ef9db, 0x408bdee76c8b4396],
                end: [0xc0891fa9fbe76c8b, 0x4085c0083126e979, 0xc08959147ae147ae],
                tolerance: 0xbff8000000000000,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x409b622508ad165b,
                    0x409f119d0110f53d,
                    0x40aab6aed7320afa,
                    0x40aab6aed7320afa,
                    0x40aab6aed7320afa,
                    0x40aab6aed7320afa,
                ],
                poles: &[
                    [0x408e8bc6a7ef9db2, 0x409e8bc6a7ef9db2, 0x0000000000000000],
                    [0xc117fd3b3b9cd42b, 0xc0ff2701fab49c39, 0x411fccbd8ccff9e7],
                    [0x40e3e377c119dffd, 0xc0c5f01c95cde2e8, 0xc0b83ea3f43ed0bc],
                    [0xc0e154d78fa69cd2, 0x40d1b0a3a3cdf5af, 0xc0c15c96e65d589a],
                    [0x4117766a1ab015fb, 0xc11425d5307274d2, 0x41179d3ab35383d9],
                    [0x408d590e56041893, 0x409d590e56041893, 0x0000000000000000],
                ],
            },
            // A fit tolerance and only a start tangent.
            Case {
                points: &[
                    [0x406db68f5c28f5c3, 0x407117604189374c, 0x40841d9374bc6a7f],
                    [0x406db68f5c28f5c3, 0x407117604189374c, 0x40841d9374bc6a7f],
                    [0x4082da395810624e, 0xc07714353f7ced91, 0x408418b22d0e5604],
                    [0xc0809f0e56041893, 0xc072340c49ba5e35, 0x4045049ba5e353f8],
                    [0xc07300872b020c4a, 0xc08200b439581062, 0xc08a6322d0e56042],
                ],
                start: [0xc065050e56041893, 0x40866d645a1cac08, 0xc0739ca3d70a3d71],
                end: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                tolerance: 0x401b666666666666,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x4086eb068dca2f5a,
                    0x409f90ce667ee996,
                    0x40a744e5f7151d34,
                    0x40a744e5f7151d34,
                    0x40a744e5f7151d34,
                    0x40a744e5f7151d34,
                ],
                poles: &[
                    [0x406db68f5c28f5c3, 0x407117604189374c, 0x40841d9374bc6a7f],
                    [0xc0e3f4c3294ed418, 0x4105731cee860ed0, 0xc0f292137d7fea89],
                    [0x40e159b6027667fe, 0xc102037024ae95b0, 0x40efa742e51715c7],
                    [0xc0c08219faae809a, 0x40df124c1154737b, 0xc0cac8b632eff082],
                    [0xc0a55b514e11b471, 0x40c1bcdf0ca6aaef, 0xc0b2483a659dda87],
                    [0xc07300872b020c4a, 0xc08200b439581062, 0xc08a6322d0e56042],
                ],
            },
            // Four points, free ends.
            Case {
                points: &[
                    [0x42d6bcc41e908a99, 0x42d6bcc41e90f39c, 0x42d6bcc41e8f2ec8],
                    [0x42d6bcc41e8f0a8f, 0x42d6bcc41e907e65, 0x42d6bcc41e90f692],
                    [0x42d6bcc41e8f8647, 0x42d6bcc41e902828, 0x42d6bcc41e8fff94],
                    [0x42d6bcc41e90a0df, 0x42d6bcc41e9004f3, 0x42d6bcc41e8f1add],
                ],
                start: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                end: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                tolerance: 0x0000000000000000,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x40a2fb6ce83c9179,
                    0x40ac06927cd87967,
                    0x40b3b84b993daaf6,
                    0x40b3b84b993daaf6,
                    0x40b3b84b993daaf6,
                    0x40b3b84b993daaf6,
                ],
                poles: &[
                    [0x42d6bcc41e908a99, 0x42d6bcc41e90f39c, 0x42d6bcc41e8f2ec8],
                    [0x42d6bcc41e8fc4ac, 0x42d6bcc41e90d72c, 0x42d6bcc41e903c54],
                    [0x42d6bcc41e8ea072, 0x42d6bcc41e90ad30, 0x42d6bcc41e91ca4a],
                    [0x42d6bcc41e8f889e, 0x42d6bcc41e90103a, 0x42d6bcc41e8fbff2],
                    [0x42d6bcc41e903c81, 0x42d6bcc41e9008fd, 0x42d6bcc41e8f55fb],
                    [0x42d6bcc41e90a0df, 0x42d6bcc41e9004f3, 0x42d6bcc41e8f1add],
                ],
            },
            // A closed loop smaller than its fit tolerance.
            Case {
                points: &[
                    [0xc05e64bc6a7ef9db, 0x408cc447ae147ae1, 0x4078ee395810624e],
                    [0xc07561cac083126f, 0xc08cd722d0e56042, 0xc077d65604189375],
                    [0x408053916872b021, 0xc07752e560418937, 0x40553676c8b43958],
                    [0xc0780272b020c49c, 0x402163d70a3d70a4, 0xc07970e560418937],
                    [0x4076d4b851eb851f, 0x407a851eb851eb85, 0x400d604189374bc7],
                    [0xc05e64bc6a7ef9db, 0x408cc447ae147ae1, 0x4078ee395810624e],
                ],
                start: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                end: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                tolerance: 0x412e848000000000,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x409ba36b28cf2126,
                    0x40a177ccb7b075c6,
                    0x40a5f581db2e1e84,
                    0x40ab1f0b4cb7632e,
                    0x40b0e8217e2ec2bb,
                    0x40b0e8217e2ec2bb,
                    0x40b0e8217e2ec2bb,
                    0x40b0e8217e2ec2bb,
                ],
                poles: &[
                    [0xc05e64bc6a7ef9db, 0x408cc447ae147ae1, 0x4078ee395810624e],
                    [0xc07dd9f21e279a4a, 0x40575f10a341de50, 0xc048740915ec13d0],
                    [0xc0874ae06f13b1a2, 0xc0843c5f943f3942, 0xc07c55f39f892df0],
                    [0x4077c90f51c9ae2e, 0xc084667eca520768, 0xc0807c961beac6bb],
                    [0x4085e1bf96bb9e53, 0xc060b28af68a4c7b, 0xc06f90a7b2b4e3a4],
                    [0x407d60e068a5e9f0, 0x407f4a8f1dfd8ec2, 0x405ead1b06b4b97d],
                    [0x406741aca89fb6d4, 0x4086ef0628e121dc, 0x4071149e59ff6fa8],
                    [0xc05e64bc6a7ef9db, 0x408cc447ae147ae1, 0x4078ee395810624e],
                ],
            },
            // A repeated interior point.
            Case {
                points: &[
                    [0xc074c66666666666, 0x404f4e978d4fdf3b, 0x4075c9126e978d50],
                    [0x403f46a7ef9db22d, 0xc05292e147ae147b, 0x4085e7916872b021],
                    [0x403f46a7ef9db22d, 0xc05292e147ae147b, 0x4085e7916872b021],
                    [0xc08662083126e979, 0x4089964bc6a7ef9e, 0x4081724dd2f1a9fc],
                    [0xc0529f7ced916873, 0x4087b951eb851eb8, 0x407c562d0e560419],
                ],
                start: [0xc06f40a3d70a3d71, 0x408a265810624dd3, 0x407307a5e353f7cf],
                end: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                tolerance: 0x0000000000000000,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x4080649272bb8e08,
                    0x409a87ae985ea753,
                    0x40a25ddab3079602,
                    0x40a25ddab3079602,
                    0x40a25ddab3079602,
                    0x40a25ddab3079602,
                ],
                poles: &[
                    [0xc074c66666666666, 0x404f4e978d4fdf3b, 0x4075c9126e978d50],
                    [0xc0e58246101f976f, 0x4101de6ef443834d, 0x40ea2a974d5d436e],
                    [0x40e75c2918248d6a, 0xc1035800f7239d4c, 0xc0eb8c4939f920f2],
                    [0xc0c1d2ede2473d5a, 0x40dab898449adabc, 0x40c3b7d975e3d4a9],
                    [0xc0a334d32c2bc602, 0x40be55d5ff050e78, 0x40a761e56876fe03],
                    [0xc0529f7ced916873, 0x4087b951eb851eb8, 0x407c562d0e560419],
                ],
            },
            // A fit tolerance whose Bézier is first reached inside its span.
            Case {
                points: &[
                    [0x3efb5079a6455fc1, 0x3f4bd42042039f60, 0x3f3cf5887197e1a1],
                    [0x3f3a4af3b3046889, 0xbf44d6d5fee96e5d, 0xbf3a7aeb02c2d2f9],
                    [0xbf346c6b04a827c9, 0x3f3d79e370d326d8, 0xbf42195487383a7b],
                    [0xbf346c6b04a827c9, 0x3f3d79e370d326d8, 0xbf42195487383a7b],
                ],
                start: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                end: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                tolerance: 0x3fefae147ae147ae,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x3f5772a5963694d9,
                    0x3f63d6da0abca6be,
                    0x3f63d6da0abca6bf,
                    0x3f63d6da0abca6bf,
                    0x3f63d6da0abca6bf,
                    0x3f63d6da0abca6bf,
                ],
                poles: &[
                    [0x3efb5079a6455fc1, 0x3f4bd42042039f60, 0x3f3cf5887197e1a1],
                    [0x3f2e69d1f224c0aa, 0x3f2c31a44f245b0c, 0x3f2512130aecb1f4],
                    [0x3f4f05aadce6ad12, 0xbf544b7e66260efc, 0xbf345708ac5067cf],
                    [0xbf46000000000003, 0x3f46000000000004, 0xbf44000000000002],
                    [0xbf346c6b04a827c7, 0x3f3d79e370d326d5, 0xbf42195487383a7b],
                    [0xbf346c6b04a827c9, 0x3f3d79e370d326d8, 0xbf42195487383a7b],
                ],
            },
            // A closed loop whose size caps how far its points move.
            Case {
                points: &[
                    [0xc085d8147ae147ae, 0xc08b153126e978d5, 0x40632b126e978d50],
                    [0x408ea40624dd2f1b, 0x40711feb851eb852, 0x408ddf1a9fbe76c9],
                    [0xc07101b645a1cac1, 0x4079433333333333, 0xc083eab439581062],
                    [0xc085d8147ae147ae, 0xc08b153126e978d5, 0x40632b126e978d50],
                ],
                start: [0x408870d70a3d70a4, 0x405e75d2f1a9fbe7, 0x40801a1eb851eb85],
                end: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                tolerance: 0x412e848000000000,
                knots: &[
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x0000000000000000,
                    0x40afa09c9595c3a2,
                    0x40b7be413dc1aec1,
                    0x40c0e4ce3e0519e8,
                    0x40c0e4ce3e0519e8,
                    0x40c0e4ce3e0519e8,
                    0x40c0e4ce3e0519e8,
                ],
                poles: &[
                    [0xc085d8147ae147ae, 0xc08b153126e978d5, 0x40632b126e978d50],
                    [0x413017ed11152fed, 0x4103f6ef27ec166e, 0x4125395c3a2bd4fb],
                    [0xc10bfe00369b8746, 0xc0e172c0260e57ce, 0xc10255135e9c36e9],
                    [0x40eafb0fa22f629a, 0x40c22243e4ef65d7, 0x40e157cd0b33e17a],
                    [0x40d4b5f22932f7e1, 0x40aa59fdcb68d00b, 0x40cae5779b015f88],
                    [0xc085d8147ae147ae, 0xc08b153126e978d5, 0x40632b126e978d50],
                ],
            },
        ];
        for (n, case) in cases.iter().enumerate() {
            let points: Vec<[f64; 3]> = case.points.iter().map(|p| v(*p)).collect();
            let (knots, poles) = spline_through(
                &points,
                v(case.start),
                v(case.end),
                f64::from_bits(case.tolerance),
                0,
            )
            .expect("the reader builds these");
            let knot_bits: Vec<u64> = knots.iter().map(|k| k.to_bits()).collect();
            assert_eq!(knot_bits, case.knots, "knots of case {n}");
            let pole_bits: Vec<[u64; 3]> = poles.iter().map(|p| p.map(f64::to_bits)).collect();
            assert_eq!(pole_bits, case.poles, "control points of case {n}");
        }
    }

    /// Recorded constructions under the other parameterizations, thirty each: square-root
    /// chord (1), uniform (2), a value that is none (3, every parameter zero) and custom
    /// (15, the parameters left as chord lengths of the points given, even after points
    /// are dropped). Each case is a line `IN n start-given end-given parameterization
    /// tolerance points start end` and a line `OUT degree knot-count point-count knots
    /// points`, numbers as the bits of doubles.
    #[test]
    fn matches_recorded_constructions_by_parameterization() {
        let h = |t: &str| f64::from_bits(u64::from_str_radix(t, 16).expect("hex"));
        let lines: Vec<&str> = include_str!("dxf_fit_vectors.txt").lines().collect();
        assert_eq!(lines.len(), 240);
        for (n, pair) in lines.chunks(2).enumerate() {
            let a: Vec<&str> = pair[0].split(' ').collect();
            let b: Vec<&str> = pair[1].split(' ').collect();
            let count: usize = a[1].parse().expect("count");
            let parameterization: i32 = a[4].parse().expect("parameterization");
            let points: Vec<[f64; 3]> = (0..count)
                .map(|j| [h(a[6 + 3 * j]), h(a[7 + 3 * j]), h(a[8 + 3 * j])])
                .collect();
            let o = 6 + 3 * count;
            let start = [h(a[o]), h(a[o + 1]), h(a[o + 2])];
            let end = [h(a[o + 3]), h(a[o + 4]), h(a[o + 5])];
            let (knots, poles) = spline_through(&points, start, end, h(a[5]), parameterization)
                .expect("the reader builds these");
            let knot_count: usize = b[2].parse().expect("knot count");
            let bits = |x: &f64| format!("{:016x}", x.to_bits());
            let got: Vec<String> = knots.iter().map(bits).collect();
            assert_eq!(got, b[4..4 + knot_count], "knots of case {n}");
            let got: Vec<String> = poles.iter().flat_map(|p| p.iter().map(bits)).collect();
            assert_eq!(got, b[4 + knot_count..], "control points of case {n}");
        }
    }

    #[test]
    fn refuses_what_the_reader_refuses() {
        let z = [0.0; 3];
        assert!(spline_through(&[[1.0, 2.0, 3.0]], z, z, 0.0, 0).is_none());
        // Two equal points are built through as one, as the library records show (a reader
        // refuses them first when it finds them equal within the point tolerance, which two
        // infinite ones are not): the middle pole is 0/0 without an end tangent, and the
        // point itself, a zero step along it, with one.
        let p = [1.0, 2.0, 3.0];
        let (knots, poles) = spline_through(&[p, p], z, z, 0.0, 0).expect("built through");
        assert_eq!(knots, [0.0; 7]);
        assert_eq!((poles[0], poles[2]), (p, p));
        assert!(poles[1].iter().all(|c| c.is_nan()));
        let (_, poles) = spline_through(&[p, p], z, [0.0, 1.0, 0.0], 0.0, 0).expect("built");
        assert_eq!(poles, [p; 3]);
        let far = [[0.0, 0.0, 0.0], [1.0, 1.0, 0.0], [3e15, 0.0, 0.0]];
        assert!(spline_through(&far, z, z, 0.0, 0).is_none());
        // Three coincident points are not refused; they collapse to one.
        let same = [[1.0, 2.0, 3.0]; 3];
        assert!(spline_through(&same, z, z, 0.0, 0).is_some());
    }
}
