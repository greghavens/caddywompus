//! Members shared by [`Polyline2D`](crate::Polyline2D) and [`Polyline3D`](crate::Polyline3D).
//!
//! The parameterisation is the accumulated chord length: the curve spans `[0, L]` with `L` the
//! total chord length (`knots[0] = 0` and `knots[i + 1] = knots[i] + |p_{i+1} − p_i|`), the
//! first derivative on a segment is the unit segment direction (the segment displacement
//! divided by the parameter span), and at an interior knot the right-hand segment wins.
//!
//! The span search finds the last knot at or below the parameter and clamps it to the last
//! segment, with no guard for zero-length segments: an interior repeated vertex is skipped
//! (no parameter falls inside its empty span), but a repeated last vertex makes the end of
//! the range evaluate on the empty last segment, which gives NaN coordinates — as does every
//! parameter of a polyline whose vertices all coincide.

/// Distance (cm) within which a point counts as on a polyline segment or vertex.
pub(crate) const POLYLINE_POINT_TOLERANCE: f64 = cw_math::Tolerance::DEFAULT_EQUAL_POINT;

/// Implements the constructor, accessors and the curve evaluator of a polyline type with
/// fields `points` (the vertices, at least two, repeated vertices allowed) and `knots`
/// (the accumulated chord lengths, `knots[0] = 0`, one entry per vertex).
macro_rules! polyline_common {
    ($T:ident, $P:ident, $V:ident, $M:ident, $curve_type:expr, $CT:ty, $NURBS:ty, $dim:literal, $mk:expr) => {
        impl $T {
            /// Creates the polyline through `points`. Repeated vertices and non-finite
            /// coordinates are stored as given.
            ///
            /// # Errors
            /// `argument points is invalid` for fewer than two vertices.
            pub fn create(points: Vec<$P>) -> Result<Self, GeomError> {
                if points.len() < 2 {
                    return crate::error::invalid("argument points is invalid");
                }
                Ok(Self::from_points(points))
            }

            fn from_points(points: Vec<$P>) -> Self {
                let knots = crate::polyline_common::polyline_knots(&points);
                Self { points, knots }
            }

            /// Creates the polyline from a flat coordinate array: `$dim` coordinates per
            /// vertex.
            ///
            /// # Errors
            /// `argument pointCoordinates is invalid` when the array does not hold a whole
            /// number of vertices, or fewer than two.
            pub fn create_by_array(coordinates: &[f64]) -> Result<Self, GeomError> {
                if coordinates.len() % $dim != 0 || coordinates.len() / $dim < 2 {
                    return crate::error::invalid("argument pointCoordinates is invalid");
                }
                let points: Vec<$P> = coordinates.chunks($dim).map($mk).collect();
                Self::create(points)
            }

            /// The number of vertices.
            #[inline]
            #[must_use]
            pub fn point_count(&self) -> usize {
                self.points.len()
            }

            /// The vertices, in order.
            #[inline]
            #[must_use]
            pub fn points(&self) -> &[$P] {
                &self.points
            }

            /// Replaces the vertices; the polyline is unchanged on failure.
            ///
            /// # Errors
            /// `argument value is invalid` for fewer than two vertices.
            pub fn set_points(&mut self, points: Vec<$P>) -> Result<(), GeomError> {
                if points.len() < 2 {
                    return crate::error::invalid("argument value is invalid");
                }
                *self = Self::from_points(points);
                Ok(())
            }

            /// The curve type.
            #[inline]
            #[must_use]
            pub fn curve_type(&self) -> $CT {
                $curve_type
            }

            /// The total chord length (the end of the parameter range; 0 without vertices).
            #[inline]
            #[must_use]
            pub fn length(&self) -> f64 {
                self.knots.last().copied().unwrap_or(0.0)
            }

            /// The polyline as a degree-1 non-rational NURBS curve (Fusion's
            /// `asNurbsCurve`), built as the curve interpolating every vertex at its
            /// chord-length parameter: see [`polyline_nurbs`](crate::polyline_common::polyline_nurbs).
            /// Without repeated vertices the control points are the vertices; with them the
            /// interpolation system is singular and the control points carry what its
            /// solution gives (NaN or infinite coordinates).
            ///
            /// # Errors
            /// None in practice: the control point and knot counts always agree.
            pub fn as_nurbs_curve(&self) -> Result<$NURBS, GeomError> {
                let (points, knots) =
                    crate::polyline_common::polyline_nurbs(&self.points, &self.knots);
                Ok(cw_nurbs::NurbsCurve::create_non_rational(
                    &points, 1, &knots, false,
                )?)
            }

            /// Maps every vertex through the full matrix (with the perspective divide) and
            /// recomputes the chord-length knots; any matrix is accepted.
            ///
            /// # Errors
            /// None; the `Result` keeps the transform shape.
            pub fn transform_by(&mut self, matrix: &$M) -> Result<(), GeomError> {
                let points: Vec<$P> = self
                    .points
                    .iter()
                    .map(|p| matrix.transform_point(*p))
                    .collect();
                *self = Self::create(points)?;
                Ok(())
            }

            /// Index of the segment evaluated at `t`: the last knot at or below `t`, clamped
            /// to the last segment (no guard for zero-length segments). `None` with fewer than
            /// two vertices.
            fn segment_index(&self, t: f64) -> Option<usize> {
                let segments = self.points.len().checked_sub(1).filter(|&n| n > 0)?;
                let i = self.knots.partition_point(|&k| k <= t);
                Some(i.saturating_sub(1).min(segments - 1))
            }
        }

        impl cw_math::eval::CurveEvaluator for $T {
            type Point = $P;
            type Vector = $V;

            #[inline]
            fn parameter_range(&self) -> cw_math::Interval {
                cw_math::Interval::new(0.0, self.length())
            }

            /// Point and derivatives at `t` as given: outside `[0, L]` the first or last
            /// segment is extrapolated (the span search clamps to the last segment and has no
            /// zero-length guard, so a zero-length segment gives NaN), and a NaN parameter gives
            /// NaN values.
            fn evaluate(
                &self,
                t: f64,
                order: usize,
            ) -> Result<cw_math::eval::CurveDerivatives<$P, $V>, cw_math::eval::EvalError> {
                let i = self
                    .segment_index(if t.is_nan() { 0.0 } else { t })
                    .ok_or(cw_math::eval::EvalError::Degenerate)?;
                let (a, b) = (self.points[i], self.points[i + 1]);
                let span = self.knots[i + 1] - self.knots[i];
                let u = (t - self.knots[i]) / span;
                // The segment end is returned exactly (`a + u·(b − a)` can round away from
                // it when the coordinates differ greatly in magnitude).
                let p = if u == 1.0 { b } else { a + (b - a) * u };
                let mut out = cw_math::eval::CurveDerivatives::at(p);
                if order >= 1 {
                    // The segment displacement over the parameter span: the unit segment
                    // direction for chord-length knots.
                    out.d1 = (b - a) / span;
                }
                Ok(out)
            }

            /// Parameter of `point` on the polyline. A non-degenerate segment accepts the point
            /// when it lies within the point tolerance of the segment's line and within the
            /// segment's extent (or within the tolerance of its start); among accepting
            /// segments the smallest distance wins and ties go to the first. When none accepts
            /// but the point is within the tolerance of the last vertex, the result is the end
            /// of the range. Any other point — one off the polyline, or a NaN point — gives
            /// `−1`, reported as success.
            fn parameter_at_point(&self, point: $P) -> Result<f64, cw_math::eval::EvalError> {
                let tol = crate::polyline_common::POLYLINE_POINT_TOLERANCE;
                let mut best: Option<(f64, f64)> = None;
                for i in 0..self.points.len().saturating_sub(1) {
                    let (a, b) = (self.points[i], self.points[i + 1]);
                    let d = b - a;
                    let span_squared = d.length_squared();
                    if span_squared.is_nan() || span_squared <= 0.0 {
                        continue;
                    }
                    let u = (point - a).dot(d) / span_squared;
                    let distance = point.distance_to(a + d * u);
                    let in_extent = (0.0..=1.0).contains(&u) || point.distance_to(a) <= tol;
                    if distance <= tol
                        && in_extent
                        && best.map_or(true, |(best_distance, _)| distance < best_distance)
                    {
                        let u = u.clamp(0.0, 1.0);
                        best = Some((
                            distance,
                            self.knots[i] + u * (self.knots[i + 1] - self.knots[i]),
                        ));
                    }
                }
                if let Some((_, t)) = best {
                    return Ok(t);
                }
                if let Some(&last) = self.points.last() {
                    if point.distance_to(last) <= tol {
                        return Ok(self.length());
                    }
                }
                Ok(-1.0)
            }

            /// Strokes of the polyline: the point at `from`, then every vertex after it up to
            /// the last vertex, skipping a vertex within the point tolerance of the point
            /// emitted before it. `to` is checked against the range but does not end the
            /// strokes.
            fn raw_strokes(
                &self,
                from: f64,
                _to: f64,
                _tolerance: f64,
                out: &mut Vec<$P>,
            ) -> Result<(), cw_math::eval::EvalError> {
                let tol = crate::polyline_common::POLYLINE_POINT_TOLERANCE;
                out.clear();
                let mut last = self.evaluate(from, 0)?.point;
                out.push(last);
                for (i, &k) in self.knots.iter().enumerate() {
                    if k > from {
                        let p = self.points[i];
                        if p.distance_to(last) > tol {
                            out.push(p);
                            last = p;
                        }
                    }
                }
                Ok(())
            }
        }
    };
}

/// The accumulated chord-length knots: `knots[0] = 0`, `knots[i + 1] = knots[i] + |p_{i+1} − p_i|`.
pub(crate) fn polyline_knots<P: cw_nurbs::ControlPoint>(points: &[P]) -> Vec<f64> {
    let mut knots = Vec::with_capacity(points.len());
    knots.push(0.0);
    for pair in points.windows(2) {
        let a = pair[0].xyz();
        let b = pair[1].xyz();
        let delta = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        knots.push(knots[knots.len() - 1] + delta.iter().map(|c| c * c).sum::<f64>().sqrt());
    }
    knots
}

/// The degree-1 interpolating NURBS form of a polyline: control points and knots.
///
/// The knots are the clamped averages of the vertex parameters, which for degree 1 are
/// `[t_0, t_0, t_1, …, t_{n−2}, t_{n−1}, t_{n−1}]`. The control points solve the `n × n`
/// interpolation system whose first and last rows are unit rows and whose row `i` holds
/// the two basis values at `t_i` in the columns of the knot span found for `t_i`; a span
/// column past the last one runs into the start of the next row (the last row's unit
/// entry is written afterwards). The system is factored
/// once and solved per coordinate (see [`Lu`]).
pub(crate) fn polyline_nurbs<P: cw_nurbs::ControlPoint>(
    points: &[P],
    params: &[f64],
) -> (Vec<P>, Vec<f64>) {
    // A polyline has at least two vertices.
    let n = points.len();
    let mut knots = Vec::with_capacity(n + 2);
    knots.push(params[0]);
    knots.push(params[0]);
    for &t in &params[1..n.saturating_sub(1)] {
        knots.push(t);
    }
    knots.push(params[n - 1]);
    knots.push(params[n - 1]);
    let mut a = vec![0.0; n * n];
    a[0] = 1.0;
    for (i, &t) in params.iter().enumerate().take(n.saturating_sub(1)).skip(1) {
        let s = knot_span(&knots, 2, t);
        let (k0, k1) = (knots[s], knots[s + 1]);
        let u = (t - k0) / (k1 - k0);
        let basis = [1.0 - u, u];
        for (j, b) in basis.into_iter().enumerate() {
            // The span column, possibly one before the row (span 0, reached for a NaN
            // parameter) or one past it (the last span).
            let at = (n * i + s + j) as i64 - 1;
            a[at as usize] = b;
        }
    }
    a[n * n - 1] = 1.0;
    let lu = Lu::decompose(a, n);
    let mut columns = [vec![0.0; n], vec![0.0; n], vec![0.0; n]];
    for (c, column) in columns.iter_mut().enumerate() {
        for (value, p) in column.iter_mut().zip(points) {
            *value = p.xyz()[c];
        }
        lu.solve(column);
    }
    let control = (0..n)
        .map(|i| P::from_xyz([columns[0][i], columns[1][i], columns[2][i]]))
        .collect();
    (control, knots)
}

/// The knot span of `t` for a curve of the given order: a binary search over spans
/// `order − 1 ..= m − order` for `knots[s] <= t < knots[s + 1]` that stops where its bounds
/// meet when no span holds `t`, clamped to `0 ..= m − 2`.
fn knot_span(knots: &[f64], order: usize, t: f64) -> usize {
    let m = knots.len() as i64;
    let mut lo = order as i64 - 1;
    let mut hi = m - order as i64;
    let mut mid = (lo + hi) / 2;
    while lo < hi {
        let k = knots[mid as usize];
        if k <= t {
            if t < knots[mid as usize + 1] {
                break;
            }
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
        mid = (lo + hi) / 2;
    }
    mid.max(0).min(m - 2) as usize
}

/// A square system factored by Crout's method with partial pivoting: the lower factor
/// keeps the diagonal, the upper factor has a unit diagonal. There is no guard against a
/// zero pivot. A row whose largest magnitude (scanned from 1e-12) is at most 1e-12 stops
/// the factoring before it starts, leaving the matrix as given and every pivot at row 0.
pub(crate) struct Lu {
    a: Vec<f64>,
    n: usize,
    perm: Vec<usize>,
}

impl Lu {
    pub(crate) fn decompose(mut a: Vec<f64>, n: usize) -> Self {
        let mut perm = vec![0; n];
        for r in 0..n {
            let mut big = 1e-12_f64;
            for c in 0..n {
                let v = a[r * n + c].abs();
                big = if v <= big { big } else { v };
            }
            if big <= 1e-12 {
                return Self { a, n, perm };
            }
        }
        for j in 0..n {
            let mut big = 0.0_f64;
            let mut p = j;
            for i in 0..n {
                let mut sum = a[i * n + j];
                for k in 0..i.min(j) {
                    sum -= a[k * n + j] * a[i * n + k];
                }
                if i < j {
                    a[i * n + j] = sum / a[i * n + i];
                } else {
                    a[i * n + j] = sum;
                    if big < sum.abs() {
                        big = sum.abs();
                        p = i;
                    }
                }
            }
            perm[j] = p;
            if p != j {
                for c in 0..n {
                    a.swap(p * n + c, j * n + c);
                }
            }
        }
        Self { a, n, perm }
    }

    /// Solves in place: forward substitution from the first non-zero right-hand entry,
    /// dividing by the lower diagonal, then back substitution on the unit upper factor.
    pub(crate) fn solve(&self, b: &mut [f64]) {
        let (a, n) = (&self.a, self.n);
        let mut first: Option<usize> = None;
        for i in 0..n {
            let ip = self.perm[i];
            let mut sum = b[ip];
            b[ip] = b[i];
            match first {
                None => {
                    if sum != 0.0 {
                        first = Some(i);
                    }
                }
                Some(s) => {
                    for k in s..i {
                        sum -= a[i * n + k] * b[k];
                    }
                }
            }
            b[i] = sum / a[i * n + i];
        }
        for i in (0..n.saturating_sub(1)).rev() {
            let mut sum = b[i];
            for k in i + 1..n {
                sum -= a[i * n + k] * b[k];
            }
            b[i] = sum;
        }
    }
}

pub(crate) use polyline_common;
