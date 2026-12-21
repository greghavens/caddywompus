//! Members shared by [`Polyline2D`](crate::Polyline2D) and [`Polyline3D`](crate::Polyline3D).
//!
//! The parameterisation is the accumulated chord length (Fusion's
//! `AcGeImpPolyline3d::setKnots` stores knots at `offset_0x10` with `knots[0] = 0` and
//! `knots[i + 1] = knots[i] + |p_{i+1} − p_i|`): the curve spans `[0, L]` with `L` the total
//! chord length, the first derivative on a segment is the unit segment direction
//! (`AcGeImpPolyline3d::evaluate` divides the segment displacement by the parameter span),
//! and at an interior knot the right-hand segment wins
//! (`AcGeKnotVector::getInterval`). Zero-length segments are skipped by the span search
//! (cw-geom choice; Fusion's behaviour is untested), and `t = L` clamps to the last
//! non-degenerate segment.

/// Implements the constructor, accessors and the curve evaluator of a polyline type with
/// fields `points` (the vertices, at least two, repeated vertices allowed) and `knots`
/// (the accumulated chord lengths, `knots[0] = 0`, one entry per vertex).
macro_rules! polyline_common {
    ($T:ident, $P:ident, $V:ident, $M:ident, $affine:path, $curve_type:expr, $CT:ty, $NURBS:ty, $dim:literal, $mk:expr) => {
        impl $T {
            /// Creates the polyline through `points` (at least two; repeated vertices are
            /// allowed).
            ///
            /// # Errors
            /// `invalid argument points` when there are fewer than two points or a coordinate
            /// is not finite.
            pub fn create(points: Vec<$P>) -> Result<Self, GeomError> {
                if points.len() < 2 || !crate::polyline_common::polyline_points_are_valid(&points) {
                    return crate::error::invalid("invalid argument points");
                }
                let knots = crate::polyline_common::polyline_knots(&points);
                Ok(Self { points, knots })
            }

            /// Creates the polyline from a flat coordinate array: `$dim` coordinates per
            /// vertex, and the array must hold complete pairs at least (a partial final
            /// pair is rejected, not truncated).
            ///
            /// # Errors
            /// `invalid argument pointCoordinates` when the array does not hold a whole
            /// number of vertices, fewer than two vertices, or a non-finite coordinate.
            pub fn create_by_array(coordinates: &[f64]) -> Result<Self, GeomError> {
                if coordinates.len() % $dim != 0 || coordinates.len() / $dim < 2 {
                    return crate::error::invalid("invalid argument pointCoordinates");
                }
                let mut points = Vec::with_capacity(coordinates.len() / $dim);
                for chunk in coordinates.chunks($dim) {
                    points.push(($mk)(chunk));
                }
                if !crate::polyline_common::polyline_points_are_valid(&points) {
                    return crate::error::invalid("invalid argument pointCoordinates");
                }
                let knots = crate::polyline_common::polyline_knots(&points);
                Ok(Self { points, knots })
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

            /// Replaces the whole definition (at least two points; repeated vertices are
            /// allowed).
            ///
            /// # Errors
            /// `invalid argument value` when there are fewer than two points or a coordinate
            /// is not finite; the polyline is unchanged.
            pub fn set_points(&mut self, points: Vec<$P>) -> Result<(), GeomError> {
                if points.len() < 2 || !crate::polyline_common::polyline_points_are_valid(&points) {
                    return crate::error::invalid("invalid argument value");
                }
                self.points = points;
                self.knots = crate::polyline_common::polyline_knots(&self.points);
                Ok(())
            }

            /// The curve type.
            #[inline]
            #[must_use]
            pub fn curve_type(&self) -> $CT {
                $curve_type
            }

            /// The total chord length (the end of the parameter range).
            #[inline]
            #[must_use]
            pub fn length(&self) -> f64 {
                *self
                    .knots
                    .last()
                    .expect("a polyline has at least two vertices")
            }

            /// The polyline as a degree-1 non-rational NURBS curve (Fusion's
            /// `asNurbsCurve`): the control points are the vertices and the knots are the
            /// polyline's own chord-length knots with the first and last doubled
            /// (`[k0, k0, k1, …, k_{n−1}, k_{n−1}]`), so the NURBS curve has the polyline's
            /// parameterisation. A polyline with a zero-length segment fails (the doubled
            /// end knot would repeat above the degree multiplicity).
            ///
            /// # Errors
            /// As [`NurbsCurve::create_non_rational`](cw_nurbs::NurbsCurve::create_non_rational)
            /// (a zero-length segment gives a knot multiplicity above the degree).
            pub fn as_nurbs_curve(&self) -> Result<$NURBS, GeomError> {
                let mut knots = Vec::with_capacity(self.knots.len() + 2);
                knots.push(self.knots[0]);
                knots.extend_from_slice(&self.knots);
                knots.push(self.knots[self.knots.len() - 1]);
                Ok(cw_nurbs::NurbsCurve::create_non_rational(
                    &self.points,
                    1,
                    &knots,
                    false,
                )?)
            }

            /// Applies an affine transform to every vertex.
            ///
            /// # Errors
            /// `invalid argument matrix` when the matrix is not affine or not finite, or maps
            /// a vertex onto a non-finite point; the polyline is unchanged.
            pub fn transform_by(&mut self, matrix: &$M) -> Result<(), GeomError> {
                $affine(matrix)?;
                let points: Vec<$P> = self
                    .points
                    .iter()
                    .map(|p| matrix.transform_point(*p))
                    .collect();
                if !crate::polyline_common::polyline_points_are_valid(&points) {
                    return crate::error::invalid(crate::util::MATRIX_MESSAGE);
                }
                self.points = points;
                self.knots = crate::polyline_common::polyline_knots(&self.points);
                Ok(())
            }

            /// Index of the segment containing `t` (`knots[i] <= t < knots[i + 1]`; the
            /// right-hand segment wins at an interior knot, `t = L` clamps to the last
            /// non-degenerate segment). `None` for a fully degenerate polyline.
            fn segment_index(&self, t: f64) -> Option<usize> {
                let total = self.length();
                let t = t.clamp(0.0, total);
                if t >= total {
                    return (0..self.knots.len() - 1)
                        .rev()
                        .find(|&i| self.knots[i + 1] > self.knots[i]);
                }
                // First knot strictly above `t`: the segment before it satisfies
                // `knots[i] <= t < knots[i + 1]`, and zero-length segments can never
                // satisfy that, so they are skipped.
                let mut lo = 0;
                let mut hi = self.knots.len();
                while lo < hi {
                    let mid = (lo + hi) / 2;
                    if self.knots[mid] > t {
                        hi = mid;
                    } else {
                        lo = mid + 1;
                    }
                }
                Some(lo - 1)
            }
        }

        impl cw_math::eval::CurveEvaluator for $T {
            type Point = $P;
            type Vector = $V;

            #[inline]
            fn parameter_range(&self) -> cw_math::Interval {
                cw_math::Interval::new(0.0, self.length())
            }

            fn evaluate(
                &self,
                t: f64,
                order: usize,
            ) -> Result<cw_math::eval::CurveDerivatives<$P, $V>, cw_math::eval::EvalError> {
                let range = self.parameter_range();
                cw_math::eval::check_parameter(range, None, t)?;
                let i = self
                    .segment_index(t)
                    .ok_or(cw_math::eval::EvalError::Degenerate)?;
                let (a, b) = (self.points[i], self.points[i + 1]);
                let span = self.knots[i + 1] - self.knots[i];
                let u = (t.clamp(0.0, self.length()) - self.knots[i]) / span;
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

            /// Parameter of the closest polyline point: the projection onto each
            /// non-degenerate segment, clamped to the segment, with the smallest parameter
            /// winning ties. A fully degenerate polyline has no closest point.
            fn parameter_at_point(&self, point: $P) -> Result<f64, cw_math::eval::EvalError> {
                if !point.finite() {
                    return Err(cw_math::eval::EvalError::NonFinite);
                }
                let mut best: Option<(f64, f64)> = None;
                for i in 0..self.points.len() - 1 {
                    let (a, b) = (self.points[i], self.points[i + 1]);
                    let d = b - a;
                    let span_squared = d.length_squared();
                    if span_squared == 0.0 {
                        continue;
                    }
                    let u = ((point - a).dot(d) / span_squared).clamp(0.0, 1.0);
                    let distance = point.distance_squared_to(a + d * u);
                    if best.map_or(true, |(best_distance, _)| distance < best_distance) {
                        best = Some((
                            distance,
                            self.knots[i] + u * (self.knots[i + 1] - self.knots[i]),
                        ));
                    }
                }
                best.map(|(_, t)| t)
                    .ok_or(cw_math::eval::EvalError::Degenerate)
            }

            #[inline]
            fn length_between(&self, from: f64, to: f64) -> Result<f64, cw_math::eval::EvalError> {
                let range = self.parameter_range();
                cw_math::eval::check_parameter(range, None, from)?;
                cw_math::eval::check_parameter(range, None, to)?;
                // The parameterisation is the arc length: the length is `|to − from|`.
                Ok((to - from).abs())
            }

            fn parameter_at_length(
                &self,
                from: f64,
                length: f64,
            ) -> Result<f64, cw_math::eval::EvalError> {
                if !length.is_finite() {
                    return Err(cw_math::eval::EvalError::NonFinite);
                }
                let range = self.parameter_range();
                cw_math::eval::check_parameter(range, None, from)?;
                let t = from + length;
                cw_math::eval::check_parameter(range, None, t)?;
                Ok(t.clamp(range.start, range.end))
            }

            fn strokes(
                &self,
                from: f64,
                to: f64,
                tolerance: f64,
                out: &mut Vec<$P>,
            ) -> Result<(), cw_math::eval::EvalError> {
                if tolerance.is_nan() || tolerance <= 0.0 {
                    return Err(cw_math::eval::EvalError::InvalidTolerance);
                }
                let range = self.parameter_range();
                cw_math::eval::check_parameter(range, None, from)?;
                cw_math::eval::check_parameter(range, None, to)?;
                // The exact polyline: both end points and every vertex strictly between
                // them (the chord deviation is zero on each segment).
                let (from, to) = (
                    from.clamp(range.start, range.end),
                    to.clamp(range.start, range.end),
                );
                out.clear();
                out.push(self.point_at(from)?);
                // Interior vertices strictly between the endpoints, visited in the direction
                // of travel: a forward stroke ascends the knot indices, a reverse stroke
                // descends them (the stroke follows the polyline back, never across it).
                if from <= to {
                    for (i, &k) in self.knots.iter().enumerate().skip(1) {
                        if from < k && k < to {
                            out.push(self.points[i]);
                        }
                    }
                } else {
                    for (i, &k) in self.knots.iter().enumerate().rev().skip(1) {
                        if to < k && k < from {
                            out.push(self.points[i]);
                        }
                    }
                }
                if from != to {
                    out.push(self.point_at(to)?);
                }
                Ok(())
            }
        }
    };
}

/// True when every point of a polyline definition is finite (the vertex count is checked
/// separately).
pub(crate) fn polyline_points_are_valid<P: crate::conventions::PointLike>(points: &[P]) -> bool {
    points.iter().all(|p| p.finite())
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

pub(crate) use polyline_common;
