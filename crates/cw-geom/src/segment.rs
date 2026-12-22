//! Members shared by [`Line2D`](crate::Line2D) and [`Line3D`](crate::Line3D).

/// Implements the constructor, accessors and the curve evaluator of a line segment type with
/// fields `start` and `end`, parameterised as `start + t·(end − start)` over `[0, 1]`.
macro_rules! segment_common {
    ($T:ident, $P:ident, $V:ident, $M:ident, $affine:path, $curve_type:expr, $CT:ty) => {
        impl $T {
            /// Creates the segment from `start_point` (parameter 0) to `end_point`
            /// (parameter 1).
            ///
            /// # Errors
            /// `argument endPoint is invalid` when the points coincide under the global point
            /// tolerance or a coordinate is not finite (see
            /// [`line_points_are_valid`](crate::conventions::line_points_are_valid)).
            #[inline]
            pub fn create(start_point: $P, end_point: $P) -> Result<Self, GeomError> {
                if !line_points_are_valid(start_point, end_point) {
                    return invalid("argument endPoint is invalid");
                }
                Ok(Self {
                    start: start_point,
                    end: end_point,
                })
            }

            /// The curve type.
            #[inline]
            #[must_use]
            pub fn curve_type(&self) -> $CT {
                $curve_type
            }

            /// Start point (parameter 0).
            #[inline]
            #[must_use]
            pub fn start_point(&self) -> $P {
                self.start
            }

            /// End point (parameter 1).
            #[inline]
            #[must_use]
            pub fn end_point(&self) -> $P {
                self.end
            }

            /// Replaces the start point.
            ///
            /// # Errors
            /// `argument value is invalid` when the new start coincides with the end point or is
            /// not finite; the segment is unchanged.
            pub fn set_start_point(&mut self, value: $P) -> Result<(), GeomError> {
                if !line_points_are_valid(value, self.end) {
                    return invalid("argument value is invalid");
                }
                self.start = value;
                Ok(())
            }

            /// Replaces the end point.
            ///
            /// # Errors
            /// `argument value is invalid` when the new end coincides with the start point or is
            /// not finite; the segment is unchanged.
            pub fn set_end_point(&mut self, value: $P) -> Result<(), GeomError> {
                if !line_points_are_valid(self.start, value) {
                    return invalid("argument value is invalid");
                }
                self.end = value;
                Ok(())
            }

            /// `(startPoint, endPoint)`.
            #[inline]
            #[must_use]
            pub fn get_data(&self) -> ($P, $P) {
                (self.start, self.end)
            }

            /// Replaces the whole definition (same rules as [`create`](Self::create)).
            ///
            /// # Errors
            /// As [`create`](Self::create); the segment is unchanged on error.
            pub fn set(&mut self, start_point: $P, end_point: $P) -> Result<(), GeomError> {
                *self = Self::create(start_point, end_point)?;
                Ok(())
            }

            /// `end − start`, the first derivative.
            #[inline]
            #[must_use]
            pub fn direction(&self) -> $V {
                self.end - self.start
            }

            /// The segment as a degree-1 NURBS curve (Fusion's `asNurbsCurve`): degree 1,
            /// knots `[0, 0, L, L]` with `L` the segment length, so the NURBS curve spans
            /// `[0, L]` while the segment spans `[0, 1]`.
            ///
            /// # Errors
            /// None for a valid segment.
            pub fn as_nurbs_curve(&self) -> Result<cw_nurbs::NurbsCurve<$P>, GeomError> {
                crate::nurbs_form::segment_nurbs(self.start, self.end)
            }

            /// Segment length.
            #[inline]
            #[must_use]
            pub fn length(&self) -> f64 {
                self.direction().length()
            }

            /// Applies an affine transform to both end points.
            ///
            /// # Errors
            /// `argument matrix is invalid` when the matrix is not affine or not finite, or maps
            /// the end points onto each other; the segment is unchanged.
            pub fn transform_by(&mut self, matrix: &$M) -> Result<(), GeomError> {
                $affine(matrix)?;
                let s = matrix.transform_point(self.start);
                let e = matrix.transform_point(self.end);
                if !line_points_are_valid(s, e) {
                    return invalid(crate::util::MATRIX_MESSAGE);
                }
                self.start = s;
                self.end = e;
                Ok(())
            }
        }

        impl CurveEvaluator for $T {
            type Point = $P;
            type Vector = $V;

            #[inline]
            fn parameter_range(&self) -> Interval {
                Interval::new(0.0, 1.0)
            }

            /// Point and derivatives at `t` as given: `start + t·(end − start)`, extrapolated
            /// outside `[0, 1]`. The end point is returned exactly at `t = 1`
            /// (`start + 1·(end − start)` can round away from it when the coordinates differ
            /// greatly in magnitude).
            #[inline]
            fn evaluate(
                &self,
                t: f64,
                order: usize,
            ) -> Result<CurveDerivatives<$P, $V>, EvalError> {
                let d = self.end - self.start;
                let p = if t == 1.0 {
                    self.end
                } else {
                    self.start + d * t
                };
                let mut out = CurveDerivatives::at(p);
                if order >= 1 {
                    out.d1 = d;
                }
                Ok(out)
            }

            /// Parameter of the closest point of the segment (the projection, clamped to
            /// `[0, 1]`).
            #[inline]
            fn parameter_at_point(&self, point: $P) -> Result<f64, EvalError> {
                let d = self.end - self.start;
                let t = (point - self.start).dot(d) / d.length_squared();
                if t.is_nan() {
                    return Err(EvalError::NonFinite);
                }
                Ok(t.clamp(0.0, 1.0))
            }

            /// The segment rule ([`segment_parameter_valid`]): a parameter outside `[0, 1]`
            /// is accepted while its point lies within the equal-point tolerance of either
            /// end point.
            #[inline]
            fn validate_parameter(&self, t: f64) -> Result<(), EvalError> {
                let at_t = self.start + (self.end - self.start) * t;
                if segment_parameter_valid(t, at_t, self.start, self.end) {
                    Ok(())
                } else {
                    Err(EvalError::ParameterOutOfRange { parameter: t })
                }
            }

            /// The chord distance between the two parameters' points, never negative
            /// ([`numeric::line_length`]).
            #[inline]
            fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
                Ok(numeric::line_length(
                    self.start,
                    self.end - self.start,
                    from,
                    to,
                ))
            }

            /// `from + length / |end − start|`, extrapolated past either end
            /// ([`numeric::line_parameter_at_length`]).
            #[inline]
            fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
                Ok(numeric::line_parameter_at_length(
                    from,
                    length,
                    self.length(),
                ))
            }
        }
    };
}

pub(crate) use segment_common;
