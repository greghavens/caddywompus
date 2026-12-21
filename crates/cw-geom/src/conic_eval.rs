//! The curve evaluator shared by every circular and elliptical curve type.

/// Implements [`CurveEvaluator`](cw_math::eval::CurveEvaluator) for a type with inherent
/// methods `conic(&self) -> Conic<P>`, `param_range(&self) -> Interval`,
/// `is_full(&self) -> bool` (a full, periodic curve) and `circle_radius(&self) -> Option<f64>`
/// (the radius when the curve is circular, enabling closed-form lengths and strokes).
macro_rules! conic_evaluator {
    ($T:ty, $P:ty, $V:ty) => {
        impl $T {
            /// The curve as a NURBS curve (Fusion's `asNurbsCurve`): an exact rational
            /// quadratic with the same start, end and direction (see
            /// [`conic_nurbs_knot_range`](crate::conventions::conic_nurbs_knot_range) for its
            /// knots).
            ///
            /// # Errors
            /// [`GeomError::Nurbs`](crate::GeomError::Nurbs) when the control points overflow
            /// (radii near the largest finite number).
            pub fn as_nurbs_curve(
                &self,
            ) -> Result<cw_nurbs::NurbsCurve<$P>, crate::error::GeomError> {
                crate::nurbs_form::conic_nurbs(&self.conic(), self.param_range())
            }
        }

        impl cw_math::eval::CurveEvaluator for $T {
            type Point = $P;
            type Vector = $V;

            #[inline]
            fn parameter_range(&self) -> cw_math::Interval {
                self.param_range()
            }

            #[inline]
            fn period(&self) -> Option<f64> {
                self.is_full().then_some(std::f64::consts::TAU)
            }

            #[inline]
            fn evaluate(
                &self,
                t: f64,
                order: usize,
            ) -> Result<cw_math::eval::CurveDerivatives<$P, $V>, cw_math::eval::EvalError> {
                cw_math::eval::check_parameter(self.param_range(), self.period(), t)?;
                Ok(self.conic().eval(t, order))
            }

            /// As the default, but with the conic (and its second axis) built once per batch.
            fn points_at(
                &self,
                params: &[f64],
                out: &mut [$P],
            ) -> Result<(), cw_math::eval::EvalError> {
                let (c, r, p) = (self.conic(), self.param_range(), self.period());
                cw_math::eval::run_batch(params, out, |t| {
                    cw_math::eval::check_parameter(r, p, t)?;
                    Ok(c.point(t))
                })
            }

            /// As the default, but with the conic built once per batch.
            fn first_derivatives(
                &self,
                params: &[f64],
                out: &mut [$V],
            ) -> Result<(), cw_math::eval::EvalError> {
                let (c, r, p) = (self.conic(), self.param_range(), self.period());
                cw_math::eval::run_batch(params, out, |t| {
                    cw_math::eval::check_parameter(r, p, t)?;
                    Ok(c.eval(t, 1).d1)
                })
            }

            /// Parameter of the closest point: for a full curve in `[0, 2π)`, for an arc
            /// within its range (an end when the closest point of the full curve is outside
            /// the arc).
            fn parameter_at_point(&self, point: $P) -> Result<f64, cw_math::eval::EvalError> {
                if !crate::conventions::PointLike::finite(point) {
                    return Err(cw_math::eval::EvalError::NonFinite);
                }
                let c = self.conic();
                if self.is_full() {
                    Ok(c.closest_angle(point))
                } else {
                    let r = self.param_range();
                    Ok(c.closest_parameter_in(point, r.start, r.end))
                }
            }

            fn length_between(&self, from: f64, to: f64) -> Result<f64, cw_math::eval::EvalError> {
                match self.circle_radius() {
                    Some(radius) => {
                        let (r, p) = (self.param_range(), self.period());
                        cw_math::eval::check_parameter(r, p, from)?;
                        cw_math::eval::check_parameter(r, p, to)?;
                        Ok((to - from).abs() * radius)
                    }
                    None => cw_math::eval::numeric::arc_length(self, from, to),
                }
            }

            fn parameter_at_length(
                &self,
                from: f64,
                length: f64,
            ) -> Result<f64, cw_math::eval::EvalError> {
                match self.circle_radius() {
                    Some(radius) => {
                        if !length.is_finite() {
                            return Err(cw_math::eval::EvalError::NonFinite);
                        }
                        let (r, p) = (self.param_range(), self.period());
                        cw_math::eval::check_parameter(r, p, from)?;
                        let t = from + length / radius;
                        cw_math::eval::check_parameter(r, p, t)?;
                        Ok(if p.is_some() { t } else { r.clamp(t) })
                    }
                    None => cw_math::eval::numeric::parameter_at_length(self, from, length),
                }
            }

            fn strokes(
                &self,
                from: f64,
                to: f64,
                tolerance: f64,
                out: &mut Vec<$P>,
            ) -> Result<(), cw_math::eval::EvalError> {
                match self.circle_radius() {
                    Some(radius) => {
                        if tolerance.is_nan() || tolerance <= 0.0 {
                            return Err(cw_math::eval::EvalError::InvalidTolerance);
                        }
                        let (r, p) = (self.param_range(), self.period());
                        cw_math::eval::check_parameter(r, p, from)?;
                        cw_math::eval::check_parameter(r, p, to)?;
                        out.clear();
                        let c = self.conic();
                        if from == to {
                            out.push(c.point(from));
                            return Ok(());
                        }
                        // A span or tolerance needing more chords than the stroke limit is
                        // rejected rather than allocated.
                        let n = crate::conic::circle_stroke_steps(radius, to - from, tolerance)
                            .ok_or(cw_math::eval::EvalError::InvalidTolerance)?;
                        out.reserve(n + 1);
                        let step = (to - from) / n as f64;
                        for i in 0..n {
                            out.push(c.point(from + step * i as f64));
                        }
                        out.push(c.point(to));
                        Ok(())
                    }
                    None => {
                        cw_math::eval::numeric::adaptive_strokes(self, from, to, tolerance, out)
                    }
                }
            }
        }
    };
}

pub(crate) use conic_evaluator;
