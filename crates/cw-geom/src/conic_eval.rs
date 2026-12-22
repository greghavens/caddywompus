//! The curve evaluator shared by every circular and elliptical curve type.

/// Implements [`CurveEvaluator`](cw_math::eval::CurveEvaluator) for a type with inherent
/// methods `conic(&self) -> Conic<P>`, `param_range(&self) -> Interval`,
/// `is_full(&self) -> bool` (a full, periodic curve), `circle_radius(&self) -> Option<f64>`
/// (the radius when the curve is circular, enabling the closed-form lengths) and the method
/// named by the fourth argument, which returns the major radius (the radius of a circle).
///
/// Every parameter is checked with the angle rule
/// ([`angle_parameter_check`](cw_math::eval::angle_parameter_check)) and evaluated where it
/// is; strokes come from the fixed-step conic sampler
/// ([`conic_strokes`](cw_math::eval::numeric::conic_strokes)); circular curves use the
/// closed-form length and parameter-at-length, other conics the shared integrator.
macro_rules! conic_evaluator {
    ($T:ty, $P:ty, $V:ty, $major_radius:ident) => {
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
                Ok(self.conic().eval(t, order))
            }

            /// The angle rule: the parameter is wrapped by whole turns into the range, and a
            /// parameter that lands in the gap of an arc is accepted only when its point lies
            /// within the equal-point tolerance of the arc's start or end point.
            fn validate_parameter(&self, t: f64) -> Result<(), cw_math::eval::EvalError> {
                let r = self.param_range();
                let c = self.conic();
                cw_math::eval::angle_parameter_check(
                    t,
                    r.start,
                    r.end,
                    || c.point(t),
                    c.point(r.start),
                    c.point(r.end),
                )
            }

            /// As the default, but with the conic built once per batch.
            fn points_at(
                &self,
                params: &[f64],
                out: &mut [$P],
            ) -> Result<(), cw_math::eval::EvalError> {
                let c = self.conic();
                cw_math::eval::run_batch(
                    params,
                    out,
                    |t| self.validate_parameter(t),
                    |t| Ok(c.point(t)),
                )
            }

            /// As the default, but with the conic built once per batch.
            fn first_derivatives(
                &self,
                params: &[f64],
                out: &mut [$V],
            ) -> Result<(), cw_math::eval::EvalError> {
                let c = self.conic();
                cw_math::eval::run_batch(
                    params,
                    out,
                    |t| self.validate_parameter(t),
                    |t| Ok(c.eval(t, 1).d1),
                )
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

            /// A circular curve measures the counter-clockwise arc from `from` to `to`
            /// ([`circular_length`](cw_math::eval::numeric::circular_length), never
            /// negative); another conic integrates its speed (signed).
            fn raw_length_between(
                &self,
                from: f64,
                to: f64,
            ) -> Result<f64, cw_math::eval::EvalError> {
                match self.circle_radius() {
                    Some(radius) => {
                        let c = self.conic();
                        Ok(cw_math::eval::numeric::circular_length(
                            c.center,
                            radius,
                            c.point(from),
                            c.point(to),
                            from,
                            to,
                            |a, b| <$V as crate::conic::ConicTurn>::turn(a, b, c.a, c.b),
                        ))
                    }
                    None => cw_math::eval::numeric::arc_length(self, from, to),
                }
            }

            /// A circular curve uses the closed form
            /// ([`circular_parameter_at_length`](cw_math::eval::numeric::circular_parameter_at_length));
            /// another conic the shared search.
            fn raw_parameter_at_length(
                &self,
                from: f64,
                length: f64,
            ) -> Result<f64, cw_math::eval::EvalError> {
                match self.circle_radius() {
                    Some(radius) => {
                        let r = self.param_range();
                        cw_math::eval::numeric::circular_parameter_at_length(
                            from, length, radius, r.start, r.end,
                        )
                    }
                    None => cw_math::eval::numeric::parameter_at_length(self, from, length),
                }
            }

            /// The fixed-step conic sampler.
            fn raw_strokes(
                &self,
                from: f64,
                to: f64,
                tolerance: f64,
                out: &mut Vec<$P>,
            ) -> Result<(), cw_math::eval::EvalError> {
                let c = self.conic();
                cw_math::eval::numeric::conic_strokes(
                    c.center,
                    c.a,
                    c.b,
                    self.$major_radius(),
                    0.0,
                    from,
                    to,
                    tolerance,
                    out,
                );
                Ok(())
            }
        }
    };
}

pub(crate) use conic_evaluator;
