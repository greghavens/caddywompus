//! Enum dispatch of the curve evaluator.

/// Implements [`CurveEvaluator`](cw_math::eval::CurveEvaluator) for a curve enum by forwarding
/// every method that a variant may override to the variant.
macro_rules! dispatch_curve_evaluator {
    ($E:ident, $P:ty, $V:ty, [$($var:ident),+]) => {
        impl cw_math::eval::CurveEvaluator for $E {
            type Point = $P;
            type Vector = $V;

            #[inline]
            fn parameter_range(&self) -> cw_math::Interval {
                match self { $($E::$var(c) => c.parameter_range(),)+ }
            }

            #[inline]
            fn evaluate(
                &self,
                t: f64,
                order: usize,
            ) -> Result<cw_math::eval::CurveDerivatives<$P, $V>, cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.evaluate(t, order),)+ }
            }

            #[inline]
            fn parameter_at_point(&self, point: $P) -> Result<f64, cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.parameter_at_point(point),)+ }
            }

            #[inline]
            fn period(&self) -> Option<f64> {
                match self { $($E::$var(c) => c.period(),)+ }
            }

            #[inline]
            fn is_closed(&self) -> bool {
                match self { $($E::$var(c) => c.is_closed(),)+ }
            }

            fn length_between(&self, from: f64, to: f64) -> Result<f64, cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.length_between(from, to),)+ }
            }

            fn parameter_at_length(
                &self,
                from: f64,
                length: f64,
            ) -> Result<f64, cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.parameter_at_length(from, length),)+ }
            }

            fn strokes(
                &self,
                from: f64,
                to: f64,
                tolerance: f64,
                out: &mut Vec<$P>,
            ) -> Result<(), cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.strokes(from, to, tolerance, out),)+ }
            }

            fn points_at(
                &self,
                params: &[f64],
                out: &mut [$P],
            ) -> Result<(), cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.points_at(params, out),)+ }
            }

            fn first_derivatives(
                &self,
                params: &[f64],
                out: &mut [$V],
            ) -> Result<(), cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.first_derivatives(params, out),)+ }
            }

            fn second_derivatives(
                &self,
                params: &[f64],
                out: &mut [$V],
            ) -> Result<(), cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.second_derivatives(params, out),)+ }
            }

            fn third_derivatives(
                &self,
                params: &[f64],
                out: &mut [$V],
            ) -> Result<(), cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.third_derivatives(params, out),)+ }
            }

            fn tangents(
                &self,
                params: &[f64],
                out: &mut [$V],
            ) -> Result<(), cw_math::eval::EvalError> {
                match self { $($E::$var(c) => c.tangents(params, out),)+ }
            }
        }
    };
}

pub(crate) use dispatch_curve_evaluator;
