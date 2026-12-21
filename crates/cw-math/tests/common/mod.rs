//! Simple closed-form evaluators used by the integration tests and the benchmarks.

#![allow(dead_code)]

use std::f64::consts::{FRAC_PI_2, TAU};

use cw_math::eval::Singularities;
use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, EvalError, SurfaceDerivatives, SurfaceEvaluator,
    check_parameter, check_uv,
};
use cw_math::{Interval, Point2, Point3, Vector2, Vector3};

/// Segment `p0 + t (p1 − p0)`, `t ∈ [0, 1]`.
#[derive(Debug, Clone, Copy)]
pub struct Segment3 {
    pub p0: Point3,
    pub p1: Point3,
}

impl CurveEvaluator for Segment3 {
    type Point = Point3;
    type Vector = Vector3;
    fn parameter_range(&self) -> Interval {
        Interval::new(0.0, 1.0)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        check_parameter(self.parameter_range(), None, t)?;
        let d = self.p1 - self.p0;
        Ok(CurveDerivatives {
            point: self.p0 + d * t,
            d1: d,
            d2: Vector3::ZERO,
            d3: Vector3::ZERO,
        })
    }
    fn parameter_at_point(&self, p: Point3) -> Result<f64, EvalError> {
        let d = self.p1 - self.p0;
        let len2 = d.length_squared();
        if len2 == 0.0 {
            // A collapsed segment: every parameter gives the same point.
            return Ok(0.0);
        }
        Ok(((p - self.p0).dot(d) / len2).clamp(0.0, 1.0))
    }
}

/// Infinite line `origin + t·direction`.
#[derive(Debug, Clone, Copy)]
pub struct Line3 {
    pub origin: Point3,
    pub direction: Vector3,
}

impl CurveEvaluator for Line3 {
    type Point = Point3;
    type Vector = Vector3;
    fn parameter_range(&self) -> Interval {
        Interval::UNBOUNDED
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        check_parameter(self.parameter_range(), None, t)?;
        Ok(CurveDerivatives {
            point: self.origin + self.direction * t,
            d1: self.direction,
            d2: Vector3::ZERO,
            d3: Vector3::ZERO,
        })
    }
    fn parameter_at_point(&self, p: Point3) -> Result<f64, EvalError> {
        Ok((p - self.origin).dot(self.direction) / self.direction.length_squared())
    }
}

/// Full circle in 2D, periodic over `[0, 2π]`.
#[derive(Debug, Clone, Copy)]
pub struct Circle2 {
    pub center: Point2,
    pub radius: f64,
}

impl CurveEvaluator for Circle2 {
    type Point = Point2;
    type Vector = Vector2;
    fn parameter_range(&self) -> Interval {
        Interval::new(0.0, TAU)
    }
    fn period(&self) -> Option<f64> {
        Some(TAU)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point2, Vector2>, EvalError> {
        check_parameter(self.parameter_range(), self.period(), t)?;
        let (s, c) = t.sin_cos();
        let r = self.radius;
        Ok(CurveDerivatives {
            point: self.center + Vector2::new(r * c, r * s),
            d1: Vector2::new(-r * s, r * c),
            d2: Vector2::new(-r * c, -r * s),
            d3: Vector2::new(r * s, -r * c),
        })
    }
    fn parameter_at_point(&self, p: Point2) -> Result<f64, EvalError> {
        let v = p - self.center;
        let a = v.y.atan2(v.x);
        Ok(if a < 0.0 { a + TAU } else { a })
    }
}

/// Helix `(r cos t, r sin t, c t)` over `[0, turns·2π]`.
#[derive(Debug, Clone, Copy)]
pub struct Helix3 {
    pub radius: f64,
    pub rise_per_radian: f64,
    pub turns: f64,
}

impl CurveEvaluator for Helix3 {
    type Point = Point3;
    type Vector = Vector3;
    fn parameter_range(&self) -> Interval {
        Interval::new(0.0, self.turns * TAU)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        check_parameter(self.parameter_range(), None, t)?;
        let (s, c) = t.sin_cos();
        let (r, h) = (self.radius, self.rise_per_radian);
        Ok(CurveDerivatives {
            point: Point3::new(r * c, r * s, h * t),
            d1: Vector3::new(-r * s, r * c, h),
            d2: Vector3::new(-r * c, -r * s, 0.0),
            d3: Vector3::new(r * s, -r * c, 0.0),
        })
    }
    fn parameter_at_point(&self, p: Point3) -> Result<f64, EvalError> {
        let guess = (p.z / self.rise_per_radian).clamp(0.0, self.turns * TAU);
        cw_math::eval::numeric::refine_closest_parameter(self, p, guess)
    }
}

/// Sphere `c + r (cos v cos u, cos v sin u, sin v)`, `u ∈ [0, 2π]` periodic,
/// `v ∈ [−π/2, π/2]`.
#[derive(Debug, Clone, Copy)]
pub struct Sphere {
    pub center: Point3,
    pub radius: f64,
}

impl SurfaceEvaluator for Sphere {
    fn u_range(&self) -> Interval {
        Interval::new(0.0, TAU)
    }
    fn v_range(&self) -> Interval {
        Interval::new(-FRAC_PI_2, FRAC_PI_2)
    }
    fn period_u(&self) -> Option<f64> {
        Some(TAU)
    }
    fn singularities_v(&self) -> Singularities {
        Singularities::new(&[-FRAC_PI_2, FRAC_PI_2])
    }
    fn evaluate(&self, uv: Point2, _order: usize) -> Result<SurfaceDerivatives, EvalError> {
        check_uv(self.u_range(), self.v_range(), self.period_u(), None, uv)?;
        let r = self.radius;
        let (su, cu) = uv.x.sin_cos();
        let (sv, cv) = uv.y.sin_cos();
        Ok(SurfaceDerivatives {
            point: self.center + Vector3::new(r * cv * cu, r * cv * su, r * sv),
            du: Vector3::new(-cv * su, cv * cu, 0.0) * r,
            dv: Vector3::new(-sv * cu, -sv * su, cv) * r,
            duu: Vector3::new(-cv * cu, -cv * su, 0.0) * r,
            duv: Vector3::new(sv * su, -sv * cu, 0.0) * r,
            dvv: Vector3::new(-cv * cu, -cv * su, -sv) * r,
            duuu: Vector3::new(cv * su, -cv * cu, 0.0) * r,
            duuv: Vector3::new(sv * cu, sv * su, 0.0) * r,
            duvv: Vector3::new(cv * su, -cv * cu, 0.0) * r,
            dvvv: Vector3::new(sv * cu, sv * su, -cv) * r,
        })
    }
    fn parameter_at_point(&self, p: Point3) -> Result<Point2, EvalError> {
        let d = p - self.center;
        let mut u = d.y.atan2(d.x);
        if u < 0.0 {
            u += TAU;
        }
        let v = d.z.atan2((d.x * d.x + d.y * d.y).sqrt());
        Ok(Point2::new(u, v))
    }
}

/// Unbounded plane `o + u X + v Y`.
#[derive(Debug, Clone, Copy)]
pub struct PlaneXY {
    pub origin: Point3,
}

impl SurfaceEvaluator for PlaneXY {
    fn u_range(&self) -> Interval {
        Interval::UNBOUNDED
    }
    fn v_range(&self) -> Interval {
        Interval::UNBOUNDED
    }
    fn evaluate(&self, uv: Point2, _order: usize) -> Result<SurfaceDerivatives, EvalError> {
        check_uv(self.u_range(), self.v_range(), None, None, uv)?;
        Ok(SurfaceDerivatives {
            du: Vector3::X,
            dv: Vector3::Y,
            ..SurfaceDerivatives::at(self.origin + Vector3::new(uv.x, uv.y, 0.0))
        })
    }
    fn parameter_at_point(&self, p: Point3) -> Result<Point2, EvalError> {
        let d = p - self.origin;
        Ok(Point2::new(d.x, d.y))
    }
}

/// Cylinder `(r cos u, r sin u, v)`, `u` periodic, `v` unbounded.
#[derive(Debug, Clone, Copy)]
pub struct Cylinder {
    pub radius: f64,
}

impl SurfaceEvaluator for Cylinder {
    fn u_range(&self) -> Interval {
        Interval::new(0.0, TAU)
    }
    fn v_range(&self) -> Interval {
        Interval::UNBOUNDED
    }
    fn period_u(&self) -> Option<f64> {
        Some(TAU)
    }
    fn evaluate(&self, uv: Point2, _order: usize) -> Result<SurfaceDerivatives, EvalError> {
        check_uv(self.u_range(), self.v_range(), self.period_u(), None, uv)?;
        let r = self.radius;
        let (s, c) = uv.x.sin_cos();
        Ok(SurfaceDerivatives {
            point: Point3::new(r * c, r * s, uv.y),
            du: Vector3::new(-r * s, r * c, 0.0),
            dv: Vector3::Z,
            duu: Vector3::new(-r * c, -r * s, 0.0),
            duuu: Vector3::new(r * s, -r * c, 0.0),
            ..SurfaceDerivatives::default()
        })
    }
    fn parameter_at_point(&self, p: Point3) -> Result<Point2, EvalError> {
        let mut u = p.y.atan2(p.x);
        if u < 0.0 {
            u += TAU;
        }
        Ok(Point2::new(u, p.z))
    }
}
