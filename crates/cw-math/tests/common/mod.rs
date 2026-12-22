//! Simple closed-form evaluators used by the integration tests and the benchmarks.
//!
//! The line, segment and circular fixtures override the validity rule and the length, search
//! and stroke hooks with their closed forms, as the geometry crates do; the helix is a general
//! curve and uses every provided default.

#![allow(dead_code)]

use std::f64::consts::{FRAC_PI_2, TAU};

use cw_math::eval::numeric::{
    circular_length, circular_parameter_at_length, conic_strokes, line_length,
    line_parameter_at_length,
};
use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, EvalError, Singularities, SurfaceDerivatives,
    SurfaceEvaluator, angle_parameter_check, segment_parameter_valid,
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
    fn validate_parameter(&self, t: f64) -> Result<(), EvalError> {
        let at = self.p0 + (self.p1 - self.p0) * t;
        if segment_parameter_valid(t, at, self.p0, self.p1) {
            Ok(())
        } else {
            Err(EvalError::ParameterOutOfRange { parameter: t })
        }
    }
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        Ok(line_length(self.p0, self.p1 - self.p0, from, to))
    }
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        Ok(line_parameter_at_length(
            from,
            length,
            (self.p1 - self.p0).length(),
        ))
    }
}

/// Segment `p0 + t (p1 − p0)` in 2D, `t ∈ [0, 1]`.
#[derive(Debug, Clone, Copy)]
pub struct Segment2 {
    pub p0: Point2,
    pub p1: Point2,
}

impl CurveEvaluator for Segment2 {
    type Point = Point2;
    type Vector = Vector2;
    fn parameter_range(&self) -> Interval {
        Interval::new(0.0, 1.0)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point2, Vector2>, EvalError> {
        let d = self.p1 - self.p0;
        Ok(CurveDerivatives {
            point: self.p0 + d * t,
            d1: d,
            d2: Vector2::ZERO,
            d3: Vector2::ZERO,
        })
    }
    fn parameter_at_point(&self, p: Point2) -> Result<f64, EvalError> {
        let d = self.p1 - self.p0;
        Ok(((p - self.p0).dot(d) / d.length_squared()).clamp(0.0, 1.0))
    }
    fn validate_parameter(&self, t: f64) -> Result<(), EvalError> {
        let at = self.p0 + (self.p1 - self.p0) * t;
        if segment_parameter_valid(t, at, self.p0, self.p1) {
            Ok(())
        } else {
            Err(EvalError::ParameterOutOfRange { parameter: t })
        }
    }
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        Ok(line_length(self.p0, self.p1 - self.p0, from, to))
    }
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        Ok(line_parameter_at_length(
            from,
            length,
            (self.p1 - self.p0).length(),
        ))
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
    fn validate_parameter(&self, _t: f64) -> Result<(), EvalError> {
        Ok(())
    }
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        Ok(line_length(self.origin, self.direction, from, to))
    }
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        Ok(line_parameter_at_length(
            from,
            length,
            self.direction.length(),
        ))
    }
}

/// Counter-clockwise circular arc in 2D over the angles `[start, end]`; a full circle is
/// `[0, 2π]` and periodic.
#[derive(Debug, Clone, Copy)]
pub struct Arc2 {
    pub center: Point2,
    pub radius: f64,
    pub start: f64,
    pub end: f64,
}

impl Arc2 {
    fn at(&self, t: f64) -> Point2 {
        let (s, c) = t.sin_cos();
        self.center + Vector2::new(self.radius * c, self.radius * s)
    }
}

impl CurveEvaluator for Arc2 {
    type Point = Point2;
    type Vector = Vector2;
    fn parameter_range(&self) -> Interval {
        Interval::new(self.start, self.end)
    }
    fn period(&self) -> Option<f64> {
        (self.end - self.start == TAU).then_some(TAU)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point2, Vector2>, EvalError> {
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
        Ok(if a < self.start { a + TAU } else { a })
    }
    fn validate_parameter(&self, t: f64) -> Result<(), EvalError> {
        angle_parameter_check(
            t,
            self.start,
            self.end,
            || self.at(t),
            self.at(self.start),
            self.at(self.end),
        )
    }
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        Ok(circular_length(
            self.center,
            self.radius,
            self.at(from),
            self.at(to),
            from,
            to,
            |a, b| a.cross(b),
        ))
    }
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        circular_parameter_at_length(from, length, self.radius, self.start, self.end)
    }
    fn raw_strokes(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<Point2>,
    ) -> Result<(), EvalError> {
        conic_strokes(
            self.center,
            Vector2::X * self.radius,
            Vector2::Y * self.radius,
            self.radius,
            0.0,
            from,
            to,
            tolerance,
            out,
        );
        Ok(())
    }
}

/// Full circle in 2D, periodic over `[0, 2π]`.
#[derive(Debug, Clone, Copy)]
pub struct Circle2 {
    pub center: Point2,
    pub radius: f64,
}

impl Circle2 {
    fn arc(&self) -> Arc2 {
        Arc2 {
            center: self.center,
            radius: self.radius,
            start: 0.0,
            end: TAU,
        }
    }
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
        order: usize,
    ) -> Result<CurveDerivatives<Point2, Vector2>, EvalError> {
        self.arc().evaluate(t, order)
    }
    fn parameter_at_point(&self, p: Point2) -> Result<f64, EvalError> {
        self.arc().parameter_at_point(p)
    }
    fn validate_parameter(&self, t: f64) -> Result<(), EvalError> {
        self.arc().validate_parameter(t)
    }
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        self.arc().raw_length_between(from, to)
    }
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        self.arc().raw_parameter_at_length(from, length)
    }
    fn raw_strokes(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<Point2>,
    ) -> Result<(), EvalError> {
        self.arc().raw_strokes(from, to, tolerance, out)
    }
}

/// Counter-clockwise circular arc in the XY plane of 3D space, centred at the origin, over the
/// angles `[start, end]` (normal `+Z`).
#[derive(Debug, Clone, Copy)]
pub struct Arc3 {
    pub radius: f64,
    pub start: f64,
    pub end: f64,
}

impl Arc3 {
    fn at(&self, t: f64) -> Point3 {
        let (s, c) = t.sin_cos();
        Point3::new(self.radius * c, self.radius * s, 0.0)
    }
}

impl CurveEvaluator for Arc3 {
    type Point = Point3;
    type Vector = Vector3;
    fn parameter_range(&self) -> Interval {
        Interval::new(self.start, self.end)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        let (s, c) = t.sin_cos();
        let r = self.radius;
        Ok(CurveDerivatives {
            point: Point3::new(r * c, r * s, 0.0),
            d1: Vector3::new(-r * s, r * c, 0.0),
            d2: Vector3::new(-r * c, -r * s, 0.0),
            d3: Vector3::new(r * s, -r * c, 0.0),
        })
    }
    fn parameter_at_point(&self, p: Point3) -> Result<f64, EvalError> {
        Ok(p.y.atan2(p.x))
    }
    fn validate_parameter(&self, t: f64) -> Result<(), EvalError> {
        angle_parameter_check(
            t,
            self.start,
            self.end,
            || self.at(t),
            self.at(self.start),
            self.at(self.end),
        )
    }
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        Ok(circular_length(
            Point3::ORIGIN,
            self.radius,
            self.at(from),
            self.at(to),
            from,
            to,
            |a, b| a.cross(b).dot(Vector3::Z),
        ))
    }
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        circular_parameter_at_length(from, length, self.radius, self.start, self.end)
    }
}

/// Helix `(r cos t, r sin t, c t)` over `[0, turns·2π]`: a general (non-periodic) curve.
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
/// `v ∈ [−π/2, π/2]`, with the analytic outward normal.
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
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let (su, cu) = uv.x.sin_cos();
        let (sv, cv) = uv.y.sin_cos();
        Ok(Vector3::new(cv * cu, cv * su, sv))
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
