//! A curve projected onto a sphere, as the kernel holds it (its projected intersection
//! curve): a line in the sphere's parameters, carried onto the sphere, with the kernel's
//! cubic approximation of the result.
//!
//! - **Evaluation** is of the curve on the sphere ([`crate::kernel::par_curve::evaluate`]),
//!   which is how the kernel evaluates such an edge; third derivatives come from the
//!   approximation.
//! - **Everything read as a NURBS curve** (the API's geometry, export, faceting) is the
//!   approximation, which is what the kernel hands out for such a curve.

use cw_math::eval::{CurveDerivatives, CurveEvaluator, EvalError};
use cw_math::{Interval, Matrix4, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::kernel::spline_curve::Bs3;
use crate::kernel::surface::KernelSurface;

/// A line in a sphere's parameters, carried onto the sphere.
#[derive(Clone, Debug, PartialEq)]
pub struct ProjectedCurve3D {
    centre: Point3,
    radius: f64,
    zero_dir: Vector3,
    pole: Vector3,
    bs2: Bs3,
    approx: NurbsCurve3,
    fitol: f64,
}

impl ProjectedCurve3D {
    /// The curve `bs2` (a spline in the sphere's `(u, v)`, its points' `z` ignored) on the
    /// sphere about `centre` of radius `radius`, whose parameters `(0, 0)` lie along
    /// `zero_dir` and whose pole is `pole`, with its approximation `approx` (over the same
    /// parameter range) and the distance `fitol` the approximation keeps to.
    #[must_use]
    pub fn new(
        centre: Point3,
        radius: f64,
        zero_dir: Vector3,
        pole: Vector3,
        bs2: Bs3,
        approx: NurbsCurve3,
        fitol: f64,
    ) -> Self {
        Self {
            centre,
            radius,
            zero_dir,
            pole,
            bs2,
            approx,
            fitol,
        }
    }

    /// The sphere the curve lies on.
    #[must_use]
    pub fn sphere(&self) -> KernelSurface<'static> {
        KernelSurface::Sphere {
            centre: [self.centre.x, self.centre.y, self.centre.z],
            radius: self.radius,
            uv_oridir: [self.zero_dir.x, self.zero_dir.y, self.zero_dir.z],
            pole_dir: [self.pole.x, self.pole.y, self.pole.z],
            reverse_v: false,
        }
    }

    /// The curve in the sphere's parameters.
    #[must_use]
    pub fn parameter_curve(&self) -> &Bs3 {
        &self.bs2
    }

    /// The cubic approximation.
    #[must_use]
    pub fn approximation(&self) -> &NurbsCurve3 {
        &self.approx
    }

    /// The distance the approximation keeps to.
    #[must_use]
    pub fn fitol(&self) -> f64 {
        self.fitol
    }

    /// Maps the curve by `matrix`: the centre as a point, the sphere's directions as vectors
    /// (made unit again), the radius by the mapped length of its zero direction, and the
    /// approximation through its control points.
    pub fn transform_by(&mut self, matrix: &Matrix4) {
        let z = matrix.transform_vector(self.zero_dir);
        let scale = z.length() / self.zero_dir.length();
        self.centre = matrix.transform_point(self.centre);
        self.zero_dir = z.normalized();
        self.pole = matrix.transform_vector(self.pole).normalized();
        self.radius *= scale;
        self.approx.transform_by(matrix);
    }
}

/// The most Newton steps placing a point in the approximation's normal plane.
const PLANE_NEWTON_STEPS: usize = 50;

/// The parameter step, relative to the range, at which that Newton has converged.
const PLANE_NEWTON_TOLERANCE: f64 = 1e-15;

impl CurveEvaluator for ProjectedCurve3D {
    type Point = Point3;
    type Vector = Vector3;

    fn parameter_range(&self) -> Interval {
        let p = self.bs2.degree;
        Interval::new(self.bs2.knots[p], self.bs2.knots[self.bs2.points.len()])
    }

    /// The kernel's evaluation: the point of the projection that lies in the plane through
    /// the approximation's point `A(t)` normal to its tangent `T(t)`, found by Newton on the
    /// parameter-space curve's parameter from `t`; where the approximation has no tangent,
    /// the approximation itself. Derivatives follow from differentiating the plane
    /// condition `(P(s(t)) − A(t))·T(t) = 0`.
    fn evaluate(
        &self,
        t: f64,
        order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        let a = self.approx.evaluate(t, 3)?;
        if a.d1.dot(a.d1) == 0.0 {
            return Ok(a);
        }
        let v = |x: [f64; 3]| Vector3::new(x[0], x[1], x[2]);
        let sphere = self.sphere();
        let at = |s: f64, nd: usize| {
            crate::kernel::par_curve::evaluate(&sphere, &self.bs2, s, 0, nd)
                .ok_or(EvalError::NoSolution)
        };
        let range = self.parameter_range();
        let span = range.end - range.start;
        let mut s = t;
        for _ in 0..PLANE_NEWTON_STEPS {
            let (p, d) = at(s, 1)?;
            let ps = v(d[0]);
            let den = ps.dot(a.d1);
            if den == 0.0 {
                return Err(EvalError::NoSolution);
            }
            let step = (Point3::new(p[0], p[1], p[2]) - a.point).dot(a.d1) / den;
            s -= step;
            if step.abs() <= PLANE_NEWTON_TOLERANCE * span.max(1.0) {
                break;
            }
        }
        let (p, d) = at(s, 2)?;
        let point = Point3::new(p[0], p[1], p[2]);
        let (ps, pss) = (v(d[0]), v(d[1]));
        let den = ps.dot(a.d1);
        if den == 0.0 {
            return Err(EvalError::NoSolution);
        }
        let w = point - a.point;
        let s1 = (a.d1.dot(a.d1) - w.dot(a.d2)) / den;
        let mut out = CurveDerivatives::at(point);
        out.d1 = ps * s1;
        if order >= 2 {
            let r = ps * s1 - a.d1;
            let s2 = -((pss * (s1 * s1) - a.d2).dot(a.d1) + 2.0 * r.dot(a.d2) + w.dot(a.d3)) / den;
            out.d2 = pss * (s1 * s1) + ps * s2;
        }
        if order >= 3 {
            out.d3 = a.d3;
        }
        Ok(out)
    }

    fn parameter_at_point(&self, point: Point3) -> Result<f64, EvalError> {
        self.approx.parameter_at_point(point)
    }
}
