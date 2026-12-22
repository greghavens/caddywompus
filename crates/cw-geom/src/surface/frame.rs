//! Orthonormal frames of the analytic surfaces and a shared closest-point refinement.

use cw_math::eval::{SurfaceEvaluator, check_uv};
use cw_math::{Interval, Matrix4, Point2, Point3, Vector3};

use crate::conventions::surface_reference_direction;
use crate::util::Similarity;

/// A right-handed orthonormal frame `(x, y, z)` with `y = z × x`, placed at `origin`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Frame {
    pub origin: Point3,
    pub x: Vector3,
    pub y: Vector3,
    pub z: Vector3,
}

impl Frame {
    /// Frame about a unit axis, with the reference direction from
    /// [`surface_reference_direction`] (the axis must be unit: the rule's branch choice
    /// depends on the input length; cw-geom's surface constructors and `set_axis` normalise
    /// the axis with `unit3` first, so the rule sees the unit axis).
    #[inline]
    pub fn from_axis(origin: Point3, z: Vector3) -> Self {
        Self::from_axes(origin, z, surface_reference_direction(z))
    }

    /// Frame from a unit axis `z` and a unit `x` perpendicular to it.
    #[inline]
    pub fn from_axes(origin: Point3, z: Vector3, x: Vector3) -> Self {
        Self {
            origin,
            x,
            y: z.cross(x).normalized(),
            z,
        }
    }

    /// Local coordinates of `p`.
    #[inline]
    pub fn local_point(&self, p: Point3) -> Vector3 {
        let d = p - self.origin;
        Vector3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// Local components of a vector.
    #[inline]
    pub fn vector_to_local(&self, d: Vector3) -> Vector3 {
        Vector3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// World point of local coordinates.
    #[inline]
    pub fn world_point(&self, l: Vector3) -> Point3 {
        self.origin + self.x * l.x + self.y * l.y + self.z * l.z
    }

    /// World vector of local components.
    #[inline]
    pub fn vector_to_world(&self, l: Vector3) -> Vector3 {
        self.x * l.x + self.y * l.y + self.z * l.z
    }

    /// The frame moved by a similarity transform: `x` and `z` are carried along and `y` is
    /// recomputed as `z × x`, so the frame stays right-handed (under a mirror the angular
    /// parameter runs the other way round the image).
    #[inline]
    pub fn transformed(&self, m: &Matrix4, s: Similarity) -> Self {
        let x = (m.transform_vector(self.x) / s.scale).normalized();
        let z = (m.transform_vector(self.z) / s.scale).normalized();
        Self::from_axes(m.transform_point(self.origin), z, x)
    }
}

/// Unit `(cos u, sin u)` direction in the frame's XY plane and its derivative.
#[inline]
pub(crate) fn radial(f: &Frame, u: f64) -> (Vector3, Vector3) {
    let (s, c) = u.sin_cos();
    (f.x * c + f.y * s, f.y * c - f.x * s)
}

/// Refines `uv` to the parameters of the surface point closest to `p` by damped Newton
/// iteration (Gauss–Newton where the Hessian is not positive definite), keeping `v` inside
/// `v_range` and `u` inside `u_range` unless that direction is periodic.
pub(crate) fn refine_closest_uv<S: SurfaceEvaluator + ?Sized>(
    s: &S,
    p: Point3,
    mut uv: Point2,
) -> Point2 {
    let (ur, vr) = (s.u_range(), s.v_range());
    let (pu, pv) = (s.period_u(), s.period_v());
    let clamp = |uv: Point2| -> Point2 {
        let u = if pu.is_some() { uv.x } else { ur.clamp(uv.x) };
        let v = if pv.is_some() { uv.y } else { vr.clamp(uv.y) };
        Point2::new(u, v)
    };
    uv = clamp(uv);
    for _ in 0..64 {
        if check_uv(ur, vr, pu, pv, uv).is_err() {
            break;
        }
        let Ok(d) = s.evaluate(uv, 2) else { break };
        let r = d.point - p;
        let gu = r.dot(d.du);
        let gv = r.dot(d.dv);
        let (mut a, mut b, mut c) = (d.du.dot(d.du), d.du.dot(d.dv), d.dv.dot(d.dv));
        let (fa, fb, fc) = (a + r.dot(d.duu), b + r.dot(d.duv), c + r.dot(d.dvv));
        if fa > 0.0 && fa * fc - fb * fb > 0.0 {
            (a, b, c) = (fa, fb, fc);
        }
        let det = a * c - b * b;
        if !(det.is_finite() && det > 0.0) {
            break;
        }
        let du = (c * gu - b * gv) / det;
        let dv = (a * gv - b * gu) / det;
        let next = clamp(Point2::new(uv.x - du, uv.y - dv));
        let done = (next.x - uv.x).abs() <= 4.0 * f64::EPSILON * uv.x.abs().max(1.0)
            && (next.y - uv.y).abs() <= 4.0 * f64::EPSILON * uv.y.abs().max(1.0);
        uv = next;
        if done {
            break;
        }
    }
    uv
}

/// Reduces an angle into the principal period `[0, 2π)`.
#[inline]
pub(crate) fn wrap(u: f64) -> f64 {
    crate::conventions::normalize_angle(u - crate::conventions::SURFACE_ANGLE_START)
        + crate::conventions::SURFACE_ANGLE_START
}

/// The angular range `[start, start + 2π]`.
#[inline]
pub(crate) fn angle_range() -> Interval {
    let s = crate::conventions::SURFACE_ANGLE_START;
    Interval::new(s, s + std::f64::consts::TAU)
}
