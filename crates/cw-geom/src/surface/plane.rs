//! Infinite plane.

use cw_math::eval::{EvalError, SurfaceDerivatives, SurfaceEvaluator};
use cw_math::{BoundingBox2, Interval, Matrix4, Point2, Point3, Tolerance, Vector3};

use crate::curve3d::{InfiniteLine3D, Line3D};
use crate::error::GeomError;
use crate::types::SurfaceType;
use crate::util::{finite_p3, normalized_guarded3, unit_scaled3};

/// An infinite plane (Fusion's `Plane`).
///
/// cw-geom stores a point and two in-plane vectors `u`, `v`; its [`create`](Self::create)
/// and [`set_normal`](Self::set_normal) derive them from the normal as given:
/// `u` is the arbitrary perpendicular of the normal
/// ([`Vector3::arbitrary_perpendicular`], on the raw components) and `v = normal × u`, each
/// scaled to unit length only when its length is above the equal-vector tolerance (so a zero
/// normal gives zero axes, a NaN or infinite one NaN axes, and a normal at or below the
/// tolerance tiny unscaled axes);
/// [`create_using_directions`](Self::create_using_directions) stores them as given. The
/// getters normalise on the way out through cw-geom's guarded normalisation: the scaling is
/// skipped at or below the equal-vector tolerance. cw-geom returns
/// `normal = unit(u × v)`, `uDirection = unit(u)`, `vDirection = unit(normal × u)`; each
/// returned vector is unit-length above the tolerance and the input vector unchanged at or
/// below it. For example, a plane built from 1e-8-scale direction vectors returns its
/// normal as the raw cross product, unchanged.
///
/// Evaluator: `S(s, t) = origin + s·u + t·v` with the stored vectors as they are (so a plane
/// made from scaled directions evaluates with their lengths), unbounded in both directions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    origin: Point3,
    u: Vector3,
    v: Vector3,
    /// Cached unit frame derived from `u` and `v` (see [`Frame3::of`]): kept in step with them
    /// by every constructor and setter.
    frame: Frame3,
}

/// The unit `U`, `V` (`= N × U`) and `N` a plane computes with.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Frame3 {
    u: Vector3,
    v: Vector3,
    n: Vector3,
}

impl Frame3 {
    /// The frame of the stored vectors: `N` is the unit cross product of the unit `u` and `v`
    /// (zero when they are zero or parallel), `U = unit(u)`, `V = N × U`.
    #[inline]
    fn of(u: Vector3, v: Vector3) -> Self {
        let uu = unit_scaled3(u);
        let c = uu.cross(unit_scaled3(v));
        let n = if c.is_zero_length() {
            Vector3::ZERO
        } else {
            unit_scaled3(c)
        };
        Self {
            u: uu,
            v: n.cross(uu),
            n,
        }
    }
}

/// `(u, v)` from a normal given as is: `u` is the arbitrary perpendicular of the raw normal
/// ([`Vector3::arbitrary_perpendicular`]) and `v = normal × u`, each scaled to unit length
/// only above the equal-vector tolerance.
#[inline]
fn axes_from_normal(normal: Vector3) -> (Vector3, Vector3) {
    let u = normalized_guarded3(normal.arbitrary_perpendicular());
    let v = normalized_guarded3(normal.cross(u));
    (u, v)
}

/// Validates `u`/`v` for `createUsingDirections` and `setUVDirections` (non-finite vectors
/// pass both tests).
fn check_directions(u: Vector3, v: Vector3) -> Result<(), GeomError> {
    if u.is_zero_length() || v.is_zero_length() {
        return Err(GeomError::ZeroLengthVector);
    }
    if !u.is_perpendicular_to_with(v, Tolerance::GLOBAL) {
        return Err(GeomError::VectorsNotPerpendicular);
    }
    Ok(())
}

impl Plane {
    /// A plane from its stored vectors, with the cached frame.
    #[inline]
    fn from_parts(origin: Point3, u: Vector3, v: Vector3) -> Self {
        Self {
            origin,
            u,
            v,
            frame: Frame3::of(u, v),
        }
    }

    /// Replaces the stored vectors and refreshes the cached frame.
    #[inline]
    fn set_vectors(&mut self, u: Vector3, v: Vector3) {
        self.u = u;
        self.v = v;
        self.frame = Frame3::of(u, v);
    }

    /// Creates the plane through `origin` with the given normal; the U and V directions derive
    /// from it by the arbitrary-perpendicular rule, after the normal is normalised (only when
    /// longer than `1e-12`).
    ///
    /// The only check is the zero-length test: squared length at most `(1e-12)²`, an absolute
    /// tolerance fixed by the geometry library that no application or kernel tolerance
    /// setting changes. A normal of length `1e-11` gives a unit frame; `1e-13` is rejected.
    /// Non-finite input passes: a NaN or infinite normal fails the comparison and builds a
    /// NaN plane, and the origin is not checked at all. Nothing is created on failure.
    ///
    /// # Errors
    /// [`GeomError::ZeroLengthVector`] for a zero-length normal; it names no argument.
    pub fn create(origin: Point3, normal: Vector3) -> Result<Self, GeomError> {
        if normal.is_zero_length() {
            return Err(GeomError::ZeroLengthVector);
        }
        let (u, v) = axes_from_normal(normal);
        Ok(Self::from_parts(origin, u, v))
    }

    /// Creates the plane through `origin` spanned by `u_direction` and `v_direction`, stored
    /// as given; the normal is `u × v`.
    ///
    /// The checks run in order: either vector zero-length (squared length at most
    /// `(1e-12)²`), then not perpendicular (the cosine of the unit vectors above `1e-12` in
    /// magnitude). Both tolerances are fixed and absolute. A NaN or infinite vector passes the
    /// first test and fails the second. The origin is not checked. The vectors are stored
    /// raw, so tiny directions give a raw, tiny [`normal`](Self::normal).
    ///
    /// # Errors
    /// [`GeomError::ZeroLengthVector`], then [`GeomError::VectorsNotPerpendicular`]; neither
    /// names an argument.
    pub fn create_using_directions(
        origin: Point3,
        u_direction: Vector3,
        v_direction: Vector3,
    ) -> Result<Self, GeomError> {
        check_directions(u_direction, v_direction)?;
        Ok(Self::from_parts(origin, u_direction, v_direction))
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::Plane
    }

    /// Origin.
    #[inline]
    #[must_use]
    pub fn origin(&self) -> Point3 {
        self.origin
    }

    /// Replaces the origin (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        self.origin = value;
        Ok(())
    }

    /// Unit normal `u × v` through cw-geom's guarded normalisation (left unnormalised at or
    /// below the equal-vector tolerance; zero for a plane whose normal was set to zero).
    #[inline]
    #[must_use]
    pub fn normal(&self) -> Vector3 {
        normalized_guarded3(self.u.cross(self.v))
    }

    /// The unit normal used for geometric computations (distances, predicates, intersections,
    /// the evaluator): the cross product of the unit U and V vectors, normalised. Unlike the
    /// [`normal`](Self::normal) getter it is a unit vector also for planes built from tiny
    /// (but accepted) direction vectors. Zero for a plane whose normal was set to zero.
    #[inline]
    #[must_use]
    pub fn unit_normal(&self) -> Vector3 {
        self.frame.n
    }

    /// Replaces the normal. The origin is kept and U, V are recomputed from the new normal as
    /// in [`create`](Self::create), discarding the old U. A zero normal is accepted: cw-geom's
    /// setter does not check the length. The plane then stores zero U and V. Every direction
    /// reads back as the zero vector.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_normal(&mut self, value: Vector3) -> Result<(), GeomError> {
        let (u, v) = axes_from_normal(value);
        self.set_vectors(u, v);
        Ok(())
    }

    /// Unit U direction.
    #[inline]
    #[must_use]
    pub fn u_direction(&self) -> Vector3 {
        normalized_guarded3(self.u)
    }

    /// Unit V direction, `normal × u`, normalised.
    #[inline]
    #[must_use]
    pub fn v_direction(&self) -> Vector3 {
        normalized_guarded3(self.normal().cross(self.u))
    }

    /// Replaces U and V (stored as given); the origin is kept.
    ///
    /// # Errors
    /// As [`create_using_directions`](Self::create_using_directions); unchanged on error.
    pub fn set_uv_directions(
        &mut self,
        u_direction: Vector3,
        v_direction: Vector3,
    ) -> Result<(), GeomError> {
        check_directions(u_direction, v_direction)?;
        self.set_vectors(u_direction, v_direction);
        Ok(())
    }

    /// True when the normals are parallel (or anti-parallel) under the global tolerance.
    #[inline]
    #[must_use]
    pub fn is_parallel_to_plane(&self, plane: &Plane) -> bool {
        self.unit_normal()
            .is_parallel_to_with(plane.unit_normal(), Tolerance::GLOBAL)
    }

    /// True when the line's direction is perpendicular to the normal (the line is parallel to
    /// the plane or lies in it).
    #[inline]
    #[must_use]
    pub fn is_parallel_to_line(&self, line: &Line3D) -> bool {
        self.unit_normal()
            .is_perpendicular_to_with(line.direction(), Tolerance::GLOBAL)
    }

    /// True when the normals are perpendicular under the global tolerance.
    #[inline]
    #[must_use]
    pub fn is_perpendicular_to_plane(&self, plane: &Plane) -> bool {
        self.unit_normal()
            .is_perpendicular_to_with(plane.unit_normal(), Tolerance::GLOBAL)
    }

    /// True when the line's direction is parallel to the normal.
    #[inline]
    #[must_use]
    pub fn is_perpendicular_to_line(&self, line: &Line3D) -> bool {
        self.unit_normal()
            .is_parallel_to_with(line.direction(), Tolerance::GLOBAL)
    }

    /// True when the planes are parallel and the other plane's origin lies on this plane
    /// within the global point tolerance.
    #[inline]
    #[must_use]
    pub fn is_coplanar_to(&self, plane: &Plane) -> bool {
        self.is_parallel_to_plane(plane)
            && self.distance_to(plane.origin) <= Tolerance::GLOBAL.equal_point
    }

    /// Unsigned distance from `p` to the plane.
    #[inline]
    #[must_use]
    pub fn distance_to(&self, p: Point3) -> f64 {
        self.unit_normal().dot(p - self.origin).abs()
    }

    /// The line where this plane meets `plane`, or `None` when the normals are parallel under
    /// the global tolerance.
    ///
    /// The direction is `normal × other normal` (unnormalised); the origin is the point of
    /// the line closest to this plane's origin. For example, the plane `(3, 4, 0)/Z` against
    /// `(1, 5, 5)/X` gives origin `(1, 4, 0)` and direction `Y`; the same plane against
    /// `(0, 0, 1)/(0, 2, 2)` gives origin `(3, 1, 0)` and raw direction `(−1/√2, 0, 0)`, of
    /// length `1/√2`. cw-geom constructs
    /// the origin by stepping from this plane's origin along `normal × direction` by the
    /// factor that lands the point on `plane`.
    #[must_use]
    pub fn intersect_with_plane(&self, plane: &Plane) -> Option<InfiniteLine3D> {
        let n1 = self.unit_normal();
        let n2 = plane.unit_normal();
        if n1.is_parallel_to_with(n2, Tolerance::GLOBAL) {
            return None;
        }
        let dir = n1.cross(n2);
        let w = n1.cross(dir);
        let s = n2.dot(plane.origin - self.origin) / n2.dot(w);
        InfiniteLine3D::create(self.origin + w * s, dir).ok()
    }

    /// The point where `line` meets the plane, or `None` when the line is parallel to the
    /// plane (its direction perpendicular to the normal under the global tolerance), including
    /// a line lying in the plane.
    #[must_use]
    pub fn intersect_with_line(&self, line: &InfiniteLine3D) -> Option<Point3> {
        let n = self.unit_normal();
        let d = line.raw_direction();
        if n.is_perpendicular_to_with(d, Tolerance::GLOBAL) {
            return None;
        }
        let t = n.dot(self.origin - line.origin()) / n.dot(d);
        Some(line.origin() + d * t)
    }

    /// `(origin, normal)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3) {
        (self.origin, self.normal())
    }

    /// Applies any matrix: the origin is mapped as a point (with the perspective divide), U
    /// and V as vectors.
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        self.origin = matrix.transform_point(self.origin);
        let u = matrix.transform_vector(self.u);
        let v = matrix.transform_vector(self.v);
        self.set_vectors(u, v);
        Ok(())
    }

    /// The parametric range as the reference reports it: none, since a plane is unbounded
    /// and non-periodic in both directions (the [`SurfaceEvaluator::parametric_range`] box
    /// reads `[0, 0]` in both directions instead).
    #[inline]
    #[must_use]
    pub fn reported_parametric_range(&self) -> Option<BoundingBox2> {
        None
    }

    /// The evaluator's `(U, V)`: the stored vectors.
    #[inline]
    pub(crate) fn param_axes(&self) -> (Vector3, Vector3) {
        (self.u, self.v)
    }
}

impl SurfaceEvaluator for Plane {
    #[inline]
    fn u_range(&self) -> Interval {
        Interval::UNBOUNDED
    }

    #[inline]
    fn v_range(&self) -> Interval {
        Interval::UNBOUNDED
    }

    #[inline]
    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        let (u, v) = self.param_axes();
        let mut d = SurfaceDerivatives::at(self.origin + u * uv.x + v * uv.y);
        if order >= 1 {
            d.du = u;
            d.dv = v;
        }
        Ok(d)
    }

    /// The parameters of the orthogonal projection of `point`.
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        if !finite_p3(point) {
            return Err(EvalError::NonFinite);
        }
        let (u, v) = self.param_axes();
        let w = point - self.origin;
        let uu = u.length_squared();
        let vv = v.length_squared();
        let uv = u.dot(v);
        let det = uu * vv - uv * uv;
        if det.is_nan() || det <= 0.0 {
            return Err(EvalError::Degenerate);
        }
        let (a, b) = (w.dot(u), w.dot(v));
        Ok(Point2::new(
            (vv * a - uv * b) / det,
            (uu * b - uv * a) / det,
        ))
    }

    /// `u × v` of the evaluator's axes, normalised when its length exceeds `1e-12` (left as
    /// is otherwise), at any parameter and never an error.
    #[inline]
    fn normal_at_parameter(&self, _uv: Point2) -> Result<Vector3, EvalError> {
        let (u, v) = self.param_axes();
        Ok(u.cross(v).normalized())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn create_uv_choice() {
        let p = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
        assert_eq!(p.u_direction(), Vector3::X);
        assert_eq!(p.v_direction(), Vector3::Y);
        assert_eq!(p.normal(), Vector3::Z);
        let p = Plane::create(Point3::ORIGIN, -Vector3::Z).unwrap();
        // (z, 0, −x) = (−1, 0, 0); v = n × u = (0, 0, −1) × (−1, 0, 0) = (0, 1, 0).
        assert_eq!(p.u_direction(), -Vector3::X);
        assert_eq!(p.v_direction(), Vector3::Y);
        assert_eq!(p.normal(), -Vector3::Z);
        let p = Plane::create(Point3::ORIGIN, Vector3::X).unwrap();
        assert_eq!(p.u_direction(), Vector3::Y);
        assert_eq!(p.v_direction(), Vector3::Z);
        let p = Plane::create(Point3::ORIGIN, Vector3::new(0.01, 0.0, 1.0)).unwrap();
        // Least-parallel axis Y gives u = unit(Y × n) = unit((z, 0, −x)) = unit((1, 0, −0.01)).
        let u = p.u_direction();
        let k = 1.0 / (1.0f64 + 1e-4).sqrt();
        assert!((u.x - k).abs() < 1e-15 && (u.z + 0.01 * k).abs() < 1e-15);
        assert_eq!(
            Plane::create(Point3::ORIGIN, Vector3::ZERO).unwrap_err(),
            GeomError::ZeroLengthVector
        );
    }

    #[test]
    fn using_directions() {
        let p = Plane::create_using_directions(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(2.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 3.0),
        )
        .unwrap();
        assert_eq!(p.normal(), -Vector3::Y);
        assert_eq!(p.u_direction(), Vector3::X);
        assert_eq!(p.v_direction(), Vector3::Z);
        assert_eq!(
            Plane::create_using_directions(Point3::ORIGIN, Vector3::X, Vector3::new(1.0, 1.0, 0.0))
                .unwrap_err(),
            GeomError::VectorsNotPerpendicular
        );
        assert_eq!(
            Plane::create_using_directions(Point3::ORIGIN, Vector3::ZERO, Vector3::Y).unwrap_err(),
            GeomError::ZeroLengthVector
        );
        // Tiny accepted inputs come back unnormalised.
        let t =
            Plane::create_using_directions(Point3::ORIGIN, Vector3::X * 1e-8, Vector3::Y * 1e-8)
                .unwrap();
        assert_eq!(t.normal(), Vector3::new(0.0, 0.0, 1e-8 * 1e-8));
        assert_eq!(t.u_direction(), Vector3::X);
    }

    #[test]
    fn zero_normal_setter() {
        let mut p = Plane::create(Point3::new(1.0, 2.0, 3.0), Vector3::Z).unwrap();
        p.set_normal(Vector3::ZERO).unwrap();
        assert_eq!(p.origin(), Point3::new(1.0, 2.0, 3.0));
        assert_eq!(p.normal(), Vector3::ZERO);
        assert_eq!(p.u_direction(), Vector3::ZERO);
        assert_eq!(p.v_direction(), Vector3::ZERO);
        p.set_normal(Vector3::X * 5.0).unwrap();
        assert_eq!(p.normal(), Vector3::X);
    }

    #[test]
    fn predicates() {
        let a = Plane::create(Point3::ORIGIN, Vector3::Z).unwrap();
        let b = Plane::create(Point3::new(0.0, 0.0, 1e-11), -Vector3::Z).unwrap();
        let c = Plane::create(Point3::new(0.0, 0.0, 1e-9), Vector3::Z).unwrap();
        assert!(a.is_parallel_to_plane(&b));
        assert!(a.is_coplanar_to(&b));
        assert!(!a.is_coplanar_to(&c));
        let d = Plane::create(Point3::ORIGIN, Vector3::Y).unwrap();
        assert!(a.is_perpendicular_to_plane(&d));
        let l = Line3D::create(Point3::ORIGIN, Point3::new(1.0, 1.0, 0.0)).unwrap();
        assert!(a.is_parallel_to_line(&l));
        assert!(!a.is_perpendicular_to_line(&l));
        let l = Line3D::create(Point3::ORIGIN, Point3::new(0.0, 0.0, -2.0)).unwrap();
        assert!(a.is_perpendicular_to_line(&l));
    }

    #[test]
    fn intersections() {
        let a = Plane::create(Point3::new(1.0, 1.0, 0.0), Vector3::Z).unwrap();
        let b = Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::X).unwrap();
        let line = a.intersect_with_plane(&b).unwrap();
        // Direction Z × X = Y; the origin is the foot of (1, 1, 0) on the line x = 0, z = 0.
        assert_eq!(line.raw_direction(), Vector3::Y);
        assert_eq!(line.origin(), Point3::new(0.0, 1.0, 0.0));
        assert!(a.intersect_with_plane(&a).is_none());
        let l = InfiniteLine3D::create(Point3::new(2.0, 3.0, 5.0), Vector3::new(0.0, 0.0, -2.0))
            .unwrap();
        assert_eq!(a.intersect_with_line(&l), Some(Point3::new(2.0, 3.0, 0.0)));
        let par = InfiniteLine3D::create(Point3::new(2.0, 3.0, 5.0), Vector3::X).unwrap();
        assert_eq!(a.intersect_with_line(&par), None);
    }

    #[test]
    fn evaluator() {
        let p = Plane::create(Point3::new(0.0, 0.0, 2.0), Vector3::Z).unwrap();
        assert_eq!(
            p.point_at(Point2::new(1.0, 2.0)).unwrap(),
            Point3::new(1.0, 2.0, 2.0)
        );
        assert_eq!(
            p.parameter_at_point(Point3::new(3.0, -1.0, 7.0)).unwrap(),
            Point2::new(3.0, -1.0)
        );
        assert_eq!(
            p.normal_at_parameter(Point2::new(5.0, 5.0)).unwrap(),
            Vector3::Z
        );
        let r = p.parametric_range();
        assert_eq!((r.min, r.max), (Point2::ORIGIN, Point2::ORIGIN));
        assert_eq!(p.reported_parametric_range(), None);
        // The evaluator uses the stored directions with their lengths.
        let q = Plane::create_using_directions(
            Point3::ORIGIN,
            Vector3::new(2.0, 0.0, 0.0),
            Vector3::new(0.0, 3.0, 0.0),
        )
        .unwrap();
        assert_eq!(
            q.point_at(Point2::new(1.0, 1.0)).unwrap(),
            Point3::new(2.0, 3.0, 0.0)
        );
        assert_eq!(q.u_direction(), Vector3::X);
        assert_eq!(
            q.parameter_at_point(Point3::new(4.0, 3.0, 5.0)).unwrap(),
            Point2::new(2.0, 1.0)
        );
        assert!(p.param_anomaly().unbounded_u);
        let c = p.curvature(Point2::ORIGIN).unwrap();
        // The geometry curvature formula has no normal terms on a plane: both outputs are the
        // -1e12 sentinel and the tangent is zero.
        assert_eq!((c.max_curvature, c.min_curvature), (-1e12, -1e12));
        assert_eq!(c.max_tangent, Vector3::ZERO);
    }
}
