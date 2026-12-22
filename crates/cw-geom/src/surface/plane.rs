//! Infinite plane.

use cw_math::eval::{EvalError, SurfaceDerivatives, SurfaceEvaluator};
use cw_math::{Interval, Matrix4, Point2, Point3, Tolerance, Vector3};

use crate::conventions::PLANE_EVALUATOR_USES_UNIT_DIRECTIONS;
use crate::curve3d::{InfiniteLine3D, Line3D};
use crate::error::{GeomError, invalid};
use crate::types::SurfaceType;
use crate::util::{check_affine4, finite_p3, finite3, normalized_guarded3, unit_scaled3};

/// An infinite plane (Fusion's `Plane`).
///
/// cw-geom stores a point and two in-plane vectors `u`, `v`; its [`create`](Self::create)
/// derives them from the supplied normal through cw-geom's guarded normalisation first — `n`
/// is the supplied vector kept as is at or below the equal-vector tolerance, otherwise scaled
/// to unit length — then `u` is the perpendicular of `n` that cw-geom's `axes_from_normal`
/// derives from the least-parallel world axis (not the arbitrary-perpendicular rule used for
/// circles, which can give a different U direction for oblique inputs) and `v = n × u` (both
/// cross products through guarded normalisation), so `(u, v, n)` is a right-handed unit frame
/// whenever the supplied normal is above the equal-vector tolerance — the frame is on the
/// normalised direction, not the supplied vector, so an input of `2·Z` gives the unit frame
/// on `Z`);
/// [`create_using_directions`](Self::create_using_directions) stores them as given. The
/// getters normalise on the way out through cw-geom's guarded normalisation: the scaling is
/// skipped at or below the equal-vector tolerance. cw-geom returns
/// `normal = unit(u × v)`, `uDirection = unit(u)`, `vDirection = unit(normal × u)`; each
/// returned vector is unit-length above the tolerance and the input vector unchanged at or
/// below it. A concrete readback of the unchanged branch: a plane built from 1e-8-scale
/// direction vectors reads its normal back as the raw cross product, unchanged.
///
/// Evaluator: `S(s, t) = origin + s·U + t·V` with the unit directions (see
/// [`PLANE_EVALUATOR_USES_UNIT_DIRECTIONS`](crate::conventions::PLANE_EVALUATOR_USES_UNIT_DIRECTIONS)),
/// unbounded in both directions.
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

/// `(u, v)` as cw-geom's `axes_from_normal` derives them from a normal given as is. The helper
/// applies guarded normalisation first — the normal is kept as is at or below the equal-vector
/// tolerance, otherwise scaled to unit length, so scaled normals above the tolerance give the
/// same frame — and only then chooses the world axis: `w` is the one least parallel to it, the
/// minimiser of `|n · axis|`, ties going to the higher index (Z > Y > X); then `u` is the
/// guarded normalisation of `w × n` and `v` is the guarded normalisation of `n × u`, so
/// `u × v = n` (right-handed), `n` the normalised direction, whenever the supplied normal is
/// above the tolerance; for a nonzero sub-tolerance normal both cross products are at or below
/// the tolerance and stay unnormalised, so the identity does not hold; a zero normal is the
/// degenerate case — both cross products are zero, so `u = v = n = 0` and the derived frame is
/// the zero frame. The returned frame vectors are recorded by the `plane_rules` golden
/// test, which names the inputs and results: the six axis normals read back their recorded
/// `u`/`v` directions, and the tilted normal `(0.01, 0, 1)` reads back `u = unit(1, 0, −0.01)`.
#[inline]
fn axes_from_normal(normal: Vector3) -> (Vector3, Vector3) {
    let n = normalized_guarded3(normal);
    let (ax, ay, az) = (n.x.abs(), n.y.abs(), n.z.abs());
    let mut w = Vector3::X;
    let mut best = ax;
    if ay <= best {
        w = Vector3::Y;
        best = ay;
    }
    if az <= best {
        w = Vector3::Z;
    }
    let u = normalized_guarded3(w.cross(n));
    let v = normalized_guarded3(n.cross(u));
    (u, v)
}

/// Validates `u`/`v` for `createUsingDirections` and `setUVDirections`.
fn check_directions(u: Vector3, v: Vector3) -> Result<(), GeomError> {
    if !finite3(u) {
        return invalid("argument uDirection is invalid");
    }
    if !finite3(v) {
        return invalid("argument vDirection is invalid");
    }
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
    /// from it through [`axes_from_normal`], which applies guarded normalisation before
    /// choosing the world axis.
    ///
    /// # Errors
    /// `argument origin is invalid` / `argument normal is invalid` for non-finite input;
    /// [`GeomError::ZeroLengthVector`] for a normal of zero length under the global tolerance.
    pub fn create(origin: Point3, normal: Vector3) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("argument origin is invalid");
        }
        if !finite3(normal) {
            return invalid("argument normal is invalid");
        }
        if normal.is_zero_length() {
            return Err(GeomError::ZeroLengthVector);
        }
        let (u, v) = axes_from_normal(normal);
        Ok(Self::from_parts(origin, u, v))
    }

    /// Creates the plane through `origin` spanned by `u_direction` and `v_direction`, stored
    /// as given; the normal is `u × v`.
    ///
    /// # Errors
    /// `argument origin is invalid` / `argument uDirection is invalid` /
    /// `argument vDirection is invalid` for non-finite input; [`GeomError::ZeroLengthVector`]
    /// when either vector is zero-length and [`GeomError::VectorsNotPerpendicular`] when they
    /// are not perpendicular, both under the global tolerance.
    pub fn create_using_directions(
        origin: Point3,
        u_direction: Vector3,
        v_direction: Vector3,
    ) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("argument origin is invalid");
        }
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

    /// Replaces the origin.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        if !finite_p3(value) {
            return invalid("argument value is invalid");
        }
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
    /// `argument value is invalid` for a non-finite vector; the plane is unchanged.
    pub fn set_normal(&mut self, value: Vector3) -> Result<(), GeomError> {
        if !finite3(value) {
            return invalid("argument value is invalid");
        }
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
    /// the line closest to this plane's origin. Recorded readback (`plane_plane_line_origin`):
    /// the plane `(3, 4, 0)/Z` against `(1, 5, 5)/X` reads back origin `(1, 4, 0)` and
    /// direction `Y`; the same plane against `(0, 0, 1)/(0, 2, 2)` reads back origin
    /// `(3, 1, 0)` and raw direction `(−1/√2, 0, 0)`, of length `1/√2`. cw-geom constructs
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

    /// Applies an affine transform (origin as a point, U and V as vectors).
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix or one that collapses the plane;
    /// unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        check_affine4(matrix)?;
        let origin = matrix.transform_point(self.origin);
        let u = matrix.transform_vector(self.u);
        let v = matrix.transform_vector(self.v);
        if !(finite_p3(origin) && finite3(u) && finite3(v)) {
            return invalid(crate::util::MATRIX_MESSAGE);
        }
        let collapsed = unit_scaled3(u).cross(unit_scaled3(v)).is_zero_length();
        if !self.unit_normal().is_zero_length() && collapsed {
            return invalid(crate::util::MATRIX_MESSAGE);
        }
        self.origin = origin;
        self.set_vectors(u, v);
        Ok(())
    }

    /// The evaluator's `(U, V)`: with unit directions, `U = unit(u)` and
    /// `V = unit_normal × U`, computed without the getters' small-length guard so that a plane
    /// built from tiny direction vectors still evaluates as a plane.
    #[inline]
    pub(crate) fn param_axes(&self) -> (Vector3, Vector3) {
        if PLANE_EVALUATOR_USES_UNIT_DIRECTIONS {
            (self.frame.u, self.frame.v)
        } else {
            (self.u, self.v)
        }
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
        // Tiny accepted inputs read back unnormalised.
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
        assert!(p.param_anomaly().unbounded_u);
        let c = p.curvature(Point2::ORIGIN).unwrap();
        // The geometry curvature formula has no normal terms on a plane: both outputs are the
        // -1e12 sentinel and the tangent is zero.
        assert_eq!((c.max_curvature, c.min_curvature), (-1e12, -1e12));
        assert_eq!(c.max_tangent, Vector3::ZERO);
    }
}
