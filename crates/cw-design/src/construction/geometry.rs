//! The geometry of construction entities: plane frames, axis lines, the curve and surface
//! descriptions references carry, and the geometric rules the definitions evaluate.
//!
//! Every value is kept in plain arrays so the history (which records definitions) can be
//! serialized; the arithmetic runs on the `cw-math` types. Lengths are centimetres and
//! angles radians.
//!
//! Tolerances follow the reference application: points compare under 1e-10 cm and
//! vectors under 1e-12 (the global geometry tolerance), and the kernel resolution 1e-6
//! serves the tests that are documented to use it.

use cw_geom::{Arc3D, Curve3D, EllipticalArc3D, Line3D, NurbsCurve3, NurbsSurface};
use cw_math::{CurveEvaluator, Point2, Point3, SurfaceEvaluator, Vector3};
use serde::{Deserialize, Serialize};

use crate::types::Transform;

/// The point tolerance of the geometry predicates (cm).
pub const POINT_TOLERANCE: f64 = 1e-10;
/// The vector tolerance of the geometry predicates.
pub const VECTOR_TOLERANCE: f64 = 1e-12;
/// The kernel resolution (cm), used where the reference application uses it.
pub const RESABS: f64 = 1e-6;
/// Below this length of the unnormalised cross product (cm²) a three-point plane of a
/// parametric feature has no valid normal.
pub const THREE_POINT_NORMAL_MINIMUM: f64 = 1e-8;
/// The angle at or below which two planes count as parallel for the mid-plane rule.
pub const MID_PLANE_ANGLE_TOLERANCE: f64 = 1e-10;

/// A point.
pub(crate) fn p3(a: [f64; 3]) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

/// A vector.
pub(crate) fn v3(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

/// The coordinates of a point.
pub(crate) fn pa(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The components of a vector.
pub(crate) fn va(v: Vector3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// Whether every coordinate is finite.
pub(crate) fn finite(a: [f64; 3]) -> bool {
    a.iter().all(|c| c.is_finite())
}

/// The unit vector, or `None` for a vector of zero length under the vector tolerance.
pub(crate) fn unit(v: Vector3) -> Option<Vector3> {
    let l = v.length();
    (l > VECTOR_TOLERANCE && l.is_finite()).then(|| v * (1.0 / l))
}

/// The unit vector, left as it is when its length is at or below 1e-12.
fn unit_guarded(v: Vector3) -> Vector3 {
    unit(v).unwrap_or(v)
}

/// Whether two vectors are parallel or anti-parallel under a vector tolerance: both are
/// normalised, the second is flipped when the dot product is negative, and the distance
/// between the two unit vectors is compared.
pub(crate) fn parallel(a: Vector3, b: Vector3, tol: f64) -> bool {
    let (Some(a), Some(mut b)) = (unit(a), unit(b)) else {
        return false;
    };
    if a.dot(b) < 0.0 {
        b = -b;
    }
    (a - b).length() <= tol
}

/// Whether two vectors are perpendicular under a vector tolerance.
pub(crate) fn perpendicular(a: Vector3, b: Vector3, tol: f64) -> bool {
    let (Some(a), Some(b)) = (unit(a), unit(b)) else {
        return false;
    };
    a.dot(b).abs() <= tol
}

/// Rotates `v` right-handed about the unit axis `k` by `angle`.
pub(crate) fn rotate(v: Vector3, k: Vector3, angle: f64) -> Vector3 {
    let (s, c) = angle.sin_cos();
    v * c + k.cross(v) * s + k * (k.dot(v) * (1.0 - c))
}

/// Rotates the point `p` about the line through `at` along the unit axis `k`.
pub(crate) fn rotate_point(p: Point3, at: Point3, k: Vector3, angle: f64) -> Point3 {
    at + rotate(p - at, k, angle)
}

/// The angle from `a` to `b` counter-clockwise about `reference`, in [0, 2π); the plain
/// unsigned angle in [0, π] is taken when `a × b` points away from the reference.
pub(crate) fn angle_about(a: Vector3, b: Vector3, reference: Vector3) -> f64 {
    let (Some(ua), Some(ub)) = (unit(a), unit(b)) else {
        return 0.0;
    };
    let angle = ua.dot(ub).clamp(-1.0, 1.0).acos();
    if ua.cross(ub).dot(reference) < 0.0 {
        std::f64::consts::TAU - angle
    } else {
        angle
    }
}

/// The arbitrary perpendicular of a normal that a plane built from a point and a normal
/// takes as its U direction (not normalised).
pub(crate) fn arbitrary_perpendicular(n: Vector3) -> Vector3 {
    const LIMIT: f64 = 1.0 / 64.0;
    let first = Vector3::new(-n.y, n.x, 0.0);
    if n.x.abs() >= LIMIT || n.y.abs() >= LIMIT {
        return first;
    }
    let second = Vector3::new(n.z, 0.0, -n.x);
    if second.length_squared() <= 1e-24 {
        return first;
    }
    second
}

/// A plane: an origin and unit U and V directions; the normal is U × V.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PlaneFrame {
    /// The origin (cm).
    pub origin: [f64; 3],
    /// The U direction.
    pub u_direction: [f64; 3],
    /// The V direction.
    pub v_direction: [f64; 3],
}

impl PlaneFrame {
    /// The XY plane.
    pub const XY: Self = Self {
        origin: [0.0; 3],
        u_direction: [1.0, 0.0, 0.0],
        v_direction: [0.0, 1.0, 0.0],
    };
    /// The XZ plane (normal −Y).
    pub const XZ: Self = Self {
        origin: [0.0; 3],
        u_direction: [1.0, 0.0, 0.0],
        v_direction: [0.0, 0.0, 1.0],
    };
    /// The YZ plane (normal +X).
    pub const YZ: Self = Self {
        origin: [0.0; 3],
        u_direction: [0.0, 1.0, 0.0],
        v_direction: [0.0, 0.0, 1.0],
    };

    /// The plane through `origin` with this normal and the default in-plane axes: U is the
    /// arbitrary perpendicular of the normal, V is normal × U. `None` for a zero normal.
    #[must_use]
    pub fn from_normal(origin: [f64; 3], normal: [f64; 3]) -> Option<Self> {
        let n = v3(normal);
        unit(n)?;
        let u = unit_guarded(arbitrary_perpendicular(n));
        let v = unit_guarded(n.cross(u));
        Some(Self {
            origin,
            u_direction: va(u),
            v_direction: va(v),
        })
    }

    /// The plane through `origin` spanned by `u` and `v` (normalised; V is rebuilt
    /// perpendicular to U inside the span). `None` for degenerate directions.
    #[must_use]
    pub fn from_axes(origin: [f64; 3], u: [f64; 3], v: [f64; 3]) -> Option<Self> {
        let u = unit(v3(u))?;
        let n = unit(u.cross(v3(v)))?;
        let v = unit(n.cross(u))?;
        Some(Self {
            origin,
            u_direction: va(u),
            v_direction: va(v),
        })
    }

    /// The unit normal.
    #[must_use]
    pub fn normal(&self) -> [f64; 3] {
        va(unit_guarded(v3(self.u_direction).cross(v3(self.v_direction))))
    }

    pub(crate) fn o(&self) -> Point3 {
        p3(self.origin)
    }

    pub(crate) fn n(&self) -> Vector3 {
        v3(self.normal())
    }

    pub(crate) fn u(&self) -> Vector3 {
        v3(self.u_direction)
    }

    pub(crate) fn v(&self) -> Vector3 {
        v3(self.v_direction)
    }

    /// The signed distance of a point from the plane along its normal.
    #[must_use]
    pub fn signed_distance(&self, p: [f64; 3]) -> f64 {
        (p3(p) - self.o()).dot(self.n())
    }

    /// The plane moved along its normal by `distance`.
    #[must_use]
    pub fn offset(&self, distance: f64) -> Self {
        Self {
            origin: pa(self.o() + self.n() * distance),
            ..*self
        }
    }

    /// The point of the plane nearest `p`.
    #[must_use]
    pub fn project(&self, p: [f64; 3]) -> [f64; 3] {
        pa(p3(p) - self.n() * self.signed_distance(p))
    }

    /// The plane as a placement matrix: the translation is the origin and the columns are
    /// U, V and the normal.
    #[must_use]
    pub fn as_transform(&self) -> Transform {
        let (u, v, n) = (self.u_direction, self.v_direction, self.normal());
        [
            u[0],
            v[0],
            n[0],
            self.origin[0],
            u[1],
            v[1],
            n[1],
            self.origin[1],
            u[2],
            v[2],
            n[2],
            self.origin[2],
            0.0,
            0.0,
            0.0,
            1.0,
        ]
    }

    /// The plane a placement matrix describes (columns X and Y are U and V).
    #[must_use]
    pub fn from_transform(m: &Transform) -> Option<Self> {
        Self::from_axes([m[3], m[7], m[11]], [m[0], m[4], m[8]], [m[1], m[5], m[9]])
    }

    /// The plane carried by a placement.
    #[must_use]
    pub fn transformed(&self, m: &Transform) -> Self {
        Self {
            origin: transform_point(m, self.origin),
            u_direction: transform_vector(m, self.u_direction),
            v_direction: transform_vector(m, self.v_direction),
        }
    }

    /// Whether two planes are coplanar: parallel normals under the vector tolerance and
    /// the other's origin on this plane under the point tolerance.
    #[must_use]
    pub fn is_coplanar_to(&self, other: &Self) -> bool {
        parallel(self.n(), other.n(), VECTOR_TOLERANCE)
            && self.signed_distance(other.origin).abs() <= POINT_TOLERANCE
    }

    /// Whether every component is finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        finite(self.origin) && finite(self.u_direction) && finite(self.v_direction)
    }
}

/// An axis: a point and a unit direction.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AxisLine {
    /// A point on the axis (cm).
    pub origin: [f64; 3],
    /// The direction.
    pub direction: [f64; 3],
}

impl AxisLine {
    /// The X axis.
    pub const X: Self = Self {
        origin: [0.0; 3],
        direction: [1.0, 0.0, 0.0],
    };
    /// The Y axis.
    pub const Y: Self = Self {
        origin: [0.0; 3],
        direction: [0.0, 1.0, 0.0],
    };
    /// The Z axis.
    pub const Z: Self = Self {
        origin: [0.0; 3],
        direction: [0.0, 0.0, 1.0],
    };

    /// The axis through `origin` along `direction` (normalised); `None` for a zero
    /// direction.
    #[must_use]
    pub fn new(origin: [f64; 3], direction: [f64; 3]) -> Option<Self> {
        let d = unit(v3(direction))?;
        Some(Self {
            origin,
            direction: va(d),
        })
    }

    pub(crate) fn o(&self) -> Point3 {
        p3(self.origin)
    }

    pub(crate) fn d(&self) -> Vector3 {
        v3(self.direction)
    }

    /// The axis carried by a placement.
    #[must_use]
    pub fn transformed(&self, m: &Transform) -> Self {
        let d = v3(transform_vector(m, self.direction));
        Self {
            origin: transform_point(m, self.origin),
            direction: va(unit_guarded(d)),
        }
    }

    /// The distance of a point from the axis.
    #[must_use]
    pub fn distance_to(&self, p: [f64; 3]) -> f64 {
        let w = p3(p) - self.o();
        (w - self.d() * w.dot(self.d())).length()
    }

    /// The point of the axis nearest `p`.
    #[must_use]
    pub fn project(&self, p: [f64; 3]) -> [f64; 3] {
        let w = p3(p) - self.o();
        pa(self.o() + self.d() * w.dot(self.d()))
    }
}

/// Applies a placement to a point.
pub(crate) fn transform_point(m: &Transform, p: [f64; 3]) -> [f64; 3] {
    [
        m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3],
        m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7],
        m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11],
    ]
}

/// Applies the linear part of a placement to a vector.
pub(crate) fn transform_vector(m: &Transform, v: [f64; 3]) -> [f64; 3] {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[4] * v[0] + m[5] * v[1] + m[6] * v[2],
        m[8] * v[0] + m[9] * v[1] + m[10] * v[2],
    ]
}

/// The inverse of a rigid placement (rotation and translation).
pub(crate) fn rigid_inverse(m: &Transform) -> Transform {
    let r = [
        [m[0], m[1], m[2]],
        [m[4], m[5], m[6]],
        [m[8], m[9], m[10]],
    ];
    let t = [m[3], m[7], m[11]];
    let mut out = crate::types::IDENTITY;
    for i in 0..3 {
        for j in 0..3 {
            out[i * 4 + j] = r[j][i];
        }
        out[i * 4 + 3] = -(r[0][i] * t[0] + r[1][i] * t[1] + r[2][i] * t[2]);
    }
    out
}

/// Whether a placement is rigid: orthonormal right-handed rotation columns, no scale,
/// a bottom row of (0, 0, 0, 1), within the point tolerance.
#[must_use]
pub fn is_rigid(m: &Transform) -> bool {
    if m.iter().any(|c| !c.is_finite()) {
        return false;
    }
    let tol = 1e-9;
    if m[12].abs() > tol || m[13].abs() > tol || m[14].abs() > tol || (m[15] - 1.0).abs() > tol
    {
        return false;
    }
    let col = |j: usize| Vector3::new(m[j], m[4 + j], m[8 + j]);
    let (x, y, z) = (col(0), col(1), col(2));
    (x.length() - 1.0).abs() <= tol
        && (y.length() - 1.0).abs() <= tol
        && (z.length() - 1.0).abs() <= tol
        && x.dot(y).abs() <= tol
        && y.dot(z).abs() <= tol
        && x.dot(z).abs() <= tol
        && (x.cross(y) - z).length() <= tol
}

// ====================================================================== curves

/// The geometry of a curve a reference carries: an edge, a sketch curve or a path member.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum CurveGeometry {
    /// A straight segment from `start` to `end`.
    Line {
        /// The start point.
        start: [f64; 3],
        /// The end point.
        end: [f64; 3],
    },
    /// A circular arc, counter-clockwise about `normal` from `start_angle` to `end_angle`
    /// measured from `reference`.
    Arc {
        /// The centre.
        center: [f64; 3],
        /// The normal.
        normal: [f64; 3],
        /// The direction of angle zero.
        reference: [f64; 3],
        /// The radius.
        radius: f64,
        /// The start angle.
        start_angle: f64,
        /// The end angle.
        end_angle: f64,
    },
    /// A full circle starting at `reference`.
    Circle {
        /// The centre.
        center: [f64; 3],
        /// The normal.
        normal: [f64; 3],
        /// The direction of the start point.
        reference: [f64; 3],
        /// The radius.
        radius: f64,
    },
    /// An elliptical arc (a full ellipse spans 0 to 2π).
    Ellipse {
        /// The centre.
        center: [f64; 3],
        /// The normal.
        normal: [f64; 3],
        /// The major axis direction.
        major_axis: [f64; 3],
        /// The major radius.
        major_radius: f64,
        /// The minor radius.
        minor_radius: f64,
        /// The start angle.
        start_angle: f64,
        /// The end angle.
        end_angle: f64,
    },
    /// A NURBS curve.
    Nurbs {
        /// The degree.
        degree: usize,
        /// The control points.
        control_points: Vec<[f64; 3]>,
        /// The knots.
        knots: Vec<f64>,
        /// The weights (empty when non-rational).
        weights: Vec<f64>,
    },
}

impl CurveGeometry {
    /// The evaluable curve.
    pub(crate) fn curve(&self) -> Option<Curve3D> {
        Some(match self {
            Self::Line { start, end } => Curve3D::Line(Line3D::create(p3(*start), p3(*end)).ok()?),
            Self::Arc {
                center,
                normal,
                reference,
                radius,
                start_angle,
                end_angle,
            } => Curve3D::Arc(
                Arc3D::create_by_center(
                    p3(*center),
                    v3(*normal),
                    v3(*reference),
                    *radius,
                    *start_angle,
                    *end_angle,
                )
                .ok()?,
            ),
            Self::Circle {
                center,
                normal,
                reference,
                radius,
            } => Curve3D::Arc(
                Arc3D::create_by_center(
                    p3(*center),
                    v3(*normal),
                    v3(*reference),
                    *radius,
                    0.0,
                    std::f64::consts::TAU,
                )
                .ok()?,
            ),
            Self::Ellipse {
                center,
                normal,
                major_axis,
                major_radius,
                minor_radius,
                start_angle,
                end_angle,
            } => Curve3D::EllipticalArc(
                EllipticalArc3D::create(
                    p3(*center),
                    v3(*normal),
                    v3(*major_axis),
                    *major_radius,
                    *minor_radius,
                    *start_angle,
                    *end_angle,
                )
                .ok()?,
            ),
            Self::Nurbs {
                degree,
                control_points,
                knots,
                weights,
            } => {
                let pts: Vec<Point3> = control_points.iter().map(|p| p3(*p)).collect();
                let c = if weights.is_empty() {
                    NurbsCurve3::create_non_rational(&pts, *degree, knots, false)
                } else {
                    NurbsCurve3::create_rational(&pts, *degree, knots, weights, false)
                };
                Curve3D::Nurbs(c.ok()?)
            }
        })
    }

    /// The curve carried by a placement.
    #[must_use]
    pub fn transformed(&self, m: &Transform) -> Self {
        let tp = |p: &[f64; 3]| transform_point(m, *p);
        let tv = |v: &[f64; 3]| transform_vector(m, *v);
        match self {
            Self::Line { start, end } => Self::Line {
                start: tp(start),
                end: tp(end),
            },
            Self::Arc {
                center,
                normal,
                reference,
                radius,
                start_angle,
                end_angle,
            } => Self::Arc {
                center: tp(center),
                normal: tv(normal),
                reference: tv(reference),
                radius: *radius,
                start_angle: *start_angle,
                end_angle: *end_angle,
            },
            Self::Circle {
                center,
                normal,
                reference,
                radius,
            } => Self::Circle {
                center: tp(center),
                normal: tv(normal),
                reference: tv(reference),
                radius: *radius,
            },
            Self::Ellipse {
                center,
                normal,
                major_axis,
                major_radius,
                minor_radius,
                start_angle,
                end_angle,
            } => Self::Ellipse {
                center: tp(center),
                normal: tv(normal),
                major_axis: tv(major_axis),
                major_radius: *major_radius,
                minor_radius: *minor_radius,
                start_angle: *start_angle,
                end_angle: *end_angle,
            },
            Self::Nurbs {
                degree,
                control_points,
                knots,
                weights,
            } => Self::Nurbs {
                degree: *degree,
                control_points: control_points.iter().map(tp).collect(),
                knots: knots.clone(),
                weights: weights.clone(),
            },
        }
    }

    /// Whether the curve is a straight line.
    #[must_use]
    pub fn is_linear(&self) -> bool {
        matches!(self, Self::Line { .. })
    }

    /// Whether the curve is circular (an arc or a circle).
    #[must_use]
    pub fn is_circular(&self) -> bool {
        matches!(self, Self::Arc { .. } | Self::Circle { .. })
    }

    /// Whether the curve is circular or elliptical.
    #[must_use]
    pub fn is_conic(&self) -> bool {
        matches!(
            self,
            Self::Arc { .. } | Self::Circle { .. } | Self::Ellipse { .. }
        )
    }

    /// Whether the curve is closed (its start and end points coincide).
    #[must_use]
    pub fn is_closed(&self) -> bool {
        match (self.start_point(), self.end_point()) {
            (Some(a), Some(b)) => p3(a).distance_to(p3(b)) <= POINT_TOLERANCE,
            _ => false,
        }
    }

    /// The unbounded line through a straight curve: through its start point, along
    /// start → end.
    #[must_use]
    pub fn line(&self) -> Option<AxisLine> {
        match self {
            Self::Line { start, end } => AxisLine::new(*start, va(p3(*end) - p3(*start))),
            _ => None,
        }
    }

    /// The centre of a circular or elliptical curve.
    #[must_use]
    pub fn center(&self) -> Option<[f64; 3]> {
        match self {
            Self::Arc { center, .. } | Self::Circle { center, .. } | Self::Ellipse { center, .. } => {
                Some(*center)
            }
            _ => None,
        }
    }

    /// The axis of a circular or elliptical curve: through the centre along the normal.
    #[must_use]
    pub fn conic_axis(&self) -> Option<AxisLine> {
        match self {
            Self::Arc { center, normal, .. }
            | Self::Circle { center, normal, .. }
            | Self::Ellipse { center, normal, .. } => AxisLine::new(*center, *normal),
            _ => None,
        }
    }

    /// The start point.
    #[must_use]
    pub fn start_point(&self) -> Option<[f64; 3]> {
        let c = self.curve()?;
        let r = c.parameter_range();
        c.point_at(r.start).ok().map(pa)
    }

    /// The end point.
    #[must_use]
    pub fn end_point(&self) -> Option<[f64; 3]> {
        let c = self.curve()?;
        let r = c.parameter_range();
        c.point_at(r.end).ok().map(pa)
    }

    /// The point at the parameter midpoint of the curve.
    #[must_use]
    pub fn parameter_midpoint(&self) -> Option<[f64; 3]> {
        let c = self.curve()?;
        let r = c.parameter_range();
        c.point_at((r.start + r.end) * 0.5).ok().map(pa)
    }

    /// A point on the curve nearest `p`.
    #[must_use]
    pub fn nearest_point(&self, p: [f64; 3]) -> Option<[f64; 3]> {
        let c = self.curve()?;
        let t = c.parameter_at_point(p3(p)).ok()?;
        let r = c.parameter_range();
        c.point_at(t.clamp(r.start, r.end)).ok().map(pa)
    }

    /// The plane the curve lies in, when it is planar and not straight.
    #[must_use]
    pub fn plane(&self) -> Option<PlaneFrame> {
        match self {
            Self::Arc {
                center,
                normal,
                reference,
                ..
            }
            | Self::Circle {
                center,
                normal,
                reference,
                ..
            } => {
                let u = unit(v3(*reference))?;
                PlaneFrame::from_axes(*center, va(u), va(v3(*normal).cross(u)))
            }
            Self::Ellipse {
                center,
                normal,
                major_axis,
                ..
            } => {
                let u = unit(v3(*major_axis))?;
                PlaneFrame::from_axes(*center, va(u), va(v3(*normal).cross(u)))
            }
            Self::Line { .. } => None,
            Self::Nurbs { control_points, .. } => {
                let o = p3(*control_points.first()?);
                let mut normal = None;
                for a in control_points.iter().skip(1) {
                    for b in control_points.iter().skip(2) {
                        if let Some(n) = unit((p3(*a) - o).cross(p3(*b) - o)) {
                            normal = Some(n);
                            break;
                        }
                    }
                    if normal.is_some() {
                        break;
                    }
                }
                let n = normal?;
                if control_points
                    .iter()
                    .any(|q| (p3(*q) - o).dot(n).abs() > POINT_TOLERANCE)
                {
                    return None;
                }
                PlaneFrame::from_normal(pa(o), va(n))
            }
        }
    }
}

// ====================================================================== surfaces

/// The geometry of a face's underlying surface.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SurfaceGeometry {
    /// A plane.
    Plane(PlaneFrame),
    /// A circular cylinder about an axis.
    Cylinder {
        /// A point on the axis.
        origin: [f64; 3],
        /// The axis direction.
        axis: [f64; 3],
        /// The radius.
        radius: f64,
    },
    /// A circular cone: radius `radius` at `origin`, growing by `tan(half_angle)` per unit
    /// along `axis`.
    Cone {
        /// The base point on the axis.
        origin: [f64; 3],
        /// The axis direction.
        axis: [f64; 3],
        /// The radius at the base point.
        radius: f64,
        /// The half angle.
        half_angle: f64,
    },
    /// A sphere.
    Sphere {
        /// The centre.
        center: [f64; 3],
        /// The radius.
        radius: f64,
    },
    /// A torus.
    Torus {
        /// The centre.
        center: [f64; 3],
        /// The axis.
        axis: [f64; 3],
        /// The major radius.
        major_radius: f64,
        /// The minor radius.
        minor_radius: f64,
    },
    /// A NURBS (spline) surface.
    Nurbs {
        /// The degree in U.
        degree_u: usize,
        /// The degree in V.
        degree_v: usize,
        /// The number of control points in U.
        count_u: usize,
        /// The number of control points in V.
        count_v: usize,
        /// The control points, U-major.
        control_points: Vec<[f64; 3]>,
        /// The U knots.
        knots_u: Vec<f64>,
        /// The V knots.
        knots_v: Vec<f64>,
        /// The weights (empty when non-rational).
        weights: Vec<f64>,
    },
}

/// The kind of a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SurfaceKind {
    /// Planar.
    Plane,
    /// Cylindrical.
    Cylinder,
    /// Conical.
    Cone,
    /// Spherical.
    Sphere,
    /// Toroidal.
    Torus,
    /// Spline.
    Nurbs,
}

impl SurfaceGeometry {
    /// The kind.
    #[must_use]
    pub fn kind(&self) -> SurfaceKind {
        match self {
            Self::Plane(_) => SurfaceKind::Plane,
            Self::Cylinder { .. } => SurfaceKind::Cylinder,
            Self::Cone { .. } => SurfaceKind::Cone,
            Self::Sphere { .. } => SurfaceKind::Sphere,
            Self::Torus { .. } => SurfaceKind::Torus,
            Self::Nurbs { .. } => SurfaceKind::Nurbs,
        }
    }

    /// The plane of a planar surface.
    #[must_use]
    pub fn plane(&self) -> Option<PlaneFrame> {
        match self {
            Self::Plane(p) => Some(*p),
            _ => None,
        }
    }

    /// The axis of a cylinder, cone or torus (the centre axis of a sphere is undefined).
    #[must_use]
    pub fn axis(&self) -> Option<AxisLine> {
        match self {
            Self::Cylinder { origin, axis, .. }
            | Self::Cone { origin, axis, .. }
            | Self::Torus {
                center: origin,
                axis,
                ..
            } => AxisLine::new(*origin, *axis),
            _ => None,
        }
    }

    /// The centre of a sphere or torus.
    #[must_use]
    pub fn center(&self) -> Option<[f64; 3]> {
        match self {
            Self::Sphere { center, .. } | Self::Torus { center, .. } => Some(*center),
            _ => None,
        }
    }

    /// The surface carried by a placement.
    #[must_use]
    pub fn transformed(&self, m: &Transform) -> Self {
        let tp = |p: &[f64; 3]| transform_point(m, *p);
        let tv = |v: &[f64; 3]| transform_vector(m, *v);
        match self {
            Self::Plane(p) => Self::Plane(p.transformed(m)),
            Self::Cylinder {
                origin,
                axis,
                radius,
            } => Self::Cylinder {
                origin: tp(origin),
                axis: tv(axis),
                radius: *radius,
            },
            Self::Cone {
                origin,
                axis,
                radius,
                half_angle,
            } => Self::Cone {
                origin: tp(origin),
                axis: tv(axis),
                radius: *radius,
                half_angle: *half_angle,
            },
            Self::Sphere { center, radius } => Self::Sphere {
                center: tp(center),
                radius: *radius,
            },
            Self::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => Self::Torus {
                center: tp(center),
                axis: tv(axis),
                major_radius: *major_radius,
                minor_radius: *minor_radius,
            },
            Self::Nurbs {
                degree_u,
                degree_v,
                count_u,
                count_v,
                control_points,
                knots_u,
                knots_v,
                weights,
            } => Self::Nurbs {
                degree_u: *degree_u,
                degree_v: *degree_v,
                count_u: *count_u,
                count_v: *count_v,
                control_points: control_points.iter().map(tp).collect(),
                knots_u: knots_u.clone(),
                knots_v: knots_v.clone(),
                weights: weights.clone(),
            },
        }
    }

    fn nurbs(&self) -> Option<NurbsSurface> {
        let Self::Nurbs {
            degree_u,
            degree_v,
            count_u,
            count_v,
            control_points,
            knots_u,
            knots_v,
            weights,
        } = self
        else {
            return None;
        };
        let pts: Vec<Point3> = control_points.iter().map(|p| p3(*p)).collect();
        NurbsSurface::create(
            *degree_u,
            *degree_v,
            *count_u,
            *count_v,
            &pts,
            knots_u,
            knots_v,
            weights,
            cw_geom::NurbsSurfaceProperties::NONE,
            cw_geom::NurbsSurfaceProperties::NONE,
        )
        .ok()
    }

    /// The surface point nearest `p` and the surface's natural normal there (before any
    /// face reversal). `None` when no unique point exists (a point on a cylinder's axis, the
    /// centre of a sphere).
    #[must_use]
    pub fn closest_point(&self, p: [f64; 3]) -> Option<([f64; 3], [f64; 3])> {
        let q = p3(p);
        match self {
            Self::Plane(f) => Some((f.project(p), f.normal())),
            Self::Cylinder {
                origin,
                axis,
                radius,
            } => {
                let a = unit(v3(*axis))?;
                let w = q - p3(*origin);
                let foot = p3(*origin) + a * w.dot(a);
                let e = unit(q - foot)?;
                Some((pa(foot + e * *radius), va(e)))
            }
            Self::Cone {
                origin,
                axis,
                radius,
                half_angle,
            } => {
                let a = unit(v3(*axis))?;
                let o = p3(*origin);
                let w = q - o;
                let e = unit(w - a * w.dot(a))?;
                let base = o + e * *radius;
                let g = a * half_angle.cos() + e * half_angle.sin();
                let foot = base + g * (q - base).dot(g);
                let n = e * half_angle.cos() - a * half_angle.sin();
                Some((pa(foot), va(n)))
            }
            Self::Sphere { center, radius } => {
                let e = unit(q - p3(*center))?;
                Some((pa(p3(*center) + e * *radius), va(e)))
            }
            Self::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => {
                let a = unit(v3(*axis))?;
                let c = p3(*center);
                let w = q - c;
                let e = unit(w - a * w.dot(a))?;
                let tube = c + e * *major_radius;
                let n = unit(q - tube)?;
                Some((pa(tube + n * *minor_radius), va(n)))
            }
            Self::Nurbs { .. } => {
                let s = self.nurbs()?;
                let uv = s.parameter_at_point(q).ok()?;
                let d = s.evaluate(uv, 1).ok()?;
                let n = unit(d.du.cross(d.dv))?;
                Some((pa(d.point), va(n)))
            }
        }
    }

    /// The point and natural normal at surface parameters (spline surfaces only).
    #[must_use]
    pub fn point_at(&self, u: f64, v: f64) -> Option<([f64; 3], [f64; 3])> {
        let s = self.nurbs()?;
        let d = s.evaluate(Point2::new(u, v), 1).ok()?;
        let n = unit(d.du.cross(d.dv))?;
        Some((pa(d.point), va(n)))
    }

    /// Whether `p` lies on the surface within `tol`.
    #[must_use]
    pub fn contains(&self, p: [f64; 3], tol: f64) -> bool {
        self.closest_point(p)
            .is_some_and(|(q, _)| p3(q).distance_to(p3(p)) <= tol)
    }
}

// ====================================================================== rules

/// Why a geometric rule produced nothing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RuleFailure {
    /// Two input points coincide.
    EqualPoints,
    /// Three input points are collinear.
    Collinear,
    /// The inputs are coplanar.
    Coplanar,
    /// The inputs are parallel.
    Parallel,
    /// Two lines neither meet nor run parallel.
    NotParallelOrIntersecting,
    /// Two lines are collinear.
    CollinearLines,
    /// The cross product of a three-point plane is too short.
    InvalidNormal,
    /// A geometric construction found no solution.
    NoSolution,
}

/// The mid-plane of two planes for a feature created at the current build (and for the
/// direct request after its coplanar check).
///
/// Parallel planes give the first plane moved halfway towards the second (its own axes
/// kept). Otherwise the first plane is rotated about the line where the planes meet so
/// that it bisects the dihedral angle the two origins lie in.
pub(crate) fn mid_plane(p1: &PlaneFrame, p2: &PlaneFrame) -> PlaneFrame {
    let (n1, n2) = (p1.n(), p2.n());
    let translate = || {
        let foot = p2.project(p1.origin);
        PlaneFrame {
            origin: pa(p1.o() + (p3(foot) - p1.o()) * 0.5),
            ..*p1
        }
    };
    if parallel(n1, n2, RESABS) {
        return translate();
    }
    let mut theta = n1.dot(n2).clamp(-1.0, 1.0).acos();
    let a = (p1.o() - p2.o()).dot(n2);
    let b = (p2.o() - p1.o()).dot(n1);
    let flipped = (a < 0.0 && b < 0.0) || (a >= 0.0 && b >= 0.0);
    if flipped {
        theta = std::f64::consts::PI - theta;
    }
    if theta.abs() <= MID_PLANE_ANGLE_TOLERANCE || theta.abs() <= RESABS {
        return translate();
    }
    let Some(line) = intersect_planes_line(p1, p2) else {
        return translate();
    };
    let k = line.d();
    let angle = if flipped { -theta / 2.0 } else { theta / 2.0 };
    PlaneFrame {
        origin: pa(rotate_point(p1.o(), line.o(), k, angle)),
        u_direction: va(rotate(p1.u(), k, angle)),
        v_direction: va(rotate(p1.v(), k, angle)),
    }
}

/// The line where `this` meets `other`: direction n(this) × n(other) (normalised), the
/// point where the in-plane line through this plane's origin perpendicular to that
/// direction meets the other plane. `None` for parallel planes.
pub(crate) fn intersect_planes_line(this: &PlaneFrame, other: &PlaneFrame) -> Option<AxisLine> {
    let (n1, n2) = (this.n(), other.n());
    if parallel(n1, n2, VECTOR_TOLERANCE) {
        return None;
    }
    let d = unit(n1.cross(n2))?;
    let w = n1.cross(d);
    let denom = w.dot(n2);
    if denom.abs() <= VECTOR_TOLERANCE {
        return None;
    }
    let s = (other.o() - this.o()).dot(n2) / denom;
    AxisLine::new(pa(this.o() + w * s), va(d))
}

/// The three-point plane of the direct request: pairwise-equal points and a third point
/// on the line through the first two fail; the plane goes through the first point with
/// normal (p2 − p1) × (p3 − p1) and the default in-plane axes.
pub(crate) fn three_point_plane_direct(
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> Result<PlaneFrame, RuleFailure> {
    let (pa_, pb, pc) = (p3(a), p3(b), p3(c));
    if pa_.distance_to(pb) <= POINT_TOLERANCE
        || pa_.distance_to(pc) <= POINT_TOLERANCE
        || pb.distance_to(pc) <= POINT_TOLERANCE
    {
        return Err(RuleFailure::EqualPoints);
    }
    let line = AxisLine::new(a, va(pb - pa_)).ok_or(RuleFailure::EqualPoints)?;
    if line.distance_to(c) <= POINT_TOLERANCE {
        return Err(RuleFailure::Collinear);
    }
    PlaneFrame::from_normal(a, va((pb - pa_).cross(pc - pa_))).ok_or(RuleFailure::Collinear)
}

/// The three-point plane of a parametric feature: the unnormalised cross product must be
/// at least 1e-8 cm² long.
pub(crate) fn three_point_plane_parametric(
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> Result<PlaneFrame, RuleFailure> {
    let n = (p3(b) - p3(a)).cross(p3(c) - p3(a));
    if n.length() < THREE_POINT_NORMAL_MINIMUM {
        return Err(RuleFailure::InvalidNormal);
    }
    PlaneFrame::from_normal(a, va(n)).ok_or(RuleFailure::InvalidNormal)
}

/// The closest points of two unbounded lines: the parameters along each, or `None` for
/// parallel lines.
fn closest_parameters(l1: &AxisLine, l2: &AxisLine) -> Option<(f64, f64)> {
    let (d1, d2) = (l1.d(), l2.d());
    if parallel(d1, d2, VECTOR_TOLERANCE) {
        return None;
    }
    let w = l1.o() - l2.o();
    let (a, b, c) = (d1.dot(d1), d1.dot(d2), d2.dot(d2));
    let (d, e) = (d1.dot(w), d2.dot(w));
    let denom = a * c - b * b;
    if denom.abs() <= f64::EPSILON {
        return None;
    }
    Some(((b * e - c * d) / denom, (a * e - b * d) / denom))
}

/// The point where two unbounded lines meet, under the point tolerance.
pub(crate) fn intersect_lines(l1: &AxisLine, l2: &AxisLine) -> Result<[f64; 3], RuleFailure> {
    let (s, t) = closest_parameters(l1, l2).ok_or(RuleFailure::Parallel)?;
    let q1 = l1.o() + l1.d() * s;
    let q2 = l2.o() + l2.d() * t;
    if q1.distance_to(q2) > POINT_TOLERANCE {
        return Err(RuleFailure::NoSolution);
    }
    Ok(pa(q1))
}

/// The plane through two coplanar lines. Parallel lines: normal d1 × (p2 − p1), origin on
/// the first line; collinear lines fail. Intersecting lines: normal d1 × d2, origin at the
/// intersection. Lines that neither meet nor run parallel fail.
pub(crate) fn two_line_plane(l1: &AxisLine, l2: &AxisLine) -> Result<PlaneFrame, RuleFailure> {
    if parallel(l1.d(), l2.d(), VECTOR_TOLERANCE) {
        let n = l1.d().cross(l2.o() - l1.o());
        if unit(n).is_none() || l1.distance_to(l2.origin) <= POINT_TOLERANCE {
            return Err(RuleFailure::CollinearLines);
        }
        return PlaneFrame::from_normal(l1.origin, va(n)).ok_or(RuleFailure::CollinearLines);
    }
    let p = intersect_lines(l1, l2).map_err(|_| RuleFailure::NotParallelOrIntersecting)?;
    PlaneFrame::from_normal(p, va(l1.d().cross(l2.d())))
        .ok_or(RuleFailure::NotParallelOrIntersecting)
}

/// The point where an unbounded line meets a plane; a line parallel to the plane fails.
pub(crate) fn intersect_line_plane(
    line: &AxisLine,
    plane: &PlaneFrame,
) -> Result<[f64; 3], RuleFailure> {
    let n = plane.n();
    let denom = line.d().dot(n);
    if perpendicular(line.d(), n, VECTOR_TOLERANCE) || denom.abs() <= VECTOR_TOLERANCE {
        return Err(RuleFailure::Parallel);
    }
    let t = (plane.o() - line.o()).dot(n) / denom;
    Ok(pa(line.o() + line.d() * t))
}

/// The point common to three planes: the line where the first two meet, intersected with
/// the third. Parallel pairs fail.
pub(crate) fn intersect_three_planes(
    a: &PlaneFrame,
    b: &PlaneFrame,
    c: &PlaneFrame,
) -> Result<[f64; 3], RuleFailure> {
    let line = intersect_planes_line(a, b).ok_or(RuleFailure::Parallel)?;
    intersect_line_plane(&line, c)
}

/// The plane through `line` turned by `angle` about the line's direction, measured from
/// the reference normal made perpendicular to the line. The origin is `origin` (the
/// midpoint of the defining segment). `None` when the reference normal is parallel to the
/// line.
pub(crate) fn plane_at_angle(
    line: &AxisLine,
    origin: [f64; 3],
    reference_normal: [f64; 3],
    angle: f64,
) -> Option<PlaneFrame> {
    let d = line.d();
    let r = v3(reference_normal);
    let r_perp = unit(r - d * r.dot(d))?;
    let n = rotate(r_perp, d, angle);
    // U along the line and V = N × U, so U × V is the rotated normal.
    let v = unit(n.cross(d))?;
    PlaneFrame::from_axes(origin, va(d), va(v))
}

/// The coordinate system of a plane tangent to a cylinder through the face point `q` with
/// face normal `r`: the normal is the face normal, U = N × A and V = N × U, the origin is
/// `q` itself.
pub(crate) fn tangent_plane_cylinder(axis: &AxisLine, q: [f64; 3], r: [f64; 3]) -> Option<PlaneFrame> {
    let a = axis.d();
    let n = unit(v3(r))?;
    let u = unit(n.cross(a))?;
    let v = unit(n.cross(u))?;
    PlaneFrame::from_axes(q, va(u), va(v))
}

/// The coordinate system of a plane tangent to a cone with base point `b`, axis `a`, base
/// radius `radius` and half angle `alpha`, at the azimuth of the face normal `r`.
pub(crate) fn tangent_plane_cone(
    axis: &AxisLine,
    radius: f64,
    alpha: f64,
    r: [f64; 3],
) -> Option<PlaneFrame> {
    let a = axis.d();
    let b = axis.o();
    let w = unit(arbitrary_perpendicular(a))?;
    let n0 = unit(a.cross(w))?;
    let x0 = unit(n0.cross(a))?;
    let n1 = rotate(n0, x0, alpha);
    let y0 = n1.cross(x0);
    let rv = v3(r);
    let r_perp = rv - a * rv.dot(a);
    let mut phi = angle_about(n0, r_perp, a);
    let check = rotate(n0, a, phi);
    if unit(r_perp).is_none_or(|rp| (check - rp).length() > 1e-9) {
        phi = -phi;
    }
    let origin = rotate_point(b + n0 * radius, b, a, phi);
    let u = rotate(x0, a, phi);
    let v = rotate(y0, a, phi);
    PlaneFrame::from_axes(pa(origin), va(u), va(v))
}

/// The plane perpendicular to a reference plane: its normal is the reference's U (or V)
/// direction, its U is the reference normal, and its origin is `through` moved along the
/// new normal by `distance`.
pub(crate) fn perpendicular_plane(
    reference: &PlaneFrame,
    through: [f64; 3],
    distance: f64,
    use_u: bool,
) -> Option<PlaneFrame> {
    let n = if use_u { reference.u() } else { reference.v() };
    let u = reference.n();
    let v = n.cross(u);
    PlaneFrame::from_axes(pa(p3(through) + n * distance), va(u), va(v))
}

// ====================================================================== paths

/// The position along a chain of curves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct PathPosition {
    /// The point.
    pub point: [f64; 3],
    /// The unit tangent there.
    pub tangent: [f64; 3],
}

/// The total length of a chain: the sum of each curve's length over its own interval.
pub(crate) fn chain_length(curves: &[Curve3D]) -> f64 {
    curves
        .iter()
        .map(|c| {
            let r = c.parameter_range();
            c.length_between(r.start, r.end).unwrap_or(0.0)
        })
        .sum()
}

/// The position at the arc-length fraction `t` of a chain. The fraction is clamped to
/// [0, 1] for evaluation, and a fraction outside it extrapolates linearly along the unit
/// tangent at the nearer end. Each curve is walked in its own parameter direction; at a
/// joint the incoming curve is used. `None` for an empty chain.
pub(crate) fn chain_position(curves: &[Curve3D], t: f64) -> Option<PathPosition> {
    if curves.is_empty() || !t.is_finite() {
        return None;
    }
    let total = chain_length(curves);
    let clamped = t.clamp(0.0, 1.0);
    let target = clamped * total;
    let mut before = 0.0;
    let mut chosen = None;
    for (k, c) in curves.iter().enumerate() {
        let r = c.parameter_range();
        let len = c.length_between(r.start, r.end).ok()?;
        if before + len >= target || k + 1 == curves.len() {
            let along = (target - before).clamp(0.0, len);
            let param = c.parameter_at_length(r.start, along).ok()?;
            chosen = Some((c, param.clamp(r.start, r.end)));
            break;
        }
        before += len;
    }
    let (curve, param) = chosen?;
    let d = curve.evaluate(param, 1).ok()?;
    let tangent = unit(d.d1)?;
    let mut point = d.point;
    if t > 1.0 {
        point = point + tangent * ((t - 1.0) * total);
    } else if t < 0.0 {
        point = point + tangent * (t * total);
    }
    Some(PathPosition {
        point: pa(point),
        tangent: va(tangent),
    })
}

/// The arc-length fraction of the chain point nearest `p`.
pub(crate) fn chain_fraction_of(curves: &[Curve3D], p: [f64; 3]) -> Option<f64> {
    let total = chain_length(curves);
    if total <= 0.0 {
        return None;
    }
    let mut best: Option<(f64, f64)> = None;
    let mut before = 0.0;
    for c in curves {
        let r = c.parameter_range();
        let len = c.length_between(r.start, r.end).ok()?;
        if let Ok(param) = c.parameter_at_point(p3(p)) {
            let param = param.clamp(r.start, r.end);
            if let Ok(q) = c.point_at(param) {
                let dist = q.distance_to(p3(p));
                let along = c.length_between(r.start, param).unwrap_or(0.0);
                if best.is_none_or(|(d, _)| dist < d - POINT_TOLERANCE) {
                    best = Some((dist, (before + along) / total));
                }
            }
        }
        before += len;
    }
    best.map(|(_, f)| f)
}

/// The plane normal to a chain at a position: the AcGe default plane through the point
/// with the unit tangent as normal, turned about the tangent so that its U direction lines
/// up with the part of `orientation` perpendicular to the tangent (when given and not
/// parallel to the tangent).
pub(crate) fn path_plane(position: &PathPosition, orientation: Option<[f64; 3]>) -> Option<PlaneFrame> {
    let base = PlaneFrame::from_normal(position.point, position.tangent)?;
    let Some(o) = orientation else {
        return Some(base);
    };
    let t = v3(position.tangent);
    let o = v3(o);
    let o_perp = o - t * o.dot(t);
    if unit(o_perp).is_none() {
        return Some(base);
    }
    let phi = angle_about(base.u(), o_perp, t);
    Some(PlaneFrame {
        origin: base.origin,
        u_direction: va(rotate(base.u(), t, phi)),
        v_direction: va(rotate(base.v(), t, phi)),
    })
}

/// Orders a list of curves into a connected chain when they can be: starting at a curve
/// whose start is not the end of another, each next curve starts where the previous one
/// ends. Curves that do not connect keep their given order.
pub(crate) fn arrange_chain(curves: Vec<CurveGeometry>) -> Vec<CurveGeometry> {
    let ends: Vec<(Option<[f64; 3]>, Option<[f64; 3]>)> = curves
        .iter()
        .map(|c| (c.start_point(), c.end_point()))
        .collect();
    let close = |a: Option<[f64; 3]>, b: Option<[f64; 3]>| match (a, b) {
        (Some(a), Some(b)) => p3(a).distance_to(p3(b)) <= RESABS,
        _ => false,
    };
    let n = curves.len();
    let first = (0..n)
        .find(|i| !(0..n).any(|j| j != *i && close(ends[j].1, ends[*i].0)))
        .unwrap_or(0);
    let mut order = vec![first];
    let mut used = vec![false; n];
    if n > 0 {
        used[first] = true;
    }
    while order.len() < n {
        let last = *order.last().unwrap_or(&first);
        match (0..n).find(|j| !used[*j] && close(ends[last].1, ends[*j].0)) {
            Some(j) => {
                used[j] = true;
                order.push(j);
            }
            None => {
                for (j, u) in used.iter_mut().enumerate() {
                    if !*u {
                        *u = true;
                        order.push(j);
                    }
                }
            }
        }
    }
    order.into_iter().map(|i| curves[i].clone()).collect()
}

/// The evaluable curves of a chain, or `None` when one does not evaluate.
pub(crate) fn chain_curves(curves: &[CurveGeometry]) -> Option<Vec<Curve3D>> {
    curves.iter().map(CurveGeometry::curve).collect()
}

/// Whether two placements give the same plane (for tests and change detection).
#[cfg(test)]
pub(crate) fn same_plane(a: &PlaneFrame, b: &PlaneFrame, tol: f64) -> bool {
    p3(a.origin).distance_to(p3(b.origin)) <= tol
        && (a.u() - b.u()).length() <= tol
        && (a.v() - b.v()).length() <= tol
}

/// The circle of a full circular curve, for tests.
#[cfg(test)]
pub(crate) fn circle(center: [f64; 3], normal: [f64; 3], radius: f64) -> cw_geom::Circle3D {
    cw_geom::Circle3D::create_by_center(p3(center), v3(normal), radius).expect("circle")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9)
    }

    #[test]
    fn default_axes_follow_the_arbitrary_perpendicular_rule() {
        let xy = PlaneFrame::from_normal([0.0; 3], [0.0, 0.0, 1.0]).unwrap();
        assert!(close(xy.u_direction, [1.0, 0.0, 0.0]));
        assert!(close(xy.v_direction, [0.0, 1.0, 0.0]));
        let x = PlaneFrame::from_normal([0.0; 3], [1.0, 0.0, 0.0]).unwrap();
        assert!(close(x.u_direction, [0.0, 1.0, 0.0]));
        assert!(close(x.v_direction, [0.0, 0.0, 1.0]));
        let down = PlaneFrame::from_normal([0.0; 3], [0.0, 0.0, -1.0]).unwrap();
        assert!(close(down.u_direction, [-1.0, 0.0, 0.0]));
        assert!(close(down.normal(), [0.0, 0.0, -1.0]));
        assert!(PlaneFrame::from_normal([0.0; 3], [0.0; 3]).is_none());
    }

    #[test]
    fn mid_plane_of_parallel_planes_is_halfway_with_the_first_axes() {
        let a = PlaneFrame::XY;
        let b = PlaneFrame::XY.offset(4.0);
        let m = mid_plane(&a, &b);
        assert!(close(m.origin, [0.0, 0.0, 2.0]));
        assert!(close(m.u_direction, a.u_direction));
        // Coincident planes return the first unchanged.
        assert!(same_plane(&mid_plane(&a, &a), &a, 1e-12));
    }

    #[test]
    fn mid_plane_of_perpendicular_planes_bisects_the_quadrant_of_the_origins() {
        // XY moved up by 1 and YZ moved along +X by 1: the origins (0,0,1) and (1,0,0).
        let a = PlaneFrame::XY.offset(1.0);
        let b = PlaneFrame::YZ.offset(1.0);
        let m = mid_plane(&a, &b);
        let n = m.normal();
        // A bisector of the right angle: the normal is at 45 degrees to both.
        let c = (0.5f64).sqrt();
        assert!((n[0].abs() - c).abs() < 1e-9 && (n[2].abs() - c).abs() < 1e-9);
        // It passes through the intersection line x = 1, z = 1.
        assert!(m.signed_distance([1.0, 5.0, 1.0]).abs() < 1e-9);
    }

    #[test]
    fn three_point_rules_differ_between_direct_and_parametric() {
        let t = three_point_plane_direct([0.0; 3], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        assert!(close(t.normal(), [0.0, 0.0, 1.0]));
        assert_eq!(
            three_point_plane_direct([0.0; 3], [0.0; 3], [0.0, 1.0, 0.0]),
            Err(RuleFailure::EqualPoints)
        );
        assert_eq!(
            three_point_plane_direct([0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]),
            Err(RuleFailure::Collinear)
        );
        // The small triangle passes the direct checks but not the parametric threshold.
        let small = ([0.0; 3], [1e-5, 0.0, 0.0], [0.0, 1e-5, 0.0]);
        assert!(three_point_plane_direct(small.0, small.1, small.2).is_ok());
        assert_eq!(
            three_point_plane_parametric(small.0, small.1, small.2),
            Err(RuleFailure::InvalidNormal)
        );
    }

    #[test]
    fn lines_planes_and_points_intersect() {
        let x = AxisLine::X;
        let y = AxisLine::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        assert!(close(intersect_lines(&x, &y).unwrap(), [0.0; 3]));
        let skew = AxisLine::new([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]).unwrap();
        assert_eq!(intersect_lines(&x, &skew), Err(RuleFailure::NoSolution));
        assert_eq!(
            two_line_plane(&x, &skew),
            Err(RuleFailure::NotParallelOrIntersecting)
        );
        let p = intersect_line_plane(&AxisLine::Z, &PlaneFrame::XY.offset(3.0)).unwrap();
        assert!(close(p, [0.0, 0.0, 3.0]));
        assert_eq!(
            intersect_line_plane(&AxisLine::X, &PlaneFrame::XY),
            Err(RuleFailure::Parallel)
        );
        let corner = intersect_three_planes(
            &PlaneFrame::XY.offset(1.0),
            &PlaneFrame::YZ.offset(2.0),
            &PlaneFrame::XZ.offset(-3.0),
        )
        .unwrap();
        assert!(close(corner, [2.0, 3.0, 1.0]));
        let line = intersect_planes_line(&PlaneFrame::XY, &PlaneFrame::YZ).unwrap();
        assert!(close(line.direction, [0.0, 1.0, 0.0]));
    }

    #[test]
    fn plane_at_angle_rotates_the_reference_normal_right_handed() {
        // The recorded result of a 0.5 rad angle about X from the XY plane: the parameter
        // holds the angle as shown in degrees to one decimal, 28.6°.
        let f = plane_at_angle(&AxisLine::X, [0.0; 3], [0.0, 0.0, 1.0], 28.6f64.to_radians())
            .unwrap();
        let n = f.normal();
        assert!(n[0].abs() < 1e-15);
        assert!((n[1] - (-0.4786918579406068)).abs() < 1e-12);
        assert!((n[2] - 0.8779829754279805).abs() < 1e-12);
        assert!(close(f.u_direction, [1.0, 0.0, 0.0]));
    }

    #[test]
    fn perpendicular_plane_uses_the_reference_u_axis() {
        let f = perpendicular_plane(&PlaneFrame::XY, [0.0; 3], 1.0, true).unwrap();
        assert!(close(f.origin, [1.0, 0.0, 0.0]));
        assert!(close(f.normal(), [1.0, 0.0, 0.0]));
        assert!(close(f.u_direction, [0.0, 0.0, 1.0]));
        assert!(close(f.v_direction, [0.0, -1.0, 0.0]));
    }

    #[test]
    fn chain_positions_extrapolate_and_take_the_incoming_tangent() {
        let chain = chain_curves(&[
            CurveGeometry::Line {
                start: [0.0; 3],
                end: [3.0, 0.0, 0.0],
            },
            CurveGeometry::Line {
                start: [3.0, 0.0, 0.0],
                end: [3.0, 4.0, 0.0],
            },
        ])
        .unwrap();
        let total = chain_length(&chain);
        assert!((total - 7.0).abs() < 1e-12);
        let at = |d: f64| chain_position(&chain, d / total).unwrap();
        assert!(close(at(-1.0).point, [-1.0, 0.0, 0.0]));
        assert!(close(at(3.0).point, [3.0, 0.0, 0.0]));
        assert!(close(at(3.0).tangent, [1.0, 0.0, 0.0]));
        assert!(close(at(6.0).point, [3.0, 3.0, 0.0]));
        assert!(close(at(8.0).point, [3.0, 5.0, 0.0]));
        assert!(close(chain_position(&chain, 0.5).unwrap().point, [3.0, 0.5, 0.0]));
        // A closed circle starts and ends at its reference point.
        let c = vec![Curve3D::Circle(circle([7.0, 0.0, 0.0], [0.0, 0.0, 1.0], 2.0))];
        let start = chain_position(&c, 0.0).unwrap();
        assert!(close(start.point, [9.0, 0.0, 0.0]));
        assert!(close(start.tangent, [0.0, 1.0, 0.0]));
        let quarter = chain_position(&c, 0.25).unwrap();
        assert!(close(quarter.point, [7.0, 2.0, 0.0]));
        assert!(close(quarter.tangent, [-1.0, 0.0, 0.0]));
    }

    #[test]
    fn path_planes_line_up_with_the_orientation_normal() {
        let pos = PathPosition {
            point: [1.0, 0.0, 0.0],
            tangent: [1.0, 0.0, 0.0],
        };
        let f = path_plane(&pos, Some([0.0, 0.0, 1.0])).unwrap();
        assert!(close(f.u_direction, [0.0, 0.0, 1.0]));
        assert!(close(f.normal(), [1.0, 0.0, 0.0]));
        let pos = PathPosition {
            point: [3.0, 1.0, 0.0],
            tangent: [0.0, 1.0, 0.0],
        };
        let f = path_plane(&pos, Some([0.0, 0.0, 1.0])).unwrap();
        assert!(close(f.u_direction, [0.0, 0.0, 1.0]));
    }

    #[test]
    fn surfaces_give_their_nearest_points_and_normals() {
        let cyl = SurfaceGeometry::Cylinder {
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            radius: 2.0,
        };
        let (q, n) = cyl.closest_point([5.0, 0.0, 3.0]).unwrap();
        assert!(close(q, [2.0, 0.0, 3.0]));
        assert!(close(n, [1.0, 0.0, 0.0]));
        let sphere = SurfaceGeometry::Sphere {
            center: [1.0, 1.0, 1.0],
            radius: 1.0,
        };
        assert!(sphere.closest_point([1.0, 1.0, 1.0]).is_none());
        let (q, _) = sphere.closest_point([1.0, 1.0, 5.0]).unwrap();
        assert!(close(q, [1.0, 1.0, 2.0]));
        let torus = SurfaceGeometry::Torus {
            center: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            major_radius: 3.0,
            minor_radius: 1.0,
        };
        let (q, n) = torus.closest_point([5.0, 0.0, 0.0]).unwrap();
        assert!(close(q, [4.0, 0.0, 0.0]));
        assert!(close(n, [1.0, 0.0, 0.0]));
        let cone = SurfaceGeometry::Cone {
            origin: [0.0; 3],
            axis: [0.0, 0.0, 1.0],
            radius: 1.0,
            half_angle: std::f64::consts::FRAC_PI_4,
        };
        let (q, n) = cone.closest_point([3.0, 0.0, 0.0]).unwrap();
        // The generatrix through (1,0,0) along (1,0,1)/√2; the foot of (3,0,0) is (2,0,1).
        assert!(close(q, [2.0, 0.0, 1.0]));
        let c = (0.5f64).sqrt();
        assert!(close(n, [c, 0.0, -c]));
    }

    #[test]
    fn rigid_placements_invert() {
        let f = PlaneFrame::from_normal([1.0, 2.0, 3.0], [1.0, 1.0, 0.0]).unwrap();
        let m = f.as_transform();
        assert!(is_rigid(&m));
        let inv = rigid_inverse(&m);
        assert!(close(transform_point(&inv, [1.0, 2.0, 3.0]), [0.0; 3]));
        let back = PlaneFrame::from_transform(&m).unwrap();
        assert!(same_plane(&back, &f, 1e-12));
        let mut scaled = m;
        scaled[0] *= 2.0;
        assert!(!is_rigid(&scaled));
    }
}
