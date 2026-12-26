//! 3D circles and circular arcs.

use std::f64::consts::{PI, TAU};

use cw_math::{Interval, Matrix4, Point3, Tolerance, Vector3};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{
    arc_end_angle, circle_radius, circle_radius_flips_reference, circle_reference_direction,
    degenerate_three_point_circle, guarded_unit,
};
use crate::error::GeomError;
use crate::types::Curve3DType;
use crate::util::{finite3, map_conic_frame3, unit_scaled3};

/// The message `Arc3D`'s factories report when the arguments match neither overload or
/// describe no arc.
pub const ARC3D_OVERLOAD_MESSAGE: &str = "arguments fit neither (pointOne, pointTwo, pointThree) nor (center, normal, referenceVector, radius, startAngle, endAngle)";

/// Centre and unit normal (the direction of `(p2 − p1) × (p3 − p1)`) of the circle through three
/// points, or `None` when two points coincide or the three are collinear (under the global
/// tolerance). The normal is taken from the unit edge directions, so small but valid triangles
/// (whose edge cross product is below the zero-length tolerance) still give a unit normal.
pub(crate) fn circumcircle3(p1: Point3, p2: Point3, p3: Point3) -> Option<(Point3, Vector3)> {
    if p1.is_equal_to(p2) || p2.is_equal_to(p3) || p1.is_equal_to(p3) {
        return None;
    }
    let a = p2 - p1;
    let b = p3 - p1;
    if a.is_parallel_to_with(b, Tolerance::GLOBAL) {
        return None;
    }
    let n = a.cross(b);
    let n2 = n.length_squared();
    let off = (b.cross(n) * a.length_squared() + n.cross(a) * b.length_squared()) / (2.0 * n2);
    let unit = unit_scaled3(unit_scaled3(a).cross(unit_scaled3(b)));
    finite3(off).then_some((p1 + off, unit))
}

/// The arc through three points as the geometry library builds it: centre, unit normal,
/// unit reference direction (towards `p1`), second axis `normal × reference`, radius and
/// sweep from `p1` to `p3`, with `a = p2 − p1` and `c = p3 − p1`. `None` when the points
/// give no plane or no centre.
///
/// The normal is `(a × c) / |a × c|` when `|a × c| > 1e-12`. Otherwise both edges must be
/// longer than `1e-10`, and the normal is the cross product of `a` and `c` scaled to unit
/// length, itself scaled to unit length; at or below `1e-12` the points are collinear.
///
/// The centre is where the perpendicular bisectors meet: the lines through `p1 + a·0.5`
/// along `n × a` and through `p2 + b·0.5` along `n × b` (`b = p3 − p2`), intersected by
/// [`intersect_lines3`]. The radius is `|p1 − centre|`, the
/// reference direction `(p1 − centre)` scaled to unit length, and the sweep
/// `acos(r·w / (|w||r|))` (clamped to `[0, π]`) with `r` the reference direction and `w =
/// p3 − centre`, taken as `2π −` that angle when `(r × w)·n < 0`. The normal read back is
/// `r × (n × r)`.
pub(crate) fn library_three_point_arc(
    p1: Point3,
    p2: Point3,
    p3: Point3,
) -> Option<(Point3, Vector3, Vector3, Vector3, f64, f64)> {
    let (ax, ay, az) = (p2.x - p1.x, p2.y - p1.y, p2.z - p1.z);
    let (cx, cy, cz) = (p3.x - p1.x, p3.y - p1.y, p3.z - p1.z);
    let mut nx = cz * ay - cy * az;
    let mut ny = cx * az - cz * ax;
    let mut nz = cy * ax - cx * ay;
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    if len > 1e-12 {
        let inv = 1.0 / len;
        nx *= inv;
        ny *= inv;
        nz *= inv;
    } else {
        // A cross product at or below `1e-12`: both edges must be longer than `1e-10`;
        // the normal is then the cross product of the edges scaled to unit length, unless
        // that too is at or below `1e-12` (collinear points).
        let a_len = ((ay * ay + ax * ax) + az * az).sqrt();
        if a_len.is_nan() || a_len <= 1e-10 {
            return None;
        }
        let c_len = ((cy * cy + cx * cx) + cz * cz).sqrt();
        if c_len.is_nan() || c_len <= 1e-10 {
            return None;
        }
        let (mut ux, mut uy, mut uz) = (ax, ay, az);
        if a_len > 1e-12 {
            let s = 1.0 / a_len;
            ux *= s;
            uy *= s;
            uz *= s;
        }
        let (mut vx, mut vy, mut vz) = (cx, cy, cz);
        if c_len > 1e-12 {
            let s = 1.0 / c_len;
            vx *= s;
            vy *= s;
            vz *= s;
        }
        nx = vz * uy - uz * vy;
        ny = uz * vx - vz * ux;
        nz = ux * vy - uy * vx;
        let u_len = ((nx * nx + ny * ny) + nz * nz).sqrt();
        if u_len.is_nan() || u_len <= 1e-12 {
            return None;
        }
        let inv = 1.0 / u_len;
        nx *= inv;
        ny *= inv;
        nz *= inv;
    }
    let (bx, by, bz) = (p3.x - p2.x, p3.y - p2.y, p3.z - p2.z);
    let d1 = Vector3::new(az * ny - ay * nz, ax * nz - az * nx, ay * nx - ax * ny);
    let d2 = Vector3::new(bz * ny - by * nz, bx * nz - bz * nx, by * nx - bx * ny);
    let tol = 1e-12;
    let zero = |d: Vector3| (d.x * d.x + d.y * d.y) + d.z * d.z <= tol * tol;
    if zero(d1) || zero(d2) {
        return None;
    }
    let m1 = Point3::new(p1.x + ax * 0.5, p1.y + ay * 0.5, p1.z + az * 0.5);
    let m2 = Point3::new(p2.x + bx * 0.5, p2.y + by * 0.5, p2.z + bz * 0.5);
    let centre = intersect_lines3(m1, d1, m2, d2)?;
    let (dx, dy, dz) = (p1.x - centre.x, p1.y - centre.y, p1.z - centre.z);
    let radius = ((dy * dy + dx * dx) + dz * dz).sqrt();
    let (mut rx, mut ry, mut rz) = (dx, dy, dz);
    if radius > 1e-12 {
        let inv = 1.0 / radius;
        rx *= inv;
        ry *= inv;
        rz *= inv;
    }
    let reference = Vector3::new(rx, ry, rz);
    let second = Vector3::new(ny * rz - nz * ry, nz * rx - nx * rz, nx * ry - ny * rx);
    // The sweep is the angle from the reference direction to `w = p3 − centre`, taken
    // anticlockwise about the plane normal.
    let (wx, wy, wz) = (p3.x - centre.x, p3.y - centre.y, p3.z - centre.z);
    let dot = (wy * ry + wx * rx) + wz * rz;
    let w_len = ((wy * wy + wx * wx) + wz * wz).sqrt();
    let r_len = ((ry * ry + rx * rx) + rz * rz).sqrt();
    let q = dot / (w_len * r_len);
    let mut sweep = if q > 1.0 {
        0.0
    } else if q < -1.0 {
        PI
    } else {
        cw_math::libm::acos(q)
    };
    let (ky, kx, kz) = (wx * rz - wz * rx, wz * ry - wy * rz, wy * rx - wx * ry);
    if (ky * ny + kx * nx) + kz * nz < 0.0 {
        sweep = TAU - sweep;
    }
    // The normal read back is the reference crossed with the second axis.
    let normal = reference.cross(second);
    Some((centre, normal, reference, second, radius, sweep))
}

/// Where two non-parallel lines `(p, d)` and `(q, e)` meet, as the geometry library
/// computes it: of the components of `d × e`, the largest in magnitude is dropped and the
/// two remaining coordinates `i`, `j` give
/// `t = ((p_i − q_i)·d_j − (p_j − q_j)·d_i) / (d_j·e_i − d_i·e_j)`, the point being `q + e·t`.
/// `None` for parallel lines.
pub(crate) fn intersect_lines3(p: Point3, d: Vector3, q: Point3, e: Vector3) -> Option<Point3> {
    if d.is_parallel_to_with(e, Tolerance::GLOBAL) {
        return None;
    }
    let cx = (d.y * e.z - d.z * e.y).abs();
    let cy = e.x * d.z - d.x * e.z;
    let cz = (d.x * e.y - e.x * d.y).abs();
    let (i, j) = if cx < cy.abs() {
        if cz <= cy.abs() { (2, 0) } else { (0, 1) }
    } else if cz <= cx {
        (1, 2)
    } else {
        (0, 1)
    };
    let pa = [p.x, p.y, p.z];
    let qa = [q.x, q.y, q.z];
    let da = [d.x, d.y, d.z];
    let ea = [e.x, e.y, e.z];
    let (di, dj) = (da[i], da[j]);
    let t = ((pa[i] - qa[i]) * dj - (pa[j] - qa[j]) * di) / (dj * ea[i] - di * ea[j]);
    let point = Point3::new(e.x * t + q.x, e.y * t + q.y, e.z * t + q.z);
    finite3(point - Point3::ORIGIN).then_some(point)
}

/// True when `(x, y)` is an orthonormal frame (the curve is a true circle, not the image of
/// one under a non-uniform scale or a shear).
#[inline]
pub(crate) fn circular_frame3(x: Vector3, y: Vector3) -> bool {
    let tol = 1e-12;
    (x.length() - 1.0).abs() <= tol && (y.length() - 1.0).abs() <= tol && x.dot(y).abs() <= tol
}

/// The frame of an arc or elliptical curve built from a normal and a reference (or major)
/// axis: the first axis is the reference and the second `normal × reference`, each
/// normalised only when longer than `1e-12`, and the normal is the first axis crossed with
/// the second. The reference is kept as given, so a reference that is not perpendicular to
/// the normal tilts the reported normal to the unit part of the given normal perpendicular
/// to it. Nothing is rejected: a zero reference gives a zero frame (every point is the
/// centre and the normal reads zero), and a zero normal, or one parallel to the reference,
/// gives a zero second axis and a zero normal.
#[inline]
pub(crate) fn curve_frame(normal: Vector3, reference: Vector3) -> (Vector3, Vector3, Vector3) {
    let x = guarded_unit(reference);
    let y = guarded_unit(normal.cross(reference));
    (x.cross(y), x, y)
}

/// The frame of an elliptical cylinder or cone built from an axis and a major axis: the axis
/// normalised when longer than `1e-12`, the major axis projected onto the plane perpendicular
/// to it and normalised the same way, and the second axis `axis × major`. Nothing is
/// rejected: a zero axis or major axis gives a degenerate frame.
#[inline]
pub(crate) fn frame_from_axes(normal: Vector3, reference: Vector3) -> (Vector3, Vector3, Vector3) {
    let n = guarded_unit(normal);
    let x = guarded_unit(reference - n * reference.dot(n));
    (n, x, n.cross(x))
}

/// A full 3D circle (Fusion's `Circle3D`).
///
/// Parameterisation: `C(t) = center + r·(cos t·X + sin t·Y)` for `t ∈ [0, 2π]`, with
/// `Y` the normal crossed with `X` (scaled only when longer than `1e-12`) for a circle made by a
/// factory, `X` the reference direction, and the normal read back `X × Y`: the
/// centre-and-normal constructor passes the
/// supplied normal components to the arbitrary-perpendicular rule rather than the unit normal,
/// so inputs with different magnitudes can select different branches (see
/// [`circle_reference_direction`](crate::conventions::circle_reference_direction)).
/// Periodic. A transform maps the frame (see [`transform_by`](Self::transform_by)). A circle
/// returned by a plane section runs over `[−π, π]` instead.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle3D {
    center: Point3,
    normal: Vector3,
    x: Vector3,
    y: Vector3,
    radius: f64,
    /// Start of the parameter range (the range is one turn from it).
    start: f64,
}

impl Circle3D {
    /// Creates the circle with the given centre, normal and radius. Nothing is rejected: the
    /// absolute value of the radius is stored without turning the parameter origin, and a
    /// zero normal is kept, giving a degenerate frame.
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create_by_center(
        center: Point3,
        normal: Vector3,
        radius: f64,
    ) -> Result<Self, GeomError> {
        // The frame of the library: the arbitrary perpendicular of the raw normal, then
        // `normal × u`, each scaled only above the equal-vector tolerance; the normal read
        // back is the first axis crossed with the second, not scaled again.
        let x = circle_reference_direction(normal);
        let y = guarded_unit(normal.cross(x));
        Ok(Self {
            center,
            normal: x.cross(y),
            x,
            y,
            radius: circle_radius(radius),
            start: 0.0,
        })
    }

    /// The circle with the given centre, unit normal, unit reference direction (perpendicular
    /// to the normal) and radius; the second axis is `normal × reference`.
    #[inline]
    pub(crate) fn with_frame(
        center: Point3,
        normal: Vector3,
        reference: Vector3,
        radius: f64,
    ) -> Self {
        Self {
            center,
            normal,
            x: reference,
            y: normal.cross(reference),
            radius,
            start: 0.0,
        }
    }

    /// Creates the circle with the given centre, normal, reference direction (the point at
    /// parameter 0 lies along it) and radius: the normal is made unit, the reference is
    /// made perpendicular to it and unit, and the second axis is `normal × reference`.
    ///
    /// # Errors
    /// [`GeomError::InvalidArgument`] for a zero normal, or a reference along the normal.
    pub fn create_with_reference(
        center: Point3,
        normal: Vector3,
        reference: Vector3,
        radius: f64,
    ) -> Result<Self, GeomError> {
        let fail =
            GeomError::InvalidArgument("the circle needs a normal and a reference across it");
        let n = normal.normalized();
        if n.length().is_nan() || n.length() <= 0.5 {
            return Err(fail);
        }
        let r = reference - n * reference.dot(n);
        let lim = 1e-12 * reference.length().max(1e-300);
        if r.length().is_nan() || r.length() <= lim {
            return Err(fail);
        }
        Ok(Self::with_frame(
            center,
            n,
            r.normalized(),
            circle_radius(radius),
        ))
    }

    /// The same circle with its parameter range starting at `start`.
    #[inline]
    pub fn with_range_start(mut self, start: f64) -> Self {
        self.start = start;
        self
    }

    /// Creates the circle through three points; the normal is `(p2 − p1) × (p3 − p1)`,
    /// normalised, so the points run counter-clockwise about it. The reference direction is
    /// the arbitrary perpendicular of the computed unit normal — normalisation precedes the
    /// rule, so unlike the centre-and-normal constructor the raw components cannot reach it.
    /// Coincident or collinear points still give a circle, with the centre, radius and normal
    /// of [`degenerate_three_point_circle`](crate::conventions::degenerate_three_point_circle)
    /// (three coincident points give radius 0 at the first point).
    ///
    /// # Errors
    /// [`GeomError::CollinearPoints`] when a regular triple has no finite circumcircle.
    pub fn create_by_three_points(
        point_one: Point3,
        point_two: Point3,
        point_three: Point3,
    ) -> Result<Self, GeomError> {
        let (c, r, n) = match degenerate_three_point_circle(point_one, point_two, point_three) {
            Some(d) => (d.center, d.radius, d.normal),
            None => {
                let (c, n) = circumcircle3(point_one, point_two, point_three)
                    .ok_or(GeomError::CollinearPoints)?;
                (c, c.distance_to(point_one), n)
            }
        };
        Self::create_by_center(c, n, r)
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        Curve3DType::Circle3D
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point3 {
        self.center
    }

    /// Replaces the centre (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_center(&mut self, value: Point3) -> Result<(), GeomError> {
        self.center = value;
        Ok(())
    }

    /// Normal (unit unless set to a vector of length `1e-12` or less).
    #[inline]
    #[must_use]
    pub fn normal(&self) -> Vector3 {
        self.normal
    }

    /// Replaces the normal; the frame is rebuilt from it as in
    /// [`create_by_center`](Self::create_by_center). A zero normal is accepted.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_normal(&mut self, value: Vector3) -> Result<(), GeomError> {
        self.x = circle_reference_direction(value);
        self.y = guarded_unit(value.cross(self.x));
        self.normal = self.x.cross(self.y);
        Ok(())
    }

    /// Reference direction (the direction of parameter 0).
    #[inline]
    #[must_use]
    pub fn reference_vector(&self) -> Vector3 {
        self.x
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Replaces the radius; never rejected. The absolute value is stored, and a negative value
    /// turns the parameter origin by half a turn
    /// ([`circle_radius_flips_reference`](crate::conventions::circle_radius_flips_reference)).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if circle_radius_flips_reference(value) {
            self.x = -self.x;
            self.y = -self.y;
        }
        self.radius = circle_radius(value);
        Ok(())
    }

    /// `(center, normal, radius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, f64) {
        (self.center, self.normal, self.radius)
    }

    /// Replaces the whole definition (same rules as [`create_by_center`](Self::create_by_center)).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set(&mut self, center: Point3, normal: Vector3, radius: f64) -> Result<(), GeomError> {
        *self = Self::create_by_center(center, normal, radius)?;
        Ok(())
    }

    /// Applies any matrix: the result is the exact image of the circle. The centre is mapped
    /// as a point (with the perspective divide), the frame through the linear part and divided
    /// by the length `L` of the mapped first axis, and the radius is multiplied by `L`, so the
    /// point at parameter `t` maps to the new point at `t`. The normal becomes the unit cross
    /// product of the mapped axes.
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        let (center, x, y, l) = map_conic_frame3(matrix, self.center, self.x, self.y);
        self.center = center;
        self.x = x;
        self.y = y;
        self.normal = x.cross(y);
        self.radius *= l;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point3> {
        Conic {
            center: self.center,
            a: self.x * self.radius,
            b: self.y * self.radius,
        }
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(self.start, self.start + TAU)
    }

    #[inline]
    fn is_full(&self) -> bool {
        true
    }

    #[inline]
    fn circle_radius(&self) -> Option<f64> {
        circular_frame3(self.x, self.y).then_some(self.radius)
    }
}

conic_evaluator!(Circle3D, Point3, Vector3, radius);

/// A 3D circular arc (Fusion's `Arc3D`).
///
/// The arc lies in the plane through `center` perpendicular to `normal`; angles are measured
/// from `referenceVector` (projected onto that plane) with a right-hand rotation about the
/// normal, and the arc runs counter-clockwise about the normal from the start angle to the end
/// angle. The start angle is stored as given and the end angle lifted by whole turns to at
/// least the start (see [`arc_end_angle`](crate::conventions::arc_end_angle)).
///
/// Parameterisation: `C(t) = center + r·(cos t·X + sin t·Y)` over `[start, end]`, `Y = N × X`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc3D {
    center: Point3,
    normal: Vector3,
    x: Vector3,
    y: Vector3,
    radius: f64,
    start_angle: f64,
    end_angle: f64,
}

impl Arc3D {
    /// Creates the arc. Nothing is rejected: the first axis is the reference vector and the
    /// second `normal × reference`, each normalised only when longer than `1e-12`, and the
    /// reported normal is the first crossed with the second (a zero or non-perpendicular axis
    /// is accepted and tilts or zeroes the frame), the radius is stored
    /// as its absolute value (a negative radius turns the frame by half a turn) and the end
    /// angle is lifted to at least the start angle.
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create_by_center(
        center: Point3,
        normal: Vector3,
        reference_vector: Vector3,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<Self, GeomError> {
        let (n, x, y) = curve_frame(normal, reference_vector);
        let (x, y) = if circle_radius_flips_reference(radius) {
            (-x, -y)
        } else {
            (x, y)
        };
        Ok(Self {
            center,
            normal: n,
            x,
            y,
            radius: circle_radius(radius),
            start_angle,
            end_angle: arc_end_angle(start_angle, end_angle),
        })
    }

    /// Creates the arc from `point_one` through `point_two` to `point_three`. The normal is
    /// `(p2 − p1) × (p3 − p1)`, normalised; the reference vector is the unit vector from the
    /// centre to `point_one`, with a start angle of 0 and an end angle equal to the sweep in
    /// `[0, 2π)`.
    ///
    /// Coincident or collinear points still give an arc with the centre, radius, normal and
    /// reference vector of
    /// [`degenerate_three_point_circle`](crate::conventions::degenerate_three_point_circle) and
    /// angles `0` to `π`: it starts at the far end of the diameter and ends at `point_one`.
    /// Three coincident points give radius 0 at `point_one`.
    ///
    /// # Errors
    /// [`ARC3D_OVERLOAD_MESSAGE`] when a regular triple has no finite circumcircle.
    pub fn create_by_three_points(
        point_one: Point3,
        point_two: Point3,
        point_three: Point3,
    ) -> Result<Self, GeomError> {
        let fail = GeomError::InvalidArgument(ARC3D_OVERLOAD_MESSAGE);
        if let Some(d) = degenerate_three_point_circle(point_one, point_two, point_three) {
            // The axes are stored as the rule computes them.
            return Ok(Self {
                center: d.center,
                normal: d.normal,
                x: d.reference,
                y: d.second,
                radius: d.radius,
                start_angle: 0.0,
                end_angle: PI,
            });
        }
        let (center, normal, x, y, radius, sweep) =
            library_three_point_arc(point_one, point_two, point_three).ok_or(fail)?;
        Ok(Self {
            center,
            normal,
            x,
            y,
            radius,
            start_angle: 0.0,
            end_angle: sweep,
        })
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        Curve3DType::Arc3D
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point3 {
        self.center
    }

    /// Replaces the centre (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_center(&mut self, value: Point3) -> Result<(), GeomError> {
        self.center = value;
        Ok(())
    }

    /// Normal (unit unless given with a length of `1e-12` or less).
    #[inline]
    #[must_use]
    pub fn normal(&self) -> Vector3 {
        self.normal
    }

    /// Reference vector (the direction of angle 0).
    #[inline]
    #[must_use]
    pub fn reference_vector(&self) -> Vector3 {
        self.x
    }

    /// Replaces both axes (as [`create_by_center`](Self::create_by_center); nothing is
    /// rejected).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_axes(
        &mut self,
        normal: Vector3,
        reference_vector: Vector3,
    ) -> Result<(), GeomError> {
        let (n, x, y) = curve_frame(normal, reference_vector);
        self.normal = n;
        self.x = x;
        self.y = y;
        Ok(())
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Replaces the radius; never rejected (absolute value stored, a negative value turns the
    /// frame by half a turn).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if circle_radius_flips_reference(value) {
            self.x = -self.x;
            self.y = -self.y;
        }
        self.radius = circle_radius(value);
        Ok(())
    }

    /// Start angle.
    #[inline]
    #[must_use]
    pub fn start_angle(&self) -> f64 {
        self.start_angle
    }

    /// Replaces the start angle; the end angle is lifted again to at least the new start.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_start_angle(&mut self, value: f64) -> Result<(), GeomError> {
        self.start_angle = value;
        self.end_angle = arc_end_angle(value, self.end_angle);
        Ok(())
    }

    /// End angle.
    #[inline]
    #[must_use]
    pub fn end_angle(&self) -> f64 {
        self.end_angle
    }

    /// Replaces the end angle (lifted to at least the start angle).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_end_angle(&mut self, value: f64) -> Result<(), GeomError> {
        self.end_angle = arc_end_angle(self.start_angle, value);
        Ok(())
    }

    /// The swept angle (non-negative).
    #[inline]
    #[must_use]
    pub fn sweep(&self) -> f64 {
        self.end_angle - self.start_angle
    }

    /// Point at the start angle.
    #[inline]
    #[must_use]
    pub fn start_point(&self) -> Point3 {
        self.conic().point(self.start_angle)
    }

    /// Point at the end angle.
    #[inline]
    #[must_use]
    pub fn end_point(&self) -> Point3 {
        self.conic().point(self.end_angle)
    }

    /// `(center, normal, referenceVector, radius, startAngle, endAngle)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, Vector3, f64, f64, f64) {
        (
            self.center,
            self.normal,
            self.x,
            self.radius,
            self.start_angle,
            self.end_angle,
        )
    }

    /// Replaces the whole definition (same rules as [`create_by_center`](Self::create_by_center)).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set(
        &mut self,
        center: Point3,
        normal: Vector3,
        reference_vector: Vector3,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create_by_center(
            center,
            normal,
            reference_vector,
            radius,
            start_angle,
            end_angle,
        )?;
        Ok(())
    }

    /// Applies any matrix, as [`Circle3D::transform_by`]; the angles are kept, so the arc
    /// becomes the exact image of the original.
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        let (center, x, y, l) = map_conic_frame3(matrix, self.center, self.x, self.y);
        self.center = center;
        self.x = x;
        self.y = y;
        self.normal = x.cross(y);
        self.radius *= l;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point3> {
        Conic {
            center: self.center,
            a: self.x * self.radius,
            b: self.y * self.radius,
        }
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(self.start_angle, self.end_angle)
    }

    #[inline]
    fn is_full(&self) -> bool {
        false
    }

    #[inline]
    fn circle_radius(&self) -> Option<f64> {
        circular_frame3(self.x, self.y).then_some(self.radius)
    }
}

conic_evaluator!(Arc3D, Point3, Vector3, radius);

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::eval::CurveEvaluator;
    use std::f64::consts::FRAC_PI_2;

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn circle_parameter_origin() {
        // Normal +Z: the perpendicular is (z, 0, −x) = (1, 0, 0).
        let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
        assert_eq!(c.reference_vector(), Vector3::X);
        assert_eq!(c.point_at(0.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
        assert!(close(
            c.point_at(FRAC_PI_2).unwrap(),
            Point3::new(0.0, 2.0, 0.0)
        ));
        // Normal +X: (−y, x, 0) = (0, 1, 0).
        let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::X, 1.0).unwrap();
        assert_eq!(c.reference_vector(), Vector3::Y);
        assert!(close(
            c.point_at(FRAC_PI_2).unwrap(),
            Point3::new(0.0, 0.0, 1.0)
        ));
        // Normal +Y, radius 2: (−1, 0, 0).
        let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Y, 2.0).unwrap();
        assert_eq!(c.point_at(0.0).unwrap(), Point3::new(-2.0, 0.0, 0.0));
        // A zero normal is accepted (degenerate frame).
        let z = Circle3D::create_by_center(Point3::ORIGIN, Vector3::ZERO, 1.0).unwrap();
        assert_eq!(z.normal(), Vector3::ZERO);
        let inf =
            Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, f64::NEG_INFINITY).unwrap();
        assert_eq!(inf.radius(), f64::INFINITY);
    }

    #[test]
    fn circle_three_points() {
        let c = Circle3D::create_by_three_points(
            Point3::new(1.0, 0.0, 5.0),
            Point3::new(0.0, 1.0, 5.0),
            Point3::new(-1.0, 0.0, 5.0),
        )
        .unwrap();
        assert!(close(c.center(), Point3::new(0.0, 0.0, 5.0)));
        assert_eq!(c.normal(), Vector3::Z);
        assert!((c.radius() - 1.0).abs() < 1e-15);
        let z = Circle3D::create_by_three_points(Point3::ORIGIN, Point3::ORIGIN, Point3::ORIGIN)
            .unwrap();
        assert_eq!(
            (z.center(), z.radius(), z.normal()),
            (Point3::ORIGIN, 0.0, Vector3::Z)
        );
        let t = c.parameter_at_point(Point3::new(0.0, -3.0, 9.0)).unwrap();
        assert!((t - 1.5 * PI).abs() < 1e-15);
    }

    #[test]
    fn arc() {
        let a =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::Y, 1.0, 0.0, FRAC_PI_2)
                .unwrap();
        assert_eq!(a.start_point(), Point3::new(0.0, 1.0, 0.0));
        assert!(close(a.end_point(), Point3::new(-1.0, 0.0, 0.0)));
        // A reference vector off the plane is kept; the normal tilts to stay perpendicular.
        let r = Vector3::new(0.0, 1.0, 0.1);
        let p = Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, r, 1.0, 0.0, 1.0).unwrap();
        assert!((p.reference_vector() - r.normalized()).length() < 1e-15);
        assert!((p.normal() - Vector3::new(0.0, -0.1, 1.0).normalized()).length() < 1e-15);
        assert!(close(
            p.point_at(0.0).unwrap(),
            Point3::ORIGIN + r.normalized()
        ));
        // Equal angles give a zero sweep; zero and negative radii are accepted.
        let z =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 2.0, 2.0).unwrap();
        assert_eq!(z.sweep(), 0.0);
        assert!(
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 0.0, 0.0, 1.0).is_ok()
        );
        let neg = Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, -1.0, 0.0, 1.0)
            .unwrap();
        assert!(close(
            neg.point_at(0.0).unwrap(),
            Point3::new(-1.0, 0.0, 0.0)
        ));
        let mut b = a;
        b.set_axes(Vector3::ZERO, Vector3::X).unwrap();
        assert_eq!(b.normal(), Vector3::ZERO);
        let t = Arc3D::create_by_three_points(
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, -1.0, 0.0),
            Point3::new(-1.0, 0.0, 0.0),
        )
        .unwrap();
        assert_eq!(t.normal(), -Vector3::Z);
        assert_eq!(t.start_angle(), 0.0);
        assert!((t.end_angle() - PI).abs() < 1e-15);
        assert!(close(
            t.point_at(FRAC_PI_2).unwrap(),
            Point3::new(0.0, -1.0, 0.0)
        ));
        assert!(close(t.end_point(), Point3::new(-1.0, 0.0, 0.0)));
    }

    #[test]
    fn transforms_carry_the_frame() {
        let mut a =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.0, 1.0).unwrap();
        let before = a.point_at(0.5).unwrap();
        let mut m = Matrix4::IDENTITY;
        m.m[2][2] = -1.0; // mirror z
        m.m[0][3] = 3.0;
        a.transform_by(&m).unwrap();
        assert!(close(a.point_at(0.5).unwrap(), m.transform_point(before)));
        // Mirroring across the arc's own plane leaves the arc and its normal unchanged.
        assert_eq!(a.normal(), Vector3::Z);
        let rot = Matrix4::rotation(0.7, Vector3::new(1.0, 2.0, 3.0), Point3::new(1.0, 0.0, 0.0));
        let mut c = Circle3D::create_by_center(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(1.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let p = c.point_at(1.0).unwrap();
        c.transform_by(&rot).unwrap();
        assert!(close(c.point_at(1.0).unwrap(), rot.transform_point(p)));
        // A non-uniform scale gives the exact image: radius r·L, points mapped.
        let mut u = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap();
        let mut squash = Matrix4::IDENTITY;
        squash.m[0][0] = 2.0;
        u.transform_by(&squash).unwrap();
        assert_eq!(u.radius(), 2.0);
        assert!(close(
            u.point_at(FRAC_PI_2).unwrap(),
            Point3::new(0.0, 1.0, 0.0)
        ));
        assert!(close(
            u.point_at(0.3).unwrap(),
            Point3::new(2.0 * 0.3f64.cos(), 0.3f64.sin(), 0.0)
        ));
    }
}
