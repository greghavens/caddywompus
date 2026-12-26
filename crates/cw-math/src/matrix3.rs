//! 3×3 homogeneous matrix for 2D transforms.
//!
//! Conventions match [`Matrix4`](crate::Matrix4): column vectors (`p' = M · [p; 1]`),
//! row-major storage and arrays (`m[row][column]`), translation in cells `(0,2)` and `(1,2)`,
//! coordinate-system axes in columns 0 and 1 with the origin in column 2, and
//! [`Matrix3::transform_by`] composing as `self = M · self`. The array export lists row 0
//! first, so the translation is at array indices 2 and 5. Every formula is evaluated exactly in
//! the order written.

use std::ops::{Mul, MulAssign};

use crate::error::MathError;
use crate::point::Point2;
use crate::tolerance::Tolerance;
use crate::vector::Vector2;

/// A 3×3 homogeneous transform for 2D geometry (see the module docs for conventions).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix3 {
    /// Cells, `m[row][column]`.
    pub m: [[f64; 3]; 3],
}

impl Default for Matrix3 {
    /// The identity.
    #[inline]
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Matrix3 {
    /// The identity matrix.
    pub const IDENTITY: Matrix3 = Matrix3 {
        m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    };

    /// Creates a matrix from rows.
    #[inline]
    #[must_use]
    pub const fn from_rows(m: [[f64; 3]; 3]) -> Self {
        Self { m }
    }

    /// Resets to the identity.
    #[inline]
    pub fn set_to_identity(&mut self) {
        *self = Self::IDENTITY;
    }

    /// Pure translation.
    #[inline]
    #[must_use]
    pub fn from_translation(t: Vector2) -> Self {
        let mut r = Self::IDENTITY;
        r.set_translation(t);
        r
    }

    /// The 9 cells, row-major.
    #[inline]
    #[must_use]
    pub fn as_array(&self) -> [f64; 9] {
        let mut out = [0.0; 9];
        for (r, row) in self.m.iter().enumerate() {
            out[r * 3..r * 3 + 3].copy_from_slice(row);
        }
        out
    }

    /// Creates a matrix from the first 9 row-major cells of the slice; any further values are
    /// ignored.
    ///
    /// # Errors
    /// `InvalidArgument("cells")` when the slice has fewer than 9 values.
    pub fn from_array(cells: &[f64]) -> Result<Self, MathError> {
        let cells = cells.get(..9).ok_or(MathError::InvalidArgument("cells"))?;
        let mut m = [[0.0; 3]; 3];
        for (r, row) in m.iter_mut().enumerate() {
            row.copy_from_slice(&cells[r * 3..r * 3 + 3]);
        }
        Ok(Self { m })
    }

    /// Replaces all cells from the first 9 row-major values; any further values are ignored.
    /// Unchanged on error.
    ///
    /// # Errors
    /// `InvalidArgument("cells")` when the slice has fewer than 9 values.
    pub fn set_with_array(&mut self, cells: &[f64]) -> Result<(), MathError> {
        *self = Self::from_array(cells)?;
        Ok(())
    }

    /// Flat row-major offset `row · 3 + column` when it addresses a cell of the matrix.
    #[inline]
    fn flat_offset(row: usize, column: usize) -> Result<usize, MathError> {
        row.checked_mul(3)
            .and_then(|r| r.checked_add(column))
            .filter(|&flat| flat < 9)
            .ok_or(MathError::IndexOutOfRange { row, column })
    }

    /// Cell at the flat row-major offset `row · 3 + column`. A column past 2 continues into
    /// the following rows (`(0, 3)` is `m[1][0]`), as long as the offset stays inside the 9
    /// cells.
    ///
    /// # Errors
    /// [`MathError::IndexOutOfRange`] when the offset is 9 or more.
    #[inline]
    pub fn get_cell(&self, row: usize, column: usize) -> Result<f64, MathError> {
        let flat = Self::flat_offset(row, column)?;
        Ok(self.m[flat / 3][flat % 3])
    }

    /// Sets the cell at the flat row-major offset `row · 3 + column` (see
    /// [`get_cell`](Self::get_cell)).
    ///
    /// # Errors
    /// [`MathError::IndexOutOfRange`] when the offset is 9 or more; the matrix is unchanged.
    #[inline]
    pub fn set_cell(&mut self, row: usize, column: usize, value: f64) -> Result<(), MathError> {
        let flat = Self::flat_offset(row, column)?;
        self.m[flat / 3][flat % 3] = value;
        Ok(())
    }

    /// Determinant of the upper-left 2×2 block, `m11·m00 − m10·m01`. The translation column
    /// and the bottom row do not take part.
    #[inline]
    #[must_use]
    pub fn determinant(&self) -> f64 {
        let a = &self.m;
        a[1][1] * a[0][0] - a[1][0] * a[0][1]
    }

    /// The inverse matrix: the full 3×3 cofactor inverse with `r = 1 / det`. It never fails:
    /// a singular matrix gives infinite or NaN cells.
    #[must_use = "the inverse is returned, not applied in place"]
    pub fn inverse(&self) -> Matrix3 {
        let [[m00, m01, m02], [m10, m11, m12], [m20, m21, m22]] = self.m;
        let a = m11 * m22 - m12 * m21;
        let b = m10 * m22 - m20 * m12;
        let c = m10 * m21 - m20 * m11;
        let r = 1.0 / ((a * m00 - b * m01) + c * m02);
        Matrix3 {
            m: [
                [
                    r * a,
                    (-(m01 * m22 - m02 * m21)) * r,
                    (m01 * m12 - m02 * m11) * r,
                ],
                [
                    (-b) * r,
                    (m00 * m22 - m02 * m20) * r,
                    (-(m00 * m12 - m02 * m10)) * r,
                ],
                [
                    r * c,
                    (-(m00 * m21 - m01 * m20)) * r,
                    (m00 * m11 - m01 * m10) * r,
                ],
            ],
        }
    }

    /// Inverts in place (see [`inverse`](Self::inverse)). It never fails.
    #[inline]
    pub fn invert(&mut self) {
        *self = self.inverse();
    }

    /// Composes in place: `self = matrix · self` (apply `self`, then `matrix`). The whole
    /// matrix takes part, bottom row included.
    #[inline]
    pub fn transform_by(&mut self, matrix: &Matrix3) {
        *self = *matrix * *self;
    }

    /// Transforms a point (including translation): `w = (x·m20 + y·m21) + m22`, `r = 1 / w`,
    /// and each coordinate is `((x·mi0 + y·mi1) + mi2) · r`. There is no guard for `w = 0`.
    #[inline]
    #[must_use]
    pub fn transform_point(&self, p: Point2) -> Point2 {
        let m = &self.m;
        let w = m[2][0] * p.x + m[2][1] * p.y + m[2][2];
        let r = 1.0 / w;
        Point2 {
            x: (m[0][0] * p.x + m[0][1] * p.y + m[0][2]) * r,
            y: (m[1][0] * p.x + m[1][1] * p.y + m[1][2]) * r,
        }
    }

    /// Transforms a vector by the linear (upper-left 2×2) part only.
    #[inline]
    #[must_use]
    pub fn transform_vector(&self, v: Vector2) -> Vector2 {
        let m = &self.m;
        Vector2 {
            x: m[0][0] * v.x + m[0][1] * v.y,
            y: m[1][0] * v.x + m[1][1] * v.y,
        }
    }

    /// Transforms `src` into `dst` element by element, without allocating.
    ///
    /// # Panics
    /// When `src` and `dst` have different lengths.
    #[inline]
    pub fn transform_points(&self, src: &[Point2], dst: &mut [Point2]) {
        assert_eq!(
            src.len(),
            dst.len(),
            "transform_points: slice lengths differ"
        );
        for (d, s) in dst.iter_mut().zip(src) {
            *d = self.transform_point(*s);
        }
    }

    /// Transforms every point of `points` in place.
    #[inline]
    pub fn transform_points_in_place(&self, points: &mut [Point2]) {
        for p in points {
            *p = self.transform_point(*p);
        }
    }

    /// The translation part (cells `(0,2)`, `(1,2)`).
    #[inline]
    #[must_use]
    pub fn translation(&self) -> Vector2 {
        Vector2 {
            x: self.m[0][2],
            y: self.m[1][2],
        }
    }

    /// Replaces the translation part.
    #[inline]
    pub fn set_translation(&mut self, t: Vector2) {
        self.m[0][2] = t.x;
        self.m[1][2] = t.y;
    }

    /// Matrix whose columns are the given axes (as given: zero, parallel and non-unit axes are
    /// all stored) and whose translation is `origin`.
    #[inline]
    #[must_use]
    pub fn from_coordinate_system(origin: Point2, x: Vector2, y: Vector2) -> Self {
        Self {
            m: [[x.x, y.x, origin.x], [x.y, y.y, origin.y], [0.0, 0.0, 1.0]],
        }
    }

    /// Replaces the matrix with [`Matrix3::from_coordinate_system`].
    #[inline]
    pub fn set_with_coordinate_system(&mut self, origin: Point2, x: Vector2, y: Vector2) {
        *self = Self::from_coordinate_system(origin, x, y);
    }

    /// The origin (translation) and the x and y axes (columns 0 and 1), as stored.
    #[inline]
    #[must_use]
    pub fn get_as_coordinate_system(&self) -> (Point2, Vector2, Vector2) {
        let m = &self.m;
        (
            Point2 {
                x: m[0][2],
                y: m[1][2],
            },
            Vector2 {
                x: m[0][0],
                y: m[1][0],
            },
            Vector2 {
                x: m[0][1],
                y: m[1][1],
            },
        )
    }

    /// The matrix mapping the "from" frame onto the "to" frame: `To · From⁻¹`, with the inverse
    /// of [`Matrix3::inverse`]. The axes are used as given; a parallel but non-zero "from"
    /// pair is accepted and gives infinite or NaN cells.
    ///
    /// # Errors
    /// `InvalidArgument` naming the first zero-length axis (squared length at most `1e-24`),
    /// checked in the order `from_x`, `from_y`, `to_x`, `to_y`.
    pub fn align_coordinate_systems(
        from_origin: Point2,
        from_x: Vector2,
        from_y: Vector2,
        to_origin: Point2,
        to_x: Vector2,
        to_y: Vector2,
    ) -> Result<Matrix3, MathError> {
        for (axis, name) in [
            (from_x, "from_x"),
            (from_y, "from_y"),
            (to_x, "to_x"),
            (to_y, "to_y"),
        ] {
            if axis.is_zero_length() {
                return Err(MathError::InvalidArgument(name));
            }
        }
        let from = Self::from_coordinate_system(from_origin, from_x, from_y);
        let to = Self::from_coordinate_system(to_origin, to_x, to_y);
        Ok(to * from.inverse())
    }

    /// In-place form of [`Matrix3::align_coordinate_systems`]; unchanged on error.
    ///
    /// # Errors
    /// As [`Matrix3::align_coordinate_systems`].
    pub fn set_to_align_coordinate_systems(
        &mut self,
        from_origin: Point2,
        from_x: Vector2,
        from_y: Vector2,
        to_origin: Point2,
        to_x: Vector2,
        to_y: Vector2,
    ) -> Result<(), MathError> {
        *self = Self::align_coordinate_systems(from_origin, from_x, from_y, to_origin, to_x, to_y)?;
        Ok(())
    }

    /// Counter-clockwise rotation by `angle` (radians) about `origin`: with `c = cos(angle)`
    /// and `s = sin(angle)` the linear part is `[[c, −s], [s, c]]` and the translation is
    /// `(((−c)·ox + s·oy) + ox, ((−s)·ox + (−c)·oy) + oy)`.
    #[inline]
    #[must_use]
    pub fn rotation(angle: f64, origin: Point2) -> Matrix3 {
        let (s, c) = angle.sin_cos();
        let (ox, oy) = (origin.x, origin.y);
        Matrix3 {
            m: [
                [c, -s, (-c * ox + s * oy) + ox],
                [s, c, (-s * ox + -c * oy) + oy],
                [0.0, 0.0, 1.0],
            ],
        }
    }

    /// Replaces the matrix with [`Matrix3::rotation`].
    #[inline]
    pub fn set_to_rotation(&mut self, angle: f64, origin: Point2) {
        *self = Self::rotation(angle, origin);
    }

    /// The rotation about the origin that turns the direction of `from` onto that of `to`, by
    /// the angle of [`rotate_to_angle_2d`].
    ///
    /// # Errors
    /// `InvalidArgument("from")` when `from` is zero-length (squared length at most `1e-24`),
    /// otherwise `InvalidArgument("to")` when `to` is. A NaN component is not an error: the
    /// angle is then 0 and the result the identity.
    pub fn rotate_to(from: Vector2, to: Vector2) -> Result<Matrix3, MathError> {
        if from.is_zero_length() {
            return Err(MathError::InvalidArgument("from"));
        }
        if to.is_zero_length() {
            return Err(MathError::InvalidArgument("to"));
        }
        Ok(Self::rotation(rotate_to_angle_2d(from, to), Point2::ORIGIN))
    }

    /// In-place form of [`Matrix3::rotate_to`]; unchanged on error.
    ///
    /// # Errors
    /// As [`Matrix3::rotate_to`].
    pub fn set_to_rotate_to(&mut self, from: Vector2, to: Vector2) -> Result<(), MathError> {
        *self = Self::rotate_to(from, to)?;
        Ok(())
    }

    /// Equality under the global tolerance (see [`is_equal_to_with`](Self::is_equal_to_with)).
    #[inline]
    #[must_use]
    pub fn is_equal_to(&self, other: &Matrix3) -> bool {
        self.is_equal_to_with(other, Tolerance::GLOBAL)
    }

    /// Column-by-column equality: for each column `c` in turn, with `dᵢ = self[i][c] −
    /// other[i][c]` for rows 0 and 1, the column passes when `d0² + d1² <=
    /// tol.equal_vector²`. The bottom row is never compared.
    #[inline]
    #[must_use]
    pub fn is_equal_to_with(&self, other: &Matrix3, tol: Tolerance) -> bool {
        let limit = tol.equal_vector * tol.equal_vector;
        (0..3).all(|c| {
            let d0 = self.m[0][c] - other.m[0][c];
            let d1 = self.m[1][c] - other.m[1][c];
            d0 * d0 + d1 * d1 <= limit
        })
    }
}

/// Signed rotation angle used by [`Matrix3::rotate_to`]: the unsigned
/// [`Vector2::angle_to`] (in `[0, π]`), multiplied by `−1` when `from × to < 0` (a clockwise
/// turn). A cross product of exactly 0 (parallel or anti-parallel) keeps `0` or `π`. Zero
/// vectors give an angle of 0; this function itself never fails.
#[inline]
#[must_use]
pub fn rotate_to_angle_2d(from: Vector2, to: Vector2) -> f64 {
    let angle = from.angle_to(to);
    if from.cross(to) < 0.0 { -angle } else { angle }
}

impl Mul for Matrix3 {
    type Output = Matrix3;
    /// Matrix product `self · rhs` (applies `rhs` first, then `self`).
    #[inline]
    fn mul(self, rhs: Matrix3) -> Matrix3 {
        let a = &self.m;
        let b = &rhs.m;
        let mut m = [[0.0; 3]; 3];
        for (r, row) in m.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                *cell = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
            }
        }
        Matrix3 { m }
    }
}

impl MulAssign for Matrix3 {
    /// `self = self · rhs`.
    #[inline]
    fn mul_assign(&mut self, rhs: Matrix3) {
        *self = *self * rhs;
    }
}

impl Mul<Point2> for Matrix3 {
    type Output = Point2;
    #[inline]
    fn mul(self, p: Point2) -> Point2 {
        self.transform_point(p)
    }
}

impl Mul<Vector2> for Matrix3 {
    type Output = Vector2;
    #[inline]
    fn mul(self, v: Vector2) -> Vector2 {
        self.transform_vector(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn counting() -> Matrix3 {
        let cells: Vec<f64> = (0..9).map(f64::from).collect();
        Matrix3::from_array(&cells).unwrap()
    }

    #[test]
    fn layout() {
        let t = Matrix3::from_translation(Vector2::new(5.0, 6.0));
        assert_eq!(t.as_array(), [1.0, 0.0, 5.0, 0.0, 1.0, 6.0, 0.0, 0.0, 1.0]);
        assert_eq!(
            t.transform_point(Point2::new(1.0, 1.0)),
            Point2::new(6.0, 7.0)
        );
        assert_eq!(
            t.transform_vector(Vector2::new(1.0, 1.0)),
            Vector2::new(1.0, 1.0)
        );
        assert_eq!(Matrix3::from_array(&t.as_array()), Ok(t));
        let mut ten = [1.0; 10];
        ten[9] = 7.0;
        assert_eq!(
            Matrix3::from_array(&ten),
            Ok(Matrix3::from_rows([[1.0; 3]; 3]))
        );
        assert_eq!(
            Matrix3::from_array(&[1.0; 8]),
            Err(MathError::InvalidArgument("cells"))
        );
        let c = Matrix3::from_array(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 0.0, 0.0, 1.0]).unwrap();
        assert_eq!(
            c.get_as_coordinate_system(),
            (
                Point2::new(3.0, 6.0),
                Vector2::new(1.0, 4.0),
                Vector2::new(2.0, 5.0)
            )
        );
    }

    #[test]
    fn cells_use_the_flat_offset() {
        let m = counting();
        assert_eq!(m.get_cell(0, 3), Ok(3.0));
        assert_eq!(m.get_cell(1, 5), Ok(8.0));
        assert_eq!(
            m.get_cell(3, 0),
            Err(MathError::IndexOutOfRange { row: 3, column: 0 })
        );
        let mut s = Matrix3::IDENTITY;
        assert_eq!(s.set_cell(0, 4, 9.0), Ok(()));
        assert_eq!(s.m[1][1], 9.0);
        assert!(s.set_cell(2, 3, 1.0).is_err());
    }

    #[test]
    fn rotation_ccw_about_point() {
        let r = Matrix3::rotation(FRAC_PI_2, Point2::new(1.0, 1.0));
        let p = r.transform_point(Point2::new(2.0, 1.0));
        assert!(p.is_equal_to(Point2::new(1.0, 2.0)));
    }

    #[test]
    fn rotate_to_signs_and_checks() {
        let ccw = Matrix3::rotate_to(Vector2::X, Vector2::Y * 3.0).unwrap();
        assert!(ccw.transform_vector(Vector2::X).is_equal_to(Vector2::Y));
        let cw = Matrix3::rotate_to(Vector2::X, -Vector2::Y).unwrap();
        assert!(cw.transform_vector(Vector2::X).is_equal_to(-Vector2::Y));
        assert_eq!(rotate_to_angle_2d(Vector2::X, -Vector2::Y), -FRAC_PI_2);
        assert_eq!(cw, Matrix3::rotation(-FRAC_PI_2, Point2::ORIGIN));
        // Anti-parallel keeps +π.
        let half = Matrix3::rotate_to(Vector2::X, -Vector2::X).unwrap();
        assert_eq!(half.m[0][0], -1.0);
        assert_eq!(half.m[1][0], PI.sin());
        assert_eq!(
            Matrix3::rotate_to(Vector2::ZERO, Vector2::X),
            Err(MathError::InvalidArgument("from"))
        );
        assert_eq!(
            Matrix3::rotate_to(Vector2::X, Vector2::ZERO),
            Err(MathError::InvalidArgument("to"))
        );
        assert_eq!(
            Matrix3::rotate_to(Vector2::ZERO, Vector2::ZERO),
            Err(MathError::InvalidArgument("from"))
        );
        assert_eq!(
            Matrix3::rotate_to(Vector2::new(1e-13, 0.0), Vector2::X),
            Err(MathError::InvalidArgument("from"))
        );
        assert_eq!(
            Matrix3::rotate_to(Vector2::new(f64::NAN, 0.0), Vector2::X),
            Ok(Matrix3::IDENTITY)
        );
        let mut m = Matrix3::from_translation(Vector2::X);
        let before = m;
        assert!(m.set_to_rotate_to(Vector2::ZERO, Vector2::X).is_err());
        assert_eq!(m, before);
    }

    #[test]
    fn inverse_never_fails() {
        let m = Matrix3::rotation(0.7, Point2::new(3.0, -2.0))
            * Matrix3::from_translation(Vector2::new(1.0, 2.0));
        let i = m.inverse();
        assert!((m * i).is_equal_to_with(&Matrix3::IDENTITY, Tolerance::new(1e-10, 1e-14)));
        let mut z = Matrix3::from_rows([[0.0; 3]; 3]);
        z.invert();
        assert!(z.m.as_flattened().iter().all(|c| c.is_nan()));
        let s = Matrix3::from_rows([[1.0, 2.0, 0.0], [2.0, 4.0, 0.0], [0.0, 0.0, 1.0]]);
        assert_eq!(s.determinant(), 0.0);
        let mut d = Matrix3::IDENTITY;
        d.m[2][2] = 7.0;
        d.m[0][2] = 3.0;
        assert_eq!(d.determinant(), 1.0);
    }

    #[test]
    fn coordinate_systems_and_align() {
        let o = Point2::new(2.0, 3.0);
        let m = Matrix3::from_coordinate_system(o, Vector2::Y, -Vector2::X);
        assert_eq!(m.get_as_coordinate_system(), (o, Vector2::Y, -Vector2::X));
        let a = Matrix3::align_coordinate_systems(
            o,
            Vector2::X,
            Vector2::Y,
            Point2::ORIGIN,
            Vector2::Y,
            -Vector2::X,
        )
        .unwrap();
        assert!(a.transform_point(o).is_equal_to(Point2::ORIGIN));
        assert!(a.transform_vector(Vector2::X).is_equal_to(Vector2::Y));
        let parallel = Matrix3::align_coordinate_systems(
            o,
            Vector2::X,
            Vector2::X * 2.0,
            o,
            Vector2::X,
            Vector2::Y,
        )
        .unwrap();
        assert!(parallel.m[0].iter().any(|c| !c.is_finite()));
        assert_eq!(
            Matrix3::align_coordinate_systems(
                o,
                Vector2::X,
                Vector2::ZERO,
                o,
                Vector2::ZERO,
                Vector2::Y
            ),
            Err(MathError::InvalidArgument("from_y"))
        );
        assert_eq!(
            Matrix3::align_coordinate_systems(
                o,
                Vector2::X,
                Vector2::Y,
                o,
                Vector2::X,
                Vector2::ZERO
            ),
            Err(MathError::InvalidArgument("to_y"))
        );
    }

    #[test]
    fn transform_by_order() {
        let mut m = Matrix3::from_translation(Vector2::X);
        m.transform_by(&Matrix3::rotation(FRAC_PI_2, Point2::ORIGIN));
        assert!(
            m.transform_point(Point2::ORIGIN)
                .is_equal_to(Point2::new(0.0, 1.0))
        );
    }

    #[test]
    fn equality_by_columns_and_projective_points() {
        let mut a = Matrix3::IDENTITY;
        a.m[2][0] = 1.0;
        assert!(a.is_equal_to(&Matrix3::IDENTITY));
        let mut b = Matrix3::IDENTITY;
        b.m[0][2] = 0.9e-12;
        b.m[1][2] = 0.9e-12;
        assert!(!b.is_equal_to(&Matrix3::IDENTITY));
        let mut p = Matrix3::IDENTITY;
        p.m[2][2] = 3.0;
        assert_eq!(
            p.transform_point(Point2::new(5.0, 7.0)),
            Point2::new(1.6666666666666665, 2.333333333333333)
        );
    }
}
