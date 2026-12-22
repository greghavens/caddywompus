//! 3×3 homogeneous matrix for 2D transforms.
//!
//! Conventions match [`Matrix4`](crate::Matrix4): column vectors (`p' = M · [p; 1]`),
//! row-major storage and arrays (`m[row][column]`), translation in cells `(0,2)` and `(1,2)`,
//! coordinate-system axes in columns 0 and 1, and [`Matrix3::transform_by`] composing as
//! `self = M · self`.

use std::ops::{Mul, MulAssign};

use crate::error::MathError;
use crate::matrix4::{is_singular_determinant, matrix_cells_equal};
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

    /// Creates a matrix from 9 row-major cells.
    ///
    /// # Errors
    /// `InvalidArgument("cells")` unless the slice has exactly 9 values.
    pub fn from_array(cells: &[f64]) -> Result<Self, MathError> {
        if cells.len() != 9 {
            return Err(MathError::InvalidArgument("cells"));
        }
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
        let prefix = cells.get(..9).ok_or(MathError::InvalidArgument("cells"))?;
        *self = Self::from_array(prefix)?;
        Ok(())
    }

    /// Cell at `(row, column)`, 0-based.
    ///
    /// # Errors
    /// [`MathError::IndexOutOfRange`] when either index exceeds 2.
    #[inline]
    pub fn get_cell(&self, row: usize, column: usize) -> Result<f64, MathError> {
        self.m
            .get(row)
            .and_then(|r| r.get(column))
            .copied()
            .ok_or(MathError::IndexOutOfRange { row, column })
    }

    /// Sets the cell at `(row, column)`, 0-based.
    ///
    /// # Errors
    /// [`MathError::IndexOutOfRange`] when either index exceeds 2.
    #[inline]
    pub fn set_cell(&mut self, row: usize, column: usize, value: f64) -> Result<(), MathError> {
        let cell = self
            .m
            .get_mut(row)
            .and_then(|r| r.get_mut(column))
            .ok_or(MathError::IndexOutOfRange { row, column })?;
        *cell = value;
        Ok(())
    }

    /// Determinant of the full 3×3 matrix.
    #[inline]
    #[must_use]
    pub fn determinant(&self) -> f64 {
        let a = &self.m;
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    }

    /// The inverse matrix.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when
    /// [`is_singular_determinant`] holds.
    #[must_use = "the inverse is returned, not applied in place"]
    pub fn inverse(&self) -> Result<Matrix3, MathError> {
        let a = &self.m;
        let c00 = a[1][1] * a[2][2] - a[1][2] * a[2][1];
        let c01 = a[1][2] * a[2][0] - a[1][0] * a[2][2];
        let c02 = a[1][0] * a[2][1] - a[1][1] * a[2][0];
        let det = a[0][0] * c00 + a[0][1] * c01 + a[0][2] * c02;
        if is_singular_determinant(det) {
            return Err(MathError::SingularMatrix);
        }
        let k = 1.0 / det;
        let m = [
            [
                c00 * k,
                (a[0][2] * a[2][1] - a[0][1] * a[2][2]) * k,
                (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * k,
            ],
            [
                c01 * k,
                (a[0][0] * a[2][2] - a[0][2] * a[2][0]) * k,
                (a[0][2] * a[1][0] - a[0][0] * a[1][2]) * k,
            ],
            [
                c02 * k,
                (a[0][1] * a[2][0] - a[0][0] * a[2][1]) * k,
                (a[0][0] * a[1][1] - a[0][1] * a[1][0]) * k,
            ],
        ];
        Ok(Matrix3 { m })
    }

    /// Inverts in place. On a singular matrix the matrix is left unchanged.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when the matrix is singular.
    pub fn invert(&mut self) -> Result<(), MathError> {
        *self = self.inverse()?;
        Ok(())
    }

    /// Composes in place: `self = matrix · self` (apply `self`, then `matrix`). cw-math's
    /// contract: the same order as the confirmed 3D order of
    /// [`Matrix4::transform_by`](crate::Matrix4::transform_by) (UNCERTAIN.md item 5).
    #[inline]
    pub fn transform_by(&mut self, matrix: &Matrix3) {
        *self = *matrix * *self;
    }

    /// Transforms a point (including translation); divides by `w` when the bottom row makes
    /// `w != 1`.
    #[inline]
    #[must_use]
    pub fn transform_point(&self, p: Point2) -> Point2 {
        let m = &self.m;
        let x = m[0][0] * p.x + m[0][1] * p.y + m[0][2];
        let y = m[1][0] * p.x + m[1][1] * p.y + m[1][2];
        let w = m[2][0] * p.x + m[2][1] * p.y + m[2][2];
        if w == 1.0 {
            Point2 { x, y }
        } else {
            Point2 { x: x / w, y: y / w }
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

    /// Matrix whose columns are the given axes (as given) and whose translation is `origin`.
    /// Non-orthogonal axes are accepted.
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

    /// The matrix mapping the "from" frame onto the "to" frame: `To · From⁻¹`.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when the "from" axes are linearly dependent.
    pub fn align_coordinate_systems(
        from_origin: Point2,
        from_x: Vector2,
        from_y: Vector2,
        to_origin: Point2,
        to_x: Vector2,
        to_y: Vector2,
    ) -> Result<Matrix3, MathError> {
        let from = Self::from_coordinate_system(from_origin, from_x, from_y);
        let to = Self::from_coordinate_system(to_origin, to_x, to_y);
        Ok(to * from.inverse()?)
    }

    /// In-place form of [`Matrix3::align_coordinate_systems`]; unchanged on error.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when the "from" axes are linearly dependent.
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

    /// Counter-clockwise rotation by `angle` (radians) about `origin`.
    #[inline]
    #[must_use]
    pub fn rotation(angle: f64, origin: Point2) -> Matrix3 {
        let (s, c) = angle.sin_cos();
        let mut r = Matrix3 {
            m: [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
        };
        let o = origin.as_vector();
        r.set_translation(o - r.transform_vector(o));
        r
    }

    /// Replaces the matrix with [`Matrix3::rotation`].
    #[inline]
    pub fn set_to_rotation(&mut self, angle: f64, origin: Point2) {
        *self = Self::rotation(angle, origin);
    }

    /// The rotation about the origin that turns the direction of `from` onto that of `to`.
    ///
    /// The angle is the unsigned [`Vector2::angle_to`] (in `[0, π]`), negated when
    /// `from × to < 0` (a clockwise turn). Zero vectors give an angle of 0 (identity). See
    /// [`rotate_to_angle_2d`].
    #[inline]
    #[must_use]
    pub fn rotate_to(from: Vector2, to: Vector2) -> Matrix3 {
        Self::rotation(rotate_to_angle_2d(from, to), Point2::ORIGIN)
    }

    /// Replaces the matrix with [`Matrix3::rotate_to`].
    #[inline]
    pub fn set_to_rotate_to(&mut self, from: Vector2, to: Vector2) {
        *self = Self::rotate_to(from, to);
    }

    /// Cell-wise equality under the global tolerance (see
    /// [`matrix_cells_equal`]).
    #[inline]
    #[must_use]
    pub fn is_equal_to(&self, other: &Matrix3) -> bool {
        self.is_equal_to_with(other, Tolerance::GLOBAL)
    }

    /// Cell-wise equality under `tol`.
    #[inline]
    #[must_use]
    pub fn is_equal_to_with(&self, other: &Matrix3, tol: Tolerance) -> bool {
        matrix_cells_equal(self.m.as_flattened(), other.m.as_flattened(), tol)
    }
}

/// Signed rotation angle used by [`Matrix3::rotate_to`]: the unsigned angle between the
/// vectors, negative when turning from `from` to `to` is clockwise.
///
/// Confirmed against Fusion (UNCERTAIN.md item 11): clockwise turns return negative angles in
/// both — the same convention; cw-math's implementation takes the vector angle in [0, π] and
/// negates it when cross(from, to) < 0. Divergence: Fusion throws on zero-length from/to;
/// cw-math returns the identity. This function is the single place that decides the sign.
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
    use std::f64::consts::FRAC_PI_2;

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
        assert_eq!(
            Matrix3::from_array(&[1.0; 10]),
            Err(MathError::InvalidArgument("cells"))
        );
        assert_eq!(
            t.get_cell(3, 0),
            Err(MathError::IndexOutOfRange { row: 3, column: 0 })
        );
    }

    #[test]
    fn rotation_ccw_about_point() {
        let r = Matrix3::rotation(FRAC_PI_2, Point2::new(1.0, 1.0));
        let p = r.transform_point(Point2::new(2.0, 1.0));
        assert!(p.is_equal_to(Point2::new(1.0, 2.0)));
    }

    #[test]
    fn rotate_to_signs() {
        let ccw = Matrix3::rotate_to(Vector2::X, Vector2::Y * 3.0);
        assert!(ccw.transform_vector(Vector2::X).is_equal_to(Vector2::Y));
        let cw = Matrix3::rotate_to(Vector2::X, -Vector2::Y);
        assert!(cw.transform_vector(Vector2::X).is_equal_to(-Vector2::Y));
        assert_eq!(
            Matrix3::rotate_to(Vector2::ZERO, Vector2::X),
            Matrix3::IDENTITY
        );
    }

    #[test]
    fn inverse_and_singular() {
        let m = Matrix3::rotation(0.7, Point2::new(3.0, -2.0))
            * Matrix3::from_translation(Vector2::new(1.0, 2.0));
        let i = m.inverse().unwrap();
        assert!((m * i).is_equal_to_with(&Matrix3::IDENTITY, Tolerance::new(1e-10, 1e-14)));
        let s = Matrix3::from_rows([[1.0, 2.0, 0.0], [2.0, 4.0, 0.0], [0.0, 0.0, 1.0]]);
        let mut s2 = s;
        assert_eq!(s2.invert(), Err(MathError::SingularMatrix));
        assert_eq!(s2, s);
        assert_eq!(s.determinant(), 0.0);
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
}
