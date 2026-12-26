//! 4×4 homogeneous matrix for 3D transforms.
//!
//! Conventions (shared with [`Matrix3`](crate::Matrix3)):
//!
//! - **Column vectors**: a point transforms as `p' = M · [p; 1]`, a vector as `v' = L · v`
//!   where `L` is the upper-left 3×3 block. The translation is in cells `(0,3)`, `(1,3)`,
//!   `(2,3)`.
//! - **Storage and arrays are row-major**: `m[row][column]`, and [`Matrix4::as_array`] lists
//!   row 0 first, so the translation is at array indices 3, 7 and 11.
//! - **Coordinate systems**: columns 0, 1, 2 hold the x, y, z axes and column 3 the origin.
//! - **Composition**: [`Matrix4::transform_by`] makes `self = M · self` ("apply `self`, then
//!   `M`"). Every product cell is summed left to right:
//!   `((a[r][0]·b[0][c] + a[r][1]·b[1][c]) + a[r][2]·b[2][c]) + a[r][3]·b[3][c]`.
//! - **Arithmetic order**: every formula below is evaluated exactly in the order written, so
//!   results are reproducible to the last bit.

use std::ops::{Mul, MulAssign};

use crate::error::MathError;
use crate::point::Point3;
use crate::tolerance::Tolerance;
use crate::vector::Vector3;

/// Distance from `(0, 0, 0, 1)` within which every bottom-row cell must lie for
/// [`Matrix4::inverse`] to treat the matrix as affine.
pub const AFFINE_BOTTOM_ROW_TOLERANCE: f64 = 1e-10;

/// Magnitude at or below which [`Matrix4::inverse`]'s Gauss–Jordan elimination leaves a row
/// unchanged instead of eliminating its entry in the pivot column.
pub const ELIMINATION_SKIP_TOLERANCE: f64 = 1e-10;

/// A 4×4 homogeneous transform for 3D geometry (see the module docs for conventions).
#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix4 {
    /// Cells, `m[row][column]`.
    pub m: [[f64; 4]; 4],
}

impl Default for Matrix4 {
    /// The identity.
    #[inline]
    fn default() -> Self {
        Self::IDENTITY
    }
}

/// The rotation block of the unit quaternion `(w, x, y, z)`, with zero translation.
#[inline]
fn quaternion_matrix(w: f64, x: f64, y: f64, z: f64) -> Matrix4 {
    let z2 = z + z;
    let y2 = y + y;
    let xw2 = (x + x) * w;
    let xx2 = (x + x) * x;
    Matrix4 {
        m: [
            [
                1.0 - (z2 * z + y2 * y),
                y2 * x - w * z2,
                z2 * x + w * y2,
                0.0,
            ],
            [w * z2 + y2 * x, 1.0 - (z2 * z + xx2), z2 * y - xw2, 0.0],
            [z2 * x - w * y2, z2 * y + xw2, 1.0 - (y2 * y + xx2), 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    }
}

impl Matrix4 {
    /// The identity matrix.
    pub const IDENTITY: Matrix4 = Matrix4 {
        m: [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
    };

    /// Creates a matrix from rows.
    #[inline]
    #[must_use]
    pub const fn from_rows(m: [[f64; 4]; 4]) -> Self {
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
    pub fn from_translation(t: Vector3) -> Self {
        let mut r = Self::IDENTITY;
        r.set_translation(t);
        r
    }

    /// The 16 cells, row-major.
    #[inline]
    #[must_use]
    pub fn as_array(&self) -> [f64; 16] {
        let mut out = [0.0; 16];
        for (r, row) in self.m.iter().enumerate() {
            out[r * 4..r * 4 + 4].copy_from_slice(row);
        }
        out
    }

    /// Creates a matrix from the first 16 row-major cells of the slice; any further values are
    /// ignored.
    ///
    /// # Errors
    /// `InvalidArgument("cells")` when the slice has fewer than 16 values.
    pub fn from_array(cells: &[f64]) -> Result<Self, MathError> {
        let cells = cells.get(..16).ok_or(MathError::InvalidArgument("cells"))?;
        let mut m = [[0.0; 4]; 4];
        for (r, row) in m.iter_mut().enumerate() {
            row.copy_from_slice(&cells[r * 4..r * 4 + 4]);
        }
        Ok(Self { m })
    }

    /// Replaces all cells from the first 16 row-major values; any further values are ignored.
    /// Unchanged on error.
    ///
    /// # Errors
    /// `InvalidArgument("cells")` when the slice has fewer than 16 values.
    pub fn set_with_array(&mut self, cells: &[f64]) -> Result<(), MathError> {
        *self = Self::from_array(cells)?;
        Ok(())
    }

    /// Flat row-major offset `row · 4 + column` when it addresses a cell of the matrix.
    #[inline]
    fn flat_offset(row: usize, column: usize) -> Result<usize, MathError> {
        row.checked_mul(4)
            .and_then(|r| r.checked_add(column))
            .filter(|&flat| flat < 16)
            .ok_or(MathError::IndexOutOfRange { row, column })
    }

    /// Cell at the flat row-major offset `row · 4 + column`. A column past 3 continues into
    /// the following rows (`(0, 4)` is `m[1][0]`), as long as the offset stays inside the 16
    /// cells.
    ///
    /// # Errors
    /// [`MathError::IndexOutOfRange`] when the offset is 16 or more.
    #[inline]
    pub fn get_cell(&self, row: usize, column: usize) -> Result<f64, MathError> {
        let flat = Self::flat_offset(row, column)?;
        Ok(self.m[flat / 4][flat % 4])
    }

    /// Sets the cell at the flat row-major offset `row · 4 + column` (see
    /// [`get_cell`](Self::get_cell)).
    ///
    /// # Errors
    /// [`MathError::IndexOutOfRange`] when the offset is 16 or more; the matrix is unchanged.
    #[inline]
    pub fn set_cell(&mut self, row: usize, column: usize, value: f64) -> Result<(), MathError> {
        let flat = Self::flat_offset(row, column)?;
        self.m[flat / 4][flat % 4] = value;
        Ok(())
    }

    /// Determinant of the upper-left 3×3 block,
    /// `((m11·m22 − m12·m21)·m00 − (m01·m22 − m02·m21)·m10) + (m01·m12 − m02·m11)·m20`. The
    /// translation column and the bottom row do not take part.
    #[inline]
    #[must_use]
    pub fn determinant(&self) -> f64 {
        let a = &self.m;
        ((a[1][1] * a[2][2] - a[1][2] * a[2][1]) * a[0][0]
            - (a[0][1] * a[2][2] - a[0][2] * a[2][1]) * a[1][0])
            + (a[0][1] * a[1][2] - a[0][2] * a[1][1]) * a[2][0]
    }

    /// True when every bottom-row cell lies within [`AFFINE_BOTTOM_ROW_TOLERANCE`] of
    /// `(0, 0, 0, 1)` (a NaN cell makes it false).
    #[inline]
    fn has_affine_bottom_row(&self) -> bool {
        let b = &self.m[3];
        b[0].abs() <= AFFINE_BOTTOM_ROW_TOLERANCE
            && b[1].abs() <= AFFINE_BOTTOM_ROW_TOLERANCE
            && b[2].abs() <= AFFINE_BOTTOM_ROW_TOLERANCE
            && (1.0 - b[3]).abs() <= AFFINE_BOTTOM_ROW_TOLERANCE
    }

    /// The inverse matrix. It never fails: a singular matrix gives infinite or NaN cells.
    ///
    /// - **Affine** (every bottom-row cell within `1e-10` of `0 0 0 1`; the bottom row is then
    ///   treated as exactly `0 0 0 1`): the 3×3 block is inverted with its cofactors and the
    ///   reciprocal `r = 1 / det` of the block, the translation is `−L⁻¹·t`, and the result's
    ///   bottom row is exactly `0 0 0 1`.
    /// - **Otherwise**: Gauss–Jordan elimination with partial pivoting (a strictly larger
    ///   magnitude, or a NaN, takes the pivot), scaling the pivot row by `1 / pivot`; rows whose
    ///   entry in the pivot column is at most [`ELIMINATION_SKIP_TOLERANCE`] in magnitude are
    ///   not eliminated.
    #[must_use = "the inverse is returned, not applied in place"]
    pub fn inverse(&self) -> Matrix4 {
        if self.has_affine_bottom_row() {
            self.affine_inverse()
        } else {
            self.gauss_jordan_inverse()
        }
    }

    fn affine_inverse(&self) -> Matrix4 {
        let [
            [m00, m01, m02, m03],
            [m10, m11, m12, m13],
            [m20, m21, m22, m23],
            _,
        ] = self.m;
        let a = m11 * m22 - m21 * m12;
        let b = m01 * m22 - m21 * m02;
        let c = m01 * m12 - m11 * m02;
        let d = m10 * m22 - m20 * m12;
        let e = m00 * m22 - m20 * m02;
        let f = m00 * m12 - m10 * m02;
        let g = m10 * m21 - m11 * m20;
        let h = m00 * m21 - m20 * m01;
        let k = m00 * m11 - m10 * m01;
        let r = 1.0 / ((a * m00 - b * m10) + c * m20);
        Matrix4 {
            m: [
                [r * a, (-b) * r, r * c, ((b * m13 - a * m03) - c * m23) * r],
                [
                    (-d) * r,
                    r * e,
                    (-f) * r,
                    ((d * m03 - e * m13) + f * m23) * r,
                ],
                [r * g, (-h) * r, r * k, ((h * m13 - g * m03) - k * m23) * r],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    // Index loops keep the elimination in the textbook order; the pivot test is negated so
    // that a NaN magnitude takes the pivot.
    #[allow(clippy::needless_range_loop, clippy::neg_cmp_op_on_partial_ord)]
    fn gauss_jordan_inverse(&self) -> Matrix4 {
        let mut a = self.m;
        let mut r = Self::IDENTITY.m;
        for k in 0..4 {
            let mut p = k;
            for i in k + 1..4 {
                // A strictly larger magnitude takes the pivot, and so does a NaN.
                if !(a[i][k].abs() <= a[p][k].abs()) {
                    p = i;
                }
            }
            if p != k {
                a.swap(k, p);
                r.swap(k, p);
            }
            let d = 1.0 / a[k][k];
            for j in k + 1..4 {
                a[k][j] *= d;
            }
            for j in 0..4 {
                r[k][j] *= d;
            }
            for i in 0..4 {
                if i == k {
                    continue;
                }
                let f = a[i][k];
                if f.abs() > ELIMINATION_SKIP_TOLERANCE {
                    for j in k + 1..4 {
                        a[i][j] -= a[k][j] * f;
                    }
                    for j in 0..4 {
                        r[i][j] -= f * r[k][j];
                    }
                }
            }
        }
        Matrix4 { m: r }
    }

    /// Inverts in place (see [`inverse`](Self::inverse)). It never fails; a singular matrix
    /// is overwritten with infinite or NaN cells.
    #[inline]
    pub fn invert(&mut self) {
        *self = self.inverse();
    }

    /// Transposed matrix.
    #[inline]
    #[must_use]
    pub fn transpose(&self) -> Matrix4 {
        let mut m = [[0.0; 4]; 4];
        for (r, row) in m.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                *cell = self.m[c][r];
            }
        }
        Matrix4 { m }
    }

    /// Composes in place: `self = matrix · self`, so the result applies `self` first and then
    /// `matrix`. The whole matrix takes part, bottom row included.
    #[inline]
    pub fn transform_by(&mut self, matrix: &Matrix4) {
        *self = *matrix * *self;
    }

    /// Transforms a point (including translation).
    ///
    /// `w = ((x·m30 + y·m31) + z·m32) + m33` and `r = 1 / w`; each coordinate is
    /// `(((x·mi0 + y·mi1) + z·mi2) + mi3) · r`. There is no guard for `w = 0`; for an affine
    /// matrix `r` is exactly 1.
    #[inline]
    #[must_use]
    pub fn transform_point(&self, p: Point3) -> Point3 {
        let m = &self.m;
        let w = m[3][0] * p.x + m[3][1] * p.y + m[3][2] * p.z + m[3][3];
        let r = 1.0 / w;
        Point3 {
            x: (m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3]) * r,
            y: (m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3]) * r,
            z: (m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]) * r,
        }
    }

    /// Transforms a vector by the linear (upper-left 3×3) part only: the translation column
    /// and the bottom row are never read.
    #[inline]
    #[must_use]
    pub fn transform_vector(&self, v: Vector3) -> Vector3 {
        let m = &self.m;
        Vector3 {
            x: m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            y: m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            z: m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        }
    }

    /// Transforms `src` into `dst` element by element, without allocating.
    ///
    /// # Panics
    /// When `src` and `dst` have different lengths.
    #[inline]
    pub fn transform_points(&self, src: &[Point3], dst: &mut [Point3]) {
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
    pub fn transform_points_in_place(&self, points: &mut [Point3]) {
        for p in points {
            *p = self.transform_point(*p);
        }
    }

    /// Transforms every vector of `vectors` in place (linear part only).
    #[inline]
    pub fn transform_vectors_in_place(&self, vectors: &mut [Vector3]) {
        for v in vectors {
            *v = self.transform_vector(*v);
        }
    }

    /// The translation part (cells `(0,3)`, `(1,3)`, `(2,3)`).
    #[inline]
    #[must_use]
    pub fn translation(&self) -> Vector3 {
        Vector3 {
            x: self.m[0][3],
            y: self.m[1][3],
            z: self.m[2][3],
        }
    }

    /// Replaces the translation part.
    #[inline]
    pub fn set_translation(&mut self, t: Vector3) {
        self.m[0][3] = t.x;
        self.m[1][3] = t.y;
        self.m[2][3] = t.z;
    }

    /// Matrix whose columns are the given axes (as given: zero, parallel and non-unit axes are
    /// all stored) and whose translation is `origin`; the bottom row is `0 0 0 1`.
    #[inline]
    #[must_use]
    pub fn from_coordinate_system(origin: Point3, x: Vector3, y: Vector3, z: Vector3) -> Self {
        Self {
            m: [
                [x.x, y.x, z.x, origin.x],
                [x.y, y.y, z.y, origin.y],
                [x.z, y.z, z.z, origin.z],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// Replaces the matrix with [`Matrix4::from_coordinate_system`].
    #[inline]
    pub fn set_with_coordinate_system(
        &mut self,
        origin: Point3,
        x: Vector3,
        y: Vector3,
        z: Vector3,
    ) {
        *self = Self::from_coordinate_system(origin, x, y, z);
    }

    /// The origin (column 3) and the x, y, z axes (columns 0, 1, 2), as stored.
    #[inline]
    #[must_use]
    pub fn get_as_coordinate_system(&self) -> (Point3, Vector3, Vector3, Vector3) {
        let m = &self.m;
        (
            Point3 {
                x: m[0][3],
                y: m[1][3],
                z: m[2][3],
            },
            Vector3 {
                x: m[0][0],
                y: m[1][0],
                z: m[2][0],
            },
            Vector3 {
                x: m[0][1],
                y: m[1][1],
                z: m[2][1],
            },
            Vector3 {
                x: m[0][2],
                y: m[1][2],
                z: m[2][2],
            },
        )
    }

    /// The matrix that maps the "from" coordinate system onto the "to" coordinate system:
    /// `To · From⁻¹`, where each frame matrix is [`Matrix4::from_coordinate_system`] and the
    /// inverse is [`Matrix4::inverse`]. The axes are used as given (never normalised or
    /// orthogonalised). A linearly dependent but non-zero "from" frame is accepted and gives
    /// infinite or NaN cells.
    ///
    /// # Errors
    /// `InvalidArgument` naming the first zero-length axis (squared length at most `1e-24`),
    /// checked in the order `from_x`, `from_y`, `from_z`, `to_x`, `to_y`, `to_z`.
    #[allow(clippy::too_many_arguments)]
    pub fn align_coordinate_systems(
        from_origin: Point3,
        from_x: Vector3,
        from_y: Vector3,
        from_z: Vector3,
        to_origin: Point3,
        to_x: Vector3,
        to_y: Vector3,
        to_z: Vector3,
    ) -> Result<Matrix4, MathError> {
        for (axis, name) in [
            (from_x, "from_x"),
            (from_y, "from_y"),
            (from_z, "from_z"),
            (to_x, "to_x"),
            (to_y, "to_y"),
            (to_z, "to_z"),
        ] {
            if axis.is_zero_length() {
                return Err(MathError::InvalidArgument(name));
            }
        }
        let from = Self::from_coordinate_system(from_origin, from_x, from_y, from_z);
        let to = Self::from_coordinate_system(to_origin, to_x, to_y, to_z);
        Ok(to * from.inverse())
    }

    /// In-place form of [`Matrix4::align_coordinate_systems`]; unchanged on error.
    ///
    /// # Errors
    /// As [`Matrix4::align_coordinate_systems`].
    #[allow(clippy::too_many_arguments)]
    pub fn set_to_align_coordinate_systems(
        &mut self,
        from_origin: Point3,
        from_x: Vector3,
        from_y: Vector3,
        from_z: Vector3,
        to_origin: Point3,
        to_x: Vector3,
        to_y: Vector3,
        to_z: Vector3,
    ) -> Result<(), MathError> {
        *self = Self::align_coordinate_systems(
            from_origin,
            from_x,
            from_y,
            from_z,
            to_origin,
            to_x,
            to_y,
            to_z,
        )?;
        Ok(())
    }

    /// Rotation by `angle` (radians, right-hand rule) about `axis` through the world origin,
    /// built from the quaternion `w = cos(angle/2)`, `(x, y, z) = sin(angle/2)·axis`.
    ///
    /// The axis is first multiplied by `1 / |axis|` when its length is greater than `1e-12`;
    /// a shorter axis (including a zero axis) is used as given, so a zero axis gives exactly
    /// the identity and a tiny axis a near-identity matrix that is not a pure rotation. The
    /// translation is zero.
    #[inline]
    #[must_use]
    pub fn rotation_about_axis(angle: f64, axis: Vector3) -> Matrix4 {
        let k = axis.normalized();
        let w = (angle * 0.5).cos();
        let h = (angle * 0.5).sin();
        quaternion_matrix(w, h * k.x, h * k.y, h * k.z)
    }

    /// Rotation by `angle` about a **unit** axis through the world origin: the quaternion
    /// construction of [`Matrix4::rotation_about_axis`] with the axis used exactly as given
    /// (no normalisation).
    #[inline]
    #[must_use]
    pub fn rotation_about_unit_axis(angle: f64, k: Vector3) -> Matrix4 {
        let w = (angle * 0.5).cos();
        let h = (angle * 0.5).sin();
        quaternion_matrix(w, h * k.x, h * k.y, h * k.z)
    }

    /// Right-hand rotation by `angle` (radians) about the line through `origin` along `axis`:
    /// `T(origin) · (R · T(−origin))`, with `R` from [`Matrix4::rotation_about_axis`] and
    /// `T(v)` the pure translation by `v`. The axis length is never checked (see
    /// [`Matrix4::rotation_about_axis`] for zero and tiny axes); a zero axis gives exactly the
    /// identity for any finite origin.
    #[must_use]
    pub fn rotation(angle: f64, axis: Vector3, origin: Point3) -> Matrix4 {
        let r = Self::rotation_about_axis(angle, axis);
        let o = origin.as_vector();
        Self::from_translation(o) * (r * Self::from_translation(-o))
    }

    /// Replaces the matrix with [`Matrix4::rotation`].
    #[inline]
    pub fn set_to_rotation(&mut self, angle: f64, axis: Vector3, origin: Point3) {
        *self = Self::rotation(angle, axis, origin);
    }

    /// The rotation (no translation) that turns the direction of `from` onto the direction of
    /// `to`, with the ordered argument checks.
    ///
    /// Checks, in order: a zero-length `from` gives `InvalidArgument("from")`, a zero-length
    /// `to` gives `InvalidArgument("to")`, and a supplied zero-length `axis` gives
    /// `InvalidArgument("axis")` (zero length: squared length at most `1e-24`). `None` for
    /// `axis` means no axis. Then see [`Matrix4::rotate_to_raw`].
    ///
    /// # Errors
    /// As listed above.
    pub fn rotate_to(
        from: Vector3,
        to: Vector3,
        axis: Option<Vector3>,
    ) -> Result<Matrix4, MathError> {
        if from.is_zero_length() {
            return Err(MathError::InvalidArgument("from"));
        }
        if to.is_zero_length() {
            return Err(MathError::InvalidArgument("to"));
        }
        if let Some(a) = axis
            && a.is_zero_length()
        {
            return Err(MathError::InvalidArgument("axis"));
        }
        Ok(Self::rotate_to_raw(from, to, axis.unwrap_or(Vector3::ZERO)))
    }

    /// In-place form of [`Matrix4::rotate_to`]; the matrix is only written on success.
    ///
    /// # Errors
    /// As [`Matrix4::rotate_to`].
    pub fn set_to_rotate_to(
        &mut self,
        from: Vector3,
        to: Vector3,
        axis: Option<Vector3>,
    ) -> Result<(), MathError> {
        *self = Self::rotate_to(from, to, axis)?;
        Ok(())
    }

    /// The rotation taking the direction of `from` onto that of `to`, without argument
    /// checks. With `f̂`, `t̂` the normalised vectors (`t̂` flipped when `f̂·t̂ < 0`), the two
    /// are parallel when `|f̂ − t̂| <= 1e-12`:
    ///
    /// - not parallel: [`Matrix4::rotation_about_axis`] by `acos(clamp(f̂·t̂, −1, 1))` (the
    ///   unflipped `t̂`) about the cross product of the **raw** vectors, `from × to`; `axis` is
    ///   ignored;
    /// - parallel, same direction: exactly the identity;
    /// - anti-parallel: a rotation by `π` (quaternion `w = cos(π/2)`, vector part the axis
    ///   itself) about `axis` as given when its squared length is above `1e-24` and it is
    ///   perpendicular to `from` (`|â·f̂| <= 1e-12`); otherwise about the
    ///   [arbitrary perpendicular](Vector3::arbitrary_perpendicular) of the raw `from`,
    ///   normalised when longer than `1e-12`. A non-perpendicular `axis` is ignored.
    #[must_use]
    pub fn rotate_to_raw(from: Vector3, to: Vector3, axis: Vector3) -> Matrix4 {
        let tol = Tolerance::GLOBAL;
        let f = from.normalized();
        let t = to.normalized();
        let flipped = t.dot(f) < 0.0;
        let t_flipped = if flipped { -t } else { t };
        let parallel = (f - t_flipped).length() <= tol.equal_vector;
        if !parallel {
            let angle = t.dot(f).clamp(-1.0, 1.0).acos();
            return Self::rotation_about_axis(angle, from.cross(to));
        }
        if !flipped {
            return Self::IDENTITY;
        }
        let ax = if !axis.is_zero_length() && axis.is_perpendicular_to_with(from, tol) {
            axis
        } else {
            from.arbitrary_perpendicular().normalized()
        };
        Self::rotation_about_unit_axis(std::f64::consts::PI, ax)
    }

    /// Equality under the global tolerance (see [`is_equal_to_with`](Self::is_equal_to_with)).
    #[inline]
    #[must_use]
    pub fn is_equal_to(&self, other: &Matrix4) -> bool {
        self.is_equal_to_with(other, Tolerance::GLOBAL)
    }

    /// Column-by-column equality: for each column `c` in turn, with `dᵢ = self[i][c] −
    /// other[i][c]` for rows 0 to 2, the column passes when `(d0² + d1²) + d2² <=
    /// tol.equal_vector²`. The bottom row is never compared; a NaN difference in a compared
    /// cell fails its column.
    #[inline]
    #[must_use]
    pub fn is_equal_to_with(&self, other: &Matrix4, tol: Tolerance) -> bool {
        let limit = tol.equal_vector * tol.equal_vector;
        (0..4).all(|c| {
            let d0 = self.m[0][c] - other.m[0][c];
            let d1 = self.m[1][c] - other.m[1][c];
            let d2 = self.m[2][c] - other.m[2][c];
            d0 * d0 + d1 * d1 + d2 * d2 <= limit
        })
    }
}

impl Mul for Matrix4 {
    type Output = Matrix4;
    /// Matrix product `self · rhs` (applies `rhs` first, then `self`).
    #[inline]
    fn mul(self, rhs: Matrix4) -> Matrix4 {
        let a = &self.m;
        let b = &rhs.m;
        let mut m = [[0.0; 4]; 4];
        for (r, row) in m.iter_mut().enumerate() {
            for (c, cell) in row.iter_mut().enumerate() {
                *cell =
                    a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c] + a[r][3] * b[3][c];
            }
        }
        Matrix4 { m }
    }
}

impl MulAssign for Matrix4 {
    /// `self = self · rhs`.
    #[inline]
    fn mul_assign(&mut self, rhs: Matrix4) {
        *self = *self * rhs;
    }
}

impl Mul<Point3> for Matrix4 {
    type Output = Point3;
    #[inline]
    fn mul(self, p: Point3) -> Point3 {
        self.transform_point(p)
    }
}

impl Mul<Vector3> for Matrix4 {
    type Output = Vector3;
    #[inline]
    fn mul(self, v: Vector3) -> Vector3 {
        self.transform_vector(v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: &Matrix4, b: &Matrix4, eps: f64) -> bool {
        a.m.as_flattened()
            .iter()
            .zip(b.m.as_flattened())
            .all(|(x, y)| (x - y).abs() <= eps)
    }

    fn counting() -> Matrix4 {
        let cells: Vec<f64> = (0..16).map(f64::from).collect();
        Matrix4::from_array(&cells).unwrap()
    }

    #[test]
    fn layout_and_translation() {
        let t = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0));
        assert_eq!(
            t.as_array(),
            [
                1.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 2.0, 0.0, 0.0, 1.0, 3.0, 0.0, 0.0, 0.0, 1.0
            ]
        );
        assert_eq!(t.get_cell(0, 3), Ok(1.0));
        assert_eq!(t.translation(), Vector3::new(1.0, 2.0, 3.0));
        assert_eq!(
            t.transform_point(Point3::ORIGIN),
            Point3::new(1.0, 2.0, 3.0)
        );
        assert_eq!(t.transform_vector(Vector3::X), Vector3::X);
        let round = Matrix4::from_array(&t.as_array()).unwrap();
        assert_eq!(round, t);
        assert_eq!(
            Matrix4::from_array(&[0.0; 15]),
            Err(MathError::InvalidArgument("cells"))
        );
        let mut long = [0.0; 17];
        long[..16].copy_from_slice(&t.as_array());
        long[16] = 99.0;
        assert_eq!(Matrix4::from_array(&long), Ok(t));
    }

    #[test]
    fn cells_use_the_flat_offset() {
        let m = counting();
        assert_eq!(m.get_cell(0, 4), Ok(4.0));
        assert_eq!(m.get_cell(0, 5), Ok(5.0));
        assert_eq!(m.get_cell(2, 6), Ok(14.0));
        assert_eq!(m.get_cell(3, 3), Ok(15.0));
        assert_eq!(
            m.get_cell(4, 0),
            Err(MathError::IndexOutOfRange { row: 4, column: 0 })
        );
        assert!(m.get_cell(usize::MAX, 1).is_err());
        let mut s = Matrix4::IDENTITY;
        assert_eq!(s.set_cell(0, 5, 9.0), Ok(()));
        assert_eq!(s.m[1][1], 9.0);
        assert!(s.set_cell(3, 4, 1.0).is_err());
        assert_eq!(s.set_cell(2, 1, 5.0), Ok(()));
        assert_eq!(s.m[2][1], 5.0);
    }

    #[test]
    fn inverse_never_fails() {
        let r = Matrix4::rotation(
            0.3,
            Vector3::new(1.0, 2.0, 3.0),
            Point3::new(4.0, -1.0, 2.0),
        );
        let inv = r.inverse();
        assert!(close(&(r * inv), &Matrix4::IDENTITY, 1e-14));
        // A singular block: the cells become NaN, the bottom row stays exact.
        let mut z = Matrix4::IDENTITY;
        z.m[0][0] = 0.0;
        z.m[1][1] = 0.0;
        z.m[2][2] = 0.0;
        z.set_translation(Vector3::new(1.0, 2.0, 3.0));
        z.invert();
        for row in &z.m[..3] {
            assert!(row.iter().all(|c| c.is_nan()));
        }
        assert_eq!(z.m[3], [0.0, 0.0, 0.0, 1.0]);
        // Small but regular: inverted, not refused.
        let mut d = Matrix4::IDENTITY;
        (d.m[0][0], d.m[1][1], d.m[2][2]) = (1e-4, 1e-4, 1e-4);
        let di = d.inverse();
        for (i, row) in di.m[..3].iter().enumerate() {
            assert!((row[i] - 1e4).abs() <= 1e-8);
        }
        assert_eq!(di.m[3], [0.0, 0.0, 0.0, 1.0]);
    }

    #[test]
    fn inverse_paths() {
        // Projective bottom row: Gauss–Jordan skips entries of at most 1e-10.
        let mut p = Matrix4::IDENTITY;
        p.m[1][0] = 1e-11;
        p.m[3][3] = 2.0;
        let pi = p.inverse();
        assert_eq!(pi.m[1][0].to_bits(), 0.0f64.to_bits());
        assert_eq!(
            [pi.m[0][0], pi.m[1][1], pi.m[2][2], pi.m[3][3]],
            [1.0, 1.0, 1.0, 0.5]
        );
        // A bottom row within 1e-10 of 0 0 0 1 is treated as exactly that.
        let mut a = Matrix4::IDENTITY;
        a.m[3][0] = 5e-11;
        assert_eq!(a.inverse(), Matrix4::IDENTITY);
        // Gauss–Jordan of a general matrix.
        let mut g = Matrix4::from_rows([
            [2.0, 1.0, 0.0, 3.0],
            [0.0, 3.0, 1.0, 0.0],
            [1.0, 0.0, 4.0, 1.0],
            [0.5, 0.0, 0.0, 2.0],
        ]);
        let gi = g.inverse();
        assert!(close(&(g * gi), &Matrix4::IDENTITY, 1e-14));
        g.invert();
        assert_eq!(g, gi);
    }

    #[test]
    fn determinant_is_the_upper_left_block() {
        assert_eq!(Matrix4::IDENTITY.determinant(), 1.0);
        let mut sc = Matrix4::IDENTITY;
        sc.m[0][0] = 2.0;
        sc.m[1][1] = 3.0;
        sc.m[2][2] = 4.0;
        sc.m[3][3] = 5.0;
        assert_eq!(sc.determinant(), 24.0);
        let mut w = Matrix4::IDENTITY;
        w.m[3][3] = 2.0;
        w.m[0][3] = 7.0;
        assert_eq!(w.determinant(), 1.0);
    }

    #[test]
    fn transform_by_applies_self_first() {
        let t = Matrix4::from_translation(Vector3::X);
        let r = Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN);
        let mut m = t;
        m.transform_by(&r);
        assert_eq!(m, r * t);
        // Translate by +X, then rotate 90° about Z: origin -> (1,0,0) -> (0,1,0).
        let p = m.transform_point(Point3::ORIGIN);
        assert!(p.is_equal_to(Point3::new(0.0, 1.0, 0.0)));
    }

    #[test]
    fn rotation_quaternion_form() {
        let r = Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN);
        assert_eq!(r.m[0][0], 2.220446049250313e-16);
        assert_eq!(r.m[0][1], -1.0);
        assert_eq!(r.m[1][0], 1.0);
        assert_eq!(r.m[2][2], 1.0);
        assert_eq!(r.translation(), Vector3::ZERO);
        let o = Matrix4::rotation(PI, Vector3::Z * 3.0, Point3::new(1.0, 0.0, 0.0));
        assert!(
            o.transform_point(Point3::ORIGIN)
                .is_equal_to(Point3::new(2.0, 0.0, 0.0))
        );
        // A zero axis is accepted and gives exactly the identity.
        assert_eq!(
            Matrix4::rotation(1.0, Vector3::ZERO, Point3::new(1.0, 2.0, 3.0)),
            Matrix4::IDENTITY
        );
        // A tiny axis is used without normalisation.
        let tiny = Matrix4::rotation(1.0, Vector3::new(1e-13, 0.0, 0.0), Point3::ORIGIN);
        assert_eq!(tiny.m[1][1], 1.0);
        assert_eq!(tiny.m[2][2], 1.0);
        assert_eq!(tiny.m[1][2], -8.414709848078966e-14);
        assert_eq!(tiny.m[2][1], 8.414709848078966e-14);
        let mut s = Matrix4::IDENTITY;
        s.set_to_rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN);
        assert_eq!(s, r);
    }

    #[test]
    fn rotate_to_general_parallel_antiparallel() {
        let r = Matrix4::rotate_to(Vector3::X * 2.0, Vector3::Y * 5.0, None).unwrap();
        assert!(close(
            &r,
            &Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN),
            1e-15
        ));
        assert_eq!(
            Matrix4::rotate_to(Vector3::X, Vector3::X * 3.0, None).unwrap(),
            Matrix4::IDENTITY
        );
        // Anti-parallel with a valid axis: π about that axis.
        let a = Matrix4::rotate_to(Vector3::X, -Vector3::X, Some(Vector3::Z)).unwrap();
        assert_eq!(a, Matrix4::rotation_about_unit_axis(PI, Vector3::Z));
        // Anti-parallel without axis: π about the arbitrary perpendicular of X, i.e. +Y.
        let b = Matrix4::rotate_to(Vector3::X, -Vector3::X, None).unwrap();
        assert_eq!(b, Matrix4::rotation_about_unit_axis(PI, Vector3::Y));
        assert!(b.transform_vector(Vector3::Z).is_equal_to(-Vector3::Z));
        assert!(b.transform_vector(Vector3::X).is_equal_to(-Vector3::X));
        // Anti-parallel with a non-perpendicular axis: the axis is ignored.
        let c =
            Matrix4::rotate_to(Vector3::X, -Vector3::X, Some(Vector3::new(1.0, 1.0, 0.0))).unwrap();
        assert_eq!(c, b);
        // Anti-parallel along Z without axis: fallback perpendicular of Z is +X.
        let d = Matrix4::rotate_to(Vector3::Z, -Vector3::Z, None).unwrap();
        assert_eq!(d, Matrix4::rotation_about_unit_axis(PI, Vector3::X));
        // The cross product of the raw vectors is used, and a cross product of at most 1e-12
        // is not normalised: the result is within about 1e-14 of the identity.
        let e = Matrix4::rotate_to(
            Vector3::new(1e-7, 0.0, 0.0),
            Vector3::new(0.0, 1e-7, 0.0),
            None,
        )
        .unwrap();
        assert!(close(&e, &Matrix4::IDENTITY, 1e-13));
        assert_ne!(e, Matrix4::IDENTITY);
    }

    #[test]
    fn rotate_to_argument_checks() {
        assert_eq!(
            Matrix4::rotate_to(Vector3::ZERO, Vector3::X, None),
            Err(MathError::InvalidArgument("from"))
        );
        assert_eq!(
            Matrix4::rotate_to(Vector3::X, Vector3::ZERO, None),
            Err(MathError::InvalidArgument("to"))
        );
        assert_eq!(
            Matrix4::rotate_to(Vector3::X, Vector3::Y, Some(Vector3::ZERO)),
            Err(MathError::InvalidArgument("axis"))
        );
        // Order: "from" is checked before "to", and "to" before "axis".
        assert_eq!(
            Matrix4::rotate_to(Vector3::ZERO, Vector3::ZERO, Some(Vector3::ZERO)),
            Err(MathError::InvalidArgument("from"))
        );
        assert_eq!(
            Matrix4::rotate_to(Vector3::X, Vector3::ZERO, Some(Vector3::ZERO)),
            Err(MathError::InvalidArgument("to"))
        );
        // Zero length is inclusive at a squared length of 1e-24, for every argument.
        assert_eq!(
            Matrix4::rotate_to(Vector3::X, Vector3::Y, Some(Vector3::Z * 1e-12)),
            Err(MathError::InvalidArgument("axis"))
        );
        assert_eq!(
            Matrix4::rotate_to(Vector3::X * 1e-12, Vector3::Y, None),
            Err(MathError::InvalidArgument("from"))
        );
        assert_eq!(
            Matrix4::rotate_to(Vector3::X, Vector3::Y * 1e-12, None),
            Err(MathError::InvalidArgument("to"))
        );
        assert!(Matrix4::rotate_to(Vector3::X, Vector3::Y, Some(Vector3::Z * 1.1e-12)).is_ok());
        assert!(Matrix4::rotate_to(Vector3::X * 1.1e-12, Vector3::Y * 1.1e-12, None).is_ok());
        let mut m = Matrix4::from_translation(Vector3::X);
        let before = m;
        assert!(m.set_to_rotate_to(Vector3::ZERO, Vector3::X, None).is_err());
        assert_eq!(m, before);
    }

    #[test]
    fn coordinate_systems() {
        let o = Point3::new(1.0, 2.0, 3.0);
        let m = Matrix4::from_coordinate_system(o, Vector3::Y, -Vector3::X, Vector3::Z);
        assert_eq!(
            m.get_as_coordinate_system(),
            (o, Vector3::Y, -Vector3::X, Vector3::Z)
        );
        assert_eq!(
            m.transform_point(Point3::new(1.0, 0.0, 0.0)),
            Point3::new(1.0, 3.0, 3.0)
        );
        let a = Matrix4::align_coordinate_systems(
            o,
            Vector3::X,
            Vector3::Y,
            Vector3::Z,
            Point3::ORIGIN,
            Vector3::Y,
            -Vector3::X,
            Vector3::Z,
        )
        .unwrap();
        assert!(a.transform_point(o).is_equal_to(Point3::ORIGIN));
        assert!(a.transform_vector(Vector3::X).is_equal_to(Vector3::Y));
        // A dependent but non-zero "from" frame is accepted: every cell is NaN.
        let dependent = Matrix4::align_coordinate_systems(
            Point3::ORIGIN,
            Vector3::X,
            Vector3::Y,
            Vector3::new(1.0, 1.0, 0.0),
            Point3::ORIGIN,
            Vector3::X,
            Vector3::Y,
            Vector3::Z,
        )
        .unwrap();
        assert!(dependent.m.as_flattened().iter().all(|c| c.is_nan()));
        // Zero-length axes: "from" axes first, then "to" axes.
        let check = |fy: Vector3, fz: Vector3, tx: Vector3| {
            Matrix4::align_coordinate_systems(o, Vector3::X, fy, fz, o, tx, Vector3::Y, Vector3::Z)
        };
        assert_eq!(
            check(Vector3::ZERO, Vector3::Z, Vector3::X),
            Err(MathError::InvalidArgument("from_y"))
        );
        assert_eq!(
            check(Vector3::ZERO, Vector3::Z, Vector3::ZERO),
            Err(MathError::InvalidArgument("from_y"))
        );
        assert_eq!(
            check(Vector3::Y, Vector3::new(1e-13, 0.0, 0.0), Vector3::X),
            Err(MathError::InvalidArgument("from_z"))
        );
        assert_eq!(
            check(Vector3::Y, Vector3::Z, Vector3::ZERO),
            Err(MathError::InvalidArgument("to_x"))
        );
    }

    #[test]
    fn equality_by_columns() {
        let a = Matrix4::IDENTITY;
        let mut b = a;
        b.m[1][2] = 1e-12;
        assert!(a.is_equal_to(&b));
        b.m[1][2] = 2e-12;
        assert!(!a.is_equal_to(&b));
        // Two deltas in one column add up; in different columns they do not.
        let mut c = a;
        c.m[0][1] = 0.9e-12;
        c.m[2][1] = -0.9e-12;
        assert!(!a.is_equal_to(&c));
        let mut d = a;
        d.m[0][1] = 0.9e-12;
        d.m[0][2] = 0.9e-12;
        assert!(a.is_equal_to(&d));
        // The bottom row is never compared.
        let mut e = a;
        e.m[3] = [1e6, 0.0, 5e-12, f64::NAN];
        assert!(a.is_equal_to(&e));
        let mut f = a;
        f.m[0][0] = f64::NAN;
        assert!(!a.is_equal_to(&f));
    }

    #[test]
    fn projective_point() {
        let mut m = Matrix4::IDENTITY;
        m.m[3][3] = 2.0;
        assert_eq!(
            m.transform_point(Point3::new(2.0, 4.0, 6.0)),
            Point3::new(1.0, 2.0, 3.0)
        );
        // The coordinates are multiplied by 1/w, not divided by w.
        m.m[3][3] = 3.0;
        assert_eq!(
            m.transform_point(Point3::new(5.0, 7.0, 10.0)),
            Point3::new(1.6666666666666665, 2.333333333333333, 3.333333333333333)
        );
        // The projective bottom row does not touch vectors.
        let mut v = Matrix4::IDENTITY;
        v.m[3][0] = 5.0;
        v.m[3][3] = 7.0;
        assert_eq!(
            v.transform_vector(Vector3::new(1.0, 2.0, 3.0)),
            Vector3::new(1.0, 2.0, 3.0)
        );
    }
}
