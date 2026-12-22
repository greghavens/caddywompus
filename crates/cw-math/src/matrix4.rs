//! 4×4 homogeneous matrix for 3D transforms.
//!
//! Conventions (shared with [`Matrix3`](crate::Matrix3)):
//!
//! - **Column vectors**: a point transforms as `p' = M · [p; 1]`, a vector as `v' = L · v`
//!   where `L` is the upper-left 3×3 block. The translation is in cells `(0,3)`, `(1,3)`,
//!   `(2,3)`.
//! - **Storage and arrays are row-major**: `m[row][column]`, and [`Matrix4::as_array`] lists
//!   row 0 first.
//! - **Coordinate systems**: columns 0, 1, 2 hold the x, y, z axes and column 3 the origin.
//! - **Composition**: [`Matrix4::transform_by`] makes `self = M · self` ("apply `self`, then
//!   `M`").

use std::ops::{Mul, MulAssign};

use crate::error::MathError;
use crate::point::Point3;
use crate::tolerance::Tolerance;
use crate::vector::Vector3;

/// Determinant magnitude at or below which a matrix counts as singular for inversion.
///
/// Confirmed-divergent (UNCERTAIN.md item 9): for singular affine 3D matrices Fusion never
/// rejects — its inverse reports success with the inf/NaN result cells — so cw-math's absolute `|det| <= 1e-12` rejection is stricter. This constant and
/// [`is_singular_determinant`] are the single place that decides it, for both matrix types.
pub const SINGULAR_DETERMINANT_TOLERANCE: f64 = 1e-12;

/// True when a determinant makes a matrix non-invertible: `|det| <= 1e-12`, NaN, or infinite.
///
/// An infinite determinant (finite cells whose products overflow) is refused because the
/// cofactor inverse would then be `0 · ∞ = NaN` in every cell.
#[inline]
#[must_use]
pub fn is_singular_determinant(det: f64) -> bool {
    !det.is_finite() || det.abs() <= SINGULAR_DETERMINANT_TOLERANCE
}

/// Cell-wise matrix comparison used by `is_equal_to` on both matrix types: every pair of cells
/// differs by at most `tol.equal_vector` (inclusive).
///
/// Confirmed-divergent (UNCERTAIN.md item 8): the recorded reference outcomes are that the
/// regression's single bottom-row edit (cell `m[3][2]`, delta `5.0e-12`) leaves equality
/// unchanged, and that the regression's paired same-column deltas (+`0.9e-12` and
/// −`0.9e-12` in column 1) each compare equal on their own yet compare unequal together;
/// the rules agree on the named single-cell edits outside the bottom row and diverge in the
/// tested bottom-row and paired same-column cases. This function
/// is the single place that decides cw-math's rule.
#[inline]
#[must_use]
pub fn matrix_cells_equal(a: &[f64], b: &[f64], tol: Tolerance) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| (x - y).abs() <= tol.equal_vector)
}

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

    /// Creates a matrix from 16 row-major cells.
    ///
    /// # Errors
    /// `InvalidArgument("cells")` unless the slice has exactly 16 values.
    pub fn from_array(cells: &[f64]) -> Result<Self, MathError> {
        if cells.len() != 16 {
            return Err(MathError::InvalidArgument("cells"));
        }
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
        let prefix = cells.get(..16).ok_or(MathError::InvalidArgument("cells"))?;
        *self = Self::from_array(prefix)?;
        Ok(())
    }

    /// Cell at `(row, column)`, 0-based.
    ///
    /// # Errors
    /// [`MathError::IndexOutOfRange`] when either index exceeds 3.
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
    /// [`MathError::IndexOutOfRange`] when either index exceeds 3.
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

    /// Determinant of the full 4×4 matrix.
    #[inline]
    #[must_use]
    pub fn determinant(&self) -> f64 {
        let (s, c) = self.sub_determinants();
        s[0] * c[5] - s[1] * c[4] + s[2] * c[3] + s[3] * c[2] - s[4] * c[1] + s[5] * c[0]
    }

    /// 2×2 sub-determinants of the top two rows (`s`) and bottom two rows (`c`).
    #[inline]
    fn sub_determinants(&self) -> ([f64; 6], [f64; 6]) {
        let a = &self.m;
        let s = [
            a[0][0] * a[1][1] - a[1][0] * a[0][1],
            a[0][0] * a[1][2] - a[1][0] * a[0][2],
            a[0][0] * a[1][3] - a[1][0] * a[0][3],
            a[0][1] * a[1][2] - a[1][1] * a[0][2],
            a[0][1] * a[1][3] - a[1][1] * a[0][3],
            a[0][2] * a[1][3] - a[1][2] * a[0][3],
        ];
        let c = [
            a[2][0] * a[3][1] - a[3][0] * a[2][1],
            a[2][0] * a[3][2] - a[3][0] * a[2][2],
            a[2][0] * a[3][3] - a[3][0] * a[2][3],
            a[2][1] * a[3][2] - a[3][1] * a[2][2],
            a[2][1] * a[3][3] - a[3][1] * a[2][3],
            a[2][2] * a[3][3] - a[3][2] * a[2][3],
        ];
        (s, c)
    }

    /// The inverse matrix.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when [`is_singular_determinant`] holds.
    #[must_use = "the inverse is returned, not applied in place"]
    pub fn inverse(&self) -> Result<Matrix4, MathError> {
        let a = &self.m;
        let (s, c) = self.sub_determinants();
        let det = s[0] * c[5] - s[1] * c[4] + s[2] * c[3] + s[3] * c[2] - s[4] * c[1] + s[5] * c[0];
        if is_singular_determinant(det) {
            return Err(MathError::SingularMatrix);
        }
        let k = 1.0 / det;
        let m = [
            [
                (a[1][1] * c[5] - a[1][2] * c[4] + a[1][3] * c[3]) * k,
                (-a[0][1] * c[5] + a[0][2] * c[4] - a[0][3] * c[3]) * k,
                (a[3][1] * s[5] - a[3][2] * s[4] + a[3][3] * s[3]) * k,
                (-a[2][1] * s[5] + a[2][2] * s[4] - a[2][3] * s[3]) * k,
            ],
            [
                (-a[1][0] * c[5] + a[1][2] * c[2] - a[1][3] * c[1]) * k,
                (a[0][0] * c[5] - a[0][2] * c[2] + a[0][3] * c[1]) * k,
                (-a[3][0] * s[5] + a[3][2] * s[2] - a[3][3] * s[1]) * k,
                (a[2][0] * s[5] - a[2][2] * s[2] + a[2][3] * s[1]) * k,
            ],
            [
                (a[1][0] * c[4] - a[1][1] * c[2] + a[1][3] * c[0]) * k,
                (-a[0][0] * c[4] + a[0][1] * c[2] - a[0][3] * c[0]) * k,
                (a[3][0] * s[4] - a[3][1] * s[2] + a[3][3] * s[0]) * k,
                (-a[2][0] * s[4] + a[2][1] * s[2] - a[2][3] * s[0]) * k,
            ],
            [
                (-a[1][0] * c[3] + a[1][1] * c[1] - a[1][2] * c[0]) * k,
                (a[0][0] * c[3] - a[0][1] * c[1] + a[0][2] * c[0]) * k,
                (-a[3][0] * s[3] + a[3][1] * s[1] - a[3][2] * s[0]) * k,
                (a[2][0] * s[3] - a[2][1] * s[1] + a[2][2] * s[0]) * k,
            ],
        ];
        Ok(Matrix4 { m })
    }

    /// Inverts in place. On a singular matrix the matrix is left unchanged.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when the matrix is singular.
    pub fn invert(&mut self) -> Result<(), MathError> {
        *self = self.inverse()?;
        Ok(())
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
    /// `matrix`.
    ///
    /// Confirmed against Fusion (UNCERTAIN.md item 5): the reference matrix transform returns
    /// the same composition order — `self` first, then `matrix` — and cw-math computes it as
    /// the pre-multiplication `self = matrix · self`. This method is the single place that
    /// decides the order.
    #[inline]
    pub fn transform_by(&mut self, matrix: &Matrix4) {
        *self = *matrix * *self;
    }

    /// Transforms a point (including translation).
    ///
    /// For an affine matrix (bottom row `0 0 0 1`) this is `L·p + t`. For a projective bottom
    /// row the result is divided by the homogeneous coordinate `w` when `w != 1`.
    #[inline]
    #[must_use]
    pub fn transform_point(&self, p: Point3) -> Point3 {
        let m = &self.m;
        let x = m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3];
        let y = m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3];
        let z = m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3];
        let w = m[3][0] * p.x + m[3][1] * p.y + m[3][2] * p.z + m[3][3];
        if w == 1.0 {
            Point3 { x, y, z }
        } else {
            Point3 {
                x: x / w,
                y: y / w,
                z: z / w,
            }
        }
    }

    /// Transforms a vector by the linear (upper-left 3×3) part only; translation is ignored.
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

    /// Matrix whose columns are the given axes (as given, not normalised) and whose
    /// translation is `origin`. Non-orthogonal axes are accepted.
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

    /// The origin (translation) and the x, y, z axes (columns 0, 1, 2), as stored.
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
    /// `To · From⁻¹`, where each frame matrix is [`Matrix4::from_coordinate_system`]. The axes
    /// are used as given.
    ///
    /// Divergence from the reference (UNCERTAIN.md item 10): the reference builder rejects only
    /// zero-length axes, so a coplanar-but-nonzero frame yields non-finite cells; cw-math's
    /// general inverse rejects linearly dependent frames with `SingularMatrix` instead. Model
    /// kept.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when the "from" axes are linearly dependent.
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
        let from = Self::from_coordinate_system(from_origin, from_x, from_y, from_z);
        let to = Self::from_coordinate_system(to_origin, to_x, to_y, to_z);
        Ok(to * from.inverse()?)
    }

    /// In-place form of [`Matrix4::align_coordinate_systems`]; unchanged on error.
    ///
    /// # Errors
    /// [`MathError::SingularMatrix`] when the "from" axes are linearly dependent.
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

    /// Rotation by `angle` (radians) about a **unit** axis through the world origin
    /// (Rodrigues' formula; right-hand rule).
    #[inline]
    #[must_use]
    pub fn rotation_about_unit_axis(angle: f64, k: Vector3) -> Matrix4 {
        let (s, c) = angle.sin_cos();
        let t = 1.0 - c;
        Matrix4 {
            m: [
                [
                    t * k.x * k.x + c,
                    t * k.x * k.y - s * k.z,
                    t * k.x * k.z + s * k.y,
                    0.0,
                ],
                [
                    t * k.x * k.y + s * k.z,
                    t * k.y * k.y + c,
                    t * k.y * k.z - s * k.x,
                    0.0,
                ],
                [
                    t * k.x * k.z - s * k.y,
                    t * k.y * k.z + s * k.x,
                    t * k.z * k.z + c,
                    0.0,
                ],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// Right-hand rotation by `angle` (radians) about the line through `origin` along `axis`
    /// (the axis is normalised; its length does not matter).
    ///
    /// # Errors
    /// `InvalidArgument("axis")` when `axis` is zero-length under the global tolerance.
    /// Confirmed-divergent (UNCERTAIN.md item 12): Fusion yields the exact identity rotation;
    /// this rejection is stricter.
    pub fn rotation(angle: f64, axis: Vector3, origin: Point3) -> Result<Matrix4, MathError> {
        let k = axis
            .try_normalized()
            .ok_or(MathError::InvalidArgument("axis"))?;
        let mut r = Self::rotation_about_unit_axis(angle, k);
        let o = origin.as_vector();
        r.set_translation(o - r.transform_vector(o));
        Ok(r)
    }

    /// In-place form of [`Matrix4::rotation`]; unchanged on error.
    ///
    /// # Errors
    /// `InvalidArgument("axis")` for a zero-length axis.
    pub fn set_to_rotation(
        &mut self,
        angle: f64,
        axis: Vector3,
        origin: Point3,
    ) -> Result<(), MathError> {
        *self = Self::rotation(angle, axis, origin)?;
        Ok(())
    }

    /// The rotation (no translation) that turns the direction of `from` onto the direction of
    /// `to`, with cw-math's ordered argument checks.
    ///
    /// Checks, in order: a zero-length `from` gives `InvalidArgument("from")`, a zero-length
    /// `to` gives `InvalidArgument("to")`, and a supplied zero-length `axis` gives
    /// `InvalidArgument("axis")` (zero length under the global tolerance). `None` for `axis`
    /// means no axis and takes the default fallback. Then see [`Matrix4::rotate_to_raw`].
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

    /// The minimal rotation taking the direction of `from` onto that of `to`, without
    /// argument checks:
    ///
    /// - not parallel (under the global tolerance): rotation about `from × to` by
    ///   `acos(clamp(f̂·t̂, −1, 1))`; `axis` is ignored;
    /// - parallel, same direction: identity;
    /// - anti-parallel: rotation by exactly π about `axis` when `axis` is longer than `1e-12`
    ///   and perpendicular to `from` under the global tolerance; otherwise about the
    ///   [arbitrary perpendicular](Vector3::arbitrary_perpendicular) of `from` (normalised).
    ///   A non-perpendicular `axis` is ignored, not projected.
    #[must_use]
    pub fn rotate_to_raw(from: Vector3, to: Vector3, axis: Vector3) -> Matrix4 {
        let tol = Tolerance::GLOBAL;
        let f = from.normalized();
        let t = to.normalized();
        // `from.is_parallel_to_with(to, tol)` on the already normalised pair.
        let t_flipped = if f.dot(t) < 0.0 { -t } else { t };
        let parallel = (f - t_flipped).length() <= tol.equal_vector;
        if !parallel {
            let c = f.cross(t);
            let k = c * (1.0 / c.length());
            let angle = f.dot(t).clamp(-1.0, 1.0).acos();
            return Self::rotation_about_unit_axis(angle, k);
        }
        if f.dot(t) >= 0.0 {
            return Self::IDENTITY;
        }
        let ax = if axis.length() > tol.equal_vector && axis.is_perpendicular_to_with(from, tol) {
            axis
        } else {
            from.arbitrary_perpendicular()
        };
        let k = ax * (1.0 / ax.length());
        Self::rotation_about_unit_axis(std::f64::consts::PI, k)
    }

    /// Cell-wise equality under the global tolerance (see [`matrix_cells_equal`]).
    #[inline]
    #[must_use]
    pub fn is_equal_to(&self, other: &Matrix4) -> bool {
        self.is_equal_to_with(other, Tolerance::GLOBAL)
    }

    /// Cell-wise equality under `tol` (see [`matrix_cells_equal`]).
    #[inline]
    #[must_use]
    pub fn is_equal_to_with(&self, other: &Matrix4, tol: Tolerance) -> bool {
        matrix_cells_equal(self.m.as_flattened(), other.m.as_flattened(), tol)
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
        assert_eq!(
            t.get_cell(4, 0),
            Err(MathError::IndexOutOfRange { row: 4, column: 0 })
        );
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
        let mut s = Matrix4::IDENTITY;
        assert!(s.set_cell(3, 4, 1.0).is_err());
        assert_eq!(s.set_cell(2, 1, 5.0), Ok(()));
        assert_eq!(s.m[2][1], 5.0);
    }

    #[test]
    fn inverse_and_singular() {
        let r = Matrix4::rotation(
            0.3,
            Vector3::new(1.0, 2.0, 3.0),
            Point3::new(4.0, -1.0, 2.0),
        )
        .unwrap();
        let inv = r.inverse().unwrap();
        assert!(close(&(r * inv), &Matrix4::IDENTITY, 1e-14));
        let mut z = Matrix4::IDENTITY;
        z.m[2][2] = 0.0;
        let before = z;
        assert_eq!(z.invert(), Err(MathError::SingularMatrix));
        assert_eq!(z, before);
        assert_eq!(Matrix4::IDENTITY.determinant(), 1.0);
        let mut sc = Matrix4::IDENTITY;
        sc.m[0][0] = 2.0;
        sc.m[1][1] = 3.0;
        sc.m[2][2] = 4.0;
        assert_eq!(sc.determinant(), 24.0);
        assert!(is_singular_determinant(1e-12));
        assert!(!is_singular_determinant(1.1e-12));
        assert!(is_singular_determinant(f64::NAN));
        assert!(is_singular_determinant(f64::INFINITY));
        // Overflowing determinant: refused rather than returning NaN cells.
        let mut big = Matrix4::IDENTITY;
        big.m[0][0] = 1e200;
        big.m[1][1] = 1e200;
        let before = big;
        assert_eq!(big.invert(), Err(MathError::SingularMatrix));
        assert_eq!(big, before);
    }

    #[test]
    fn transform_by_applies_self_first() {
        let t = Matrix4::from_translation(Vector3::X);
        let r = Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN).unwrap();
        let mut m = t;
        m.transform_by(&r);
        // Translate by +X, then rotate 90° about Z: origin -> (1,0,0) -> (0,1,0).
        let p = m.transform_point(Point3::ORIGIN);
        assert!(p.is_equal_to(Point3::new(0.0, 1.0, 0.0)));
    }

    #[test]
    fn rotation_about_offset_axis() {
        let r = Matrix4::rotation(PI, Vector3::Z * 3.0, Point3::new(1.0, 0.0, 0.0)).unwrap();
        let p = r.transform_point(Point3::ORIGIN);
        assert!(p.is_equal_to(Point3::new(2.0, 0.0, 0.0)));
        assert_eq!(
            Matrix4::rotation(1.0, Vector3::ZERO, Point3::ORIGIN),
            Err(MathError::InvalidArgument("axis"))
        );
    }

    #[test]
    fn rotate_to_general_parallel_antiparallel() {
        let r = Matrix4::rotate_to(Vector3::X * 2.0, Vector3::Y * 5.0, None).unwrap();
        assert!(close(
            &r,
            &Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN).unwrap(),
            1e-15
        ));
        assert_eq!(
            Matrix4::rotate_to(Vector3::X, Vector3::X * 3.0, None).unwrap(),
            Matrix4::IDENTITY
        );
        // Anti-parallel with a valid axis: π about that axis.
        let a = Matrix4::rotate_to(Vector3::X, -Vector3::X, Some(Vector3::Z)).unwrap();
        assert!(close(
            &a,
            &Matrix4::rotation_about_unit_axis(PI, Vector3::Z),
            0.0
        ));
        // Anti-parallel without axis: π about the arbitrary perpendicular of X, i.e. +Y.
        let b = Matrix4::rotate_to(Vector3::X, -Vector3::X, None).unwrap();
        assert!(close(
            &b,
            &Matrix4::rotation_about_unit_axis(PI, Vector3::Y),
            0.0
        ));
        // Anti-parallel with a non-perpendicular axis: the axis is ignored.
        let c =
            Matrix4::rotate_to(Vector3::X, -Vector3::X, Some(Vector3::new(1.0, 0.0, 1.0))).unwrap();
        assert_eq!(c, b);
        // Anti-parallel along Z without axis: fallback perpendicular of Z is +X.
        let d = Matrix4::rotate_to(Vector3::Z, -Vector3::Z, None).unwrap();
        assert!(close(
            &d,
            &Matrix4::rotation_about_unit_axis(PI, Vector3::X),
            0.0
        ));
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
        // Zero length is inclusive at the 1e-12 vector tolerance, for every argument.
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
        assert_eq!(
            Matrix4::align_coordinate_systems(
                o,
                Vector3::X,
                Vector3::X,
                Vector3::Z,
                o,
                Vector3::X,
                Vector3::Y,
                Vector3::Z
            ),
            Err(MathError::SingularMatrix)
        );
    }

    #[test]
    fn equality() {
        let a = Matrix4::IDENTITY;
        let mut b = a;
        b.m[1][2] = 1e-12;
        assert!(a.is_equal_to(&b));
        b.m[1][2] = 2e-12;
        assert!(!a.is_equal_to(&b));
    }

    #[test]
    fn projective_point() {
        let mut m = Matrix4::IDENTITY;
        m.m[3][3] = 2.0;
        assert_eq!(
            m.transform_point(Point3::new(2.0, 4.0, 6.0)),
            Point3::new(1.0, 2.0, 3.0)
        );
    }
}
