//! The inertia tensor and its operations (design-structure.md §14.1).
//!
//! A tensor is kept as a symmetric 3x3 matrix in the tensor convention: the diagonal holds
//! the moments of inertia (`∫(y² + z²) dm` and so on) and the off-diagonal entries hold the
//! **negated** product integrals (`−∫x·y dm` and so on). The parallel-axis shift, the
//! point-mass tensor and the rotation into another frame all follow that convention.
//!
//! The diagonalisation is the Jacobi method the reference uses, step for step: at most
//! 200 rotations, the pivot chosen among the three off-diagonal entries with a fixed tie
//! rule, the two stop tests, and the off-diagonal entries set to exactly zero at the end.
//! The principal moments come back in the diagonal's natural order (not sorted) and the
//! axes are the columns of the accumulated rotation in the same order.

/// The machine epsilon the stop tests use.
const EPS: f64 = 2.220_446_049_250_313e-16;
/// The ratio beyond which a value counts as negligible next to another.
const NEGLIGIBLE: f64 = 1e17;
/// The largest number of rotations of one diagonalisation.
const MAX_ROTATIONS: usize = 200;

/// A 3x3 matrix, row-major.
pub type Matrix3 = [[f64; 3]; 3];

/// The identity matrix.
pub const IDENTITY3: Matrix3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// The product `a * b`.
#[must_use]
pub fn mul3(a: &Matrix3, b: &Matrix3) -> Matrix3 {
    let mut out = [[0.0; 3]; 3];
    for (r, row) in out.iter_mut().enumerate() {
        for (c, v) in row.iter_mut().enumerate() {
            *v = (0..3).map(|k| a[r][k] * b[k][c]).sum();
        }
    }
    out
}

/// The transpose.
#[must_use]
pub fn transpose3(a: &Matrix3) -> Matrix3 {
    let mut out = [[0.0; 3]; 3];
    for (r, row) in out.iter_mut().enumerate() {
        for (c, v) in row.iter_mut().enumerate() {
            *v = a[c][r];
        }
    }
    out
}

/// An inertia tensor about some origin, in the tensor convention.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct InertiaTensor {
    /// The symmetric matrix.
    pub m: Matrix3,
}

impl InertiaTensor {
    /// The zero tensor.
    pub const ZERO: Self = Self { m: [[0.0; 3]; 3] };

    /// A tensor from the moments (`xx`, `yy`, `zz`) and the stored, already negated,
    /// products in the order `xy`, `xz`, `yz`.
    #[must_use]
    pub const fn from_parts(diagonal: [f64; 3], products: [f64; 3]) -> Self {
        let [xx, yy, zz] = diagonal;
        let [xy, xz, yz] = products;
        Self {
            m: [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]],
        }
    }

    /// The tensor of a unit point mass at `p` about the origin: `y² + z²`, `x² + z²`,
    /// `x² + y²` on the diagonal and `−x·y`, `−x·z`, `−y·z` off it.
    #[must_use]
    pub fn of_point(p: [f64; 3]) -> Self {
        let [x, y, z] = p;
        Self::from_parts(
            [y * y + z * z, x * x + z * z, x * x + y * y],
            [-x * y, -x * z, -y * z],
        )
    }

    /// The six values in the stored order `xx, yy, zz, yz, xz, xy`.
    #[must_use]
    pub const fn stored(&self) -> [f64; 6] {
        [
            self.m[0][0],
            self.m[1][1],
            self.m[2][2],
            self.m[1][2],
            self.m[0][2],
            self.m[0][1],
        ]
    }

    /// The sum of two tensors about the same origin.
    #[must_use]
    pub fn add(&self, other: &Self) -> Self {
        let mut out = *self;
        for r in 0..3 {
            for c in 0..3 {
                out.m[r][c] += other.m[r][c];
            }
        }
        out
    }

    /// The tensor scaled by `k`.
    #[must_use]
    pub fn scaled(&self, k: f64) -> Self {
        let mut out = *self;
        for row in &mut out.m {
            for v in row {
                *v *= k;
            }
        }
        out
    }

    /// The parallel-axis shift: subtracts the point tensor of `p` times `mass`. A tensor
    /// about the origin of a body whose centre of mass is `p` becomes the tensor about `p`.
    #[must_use]
    pub fn translated_by(&self, p: [f64; 3], mass: f64) -> Self {
        self.add(&Self::of_point(p).scaled(-mass))
    }

    /// The tensor seen in a frame rotated by `r` (columns are the new frame's axes in the
    /// old frame): `r * I * rᵀ` maps a tensor of the rotated body into the old frame.
    #[must_use]
    pub fn rotated(&self, r: &Matrix3) -> Self {
        Self {
            m: mul3(&mul3(r, &self.m), &transpose3(r)),
        }
    }

    /// The Jacobi diagonalisation: the diagonalised tensor and the accumulated rotation
    /// whose columns are the principal axes in the diagonal's order.
    #[must_use]
    pub fn diagonalize(&self) -> (Self, Matrix3) {
        let mut a = self.m;
        let mut v = IDENTITY3;
        for _ in 0..MAX_ROTATIONS {
            // The pivot: xz unless |xy| is larger (xz wins a tie), then yz only when it is
            // strictly larger than the pick.
            let (mut p, mut q) = if a[0][2].abs() >= a[0][1].abs() {
                (0, 2)
            } else {
                (0, 1)
            };
            if a[1][2].abs() > a[p][q].abs() {
                (p, q) = (1, 2);
            }
            let d = a[p][p] - a[q][q];
            let o = 2.0 * a[p][q];
            let e = (a[p][p] + a[q][q]) * EPS;
            if (d.abs() < e && o.abs() < e) || o.abs() * NEGLIGIBLE <= d.abs() {
                break;
            }
            let ratio = d / o;
            let t = if ratio.abs() <= 1e9 {
                let sign = if ratio < 0.0 { -1.0 } else { 1.0 };
                sign / (ratio.abs() + (ratio * ratio + 1.0).sqrt())
            } else {
                1.0 / (2.0 * ratio)
            };
            let c = 1.0 / (t * t + 1.0).sqrt();
            if 1.0 - c < EPS {
                break;
            }
            let mut rot = IDENTITY3;
            rot[p][p] = c;
            rot[q][q] = c;
            rot[q][p] = c * t;
            rot[p][q] = -c * t;
            v = mul3(&v, &rot);
            a = mul3(&mul3(&transpose3(&rot), &a), &rot);
        }
        a[0][1] = 0.0;
        a[1][0] = 0.0;
        a[0][2] = 0.0;
        a[2][0] = 0.0;
        a[1][2] = 0.0;
        a[2][1] = 0.0;
        (Self { m: a }, v)
    }

    /// The principal moments in the diagonal's natural order and the principal axes (the
    /// columns of the accumulated rotation, as vectors).
    #[must_use]
    pub fn principals(&self) -> ([f64; 3], [[f64; 3]; 3]) {
        let (d, v) = self.diagonalize();
        let moments = [d.m[0][0], d.m[1][1], d.m[2][2]];
        let axes = [
            [v[0][0], v[1][0], v[2][0]],
            [v[0][1], v[1][1], v[2][1]],
            [v[0][2], v[1][2], v[2][2]],
        ];
        (moments, axes)
    }
}

/// The radius of gyration of each principal moment about a mass: `√(|I| / |m|)`, or the
/// largest finite double when `|I|` is strictly greater than `|m|·10¹⁷`. Zero mass with a
/// zero moment gives NaN (0/0).
#[must_use]
pub fn radii_of_gyration(moments: [f64; 3], mass: f64) -> [f64; 3] {
    moments.map(|i| {
        if i.abs() > mass.abs() * NEGLIGIBLE {
            f64::MAX
        } else {
            (i.abs() / mass.abs()).sqrt()
        }
    })
}

/// The arc cosine clamped the reference's way: 0 at 1 or more, π at −1 or less.
fn clamped_acos(c: f64) -> f64 {
    if c >= 1.0 {
        0.0
    } else if c <= -1.0 {
        std::f64::consts::PI
    } else {
        c.acos()
    }
}

fn rot_x(a: f64) -> Matrix3 {
    let (s, c) = a.sin_cos();
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

fn rot_y(a: f64) -> Matrix3 {
    let (s, c) = a.sin_cos();
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}

/// The three angles (radians) that decompose a principal-axes matrix (axes as columns)
/// about X, then Y, then Z.
///
/// 1. `rx` has the cosine `m22 / √(m22² + m12²)`, positive when `m12 ≥ 0`; it is 0, and no
///    rotation is applied, when `|m22| ≥ √(m22² + m12²)·10¹⁷`. Otherwise the matrix is
///    premultiplied by the rotation of `rx` about X.
/// 2. `ry = acos(m22)`, positive when `−m02 ≥ 0`; premultiply by the rotation about Y.
/// 3. `rz = acos(m00)`, positive when `−m10 ≥ 0`.
#[must_use]
pub fn principal_rotations(axes_as_columns: &Matrix3) -> [f64; 3] {
    let mut m = *axes_as_columns;
    let hyp = (m[2][2] * m[2][2] + m[1][2] * m[1][2]).sqrt();
    let rx = if m[2][2].abs() >= hyp * NEGLIGIBLE {
        0.0
    } else {
        let a = clamped_acos(m[2][2] / hyp);
        let a = if m[1][2] >= 0.0 { a } else { -a };
        m = mul3(&rot_x(a), &m);
        a
    };
    let ry = {
        let a = clamped_acos(m[2][2]);
        if -m[0][2] >= 0.0 { a } else { -a }
    };
    m = mul3(&rot_y(ry), &m);
    let rz = {
        let a = clamped_acos(m[0][0]);
        if -m[1][0] >= 0.0 { a } else { -a }
    };
    [rx, ry, rz]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn point_tensor_negates_the_products() {
        let t = InertiaTensor::of_point([1.0, 2.0, 3.0]);
        assert_eq!(t.stored(), [13.0, 10.0, 5.0, -6.0, -3.0, -2.0]);
    }

    #[test]
    fn parallel_axis_round_trip() {
        let about_c = InertiaTensor::from_parts([4.0, 5.0, 6.0], [0.5, -0.25, 0.75]);
        let c = [1.0, -2.0, 0.5];
        let mass = 3.0;
        let about_origin = about_c.add(&InertiaTensor::of_point(c).scaled(mass));
        let back = about_origin.translated_by(c, mass);
        for r in 0..3 {
            for k in 0..3 {
                assert!(near(back.m[r][k], about_c.m[r][k], 1e-12));
            }
        }
    }

    #[test]
    fn a_diagonal_tensor_needs_no_rotation() {
        let t = InertiaTensor::from_parts([3.0, 1.0, 2.0], [0.0, 0.0, 0.0]);
        let (moments, axes) = t.principals();
        // Natural order, not sorted.
        assert_eq!(moments, [3.0, 1.0, 2.0]);
        assert_eq!(axes, [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
    }

    #[test]
    fn diagonalisation_reconstructs_the_tensor() {
        let t = InertiaTensor::from_parts([10.0, 8.0, 6.0], [-1.0, 0.5, -2.0]);
        let (d, v) = t.diagonalize();
        let rebuilt = mul3(&mul3(&v, &d.m), &transpose3(&v));
        for r in 0..3 {
            for k in 0..3 {
                // The rotation loop stops once a rotation is below machine precision, so
                // the result is good to about 1e-8 relative, like the reference.
                assert!(near(rebuilt[r][k], t.m[r][k], 1e-7), "{r}{k}");
            }
        }
        // The axes are orthonormal.
        let vtv = mul3(&transpose3(&v), &v);
        for (r, row) in vtv.iter().enumerate() {
            for (k, v) in row.iter().enumerate() {
                assert!(near(*v, f64::from(u8::from(r == k)), 1e-12));
            }
        }
        // Off-diagonal entries are exactly zero.
        assert_eq!(d.m[0][1], 0.0);
        assert_eq!(d.m[0][2], 0.0);
        assert_eq!(d.m[1][2], 0.0);
    }

    #[test]
    fn a_single_xy_product_rotates_in_the_xy_plane() {
        // xx = yy, xy = −1: d = 0, so the ratio is zero, its sign counts as positive and
        // t = 1: one rotation of 45° about Z.
        let t = InertiaTensor::from_parts([2.0, 2.0, 5.0], [-1.0, 0.0, 0.0]);
        let (moments, axes) = t.principals();
        assert!(near(moments[0], 1.0, 1e-12));
        assert!(near(moments[1], 3.0, 1e-12));
        assert_eq!(moments[2], 5.0);
        let h = std::f64::consts::FRAC_1_SQRT_2;
        assert!(near(axes[0][0], h, 1e-12) && near(axes[0][1], h, 1e-12));
        assert!(near(axes[1][0], -h, 1e-12) && near(axes[1][1], h, 1e-12));
    }

    #[test]
    fn radii_follow_the_mass_rules() {
        let r = radii_of_gyration([4.0, 9.0, 0.0], 1.0);
        assert_eq!(r, [2.0, 3.0, 0.0]);
        let zero = radii_of_gyration([0.0, 1.0, 0.0], 0.0);
        assert!(zero[0].is_nan());
        assert_eq!(zero[1], f64::MAX);
        assert!(zero[2].is_nan());
    }

    #[test]
    fn rotations_of_the_identity_are_zero() {
        assert_eq!(principal_rotations(&IDENTITY3), [0.0, 0.0, 0.0]);
    }

    #[test]
    fn rotations_recover_a_rotation_about_x() {
        // The angles undo the rotation: premultiplying by them gives the identity.
        let m = rot_x(0.3);
        let [rx, ry, rz] = principal_rotations(&m);
        assert!(near(rx, -0.3, 1e-12));
        assert!(near(ry, 0.0, 1e-7));
        assert!(near(rz, 0.0, 1e-7));
        let m = rot_x(-0.7);
        let [rx, _, _] = principal_rotations(&m);
        assert!(near(rx, 0.7, 1e-12));
    }

    #[test]
    fn rotations_recover_a_rotation_about_z() {
        let (s, c) = 0.4f64.sin_cos();
        let m = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]];
        let [rx, ry, rz] = principal_rotations(&m);
        assert_eq!(rx, 0.0);
        assert_eq!(ry, 0.0);
        // −m10 = −sin(0.4) < 0, so the angle is negative.
        assert!(near(rz, -0.4, 1e-12));
    }
}
