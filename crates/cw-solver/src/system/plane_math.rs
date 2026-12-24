//! The plane geometry the closed-form solvers use, computed in the same order of
//! operations as the reference, so that a closed-form placement lands on the same bits.
//!
//! [`Mat2`] is a row-major 3×3 affine matrix acting on column vectors: `[m0 m1 m2; m3 m4
//! m5; m6 m7 m8]`, the translation in `m2` and `m5`.

use crate::geom::V2;

/// A row-major 3×3 affine matrix.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat2 {
    pub m: [f64; 9],
}

impl Mat2 {
    /// The identity.
    pub const IDENTITY: Self = Self {
        m: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    };

    /// The translation by `v`.
    #[must_use]
    pub fn translation(v: V2<f64>) -> Self {
        let mut r = Self::IDENTITY;
        r.m[2] = v.x;
        r.m[5] = v.y;
        r
    }

    /// The frame with origin `o` and axes `x` and `y` (the axes as columns).
    #[must_use]
    pub fn frame(o: V2<f64>, x: V2<f64>, y: V2<f64>) -> Self {
        Self {
            m: [x.x, y.x, o.x, x.y, y.y, o.y, 0.0, 0.0, 1.0],
        }
    }

    /// The rotation by `angle` about `p`: the translation by −`p`, then the rotation, then
    /// the translation by `p`, each composed as a full product.
    #[must_use]
    pub fn rotation(angle: f64, p: V2<f64>) -> Self {
        let mut this = Self::IDENTITY;
        this.m[5] = -p.y;
        this.m[2] = -p.x;
        let (c, s) = (angle.cos(), angle.sin());
        let rot = Self {
            m: [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0],
        };
        this = rot.mul(&this);
        let back = Self {
            m: [1.0, 0.0, p.x, 0.0, 1.0, p.y, 0.0, 0.0, 1.0],
        };
        back.mul(&this)
    }

    /// The product `self · b`.
    #[must_use]
    pub fn mul(&self, b: &Self) -> Self {
        let a = &self.m;
        let b = &b.m;
        Self {
            m: [
                a[1] * b[3] + a[0] * b[0] + a[2] * b[6],
                b[1] * a[0] + b[4] * a[1] + b[7] * a[2],
                b[2] * a[0] + b[5] * a[1] + b[8] * a[2],
                a[4] * b[3] + a[3] * b[0] + a[5] * b[6],
                a[4] * b[4] + a[3] * b[1] + b[7] * a[5],
                a[4] * b[5] + a[3] * b[2] + b[8] * a[5],
                b[0] * a[6] + a[7] * b[3] + a[8] * b[6],
                b[4] * a[7] + b[1] * a[6] + b[7] * a[8],
                b[5] * a[7] + b[2] * a[6] + b[8] * a[8],
            ],
        }
    }

    /// The inverse: the affine formula when the bottom row is within `1e-9` of `[0 0 1]`,
    /// otherwise the general adjugate one.
    #[must_use]
    pub fn inverse(&self) -> Self {
        let m = &self.m;
        if 1e-9 < m[6].abs() || 1e-9 < m[7].abs() || 1e-9 < (1.0 - m[8]).abs() {
            let (a0, a1, a2) = (m[0], m[1], m[2]);
            let (a3, a4, a5) = (m[3], m[4], m[5]);
            let (a6, a7, a8) = (m[6], m[7], m[8]);
            let c0 = a4 * a8 - a5 * a7;
            let c1 = a1 * a8 - a2 * a7;
            let c2 = a1 * a5 - a2 * a4;
            let k = 1.0 / ((c0 * a0 - c1 * a3) + c2 * a6);
            return Self {
                m: [
                    k * c0,
                    -c1 * k,
                    k * c2,
                    -(a3 * a8 - a5 * a6) * k,
                    (a0 * a8 - a2 * a6) * k,
                    -(a0 * a5 - a3 * a2) * k,
                    (a3 * a7 - a4 * a6) * k,
                    -(a0 * a7 - a1 * a6) * k,
                    (a0 * a4 - a3 * a1) * k,
                ],
            };
        }
        let d = 1.0 / (m[0] * m[4] - m[1] * m[3]);
        let i10 = -m[3] * d;
        let i01 = -m[1] * d;
        let i11 = d * m[0];
        let i00 = d * m[4];
        Self {
            m: [
                i00,
                i01,
                -i00 * m[2] - i01 * m[5],
                i10,
                i11,
                -i10 * m[2] - i11 * m[5],
                0.0,
                0.0,
                1.0,
            ],
        }
    }

    /// The image of point `p`.
    #[must_use]
    pub fn point(&self, p: V2<f64>) -> V2<f64> {
        let m = &self.m;
        let mut x = m[1] * p.y + m[0] * p.x + m[2];
        let mut y = m[3] * p.x + m[4] * p.y + m[5];
        if m[6] != 0.0 || m[7] != 0.0 || m[8] != 1.0 {
            let k = 1.0 / (m[7] * p.y + m[6] * p.x + m[8]);
            x *= k;
            y *= k;
        }
        V2::new(x, y)
    }

    /// The image of vector `v` (the linear part only).
    #[must_use]
    pub fn vector(&self, v: V2<f64>) -> V2<f64> {
        let m = &self.m;
        V2::new(v.y * m[1] + v.x * m[0], v.y * m[4] + v.x * m[3])
    }
}

/// `v` scaled to unit length (zero stays zero).
#[must_use]
pub fn normal(v: V2<f64>) -> V2<f64> {
    crate::angle::normal(v)
}

/// The unit vector a quarter turn counter-clockwise from `v`.
#[must_use]
pub fn perp(v: V2<f64>) -> V2<f64> {
    let (x, y) = (v.x, v.y);
    let l = (x * x + -y * -y).sqrt();
    let k = if l != 0.0 { 1.0 / l } else { 0.0 };
    V2::new(-y * k, x * k)
}

/// The angle from `a` to `b` (see [`crate::angle::angle_to`]).
#[must_use]
pub fn angle_to(a: V2<f64>, b: V2<f64>, signed: bool, lin: f64) -> f64 {
    crate::angle::angle_to(a, b, signed, lin)
}

/// The cross product `a × b`.
#[must_use]
pub fn cross(a: V2<f64>, b: V2<f64>) -> f64 {
    b.y * a.x - a.y * b.x
}

/// Whether `v` is no longer than `tol`.
#[must_use]
pub fn is_zero_length(v: V2<f64>, tol: f64) -> bool {
    v.y * v.y + v.x * v.x <= tol * tol
}

/// Whether points `a` and `b` are within `lin` of each other.
#[must_use]
pub fn same_point(a: V2<f64>, b: V2<f64>, lin: f64) -> bool {
    (a.y - b.y) * (a.y - b.y) + (a.x - b.x) * (a.x - b.x) <= lin * lin
}

/// How [`angle_rotation`] ends: the rotation found, both vectors zero, or one zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AngleRotation {
    /// The rotation was found.
    Solved(Mat2),
    /// Both vectors are zero (within the angular tolerance): the angle says nothing.
    Redundant,
    /// One vector is zero: no rotation can give the angle.
    Inconsistent,
}

/// The rotation about `c` that, applied to the body carrying `v2`, gives the angle `a`
/// between `v1` and `v2`.
///
/// `kind` is the angle's stored kind (2: either sense, 3: directed), `direct` (set for
/// every kind but 3) meets a value that is not a multiple of π by one rotation, and
/// `v1_first` orders the cross product that picks the sense for a directed angle. `lin`
/// and `ang` are the linear and angular tolerances.
///
/// - When `a` is a multiple of π, the angle may take either sense, and `v1` and `v2` are
///   already parallel, nothing moves.
/// - Otherwise the rotation that turns `v2` onto `v1` is found, then composed with the
///   rotation by `a`. When `a` is (within `ang`) a whole turn, the alignment alone is
///   kept, unless either sense is allowed.
/// - When the angle may take either sense, or the value is not a multiple of π and
///   `direct` is unset, two candidates are made, by `a` and by −`a` (by `a` + π when
///   `a` is a multiple of π). A directed angle picks by the sign of `a` wrapped to
///   (−π, π] and the sign of the cross product; any other picks the one that turns `v1`
///   least, the first on a tie.
/// - A centre other than the origin conjugates the rotation by the translation to it.
#[allow(clippy::too_many_arguments)]
#[must_use]
pub fn angle_rotation(
    c: V2<f64>,
    v1: V2<f64>,
    v2: V2<f64>,
    a: f64,
    direct: bool,
    kind: i32,
    v1_first: bool,
    lin: f64,
    ang: f64,
) -> AngleRotation {
    use std::f64::consts::{PI, TAU};

    use super::edges::multiple_of_pi;

    let z1 = is_zero_length(v1, ang);
    let z2 = is_zero_length(v2, ang);
    if z1 && z2 {
        return AngleRotation::Redundant;
    }
    if z1 || z2 {
        return AngleRotation::Inconsistent;
    }
    if multiple_of_pi(a, ang) && kind == 2 && multiple_of_pi(angle_to(v1, v2, false, lin), ang) {
        return AngleRotation::Solved(Mat2::IDENTITY);
    }
    let u1 = normal(v1);
    let u2 = normal(v2);
    let origin = V2::new(0.0, 0.0);
    let r1 = Mat2::frame(origin, u1, perp(u1));
    let r2i = Mat2::frame(origin, u2, perp(u2)).inverse();
    let r = a % TAU;
    let whole_turn = r.abs() < ang || (r.abs() - TAU).abs() < ang;
    let both = kind == 2 || (!whole_turn && !direct && !multiple_of_pi(a, ang));
    let m = if !both {
        if whole_turn {
            r1.mul(&r2i)
        } else {
            Mat2::rotation(a, origin).mul(&r1.mul(&r2i))
        }
    } else {
        let a2 = if multiple_of_pi(a, ang) { a + PI } else { -a };
        let first = Mat2::rotation(a, origin).mul(&r1.mul(&r2i));
        let second = Mat2::rotation(a2, origin).mul(&r1.mul(&r2i));
        let take_second = if kind == 3 {
            let w = first.vector(v2);
            let x = if v1_first { cross(v1, w) } else { cross(w, v1) };
            let wrap = |r: f64| {
                let mut n = r;
                if r < 0.0 {
                    n = TAU - r.abs();
                }
                if n > PI {
                    n -= TAU;
                }
                n
            };
            if wrap(r) >= 0.0 && x >= 0.0 {
                false
            } else {
                wrap(r) > 0.0 || x > 0.0
            }
        } else {
            let t1 = angle_to(first.vector(v1), v1, false, lin);
            let t2 = angle_to(second.vector(v1), v1, false, lin);
            t2 < t1
        };
        if take_second { second } else { first }
    };
    if same_point(c, origin, lin) {
        return AngleRotation::Solved(m);
    }
    let back = Mat2::translation(V2::new(-c.x, -c.y));
    let to = Mat2::translation(c);
    AngleRotation::Solved(to.mul(&m).mul(&back))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_about_a_point_keeps_the_point() {
        let p = V2::new(1.5, -2.0);
        let r = Mat2::rotation(0.7, p);
        let q = r.point(p);
        assert!((q.x - p.x).abs() < 1e-15 && (q.y - p.y).abs() < 1e-15);
        let v = r.vector(V2::new(1.0, 0.0));
        assert!((v.x - 0.7f64.cos()).abs() < 1e-15 && (v.y - 0.7f64.sin()).abs() < 1e-15);
    }

    #[test]
    fn inverse_undoes_an_affine_matrix() {
        let m = Mat2::rotation(1.1, V2::new(3.0, 4.0)).mul(&Mat2::translation(V2::new(-2.0, 0.5)));
        let i = m.inverse().mul(&m);
        assert!(
            i.m.iter()
                .zip(Mat2::IDENTITY.m.iter())
                .all(|(a, b)| (a - b).abs() <= 1e-14)
        );
    }

    #[test]
    fn the_angle_rotation_lands_on_the_references_bits() {
        // Either sense, 0.7 between (1, 0) and a direction at 100°: the reference turns
        // the second body to these exact entries (recorded from its run).
        let v1 = V2::new(1.0, 0.0);
        let v2 = V2::new(
            f64::from_bits(0xbfc6_3a1a_7e0b_7388),
            f64::from_bits(0x3fef_838b_8c81_1c17),
        );
        let AngleRotation::Solved(m) =
            angle_rotation(V2::new(0.0, 0.0), v1, v2, 0.7, true, 2, true, 1e-6, 1e-6)
        else {
            panic!("not solved");
        };
        let bits: Vec<u64> = m.m.iter().map(|x| x.to_bits()).collect();
        assert_eq!(
            bits[..5],
            [
                0x3fe0_0d3f_5939_2042,
                0x3feb_aed0_af6f_84a7,
                0,
                0xbfeb_aed0_af6f_84a8,
                0x3fe0_0d3f_5939_2040
            ]
        );
    }

    #[test]
    fn a_zero_vector_gives_no_rotation() {
        let z = V2::new(0.0, 0.0);
        let x = V2::new(1.0, 0.0);
        assert_eq!(
            angle_rotation(z, z, z, 0.5, true, 0, false, 1e-6, 1e-6),
            AngleRotation::Redundant
        );
        assert_eq!(
            angle_rotation(z, x, z, 0.5, true, 0, false, 1e-6, 1e-6),
            AngleRotation::Inconsistent
        );
    }
}
