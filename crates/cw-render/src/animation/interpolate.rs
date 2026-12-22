//! In-between transforms of animation actions.
//!
//! An action's progress is linear in time ([`normalized_time`]); the in-between matrix of a
//! transform action is [`interpolate`]d from its start matrix to its end matrix: rotation by
//! shortest-arc quaternion slerp, translation and per-column scale linearly. All arithmetic
//! is in `f64`; the thresholds are the single-precision epsilons the original uses.

use cw_math::{Matrix4, Vector3};

/// Single-precision machine epsilon, the trace threshold of the reflected-matrix path.
pub const FLT_EPSILON: f64 = 1.192_092_895_507_812_5e-7;

/// Threshold of the slerp's linear fallback and of the renormalisation test.
pub const SLERP_EPSILON: f64 = 1.192_092_895_507_812_5e-6;

/// Progress of an action at time `t`: 0 before `start`, 1 at or after `end`, linear in
/// between. A zero-length action jumps from 0 to 1 at its start.
#[must_use]
pub fn normalized_time(t: f64, start: f64, end: f64) -> f64 {
    if t < start {
        0.0
    } else if t >= end {
        1.0
    } else {
        (t - start) / (end - start)
    }
}

/// A quaternion `(x, y, z, w)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quaternion {
    /// X.
    pub x: f64,
    /// Y.
    pub y: f64,
    /// Z.
    pub z: f64,
    /// W (scalar part).
    pub w: f64,
}

impl Quaternion {
    /// The identity rotation.
    pub const IDENTITY: Quaternion = Quaternion {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        w: 1.0,
    };

    fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z + self.w * o.w
    }

    fn norm_squared(self) -> f64 {
        self.dot(self)
    }

    /// Normalised; a zero quaternion becomes the identity.
    #[must_use]
    pub fn normalized(self) -> Self {
        let n = self.norm_squared().sqrt();
        if n == 0.0 {
            return Self::IDENTITY;
        }
        Self {
            x: self.x / n,
            y: self.y / n,
            z: self.z / n,
            w: self.w / n,
        }
    }

    /// The rotation matrix: exactly `(0, 0, 0, 1)` gives the identity, otherwise the
    /// standard formula with `s = 2 / |q|²`.
    #[must_use]
    pub fn to_rotation(self) -> [[f64; 3]; 3] {
        if self == Self::IDENTITY {
            return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        }
        let s = 2.0 / self.norm_squared();
        let (x, y, z, w) = (self.x, self.y, self.z, self.w);
        let (xs, ys, zs) = (x * s, y * s, z * s);
        let (wx, wy, wz) = (w * xs, w * ys, w * zs);
        let (xx, xy, xz) = (x * xs, x * ys, x * zs);
        let (yy, yz, zz) = (y * ys, y * zs, z * zs);
        [
            [1.0 - (yy + zz), xy - wz, xz + wy],
            [xy + wz, 1.0 - (xx + zz), yz - wx],
            [xz - wy, yz + wx, 1.0 - (xx + yy)],
        ]
    }
}

/// Quaternion of a 3×3 matrix by the trace method: `trace > threshold` takes the scalar
/// branch, otherwise the largest diagonal entry is chosen with the cyclic index table
/// `1, 2, 0`.
fn quaternion_from_matrix(m: &[[f64; 3]; 3], threshold: f64) -> Quaternion {
    let trace = m[0][0] + m[1][1] + m[2][2];
    if trace > threshold {
        let s = (trace + 1.0).sqrt();
        let w = s * 0.5;
        let s = 0.5 / s;
        Quaternion {
            x: (m[2][1] - m[1][2]) * s,
            y: (m[0][2] - m[2][0]) * s,
            z: (m[1][0] - m[0][1]) * s,
            w,
        }
    } else {
        const NEXT: [usize; 3] = [1, 2, 0];
        let mut i = 0;
        if m[1][1] > m[0][0] {
            i = 1;
        }
        if m[2][2] > m[i][i] {
            i = 2;
        }
        let j = NEXT[i];
        let k = NEXT[j];
        let mut q = [0.0f64; 3];
        let radicand = (m[i][i] - (m[j][j] + m[k][k])) + 1.0;
        if radicand <= 0.0 {
            // Degenerate (zero or reflected) block: no rotation can be read from it.
            return Quaternion::IDENTITY;
        }
        let s = radicand.sqrt();
        q[i] = s * 0.5;
        let s = 0.5 / s;
        let w = (m[k][j] - m[j][k]) * s;
        q[j] = (m[j][i] + m[i][j]) * s;
        q[k] = (m[k][i] + m[i][k]) * s;
        Quaternion {
            x: q[0],
            y: q[1],
            z: q[2],
            w,
        }
    }
}

/// Spherical interpolation along the shortest arc with zero extra spins.
#[must_use]
pub fn slerp(a: Quaternion, b: Quaternion, t: f64) -> Quaternion {
    let d = a.dot(b);
    let ad = d.abs();
    let (w0, mut w1) = if (1.0 - ad).abs() >= SLERP_EPSILON {
        let theta = ad.acos();
        let st = theta.sin();
        (((1.0 - t) * theta).sin() / st, (t * theta).sin() / st)
    } else {
        (1.0 - t, t)
    };
    if d < 0.0 {
        w1 = -w1;
    }
    let mut q = Quaternion {
        x: w0 * a.x + w1 * b.x,
        y: w0 * a.y + w1 * b.y,
        z: w0 * a.z + w1 * b.z,
        w: w0 * a.w + w1 * b.w,
    };
    if (q.norm_squared() - 1.0).abs() >= SLERP_EPSILON {
        q = q.normalized();
    }
    q
}

fn block3(m: &Matrix4) -> [[f64; 3]; 3] {
    [
        [m.m[0][0], m.m[0][1], m.m[0][2]],
        [m.m[1][0], m.m[1][1], m.m[1][2]],
        [m.m[2][0], m.m[2][1], m.m[2][2]],
    ]
}

fn column_lengths(b: &[[f64; 3]; 3]) -> [f64; 3] {
    core::array::from_fn(|c| (b[0][c] * b[0][c] + b[1][c] * b[1][c] + b[2][c] * b[2][c]).sqrt())
}

fn det3(b: &[[f64; 3]; 3]) -> f64 {
    b[0][0] * (b[1][1] * b[2][2] - b[1][2] * b[2][1])
        - b[0][1] * (b[1][0] * b[2][2] - b[1][2] * b[2][0])
        + b[0][2] * (b[1][0] * b[2][1] - b[1][1] * b[2][0])
}

fn unit_columns(b: &[[f64; 3]; 3], len: &[f64; 3]) -> [[f64; 3]; 3] {
    let mut out = *b;
    for (c, l) in len.iter().enumerate() {
        if *l != 0.0 {
            for row in &mut out {
                row[c] /= l;
            }
        }
    }
    out
}

/// The in-between transform of `a` → `b` at progress `t`:
///
/// 1. column scales of both 3×3 blocks;
/// 2. with `det(a) > 0` both blocks are column-normalised before conversion to quaternions;
///    otherwise the raw blocks are converted with the single-precision trace threshold;
/// 3. shortest-arc slerp;
/// 4. back to a rotation matrix;
/// 5. `det(a) ≥ 0`: each column scaled by the linear blend of the two column scales;
///    `det(a) < 0`: the third column negated, no scale blend;
/// 6. linear translation.
#[must_use]
pub fn interpolate(a: &Matrix4, b: &Matrix4, t: f64) -> Matrix4 {
    let ba = block3(a);
    let bb = block3(b);
    let sa = column_lengths(&ba);
    let sb = column_lengths(&bb);
    let det_a = det3(&ba);
    let (qa, qb) = if det_a > 0.0 {
        (
            quaternion_from_matrix(&unit_columns(&ba, &sa), 0.0).normalized(),
            quaternion_from_matrix(&unit_columns(&bb, &sb), 0.0).normalized(),
        )
    } else {
        (
            quaternion_from_matrix(&ba, FLT_EPSILON).normalized(),
            quaternion_from_matrix(&bb, FLT_EPSILON).normalized(),
        )
    };
    let q = slerp(qa, qb, t);
    let mut r = q.to_rotation();
    if det_a >= 0.0 {
        for c in 0..3 {
            let s = sa[c] + (sb[c] - sa[c]) * t;
            for row in &mut r {
                row[c] *= s;
            }
        }
    } else {
        for row in &mut r {
            row[2] = -row[2];
        }
    }
    let ta = a.translation();
    let tb = b.translation();
    let tr = ta + (tb - ta) * t;
    let mut out = Matrix4::IDENTITY;
    for (i, row) in r.iter().enumerate() {
        out.m[i][..3].copy_from_slice(row);
    }
    out.set_translation(Vector3::new(tr.x, tr.y, tr.z));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: &Matrix4, b: &Matrix4, eps: f64) -> bool {
        a.m.iter()
            .flatten()
            .zip(b.m.iter().flatten())
            .all(|(x, y)| (x - y).abs() <= eps)
    }

    #[test]
    fn progress_is_linear_and_clamped() {
        assert_eq!(normalized_time(-1.0, 0.0, 2.0), 0.0);
        assert_eq!(normalized_time(1.0, 0.0, 2.0), 0.5);
        assert_eq!(normalized_time(2.0, 0.0, 2.0), 1.0);
        assert_eq!(normalized_time(3.0, 0.0, 2.0), 1.0);
        // Zero-length action jumps at its start.
        assert_eq!(normalized_time(0.999, 1.0, 1.0), 0.0);
        assert_eq!(normalized_time(1.0, 1.0, 1.0), 1.0);
    }

    #[test]
    fn endpoints_are_reproduced() {
        let a = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0));
        let b = Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::new(4.0, 0.0, 0.0)).unwrap();
        assert!(close(&interpolate(&a, &b, 0.0), &a, 1e-12));
        assert!(close(&interpolate(&a, &b, 1.0), &b, 1e-12));
    }

    #[test]
    fn halfway_rotation_is_the_half_angle() {
        let a = Matrix4::IDENTITY;
        let b = Matrix4::rotation_about_unit_axis(FRAC_PI_2, Vector3::Z);
        let mid = interpolate(&a, &b, 0.5);
        let expect = Matrix4::rotation_about_unit_axis(FRAC_PI_2 / 2.0, Vector3::Z);
        assert!(close(&mid, &expect, 1e-12));
    }

    #[test]
    fn rotations_take_the_short_way() {
        // 270° about Z is played as −90° by the slerp path.
        let b = Matrix4::rotation_about_unit_axis(1.5 * PI, Vector3::Z);
        let mid = interpolate(&Matrix4::IDENTITY, &b, 0.5);
        let expect = Matrix4::rotation_about_unit_axis(-PI / 4.0, Vector3::Z);
        assert!(close(&mid, &expect, 1e-12));
    }

    #[test]
    fn translation_and_scale_blend_linearly() {
        let mut b = Matrix4::from_translation(Vector3::new(10.0, 0.0, -4.0));
        for (r, row) in b.m.iter_mut().enumerate().take(3) {
            row[r] = 3.0;
        }
        let mid = interpolate(&Matrix4::IDENTITY, &b, 0.25);
        assert!((mid.m[0][0] - 1.5).abs() < 1e-12);
        assert!((mid.m[2][2] - 1.5).abs() < 1e-12);
        assert!((mid.m[0][3] - 2.5).abs() < 1e-12);
        assert!((mid.m[2][3] + 1.0).abs() < 1e-12);
    }

    #[test]
    fn mirrored_start_negates_the_third_column_without_scale_blend() {
        let mut a = Matrix4::IDENTITY;
        a.m[2][2] = -1.0;
        let mid = interpolate(&a, &a, 0.5);
        // The raw block has trace 1 > epsilon; the quaternion read from it is the identity,
        // and the third column is then negated: the mirror is reproduced.
        assert!(close(&mid, &a, 1e-12));
    }

    #[test]
    fn slerp_falls_back_to_linear_weights_for_close_quaternions() {
        let q = Quaternion {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            w: 1.0,
        };
        assert_eq!(slerp(q, q, 0.3), q);
    }
}
