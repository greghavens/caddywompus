//! Euler-angle rotation matrices for the 24 post conventions (`EULER_XZX_S` = 0 …
//! `EULER_YXZ_R` = 23), built with Ken Shoemake's encoding: a first axis, a parity, a
//! repetition flag and a static or rotating frame. Angles are radians; positive rotations are
//! right-handed; matrices act on column vectors.

/// Rotation matrix (rows) of an Euler convention and its three angles, `None` for a convention
/// outside 0..24.
#[must_use]
pub fn euler_matrix(convention: i32, angles: [f64; 3]) -> Option<[[f64; 3]; 3]> {
    // (first axis, odd parity, repeated axis, rotating frame) by convention number.
    const ORDERS: [(usize, bool, bool, bool); 24] = [
        (0, true, true, false),
        (1, true, true, false),
        (2, true, true, false),
        (0, true, true, true),
        (1, true, true, true),
        (2, true, true, true),
        (0, true, false, false),
        (1, true, false, false),
        (2, true, false, false),
        (0, true, false, true),
        (1, true, false, true),
        (2, true, false, true),
        (0, false, true, false),
        (1, false, true, false),
        (2, false, true, false),
        (0, false, true, true),
        (1, false, true, true),
        (2, false, true, true),
        (0, false, false, false),
        (1, false, false, false),
        (2, false, false, false),
        (0, false, false, true),
        (1, false, false, true),
        (2, false, false, true),
    ];
    const NEXT: [usize; 4] = [1, 2, 0, 1];
    let &(i, odd, repeated, rotating) = ORDERS.get(usize::try_from(convention).ok()?)?;
    let n = usize::from(odd);
    let j = NEXT[i + n];
    let k = NEXT[i + 1 - n];
    let [mut x, mut y, mut z] = angles;
    if rotating {
        std::mem::swap(&mut x, &mut z);
    }
    if odd {
        x = -x;
        y = -y;
        z = -z;
    }
    let (si, ci) = x.sin_cos();
    let (sj, cj) = y.sin_cos();
    let (sh, ch) = z.sin_cos();
    let (cc, cs, sc, ss) = (ci * ch, ci * sh, si * ch, si * sh);
    let mut m = [[0.0; 3]; 3];
    if repeated {
        m[i][i] = cj;
        m[i][j] = sj * si;
        m[i][k] = sj * ci;
        m[j][i] = sj * sh;
        m[j][j] = -cj * ss + cc;
        m[j][k] = -cj * cs - sc;
        m[k][i] = -sj * ch;
        m[k][j] = cj * sc + cs;
        m[k][k] = cj * cc - ss;
    } else {
        m[i][i] = cj * ch;
        m[i][j] = sj * sc - cs;
        m[i][k] = sj * cc + ss;
        m[j][i] = cj * sh;
        m[j][j] = sj * ss + cc;
        m[j][k] = sj * cs - sc;
        m[k][i] = -sj;
        m[k][j] = cj * si;
        m[k][k] = cj * ci;
    }
    Some(m)
}

/// Rotation of spatial angles (a, b, c): about fixed X by a, then fixed Y by b, then fixed Z by
/// c (the rotating ZYX convention with the angles reversed).
#[must_use]
pub fn spatial_matrix(angles: [f64; 3]) -> [[f64; 3]; 3] {
    euler_matrix(21, [angles[2], angles[1], angles[0]]).unwrap_or([[0.0; 3]; 3])
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn rx(a: f64) -> [[f64; 3]; 3] {
        let (s, c) = a.sin_cos();
        [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
    }
    fn ry(a: f64) -> [[f64; 3]; 3] {
        let (s, c) = a.sin_cos();
        [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
    }
    fn rz(a: f64) -> [[f64; 3]; 3] {
        let (s, c) = a.sin_cos();
        [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    }
    fn mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
        let mut m = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] = (0..3).map(|k| a[i][k] * b[k][j]).sum();
            }
        }
        m
    }
    fn close(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> bool {
        (0..3).all(|i| (0..3).all(|j| (a[i][j] - b[i][j]).abs() < 1e-12))
    }

    #[test]
    fn static_and_rotating_orders() {
        let (a, b, c) = (0.3, -0.7, 1.1);
        // Static XYZ: fixed X, then fixed Y, then fixed Z.
        let m = euler_matrix(18, [a, b, c]).unwrap();
        assert!(close(m, mul(rz(c), mul(ry(b), rx(a)))));
        // Rotating ZYX: about Z, then the new Y, then the new X.
        let m = euler_matrix(21, [a, b, c]).unwrap();
        assert!(close(m, mul(rz(a), mul(ry(b), rx(c)))));
        // Rotating XYZ.
        let m = euler_matrix(11, [a, b, c]).unwrap();
        assert!(close(m, mul(rx(a), mul(ry(b), rz(c)))));
        // Rotating ZXZ.
        let m = euler_matrix(17, [a, b, c]).unwrap();
        assert!(close(m, mul(rz(a), mul(rx(b), rz(c)))));
        // Static ZYZ: fixed Z, fixed Y, fixed Z.
        let m = euler_matrix(2, [a, b, c]).unwrap();
        assert!(close(m, mul(rz(c), mul(ry(b), rz(a)))));
        assert!(euler_matrix(24, [a, b, c]).is_none());
        assert!(euler_matrix(-1, [a, b, c]).is_none());
    }

    #[test]
    fn spatial_angles_turn_about_fixed_axes() {
        let (a, b, c) = (0.2, 0.4, FRAC_PI_2);
        assert!(close(
            spatial_matrix([a, b, c]),
            mul(rz(c), mul(ry(b), rx(a)))
        ));
    }
}
