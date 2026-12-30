//! The ellipse through five points, and the kernel transforms it works in.
//!
//! The fit finds the plane of the points, maps them into that plane, solves for the conic
//! `x² + bxy + cy² + dx + ey + f = 0` through them, rotates it onto its axes and reads off
//! the centre, the major axis and the ratio of the axes. Each step keeps the kernel's
//! operation order, so the results match it bit for bit.
//!
//! - **Transforms** carry a scale, a 3×3 matrix (its rows the images of the axes), a
//!   translation and flags (rotation, reflection, shear, identity). A point maps to
//!   `scale·(p·M) + T`, a vector to `(v·M)·scale`; an identity transform (exactly the
//!   default one) leaves both as they are.
//! - **Products** of a row vector and a matrix, and of two matrices, sum each entry as
//!   `(k₀ + k₁) + k₂`, the first two terms taken as written below.

use cw_math::libm::{atan, cos, sin};

use super::cvec::{RESABS, RESMCH, RESNOR, biparallel, normalise};

type V = [f64; 3];
type M = [[f64; 3]; 3];

/// The flag bits of a transform with a shear.
const SHEAR: u8 = 0x30;
/// The flag bit of the identity transform.
const IDENTITY: u8 = 0x40;
/// The tolerance of each component when [`coordinate_transf`] compares its axes with the
/// world axes.
const AXIS_COMPONENT_TOLERANCE: f64 = 1e-11;
/// The tolerance of the squared distance in the same comparison, just under `1e-22`.
const AXIS_DISTANCE_SQ_TOLERANCE: f64 = f64::from_bits(0x3B5E_3920_1017_5EE5);
/// The smallest pivot the linear solve accepts.
const SMALLEST_PIVOT: f64 = 1e-13;

const IDENTITY_MATRIX: M = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// `p·M`, the row vector `p` times the matrix `m`.
fn row_times(p: V, m: &M) -> V {
    [
        (p[1] * m[1][0] + p[0] * m[0][0]) + p[2] * m[2][0],
        (p[1] * m[1][1] + p[0] * m[0][1]) + p[2] * m[2][1],
        (p[1] * m[1][2] + p[0] * m[0][2]) + p[2] * m[2][2],
    ]
}

/// The matrix product `a·b`.
fn mat_mul(a: &M, b: &M) -> M {
    let mut c = [[0.0; 3]; 3];
    for (i, row) in c.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            *v = (a[i][1] * b[1][j] + a[i][0] * b[0][j]) + a[i][2] * b[2][j];
        }
    }
    c
}

/// The transpose of `m`.
fn transpose(m: &M) -> M {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

/// A kernel transform.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transf {
    /// The uniform scale.
    pub scale: f64,
    /// The matrix, its rows the images of the axes.
    pub matrix: M,
    /// The translation.
    pub translation: V,
    /// Rotation (bits 0–1), reflection (2–3), shear (4–5) and identity (6).
    pub flags: u8,
}

impl Transf {
    /// The identity transform.
    #[must_use]
    pub fn identity() -> Self {
        Self {
            scale: 1.0,
            matrix: IDENTITY_MATRIX,
            translation: [0.0; 3],
            flags: IDENTITY,
        }
    }

    /// The transform of `matrix`, `translation` and `scale` with the given flags, marked
    /// the identity when it equals the identity exactly.
    #[must_use]
    pub fn new(
        matrix: M,
        translation: V,
        scale: f64,
        rotate: bool,
        reflect: bool,
        shear: bool,
    ) -> Self {
        let mut t = Self {
            scale,
            matrix,
            translation,
            flags: u8::from(rotate) | u8::from(reflect) << 2 | u8::from(shear) << 4,
        };
        if t.equals_identity() {
            t.flags |= IDENTITY;
        }
        t
    }

    /// Whether the scale, matrix and translation are exactly the identity's.
    fn equals_identity(&self) -> bool {
        self.scale == 1.0 && self.translation == [0.0; 3] && self.matrix == IDENTITY_MATRIX
    }

    fn is_identity(&self) -> bool {
        self.flags >= IDENTITY
    }

    /// The point `p` moved by the transform.
    #[must_use]
    pub fn point(&self, p: V) -> V {
        if self.is_identity() {
            return p;
        }
        let m = row_times(p, &self.matrix);
        [
            self.scale * m[0] + self.translation[0],
            self.scale * m[1] + self.translation[1],
            self.scale * m[2] + self.translation[2],
        ]
    }

    /// The vector `v` moved by the transform.
    #[must_use]
    pub fn vector(&self, v: V) -> V {
        if self.is_identity() {
            return v;
        }
        let m = row_times(v, &self.matrix);
        [m[0] * self.scale, m[1] * self.scale, m[2] * self.scale]
    }

    /// This transform followed by `then`.
    #[must_use]
    pub fn then(&self, then: &Self) -> Self {
        if self.is_identity() {
            return if then.is_identity() {
                Self::identity()
            } else {
                *then
            };
        }
        if then.is_identity() {
            return *self;
        }
        let matrix = mat_mul(&self.matrix, &then.matrix);
        let p = row_times(self.translation, &then.matrix);
        let translation = [
            then.scale * p[0] + then.translation[0],
            then.scale * p[1] + then.translation[1],
            then.scale * p[2] + then.translation[2],
        ];
        let shear = if (self.flags | then.flags) & SHEAR != 0 {
            0x10
        } else {
            0
        };
        let other =
            u8::from((self.flags | then.flags) & 0x3 != 0) | ((self.flags ^ then.flags) & 0xc);
        let mut t = Self {
            scale: self.scale * then.scale,
            matrix,
            translation,
            flags: other | shear,
        };
        if t.equals_identity() {
            t.flags |= IDENTITY;
        }
        t
    }

    /// The inverse of a transform without shear: the translation undone, then the
    /// transposed matrix at the reciprocal scale.
    ///
    /// The kernel inverts sheared transforms by a general matrix inverse and refuses
    /// singular ones; the transforms made here are rotations about a point, which are
    /// never sheared or singular.
    #[must_use]
    pub fn inverse(&self) -> Self {
        if self.is_identity() {
            return Self::identity();
        }
        let f = self.flags;
        let undo = Self::new(
            transpose(&self.matrix),
            [0.0; 3],
            1.0 / self.scale,
            f & 0x3 != 0,
            (f >> 2) & 0x3 != 0,
            (f >> 4) & 0x3 != 0,
        );
        let back = Self::new(
            IDENTITY_MATRIX,
            [
                -self.translation[0],
                -self.translation[1],
                -self.translation[2],
            ],
            1.0,
            false,
            false,
            false,
        );
        back.then(&undo)
    }
}

/// Whether each component of `a − b` lies within `1e-11` and the squared distance within
/// just under `1e-22`.
fn near_axis(a: V, b: V) -> bool {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    d.iter()
        .all(|&c| (-AXIS_COMPONENT_TOLERANCE..=AXIS_COMPONENT_TOLERANCE).contains(&c))
        && (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] <= AXIS_DISTANCE_SQ_TOLERANCE
}

/// The transform taking the world axes to the frame at `origin` with x axis `x` and the
/// y axis `y` made perpendicular to it, the z axis `x × y`.
#[must_use]
pub fn coordinate_transf(origin: V, x: V, y: V) -> Transf {
    let dot = (y[0] * x[0] + y[1] * x[1]) + y[2] * x[2];
    let y = normalise([y[0] - dot * x[0], y[1] - dot * x[1], y[2] - dot * x[2]]);
    let z = [
        x[1] * y[2] - x[2] * y[1],
        x[2] * y[0] - x[0] * y[2],
        x[0] * y[1] - x[1] * y[0],
    ];
    let rotate = !(near_axis(x, [1.0, 0.0, 0.0]) && near_axis(y, [0.0, 1.0, 0.0]));
    Transf::new(
        [x, y, z],
        [origin[0], origin[1], origin[2] - 0.0],
        1.0,
        rotate,
        false,
        false,
    )
}

/// The rotation by `angle` about the axis `axis` through the origin.
#[must_use]
pub fn rotate_transf(angle: f64, axis: V) -> Transf {
    let a = normalise(axis);
    let (s, c) = (sin(angle), cos(angle));
    let t = 1.0 - c;
    let (tx, ty, tz) = (t * a[0], t * a[1], t * a[2]);
    let matrix = [
        [tx * a[0] + c, tx * a[1] + s * a[2], tx * a[2] - s * a[1]],
        [ty * a[0] - s * a[2], ty * a[1] + c, ty * a[2] + s * a[0]],
        [tz * a[0] + s * a[1], tz * a[1] - s * a[0], tz * a[2] + c],
    ];
    #[allow(clippy::float_cmp)]
    let rotate = angle != 0.0;
    Transf::new(matrix, [0.0; 3], 1.0, rotate, false, false)
}

/// The x and y axes the kernel gives the plane of unit normal `z`: `x = (Y × z)` and
/// `y = z × x` when `z` lies along the world x axis, otherwise `y = z × X` and `x = y × z`,
/// each made a unit vector.
#[must_use]
pub fn axes_from_z(z: V) -> (V, V) {
    if biparallel(z, [1.0, 0.0, 0.0], RESNOR) {
        let w = [0.0, 1.0, 0.0];
        let x = normalise([
            z[2] * w[1] - z[1] * w[2],
            z[0] * w[2] - z[2] * w[0],
            z[1] * w[0] - z[0] * w[1],
        ]);
        let y = normalise([
            z[1] * x[2] - z[2] * x[1],
            x[0] * z[2] - z[0] * x[2],
            z[0] * x[1] - z[1] * x[0],
        ]);
        (x, y)
    } else {
        let w = [1.0, 0.0, 0.0];
        let y = normalise([
            z[1] * w[2] - z[2] * w[1],
            z[2] * w[0] - z[0] * w[2],
            z[0] * w[1] - z[1] * w[0],
        ]);
        let x = normalise([
            z[2] * y[1] - z[1] * y[2],
            z[0] * y[2] - y[0] * z[2],
            z[1] * y[0] - z[0] * y[1],
        ]);
        (x, y)
    }
}

/// The squared distance of `p` from the line through `root` along the unit vector `dir`.
fn distance_to_line_sq(p: V, root: V, dir: V) -> f64 {
    let w = [p[0] - root[0], p[1] - root[1], p[2] - root[2]];
    let a = dir[2] * w[1] - dir[1] * w[2];
    let b = dir[0] * w[2] - dir[2] * w[0];
    let c = dir[1] * w[0] - dir[0] * w[1];
    (b * b + a * a) + c * c
}

/// The kernel's zero test of a number: within the absolute resolution, exclusive.
fn is_zero(x: f64) -> bool {
    RESABS > (x - 0.0).abs()
}

/// The plane through four or more points: its root the first point and its normal
/// `d × v`, with `d` toward the point farthest from the first and `v` toward the point
/// farthest from the line along `d`; `None` when the points are too close together, lie
/// along a line, or any lies off the plane.
#[must_use]
pub fn plane_from_points(pts: &[V]) -> Option<(V, V)> {
    debug_assert!(pts.len() > 3);
    let root = pts[0];
    let resabs_sq = RESABS * RESABS;
    let mut far = root;
    let mut best = 0.0;
    for p in &pts[1..] {
        let (dx, dy, dz) = (p[0] - root[0], p[1] - root[1], p[2] - root[2]);
        let d = (dy * dy + dx * dx) + dz * dz;
        if d > best {
            best = d;
            far = *p;
        }
    }
    if resabs_sq > best || best.is_nan() {
        return None;
    }
    let dir = normalise([far[0] - root[0], far[1] - root[1], far[2] - root[2]]);
    let mut off = root;
    let mut best = 0.0;
    for p in &pts[1..] {
        let d = distance_to_line_sq(*p, root, dir);
        if d > best {
            best = d;
            off = *p;
        }
    }
    if resabs_sq > best || best.is_nan() {
        return None;
    }
    let v = [off[0] - root[0], off[1] - root[1], off[2] - root[2]];
    let normal = normalise([
        v[2] * dir[1] - v[1] * dir[2],
        v[0] * dir[2] - v[2] * dir[0],
        v[1] * dir[0] - v[0] * dir[1],
    ]);
    pts[1..]
        .iter()
        .all(|p| {
            is_zero(
                ((p[1] - root[1]) * normal[1] + (p[0] - root[0]) * normal[0])
                    + (p[2] - root[2]) * normal[2],
            )
        })
        .then_some((root, normal))
}

/// Solves the five equations `rows` (each five coefficients and the right-hand side) by
/// elimination with full pivoting, leaving each unknown's value in the right-hand side of
/// the row the returned order names; `None` when a pivot is below `1e-13`.
fn solve(a: &mut [[f64; 6]; 5]) -> Option<[usize; 5]> {
    const N: usize = 5;
    let mut perm = [0, 1, 2, 3, 4];
    for k in 0..N {
        let (mut p, mut pr, mut pc) = (a[k][k], k, k);
        for (r, row) in a.iter().enumerate().skip(k) {
            for (c, &v) in row.iter().enumerate().take(N).skip(k) {
                if p.abs() < v.abs() {
                    (p, pr, pc) = (v, r, c);
                }
            }
        }
        if p.abs() < SMALLEST_PIVOT || p.is_nan() {
            return None;
        }
        if pr != k {
            for j in k..=N {
                let t = a[k][j];
                a[k][j] = a[pr][j];
                a[pr][j] = t;
            }
        }
        if pc != k {
            for row in a.iter_mut() {
                row.swap(k, pc);
            }
            perm.swap(k, pc);
        }
        for i in k + 1..N {
            let m = -a[i][k] / p;
            for j in k..=N {
                a[i][j] += a[k][j] * m;
            }
        }
    }
    for i in (0..N).rev() {
        let mut x = a[i][N];
        for j in (i + 1..N).rev() {
            x -= a[j][N] * a[i][j];
        }
        a[i][N] = x / a[i][i];
    }
    let mut out = [0; N];
    for (i, &v) in perm.iter().enumerate() {
        out[v] = i;
    }
    Some(out)
}

/// An ellipse: its centre, unit normal, major axis (its length the major radius) and the
/// ratio of its minor radius to its major one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse {
    /// The centre.
    pub centre: V,
    /// The unit normal of its plane.
    pub normal: V,
    /// The major axis.
    pub major: V,
    /// The minor radius over the major radius.
    pub ratio: f64,
}

/// Whether `a` and `b` lie within `tol` of each other, component by component and in
/// distance.
fn same(a: V, b: V, tol: f64) -> bool {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    d.iter().all(|&c| c <= tol && -tol <= c)
        && (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2] <= tol * tol
}

/// The ellipse through the five points `pts`, or `None` when two coincide, they do not
/// lie on a plane, or no ellipse with both radii above the absolute resolution passes
/// through them.
#[must_use]
pub fn ellipse_5_pos(pts: &[V; 5]) -> Option<Ellipse> {
    for i in 0..5 {
        for j in i + 1..5 {
            if same(pts[i], pts[j], RESABS) {
                return None;
            }
        }
    }
    let (root, normal) = plane_from_points(pts)?;
    let (x_axis, y_axis) = axes_from_z(normal);
    let frame = coordinate_transf(root, x_axis, y_axis);
    let to_plane = frame.inverse();
    let mut rows = [[0.0; 6]; 5];
    for (row, p) in rows.iter_mut().zip(pts) {
        let q = to_plane.point(*p);
        let (x, y) = (q[0], q[1]);
        *row = [y * x, y * y, x, y, 1.0, -x * x];
    }
    let order = solve(&mut rows)?;
    let coef = |v: usize| rows[order[v]][5];
    let (b, c, d, e, f) = (coef(0), coef(1), coef(2), coef(3), coef(4));
    if is_zero(1.0) || is_zero(c) {
        return None;
    }
    let diff = 1.0 - c;
    // A difference past the resolution, or not a number, takes the arc tangent.
    let angle = if diff.abs() > RESMCH || diff.is_nan() {
        atan(b / diff) * 0.5
    } else if is_zero(b) {
        0.0
    } else {
        std::f64::consts::FRAC_PI_4
    };
    let (s, co) = (sin(angle), cos(angle));
    let a2 = ((co * b) * s + co * co) + (s * c) * s;
    let c2 = (s * s - (s * b) * co) + (co * c) * co;
    let d2 = co * d + s * e;
    let e2 = co * e - s * d;
    if is_zero(c2) || is_zero(a2) {
        return None;
    }
    let k = ((e2 * 0.25) * e2) / c2 + ((d2 * 0.25) * d2) / a2 - f;
    let (ra2, rb2) = (k / a2, k / c2);
    if RESABS > ra2 || RESABS > rb2 {
        return None;
    }
    let (ra, rb) = (ra2.sqrt(), rb2.sqrt());
    let turn = rotate_transf(angle, [0.0, 0.0, 1.0]);
    let (major, ratio) = if ra > rb {
        (turn.vector([ra, ra * 0.0, ra * 0.0]), rb / ra)
    } else {
        (turn.vector([rb * 0.0, rb, rb * 0.0]), ra / rb)
    };
    let centre = turn.point([-d2 / (a2 + a2), -e2 / (c2 + c2), 0.0]);
    Some(Ellipse {
        centre: frame.point(centre),
        normal,
        major: frame.vector(major),
        ratio,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    fn bits(v: &[f64]) -> Vec<u64> {
        v.iter().map(|x| x.to_bits()).collect()
    }

    /// Every recorded fit gives the modeler's plane, axes and ellipse to the bit, and
    /// refuses where it refused.
    #[test]
    fn recorded_five_point_fits() {
        let text = include_str!("ellipse_fit_vectors.txt");
        let (mut cases, mut refused) = (0, 0);
        for line in text.lines().filter(|l| !l.starts_with('#')) {
            let t: Vec<&str> = line.split(' ').collect();
            assert_eq!(t[0], "F");
            let pts: [V; 5] =
                std::array::from_fn(|k| [hex(t[1 + 3 * k]), hex(t[2 + 3 * k]), hex(t[3 + 3 * k])]);
            let field = |tag: &str| t.iter().position(|&x| x == tag);
            let gi = field("G").unwrap();
            let plane = plane_from_points(&pts);
            if t[gi + 1] == "1" {
                let (r, n) = plane.unwrap_or_else(|| panic!("plane of {line}"));
                let want: Vec<f64> = t[gi + 2..gi + 8].iter().map(|s| hex(s)).collect();
                assert_eq!(
                    bits(&[r[0], r[1], r[2], n[0], n[1], n[2]]),
                    bits(&want),
                    "plane of {line}"
                );
            } else {
                assert!(plane.is_none(), "plane of {line}");
            }
            if let (Some(ai), Some((_, n))) = (field("A"), plane) {
                let (x, y) = axes_from_z(n);
                let want: Vec<f64> = t[ai + 1..ai + 7].iter().map(|s| hex(s)).collect();
                assert_eq!(
                    bits(&[x[0], x[1], x[2], y[0], y[1], y[2]]),
                    bits(&want),
                    "axes of {line}"
                );
            }
            let ei = field("E").unwrap();
            let got = ellipse_5_pos(&pts);
            if t[ei + 1] == "1" {
                let e = got.unwrap_or_else(|| panic!("ellipse of {line}"));
                let want: Vec<f64> = t[ei + 2..ei + 12].iter().map(|s| hex(s)).collect();
                let have = [
                    e.centre[0],
                    e.centre[1],
                    e.centre[2],
                    e.normal[0],
                    e.normal[1],
                    e.normal[2],
                    e.major[0],
                    e.major[1],
                    e.major[2],
                    e.ratio,
                ];
                assert_eq!(bits(&have), bits(&want), "ellipse of {line}");
            } else {
                assert!(got.is_none(), "ellipse of {line}");
                refused += 1;
            }
            cases += 1;
        }
        assert_eq!((cases, refused), (684, 322));
    }
}
