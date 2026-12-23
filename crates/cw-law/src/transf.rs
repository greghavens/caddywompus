//! The kernel's affine transforms, as its laws build and apply them.
//!
//! A transform is a 3×3 matrix applied to row vectors, a uniform scale applied after it, a
//! translation added last, and flags: whether it rotates, reflects or shears, and whether it
//! is the identity (an identity applies as nothing at all).

/// A row-major 3×3 matrix.
pub type Matrix = [f64; 9];

const IDENTITY_MATRIX: Matrix = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

/// An affine transform.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Transf {
    /// The uniform scale.
    pub scale: f64,
    /// The matrix.
    pub matrix: Matrix,
    /// The translation.
    pub translation: [f64; 3],
    /// Whether it rotates.
    pub rotate: bool,
    /// Whether it reflects.
    pub reflect: bool,
    /// Whether it shears.
    pub shear: bool,
    /// Whether it is the identity.
    pub identity: bool,
}

impl Default for Transf {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Transf {
    /// The identity.
    pub const IDENTITY: Self = Self {
        scale: 1.0,
        matrix: IDENTITY_MATRIX,
        translation: [0.0; 3],
        rotate: false,
        reflect: false,
        shear: false,
        identity: true,
    };

    /// A transform from its parts; it is the identity when its numbers are the identity's.
    pub fn new(
        matrix: Matrix,
        translation: [f64; 3],
        scale: f64,
        rotate: bool,
        reflect: bool,
        shear: bool,
    ) -> Self {
        let mut t = Self {
            scale,
            matrix,
            translation,
            rotate,
            reflect,
            shear,
            identity: false,
        };
        t.identity = t.same_numbers(&Self::IDENTITY);
        t
    }

    fn same_numbers(&self, other: &Self) -> bool {
        self.scale == other.scale
            && self.translation == other.translation
            && self.matrix == other.matrix
    }

    /// A uniform scale.
    pub fn scale(s: f64) -> Self {
        Self::new(IDENTITY_MATRIX, [0.0; 3], s, false, s < 0.0, false)
    }

    /// A translation.
    pub fn translate(v: [f64; 3]) -> Self {
        Self::new(IDENTITY_MATRIX, v, 1.0, false, false, false)
    }

    /// A reflection in the plane through the origin normal to `v`.
    pub fn reflect(v: [f64; 3]) -> Self {
        let rotate = if v[1] != 0.0 {
            v[2] != 0.0 || v[0] != 0.0
        } else {
            v[2] != 0.0 && v[0] != 0.0
        };
        let n = unit(v);
        let (a, c) = (n[0] * -2.0, n[2] * -2.0);
        let b = n[1] * -2.0;
        let m = [
            a * n[0] + 1.0,
            a * n[1],
            a * n[2],
            b * n[0],
            b * n[1] + 1.0,
            b * n[2],
            c * n[0],
            c * n[1],
            c * n[2] + 1.0,
        ];
        Self::new(m, [0.0; 3], 1.0, rotate, true, false)
    }

    /// The frame with origin `origin`, x axis `x` and y axis `y` made perpendicular to it.
    pub fn coordinate(origin: [f64; 3], x: [f64; 3], y: [f64; 3]) -> Self {
        let d = y[0] * x[0] + y[1] * x[1] + y[2] * x[2];
        let v = unit([y[0] - d * x[0], y[1] - d * x[1], y[2] - d * x[2]]);
        let z = [
            x[1] * v[2] - x[2] * v[1],
            x[2] * v[0] - x[0] * v[2],
            x[0] * v[1] - x[1] * v[0],
        ];
        let off = |a: [f64; 3], b: [f64; 3]| {
            let e = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
            e.iter().any(|c| 1e-11 < *c || *c < -1e-11)
                || 9.999_999_999_999_999e-23 < e[1] * e[1] + e[0] * e[0] + e[2] * e[2]
        };
        let rotate = off(x, [1.0, 0.0, 0.0]) || off(v, [0.0, 1.0, 0.0]);
        let m = [x[0], x[1], x[2], v[0], v[1], v[2], z[0], z[1], z[2]];
        Self::new(
            m,
            [origin[0], origin[1], origin[2] - 0.0],
            1.0,
            rotate,
            false,
            false,
        )
    }

    /// `self` followed by `then`.
    pub fn then(&self, then: &Self) -> Self {
        if self.identity {
            return *then;
        }
        if then.identity {
            return *self;
        }
        let m = matrix_product(&self.matrix, &then.matrix);
        let t = row_times(self.translation, &then.matrix);
        let s = then.scale;
        let translation = [
            s * t[0] + then.translation[0],
            s * t[1] + then.translation[1],
            s * t[2] + then.translation[2],
        ];
        let mut out = Self {
            scale: self.scale * then.scale,
            matrix: m,
            translation,
            rotate: self.rotate || then.rotate,
            reflect: self.reflect != then.reflect,
            shear: self.shear || then.shear,
            identity: false,
        };
        out.identity = out.same_numbers(&Self::IDENTITY);
        out
    }

    /// The kernel's `rotate_transf` about an axis through the origin: a rotation by `angle`
    /// about `axis`, flagged as rotating when the angle is not zero.
    pub fn rotation(angle: f64, axis: [f64; 3]) -> Self {
        Self::new(
            rotation(angle, axis),
            [0.0; 3],
            1.0,
            angle != 0.0,
            false,
            false,
        )
    }

    /// A position moved by the transform.
    pub fn position(&self, p: [f64; 3]) -> [f64; 3] {
        if self.identity {
            return p;
        }
        let q = row_times(p, &self.matrix);
        let s = self.scale;
        [
            s * q[0] + self.translation[0],
            s * q[1] + self.translation[1],
            s * q[2] + self.translation[2],
        ]
    }

    /// A vector moved by the transform (no translation).
    pub fn vector(&self, v: [f64; 3]) -> [f64; 3] {
        if self.identity {
            return v;
        }
        let q = row_times(v, &self.matrix);
        let s = self.scale;
        [q[0] * s, q[1] * s, s * q[2]]
    }
}

/// The kernel's rotation matrix (`ASM::rotation`) by `angle` about `axis`, made a unit vector
/// first, each entry worked out as the kernel does.
pub fn rotation(angle: f64, axis: [f64; 3]) -> Matrix {
    let [x, y, z] = unit(axis);
    let s = angle.sin();
    let c = angle.cos();
    let k = 1.0 - c;
    let kx = k * x;
    let ky = k * y;
    let kz = k * z;
    [
        kx * x + c,
        kx * y + s * z,
        kx * z - s * y,
        ky * x - s * z,
        ky * y + c,
        ky * z + s * x,
        kz * x + s * y,
        kz * y - s * x,
        kz * z + c,
    ]
}

/// The kernel's unit vector: the vector divided by its length, or zero when its square length
/// is below 1e-20.
pub fn unit(v: [f64; 3]) -> [f64; 3] {
    let l2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if 1e-20 <= l2 {
        let l = l2.sqrt();
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0; 3]
    }
}

/// A row vector times a matrix, summed as the kernel sums.
pub fn row_times(p: [f64; 3], m: &Matrix) -> [f64; 3] {
    [
        p[1] * m[3] + p[0] * m[0] + p[2] * m[6],
        p[1] * m[4] + p[0] * m[1] + p[2] * m[7],
        p[1] * m[5] + p[0] * m[2] + p[2] * m[8],
    ]
}

/// The matrix product `a b`, summed as the kernel sums.
pub fn matrix_product(a: &Matrix, b: &Matrix) -> Matrix {
    [
        a[0] * b[0] + a[1] * b[3] + a[2] * b[6],
        b[4] * a[1] + a[0] * b[1] + a[2] * b[7],
        b[5] * a[1] + b[2] * a[0] + a[2] * b[8],
        b[3] * a[4] + a[3] * b[0] + b[6] * a[5],
        b[4] * a[4] + a[3] * b[1] + b[7] * a[5],
        b[5] * a[4] + b[2] * a[3] + b[8] * a[5],
        a[6] * b[0] + b[3] * a[7] + a[8] * b[6],
        b[4] * a[7] + a[6] * b[1] + a[8] * b[7],
        b[5] * a[7] + b[2] * a[6] + a[8] * b[8],
    ]
}

/// The determinant, summed as the kernel sums.
pub fn determinant(m: &Matrix) -> f64 {
    ((m[4] * m[8] - m[5] * m[7]) * m[0] - (m[1] * m[8] - m[2] * m[7]) * m[3])
        + (m[1] * m[5] - m[2] * m[4]) * m[6]
}

/// The transpose.
pub fn transpose(m: &Matrix) -> Matrix {
    [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]]
}

/// Below this version, a matrix of determinant within 1e-11 of 1 is inverted by transposing.
const EXACT_INVERSE_FROM: i32 = 0x20_f580;

/// The matrix inverse, by cofactors over the determinant (work at versions before 216 takes
/// the transpose of a matrix of determinant 1).
pub fn matrix_inverse(m: &Matrix, version: i32) -> Matrix {
    let det = determinant(m);
    if (det - 1.0).abs() < 1e-11 && version < EXACT_INVERSE_FROM {
        return transpose(m);
    }
    let k = 1.0 / det;
    [
        (m[8] * m[4] - m[7] * m[5]) * k,
        -(m[1] * m[8] - m[7] * m[2]) * k,
        (m[1] * m[5] - m[2] * m[4]) * k,
        -(m[3] * m[8] - m[6] * m[5]) * k,
        (m[8] * m[0] - m[6] * m[2]) * k,
        -(m[0] * m[5] - m[3] * m[2]) * k,
        (m[7] * m[3] - m[6] * m[4]) * k,
        -(m[7] * m[0] - m[1] * m[6]) * k,
        k * (m[0] * m[4] - m[3] * m[1]),
    ]
}

/// From this version on, a transform that cannot be inverted inverts to the identity with a
/// warning rather than failing.
const SINGULAR_WARNS_FROM: i32 = 0x21_dfe0;

impl Transf {
    /// The inverse, as the kernel works it out; `None` when the transform cannot be inverted
    /// and the version makes that an error (the kernel's 0x2712), the identity when it makes
    /// it a warning.
    pub fn inverse(&self, version: i32) -> Option<Self> {
        if self.identity {
            return Some(Self::IDENTITY);
        }
        let det = determinant(&self.matrix);
        if (det - 0.0).abs() < crate::interval::RESABS || 1e-11 > self.scale.abs() {
            return if version < SINGULAR_WARNS_FROM {
                None
            } else {
                Some(Self::IDENTITY)
            };
        }
        if !self.shear {
            let a = Self::new(
                transpose(&self.matrix),
                [0.0; 3],
                1.0 / self.scale,
                self.rotate,
                self.reflect,
                self.shear,
            );
            let t = self.translation;
            let b = Self::new(
                IDENTITY_MATRIX,
                [-t[0], -t[1], -t[2]],
                1.0,
                false,
                false,
                false,
            );
            return Some(b.then(&a));
        }
        let mut inv = matrix_inverse(&self.matrix, version);
        let s2 = if self.rotate {
            let p = matrix_product(&transpose(&inv), &inv);
            p[0] + p[4] + p[8]
        } else {
            inv[0] * inv[0] + inv[4] * inv[4] + inv[8] * inv[8]
        };
        let s = s2.sqrt();
        let k = 1.0 / s;
        for v in &mut inv {
            *v *= k;
        }
        let scale = s / self.scale;
        let v = row_times(self.translation, &inv);
        Some(Self::new(
            inv,
            [-v[0] * scale, -v[1] * scale, -v[2] * scale],
            scale,
            self.rotate,
            self.reflect,
            self.shear,
        ))
    }
}
