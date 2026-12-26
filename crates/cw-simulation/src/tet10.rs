//! The quadratic ten-node tetrahedron and its six-node faces.
//!
//! The solves mesh with quadratic tetrahedra: four corner nodes and one node
//! on each of the six edges. The node order is the solver deck's: corners
//! 1–4, then the edges 1–2, 2–3, 3–1, 1–4, 2–4, 3–4 ([`EDGES`]). With
//! barycentric coordinates `L1..L4` the shape functions are `Li (2 Li − 1)`
//! at the corners and `4 Li Lj` on the edges. The element is isoparametric:
//! the geometry follows the same functions, so an edge node placed off the
//! straight edge (a curved element) bends the element.
//!
//! Integrals are taken with a collapsed Gauss–Legendre product rule: the unit
//! tetrahedron is mapped from the unit cube by `ξ1 = u`, `ξ2 = v (1 − u)`,
//! `ξ3 = w (1 − u)(1 − v)` with Jacobian `(1 − u)² (1 − v)`, and `n`
//! Gauss–Legendre points are used along each cube axis. With `n` points the
//! rule integrates polynomials of degree `2n − 3` exactly; the element rule
//! uses [`VOLUME_POINTS`] per axis, exact through degree 5, which covers the
//! quartic mass and capacity integrands of a straight-sided element. Faces
//! use the two-dimensional collapse `ξ1 = u`, `ξ2 = v (1 − u)` with
//! [`FACE_POINTS`] per axis, exact through degree 6. The Gauss–Legendre
//! nodes are computed by Newton iteration on the Legendre polynomial.

// The small dense matrices read most clearly with explicit indices.
#![allow(clippy::needless_range_loop)]

use std::sync::OnceLock;

/// The six edges of a tetrahedron as corner pairs, in edge-node order.
pub const EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];

/// The four faces of a tetrahedron as corner triples, each ordered so that
/// its normal (right-hand rule) points out of a positively oriented element.
pub const FACES: [[usize; 3]; 4] = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];

/// Gauss–Legendre points per cube axis of the element rule.
pub const VOLUME_POINTS: usize = 4;

/// Gauss–Legendre points per square axis of the face rule.
pub const FACE_POINTS: usize = 4;

/// The index of the edge node between corners `a` and `b` (either order).
#[must_use]
pub fn edge_index(a: usize, b: usize) -> Option<usize> {
    EDGES
        .iter()
        .position(|&(p, q)| (p, q) == (a, b) || (p, q) == (b, a))
}

/// The `n`-point Gauss–Legendre rule on `[0, 1]`: points and weights.
#[must_use]
pub fn gauss_legendre(n: usize) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        // Start from the Chebyshev-like estimate of the i-th root.
        let mut x = (std::f64::consts::PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        let mut dp = 0.0;
        for _ in 0..100 {
            // Legendre recurrence for P_n(x) and its derivative.
            let mut p0 = 1.0;
            let mut p1 = x;
            for k in 2..=n {
                let kf = k as f64;
                let p2 = ((2.0 * kf - 1.0) * x * p1 - (kf - 1.0) * p0) / kf;
                p0 = p1;
                p1 = p2;
            }
            let pn = if n == 0 { 1.0 } else { p1 };
            let pn1 = if n == 0 { 0.0 } else { p0 };
            dp = n as f64 * (x * pn - pn1) / (x * x - 1.0);
            let dx = pn / dp;
            x -= dx;
            if dx.abs() < 1e-16 {
                break;
            }
        }
        let w = 2.0 / ((1.0 - x * x) * dp * dp);
        out.push((0.5 * (1.0 - x), 0.5 * w));
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out
}

/// A point of the unit tetrahedron (`ξ1, ξ2, ξ3`) with its weight; the
/// weights sum to the unit tetrahedron's volume, 1/6.
pub type VolumePoint = ([f64; 3], f64);

/// A point of the unit triangle (`ξ1, ξ2`) with its weight; the weights sum
/// to the unit triangle's area, 1/2.
pub type FacePoint = ([f64; 2], f64);

/// The collapsed product rule on the unit tetrahedron with `n` points per
/// axis.
#[must_use]
pub fn volume_rule(n: usize) -> Vec<VolumePoint> {
    let g = gauss_legendre(n);
    let mut out = Vec::with_capacity(n * n * n);
    for &(u, wu) in &g {
        for &(v, wv) in &g {
            for &(w, ww) in &g {
                let x1 = u;
                let x2 = v * (1.0 - u);
                let x3 = w * (1.0 - u) * (1.0 - v);
                let jac = (1.0 - u) * (1.0 - u) * (1.0 - v);
                out.push(([x1, x2, x3], wu * wv * ww * jac));
            }
        }
    }
    out
}

/// The collapsed product rule on the unit triangle with `n` points per axis.
#[must_use]
pub fn face_rule(n: usize) -> Vec<FacePoint> {
    let g = gauss_legendre(n);
    let mut out = Vec::with_capacity(n * n);
    for &(u, wu) in &g {
        for &(v, wv) in &g {
            out.push(([u, v * (1.0 - u)], wu * wv * (1.0 - u)));
        }
    }
    out
}

/// The element rule ([`VOLUME_POINTS`] per axis), computed once.
#[must_use]
pub fn element_rule() -> &'static [VolumePoint] {
    static RULE: OnceLock<Vec<VolumePoint>> = OnceLock::new();
    RULE.get_or_init(|| volume_rule(VOLUME_POINTS))
}

/// The face rule ([`FACE_POINTS`] per axis), computed once.
#[must_use]
pub fn surface_rule() -> &'static [FacePoint] {
    static RULE: OnceLock<Vec<FacePoint>> = OnceLock::new();
    RULE.get_or_init(|| face_rule(FACE_POINTS))
}

/// The ten shape functions at barycentric coordinates `l`.
#[must_use]
pub fn shape(l: [f64; 4]) -> [f64; 10] {
    let mut n = [0.0; 10];
    for i in 0..4 {
        n[i] = l[i] * (2.0 * l[i] - 1.0);
    }
    for (k, &(a, b)) in EDGES.iter().enumerate() {
        n[4 + k] = 4.0 * l[a] * l[b];
    }
    n
}

/// The derivatives of the ten shape functions with respect to `ξ1..ξ3`,
/// where `L1 = 1 − ξ1 − ξ2 − ξ3` and `L(k+1) = ξk`.
#[must_use]
pub fn shape_derivatives(l: [f64; 4]) -> [[f64; 3]; 10] {
    // ∂N/∂L for each function, then ∂/∂ξk = ∂/∂L(k+1) − ∂/∂L1.
    let mut dl = [[0.0; 4]; 10];
    for i in 0..4 {
        dl[i][i] = 4.0 * l[i] - 1.0;
    }
    for (k, &(a, b)) in EDGES.iter().enumerate() {
        dl[4 + k][a] = 4.0 * l[b];
        dl[4 + k][b] = 4.0 * l[a];
    }
    let mut out = [[0.0; 3]; 10];
    for i in 0..10 {
        for k in 0..3 {
            out[i][k] = dl[i][k + 1] - dl[i][0];
        }
    }
    out
}

/// The barycentric coordinates of `ξ`.
#[must_use]
pub fn barycentric(x: [f64; 3]) -> [f64; 4] {
    [1.0 - x[0] - x[1] - x[2], x[0], x[1], x[2]]
}

/// The natural coordinates of the ten nodes.
pub const NODE_COORDS: [[f64; 3]; 10] = [
    [0.0, 0.0, 0.0],
    [1.0, 0.0, 0.0],
    [0.0, 1.0, 0.0],
    [0.0, 0.0, 1.0],
    [0.5, 0.0, 0.0],
    [0.5, 0.5, 0.0],
    [0.0, 0.5, 0.0],
    [0.0, 0.0, 0.5],
    [0.5, 0.0, 0.5],
    [0.0, 0.5, 0.5],
];

/// The shape values, global gradients and Jacobian determinant of an
/// element at one natural point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointEval {
    /// The shape-function values.
    pub n: [f64; 10],
    /// The shape-function gradients in global coordinates.
    pub grad: [[f64; 3]; 10],
    /// The Jacobian determinant (6 × the volume for a straight element).
    pub det: f64,
}

/// Evaluates an element with node coordinates `x` at natural point `xi`.
/// Returns `None` when the Jacobian is not positive there (an inverted or
/// degenerate element).
#[must_use]
pub fn evaluate(x: &[[f64; 3]; 10], xi: [f64; 3]) -> Option<PointEval> {
    let l = barycentric(xi);
    let n = shape(l);
    let d = shape_derivatives(l);
    // J[a][k] = ∂x_a / ∂ξ_k.
    let mut j = [[0.0; 3]; 3];
    for i in 0..10 {
        for a in 0..3 {
            for k in 0..3 {
                j[a][k] += x[i][a] * d[i][k];
            }
        }
    }
    let det = j[0][0] * (j[1][1] * j[2][2] - j[1][2] * j[2][1])
        - j[0][1] * (j[1][0] * j[2][2] - j[1][2] * j[2][0])
        + j[0][2] * (j[1][0] * j[2][1] - j[1][1] * j[2][0]);
    if det.is_nan() || det <= 0.0 {
        return None;
    }
    // inv[k][a] = ∂ξ_k / ∂x_a.
    let mut inv = [[0.0; 3]; 3];
    inv[0][0] = (j[1][1] * j[2][2] - j[1][2] * j[2][1]) / det;
    inv[0][1] = (j[0][2] * j[2][1] - j[0][1] * j[2][2]) / det;
    inv[0][2] = (j[0][1] * j[1][2] - j[0][2] * j[1][1]) / det;
    inv[1][0] = (j[1][2] * j[2][0] - j[1][0] * j[2][2]) / det;
    inv[1][1] = (j[0][0] * j[2][2] - j[0][2] * j[2][0]) / det;
    inv[1][2] = (j[0][2] * j[1][0] - j[0][0] * j[1][2]) / det;
    inv[2][0] = (j[1][0] * j[2][1] - j[1][1] * j[2][0]) / det;
    inv[2][1] = (j[0][1] * j[2][0] - j[0][0] * j[2][1]) / det;
    inv[2][2] = (j[0][0] * j[1][1] - j[0][1] * j[1][0]) / det;
    let mut grad = [[0.0; 3]; 10];
    for i in 0..10 {
        for a in 0..3 {
            grad[i][a] = (0..3).map(|k| d[i][k] * inv[k][a]).sum();
        }
    }
    Some(PointEval { n, grad, det })
}

/// The six shape functions of a quadratic triangle at barycentric `l`
/// (corners, then the edges 1–2, 2–3, 3–1).
#[must_use]
pub fn face_shape(l: [f64; 3]) -> [f64; 6] {
    [
        l[0] * (2.0 * l[0] - 1.0),
        l[1] * (2.0 * l[1] - 1.0),
        l[2] * (2.0 * l[2] - 1.0),
        4.0 * l[0] * l[1],
        4.0 * l[1] * l[2],
        4.0 * l[2] * l[0],
    ]
}

/// The surface element (area per unit natural area) and the unit normal of
/// a quadratic triangle with node coordinates `x` at natural point `xi`
/// (`L1 = 1 − ξ1 − ξ2`, `L2 = ξ1`, `L3 = ξ2`).
#[must_use]
pub fn face_metric(x: &[[f64; 3]; 6], xi: [f64; 2]) -> (f64, [f64; 3]) {
    let l = [1.0 - xi[0] - xi[1], xi[0], xi[1]];
    // ∂N/∂L, then ∂/∂ξk = ∂/∂L(k+1) − ∂/∂L1.
    let dl: [[f64; 3]; 6] = [
        [4.0 * l[0] - 1.0, 0.0, 0.0],
        [0.0, 4.0 * l[1] - 1.0, 0.0],
        [0.0, 0.0, 4.0 * l[2] - 1.0],
        [4.0 * l[1], 4.0 * l[0], 0.0],
        [0.0, 4.0 * l[2], 4.0 * l[1]],
        [4.0 * l[2], 0.0, 4.0 * l[0]],
    ];
    let mut t = [[0.0; 3]; 2];
    for i in 0..6 {
        for k in 0..2 {
            let d = dl[i][k + 1] - dl[i][0];
            for a in 0..3 {
                t[k][a] += x[i][a] * d;
            }
        }
    }
    let c = [
        t[0][1] * t[1][2] - t[0][2] * t[1][1],
        t[0][2] * t[1][0] - t[0][0] * t[1][2],
        t[0][0] * t[1][1] - t[0][1] * t[1][0],
    ];
    let len = (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
    if len > 0.0 {
        (len, [c[0] / len, c[1] / len, c[2] / len])
    } else {
        (0.0, [0.0; 3])
    }
}

/// The barycentric coordinates of a face point.
#[must_use]
pub fn face_barycentric(xi: [f64; 2]) -> [f64; 3] {
    [1.0 - xi[0] - xi[1], xi[0], xi[1]]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn factorial(n: u32) -> f64 {
        (1..=n).map(f64::from).product()
    }

    #[test]
    fn gauss_legendre_integrates_to_degree_2n_minus_1() {
        for n in 1..=6 {
            let g = gauss_legendre(n);
            assert!((g.iter().map(|p| p.1).sum::<f64>() - 1.0).abs() < 1e-14);
            for p in 0..(2 * n) {
                let exact = 1.0 / (p as f64 + 1.0);
                let got: f64 = g.iter().map(|&(x, w)| w * x.powi(p as i32)).sum();
                assert!((got - exact).abs() < 1e-13, "n={n} p={p} {got} {exact}");
            }
        }
    }

    /// ∫ L1^a L2^b L3^c L4^d over the unit tetrahedron is
    /// a! b! c! d! / (a+b+c+d+3)!.
    #[test]
    fn volume_rule_is_exact_through_degree_five() {
        let rule = element_rule();
        assert!((rule.iter().map(|p| p.1).sum::<f64>() - 1.0 / 6.0).abs() < 1e-15);
        for a in 0..=5u32 {
            for b in 0..=(5 - a) {
                for c in 0..=(5 - a - b) {
                    for d in 0..=(5 - a - b - c) {
                        let exact = factorial(a) * factorial(b) * factorial(c) * factorial(d)
                            / factorial(a + b + c + d + 3);
                        let got: f64 = rule
                            .iter()
                            .map(|&(x, w)| {
                                let l = barycentric(x);
                                w * l[0].powi(a as i32)
                                    * l[1].powi(b as i32)
                                    * l[2].powi(c as i32)
                                    * l[3].powi(d as i32)
                            })
                            .sum();
                        assert!((got - exact).abs() < 1e-15, "{a}{b}{c}{d}");
                    }
                }
            }
        }
    }

    /// ∫ L1^a L2^b L3^c over the unit triangle is a! b! c! / (a+b+c+2)!.
    #[test]
    fn face_rule_is_exact_through_degree_six() {
        let rule = surface_rule();
        for a in 0..=6u32 {
            for b in 0..=(6 - a) {
                for c in 0..=(6 - a - b) {
                    let exact =
                        factorial(a) * factorial(b) * factorial(c) / factorial(a + b + c + 2);
                    let got: f64 = rule
                        .iter()
                        .map(|&(x, w)| {
                            let l = face_barycentric(x);
                            w * l[0].powi(a as i32) * l[1].powi(b as i32) * l[2].powi(c as i32)
                        })
                        .sum();
                    assert!((got - exact).abs() < 1e-15, "{a}{b}{c}");
                }
            }
        }
    }

    #[test]
    fn shape_functions_interpolate_the_nodes_and_sum_to_one() {
        for (i, &x) in NODE_COORDS.iter().enumerate() {
            let n = shape(barycentric(x));
            for (j, v) in n.iter().enumerate() {
                assert!((v - if i == j { 1.0 } else { 0.0 }).abs() < 1e-15);
            }
        }
        for &(x, _) in element_rule() {
            let n = shape(barycentric(x));
            assert!((n.iter().sum::<f64>() - 1.0).abs() < 1e-14);
            let d = shape_derivatives(barycentric(x));
            for k in 0..3 {
                assert!(d.iter().map(|r| r[k]).sum::<f64>().abs() < 1e-13);
            }
        }
    }

    /// A straight element reproduces a linear field's gradient exactly and
    /// its Jacobian determinant is six times its volume everywhere.
    #[test]
    fn straight_element_has_constant_jacobian_and_exact_linear_gradients() {
        let c = [
            [0.0, 0.0, 0.0],
            [2.0, 0.1, 0.0],
            [0.3, 1.5, 0.0],
            [0.2, 0.4, 3.0],
        ];
        let mut x = [[0.0; 3]; 10];
        x[..4].copy_from_slice(&c);
        for (k, &(a, b)) in EDGES.iter().enumerate() {
            x[4 + k] = [0, 1, 2].map(|i| 0.5 * (c[a][i] + c[b][i]));
        }
        let field = |p: [f64; 3]| 3.0 * p[0] - 2.0 * p[1] + 0.5 * p[2] + 1.0;
        let vals: Vec<f64> = x.iter().map(|&p| field(p)).collect();
        let u = [2.0, 0.1, 0.0];
        let v = [0.3, 1.5, 0.0];
        let w = [0.2, 0.4, 3.0];
        let det6 = u[0] * (v[1] * w[2] - v[2] * w[1]) - u[1] * (v[0] * w[2] - v[2] * w[0])
            + u[2] * (v[0] * w[1] - v[1] * w[0]);
        for &(xi, _) in element_rule() {
            let p = evaluate(&x, xi).unwrap();
            assert!((p.det - det6).abs() < 1e-12);
            let g: Vec<f64> = (0..3)
                .map(|a| (0..10).map(|i| p.grad[i][a] * vals[i]).sum())
                .collect();
            assert!((g[0] - 3.0).abs() < 1e-12);
            assert!((g[1] + 2.0).abs() < 1e-12);
            assert!((g[2] - 0.5).abs() < 1e-12);
        }
    }

    #[test]
    fn face_metric_of_a_flat_triangle_is_twice_its_area() {
        let c = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 3.0, 0.0]];
        let x = [
            c[0],
            c[1],
            c[2],
            [1.0, 0.0, 0.0],
            [1.0, 1.5, 0.0],
            [0.0, 1.5, 0.0],
        ];
        for &(xi, _) in surface_rule() {
            let (j, n) = face_metric(&x, xi);
            assert!((j - 6.0).abs() < 1e-12);
            assert!((n[2] - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn faces_point_outward() {
        // The unit tetrahedron: each face normal points away from the
        // centroid.
        let c = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        let centroid = [0.25, 0.25, 0.25];
        for f in FACES {
            let [a, b, d] = f.map(|i| c[i]);
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let v = [d[0] - a[0], d[1] - a[1], d[2] - a[2]];
            let n = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            let out = [a[0] - centroid[0], a[1] - centroid[1], a[2] - centroid[2]];
            assert!(n[0] * out[0] + n[1] * out[1] + n[2] * out[2] > 0.0, "{f:?}");
        }
        assert_eq!(edge_index(2, 0), Some(2));
        assert_eq!(edge_index(3, 2), Some(5));
        assert_eq!(edge_index(0, 0), None);
    }
}
