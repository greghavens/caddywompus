//! Eigenvalue analyses on four-node or ten-node tetrahedra: natural
//! frequencies and linear buckling.
//!
//! Both are the generalised symmetric problem `B·x = μ·A·x` with `A`
//! positive definite, solved by restarted block Lanczos in the A inner
//! product. Each step applies `A⁻¹·B` through a constrained solve. The
//! largest algebraic Ritz values give the desired reciprocal multipliers.
//!
//! * **Modes.** `K·φ = ω²·M·φ` with the lumped mass `M` (a quarter of each
//!   element's mass at each node). The stiffness is shifted, `A = K + s·M`
//!   with a small `s`, so a model with free rigid motions still solves: its
//!   rigid modes come out at (near) zero frequency. `μ = 1/(ω² + s)`.
//! * **Buckling.** `K·φ = λ·(−K_σ)·φ` with the geometric stiffness `K_σ` of
//!   the static stress state, `K_σ = Σ V·(∇Nₐ)ᵀ·S·(∇N_b)` on each component.
//!   `μ = 1/λ`; the positive load multipliers λ are reported, smallest
//!   first.

// The small dense matrices read most clearly with explicit row and column
// indices.
#![allow(clippy::needless_range_loop)]

use std::collections::BTreeMap;

use crate::fem::{self, ConstrainedSystem, Elastic, FemError, StaticCase, TetMesh};

/// Maximum number of Krylov restarts.
const MAX_PASSES: usize = 100;

/// Relative energy norm of the inverse iteration residual.
const TOLERANCE: f64 = 1.0e-7;

/// The eigenvalues and eigenvectors of a symmetric matrix by cyclic Jacobi
/// rotations, sorted by decreasing eigenvalue; `vectors[k]` belongs to
/// `values[k]`.
#[must_use]
pub fn symmetric_eigen(a: &[Vec<f64>]) -> (Vec<f64>, Vec<Vec<f64>>) {
    let n = a.len();
    let mut m: Vec<Vec<f64>> = a.to_vec();
    let mut v: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| if i == j { 1.0 } else { 0.0 }).collect())
        .collect();
    for _ in 0..100 {
        let off: f64 = (0..n)
            .flat_map(|i| (0..n).filter(move |&j| j != i).map(move |j| (i, j)))
            .map(|(i, j)| m[i][j] * m[i][j])
            .sum();
        let scale: f64 = (0..n)
            .map(|i| m[i][i] * m[i][i])
            .sum::<f64>()
            .max(f64::MIN_POSITIVE);
        if off <= 1e-30 * scale {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                if m[p][q].abs() <= f64::MIN_POSITIVE {
                    continue;
                }
                let theta = (m[q][q] - m[p][p]) / (2.0 * m[p][q]);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (mkp, mkq) = (m[k][p], m[k][q]);
                    m[k][p] = c * mkp - s * mkq;
                    m[k][q] = s * mkp + c * mkq;
                }
                for k in 0..n {
                    let (mpk, mqk) = (m[p][k], m[q][k]);
                    m[p][k] = c * mpk - s * mqk;
                    m[q][k] = s * mpk + c * mqk;
                }
                for k in 0..n {
                    let (vkp, vkq) = (v[k][p], v[k][q]);
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&x, &y| m[y][y].total_cmp(&m[x][x]));
    let values = order.iter().map(|&k| m[k][k]).collect();
    let vectors = order
        .iter()
        .map(|&k| (0..n).map(|i| v[i][k]).collect())
        .collect();
    (values, vectors)
}

/// A constrained linear solve, `x = A⁻¹·b`.
type Solver<'a> = &'a dyn Fn(&[f64]) -> Result<Vec<f64>, FemError>;

/// A primal basis vector and its stiffness image. Keeping both allows
/// reorthogonalisation in the energy inner product without another solve.
struct Direction {
    x: Vec<f64>,
    ax: Vec<f64>,
}

fn dot(x: &[f64], y: &[f64]) -> f64 {
    x.iter().zip(y).map(|(a, b)| a * b).sum()
}

fn combine(basis: &[Direction], weights: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; basis[0].x.len()];
    for (v, w) in basis.iter().zip(weights) {
        for (dst, src) in out.iter_mut().zip(&v.x) {
            *dst += w * src;
        }
    }
    out
}

/// Keep only independent directions. Ties, a stress-free element and a
/// converged mode can all reduce the rank of the next block.
fn extend_basis(basis: &mut Vec<Direction>, mut x: Vec<f64>, apply_a: &dyn Fn(&[f64]) -> Vec<f64>) {
    let initial = dot(&x, &apply_a(&x));
    if initial <= 0.0 {
        return;
    }
    for _ in 0..2 {
        for v in basis.iter() {
            let scale = dot(&v.ax, &x);
            for (xi, vi) in x.iter_mut().zip(&v.x) {
                *xi -= scale * vi;
            }
        }
    }
    let mut ax = apply_a(&x);
    let norm2 = dot(&x, &ax);
    // Solves enforce ties to finite precision. Normalising a dependent
    // remainder would amplify multiplier roundoff into a spurious mode.
    if norm2 > initial * 64.0 * f64::EPSILON {
        let scale = norm2.sqrt().recip();
        for xi in x.iter_mut().chain(&mut ax) {
            *xi *= scale;
        }
        basis.push(Direction { x, ax });
    }
}

/// Restarted block Lanczos for the largest algebraic eigenvalues of A⁻¹B.
/// The first solve maps the trial block onto the constrained space. Retain
/// several Ritz vectors on restart so repeated modes can converge together.
fn lanczos(
    count: usize,
    start: Vec<Vec<f64>>,
    solve: Solver<'_>,
    apply_a: &dyn Fn(&[f64]) -> Vec<f64>,
    apply_b: &dyn Fn(&[f64]) -> Vec<f64>,
) -> Result<(Vec<f64>, Vec<Vec<f64>>), FemError> {
    let width = start.len();
    if width == 0 {
        return Ok((Vec::new(), Vec::new()));
    }
    let dimension = start[0].len();
    let mut limit = (4 * width).max(16).min(dimension);
    let mut basis = Vec::with_capacity(limit);
    for v in start {
        extend_basis(&mut basis, solve(&apply_b(&v))?, apply_a);
    }
    for _ in 0..MAX_PASSES {
        let mut next = 0;
        while next < basis.len() && basis.len() < limit {
            let x = solve(&apply_b(&basis[next].x))?;
            extend_basis(&mut basis, x, apply_a);
            next += 1;
        }
        // A closed Krylov space contains all modes reached from the block.
        let closed = next == basis.len();
        let n = basis.len();
        let mut projected = vec![vec![0.0; n]; n];
        for i in 0..n {
            let bx = apply_b(&basis[i].x);
            for j in 0..=i {
                let value = dot(&basis[j].x, &bx);
                projected[i][j] = value;
                projected[j][i] = value;
            }
        }
        let (mut values, coefficients) = symmetric_eigen(&projected);
        // A zero Ritz value has no finite reciprocal load or frequency.
        let scale = values.iter().map(|m| m.abs()).fold(0.0, f64::max);
        let wanted = count.min(
            values
                .iter()
                .take_while(|m| **m > 64.0 * f64::EPSILON * scale)
                .count(),
        );
        let mut vectors: Vec<_> = coefficients
            .iter()
            .take(width.min(n))
            .map(|z| combine(&basis, z))
            .collect();
        let mut settled = closed || n == basis[0].x.len();
        if !settled {
            settled = true;
            for (&mu, x) in values.iter().zip(&vectors).take(count) {
                let mut residual = solve(&apply_b(x))?;
                for (ri, xi) in residual.iter_mut().zip(x) {
                    *ri -= mu * xi;
                }
                if dot(&residual, &apply_a(&residual)).abs() > (TOLERANCE * mu.abs()).powi(2) {
                    settled = false;
                    break;
                }
            }
        }
        if settled {
            values.truncate(wanted);
            vectors.truncate(wanted);
            return Ok((values, vectors));
        }
        // When fewer positive modes have emerged than requested, a
        // fixed-width restart can repeatedly discard directions needed
        // to resolve the near-zero end of a tension-dominated spectrum.
        // Increase the projection size without relaxing the residual test.
        if wanted < count {
            limit = limit
                .saturating_mul(2)
                .min(dimension)
                .min((16 * width).max(64));
        }
        basis.clear();
        for x in vectors {
            extend_basis(&mut basis, x, apply_a);
        }
    }
    Err(FemError::NoConvergence)
}

/// A deterministic starting block: smooth varied patterns over the free
/// dofs (zero on the prescribed ones).
fn start_block(ndof: usize, q: usize, free: &dyn Fn(usize) -> bool) -> Vec<Vec<f64>> {
    (0..q)
        .map(|j| {
            (0..ndof)
                .map(|i| {
                    if free(i) {
                        let t = (i as f64 + 1.0) * (j as f64 + 1.0) * 0.618_033_988_75;
                        t.sin() + 0.5 * (1.7 * t).cos() + if j == 0 { 1.0 } else { 0.0 }
                    } else {
                        0.0
                    }
                })
                .collect()
        })
        .collect()
}

/// The block size for `count` wanted values.
fn block_size(count: usize, ndof: usize) -> usize {
    (2 * count).min(count + 8).max(count + 1).min(ndof)
}

/// The natural modes of one analysis.
#[derive(Debug, Clone, PartialEq)]
pub struct ModalResult {
    /// The natural frequencies (cycles per unit time), lowest first.
    pub frequencies: Vec<f64>,
    /// The mass-normalised mode shapes: nodal displacements per mode.
    pub shapes: Vec<Vec<[f64; 3]>>,
}

/// The lumped mass of each dof, on all three components: each element's
/// mass shared out by [`fem::lumped_weights`] (a quarter per corner of a
/// four-node element; the scaled consistent diagonal of a ten-node one).
fn lumped_mass(mesh: &TetMesh, materials: &[Elastic]) -> Result<Vec<f64>, FemError> {
    let mut m = vec![0.0; 3 * mesh.nodes.len()];
    for e in 0..mesh.tets.len() {
        let el = fem::element(mesh, e)?;
        let rho = materials[mesh.material[e]].density;
        for (&n, w) in el.nodes.iter().zip(fem::lumped_weights(&el)) {
            for a in 0..3 {
                m[3 * n + a] += rho * w;
            }
        }
    }
    Ok(m)
}

fn mul_rows(rows: &[BTreeMap<usize, f64>], x: &[f64]) -> Vec<f64> {
    rows.iter()
        .map(|r| r.iter().map(|(&j, &v)| v * x[j]).sum())
        .collect()
}

fn shapes_of(vectors: &[Vec<f64>], nodes: usize) -> Vec<Vec<[f64; 3]>> {
    vectors
        .iter()
        .map(|v| {
            (0..nodes)
                .map(|n| [v[3 * n], v[3 * n + 1], v[3 * n + 2]])
                .collect()
        })
        .collect()
}

/// The lowest `count` natural modes of the mesh under the supports, ties,
/// blocks and nodal masses of `case` (its loads are ignored). Extra nodes with
/// no elements (coupling points) carry only their nodal masses.
///
/// # Errors
/// [`FemError`] for an unusable mesh or a solve that does not converge.
pub fn solve_modes(
    mesh: &TetMesh,
    materials: &[Elastic],
    case: &StaticCase,
    count: usize,
) -> Result<ModalResult, FemError> {
    if mesh.tets.is_empty() {
        return Err(FemError::EmptyMesh);
    }
    let assembly = fem::assemble(mesh, materials, &case.blocks)?;
    let ndof = 3 * mesh.nodes.len();
    let mut mass = lumped_mass(mesh, materials)?;
    for &(n, m) in &case.masses {
        if n < mesh.nodes.len() && m.is_finite() && m > 0.0 {
            for a in 0..3 {
                mass[3 * n + a] += m;
            }
        }
    }
    let k_rows = assembly.rows;
    // The shift s, small against the stiffness-to-mass ratio.
    let kd: f64 = (0..ndof)
        .map(|i| k_rows[i].get(&i).copied().unwrap_or(0.0))
        .sum();
    let md: f64 = mass.iter().sum();
    let s = if md > 0.0 { 1e-6 * kd / md } else { 0.0 };
    let mut shifted = k_rows.clone();
    for (i, row) in shifted.iter_mut().enumerate() {
        *row.entry(i).or_insert(0.0) += s * mass[i];
    }
    let system = ConstrainedSystem::new(shifted.clone(), case, mesh.nodes.len());
    let free = |i: usize| !system.is_prescribed(i) && mass[i] > 0.0;
    let mass_free: Vec<f64> = (0..ndof)
        .map(|i| if free(i) { mass[i] } else { 0.0 })
        .collect();
    let active = (0..ndof).filter(|&i| free(i)).count();
    let count = count.min(active);
    if count == 0 {
        return Ok(ModalResult {
            frequencies: Vec::new(),
            shapes: Vec::new(),
        });
    }
    let q = block_size(count, active);
    let solve = |b: &[f64]| system.solve(b, true).map(|r| r.0);
    let apply_a = |x: &[f64]| mul_rows(&shifted, x);
    let apply_b = |x: &[f64]| x.iter().zip(&mass_free).map(|(a, m)| a * m).collect();
    let (mu, vectors) = lanczos(
        count,
        start_block(ndof, q, &free),
        &solve,
        &apply_a,
        &apply_b,
    )?;
    let mut frequencies = Vec::with_capacity(count);
    let mut normalised = Vec::with_capacity(count);
    for (m, v) in mu.iter().zip(&vectors) {
        let omega2 = (1.0 / m - s).max(0.0);
        frequencies.push(omega2.sqrt() / (2.0 * std::f64::consts::PI));
        let norm: f64 = v
            .iter()
            .zip(&mass_free)
            .map(|(x, m)| m * x * x)
            .sum::<f64>()
            .sqrt();
        normalised.push(
            v.iter()
                .map(|x| if norm > 0.0 { x / norm } else { *x })
                .collect(),
        );
    }
    Ok(ModalResult {
        frequencies,
        shapes: shapes_of(&normalised, mesh.nodes.len()),
    })
}

/// The geometric stiffness rows of a stress state, with the rows and
/// columns of prescribed dofs left out. `stress[e]` holds element `e`'s
/// stress at each of its integration points, or a single stress that holds
/// at all of them.
fn geometric_rows(
    mesh: &TetMesh,
    stress: &[Vec<[f64; 6]>],
    prescribed: &dyn Fn(usize) -> bool,
) -> Result<Vec<BTreeMap<usize, f64>>, FemError> {
    let mut rows = vec![BTreeMap::new(); 3 * mesh.nodes.len()];
    for e in 0..mesh.tets.len() {
        let el = fem::element(mesh, e)?;
        let Some(es) = stress.get(e) else {
            continue;
        };
        for (pi, p) in el.points.iter().enumerate() {
            let Some(s) = es.get(if es.len() == 1 { 0 } else { pi }) else {
                continue;
            };
            let st = [[s[0], s[3], s[5]], [s[3], s[1], s[4]], [s[5], s[4], s[2]]];
            for (a, ga) in p.grad.iter().enumerate() {
                for (b, gb) in p.grad.iter().enumerate() {
                    let mut v = 0.0;
                    for i in 0..3 {
                        for j in 0..3 {
                            v += ga[i] * st[i][j] * gb[j];
                        }
                    }
                    let v = v * p.w;
                    for k in 0..3 {
                        let (da, db) = (3 * el.nodes[a] + k, 3 * el.nodes[b] + k);
                        if !prescribed(da) && !prescribed(db) {
                            *rows[da].entry(db).or_insert(0.0) += v;
                        }
                    }
                }
            }
        }
    }
    Ok(rows)
}
/// The buckling modes of one analysis.
#[derive(Debug, Clone, PartialEq)]
pub struct BucklingResult {
    /// The positive load multipliers, smallest first.
    pub load_factors: Vec<f64>,
    /// The mode shapes (normalised to a largest component of 1).
    pub shapes: Vec<Vec<[f64; 3]>>,
}

/// With tensile or zero principal stresses at every integration point,
/// each weighted gradient product in the geometric stiffness is positive
/// semidefinite. Its negative has no positive buckling eigenvalue.
/// Normal stress signs alone are insufficient in the presence of shear.
fn tensile_stress(s: &[f64; 6]) -> bool {
    if !s.iter().all(|v| v.is_finite()) {
        return false;
    }
    let scale = s.iter().map(|v| v.abs()).fold(0.0, f64::max);
    if scale == 0. {
        return true;
    }
    let [xx, yy, zz, xy, yz, zx] = s.map(|v| v / scale);
    // Use the same relative round-off band as the reciprocal eigenvalues.
    // Keep it local so a high tensile stress elsewhere cannot hide a
    // small but real compressive field. A rank-one tensor after rotation
    // can acquire small negative eigenvalues from rounding alone.
    let tol = 64. * f64::EPSILON;
    if xx < -tol || yy < -tol || zz < -tol {
        return false;
    }
    if xy == 0. && yz == 0. && zx == 0. {
        return true;
    }
    // Eliminate the largest diagonal first. Testing the 2x2 Schur
    // complement avoids cancellation in a near-zero 3x3 determinant.
    let (a, b, c, d, e, f) = if xx >= yy && xx >= zz {
        (xx, yy, zz, xy, zx, yz)
    } else if yy >= zz {
        (yy, xx, zz, xy, yz, zx)
    } else {
        (zz, xx, yy, zx, yz, xy)
    };
    let pivot = a + tol;
    if pivot <= 0. {
        return false;
    }
    let u = b + tol - d * d / pivot;
    let v = c + tol - e * e / pivot;
    let w = f - d * e / pivot;
    u >= 0. && v >= 0. && u * v >= w * w
}

/// The lowest `count` positive buckling load multipliers of the static
/// stress state `stress` (per element: one stress per integration point, or
/// one for the whole element; see [`crate::fem::StaticResult::point_stress`])
/// under the supports, ties and
/// blocks of `case`.
///
/// # Errors
/// [`FemError`] for an unusable mesh, an unrestrained model or a solve that
/// does not converge.
pub fn solve_buckling(
    mesh: &TetMesh,
    materials: &[Elastic],
    case: &StaticCase,
    stress: &[Vec<[f64; 6]>],
    count: usize,
) -> Result<BucklingResult, FemError> {
    if mesh.tets.is_empty() {
        return Err(FemError::EmptyMesh);
    }
    if stress.len() != mesh.tets.len() {
        return Err(FemError::BadStress(stress.len().min(mesh.tets.len())));
    }
    let points = if mesh.is_quadratic() {
        crate::tet10::element_rule().len()
    } else {
        1
    };
    for (element, values) in stress.iter().enumerate() {
        if (values.len() != 1 && values.len() != points)
            || !values.iter().flatten().all(|v| v.is_finite())
        {
            return Err(FemError::BadStress(element));
        }
    }
    let assembly = fem::assemble(mesh, materials, &case.blocks)?;
    let ndof = 3 * mesh.nodes.len();
    let k_rows = assembly.rows;
    let system = ConstrainedSystem::new(k_rows.clone(), case, mesh.nodes.len());
    let prescribed = |i: usize| system.is_prescribed(i);
    let active = (0..ndof).filter(|&i| !prescribed(i)).count();
    let count = count.min(active);
    let free = |i: usize| !system.is_prescribed(i);
    if count == 0 || stress.iter().flatten().all(tensile_stress) {
        // Check that the constrained elastic system still admits a solve.
        // Do not iterate toward a near-zero, non-positive Ritz value.
        if count != 0 {
            system.solve(&start_block(ndof, 1, &free)[0], true)?;
        }
        return Ok(BucklingResult {
            load_factors: Vec::new(),
            shapes: Vec::new(),
        });
    }
    let g_rows = geometric_rows(mesh, stress, &prescribed)?;
    let q = block_size(count, active);
    let solve = |b: &[f64]| system.solve(b, true).map(|r| r.0);
    let apply_a = |x: &[f64]| mul_rows(&k_rows, x);
    let apply_b = |x: &[f64]| mul_rows(&g_rows, x).iter().map(|v| -v).collect();
    let (mu, vectors) = lanczos(
        count,
        start_block(ndof, q, &free),
        &solve,
        &apply_a,
        &apply_b,
    )?;
    let load_factors = mu.into_iter().map(f64::recip).collect();
    let normalised: Vec<Vec<f64>> = vectors
        .iter()
        .map(|v| {
            let m = v.iter().fold(0.0_f64, |a, x| a.max(x.abs()));
            v.iter().map(|x| if m > 0.0 { x / m } else { *x }).collect()
        })
        .collect();
    Ok(BucklingResult {
        load_factors,
        shapes: shapes_of(&normalised, mesh.nodes.len()),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fem::box_mesh;

    const STEEL: Elastic = Elastic {
        youngs_modulus: 200e9,
        poisson_ratio: 0.3,
        density: 7850.0,
        yield_strength: 250e6,
    };

    #[test]
    fn jacobi_diagonalises_a_symmetric_matrix() {
        let a = vec![
            vec![4.0, 1.0, 0.5],
            vec![1.0, 3.0, 0.2],
            vec![0.5, 0.2, 1.0],
        ];
        let (values, vectors) = symmetric_eigen(&a);
        assert!(values.windows(2).all(|w| w[0] >= w[1]));
        for (l, v) in values.iter().zip(&vectors) {
            for i in 0..3 {
                let av: f64 = (0..3).map(|j| a[i][j] * v[j]).sum();
                assert!((av - l * v[i]).abs() < 1e-12);
            }
        }
        let trace: f64 = values.iter().sum();
        assert!((trace - 8.0).abs() < 1e-12);
    }

    #[test]
    fn positive_normal_stress_does_not_hide_a_compressive_shear_mode() {
        for unit in [1e-150, 1., 1e150] {
            let scaled = |s: [f64; 6]| s.map(|x| x * unit);
            assert!(tensile_stress(&scaled([1., 1., 1., 1., 1., 1.])));
            assert!(tensile_stress(&scaled([1., -1e-16, 0., 1e-12, 0., 0.])));
            assert!(!tensile_stress(&scaled([0., 0., -1e-16, 0., 0., 0.])));
            for [x, y, z] in [[1., 2., 3.], [2., 3., 1.], [3., 1., 2.]] {
                assert!(tensile_stress(&scaled([
                    x * x,
                    y * y,
                    z * z,
                    x * y,
                    y * z,
                    z * x
                ])));
            }
            assert!(!tensile_stress(&scaled([1., 1., 1., 1.01, 0., 0.])));
            // All 2x2 principal minors are positive, yet the determinant is negative.
            assert!(!tensile_stress(&scaled([1., 1., 1., -0.6, -0.6, -0.6])));
            assert!(!tensile_stress(&scaled([1., 1., -1e-12, 0., 0., 0.])));
        }
    }

    #[test]
    fn incomplete_stress_is_not_a_tension_only_result() {
        let mesh = box_mesh([1.; 3], [1; 3]);
        let mut values = vec![vec![[0.; 6]]; mesh.tets.len()];
        let invalid = |stress: &[Vec<[f64; 6]>]| {
            assert!(matches!(
                solve_buckling(&mesh, &[STEEL], &StaticCase::default(), stress, 2),
                Err(FemError::BadStress(_))
            ))
        };
        invalid(&[]);
        invalid(&values[1..]);
        values[1].clear();
        invalid(&values);
        values[1] = vec![[0.; 6]; 2];
        invalid(&values);
        values[1] = vec![[f64::NAN; 6]];
        invalid(&values);
    }

    #[test]
    fn tension_from_a_static_solve_has_no_buckling_factor() {
        let elastic = STEEL;
        for angle in [0_f64, 0.66] {
            // 204 free components, well beyond the restarted projection.
            let mut mesh = box_mesh([6., 1., 1.], [18, 1, 1]);
            let (s, c) = angle.sin_cos();
            let rotate = |[x, y, z]: [f64; 3]| [c * x - s * y, s * x + c * y, z];
            let mut case = StaticCase::default();
            for (n, p) in mesh.nodes.iter_mut().enumerate() {
                if p[0] == 0. || p[0] == 6. {
                    let transverse = -elastic.poisson_ratio * 1e-5;
                    let u = rotate([p[0] * 1e-5, p[1] * transverse, p[2] * transverse]);
                    for (a, v) in u.into_iter().enumerate() {
                        case.fixed.insert((n, a), v);
                    }
                }
                *p = rotate(*p);
            }
            let result = fem::solve_static(&mesh, &[elastic], &case).unwrap();
            for (&(node, axis), &value) in &case.fixed {
                assert_eq!(
                    result.displacement[node][axis], value,
                    "angle {angle} node {node} axis {axis}"
                );
            }
            let axial = elastic.youngs_modulus * 1e-5;
            for p in result.point_stress.iter().flatten() {
                for (v, expected) in p.iter().zip([c * c, s * s, 0., s * c, 0., 0.]) {
                    assert!(
                        (v / axial - expected).abs() < 1e-10,
                        "angle {angle} stress {p:?} expected ratio {expected} actual {}",
                        v / axial
                    );
                }
            }
            let buckling =
                solve_buckling(&mesh, &[elastic], &case, &result.point_stress, 2).unwrap();
            assert!(
                buckling.load_factors.is_empty(),
                "{angle}: {:?}",
                buckling.load_factors
            );
        }
    }

    #[test]
    fn tension_only_bar_has_no_positive_buckling_factors() {
        let mesh = box_mesh([6., 1., 1.], [6, 1, 1]);
        let mut case = StaticCase::default();
        for (node, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0. {
                for axis in 0..3 {
                    case.fixed.insert((node, axis), 0.);
                }
            }
        }
        // More active freedoms than the restarted subspace. A tensile
        // geometric stiffness cannot drive a positive buckling mode.
        let stress = vec![vec![[1.0e5, 0., 0., 0., 0., 0.]]; mesh.tets.len()];
        let result = solve_buckling(&mesh, &[STEEL], &case, &stress, 2).unwrap();
        assert!(result.load_factors.is_empty());
        assert!(result.shapes.is_empty());
    }

    #[test]
    fn buckling_retains_small_positive_modes_under_dominant_tension() {
        let diagonal = [-60.0, -50.0, -40.0, -30.0, -20.0, -10.0, 2.0, 2.0, 0.5, 0.0];
        let apply_b = |x: &[f64]| x.iter().zip(diagonal).map(|(xi, d)| d * xi).collect();
        let (mu, shapes) = lanczos(
            2,
            start_block(diagonal.len(), 3, &|_| true),
            &|b| Ok(b.to_vec()),
            &|x| x.to_vec(),
            &apply_b,
        )
        .unwrap();
        assert_eq!(mu.len(), 2);
        for (m, v) in mu.iter().zip(&shapes) {
            assert!((m - 2.0).abs() < 1e-10);
            assert!((dot(v, v) - 1.0).abs() < 1e-10);
            assert!((v[6].powi(2) + v[7].powi(2) - 1.0).abs() < 1e-10);
        }
        assert!(dot(&shapes[0], &shapes[1]).abs() < 1e-10);
    }

    #[test]
    fn tied_freedoms_reduce_the_available_modes() {
        let mesh = box_mesh([1.0; 3], [1; 3]);
        let mut case = StaticCase::default();
        for n in 0..mesh.nodes.len() {
            for axis in 0..3 {
                if n > 1 || axis != 0 {
                    case.fixed.insert((n, axis), 0.0);
                }
            }
        }
        case.constraints.push(vec![(0, 1.0), (3, -1.0)]);
        let modes = solve_modes(&mesh, &[STEEL], &case, 2).unwrap();
        assert_eq!(modes.shapes.len(), 1);
        let shape = &modes.shapes[0];
        assert!((shape[0][0] - shape[1][0]).abs() < 1e-10);
    }

    #[test]
    fn mode_requests_are_limited_to_the_supported_mass() {
        let mesh = box_mesh([1.0; 3], [1; 3]);
        let mut case = StaticCase::default();
        for n in 0..mesh.nodes.len() {
            for axis in 0..3 {
                case.fixed.insert((n, axis), 0.0);
            }
        }
        let modes = solve_modes(&mesh, &[STEEL], &case, 6).unwrap();
        assert!(modes.frequencies.is_empty());
        case.fixed.remove(&(0, 0));
        let modes = solve_modes(&mesh, &[STEEL], &case, 6).unwrap();
        let k = fem::assemble(&mesh, &[STEEL], &[]).unwrap().rows[0][&0];
        let mass = lumped_mass(&mesh, &[STEEL]).unwrap()[0];
        assert_eq!(modes.frequencies.len(), 1);
        assert!(
            (modes.frequencies[0] * std::f64::consts::TAU / (k / mass).sqrt() - 1.0).abs() < 1e-10
        );
        assert!((modes.shapes[0][0][0].abs() * mass.sqrt() - 1.0).abs() < 1e-10);
        let stress = vec![vec![[-1.0, 0.0, 0.0, 0.0, 0.0, 0.0]]; mesh.tets.len()];
        let buckling = solve_buckling(&mesh, &[STEEL], &case, &stress, 6).unwrap();
        assert_eq!(buckling.load_factors.len(), 1);
        assert!(buckling.load_factors[0] > 0.0);
    }

    /// The first axial mode of a fixed–free bar is √(M/ρ)/(4L). The lateral
    /// motion is held everywhere, so the bar responds with the constrained
    /// modulus M = E(1−ν)/((1+ν)(1−2ν)) rather than E.
    #[test]
    fn axial_mode_of_a_fixed_free_bar() {
        let l = 10.0;
        let mesh = box_mesh([l, 0.5, 0.5], [40, 1, 1]);
        let mut case = StaticCase::default();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                for a in 0..3 {
                    case.fixed.insert((n, a), 0.0);
                }
            }
            // Hold the lateral motion everywhere so only axial modes remain.
            case.fixed.insert((n, 1), 0.0);
            case.fixed.insert((n, 2), 0.0);
        }
        let r = solve_modes(&mesh, &[STEEL], &case, 2).unwrap();
        let nu = STEEL.poisson_ratio;
        let modulus = STEEL.youngs_modulus * (1.0 - nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let exact = (modulus / STEEL.density).sqrt() / (4.0 * l);
        assert!(
            (r.frequencies[0] - exact).abs() < 0.01 * exact,
            "{} {exact}",
            r.frequencies[0]
        );
        // The second axial mode is three times the first.
        assert!((r.frequencies[1] / r.frequencies[0] - 3.0).abs() < 0.05);
        // Mass-normalised.
        let mass = lumped_mass(&mesh, &[STEEL]).unwrap();
        let m: f64 = r.shapes[0]
            .iter()
            .enumerate()
            .map(|(n, u)| mass[3 * n] * u[0] * u[0])
            .sum();
        assert!((m - 1.0).abs() < 1e-9, "{m}");
    }

    /// A tip mass far heavier than the bar turns the axial mode into a
    /// spring–mass oscillator: f ≈ √(k/M)/(2π) with k = M_c·A/L.
    #[test]
    fn nodal_masses_lower_the_frequency() {
        let l = 10.0;
        let mesh = box_mesh([l, 0.5, 0.5], [20, 1, 1]);
        let mut case = StaticCase::default();
        let tip: Vec<usize> = (0..mesh.nodes.len())
            .filter(|&n| mesh.nodes[n][0] == l)
            .collect();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                case.fixed.insert((n, 0), 0.0);
            }
            case.fixed.insert((n, 1), 0.0);
            case.fixed.insert((n, 2), 0.0);
        }
        let bar_mass = STEEL.density * l * 0.25;
        let big = 1000.0 * bar_mass;
        for &n in &tip {
            case.masses.push((n, big / tip.len() as f64));
        }
        let r = solve_modes(&mesh, &[STEEL], &case, 1).unwrap();
        let nu = STEEL.poisson_ratio;
        let modulus = STEEL.youngs_modulus * (1.0 - nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let k = modulus * 0.25 / l;
        let exact = (k / big).sqrt() / (2.0 * std::f64::consts::PI);
        assert!(
            (r.frequencies[0] - exact).abs() < 0.01 * exact,
            "{} {exact}",
            r.frequencies[0]
        );
    }

    /// A free body has six rigid modes at zero frequency before its first
    /// elastic mode.
    #[test]
    fn free_body_has_six_rigid_modes() {
        let mesh = box_mesh([2.0, 1.0, 1.0], [4, 2, 2]);
        let r = solve_modes(&mesh, &[STEEL], &StaticCase::default(), 7).unwrap();
        let elastic = r.frequencies[6];
        assert!(elastic > 0.0);
        for f in &r.frequencies[..6] {
            assert!(*f < 1e-3 * elastic, "{f} {elastic}");
        }
    }

    /// The geometric stiffness of a uniform σxx gives uᵀ·K_σ·u = V·σ·θ² for
    /// a small rotation θ about z.
    #[test]
    fn geometric_stiffness_energy_of_a_rotation() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [2, 2, 2]);
        let sigma = 1000.0;
        let stress = vec![vec![[sigma, 0.0, 0.0, 0.0, 0.0, 0.0]]; mesh.tets.len()];
        let rows = geometric_rows(&mesh, &stress, &|_| false).unwrap();
        let theta = 1e-3;
        let u: Vec<f64> = mesh
            .nodes
            .iter()
            .flat_map(|p| [-theta * p[1], theta * p[0], 0.0])
            .collect();
        let ku = mul_rows(&rows, &u);
        let e: f64 = u.iter().zip(&ku).map(|(a, b)| a * b).sum();
        assert!((e - sigma * theta * theta).abs() < 1e-12, "{e}");
    }

    /// An axially compressed fixed–free column: linear tetrahedra are stiff
    /// in bending, so the multiplier lies above Euler's π²EI/(4L²P) and
    /// approaches it as the mesh is refined. Tension gives no positive
    /// multiplier below the compressive one.
    #[test]
    fn column_buckling_approaches_euler() {
        let (l, b): (f64, f64) = (10.0, 0.5);
        let p = 1.0e3;
        let euler = std::f64::consts::PI.powi(2) * STEEL.youngs_modulus * b.powi(4)
            / 12.0
            / (4.0 * l * l * p);
        let factor = |div: [usize; 3]| {
            let mesh = box_mesh([l, b, b], div);
            let mut case = StaticCase::default();
            for (n, q) in mesh.nodes.iter().enumerate() {
                if q[0] == 0.0 {
                    for a in 0..3 {
                        case.fixed.insert((n, a), 0.0);
                    }
                }
            }
            // A uniform compressive stress −P/A in every element, the
            // state of an end-loaded column away from the ends.
            let stress = vec![vec![[-p / (b * b), 0.0, 0.0, 0.0, 0.0, 0.0]]; mesh.tets.len()];
            solve_buckling(&mesh, &[STEEL], &case, &stress, 1)
                .unwrap()
                .load_factors[0]
        };
        let coarse = factor([20, 1, 1]);
        let fine = factor([40, 2, 2]);
        assert!(coarse > euler && fine > euler, "{coarse} {fine} {euler}");
        assert!(fine < coarse, "{fine} {coarse}");
        assert!(fine < 3.0 * euler, "{fine} {euler}");
    }

    /// Quadratic tetrahedra: the first axial mode of the fixed–free bar of
    /// [`axial_mode_of_a_fixed_free_bar`] on a mesh a quarter as long.
    #[test]
    fn quadratic_axial_mode_of_a_fixed_free_bar() {
        let l = 10.0;
        let mesh = box_mesh([l, 0.5, 0.5], [10, 1, 1]).to_quadratic();
        let mut case = StaticCase::default();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                case.fixed.insert((n, 0), 0.0);
            }
            case.fixed.insert((n, 1), 0.0);
            case.fixed.insert((n, 2), 0.0);
        }
        let r = solve_modes(&mesh, &[STEEL], &case, 2).unwrap();
        let nu = STEEL.poisson_ratio;
        let modulus = STEEL.youngs_modulus * (1.0 - nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let exact = (modulus / STEEL.density).sqrt() / (4.0 * l);
        assert!(
            (r.frequencies[0] - exact).abs() < 0.01 * exact,
            "{} {exact}",
            r.frequencies[0]
        );
        assert!((r.frequencies[1] / r.frequencies[0] - 3.0).abs() < 0.05);
        // The lumped mass carries the whole body.
        let mass = lumped_mass(&mesh, &[STEEL]).unwrap();
        let total: f64 = mass.iter().step_by(3).sum();
        assert!((total - STEEL.density * l * 0.25).abs() < 1e-9 * total);
    }

    /// Quadratic tetrahedra bend without locking: the fixed–free column's
    /// first multiplier comes within a few percent of Euler's on a coarse
    /// mesh, with the prestress given at every integration point.
    #[test]
    fn quadratic_column_buckling_matches_euler() {
        let (l, b): (f64, f64) = (10.0, 0.5);
        let p = 1.0e3;
        let euler = std::f64::consts::PI.powi(2) * STEEL.youngs_modulus * b.powi(4)
            / 12.0
            / (4.0 * l * l * p);
        let mesh = box_mesh([l, b, b], [20, 1, 1]).to_quadratic();
        let mut case = StaticCase::default();
        for (n, q) in mesh.nodes.iter().enumerate() {
            if q[0] == 0.0 {
                for a in 0..3 {
                    case.fixed.insert((n, a), 0.0);
                }
            }
        }
        let points = crate::tet10::element_rule().len();
        let stress = vec![vec![[-p / (b * b), 0.0, 0.0, 0.0, 0.0, 0.0]; points]; mesh.tets.len()];
        let f = solve_buckling(&mesh, &[STEEL], &case, &stress, 1)
            .unwrap()
            .load_factors[0];
        assert!((f - euler).abs() < 0.03 * euler, "{f} {euler}");
    }
}
