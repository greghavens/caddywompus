//! Steady-state heat conduction on four-node tetrahedra.
//!
//! Each element conducts with an isotropic conductivity k: its conductance
//! is `k·V·∇Nᵢ·∇Nⱼ`. Boundary triangles exchange heat by convection,
//! `h·(T − T∞)`, with the consistent triangle matrix `h·A/12·(1 + δᵢⱼ)`, and
//! by radiation, `ε·σ·(T⁴ − T∞⁴)`, linearised about the last iterate and
//! repeated until the temperatures settle. Prescribed temperatures are
//! eliminated, nodal heat enters the right-hand side, and the system is
//! solved by the Jacobi-preconditioned conjugate gradient of [`crate::fem`].
//!
//! Units are whatever the caller uses consistently; in the internal units
//! conductivity is kg·cm/(s³·K), the film coefficient kg/(s³·K) and heat
//! kg·cm²/s³.

use std::collections::BTreeMap;

use crate::fem::{Csr, FemError, TetMesh, gradients, pcg};

/// The Stefan–Boltzmann constant, kg/(s³·K⁴) (the same in SI and in the
/// internal units, the length cancelling).
pub const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;

/// The most radiation linearisation passes.
const MAX_RADIATION_PASSES: usize = 60;

/// The heat flow problem of one steady thermal analysis.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ThermalCase {
    /// Prescribed temperatures: node → T.
    pub fixed: BTreeMap<usize, f64>,
    /// Heat entering at nodes (positive into the body).
    pub heat: Vec<(usize, f64)>,
    /// Convection: a boundary triangle, its film coefficient and the
    /// ambient temperature.
    pub convection: Vec<([usize; 3], f64, f64)>,
    /// Radiation: a boundary triangle, its emissivity and the ambient
    /// temperature (absolute).
    pub radiation: Vec<([usize; 3], f64, f64)>,
    /// Conductances between nodes: a coefficient row `c` and a conductance
    /// `g`, adding the heat flow `g·(Σ c·T)` (a thermal contact ties a node to
    /// a point on the other side with `c` = 1 at the node and minus the
    /// interpolation weights at the other side).
    pub links: Vec<(Vec<(usize, f64)>, f64)>,
}

/// The result of one steady thermal analysis.
#[derive(Debug, Clone, PartialEq)]
pub struct ThermalResult {
    /// Nodal temperatures.
    pub temperature: Vec<f64>,
    /// Element temperature gradients.
    pub gradient: Vec<[f64; 3]>,
    /// Element heat fluxes, `−k·∇T`.
    pub flux: Vec<[f64; 3]>,
    /// Conjugate-gradient iterations used, over all passes.
    pub iterations: usize,
}

fn triangle_area(p: [[f64; 3]; 3]) -> f64 {
    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    let c = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt() / 2.0
}

/// Adds a film `h` to `T∞` over triangle `tri`.
fn add_film(
    rows: &mut [BTreeMap<usize, f64>],
    rhs: &mut [f64],
    nodes: &[[f64; 3]],
    tri: [usize; 3],
    h: f64,
    t_inf: f64,
) {
    let area = triangle_area(tri.map(|n| nodes[n]));
    for (i, &a) in tri.iter().enumerate() {
        for (j, &b) in tri.iter().enumerate() {
            let w = if i == j { 2.0 } else { 1.0 };
            *rows[a].entry(b).or_insert(0.0) += h * area / 12.0 * w;
        }
        rhs[a] += h * t_inf * area / 3.0;
    }
}

/// Solve one steady thermal case.
///
/// # Errors
/// [`FemError`] for an empty or degenerate mesh, an element without a
/// positive conductivity, a model with nothing setting its temperature
/// level (no prescribed temperature, convection or radiation), or a solve
/// that does not converge.
pub fn solve_thermal(
    mesh: &TetMesh,
    conductivity: &[f64],
    case: &ThermalCase,
) -> Result<ThermalResult, FemError> {
    if mesh.tets.is_empty() {
        return Err(FemError::EmptyMesh);
    }
    if case.fixed.is_empty() && case.convection.is_empty() && case.radiation.is_empty() {
        return Err(FemError::Unrestrained);
    }
    let n = mesh.nodes.len();
    let mut base: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); n];
    let mut grads = Vec::with_capacity(mesh.tets.len());
    for (e, tet) in mesh.tets.iter().enumerate() {
        let k = conductivity
            .get(*mesh.material.get(e).unwrap_or(&usize::MAX))
            .copied()
            .filter(|k| *k > 0.0 && k.is_finite())
            .ok_or(FemError::BadMaterial(e))?;
        let (g, vol) = gradients(tet.map(|i| mesh.nodes[i]));
        if vol.is_nan() || vol <= 0.0 {
            return Err(FemError::DegenerateElement(e));
        }
        for i in 0..4 {
            for j in 0..4 {
                let c = k * vol * (g[i][0] * g[j][0] + g[i][1] * g[j][1] + g[i][2] * g[j][2]);
                *base[tet[i]].entry(tet[j]).or_insert(0.0) += c;
            }
        }
        grads.push((g, k));
    }
    let mut base_rhs = vec![0.0; n];
    for &(node, q) in &case.heat {
        if node < n {
            base_rhs[node] += q;
        }
    }
    for (c, g) in &case.links {
        if !g.is_finite() || *g <= 0.0 || c.iter().any(|&(d, _)| d >= n) {
            continue;
        }
        for &(i, ci) in c {
            for &(j, cj) in c {
                *base[i].entry(j).or_insert(0.0) += g * ci * cj;
            }
        }
    }
    for &(tri, h, t_inf) in &case.convection {
        add_film(&mut base, &mut base_rhs, &mesh.nodes, tri, h, t_inf);
    }
    // The first radiation pass linearises about the ambient temperatures.
    let mut t = vec![
        case.radiation
            .iter()
            .map(|r| r.2)
            .chain(case.fixed.values().copied())
            .fold(0.0_f64, f64::max);
        n
    ];
    let mut iterations = 0;
    let passes = if case.radiation.is_empty() {
        1
    } else {
        MAX_RADIATION_PASSES
    };
    let mut settled = false;
    for _ in 0..passes {
        let mut rows = base.clone();
        let mut rhs = base_rhs.clone();
        for &(tri, eps, t_inf) in &case.radiation {
            // ε σ (T⁴ − T∞⁴) = h_r (T − T∞), h_r = ε σ (T² + T∞²)(T + T∞).
            let tm = tri.iter().map(|&i| t[i]).sum::<f64>() / 3.0;
            let hr = eps * STEFAN_BOLTZMANN * (tm * tm + t_inf * t_inf) * (tm + t_inf);
            add_film(&mut rows, &mut rhs, &mesh.nodes, tri, hr, t_inf);
        }
        // Eliminate the prescribed temperatures.
        for (i, row) in rows.iter().enumerate() {
            if case.fixed.contains_key(&i) {
                continue;
            }
            for (&j, &kij) in row {
                if let Some(v) = case.fixed.get(&j) {
                    rhs[i] -= kij * v;
                }
            }
        }
        for (i, row) in rows.iter_mut().enumerate() {
            if let Some(&v) = case.fixed.get(&i) {
                row.clear();
                row.insert(i, 1.0);
                rhs[i] = v;
            } else {
                row.retain(|j, _| !case.fixed.contains_key(j));
            }
        }
        let k = Csr::from_rows(rows);
        let (next, it) = pcg(&k, &rhs, &t, 1e-12, 20 * n + 100)?;
        iterations += it;
        let change = next
            .iter()
            .zip(&t)
            .fold(0.0_f64, |m, (a, b)| m.max((a - b).abs()));
        let level = next.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        t = next;
        if change <= 1e-10 * level.max(1.0) || case.radiation.is_empty() {
            settled = true;
            break;
        }
    }
    if !settled {
        return Err(FemError::NoConvergence);
    }
    let mut gradient = Vec::with_capacity(mesh.tets.len());
    let mut flux = Vec::with_capacity(mesh.tets.len());
    for (tet, (g, k)) in mesh.tets.iter().zip(&grads) {
        let mut gr = [0.0; 3];
        for (i, &node) in tet.iter().enumerate() {
            for a in 0..3 {
                gr[a] += g[i][a] * t[node];
            }
        }
        gradient.push(gr);
        flux.push(gr.map(|c| -k * c));
    }
    Ok(ThermalResult {
        temperature: t,
        gradient,
        flux,
        iterations,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fem::box_mesh;

    /// The boundary triangles of `box_mesh` on the plane `axis = value`.
    fn face(mesh: &TetMesh, axis: usize, value: f64) -> Vec<[usize; 3]> {
        let mut out = Vec::new();
        for tet in &mesh.tets {
            for skip in 0..4 {
                let tri: Vec<usize> = (0..4).filter(|&k| k != skip).map(|k| tet[k]).collect();
                if tri
                    .iter()
                    .all(|&n| (mesh.nodes[n][axis] - value).abs() < 1e-12)
                {
                    out.push([tri[0], tri[1], tri[2]]);
                }
            }
        }
        out
    }

    /// Two prescribed end temperatures give a linear profile and the flux
    /// k·ΔT/L.
    #[test]
    fn slab_between_two_temperatures_is_linear() {
        let mesh = box_mesh([2.0, 1.0, 1.0], [4, 2, 2]);
        let mut case = ThermalCase::default();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                case.fixed.insert(n, 400.0);
            }
            if p[0] == 2.0 {
                case.fixed.insert(n, 300.0);
            }
        }
        let r = solve_thermal(&mesh, &[50.0], &case).unwrap();
        for (n, p) in mesh.nodes.iter().enumerate() {
            let exact = 400.0 - 50.0 * p[0];
            assert!((r.temperature[n] - exact).abs() < 1e-8, "{n}");
        }
        for q in &r.flux {
            assert!((q[0] - 50.0 * 50.0).abs() < 1e-6, "{q:?}");
            assert!(q[1].abs() < 1e-6 && q[2].abs() < 1e-6);
        }
    }

    /// A slab heated at one end by a known power and cooled by convection
    /// at the other: the cooled face sits at T∞ + Q/(hA) and the heated face
    /// Q·L/(kA) above it.
    #[test]
    fn heat_in_convection_out_balances() {
        let mesh = box_mesh([2.0, 1.0, 1.0], [4, 2, 2]);
        let mut case = ThermalCase::default();
        let hot: Vec<usize> = (0..mesh.nodes.len())
            .filter(|&n| mesh.nodes[n][0] == 0.0)
            .collect();
        // Consistent nodal shares of a uniform flux over the unit face.
        let q_total = 100.0;
        for tri in face(&mesh, 0, 0.0) {
            let a = triangle_area(tri.map(|n| mesh.nodes[n]));
            for &n in &tri {
                case.heat.push((n, q_total * a / 3.0));
            }
        }
        let h = 20.0;
        for tri in face(&mesh, 0, 2.0) {
            case.convection.push((tri, h, 300.0));
        }
        let k = 50.0;
        let r = solve_thermal(&mesh, &[k], &case).unwrap();
        let cold = 300.0 + q_total / h;
        let warm = cold + q_total * 2.0 / k;
        for (n, p) in mesh.nodes.iter().enumerate() {
            let exact = warm - (warm - cold) * p[0] / 2.0;
            assert!(
                (r.temperature[n] - exact).abs() < 1e-6,
                "{n}: {}",
                r.temperature[n]
            );
        }
        assert!(hot.iter().all(|&n| (r.temperature[n] - warm).abs() < 1e-6));
    }

    /// Radiation alone balancing a heat input settles at the temperature
    /// where εσ(T⁴ − T∞⁴)·A equals the power.
    #[test]
    fn radiation_balance_is_reached() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [2, 2, 2]);
        let mut case = ThermalCase::default();
        let q = 50.0;
        for tri in face(&mesh, 0, 0.0) {
            let a = triangle_area(tri.map(|n| mesh.nodes[n]));
            for &n in &tri {
                case.heat.push((n, q * a / 3.0));
            }
        }
        let (eps, t_inf) = (0.8, 300.0);
        for tri in face(&mesh, 0, 1.0) {
            case.radiation.push((tri, eps, t_inf));
        }
        // The flow is one-dimensional, so the radiating face is isothermal at
        // the balance temperature whatever the conductivity.
        let r = solve_thermal(&mesh, &[50.0], &case).unwrap();
        let t4 = q / (eps * STEFAN_BOLTZMANN) + t_inf.powi(4);
        let exact = t4.powf(0.25);
        let t_far = mesh
            .nodes
            .iter()
            .position(|p| p[0] == 1.0)
            .map(|n| r.temperature[n])
            .unwrap();
        assert!((t_far - exact).abs() < 1e-3, "{t_far} {exact}");
    }

    /// Two blocks joined only by stiff links across their shared face
    /// conduct like one: the temperature runs linearly across both.
    #[test]
    fn links_join_two_meshes() {
        let a = box_mesh([1.0, 1.0, 1.0], [2, 2, 2]);
        let mut mesh = a.clone();
        let off = mesh.nodes.len();
        for p in &a.nodes {
            mesh.nodes.push([p[0] + 1.0, p[1], p[2]]);
        }
        for t in &a.tets {
            mesh.tets.push(t.map(|n| n + off));
            mesh.material.push(0);
        }
        let mut case = ThermalCase::default();
        for (n, p) in a.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                case.fixed.insert(n, 400.0);
            }
            if p[0] == 1.0 {
                // The second block's node at the same point.
                let k = a
                    .nodes
                    .iter()
                    .position(|q| q[0] == 0.0 && q[1] == p[1] && q[2] == p[2])
                    .unwrap();
                case.links.push((vec![(n, 1.0), (off + k, -1.0)], 1.0e6));
            }
        }
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 2.0 {
                case.fixed.insert(n, 300.0);
            }
        }
        let r = solve_thermal(&mesh, &[50.0], &case).unwrap();
        for (n, p) in mesh.nodes.iter().enumerate() {
            let exact = 400.0 - 50.0 * p[0];
            assert!(
                (r.temperature[n] - exact).abs() < 1e-2,
                "{n} {p:?}: {}",
                r.temperature[n]
            );
        }
    }

    #[test]
    fn failures() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [1, 1, 1]);
        assert_eq!(
            solve_thermal(&TetMesh::default(), &[1.0], &ThermalCase::default()),
            Err(FemError::EmptyMesh)
        );
        assert_eq!(
            solve_thermal(&mesh, &[1.0], &ThermalCase::default()),
            Err(FemError::Unrestrained)
        );
        let mut case = ThermalCase::default();
        case.fixed.insert(0, 300.0);
        assert_eq!(
            solve_thermal(&mesh, &[0.0], &case),
            Err(FemError::BadMaterial(0))
        );
    }
}
