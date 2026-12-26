//! Heat conduction on four-node or ten-node tetrahedra.
//!
//! Each element conducts with an isotropic conductivity k: its conductance
//! is `∫ k ∇Nᵢ·∇Nⱼ dV`. Boundary faces (three or six nodes) exchange heat by convection,
//! `h·(T − T∞)`, with the consistent face matrix `∫ h Nᵢ Nⱼ dA`, and
//! by radiation, `ε·σ·(T⁴ − T∞⁴)`, linearised about the last iterate and
//! repeated until the temperatures settle. Prescribed temperatures are
//! eliminated, nodal heat enters the right-hand side, and the system is
//! solved by the Jacobi-preconditioned conjugate gradient of [`crate::fem`].
//!
//! Units are whatever the caller uses consistently; in the internal units
//! conductivity is kg·cm/(s³·K), the film coefficient kg/(s³·K) and heat
//! kg·cm²/s³.

use std::collections::BTreeMap;

use crate::fem::{Csr, Element, FemError, TetMesh, element, face_points, lumped_weights, pcg};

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

/// Adds a film `h` to `T∞` over the face with nodes `face`: the consistent
/// matrix `∫ h Nᵢ Nⱼ dA` and the load `∫ h T∞ Nᵢ dA`.
fn add_film(
    rows: &mut [BTreeMap<usize, f64>],
    rhs: &mut [f64],
    nodes: &[[f64; 3]],
    face: &[usize],
    h: f64,
    t_inf: f64,
) {
    for p in face_points(nodes, face) {
        for (i, &a) in face.iter().enumerate() {
            for (j, &b) in face.iter().enumerate() {
                *rows[a].entry(b).or_insert(0.0) += h * p.w * p.n[i] * p.n[j];
            }
            rhs[a] += h * t_inf * p.w * p.n[i];
        }
    }
}

/// The area-average temperature of a face.
fn face_mean(nodes: &[[f64; 3]], face: &[usize], t: &[f64]) -> f64 {
    let mut area = 0.0;
    let mut sum = 0.0;
    for p in face_points(nodes, face) {
        area += p.w;
        sum += p.w * p.n.iter().zip(face).map(|(n, &i)| n * t[i]).sum::<f64>();
    }
    if area > 0.0 { sum / area } else { 0.0 }
}

/// The assembled conduction problem of a case: the conductance rows with
/// the links and convection films, the heat-and-film right-hand side, each
/// element prepared for integration with its conductivity, and the nodes of
/// each radiation face.
struct Assembly {
    rows: Vec<BTreeMap<usize, f64>>,
    rhs: Vec<f64>,
    elements: Vec<(Element, f64)>,
    radiation_faces: Vec<Vec<usize>>,
}

fn assemble(
    mesh: &TetMesh,
    conductivity: &[f64],
    case: &ThermalCase,
) -> Result<Assembly, FemError> {
    if mesh.tets.is_empty() {
        return Err(FemError::EmptyMesh);
    }
    let n = mesh.nodes.len();
    let mut rows: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); n];
    let mut elements = Vec::with_capacity(mesh.tets.len());
    for e in 0..mesh.tets.len() {
        let k = conductivity
            .get(*mesh.material.get(e).unwrap_or(&usize::MAX))
            .copied()
            .filter(|k| *k > 0.0 && k.is_finite())
            .ok_or(FemError::BadMaterial(e))?;
        let el = element(mesh, e)?;
        for p in &el.points {
            for (i, gi) in p.grad.iter().enumerate() {
                for (j, gj) in p.grad.iter().enumerate() {
                    let c = k * p.w * (gi[0] * gj[0] + gi[1] * gj[1] + gi[2] * gj[2]);
                    *rows[el.nodes[i]].entry(el.nodes[j]).or_insert(0.0) += c;
                }
            }
        }
        elements.push((el, k));
    }
    let mut rhs = vec![0.0; n];
    for &(node, q) in &case.heat {
        if node < n {
            rhs[node] += q;
        }
    }
    for (c, g) in &case.links {
        if !g.is_finite() || *g <= 0.0 || c.iter().any(|&(d, _)| d >= n) {
            continue;
        }
        for &(i, ci) in c {
            for &(j, cj) in c {
                *rows[i].entry(j).or_insert(0.0) += g * ci * cj;
            }
        }
    }
    let edges = mesh.edge_map();
    for &(tri, h, t_inf) in &case.convection {
        let face = TetMesh::face_nodes(tri, &edges);
        add_film(&mut rows, &mut rhs, &mesh.nodes, &face, h, t_inf);
    }
    let radiation_faces = case
        .radiation
        .iter()
        .map(|&(tri, _, _)| TetMesh::face_nodes(tri, &edges))
        .collect();
    Ok(Assembly {
        rows,
        rhs,
        elements,
        radiation_faces,
    })
}

/// Solves `rows · T = rhs` plus the case's radiation, linearised about the
/// last iterate and repeated until the temperatures settle, with the case's
/// prescribed temperatures held. `t` is the starting iterate and receives
/// the solution; the conjugate-gradient iterations are returned.
fn solve_with_radiation(
    mesh: &TetMesh,
    a: &Assembly,
    rows: &[BTreeMap<usize, f64>],
    rhs: &[f64],
    case: &ThermalCase,
    t: &mut Vec<f64>,
) -> Result<usize, FemError> {
    let n = mesh.nodes.len();
    let mut iterations = 0;
    let passes = if case.radiation.is_empty() {
        1
    } else {
        MAX_RADIATION_PASSES
    };
    for _ in 0..passes {
        let mut rows = rows.to_vec();
        let mut rhs = rhs.to_vec();
        for (&(_, eps, t_inf), face) in case.radiation.iter().zip(&a.radiation_faces) {
            // ε σ (T⁴ − T∞⁴) = h_r (T − T∞), h_r = ε σ (T² + T∞²)(T + T∞),
            // about the face's mean temperature.
            let tm = face_mean(&mesh.nodes, face, t);
            let hr = eps * STEFAN_BOLTZMANN * (tm * tm + t_inf * t_inf) * (tm + t_inf);
            add_film(&mut rows, &mut rhs, &mesh.nodes, face, hr, t_inf);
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
        let (next, it) = pcg(&k, &rhs, &t[..], 1e-12, 20 * n + 100)?;
        iterations += it;
        let change = next
            .iter()
            .zip(t.iter())
            .fold(0.0_f64, |m, (a, b)| m.max((a - b).abs()));
        let level = next.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        *t = next;
        if change <= 1e-10 * level.max(1.0) || case.radiation.is_empty() {
            return Ok(iterations);
        }
    }
    Err(FemError::NoConvergence)
}

/// The element gradients and fluxes of temperatures `t`: each the volume
/// average over the element's integration points.
fn element_fields(elements: &[(Element, f64)], t: &[f64]) -> (Vec<[f64; 3]>, Vec<[f64; 3]>) {
    let mut gradient = Vec::with_capacity(elements.len());
    let mut flux = Vec::with_capacity(elements.len());
    for (el, k) in elements {
        let mut gr = [0.0; 3];
        for p in &el.points {
            for (g, &node) in p.grad.iter().zip(&el.nodes) {
                for a in 0..3 {
                    gr[a] += p.w * g[a] * t[node];
                }
            }
        }
        let gr = gr.map(|v| v / el.volume);
        gradient.push(gr);
        flux.push(gr.map(|c| -k * c));
    }
    (gradient, flux)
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
    let a = assemble(mesh, conductivity, case)?;
    // The first radiation pass linearises about the ambient temperatures.
    let mut t = vec![
        case.radiation
            .iter()
            .map(|r| r.2)
            .chain(case.fixed.values().copied())
            .fold(0.0_f64, f64::max);
        mesh.nodes.len()
    ];
    let iterations = solve_with_radiation(mesh, &a, &a.rows, &a.rhs, case, &mut t)?;
    let (gradient, flux) = element_fields(&a.elements, &t);
    Ok(ThermalResult {
        temperature: t,
        gradient,
        flux,
        iterations,
    })
}

/// The fewest time steps a transient solve takes over its whole duration.
pub const MIN_TRANSIENT_STEPS: usize = 100;

/// Solve one transient thermal case.
///
/// The temperatures start uniform at `initial` at time 0 and are carried
/// to each of `times` (ascending, positive) by implicit Euler steps on the
/// lumped heat capacity: each element's `ρ·c·V` (from `capacity`, by
/// material) is shared out by [`crate::fem::lumped_weights`], and a step of length
/// `Δt` solves `(C/Δt + K)·Tₙ₊₁ = C/Δt·Tₙ + Q`, with the radiation
/// linearised about the latest iterate as in the steady solve. Prescribed
/// temperatures hold from the first step on. Each interval between output
/// times is split into equal steps no longer than the whole duration over
/// [`MIN_TRANSIENT_STEPS`].
///
/// Returns one result per output time.
///
/// # Errors
/// [`FemError`] for an empty or degenerate mesh, an element without a
/// positive conductivity or heat capacity, output times that are not
/// positive and ascending, or a step that does not converge.
pub fn solve_thermal_transient(
    mesh: &TetMesh,
    conductivity: &[f64],
    capacity: &[f64],
    case: &ThermalCase,
    initial: f64,
    times: &[f64],
) -> Result<Vec<ThermalResult>, FemError> {
    let a = assemble(mesh, conductivity, case)?;
    let n = mesh.nodes.len();
    let mut lumped = vec![0.0; n];
    for (e, (el, _)) in a.elements.iter().enumerate() {
        let c = capacity
            .get(mesh.material[e])
            .copied()
            .filter(|c| *c > 0.0 && c.is_finite())
            .ok_or(FemError::BadMaterial(e))?;
        for (&node, w) in el.nodes.iter().zip(lumped_weights(el)) {
            lumped[node] += c * w;
        }
    }
    let mut previous = 0.0_f64;
    for &time in times {
        if !time.is_finite() || time <= previous {
            return Err(FemError::BadTimes);
        }
        previous = time;
    }
    let duration = times.last().copied().unwrap_or(0.0);
    let longest = duration / MIN_TRANSIENT_STEPS as f64;
    let mut t = vec![initial; n];
    let mut now = 0.0_f64;
    let mut out = Vec::with_capacity(times.len());
    for &time in times {
        let gap = time - now;
        let steps = ((gap / longest).ceil() as usize).max(1);
        let dt = gap / steps as f64;
        let mut rows = a.rows.clone();
        for (i, row) in rows.iter_mut().enumerate() {
            if lumped[i] > 0.0 {
                *row.entry(i).or_insert(0.0) += lumped[i] / dt;
            }
        }
        let mut iterations = 0;
        for _ in 0..steps {
            let rhs: Vec<f64> = a
                .rhs
                .iter()
                .zip(&lumped)
                .zip(&t)
                .map(|((q, c), ti)| q + c / dt * ti)
                .collect();
            iterations += solve_with_radiation(mesh, &a, &rows, &rhs, case, &mut t)?;
        }
        now = time;
        let (gradient, flux) = element_fields(&a.elements, &t);
        out.push(ThermalResult {
            temperature: t.clone(),
            gradient,
            flux,
            iterations,
        });
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fem::box_mesh;
    use crate::tetmesh::triangle_area;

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

    /// A body cooled only by a uniform film with a high conductivity stays
    /// near uniform and follows the lumped decay
    /// `T∞ + (T₀ − T∞)·exp(−h·A·t/(ρ·c·V))`.
    #[test]
    fn lumped_cooling_follows_exponential_decay() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [2, 2, 2]);
        let mut case = ThermalCase::default();
        let (h, t_inf) = (2.0, 300.0);
        for (axis, value) in [(0, 0.0), (0, 1.0), (1, 0.0), (1, 1.0), (2, 0.0), (2, 1.0)] {
            for tri in face(&mesh, axis, value) {
                case.convection.push((tri, h, t_inf));
            }
        }
        let rho_c = 100.0;
        let times = [2.0, 5.0, 10.0];
        let r = solve_thermal_transient(&mesh, &[1.0e6], &[rho_c], &case, 400.0, &times).unwrap();
        assert_eq!(r.len(), 3);
        let tau = rho_c * 1.0 / (h * 6.0);
        for (res, &time) in r.iter().zip(&times) {
            let exact = t_inf + 100.0 * (-time / tau).exp();
            for &v in &res.temperature {
                // Implicit Euler with steps of an eighty-third of the time
                // constant: within half a percent of the initial excess.
                assert!((v - exact).abs() < 0.5, "{time}: {v} {exact}");
            }
        }
        // Long after the time constant the body is at the ambient.
        let late = solve_thermal_transient(&mesh, &[1.0e6], &[rho_c], &case, 400.0, &[50.0 * tau])
            .unwrap();
        assert!(late[0].temperature.iter().all(|v| (v - t_inf).abs() < 1e-6));
    }

    /// A prescribed face temperature drives the slab towards the steady
    /// linear profile, monotonically.
    #[test]
    fn prescribed_temperature_reaches_steady_state() {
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
        let r =
            solve_thermal_transient(&mesh, &[50.0], &[10.0], &case, 300.0, &[0.05, 20.0]).unwrap();
        let mid = mesh
            .nodes
            .iter()
            .position(|p| p[0] == 1.0 && p[1] == 0.5 && p[2] == 0.5)
            .unwrap();
        assert!(r[0].temperature[mid] > 300.0 && r[0].temperature[mid] < 350.0);
        for (n, p) in mesh.nodes.iter().enumerate() {
            let exact = 400.0 - 50.0 * p[0];
            assert!((r[1].temperature[n] - exact).abs() < 1e-6, "{n}");
        }
    }

    #[test]
    fn transient_failures() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [1, 1, 1]);
        let case = ThermalCase::default();
        assert_eq!(
            solve_thermal_transient(&mesh, &[1.0], &[0.0], &case, 300.0, &[1.0]),
            Err(FemError::BadMaterial(0))
        );
        assert_eq!(
            solve_thermal_transient(&mesh, &[1.0], &[1.0], &case, 300.0, &[2.0, 1.0]),
            Err(FemError::BadTimes)
        );
        // Without any boundary exchange the temperature stays put.
        let r = solve_thermal_transient(&mesh, &[1.0], &[1.0], &case, 300.0, &[1.0]).unwrap();
        assert!(r[0].temperature.iter().all(|v| (v - 300.0).abs() < 1e-9));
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

    /// The consistent nodal shares of a uniform flux `q` per area over the
    /// faces of `mesh` on the plane `axis = value` (three- or six-node).
    fn face_heat(mesh: &TetMesh, axis: usize, value: f64, q: f64) -> Vec<(usize, f64)> {
        let edges = mesh.edge_map();
        let mut out = Vec::new();
        for tri in face(mesh, axis, value) {
            let nodes = TetMesh::face_nodes(tri, &edges);
            for p in face_points(&mesh.nodes, &nodes) {
                for (&n, ni) in nodes.iter().zip(&p.n) {
                    out.push((n, q * p.w * ni));
                }
            }
        }
        out
    }

    #[test]
    fn quadratic_heat_in_convection_out_balances() {
        let mesh = box_mesh([2.0, 1.0, 1.0], [2, 1, 1]).to_quadratic();
        let mut case = ThermalCase::default();
        let q_total = 100.0;
        case.heat = face_heat(&mesh, 0, 0.0, q_total);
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
        for g in &r.gradient {
            assert!((g[0] + (warm - cold) / 2.0).abs() < 1e-6);
        }
    }

    /// A slab heated uniformly through its volume with both ends held: the
    /// profile `T₀ + q·x·(L − x)/(2k)` is quadratic, which ten-node elements
    /// reproduce exactly at every node.
    #[test]
    fn quadratic_elements_reproduce_a_heated_slab_exactly() {
        let (l, k, q, t0) = (2.0, 10.0, 300.0, 280.0);
        let mesh = box_mesh([l, 1.0, 1.0], [2, 1, 1]).to_quadratic();
        let mut case = ThermalCase::default();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 || p[0] == l {
                case.fixed.insert(n, t0);
            }
        }
        for e in 0..mesh.tets.len() {
            let el = crate::fem::element(&mesh, e).unwrap();
            for (&n, w) in el.nodes.iter().zip(crate::fem::nodal_weights(&el)) {
                case.heat.push((n, q * w));
            }
        }
        let r = solve_thermal(&mesh, &[k], &case).unwrap();
        for (n, p) in mesh.nodes.iter().enumerate() {
            let exact = t0 + q * p[0] * (l - p[0]) / (2.0 * k);
            assert!(
                (r.temperature[n] - exact).abs() < 1e-8,
                "{p:?}: {}",
                r.temperature[n]
            );
        }
    }

    #[test]
    fn quadratic_radiation_balance_is_reached() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [1, 1, 1]).to_quadratic();
        let mut case = ThermalCase::default();
        let q = 50.0;
        case.heat = face_heat(&mesh, 0, 0.0, q);
        let (eps, t_inf) = (0.8, 300.0);
        for tri in face(&mesh, 0, 1.0) {
            case.radiation.push((tri, eps, t_inf));
        }
        let r = solve_thermal(&mesh, &[50.0], &case).unwrap();
        let exact = (q / (eps * STEFAN_BOLTZMANN) + t_inf.powi(4)).powf(0.25);
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 1.0 {
                assert!(
                    (r.temperature[n] - exact).abs() < 1e-6,
                    "{}",
                    r.temperature[n]
                );
            }
        }
    }

    #[test]
    fn quadratic_lumped_cooling_follows_exponential_decay() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [1, 1, 1]).to_quadratic();
        let mut case = ThermalCase::default();
        let (h, t_inf) = (2.0, 300.0);
        for (axis, value) in [(0, 0.0), (0, 1.0), (1, 0.0), (1, 1.0), (2, 0.0), (2, 1.0)] {
            for tri in face(&mesh, axis, value) {
                case.convection.push((tri, h, t_inf));
            }
        }
        let rho_c = 100.0;
        let times = [2.0, 5.0, 10.0];
        let r = solve_thermal_transient(&mesh, &[1.0e6], &[rho_c], &case, 400.0, &times).unwrap();
        let tau = rho_c / (h * 6.0);
        for (res, &time) in r.iter().zip(&times) {
            let exact = t_inf + 100.0 * (-time / tau).exp();
            for &v in &res.temperature {
                assert!((v - exact).abs() < 0.5, "{time}: {v} {exact}");
            }
        }
    }
}
