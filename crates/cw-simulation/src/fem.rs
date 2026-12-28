//! Linear static finite-element analysis on four-node or ten-node
//! tetrahedra.
//!
//! The model is small-strain, isotropic linear elasticity. An element's
//! stiffness is `∫ Bᵀ D B dV`, with `B` the strain–displacement matrix from
//! the shape-function gradients and `D` the isotropic elasticity matrix: a
//! four-node tetrahedron has constant strain and one point integrates it
//! exactly; a ten-node one (corners, then the six mid-edge nodes) has linear
//! strain on a straight element and is integrated by the collapsed Gauss
//! rule of [`crate::tet10`], which also covers curved ones. The global
//! stiffness is assembled into a compressed sparse row matrix, fixed
//! degrees of freedom are eliminated by zeroing their rows and columns
//! (unit diagonal), and the system is solved with the Jacobi-preconditioned
//! conjugate gradient method. Units are whatever the caller uses
//! consistently (SI in the solve pipeline).

// The small dense matrices read most clearly with explicit row and column
// indices.
#![allow(clippy::needless_range_loop)]

use std::collections::BTreeMap;

/// One isotropic linear-elastic material.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Elastic {
    /// Young's modulus.
    pub youngs_modulus: f64,
    /// Poisson's ratio, in `[0, 0.5)`.
    pub poisson_ratio: f64,
    /// Mass density.
    pub density: f64,
    /// Yield strength (for the safety factor); 0 when unknown.
    pub yield_strength: f64,
}

impl Elastic {
    /// The 6×6 elasticity matrix in Voigt order `xx, yy, zz, xy, yz, zx`
    /// (engineering shear strains).
    #[must_use]
    pub fn d_matrix(&self) -> [[f64; 6]; 6] {
        let e = self.youngs_modulus;
        let nu = self.poisson_ratio;
        let c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mut d = [[0.0; 6]; 6];
        for i in 0..3 {
            for j in 0..3 {
                d[i][j] = if i == j { c * (1.0 - nu) } else { c * nu };
            }
            d[i + 3][i + 3] = c * (1.0 - 2.0 * nu) / 2.0;
        }
        d
    }
}

/// A tetrahedral mesh: node coordinates and elements with their material
/// index. An element is the four-node tetrahedron of `tets` or, when the mesh
/// is quadratic, the ten-node tetrahedron of its four corners and the six
/// edge nodes of `mids` (in [`crate::tet10::EDGES`] order).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TetMesh {
    /// The node coordinates.
    pub nodes: Vec<[f64; 3]>,
    /// The elements' corner nodes: four node indices each.
    pub tets: Vec<[usize; 4]>,
    /// The material index of each element.
    pub material: Vec<usize>,
    /// The edge nodes of each element, one per edge in
    /// [`crate::tet10::EDGES`] order; empty for a linear mesh.
    pub mids: Vec<[usize; 6]>,
}

impl TetMesh {
    /// The signed volume of element `e`'s corner tetrahedron (positive for
    /// the standard node order).
    #[must_use]
    pub fn volume(&self, e: usize) -> f64 {
        let [a, b, c, d] = self.tets[e].map(|i| self.nodes[i]);
        let u = sub(b, a);
        let v = sub(c, a);
        let w = sub(d, a);
        dot(u, cross(v, w)) / 6.0
    }

    /// Whether the elements are ten-node tetrahedra.
    #[must_use]
    pub fn is_quadratic(&self) -> bool {
        !self.mids.is_empty()
    }

    /// The nodes of element `e`: its four corners, then its six edge nodes
    /// when the mesh is quadratic.
    #[must_use]
    pub fn element_nodes(&self, e: usize) -> Vec<usize> {
        let mut out = self.tets[e].to_vec();
        if let Some(m) = self.mids.get(e) {
            out.extend_from_slice(m);
        }
        out
    }

    /// The edge node between corner nodes `a` and `b`, if the mesh is
    /// quadratic and some element has that edge.
    #[must_use]
    pub fn edge_node(&self, a: usize, b: usize) -> Option<usize> {
        for (e, tet) in self.tets.iter().enumerate() {
            let (Some(i), Some(j)) = (
                tet.iter().position(|&n| n == a),
                tet.iter().position(|&n| n == b),
            ) else {
                continue;
            };
            let k = crate::tet10::edge_index(i, j)?;
            return self.mids.get(e).map(|m| m[k]);
        }
        None
    }

    /// Every edge's node of a quadratic mesh, keyed by its corner pair
    /// (smaller index first); empty for a linear mesh.
    #[must_use]
    pub fn edge_map(&self) -> BTreeMap<(usize, usize), usize> {
        let mut out = BTreeMap::new();
        for (tet, m) in self.tets.iter().zip(&self.mids) {
            for (k, &(a, b)) in crate::tet10::EDGES.iter().enumerate() {
                let (p, q) = (tet[a], tet[b]);
                out.insert((p.min(q), p.max(q)), m[k]);
            }
        }
        out
    }

    /// The nodes of the boundary face with corners `tri`: the corners, then,
    /// when the mesh is quadratic, the edge nodes of its edges 1–2, 2–3 and
    /// 3–1 looked up in `edges` ([`Self::edge_map`]). An edge the map lacks
    /// leaves the face linear.
    #[must_use]
    pub fn face_nodes(tri: [usize; 3], edges: &BTreeMap<(usize, usize), usize>) -> Vec<usize> {
        let mut out = tri.to_vec();
        if edges.is_empty() {
            return out;
        }
        let mids: Option<Vec<usize>> = [(0, 1), (1, 2), (2, 0)]
            .iter()
            .map(|&(i, j)| {
                let (p, q) = (tri[i], tri[j]);
                edges.get(&(p.min(q), p.max(q))).copied()
            })
            .collect();
        if let Some(m) = mids {
            out.extend(m);
        }
        out
    }

    /// The quadratic form of a linear mesh: one new node at the midpoint of
    /// every edge, shared by the elements around it. A quadratic mesh is
    /// returned unchanged.
    #[must_use]
    pub fn to_quadratic(&self) -> Self {
        if self.is_quadratic() {
            return self.clone();
        }
        let mut nodes = self.nodes.clone();
        let mut edge_nodes: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut mids = Vec::with_capacity(self.tets.len());
        for tet in &self.tets {
            let mut m = [0; 6];
            for (k, &(a, b)) in crate::tet10::EDGES.iter().enumerate() {
                let (p, q) = (tet[a], tet[b]);
                let key = (p.min(q), p.max(q));
                m[k] = *edge_nodes.entry(key).or_insert_with(|| {
                    let (x, y) = (self.nodes[p], self.nodes[q]);
                    nodes.push([
                        0.5 * (x[0] + y[0]),
                        0.5 * (x[1] + y[1]),
                        0.5 * (x[2] + y[2]),
                    ]);
                    nodes.len() - 1
                });
            }
            mids.push(m);
        }
        Self {
            nodes,
            tets: self.tets.clone(),
            material: self.material.clone(),
            mids,
        }
    }

    /// The corner nodes of the mesh (the nodes of a linear mesh): edge nodes
    /// are not corners.
    #[must_use]
    pub fn corner_nodes(&self) -> std::collections::BTreeSet<usize> {
        self.tets.iter().flatten().copied().collect()
    }
}
/// The boundary conditions and loads of one static analysis.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StaticCase {
    /// Prescribed displacement components: `(node, axis) → value`.
    pub fixed: BTreeMap<(usize, usize), f64>,
    /// Nodal forces.
    pub forces: Vec<(usize, [f64; 3])>,
    /// A body acceleration (gravity), applied through each element's mass.
    pub acceleration: Option<[f64; 3]>,
    /// Homogeneous linear constraints `Σ c·u[dof] = 0`, each a list of
    /// `(dof, c)` with `dof = 3·node + axis`. They carry the supports that
    /// are not along a global axis (a frictionless face holds only its
    /// normal) and the ties that bond two meshes. After normalising the
    /// coefficients to unit length, each is enforced by an augmented
    /// Lagrangian: a penalty stiffness [`PENALTY_SCALE`] times the largest
    /// diagonal term, plus a multiplier updated until the constraint holds.
    pub constraints: Vec<Vec<(usize, f64)>>,
    /// Extra stiffness blocks: a dof list and the symmetric matrix over it
    /// (beams and springs that are not tetrahedra, such as a bolt shank).
    /// A block whose matrix does not match its dof list is ignored.
    pub blocks: Vec<(Vec<usize>, Vec<Vec<f64>>)>,
    /// The initial strain of each element in Voigt order (engineering
    /// shears), such as the thermal strain α·ΔT on the normal components; the
    /// stress is D·(ε − ε₀). An element's entry is a single strain that holds
    /// throughout it, or one strain per element node, interpolated by the
    /// shape functions; an entry of another length, and elements past the end
    /// of the list, have none.
    pub initial_strain: Vec<Vec<[f64; 6]>>,
    /// Extra translational masses at nodes (point masses carried by a
    /// coupling node). The natural-frequency analysis adds them to the
    /// lumped mass; the static solve ignores them (their weight is a load).
    pub masses: Vec<(usize, f64)>,
}

/// The penalty of a linear constraint, relative to the largest diagonal
/// stiffness term. Each multiplier update shrinks the constraint residual by
/// about this factor; kept moderate so the conjugate-gradient iteration stays
/// well conditioned.
pub const PENALTY_SCALE: f64 = 1.0e3;

/// The most multiplier updates of the augmented-Lagrangian constraint loop.
const MAX_MULTIPLIER_UPDATES: usize = 40;

/// The constraint residual accepted, relative to the largest displacement.
const CONSTRAINT_TOLERANCE: f64 = 1.0e-9;

/// How far the true residual of a converged conjugate-gradient solve may
/// exceed the iteration's tolerance. A solved system lands within a few
/// hundred times the tolerance; one with no solution stays at the size of
/// the load.
const TRUE_RESIDUAL_FACTOR: f64 = 1.0e6;

/// The results of one static analysis.
#[derive(Debug, Clone, PartialEq)]
pub struct StaticResult {
    /// Nodal displacements.
    pub displacement: Vec<[f64; 3]>,
    /// Element stresses in Voigt order.
    pub stress: Vec<[f64; 6]>,
    /// Each element's stress at its integration points (one point for a
    /// four-node element), in the element rule's order; the prestress of a
    /// buckling solve.
    pub point_stress: Vec<Vec<[f64; 6]>>,
    /// Element von Mises stresses.
    pub von_mises: Vec<f64>,
    /// Nodal von Mises stresses: the volume-weighted average of the
    /// elements around each node.
    pub nodal_von_mises: Vec<f64>,
    /// Element safety factors (yield / von Mises; infinite where the stress
    /// is zero or the yield unknown).
    pub safety_factor: Vec<f64>,
    /// Reaction forces at the fixed nodes.
    pub reactions: Vec<(usize, [f64; 3])>,
    /// The multiplier of each linear constraint of the case, in its order:
    /// the constraint force along the constraint's unit coefficients (0 for a
    /// constraint that was skipped as malformed). The force on dof `d` is
    /// `−multiplier · c_d`.
    pub multipliers: Vec<f64>,
    /// Conjugate-gradient iterations used.
    pub iterations: usize,
}

/// A solve failure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FemError {
    /// The mesh has no elements.
    EmptyMesh,
    /// An element has no positive volume.
    DegenerateElement(usize),
    /// An element's material index is out of range or its material is not
    /// usable.
    BadMaterial(usize),
    /// Missing or invalid integration-point stresses in a buckling analysis.
    BadStress(usize),
    /// Nothing restrains the model: the stiffness is singular.
    Unrestrained,
    /// The iteration did not converge.
    NoConvergence,
    /// The output times of a transient solve are not positive and
    /// ascending.
    BadTimes,
}

impl std::fmt::Display for FemError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::EmptyMesh => write!(f, "the mesh has no elements"),
            Self::DegenerateElement(e) => write!(f, "element {e} has no volume"),
            Self::BadMaterial(e) => write!(f, "element {e} has no usable material"),
            Self::BadStress(e) => write!(f, "invalid prestress for element {e}"),
            Self::Unrestrained => write!(f, "the model is not restrained"),
            Self::NoConvergence => write!(f, "the solver did not converge"),
            Self::BadTimes => write!(f, "the output times are not positive and ascending"),
        }
    }
}

impl std::error::Error for FemError {}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The shape-function gradients of a tetrahedron (one row per node) and its
/// volume.
pub(crate) fn gradients(p: [[f64; 3]; 4]) -> ([[f64; 3]; 4], f64) {
    let u = sub(p[1], p[0]);
    let v = sub(p[2], p[0]);
    let w = sub(p[3], p[0]);
    let det = dot(u, cross(v, w));
    let vol = det / 6.0;
    // Rows of the inverse Jacobian give the gradients of nodes 1..3.
    let g1 = cross(v, w).map(|x| x / det);
    let g2 = cross(w, u).map(|x| x / det);
    let g3 = cross(u, v).map(|x| x / det);
    let g0 = [
        -(g1[0] + g2[0] + g3[0]),
        -(g1[1] + g2[1] + g3[1]),
        -(g1[2] + g2[2] + g3[2]),
    ];
    ([g0, g1, g2, g3], vol)
}

/// One integration point of an element: the shape values, their global
/// gradients and the point's weight (Jacobian determinant times rule
/// weight, so the weights sum to the element volume).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct ElemPoint {
    /// The shape-function values, one per element node.
    pub(crate) n: Vec<f64>,
    /// The shape-function gradients, one per element node.
    pub(crate) grad: Vec<[f64; 3]>,
    /// The integration weight.
    pub(crate) w: f64,
}

/// An element prepared for integration: its nodes, its integration points
/// and its volume.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Element {
    /// The element's nodes ([`TetMesh::element_nodes`]).
    pub(crate) nodes: Vec<usize>,
    /// The integration points.
    pub(crate) points: Vec<ElemPoint>,
    /// The element volume.
    pub(crate) volume: f64,
}

/// The node coordinates of a ten-node element.
fn coords10(mesh: &TetMesh, nodes: &[usize]) -> [[f64; 3]; 10] {
    let mut x = [[0.0; 3]; 10];
    for (i, &n) in nodes.iter().enumerate().take(10) {
        x[i] = mesh.nodes[n];
    }
    x
}

/// The shape values and gradients of element `e` at natural point `xi`
/// (a four-node element's are the same everywhere). `None` for an element
/// that is inverted or degenerate there.
pub(crate) fn element_point(mesh: &TetMesh, e: usize, xi: [f64; 3]) -> Option<ElemPoint> {
    if mesh.is_quadratic() {
        let nodes = mesh.element_nodes(e);
        let p = crate::tet10::evaluate(&coords10(mesh, &nodes), xi)?;
        Some(ElemPoint {
            n: p.n.to_vec(),
            grad: p.grad.to_vec(),
            w: p.det,
        })
    } else {
        let (g, vol) = gradients(mesh.tets[e].map(|i| mesh.nodes[i]));
        if vol.is_nan() || vol <= 0.0 {
            return None;
        }
        let l = crate::tet10::barycentric(xi);
        Some(ElemPoint {
            n: l.to_vec(),
            grad: g.to_vec(),
            w: 6.0 * vol,
        })
    }
}

/// Element `e` prepared for integration. A four-node element has constant
/// gradients and one point at its centroid; a ten-node element uses the
/// element rule of [`crate::tet10::element_rule`].
///
/// # Errors
/// [`FemError::DegenerateElement`] when the element has no positive volume
/// or its Jacobian is not positive at an integration point.
pub(crate) fn element(mesh: &TetMesh, e: usize) -> Result<Element, FemError> {
    let nodes = mesh.element_nodes(e);
    if mesh.is_quadratic() {
        let x = coords10(mesh, &nodes);
        let mut points = Vec::with_capacity(crate::tet10::element_rule().len());
        let mut volume = 0.0;
        for &(xi, w) in crate::tet10::element_rule() {
            let p = crate::tet10::evaluate(&x, xi).ok_or(FemError::DegenerateElement(e))?;
            let w = p.det * w;
            volume += w;
            points.push(ElemPoint {
                n: p.n.to_vec(),
                grad: p.grad.to_vec(),
                w,
            });
        }
        Ok(Element {
            nodes,
            points,
            volume,
        })
    } else {
        let (g, vol) = gradients(mesh.tets[e].map(|i| mesh.nodes[i]));
        if vol.is_nan() || vol <= 0.0 {
            return Err(FemError::DegenerateElement(e));
        }
        Ok(Element {
            nodes,
            points: vec![ElemPoint {
                n: vec![0.25; 4],
                grad: g.to_vec(),
                w: vol,
            }],
            volume: vol,
        })
    }
}

/// One integration point of a boundary face: the shape values of the face
/// nodes, the area weight and the unit normal (by the right-hand rule on the
/// corner order).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct FacePoint {
    /// The shape-function values, one per face node.
    pub(crate) n: Vec<f64>,
    /// The area weight; the weights sum to the face area.
    pub(crate) w: f64,
    /// The unit normal.
    pub(crate) normal: [f64; 3],
}

/// The integration points of the face with nodes `face` (three corners, or
/// three corners and the edge nodes of edges 1–2, 2–3, 3–1) over node
/// coordinates `nodes`, by the face rule of [`crate::tet10::surface_rule`].
/// A three-node face is flat with linear shape functions; a six-node face is
/// the isoparametric quadratic triangle.
pub(crate) fn face_points(nodes: &[[f64; 3]], face: &[usize]) -> Vec<FacePoint> {
    let c = [nodes[face[0]], nodes[face[1]], nodes[face[2]]];
    let mid = |a: [f64; 3], b: [f64; 3]| [0, 1, 2].map(|i| 0.5 * (a[i] + b[i]));
    let quadratic = face.len() >= 6;
    let x: [[f64; 3]; 6] = if quadratic {
        [
            c[0],
            c[1],
            c[2],
            nodes[face[3]],
            nodes[face[4]],
            nodes[face[5]],
        ]
    } else {
        [
            c[0],
            c[1],
            c[2],
            mid(c[0], c[1]),
            mid(c[1], c[2]),
            mid(c[2], c[0]),
        ]
    };
    crate::tet10::surface_rule()
        .iter()
        .map(|&(xi, w)| {
            let l = crate::tet10::face_barycentric(xi);
            let (jac, normal) = crate::tet10::face_metric(&x, xi);
            let n = if quadratic {
                crate::tet10::face_shape(l).to_vec()
            } else {
                l.to_vec()
            };
            FacePoint {
                n,
                w: w * jac,
                normal,
            }
        })
        .collect()
}

/// The 6×3 strain–displacement block of one node with gradient `g`.
pub(crate) fn b_block(g: [f64; 3]) -> [[f64; 3]; 6] {
    [
        [g[0], 0.0, 0.0],
        [0.0, g[1], 0.0],
        [0.0, 0.0, g[2]],
        [g[1], g[0], 0.0],
        [0.0, g[2], g[1]],
        [g[2], 0.0, g[0]],
    ]
}

/// The strain at a point with node gradients `grad` for the element
/// displacements `u` (one per node).
pub(crate) fn strain_at(grad: &[[f64; 3]], u: &[[f64; 3]]) -> [f64; 6] {
    let mut eps = [0.0; 6];
    for (g, ui) in grad.iter().zip(u) {
        let b = b_block(*g);
        for r in 0..6 {
            eps[r] += (0..3).map(|a| b[r][a] * ui[a]).sum::<f64>();
        }
    }
    eps
}

/// `D · ε`.
pub(crate) fn stress_of(d: &[[f64; 6]; 6], eps: &[f64; 6]) -> [f64; 6] {
    let mut s = [0.0; 6];
    for i in 0..6 {
        s[i] = (0..6).map(|j| d[i][j] * eps[j]).sum();
    }
    s
}

/// The element stiffness `∫ Bᵀ D B dV` over the element's points.
fn element_stiffness(el: &Element, d: &[[f64; 6]; 6]) -> Vec<Vec<f64>> {
    let nn = el.nodes.len();
    let mut k = vec![vec![0.0; 3 * nn]; 3 * nn];
    for p in &el.points {
        let blocks: Vec<[[f64; 3]; 6]> = p.grad.iter().map(|&g| b_block(g)).collect();
        // D·B_j for every node j.
        let db: Vec<[[f64; 3]; 6]> = blocks
            .iter()
            .map(|b| {
                let mut out = [[0.0; 3]; 6];
                for r in 0..6 {
                    for c in 0..3 {
                        out[r][c] = (0..6).map(|m| d[r][m] * b[m][c]).sum();
                    }
                }
                out
            })
            .collect();
        for i in 0..nn {
            for j in 0..nn {
                for a in 0..3 {
                    for b in 0..3 {
                        let v: f64 = (0..6).map(|r| blocks[i][r][a] * db[j][r][b]).sum();
                        k[3 * i + a][3 * j + b] += p.w * v;
                    }
                }
            }
        }
    }
    k
}

/// The consistent nodal weights `∫ N_i dV` of an element (the share of a
/// uniform body load each node receives). A four-node element gives a
/// quarter of its volume to each corner; a ten-node element gives each
/// corner −1/20 and each edge node 1/5 of its volume when straight.
pub(crate) fn nodal_weights(el: &Element) -> Vec<f64> {
    if el.nodes.len() == 4 {
        return vec![el.volume / 4.0; 4];
    }
    let mut w = vec![0.0; el.nodes.len()];
    for p in &el.points {
        for (wi, ni) in w.iter_mut().zip(&p.n) {
            *wi += p.w * ni;
        }
    }
    w
}

/// The lumped (diagonal) mass factors of an element: per node, the share of
/// the element volume. A four-node element gives each corner a quarter; a
/// ten-node element uses the diagonal of its consistent matrix `∫ Nᵢ Nᵢ dV`
/// scaled so the shares sum to the volume, which keeps every share
/// positive.
pub(crate) fn lumped_weights(el: &Element) -> Vec<f64> {
    if el.nodes.len() == 4 {
        return vec![el.volume / 4.0; 4];
    }
    let mut diag = vec![0.0; el.nodes.len()];
    for p in &el.points {
        for (di, ni) in diag.iter_mut().zip(&p.n) {
            *di += p.w * ni * ni;
        }
    }
    let total: f64 = diag.iter().sum();
    if total > 0.0 {
        for di in &mut diag {
            *di *= el.volume / total;
        }
    }
    diag
}
/// A symmetric sparse matrix in compressed sparse row form.
#[derive(Debug, Clone)]
pub(crate) struct Csr {
    row_start: Vec<usize>,
    cols: Vec<usize>,
    vals: Vec<f64>,
}

impl Csr {
    pub(crate) fn from_rows(rows: Vec<BTreeMap<usize, f64>>) -> Self {
        let mut row_start = Vec::with_capacity(rows.len() + 1);
        let mut cols = Vec::new();
        let mut vals = Vec::new();
        row_start.push(0);
        for r in rows {
            for (c, v) in r {
                cols.push(c);
                vals.push(v);
            }
            row_start.push(cols.len());
        }
        Self {
            row_start,
            cols,
            vals,
        }
    }

    pub(crate) fn mul(&self, x: &[f64], y: &mut [f64]) {
        for (i, yi) in y.iter_mut().enumerate() {
            let mut s = 0.0;
            for k in self.row_start[i]..self.row_start[i + 1] {
                s += self.vals[k] * x[self.cols[k]];
            }
            *yi = s;
        }
    }

    pub(crate) fn diagonal(&self) -> Vec<f64> {
        (0..self.row_start.len() - 1)
            .map(|i| {
                (self.row_start[i]..self.row_start[i + 1])
                    .find(|&k| self.cols[k] == i)
                    .map_or(0.0, |k| self.vals[k])
            })
            .collect()
    }
}

/// Jacobi-preconditioned conjugate gradient for `A x = b`, from `x0`. The
/// tolerance is relative to `|b|`.
pub(crate) fn pcg(
    a: &Csr,
    b: &[f64],
    x0: &[f64],
    tol: f64,
    max_iter: usize,
) -> Result<(Vec<f64>, usize), FemError> {
    let n = b.len();
    let diag = a.diagonal();
    if diag.iter().any(|&d| d <= 0.0 || !d.is_finite()) {
        return Err(FemError::Unrestrained);
    }
    let bnorm = b.iter().map(|v| v * v).sum::<f64>().sqrt();
    if bnorm == 0.0 {
        return Ok((vec![0.0; n], 0));
    }
    let mut x = x0.to_vec();
    let mut r = vec![0.0; n];
    a.mul(&x, &mut r);
    for i in 0..n {
        r[i] = b[i] - r[i];
    }
    if r.iter().map(|v| v * v).sum::<f64>().sqrt() <= tol * bnorm {
        return Ok((x, 0));
    }
    let mut z: Vec<f64> = r.iter().zip(&diag).map(|(r, d)| r / d).collect();
    let mut p = z.clone();
    let mut rz: f64 = r.iter().zip(&z).map(|(a, b)| a * b).sum();
    let mut ap = vec![0.0; n];
    for it in 1..=max_iter {
        a.mul(&p, &mut ap);
        let pap: f64 = p.iter().zip(&ap).map(|(a, b)| a * b).sum();
        if pap <= 0.0 || !pap.is_finite() {
            return Err(FemError::Unrestrained);
        }
        let alpha = rz / pap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        let rnorm = r.iter().map(|v| v * v).sum::<f64>().sqrt();
        if rnorm <= tol * bnorm {
            // The updated residual drifts from the true one in finite
            // precision, and on a singular system with a load outside its
            // range it can fall to the tolerance while x runs off along
            // the null space. A true residual far above the tolerance
            // means the system has no solution: nothing holds some part.
            a.mul(&x, &mut ap);
            let true_r = ap
                .iter()
                .zip(b)
                .map(|(ax, bi)| (bi - ax) * (bi - ax))
                .sum::<f64>()
                .sqrt();
            if true_r > TRUE_RESIDUAL_FACTOR * tol.max(f64::EPSILON) * bnorm {
                return Err(FemError::Unrestrained);
            }
            return Ok((x, it));
        }
        for i in 0..n {
            z[i] = r[i] / diag[i];
        }
        let rz_new: f64 = r.iter().zip(&z).map(|(a, b)| a * b).sum();
        let beta = rz_new / rz;
        rz = rz_new;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
    }
    Err(FemError::NoConvergence)
}

/// The von Mises stress of a Voigt stress vector.
#[must_use]
pub fn von_mises(s: &[f64; 6]) -> f64 {
    let [xx, yy, zz, xy, yz, zx] = *s;
    (0.5 * ((xx - yy).powi(2) + (yy - zz).powi(2) + (zz - xx).powi(2))
        + 3.0 * (xy * xy + yz * yz + zx * zx))
        .sqrt()
}

/// The rigid-body test: a static case restrains the model when the fixed
/// components pin at least three non-collinear nodes in a way that removes
/// all six rigid motions. The check here is the conservative necessary
/// condition: at least six fixed components or linear constraints touching
/// at least three nodes, or the stiffness solve fails with
/// [`FemError::Unrestrained`].
fn obviously_unrestrained(case: &StaticCase) -> bool {
    let mut nodes: std::collections::BTreeSet<usize> = case.fixed.keys().map(|k| k.0).collect();
    for c in &case.constraints {
        nodes.extend(c.iter().map(|(dof, _)| dof / 3));
    }
    case.fixed.len() + case.constraints.len() < 6 || nodes.len() < 3
}

/// The assembled element and block stiffness of a mesh.
pub(crate) struct Assembly {
    /// The stiffness rows, one per dof.
    pub(crate) rows: Vec<BTreeMap<usize, f64>>,
    /// Each element prepared for integration, with its elasticity matrix.
    pub(crate) elements: Vec<(Element, [[f64; 6]; 6])>,
    /// Each element's volume.
    pub(crate) volumes: Vec<f64>,
}

/// Assembles the element stiffnesses of `mesh` and the extra `blocks`.
///
/// # Errors
/// [`FemError::BadMaterial`] or [`FemError::DegenerateElement`] for an
/// unusable element.
pub(crate) fn assemble(
    mesh: &TetMesh,
    materials: &[Elastic],
    blocks: &[(Vec<usize>, Vec<Vec<f64>>)],
) -> Result<Assembly, FemError> {
    let ndof = 3 * mesh.nodes.len();
    let mut rows: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); ndof];
    let mut elements = Vec::with_capacity(mesh.tets.len());
    let mut volumes = Vec::with_capacity(mesh.tets.len());
    for e in 0..mesh.tets.len() {
        let m = materials
            .get(*mesh.material.get(e).unwrap_or(&usize::MAX))
            .filter(|m| m.youngs_modulus > 0.0 && (0.0..0.5).contains(&m.poisson_ratio))
            .ok_or(FemError::BadMaterial(e))?;
        let el = element(mesh, e)?;
        let d = m.d_matrix();
        let ke = element_stiffness(&el, &d);
        let dofs: Vec<usize> = el
            .nodes
            .iter()
            .flat_map(|&n| [3 * n, 3 * n + 1, 3 * n + 2])
            .collect();
        for (i, &di) in dofs.iter().enumerate() {
            for (j, &dj) in dofs.iter().enumerate() {
                *rows[di].entry(dj).or_insert(0.0) += ke[i][j];
            }
        }
        volumes.push(el.volume);
        elements.push((el, d));
    }
    for (dofs, k) in blocks {
        if k.len() != dofs.len()
            || k.iter().any(|row| row.len() != dofs.len())
            || dofs.iter().any(|&d| d >= ndof)
        {
            continue;
        }
        for (i, &di) in dofs.iter().enumerate() {
            for (j, &dj) in dofs.iter().enumerate() {
                *rows[di].entry(dj).or_insert(0.0) += k[i][j];
            }
        }
    }
    Ok(Assembly {
        rows,
        elements,
        volumes,
    })
}
/// An assembled stiffness with its prescribed components and linear
/// constraints applied, ready to be solved for any right-hand side.
///
/// The prescribed rows become identity rows; their known columns move to
/// the right-hand side as a fixed lift. The linear constraints, normalised
/// to unit coefficient length, are enforced by an augmented Lagrangian: a
/// penalty stiffness plus a multiplier per constraint, updated until the
/// constraints hold.
pub(crate) struct ConstrainedSystem {
    pub(crate) k: Csr,
    cons: Vec<Vec<(usize, f64)>>,
    cons_index: Vec<usize>,
    constraint_count: usize,
    penalty: f64,
    prescribed: Vec<Option<f64>>,
    /// `Σ K_ij·val_j` over the prescribed columns, per free row.
    lift: Vec<f64>,
}

impl ConstrainedSystem {
    /// Applies the prescribed components and the linear constraints of
    /// `case` to the assembled `rows` of a mesh of `nodes` nodes.
    pub(crate) fn new(
        mut rows: Vec<BTreeMap<usize, f64>>,
        case: &StaticCase,
        nodes: usize,
    ) -> Self {
        let ndof = rows.len();
        let max_diag = rows
            .iter()
            .enumerate()
            .filter_map(|(i, r)| r.get(&i).copied())
            .fold(0.0_f64, f64::max);
        let penalty = PENALTY_SCALE * max_diag;
        let mut cons: Vec<Vec<(usize, f64)>> = Vec::new();
        let mut cons_index: Vec<usize> = Vec::new();
        for (index, c) in case.constraints.iter().enumerate() {
            let norm = c.iter().map(|(_, v)| v * v).sum::<f64>().sqrt();
            if norm == 0.0 || !norm.is_finite() || c.iter().any(|&(d, _)| d >= ndof) {
                continue;
            }
            let c: Vec<(usize, f64)> = c.iter().map(|&(d, v)| (d, v / norm)).collect();
            for &(i, ci) in &c {
                for &(j, cj) in &c {
                    *rows[i].entry(j).or_insert(0.0) += penalty * ci * cj;
                }
            }
            cons.push(c);
            cons_index.push(index);
        }
        let mut prescribed = vec![None; ndof];
        for (&(n, a), &val) in &case.fixed {
            if n < nodes && a < 3 {
                prescribed[3 * n + a] = Some(val);
            }
        }
        let mut lift = vec![0.0; ndof];
        for (i, row) in rows.iter().enumerate() {
            if prescribed[i].is_some() {
                continue;
            }
            for (&j, &kij) in row {
                if let Some(val) = prescribed[j] {
                    lift[i] += kij * val;
                }
            }
        }
        for (i, row) in rows.iter_mut().enumerate() {
            if prescribed[i].is_some() {
                row.clear();
                row.insert(i, 1.0);
            } else {
                row.retain(|j, _| prescribed[*j].is_none());
            }
        }
        Self {
            k: Csr::from_rows(rows),
            cons,
            cons_index,
            constraint_count: case.constraints.len(),
            penalty,
            prescribed,
            lift,
        }
    }

    /// Whether dof `d` is prescribed.
    pub(crate) fn is_prescribed(&self, d: usize) -> bool {
        self.prescribed[d].is_some()
    }

    /// Solves for the load `f`. With `homogeneous` the prescribed components
    /// are held at zero instead of their values (the eigenvalue solves).
    /// Returns the solution, the multiplier of each constraint of the case
    /// (in its order) and the iterations used.
    pub(crate) fn solve(
        &self,
        f: &[f64],
        homogeneous: bool,
    ) -> Result<(Vec<f64>, Vec<f64>, usize), FemError> {
        let ndof = f.len();
        let mut base = f.to_vec();
        for i in 0..ndof {
            match self.prescribed[i] {
                Some(val) => base[i] = if homogeneous { 0.0 } else { val },
                None if !homogeneous => base[i] -= self.lift[i],
                None => {}
            }
        }
        let max_iter = 20 * ndof + 100;
        let mut lambda = vec![0.0; self.cons.len()];
        // The eliminated rows are identities. Start exactly at their
        // prescribed displacements so their residual stays zero even when
        // the free rows are many orders of magnitude stiffer.
        let mut u: Vec<f64> = base
            .iter()
            .enumerate()
            .map(|(i, &v)| if self.is_prescribed(i) { v } else { 0. })
            .collect();
        let mut iterations = 0;
        let mut settled = self.cons.is_empty();
        for _ in 0..MAX_MULTIPLIER_UPDATES {
            let mut rhs = base.clone();
            for (c, l) in self.cons.iter().zip(&lambda) {
                for &(d, v) in c {
                    if self.prescribed[d].is_none() {
                        rhs[d] -= l * v;
                    }
                }
            }
            let (x, it) = pcg(&self.k, &rhs, &u, 1e-12, max_iter)?;
            u = x;
            iterations += it;
            if self.cons.is_empty() {
                break;
            }
            let umax = u.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            let mut worst = 0.0_f64;
            for (c, l) in self.cons.iter().zip(&mut lambda) {
                let g: f64 = c.iter().map(|&(d, v)| v * u[d]).sum();
                *l += self.penalty * g;
                worst = worst.max(g.abs());
            }
            if worst <= CONSTRAINT_TOLERANCE * umax || umax == 0.0 {
                settled = true;
                break;
            }
        }
        if !settled {
            return Err(FemError::NoConvergence);
        }
        let mut multipliers = vec![0.0; self.constraint_count];
        for (&index, &l) in self.cons_index.iter().zip(&lambda) {
            multipliers[index] = l;
        }
        Ok((u, multipliers, iterations))
    }
}

/// The initial strain of element `e` at a point with shape values `n`
/// ([`StaticCase::initial_strain`]).
fn initial_strain_at(case: &StaticCase, e: usize, n: &[f64]) -> Option<[f64; 6]> {
    let es = case.initial_strain.get(e)?;
    if es.len() == 1 {
        return Some(es[0]);
    }
    if es.len() != n.len() {
        return None;
    }
    let mut out = [0.0; 6];
    for (s, ni) in es.iter().zip(n) {
        for i in 0..6 {
            out[i] += ni * s[i];
        }
    }
    Some(out)
}

/// Solve one linear static case.
///
/// The body acceleration loads each node with its consistent share
/// `ρ ∫ Nᵢ dV` ([`nodal_weights`]); an initial strain loads it with
/// `∫ Bᵀ D ε₀ dV`. Element stresses are the volume averages over the
/// element's integration points; nodal von Mises stresses evaluate each
/// element's stress at its own nodes and average them over the elements
/// around the node, weighted by element volume.
///
/// # Errors
/// [`FemError`] for an empty or degenerate mesh, an unusable material, an
/// unrestrained model or a solve that does not converge.
pub fn solve_static(
    mesh: &TetMesh,
    materials: &[Elastic],
    case: &StaticCase,
) -> Result<StaticResult, FemError> {
    if mesh.tets.is_empty() {
        return Err(FemError::EmptyMesh);
    }
    if obviously_unrestrained(case) {
        return Err(FemError::Unrestrained);
    }
    let ndof = 3 * mesh.nodes.len();
    let assembly = assemble(mesh, materials, &case.blocks)?;
    let rows = assembly.rows;
    let elements = assembly.elements;
    let vols = assembly.volumes;
    let mut f = vec![0.0; ndof];
    // The body and initial-strain loads, kept apart for the reactions.
    let mut f_body = vec![0.0; ndof];
    for (e, (el, d)) in elements.iter().enumerate() {
        let m = &materials[mesh.material[e]];
        if let Some(acc) = case.acceleration {
            for (&n, w) in el.nodes.iter().zip(nodal_weights(el)) {
                for a in 0..3 {
                    f_body[3 * n + a] += m.density * w * acc[a];
                }
            }
        }
        for p in &el.points {
            if let Some(eps0) = initial_strain_at(case, e, &p.n) {
                let s0 = stress_of(d, &eps0);
                for (&n, &g) in el.nodes.iter().zip(&p.grad) {
                    let b = b_block(g);
                    for a in 0..3 {
                        f_body[3 * n + a] += p.w * (0..6).map(|k| b[k][a] * s0[k]).sum::<f64>();
                    }
                }
            }
        }
    }
    for (fi, bi) in f.iter_mut().zip(&f_body) {
        *fi += bi;
    }
    for (n, force) in &case.forces {
        for a in 0..3 {
            f[3 * n + a] += force[a];
        }
    }

    // Keep the unconstrained rows for the reactions.
    let full = Csr::from_rows(rows.clone());
    let system = ConstrainedSystem::new(rows, case, mesh.nodes.len());
    let (u, multipliers, iterations) = system.solve(&f, false)?;
    let displacement: Vec<[f64; 3]> = (0..mesh.nodes.len())
        .map(|n| [u[3 * n], u[3 * n + 1], u[3 * n + 2]])
        .collect();
    let stress_at = |e: usize, d: &[[f64; 6]; 6], p: &ElemPoint, nodes: &[usize]| {
        let ue: Vec<[f64; 3]> = nodes.iter().map(|&n| displacement[n]).collect();
        let mut eps = strain_at(&p.grad, &ue);
        if let Some(e0) = initial_strain_at(case, e, &p.n) {
            for i in 0..6 {
                eps[i] -= e0[i];
            }
        }
        stress_of(d, &eps)
    };
    // Element stresses: the volume average over the integration points.
    let mut stress = Vec::with_capacity(mesh.tets.len());
    let mut point_stress = Vec::with_capacity(mesh.tets.len());
    for (e, (el, d)) in elements.iter().enumerate() {
        let mut s = [0.0; 6];
        let mut at_points = Vec::with_capacity(el.points.len());
        for p in &el.points {
            let sp = stress_at(e, d, p, &el.nodes);
            for i in 0..6 {
                s[i] += p.w * sp[i];
            }
            at_points.push(sp);
        }
        stress.push(s.map(|v| v / el.volume));
        point_stress.push(at_points);
    }
    let vm: Vec<f64> = stress.iter().map(von_mises).collect();
    let mut nodal = vec![0.0; mesh.nodes.len()];
    let mut weight = vec![0.0; mesh.nodes.len()];
    for (e, (el, d)) in elements.iter().enumerate() {
        if mesh.is_quadratic() {
            for (k, &n) in el.nodes.iter().enumerate() {
                let Some(p) = element_point(mesh, e, crate::tet10::NODE_COORDS[k]) else {
                    continue;
                };
                let s = stress_at(e, d, &p, &el.nodes);
                nodal[n] += von_mises(&s) * vols[e];
                weight[n] += vols[e];
            }
        } else {
            for &n in &el.nodes {
                nodal[n] += vm[e] * vols[e];
                weight[n] += vols[e];
            }
        }
    }
    for (v, w) in nodal.iter_mut().zip(&weight) {
        if *w > 0.0 {
            *v /= w;
        }
    }
    let safety_factor = vm
        .iter()
        .enumerate()
        .map(|(e, &s)| {
            let y = materials[mesh.material[e]].yield_strength;
            if s > 0.0 && y > 0.0 {
                y / s
            } else {
                f64::INFINITY
            }
        })
        .collect();
    // Reactions: K u − f at the fixed components.
    let mut ku = vec![0.0; ndof];
    full.mul(&u, &mut ku);
    let mut f_ext = f_body;
    for (n, force) in &case.forces {
        for a in 0..3 {
            f_ext[3 * n + a] += force[a];
        }
    }
    let mut reactions: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
    for &(n, a) in case.fixed.keys() {
        let i = 3 * n + a;
        reactions.entry(n).or_insert([0.0; 3])[a] = ku[i] - f_ext[i];
    }
    Ok(StaticResult {
        displacement,
        stress,
        point_stress,
        von_mises: vm,
        nodal_von_mises: nodal,
        safety_factor,
        reactions: reactions.into_iter().collect(),
        iterations,
        multipliers,
    })
}

/// The section of a straight elastic beam.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BeamSection {
    /// Young's modulus.
    pub youngs_modulus: f64,
    /// The shear modulus.
    pub shear_modulus: f64,
    /// The cross-section area.
    pub area: f64,
    /// The second moment of area about each transverse axis.
    pub inertia: f64,
    /// The torsion constant.
    pub torsion: f64,
}

impl BeamSection {
    /// The solid round section of diameter `d`.
    #[must_use]
    pub fn round(d: f64, youngs_modulus: f64, poisson_ratio: f64) -> Self {
        let r = d / 2.0;
        let inertia = std::f64::consts::PI * r.powi(4) / 4.0;
        Self {
            youngs_modulus,
            shear_modulus: youngs_modulus / (2.0 * (1.0 + poisson_ratio)),
            area: std::f64::consts::PI * r * r,
            inertia,
            torsion: 2.0 * inertia,
        }
    }
}

/// The 12×12 stiffness of a straight Euler–Bernoulli beam from `a` to `b`
/// in global axes, over the dofs `[u_a, θ_a, u_b, θ_b]` (three each). The
/// section is symmetric, so the transverse axes are any pair orthogonal to
/// the beam. Returns `None` for a beam of zero length.
#[must_use]
pub fn beam_stiffness(a: [f64; 3], b: [f64; 3], s: &BeamSection) -> Option<Vec<Vec<f64>>> {
    let axis = sub(b, a);
    let l = dot(axis, axis).sqrt();
    if l.is_nan() || l <= 0.0 {
        return None;
    }
    let ex = axis.map(|c| c / l);
    // Any unit vector orthogonal to the axis.
    let helper = if ex[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let ey = {
        let c = cross(ex, helper);
        let n = dot(c, c).sqrt();
        c.map(|v| v / n)
    };
    let ez = cross(ex, ey);
    let ea = s.youngs_modulus * s.area / l;
    let gj = s.shear_modulus * s.torsion / l;
    let ei = s.youngs_modulus * s.inertia;
    let (k1, k2, k3, k4) = (
        12.0 * ei / l.powi(3),
        6.0 * ei / (l * l),
        4.0 * ei / l,
        2.0 * ei / l,
    );
    // Local dofs: 0 ux, 1 uy, 2 uz, 3 rx, 4 ry, 5 rz at a; 6..12 at b.
    let mut kl = [[0.0; 12]; 12];
    let mut put = |i: usize, j: usize, v: f64| {
        kl[i][j] += v;
        if i != j {
            kl[j][i] += v;
        }
    };
    put(0, 0, ea);
    put(6, 6, ea);
    put(0, 6, -ea);
    put(3, 3, gj);
    put(9, 9, gj);
    put(3, 9, -gj);
    // Bending in the x–y plane (uy, rz).
    put(1, 1, k1);
    put(7, 7, k1);
    put(1, 7, -k1);
    put(1, 5, k2);
    put(1, 11, k2);
    put(5, 7, -k2);
    put(7, 11, -k2);
    put(5, 5, k3);
    put(11, 11, k3);
    put(5, 11, k4);
    // Bending in the x–z plane (uz, ry).
    put(2, 2, k1);
    put(8, 8, k1);
    put(2, 8, -k1);
    put(2, 4, -k2);
    put(2, 10, -k2);
    put(4, 8, k2);
    put(8, 10, k2);
    put(4, 4, k3);
    put(10, 10, k3);
    put(4, 10, k4);
    // Rotate to global: K = Tᵀ Kl T with T block-diagonal of R (rows ex, ey, ez).
    let r = [ex, ey, ez];
    let mut kg = vec![vec![0.0; 12]; 12];
    for bi in 0..4 {
        for bj in 0..4 {
            for i in 0..3 {
                for j in 0..3 {
                    let mut v = 0.0;
                    for p in 0..3 {
                        for q in 0..3 {
                            v += r[p][i] * kl[3 * bi + p][3 * bj + q] * r[q][j];
                        }
                    }
                    kg[3 * bi + i][3 * bj + j] = v;
                }
            }
        }
    }
    Some(kg)
}

/// A structured mesh of the box `[0, size]` with `div` cells per axis, each
/// cell split into six tetrahedra of positive volume.
#[must_use]
pub fn box_mesh(size: [f64; 3], div: [usize; 3]) -> TetMesh {
    let [nx, ny, nz] = div;
    let node = |i: usize, j: usize, k: usize| i + (nx + 1) * (j + (ny + 1) * k);
    let mut nodes = Vec::new();
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                nodes.push([
                    size[0] * i as f64 / nx as f64,
                    size[1] * j as f64 / ny as f64,
                    size[2] * k as f64 / nz as f64,
                ]);
            }
        }
    }
    let mut tets = Vec::new();
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let c = [
                    node(i, j, k),
                    node(i + 1, j, k),
                    node(i + 1, j + 1, k),
                    node(i, j + 1, k),
                    node(i, j, k + 1),
                    node(i + 1, j, k + 1),
                    node(i + 1, j + 1, k + 1),
                    node(i, j + 1, k + 1),
                ];
                // The six tetrahedra around the diagonal c0–c6.
                for t in [
                    [0, 1, 2, 6],
                    [0, 2, 3, 6],
                    [0, 3, 7, 6],
                    [0, 7, 4, 6],
                    [0, 4, 5, 6],
                    [0, 5, 1, 6],
                ] {
                    tets.push(t.map(|v| c[v]));
                }
            }
        }
    }
    let mut mesh = TetMesh {
        material: vec![0; tets.len()],
        nodes,
        tets,
        mids: Vec::new(),
    };
    orient(&mut mesh);
    mesh
}

/// Reorders every element of negative volume so all volumes are positive:
/// corners 3 and 4 swap, and with them the edge nodes (edges 2–3 and 2–4,
/// 3–1 and 1–4 trade places).
pub fn orient(mesh: &mut TetMesh) {
    for e in 0..mesh.tets.len() {
        if mesh.volume(e) < 0.0 {
            mesh.tets[e].swap(2, 3);
            if let Some(m) = mesh.mids.get_mut(e) {
                *m = [m[0], m[4], m[3], m[2], m[1], m[5]];
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const STEEL: Elastic = Elastic {
        youngs_modulus: 200e9,
        poisson_ratio: 0.3,
        density: 7850.0,
        yield_strength: 250e6,
    };

    /// Fixes x on the x = 0 face, plus y and z at enough nodes to stop the
    /// rigid motions without restraining the lateral contraction.
    fn tension_case(mesh: &TetMesh, length: f64, total_force: f64) -> StaticCase {
        let mut case = StaticCase::default();
        let mut end = Vec::new();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                case.fixed.insert((n, 0), 0.0);
                if p[1] == 0.0 {
                    case.fixed.insert((n, 1), 0.0);
                }
                if p[2] == 0.0 {
                    case.fixed.insert((n, 2), 0.0);
                }
            }
            if (p[0] - length).abs() < 1e-12 {
                end.push(n);
            }
        }
        // The consistent loads of a uniform traction: each boundary triangle
        // of the end face gives a third of its share to each of its nodes.
        let on_end = |n: usize| end.contains(&n);
        let mut tris = Vec::new();
        for tet in &mesh.tets {
            for skip in 0..4 {
                let face: Vec<usize> = (0..4).filter(|&k| k != skip).map(|k| tet[k]).collect();
                if face.iter().all(|&n| on_end(n)) {
                    tris.push([face[0], face[1], face[2]]);
                }
            }
        }
        let area = |t: &[usize; 3]| {
            let [a, b, c] = t.map(|n| mesh.nodes[n]);
            let cr = cross(sub(b, a), sub(c, a));
            dot(cr, cr).sqrt() / 2.0
        };
        let total_area: f64 = tris.iter().map(area).sum();
        for t in &tris {
            let share = total_force * area(t) / total_area / 3.0;
            for &n in t {
                case.forces.push((n, [share, 0.0, 0.0]));
            }
        }
        case
    }

    #[test]
    fn uniaxial_tension_is_exact() {
        // A 1 m × 0.1 m × 0.1 m bar, one cell across, ten along.
        let mesh = box_mesh([1.0, 0.1, 0.1], [10, 1, 1]);
        let force = 1.0e5;
        let case = tension_case(&mesh, 1.0, force);
        let r = solve_static(&mesh, &[STEEL], &case).unwrap();
        let area = 0.01;
        let sigma = force / area;
        // The axial stress is uniform.
        for s in &r.stress {
            assert!((s[0] - sigma).abs() < 1e-6 * sigma, "{s:?}");
            assert!(s[1].abs() < 1e-6 * sigma);
        }
        // The end displacement is σL/E, the lateral contraction ν times the
        // axial strain.
        let tip = mesh
            .nodes
            .iter()
            .position(|p| p[0] == 1.0 && p[1] == 0.1 && p[2] == 0.1)
            .unwrap();
        let ux = r.displacement[tip][0];
        assert!((ux - sigma / STEEL.youngs_modulus).abs() < 1e-9 * 1e3);
        let uy = r.displacement[tip][1];
        let expected_uy = -STEEL.poisson_ratio * sigma / STEEL.youngs_modulus * 0.1;
        assert!(
            (uy - expected_uy).abs() < 1e-3 * expected_uy.abs(),
            "{uy} {expected_uy}"
        );
        // Von Mises equals the axial stress; the safety factor is yield / σ.
        assert!((r.von_mises[0] - sigma).abs() < 1e-6 * sigma);
        assert!((r.safety_factor[0] - 250e6 / sigma).abs() < 1e-6);
        // The reactions balance the load.
        let rx: f64 = r.reactions.iter().map(|(_, f)| f[0]).sum();
        assert!((rx + force).abs() < 1e-6 * force);
    }

    #[test]
    fn penalty_constraints_act_as_supports() {
        // The tension bar again, but the x = 0 face holds u_x through linear
        // constraints instead of fixed components; one corner node also holds
        // y and z through constraints. Only the rigid rotation about x is
        // removed by two fixed components.
        let mesh = box_mesh([1.0, 0.1, 0.1], [10, 1, 1]);
        let force = 1.0e5;
        let mut case = tension_case(&mesh, 1.0, force);
        case.fixed.clear();
        let origin = mesh
            .nodes
            .iter()
            .position(|p| *p == [0.0, 0.0, 0.0])
            .unwrap();
        let other = mesh
            .nodes
            .iter()
            .position(|p| *p == [0.0, 0.1, 0.0])
            .unwrap();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                case.constraints.push(vec![(3 * n, 2.0)]);
            }
        }
        case.constraints.push(vec![(3 * origin + 1, 1.0)]);
        case.constraints.push(vec![(3 * origin + 2, -3.0)]);
        case.fixed.insert((other, 2), 0.0);
        let r = solve_static(&mesh, &[STEEL], &case).unwrap();
        let sigma = force / 0.01;
        let tip = mesh
            .nodes
            .iter()
            .position(|p| *p == [1.0, 0.1, 0.1])
            .unwrap();
        let ux = r.displacement[tip][0];
        let exact = sigma / STEEL.youngs_modulus;
        assert!((ux - exact).abs() < 1e-4 * exact, "{ux} {exact}");
        // The constrained components stay at zero to the penalty accuracy.
        assert!(r.displacement[origin][0].abs() < 1e-4 * exact);
        assert!(r.displacement[origin][1].abs() < 1e-4 * exact);
        for s in &r.stress {
            assert!((s[0] - sigma).abs() < 1e-3 * sigma, "{s:?}");
        }
    }

    #[test]
    fn skewed_constraint_holds_its_direction_only() {
        // A single cube pulled along x with the x = 0 face held along the
        // skewed direction (1, 1, 0)/√2 plus enough fixed components to stop
        // the rigid motions: the held combination u_x + u_y stays zero.
        let mesh = box_mesh([1.0, 1.0, 1.0], [2, 2, 2]);
        let mut case = tension_case(&mesh, 1.0, 1.0e5);
        let face: Vec<usize> = (0..mesh.nodes.len())
            .filter(|&n| mesh.nodes[n][0] == 0.0)
            .collect();
        case.fixed.retain(|(n, a), _| *a != 0 || !face.contains(n));
        for &n in &face {
            case.constraints.push(vec![(3 * n, 1.0), (3 * n + 1, 1.0)]);
        }
        let r = solve_static(&mesh, &[STEEL], &case).unwrap();
        let scale = r
            .displacement
            .iter()
            .flatten()
            .fold(0.0_f64, |m, v| m.max(v.abs()));
        assert!(scale > 0.0);
        for &n in &face {
            let u = r.displacement[n];
            assert!((u[0] + u[1]).abs() < 1e-4 * scale, "{u:?}");
        }
    }

    #[test]
    fn cantilever_tip_deflection_approaches_beam_theory() {
        // A 1 m cantilever, 0.1 m square, tip load 1 kN; linear tetrahedra
        // are stiff in bending, so the deflection approaches PL³/3EI from
        // below with refinement.
        let (l, a, p): (f64, f64, f64) = (1.0, 0.1, 1.0e3);
        let i = a.powi(4) / 12.0;
        let exact = p * l.powi(3) / (3.0 * STEEL.youngs_modulus * i);
        let mut last = 0.0;
        for div in [[10, 2, 2], [20, 4, 4]] {
            let mesh = box_mesh([l, a, a], div);
            let mut case = StaticCase::default();
            let mut tip = Vec::new();
            for (n, q) in mesh.nodes.iter().enumerate() {
                if q[0] == 0.0 {
                    for ax in 0..3 {
                        case.fixed.insert((n, ax), 0.0);
                    }
                }
                if (q[0] - l).abs() < 1e-12 {
                    tip.push(n);
                }
            }
            let share = p / tip.len() as f64;
            for &n in &tip {
                case.forces.push((n, [0.0, 0.0, -share]));
            }
            let r = solve_static(&mesh, &[STEEL], &case).unwrap();
            let w = tip.iter().map(|&n| -r.displacement[n][2]).sum::<f64>() / tip.len() as f64;
            assert!(w < 1.05 * exact, "{w} vs {exact}");
            assert!(w > last, "refinement softens the model");
            last = w;
        }
        assert!(last > 0.6 * exact, "{last} vs {exact}");
    }

    #[test]
    fn gravity_reaction_equals_weight() {
        let mesh = box_mesh([0.2, 0.2, 0.2], [2, 2, 2]);
        let mut case = StaticCase::default();
        for (n, q) in mesh.nodes.iter().enumerate() {
            if q[2] == 0.0 {
                for ax in 0..3 {
                    case.fixed.insert((n, ax), 0.0);
                }
            }
        }
        case.acceleration = Some([0.0, 0.0, -9.81]);
        let r = solve_static(&mesh, &[STEEL], &case).unwrap();
        let weight = STEEL.density * 0.008 * 9.81;
        let rz: f64 = r.reactions.iter().map(|(_, f)| f[2]).sum();
        assert!((rz - weight).abs() < 1e-6 * weight, "{rz} vs {weight}");
    }

    #[test]
    fn failures() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [1, 1, 1]);
        assert_eq!(
            solve_static(&TetMesh::default(), &[STEEL], &StaticCase::default()),
            Err(FemError::EmptyMesh)
        );
        assert_eq!(
            solve_static(&mesh, &[STEEL], &StaticCase::default()),
            Err(FemError::Unrestrained)
        );
        let mut case = StaticCase::default();
        for n in 0..4 {
            for a in 0..3 {
                case.fixed.insert((n, a), 0.0);
            }
        }
        let bad = Elastic {
            poisson_ratio: 0.5,
            ..STEEL
        };
        assert_eq!(
            solve_static(&mesh, &[bad], &case),
            Err(FemError::BadMaterial(0))
        );
        let mut flat = mesh.clone();
        for p in &mut flat.nodes {
            p[2] = 0.0;
        }
        assert_eq!(
            solve_static(&flat, &[STEEL], &case),
            Err(FemError::DegenerateElement(0))
        );
    }

    /// Solves the 6×6 tip system of a beam fixed at `a`.
    fn tip_solve(k: &[Vec<f64>], load: [f64; 6]) -> [f64; 6] {
        let mut m: Vec<Vec<f64>> = (0..6)
            .map(|i| {
                let mut row: Vec<f64> = (0..6).map(|j| k[6 + i][6 + j]).collect();
                row.push(load[i]);
                row
            })
            .collect();
        for c in 0..6 {
            let p = (c..6)
                .max_by(|&x, &y| m[x][c].abs().total_cmp(&m[y][c].abs()))
                .unwrap();
            m.swap(c, p);
            for r in 0..6 {
                if r != c {
                    let f = m[r][c] / m[c][c];
                    for j in c..7 {
                        m[r][j] -= f * m[c][j];
                    }
                }
            }
        }
        std::array::from_fn(|i| m[i][6] / m[i][i])
    }

    #[test]
    fn beam_stiffness_matches_closed_forms_on_a_skewed_axis() {
        let s = BeamSection::round(0.8, 2.0e9, 0.3);
        let l = 5.0;
        let dir = [1.0 / 3f64.sqrt(); 3];
        let a = [1.0, -2.0, 0.5];
        let b = [a[0] + l * dir[0], a[1] + l * dir[1], a[2] + l * dir[2]];
        let k = beam_stiffness(a, b, &s).unwrap();
        // Symmetric.
        for i in 0..12 {
            for j in 0..12 {
                assert!((k[i][j] - k[j][i]).abs() <= 1e-9 * k[i][i].abs().max(1.0));
            }
        }
        // Rigid translation and rigid rotation give no force.
        let omega = [0.3, -0.2, 0.7];
        let mut rigid = [0.0; 12];
        for i in 0..3 {
            rigid[i] = 1.0 + i as f64;
            rigid[6 + i] = 1.0 + i as f64;
        }
        let rel = sub(b, a);
        let w = cross(omega, rel);
        rigid[3..6].copy_from_slice(&omega);
        rigid[9..12].copy_from_slice(&omega);
        for i in 0..3 {
            rigid[6 + i] += w[i];
        }
        let scale = k.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        for row in &k {
            let f: f64 = row.iter().zip(&rigid).map(|(a, b)| a * b).sum();
            assert!(f.abs() < 1e-9 * scale, "{f}");
        }
        // Axial, transverse and torsion loads at the free end.
        let axial = tip_solve(&k, [dir[0], dir[1], dir[2], 0.0, 0.0, 0.0]);
        let ua = dot([axial[0], axial[1], axial[2]], dir);
        let expected = l / (s.youngs_modulus * s.area);
        assert!((ua - expected).abs() < 1e-9 * expected);
        let perp = {
            let c = cross(dir, [0.0, 0.0, 1.0]);
            let n = dot(c, c).sqrt();
            c.map(|v| v / n)
        };
        let bend = tip_solve(&k, [perp[0], perp[1], perp[2], 0.0, 0.0, 0.0]);
        let ub = dot([bend[0], bend[1], bend[2]], perp);
        let expected = l.powi(3) / (3.0 * s.youngs_modulus * s.inertia);
        assert!((ub - expected).abs() < 1e-9 * expected, "{ub} {expected}");
        let twist = tip_solve(&k, [0.0, 0.0, 0.0, dir[0], dir[1], dir[2]]);
        let rt = dot([twist[3], twist[4], twist[5]], dir);
        let expected = l / (s.shear_modulus * s.torsion);
        assert!((rt - expected).abs() < 1e-9 * expected);
        assert!(beam_stiffness(a, a, &s).is_none());
    }

    #[test]
    fn stiffness_blocks_add_a_spring() {
        // One cube pulled on its x = 1 face. A one-dof block is a grounded
        // spring k·u; with stiff springs on the pulled face it moves far
        // less than without them.
        let mesh = box_mesh([1.0, 1.0, 1.0], [1, 1, 1]);
        let base = tension_case(&mesh, 1.0, 1.0e5);
        let free = solve_static(&mesh, &[STEEL], &base).unwrap();
        let mut sprung = base.clone();
        let end: Vec<usize> = (0..mesh.nodes.len())
            .filter(|&n| mesh.nodes[n][0] == 1.0)
            .collect();
        for &n in &end {
            sprung.blocks.push((vec![3 * n], vec![vec![1.0e12]]));
        }
        // A malformed block is ignored.
        sprung.blocks.push((vec![0, 1], vec![vec![1.0]]));
        let held = solve_static(&mesh, &[STEEL], &sprung).unwrap();
        let ux_free = free.displacement[end[0]][0];
        let ux_held = held.displacement[end[0]][0];
        assert!(ux_free > 0.0);
        assert!(
            ux_held > 0.0 && ux_held < 0.1 * ux_free,
            "{ux_held} {ux_free}"
        );
    }

    /// A uniform initial strain on a cube held only on its three symmetry
    /// planes expands it freely (u = ε₀·x, no stress); holding both x ends
    /// as well gives σx = −E·ε₀ and σy = σz = 0.
    #[test]
    fn initial_strain_free_and_restrained() {
        let mesh = box_mesh([1.0, 1.0, 1.0], [2, 2, 2]);
        let eps = 1.0e-4;
        let symmetric = |also_x_end: bool| {
            let mut case = StaticCase::default();
            for (n, p) in mesh.nodes.iter().enumerate() {
                for a in 0..3 {
                    if p[a] == 0.0 || (also_x_end && a == 0 && p[0] == 1.0) {
                        case.fixed.insert((n, a), 0.0);
                    }
                }
            }
            case.initial_strain = vec![vec![[eps, eps, eps, 0.0, 0.0, 0.0]]; mesh.tets.len()];
            case
        };
        let free = solve_static(&mesh, &[STEEL], &symmetric(false)).unwrap();
        for (n, p) in mesh.nodes.iter().enumerate() {
            for a in 0..3 {
                assert!(
                    (free.displacement[n][a] - eps * p[a]).abs() < 1e-12,
                    "{n} {a}"
                );
            }
        }
        assert!(free.von_mises.iter().all(|v| v.abs() < 1e-3));
        let rx: f64 = free.reactions.iter().map(|(_, f)| f[0]).sum();
        assert!(rx.abs() < 1e-3, "{rx}");
        let held = solve_static(&mesh, &[STEEL], &symmetric(true)).unwrap();
        // y and z are free to expand, so the stress is uniaxial: σx = −E ε₀.
        for s in &held.stress {
            assert!((s[0] + STEEL.youngs_modulus * eps).abs() < 1e-6 * STEEL.youngs_modulus * eps);
            assert!(s[1].abs() < 1e-6 * STEEL.youngs_modulus * eps);
        }
    }

    #[test]
    fn von_mises_of_pure_shear() {
        let tau = 10.0;
        assert!((von_mises(&[0.0, 0.0, 0.0, tau, 0.0, 0.0]) - 3f64.sqrt() * tau).abs() < 1e-12);
        assert_eq!(von_mises(&[5.0, 5.0, 5.0, 0.0, 0.0, 0.0]), 0.0);
    }

    /// The boundary corner triangles of `mesh` on the plane `axis = value`.
    fn plane_faces(mesh: &TetMesh, axis: usize, value: f64) -> Vec<[usize; 3]> {
        let mut out = Vec::new();
        for tet in &mesh.tets {
            for f in crate::tet10::FACES {
                let tri = f.map(|k| tet[k]);
                if tri
                    .iter()
                    .all(|&n| (mesh.nodes[n][axis] - value).abs() < 1e-12)
                {
                    out.push(tri);
                }
            }
        }
        out
    }

    /// The consistent nodal loads of a uniform traction `t` over the faces of
    /// `mesh` on the plane `axis = value`.
    fn traction(mesh: &TetMesh, axis: usize, value: f64, t: [f64; 3]) -> Vec<(usize, [f64; 3])> {
        let edges = mesh.edge_map();
        let mut loads: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
        for tri in plane_faces(mesh, axis, value) {
            let face = TetMesh::face_nodes(tri, &edges);
            for p in face_points(&mesh.nodes, &face) {
                for (&n, ni) in face.iter().zip(&p.n) {
                    let f = loads.entry(n).or_insert([0.0; 3]);
                    for a in 0..3 {
                        f[a] += p.w * ni * t[a];
                    }
                }
            }
        }
        loads.into_iter().collect()
    }

    #[test]
    fn quadratic_mesh_shares_edge_nodes_and_keeps_volume() {
        let lin = box_mesh([1.0, 2.0, 3.0], [1, 1, 1]);
        let q = lin.to_quadratic();
        assert!(q.is_quadratic() && !lin.is_quadratic());
        // A cube split into six tetrahedra around a diagonal has 19 edges.
        assert_eq!(q.nodes.len(), 8 + 19);
        assert_eq!(q.edge_map().len(), 19);
        assert_eq!(q.corner_nodes().len(), 8);
        let vol: f64 = (0..q.tets.len())
            .map(|e| element(&q, e).unwrap().volume)
            .sum();
        assert!((vol - 6.0).abs() < 1e-12);
        // Every edge node sits at its edge's midpoint.
        for (e, m) in q.mids.iter().enumerate() {
            for (k, &(a, b)) in crate::tet10::EDGES.iter().enumerate() {
                let (pa, pb) = (q.nodes[q.tets[e][a]], q.nodes[q.tets[e][b]]);
                let pm = q.nodes[m[k]];
                for i in 0..3 {
                    assert!((pm[i] - 0.5 * (pa[i] + pb[i])).abs() < 1e-15);
                }
            }
        }
        assert_eq!(q.edge_node(q.tets[0][0], q.tets[0][1]), Some(q.mids[0][0]));
        assert_eq!(q.to_quadratic(), q);
    }

    #[test]
    fn orienting_a_quadratic_element_keeps_its_edge_nodes() {
        let mut q = box_mesh([1.0, 1.0, 1.0], [1, 1, 1]).to_quadratic();
        let before: Vec<BTreeMap<(usize, usize), usize>> = (0..q.tets.len())
            .map(|e| {
                crate::tet10::EDGES
                    .iter()
                    .enumerate()
                    .map(|(k, &(a, b))| {
                        let (p, r) = (q.tets[e][a], q.tets[e][b]);
                        ((p.min(r), p.max(r)), q.mids[e][k])
                    })
                    .collect()
            })
            .collect();
        // Invert every element, then orient them back.
        for e in 0..q.tets.len() {
            q.tets[e].swap(2, 3);
            let m = q.mids[e];
            q.mids[e] = [m[0], m[4], m[3], m[2], m[1], m[5]];
        }
        assert!((0..q.tets.len()).all(|e| q.volume(e) < 0.0));
        orient(&mut q);
        for e in 0..q.tets.len() {
            assert!(q.volume(e) > 0.0);
            for (k, &(a, b)) in crate::tet10::EDGES.iter().enumerate() {
                let (p, r) = (q.tets[e][a], q.tets[e][b]);
                assert_eq!(before[e][&(p.min(r), p.max(r))], q.mids[e][k]);
            }
            assert!(element(&q, e).is_ok());
        }
    }

    #[test]
    fn quadratic_uniaxial_tension_is_exact() {
        let mesh = box_mesh([1.0, 0.1, 0.1], [4, 1, 1]).to_quadratic();
        let force = 1.0e5;
        let sigma = force / 0.01;
        let mut case = StaticCase::default();
        for (n, p) in mesh.nodes.iter().enumerate() {
            if p[0] == 0.0 {
                case.fixed.insert((n, 0), 0.0);
                if p[1] == 0.0 {
                    case.fixed.insert((n, 1), 0.0);
                }
                if p[2] == 0.0 {
                    case.fixed.insert((n, 2), 0.0);
                }
            }
        }
        case.forces = traction(&mesh, 0, 1.0, [sigma, 0.0, 0.0]);
        // The consistent loads of a flat six-node face put nothing on the
        // corners and a third of the face's share on each edge node.
        let corners = mesh.corner_nodes();
        for (n, f) in &case.forces {
            if corners.contains(n) {
                assert!(f[0].abs() < 1e-9 * force, "{f:?}");
            }
        }
        let total: f64 = case.forces.iter().map(|(_, f)| f[0]).sum();
        assert!((total - force).abs() < 1e-9 * force);
        let r = solve_static(&mesh, &[STEEL], &case).unwrap();
        for (s, ps) in r.stress.iter().zip(&r.point_stress) {
            assert!((s[0] - sigma).abs() < 1e-6 * sigma, "{s:?}");
            assert_eq!(ps.len(), crate::tet10::element_rule().len());
            for p in ps {
                assert!((p[0] - sigma).abs() < 1e-6 * sigma);
            }
        }
        for (n, p) in mesh.nodes.iter().enumerate() {
            let ux = r.displacement[n][0];
            let exact = sigma / STEEL.youngs_modulus * p[0];
            assert!((ux - exact).abs() < 1e-6 * sigma / STEEL.youngs_modulus);
            assert!((r.nodal_von_mises[n] - sigma).abs() < 1e-6 * sigma);
        }
        let rx: f64 = r.reactions.iter().map(|(_, f)| f[0]).sum();
        assert!((rx + force).abs() < 1e-6 * force);
    }

    /// The tip deflection of a cantilever under an end shear: quadratic
    /// tetrahedra on a coarse mesh come within a few percent of the
    /// Timoshenko beam, PL³/3EI + PL/(κGA) with κ = 5/6, while linear
    /// tetrahedra on the same corners lock well short of it.
    #[test]
    fn quadratic_cantilever_matches_timoshenko_beam() {
        let (l, a, p): (f64, f64, f64) = (1.0, 0.1, 1.0e3);
        let e = STEEL.youngs_modulus;
        let g = e / (2.0 * (1.0 + STEEL.poisson_ratio));
        let i = a.powi(4) / 12.0;
        let exact = p * l.powi(3) / (3.0 * e * i) + p * l / (5.0 / 6.0 * g * a * a);
        let tip_deflection = |mesh: &TetMesh| {
            let mut case = StaticCase::default();
            for (n, q) in mesh.nodes.iter().enumerate() {
                if q[0] == 0.0 {
                    for ax in 0..3 {
                        case.fixed.insert((n, ax), 0.0);
                    }
                }
            }
            case.forces = traction(mesh, 0, l, [0.0, 0.0, -p / (a * a)]);
            let r = solve_static(mesh, &[STEEL], &case).unwrap();
            let tip: Vec<usize> = (0..mesh.nodes.len())
                .filter(|&n| (mesh.nodes[n][0] - l).abs() < 1e-12)
                .collect();
            tip.iter().map(|&n| -r.displacement[n][2]).sum::<f64>() / tip.len() as f64
        };
        let linear = box_mesh([l, a, a], [10, 2, 2]);
        let quadratic = linear.to_quadratic();
        let wq = tip_deflection(&quadratic);
        let wl = tip_deflection(&linear);
        assert!((wq - exact).abs() < 0.03 * exact, "{wq} vs {exact}");
        assert!(wl < 0.8 * exact, "linear {wl} vs {exact}");
    }

    #[test]
    fn quadratic_gravity_reaction_equals_weight() {
        let mesh = box_mesh([0.2, 0.2, 0.2], [2, 2, 2]).to_quadratic();
        let mut case = StaticCase::default();
        for (n, q) in mesh.nodes.iter().enumerate() {
            if q[2] == 0.0 {
                for ax in 0..3 {
                    case.fixed.insert((n, ax), 0.0);
                }
            }
        }
        case.acceleration = Some([0.0, 0.0, -9.81]);
        let r = solve_static(&mesh, &[STEEL], &case).unwrap();
        let weight = STEEL.density * 0.008 * 9.81;
        let rz: f64 = r.reactions.iter().map(|(_, f)| f[2]).sum();
        assert!((rz - weight).abs() < 1e-6 * weight, "{rz} vs {weight}");
        // The consistent body-load shares of a straight element: −1/20 of
        // the volume at each corner, 1/5 at each edge node.
        let el = element(&mesh, 0).unwrap();
        let w = nodal_weights(&el);
        for k in 0..4 {
            assert!((w[k] + el.volume / 20.0).abs() < 1e-15);
        }
        for k in 4..10 {
            assert!((w[k] - el.volume / 5.0).abs() < 1e-15);
        }
        let lw = lumped_weights(&el);
        assert!(lw.iter().all(|&v| v > 0.0));
        assert!((lw.iter().sum::<f64>() - el.volume).abs() < 1e-15);
    }
}
