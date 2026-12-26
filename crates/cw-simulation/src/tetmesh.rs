//! A tetrahedral mesher for closed triangulated bodies.
//!
//! The body is sampled on a cubic lattice of the requested element size.
//! Lattice nodes are classified inside or outside by ray parity against the
//! surface; every cube whose eight corners are inside is split into six
//! tetrahedra. The nodes on the outer layer of that cube set are then moved
//! onto the nearest point of the surface (a node move that would invert an
//! element is undone), and every boundary triangle of the result is tagged
//! with the face of the nearest surface triangle, so loads and constraints
//! defined on faces can be applied to the mesh.

use std::collections::{BTreeMap, BTreeSet};

use crate::fem::{TetMesh, face_points, orient};

/// A closed triangulated body: vertices, triangles and the face tag of each
/// triangle.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Surface {
    /// The vertex coordinates.
    pub vertices: Vec<[f64; 3]>,
    /// The triangles, three vertex indices each, outward wound.
    pub triangles: Vec<[usize; 3]>,
    /// The face tag of each triangle.
    pub face_of: Vec<u32>,
}

/// A tetrahedral mesh with its tagged boundary.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyMesh {
    /// The elements.
    pub mesh: TetMesh,
    /// The boundary triangles of the mesh with the face tag of each.
    pub boundary: Vec<([usize; 3], u32)>,
}

impl BodyMesh {
    /// The nodes on the boundary triangles tagged `face`, edge nodes
    /// included when the mesh is quadratic.
    #[must_use]
    pub fn nodes_of_face(&self, face: u32) -> BTreeSet<usize> {
        let edges = self.mesh.edge_map();
        self.boundary
            .iter()
            .filter(|(_, f)| *f == face)
            .flat_map(|(t, _)| TetMesh::face_nodes(*t, &edges))
            .collect()
    }

    /// The consistent nodal forces `∫ Nᵢ t dA` of a uniform traction `t`
    /// (force per area) over the faces tagged `face` (three-node, or six-node
    /// on a quadratic mesh).
    #[must_use]
    pub fn traction_loads(&self, face: u32, t: [f64; 3]) -> Vec<(usize, [f64; 3])> {
        let edges = self.mesh.edge_map();
        let mut out = Vec::new();
        for (tri, f) in &self.boundary {
            if *f != face {
                continue;
            }
            let nodes = TetMesh::face_nodes(*tri, &edges);
            for p in face_points(&self.mesh.nodes, &nodes) {
                for (&n, ni) in nodes.iter().zip(&p.n) {
                    out.push((n, t.map(|c| c * p.w * ni)));
                }
            }
        }
        out
    }

    /// The total area of the faces tagged `face`.
    #[must_use]
    pub fn face_area(&self, face: u32) -> f64 {
        let edges = self.mesh.edge_map();
        self.boundary
            .iter()
            .filter(|(_, f)| *f == face)
            .map(|(t, _)| {
                face_points(&self.mesh.nodes, &TetMesh::face_nodes(*t, &edges))
                    .iter()
                    .map(|p| p.w)
                    .sum::<f64>()
            })
            .sum()
    }

    /// The area-weighted outward normal of the triangles tagged `face`.
    #[must_use]
    pub fn face_normal(&self, face: u32) -> [f64; 3] {
        let mut n = [0.0; 3];
        for (t, f) in &self.boundary {
            if *f == face {
                let [a, b, c] = t.map(|i| self.mesh.nodes[i]);
                let cr = cross(sub(b, a), sub(c, a));
                for k in 0..3 {
                    n[k] += cr[k];
                }
            }
        }
        let l = dot(n, n).sqrt();
        if l > 0.0 { n.map(|c| c / l) } else { n }
    }
}

impl BodyMesh {
    /// The quadratic form of the mesh: one node on every edge
    /// ([`TetMesh::to_quadratic`]). With `curved`, each edge node on the
    /// boundary is moved onto `surface`: onto the face its boundary triangles
    /// are tagged with, or, for an edge between two faces, onto their common
    /// edge by projecting onto each face in turn. A move that would leave an
    /// element around the node without a positive Jacobian at an integration
    /// point or a node is undone, leaving that edge straight. The boundary
    /// triangles keep their corners.
    #[must_use]
    pub fn to_quadratic(&self, surface: &Surface, curved: bool) -> Self {
        self.quadratic_with_projection(curved, |p, f| surface.nearest_on_face(p, f))
    }

    pub(crate) fn quadratic_on_cad(
        &self,
        tess: &crate::reference::BodyTessellation,
        body: &crate::reference::BodyGeometry,
    ) -> Self {
        use cw_math::eval::SurfaceEvaluator;
        self.quadratic_with_projection(true, |p, f| {
            let projection = || {
                let entity = tess.faces.get(f as usize)?;
                let face = body.brep.face(*body.faces.get(entity)?)?;
                let surface = &face.surface;
                if !matches!(
                    surface,
                    cw_geom::Surface::Plane(_)
                        | cw_geom::Surface::Cylinder(_)
                        | cw_geom::Surface::Sphere(_)
                ) {
                    return None;
                }
                let uv = surface
                    .parameter_at_point(cw_math::Point3::new(p[0], p[1], p[2]))
                    .ok()?;
                Some(surface.point_at(uv).ok()?.as_array())
            };
            projection().unwrap_or_else(|| tess.surface.nearest_on_face(p, f))
        })
    }

    fn quadratic_with_projection(
        &self,
        curved: bool,
        project: impl Fn([f64; 3], u32) -> [f64; 3],
    ) -> Self {
        let mut mesh = self.mesh.to_quadratic();
        if curved {
            let edges = mesh.edge_map();
            let mut faces_of_edge: BTreeMap<(usize, usize), Vec<u32>> = BTreeMap::new();
            for (tri, f) in &self.boundary {
                for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                    let (p, q) = (tri[i], tri[j]);
                    let list = faces_of_edge.entry((p.min(q), p.max(q))).or_default();
                    if !list.contains(f) {
                        list.push(*f);
                    }
                }
            }
            let mut elements_of: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
            for (e, m) in mesh.mids.iter().enumerate() {
                for &n in m {
                    elements_of.entry(n).or_default().push(e);
                }
            }
            for (key, faces) in &faces_of_edge {
                let Some(&n) = edges.get(key) else {
                    continue;
                };
                let old = mesh.nodes[n];
                let mut p = old;
                let rounds = if faces.len() == 1 { 1 } else { 4 };
                for _ in 0..rounds {
                    for &f in faces {
                        p = project(p, f);
                    }
                }
                mesh.nodes[n] = p;
                let valid = elements_of.get(&n).is_none_or(|es| {
                    es.iter().all(|&e| {
                        let nodes = mesh.element_nodes(e);
                        let mut x = [[0.0; 3]; 10];
                        for (k, &i) in nodes.iter().enumerate() {
                            x[k] = mesh.nodes[i];
                        }
                        crate::tet10::element_rule()
                            .iter()
                            .map(|(xi, _)| *xi)
                            .chain(crate::tet10::NODE_COORDS)
                            .all(|xi| crate::tet10::evaluate(&x, xi).is_some())
                    })
                });
                if !valid {
                    mesh.nodes[n] = old;
                }
            }
        }
        Self {
            mesh,
            boundary: self.boundary.clone(),
        }
    }

    /// The nodes of every boundary triangle, edge nodes included when the
    /// mesh is quadratic.
    #[must_use]
    pub fn boundary_nodes(&self) -> BTreeSet<usize> {
        let edges = self.mesh.edge_map();
        self.boundary
            .iter()
            .flat_map(|(t, _)| TetMesh::face_nodes(*t, &edges))
            .collect()
    }
}

/// A meshing failure.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MeshError {
    /// The surface has no triangles or the element size is not positive.
    BadInput,
    /// The body is too thin for the element size: no element fits inside.
    NoElements,
    /// The lattice would exceed the node limit.
    TooManyNodes,
}

impl std::fmt::Display for MeshError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::BadInput => write!(f, "the body or the element size is not usable"),
            Self::NoElements => write!(f, "no element fits inside the body"),
            Self::TooManyNodes => write!(f, "the mesh would have too many nodes"),
        }
    }
}

impl std::error::Error for MeshError {}

/// The most lattice nodes one body may produce.
pub(crate) const MAX_LATTICE_NODES: usize = 4_000_000;

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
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

/// The area of the triangle `p`.
#[cfg(test)]
pub(crate) fn triangle_area(p: [[f64; 3]; 3]) -> f64 {
    let c = cross(sub(p[1], p[0]), sub(p[2], p[0]));
    dot(c, c).sqrt() / 2.0
}

/// The closest point to `p` on the triangle `abc`.
pub(crate) fn closest_on_triangle(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return add(a, scale(ab, d1 / (d1 - d3)));
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return add(a, scale(ac, d2 / (d2 - d6)));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return add(b, scale(sub(c, b), (d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    let denom = 1.0 / (va + vb + vc);
    add(a, add(scale(ab, vb * denom), scale(ac, vc * denom)))
}

impl Surface {
    fn tri(&self, t: usize) -> [[f64; 3]; 3] {
        self.triangles[t].map(|i| self.vertices[i])
    }

    /// The nearest point to `p` on the triangles tagged `face` (`p` itself
    /// when the face has none).
    fn nearest_on_face(&self, p: [f64; 3], face: u32) -> [f64; 3] {
        let mut best = (p, f64::INFINITY);
        for (t, &f) in self.face_of.iter().enumerate() {
            if f != face {
                continue;
            }
            let [a, b, c] = self.tri(t);
            let q = closest_on_triangle(p, a, b, c);
            let d = sub(q, p);
            let dist = dot(d, d);
            if dist < best.1 {
                best = (q, dist);
            }
        }
        best.0
    }

    /// The nearest surface point to `p`, its distance and the triangle.
    fn nearest(&self, p: [f64; 3]) -> ([f64; 3], f64, usize) {
        let mut best = ([0.0; 3], f64::INFINITY, 0);
        for t in 0..self.triangles.len() {
            let [a, b, c] = self.tri(t);
            let q = closest_on_triangle(p, a, b, c);
            let d = sub(q, p);
            let dist = dot(d, d);
            if dist < best.1 {
                best = (q, dist, t);
            }
        }
        (best.0, best.1.sqrt(), best.2)
    }

    /// Whether `p` lies inside the closed surface: the parity of the
    /// crossings of a ray in a fixed oblique direction.
    fn contains(&self, p: [f64; 3]) -> bool {
        // An oblique direction avoids rays running along lattice-aligned
        // edges and faces.
        let dir = [0.571_428_571_3, 0.314_159_271_7, 0.758_241_758_2];
        let mut crossings = 0;
        for t in 0..self.triangles.len() {
            let [a, b, c] = self.tri(t);
            // Möller–Trumbore.
            let e1 = sub(b, a);
            let e2 = sub(c, a);
            let h = cross(dir, e2);
            let det = dot(e1, h);
            if det.abs() < 1e-14 {
                continue;
            }
            let inv = 1.0 / det;
            let s = sub(p, a);
            let u = inv * dot(s, h);
            if !(0.0..=1.0).contains(&u) {
                continue;
            }
            let q = cross(s, e1);
            let v = inv * dot(dir, q);
            if v < 0.0 || u + v > 1.0 {
                continue;
            }
            if inv * dot(e2, q) > 0.0 {
                crossings += 1;
            }
        }
        crossings % 2 == 1
    }
}

/// Mesh `surface` with elements of edge length about `size`.
///
/// # Errors
/// [`MeshError`] for unusable input, a body too thin for the size or a
/// lattice above the node limit.
pub fn mesh_body(surface: &Surface, size: f64) -> Result<BodyMesh, MeshError> {
    if surface.triangles.is_empty() || !size.is_finite() || size <= 0.0 {
        return Err(MeshError::BadInput);
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for v in &surface.vertices {
        for k in 0..3 {
            lo[k] = lo[k].min(v[k]);
            hi[k] = hi[k].max(v[k]);
        }
    }
    // The lattice is offset by a quarter cell so its nodes do not sit on
    // axis-aligned faces of the body.
    let origin = lo.map(|v| v - 0.75 * size);
    let n: Vec<usize> = (0..3)
        .map(|k| (((hi[k] - origin[k]) / size).ceil() as usize).saturating_add(2))
        .collect();
    let (nx, ny, nz) = (n[0], n[1], n[2]);
    if nx.saturating_mul(ny).saturating_mul(nz) > MAX_LATTICE_NODES {
        return Err(MeshError::TooManyNodes);
    }
    let lattice = |i: usize, j: usize, k: usize| i + nx * (j + ny * k);
    let point = |i: usize, j: usize, k: usize| {
        [
            origin[0] + i as f64 * size,
            origin[1] + j as f64 * size,
            origin[2] + k as f64 * size,
        ]
    };
    let mut inside = vec![false; nx * ny * nz];
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                inside[lattice(i, j, k)] = surface.contains(point(i, j, k));
            }
        }
    }
    // Cubes with all corners inside become six tetrahedra.
    let mut node_id: BTreeMap<usize, usize> = BTreeMap::new();
    let mut nodes = Vec::new();
    let mut tets = Vec::new();
    for k in 0..nz - 1 {
        for j in 0..ny - 1 {
            for i in 0..nx - 1 {
                let c = [
                    (i, j, k),
                    (i + 1, j, k),
                    (i + 1, j + 1, k),
                    (i, j + 1, k),
                    (i, j, k + 1),
                    (i + 1, j, k + 1),
                    (i + 1, j + 1, k + 1),
                    (i, j + 1, k + 1),
                ];
                if !c.iter().all(|&(a, b, d)| inside[lattice(a, b, d)]) {
                    continue;
                }
                let ids = c.map(|(a, b, d)| {
                    let key = lattice(a, b, d);
                    *node_id.entry(key).or_insert_with(|| {
                        nodes.push(point(a, b, d));
                        nodes.len() - 1
                    })
                });
                split_cell(&mut tets, ids);
            }
        }
    }
    if tets.is_empty() {
        return Err(MeshError::NoElements);
    }
    let mut mesh = TetMesh {
        material: vec![0; tets.len()],
        nodes,
        tets,
        mids: Vec::new(),
    };
    orient(&mut mesh);
    let boundary = boundary_faces(&mesh);
    snap_to_surface(&mut mesh, &boundary, surface, size);
    Ok(tagged_mesh(mesh, boundary, surface))
}

fn tagged_mesh(mesh: TetMesh, boundary: Vec<[usize; 3]>, surface: &Surface) -> BodyMesh {
    let tagged = boundary
        .into_iter()
        .map(|t| {
            let [a, b, c] = t.map(|n| mesh.nodes[n]);
            let centroid = scale(add(add(a, b), c), 1.0 / 3.0);
            let (_, _, tri) = surface.nearest(centroid);
            (t, surface.face_of.get(tri).copied().unwrap_or(0))
        })
        .collect();
    BodyMesh {
        mesh,
        boundary: tagged,
    }
}

/// The three orthogonal spans at one corner of a rectangular extrusion.
/// Require the full corner set, not just a rectangular bounding box.
fn block_axes(body: &cw_brep::BRepBody) -> Option<(cw_math::Point3, [cw_math::Vector3; 3])> {
    let vertices = body.vertices();
    if vertices.len() != 8
        || body.edges().len() != 12
        || body.faces().len() != 6
        || !body.faces().iter().all(|&id| {
            body.face(id)
                .is_some_and(|f| matches!(f.surface, cw_geom::Surface::Plane(_)))
        })
    {
        return None;
    }
    let v = vertices[0];
    let origin = body.vertex(v)?.point;
    let mut axes = Vec::new();
    for id in body.edges() {
        let e = body.edge(id)?;
        if !matches!(e.curve, Some(cw_geom::Curve3D::Line(_))) {
            return None;
        }
        let other = if e.start == v {
            e.end
        } else if e.end == v {
            e.start
        } else {
            continue;
        };
        let axis = body.vertex(other)?.point - origin;
        if !axis.length().is_finite() || axis.length() <= 1e-6 {
            return None;
        }
        axes.push(axis);
    }
    let axes: [cw_math::Vector3; 3] = axes.try_into().ok()?;
    let [x, y, z] = axes.map(|a| a.normalized());
    if x.dot(y).abs().max(x.dot(z).abs()).max(y.dot(z).abs()) > 1e-9 {
        return None;
    }
    let mut mask = 0u16;
    for vertex in vertices {
        let delta = body.vertex(vertex)?.point - origin;
        let mut corner = 0;
        for (i, a) in axes.iter().enumerate() {
            let t = delta.dot(a.normalized());
            if (t - a.length()).abs() < 1e-7 {
                corner |= 1 << i;
            } else if t.abs() > 1e-7 {
                return None;
            }
        }
        mask |= 1 << corner;
    }
    (mask == 255).then_some((origin, axes))
}

/// Map a regular grid through the thickness, sharing the same diagonal
/// across adjacent cells. Thin plates always retain one complete layer.
pub(crate) fn mapped_block(
    body: &cw_brep::BRepBody,
    surface: &Surface,
    size: f64,
    aspect: f64,
) -> Option<Result<BodyMesh, MeshError>> {
    let (origin, axes) = block_axes(body)?;
    let lengths = axes.map(|a| a.length());
    let thin = lengths.into_iter().fold(f64::INFINITY, f64::min);
    let step = size.min(thin * (aspect * 0.5).max(1.));
    let [nx, ny, nz] = lengths.map(|l| ((l / step).round() as usize).max(1).saturating_add(1));
    let count = nx.saturating_mul(ny).saturating_mul(nz);
    if count > MAX_LATTICE_NODES {
        return Some(Err(MeshError::TooManyNodes));
    }
    let [x, y, z] = axes;
    let mut mesh = TetMesh::default();
    mesh.nodes.reserve(count);
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let p = origin
                    + x * (i as f64 / (nx - 1) as f64)
                    + y * (j as f64 / (ny - 1) as f64)
                    + z * (k as f64 / (nz - 1) as f64);
                mesh.nodes.push(p.as_array());
                if i == 0 || j == 0 || k == 0 {
                    continue;
                }
                let a = i - 1 + nx * (j - 1 + ny * (k - 1));
                let b = a + nx * ny;
                split_cell(
                    &mut mesh.tets,
                    [a, a + 1, a + nx + 1, a + nx, b, b + 1, b + nx + 1, b + nx],
                );
            }
        }
    }
    mesh.material.resize(mesh.tets.len(), 0);
    orient(&mut mesh);
    let boundary = boundary_faces(&mesh);
    Some(Ok(tagged_mesh(mesh, boundary, surface)))
}

/// Locate two parallel end faces with only straight, axial walls between
/// them. An extra parallel face (e.g. the floor of a blind hole) rules
/// out a constant section along this direction.
fn extrusion(body: &cw_brep::BRepBody) -> Option<(u32, [f64; 3])> {
    use cw_geom::Surface::{Cylinder, Plane};
    let faces = body.faces();
    'axis: for (i, &id) in faces.iter().enumerate() {
        let Plane(base) = &body.face(id)?.surface else {
            continue;
        };
        let n = base.normal();
        let mut depth = None;
        for &other in &faces {
            if other == id {
                continue;
            }
            match &body.face(other)?.surface {
                Plane(p) if p.normal().dot(n).abs() < 1e-10 => (),
                Plane(p) if p.normal().cross(n).length() < 1e-10 && depth.is_none() => {
                    depth = Some((p.origin() - base.origin()).dot(n));
                }
                Cylinder(c) if c.axis().normalized().cross(n).length() < 1e-10 => (),
                _ => continue 'axis,
            }
        }
        let Some(h) = depth else { continue };
        if !h.is_finite() || h.abs() < 1e-6 {
            continue;
        }
        for v in body.vertices() {
            let t = (body.vertex(v)?.point - base.origin()).dot(n);
            if t.abs().min((t - h).abs()) > 1e-7 {
                continue 'axis;
            }
        }
        return Some((i as u32, (n * h).as_array()));
    }
    None
}

/// Sweep the triangulated end face, including any inner loops. Sorting
/// the base node ids fixes a common diagonal on each shared side wall.
pub(crate) fn swept_mesh(
    body: &cw_brep::BRepBody,
    surface: &Surface,
    size: f64,
) -> Option<Result<BodyMesh, MeshError>> {
    let (tag, delta) = extrusion(body)?;
    let layers = ((dot(delta, delta).sqrt() / size).round() as usize).max(1);
    let mut mesh = TetMesh::default();
    let mut section = Vec::new();
    let mut ids = BTreeMap::new();
    for (&tri, &face) in surface.triangles.iter().zip(&surface.face_of) {
        if face != tag {
            continue;
        }
        let mut local = tri.map(|v| {
            let p = surface.vertices[v];
            *ids.entry(p.map(|x| if x == 0. { 0 } else { x.to_bits() }))
                .or_insert_with(|| {
                    mesh.nodes.push(p);
                    mesh.nodes.len() - 1
                })
        });
        local.sort_unstable();
        section.push(local);
    }
    if section.is_empty() {
        return None;
    }
    let width = mesh.nodes.len();
    if width.saturating_mul(layers.saturating_add(1)) > MAX_LATTICE_NODES {
        return Some(Err(MeshError::TooManyNodes));
    }
    for layer in 0..layers {
        let offset = scale(delta, (layer + 1) as f64 / layers as f64);
        for i in 0..width {
            mesh.nodes.push(add(mesh.nodes[i], offset));
        }
        for tri in &section {
            split_prism(&mut mesh.tets, tri.map(|i| i + layer * width), width);
        }
    }
    mesh.material.resize(mesh.tets.len(), 0);
    orient(&mut mesh);
    if !(0..mesh.tets.len()).all(|e| mesh.volume(e) > 0.) {
        return None;
    }
    let boundary = boundary_faces(&mesh);
    Some(Ok(tagged_mesh(mesh, boundary, surface)))
}

/// Fill a closed shell whose triangles are all visible from the box
/// center. Keep its original faces and tags, including at sharp creases.
/// A non-manifold edge, mixed winding or an occluded facet leaves the
/// body to the general lattice mesher.
pub(crate) fn radial_mesh(surface: &Surface, size: f64) -> Option<Result<BodyMesh, MeshError>> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in &surface.vertices {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let center = scale(add(lo, hi), 0.5);
    let tol = sub(hi, lo).into_iter().fold(0., f64::max) * 1e-10;
    let mut ids = BTreeMap::new();
    let mut shell = Vec::new();
    let mut triangles = Vec::new();
    let mut edges = BTreeMap::new();
    let mut sign = None;
    let mut radius: f64 = 0.;
    for (&t, &tag) in surface.triangles.iter().zip(&surface.face_of) {
        let tri = t.map(|v| {
            let p = sub(surface.vertices[v], center);
            *ids.entry(p.map(|x| (x / tol).round() as i64))
                .or_insert_with(|| {
                    radius = radius.max(dot(p, p).sqrt());
                    shell.push(p);
                    shell.len() - 1
                })
        });
        let [a, b, c] = tri.map(|i| shell[i]);
        let n = cross(sub(b, a), sub(c, a));
        let h = dot(n, a);
        if h.abs() <= tol * dot(n, n).sqrt() || *sign.get_or_insert(h > 0.) != (h > 0.) {
            return None;
        }
        for (u, v) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
            if edges.insert((u, v), triangles.len()).is_some() {
                return None;
            }
        }
        triangles.push((tri, tag));
    }
    if triangles.is_empty() || edges.keys().any(|&(i, j)| !edges.contains_key(&(j, i))) {
        return None;
    }
    // Every triangle must belong to one connected shell. Two nested
    // outward-wound shells would otherwise fill the same volume twice.
    let mut visited = vec![false; triangles.len()];
    let mut stack = vec![0];
    while let Some(i) = stack.pop() {
        if std::mem::replace(&mut visited[i], true) {
            continue;
        }
        let [a, b, c] = triangles[i].0;
        stack.extend([edges[&(b, a)], edges[&(c, b)], edges[&(a, c)]]);
    }
    if !visited.into_iter().all(|seen| seen) {
        return None;
    }
    let layers = ((radius / size).round() as usize).max(1);
    let width = shell.len();
    if layers.saturating_mul(width) >= MAX_LATTICE_NODES {
        return Some(Err(MeshError::TooManyNodes));
    }
    let mut mesh = TetMesh::default();
    mesh.nodes.push(center);
    for layer in 1..=layers {
        let base = mesh.nodes.len();
        mesh.nodes.extend(
            shell
                .iter()
                .map(|&p| add(center, scale(p, layer as f64 / layers as f64))),
        );
        for &(mut tri, _) in &triangles {
            tri.sort_unstable();
            let [a, b, c] = tri.map(|v| v + base);
            if layer == 1 {
                mesh.tets.push([0, a, b, c]);
            } else {
                split_prism(&mut mesh.tets, [a - width, b - width, c - width], width);
            }
        }
    }
    let offset = mesh.nodes.len() - width;
    let boundary = triangles
        .into_iter()
        .map(|(mut t, tag)| {
            if sign == Some(false) {
                t.swap(1, 2);
            }
            (t.map(|v| v + offset), tag)
        })
        .collect();
    mesh.material.resize(mesh.tets.len(), 0);
    orient(&mut mesh);
    Some(Ok(BodyMesh { mesh, boundary }))
}

fn split_prism(tets: &mut Vec<[usize; 4]>, [a, b, c]: [usize; 3], width: usize) {
    tets.extend([
        [a, b, c, c + width],
        [a, b, b + width, c + width],
        [a, a + width, b + width, c + width],
    ]);
}

fn split_cell(tets: &mut Vec<[usize; 4]>, ids: [usize; 8]) {
    for t in [
        [0, 1, 2, 6],
        [0, 2, 3, 6],
        [0, 3, 7, 6],
        [0, 7, 4, 6],
        [0, 4, 5, 6],
        [0, 5, 1, 6],
    ] {
        tets.push(t.map(|v| ids[v]));
    }
}

/// The triangles that belong to one element only, wound outward.
fn boundary_faces(mesh: &TetMesh) -> Vec<[usize; 3]> {
    let mut count: BTreeMap<[usize; 3], (usize, [usize; 3])> = BTreeMap::new();
    for tet in &mesh.tets {
        // Faces opposite each node, wound so the normal points away from it.
        for f in [[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]] {
            let tri = f.map(|k| tet[k]);
            let mut key = tri;
            key.sort_unstable();
            let entry = count.entry(key).or_insert((0, tri));
            entry.0 += 1;
        }
    }
    count
        .into_values()
        .filter(|(c, _)| *c == 1)
        .map(|(_, t)| t)
        .collect()
}

/// Moves the boundary nodes onto the surface; a move that inverts or
/// flattens an element is undone. A node near several faces (at an edge or
/// a corner of the body) is projected onto each of them in turn, a few
/// rounds, which converges on their common edge or corner.
fn snap_to_surface(mesh: &mut TetMesh, boundary: &[[usize; 3]], surface: &Surface, size: f64) {
    let nodes: BTreeSet<usize> = boundary.iter().flat_map(|t| t.iter().copied()).collect();
    let mut elements_of: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (e, tet) in mesh.tets.iter().enumerate() {
        for &n in tet {
            elements_of.entry(n).or_default().push(e);
        }
    }
    // The distinct outward directions of the boundary triangles at each
    // node (lattice axes before the snap).
    let mut directions: BTreeMap<usize, Vec<[f64; 3]>> = BTreeMap::new();
    for t in boundary {
        let [a, b, c] = t.map(|k| mesh.nodes[k]);
        let nrm = cross(sub(b, a), sub(c, a));
        let len = dot(nrm, nrm).sqrt();
        if len == 0.0 {
            continue;
        }
        let dir = nrm.map(|v| (v / len).round());
        for &k in t {
            let list = directions.entry(k).or_default();
            if !list.contains(&dir) {
                list.push(dir);
            }
        }
    }
    let min_volume = size.powi(3) / 6.0 * 0.05;
    for n in nodes {
        let old = mesh.nodes[n];
        let (_, dist, _) = surface.nearest(old);
        if dist > 1.5 * size {
            continue;
        }
        // One face per outward direction of the node's boundary triangles:
        // the nearest face among the triangles turned that way.
        let mut near: Vec<(f64, u32)> = Vec::new();
        for dir in directions.get(&n).into_iter().flatten() {
            let mut best: Option<(f64, u32)> = None;
            for (t, &f) in surface.face_of.iter().enumerate() {
                let [a, b, c] = surface.tri(t);
                let nrm = cross(sub(b, a), sub(c, a));
                let len = dot(nrm, nrm).sqrt();
                if len == 0.0 || dot(nrm, *dir) / len <= 0.3 {
                    continue;
                }
                let d = sub(closest_on_triangle(old, a, b, c), old);
                let d = dot(d, d).sqrt();
                if best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, f));
                }
            }
            if let Some((d, f)) = best
                && d <= 1.5 * size
                && !near.iter().any(|(_, g)| *g == f)
            {
                near.push((d, f));
            }
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut p = old;
        for _ in 0..4 {
            for &(_, f) in &near {
                p = surface.nearest_on_face(p, f);
            }
        }
        mesh.nodes[n] = p;
        let ok = elements_of
            .get(&n)
            .is_none_or(|es| es.iter().all(|&e| mesh.volume(e) > min_volume));
        if !ok {
            mesh.nodes[n] = old;
        }
    }
}

/// The twelve triangles of an axis-aligned box, outward wound, each face
/// tagged 0 (−x), 1 (+x), 2 (−y), 3 (+y), 4 (−z), 5 (+z).
#[must_use]
pub fn box_surface(min: [f64; 3], max: [f64; 3]) -> Surface {
    let c = |x: usize, y: usize, z: usize| {
        [
            if x == 0 { min[0] } else { max[0] },
            if y == 0 { min[1] } else { max[1] },
            if z == 0 { min[2] } else { max[2] },
        ]
    };
    let mut vertices = Vec::new();
    for z in 0..2 {
        for y in 0..2 {
            for x in 0..2 {
                vertices.push(c(x, y, z));
            }
        }
    }
    let v = |x: usize, y: usize, z: usize| x + 2 * (y + 2 * z);
    let quads = [
        [v(0, 0, 0), v(0, 0, 1), v(0, 1, 1), v(0, 1, 0)],
        [v(1, 0, 0), v(1, 1, 0), v(1, 1, 1), v(1, 0, 1)],
        [v(0, 0, 0), v(1, 0, 0), v(1, 0, 1), v(0, 0, 1)],
        [v(0, 1, 0), v(0, 1, 1), v(1, 1, 1), v(1, 1, 0)],
        [v(0, 0, 0), v(0, 1, 0), v(1, 1, 0), v(1, 0, 0)],
        [v(0, 0, 1), v(1, 0, 1), v(1, 1, 1), v(0, 1, 1)],
    ];
    let mut triangles = Vec::new();
    let mut face_of = Vec::new();
    for (f, q) in quads.iter().enumerate() {
        triangles.push([q[0], q[1], q[2]]);
        triangles.push([q[0], q[2], q[3]]);
        face_of.push(f as u32);
        face_of.push(f as u32);
    }
    Surface {
        vertices,
        triangles,
        face_of,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fem::{Elastic, StaticCase, solve_static};

    #[test]
    fn closest_point_regions() {
        let (a, b, c) = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        let q = closest_on_triangle([0.2, 0.2, 5.0], a, b, c);
        assert!((q[0] - 0.2).abs() < 1e-12 && (q[1] - 0.2).abs() < 1e-12 && q[2] == 0.0);
        assert_eq!(closest_on_triangle([-1.0, -1.0, 0.0], a, b, c), a);
        assert_eq!(
            closest_on_triangle([0.5, -1.0, 0.0], a, b, c),
            [0.5, 0.0, 0.0]
        );
    }

    #[test]
    fn radial_layers_share_faces_and_reject_open_or_nested_shells() {
        let mut outer = box_surface([-1.; 3], [1.; 3]);
        let m = radial_mesh(&outer, 0.3).unwrap().unwrap();
        let key = |mut t: [usize; 3]| {
            t.sort_unstable();
            t
        };
        let actual = boundary_faces(&m.mesh)
            .into_iter()
            .map(key)
            .collect::<BTreeSet<_>>();
        let expected = m
            .boundary
            .iter()
            .map(|&(t, _)| key(t))
            .collect::<BTreeSet<_>>();
        assert_eq!(actual, expected);
        let v: f64 = (0..m.mesh.tets.len()).map(|i| m.mesh.volume(i)).sum();
        assert!((v - 8.).abs() < 1e-9);
        let mut open = outer.clone();
        open.triangles.pop();
        assert!(radial_mesh(&open, 0.3).is_none());
        let inner = box_surface([-0.5; 3], [0.5; 3]);
        let offset = outer.vertices.len();
        outer.vertices.extend(inner.vertices);
        outer
            .triangles
            .extend(inner.triangles.iter().map(|t| t.map(|v| v + offset)));
        outer.face_of.extend(inner.face_of);
        assert!(radial_mesh(&outer, 0.3).is_none());
    }

    #[test]
    fn box_mesh_fills_the_body_and_tags_its_faces() {
        let s = box_surface([0.0, 0.0, 0.0], [1.0, 0.4, 0.2]);
        assert!(s.contains([0.5, 0.2, 0.1]));
        assert!(!s.contains([1.5, 0.2, 0.1]));
        let m = mesh_body(&s, 0.05).unwrap();
        // Every element has positive volume, and the volume is close to
        // the body's 0.08 m³ after the snap.
        let vol: f64 = (0..m.mesh.tets.len()).map(|e| m.mesh.volume(e)).sum();
        assert!((0..m.mesh.tets.len()).all(|e| m.mesh.volume(e) > 0.0));
        assert!((vol - 0.08).abs() < 0.08 * 0.05, "volume {vol}");
        // All six faces are found, with about their areas.
        let areas = [0.08, 0.08, 0.2, 0.2, 0.4, 0.4];
        for (f, a) in areas.iter().enumerate() {
            let got = m.face_area(f as u32);
            assert!((got - a).abs() < 0.15 * a, "face {f}: {got} vs {a}");
        }
        // The +x face normal points along +x.
        assert!(m.face_normal(1)[0] > 0.99);
    }

    #[test]
    fn meshed_bar_in_tension_matches_hand_calculation() {
        let s = box_surface([0.0, 0.0, 0.0], [1.0, 0.1, 0.1]);
        let m = mesh_body(&s, 0.025).unwrap();
        let steel = Elastic {
            youngs_modulus: 200e9,
            poisson_ratio: 0.3,
            density: 7850.0,
            yield_strength: 250e6,
        };
        let mut case = StaticCase::default();
        for n in m.nodes_of_face(0) {
            for a in 0..3 {
                case.fixed.insert((n, a), 0.0);
            }
        }
        let area = m.face_area(1);
        let force = 1.0e5;
        case.forces = m.traction_loads(1, [force / area, 0.0, 0.0]);
        let r = solve_static(&m.mesh, &[steel], &case).unwrap();
        let tip: Vec<usize> = m.nodes_of_face(1).into_iter().collect();
        let ux = tip.iter().map(|&n| r.displacement[n][0]).sum::<f64>() / tip.len() as f64;
        // σL/E with the full section, within the mesh's approximation (the
        // fixed end also blocks the lateral contraction).
        let expected = force / 0.01 * 1.0 / 200e9;
        assert!((ux - expected).abs() < 0.1 * expected, "{ux} vs {expected}");
    }

    #[test]
    fn bad_input() {
        let s = box_surface([0.0; 3], [1.0; 3]);
        assert_eq!(
            mesh_body(&Surface::default(), 0.1),
            Err(MeshError::BadInput)
        );
        assert_eq!(mesh_body(&s, 0.0), Err(MeshError::BadInput));
        // A plate far thinner than the element size has no element.
        let thin = box_surface([0.0; 3], [1.0, 1.0, 0.001]);
        assert_eq!(mesh_body(&thin, 0.1), Err(MeshError::NoElements));
        assert_eq!(mesh_body(&s, 1e-4), Err(MeshError::TooManyNodes));
    }
}
