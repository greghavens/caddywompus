//! The tessellation data model (§9): [`TriangleMesh`] (§9.3), [`TriangleMeshList`]
//! (§9.4), [`PolygonMesh`] (§9.5) and [`TextureImage`] (§9.6, hidden). The
//! triangle mesh calculator of §9.2 is the B-Rep crate's, re-exported at the crate root.
//!
//! Coordinates are stored as `f32` (Fusion's mesh width — §7.1 `addByTriangleMeshData` narrows coordinates to 32-bit floats
//! before storing, and the API exposes widened `double` views of the same
//! data). Node normals are **per node**, not per triangle (§9.3). Units:
//! lengths cm, angles radians.

use cw_math::Point3;

use crate::MeshError;

/// A triangle mesh (§9.3): nodes, per-node normals, triangle connectivity,
/// per-node texture coordinates and the tolerance it was generated with.
///
/// `nodeIndices` is `int[3t]`: zero-based indices into the node arrays (§9.3).
/// `triangleCount` truncates a trailing partial triple: the index count is not
/// checked for multiple-of-3 (§7.1 `addByTriangleMeshData` item 5; Fusion
/// reads floor(indexCount/3) triples, so a partial triple is never read —
/// UNCERTAIN.md item 6 resolved 2026-12-22).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriangleMesh {
    nodes: Vec<[f32; 3]>,
    /// One normal **per node** (§9.3 `normalVectors`).
    normals: Vec<[f32; 3]>,
    /// Triangle connectivity: three zero-based node indices per triangle.
    node_indices: Vec<i32>,
    /// (u, v) per node in the face's parametric space (§9.3 `textureCoordinates`).
    ///
    /// For body-level meshes (`MeshBody.displayMesh`) and untextured cases the
    /// array length and meaning are UNCERTAIN.md item 13.
    texture_coordinates: Vec<[f32; 2]>,
    /// The tolerance this mesh was generated with (cm); for display meshes, the
    /// tolerance actually used (§9.3 `surfaceTolerance`).
    surface_tolerance: Option<f64>,
}

impl TriangleMesh {
    /// An empty mesh.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The node count (§9.3 `nodeCount`).
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// The node positions widened to `double` (§9.3 `nodeCoordinatesAsDouble`,
    /// `double[3n]` flattened).
    #[must_use]
    pub fn node_coordinates_as_double(&self) -> Vec<[f64; 3]> {
        self.nodes
            .iter()
            .map(|n| [f64::from(n[0]), f64::from(n[1]), f64::from(n[2])])
            .collect()
    }

    /// The node positions as stored (§9.3 `nodeCoordinatesAsFloat`, `float[3n]`).
    #[must_use]
    pub fn node_coordinates_as_float(&self) -> &[[f32; 3]] {
        &self.nodes
    }

    /// The node positions as points (§9.3 `nodeCoordinates`, `Point3D[n]`).
    #[must_use]
    pub fn node_coordinates(&self) -> Vec<Point3> {
        self.nodes
            .iter()
            .map(|n| Point3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2])))
            .collect()
    }

    /// The triangle count (§9.3 `triangleCount`): `node_indices / 3`, trailing
    /// partial triples truncated.
    #[must_use]
    pub fn triangle_count(&self) -> usize {
        self.node_indices.len() / 3
    }

    /// The per-node normals widened to `double` (§9.3
    /// `normalVectorsAsDouble`).
    #[must_use]
    pub fn normal_vectors_as_double(&self) -> Vec<[f64; 3]> {
        self.normals
            .iter()
            .map(|n| [f64::from(n[0]), f64::from(n[1]), f64::from(n[2])])
            .collect()
    }

    /// The per-node normals as stored (§9.3 `normalVectorsAsFloat`).
    #[must_use]
    pub fn normal_vectors_as_float(&self) -> &[[f32; 3]] {
        &self.normals
    }

    /// The per-node normals as vectors (§9.3 `normalVectors`, `Vector3D[k]`).
    #[must_use]
    pub fn normal_vectors(&self) -> Vec<cw_math::Vector3> {
        self.normals
            .iter()
            .map(|n| cw_math::Vector3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2])))
            .collect()
    }

    /// The triangle connectivity (§9.3 `nodeIndices`, `int[3t]`).
    #[must_use]
    pub fn node_indices(&self) -> &[i32] {
        &self.node_indices
    }

    /// The texture coordinates widened to `double` (§9.3
    /// `textureCoordinatesAsDouble`, `double[2n]`).
    #[must_use]
    pub fn texture_coordinates_as_double(&self) -> Vec<[f64; 2]> {
        self.texture_coordinates
            .iter()
            .map(|t| [f64::from(t[0]), f64::from(t[1])])
            .collect()
    }

    /// The texture coordinates as stored (§9.3 `textureCoordinatesAsFloat`).
    #[must_use]
    pub fn texture_coordinates_as_float(&self) -> &[[f32; 2]] {
        &self.texture_coordinates
    }

    /// The texture coordinates as points (§9.3 `textureCoordinates`, `Point2D[n]`).
    #[must_use]
    pub fn texture_coordinates(&self) -> Vec<cw_math::Point2> {
        self.texture_coordinates
            .iter()
            .map(|t| cw_math::Point2::new(f64::from(t[0]), f64::from(t[1])))
            .collect()
    }

    /// The tolerance the mesh was generated with, cm (§9.3 `surfaceTolerance`).
    #[must_use]
    pub fn surface_tolerance(&self) -> Option<f64> {
        self.surface_tolerance
    }

    /// Records the generation tolerance (cm).
    pub fn set_surface_tolerance(&mut self, tolerance: f64) -> &Self {
        self.surface_tolerance = Some(tolerance);
        self
    }

    /// Adds a node; returns its index.
    pub fn add_node(&mut self, position: [f32; 3]) -> i32 {
        let index = self.nodes.len() as i32;
        self.nodes.push(position);
        self.texture_coordinates.push([0.0, 0.0]);
        index
    }

    /// Appends raw triangle connectivity (§9.3 `nodeIndices`, `int[3t]`) without
    /// validation; the import path validates indices first (§7.1 item 1).
    pub fn extend_node_indices(&mut self, indices: &[i32]) -> &Self {
        self.node_indices.extend_from_slice(indices);
        self
    }

    /// Appends one triangle (three zero-based node indices).
    pub fn add_triangle(&mut self, a: i32, b: i32, c: i32) -> &Self {
        self.node_indices.extend_from_slice(&[a, b, c]);
        self
    }

    /// Sets the normal of node `index`; the normal array is per node (§9.3),
    /// so it is padded to the node count.
    pub fn set_node_normal(&mut self, index: usize, normal: [f32; 3]) -> &Self {
        self.normals.resize(self.nodes.len(), [0.0, 0.0, 0.0]);
        if index < self.nodes.len() {
            self.normals[index] = normal;
        }
        self
    }

    /// Sets the texture coordinate (u, v) of node `index`.
    pub fn set_node_texture_coordinate(&mut self, index: usize, uv: [f32; 2]) -> &Self {
        if index < self.texture_coordinates.len() {
            self.texture_coordinates[index] = uv;
        }
        self
    }

    /// The nodes that appear in at least one triangle, renumbered compactly and
    /// kept in their original relative order (§7.1 `addByTriangleMeshData` item
    /// 3: unreferenced nodes dropped).
    ///
    /// Normals and texture coordinates follow their node. Out-of-range indices
    /// cannot occur on the import path (validated there, §7.1 item 1) but are
    /// skipped here for safety.
    #[must_use]
    pub fn compacted(&self) -> TriangleMesh {
        let valid = |index: i32| {
            usize::try_from(index)
                .ok()
                .filter(|&i| i < self.nodes.len())
        };
        // Mark the referenced nodes, then number them in node order so the
        // kept nodes stay in their original relative order.
        let mut map = vec![i32::MIN; self.nodes.len()];
        for &index in &self.node_indices {
            if let Some(i) = valid(index) {
                map[i] = 0;
            }
        }
        let mut out = TriangleMesh::new();
        for (i, slot) in map.iter_mut().enumerate() {
            if *slot == i32::MIN {
                continue;
            }
            *slot = out.nodes.len() as i32;
            out.nodes.push(self.nodes[i]);
            out.texture_coordinates.push(
                self.texture_coordinates
                    .get(i)
                    .copied()
                    .unwrap_or([0.0, 0.0]),
            );
            out.normals
                .push(self.normals.get(i).copied().unwrap_or([0.0, 0.0, 0.0]));
        }
        out.node_indices = self
            .node_indices
            .iter()
            .filter_map(|&index| valid(index).map(|i| map[i]))
            .collect();
        out.surface_tolerance = self.surface_tolerance;
        out
    }
}

/// The list of meshes (§9.4 `TriangleMeshList`): `item`/`count` plus the
/// `bestMesh` selection.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriangleMeshList {
    meshes: Vec<TriangleMesh>,
}

impl TriangleMeshList {
    /// An empty list.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The mesh count (§9.4).
    #[must_use]
    pub fn count(&self) -> usize {
        self.meshes.len()
    }

    /// The mesh at `index`, or `None` (§9.4 `item`).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&TriangleMesh> {
        self.meshes.get(index)
    }

    /// Appends a mesh.
    pub fn add(&mut self, mesh: TriangleMesh) -> &Self {
        self.meshes.push(mesh);
        self
    }

    /// The mesh that best fits (§9.4 `bestMesh`).
    ///
    /// **Parity quirk** (§9.4): Fusion does **not** compare
    /// tolerances — it returns the **last** entry in list order. An empty list
    /// is an internal error (code 2) and the result is null.
    ///
    /// # Errors
    /// Code 2 (`InternalValidationError`) for an empty list.
    pub fn best_mesh(&self) -> Result<&TriangleMesh, MeshError> {
        self.meshes
            .last()
            .ok_or_else(|| MeshError::internal("bestMesh: empty TriangleMeshList"))
    }
}

/// One face of a [`PolygonMesh`]: a triangle, a quad, or an n-gon with more
/// than four sides (§9.5: "A mixed mesh of triangles, quads and polygons with
/// more than 4 sides").
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PolygonFace {
    /// Three node indices.
    Triangle([i32; 3]),
    /// Four node indices.
    Quad([i32; 4]),
    /// More than four node indices.
    Ngon(Vec<i32>),
}

impl PolygonFace {
    /// The face's node indices.
    #[must_use]
    pub fn indices(&self) -> &[i32] {
        match self {
            Self::Triangle(t) => t,
            Self::Quad(q) => q,
            Self::Ngon(n) => n,
        }
    }

    /// The side count.
    #[must_use]
    pub fn sides(&self) -> usize {
        self.indices().len()
    }

    /// Reverses the winding: the first node stays, the others run backwards.
    fn reverse(&mut self) {
        match self {
            Self::Triangle(t) => t[1..].reverse(),
            Self::Quad(q) => q[1..].reverse(),
            Self::Ngon(n) => {
                if n.len() > 1 {
                    n[1..].reverse();
                }
            }
        }
    }
}

/// The original imported mesh of a body (§9.5 `PolygonMesh`, from
/// `MeshBody.mesh`): mixed triangles, quads and n-gons.
///
/// The triangle, quad and polygon index arrays index **both** the node array and
/// the normal array with the same value (§9.5), so the normal array is
/// addressed per node and its length equals `nodeCount`. Storage
/// holds exactly one normal per vertex — there is no
/// crease mechanism in mesh storage —
/// so a node that needs two normals (sharp edge) must appear twice in the
/// node array as distinct vertices; the normal array is never longer than
/// the node array (UNCERTAIN.md item 8, resolved 2026-12-22).
///
/// The normals are derived from the stored geometry whenever they are read
/// (see [`normal_vectors_as_float`](Self::normal_vectors_as_float)), so they
/// always follow the current node positions and face winding.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolygonMesh {
    nodes: Vec<[f32; 3]>,
    faces: Vec<PolygonFace>,
    /// Face-group `tempId` for each triangle, aligned with
    /// `triangleNodeIndices` (§9.5 `triangleFaceGroupTempIds`): one entry per
    /// triangle in increasing triangle-id order. Group ids are 1-based; the
    /// value 0 marks a triangle with no group (the mesh's group counter
    /// starts at 1, reserving 0). Fusion's getters pass recorded values
    /// through unchanged at every layer (UNCERTAIN.md item 9, resolved 2026-12-22).
    triangle_face_group_temp_ids: Vec<i32>,
    /// Per-node wall thickness, cm (§9.5 `wallThickness`).
    wall_thickness: Vec<f32>,
    /// For an imported mesh: the node positions in the file's units and the
    /// file-unit-to-cm scale. Normals are computed from these positions and then
    /// divided by the scale, as the product keeps the file's geometry under a
    /// scaling transform.
    source: Option<(Vec<[f32; 3]>, f64)>,
    /// Each face's material key (empty: no materials). Corners of faces with
    /// different materials never share a display node.
    face_materials: Vec<i32>,
}

impl PolygonMesh {
    /// An empty polygon mesh.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The node count (§9.5 `nodeCount`).
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// The node positions widened to `double` (§9.5).
    #[must_use]
    pub fn node_coordinates_as_double(&self) -> Vec<[f64; 3]> {
        self.nodes
            .iter()
            .map(|n| [f64::from(n[0]), f64::from(n[1]), f64::from(n[2])])
            .collect()
    }

    /// The node positions as stored (§9.5).
    #[must_use]
    pub fn node_coordinates_as_float(&self) -> &[[f32; 3]] {
        &self.nodes
    }

    /// The node positions as points (§9.5).
    #[must_use]
    pub fn node_coordinates(&self) -> Vec<Point3> {
        self.nodes
            .iter()
            .map(|n| Point3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2])))
            .collect()
    }

    /// The per-node normals widened to `double` (§9.5 `normalVectorsAsDouble`).
    #[must_use]
    pub fn normal_vectors_as_double(&self) -> Vec<[f64; 3]> {
        self.normal_vectors_as_float()
            .iter()
            .map(|n| [f64::from(n[0]), f64::from(n[1]), f64::from(n[2])])
            .collect()
    }

    /// The per-node normals (§9.5 `normalVectorsAsFloat`): exactly one per
    /// node, derived from the stored geometry: the area-weighted sum of the unit
    /// normals of the triangles using the node (see [`triangle_normal`]), in
    /// triangle order, normalised and narrowed to `f32`. A node no triangle uses,
    /// or whose sum is no longer than 1e-12, gets the zero vector.
    #[must_use]
    pub fn normal_vectors_as_float(&self) -> Vec<[f32; 3]> {
        let triangles = self.triangles();
        let normals = self.triangle_normals(&triangles);
        let mut sums = vec![[0.0_f64; 3]; self.nodes.len()];
        for (t, (n, area)) in triangles.iter().zip(&normals) {
            for &v in t {
                if let Some(sum) = usize::try_from(v).ok().and_then(|v| sums.get_mut(v)) {
                    for axis in 0..3 {
                        sum[axis] += area * n[axis];
                    }
                }
            }
        }
        let scale = self.normal_geometry().1;
        sums.iter()
            .map(|v| scaled(normalised_f32(*v), scale))
            .collect()
    }

    /// Every face as triangles, in face order: a triangle as it is, a quad as
    /// `(a, b, c)`, `(a, c, d)`, an n-gon as the fan around its first node.
    #[must_use]
    pub fn triangles(&self) -> Vec<[i32; 3]> {
        let mut out = Vec::new();
        for face in &self.faces {
            let i = face.indices();
            for k in 1..i.len().saturating_sub(1) {
                out.push([i[0], i[k], i[k + 1]]);
            }
        }
        out
    }

    /// Each triangle's unit normal and area ([`triangle_normal`]); a triangle
    /// with an out-of-range index gets the zero normal and zero area.
    fn triangle_normals(&self, triangles: &[[i32; 3]]) -> Vec<([f64; 3], f64)> {
        triangles
            .iter()
            .map(|t| match self.corners(*t) {
                Some([a, b, c]) => triangle_normal(a, b, c),
                None => ([0.0; 3], 0.0),
            })
            .collect()
    }

    fn corners(&self, t: [i32; 3]) -> Option<[[f32; 3]; 3]> {
        let nodes = self.normal_geometry().0;
        let node = |i: i32| usize::try_from(i).ok().and_then(|i| nodes.get(i)).copied();
        Some([node(t[0])?, node(t[1])?, node(t[2])?])
    }

    /// The per-node normals as vectors (§9.5 `normalVectors`, `Vector3D[k]`).
    #[must_use]
    pub fn normal_vectors(&self) -> Vec<cw_math::Vector3> {
        self.normal_vectors_as_double()
            .iter()
            .map(|n| cw_math::Vector3::new(n[0], n[1], n[2]))
            .collect()
    }

    /// The triangle count (§9.5 `triangleCount`): the triangles of
    /// [`triangle_node_indices`](Self::triangle_node_indices), so quads and n-gons
    /// count with the triangles of their fans.
    #[must_use]
    pub fn triangle_count(&self) -> usize {
        self.triangles().len()
    }

    /// The quad count (§9.5 `quadCount`).
    #[must_use]
    pub fn quad_count(&self) -> usize {
        self.faces
            .iter()
            .filter(|f| matches!(f, PolygonFace::Quad(_)))
            .count()
    }

    /// The n-gon count (§9.5 `polygonCount`): counts **only** faces with more
    /// than four sides.
    #[must_use]
    pub fn polygon_count(&self) -> usize {
        self.faces
            .iter()
            .filter(|f| matches!(f, PolygonFace::Ngon(_)))
            .count()
    }

    /// The triangle connectivity (§9.5 `triangleNodeIndices`): every face as
    /// triangles ([`triangles`](Self::triangles)), so a quad appears here as its
    /// two triangles as well as in [`quad_node_indices`](Self::quad_node_indices).
    #[must_use]
    pub fn triangle_node_indices(&self) -> Vec<i32> {
        self.triangles().into_iter().flatten().collect()
    }

    /// The quad connectivity, `int[4·quadCount]` (§9.5 `quadNodeIndices`).
    #[must_use]
    pub fn quad_node_indices(&self) -> Vec<i32> {
        let mut out = Vec::new();
        for face in &self.faces {
            if let PolygonFace::Quad(q) = face {
                out.extend_from_slice(q);
            }
        }
        out
    }

    /// The n-gon connectivity (§9.5 `polygonNodeIndices`): concatenated in
    /// polygon order.
    #[must_use]
    pub fn polygon_node_indices(&self) -> Vec<i32> {
        let mut out = Vec::new();
        for face in &self.faces {
            if let PolygonFace::Ngon(n) = face {
                out.extend_from_slice(n);
            }
        }
        out
    }

    /// The node count of each n-gon, `int[polygonCount]`, used to split
    /// `polygonNodeIndices` (§9.5 `nodeCountPerPolygon`).
    #[must_use]
    pub fn node_count_per_polygon(&self) -> Vec<i32> {
        self.faces
            .iter()
            .filter(|f| matches!(f, PolygonFace::Ngon(_)))
            .map(|f| f.sides() as i32)
            .collect()
    }

    /// The face-group temp ids, `int[triangleCount]` (§9.5
    /// `triangleFaceGroupTempIds`), aligned with `triangleNodeIndices`.
    #[must_use]
    pub fn triangle_face_group_temp_ids(&self) -> &[i32] {
        &self.triangle_face_group_temp_ids
    }

    /// Records the face-group temp ids.
    pub fn set_triangle_face_group_temp_ids(&mut self, ids: Vec<i32>) -> &Self {
        self.triangle_face_group_temp_ids = ids;
        self
    }

    /// The per-node wall thickness, cm (§9.5 `wallThickness`).
    ///
    /// Fusion's result (UNCERTAIN.md item 10, resolved 2026-12-22): measured
    /// from each vertex inward, against its normal, as the minimum unsigned
    /// hit distance; a vertex nothing is hit from keeps FLT_MAX ("infinitely
    /// thick"). The returned array holds one value per vertex; the call's
    /// float argument does not change the values (code 2 on a false result).
    #[must_use]
    pub fn wall_thickness(&self) -> &[f32] {
        &self.wall_thickness
    }

    /// Records the per-node wall thickness.
    pub fn set_wall_thickness(&mut self, thickness: Vec<f32>) -> &Self {
        self.wall_thickness = thickness;
        self
    }

    /// Adds a node; returns its index.
    pub fn add_node(&mut self, position: [f32; 3]) -> i32 {
        let index = self.nodes.len() as i32;
        self.nodes.push(position);
        index
    }

    /// Appends a face.
    pub fn add_face(&mut self, face: PolygonFace) -> &Self {
        self.faces.push(face);
        self
    }

    /// The faces in storage order.
    #[must_use]
    pub fn faces(&self) -> &[PolygonFace] {
        &self.faces
    }

    /// Reverses the winding of every face, which also flips every derived
    /// normal. Each face keeps its first node and runs through the others in
    /// the opposite order (`[a, b, c]` becomes `[a, c, b]`).
    pub fn reverse_all_faces(&mut self) -> &Self {
        for face in &mut self.faces {
            face.reverse();
        }
        self
    }

    /// Reverses the winding of the triangles whose face-group temp id
    /// ([`triangle_face_group_temp_ids`](Self::triangle_face_group_temp_ids),
    /// aligned with the triangles in storage order) is one of `temp_ids`, as
    /// [`reverse_all_faces`](Self::reverse_all_faces) does for every face.
    /// Quads, n-gons and triangles without a recorded temp id are left alone.
    pub fn reverse_triangles_in_groups(&mut self, temp_ids: &[i32]) -> &Self {
        let mut ordinal = 0;
        for face in &mut self.faces {
            let count = face.sides().saturating_sub(2);
            let selected = (ordinal..ordinal + count).any(|k| {
                self.triangle_face_group_temp_ids
                    .get(k)
                    .is_some_and(|id| temp_ids.contains(id))
            });
            if selected {
                face.reverse();
            }
            ordinal += count;
        }
        self
    }

    /// Records the file-unit positions of an imported mesh and the scale from
    /// file units to cm (see [`normal_vectors_as_float`](Self::normal_vectors_as_float)).
    pub fn set_import_source(&mut self, nodes: Vec<[f32; 3]>, cm_per_unit: f64) -> &Self {
        self.source = Some((nodes, cm_per_unit));
        self
    }

    /// Records each face's material key (see
    /// [`to_triangle_mesh`](Self::to_triangle_mesh)).
    pub fn set_face_materials(&mut self, materials: Vec<i32>) -> &Self {
        self.face_materials = materials;
        self
    }

    /// The positions normals are computed from, and the factor the normals are
    /// multiplied by afterwards.
    fn normal_geometry(&self) -> (&[[f32; 3]], Option<f64>) {
        match &self.source {
            Some((nodes, scale)) if nodes.len() == self.nodes.len() => (nodes, Some(1.0 / scale)),
            _ => (&self.nodes, None),
        }
    }

    /// The display form of this mesh (§9.3 `TriangleMesh`).
    ///
    /// It starts with every node, in order, carrying its node normal. The
    /// triangles ([`triangles`](Self::triangles)) are then visited in order and
    /// each corner gets its *corner normal*: the node normal, unless the node lies
    /// on a hard edge (see below), in which case the normal of the corner's wedge.
    /// The first corner seen at a node takes the node's own entry (its normal
    /// becomes the corner normal); a later corner reuses an entry of that node
    /// with exactly the same normal, or appends a copy of the node with its own
    /// normal. The display mesh carries no texture coordinates.
    ///
    /// An edge is hard when exactly two triangles share it and either both run
    /// along it in the same direction, or their normals (unnormalised cross
    /// products, neither degenerate) meet at more than 45 degrees. Around a node
    /// with a hard edge, the triangles joined through edges at the node that are
    /// not hard form wedges; a wedge's normal is the area-weighted sum of its
    /// triangles' unit normals, normalised.
    #[must_use]
    pub fn to_triangle_mesh(&self) -> TriangleMesh {
        let triangles = self.triangles();
        let normals = self.triangle_normals(&triangles);
        let node_normals = self.normal_vectors_as_float();
        let corner_normals = self.corner_normals(&triangles, &normals, &node_normals);
        let mut out = TriangleMesh::new();
        out.nodes = self.nodes.clone();
        out.normals = node_normals.clone();
        let materials = self.triangle_materials();
        let mut entry_material: Vec<i32> = vec![-1; self.nodes.len()];
        let mut entries: Vec<Vec<i32>> = vec![Vec::new(); self.nodes.len()];
        let mut indices = Vec::with_capacity(triangles.len() * 3);
        for ((t, corner), &material) in triangles.iter().zip(&corner_normals).zip(&materials) {
            for (&v, &normal) in t.iter().zip(corner) {
                let Some(list) = usize::try_from(v).ok().and_then(|v| entries.get_mut(v)) else {
                    indices.push(v);
                    continue;
                };
                let found = list.iter().copied().find(|&e| {
                    let have = out.normals[e as usize];
                    have[0] == normal[0]
                        && have[1] == normal[1]
                        && have[2] == normal[2]
                        && entry_material[e as usize] == material
                });
                let entry = match (list.is_empty(), found) {
                    (true, _) => {
                        out.normals[v as usize] = normal;
                        entry_material[v as usize] = material;
                        list.push(v);
                        v
                    }
                    (false, Some(e)) => e,
                    (false, None) => {
                        let e = out.nodes.len() as i32;
                        out.nodes.push(self.nodes[v as usize]);
                        out.normals.push(normal);
                        entry_material.push(material);
                        list.push(e);
                        e
                    }
                };
                indices.push(entry);
            }
        }
        out.node_indices = indices;
        out
    }

    /// Each triangle's material key (-1 without materials).
    fn triangle_materials(&self) -> Vec<i32> {
        let mut out = Vec::new();
        for (k, face) in self.faces.iter().enumerate() {
            let material = self.face_materials.get(k).copied().unwrap_or(-1);
            out.extend(std::iter::repeat_n(
                material,
                face.sides().saturating_sub(2),
            ));
        }
        out
    }

    /// The corner normals of every triangle (see
    /// [`to_triangle_mesh`](Self::to_triangle_mesh)).
    fn corner_normals(
        &self,
        triangles: &[[i32; 3]],
        normals: &[([f64; 3], f64)],
        node_normals: &[[f32; 3]],
    ) -> Vec<[[f32; 3]; 3]> {
        let node_count = self.nodes.len();
        let mut around: Vec<Vec<usize>> = vec![Vec::new(); node_count];
        for (k, t) in triangles.iter().enumerate() {
            for &v in t {
                if let Some(list) = usize::try_from(v).ok().and_then(|v| around.get_mut(v))
                    && list.last() != Some(&k)
                {
                    list.push(k);
                }
            }
        }
        let mut out: Vec<[[f32; 3]; 3]> = triangles
            .iter()
            .map(|t| {
                t.map(|v| {
                    usize::try_from(v)
                        .ok()
                        .and_then(|v| node_normals.get(v))
                        .copied()
                        .unwrap_or([0.0; 3])
                })
            })
            .collect();
        let cos = (45.0_f32 * (std::f32::consts::PI / 180.0)).cos();
        for (v, tris) in around.iter().enumerate() {
            let v = v as i32;
            // The edges at v: the other node and the triangles sharing the edge.
            let mut edges: Vec<(i32, Vec<usize>)> = Vec::new();
            for &k in tris {
                for &w in &triangles[k] {
                    if w == v {
                        continue;
                    }
                    match edges.iter_mut().find(|(o, _)| *o == w) {
                        Some((_, list)) => list.push(k),
                        None => edges.push((w, vec![k])),
                    }
                }
            }
            let hard: Vec<bool> = edges
                .iter()
                .map(|(w, list)| self.is_hard_edge(triangles, v, *w, list, cos))
                .collect();
            if !hard.contains(&true) {
                continue;
            }
            // Wedges: union of the triangles joined through edges that are not hard.
            let mut parent: Vec<usize> = (0..tris.len()).collect();
            fn find(parent: &mut [usize], mut i: usize) -> usize {
                while parent[i] != i {
                    parent[i] = parent[parent[i]];
                    i = parent[i];
                }
                i
            }
            for ((_, list), &is_hard) in edges.iter().zip(&hard) {
                if is_hard {
                    continue;
                }
                let slots: Vec<usize> = list
                    .iter()
                    .filter_map(|k| tris.iter().position(|t| t == k))
                    .collect();
                for pair in slots.windows(2) {
                    let (a, b) = (find(&mut parent, pair[0]), find(&mut parent, pair[1]));
                    if a != b {
                        parent[b.max(a)] = a.min(b);
                    }
                }
            }
            let roots: Vec<usize> = (0..tris.len()).map(|i| find(&mut parent, i)).collect();
            for (i, &root) in roots.iter().enumerate() {
                if root != i {
                    continue;
                }
                let mut sum = [0.0_f64; 3];
                for (j, &r) in roots.iter().enumerate() {
                    if r == root {
                        let (n, area) = normals[tris[j]];
                        for axis in 0..3 {
                            sum[axis] += area * n[axis];
                        }
                    }
                }
                let normal = scaled(normalised_f32(sum), self.normal_geometry().1);
                for (j, &r) in roots.iter().enumerate() {
                    if r == root {
                        let k = tris[j];
                        for (c, &w) in triangles[k].iter().enumerate() {
                            if w == v {
                                out[k][c] = normal;
                            }
                        }
                    }
                }
            }
        }
        out
    }

    /// Whether the edge `v`–`w`, shared by the triangles `list`, is hard (see
    /// [`to_triangle_mesh`](Self::to_triangle_mesh)).
    fn is_hard_edge(
        &self,
        triangles: &[[i32; 3]],
        v: i32,
        w: i32,
        list: &[usize],
        cos: f32,
    ) -> bool {
        let [t1, t2] = list else {
            return false;
        };
        let runs = |t: &[i32; 3], a: i32, b: i32| {
            (t[0] == a && t[1] == b) || (t[1] == a && t[2] == b) || (t[2] == a && t[0] == b)
        };
        let (a, b) = (v, w);
        let forward1 = runs(&triangles[*t1], a, b);
        let forward2 = runs(&triangles[*t2], a, b);
        if forward1 == forward2 {
            return true;
        }
        // Orient the edge as the first triangle runs along it.
        let (a, b) = if forward1 { (a, b) } else { (b, a) };
        let other = |t: &[i32; 3]| t.iter().copied().find(|&x| x != a && x != b);
        let (Some(o1), Some(o2)) = (other(&triangles[*t1]), other(&triangles[*t2])) else {
            return false;
        };
        let nodes = self.normal_geometry().0;
        let node = |i: i32| usize::try_from(i).ok().and_then(|i| nodes.get(i)).copied();
        let (Some(pa), Some(pb), Some(p1), Some(p2)) = (node(a), node(b), node(o1), node(o2))
        else {
            return false;
        };
        let (n1, ok1) = edge_normal(pa, pb, p1);
        let (n2, ok2) = edge_normal(pb, pa, p2);
        if !(ok1 && ok2) {
            return false;
        }
        let dot = n1[1] * n2[1] + n1[0] * n2[0] + n1[2] * n2[2];
        let c = f64::from(cos);
        let smooth = dot >= 0.0
            && c * c
                <= (dot * dot)
                    / ((n1[1] * n1[1] + n1[0] * n1[0] + n1[2] * n1[2])
                        * (n2[0] * n2[0] + n2[1] * n2[1] + n2[2] * n2[2]));
        !smooth
    }

    /// The signed-distance comparison against another mesh (§9.5
    /// `compareWith`).
    ///
    /// Output element *i* is the signed distance from node *i* of this mesh to
    /// its nearest point on the other mesh: **positive** on the side the other
    /// mesh's normal points to, negative on the opposite side; exactly
    /// `nodeCount` entries. `transform`/`transformOther` are applied first (null
    /// means identity): both meshes' vertices are widened f32→f64 and
    /// transformed in f64 before the comparison.
    ///
    /// The comparison pipeline (kernel `meshCompare` → `computeVertexDistances`
    /// → per-vertex nearest-triangle lookup): the other mesh contributes one
    /// surface record per **triangle** face (quads and n-gons do not
    /// contribute); each record holds the three transformed vertices and the
    /// face normal computed from the transformed vertices — the cross product
    /// of the two edge vectors, rescaled to unit length only when its length is
    /// strictly above the 1e-12 tolerance. Every node of this mesh is a query
    /// point; the distance to the query is the unsigned point-triangle distance
    /// to the nearest record, signed by the dot product of (query − closest
    /// point) with the record's normal (negative dot product flips the sign).
    ///
    /// A vertex whose distance computation yields no finite result (every
    /// candidate NaN or infinite) reports `0.0`. Faces with out-of-range node
    /// indices are skipped (the kernel's own meshes never carry them).
    ///
    /// # Errors
    /// Code 3 for a null `other`; code 2 when the other mesh has no triangle
    /// faces (the kernel's empty-record failure).
    pub fn compare_with(
        &self,
        other: Option<&PolygonMesh>,
        transform: Option<&cw_math::Matrix4>,
        transform_other: Option<&cw_math::Matrix4>,
    ) -> Result<Vec<f32>, MeshError> {
        let other = other.ok_or_else(|| MeshError::validation("otherMesh"))?;

        // Effective matrices: the product composes the caller transform with
        // the mesh body's placement; this layer has no body placement, so the
        // effective matrix is the caller's transform or the identity.
        let eff_self = transform.copied().unwrap_or_default();
        let eff_other = transform_other.copied().unwrap_or_default();

        // Surface records from the other mesh, in face order.
        let records = build_compare_records(other, &eff_other);
        if records.is_empty() {
            return Err(MeshError::internal(
                "compareWith: the other mesh has no triangle faces",
            ));
        }

        // One signed distance per node of this mesh, in node order.
        let mut out = Vec::with_capacity(self.nodes.len());
        for node in &self.nodes {
            let query = transform_point_f64(&eff_self, *node);
            // Nearest record: linear scan keeping the strict minimum, matching
            // the kernel's tree scan except that an exact tie could resolve to
            // a different record (the tree orders candidate subtrees by
            // bounding-box distance first).
            let mut best_dist = f64::MAX;
            let mut best: Option<([f64; 3], [f64; 3])> = None;
            for record in &records {
                let (dist, closest) = distance_vertex_triangle(query, record);
                if dist < best_dist {
                    best_dist = dist;
                    best = Some((closest, record.normal));
                }
            }
            match best {
                None => out.push(0.0),
                Some((closest, normal)) => {
                    // Sign: ((q.y − c.y)·N.y + (q.x − c.x)·N.x) + (q.z − c.z)·N.z.
                    let dot = ((query[1] - closest[1]) * normal[1]
                        + (query[0] - closest[0]) * normal[0])
                        + (query[2] - closest[2]) * normal[2];
                    let dist = if dot < 0.0 { -best_dist } else { best_dist };
                    out.push(dist as f32);
                }
            }
        }
        Ok(out)
    }

    /// The 3-D convex hull (§9.5 `convexHull`).
    ///
    /// Applies `transform` (null means identity) to each vertex — widened
    /// f32→f64, transformed in f64, narrowed back to f32 (UNCERTAIN.md
    /// item 11)
    /// — and computes the hull with the ported GeometricTools hull ([`crate::hull`]).
    /// Every vertex is narrowed to 32-bit floats; the call **fails
    /// (false) when there are no vertices**; on failure both caller arrays
    /// stay untouched and data is never returned with `false`.
    ///
    /// Output contract: vertices come out in ascending vertex-id order
    /// (the hull's input indices = ascending vertex id), widened to
    /// `double` as a flat xyz array; triangles follow the hull's
    /// deterministic order with indices remapped through the compact
    /// old-id→new-index table. Degenerate hulls (dimension
    /// below 3 — a point, segment or planar polygon) fail in Fusion and
    /// fail here as well.
    ///
    /// # Errors
    /// Code 2 when there are no vertices, and code 2 for a degenerate hull.
    pub fn convex_hull(
        &self,
        transform: Option<&cw_math::Matrix4>,
    ) -> Result<(Vec<f64>, Vec<i32>), MeshError> {
        if self.nodes.is_empty() {
            return Err(MeshError::internal("convexHull: no vertices"));
        }

        // Hull input: ascending vertex ids, widened f32→f64, transformed by
        // the caller's matrix (null = identity), narrowed back to f32.
        let points: Vec<[f32; 3]> = match transform {
            Some(m) => self
                .nodes
                .iter()
                .map(|n| {
                    let q = m.transform_point(Point3::new(
                        f64::from(n[0]),
                        f64::from(n[1]),
                        f64::from(n[2]),
                    ));
                    [q.x as f32, q.y as f32, q.z as f32]
                })
                .collect(),
            None => self.nodes.clone(),
        };

        let hull = crate::hull::convex_hull_3(&points);
        if hull.dimension != 3 {
            return Err(MeshError::internal(
                "convexHull: degenerate hull (dimension below 3) discarded",
            ));
        }

        // Vertices: ascending vertex-id order, widened f32→f64; the compact
        // old-id→new-index table remaps the triangle indices.
        let mut positions = Vec::with_capacity(3 * hull.vertices.len());
        let mut remap = vec![u32::MAX; points.len()];
        for (new_id, &old_id) in hull.vertices.iter().enumerate() {
            let p = &points[old_id as usize];
            positions.push(f64::from(p[0]));
            positions.push(f64::from(p[1]));
            positions.push(f64::from(p[2]));
            remap[old_id as usize] = new_id as u32;
        }

        let triangles = hull
            .triangles
            .iter()
            .flat_map(|t| {
                [
                    remap[t[0] as usize] as i32,
                    remap[t[1] as usize] as i32,
                    remap[t[2] as usize] as i32,
                ]
            })
            .collect();

        Ok((positions, triangles))
    }
}

/// The kernel's surface-triangle record: three transformed vertices plus the
/// face normal computed from them.
struct CompareRecord {
    v0: [f64; 3],
    v1: [f64; 3],
    v2: [f64; 3],
    normal: [f64; 3],
}

/// Builds the surface records from `mesh`'s triangle faces, in face order,
/// transforming every vertex by `eff` (widened f32→f64 first). The normal is
/// the cross product of the two transformed edge vectors — rescaled to unit
/// length only when its length is positive and strictly above the 1e-12
/// normalization tolerance. Faces with out-of-range node indices are skipped
/// (the kernel's own meshes never carry them).
fn build_compare_records(mesh: &PolygonMesh, eff: &cw_math::Matrix4) -> Vec<CompareRecord> {
    let mut records = Vec::new();
    for face in &mesh.faces {
        let PolygonFace::Triangle(indices) = face else {
            continue;
        };
        let (Some(v0), Some(v1), Some(v2)) = (
            transformed_node(mesh, indices[0], eff),
            transformed_node(mesh, indices[1], eff),
            transformed_node(mesh, indices[2], eff),
        ) else {
            continue;
        };
        let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
        let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
        let mut normal = cross_product(e1, e2);
        if 0.0 < vector_length(normal) {
            normalize_vector(&mut normal);
        }
        records.push(CompareRecord { v0, v1, v2, normal });
    }
    records
}

/// One node of `mesh`, widened f32→f64 and transformed by `eff`; `None` when
/// the index is out of range.
fn transformed_node(mesh: &PolygonMesh, index: i32, eff: &cw_math::Matrix4) -> Option<[f64; 3]> {
    let idx = usize::try_from(index).ok()?;
    Some(transform_point_f64(eff, *mesh.nodes.get(idx)?))
}

/// A node widened f32→f64 and transformed by an affine matrix in f64.
fn transform_point_f64(m: &cw_math::Matrix4, node: [f32; 3]) -> [f64; 3] {
    let p = m.transform_point(Point3::new(
        f64::from(node[0]),
        f64::from(node[1]),
        f64::from(node[2]),
    ));
    [p.x, p.y, p.z]
}

/// The kernel's point-triangle distance: the unsigned distance from `p` to
/// the record's triangle and the closest point on it, in the kernel's exact
/// f64 operation order.
fn distance_vertex_triangle(p: [f64; 3], record: &CompareRecord) -> (f64, [f64; 3]) {
    let v0 = record.v0;
    let e1 = [
        record.v1[0] - v0[0],
        record.v1[1] - v0[1],
        record.v1[2] - v0[2],
    ];
    let e2 = [
        record.v2[0] - v0[0],
        record.v2[1] - v0[1],
        record.v2[2] - v0[2],
    ];
    let d = [p[0] - v0[0], p[1] - v0[1], p[2] - v0[2]];
    let normal = record.normal;
    let c0 = cross_product(e2, normal);
    let denominator = dot_product(e1, c0);
    if denominator.abs() <= 0.0 {
        // Degenerate triangle (or NaN denominator): closest is v0.
        return (vector_length(d), v0);
    }
    let u = dot_product(d, c0) / denominator;
    let c1 = cross_product(d, normal);
    let v = dot_product(e1, c1) / denominator;
    let closest = if u < 0.0 || v < 0.0 {
        if u <= 0.0 && v <= 0.0 {
            // Corner region at v0.
            v0
        } else if u <= 0.0 {
            closest_point_on_segment(e2, v0, p)
        } else {
            closest_point_on_segment(e1, v0, p)
        }
    } else if 1.0 <= u + v {
        let far_edge = [
            record.v2[0] - record.v1[0],
            record.v2[1] - record.v1[1],
            record.v2[2] - record.v1[2],
        ];
        closest_point_on_segment(far_edge, record.v1, p)
    } else {
        // Interior: (u·e1 + v0) + v·e2.
        [
            (e1[0] * u + v0[0]) + e2[0] * v,
            (e1[1] * u + v0[1]) + e2[1] * v,
            (e1[2] * u + v0[2]) + e2[2] * v,
        ]
    };
    let diff = [p[0] - closest[0], p[1] - closest[1], p[2] - closest[2]];
    (vector_length(diff), closest)
}

/// The closest point on the segment `base → base + edge`: the edge direction
/// is the edge divided by its length (only when the length is positive), and
/// the segment parameter is the projection of (p − base) clamped to [0, len].
fn closest_point_on_segment(edge: [f64; 3], base: [f64; 3], p: [f64; 3]) -> [f64; 3] {
    let d = [p[0] - base[0], p[1] - base[1], p[2] - base[2]];
    let len = vector_length(edge);
    let dir = if 0.0 < len {
        [edge[0] / len, edge[1] / len, edge[2] / len]
    } else {
        edge
    };
    let dot = dot_product(dir, d);
    let t = if dot <= len {
        if 0.0 <= dot { dot } else { 0.0 }
    } else {
        len
    };
    [
        t * dir[0] + base[0],
        t * dir[1] + base[1],
        t * dir[2] + base[2],
    ]
}

/// The vector length: `sqrt((y·y + x·x) + z·z)`.
fn vector_length(v: [f64; 3]) -> f64 {
    ((v[1] * v[1] + v[0] * v[0]) + v[2] * v[2]).sqrt()
}

/// The cross product `a × b`: out.x = b.z·a.y − b.y·a.z; out.y = b.x·a.z −
/// a.x·b.z; out.z = a.x·b.y − b.x·a.y.
fn cross_product(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        b[2] * a[1] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        a[0] * b[1] - b[0] * a[1],
    ]
}

/// The dot product: (b.y·a.y + b.x·a.x) + b.z·a.z.
fn dot_product(a: [f64; 3], b: [f64; 3]) -> f64 {
    (b[1] * a[1] + b[0] * a[0]) + b[2] * a[2]
}

/// Rescales a vector to unit length, but only when its length is strictly
/// above the 1e-12 normalization tolerance; otherwise it is left unchanged.
fn normalize_vector(v: &mut [f64; 3]) {
    const NORMALIZE_TOL: f64 = 1e-12;
    let len = vector_length(*v);
    if NORMALIZE_TOL < len {
        let inv = 1.0 / len;
        v[0] *= inv;
        v[1] *= inv;
        v[2] *= inv; // the product computes inv·z; multiplication is commutative
    }
}

/// A texture image reference (§9.6).
///
/// **Hidden** (§9.6): the settled record has a single member, `transform`,
/// returning the `core::Matrix2D` placing the texture image in parametric (UV)
/// space (UNCERTAIN.md item 12 resolved: no factory, collection or getter on
/// any class returns an instance). The
/// workspace has no `Matrix2D` type yet (cw-math stops at `Matrix3`), so the
/// type is a documented placeholder rather than a guess.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TextureImage;

impl TextureImage {
    /// A texture image handle.
    #[must_use]
    pub fn new() -> Self {
        Self
    }
}

/// A triangle's unit normal and area, as the mesh kernel computes them in
/// double precision from the single-precision corners: with `e1 = b - a` and
/// `e2 = c - a`, the area is half the square root of
/// `|e1|²|e2|² - (e1·e2)²`, and the normal is the cross product of the two
/// edges each scaled to unit length, then normalised; a normal shorter than
/// `f32::EPSILON` (or not finite) is the zero vector.
#[must_use]
pub fn triangle_normal(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> ([f64; 3], f64) {
    let [ax, ay, az] = a.map(f64::from);
    let [bx, by, bz] = b.map(f64::from);
    let [cx, cy, cz] = c.map(f64::from);
    let (e1x, e1y, e1z) = (bx - ax, by - ay, bz - az);
    let (e2x, e2y, e2z) = (cx - ax, cy - ay, cz - az);
    let l1 = e1z * e1z + e1y * e1y + e1x * e1x;
    let l2 = e2z * e2z + e2y * e2y + e2x * e2x;
    let d = e2y * e1y + e2x * e1x + e2z * e1z;
    let area = (l1 * l2 - d * d).sqrt() * 0.5;
    let i1 = 1.0 / l1.sqrt();
    let i2 = 1.0 / l2.sqrt();
    let nx = i2 * e2z * i1 * e1y - i2 * e2y * i1 * e1z;
    let ny = i2 * e2x * i1 * e1z - i2 * e2z * i1 * e1x;
    let nz = i2 * e2y * i1 * e1x - i2 * e2x * i1 * e1y;
    let len = (ny * ny + nx * nx + nz * nz).sqrt();
    if !len.is_finite() || len < f64::from(f32::EPSILON) {
        return ([0.0; 3], area);
    }
    let inv = 1.0 / len;
    ([inv * nx, inv * ny, inv * nz], area)
}

/// The edge test's triangle normal: the cross product of `b - a` and `c - a`,
/// and whether it is not degenerate (its squared length relative to the
/// edges' is at least 1e-12).
#[allow(
    clippy::neg_cmp_op_on_partial_ord,
    reason = "a NaN ratio counts as degenerate"
)]
fn edge_normal(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> ([f64; 3], bool) {
    let [ax, ay, az] = a.map(f64::from);
    let [bx, by, bz] = b.map(f64::from);
    let [cx, cy, cz] = c.map(f64::from);
    let (e1x, e1y, e1z) = (bx - ax, by - ay, bz - az);
    let (e2x, e2y, e2z) = (cx - ax, cy - ay, cz - az);
    let nx = e2z * e1y - e1z * e2y;
    let ny = e2x * e1z - e1x * e2z;
    let nz = e1x * e2y - e2x * e1y;
    let ratio = (ny * ny + nx * nx + nz * nz)
        / ((e1x * e1x + e1y * e1y + e1z * e1z) * (e2x * e2x + e2y * e2y + e2z * e2z));
    ([nx, ny, nz], !(ratio < 1e-12))
}

/// `n` multiplied by `scale` (when given) in double precision, narrowed to `f32`.
fn scaled(n: [f32; 3], scale: Option<f64>) -> [f32; 3] {
    match scale {
        Some(s) => n.map(|c| (f64::from(c) * s) as f32),
        None => n,
    }
}

/// `v` normalised (zero when no longer than 1e-12, or not a number), narrowed
/// to `f32`.
#[allow(
    clippy::neg_cmp_op_on_partial_ord,
    reason = "a NaN length gives the zero vector"
)]
fn normalised_f32(v: [f64; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if !(len > 1e-12) {
        return [0.0; 3];
    }
    let inv = 1.0 / len;
    [
        (inv * v[0]) as f32,
        (inv * v[1]) as f32,
        (inv * v[2]) as f32,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    /// §9.3: three views of the same node data; normals are per node.
    #[test]
    fn triangle_mesh_views() {
        let mut mesh = TriangleMesh::new();
        let a = mesh.add_node([1.0, 2.0, 3.0]);
        let b = mesh.add_node([4.0, 5.0, 6.0]);
        let c = mesh.add_node([7.0, 8.0, 9.0]);
        mesh.add_triangle(a, b, c);
        mesh.set_node_normal(0, [0.0, 0.0, 1.0]);
        assert_eq!(mesh.node_count(), 3);
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(mesh.node_coordinates_as_double()[0], [1.0, 2.0, 3.0]);
        assert_eq!(
            mesh.node_coordinates_as_float(),
            &[[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]][..]
        );
        // Normals are per node: node 0 set, the rest default to zero.
        assert_eq!(
            mesh.normal_vectors_as_float(),
            &[[0.0, 0.0, 1.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]][..]
        );
        assert_eq!(mesh.node_indices(), &[0, 1, 2]);
    }

    /// §9.3: triangleCount truncates a trailing partial triple.
    #[test]
    fn triangle_count_truncates() {
        let mut mesh = TriangleMesh::new();
        for i in 0..3 {
            mesh.add_node([i as f32, 0.0, 0.0]);
        }
        mesh.add_triangle(0, 1, 2);
        mesh.node_indices.extend_from_slice(&[0, 1]);
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(mesh.node_indices().len(), 5);
    }

    /// §7.1 item 3: unreferenced nodes dropped, original relative order kept,
    /// indices renumbered.
    #[test]
    fn compacted_drops_unreferenced_nodes() {
        let mut mesh = TriangleMesh::new();
        let a = mesh.add_node([0.0, 0.0, 0.0]);
        mesh.add_node([9.0, 9.0, 9.0]); // unreferenced
        let b = mesh.add_node([1.0, 0.0, 0.0]);
        let c = mesh.add_node([0.0, 1.0, 0.0]);
        mesh.add_triangle(a, b, c);
        let compact = mesh.compacted();
        assert_eq!(compact.node_count(), 3);
        assert_eq!(compact.node_indices(), &[0, 1, 2]);
        assert_eq!(compact.node_coordinates_as_double()[1], [1.0, 0.0, 0.0]);
    }

    /// §9.4 parity quirk: bestMesh returns the LAST entry; empty list is code 2.
    #[test]
    fn best_mesh_is_last_entry() {
        let mut list = TriangleMeshList::new();
        let err = list.best_mesh().expect_err("empty list");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);

        let mut first = TriangleMesh::new();
        first.set_surface_tolerance(1.0);
        let mut second = TriangleMesh::new();
        second.set_surface_tolerance(99.0);
        list.add(first);
        list.add(second);
        let best = list.best_mesh().expect("non-empty");
        assert_eq!(best.surface_tolerance(), Some(99.0)); // no tolerance compare
    }

    /// §9.5: polygonCount counts only faces with more than four sides.
    #[test]
    fn polygon_mesh_counts() {
        let mut mesh = PolygonMesh::new();
        for i in 0..8 {
            mesh.add_node([i as f32, 0.0, 0.0]);
        }
        mesh.add_face(PolygonFace::Triangle([0, 1, 2]));
        mesh.add_face(PolygonFace::Quad([3, 4, 5, 6]));
        mesh.add_face(PolygonFace::Ngon(vec![0, 1, 2, 3, 4, 5, 6, 7]));
        // triangleCount counts the triangles of triangleNodeIndices (1 + 2 + 6), as the
        // reference reports for imported quads and n-gons.
        assert_eq!(mesh.triangle_count(), 9);
        assert_eq!(mesh.quad_count(), 1);
        assert_eq!(mesh.polygon_count(), 1);
        // Every face as triangles: the quad as two, the octagon as a fan of six.
        assert_eq!(
            mesh.triangle_node_indices(),
            &[
                0, 1, 2, 3, 4, 5, 3, 5, 6, 0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5, 0, 5, 6, 0, 6, 7
            ]
        );
        assert_eq!(mesh.quad_node_indices(), &[3, 4, 5, 6]);
        assert_eq!(mesh.node_count_per_polygon(), &[8]);
        assert_eq!(mesh.polygon_node_indices().len(), 8);
    }

    /// §9.5: compareWith rejects a null other mesh with code 3.
    #[test]
    fn compare_with_null_other_is_code_3() {
        let mesh = PolygonMesh::new();
        let err = mesh.compare_with(None, None, None).expect_err("null other");
        assert_eq!(err.code(), cw_geom::ErrorCode::BadApiCallError);
    }

    /// Builds the unit reference triangle (0,0,0), (10,0,0), (0,10,0) with
    /// normal +z, and a query mesh with one node above and one below.
    fn compare_fixtures() -> (PolygonMesh, PolygonMesh) {
        let mut other = PolygonMesh::new();
        other.add_node([0.0, 0.0, 0.0]);
        other.add_node([10.0, 0.0, 0.0]);
        other.add_node([0.0, 10.0, 0.0]);
        other.add_face(PolygonFace::Triangle([0, 1, 2]));
        let mut mesh = PolygonMesh::new();
        mesh.add_node([0.0, 0.0, 5.0]);
        mesh.add_node([0.0, 0.0, -3.0]);
        (mesh, other)
    }

    /// §9.5: signed distance to the nearest point — positive above the
    /// triangle's normal side, negative below; the closest point is the v0
    /// corner for both queries.
    #[test]
    fn compare_with_signed_distance() {
        let (mesh, other) = compare_fixtures();
        let out = mesh
            .compare_with(Some(&other), None, None)
            .expect("compare");
        assert_eq!(out, vec![5.0, -3.0]);
    }

    /// §9.5: the other mesh's transform moves its surface: the plane is now
    /// z=10, so both queries are on the negative side.
    #[test]
    fn compare_with_applies_other_transform() {
        let (mesh, other) = compare_fixtures();
        let t = cw_math::Matrix4::from_translation(cw_math::Vector3::new(0.0, 0.0, 10.0));
        let out = mesh
            .compare_with(Some(&other), None, Some(&t))
            .expect("compare");
        assert_eq!(out, vec![-5.0, -13.0]);
    }

    /// §9.5: the normal comes from the face winding — reversing the face
    /// flips both signs (the distances themselves are unchanged).
    #[test]
    fn compare_with_winding_flips_sign() {
        let (mesh, _) = compare_fixtures();
        let mut flipped = PolygonMesh::new();
        flipped.add_node([0.0, 0.0, 0.0]);
        flipped.add_node([10.0, 0.0, 0.0]);
        flipped.add_node([0.0, 10.0, 0.0]);
        flipped.add_face(PolygonFace::Triangle([0, 2, 1]));
        let out = mesh
            .compare_with(Some(&flipped), None, None)
            .expect("compare");
        assert_eq!(out, vec![-5.0, 3.0]);
    }

    /// §9.5: quads and n-gons do not contribute surface records; a mesh
    /// without triangle faces fails with code 2.
    #[test]
    fn compare_with_no_triangles_is_code_2() {
        let mesh = PolygonMesh::new();
        let mut quad_only = PolygonMesh::new();
        quad_only.add_node([0.0, 0.0, 0.0]);
        quad_only.add_node([1.0, 0.0, 0.0]);
        quad_only.add_node([1.0, 1.0, 0.0]);
        quad_only.add_node([0.0, 1.0, 0.0]);
        quad_only.add_face(PolygonFace::Quad([0, 1, 2, 3]));
        for other in [&quad_only, &PolygonMesh::new()] {
            let err = mesh
                .compare_with(Some(other), None, None)
                .expect_err("no triangles");
            assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
        }
    }

    /// §9.5: a NaN query yields no finite candidate distance, so the entry
    /// is 0.0; other queries are unaffected.
    #[test]
    fn compare_with_nan_query_is_zero() {
        let (_, other) = compare_fixtures();
        let mut mesh = PolygonMesh::new();
        mesh.add_node([f32::NAN, 0.0, 0.0]);
        mesh.add_node([0.0, 0.0, 5.0]);
        let out = mesh
            .compare_with(Some(&other), None, None)
            .expect("compare");
        assert_eq!(out[0], 0.0);
        assert_eq!(out[1], 5.0);
    }

    /// §9.5: a collinear (zero-area) face keeps its zero normal and takes
    /// the degenerate path: distance to v0, unsigned when the sign dot is 0.
    #[test]
    fn compare_with_degenerate_triangle() {
        let mut other = PolygonMesh::new();
        other.add_node([0.0, 0.0, 0.0]);
        other.add_node([5.0, 0.0, 0.0]);
        other.add_node([10.0, 0.0, 0.0]);
        other.add_face(PolygonFace::Triangle([0, 1, 2]));
        let mut mesh = PolygonMesh::new();
        mesh.add_node([0.0, 0.0, 3.0]);
        let out = mesh
            .compare_with(Some(&other), None, None)
            .expect("compare");
        assert_eq!(out, vec![3.0]);
    }

    /// §9.5: convexHull fails (false) with no vertices.
    #[test]
    fn convex_hull_no_vertices() {
        let mesh = PolygonMesh::new();
        let err = mesh.convex_hull(None).expect_err("no vertices");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }
}
