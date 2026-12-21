//! The tessellation data model (§9): `TriangleMesh`, `TriangleMeshList`,
//! `PolygonMesh`, `TextureImage` and the `TriangleMeshCalculator`.
//!
//! Coordinates are `f32` (the native storage width, §7.1 `addByTriangleMeshData`:
//! "coordinates are narrowed to `f32`"). The mesh types are index-based: a
//! `TriangleMesh` is a node list plus a flat index list; triangles are groups of
//! three indices.

use cw_math::{BoundingBox3, Point3};

/// A triangle mesh: nodes plus a flat triangle-index list (§9).
///
/// Index counts are **not** checked for multiple-of-three by the import path
/// (§7.1 `addByTriangleMeshData`: "index count NOT checked for multiple-of-3");
/// [`TriangleMesh::triangle_count`] truncates a trailing partial group.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TriangleMesh {
    nodes: Vec<[f32; 3]>,
    indices: Vec<u32>,
    normals: Vec<[f32; 3]>,
    normals_enabled: bool,
}

impl TriangleMesh {
    /// An empty mesh.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The node positions, in node order.
    #[must_use]
    pub fn nodes(&self) -> &[[f32; 3]] {
        &self.nodes
    }

    /// The node count.
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// The flat index list (three entries per triangle, except the possible
    /// trailing partial group — see [`triangle_count`](Self::triangle_count)).
    #[must_use]
    pub fn indices(&self) -> &[u32] {
        &self.indices
    }

    /// The triangle count: `ceil(index_count / 3)` — a trailing partial group is
    /// truncated, never completed (§7.1).
    #[must_use]
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// Whether per-triangle normals are stored.
    #[must_use]
    pub fn has_normals(&self) -> bool {
        self.normals_enabled
    }

    /// The per-triangle normals, if any.
    #[must_use]
    pub fn normals(&self) -> Option<&[[f32; 3]]> {
        self.normals_enabled.then_some(&self.normals).filter(|n| !n.is_empty())
    }

    /// Adds a node; returns its index.
    pub fn add_node(&mut self, position: [f32; 3]) -> u32 {
        let index = self.nodes.len() as u32;
        self.nodes.push(position);
        index
    }

    /// Appends one triangle (three node indices) and its normal.
    ///
    /// The index values are stored verbatim: out-of-range indices are not rejected
    /// here (the §7.1 narrowing/reindexing happens on the import path, and the
    /// native layer does not validate either).
    pub fn add_triangle(&mut self, a: u32, b: u32, c: u32, normal: Option<[f32; 3]>) -> &Self {
        self.indices.extend_from_slice(&[a, b, c]);
        if let Some(n) = normal {
            self.normals.push(n);
            self.normals_enabled = true;
        }
        self
    }

    /// The nodes that appear in at least one triangle, renumbered compactly
    /// (§7.1 `addByTriangleMeshData`: "unreferenced nodes dropped, renumbered").
    ///
    /// Out-of-range indices are dropped from the output (the native layer does not
    /// validate them; the reindexing simply skips them).
    #[must_use]
    pub fn compacted(&self) -> TriangleMesh {
        let mut map = vec![u32::MAX; self.nodes.len()];
        let mut out_nodes = Vec::new();
        let mut out_indices = Vec::new();
        for &index in &self.indices {
            let slot = usize::try_from(index).ok();
            let new = match slot {
                Some(i) if i < map.len() => {
                    if map[i] == u32::MAX {
                        map[i] = out_nodes.len() as u32;
                        out_nodes.push(self.nodes[i]);
                    }
                    map[i]
                }
                _ => u32::MAX, // dropped
            };
            if new != u32::MAX {
                out_indices.push(new);
            }
        }
        TriangleMesh {
            nodes: out_nodes,
            indices: out_indices,
            normals: Vec::new(),
            normals_enabled: false,
        }
    }

    /// The bounding box of the nodes, or `None` when the mesh has no nodes.
    #[must_use]
    pub fn bounding_box(&self) -> Option<BoundingBox3> {
        let mut box_ = BoundingBox3::EMPTY;
        for node in &self.nodes {
            box_.expand(Point3::new(
                f64::from(node[0]),
                f64::from(node[1]),
                f64::from(node[2]),
            ));
        }
        (!self.nodes.is_empty()).then_some(box_)
    }
}

/// The list of meshes a `MeshBody` owns (§3.1: a body's `meshBodies` entries).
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

    /// The mesh count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.meshes.len()
    }

    /// The mesh at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&TriangleMesh> {
        self.meshes.get(index)
    }

    /// Appends a mesh.
    pub fn add(&mut self, mesh: TriangleMesh) -> &Self {
        self.meshes.push(mesh);
        self
    }

    /// Removes and returns the mesh at `index`, or `None`.
    pub fn remove(&mut self, index: usize) -> Option<TriangleMesh> {
        if index < self.meshes.len() {
            Some(self.meshes.remove(index))
        } else {
            None
        }
    }

    /// The mesh that best fits the target deviation (§9.1 `bestMesh`).
    ///
    /// **Parity quirk**: the native `TriangleMeshList.bestMesh` returns the **last
    /// entry** without comparing tolerances (§9.1: "returns LAST entry (no
    /// tolerance compare)"). Registered in UNCERTAIN.md.
    #[must_use]
    pub fn best_mesh(&self) -> Option<&TriangleMesh> {
        self.meshes.last()
    }
}

/// A polygon mesh: mixed triangle/quad/ngon faces (§9.3).
///
/// The §9.3 record is sparse (the register does not pin the native layout); the
/// face list stores each face's node indices and a face-type tag. See UNCERTAIN.md.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PolygonMesh {
    nodes: Vec<[f32; 3]>,
    faces: Vec<PolygonFace>,
}

/// One face of a [`PolygonMesh`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PolygonFace {
    /// A triangle: three node indices.
    Triangle([u32; 3]),
    /// A quad: four node indices.
    Quad([u32; 4]),
    /// An n-gon: any number of node indices (≥ 3).
    Ngon(Vec<u32>),
}

impl PolygonMesh {
    /// An empty polygon mesh.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The node count.
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// The face count.
    #[must_use]
    pub fn face_count(&self) -> usize {
        self.faces.len()
    }

    /// The face at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&PolygonFace> {
        self.faces.get(index)
    }

    /// Appends a face.
    pub fn add_face(&mut self, face: PolygonFace) -> &Self {
        self.faces.push(face);
        self
    }
}

/// A texture image reference (§9.4).
///
/// **Hidden**: `TextureImage` is not exposed through the settled API surface
/// (§9.4: "hidden"); the type exists so the mesh feature inputs can name it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TextureImage {
    name: String,
}

impl TextureImage {
    /// A texture image with the given name.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self { name: name.into() }
    }

    /// The texture name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
}

/// The tessellation calculator (§9.2 `TriangleMeshCalculator`).
///
/// `setQuality(level)` derives the surface tolerance as
/// `surfaceTolerance = bboxDiag / 2^L` with `L` restricted to **8..=15** (§9.2).
/// The `maxSideLength` and `maxAspectRatio` setters **share one storage slot**
/// (§9.2 parity quirk): writing one overwrites the other. Registered in
/// UNCERTAIN.md.
#[derive(Clone, Debug, Default)]
pub struct TriangleMeshCalculator {
    quality_level: Option<i32>,
    shared_slot: Option<f64>,
}

impl TriangleMeshCalculator {
    /// A calculator with default settings.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets the quality level (§9.2): accepted only for 8..=15; other values are
    /// refused (code 3) and the previous setting is kept.
    ///
    /// # Errors
    /// A validation failure (code 3) when `level` is outside 8..=15.
    pub fn set_quality(&mut self, level: i32) -> Result<(), crate::MeshError> {
        if (8..=15).contains(&level) {
            self.quality_level = Some(level);
            Ok(())
        } else {
            Err(crate::MeshError::validation("qualityLevel"))
        }
    }

    /// The current quality level, or `None` when unset.
    #[must_use]
    pub fn quality_level(&self) -> Option<i32> {
        self.quality_level
    }

    /// The surface tolerance for a bounding-box diagonal, or `None` when the
    /// quality level is unset (§9.2: `bboxDiag / 2^L`).
    #[must_use]
    pub fn surface_tolerance(&self, bbox_diagonal: f64) -> Option<f64> {
        let level = self.quality_level?;
        Some(bbox_diagonal / (1i64 << level) as f64)
    }

    /// Sets the shared `maxSideLength` / `maxAspectRatio` slot (§9.2).
    ///
    /// **Parity quirk**: both setters write the same storage; reading either
    /// returns the last write.
    pub fn set_max_side_length(&mut self, value: f64) {
        self.shared_slot = Some(value);
    }

    /// Sets the shared `maxSideLength` / `maxAspectRatio` slot (§9.2).
    pub fn set_max_aspect_ratio(&mut self, value: f64) {
        self.shared_slot = Some(value);
    }

    /// The shared slot value, or `None` when unset.
    #[must_use]
    pub fn shared_slot(&self) -> Option<f64> {
        self.shared_slot
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn triangle_count_truncates_partial_group() {
        let mut mesh = TriangleMesh::new();
        mesh.add_node([0.0, 0.0, 0.0]);
        mesh.add_node([1.0, 0.0, 0.0]);
        mesh.add_node([0.0, 1.0, 0.0]);
        mesh.add_triangle(0, 1, 2, None);
        assert_eq!(mesh.triangle_count(), 1);
        // A partial trailing group is truncated, not completed.
        mesh.indices.extend_from_slice(&[0, 1]);
        assert_eq!(mesh.triangle_count(), 1);
    }

    /// §7.1 `addByTriangleMeshData`: unreferenced nodes dropped, renumbered.
    #[test]
    fn compacted_drops_unreferenced_nodes() {
        let mut mesh = TriangleMesh::new();
        let a = mesh.add_node([0.0, 0.0, 0.0]);
        let unused = mesh.add_node([9.0, 9.0, 9.0]);
        let b = mesh.add_node([1.0, 0.0, 0.0]);
        let c = mesh.add_node([0.0, 1.0, 0.0]);
        mesh.add_triangle(a, b, c, None);
        let compact = mesh.compacted();
        assert_eq!(compact.node_count(), 3);
        assert_eq!(compact.indices(), &[0, 1, 2]);
        let _ = unused;
    }

    /// §9.2: quality level restricted to 8..=15.
    #[test]
    fn quality_level_range() {
        let mut calc = TriangleMeshCalculator::new();
        assert!(calc.set_quality(8).is_ok());
        assert!(calc.set_quality(15).is_ok());
        assert!(calc.set_quality(7).is_err());
        assert!(calc.set_quality(16).is_err());
        assert_eq!(calc.quality_level(), Some(15));
        // surfaceTolerance = bboxDiag / 2^L
        let tol = calc.surface_tolerance(256.0).expect("level set");
        assert!((tol - 256.0 / 32768.0).abs() < 1e-12);
    }

    /// §9.2 parity quirk: maxSideLength and maxAspectRatio share one slot.
    #[test]
    fn shared_slot_quirk() {
        let mut calc = TriangleMeshCalculator::new();
        calc.set_max_side_length(1.5);
        assert_eq!(calc.shared_slot(), Some(1.5));
        calc.set_max_aspect_ratio(7.0);
        assert_eq!(calc.shared_slot(), Some(7.0));
    }

    /// §9.1 parity quirk: bestMesh returns the LAST entry.
    #[test]
    fn best_mesh_returns_last() {
        let mut list = TriangleMeshList::new();
        list.add(TriangleMesh::new());
        list.add(TriangleMesh::new());
        let last = list.best_mesh().expect("non-empty");
        assert!(std::ptr::eq(last, list.item(list.count() - 1).expect("item")));
    }
}
