//! The mesh body model (§3.1) and the `MeshBodies` collection (§3.3) with the
//! settled §7.1 `add` / `addByTriangleMeshData` behaviors.
//!
//! A `MeshBody` owns a name, an optional B-Rep body (after conversion) and its
//! `TriangleMeshList`. `MeshBodies` is the timeline-agnostic collection the
//! import request fills; the import call itself is [`add_mesh_file`]
//! (crate::readers), which produces bodies and registers them here.

use crate::enums::{MeshUnits, valid_raw};
use crate::error::MeshError;
use crate::mesh_data::TriangleMeshList;
use crate::readers::{ImportFormat, add_mesh_file};

/// A mesh body (§3.1).
///
/// The settled §3.1 record is sparse: a name, the meshes it owns, and an optional
/// converted B-Rep body. The B-Rep body is `Option` because a body is created
/// without one and only gains one through the §8 convert feature.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshBody {
    name: String,
    meshes: TriangleMeshList,
    brep_body: Option<cw_brep::BRepBody>,
}

impl MeshBody {
    /// A body with the given name.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }

    /// The body name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Sets the body name.
    pub fn set_name(&mut self, value: impl Into<String>) -> &Self {
        self.name = value.into();
        self
    }

    /// The mesh list of the body.
    #[must_use]
    pub fn meshes(&self) -> &TriangleMeshList {
        &self.meshes
    }

    /// The mesh list of the body (mutable).
    pub fn meshes_mut(&mut self) -> &mut TriangleMeshList {
        &mut self.meshes
    }

    /// The converted B-Rep body, if any.
    #[must_use]
    pub fn brep_body(&self) -> Option<&cw_brep::BRepBody> {
        self.brep_body.as_ref()
    }

    /// Replaces the converted B-Rep body.
    pub fn set_brep_body(&mut self, body: cw_brep::BRepBody) -> &Self {
        self.brep_body = Some(body);
        self
    }
}

/// The list of mesh bodies in a document (§3.1 `MeshBodyList`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshBodyList {
    bodies: Vec<MeshBody>,
}

impl MeshBodyList {
    /// An empty list.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The body count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.bodies.len()
    }

    /// The body at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshBody> {
        self.bodies.get(index)
    }

    /// The body at `index`, mutably, or `None`.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshBody> {
        self.bodies.get_mut(index)
    }

    /// Appends a body.
    pub fn add(&mut self, body: MeshBody) -> &Self {
        self.bodies.push(body);
        self
    }

    /// Removes and returns the body at `index`, or `None`.
    pub fn remove(&mut self, index: usize) -> Option<MeshBody> {
        if index < self.bodies.len() {
            Some(self.bodies.remove(index))
        } else {
            None
        }
    }
}

/// The mesh body collection with the §7.1 import methods (§3.3).
///
/// [`MeshBodies::add`] reproduces the settled §7.1 `add` behavior (steps 1-8,
/// including the extension-only format detection and the unit factor table);
/// [`MeshBodies::add_by_triangle_mesh_data`] reproduces `addByTriangleMeshData`
/// (empty coordinate list → null pointer; empty index list → code 2; normals
/// ignored after validation; unreferenced nodes dropped and renumbered;
/// coordinates narrowed to `f32` and interpreted as cm).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshBodies {
    list: MeshBodyList,
    /// The `units` argument the last [`MeshBodies::add`] was called with (§7.1
    /// step 3). Kept for parity: the native layer passes the raw ordinal to the
    /// import request, where any other integer means millimetres.
    last_units: Option<i32>,
}

impl MeshBodies {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The body count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.list.count()
    }

    /// The body at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshBody> {
        self.list.item(index)
    }

    /// Appends a body.
    pub fn add_body(&mut self, body: MeshBody) -> &Self {
        self.list.add(body);
        self
    }

    /// Imports a mesh file (§7.1 `add`).
    ///
    /// The settled behavior, in order:
    ///
    /// 1. a null filename fails with code 3;
    /// 2. the format is decided by the **extension only**, lower-cased, exactly
    ///    `.obj` / `.stl` / `.3mf` (four characters including the dot) — anything
    ///    else fails with code 3 **before the file is opened** (no content
    ///    sniffing);
    /// 3. the `units` ordinal becomes a millimetres-per-file-unit factor
    ///    (cm 10, mm 1, m 1000, in 25.4, ft 304.8); **any other integer is
    ///    treated as millimetres (factor 1), not rejected**;
    /// 4. STL always produces exactly one body; multi-object OBJ can produce
    ///    several; a 3MF that declares its own units ignores `units`;
    /// 5. the call creates a fresh mesh-type base feature itself; the
    ///    `baseOrFormFeature` argument is backwards-compatibility only (as-if
    ///    inside startEdit);
    /// 6. any import failure returns null.
    ///
    /// # Errors
    /// A validation failure (code 3) for a null filename or an unsupported
    /// extension; an import failure (code 2) for any reader failure.
    pub fn add(
        &mut self,
        filename: Option<&str>,
        units: i32,
    ) -> Result<Vec<MeshBody>, MeshError> {
        let filename = filename.ok_or_else(|| MeshError::validation("filename"))?;
        let format = format_from_extension(filename).ok_or_else(|| {
            MeshError::validation_message(format!(
                "unsupported mesh file extension for `{filename}`"
            ))
        })?;
        self.last_units = Some(units);
        let bodies = add_mesh_file(filename, format, MeshUnits::millimetres_per_unit_from_raw(units))?;
        for body in &bodies {
            self.list.add(body.clone());
        }
        Ok(bodies)
    }

    /// The `units` ordinal of the last [`MeshBodies::add`] call.
    #[must_use]
    pub fn last_units(&self) -> Option<i32> {
        self.last_units
    }

    /// Imports a mesh from raw data (§7.1 `addByTriangleMeshData`).
    ///
    /// The settled behavior:
    ///
    /// - an **empty coordinate list** fails with a null-pointer error (code 3);
    /// - an **empty `coordinateIndexList`** keeps no nodes and fails with code 2;
    /// - normals are **ignored after validation** (they never reach the mesh);
    /// - unreferenced nodes are **dropped and renumbered** ([`compacted`]);
    /// - coordinates are **narrowed to `f32`** and interpreted as centimetres
    ///   (the document unit, §7.1: "coordinates narrowed to f32, interpreted as
    ///   cm");
    /// - the index count is **not** checked for multiple-of-3;
    /// - non-finite coordinates are **not** checked (UNCERTAIN-77 → mmsdk).
    ///
    /// # Errors
    /// Code 3 for an empty coordinate list; code 2 for an empty index list or
    /// any other import failure.
    pub fn add_by_triangle_mesh_data(
        &mut self,
        coordinates: &[[f64; 3]],
        coordinate_index_list: &[u32],
        name: Option<&str>,
    ) -> Result<MeshBody, MeshError> {
        if coordinates.is_empty() {
            return Err(MeshError::validation("coordinateList"));
        }
        if coordinate_index_list.is_empty() {
            return Err(MeshError::internal(
                "addByTriangleMeshData: no nodes kept from an empty coordinateIndexList",
            ));
        }
        // Coordinates are narrowed to f32 (interpretation: cm → mm is the
        // document's job; the mesh layer stores what it is given).
        let mut mesh = crate::mesh_data::TriangleMesh::new();
        for coord in coordinates {
            mesh.add_node([coord[0] as f32, coord[1] as f32, coord[2] as f32]);
        }
        for &index in coordinate_index_list {
            mesh.indices.push(index);
        }
        // Normals are ignored after validation (settled §7.1).
        let mesh = mesh.compacted();
        let body = MeshBody::new(name.unwrap_or("MeshBody"));
        let mut body = body;
        body.meshes_mut().add(mesh);
        self.list.add(body.clone());
        Ok(body)
    }
}

/// The import format from the filename extension (§7.1 step 2): lower-cased,
/// exactly four characters including the dot; `None` for anything else.
fn format_from_extension(filename: &str) -> Option<ImportFormat> {
    let dot = filename.rfind('.')?;
    let ext = &filename[dot..];
    match ext.to_ascii_lowercase().as_str() {
        ".obj" => Some(ImportFormat::Obj),
        ".stl" => Some(ImportFormat::Stl),
        ".3mf" => Some(ImportFormat::Tmf),
        _ => None,
    }
}

/// The ordinal check helper re-exported for tests (§8.1 item 9 pattern).
#[cfg(test)]
pub(crate) use valid_raw as _valid_raw;

#[cfg(test)]
mod tests {
    use super::*;

    /// §7.1 step 2: extension-only detection, lower-cased, exactly four chars.
    #[test]
    fn extension_detection() {
        assert_eq!(
            format_from_extension("part.STL"),
            Some(ImportFormat::Stl)
        );
        assert_eq!(
            format_from_extension("a.b.stl"),
            Some(ImportFormat::Stl)
        );
        assert_eq!(format_from_extension("x.stl.bak"), None);
        assert_eq!(format_from_extension("x.stlx"), None);
        assert_eq!(format_from_extension("x.obj"), Some(ImportFormat::Obj));
        assert_eq!(format_from_extension("x.3mf"), Some(ImportFormat::Tmf));
        assert_eq!(format_from_extension("noext"), None);
    }

    /// §7.1: a null filename fails with code 3 before anything else.
    #[test]
    fn null_filename_is_code_3() {
        let mut bodies = MeshBodies::new();
        let err = bodies.add(None, 0).expect_err("null filename");
        assert_eq!(err.code(), cw_geom::ErrorCode::BadApiCallError);
    }

    /// §7.1 step 2: an unsupported extension fails with code 3 BEFORE opening.
    #[test]
    fn unsupported_extension_is_code_3() {
        let mut bodies = MeshBodies::new();
        let err = bodies.add(Some("does-not-exist.ply"), 0).expect_err("bad ext");
        assert_eq!(err.code(), cw_geom::ErrorCode::BadApiCallError);
        // The file was never opened: the error is the extension, not the IO.
        assert!(err.message().contains("extension"));
    }

    /// §7.1 `addByTriangleMeshData`: empty coordinate list → code 3.
    #[test]
    fn empty_coordinates_is_code_3() {
        let mut bodies = MeshBodies::new();
        let err = bodies
            .add_by_triangle_mesh_data(&[], &[0], None)
            .expect_err("empty coords");
        assert_eq!(err.code(), cw_geom::ErrorCode::BadApiCallError);
    }

    /// §7.1 `addByTriangleMeshData`: empty index list → code 2, no nodes kept.
    #[test]
    fn empty_index_list_is_code_2() {
        let mut bodies = MeshBodies::new();
        let err = bodies
            .add_by_triangle_mesh_data(&[[0.0, 0.0, 0.0]], &[], None)
            .expect_err("empty indices");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
        assert_eq!(bodies.count(), 0);
    }

    /// §7.1 `addByTriangleMeshData`: happy path — nodes narrowed, renumbered.
    #[test]
    fn triangle_mesh_data_happy_path() {
        let mut bodies = MeshBodies::new();
        let body = bodies
            .add_by_triangle_mesh_data(
                &[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [5.0, 5.0, 5.0]],
                &[0, 1, 2],
                Some("Tri"),
            )
            .expect("valid");
        assert_eq!(body.name(), "Tri");
        let mesh = body.meshes().item(0).expect("one mesh");
        assert_eq!(mesh.node_count(), 3); // the unreferenced 4th node dropped
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(bodies.count(), 1);
    }
}
