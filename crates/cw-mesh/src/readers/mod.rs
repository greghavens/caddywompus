//! The §7.1 import readers: STL (§7.1 step 7), OBJ (§7.1 step 6) and 3MF
//! (§7.1 step 8), and the [`add_mesh_file`] dispatch they hang off.
//!
//! The unit scaling settled by §7.1: STL and OBJ are unitless files whose
//! coordinates the `units` argument scales into cm (cm ×1, mm ×0.1, m ×100,
//! in ×2.54, ft ×30.48 — the request receives the millimetres-per-unit factor
//! and converts to the document unit); a 3MF that declares its own units
//! **ignores** `units` and uses the Lib3MF unit table (step 8). The settled
//! native scaling chain is recorded in the registry (cw-mesh r1 fix
//! relocation B6-B7).

use std::fs;

use crate::MeshError;
use crate::body::MeshBody;

pub mod obj;
pub mod stl;
pub mod tmf;

/// The import format, decided by the file extension only (§7.1 step 2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ImportFormat {
    /// `.stl` — always exactly one body (§7.1 step 4).
    Stl,
    /// `.obj` — a multi-object OBJ can produce several bodies.
    Obj,
    /// `.3mf` — zip + XML; the file's own units win (§7.1 step 8).
    Tmf,
}

/// Reads and parses one mesh file (§7.1 steps 4-8).
///
/// `mm_per_unit` is the millimetres-per-file-unit factor the import request
/// receives (§7.1 step 3: cm 10, mm 1, m 1000, in 25.4, foot 304.8, any other
/// integer 1). The bodies' coordinates come out in the document unit (cm):
/// file coordinates are multiplied by `mm_per_unit / 10`.
///
/// # Errors
/// Code 2 (`InternalValidationError`) for any import failure: an unreadable
/// file, an unrecognised STL (§7.1 step 7: "a file that passes neither test is
/// not recognised"), or any parser failure. The settled error **texts** are not
/// recorded (UNCERTAIN-01); the texts here are this crate's own. The settled
/// native dispatch chain is recorded in the registry (cw-mesh r1 fix
/// relocation B7).
pub fn add_mesh_file(
    filename: &str,
    format: ImportFormat,
    mm_per_unit: f64,
) -> Result<Vec<MeshBody>, MeshError> {
    let bytes = fs::read(filename)
        .map_err(|e| MeshError::internal(format!("cannot read mesh file `{filename}`: {e}")))?;
    // cm per file unit: the request receives mm per unit and the document unit
    // is cm (§7.1 table: cm ×1, mm ×0.1, m ×100, in ×2.54, ft ×30.48).
    let cm_per_unit = mm_per_unit / 10.0;
    match format {
        // STL always produces exactly one body.
        ImportFormat::Stl => stl::read(&bytes, cm_per_unit),
        // A multi-object OBJ can produce several bodies.
        ImportFormat::Obj => obj::read(&bytes, cm_per_unit),
        // 3MF declares its own units: the `units` argument is not used.
        ImportFormat::Tmf => tmf::read(&bytes),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    /// §7.1 step 7: a recognised text STL produces exactly one body; the unit
    /// factor scales the coordinates into cm.
    #[test]
    fn stl_one_body_scaled() {
        let dir = std::env::temp_dir().join("cw_mesh_test_stl_one");
        fs::create_dir_all(&dir).expect("dir");
        let path = dir.join("one.stl");
        let mut f = fs::File::create(&path).expect("create");
        f.write_all(
            b"solid cube\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid cube\n",
        )
        .expect("write");
        drop(f);
        // units = Centimeter → mm per unit 10 → cm per unit 1.
        let bodies =
            add_mesh_file(path.to_str().expect("utf8"), ImportFormat::Stl, 10.0).expect("import");
        assert_eq!(bodies.len(), 1);
        let nodes = bodies[0].mesh().node_coordinates_as_double();
        assert_eq!(nodes.len(), 3);
        assert_eq!(nodes[1], [1.0, 0.0, 0.0]);
        fs::remove_dir_all(&dir).ok();
    }

    /// §7.1 step 7: a file that passes neither the text nor the binary test is
    /// not recognised — import failure (code 2).
    #[test]
    fn stl_unrecognised_is_code_2() {
        let dir = std::env::temp_dir().join("cw_mesh_test_stl_bad");
        fs::create_dir_all(&dir).expect("dir");
        let path = dir.join("bad.stl");
        fs::write(&path, b"not an stl at all").expect("write");
        let err = add_mesh_file(path.to_str().expect("utf8"), ImportFormat::Stl, 10.0)
            .expect_err("not recognised");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
        fs::remove_dir_all(&dir).ok();
    }

    /// An unreadable file is an import failure (code 2), not a validation error.
    #[test]
    fn missing_file_is_code_2() {
        let err =
            add_mesh_file("does-not-exist.stl", ImportFormat::Stl, 10.0).expect_err("missing");
        assert_eq!(err.code(), cw_geom::ErrorCode::InternalValidationError);
    }
}
