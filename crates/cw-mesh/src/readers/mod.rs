//! The §7.1 import readers: STL (§7.1 step 7), OBJ (§7.1 step 6) and 3MF
//! (§7.1 step 8), and [`add_mesh_file`], which picks the reader by format.
//!
//! The unit scaling settled by §7.1: STL and OBJ are unitless files whose
//! coordinates the `units` argument scales into cm (cm ×1, mm ×0.1, m ×100,
//! in ×2.54, ft ×30.48); a 3MF that declares its own units
//! **ignores** `units` and uses the file's own unit table (step 8). The 0.1
//! leg of the STL/OBJ scale is the f32 constant widened to f64
//! ([`CM_PER_MM`]), matching the product's import transform at 32-bit
//! precision.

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

/// The mm→cm leg of the STL/OBJ import scale, at 32-bit precision: the
/// product's kernel builds the import transform from the f32 constant 0.1
/// widened to f64 (0.10000000149011612), not the exact f64 0.1, and composes
/// it with the request's millimetres-per-file-unit factor (about the origin,
/// so the composition is a pure scale). File coordinates therefore come out
/// in the document unit (cm) at this precision — not at exact `mm_per_unit / 10`.
const CM_PER_MM: f64 = 0.1f32 as f64;

/// Reads and parses one mesh file (§7.1 steps 4-8).
///
/// `mm_per_unit` is the millimetres-per-file-unit factor (§7.1 step 3: cm 10,
/// mm 1, m 1000, in 25.4, foot 304.8, any other integer 1). The bodies'
/// coordinates come out in the document unit (cm): file coordinates are
/// multiplied by [`CM_PER_MM`] × `mm_per_unit` — the product composes the
/// request's mm factor with its fixed 32-bit-precision 0.1 mm→cm transform.
///
/// # Errors
/// Code 2 (`InternalValidationError`) for any import failure: an unreadable
/// file, an unrecognised STL (§7.1 step 7: "a file that passes neither test is
/// not recognised"), or any parser failure. The settled error **texts** are not
/// recorded (UNCERTAIN.md item 1); the texts here are this crate's own.
pub fn add_mesh_file(
    filename: &str,
    format: ImportFormat,
    mm_per_unit: f64,
) -> Result<Vec<MeshBody>, MeshError> {
    let bytes = fs::read(filename)
        .map_err(|e| MeshError::internal(format!("cannot read mesh file `{filename}`: {e}")))?;
    // cm per file unit: the kernel composes the request's mm-per-unit factor
    // with its fixed 0.1 mm→cm transform (§7.1 table: cm ×1, mm ×0.1,
    // m ×100, in ×2.54, ft ×30.48); the 0.1 leg is f32-precision.
    let cm_per_unit = CM_PER_MM * mm_per_unit;
    match format {
        // STL always produces exactly one body.
        ImportFormat::Stl => stl::read(&bytes, cm_per_unit),
        // A multi-object OBJ can produce several bodies.
        ImportFormat::Obj => {
            // A file without groups gives one body named after the file, extension
            // included.
            let name = filename.rsplit(['/', '\\']).next().unwrap_or(filename);
            obj::read(&bytes, name, cm_per_unit)
        }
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

    /// The 0.1 mm→cm leg is the f32 constant widened to f64, not the exact
    /// f64 0.1: a millimetre file's `0.50000006` vertex (f32) lands one f32
    /// ulp above the exact-0.1 result — the product's composed-transform value.
    #[test]
    fn cm_scale_is_f32_precision() {
        let dir = std::env::temp_dir().join("cw_mesh_test_stl_f32_scale");
        fs::create_dir_all(&dir).expect("dir");
        let path = dir.join("f32scale.stl");
        let mut f = fs::File::create(&path).expect("create");
        f.write_all(
            b"solid\nfacet normal 0 0 1\nouter loop\nvertex 0.50000006 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid\n",
        )
        .expect("write");
        drop(f);
        // units = Millimeter → mm per unit 1 → cm per unit 0.10000000149011612.
        let bodies =
            add_mesh_file(path.to_str().expect("utf8"), ImportFormat::Stl, 1.0).expect("import");
        let nodes = bodies[0].mesh().node_coordinates_as_double();
        // f32(0.50000006 × 0.10000000149011612); an exact f64 0.1 would store
        // 0.05000000447034836 instead.
        assert_eq!(nodes[0], [0.05000000819563866, 0.0, 0.0]);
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
