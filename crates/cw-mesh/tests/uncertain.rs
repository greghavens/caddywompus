//! Differential pins for every open question in `UNCERTAIN.md`.
//!
//! Each test asserts the behavior cw-mesh currently implements. Open questions
//! stay `#[ignore = "needs differential confirmation"]` and double as an
//! executable statement of what must be compared against Fusion (under Wine)
//! when the register rows are resolved; questions settled from decompiled
//! evidence become active regression tests (2026-12-21 wave: items 2, 3 and 4;
//! 2026-12-22: items 5, 6, 8, 9, 10, 11, 12 and 13). Run the remaining pins with
//! `cargo test -p cw-mesh -- --ignored`.

use std::path::PathBuf;

use cw_mesh::mesh_data::PolygonFace;
use cw_mesh::readers::{ImportFormat, add_mesh_file};
use cw_mesh::{
    DesignMode, GenericErrorCode, MeshBodies, MeshBody, MeshConvertAccuracyTypes,
    MeshConvertFeatures, MeshConvertMethodTypes, MeshConvertOperationTypes,
    MeshConvertResolutionTypes, MeshGenerateFaceGroupsFeatures, MeshPlaneCutFeatures,
    MeshReduceFeatures, MeshRemoveFeatures, MeshRepairFeatures, MeshRepairRebuildTypes,
    MeshShellFeatures, PlaneCutPlane, PolygonMesh, TessellateFeatures, TessellateRefinementTypes,
    TriangleMeshCalculator, ValueInput,
};

/// A single-triangle body used as the input for the §8 pins.
fn triangle_body() -> MeshBody {
    let mut body = MeshBody::new("tri");
    let mesh = body.mesh_mut();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_face(PolygonFace::Triangle([0, 1, 2]));
    body
}

/// A per-test scratch directory under the system temp dir (as in the reader
/// unit tests); each caller removes it when done.
fn scratch_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join("cw_mesh_uncertain").join(tag);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

// ---------------------------------------------------------------------------
// UNCERTAIN 1: import failure error texts are the crate's own (register 01).
// Settled 2026-12-22 from the decompiled import-add throw-sites (registry
// holds the addresses and verbatim strings): the failure codes split in two —
// code 3 for an unsupported
// extension or bad filename parameter, code 2 for content/validation/execute
// failures. The native throw-site texts are request-internal strings, not
// user-facing file-naming texts, and the binding surfaces carry no
// import-failure texts, so the crate's own texts are what is observed. The
// exact native user-facing text mapping stays a Wine getLastError differential
// target, so the pin stands ignored.
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn import_failure_error_texts_are_crate_own() {
    // A missing file: code 2, crate-own text naming the file.
    let err = add_mesh_file("missing.stl", ImportFormat::Stl, 10.0).expect_err("must fail");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    assert!(err.message().contains("missing.stl"));

    // An .stl that passes neither content test: code 2.
    let dir = scratch_dir("import_failure");
    let junk = dir.join("junk.stl");
    std::fs::write(&junk, b"not a mesh at all").unwrap();
    let err = add_mesh_file(junk.to_str().unwrap(), ImportFormat::Stl, 10.0).expect_err("fails");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 2: format detection is extension-only (register 22) — active
// regression since 2026-12-21: confirmed from the decompiled import path
// (both layers dispatch on the extension alone; no content sniffing for
// OBJ or 3MF; the STL text/binary test is the only content check).
// ---------------------------------------------------------------------------

#[test]
fn format_is_decided_by_extension_only() {
    let dir = scratch_dir("format_by_extension");
    // A real ASCII STL renamed to .obj, driven through MeshBodies::add so the
    // filename dispatch itself is under test: the extension selects the OBJ
    // reader, and STL content has no `v`/`f` statements, so the OBJ reader
    // finds no geometry (code 2).
    let misnamed = dir.join("misnamed.obj");
    let stl = "solid x\nfacet normal 0 0 1\n outer loop\n  vertex 0 0 0\n  vertex 1 0 0\n  vertex 0 1 0\n endloop\nendfacet\nendsolid x\n";
    std::fs::write(&misnamed, stl).unwrap();
    let mut bodies = MeshBodies::new();
    let err = bodies
        .add(Some(misnamed.to_str().unwrap()), 0, None)
        .expect_err("extension decides: OBJ reader fails on STL content");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);

    // An unsupported extension fails before any content is read (code 3).
    let unknown = dir.join("model.xyz");
    std::fs::write(&unknown, stl).unwrap();
    let err = bodies
        .add(Some(unknown.to_str().unwrap()), 0, None)
        .expect_err("unsupported extension");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 3/4: 3MF build items, components, and the micron quirk
// (register 83). Both settled 2026-12-21 and active regressions: item 3
// (build-item order, per-item results, transform composition) and item 4
// (the micron quirk, 100x-too-large import).
// ---------------------------------------------------------------------------

/// Builds a minimal 3MF package zip (one stored entry), as in tmf.rs tests.
fn make_3mf(model_xml: &str) -> Vec<u8> {
    fn crc32(data: &[u8]) -> u32 {
        let mut crc = 0xFFFF_FFFFu32;
        for &b in data {
            crc ^= u32::from(b);
            for _ in 0..8 {
                crc = if crc & 1 != 0 {
                    (crc >> 1) ^ 0xEDB8_8320
                } else {
                    crc >> 1
                };
            }
        }
        !crc
    }
    let name = b"3D/3dmodel.model";
    let data = model_xml.as_bytes();
    let mut out = Vec::new();
    let name_offset = out.len() as u32;
    out.extend_from_slice(&0x04034b50u32.to_le_bytes());
    out.extend_from_slice(&20u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0x2134u16.to_le_bytes());
    out.extend_from_slice(&crc32(data).to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&(name.len() as u16).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(name);
    out.extend_from_slice(data);
    let cd_offset = out.len() as u32;
    out.extend_from_slice(&0x02014b50u32.to_le_bytes());
    out.extend_from_slice(&20u16.to_le_bytes());
    out.extend_from_slice(&20u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0x2134u16.to_le_bytes());
    out.extend_from_slice(&crc32(data).to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&(name.len() as u16).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&name_offset.to_le_bytes());
    out.extend_from_slice(name);
    let cd_size = out.len() as u32 - cd_offset;
    out.extend_from_slice(&0x06054b50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}

const COMPONENT_MODEL: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="millimeter" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model" name="leaf">
      <mesh>
        <vertices><vertex x="0" y="0" z="0"/><vertex x="1" y="0" z="0"/><vertex x="0" y="1" z="0"/></vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh>
    </object>
    <object id="2" type="component" name="comp">
      <components>
        <component objectid="1" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>
        <component objectid="1" transform="1 0 0 0 1 0 0 0 1 10 0 0"/>
      </components>
    </object>
  </resources>
  <build><item objectid="2"/></build>
</model>"#;

const UNIT_MODEL: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<model unit="micron" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">
  <resources>
    <object id="1" type="model" name="unit">
      <mesh>
        <vertices><vertex x="1000" y="0" z="0"/><vertex x="0" y="0" z="0"/><vertex x="0" y="0" z="0"/></vertices>
        <triangles><triangle v1="0" v2="1" v3="2"/></triangles>
      </mesh>
    </object>
  </resources>
  <build><item objectid="1"/></build>
</model>"#;

#[test]
fn tmf_build_items_and_components_pinned() {
    // Active regression since 2026-12-21: the build-item walk order and the
    // recursive component expansion are confirmed from the decompiled loop
    // (registry C6).
    let dir = scratch_dir("tmf_components");
    // The component object expands recursively: its two references each
    // yield one body, in document order.
    let file = dir.join("components.3mf");
    std::fs::write(&file, make_3mf(COMPONENT_MODEL)).unwrap();
    let bodies = add_mesh_file(file.to_str().unwrap(), ImportFormat::Tmf, 10.0).expect("reads");
    assert_eq!(bodies.len(), 2, "component references each yield a body");

    // Build-item document order is kept: a build that references the leaf
    // first puts it first.
    let swapped = COMPONENT_MODEL.replace(
        r#"<build><item objectid="2"/></build>"#,
        r#"<build><item objectid="1"/><item objectid="2"/></build>"#,
    );
    let file = dir.join("swapped.3mf");
    std::fs::write(&file, make_3mf(&swapped)).unwrap();
    let bodies = add_mesh_file(file.to_str().unwrap(), ImportFormat::Tmf, 10.0).expect("reads");
    assert_eq!(bodies.len(), 3, "leaf first, then the two component bodies");
    assert_eq!(bodies[0].name(), "leaf");

    // A reference to a missing object fails the whole import (the native
    // walk's throw disposition — settled 2026-12-21, registry C3).
    let missing = COMPONENT_MODEL.replace(
        r#"<build><item objectid="2"/></build>"#,
        r#"<build><item objectid="99"/></build>"#,
    );
    let file = dir.join("missing.3mf");
    std::fs::write(&file, make_3mf(&missing)).unwrap();
    let err = add_mesh_file(file.to_str().unwrap(), ImportFormat::Tmf, 10.0)
        .expect_err("missing object fails the import");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    std::fs::remove_dir_all(&dir).ok();
}

#[test]
fn tmf_micron_unit_is_100x_too_large() {
    // The native unit table maps micron to x0.1 mm, so 1000 um becomes
    // 10 cm instead of 0.1 cm: the quirk is reproduced here [N]. Active
    // regression since 2026-12-21: the table is confirmed from the
    // decompiled unit-scale builder — every non-exact entry is an
    // f32-widened constant and the crate's table is bit-identical
    // (registry C2/C6).
    let dir = scratch_dir("tmf_micron");
    let file = dir.join("micron.3mf");
    std::fs::write(&file, make_3mf(UNIT_MODEL)).unwrap();
    let bodies = add_mesh_file(file.to_str().unwrap(), ImportFormat::Tmf, 10.0).expect("reads");
    let coords = bodies[0].mesh().node_coordinates_as_double();
    // 1000 um x 0.1 mm x 0.1 = 10.000000149... cm (the f32-widened constant).
    assert!(
        (coords[0][0] - 10.0).abs() < 1e-6,
        "expected the 100x quirk, got {}",
        coords[0][0]
    );
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 5: OBJ groups in file order (register 83) — active regression
// since 2026-12-22: confirmed from the decompiled OBJ producer parse+emit
// body (registry C10; one body per o/g group in file order; malformed input
// is lenient — bad faces skipped, no geometry is code 2). The unnamed-group
// default name is a recorded divergence: the crate keeps "MeshBody".
// ---------------------------------------------------------------------------

#[test]
fn obj_groups_in_file_order() {
    let dir = scratch_dir("obj_groups");
    let file = dir.join("groups.obj");
    std::fs::write(
        &file,
        "v 0 0 0\nv 1 0 0\nv 0 1 0\n\
         o first\nf 1 2 3\n\
         o second\nf 1 2 3\n",
    )
    .unwrap();
    let bodies = add_mesh_file(file.to_str().unwrap(), ImportFormat::Obj, 10.0).expect("reads");
    assert_eq!(bodies.len(), 2, "one body per o/g group");
    assert_eq!(bodies[0].name(), "first");
    assert_eq!(bodies[1].name(), "second");
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 5 (disposition alignment): a face whose normal reference is out
// of range is skipped whole while parsing continues — the settled native
// disposition (registry E1). Covers the ordinary out-of-range index and the
// minimum `i64` normal index (the bounds check must skip it, not overflow).
// Driven through MeshBodies::add: the malformed
// face alongside a valid one changes the triangle count (the pre-fix crate
// kept the malformed face; this test pins the aligned behavior).
// ---------------------------------------------------------------------------

#[test]
fn obj_out_of_range_normal_index_skips_face() {
    let dir = scratch_dir("obj_bad_normal");
    let file = dir.join("bad_normal.obj");
    std::fs::write(
        &file,
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\nvn 0 0 1\n\
         f 1/1/1 2/1/1 3/1/1\n\
         f 1/1/2 2/1/1 3/1/1\n\
         f 1/1/-9223372036854775808 2/1/1 3/1/1\n",
    )
    .unwrap();
    let mut bodies = MeshBodies::new();
    let produced = bodies
        .add(Some(file.to_str().unwrap()), 0, None)
        .expect("the valid face carries the body");
    assert_eq!(produced.len(), 1);
    // The first face is valid; the second references normal index 2, out of
    // range (one vn collected), and the third references the minimum i64
    // normal index — negating that index would overflow a checked build, so
    // the overflow-safe check skips it too. One triangle remains.
    assert_eq!(produced[0].mesh().triangle_count(), 1);
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 6: addByTriangleMeshData malformed inputs accepted (register 77)
// — active regression since 2026-12-22: confirmed from the decompiled chain
// (the converter does no multiple-of-3 or finiteness check; the triangle
// count is floor(indexCount/3), so a trailing partial triple is never read;
// coordinates pass through verbatim, non-finite included).
// ---------------------------------------------------------------------------

#[test]
fn add_by_triangle_mesh_data_accepts_malformed_inputs() {
    let mut bodies = MeshBodies::new();

    // Index count not a multiple of 3: accepted (the native code does not
    // check it; the display mesh truncates the trailing partial triple).
    let out = bodies
        .add_by_triangle_mesh_data(
            &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            &[0, 1, 2, 0],
            &[],
            &[],
        )
        .expect("non-multiple-of-3 index count accepted");
    let mesh = out.display_meshes().item(0).expect("display mesh");
    assert_eq!(mesh.triangle_count(), 1, "4 indices -> 1 whole triangle");
    assert_eq!(mesh.node_count(), 3);

    // Non-finite coordinates: accepted and stored (unchecked natively).
    let out = bodies
        .add_by_triangle_mesh_data(
            &[f64::NAN, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
            &[0, 1, 2],
            &[],
            &[],
        )
        .expect("non-finite coords accepted");
    let coords = out
        .display_meshes()
        .item(0)
        .expect("display mesh")
        .node_coordinates_as_double();
    assert!(coords[0][0].is_nan(), "NaN stored as-is");
}

// ---------------------------------------------------------------------------
// UNCERTAIN 7: calculator default tolerance unset; calculate is a gap
// (register 44). Settled 2026-12-22 from the decompiled bodies
// (registry D7): the native default is indeterminate — neither written nor
// zero-filled — and the crate's `None`
// ("never set") is the faithful encoding; `calculate` fails with code 2 on
// the no-face path, matching the native contract. The faceting kernel is
// not reproduced in this lane, so the pin stands ignored as a
// Wine-differential parity target.
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn calculator_default_tolerance_is_unset() {
    let calc = TriangleMeshCalculator::new();
    assert!(
        calc.surface_tolerance().is_none(),
        "default tolerance unset"
    );
    // The faceter is not reproduced: calculate fails with code 2 until a
    // differential result replaces the gap.
    let err = calc.calculate().expect_err("faceter not reproduced");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 8: PolygonMesh normals per node (register 46) — settled
// 2026-12-22 from the decompiled chain. The native `nodeCount` getter and
// the normal count are literally the same function (one counter), so the
// normal array length always equals `nodeCount`; storage holds exactly one
// normal per vertex (the normal-data getter emits one normal per live
// vertex id, ascending), and creases exist only in the selection tool — a
// sharp edge needing two normals forces node duplication, never a longer
// normal array. The X-layer transforms normals with the mesh.
// ---------------------------------------------------------------------------

#[test]
fn polygon_mesh_normals_are_per_node() {
    let mut mesh = PolygonMesh::new();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_face(PolygonFace::Triangle([0, 1, 2]));
    // Settled layout: the index arrays index the node array and the normal
    // array with the same value and k == nodeCount. No current path fills
    // the normal array — PolygonMesh exposes no public normal setter and
    // the readers drop per-corner normals — so it stays empty here.
    assert_eq!(mesh.normal_vectors_as_double().len(), 0);
    assert_eq!(mesh.node_count(), 3);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 9: ungrouped temp ids stored as given (register 47) — settled
// 2026-12-22 from the native mesh-comparison library (not decompiled;
// registry D11). Face-group ids are 1-based with 0 for "no group"
// (the native assignment/clear paths land in registry D11).
// The per-triangle record area is zero-initialized, so ungrouped triangles
// read 0. Internal group-id validity scans accept only
// 1 <= id <= 0x7ffffffe (signed `0 < v && v != 0x7fffffff`); the per-triangle
// getter passes values through verbatim, and the setter stores whatever it
// is given (0, negative values included).
// ---------------------------------------------------------------------------

#[test]
fn ungrouped_temp_ids_stored_as_given() {
    let mut mesh = PolygonMesh::new();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_face(PolygonFace::Triangle([0, 1, 2]));
    // No group info recorded: the crate's container stays empty until set.
    assert!(mesh.triangle_face_group_temp_ids().is_empty());
    // A native-filled array carries 0 for ungrouped triangles (group ids are
    // 1-based, 0 reserved); the container stores whatever it is given.
    mesh.set_triangle_face_group_temp_ids(vec![0, 1, 0]);
    assert_eq!(mesh.triangle_face_group_temp_ids(), [0, 1, 0]);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 10: wall thickness direction and no-hit value (register 48) —
// settled 2026-12-22 from the decompiled chain. The thickness kernel is
// local to the decompiled mesh bodies: rays fan around the flipped (inward)
// vertex normal in a 20-ray cone (rings 10/6/3/1 at polar 30°/20°/10°/0°),
// origins inset along the normal as a self-hit guard, values are unsigned
// min ray-hit distances propagated to hit faces' vertices; no-hit vertices
// keep FLT_MAX ("infinitely thick"), never 0. The API array is the
// per-vertex value vector copied verbatim; the call's 1.0 float feeds
// coloring/defect thresholds only (registry D4). The crate stores as given.
// ---------------------------------------------------------------------------

#[test]
fn wall_thickness_round_trips() {
    let mut mesh = PolygonMesh::new();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_face(PolygonFace::Triangle([0, 1, 2]));
    assert!(mesh.wall_thickness().is_empty());
    mesh.set_wall_thickness(vec![0.25, -0.5, 0.0]);
    assert_eq!(mesh.wall_thickness(), [0.25, -0.5, 0.0]);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 11: convex hull (register 49) — resolved 2026-12-22. The kernel
// is the public GeometricTools `ConvexHull3<float>` port (single-threaded —
// the thread-count argument at the call site is 0, registry A1; provenance
// established against the public upstream source — registry cw-mesh r1 fix
// relocation A1-A17). The wrapper widens each vertex f32→f64, applies the
// caller's transform, narrows back to f32, and fails with code 2 when there
// are no vertices. Degenerate hulls (dimension below 3) are discarded with
// code 2. Vertices emit in ascending sparse-id order widened to `double`;
// triangles remap through a compact old-id→new-index table.
// ---------------------------------------------------------------------------

#[test]
fn convex_hull_contract() {
    // No vertices: code 2 with both caller arrays untouched.
    let mesh = PolygonMesh::new();
    let err = mesh.convex_hull(None).expect_err("no vertices -> code 2");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);

    // Tetrahedron: 4 vertices / 4 triangles, outward winding.
    let mut mesh = PolygonMesh::new();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_node([0.0, 0.0, 1.0]);
    let (positions, triangles) = mesh.convex_hull(None).expect("tetrahedron hull");
    // Ascending sparse-id order: the four input vertices, widened to double.
    assert_eq!(
        positions,
        vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    );
    // The remap is the identity here (all four vertices are hull vertices,
    // ascending), so the kernel's triangle order passes through unchanged.
    assert_eq!(triangles, vec![1, 3, 0, 1, 0, 2, 0, 3, 2, 1, 2, 3]);
    // Outward winding: every face normal points away from the centroid.
    let centroid = [0.25, 0.25, 0.25];
    let p = |k: usize| [positions[k * 3], positions[k * 3 + 1], positions[k * 3 + 2]];
    for tri in triangles.as_chunks::<3>().0 {
        let (a, b, c) = (p(tri[0] as usize), p(tri[1] as usize), p(tri[2] as usize));
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let mid = [
            (a[0] + b[0] + c[0]) / 3.0 - centroid[0],
            (a[1] + b[1] + c[1]) / 3.0 - centroid[1],
            (a[2] + b[2] + c[2]) / 3.0 - centroid[2],
        ];
        assert!(
            n[0] * mid[0] + n[1] * mid[1] + n[2] * mid[2] > 0.0,
            "face winding points inward"
        );
    }

    // The caller transform is applied before the hull (f32→f64 widen,
    // transform, narrow back to f32): translate by (10, 0, 0).
    let t = cw_math::Matrix4::from_translation(cw_math::Vector3::new(10.0, 0.0, 0.0));
    let (positions, triangles) = mesh
        .convex_hull(Some(&t))
        .expect("translated tetrahedron hull");
    assert_eq!(
        positions,
        vec![
            10.0, 0.0, 0.0, 11.0, 0.0, 0.0, 10.0, 1.0, 0.0, 10.0, 0.0, 1.0
        ]
    );
    assert_eq!(triangles, vec![1, 3, 0, 1, 0, 2, 0, 3, 2, 1, 2, 3]);

    // Coplanar input: the degenerate hull is discarded, code 2.
    let mut mesh = PolygonMesh::new();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_node([1.0, 1.0, 0.0]);
    let err = mesh.convex_hull(None).expect_err("coplanar -> code 2");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 12: TextureImage is a placeholder (register 50) — settled
// 2026-12-22 from the decompiled surfaces. TextureImage is a declared but
// unreachable interface stub (classType/queryInterface only) whose sole
// data member is the getter-only `transform` (a Matrix2D-class object); no
// factory, collection or getter on any class produces an instance. The
// workspace has no Matrix2D type, so the empty placeholder is faithful.
// ---------------------------------------------------------------------------

#[test]
fn texture_image_is_a_placeholder() {
    let image = cw_mesh::TextureImage::new();
    // The single settled member is `transform` (core::Matrix2D); the
    // workspace has no Matrix2D type, so the placeholder exposes nothing.
    assert_eq!(format!("{image:?}"), "TextureImage");
}

// ---------------------------------------------------------------------------
// UNCERTAIN 13: OBJ texture coordinates are dropped (register 80).
// ---------------------------------------------------------------------------

#[test]
fn obj_texture_coordinates_are_dropped() {
    let dir = scratch_dir("obj_tex");
    let file = dir.join("tex.obj");
    std::fs::write(
        &file,
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nf 1/1/1 2/2/2 3/3/3\n",
    )
    .unwrap();
    let bodies = add_mesh_file(file.to_str().unwrap(), ImportFormat::Obj, 10.0).expect("reads");
    // Coverage note: this test observes body count and node count only. The
    // face parses (references validated), but the crate carries no
    // texture-coordinate storage on the import path at all — "the file's vt
    // lines never reach the geometry" is a structural fact of the container,
    // not an observed array — plus the settled decompiled finding that the
    // imported geometry's texture array is fed only by the document
    // texture-image store, which is empty on a fresh import (UNCERTAIN.md
    // item 13, resolved 2026-12-22; the registry holds the chain).
    assert_eq!(bodies.len(), 1);
    assert_eq!(bodies[0].mesh().node_count(), 3);
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 14: ValueInputs accept out-of-range values at add (register 31).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn value_inputs_accept_out_of_range_values() {
    // Reduce's maxdev has no range check at set time (settled); the open
    // question is whether `add` rejects or clamps. The crate stores as-is.
    let mut reduce = MeshReduceFeatures::new(DesignMode::Parametric);
    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input
        .set_maximum_deviation(Some(ValueInput::new(1.0e9)))
        .unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    assert_eq!(
        feature.maximum_deviation().unwrap().value(),
        1.0e9,
        "out-of-range value stored unchanged"
    );
}

// ---------------------------------------------------------------------------
// UNCERTAIN 15: Convert's unset numberOfFaces (register 33).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn convert_number_of_faces_stays_unset() {
    let mut convert = MeshConvertFeatures::new(DesignMode::Parametric);
    let input = convert.create_input(vec![triangle_body()]).unwrap();
    // No setter call: numberOfFaces stays unset; the enum defaults read back.
    let feature = convert.add(Some(input)).unwrap().unwrap();
    assert!(feature.number_of_faces().is_none());
    assert_eq!(feature.method_type(), MeshConvertMethodTypes::Faceted);
    assert_eq!(feature.accuracy_type(), MeshConvertAccuracyTypes::Medium);
    assert_eq!(
        feature.resolution_type(),
        MeshConvertResolutionTypes::ByAccuracy
    );
}

// ---------------------------------------------------------------------------
// UNCERTAIN 16: Convert add in BaseFeature mode returns the parametric
// feature (register 34).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn convert_base_feature_mode_returns_parametric() {
    let mut convert = MeshConvertFeatures::new(DesignMode::Parametric);
    let mut input = convert.create_input(vec![triangle_body()]).unwrap();
    input.set_operation_type(MeshConvertOperationTypes::BaseFeature);
    let feature = convert.add(Some(input)).expect("BaseFeature still adds");
    // The crate ignores the operation type on this path (return value open).
    assert!(
        feature.is_some(),
        "returns the parametric feature regardless"
    );
}

// ---------------------------------------------------------------------------
// UNCERTAIN 17: boundaryTolerance stored raw (register 35).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn boundary_tolerance_stored_raw() {
    let mut gfg = MeshGenerateFaceGroupsFeatures::new(DesignMode::Parametric);
    let mut input = gfg.create_input(Some(triangle_body())).unwrap();
    input
        .set_boundary_tolerance(Some(ValueInput::new(0.125)))
        .unwrap();
    let feature = gfg.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.boundary_tolerance().unwrap().value(), 0.125);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 18: Plane Cut isFlip round-trips (register 36).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn plane_cut_is_flip_round_trips() {
    let mut plane_cut = MeshPlaneCutFeatures::new(DesignMode::Parametric);
    // `cutPlane` is required (null is code 3); the plane itself is an opaque
    // marker (not reproduced), so any instance validates the same.
    let mut input = plane_cut
        .create_input(Some(triangle_body()), Some(PlaneCutPlane))
        .unwrap();
    input.set_is_flip(true);
    let feature = plane_cut.add(Some(input)).unwrap().unwrap();
    assert!(feature.is_flip());
    let mut input = plane_cut
        .create_input(Some(triangle_body()), Some(PlaneCutPlane))
        .unwrap();
    input.set_is_flip(false);
    let feature = plane_cut.add(Some(input)).unwrap().unwrap();
    assert!(!feature.is_flip());
}

// ---------------------------------------------------------------------------
// UNCERTAIN 19: Reduce's unset proportion/facecount (register 37).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn reduce_unset_parameters_fail_and_stay_unset() {
    let mut reduce = MeshReduceFeatures::new(DesignMode::Parametric);
    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input
        .set_maximum_deviation(Some(ValueInput::new(0.1)))
        .unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    // Only maxdev was set: proportion and facecount stay unset.
    assert!(feature.proportion().is_none());
    assert!(feature.facecount().is_none());
    assert_eq!(feature.maximum_deviation().unwrap().value(), 0.1);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 20: Remove direct mode yields no features (register 38).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn remove_direct_mode_is_empty_array() {
    let mut remove = MeshRemoveFeatures::new(DesignMode::Direct);
    let input = remove
        .create_input(vec![triangle_body(), triangle_body()])
        .unwrap();
    let features = remove.add(Some(input)).unwrap();
    assert!(features.is_empty(), "direct mode: empty feature array");
    let mut remove = MeshRemoveFeatures::new(DesignMode::Parametric);
    let input = remove
        .create_input(vec![triangle_body(), triangle_body()])
        .unwrap();
    let features = remove.add(Some(input)).unwrap();
    assert_eq!(features.len(), 2, "parametric: one feature per input body");
}

// ---------------------------------------------------------------------------
// UNCERTAIN 21: Shell thickness stored as given (register 39).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn shell_thickness_stored_as_given() {
    let mut shell = MeshShellFeatures::new(DesignMode::Parametric);
    let mut input = shell.create_input(Some(triangle_body())).unwrap();
    input.set_thickness(Some(ValueInput::new(-0.5))).unwrap();
    let feature = shell.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.thickness().unwrap().value(), -0.5);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 22/23: Tessellate Custom inputs unset, no preset numerics
// (registers 40, 41).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn tessellate_custom_inputs_stay_unset() {
    let mut tessellate = TessellateFeatures::new(DesignMode::Parametric);
    let mut input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    input.set_refinement_type(TessellateRefinementTypes::Custom);
    let feature = tessellate.add(Some(input)).unwrap().unwrap();
    assert!(feature.surface_deviation().is_none());
    assert!(feature.normal_deviation().is_none());
    assert!(feature.maximum_edge_length().is_none());
    assert!(feature.aspect_ratio().is_none());
    assert_eq!(feature.refinement_type(), TessellateRefinementTypes::Custom);
    assert!(!feature.create_quads());
}

#[test]
#[ignore = "needs differential confirmation"]
fn tessellate_presets_have_no_numeric_values() {
    let mut tessellate = TessellateFeatures::new(DesignMode::Parametric);
    let input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    // The input default refinement is Medium; the crate stores only the
    // refinement type: preset deviation values are unknown (register 41).
    let feature = tessellate.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.refinement_type(), TessellateRefinementTypes::Medium);
    assert!(feature.surface_deviation().is_none());
}

// ---------------------------------------------------------------------------
// UNCERTAIN 24: all six Repair rebuild values accepted (register 03).
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn repair_rebuild_types_all_accepted() {
    let mut repair = MeshRepairFeatures::new(DesignMode::Parametric);
    let mut seen = Vec::new();
    for raw in 0..6 {
        let mut inp = repair.create_input(Some(triangle_body())).unwrap();
        inp.set_rebuild_type(MeshRepairRebuildTypes::from_raw(raw).unwrap());
        let feature = repair.add(Some(inp)).unwrap().unwrap();
        seen.push(feature.rebuild_type());
    }
    assert_eq!(
        seen,
        vec![
            MeshRepairRebuildTypes::Fast,
            MeshRepairRebuildTypes::PreserveSharpEdges,
            MeshRepairRebuildTypes::Accurate,
            MeshRepairRebuildTypes::Blocky,
            MeshRepairRebuildTypes::Adaptive,
            MeshRepairRebuildTypes::AdaptivePreserveSharpEdges,
        ]
    );
}

// ---------------------------------------------------------------------------
// UNCERTAIN 25 (proposed register row 89): timeline entry names generated.
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn timeline_names_are_generated() {
    let mut reduce = MeshReduceFeatures::new(DesignMode::Parametric);
    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input
        .set_maximum_deviation(Some(ValueInput::new(0.1)))
        .unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    assert_eq!(
        reduce.timeline().name(feature.index()),
        Some("MeshReduce1".to_string())
    );

    // Remove: one feature per input body, numbered sequentially.
    let mut remove = MeshRemoveFeatures::new(DesignMode::Parametric);
    let input = remove
        .create_input(vec![triangle_body(), triangle_body()])
        .unwrap();
    let features = remove.add(Some(input)).unwrap();
    assert_eq!(
        remove.timeline().name(features[0].index()),
        Some("MeshRemove1".to_string())
    );
    assert_eq!(
        remove.timeline().name(features[1].index()),
        Some("MeshRemove2".to_string())
    );

    // Tessellate carries no `Mesh` prefix (also unconfirmed).
    let mut tessellate = TessellateFeatures::new(DesignMode::Parametric);
    let input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    let feature = tessellate.add(Some(input)).unwrap().unwrap();
    assert_eq!(
        tessellate.timeline().name(feature.index()),
        Some("Tessellate1".to_string())
    );
}

// ---------------------------------------------------------------------------
// UNCERTAIN 26 (proposed register row 90): ModelParameter identifiers
// assumed outside Reduce.
// ---------------------------------------------------------------------------

#[test]
#[ignore = "needs differential confirmation"]
fn model_parameter_names_assumed_outside_reduce() {
    let mut reduce = MeshReduceFeatures::new(DesignMode::Parametric);
    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input
        .set_maximum_deviation(Some(ValueInput::new(0.1)))
        .unwrap();
    input.set_proportion(Some(ValueInput::new(0.5))).unwrap();
    input.set_facecount(Some(ValueInput::new(1000.0))).unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    // Reduce's names are settled [N] (§8.7).
    assert_eq!(feature.maximum_deviation().unwrap().name(), "maxdev");
    assert_eq!(feature.proportion().unwrap().name(), "proportion");
    assert_eq!(feature.facecount().unwrap().name(), "facecount");

    // Everything else is inferred [I] from property identifiers.
    let mut convert = MeshConvertFeatures::new(DesignMode::Parametric);
    let mut cin = convert.create_input(vec![triangle_body()]).unwrap();
    cin.set_number_of_faces(Some(ValueInput::new(1000.0)))
        .unwrap();
    let feature = convert.add(Some(cin)).unwrap().unwrap();
    assert_eq!(feature.number_of_faces().unwrap().name(), "numberOfFaces");
}
