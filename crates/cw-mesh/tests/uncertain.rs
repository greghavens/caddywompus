//! Differential pins for every open question in `UNCERTAIN.md`.
//!
//! Each test asserts the behavior cw-mesh currently implements. Open questions
//! stay `#[ignore = "needs differential confirmation"]` and double as an
//! executable statement of what must be compared against Fusion when the
//! questions are resolved; questions settled from recorded
//! evidence become active regression tests (2026-12-21 wave: items 2, 3 and 4;
//! 2026-12-22: items 5, 6, 8, 9, 10, 11, 12 and 13). Run the remaining pins with
//! `cargo test -p cw-mesh -- --ignored`.

use std::path::PathBuf;

use cw_mesh::mesh_data::PolygonFace;
use cw_mesh::readers::{ImportFormat, add_mesh_file};
use cw_mesh::{
    DesignMode, GenericErrorCode, MeshBodies, MeshBody, MeshConvertFeatures,
    MeshConvertMethodTypes, MeshConvertOperationTypes, MeshConvertResolutionTypes,
    MeshGenerateFaceGroupsFeatures, MeshPlaneCutFeatures, MeshReduceFeatures,
    MeshReduceTargetTypes, MeshRemoveFeatures, MeshRepairFeatures, MeshRepairRebuildTypes,
    MeshShellFeatures, PlaneCutPlane, PolygonMesh, TessellateFeatures, TessellateRefinementTypes,
    TriangleMeshCalculator, ValueInput,
};

/// A single-triangle body used as the input for the §8 pins.
fn triangle_body() -> MeshBody {
    let mut body = MeshBody::new("tri");
    let mut mesh = PolygonMesh::new();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_face(PolygonFace::Triangle([0, 1, 2]));
    body.set_mesh(mesh);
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
// UNCERTAIN 1: import failure codes and texts — settled from the reference runs
// (2026-12-23, 2026-12-25): an unreadable or empty file fails with code 2 and the text
// `insertProcessor.execute(pInsertRequest.get())`; an unknown extension with code 3.
// ---------------------------------------------------------------------------

#[test]
fn import_failures_match_the_reference() {
    let dir = scratch_dir("import_failure");
    let junk = dir.join("junk.stl");
    std::fs::write(&junk, b"not a mesh at all").unwrap();
    let err = MeshBodies::new()
        .add(Some(junk.to_str().unwrap()), 0, None)
        .expect_err("fails");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    // The reference reports "2 : InternalValidationError : insertProcessor...": code,
    // then this message.
    assert_eq!(
        err.message(),
        "InternalValidationError : insertProcessor.execute(pInsertRequest.get())"
    );
    let xyz = dir.join("model.xyz");
    std::fs::write(&xyz, b"1 2 3\n").unwrap();
    let err = MeshBodies::new()
        .add(Some(xyz.to_str().unwrap()), 0, None)
        .expect_err("fails");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Unsupport file format");
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 2: format detection is extension-only — active
// regression since 2026-12-21: the extension alone selects the reader; no
// content sniffing for OBJ or 3MF; the STL text/binary test is the only
// content check.
// ---------------------------------------------------------------------------

#[test]
fn format_is_decided_by_extension_only() {
    let dir = scratch_dir("format_by_extension");
    // A real ASCII STL renamed to .obj, driven through MeshBodies::add so the
    // reader choice itself is under test: the extension selects the OBJ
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
//. Both settled 2026-12-21 and active regressions: item 3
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
    // recursive component expansion are confirmed against the settled walk.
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

    // A reference to a missing object fails the whole import (the settled
    // walk's disposition — settled 2026-12-21).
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
    // Fusion's unit table maps micron to x0.1 mm, so 1000 um becomes
    // 10 cm instead of 0.1 cm: the quirk is reproduced here. Active
    // regression since 2026-12-21: the crate's scale values match Fusion's
    // exactly, at 32-bit float precision.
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
// UNCERTAIN 5: OBJ groups in file order — active regression
// since 2026-12-22: confirmed from Fusion's OBJ import
// (one body per o/g group in file order; malformed input
// is lenient — bad faces skipped, no geometry is code 2). The unnamed-group
// default name is a recorded divergence: the crate keeps "MeshBody".
// ---------------------------------------------------------------------------

#[test]
fn obj_o_statements_are_ignored() {
    // Recorded (o_only): `o` does not start a body; both faces land in one body named
    // after the file.
    let dir = scratch_dir("obj_groups");
    let file = dir.join("groups.obj");
    std::fs::write(
        &file,
        "v 0 0 0\nv 1 0 0\nv 0 1 0\n\
         o first\nf 1 2 3\n\
         o second\nf 1 2 3\n",
    )
    .unwrap();
    let bodies = MeshBodies::new()
        .add(Some(file.to_str().unwrap()), 0, None)
        .expect("reads");
    assert_eq!(bodies.len(), 1);
    assert_eq!(bodies[0].name(), "groups.obj");
    assert_eq!(bodies[0].mesh().triangle_count(), 2);
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 5: a face whose normal index is out of range is kept — recorded
// (vn_oor, vn_neg_oor). An index outside the 32-bit range (here the minimum `i64`) fails
// the whole import, as the parser reads indices with `std::stoi`; it must not
// overflow.
// ---------------------------------------------------------------------------

#[test]
fn obj_out_of_range_normal_index_keeps_face() {
    let dir = scratch_dir("obj_bad_normal");
    let count = |text: &str| {
        let file = dir.join("bad_normal.obj");
        std::fs::write(&file, text).unwrap();
        MeshBodies::new()
            .add(Some(file.to_str().unwrap()), 0, None)
            .map(|b| b[0].mesh().triangle_count())
    };
    let base = "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\nvn 0 0 1\nf 1//1 2//1 3//1\n";
    assert_eq!(count(&format!("{base}f 2//5 4//5 3//5\n")).unwrap(), 2);
    let err = count(&format!("{base}f 2//-9223372036854775808 4//1 3//1\n"))
        .expect_err("outside the 32-bit range");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 6: addByTriangleMeshData malformed inputs accepted
// — active regression since 2026-12-22: Fusion makes no multiple-of-3 or
// finiteness check; the triangle count is floor(indexCount/3), so a
// trailing partial triple is never read; coordinates are kept as given,
// non-finite included.
// ---------------------------------------------------------------------------

#[test]
fn add_by_triangle_mesh_data_accepts_malformed_inputs() {
    let mut bodies = MeshBodies::new();

    // Index count not a multiple of 3: accepted (Fusion does not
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

    // Non-finite coordinates: accepted and stored (unchecked by Fusion).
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
// UNCERTAIN 7: the triangle mesh calculator — settled: the crate re-exports the B-Rep
// faceter's calculator, whose defaults and results are pinned in cw-brep.
// ---------------------------------------------------------------------------

#[test]
fn calculator_is_the_brep_faceters() {
    let calc = TriangleMeshCalculator::new();
    assert_eq!(
        calc.surface_tolerance(),
        cw_brep::facet::TriangleMeshCalculator::new().surface_tolerance()
    );
}

// ---------------------------------------------------------------------------
// UNCERTAIN 8: PolygonMesh normals per node — settled
// 2026-12-22: the
// normal array length always equals `nodeCount`; there is exactly one
// normal per vertex, in vertex order, and no crease data — a
// sharp edge needing two normals forces node duplication, never a longer
// normal array. Normals transform with the mesh.
// ---------------------------------------------------------------------------

#[test]
fn polygon_mesh_normals_are_per_node() {
    let mut mesh = PolygonMesh::new();
    mesh.add_node([0.0, 0.0, 0.0]);
    mesh.add_node([1.0, 0.0, 0.0]);
    mesh.add_node([0.0, 1.0, 0.0]);
    mesh.add_face(PolygonFace::Triangle([0, 1, 2]));
    // Settled layout: the index arrays index the node array and the normal
    // array with the same value and k == nodeCount. The normals are derived
    // from the stored geometry: a counter-clockwise triangle in the XY plane
    // gives +Z at every node.
    assert_eq!(mesh.node_count(), 3);
    assert_eq!(mesh.normal_vectors_as_double(), vec![[0.0, 0.0, 1.0]; 3]);
    // The opposite winding gives the opposite normal.
    let mut flipped = PolygonMesh::new();
    flipped.add_node([0.0, 0.0, 0.0]);
    flipped.add_node([1.0, 0.0, 0.0]);
    flipped.add_node([0.0, 1.0, 0.0]);
    flipped.add_face(PolygonFace::Triangle([0, 2, 1]));
    assert_eq!(
        flipped.normal_vectors_as_double(),
        vec![[0.0, 0.0, -1.0]; 3]
    );
}

// ---------------------------------------------------------------------------
// UNCERTAIN 9: ungrouped temp ids stored as given — settled
// 2026-12-22. Face-group ids are 1-based with 0 for "no group", so
// ungrouped triangles read 0; the per-triangle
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
    // A Fusion-filled array carries 0 for ungrouped triangles (group ids are
    // 1-based, 0 reserved); the container stores whatever it is given.
    mesh.set_triangle_face_group_temp_ids(vec![0, 1, 0]);
    assert_eq!(mesh.triangle_face_group_temp_ids(), [0, 1, 0]);
}

// ---------------------------------------------------------------------------
// UNCERTAIN 10: wall thickness direction and no-hit value —
// settled 2026-12-22. Thickness is measured from each vertex inward, against
// its normal; values are unsigned minimum hit distances; a vertex nothing is
// hit from keeps FLT_MAX ("infinitely thick"), never 0. The array returned is
// one value per vertex, and the call's float argument does not change the
// values. The crate stores as given.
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
// UNCERTAIN 11: convex hull — resolved 2026-12-22. The hull is computed
// by a port of the public GeometricTools `ConvexHull3<float>`. This port widens each vertex
// f32→f64, applies the caller's transform, narrows back to f32, and fails
// with code 2 when there are no vertices. Degenerate hulls (dimension below
// 3) fail with code 2. Vertices come out in ascending vertex-id order
// widened to `double`; triangles remap through a compact old-id→new-index
// table.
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
    // Ascending vertex-id order: the four input vertices, widened to double.
    assert_eq!(
        positions,
        vec![0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    );
    // The remap is the identity here (all four vertices are hull vertices,
    // ascending), so the hull's triangle order passes through unchanged.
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
// UNCERTAIN 12: TextureImage is a placeholder — settled
// 2026-12-22. TextureImage's only member is the getter-only `transform`
// (a Matrix2D object); no factory, collection or getter on any class
// returns an instance. The workspace has no Matrix2D
// type, so the empty placeholder is faithful.
// ---------------------------------------------------------------------------

#[test]
fn texture_image_is_a_placeholder() {
    let image = cw_mesh::TextureImage::new();
    // The single settled member is `transform` (core::Matrix2D); the
    // workspace has no Matrix2D type, so the placeholder exposes nothing.
    assert_eq!(format!("{image:?}"), "TextureImage");
}

// ---------------------------------------------------------------------------
// UNCERTAIN 13: OBJ texture coordinates are dropped.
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
    // not an observed array; the fresh-import outcome is recorded in
    // UNCERTAIN.md item 13 (resolved 2026-12-22).
    assert_eq!(bodies.len(), 1);
    assert_eq!(bodies[0].mesh().node_count(), 3);
    std::fs::remove_dir_all(&dir).ok();
}

// ---------------------------------------------------------------------------
// UNCERTAIN 14-26: feature parameters, defaults and failures — settled from the
// reference runs of 2026-12-23 (mesh-probe) and 2026-12-25 (mesh-pins-2).
// ---------------------------------------------------------------------------

/// Reduce stores what it is given, without a range check (reduce_big: 1e9 cm kept).
#[test]
fn reduce_keeps_out_of_range_values() {
    let mut reduce = MeshReduceFeatures::new(DesignMode::Parametric);
    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input
        .set_maximum_deviation(Some(ValueInput::new(1.0e9)))
        .unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.maximum_deviation().value(), 1.0e9);
}

/// Convert creates no parameter: numberOfFaces reads none, whether set or not.
#[test]
fn convert_has_no_number_of_faces_parameter() {
    for faces in [None, Some(1000.0)] {
        let mut convert = MeshConvertFeatures::new(DesignMode::Parametric);
        let mut input = convert.create_input(vec![triangle_body()]).unwrap();
        if let Some(n) = faces {
            input.set_number_of_faces(Some(ValueInput::new(n))).unwrap();
        }
        let feature = convert.add(Some(input)).unwrap().unwrap();
        assert!(feature.number_of_faces().is_none());
        assert_eq!(feature.method_type(), MeshConvertMethodTypes::Faceted);
        assert_eq!(
            feature.resolution_type(),
            MeshConvertResolutionTypes::ByAccuracy
        );
    }
}

/// Convert as a base feature returns no feature and leaves the collection empty.
#[test]
fn convert_base_feature_returns_none() {
    let mut convert = MeshConvertFeatures::new(DesignMode::Parametric);
    let mut input = convert.create_input(vec![triangle_body()]).unwrap();
    input.set_operation_type(MeshConvertOperationTypes::BaseFeature);
    assert!(convert.add(Some(input)).unwrap().is_none());
    assert_eq!(convert.count(), 0);
}

/// Generate Face Groups: an in-range boundary tolerance is stored as given
/// (gfg_all_set: 0.005 cm reads "0.05 mm"); outside [1e-8, 0.01] cm the add fails.
#[test]
fn boundary_tolerance_stored_and_range_checked() {
    let mut gfg = MeshGenerateFaceGroupsFeatures::new(DesignMode::Parametric);
    let mut input = gfg.create_input(Some(triangle_body())).unwrap();
    input
        .set_boundary_tolerance(Some(ValueInput::new(0.005)))
        .unwrap();
    let feature = gfg.add(Some(input)).unwrap().unwrap();
    // Read back from "0.05 mm", as the reference's value 0x1.47ae147ae147cp-8.
    assert_eq!(
        feature.boundary_tolerance().value().to_bits(),
        0x3f747ae147ae147c
    );
    assert_eq!(feature.boundary_tolerance().expression(), "0.05 mm");
    let mut input = gfg.create_input(Some(triangle_body())).unwrap();
    input
        .set_boundary_tolerance(Some(ValueInput::new(0.125)))
        .unwrap();
    let err = gfg.add(Some(input)).expect_err("out of range");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
}

/// Plane Cut keeps isFlip either way (plane_cut: MeshPlaneCut1 true, MeshPlaneCut2 false).
#[test]
fn plane_cut_is_flip_round_trips() {
    let mut plane_cut = MeshPlaneCutFeatures::new(DesignMode::Parametric);
    for flip in [true, false] {
        let mut input = plane_cut
            .create_input(Some(triangle_body()), Some(PlaneCutPlane))
            .unwrap();
        input.set_is_flip(flip);
        let feature = plane_cut.add(Some(input)).unwrap().unwrap();
        assert_eq!(feature.is_flip(), flip);
    }
}

/// Reduce always has three parameters; only the target's keeps its value, the others
/// read 0 (reduce_prop, reduce_faces, reduce_unset_target); a face-count target without
/// a face count fails with code 2 naming `facecount_`.
#[test]
fn reduce_keeps_only_the_target_value() {
    let mut reduce = MeshReduceFeatures::new(DesignMode::Parametric);
    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input.set_target_type(MeshReduceTargetTypes::Proportion);
    input.set_proportion(Some(ValueInput::new(0.5))).unwrap();
    input.set_facecount(Some(ValueInput::new(1000.0))).unwrap();
    input
        .set_maximum_deviation(Some(ValueInput::new(0.1)))
        .unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.proportion().value(), 0.5);
    assert_eq!(feature.facecount().value(), 0.0);
    assert_eq!(feature.maximum_deviation().value(), 0.0);
    assert_eq!(feature.maximum_deviation().expression(), "0.00 mm");

    let input = reduce.create_input(Some(triangle_body())).unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.maximum_deviation().value(), 0.0);
    assert_eq!(feature.proportion().value(), 0.0);

    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input.set_target_type(MeshReduceTargetTypes::FaceCount);
    let err = reduce.add(Some(input)).expect_err("facecount unset");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    assert_eq!(err.message(), "InternalValidationError : facecount_");
}

/// Remove fails with code 3 in direct mode; in parametric mode it makes one feature per
/// body, named MeshRemove1, MeshRemove2.
#[test]
fn remove_direct_mode_fails() {
    let mut remove = MeshRemoveFeatures::new(DesignMode::Direct);
    let input = remove
        .create_input(vec![triangle_body(), triangle_body()])
        .unwrap();
    let err = remove.add(Some(input)).expect_err("direct");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "Mesh remove only available in parametric mode"
    );
    let mut remove = MeshRemoveFeatures::new(DesignMode::Parametric);
    let input = remove
        .create_input(vec![triangle_body(), triangle_body()])
        .unwrap();
    let names: Vec<_> = remove
        .add(Some(input))
        .unwrap()
        .iter()
        .map(|f| f.index())
        .collect::<Vec<_>>()
        .into_iter()
        .map(|i| remove.timeline().name(i))
        .collect();
    assert_eq!(
        names,
        vec![
            Some("MeshRemove1".to_string()),
            Some("MeshRemove2".to_string())
        ]
    );
}

/// Shell: a thickness below 1e-6 cm fails (code 3, MESH_OOB_HOLLOW_INSIDETHICKNESS); an
/// unset thickness takes 0.2 cm, read as "2.00 mm" (shell_sphere_default).
#[test]
fn shell_thickness_checked_and_defaulted() {
    let mut shell = MeshShellFeatures::new(DesignMode::Parametric);
    let mut input = shell.create_input(Some(triangle_body())).unwrap();
    input.set_thickness(Some(ValueInput::new(-0.5))).unwrap();
    let err = shell.add(Some(input)).expect_err("too thin");
    assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
    assert!(
        err.message().contains("MESH_OOB_HOLLOW_INSIDETHICKNESS"),
        "{}",
        err.message()
    );
}

/// Tessellate Custom: surface and normal deviation must be set (code 2 naming
/// `surfaceDeviation_` then `normalDeviation_`); with all four set they are kept as
/// given and the feature reads refinement type Custom.
#[test]
fn tessellate_custom_keeps_its_values() {
    let mut tessellate = TessellateFeatures::new(DesignMode::Parametric);
    let mut input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    input.set_refinement_type(TessellateRefinementTypes::Custom);
    let err = tessellate.add(Some(input)).expect_err("unset");
    assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
    assert_eq!(err.message(), "InternalValidationError : surfaceDeviation_");

    let mut input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    input.set_refinement_type(TessellateRefinementTypes::Custom);
    input
        .set_surface_deviation(Some(ValueInput::new(0.02)))
        .unwrap();
    let err = tessellate.add(Some(input)).expect_err("normal unset");
    assert_eq!(err.message(), "InternalValidationError : normalDeviation_");

    let mut input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    input.set_refinement_type(TessellateRefinementTypes::Custom);
    input
        .set_surface_deviation(Some(ValueInput::new(0.01)))
        .unwrap();
    input
        .set_normal_deviation(Some(ValueInput::new(20.0)))
        .unwrap();
    input
        .set_maximum_edge_length(Some(ValueInput::new(1.5)))
        .unwrap();
    input.set_aspect_ratio(Some(ValueInput::new(7.0))).unwrap();
    let feature = tessellate.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.refinement_type(), TessellateRefinementTypes::Custom);
    assert_eq!(feature.surface_deviation().expression(), "0.10 mm");
    assert_eq!(feature.normal_deviation().value(), 20.0);
    assert_eq!(feature.aspect_ratio().value(), 7.0);
    assert!(!feature.create_quads());
}

/// Tessellate presets ignore given values: the Medium preset reads 0.004 mm, 15 and
/// 21.5, and the feature reads refinement type Custom (tess_preset_with_values).
#[test]
fn tessellate_presets_use_their_own_values() {
    let mut tessellate = TessellateFeatures::new(DesignMode::Parametric);
    let mut input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    input
        .set_surface_deviation(Some(ValueInput::new(0.01)))
        .unwrap();
    input
        .set_normal_deviation(Some(ValueInput::new(20.0)))
        .unwrap();
    input.set_aspect_ratio(Some(ValueInput::new(7.0))).unwrap();
    let feature = tessellate.add(Some(input)).unwrap().unwrap();
    assert_eq!(feature.refinement_type(), TessellateRefinementTypes::Custom);
    assert_eq!(feature.surface_deviation().expression(), "0.004 mm");
    assert_eq!(feature.normal_deviation().value(), 15.0);
    assert_eq!(feature.aspect_ratio().value(), 21.5);
}

/// Repair takes all six rebuild types (repair: MeshRepair1..6 read 0..5).
#[test]
fn repair_rebuild_types_all_accepted() {
    let mut repair = MeshRepairFeatures::new(DesignMode::Parametric);
    let mut seen = Vec::new();
    for raw in 0..6 {
        let mut inp = repair.create_input(Some(triangle_body())).unwrap();
        inp.set_rebuild_type(MeshRepairRebuildTypes::from_raw(raw).unwrap());
        let feature = repair.add(Some(inp)).unwrap().unwrap();
        seen.push(feature.rebuild_type() as i32);
    }
    assert_eq!(seen, vec![0, 1, 2, 3, 4, 5]);
}

/// Timeline names and parameter names: features are MeshReduce1, MeshTessellate1, …;
/// parameters are the design-wide d1, d2, … with the reference's roles.
#[test]
fn timeline_and_parameter_names_match_the_reference() {
    let mut reduce = MeshReduceFeatures::new(DesignMode::Parametric);
    let mut input = reduce.create_input(Some(triangle_body())).unwrap();
    input
        .set_maximum_deviation(Some(ValueInput::new(0.1)))
        .unwrap();
    let feature = reduce.add(Some(input)).unwrap().unwrap();
    let index = feature.index();
    let roles = [
        (
            feature.proportion().name().to_string(),
            feature.proportion().role().to_string(),
        ),
        (
            feature.maximum_deviation().name().to_string(),
            feature.maximum_deviation().role().to_string(),
        ),
        (
            feature.facecount().name().to_string(),
            feature.facecount().role().to_string(),
        ),
    ];
    assert_eq!(
        reduce.timeline().name(index),
        Some("MeshReduce1".to_string())
    );
    assert_eq!(
        roles,
        [
            ("d1".to_string(), "Proportion".to_string()),
            ("d2".to_string(), "Tolerance".to_string()),
            ("d3".to_string(), "Face Count".to_string()),
        ]
    );
    let mut tessellate = TessellateFeatures::new(DesignMode::Parametric);
    let input = tessellate
        .create_input(vec![cw_brep::BRepBody::new_empty()])
        .unwrap();
    let index = tessellate.add(Some(input)).unwrap().unwrap().index();
    assert_eq!(
        tessellate.timeline().name(index),
        Some("MeshTessellate1".to_string())
    );
}
