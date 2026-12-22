# Unconfirmed behavior in cw-mesh

Each item below is the choice the crate makes where the mesh feature map
(`tspline-mesh-volume`, § numbers) leaves a behaviour open. Register
references are to the §12 UNCERTAIN register of that feature map; items 25
and 26 are new and are proposed as register rows 89 and 90. Pin state:
eleven pins are active regressions (items 2–6, 8–13); thirteen Y pins stand
ignored pending Wine-differential confirmation (items 1, 7, 14–24); two N
pins stand ignored (items 25–26). Items 27–28 record settled behaviour that
active unit regressions cover, with the few open details named in each. Each ignored item has its test in
`tests/uncertain.rs` marked `#[ignore = "needs differential confirmation"]`,
stating what to compare against Fusion.

## Import (§7.1)

1. **Import failure error texts** (register 01) — **pin stands, ignored
   (annotated 2026-12-22)**. Settled from the recorded import failures:
   the failure codes split in two — code 3 for an unsupported extension or a bad filename parameter, code 2
   (`InternalValidationError`) for content, validation and execute failures. The
   crate's own texts (the read failure names the file) are what is
   observed. The exact user-facing text Fusion reports stays the Wine
   `getLastError` differential remainder. Isolated in `readers`
   (`add_mesh_file`); test `import_failure_error_texts_are_crate_own` (pin
   stands, annotated settled divergence).
2. **Format detection is extension-only** (register 22) — **resolved 2026-12-21**.
   §7.1 step 2 decides the
   reader from the filename extension (lower-cased, exactly four characters
   including the dot); within STL, step 7 decides text vs binary from content.
   The crate matches the lower-cased last four characters against the three
   supported extensions (no match fails with code 3 before the file is opened).
   Confirmed from Fusion's import path: Fusion
   performs an equivalent extension match. There is no
   content sniffing for OBJ or 3MF anywhere — the
   STL reader's own text/binary test is the only content check — so a misnamed
   file fails the chosen reader's test instead of being read as its real
   format, exactly as the crate models. Settled detail: a zero-triangle STL
   result is silently dropped. Compare: renamed
   files under Wine (optional runtime differential). Isolated in
   `body::format_from_extension` /
   `readers::add_mesh_file`; test `format_is_decided_by_extension_only`
   (active regression — drives a renamed file through `MeshBodies::add`, so
   the filename dispatch itself is under test).
3. **3MF build-item order, per-item results and transform composition**
   (register 83) — **resolved 2026-12-21**. The returned bodies are one per
   mesh leaf in build-item document order — each build item contributes its
   results in order, and repeated instances of one resource each contribute
   their own body. A components object expands recursively, composing each
   child as accumulated × child-local; the unit scale is composed with the
   leaf's transform, so build-item translations are scaled
   with the unit — scaling the composed coordinates, as the crate does, is
   equivalent. A reference to a missing object (build item or component)
   fails the whole import: the crate now fails with code 2
   instead of skipping the reference. A resource's kind comes from its content
   (`<mesh>` or `<components>`), not from the `type` attribute; an object
   with neither or both fails the import. Settled for malformed graphs: a
   component may only name an object defined before it, so a self reference,
   a cycle or a forward reference fails the whole import with code 2, never a
   partial result; a resource id must parse as an unsigned 32-bit integer below
   4294967295, otherwise the import fails. Deliberate robustness divergence:
   Fusion sets no nesting or expansion limit, while this crate fails the
   import (code 2, before any body is built) past 256 nesting levels or 2^20
   mesh instances or 2^28 vertices plus triangles. Tests:
   `component_cycle_fails_import`, `forward_component_reference_fails_import`,
   `out_of_range_or_malformed_resource_id_fails_import`,
   `object_without_or_with_both_contents_fails_import`,
   `exponential_component_expansion_fails_import`. Compare: the returned bodies and order on a
   fixture corpus under Wine (optional runtime differential). Isolated in
   `readers::tmf`; test `tmf_build_items_and_components_pinned`
   (active regression).
4. **The 3MF micron entry is 0.1 mm, not 0.001 mm** (register 83) — **resolved
   2026-12-21**. Fusion's unit-scale table maps micron to ×0.1 mm; the crate's table is
   bit-identical, including the f32 storage precision of every non-exact entry. A µm-unit file is therefore
   imported 100× too large (1000 µm becomes 10 cm, not 0.1 cm), and the crate
   reproduces the quirk. An unrecognised unit ordinal takes the default branch
   and is treated as millimetres, not rejected. Compare: a real fixture under
   Wine (optional runtime differential). Isolated in `readers::tmf`; test
   `tmf_micron_unit_is_100x_too_large` (active regression).
5. **OBJ group order and malformed files** (register 83) — **resolved
   2026-12-22**. Confirmed from Fusion's OBJ import: bodies come out
   one per `o`/`g` group in file order — parse order preserved — as the crate
   does, with file-global vertex lists and 1-based/negative face references. Malformed input is
   handled leniently: an out-of-range vertex/normal index or a non-float
   token skips the offending face/token
   while parsing continues; the whole file fails only when no geometry
   results or the file cannot be opened. The crate matches this disposition:
   a face whose normal reference fails validation — a
   non-numeric token or an out-of-range index against the collected `vn`
   list — is dropped whole while parsing continues, and no geometry is code
   2. Divergence: an unnamed
   group is named "MeshBody" here, while Fusion's default is a "Mesh."-
   prefixed string whose exact derivation is not established; the
   filename-agnostic reader keeps the constant. Compare: a multi-group
   fixture and malformed files under Wine. Isolated in `readers::obj`; tests
   `obj_groups_in_file_order` and `obj_out_of_range_normal_index_skips_face`
   (active regressions).

## `addByTriangleMeshData` (§7.1)

6. **Malformed index counts and non-finite coordinates** (register 77) —
   **resolved 2026-12-22**. Confirmed from Fusion's behaviour: the converter checks index
   bounds, does no multiple-of-3 check, converts double→float, takes
   floor(indexCount / 3) triangles and compacts unreferenced vertices, and
   coordinates are copied unchanged, so non-finite values flow through
   unchanged. The crate
   matches on both counts: no multiple-of-3 check, no finiteness check,
   `triangle_count()` truncates. Settled detail not claimed by the pin:
   whether a trailing partial-triple index keeps an otherwise-
   unreferenced node alive through compaction (unverified). Compare:
   malformed sweeps under Wine (optional runtime differential). Isolated
   in `MeshBodies::add_by_triangle_mesh_data`; test
   `add_by_triangle_mesh_data_accepts_malformed_inputs` (active
   regression).

## Mesh data (§9)

7. **Calculator default `surfaceTolerance` and the `calculate` faceter**
   (register 44) — **pin stands, ignored**. The default tolerance is settled:
   Fusion's default is indeterminate and the crate's `None` ("never set") is the faithful
   encoding. The `calculate` contract is settled:
   code 2 for a null body, code 2 for no face to mesh, code 2 on any
   faceter-setter failure; the faceter is configured in the settled order. The crate fails `calculate` with code 2 on
   the no-face path, matching. The faceting kernel itself (Fusion's
   triangle-mesh faceter — not reproduced in this lane) stays a Wine-differential parity target.
   Compare: read back a fresh calculator's tolerance and run `calculate`
   under Wine. Isolated in `TriangleMeshCalculator`; test
   `calculator_default_tolerance_is_unset`.
8. **PolygonMesh normals: is `k` always `nodeCount`?** (register 46) —
   **resolved 2026-12-22**. Confirmed: yes — the normal array length always equals `nodeCount`.
   The normal-data getter emits one
   normal per live vertex id, ascending. Normals transform together
   with the mesh. The crate addresses normals per node and
   expects `k == nodeCount`; the container matches. Compare: array lengths on
   a cube import with creases (optional runtime differential). Isolated in
   `PolygonMesh`; test `polygon_mesh_normals_are_per_node` (active
   regression).
9. **`triangleFaceGroupTempIds` for ungrouped triangles** (register 47) —
   **resolved 2026-12-22**. Confirmed: group ids are 1-based and 0 is
   reserved for "no group" — ids are assigned from 1 ("max group id" reports
   0 when no group exists), so an ungrouped triangle reads 0.
   The getter emits exactly one entry per live triangle in increasing
   triangle-id order. The crate's store-as-given
   container matches: a Fusion-filled array carries 0 for ungrouped
   triangles and is never empty for a non-empty mesh. Compare: import a mesh
   with no groups (optional runtime differential). Isolated in `PolygonMesh`;
   test `ungrouped_temp_ids_stored_as_given` (active regression).
10. **`wallThickness` direction and no-hit value** (register 48) —
   **resolved 2026-12-22**. Confirmed: the thickness kernel is local to
   Fusion's mesh bodies. Rays are cast
   around the FLIPPED (inward) vertex normal; rays fan in a fixed
   multi-ring cone with origins inset along the normal as a self-hit guard. A value is the unsigned distance
   from origin to ray hit;
   per-vertex values are the minimum over the whole cone, propagated to the
   hit faces' vertices as well. A vertex no ray ever hits keeps
   the accumulator's fill value — FLT_MAX ("infinitely thick"), never 0:
   the defect extractor reads the same values and flags value ≤ threshold,
   so a 0.0 would read as a defect. The returned array is the per-vertex
   value vector copied unchanged, indexed by vertex id; the call's fixed
   float argument feeds coloring/defect thresholds only, not the values
   (the body 4×4 transform rides along through the call, and a false
   result fails with code 2).
   The crate stores per-node values as given, signs accepted; the container
   matches. Compare: returned values on a known-thickness mesh under Wine
   (optional runtime differential). Isolated in `PolygonMesh`; test
   `wall_thickness_round_trips` (active regression).
11. **`convexHull` vertex and triangle ordering** (register 49) —
    **resolved 2026-12-22**. Confirmed: the hull kernel is local to the
    mesh library and is an incremental 3-D convex hull with a
    deterministic output order; the crate ports the public GeometricTools
    incremental 3-D convex hull. Hull input: this
    port takes the input-mesh vertices
    in ascending vertex-id order, widened to double, transformed by the
    caller's matrix (null = identity), narrowed back to float and packed
    densely. Output: vertices are emitted in ascending sparse-id order
    (the kernel's input indices) widened to double as a flat xyz array;
    triangles follow the hull-mesh triangle-storage order — deterministic
    for a given input, winding surviving the key canonicalization — remapped through a
    compact old-id→new-index table. Any non-ok
    hull result is false (code 2) with both caller arrays untouched; the
    internal codes are library-level diagnostics. No vertices fails early
    with code 2.
    Degenerate hulls (a point, a segment, or a planar polygon — the
    planar case is a projected counterclockwise polygon ring ordered as
    seen from the side its plane normal points to) are discarded by the
    wrapper: they fail here as well. The crate ports the kernel (exact
    integer predicates where the products fit, float fallback otherwise;
    deterministic triangle order in place of Fusion's order; lowest index
    kept among duplicate points) — recorded divergences. Isolated in `PolygonMesh` / `hull`; test
    `convex_hull_contract` (active regression).
12. **`TextureImage` provenance** (register 50) —
    **resolved 2026-12-22**. Confirmed: the class is a declared but
    unreachable interface stub, and the settled API surface (both the
    TypeScript and Python bindings) carries a single getter-only data member,
    `transform`, returning a `core::Matrix2D` that places the texture image in
    parametric (UV) space. No factory, no collection and no getter on any
    class produces a `TextureImage` instance, so instances never originate in
    client code; the workspace has no `Matrix2D` type (cw-math stops at
    `Matrix3`), and the crate's empty placeholder is the faithful encoding.
    No runtime differential applies — the class is unreachable. Isolated in
    `TextureImage`; test `texture_image_is_a_placeholder` (active regression).
13. **Texture-coordinate arrays** (register 80) —
    **resolved 2026-12-22**. Confirmed from Fusion's import path: the imported geometry's texture-coordinate array is
    empty and the file's `vt` lines never reach the geometry. The crate's
    `PolygonMesh` (§9.5) carries positions, normals and faces only — no
    texture-coordinate storage — the faithful encoding of the fresh-import
    case. The
    `displayMesh`-length half of register 80 stays a Wine-differential item
    outside cw-mesh. Isolated in `readers::obj` / `PolygonMesh`; test
    `obj_texture_coordinates_are_dropped` (active regression — observes body
    count and node count only; the crate carries no texture-coordinate
    storage on the import path, so "vt never reaches the geometry" is a
    structural fact of the container, not an observed array).

## Feature inputs and existing features (§8)

14. **`ValueInput` out-of-range values at `add`** (register 31) — **pin stands, ignored**. Settled: no
    range check at set time on any mesh-feature `ValueInput`. Open: whether
    `add` rejects or clamps out-of-range values. The crate's `add` accepts any finite value and stores it
    unchanged. The mesh-feature input layer
    is a pure data holder, so the clamp/reject decision is command/kernel behavior and
    stays a Wine-differential parity target.
    Compare: sweep the boundaries under Wine. Isolated in the
    feature inputs' `set_*` methods and `from_input`; test
    `value_inputs_accept_out_of_range_values`.
15. **Convert's unset `numberOfFaces`** (register 33) — **pin stands, ignored**. Settled: `numberOfFaces`
    is unset on a fresh input (the getter returns null without an error). Open:
    the value `add` uses when it is unset. The crate creates the `ModelParameter`
    only when the input carried a value; the feature getter returns `None`
    otherwise. Unset means "no value carried" and the
    kernel's use of an unset value is Wine-differential parity. Compare: create the
    feature without setting it, read the
    ModelParameter. Isolated in `MeshConvertFeature`; test
    `convert_number_of_faces_stays_unset`.
16. **Convert `add` in BaseFeature mode** (register 34) — **pin stands, ignored**. Open: what
    `MeshConvertFeatures.add` returns when `meshConvertOperationType` is
    `BaseFeatureMeshConvertOperationType` (the result would go into a base
    feature instead of a parametric convert feature). The crate returns the
    parametric feature regardless of the operation type. The base-feature routing is a
    Wine-differential parity target. Compare: differential
    test under Wine. Isolated in `MeshConvertFeatures::add`; test
    `convert_base_feature_mode_returns_parametric`.
17. **`boundaryTolerance` unit** (register 35) — **pin stands, ignored**. Open: the unit of
    `boundaryTolerance` (cm or relative). The crate stores the raw value in the
    `ModelParameter` either way. The
    unit convention is a kernel/consumer question — Wine-differential
    parity target. Compare: check the ModelParameter's unit under
    Wine. Isolated in `MeshGenerateFaceGroupsFeature`; test
    `boundary_tolerance_stored_raw`.
18. **Plane Cut trim side when `isFlip=false`** (register 36) — **pin stands, ignored**. Open: which side
    Plane Cut trims when `isFlip` is false. The crate stores the flag and the
    cut plane and reproduces no geometry. The
    trimmed side is kernel behavior — Wine-differential parity target. Compare: differential test under
    Wine. Isolated in `MeshPlaneCutFeature`; test
    `plane_cut_is_flip_round_trips`.
19. **Reduce's unset `proportion` and `facecount`** (register 37) — **pin stands, ignored**. Settled: both
    are unset on a fresh input (the getters fail, code 2); the header defaults
    are not even documented. Open: the values `add` uses when they are unset.
    The crate leaves the feature parameters unset (`None`). The
    kernel's use of unset values is
    Wine-differential parity. Compare: create the
    feature without setting them, read the ModelParameters. Isolated in
    `MeshReduceFeature`; test `reduce_unset_parameters_fail_and_stay_unset`.
20. **Remove in direct modeling** (register 38) — **pin stands, ignored**. Settled: `createInput` has no
    design-type check; `add` fails with code 2 when its execute helper fails
    (§8.11). Open: whether the helper fails in direct mode, and the order of
    the returned features. The crate models the direct-mode helper as producing
    **no features** (an empty array), and in parametric mode one feature per
    input body in input order [I]. The direct-mode
    failure and feature ordering live in the command/kernel — Wine-differential
    parity target. Compare:
    differential test under Wine.
    Isolated in `MeshRemoveFeatures::add`; test
    `remove_direct_mode_is_empty_array`.
21. **Shell thickness direction and sign** (register 39) — **pin stands, ignored**. Open: whether the
    shell grows inward or outward, and whether negative values are accepted.
    The header default 0.2 has no unit given (cm assumed from the internal-unit
    rule [I]). The crate stores the value as given — negative accepted, no
    range check. The
    direction/sign interpretation is kernel behavior — Wine-differential parity
    target. Compare: differential test under Wine. Isolated in
    `MeshShellFeature`; test `shell_thickness_stored_as_given`.
22. **Tessellate's unset Custom `ValueInput`s** (register 40) — **pin stands, ignored**. Settled:
    `createQuads` defaults to false, refinement to Medium, and the four Custom
    `ValueInput`s (`surfaceDeviation`, `normalDeviation`, `maximumEdgeLength`,
    `aspectRatio`) are unset on the input. Open: the values `add` uses when
    they are unset. The crate leaves the feature parameters unset (`None`).
    The kernel's use of unset values is
    Wine-differential parity. Compare: create a
    Custom feature without setting them, read the
    ModelParameters. Isolated in `TessellateFeature`; test
    `tessellate_custom_inputs_stay_unset`.
23. **Tessellate preset numerics** (register 41) — **pin stands, ignored**. Open: the numeric values
    behind the High/Medium/Low tessellate presets. The crate stores only the
    refinement type; no preset deviation values exist. The preset numerics are
    a Wine-differential parity target. Compare: read the
    feature parameters after creation under Wine. Isolated in
    `TessellateFeature`; test `tessellate_presets_have_no_numeric_values`.
24. **The six Repair rebuild styles** (register 03) — **pin stands, ignored**. Settled: all six
    `MeshRepairRebuildTypes` values (0 to 5) are accepted by the input and
    feature setters (validator settled). Open:
    does each of the six behave distinctly, given that the Rebuild comment
    mentions four styles? The crate accepts all six and reads each back.
    Acceptance is settled
    but the six-way behavioral distinctness is kernel behavior —
    Wine-differential parity target.
    Compare: run Rebuild with all 6 values under Wine. Isolated in
    `MeshRepairFeatureInput::set_rebuild_type`; test
    `repair_rebuild_types_all_accepted`.

## New items (proposed register rows 89 and 90)

25. **Timeline entry names** (proposed row 89) — **pin stands, ignored**. Fusion's mesh timeline entry
    names (the browser/timeline labels) are not recorded anywhere in §8. The
    crate generates sequential per-collection names: `MeshCombine1`,
    `MeshCombineFaceGroups1`, `MeshConvert1`, `MeshGenerateFaceGroups1`,
    `MeshPlaneCut1`, `MeshReduce1`, `MeshRemesh1`, `MeshRemove1`..`MeshRemoveN`
    (one per input body), `MeshRepair1`, `MeshReverseNormal1`, `MeshSeparate1`,
    `MeshShell1`, `MeshSmooth1` — and `Tessellate1`, which carries no `Mesh`
    prefix (also unconfirmed). Compare: record the timeline after each `add`
    under Wine. Isolated in `MeshTimeline` / the collections' `add`; test
    `timeline_names_are_generated`.
26. **ModelParameter identifiers outside Reduce** (proposed row 90) — **pin stands, ignored**. Reduce's
    three parameter names are settled (§8.7): `maxdev`, `proportion`,
    `facecount`. For every other feature the crate names the `ModelParameter`
    after the property identifier (`angleThreshold`, `numberOfFaces`,
    `thickness`, ...) — inferred from the names [I], not confirmed. Compare:
    read the design's parameter table after feature creation under Wine.
    Isolated in `ModelParameter` / the features' `from_input`; test
    `model_parameter_names_assumed_outside_reduce`.
27. **Reverse Normal result details** — **settled, active regressions**.
    The operation reverses the selected faces (the whole body, or only the
    triangles whose face-group id is selected) and is applied in both design
    modes before `add` returns; a reversed triangle keeps its first node and
    swaps the other two (`[a, b, c]` becomes `[a, c, b]`); node count, node
    order, face order and face-group ids are unchanged, and the node normals
    follow the new winding. Current choices where the reference stores quads
    differently (as triangle pairs): a quad or n-gon reverses the same way
    (first node kept, the rest listed backwards) and, carrying no face-group
    id here, is reversed only by a whole-body selection; the feature's `mesh` returns the selection with
    its body already reversed; a direct-mode add, which returns null, leaves
    the reversed selection in `MeshReverseNormalFeatures::direct_results`.
    Compare: `triangleNodeIndices` and the normals of a reversed body under
    Wine. Tests: `reverse_normal_reverses_the_whole_body`,
    `reverse_normal_reverses_only_the_selected_face_groups`.
28. **Derived node normals and the display mesh** — **settled, active
    regressions**. One normal per node (item 8), computed by the mesh layer:
    each face adds its area-weighted normal to each of its nodes and the sum
    is normalised to unit length; a node no face uses reads the zero vector.
    The display mesh has the same nodes in the same order with the same
    normals and the triangles as stored. Current choice where the reference
    stores quads as triangle pairs: each quad or n-gon is split into a fan
    around its first node, and its normal contribution is its Newell vector. Compare: normals and display indices of an imported body
    with quads and creases under Wine. Tests:
    `polygon_mesh_normals_are_per_node`,
    `triangle_mesh_data_keeps_original_node_order`.

## Resolved rows cited in code (no pin)

Register rows resolved since the last recount are cited in code comments for
traceability only: 23 (`addByTriangleMeshData` works in both modes with no
edit bracket), 42 (`setQuality` changes only `surfaceTolerance`), 43 (quality
levels 8..=15 accepted, others code 3), 45 (`bestMesh` returns the last list
entry), 79 (§8.1 item 6: only the setters run the marker check, encoded in
`check_feature_edit`; every getter, the selection properties included, reads
back from any marker position).