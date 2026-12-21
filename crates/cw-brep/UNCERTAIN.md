# Unconfirmed behavior in cw-brep

Each item below is the choice the crate makes where the decompiled `FusionXLayer10` /
`XLayer10` bodies leave a behaviour open. Each has a test in `tests/uncertain.rs` marked
`#[ignore = "needs differential confirmation"]` that states what to compare against Fusion.
Section references are to the B-Rep construction feature map (§ numbers).

## Builder (§7)

1. **Loop outer/inner classification.** The kernel converter decides which loop of a face is
   outer and whether a loop runs reversed; the builder never declares either. This crate keeps
   definition order and lets `cw-topology` treat the first loop as outer. Open: the converter's
   outer-loop and loop-repair rules (§17 #29). Compare: a face whose hole loop is added first.
   Isolated in `builder::create_body`; test `hole_loop_added_first`.
2. **`isMergeable` merging.** The flag is stored but no edge merging happens in this
   reimplementation; whether merging changes the built topology for collinear/seam edges is
   open (§7.2). Compare: two collinear edges on one loop with `isMergeable` true.
   Isolated in `builder::BRepEdgeDefinition`; test `mergeable_edges_not_merged`.
3. **`doFullHealing`.** Configured but never passed to the converter (§7.2): the setting cannot
   change the build here. Compare: a definition that healing would repair, with the flag both
   ways. Isolated in `builder::BRepBodyDefinition`; test `full_healing_no_effect`.
4. **Wire definitions.** A shell's wire definition does not influence the built topology in
   this crate (§7.1: exactly one per shell, contents unread). Compare: a shell whose wire
   differs from its loops. Isolated in `builder::BRepWireDefinition`; test
   `wire_definition_unused`.
5. **`associativeID` default and tagging.** The −1 default means "never set" and the converter
   tags faces/edges whose data-extension id is present (§7.2); this layer stores the id but has
   no entity-tagging channel to tag. Open: which conditions tag an entity, and the id source
   (§17 #53). Compare: tagged vs untagged entities after `createBody`. Isolated in
   `builder::entity_id_for`; test `associative_id_default_negative`.
6. **Extent sampling.** The body extent is sampled from the vertices only; curved geometry is
   not sampled (§8: `getEntityBox` is exact in the kernel). Compare: a sphere/cylinder body's
   bounding box. Isolated in `builder::create_body` / `body::BRepBody::bounding_box`; test
   `extent_samples_vertices_only`.
7. **Edge-consistency tolerance.** `create_body` phase 2 compares an edge's curve ends with its
   vertex positions under the point tolerance; the converter's own tolerance is not settled
   (§16.1a stage 5 fixes the code sequence, not the epsilon). Compare: near-miss vertex/curve
   pairs. Isolated in `builder::edge_data_is_consistent`; test `edge_consistency_epsilon`.

## Transient copy semantics (§5)

8. **Partial state after a failed `set`.** A failed whole-definition `set` returns false; whether
   it can leave the object partially changed is open (the recorded probes do not read back
   after a failed set). The crate's setters validate first and leave the object unchanged on
   failure. Compare: read back every field after a failed set. Isolated in the `set_*` methods
   of the definition types; test `failed_set_leaves_no_partial_state`.

## CoordinateSystem3D

9. **No ground truth.** The construction feature map describes no `CoordinateSystem3D` member
   set (it appears only in the dispatch scope); the crate stores origin + three axes as a 4×4
   placement, axes normalised, non-perpendicular axes accepted. Compare: the Fusion type's
   member set and normalisation. Isolated in `coordinate_system`; test
   `coordinate_system provisional`.

## TemporaryBRepManager (§8)

10. **`planeIntersection` disk sizing.** The section is inferred to be made by a planar disk
    sized from the body's bounding box (`getEntityBox` + `sheetFromFaces`); the disk sizing rule
    is unknown, and tangent contact plus the order/orientation of the section edges are open
    (§8 table; §16.1a fixes only: a separated plane fails with code 2). Compare: section curves
    of a sphere/cylinder by an offset plane. Isolated in `manager::plane_intersection`; test
    `plane_intersection_disk_sizing`.
11. **Silhouette kernel tolerance and order.** The "at right angles" tolerance and the curve
    order live inside the kernel silhouette and edge-making routines (`ASMINTR232`); the API
    layer's checks and the two-stage zero-direction behaviour are settled (§8, §17 #30).
    Compare: silhouette curve sets and order on curved faces. Isolated in
    `kernel::silhouette_curves`; test `silhouette_tolerance_and_order`.
12. **Elliptical major-axis projection.** Whether a `majorAxisDirection` that is not perpendicular
    to the axis is projected or rejected is open (§8 table; §17 #30). Compare: a tilted
    direction on `createEllipticalCylinderOrCone`. Isolated in
    `manager::create_elliptical_cylinder_or_cone`; test `elliptical_axis_projection`.
13. **Ruled-surface matching.** The matching rule between two wires with different edge counts
    is open (§8 table; §17 #30). Compare: ruled surfaces from 2-edge and 3-edge wires.
    Isolated in `manager::create_ruled_surface`; test `ruled_matching_rule`.
14. **Outline tolerance clamping.** `createProjectedBodyOutline` passes `tolerance` unchanged
    (settled, §8 round 3); the negative-means-default rule (1/1000 of the bbox diagonal) and the
    1e-6 threshold live in the kernel call (`SMI_APPROX_OUTLINE::set_tolerance`). The recorded
    probes cannot distinguish internal clamping on a straight outline (§16.1a). Compare: a
    curved silhouette at tolerances across the threshold. Isolated in
    `manager::create_projected_body_outline`; test `outline_tolerance_passthrough`.
15. **Helix open conventions.** §8 records the quarter-turn endpoint (start
    (1,0,0) around a +Z axis through zero, pitch 1, .25 turn → (0,1,.25)) and
    the pitch-0 / turns-0 / turns-−1 rejections, but not the edge
    representation, the taper sign, negative pitch, the taper-reaches-the-axis
    turn or the on-axis start (§8 table: "check negative pitch and the turn
    where taper reaches the axis"). The crate builds the edge as a degree-1
    NURBS through a polyline approximation of the helix (256 samples per turn;
    the two ends exact, the interior chordal), tapers the radius by
    tan(taper_angle) per unit of axial rise from the start (a positive taper
    narrows as it rises), allows a negative pitch (the helix descends), and
    lets the radius continue linearly through zero where the taper reaches the
    axis; a start point on the axis leaves the angle reference direction
    arbitrary. Compare: the edge curve type and its sampling, taper fixtures,
    negative pitch and the on-axis start on `createHelixWire`. Isolated in
    `kernel::build_helix_wire`; test `helix_taper_limits`.
16. **Handle lifetime after manager operations.** Which temporary-body operations invalidate
    existing handles, and collection order after reopen, are open (§17 #21, #52). The recorded
    probe: disjoint intersection invalidates both handles. Compare: handle reads after each
    operation. Isolated in `manager`; test `handle_lifetime`.

17. **Zero-height `createBox` topology.** Only "zero height returns a body of zero volume"
    (§8 table) is recorded; the topology of the collapsed body is not. The crate collapses the
    box to its mid-plane rectangle: one planar face (normal +height), four edges, four
    vertices, one open shell. Compare: the six-face solid at a tiny positive height (1e−15).
    Isolated in `kernel::build_box`; test
    `create_box_zero_height_returns_a_zero_volume_sheet`.

18. **Sub-tolerance `createBox` dimensions.** The recorded `createBox` row covers only a zero
    length or width (code 3 on `box`); a positive dimension below the global point tolerance is
    not recorded. The crate's edge-validity rule rejects an edge curve whose ends coincide
    under the tolerance, so such a box fails with the geometry rejection (code 3) instead of
    building a degenerate solid. Compare: a tiny positive dimension (1e−15) with the other
    dimensions at 2. Isolated in `kernel::build_box`; test
    `create_box_sub_tolerance_dimension`.

21. **Pointed-cone apex topology.** §8 records that reversing the radius pair to (1, 0)
    produces a pointed cone (volume π, §16.1a) but not its topology. The degenerate-edge
    example in the edge table (the apex "edge" of a cone) suggests a zero-length pole edge at
    the apex. The crate places it as a degenerate edge (same vertex at both ends, stand-in
    curve) with one co-edge in its own loop of the side face; the body has two faces (side,
    base) and the shell still closes because a pole is exempt from the two-use rule. Compare:
    the pointed cone's entity counts and the apex representation. Isolated in
    `kernel::build_cylinder_or_cone`; test `create_cylinder_or_cone_pointed_cone_apex_pole`.

22. **Coincident-points null boundary.** §8 records "Coincident points: null" for
    `createCylinderOrCone`. The crate treats the null case as exact coordinate equality; a
    positive separation below the global point tolerance does not build either — the axis
    stays unnormalized and the geometry factories reject the non-unit normal (code 3), the
    same rejection as the sub-tolerance `createBox` dimensions. Whether the oracle's
    boundary is exact equality, tolerance-based null, or a rejected degenerate solid is not
    recorded. Compare: points 1e−15 apart — a solid, null, or a rejection. Isolated in
    `manager::create_cylinder_or_cone`; test
    `create_cylinder_or_cone_sub_tolerance_separation`.

23. **Elliptical radius edge cases.** §8 lists no radius rules for
    `createEllipticalCylinderOrCone` (unlike the circular primitive's recorded code-2
    rejections), and no pointed variant for a zero second major radius. The crate builds
    the end ellipses first, so every invalid radius — non-finite, ≤ 0, or a minor larger
    than the major — raises code 3 from the ellipse factory; a second major radius of 0
    fails instead of tapering to a point, and coincident points fail with the
    tolerance-zero axis (code 3). Compare: the radius edge cases and the pointed case on
    `createEllipticalCylinderOrCone`. Isolated in
    `kernel::build_elliptical_cylinder_or_cone`; test
    `elliptical_unrecorded_radius_cases`.

24. **Wire self-intersection semantics.** §8 records that
    `createWireFromCurves` fails self-intersecting input when
    `allowSelfIntersections` is false, but not what counts as a
    self-intersection or which error is raised. The crate treats a contact
    point that is a shared endpoint of both curves as a legitimate junction
    (chains succeed), every other contact — including a positive-length
    collinear overlap — as an intersection, raised as a code-3 validation
    failure for `curves`. Line-line and line-curve pairs are intersected
    exactly; other pairs go through a dense polyline approximation, so a
    tangential crossing of two curved curves can be missed. Compare:
    T-junctions, endpoint-sharing chains, overlaps, and tangencies on
    `createWireFromCurves`. Isolated in
    `kernel::build_wire_from_curves`; test
    `wire_self_intersection_semantics`.

25. **`createFaceFromPlanarWires` open conventions.** §8 records the
     concentric pair (radii 2 and 1) as one face with two loops and area 3π,
     the triple (radii 1, 2, 3) as the radius-one disk first then the annulus
     of area 5π with the inner loop listed first, and centre separations 1
     and 2 as raising 3; the rejection parameter names, the empty-input
     behaviour, the face-order tie-break, the multi-hole loop order, the
     tangency margin, the sampled extent rule, the self-crossing rejection and
     the double-sided marking are not recorded. The crate rejects non-closed,
     non-coplanar and self-crossing wires and overlapping wire pairs as code-3
     validation failures for `wireBodies`, gives the empty body for no wires,
     orders faces by descending nesting depth then input order, and has no
     double-sided representation (a divergence, not a pin). Compare: the
     recorded cases plus non-closed, non-coplanar, self-crossing and empty
     inputs. Isolated in
     `kernel::build_face_from_planar_wires`; test
     `face_from_planar_wires_open_conventions`.

26. **`booleanOperation` operand rejections.** §8 records the entry
     conditions and the three dispatches, but the M1 planar engine refuses
     operand classes it cannot represent: non-planar or curved faces, faces
     with more than one loop, and coplanar face pairs whose polygons
     overlap. The crate rejects these with code-2 internal errors
     (`boolean engine: ...`); Fusion's boolean handles curved and multi-loop
     operands routinely. Compare: differential confirmation of the fused
     result for a cylinder pair, a box with a through-hole face, and two
     boxes touching face to face. Isolated in the kernel's boolean engine;
     tests `boolean_engine_rejects_multiloop_faces` and
     `boolean_engine_rejects_coplanar_overlaps`.

27. **`createRuledSurface` section matching and operand classes.** §8
     records only the validation failures for `sectionOne`/`sectionTwo`;
     the matching rule between wires with different edge counts is UNCERTAIN
     there as well. The crate matches edges by index up to the smaller count
     and drops the surplus edges; the M1 engine takes straight section edges
     and refuses a curved section or a zero-length section with code-2
     internal errors (`ruled engine: ...`). Each matched pair becomes one
     bilinear NURBS face (the sections and the rulings as its boundary).
     Compare: the fused sheet for a circle pair, a three-vs-two edge pair and
     a degenerate section. Isolated in the kernel's ruled section; tests
     `create_ruled_surface_surplus_edges_are_dropped` and
     `create_ruled_surface_rejects_curved_sections`.

## File I/O (§8 `createFromFile` / `exportToFile`)

19. **SAT/SMT/SMB byte layouts.** The extension gate is settled (SMT, SMB, SAT, SAB;
    case-insensitive; existing files overwritten; other extensions fail with code 3; SAT/SMT
    cross-reading verified; first-line integer fields (700, 0, 2, 0) for SAT and (23200, 0, 3, 2)
    for SMT, §16.1a), but the record layouts are not settled in the translators feature map §6
    (no byte-level ASCII layout is recorded there). The crate implements the settled gate and
    error behaviour and pins the layouts; do NOT invent binary layouts. Also open: relative
    paths and mixed-entity-type order (§8 table; §17 #56). Compare: export/reimport round-trips.
    Isolated in the `file_io` module (the `manager::create_from_file` /
    `manager::export_to_file` surface); tests in `file_io::tests`.

28. **File-I/O error mappings.** §8 records the extension gate (code 3 for
    other extensions) and "null if the file cannot be read", but not the
    error objects the remaining cases raise. The crate maps: every read
    refusal — extension outside SMT/SMB/SAT/SAB, missing file, wrong
    first-line header, truncated or malformed record — to a code-3
    validation failure for `filename` (Fusion: null); an export to an
    extension outside `.sat`/`.smt` to the same failure; a body the layout
    cannot represent (M1: Plane/Cylinder/Cone/Sphere surfaces, Line/Circle
    edges; the ruled sheet's NURBS face and arc edges are refused) to a
    code-2 internal error (`file layout: unsupported ...`); a write failure
    to code-5 `OperationFailed` (Fusion: false); an empty body list to a
    zero-body file and `true`. Relative-path acceptance and mixed-entity
    order stay UNCERTAIN (entry 19). Compare: differential confirmation of
    the exception codes and texts. Isolated in `file_io`; tests in
    `file_io::tests`.

## Imprint (§8 `imprintOverlapBodies`)

29. **`imprintOverlapBodies` pairing, tolerance and operand classes.** §8
    records the four out arrays as parallel (index `i` of one array overlaps
    index `i` of the other) but not the pairing rule, the face reported per
    pair, or how `tolerance` applies. The M1 planar engine enumerates pairs in
    operand face-index order (body one's faces major, body two's minor); a
    transverse pair needs the planes' crossing line to span both polygons with
    a common span past the coincidence tolerance and the span midpoint inside
    at least one polygon (grazing contacts excluded); coplanar pairs are
    reported only with `imprintCoincidentEdges`. Each pair reports one cell per
    side — the first split cell whose centroid lies strictly inside the other
    operand, with the flag the first cell with a vertex on the other operand's
    boundary, else the face's first cell. `tolerance` replaces the kernel point
    tolerance (`1e-10`) as the coincidence threshold for a positive finite
    value; zero, negative and non-finite values select the default. The edge
    arrays report every pair of result edges with coincident segments —
    ungated by `imprintCoincidentEdges` — and a face-less operand gives a copy
    with empty arrays. Open: the pair order and the reported-cell choice
    against Fusion, the non-zero-tolerance semantics, and the
    touching/zero-volume and non-solid-operand cases. Compare: differential
    confirmation of the arrays' contents on the aligned-box probes. Pinned in
    `tests/uncertain.rs` (`imprint_pairing_and_tolerance_conventions`);
    settled behaviour in `manager::tests`.

## Conventions (§2)

20. **Undo-label counts (§2.3).** The temporary-manager operations run outside any document: no
    transactions, no undo labels (§8 preamble). The label table itself (§15.3) belongs to the
    document layer; whether each manager call would emit one label is open (§17 #34, #64).
    Compare: undo history around each operation. Isolated in `manager`; test
    `undo_labels`.
