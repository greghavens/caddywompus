# Unconfirmed behavior in cw-sketch

Each item below is the choice the crate makes where Fusion's behaviour is still open, or a
divergence it registers. Items whose behaviour is checked have active regressions; the remaining
choices are pinned by tests marked `#[ignore = "needs differential confirmation"]` that state
what to compare against Fusion.

1. **The `is2D` epsilon.** The point epsilon is checked: a point is 3D when `1e-6 < |z|`, so a
   point is 2D when its sketch-space z is within `1e-6` of zero, boundary inclusive —
   `entity::IS_2D_POINT_TOLERANCE`, covered by the active unit tests in `entity.rs`. The
   curve/spline epsilon is a coplanarity test against a runtime tolerance whose exact magnitude
   is not settled; the recorded fixture pins a line as 2D through z = 1.01e-6 and false at
   z = 1e-5 (the spec). The crate uses `entity::IS_2D_CURVE_TOLERANCE = 1.01e-6` (inclusive) —
   the tightest value consistent with the record; the band between the two recorded values is
   unrecorded. Splines test their control points (Fusion inspects control points for every
   spline, fixed splines included — a fixed spline's curve is its NURBS and its stored fit
   points are inert data). The runtime tolerance defaults to `1e-6` but can differ per
   context, so the recorded fixture band stands and the crate's choice is unchanged. Isolated
   in `entity.rs`; test `is2d_epsilon`.
2. **Legacy text `is2D` is a tolerance-based identity test. RESOLVED (checked).** Legacy text
   tests its placement matrix against the identity with a tolerance: for each of the four
   columns of the upper 3×4 block, the sum of that column's three squared cell differences
   must be ≤ `1e-12` squared, and the homogeneous last row is never compared; inequality is
   the negation. Multi-line and path text instead test plane coplanarity with the sketch X-Y
   plane. The crate mirrors the comparison (`entity::IS_2D_MATRIX_TOLERANCE`,
   `matrix_is_identity`); the previous exact-equality reading is refuted and its ignored pin
   replaced by the active regression `legacy_text_is2d_matrix_tolerance` in `entity.rs`.
   STEP 5 added the public text constructors (`SketchTextInput` + `Sketch::add_text`); the
   constructible identity case is pinned by `text::add_text_legacy_is_2d_at_origin`, and the
   perturbed-matrix arms stay struct-literal because the public creators compose only exact
   translation/rotation/mirror matrices — a perturbed placement matrix is not
   API-constructible (item 2's note, updated).
3. **U-39 — which point the midpoint constraint constrains. RESOLVED (checked).** The outcome
   depends on whether the midPoint input is a SketchPoint: raw input → Fusion makes a point at
   the line's middle and constrains it to the new line; a SketchPoint input → Fusion
   constrains the caller's point. Both branches create a MidPoint constraint (the same kind
   `GeometricConstraints.addMidPoint` creates). The crate matches: it constrains the point at
   the midpoint's location — the caller's point when the input was a handle, a fresh point
   otherwise. Active regression `midpoint_constraint_target` in `tests/uncertain.rs`.
4. **U-41 — an off-circle endPoint. RESOLVED (checked).** Fusion builds the circle from
   (centre, normal, |start − centre|), takes its closest point to the given end — the radial
   projection along the centre→end ray — and shares the caller's `SketchPoint` only when the
   computed point equals the given one within the tolerance; otherwise a fresh point is
   created at the projected position. The crate matches. Active regression
   `arc_end_off_circle_projection` in `tests/uncertain.rs`.
5. **U-88 — the order of mirror auxiliary points. Pin stands (annotated).** `mirror` returns
   the direct mirrors in input order, then every auxiliary `SketchPoint` it created (line
   endpoints, arc/circle centres, spline fit points, and so on). The order of the auxiliary
   points among themselves is U-88; the crate groups them per source entity, in input order.
   The per-kind auxiliary behaviour is checked (§6.6): a control-point spline mirror creates
   no auxiliary points (it carries no fit points; the crate reflects the control polygon
   without adding points), while a fitted spline's mirror returns the reflected fit points as
   auxiliary points — the crate matches both. Two of the three U-88 sub-questions are
   settled: direct mirrors come back in input order, and a repeated source point reuses its
   existing mirrored point instead of creating a second one. The crate's per-source-entity
   dedup (`aux_by_source` keyed by the source id) reproduces that sharing. What stays open:
   the order among the auxiliary points themselves and where the auxiliary tail is appended
   to the returned collection; the leftover-axis-on-failure sub-question (§6.6) is likewise
   untouched. Isolated in `Sketch::mirror`; test `mirror_auxiliary_order` (the open order) and
   the ignored in-crate pin `mirror_spline_no_auxiliary` in `sketch.rs` (the public API has
   no spline creator).
6. **U-32 — the order of split/trim results and the constraint kinds. Kinds RESOLVED
   (checked); the result order stays open.** Split: splitting a circular or elliptical arc
   adds a concentric constraint between the original and the new piece (when constraints are
   requested); a line split adds no constraint — existing constraints are only transferred.
   Trim: the end cuts tie a point at the cut — an existing SketchPoint or a fresh point — to
   the curve with a coincident constraint; the middle cut builds two new pieces and adds one
   constraint between them — collinear for a line, concentric for an arc — plus the
   original's constraint transfer. Trimming a closed curve adds a coincident constraint at
   each cut — the §22.6 fixture's two coincidences. The previous "coincident, tangent or
   smooth" premise is refuted: tangent/smooth belong to fillet/blend (items 17/18). The crate
   mirrors these kinds: split adds Concentric for arcs and nothing for lines; a middle line
   cut adds Collinear between the two pieces (a single-piece cut keeps the per-piece
   Coincident stand-in — collinear needs two curves); end cuts and the circle trim keep
   Coincident (the reference ties a point at the cut; the crate ties the curve to its cutter
   — it creates no point entity). Active regression `split_and_trim_constraint_kinds` in
   `tests/uncertain.rs`. What stays open is the result order: for a non-closed split the
   original is trimmed in place and the new curve is created separately, so the order of the
   returned collection is not settled and remains U-32. Isolated in `Sketch::split` and
   `Sketch::trim`; order pins `split_result_order_and_constraint` and
   `trim_result_order_and_constraint`.
7. **Spline splits are a divergence. Pin stands (annotated).** Splitting a spline does not
   keep the original in Fusion — two new splines replace it (start→split first, then
   split→end), the constraints are transferred (no new constraint is added) and the original
   is deleted — but the crate builds no splines, so a spline split returns an empty result.
   Differential confirmation of the rebuild is the only path to closing it. Isolated in the
   spline branch of `Sketch::split`; pinned by the ignored unit test
   `spline_split_is_divergence` in `sketch.rs` (the public API has no spline creator).
8. **Arc trim boundaries are a divergence. Pin stands (annotated).** `trim` computes
   boundaries from intersections with line and circle curves only; an arc target is returned
   with an empty result (the arc boundary computation is not implemented). Fusion does trim
   arcs — the end cuts trim the arc in place and the middle cut builds two new pieces tied by
   a concentric constraint — so the divergence is real and stays registered. Isolated in the
   arc branch of `Sketch::trim`; test `arc_trim_is_divergence`.
9. **Mirrored copies get fresh flags. Pin stands (annotated).** The exact flag values a mirror
   copy carries are DT; the crate gives copies the fresh-geometry defaults (visible, not fixed,
   not a reference, not construction, not projected) rather than the source's flags. Nothing
   recorded about the mirror sets the copies' flags, so no reference counterpart exists to
   check against; differential confirmation is the only path. Isolated in `Sketch::mirror`;
   test `mirror_copies_get_fresh_flags`.
10. **Mirror symmetry constraints attach at entity level. Pin stands (annotated).** For lines,
    Fusion's symmetry constraints attach to the endpoint `SketchPoint`s (§6.6, recorded); the
    crate models the pair at entity level — the constraint references the original curve and
    its mirror. Fusion adds one symmetry constraint per source→mirror pair; the
    point-vs-entity attachment question is answered for lines by the recorded §6.6 line
    (endpoint points). Isolated in the constraint push in `Sketch::mirror`; test
    `mirror_symmetry_attaches_to_curves`.
11. **Mirror check failures. RESOLVED (checked).** Every §6.6 mirror check fails the whole call
    with code 3 (`BadApiCallError`) and an empty result; the null-mirrorLine check has its own
    message rather than the generic null-argument one, and each other check reports its own
    message through `SketchError::MirrorInput` (the crate's own wording). Fusion validates the
    entries in input order before resolving the axis, so a simultaneous entry-and-axis fault
    reports the entry error. Isolated in `SketchError::message`; active regression
    `mirror_check_codes_and_messages` in `tests/uncertain.rs`.
12. **The point-resolution checks. RESOLVED (checked).** A point argument that does not resolve
    to a point of the sketch fails with code 2 (`InternalValidationError`), one check per
    creator argument. The crate keys each check by the argument (`start_point_unresolved`,
    `center_point_unresolved`, …) in the `InternalValidation` arms of `SketchError::message`;
    active regression `point_check_keys` drives a real creator path (a handle naming a deleted
    point) in `tests/uncertain.rs`.
13. **Spline trims are a divergence. Pin stands (annotated).** `trim` computes boundaries
    from intersections with line and circle curves only: a spline target never finds a
    boundary, so it is deleted with an empty result (the no-intersections case), and a spline
    as a cutter is ignored. Fusion computes spline boundaries and rebuilds the trimmed spline:
    it trims the spline's ends, rebuilds the pieces, transfers the constraints (no new
    constraint) and deletes the original, as split does. The crate cannot build splines, so
    the divergence stands. Isolated in `Sketch::trim` and `Sketch::boundaries_for`; pinned by
    the ignored in-crate test `spline_trim_is_divergence` in `sketch.rs` (the public API has
    no spline creator). The related active test
    `trim_new_kinds_deletes_original_and_returns_empty` covers the ellipse, elliptical-arc and
    conic targets; the arc-target divergence is registered separately (item 8).
14. **Polygon duplicate-constraint error. RESOLVED (checked).** The §22.1 fixture — two calls
    with the same inscribed constraint leave one polygon and the second reports a duplicate
    constraint — is checked end to end: Fusion refuses a polygon constraint whose type matches
    an existing one and whose references include every input reference (the existing
    constraint carries one more reference than the input, the centre); the add fails code 3
    with a message naming the duplicate, and the failed add leaves nothing behind (the fixture
    leaves one polygon). The previous "code 2" reading is refuted — the crate raises a code-3
    error (`InvalidGeometry("polygon_duplicate_constraint")`) and aborts before pushing
    entities. Fusion decides by object identity; the crate's fresh entities per call can never
    match by identity, so the crate detects the duplicate by exact geometric identity of the
    line chain (the centre excluded, as in the reference's input). Active regression
    `polygon_duplicate_constraint_error` in `tests/uncertain.rs`.

15. **Fitted-spline degree validation. RESOLVED (checked) — the premise was stale.** Fusion's
    fitted-spline API has **no degree parameter**: it takes only the fitPoints collection and
    validates the collection, not a degree. The previous entry described a degree-taking API
    and a fitting step the crate does not have. Checked behaviour: a null collection → code 3;
    fewer than two items → code 3, before the entries are inspected; a null/invalid entry in a
    collection of two or more → code 3 with a per-entry error. The crate's
    `add_fitted_spline` takes no degree, matches all three failures (in its own wording), and
    checks the count before the entries too (it previously inspected entries first, so a
    one-item invalid collection returned the per-entry error instead of the length error).
    The null-collection case is not expressible in the crate's slice API; an empty slice
    takes the same length-error path an empty collection does. The stored degree is 3 and the
    fit points are kept as-is — the reference's interpolation is not modelled (a documented
    simplification). Active regression `fitted_spline_length_and_entry_errors` in
    `tests/uncertain.rs`.

16. **Conic rho range. RESOLVED (checked).** Fusion rejects `rho <= 0.0 || 1.0 <= rho` with
    code 3 — the strict open interval (0, 1) around the §8.7 reading. The crate's
    `InvalidArgument("rhoValue")` fails with the same code (the previous register text's
    `InvalidParameter` reading was stale). One hardening divergence: the crate additionally
    rejects non-finite rho — the reference's two comparisons are both false for NaN, so the
    reference lets NaN through. Active regression `conic_rho_boundaries` in
    `tests/uncertain.rs`.

17. **Fillet constraint set and trim details. RESOLVED (checked).** For a line-line pair Fusion
    computes the corner, trims each input (the corner-side end is replaced by the tangency
    point, keeping the hint side; trims or extends as needed), then adds two point-on-curve
    constraints, one per tangency point. The spec records the result as two tangencies
    (§22.1, U-42 resolved for the tested pairs) and Fusion never adds a radius dimension. The
    §22.1 fixture (A=(1,1), B=(5,1), D=(5,4); fillet AB,BD hints A,D r=0.2) trims AB to
    (1,1)→(4.8,1) and BD to (5,1.2)→(5,4), centre (4.8,1.2); the crate matches (active
    regression `fillet_line_line_trim_and_tangents`). Divergences: (a) the crate records
    curve-level Tangent pairs rather than the reference's point-on-curve constraints; (b) the
    crate rejects non-line-line pairs with `InvalidGeometry("fillet_failed")` where Fusion
    computes line-arc, arc-arc and spline-plus-any pairs and rejects everything else with
    code 3; (c) the trim rule (replace the corner-side endpoint) is checked on §22.1 only.
    The previous register text's premises were stale: the crate added no constraints at all
    and its trim was a no-op (stub side-ids returned entity 0).

18. **Blend-curve geometry, trims, and G2 constraint type. RESOLVED (checked) — the crate's
    blend is a registered stub, and the reference produces a spline, not an arc.** Fusion
    builds the blend as a constrained spline (the API's return type is `SketchFittedSpline`)
    and adds one curve-continuity constraint per end — no trims. Under G1 the two tangent
    magnitudes are equalized; the curvature constraint is added only under G2, and the handle
    scale is a tenth of the end-to-end distance; the spec's U-49 resolution records the G2
    result as two smooth constraints, and §22.1's default blend adds two tangencies. All
    failure modes are code 3: a null curve or point, the same curve twice, a foreign curve, a
    closed curve, an uncomputable blend. The crate's `add_blend_curve` is an always-Err stub:
    it validates the points and both curves (a missing curve →
    `InvalidParameter("firstCurve")`; the same curve twice →
    `InvalidGeometry("blend_curves_must_differ")`; a closed kind →
    `InvalidGeometry("blend_failed")`) and then rejects every otherwise-valid pair with the
    solver-failure error, adding no entities or constraints. The previous register text's
    premises were stale: the crate models no tangent arc and adds no Smooth constraints (the
    stub adds nothing); when the solver lands it must build a spline and add the continuity
    constraints, not an arc. Active regression `blend_curve_validation_and_stub` in
    `tests/uncertain.rs`.

19. **§11.2 kind-gate rejections.** The §11.2 add* kind gates are checked as code-3 failures
    (`addConcentric` rejects a non-circle-family entity; `addEqual` rejects mismatched kinds;
    `addPerpendicular2` rejects an unsupported curve kind), but which argument each failure
    names is not recorded. The creators use the keys `"not_a_line"`,
    `"unsupported_curve_kind"`, `"kind_mismatch"` and `"entity_not_a_curve"`; differential
    confirmation should check the failing call. The null-argument failures use
    `InvalidParameter(<name>)`, as the §8 creators do; the §11.2 names are added to the
    `message()` table on that convention. Pinned by `constraint_rejection_strings_unconfirmed`
    (ignored, `constraint_creators.rs`); the crate's current behavior is guarded by the active
    tests in the same module.

20. **Constraint creators record without moving geometry.** Creating a constraint runs the
    solver in the reference, so geometry moves to satisfy it (§11.2; which entity moves is
    U-63, and API-created constraints solve with no temporary grounding — §11.2 [S]). The
    crate's sketch layer has no solver, so the add* creators only record the constraint and
    the geometry stays put. Pinned by `constraint_creators_record_without_moving_geometry`
    (ignored, `constraint_creators.rs`), which states the comparison; when the solver lands,
    the creators must solve (and the pin must be re-run against the reference's moved
    geometry).

21. **PointOn/OnSurface/Axis/Lock have no API producer.** The four re-added variants have no
    API class and no `add*` member in Fusion's public API: there is no `addEndpointOnCurve`,
    `addPointOnCurve`, `addPointOnSurface`, `addAxis` or `addLock` (closest real members:
    `addCoincidentToSurface`, `addPerpendicularToSurface`); §11.2 records that there is no
    API to create a fix constraint and that `SketchEntity.isFixed` is used instead (the
    crate's entities carry `is_fixed`); the OnSurface family (`addCoincidentToSurface`,
    `addLineOnPlanarSurface`, `addLineParallelToPlanarSurface`,
    `addPerpendicularToSurface`) all take a `Base` surface (BRepFace or ConstructionPlane) the
    crate has no representation for, so `OnSurface` records the point only. PointOn is the
    point-on-curve kind of item 17's fillet. The record shapes are inferred from the lost WIP
    and the public class names; differential confirmation should replace them. Active
    regression `creator_less_variants_report_their_entities` guards the `entities()` wiring;
    pinned by `lost_variant_shapes_are_inferred` (ignored, `constraints.rs`).

22. **Pattern expression quantities are unevaluable.** §12.1's quantity/distance properties
    are `ValueInput` (numeric or expression); the reference evaluates expressions through its
    parameter table, which this crate has no representation for, so `ValueInput::Expression`
    fails code 3 at apply time (`InvalidArgument`). §22.3 records that a quantity of 2.5 is
    kept as given yet yields three instances, which is ambiguous whether 2.5 is stored as an
    expression or a value; the crate stores what the caller passes and evaluates a real with
    `ceil` (§22.4: 2.5 → 3 instances). §22.4's "2 mm" unit rejection is unrepresentable in a
    unitless `f64`. The §11@1661 null-input rejection of `addRectangularPattern` is likewise
    unrepresentable (the input is passed by reference). Pinned by
    `pattern_expression_quantities_are_unconfirmed` (ignored, `patterns.rs`).

23. **The extent-mode step is inferred.** §12@454 records only that in Extent mode the distance
    spans the first to the last instance; nothing records how the span converts to a pitch.
    The crate infers step = extent/(n−1) for quantity n > 1 (n ≤ 1 creates no copies on that
    axis). Pinned by `pattern_extent_step_is_inferred` (ignored, `patterns.rs`).

24. **The default perpendicular's sign and extrapolated apply rules.** §12.1: a null direction
    two means the perpendicular to direction one; the sign of that perpendicular is not
    recorded. The crate uses the in-plane CCW perpendicular (Z × direction one). Extrapolations
    registered under the same item: (a) an unset quantityOne/distanceOne fails code 3 at apply
    time — §22.4's checked rule is the mirror one (unused direction two gets quantity 1 and
    distance 0 parameters, implemented); (b) symmetric offsets for n ≤ 2 follow the
    −floor((n−1)/2) rule extrapolated from the n = 3 (§22.6) and n = 4 (§22.4) evidence.
    Pinned by `pattern_default_perp_and_small_symmetric_are_unconfirmed` (ignored,
    `patterns.rs`).

25. **Pattern copies' flags, point references and hidden instances.** §12.2 records that
    `createdEntities` are instance copies only; the crate gives copies fresh flags (the mirror
    precedent, `mirror_copies_get_fresh_flags`) and empty point references. Suppressed
    instances (§12.1: a true entry hides its instance) are created hidden
    (`is_visible = false`) and omitted from `createdEntities` (§22.6 pins the omission without
    reordering); whether Fusion keeps the hidden geometry in the sketch document at all is not
    recorded. Pinned by `pattern_copy_flags_and_hidden_instances_are_unconfirmed` (ignored,
    `patterns.rs`).

26. **§12 rejection arguments are unconfirmed.** The §12 setters' rejections are checked as
    code-3 failures (§12.1, §22.3, §22.4, §22.6) but which member each names is not recorded.
    The crate reports null → `InvalidParameter(<name>)` and value rejection →
    `InvalidArgument(<name>)`, with `_` fallback arms in `message()`. Pinned by
    `pattern_rejection_strings_unconfirmed` (ignored, `patterns.rs`).

27. **The zero-step collapse of direction two is extrapolated.** §22.5 records that a real
    step of 0 makes the recorded quantity become 1 with no copies created — checked for
    direction one only. The crate applies the same collapse to direction two. Pinned by
    `pattern_step_zero_direction_two_collapse_is_extrapolated` (ignored, `patterns.rs`).

28. **Unsupported offset curve variants are rejected.** §22.5 records that Fusion offsets
    splines (§8.9: offsetting a spline produces a SketchControlPointSpline with a hidden
    frame and zero listed controls and frame lines); ellipses, elliptical arcs and conics are
    offsettable too. The crate has no offset algorithm for them in cw-geom/cw-nurbs, so those
    variants fail at apply time with a code-3-family error rather than produce silently wrong
    geometry. Exactly supported: Line (translate by d · right-of-flow), Arc/Circle (radius + d,
    same center/normal/reference/angles). Pinned by
    `offset_unsupported_variants_are_rejected` (ignored, `offsets.rs`).

29. **The arc offset direction is extrapolated; normal-parallel lines are undefined.** §13.1
    records that a closed circle or ellipse always flows CCW, so a positive offset is outward
    (radius + d); the crate applies the same outward rule to arcs, which travel CCW about
    their stored normal. A line parallel to the sketch normal has no in-plane perpendicular
    (direction × Z vanishes), so the offset direction is undefined; the crate rejects it
    (unreachable in a 2D sketch, kept as a guard). Pinned by
    `offset_arc_direction_is_extrapolated` (ignored, `offsets.rs`).

30. **Zero distance, self-intersections and the children's flags.** §13.1 records zero
    distance and self-intersecting results as unresolved in the reference (U-70); the crate
    allows a zero distance (children coincide with the parents) and does not detect
    self-intersecting results. §13.2 does not record the children's entity flags: the crate
    gives them fresh flags (the mirror/pattern precedent) and empty point references. The
    record's `dimension` member (SketchOffsetCurvesDimension, or null after the user deletes
    it) is unrepresentable until the §10 dimension step; the record omits it (reported, not
    pinned). Pinned by `offset_children_are_fresh_flags` (ignored, `offsets.rs`).

31. **The vanish failure's error type is unconfirmed.** §13.1 checks that an offset in which a
    curve vanishes (arc/circle radius non-positive after the offset) fails when
    `isTopologyMatched` is true, but the exact error type is not recorded. The crate maps it
    to `InvalidGeometry("offset_curve_vanished")` ("Offset curve vanishes"). With
    `isTopologyMatched = false` such curves drop from the child list and the parents are kept
    (§13.1: the result may then have fewer segments). Pinned by
    `offset_vanished_curve_strings_unconfirmed` (ignored, `offsets.rs`).

32. **Chain children are offset per curve; corner handling is unevidenced.** §13.1's
    per-curve counterpart rule (`isTopologyMatched` guarantees each input curve's own
    counterpart in the same sequence) supports offsetting each curve by its own
    right-of-flow vector; a corner between two end-connected curves therefore has a gap,
    not a miter joint. Fusion's miter-vs-per-segment behavior is not recorded. Pinned by
    `offset_chain_children_are_per_curve` (ignored, `offsets.rs`).

33. **linkOffsets stores independent sides.** §13.3/§22.5: with `linkOffsets = true` the
    second side's parameter is created with an expression that negates the first side's
    parameter; the crate has no parameter table (§10 is a later step), so both sides are
    stored independently and the flag records the caller's intent only. Pinned by
    `offset_link_offsets_stores_independent_sides` (ignored, `offsets.rs`).

34. **§13 rejection arguments are unconfirmed.** The §13 rejections are checked as code-3
    failures (§13.3: null/empty curves array, null/non-curve or foreign-sketch entries, null
    or unevaluable offset, null input, a dimensionPoint not on any input curve; the retired
    addOffset's null curves/offset/basePoint family) but which argument each names is not
    recorded. The crate reports null → `InvalidParameter(<name>)` and value rejection →
    `InvalidArgument(<name>)`; null/foreign entries are unrepresentable in Rust (owned
    values). Pinned by `offset_rejection_strings_unconfirmed` (ignored, `offsets.rs`).

35. **§6.4 projection/inclusion/intersection result flags.** §6.4's working assumption:
    linked results of project, project2(isLinked=true), include, intersectWithSketchPlane
    and projectCutEdges carry `isReference=true`, `isLinked=true`, `referencedEntity`
    giving the source. U-21 is resolved (§22.1): the result flags follow the linking
    boolean — both false on project2 with linking disabled. The crate models the flags as
    `is_reference = is_projected = is_linked` (the stored `is_projected` flag is the
    crate's `isLinked` stand-in; `referencedEntity` is unrepresentable — no source entity
    table), projected copies carry empty `point_refs`, and a batch is validated whole
    before any entity is created (atomic). An empty project2 fails code 3 (§22.3).
    Returned entities follow input order for single-result-per-input calls; the order of
    multi-result inputs and the include/intersect flag values are U-22. Pinned by
    `project2_multi_result_order_unconfirmed` (ignored, `helpers.rs`).

36. **project2/include reject SketchText.** §6.4 lists the sketch-side inputs as sketch
    **curves and points** (whether SketchText is accepted is U-21 — unrecorded beyond the flag
    resolution). The crate rejects a text entry with code 3 (`project_unsupported_entity`).
    Pinned by `project_text_acceptance_unconfirmed` (ignored, `helpers.rs`).

37. **project2 rejects non-planar non-line curves.** Points and lines flatten onto the
    sketch plane (z = 0 — projection of a point/line is exact). Every other curve variant
    must already be 2D (`is2d`) and is copied unchanged; a tilted circle/ellipse/spline is
    rejected with code 3 (`project_curve_not_in_plane`) rather than approximated — Fusion's
    flattening of tilted geometry (e.g. a tilted circle to an ellipse) is not recorded.
    Pinned by `project_nonplanar_geometry_unconfirmed` (ignored, `helpers.rs`).

38. **intersectWithSketchPlane models the SketchCurve line arm only.** A line not parallel
    to the plane contributes its crossing point (snapped to z = 0) as a new linked point;
    a line parallel to the plane contributes nothing — an in-plane line lies in the plane
    and the crate records no new geometry for it (Fusion may contribute the curve itself
    or its endpoints); every other curve kind is rejected with code 3
    (`intersect_unsupported_curve`). The BRep and construction-entity arms are registered
    absent (item 39). An empty result is legitimate (§6.4). Pinned by
    `intersect_in_plane_curve_unconfirmed` (ignored, `helpers.rs`).

39. **Absence register: §6.4's BRep/construction-entity surface.** `projectCutEdges`
    (BRepBody section), `projectToSurface` (faces + SurfaceProjectTypes) and the
    `intersectWithSketchPlane` arms taking BRepBody/BRepFace/BRepEdge/BRepVertex/
    ConstructionPoint/ConstructionAxis/ConstructionPlane need the B-Rep and
    construction-plane models; cw-sketch depends only on cw-math/cw-geom and registers
    these arms absent rather than importing them. The retired `project` is present
    (delegates to `project2` with linkage). No differential pin: the APIs are absent from
    the crate's scope, not unconfirmed conventions.

40. **Text placement composition under `move`.** §6.5 records that `move` is also the
    supported way to move and rotate text, but not how the placement updates. The crate
    composes the transform in front of the stored placement (legacy text:
    `placement' = transform · placement`; multi-line/path text: the plane's origin moves
    as a point, its normal as a vector). Fusion's composition order (and whether a
    placement plane's normal is renormalised) is not recorded. Pinned by
    `text_placement_composition_unconfirmed` (ignored, `sketch.rs`).

41. **§6.5 rejections and check order.** The §6.5-specific code-3 failures — null/non-similarity
    transform, null/non-finite referencePoint, non-positive scaleFactor, `SketchText`/fixed
    scale entries, nothing left, degenerate transform result — use the crate's own messages;
    the mirror messages are reused where the check shape matches a §6.6 mirror check (empty
    collection, null entry, foreign entry). The recorded check order for `scale` is by check
    kind, while the crate checks per entry within one pass — a mixed bad collection reports
    the first entry's failure, not the first kind's. Null collections/transforms are
    unrepresentable in Rust (owned values). Pinned by
    `scale_check_order_and_strings_unconfirmed` (ignored, `sketch.rs`).

42. **Fixed spline weights under a transform.** `move`/`copy` transform a fixed spline's
    control and fit points but keep its degree, knots and stored weights unchanged — the
    stored NURBS data is kept as-is except the points. Fusion's treatment of a rational
    spline's weights under a move (weights carried, rescaled, or the curve re-approximated) is
    not recorded. Pinned by `fixed_spline_weights_unchanged_unconfirmed` (ignored,
    `sketch.rs`).

43. **`copy` constraint validity and entity flags.** §6.5 copies the constraints and dimensions
    among the copied entities when they stay valid under the transform (a horizontal
    dimension is dropped if the transform rotates). Every geometric-constraint kind the crate
    carries is similarity-invariant, so the crate copies them all whenever every referenced
    entity is copied; dimensions are §10 and not represented yet, so the dimension arm is
    unrepresentable rather than dropped. The copies keep the originals' flags
    (construction/reference/visible/fixed/centerline), and point references remap to copied
    points (a reference to a point that was not copied is dropped — no dangling references).
    Pinned by `copy_constraint_validity_under_transform_unconfirmed` (ignored, `sketch.rs`).

44. **`findConnectedCurves` chain order with two continuations.** The result is recorded as
    being in connection order; §22.1 pins the junction case (a three-way branch returns only
    the seed). For a chain with continuations at both ends of the input, the crate's order —
    the input first, then the start endpoint's direction, then the end endpoint's — is not
    separately recorded. Visited curves are never re-entered (a cyclic chain returns each
    curve once). Pinned by `find_connected_curves_chain_order_unconfirmed` (ignored,
    `sketch.rs`).

45. **`move` does not solve constraints (U-24 divergence).** §22.3 measured a successful
    partial motion with a fixed line: Fusion's solver enforces the existing constraints
    during the move, so a forbidden move fails or is limited. The crate records the
    geometry edit without solving — every usable entry moves in full, the record-
    without-moving divergence of the constraint creators. Pinned by
    `move_partial_motion_under_constraints_unconfirmed` (ignored, `sketch.rs`).

46. **Bulk state setters skip non-curve entries.** `setConstructionState`/
    `setCenterlineState` take `vector<SketchCurve>`/`vector<SketchLine>` in Fusion's API, so
    a non-curve entry cannot reach them; the crate's id-based collection cannot distinguish
    the families and skips a non-curve or unknown id instead of failing. An empty
    collection is a no-op. Pinned by
    `set_state_non_curve_entries_skipped_unconfirmed` (ignored, `sketch.rs`).

47. **Absence register: §6.5's document-level surface.** `redefine` (with its
    redefinition-allowed check), `compute` (re-runs the degrees-of-freedom evaluation),
    `deleteMe` (timeline entry deletion, derived-sketch refusal), `saveAsDXF` and `importSVG`
    all act through the timeline/document layers, which cw-sketch does not model (geometry
    record only). The crate registers these absent rather than stubbing them. No
    differential pin: the APIs are absent from the crate's scope, not unconfirmed
    conventions.

48. **The retired `Sketch.offset`'s side convention.** The spec records the side only as the
    side `directionPoint` indicates (§6.5@738) — no formula. The crate takes the direction
    point's side of the FIRST input curve's flow (a line's right-of-flow; an arc/circle's
    radial side — farther than its radius = outward), which is well-defined only when the
    chain is seed-dominated by the first curve; multi-curve chains and non-line arcs are not
    checked. Pinned by `retired_offset_side_unconfirmed` (ignored, `offsets.rs`).

49. **The retired `Sketch.offset`'s offset-0 distance.** With `offset` 0 or omitted the
    distance comes from the direction point (§6.5@738) — the recorded rule, but not its
    formula: the crate takes the direction point's minimum distance to any input curve
    (line segments clamp, arcs fall back to endpoints outside the sweep, circles use the
    in-plane radial distance; the unsupported variants are not measured). The
    zero-distance case (the direction point on the chain) gives a zero-distance offset
    — Fusion's behaviour there is not recorded. Pinned by
    `retired_offset_zero_distance_unconfirmed` (ignored, `offsets.rs`).

50. **The retired members' null-vs-empty conflation.** Fusion distinguishes a null array
    (code 3) from an empty one (code 2 for `Sketch.offset`, code 3 for the retired
    `addOffset`); the crate's slice input cannot carry null, so every empty input models the
    empty arm and the null arms are listed in the doc comments. The per-entry
    foreign/non-curve arms of the retired `addOffset` are unrepresentable through value-based
    inputs (the §12.1 precedent). Pinned by `retired_offset_null_empty_conflation` (ignored,
    `offsets.rs`).

51. **The §9 text inputs' rejection arguments.** §9.2 records the code-3 rejections
    (createInput/createInput2: null text or `height ≤ 0`; the angle setter outside
    `[0, 2π]`) but not which argument each names; the crate reports
    `InvalidArgument("height")` and `InvalidArgument("angle")`. Pinned by
    `text_rejection_message_strings_unconfirmed` (ignored, `text.rs`).

52. **`setAsMultiLine`'s point rejection and alignment tolerance.** §9.2 records code 3 for a
    null/invalid corner or diagonal, an alignment outside its enum, or a diagonal
    axis-aligned with the corner; the alignment tolerance is not recorded. The crate uses its
    own `InvalidGeometry` message and an `f64::EPSILON` axis-alignment test. Pinned by
    `multi_line_point_rejection_message_unconfirmed` (ignored, `text.rs`).

53. **The legacy text placement matrix's composition.** §9.1/§9.2 record the retired
    position (X-Y, z forced 0), the angle (0 ≤ angle ≤ 2π) and the two flips; the matrix
    composition order (translate ∘ rotate ∘ mirror) and the flips' effect are the crate's
    reading. Only the identity case (defaults at the origin) is pinned by the active
    `text::add_text_legacy_is_2d_at_origin`. Pinned by
    `legacy_matrix_composition_unconfirmed` (ignored, `text.rs`).

54. **The `createInput2` without-definition behaviour.** §22.2 checked code 2 for a
    `createInput3` input without a `setAs*` definition; §9.1 also requires a definition for
    `createInput2`, and the crate models both identically (code 2,
    `InternalValidation("missing_text_definition")`), but the `createInput2` arm is not
    recorded. Pinned by `create_input2_without_definition_code_2_unconfirmed` (ignored,
    `text.rs`).

55. **Path text's `is2D` and path association.** §9.3 records `is2D` only for the legacy
    identity test and the plane-coplanarity test; the crate's `PathText` entity has no path
    field and an unset plane, so its `is2D` reads false, and Fusion's path-text `is2D`
    behaviour is not recorded. The path itself is kept on the `TextDefinition` (the entity has
    no path field — absence registered with the §6.4 BRep precedent). Pinned by
    `path_text_is2d_unrecorded` (ignored, `text.rs`).

56. **The §10 dimension creators' rejection errors.** §10.1 records the failure modes
    (unsupported entity types fail code 3; the over-constraint fixture of §22.1 fails code 3)
    and §22.1 records code 2 for an elliptical arc in the ellipse-radius creators, but not
    which error each reports; the crate uses its own `InvalidGeometry` messages ("Dimension
    would over-constrain the sketch", "Dimension curve geometry is degenerate", the kind-gate
    messages) and `InternalValidation("ellipse_required")`. Pinned by
    `dimension_creator_message_strings_unconfirmed` (ignored, `dimensions.rs`).

57. **The orientation measurement's absolute value.** §10.2 records the three orientations
    (Aligned/Horizontal/Vertical) but not the measurement's sign: the crate measures
    Horizontal as |Δx| and Vertical as |Δy| (Aligned is the full point-to-point distance),
    so reversed point order gives the same value; the signed reading is unconfirmed.
    Pinned by `orientation_measurement_absolute_unconfirmed` (ignored, `dimensions.rs`).

58. **The angular dimension's quadrant selection.** §10.2 records that the text position
    selects which of the 4 angles is dimensioned at creation, but not the selection
    mechanics; the crate records the unsigned angle between the lines' directions (rad, in
    `[0, π]`) and does not model the quadrant selection (the text position is stored but
    inert for the value). Pinned by `angular_quadrant_unrecorded` (ignored,
    `dimensions.rs`).

59. **The concentric-circle dimension's gap convention.** §22.1 records that concentric radii
    2 and 3 give a parameter value of 1 in both driving and driven mode, but not the
    order/sign convention or a concentricity check; the crate takes |r_one − r_two| and does
    not enforce concentricity (a non-concentric pair records the gap). Pinned by
    `concentric_gap_absolute_unconfirmed` (ignored, `dimensions.rs`).

60. **The tangent-distance measurement formula.** §10.2 records the two side flags
    (`isCloseToEnityTwo`/`isCloseToEnityOne`, the first ignored for a point/line
    `entityOne`) but not the measurement; the crate reads `|d − s₂·r₂ − s₁·r₁|` with `d`
    the reference-to-centre distance and `s = +1` for a near-side tangent (the `r₁` term
    only when `entityOne` is a circle/arc; a line `entityOne` references its start point).
    Pinned by `tangent_distance_formula_unconfirmed` (ignored, `dimensions.rs`).

61. **The duplicate-driving check's scope.** §22.1 records the concentric fixture only
    (repeating a driving dimension fails code 3; a driven one allows a subsequent driving
    one); the crate generalises it to every creator: an existing **driving** dimension with
    the same kind and the same unordered entity pair (orientation-sensitive for `Linear`)
    fails code 3, driven duplicates always record. The generalisation and the orientation arm
    are the crate's reading; the tangent-side flags are creator params only (§10.3 records no
    flag member), so two tangent dimensions on the same pair always collide when both drive.
    Pinned by `duplicate_check_scope_unconfirmed` (ignored, `dimensions.rs`).

62. **The driven dimensions' set errors and the toggle re-check.** §10.1 records that a driven
    dimension's `value` is read-only but not which error an edit reports; the crate fails
    code 3 with `InvalidArgument("dimensionValue")`. The `isDriving` setter's duplicate
    re-check (setting true fails when another driving dimension carries the same signature)
    is the crate's solver-free reading. Pinned by
    `driven_toggle_and_value_messages_unconfirmed` (ignored, `dimensions.rs`).

63. **The `isDeletable` default.** §10.1 records the `isDeletable` member but not what
    makes it false; every crate dimension is created deletable and
    `Sketch::delete_dimension` removes it (clearing any [`OffsetConstraint`] link that
    points at it — §13.2's null arm). Pinned by `is_deletable_default_unconfirmed`
    (ignored, `dimensions.rs`).

64. **The offset dimensions' defaults.** §13.2 records that the offset creators make a
    SketchOffsetCurvesDimension automatically (it has no creator of its own) but not its
    properties; the crate creates it driving, with the signed offset as its value and the
    input's `dimensionPoint` as its text position (the origin when null). The §13.3
    attribution of dimension creation to `addOffset2`/`addTwoSidesOffset` only leaves the
    retired `addOffset`/`offset` paths without a dimension (§13.2's null arm). The
    SketchOffsetDimension-after-deletion arm is unconstructible (the OffsetCurves dimension
    cannot become an offset dimension; deleting the dimension nulls the link instead). Pinned
    by `offset_dimension_defaults_unconfirmed` (ignored, `dimensions.rs`).

65. **The dimension kind gates' tolerances.** §10.2 records the parallel-line requirement
    for the offset and linear-diameter creators but not the parallelism tolerance or the
    degeneracy threshold; the crate uses a scale-relative `f64::EPSILON` cross test and
    `SketchLine::is_zero_length` (the global point tolerance). Pinned by
    `kind_gate_tolerances_unconfirmed` (ignored, `dimensions.rs`).

66. **Entity deletion's effect on dimensions.** The store's dangling-reference invariant
    (a deleted entity leaves no dangling references behind) is extended to the dimensions
    store: deleting an entity a dimension dimensions removes the dimension; Fusion's
    behaviour is not recorded. `OffsetCurves` dimensions reference offset constraints, not
    entities, so entity deletion never removes them. Pinned by
    `entity_deletion_removes_dimensions_unconfirmed` (ignored, `dimensions.rs`).

67. **The profile enumeration order.** §22.4/§22.5 fixtures record the observable order of
    `Sketch::profiles` output for concentric and nested circle sketches, but the rule itself
    is an engine-side reading: minimum entity id among a profile's outer-loop curves as the
    primary key, profile area as the tie-break, discovery order otherwise (a stable sort over
    `then_with` + `partial_cmp`, f64 not being `Ord`). Fusion's exact tie-break behaviour is
    unknown. Pinned by `enumeration_order_unconfirmed` (ignored, `profiles.rs`).

68. **The loop's starting curve and the inner-first order (U-72).** The crate emits each
    profile's loops inner-first (hole before outer, per the §22.4 fixture), and within a loop
    the orbit-traversal order starting at the first seed dart of the orbit walk. The §22.1
    fixture's rectangle orbit starts at EA; the engine starts at AB. Which curve a loop starts
    on, and whether Fusion fixes any other starting convention, is unknown. Pinned by
    `orbit_starting_curve_unconfirmed` (ignored, `profiles.rs`).

69. **The merge tolerance.** Vertex merging uses `MERGE_TOL_CM = 1e-4` cm (the spec's
    absolute merge tolerance); its exact application inside the profile engine — whether
    Fusion merges points, curves, or spans, and at what scale — is unknown. Pinned by
    `merge_tolerance_unconfirmed` (ignored, `profiles.rs`).

70. **Absence register: FittedSpline has no profile form.** §14's CurveGeometry→Curve3D
    conversion covers Line, Arc, Circle, Ellipse, EllipticalArc, Conic (NURBS) and
    ControlPointSpline; FittedSpline stores fit points and a tolerance, not a NURBS, so it
    has no direct Curve3D form and computes no profile (the registered absence, following
    item 39's precedent). No differential pin: the API is absent from the crate's scope, not
    an unconfirmed convention.

71. **Reference-curve participation.** The boundary set takes every non-construction
    `SketchCurve`; the spec letter says reference curves participate (the centerline
    fixture confirms centerlines participate via `is_centerline ≠ construction`), but
    Fusion's treatment of `is_reference` curves in profile computation is unknown.
    The crate lets them participate. Pinned by
    `reference_curve_participation_unconfirmed` (ignored, `profiles.rs`).

72. **The analytic intersection limitation.** Curve–curve intersections use analytic
    solvers for the line/line, line/conic and conic/conic families (the Bézout pencil with
    degeneracy factorisation); the NURBS family has no analytic solver, so spline
    intersections are not computed (registered absence, item 39 precedent). Fusion's exact
    intersection behaviour for splines is unknown. Pinned by
    `analytic_intersection_limitation_unconfirmed` (ignored, `profiles.rs`).

73. **Non-planar components are skipped.** §14 computes profiles per connected component;
    the crate skips components whose curves are not all coplanar with the sketch plane
    (documented, no pin — a skip of uncomputable input, not an unconfirmed convention).

74. **The calculation-accuracy tier is inert.** `AreaProperties`/profile area computation
    takes a `CalculationAccuracy` tier (Low default, Medium, High, VeryHigh) but computes
    analytically at every tier — the engine is exact everywhere, so the tier changes nothing.
    Fusion's tier-dependent behaviour (if any) is unknown. Pinned by
    `accuracy_tier_inert_unconfirmed` (ignored, `profiles.rs`).

75. **The engine-side constants.** The face-acceptance area threshold (`1e-14` doubled
    Green's area), the representative-point offset (adaptive: at least the chord-sagitta
    band the winding sampling cuts into concave edges, plus `REP_OFFSET = 1e-8` cm), the
    Simpson panel count (1024 even panels for Nurbs Green's integrals; 15 odd intervals per
    edge for winding sampling) and the merge tolerance are engine-side choices; Fusion's
    equivalents are unknown. Pinned by `engine_side_constants_unconfirmed`
    (ignored, `profiles.rs`).

76. **The ellipse perimeter is an approximation.** Circle perimeters are exact
    (`2πr` on the family); ellipse perimeters integrate the speed numerically (adaptive
    Simpson on the circle-family speed integral), so the value is an approximation whose
    exact digits depend on the sampling. The §22.5 fixture records two perimeters
    (15.86518922775601 at accuracy 0/1, 15.865439589197788 at accuracy 2/3) for the 3×2
    ellipse; the computed true value is 15.865439589290744 and the active test tolerates
    5e-5 against it. Pinned by `ellipse_perimeter_approximation_unconfirmed`
    (ignored, `profiles.rs`).

77. **The spun-profile constructor-gate errors.** §16.1 records that `createSpunProfileInput`
    fails code 3 with a null result for an empty entities array, an array whose entries are
    all null (null entries drop silently), a null axis, and a BRepEdge axis whose geometry is
    not linear — but not which argument each names; the crate reports
    `InvalidArgument("entities")`, `InvalidParameter("axis")` and `InvalidArgument("axis")`.
    The code-3 failures and the unchanged input after a rejection are active regressions
    (`gates_report_code_3_and_keep_the_stored_values`); the named argument is pinned by
    `constructor_gate_arguments_unconfirmed` (ignored, `spun_profile.rs`).

78. **The tolerance setter's message. RESOLVED.** §16.2 records that a tolerance below
    1e-6 cm fails code 3 with a message that names the limit; the crate's own message for
    `InvalidArgument("tolerance")` names the 1e-6 cm limit too. Active regression
    `gates_report_code_3_and_keep_the_stored_values` (`spun_profile.rs`).

79. **Absence register: §16.3's spun-profile compute arm.** `createSpunProfile` computes the
    silhouette (transient curves mapped back to their source entities) and inserts it the way
    a projection does (associativity per U-78); it needs the B-Rep model (BRepBody/BRepFace
    entities, BRepEdge axes) which cw-sketch does not carry, so the arm is registered absent
    rather than imported (the item-39 precedent). The perpendicular-axis rule and
    `readyToCompute` belong to the absent arm. No differential pin: the API is absent from
    the crate's scope, not an unconfirmed convention.

80. **The §17.2 auto-constrain setter-gate errors.** §17.2 records code 3 for the datumPoint
    membership rejection, the four hidden strategy setters (each failing unless
    `useExperimentalAPIs` is on and the value is not above its type's last enum value) and
    the resultOption rejection (values other than 0, 1, 2), but not the messages; the crate
    reports `AutoConstrainInput(<name>)` in its own wording. The option-off/Default
    interaction is also unrecorded: the crate models the literal reading (with the option
    off, every value including Default fails). Pinned by `setter_gate_messages_unconfirmed`
    (ignored, `auto_constrain.rs`).

81. **The §17.3 validator-gate errors.** §17.3 records null + code 3 for the empty-sketch check
    (no points and fewer than two curves), the entity limit (C + P > L, L = 250 default), the
    invalid datum point and the strategy-members-outside-Option2 rule, but not the messages;
    the crate uses its own descriptive messages. Pinned by
    `validator_gate_messages_unconfirmed` (ignored, `auto_constrain.rs`).

82. **Absence register: the §17.3 fully-constrained check.** The input validator's
    already-fully-constrained gate needs the sketch's degrees-of-freedom analysis,
    which cw-sketch does not carry (the solver is a separate crate), so the check is
    registered absent rather than imported. No differential pin: the check is an absence
    of the crate's model, not an unconfirmed convention.

83. **Absence register: §17.3's auto-constrain engine arm.** `Sketch.autoConstrain` (gates
    7–9: the heuristic constraint inference — a large parity item whose exact stage order and
    run/skip rule are open (U-79) — the cloud ML path (Option2, EXCLUDED) and the clean-up
    pass) is registered absent; gate 8's settled null-versus-empty question (no result →
    null + code 3, never an empty result) and the preference-driven checks (a negative
    entity-limit preference) belong to the absent option-group model. The result type
    (`AutoConstrainResult`, §17.4) is modelled; the generation is not. No differential pin:
    the API is absent from the crate's scope, not an unconfirmed convention.

84. **U-89: the shared-point glyph's delete choice.** §19 records that deleting the
    SharedPointCoincident glyph splits the shared point (analogous to
    `SketchPoint.detach(curve)`): one of the two highlighted curves gets a fresh end point at
    the same position (circular and elliptical arcs are treated specially), after the point
    is removed from the coincident bookkeeping and the constraints on the affected geometry
    are removed. Which of the two curves gets the new point — and how a point shared by three
    or more curves behaves — is not settled (U-89, Partial); the crate models the
    selection-only object (point, curveOne, curveTwo) without the delete (the glyph is
    UI-level). Pinned by `delete_choice_unconfirmed` (ignored, `shared_point.rs`).
