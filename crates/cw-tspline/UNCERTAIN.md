# Unconfirmed behavior in cw-tspline

Each item below is the choice the crate makes where the XLayer bodies leave a behaviour open, or
a divergence it registers. The item numbers mirror the UNCERTAIN register (§12) of the area
feature map. Items whose behaviour is verified have active regressions in the `src/` unit tests;
the remaining choices are pinned by tests in `tests/uncertain.rs` that state what to compare
against Fusion — confirmed items stand there as active regressions, the rest are marked
`#[ignore = "needs differential confirmation"]`.

1. **Error strings and codes in the bindings (register 01, open).** The Fusion error code is
   settled per call: **3** for caller mistakes, **2** for internal post-condition failures, **3**
   plus the request status text for failed request statuses (§2). The *message strings* the
   Python/JS bindings produce are not visible in the bodies. The crate uses
   `TsplineError::validation(param)` / `validation_message(text)` / `internal(text)` /
   `status(text)` with descriptive crate text; only the codes are a parity target. Compare
   `getLastError` text per failing case under Wine. Pinned by `error_strings_are_model_choices`.
   **Checked (2026-12-21, decompiled):** the code split is confirmed at every dumped API throw
   site: caller mistakes raise code 3 ("invalid argument input" 18088a890, "invalid argument
   entities" 18088add0, "Invalid name" 18089d3b0) and internal post-condition failures raise
   code 2 ("InternalValidationError : res" / ": feature" at 18087c970; a failed rename request
   is code 2 carrying its text). The literals visible in the bodies are the ones quoted here;
   the binding's `getLastError` text is assembled per call site and is not a literal in these
   bodies, so the crate's descriptive text stays a model choice. Pin stands.

2. **Rename-target rules (register 04, open).** Null and empty names are refused (code 3) by
   `RequestProcessor::renameObject`; what the T-Spline body's `IRenameTarget` accepts —
   duplicates, whitespace-only names — and when the derived B-Rep body shows the name is open.
   The crate refuses only null and the empty converted name; duplicates are not checked here
   (§4.1), a failed rename request is code 2 carrying its text, and the derived B-Rep body is
   renamed as a side effect when it exists. The sequential browser name `"T-Spline{n}"`
   (`n` = collection count + 1) is a **model choice** of this crate — the spec does not settle
   the naming scheme. Pinned by `rename_target_rules`.
   **Checked (2026-12-21, decompiled):** `RequestProcessor::renameObject` (18089d3b0) has two
   refusal channels: a null object/asset/value precondition raises code 2, and the rename
   request path raises code 3 with "Invalid name"; the dumped layer has no duplicate or
   whitespace check (those rules live in the rename request/browser code, which is not
   dumped). `TSplineBody::setName` wraps the request and surfaces a failed rename as code 2
   carrying its text. The crate's stance (refuse null/empty with code 3, duplicates accepted,
   failed request code 2) matches the dumped channels; the browser's sequential `"T-Spline{n}"`
   naming stays a model choice. Pin stands.

3. **Face edge/vertex ordering and `addFace` topology (register 06, open).** The ordering of
   `TSplineFace.edges` and `vertices` (winding, start) is not recorded. The crate's cage faces
   store their edge and vertex lists in builder insertion order (grid builders emit faces
   row-major; `add_face` takes the corners in the given order), and `addFace` resolves only
   vertex corners — grip and point corners return null without an error (the kernel's
   T-junction/edge-insertion topology is not modelled). Pinned by `face_edge_vertex_ordering`
   and `add_face_orientation`.
   **Checked (2026-12-21, decompiled):** `TSplineManager::addFace` (addFace_raw 18088a600)
   gates on the owner/design type (code 3 "Only available on TSplineManager obtained from
   FormFeature for parametric design types"), refuses null input with code 3, then delegates
   the topology to `Na::TweakFacesRequest::addFace` (181998b20), whose kernel-side body is not
   dumped. Neither the winding nor the start-vertex convention for `edges`/`vertices` appears
   in the dumped API layer, so the ordering question is not settled by it; the crate keeps
   builder insertion order. Pin stands.

4. **`sideCount` and T-junctions (register 07, open).** Whether `sideCount` includes T-junction
   vertices is open. The crate has no limit-surface layer: `CageFace::side_count` is the cage
   face's vertex count, and the cage never carries T-junctions. Pinned by
   `side_count_without_t_junctions`.
   **Checked (2026-12-21, decompiled):** the kernel `tsplines_Face_sideCount` (180672520)
   computes `rec[0] - 2*rec[1] - rec[2]` over the 12-byte per-face record at face+0x230
   (`rec[0]` is the link count, `tsplines_Face_linkCount` 180672640); the record writer is not
   located in the dumped bodies, and the formula shows no explicit T-junction adjustment term.
   Whether a T-point counts as a side is therefore not settled by the kernel either; the
   crate's cage carries no T-junctions and counts vertices. Pin stands.

5. **Index order of the T-Spline collections (register 09, open).** The collection index order
   is not compared with the TSM order. The crate's cage ids are 0-based collection indices in
   insertion order, and the body collection is in creation order (§5.1 `item`); whether the TSM
   record order matches is open (register 13). Pinned by `collection_index_order`.
   **Checked (2026-12-21, decompiled):** the TSM writer is `TsSurface::saveAsTSM`
   (1814983c0/1814983d0); the dumped writer emits records in its own traversal order and does
   not tie them to any collection-index query, so the record-order-vs-collection-order question
   is not answered by the dumped code. The crate's 0-based insertion indices stay unconfirmed
   against the TSM. Pin stands.

6. **Edit-state gating and B-Rep staleness (register 10, partly resolved).** Direct cage edits
   and `tSplineManager` mutators are allowed outside FormFeature edit mode and the API layer
   makes no edit-state check; which states make the `NaFusion10` move/update requests fail,
   and whether `bRepBody` is stale until `updateBRep`, are open. The crate mirrors the API
   layer: the only gates are the owner/direct-modeling checks (§5.1/§6); `b_rep_body` is null
   until explicitly set. Pinned by `edit_state_gating`.
   **Checked (2026-12-21, decompiled):** `TSplineManager::editForm` (editForm_raw 18088a890)
   contains exactly two refusal channels: the owner/design-type gate (code 3 "Only available on
   TSplineManager obtained from FormFeature for parametric design types" unless the component
   is direct modeling) and a null-argument code 3 ("invalid argument input"). There is no
   edit-state check in the dumped body, matching the crate's mirror. Which states make the
   NaFusion move/update requests fail, and whether `bRepBody` is stale until `updateBRep`, are
   not shown by the dumped bodies. Pin stands.

7. **TSM format open items (register 13, narrowed).** Settled and pinned by active tests: the
   container/version tag (`#TS0200`), record order, slot numbering, C `%.18g` reals, the `0g`
   prefix of g-table lines, the trailing `tol`/`geom-tol`/`ver`/`behavior-version`/
   `compat-version` lines, unconditional cap forcing in `get_tsm_description` (always
   `CapType::G1`), and byte-exact round trips. Open: the meaning of each body-record field, the
   per-entry and optional blocks of §5.4, the `ver` value, `units` name values, reader
   tolerance (whitespace, CR, missing records, bad ids), whether the returned string keeps the
   final LF, and whether a failed `save_as_tsm_file` leaves a partial file. The crate's reader
   accepts only the first 7 bytes and outcomes 22/21/6 map to distinct errors; TSM body records
   carry no positional data, so imported bodies get an empty cage. Pinned by `tsm_open_items`.
   **Checked (2026-12-21, decompiled):** the TSM writer is `TsSurface::saveAsTSM`
   (1814983c0/1814983d0); the dumped bodies do not enumerate the body-record field meanings,
   the `ver`/`units` values, the reader's tolerance for malformed input, the trailing-LF
   behaviour of the description, or the partial-file outcome of a failed save. The open
   sub-items stay open. Pin stands.

8. **Symmetry-flag defaults (register 14, resolved).** All three symmetry flags default to
   false (§5.2). Covered by active unit tests in `creation.rs`; no pin needed.

9. **Face-count defaults (register 15, resolved).** The face-count defaults are listed in §5.3
   (box/plane/cylinder/sphere/quadball/torus). Covered by active unit tests in `creation.rs`;
   no pin needed.

10. **Kernel geometry for unusual but accepted inputs (register 16, partly resolved).** The API
     rules and kernel limits (radius 0.001–1e8 cm, face-count caps 1,024/128/256/64/32, segment
     cap 16, symmetry outcome 6) are settled; the geometry the kernel builds for infinite
     box/plane sizes and `minorRadius ≥ majorRadius` is not. The crate does not range-check box/
     plane sizes at the API layer (only `> 0`), and refuses `minorRadius < majorRadius` nowhere —
     both accepted inputs build the modelled cage. Infinite box/plane sizes pass the API-layer
     check (the kernel limits do not range-check size). Pinned by `unusual_inputs_accepted`.
     **Checked (2026-12-21, decompiled):** the dumped API-layer creation bodies check sizes with
     `> 0` only and bound radii through the kernel limits (outcomes 22/21 → code 3); no size
     range check and no `minorRadius ≥ majorRadius` refusal appears at the API layer, and the
     kernel geometry built for infinite sizes or minor ≥ major is not in the dumped bodies. The
     crate's accept-without-check stance matches the dumped API layer; the kernel geometry
     question stays open. Pin stands.

11. **Relationship include/exclude rules (register 17, open).** The exact include and exclude
     rules of each `TSplineRelationshipTypes` value are not recorded (input checks are settled in
     §6.2). The crate models the structural part: empty input and mixed entity kinds are code 3,
     an unresolvable body is code 3, and directional results return the inputs unchanged (the
     step cannot be validated without the kernel topology). Pinned by `relationship_rules`.
     **Checked (2026-12-21, decompiled):** `TSplineManager::getRelatedEntities`
     (getRelatedEntities_raw 18088add0) refuses null entities with code 3 ("invalid argument
     entities") and has a code 3 channel for the transform argument; the per-type include/exclude
     walk is kernel topology code that is not dumped, so the exact rules per
     `TSplineRelationshipTypes` value stay open. The crate models the structural part only.
     Pin stands.

12. **`insertEdge` edge order and the input object (registers 17b and 31b; divergences).** The
    real API is `insertEdge(FormInsertEdgeInput)` with `edges`, `distance`, `insertionMode`,
    `insertionSide`, `isObjectSnap` and `offset`, and returns the **newly created** edges
    (their order is register 17b). With the exact flag the host refuses distance ≤ −1 or ≥ 1
    before the kernel runs (register 31b; the API error code and text are open). The crate's
    `insert_edge(locations, mode)` is a structural stand-in: it models the owner gate, the
    empty-location refusal, the edge/vertex kind rule and the exact-mode single-edge rule, and
    returns `(bool, error)` — no distance, no side, no created-edge list. Pinned by
    `insert_edge_structural_rules`.
    **Checked (2026-12-21, decompiled):** register 31b's mechanism is confirmed: the host checks
    `(exact flag set) && (distance ≤ −1 or ≥ 1)` and throws an internal error (code 6 at that
    layer, translated by the API layer) before `tsplines_FnInsertEdge_performInsertion` runs
    (check body 1814347c0; the insertion is `setBothSides` + `performInsertion` + outcome
    checks); the request path is `TSplineInsertEdgeRequest::insertEdges` (181787ba0). Still
    open: the API-level error code and text of the distance refusal, and the order of the newly
    created edges (register 17b). The crate's structural stand-in matches the confirmed gates.
    Pin stands.

13. **Orientation of a face added by `addFace` (register 21, open).** The kernel's face-normal
    convention after `addFace` is not recorded. The crate builds the new cage face from the
    corners in the given order (the winding follows the input); `FormEdgeInsertionSide` is
    accepted but has no effect here. Pinned by `add_face_orientation`.
    **Checked (2026-12-21, decompiled):** like item 3, `addFace` (18088a600) delegates the
    topology to the kernel's `TweakFacesRequest::addFace` (181998b20), whose body is not
    dumped; the API layer records no face-normal or winding convention, and the crate's
    input-order winding stays unconfirmed. `FormEdgeInsertionSide` has no effect in the dumped
    API layer. Pin stands.

14. **Entity tokens (registers 71 and 72, open).** Whether entity tokens are written into .f3d
    and how they stay valid across delete, rollback, save/reopen and proxy/native lookup are
    open. The crate stores `entity_token` as the empty string and models no token generation or
    persistence; `FormFeatureHandle` carries a raw index only. Pinned by `entity_token_empty`.
    **Checked (2026-12-21, decompiled):** the dumped API bodies show no entity-token generation
    or .f3d persistence for T-Spline entities — a form-feature handle is a raw index at this
    layer — so token validity across delete, rollback and save/reopen is not shown by the
    dumped code. The crate's empty-token stance stays a divergence. Pin stands.

15. **`smoothGeometry` parameter direction (register 73, open; unmodelled).** The direction of
    `TSplineEdge.smoothGeometry` relative to the start/end vertex is open. The crate has no
    limit-surface edge API — no pin exists for this item; it is recorded here as a divergence
    (the API surface is out of scope for the cage model).
    **Checked (2026-12-21, decompiled):** the direction follows the edge's topology.
    `TSplineEdge::vfunction32` (smoothGeometry_raw 180882130) extracts the limit-surface edge
    NURBS through the kernel extractor (1806793f0) over the full parameter range with no
    reversal and applies only a rigid proxy transform; a failed extraction raises code 2. The
    curve therefore runs along the edge's directed start→end topology. The crate has no
    limit-surface edge API, so this stays a recorded divergence with no pin (the API surface is
    out of scope for the cage model).

16. **Handle validity after an edit (register 74, open).** Whether existing `TSpline*` handles
    stay valid after `move`/`insertEdge` is open. The crate's handles are identity values
    (serials, raw feature indices) that are never invalidated by edits. Pinned by
    `handles_stay_valid_after_edit`.
    **Checked (2026-12-21, decompiled):** the dumped API bodies operate on stored passive
    references (the T-Spline feature ref is read at 1813ffa20 and written at 181407490) but
    show no handle-invalidation lifecycle for `move`/`insertEdge`; whether existing `TSpline*`
    handles survive an edit is not settled by the dumped code. The crate's identity-value
    handles stay unconfirmed. Pin stands.

17. **`parentFormFeature` of direct-modeling bodies (register 87, resolved).** **Checked
    (2026-12-21, decompiled):** `TSplineBody::vfunction29` (parentFormFeature_raw 18087c970)
    reads the stored `DcTSplineFeature` passive reference (SubDSurfaceNode offset 0x7d8; read
    1813ffa20, write 181407490) and its target: a null target raises code 2
    ("InternalValidationError : feature"), a failed resolution raises code 2 (": res"), and
    there is no design-type test on the path. The reference is DesignCapture-scoped — direct
    modeling uses `activeDMFeature` instead (1813fdb20) — so direct bodies lack the parametric
    reference; the setter's callers are outside the dumped bodies, so the "every direct body"
    universal is supported rather than exhaustively proven, but the mechanism the item asks
    about is confirmed. The crate raises code 2 when the stored reference has no target and
    returns the handle when one is set. `parent_form_feature_code_2` stands as an active
    regression in `tests/uncertain.rs` (an active unit regression in `body.rs` covers the same
    mechanism).

18. **Object-snap details (register 88, narrowed).** The search order (visible B-Rep bodies,
    visible mesh bodies, curves of visible sketches of the root component), tie handling and the
    `offset` displacement are settled; whether the edited body itself is excluded, occurrence and
    face/curve order, the sketch vector's meaning, the exact displacement formula, the snap path
    of insert-edge/insert-point, the projection of an off-edge `addEdgePoint` point, and the
    identity/order of the entities returned by `insertPoint`/`addFace` are open. The crate
    validates a non-null `snapDirection` as a valid unscaled transform (code 3 otherwise) even
    when object snap is off, and models no snap search. Pinned by `snap_direction_validation`.
    **Checked (2026-12-21, decompiled):** the dumped edit-form body (18088a890) shows the owner
    gate and null-argument code 3 channels only; the snap-search details listed as open
    (self-exclusion, occurrence and face/curve order, the sketch vector, the exact displacement
    formula, the insert-edge/insert-point snap path, the off-edge projection and the returned
    entity identity) are not settled by the dumped bodies — the closest-point helper
    `TSplineObjectSnapUtil::findWorldClosestPoint` (181daf3b0) is the search entry, but its
    ordering rules are not fully dumped. The crate's snapDirection validation stands as
    modelled. Pin stands.

## Modeling choices outside the register

The primitive cage topologies (boundary-grid box/quadball, open tube, pole-collapsed sphere,
wrapped torus grid, open plane grid; symmetry flags do not change them) are documented as model
choices in the `creation` module doc — they are not §12 register items and carry no pin.