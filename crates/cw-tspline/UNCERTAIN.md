# Unconfirmed behavior in cw-tspline

Each item below is the choice the crate makes where the XLayer bodies leave a behaviour open, or
a divergence it registers. The item numbers mirror the UNCERTAIN register (§12) of the area
feature map. Items whose behaviour is verified have active regressions in the `src/` unit tests;
the remaining choices are pinned by tests marked `#[ignore = "needs differential confirmation"]`
in `tests/uncertain.rs` that state what to compare against Fusion.

1. **Error strings and codes in the bindings (register 01, open).** The Fusion error code is
   settled per call: **3** for caller mistakes, **2** for internal post-condition failures, **3**
   plus the request status text for failed request statuses (§2). The *message strings* the
   Python/JS bindings produce are not visible in the bodies. The crate uses
   `TsplineError::validation(param)` / `validation_message(text)` / `internal(text)` /
   `status(text)` with descriptive crate text; only the codes are a parity target. Compare
   `getLastError` text per failing case under Wine. Pinned by `error_strings_are_model_choices`.

2. **Rename-target rules (register 04, open).** Null and empty names are refused (code 3) by
   `RequestProcessor::renameObject`; what the T-Spline body's `IRenameTarget` accepts —
   duplicates, whitespace-only names — and when the derived B-Rep body shows the name is open.
   The crate refuses only null and the empty converted name; duplicates are not checked here
   (§4.1), a failed rename request is code 2 carrying its text, and the derived B-Rep body is
   renamed as a side effect when it exists. The sequential browser name `"T-Spline{n}"`
   (`n` = collection count + 1) is a **model choice** of this crate — the spec does not settle
   the naming scheme. Pinned by `rename_target_rules`.

3. **Face edge/vertex ordering and `addFace` topology (register 06, open).** The ordering of
   `TSplineFace.edges` and `vertices` (winding, start) is not recorded. The crate's cage faces
   store their edge and vertex lists in builder insertion order (grid builders emit faces
   row-major; `add_face` takes the corners in the given order), and `addFace` resolves only
   vertex corners — grip and point corners return null without an error (the kernel's
   T-junction/edge-insertion topology is not modelled). Pinned by `face_edge_vertex_ordering`
   and `add_face_orientation`.

4. **`sideCount` and T-junctions (register 07, open).** Whether `sideCount` includes T-junction
   vertices is open. The crate has no limit-surface layer: `CageFace::side_count` is the cage
   face's vertex count, and the cage never carries T-junctions. Pinned by
   `side_count_without_t_junctions`.

5. **Index order of the T-Spline collections (register 09, open).** The collection index order
   is not compared with the TSM order. The crate's cage ids are 0-based collection indices in
   insertion order, and the body collection is in creation order (§5.1 `item`); whether the TSM
   record order matches is open (register 13). Pinned by `collection_index_order`.

6. **Edit-state gating and B-Rep staleness (register 10, partly resolved).** Direct cage edits
   and `tSplineManager` mutators are allowed outside FormFeature edit mode and the API layer
   makes no edit-state check; which states make the `NaFusion10` move/update requests fail,
   and whether `bRepBody` is stale until `updateBRep`, are open. The crate mirrors the API
   layer: the only gates are the owner/direct-modeling checks (§5.1/§6); `b_rep_body` is null
   until explicitly set. Pinned by `edit_state_gating`.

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

11. **Relationship include/exclude rules (register 17, open).** The exact include and exclude
    rules of each `TSplineRelationshipTypes` value are not recorded (input checks are settled in
    §6.2). The crate models the structural part: empty input and mixed entity kinds are code 3,
    an unresolvable body is code 3, and directional results return the inputs unchanged (the
    step cannot be validated without the kernel topology). Pinned by `relationship_rules`.

12. **`insertEdge` edge order and the input object (registers 17b and 31b; divergences).** The
    real API is `insertEdge(FormInsertEdgeInput)` with `edges`, `distance`, `insertionMode`,
    `insertionSide`, `isObjectSnap` and `offset`, and returns the **newly created** edges
    (their order is register 17b). With the exact flag the host refuses distance ≤ −1 or ≥ 1
    before the kernel runs (register 31b; the API error code and text are open). The crate's
    `insert_edge(locations, mode)` is a structural stand-in: it models the owner gate, the
    empty-location refusal, the edge/vertex kind rule and the exact-mode single-edge rule, and
    returns `(bool, error)` — no distance, no side, no created-edge list. Pinned by
    `insert_edge_structural_rules`.

13. **Orientation of a face added by `addFace` (register 21, open).** The kernel's face-normal
    convention after `addFace` is not recorded. The crate builds the new cage face from the
    corners in the given order (the winding follows the input); `FormEdgeInsertionSide` is
    accepted but has no effect here. Pinned by `add_face_orientation`.

14. **Entity tokens (registers 71 and 72, open).** Whether entity tokens are written into .f3d
    and how they stay valid across delete, rollback, save/reopen and proxy/native lookup are
    open. The crate stores `entity_token` as the empty string and models no token generation or
    persistence; `FormFeatureHandle` carries a raw index only. Pinned by `entity_token_empty`.

15. **`smoothGeometry` parameter direction (register 73, open; unmodelled).** The direction of
    `TSplineEdge.smoothGeometry` relative to the start/end vertex is open. The crate has no
    limit-surface edge API — no pin exists for this item; it is recorded here as a divergence
    (the API surface is out of scope for the cage model).

16. **Handle validity after an edit (register 74, open).** Whether existing `TSpline*` handles
    stay valid after `move`/`insertEdge` is open. The crate's handles are identity values
    (serials, raw feature indices) that are never invalidated by edits. Pinned by
    `handles_stay_valid_after_edit`.

17. **`parentFormFeature` of direct-modeling bodies (register 87, open).** Whether every
    direct-modeling T-Spline body lacks a feature reference — so that `parentFormFeature` always
    fails with code 2 for them — is open. The crate raises code 2 when the stored reference has
    no target, and returns the handle when one is set. Pinned by `parent_form_feature_code_2`.

18. **Object-snap details (register 88, narrowed).** The search order (visible B-Rep bodies,
    visible mesh bodies, curves of visible sketches of the root component), tie handling and the
    `offset` displacement are settled; whether the edited body itself is excluded, occurrence and
    face/curve order, the sketch vector's meaning, the exact displacement formula, the snap path
    of insert-edge/insert-point, the projection of an off-edge `addEdgePoint` point, and the
    identity/order of the entities returned by `insertPoint`/`addFace` are open. The crate
    validates a non-null `snapDirection` as a valid unscaled transform (code 3 otherwise) even
    when object snap is off, and models no snap search. Pinned by `snap_direction_validation`.

## Modeling choices outside the register

The primitive cage topologies (boundary-grid box/quadball, open tube, pole-collapsed sphere,
wrapped torus grid, open plane grid; symmetry flags do not change them) are documented as model
choices in the `creation` module doc — they are not §12 register items and carry no pin.