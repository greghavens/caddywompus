# Unconfirmed behavior in cw-tspline

Each item below is the choice the crate makes where the reference behaviour is open, or a
divergence it registers. The item numbers follow the UNCERTAIN register (§12) of the area
specification. Settled behaviour and the crate's model choices are held by active regressions —
the unit tests in `src/` and the active tests of `tests/uncertain.rs`. The ignored tests of
`tests/uncertain.rs` are reference pins: each compares the crate with a capture taken from Fusion
(directory `CW_TSPLINE_REFERENCE_DIR`, formats in each pin's doc comment) and stays ignored until
the capture exists.

1. **Error strings and codes in the bindings (register 01, open).** The error code is settled per
   call: **3** for caller mistakes, **2** for internal post-condition failures, **3** plus the
   request status text for failed request statuses (§2). The message strings the bindings
   produce are not part of the contract the crate copies: it uses
   `TsplineError::validation(param)` / `validation_message(text)` / `internal(text)` /
   `status(text)` with its own descriptive text, and only the codes are a parity target. A
   refused primitive carries the crate's status text `KERNEL_REFUSAL_TEXT`.
   **Checked (2026-12-21):** the code split holds at every API refusal: caller mistakes are code
   3 and internal post-condition failures (a missing result or feature, a failed rename request)
   are code 2. Regression `error_codes_are_settled`; pin `reference_error_codes`.

2. **Rename-target rules (register 04, open).** Null and empty names are refused (code 3); what
   the body accepts beyond that — duplicates, whitespace-only names — is open. The crate refuses
   only null and the empty converted name, accepts duplicates and whitespace-only names, and
   reports a failed rename request as code 2 carrying its text. The derived B-Rep body takes the
   T-Spline body's name when it is associated (and again when it is replaced) and follows every
   rename in the same undo step. The sequential browser name `"T-Spline{n}"` (`n` = collection
   count + 1) is a **model choice**.
   **Checked (2026-12-21):** the API layer has two refusal channels — a null precondition (code
   2) and a refused rename request (code 3) — and no duplicate or whitespace check; a failed
   request surfaces from `TSplineBody.name` as code 2 carrying its text. Regression
   `rename_rules`; pin `reference_rename_rules`.

3. **Face edge/vertex ordering (register 06, open).** The ordering of `TSplineFace.edges` and
   `vertices` (winding, start) is not recorded. The crate's faces list their vertices and edges
   around the face loop, wound outward on the closed primitives, starting where the builder
   starts the loop (grid builders emit faces row-major). Ids are scoped to the cage that issued
   them. **Checked (2026-12-21):** the API layer states no winding or start convention.
   Regression `face_lists_resolve_on_their_own_cage`; pin `reference_box_description`.

4. **`sideCount` and T-junctions (register 07, open).** Whether `sideCount` includes T-junction
   vertices is open. The crate's faces record T-junctions — a vertex inserted on a side of a
   face that does not become one of its corners — and `side_count` counts the corners only (loop
   vertices minus T-junctions). **Checked (2026-12-21):** the reference side count is derived
   from the face's link count with no explicit T-junction term, so the question stays open.
   Regression `side_count_excludes_t_junctions`; pin `reference_side_counts`.

5. **Index order of the T-Spline collections (register 09, open).** The crate's cage ids are
   slot indices in creation order (a removed entity leaves its slot empty; a later entity takes
   a new slot), and the body collection is in creation order (§5.1 `item`). Whether the TSM
   record order matches the collection order is open. **Checked (2026-12-21):** the TSM writer
   emits records in its own traversal order, not tied to any collection query. Regression
   `collection_and_cage_index_order`; pin `reference_box_description`.

6. **Edit-state gating and B-Rep staleness (register 10, partly resolved).** Cage edits and
   manager mutators are allowed outside the form edit mode and the API layer makes no edit-state
   check; which document states make the move/update requests fail, and whether `bRepBody` is
   stale until `updateBRep`, are open. The crate's only gates are the owner/direct-modeling
   checks (§5.1/§6); `b_rep_body` is null until a derived body is associated.
   **Checked (2026-12-21):** `editForm` has exactly two refusal channels ahead of its input
   rules — the owner/design-type gate and a null argument — and no edit-state check. Regression
   `owner_gates_without_edit_state_checks`. The open part needs an interactive session (no
   capture format); it stays open.

7. **TSM format and the cage encoding (register 13, narrowed).** Settled and held by
   regressions: the container/version tag (`#TS0200`), record order, slot numbering, C `%.18g`
   reals, the `0g` prefix of g-table lines, the trailing `tol`/`geom-tol`/`ver`/
   `behavior-version`/`compat-version` lines, unconditional G1 caps in `get_tsm_description`,
   byte-exact round trips, the 0x10000000-byte size bound and the tag-first read of a file.
   Open: the meaning of each body-record field, the two unidentified blocks, the `ver` value,
   `units` values, reader tolerance (whitespace, CR, missing records, bad ids), whether the
   returned string keeps the final LF, and whether a failed save leaves a partial file.
   **Model choice — the cage encoding.** The body tables are written from the cage and read back
   into it (`encode_cage` / `decode_cage`), so an exported body re-imports to the same cage:
   `g` rows are grip positions and weights `[x, y, z, w]`; a `v` row is (grip number,
   direction); an `e` row is (structural link number, knot interval); a structural link is
   `[-1, edge, start, end, -1, -1, flags]` with bit 0 = immobilized; face links are
   `[face, edge, origin, destination, next, previous, flags]` with bit 0 = T-junction; an `f` row
   is (first link number, flags); `ec` holds 1.0 for each creased edge; `pp` holds
   `[flags, position linked, (grip, linked)…]` for vertices whose grips are not in the default
   state. Integers are read at their stored width, a repeated `ec`/`pp` key is a parse error,
   and every table and list is bounded. A reference capture that does not decode under this
   encoding is the comparison point. Regression `tsm_settled_items_and_nonempty_import`; pin
   `reference_box_description`.

8. **Symmetry (register 14, resolved defaults; relation is a model choice).** All three mirror
   flags default to false (§5.2). A primitive built with circular symmetry has
   `symmetricFaceCount` copies of its sector around the local Z axis (the face budget is
   multiplied accordingly, §5.3) and keeps a circular relation of that many sectors; the mirror
   flags are ignored then. Mirror flags give a mirror relation about the shape's centre planes
   (box: the centre of its extents; plane: X and Y only; cylinder: Z at half height; sphere,
   quadball, torus: the centre), and a revolved grid starts at π/2 when X symmetry meets an odd
   count so the cage is symmetric. The relation is kept for editing: a vertex move made through
   the body or the manager moves the vertex's partners; a vertex on a mirror plane or the axis
   stays on it. Regressions in `creation.rs` and `symmetry.rs`.

9. **Face-count defaults (register 15, resolved).** Listed in §5.3; covered by the unit tests in
   `creation.rs`.

10. **Kernel geometry for unusual inputs (register 16, partly resolved).** The API rules and
    kernel limits (radius 0.001–1e8 cm, face-count caps 1,024/128/256/64/32, segment cap 16,
    symmetry outcome 6) are settled; what the reference builds for infinite box/plane sizes and
    `minorRadius ≥ majorRadius` is not. The API layer checks sizes with `> 0` only and has no
    `minorRadius < majorRadius` refusal. The crate builds the crossed torus (its cage
    self-intersects) and refuses an infinite size, or a placement whose cage would not be finite,
    with code 3 and its kernel-refusal status (model choice: such a cage cannot be represented).
    Grid positions are computed as `size · (i / n)`, so a finite size never overflows.
    Regression `kernel_limits_and_unusual_inputs`; pin `reference_unusual_inputs`.

11. **Relationship rules (register 17, open).** The input checks are settled (§6.2): an empty
    array, mixed types, a body/grip/null entry, an entry outside the parent, entries of two
    bodies, a value outside 0–14 and an unusable `transform` are code 3; directional types
    return the inputs unchanged when the step cannot be made. The include/exclude rules are the
    crate's model: vertices are neighbours across an edge, edges when they share a vertex, faces
    across an edge. Grow adds the neighbours; Shrink keeps the elements whose neighbours are all
    selected; Loop follows the edge loop (faces and vertices: the loop through a selected
    neighbour, the element alone otherwise); LoopGrow adds the loop continuation at each open end
    and LoopShrink drops the open ends; Ring is the edge ring across quads, RingGrow adds the ring
    neighbours and RingShrink keeps edges whose two ring neighbours are selected (the loop and
    ring types beyond Loop apply to edges only); Next/Previous X/Y step to the neighbour (for
    edges, the ring neighbour) whose direction is closest to the axis, within 45° (`transform`
    X and Y axes, world axes when null); Invert is the complement; Range joins consecutive inputs
    by shortest paths (empty when one is missing); Feature is the quad faces reachable across
    edges that are not creased (faces only). Regression `relationships_walk_the_cage`; pin
    `reference_relationships`.

12. **`insertEdge` (registers 17b and 31b).** The input object carries `edges`, `distance`,
    `insertionMode`, `insertionSide`, `isObjectSnap` and `offset`, and the call returns the new
    edges. Settled: repeated edges count once, simple mode refuses immobilized edges, the
    selection must lie on one edge chain, and in exact mode a distance ≤ −1 or ≥ 1 is refused
    before anything changes. Model: the new edges run beside the chain across the quads on one
    side (a positive distance picks the left side of the chain as it is walked, zero or negative
    the right) or both; simple mode places the cut at half the faces' width, exact mode at
    `|distance|`. Open: the API error code and text of the distance refusal, which
    `insertionMode` value sets the exact flag, and the order of the returned edges.
    **Checked (2026-12-21):** the host refuses the out-of-range exact distance before the
    insertion runs. Regression `insert_edge_returns_the_new_edges`; pin `reference_insert_edge`.

13. **Orientation of a face added by `addFace` (register 21, open).** The reference face-normal
    convention is not recorded. The crate resolves every corner first (existing vertices of one
    body, or points that become new vertices), reuses the edge between consecutive existing
    vertices, and winds the new face opposite to the face already on a reused edge — reversing
    the corner order when needed — so the cage stays consistently oriented; corners that would
    need both orientations, or an edge already on two faces, are refused (code 3) without a
    change. Regression `add_face_orients_against_its_neighbours`; pin `reference_add_face`.

14. **Entity tokens (registers 71 and 72, open).** Whether tokens are written into the document
    and how they stay valid across delete, rollback, save/reopen and proxy/native lookup is open.
    The crate issues each body a token from its design that resolves back to the body
    (`Design::find_entity_by_token`) while the body lives, and a distinct token per occurrence
    proxy. Regression `entity_tokens_resolve`. Persistence needs a document round trip that this
    crate does not own; it stays open.

15. **`smoothGeometry` direction (register 73).** **Checked (2026-12-21):** the edge curve is
    extracted over the full parameter range with no reversal and only a rigid proxy transform, so
    it runs from the start vertex to the end vertex; a failed extraction is code 2. The crate's
    limit model (`limit.rs`) evaluates the curve from start to end. Regression
    `smooth_geometry_runs_start_to_end`. The limit surface itself is the crate's model (see
    "Modeling choices" below).

16. **Handle validity after an edit (register 74, open).** The crate's handles are cage-scoped
    slot ids: an edit keeps the slots of the entities it keeps, so their handles stay valid;
    entities removed by an edit or by an undo leave their slot empty and their handles fail with
    code 2 (a missing cage element). Regression `handles_after_edit_and_undo`. Whether the
    reference keeps handles across an edit needs an interactive session; it stays open.

17. **`parentFormFeature` (register 87, resolved).** **Checked (2026-12-21):** the getter reads
    the body's stored feature reference; a missing target or a failed resolution is code 2 and
    there is no design-type test on the path. Direct-modeling bodies have no such reference. The
    crate returns the feature of a `FormFeature`-owned collection and code 2 for a body created
    through a Component collection. Regression `parent_form_feature_follows_the_owner`.

18. **Object-snap details (register 88, narrowed).** Settled: the search order (visible B-Rep
    bodies, visible mesh bodies, curves of visible sketches), the earlier candidate winning ties,
    and `offset` displacing along the stored vector (zero for mesh hits, the sketch search vector
    for sketch hits, the face normal for B-Rep hits). The crate snaps on the non-soft position
    path of `editForm` and on the vertices created by `insertEdge`, `insertPoint` (simple mode)
    and `subdivide`, and validates a non-null `snapDirection` as a transform without scaling
    even when object snap is off. Open: whether the edited body is excluded, occurrence and
    face/curve order, the meaning of the sketch vector, the exact displacement formula, and the
    projection of an off-edge `addEdgePoint` point (the crate projects onto the edge's chord).
    Regression `snap_direction_validation` and the snapping unit tests in `ops.rs`.

## Modeling choices outside the register

- **Primitive cages.** Box and quadball are the boundary grid of their control lattice (a hollow
  shell, topologically a sphere), cylinder an open tube, sphere pole-collapsed with triangle
  bands, torus a wrapped grid, plane an open grid; see the `creation` module doc.
- **Limit surface.** `limit.rs` evaluates the smooth geometry from the cage on every read (vertex
  limit masks, crease and boundary rules, cubic edge curves, one bicubic patch per quad and
  bilinear patches for star faces). It is this crate's model, not the reference surface.
- **Editing operations.** `ops.rs` models extrusion (the region's boundary is duplicated and
  joined to the original by side quads, the region faces move onto the copy, creases are kept
  on the copy when asked), edge insertion (item 12), point
  insertion (simple: the recorded points split their edges and consecutive points on one face
  are joined; exact: the point at the fraction is carried around the edge ring of the recorded edge —
  the whole ring, or up to the parallel edge when one is given — and joined across the crossed
  quads), subdivision (consistent quads become a `length × width` grid along their
  UV directions; other selections cut every side into `length` pieces and star faces fan around
  a centre vertex; neighbours keep the new side vertices as T-junctions) and soft modification
  (a factor per vertex — 1 on the selection, falling to 0 at the edge of the region measured by
  distance, face rings or a rectangular face region — with the falloff `(1 − t)^(2^weight)`).
- **Undo.** Every successful edit records the previous cage, name and derived-body name under a
  transaction id; one manager call is one transaction, and `TsplineBodies::undo`/`redo` step
  whole transactions across bodies. A refused edit records nothing.
