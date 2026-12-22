# cw-topology: behaviour not yet confirmed against Fusion

Each item below is a choice this crate made where Fusion's exact behaviour is not yet
confirmed. Each has a matching ignored test in `tests/uncertain.rs` that pins the current
behaviour and says what to compare against Fusion. To confirm an item, run the described
check in Fusion, update the code if needed and remove the `#[ignore]`.

## Loops and faces

1. **A seam face on a periodic surface is modelled as one loop** ("model A" of the
   construction spec): the loop runs the seam edge twice in opposite directions plus the
   closed rim circles, so the face has one loop and no `isOuter` choice of its own. Spec
   section 6.7 describes `isOuter` as true for the single outer loop of a face and
   confirms a face on a closed periodic surface such as a full cylinder side can have two
   loops and no inner loop, both reporting true; whether Fusion stores this seam face as
   this crate's single loop or as such a two-loop layout is what the pin compares.
   Where: the `Face.loops` model (`entities::Face`),
   `tests/periodic.rs`. Test: `periodic_faces_use_one_seam_loop`.
   **Resolution wave 2026-12-21 — pin stands.** The kernel's seam machinery is real — `EDGE::periodic` (an edge is periodic when its two endpoints coincide and its curve is periodic), coedge-level seam repair (`TIDY_PCURVES::set_heal_closed_seams`, `coedge_on_wrong_seam`, `coedges_disconnected_at_seam`), `api_split_periodic_faces` (splits periodic faces during healing) and UV-space loop classification in `validate_face_loops_v219` — so a seam face carrying a seam edge is a supported kernel representation. But no decompiled body states the loop count of a seam face (this single loop vs the spec's two-loop layout); the bodies do not settle it. Needs a live Fusion check.
2. **Inner-loop containment is checked on planar faces only**: the loop
   points are projected onto the face plane (point-in-polygon, segment
   crossing; a signed-area guard skips degenerate projections). Containment
   alone is this crate's validation rule: the winding direction of an inner
   loop is not checked, either winding passes. The builder spec describes the
   usual loop-direction rule and leaves it uncertain whether a reversed
   loop is repaired by the kernel, so builder parity stays open. Non-planar
   faces skip the check because it needs p-curves, which are
   deferred to the construction round. Where: `validity::check_faces`,
   `validity::check_planar_loops`. Test: `non_planar_containment_is_skipped`.
   **Resolution wave 2026-12-21 — pin stands, annotation qualified (review fix).** `validate_face_loops_v219` builds a UV-space `ps_polygon` per loop (ray-crossing parity; loops classified periphery/separator/hole by winding and area) and calls `ps_polygon::contain`, so curved faces can undergo UV containment — but containment is not unconditional: the validator has classification-dependent paths that bypass it (loopless spheres and tori are accepted, isolated-vertex loops get their own outcome, separator loops go through `separator_containment`), and degenerate loops are skipped (`LOOP_DEGEN`, "Containment checking is not performed on detected degenerate loops."). This crate's planar-only skip is broader than the kernel's — a p-curve deferral, not parity; the pin records the skip, and what the kernel does with the pinned fixture (a loop far outside the outer loop on a curved face) stays open.
3. **A loop touching the outer loop counts as not inside**: a point on an outer-loop
   segment or vertex is outside (the boundary is outside), and crossing or collinear
   overlap is rejected. Spec test 56 notes nested/touching loop ambiguity. Where:
   `planar::point_in_polygon`, `planar::segments_intersect`. Test:
   `touching_loops_are_rejected`.
   **Resolution wave 2026-12-21 — pin stands, conclusion qualified (review fix).** The strict side test `0.0 < cross` is one branch of native containment: a point exactly on an outer-loop segment or vertex gives cross = 0 in that branch, but other branches of `ps_polygon::contain` can answer true outright (a classification shortcut) or retry with a different query point, and `ps_polygon::self_intersects` intersects one polygon against itself — it cannot establish rejection between two separate loops. The kernel's verdict for a touching inner loop is therefore not settled by the decompiled bodies. The mechanisms also differ: the kernel works on UV-space `ps_polygon` while this crate projects onto the face plane and checks planar faces only. The pin records this crate's boundary-is-outside rule; the fixtures isolate an otherwise-contained vertex contact and an otherwise-contained shared-segment contact, so a confirmation run in Fusion compares boundary contact against loops that fail containment for other reasons.

## Traversal

4. **`partner` on a non-manifold edge returns the first other co-edge** in edge
   back-reference order; spec section 6.8 leaves which co-edge Fusion returns for an edge
   with more than two co-edges unconfirmed. Where: `traversal::coedge_partner`. Test:
   `partner_on_nonmanifold_edge_returns_first_other`.
   **Resolution wave 2026-12-21 — pin stands.** `COEDGE::set_partner` and the `COEDGE(EDGE*,bool,COEDGE*,COEDGE*)` constructor show the kernel stores a co-edge's partner as an explicit pointer set at construction/edit, not a scan over the edge's back-references. Which co-edge an edge reports as partner on a non-manifold edge is therefore a stored relationship; no body derives it from back-reference order. This crate's first-other-in-back-reference-order heuristic is a divergence.

## Degenerate edges

5. **A degenerate (zero-length) edge keeps a stand-in curve**: the cw-geom factories
   reject coincident line ends and zero radii, so no real curve exists for a zero-length
   edge; the model stores any curve. The outcome-code-37 vertex-versus-curve agreement
   check applies to every bounded edge (`validity::check_edge_curve`), but degenerate
   edges are exempt — their curve is a stand-in with no trimmed geometry, so a stand-in
   far from the vertex is accepted. Every use of a degenerate edge is separately checked
   to sit on the singular locus of the owning face's surface
   (`validity::check_degenerate`, `point_is_on_singular_locus`). Where:
   `entities::Edge::is_degenerate`, `validity::check_degenerate`,
   `validity::check_edge_curve`. Test: `degenerate_edge_curve_is_unchecked`.
   **Resolution wave 2026-12-21 — pin stands.** The kernel refuses curve-property queries on a degenerate edge (`EDGE_DEGEN`, "Asking for a curve property of a degenerate edge") and routes pole geometry through the apex family (`coedge_end_at_apex`, `coedge_start_at_apex`, `cone_apex`), rather than binding a stand-in curve. This crate keeps a stand-in curve, exempts it from the code-37 agreement check, and checks the singular locus instead — a different, deliberate scheme.

## Orientation and ownership

6. **Face sense, loop role and co-edge trim data are not stored** (review finding 11,
   spec sections 6.6–6.8): a face carries no independent surface sense — orientation
   lives only in the co-edge winding and the shell flags; a loop's role is inferred from
   list position (first loop = outer), a local construction default rather than a spec
   rule; a co-edge cannot retain its optional UV trim or parameter direction. The pin
   establishes the winding-reversal path only; it does not assert the loop-role rule or
   the absence of a UV trim representation. Sketch: `Face.sense` (normal flip, default
   false), which fits section 6.6's parametric-reversed flag, `Loop.is_outer`
   (default: first loop), which fits section 6.7 and can represent two outer loops on a
   full cylinder side, and `CoEdge.trim: Option<UvTrim>` with the parameter direction,
   which fits section 6.8 if the trim direction stays independent of opposition to the
   3D edge — all behind constructors before downstream code depends on the public struct
   layouts. Where: `entities::Face`, `entities::Loop`, `entities::CoEdge`. Test:
   `face_sense_and_trim_are_not_stored`.
   **Resolution wave 2026-12-21 — pin stands, annotation qualified (review fix).** Face sense is stored: `EDGE::set_sense`/`COEDGE::set_sense` and a `FACE(LOOP*,LOOP*,SURFACE*,int)` constructor. The co-edge parameter data is derived, not independent trim storage: `COEDGE::param_range` returns the owning edge's `EDGE::param_range` adjusted for the co-edge sense, and optional p-curve storage is a separate co-edge geometry setter taking a nullable p-curve. The pin is a winding regression: it exercises the winding-reversal path only and cannot establish the absence of trim fields or of a loop role. This crate stores no face sense, infers loop role from list position and keeps no UV trim; the pin records that reversal lives entirely in the winding flags.

7. **Wire bodies cannot own edges** (review finding 12, spec sections 6.8 and 6.11):
   every co-edge must belong to a face loop (`CoEdge.in_loop` is not optional) and shells
   own only faces, so a wire body has nowhere to own its edges or record their ordered
   uses. Current unused-edge validation is absent, not narrower: `check_references`
   accepts a bounded edge with zero uses. Sketch: a `Wire` entity
   holding an ordered co-edge list and `CoEdge.owner: Loop(LoopId) | Wire(WireId)` — the
   owner enum allows a null loop and ordered wire uses — with unused-edge validation
   against both ownership paths. The sketch needs the owner chain the spec gives:
   shell → wire → owning body (section 6.11: the wire's parent is its body). Where:
   `entities::CoEdge`,
   `entities::Loop`, `validity::check_references`. Test: `wire_edges_have_no_owner`.
   **Resolution wave 2026-12-21 — pin stands.** The kernel has a full WIRE class (ASMEULR232): `WIRE(COEDGE*,WIRE*)` with `set_next`/`set_coedge`/`set_body`/`set_shell`, `WIRE::owner`, `COEDGE::wire()` and `COEDGE::set_wire`, `BODY::set_wire`/`SHELL::set_wire`, `extract_wire`, and `OWNER_NOT_LOOP` ("owner of coedge must be of type LOOP") — a co-edge owner that may be a WIRE with ordered uses, exactly this register's `CoEdge.owner: Loop|Wire` sketch. This crate has no Wire, so a wire use fails closed; the pin stands until the owner chain lands.
## Seams

8. **The seam check consults periodicity and direction only** (review finding 13): a
   seam is the opposed pair in one loop; the rule requires the face's surface to be
   periodic in U or V and the pair to be opposed. Which periodic direction the seam runs
   along, and whether the paired trims actually lie across the seam, need the co-edges'
   UV trim data — deferred with item 6 — so an opposed pair passes even when the seam
   edge is not a seam of the surface at all. Compare with Fusion's seam validation,
   which checks the relevant periodic direction and the two UV uses. Where:
   `validity::check_edge_pair`. Test: `seam_edge_off_the_surface_is_accepted`.
   **Resolution wave 2026-12-21 — pin stands.** The kernel validates that a seam co-edge actually lies across the surface's periodic direction — `EDGE::periodic`, `u_seam_intersect`/`v_seam_intersect`, `TIDY_PCURVES::coedge_on_wrong_seam`/`coedges_disconnected_at_seam`, and `api_split_periodic_faces` — which needs the co-edge's UV trim. This crate's rule consults only surface periodicity and opposed direction, so an opposed pair passes even when the edge is nowhere near the surface; the trim-dependent check is deferred with item 6.