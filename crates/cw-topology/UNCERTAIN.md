# cw-topology: behaviour not yet confirmed against Fusion

Each item below is a choice this crate made where Fusion's exact behaviour is not yet
confirmed. Each has a matching ignored test in `tests/uncertain.rs` that pins the current
behaviour and says what to compare against Fusion. To confirm an item, run the described
check in Fusion, update the code if needed and remove the `#[ignore]`.

## Loops and faces

1. **A seam face on a periodic surface is modelled as one loop**: the loop runs the seam
   edge twice in opposite directions plus the closed rim circles, so the face has one loop
   and no outer-loop choice of its own. Where: the `Face.loops` model (`entities::Face`),
   `tests/periodic.rs`. Test: `periodic_faces_use_one_seam_loop`.
   **Open check:** build a full cylinder side in Fusion and read `BRepFace.loops`: the
   number of loops reported and their `isOuter` values. One loop matches this crate; two
   loops, both outer, means the crate's layout must change.
2. **Inner-loop containment is checked on planar faces only**: the loop points are
   projected onto the face plane (point-in-polygon, segment crossing; a signed-area guard
   skips degenerate projections). Containment alone is this crate's validation rule: the
   winding direction of an inner loop is not checked, either winding passes. Non-planar
   faces skip the check because it needs p-curves, which this crate defers to the
   construction round. Where: `validity::check_faces`, `validity::check_planar_loops`.
   Test: `non_planar_containment_is_skipped`.
   **Open check:** Fusion is known to reject an inner loop outside its outer loop on curved
   faces as well, so the planar-only skip is a deferral, not parity. Compare what Fusion's
   body check reports for the pinned fixture (an inner loop far outside the outer loop on a
   curved face).
3. **A loop touching the outer loop counts as not inside**: a point on an outer-loop
   segment or vertex is outside (the boundary is outside), and crossing or collinear
   overlap is rejected. Where: `planar::point_in_polygon`, `planar::segments_intersect`.
   Test: `touching_loops_are_rejected`.
   **Open check:** the fixtures isolate an otherwise-contained vertex contact and an
   otherwise-contained shared-segment contact. Build both in Fusion and record whether its
   body check accepts or rejects each.

## Traversal

4. **`partner` on a non-manifold edge returns the first other co-edge** in edge
   back-reference order. Where: `traversal::coedge_partner`. Test:
   `partner_on_edge_used_more_than_twice_returns_first_other`.
   **Open check:** on an edge used by three or more co-edges, record which co-edge Fusion
   returns as the partner of each. This crate's first-other rule is its own choice.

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
   **Open check:** on a cone apex or sphere pole edge in Fusion, record what `BRepEdge.geometry`
   and the edge's evaluator return. This crate's stand-in curve, its exemption from the
   code-37 check and the singular-locus check are a scheme of its own.

## Orientation and ownership

6. **Face sense, loop role and co-edge trim data are not stored**: a face carries no
   independent surface sense — orientation lives only in the co-edge winding and the shell
   flags; a loop's role is inferred from list position (first loop = outer), a local
   construction default; a co-edge cannot retain a UV trim or a parameter direction. The
   pin exercises the winding-reversal path only; it does not assert the loop-role rule or
   the absence of a UV trim representation. Possible extension: `Face.sense` (normal flip,
   default false), `Loop.is_outer` (default: first loop; allows two outer loops on a full
   cylinder side) and `CoEdge.trim: Option<UvTrim>` with its parameter direction, all
   behind constructors before downstream code depends on the public struct layouts.
   Where: `entities::Face`, `entities::Loop`, `entities::CoEdge`. Test:
   `face_sense_and_trim_are_not_stored`.
   **Open check:** on a reversed face in Fusion, read `BRepFace.isParamReversed`, each loop's
   `isOuter` and each co-edge's `isOpposedToEdge` and parameter range; the crate stores none
   of these and expresses reversal only through the winding flags.

7. **Wire bodies cannot own edges**: every co-edge must belong to a face loop
   (`CoEdge.in_loop` is not optional) and shells own only faces, so a wire body has nowhere
   to own its edges or record their ordered uses. Unused-edge validation is absent, not
   narrower: `check_references` accepts a bounded edge with zero uses. Possible extension:
   a `Wire` entity holding an ordered co-edge list and
   `CoEdge.owner: Loop(LoopId) | Wire(WireId)`, with unused-edge validation against both
   owners. Where: `entities::CoEdge`, `entities::Loop`, `validity::check_references`. Test:
   `wire_edges_have_no_owner`.
   **Open check:** Fusion offers wire bodies (`BRepWire`, `BRepWire.coEdges` in order);
   this crate has no wire, so a wire use fails closed until a wire owner lands.

## Seams

8. **The seam check consults periodicity and direction only**: a seam is the opposed pair
   in one loop; the rule requires the face's surface to be periodic in U or V and the pair
   to be opposed. Without co-edge UV trims (item 6) the crate cannot check which periodic
   direction the seam runs along or whether the edge lies on the surface at all, so an
   opposed pair passes even when the seam edge is nowhere near the surface. Where:
   `validity::check_edge_pair`. Test: `seam_edge_off_the_surface_is_accepted`.
   **Open check:** build the pinned fixture (an opposed pair off the surface) in Fusion and
   record whether its body check rejects it; a rejection means this crate's rule is too
   loose.
