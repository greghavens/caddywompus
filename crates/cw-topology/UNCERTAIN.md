# cw-topology: behaviour not yet confirmed against Fusion

Each item below is a choice this crate made where Fusion's exact behaviour is not yet
confirmed. Each has a matching ignored test in `tests/uncertain.rs` that pins the current
behaviour and says what to compare against Fusion. To confirm an item, run the described
check in Fusion, update the code if needed and remove the `#[ignore]`.

## Loops and faces

1. **A seam face on a periodic surface is modelled as one loop** ("model A" of the
   construction spec): the loop runs the seam edge twice in opposite directions plus the
   closed rim circles, so the face has one loop and no `isOuter` choice of its own. Spec
   section 6.7 leaves `isOuter` unconfirmed for a face on a closed periodic surface that
   has two loops and no inner loop. Where: the `Face.loops` model (`entities::Face`),
   `tests/periodic.rs`. Test: `periodic_faces_use_one_seam_loop`.
2. **Inner-loop containment and winding are checked on planar faces only**: the loop
   points are projected onto the face plane (signed area, point-in-polygon, segment
   crossing). Non-planar faces skip the check because it needs p-curves, which are
   deferred to the construction round. Where: `validity::check_faces`,
   `validity::check_planar_loops`. Test: `non_planar_containment_is_skipped`.
3. **A loop touching the outer loop counts as not inside**: a point on an outer-loop
   segment or vertex is outside (the boundary is outside), and crossing or collinear
   overlap is rejected. Spec test 56 notes nested/touching loop ambiguity. Where:
   `planar::point_in_polygon`, `planar::segments_intersect`. Test:
   `touching_loops_are_rejected`.

## Traversal

4. **`partner` on a non-manifold edge returns the first other co-edge** in edge
   back-reference order; spec section 6.8 leaves which co-edge Fusion returns for an edge
   with more than two co-edges unconfirmed. Where: `traversal::coedge_partner`. Test:
   `partner_on_nonmanifold_edge_returns_first_other`.

## Degenerate edges

5. **A degenerate (zero-length) edge keeps a stand-in curve**: the cw-geom factories
   reject coincident line ends and zero radii, so no real curve exists for a zero-length
   edge; the model stores any curve and the check only requires the owning surface to have
   singularities somewhere (sphere, cone), not that the edge sits at a singular point. The
   vertex-versus-curve agreement check (B-Rep body definition outcome code 37) is deferred.
   Where: `entities::Edge::is_degenerate`, `validity::check_degenerate`. Test:
   `degenerate_edge_curve_is_unchecked`.