# Unconfirmed behavior in cw-volume

Each item below is the choice the crate makes where the decompiled bodies leave a behaviour
open. Each has a test marked `#[ignore = "needs differential confirmation"]` that states what
to compare against Fusion. Numbers refer to the UNCERTAIN register of the volumetric
feature map (section 12) where an item exists there.

1. **U-54 — order of `allPossibleNodeTypes`.** The membership is settled (53 registry ids, 44
   visible after removing the nine hidden ones), but the order is the iteration order of the
   registry's name-keyed hash map, which depends on the hash of each name, the bucket count and
   the load-time registration order. The crate returns the static registration order. Isolated in
   `registry::all_possible_node_types`; test `uncertain_node_type_order`.
2. **U-55 — full ordered pin tuples and per-property ranges.** The registry table in the spec
   gives value types and input kinds only where the decompile text says so; for the operator,
   `SmoothMinimum`, Combine/Split and channel-node pins the value type is inferred from the node
   name suffix and the input kind is not recorded. The crate infers those value types from the
   name suffix inside the `PinDecl` table (no separate marker field) and records the input kinds
   as declared. Isolated in `registry.rs`; test `uncertain_full_pin_tuples`.
3. **U-59 — formula engine gaps.** Binary minus and its precedence, associativity of `^`,
   whitespace and error handling, the seeding of the one- and two-argument `rnd` generator, and
   the variable names of `FunctionBinaryVectorScalar` (`t` is the scalar pin name). The crate
   parses binary minus at the `+` precedence level left-associative, makes `^` right-associative,
   and seeds the argument-taking `rnd` from the first generator. Isolated in `formula.rs`; test
   `uncertain_formula_gaps`.
4. **U-62 — control-point interpolator maths.** Empty map 0, ends clamp, the left point's
   interpolator is used, and a Hermite segment form with zero end slopes exist (settled); which of
   Cubic and Smooth uses the Hermite form, each one's tangent rule, and Nearest's tie at the
   midpoint are open. The crate uses the Hermite form for Cubic and Smooth with neighbour
   difference tangents, and nearest-ties-to-left. Isolated in `properties::cpmap_eval`; test
   `uncertain_interpolator_maths`.
5. **U-84 — defaults and formulas of the remaining nodes.** The noise, falloff, sine-wave,
   coordinate-mapper, smooth-minimum, function, operator and referenced-geometry nodes have no
   settled defaults or formulas (the five SDF primitives do). The crate implements reference
   maths for each and flags them in `eval/`; tests `uncertain_node_maths`.
6. **U-56/U-84 — per-node property usability.** What makes a node's own properties unusable in
   `node_has_good_inputs` (outcome 22) is per node type and open; the crate treats every stored
   property value as usable. Isolated in `graph::has_good_inputs`; test
   `uncertain_property_usability`.
7. **U-66 — level-set formula link.** The portable level-set formula is settled
   (`max(1 − clamp(lattice_density,0,1) − clamp(lattice_cellshape,0,1), B)` with a lattice, B =
   `boundary_sdf` plus texture cell shape × texture density when textured); open is whether
   `evaluateLevelSet` evaluates exactly this formula and whether the shader-only surface-pattern
   term is reachable. The crate evaluates the portable formula; test
   `uncertain_level_set_formula`.
8. **U-52/U-52b — custom SDF callback frame and scheduling.** The coordinate frame passed to the
   callback, whether evaluation or rendering is clipped to the reported box, how downstream
   evaluation uses the box the adapter reads, what happens when the callback throws, and the call
   count/order/batching/threading are open. The crate forwards the callback value unchanged and
   tolerates concurrent calls; test `uncertain_callback_frame`.
9. **U-81 — transform-reference occurrence semantics.** When evaluation picks up an occurrence
   move, and what happens if the occurrence is deleted, are open; the crate reads the occurrence's
   current transform at evaluation time. Isolated in `model`; test `uncertain_transform_reference`.
10. **U-63 — odd `beams` length.** An odd `beams` length is not rejected by an explicit check;
    the crate accepts it (pairs are read left to right, the trailing index unpaired). Isolated in
    `properties::BeamNetwork` validation; test `uncertain_odd_beams`.
11. **U-86 — zero-length `primaryAxis` code.** Whether `setPlaneSampling` with a zero-length
    `primaryAxis` reports the core code 100 from `isPerpendicularTo` or its own code 3 is open;
    the crate propagates the core error (code 100). Isolated in `sampler::set_plane_sampling`;
    test `uncertain_plane_sampling_zero_axis`.
12. **U-64b — NaN or overflowing `elementSize`.** A NaN `elementSize` is not refused by the
    `≤ 0` check; the huge count passes the `≥ 2` test and the point allocation fails. The crate
    saturates the quotient and fails the allocation with code 2; the observable original result is
    open. Isolated in `sampler::set_bounding_box_sampling`; test `uncertain_nan_element_size`.
13. **Output-node identity.** The built-in output nodes are instances of the hidden channel node
    types (`ScalarChannel`/`VectorChannel`/`ColorChannel`, confirmed by the type assertions in
    `VolumetricXLayer10` output-channel assertion strings, section 13); their names in `GraphNodes` and
    the exact channel-descriptor mapping of each output type are not settled. The crate names
    output nodes `"output:<TypeName>"` and maps descriptors per section 10.3; test
    `uncertain_output_node_names`.
14. **canEvaluateGraph for model type 3.** The decompiled branch checks every channel node for
    `VolFieldModelType::TexturedLattice` and no required-channel presence test runs; the feature
    map only describes the lattice (type 1) and textured (type 2) sets. The crate checks every
    channel node for type 3. Isolated in `graph::can_evaluate_graph`; test
    `uncertain_can_evaluate_textured_lattice`.
15. **Plane SDF formula.** `PlaneSDF` defaults (origin (0,0,0), normal (0,0,1)) are settled but
    its evaluation formula is not recorded. The crate uses the signed plane distance
    `dot(p − origin, normal/|normal|)`. Isolated in `eval::sdf`; test `uncertain_plane_sdf`.
    **Resolved (2026-12-21, decompiled):** the evaluator is a plain dot product with no
    normalization anywhere. `AVKPlaneSDF::getEvaluatorForPin` (1803061c0) builds a closure
    capturing the node's stored origin/normal fields; the lambda `operator()` (1803149a0)
    computes `d = (p.x − origin.x)·normal.x + (p.y − origin.y)·normal.y + (p.z − origin.z)·normal.z`.
    No division by |normal| exists in the constructor (1801854d0), the property binders, or the
    evaluator, so a non-unit normal is stored and used as-is. The crate normalizes, so it
    matches the original only for unit normals: for a non-unit normal the original returns the
    raw dot product (e.g. normal (0,2,0) gives 10 where the crate gives 5) and for a
    zero-length normal the original returns 0 where the crate returns NaN. The pin's test values
    use unit normals, so they hold under both conventions; the divergence assertions below are
    active regressions of the documented crate convention.
16. **Boundary SDF source.** The feature map settles that the level-set formula reads a
    `boundary_sdf` channel but not what fills it when nothing is connected to the BoundarySDF
    output node (the boundary body's own SDF would need the geometry crates). The crate fails
    such evaluations with code 3; tests `uncertain_boundary_sdf_source` (the structural half,
    in `model`) and `uncertain_boundary_sdf_source_evaluation` (the level-set half, in
    `sampler`).
