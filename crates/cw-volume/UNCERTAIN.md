# Unconfirmed behavior in cw-volume

Each item below is a choice the crate makes where Fusion's behaviour is not yet confirmed, or
where a known difference from Fusion is kept on purpose for now. Each is pinned by a test named
below. Items 3, 7, 11, 14 and 15 run their pins as active regressions of the documented
behaviour; the others keep a test marked `#[ignore = "needs differential confirmation"]` that
says what to compare against Fusion.

1. **Order of `allPossibleNodeTypes`.** Membership is settled: 53 node ids, 44 visible after the
   nine hidden ones are removed. The crate returns its static registration order. Open check:
   list `allPossibleNodeTypes` in Fusion and compare the order. Isolated in
   `registry::all_possible_node_types`; test `uncertain_node_type_order`.
2. **Full ordered pin tuples.** For the operator, `SmoothMinimum`, Combine/Split and channel
   nodes the crate infers each pin's value type from the node name suffix inside the `PinDecl`
   table and records the input kinds as declared. The `SmoothMinimum` pin names
   `"sdf_a"`/`"sdf_b"` are the crate's own. Open check: read each node's input and output pins
   (name, value type, input kind, in order) in Fusion and compare. Isolated in `registry.rs`;
   test `uncertain_full_pin_tuples`.
3. **Formula engine.** The crate's grammar: `^` binds tightest, then `*` `/` `%`, then `+` and
   binary `-` (same level, left-associative). Known differences from Fusion, kept as active
   regressions: Fusion groups `^` left-associatively (`2^3^2` is 64 there, 512 in the crate);
   Fusion gives no error for a trailing operator (`"1 +"` evaluates as `1`) or an unterminated
   `(`, where the crate rejects the formula when it is parsed. Matching behaviour: whitespace is
   ignored; `rnd()` returns a uniform value in [0, 1) that differs between runs, `rnd(x)` a
   uniform value between 0 and `x`, `rnd(lo, hi)` the value `lo + u·(hi − lo)`; the function
   names accepted are exactly those of `Function::from_name` (there is no `sign`), with
   `S`/`P` as aliases of `sum`/`product`; `FunctionBinaryVectorScalar` binds `x`, `y`, `z` and
   `t`. Isolated in `formula.rs`; test `uncertain_formula_gaps`.
4. **Control-point interpolator maths.** Settled: an empty map gives 0, values clamp to the first
   and last keys outside the key range, and the left point's interpolation kind is used between
   two keys. The crate uses a Hermite segment with neighbour-difference tangents for Cubic and
   Smooth, and Nearest ties go to the left point. Open check: sample Cubic, Smooth and Nearest
   maps between keys in Fusion (including the midpoint) and compare. Isolated in
   `properties::cpmap_eval`; test `uncertain_interpolator_maths`.
5. **Defaults and formulas of the noise and shaping nodes.** The crate implements its own maths
   for the noise, falloff, sine-wave, coordinate-mapper, smooth-minimum, function, operator and
   referenced-geometry nodes, and for the individual expressions of the cylinder's cap-style
   branches. Known differences:
   - Perlin: Fusion's node is gradient noise with a cubic fade (3t² − 2t³), octave weight
     (2·persistence)^i and output amplitude·sum, defaults amplitude 1, stride (0.5, 0.5, 0.5),
     fractal depth 1, persistence 0.35 (seed default 0 unconfirmed). The crate runs value noise
     with a quintic fade, weight persistence^d, frequency 2^d/stride, stride 1 and persistence
     0.5.
   - Voronoi: in Fusion `FNumber` selects the distance to the n-th closest feature point;
     Euclidean mode gives the raw distance, Manhattan the raw L1 distance; octave weight
     (2p)^i; output amplitude·sum of distances with no range mapping; persistence default 0.35.
     The crate maps the distance onto [−1, 1] via 1 − 2·min(1, dist/cell), reads `FNumber` as
     features per axis and defaults persistence 0.5.
   - SmoothMinimum: in Fusion the `type` property picks one of six smoothing kinds (an unknown
     name picks the first), `maximum` turns the node into a smooth maximum (the negated smooth
     minimum of the negated inputs), a negative tolerance is rejected, and the tolerance default
     is 0.05. The crate ignores the kind and clamps the result at `maximum`.
   - SineWave: Fusion gives amplitude·sin(2π·(dot(direction, p) − shift)/wavelength) with the
     direction used as stored (not normalised), ignores the `cosine` property, and gives no
     value for a zero wavelength or zero-length direction. The crate normalises the direction,
     adds the shift and switches to cosine when asked; with a unit direction and shift 0 the
     values agree.
   Open checks: the maths of the six smoothing kinds, SphereUVW, TransformCoords,
   FalloffMapping and BinaryOperatorScalar; ReferencedGeometrySDF needs the geometry crates.
   Test `uncertain_node_maths`.
6. **Per-node property usability.** Settled: Fusion reports code 22 when a node's own
   properties are not usable, with a rule that differs per node type, and code 24 when a
   connected input id is not in the graph. The crate treats every stored property value as
   usable. Open check: for each node type, find property values Fusion reports as code 22.
   Isolated in `graph::has_good_inputs`; test `uncertain_property_usability`.
7. **Level-set formula.** The crate evaluates the portable level-set formula
   `max(1 − clamp(lattice_density,0,1) − clamp(lattice_cellshape,0,1), B)` with a lattice (B =
   `boundary_sdf`, plus texture cell shape × texture density when textured). Settled outcomes of
   `evaluateLevelSet`: no model gives code 2, a missing evaluator code 2, a field that fails to
   evaluate code 3, otherwise a scalar sample of the volume's boundary field (from the
   boundary_sdf, lattice_cellshape and lattice_density channels). Open check: whether Fusion's
   sampled values equal the portable formula's. Test `uncertain_level_set_formula` (active).
8. **Custom SDF callbacks.** Settled: a custom SDF is registered with a bounding-box callback
   `() → SDFBBox` and a distance callback `(x, y, z) → double` receiving bare coordinates. The
   crate passes the callback value through unchanged and allows concurrent calls. Open checks:
   the coordinate frame of the points passed, whether evaluation or display is clipped to the
   reported box, what happens when a callback throws, and the call count, order, batching and
   threading. Test `uncertain_callback_frame`.
9. **Transform-reference timing.** Settled: an occurrence move is picked up when the design
   recomputes, not when a field is evaluated; after the occurrence is deleted the reference is
   empty from the next recompute on; setting a transform reference with no volumetric model
   fails, and a failed request gives code 3. The crate reads the occurrence's current transform
   at evaluation time. Open check: what evaluation returns for an emptied reference, and whether
   a move is visible to an evaluation made before the next recompute. Isolated in `model`; test
   `uncertain_transform_reference`.
10. **Odd `beams` length.** Fusion does not reject an odd `beams` length. The crate accepts it,
    reads pairs left to right and leaves the trailing index unpaired. Open check: build a beam
    network with an odd index list in Fusion and compare the beams drawn. Isolated in
    `properties::BeamNetwork` validation; test `uncertain_odd_beams`.
11. **Zero-length `primaryAxis`.** Settled: `setPlaneSampling` with a zero-length
    `primaryAxis` fails with code 100 (zero-length vector); a non-zero axis that is not
    perpendicular gives code 3. The crate's `ZeroLengthPerpendicularTest` (code 100) matches.
    Test `uncertain_plane_sampling_zero_axis` (active).
12. **NaN or overflowing `elementSize`.** Settled: a NaN `elementSize` passes the `≤ 0` check in
    Fusion as in the crate, and sampling then fails because the point count cannot be
    allocated. The crate fails with code 2 (its point budget). Open check: the error code Fusion
    reports for this input, in `setBoundingBoxSampling` and `setPlaneSampling`. Test
    `uncertain_nan_element_size`.
13. **Output-node identity.** Settled mapping of `outputNode` ordinals to channels: primary graph
    0 boundary_sdf, 1 lattice_density, 2 color, 3 lattice_cellmapping, 4 voltex_density,
    5 voltex_cellmapping; cell graph 6 lattice_cellshape and 7 voltex_cellshape, and Fusion's
    cell graph also accepts 1 and 4 for those two channels, which the crate rejects. An ordinal
    outside the set gives null without an error; a missing channel node gives code 2. Density,
    shape and SDF channels are scalar, colour is colour, coordinate channels are vector. Open:
    Fusion gives the output nodes no name through `outputNode`; the crate's
    `"output:<TypeName>"` names are its own convention. Test `uncertain_output_node_names`.
14. **`canEvaluateGraph`.** Settled: for model type 1 only the lattice channels are checked and
    for type 2 only the texture channels; each checked channel must evaluate successfully with a
    value. Type 3 checks every channel node. An empty channel-node list gives true. Fusion does
    not check that each required channel has a channel node, so types 1 and 2 can return true
    where the crate reports `ChannelNotPresent`; extra channel nodes are ignored by both. A
    channel whose field cannot be found gives outcome 6, an out-of-range entry code 9. The
    crate's type-3 check matches. Isolated in `graph::can_evaluate_graph`; test
    `uncertain_can_evaluate_textured_lattice` (active).
15. **Plane SDF formula.** Settled: Fusion's plane distance is the raw dot product
    `(p − origin)·normal` with no normalisation, so a normal (0, 2, 0) gives 10 where the crate
    gives 5, and a zero normal gives 0 where the crate gives NaN. The crate normalises the
    normal. Isolated in `eval::sdf`; test `uncertain_plane_sdf` (active).
16. **Boundary SDF source.** Settled: setting the boundary body connects that body to the
    `boundary_sdf` channel, so the channel need not be empty when the BoundarySDF output node is
    unconnected; `ReferencedGeometrySDF` takes a reference geometry and source and target
    transforms. The crate fails such evaluations with code 3. Open check: whether, after setting
    the boundary body and leaving the BoundarySDF output unconnected, Fusion's level-set samples
    follow the body. The body's own distance field needs the geometry crates. Tests
    `uncertain_boundary_sdf_source` (in `model`) and
    `uncertain_boundary_sdf_source_evaluation` (in `sampler`).
