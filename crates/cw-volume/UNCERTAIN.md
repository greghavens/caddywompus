# Unconfirmed behavior in cw-volume

Each item below is the choice the crate makes where the decompiled bodies leave a behaviour
open. Each is pinned by a test that states what to compare against Fusion; the five items
resolved in the 2026-12-21 wave (3, 7, 11, 14, 15) run their pins as active regressions of
the documented divergences, and the remaining items keep a test marked
`#[ignore = "needs differential confirmation"]`. Numbers refer to the UNCERTAIN register of
the volumetric feature map (section 12) where an item exists there.

1. **U-54 — order of `allPossibleNodeTypes`.** The membership is settled (53 registry ids, 44
   visible after removing the nine hidden ones), but the order is the iteration order of the
   registry's name-keyed hash map, which depends on the hash of each name, the bucket count and
   the load-time registration order. The crate returns the static registration order. Isolated in
   `registry::all_possible_node_types`; test `uncertain_node_type_order`.
   **Checked (2026-12-21, decompiled): the mechanism is settled; the exact sequence stands
   open.** The registry is a name-keyed MSVC unordered_map: insertion hashes the name with
   FNV-1a (0xcbf29ce484222325 / 0x100000001b3), with load-factor growth (guard literal
   recorded in the registry); a parallel uuid-keyed map (16-byte uuid, own hash seed)
   backs the uuid-keyed lookup. Per-node registration records name + uuid + create/deserialise functors only
   (e.g. the "PerlinNoiseScalar" record plus its uuid string); pins are not in the
   registry. `allPossibleNodeTypes_raw` (Graph::vfunction26) iterates the vector from
   `avksdk::get_node_descriptions`, built by the registration helper walking the name-map's
   node chain — chain-node layout recorded in the registry (memcmp name comparison on
   rehash). The chain order within a bucket depends on insertion and rehash
   history, so the exact sequence is runtime-only; membership (44 visible names) stays
   settled. The pin stands.
2. **U-55 — full ordered pin tuples and per-property ranges.** The registry table in the spec
   gives value types and input kinds only where the decompile text says so; for the operator,
   `SmoothMinimum`, Combine/Split and channel-node pins the value type is inferred from the node
   name suffix and the input kind is not recorded. The crate infers those value types from the
   name suffix inside the `PinDecl` table (no separate marker field) and records the input kinds
   as declared. Isolated in `registry.rs`; test `uncertain_full_pin_tuples`.
   **Checked (2026-12-21, decompiled): the tuples are runtime-only; the inferred names
   stand.** Registration records name + uuid + create/deserialise functors only (e.g. the
   "PerlinNoiseScalar" and AVKBinaryOperator records); pins live in the node implementation
   classes, and the TS bridge reads the runtime graph node model through the object creator
   (`GraphNode::inputPins__get` / `outputPins__get`) —
   ordered tuples are not statically enumerable from the dump. The literals "sdf_a"/"sdf_b"
   are absent from every string pool, so the crate's SmoothMinimum pin names are a local
   convention. The earlier note's two
   addresses do not exist anywhere in the decompiled tree (stale note, recorded in the
   registry; do not cite). The pin stands.
3. **U-59 — formula engine gaps.** Binary minus and its precedence, associativity of `^`,
   whitespace and error handling, the seeding of the one- and two-argument `rnd` generator, and
   the variable names of `FunctionBinaryVectorScalar` (`t` is the scalar pin name). The crate
   parses binary minus at the `+` precedence level left-associative, makes `^` right-associative,
   and seeds the argument-taking `rnd` from the first generator. Isolated in `formula.rs`; test
   `uncertain_formula_gaps`.
   **Resolved (2026-12-21, decompiled):** all six gaps settle. Operator table (fills the
   parser context's operator slot from the char map; context ctor recorded in the
   registry): `^` →
   prec 0, `*`/`/`/`%` → prec 1, `+`/`-` → prec 2 — binary minus shares `+` precedence, and
   `-` has both a tag-2 binary node and a tag-1 unary node; the crate
   matches. Grouping pass: precedence buckets sorted ascending (`^`=0 → `*/%`=1 →
   `+-`=2); each bucket pass scans the flat list, an operator absorbs the items before and
   after it, and the assembled node stays in the list and becomes the left operand of the next
   same-precedence operator → LEFT-associative for every operator including `^`; the crate's
   binary minus matches, but the crate's `^` is right-associative — divergence: `2^3^2` is 64
   on the host, 512 in the crate. AST compiler: binary op with 2 operands → FFunction2, with
   1 operand → FFunction1 (unary fallback); a
   0-operand operator node returns NULL. Tokenizer scans chars [0x21..0x7a],
   skips whitespace silently (matches the crate), reads numbers as digit-then-optional-`.`+digit
   and everything else as an identifier; the parse loop recurses into paren groups
   and silently skips an unterminated `(`. `"1 +"`: no parse-time error — the trailing
   operator is never absorbed, compiles to NULL, the list compiler silently drops
   NULL items and the batch compiler stores the result without a NULL check; the
   only arity errors ("too few"/"too many operands" diagnostics, recorded in the
   registry) come from the harness-only arity path, whose sole caller is
   `avkTest::PortableRepresentationEval::process_scalar_function` — harness-only, not
   production. The crate's parse-time `Err` is a local design; the host surfaces the failure
   at eval-time (harness) or silently (production) — divergence. `rnd` evaluator (registered as "rnd"): 0 args → 53-bit uniform [0,1) from a 624-word TLS table
   seeded by `std::_Random_device()` (non-reproducible across runs); 1 arg → uniform [min(x,0),
   max(x,0)]; 2+ args → `(hi−lo)·u + lo` (the same formula as the crate's
   `lo + u*(hi−lo)`); the seeding is runtime-only and the crate's system random device matches
   in spirit. Variable names: `FunctionBinaryVectorScalar` (name and signature string
   "f(xyz, t)" registered); the node's evaluator pushes the
   x/y/z/t variable slots — the crate's `t` binding matches; a doc string about using 'x',
   'y' and 'z' for the 3 components of the input corroborates the vector
   names, and the x/y/z function properties sit in the same string region. Bonus: the registered name
   set matches the crate's `Function::from_name` exactly — atan, atan2, exp, log, sqrt, pow,
   abs, floor, ceil, round, isnan, min, max, mod, rnd, sum, product, norm, norm2, sin, cos,
   tan, sinh, cosh, tanh, acos, asin, clamp, select, plus constants pi/pi2/e and
   the single-char aliases "S"=sum / "P"=product; an earlier "sign"
   reading was a misdecode — the cited function is the `isnan` evaluator (its name bytes
   decode to "isnan"). The pin is un-ignored with the crate-value
   assertions kept as active regressions of the documented divergences.
4. **U-62 — control-point interpolator maths.** Empty map 0, ends clamp, the left point's
   interpolator is used, and a Hermite segment form with zero end slopes exist (settled); which of
   Cubic and Smooth uses the Hermite form, each one's tangent rule, and Nearest's tie at the
   midpoint are open. The crate uses the Hermite form for Cubic and Smooth with neighbour
   difference tangents, and nearest-ties-to-left. Isolated in `properties::cpmap_eval`; test
   `uncertain_interpolator_maths`.
   **Checked (2026-12-21, decompiled): the segment evaluator is settled; the per-type maths
   stands open.** The AVKCoreGraph control-point-map segment evaluator — a caller names the
   struct `ControlPointMapEval<double>`; other callers are two-map component evals
   (dump-line locators recorded in the registry). Structure: empty map → 0.0;
   clamp at both ends (x ≤ first key → first value; x ≥ last key → last value); entries are
   fixed-size (11-double) records each carrying their
   interpolation callable, called as (x, map_ptr) (record layout recorded in the
   registry); the scan picks the first entry with key ≥ x.
   The interpolation-type strings exist (type name, an unsupported-type diagnostic
   and the cubic/smooth/linear/nearest kind names — recorded in the registry), and a callable
   region is referenced as stored function pointers (one site builds a "linear" record;
   locators recorded in the registry) — but
   the bodies are not emitted in the dump, so the tangent rules, the Cubic/Smooth Hermite
   assignment and Nearest's midpoint tie remain open. Caution: two of the referenced
   addresses may be VolCircle-related (RTTI `VolCircleEvalImpl`); verify linkage before citing
   them (addresses recorded in the registry).
   The pin stands.
5. **U-84 — defaults and formulas of the remaining nodes.** The noise, falloff, sine-wave,
   coordinate-mapper, smooth-minimum, function, operator and referenced-geometry nodes have no
   settled defaults or formulas (the five SDF primitives do). The crate implements reference
   maths for each and flags them in `eval/`; tests `uncertain_node_maths`.
   **Checked (2026-12-21, decompiled): four node families decoded, all diverging from the
   crate's reference maths; the rest stands open.** Perlin: the original is gradient noise —
   per octave, cell = stride·2^−i, corner = trunc(p/cell)·cell, eight gradients are
   normalised sin-hash vectors, each corner distance is a dot product,
   trilinearly interpolated with a cubic fade (3t^2−2t^3), octave weight
   (2·persistence)^i, output amplitude·sum; defaults: amplitude 1,
   stride (0.5,0.5,0.5), fractal depth 1, persistence 0.35, seed 0 (seed inferred — Ghidra
   shift artifact). The crate runs value noise with a quintic fade, weight persistence^d,
   frequency 2^d/stride and defaults stride 1, persistence 0.5. Voronoi: the original scans
   the 27-cell neighbourhood for jittered feature points, selects the n-th smallest distance
   by introselect (FNumber = distance to the n-th closest feature point),
   Euclidean mode accumulates squared distances and sqrts after selection, Manhattan mode
   returns the raw L1 sum, octave weight (2p)^i, output amplitude·sum of
   distances with no range mapping; persistence default 0.35. The crate maps the
   distance onto [-1, 1] via 1 − 2·min(1, dist/cell), reads FNumber as features per axis
   (cell side Stride/2^d/FNumber) and defaults persistence 0.5. SmoothMinimum: the original
   FNV-1a-hashes the `type` property into a six-entry registry (root default, exponential,
   quadratic_polynomial, circular, circular_geometrical, sigmoid; a non-matching string falls
   back to the first entry), evaluates f(±a, ±b, tol) with an int sign taken from
   `maximum` (result = sign·f(sign·a, sign·b, tol) — a smooth-max via negation, not a clamp)
   and requires tolerance ≥ 0 with a resolvable type;
   tolerance default 0.05. The six bodies are located (dump-line locators
   recorded in the registry; the "root" lambda is unlocated) but not transcribed.
   The crate ignores the kind and clamps r at `maximum`. SineWave: the original computes
   amplitude·sin(2π·(dot(direction, p) − shift)/wavelength) with the stored direction used
   raw (no normalisation) and the `cosine` property never consumed on the evaluate path;
   a validity gate makes a zero wavelength or zero-length direction
   evaluate to nothing; the crate normalises the direction, applies +shift and switches to
   cos — with the pin's unit direction and shift 0 the values agree. Open: the six smooth-min
   bodies, SphereUVW (registration region recorded in the registry),
   TransformCoords/HomogenousTransformCoords (no class symbols found), FalloffMapping
   (builder located, body not traced) and BinaryOperatorScalar (builder located, body not
   traced); ReferencedGeometrySDF
   resolves its references in the geometry kernel, outside this crate. The pin stands.
6. **U-56/U-84 — per-node property usability.** What makes a node's own properties unusable in
   `node_has_good_inputs` (outcome 22) is per node type and open; the crate treats every stored
   property value as usable. Isolated in `graph::has_good_inputs`; test
   `uncertain_property_usability`.
   **Checked (2026-12-21, decompiled):** the original does gate on per-node property usability.
   `FieldGraph::node_has_good_inputs` → two helper calls: the last fetches the node's
   property object through a virtual call (vtable offset recorded in the registry), then
   calls its virtual returning a bool; if
   that bool is false it throws an `AvkException` with code 0x16 = 22 (the bad-property outcome),
   and a second path throws code 0x18 = 24 when an input UUID is absent from the graph. So
   outcome 22 is real and per node type (the usability virtual is polymorphic); the dumped
   bodies do not enumerate each node type's usability rule, and the exact 22 message literal is
   not pinned (the exception is built from a datum that falls between two adjacent
   string-table entries recorded in the registry). The crate's always-usable stance simplifies this
   gate; the pin stands.
7. **U-66 — level-set formula link.** The portable level-set formula is settled
   (`max(1 − clamp(lattice_density,0,1) − clamp(lattice_cellshape,0,1), B)` with a lattice, B =
   `boundary_sdf` plus texture cell shape × texture density when textured); open is whether
   `evaluateLevelSet` evaluates exactly this formula and whether the shader-only surface-pattern
   term is reachable. The crate evaluates the portable formula; test
   `uncertain_level_set_formula`.
   **Resolved (2026-12-21, decompiled):** the original `evaluateLevelSet_raw` (dump-mislabelled
   "deleting_destructor" — the body carries the scoped-lock name
   string) does not inline the formula. It validates the model ref (null → code 2
   with the volFieldModel validation diagnostic, recorded in the registry), takes
   `NaVF::VolFieldModel::getAvkVolume` (returns `shared_ptr<avksdk::TexturedLatticeVolume>`),
   calls the vtable slot —
   identified by signature match as `avksdk::TexturedLatticeVolume::field_ref_for_boundary`
   (sibling samplers pin the channel slot as `field_ref_for_channel`:
   `evaluateDensity_raw` pairs it with `ChannelDescriptor::lattice_density`,
   `evaluateColor_raw` with `color()`) — requires `Outcome::ok` (false → code 3
   with the graph-evaluation diagnostic, recorded in the registry), builds
   `avksdk::Evaluator::create_from_field_ref` (null → code 2 with the evaluator validation
   diagnostic, recorded in the registry), then evaluates that field per point with
   `Evaluator::evaluate_1d` over a `Tensor<3,double>` and wraps the double in
   `VolumetricSampleImpl<VolumetricScalarSample,double>`. `field_ref_for_boundary`
   builds an `avk::TexturedLatticeField` from the volume's
   boundary_sdf / lattice_cellshape / lattice_density descriptors. The portable formula is
   built only by the export path `TexturedLatticeVolume::make_portable_representation`
   (which emits the clamp fragment and the "lattice_cellshape" literal, recorded in the
   registry); the feature map's row-66 link from `evaluateLevelSet` to the export builder
   is wrong — no such link exists. The crate hardcodes the formula, which is a
   reimplementation-level equivalence assumption; whether the boundary field's kernel
   evaluation produces the same values is untraced. The pin is un-ignored with the formula
   assertions kept as active regressions.
8. **U-52/U-52b — custom SDF callback frame and scheduling.** The coordinate frame passed to the
   callback, whether evaluation or rendering is clipped to the reported box, how downstream
   evaluation uses the box the adapter reads, what happens when the callback throws, and the call
   count/order/batching/threading are open. The crate forwards the callback value unchanged and
   tolerates concurrent calls; test `uncertain_callback_frame`.
   **Checked (2026-12-21, decompiled): the callback shape is settled; frame, clipping, throw
   behaviour and scheduling stand open.** `NaVF::CustomCallbackSDF` (NaVolField10; dump-line
   locator recorded in the registry) is a plain struct with two `std::function` members; the
   mangled ctor decodes to a box callback `()→SDFBBox` plus an SDF callback
   `(double,double,double)→double`. `AvkRefSDFCustom::getCustomCallbackSDF` and
   `setCustomCallbackSDF` wrap/unwrap it. Callbacks receive bare (x, y, z)
   triples; the coordinate frame, whether evaluation or rendering is clipped to the reported
   box, the throw behaviour and the call count/order/batching/threading are kernel-side and
   runtime-only. The pin stands.
9. **U-81 — transform-reference occurrence semantics.** When evaluation picks up an occurrence
   move, and what happens if the occurrence is deleted, are open; the crate reads the occurrence's
   current transform at evaluation time. Isolated in `model`; test `uncertain_transform_reference`.
   **Checked (2026-12-21, decompiled): the pickup mechanism is settled; the eval-time behaviour
   stands open.** Transforms are picked up at the design-capture recompute boundary, not at
   evaluation: `DcVolFieldCustomModel::compute` iterates the transform-ref list
   (field offset recorded in the registry) through `updateTransformRef` — an FNV-1a map lookup
   of the stored old UUID (offsets recorded in the registry), empty path → false — then
   `AvkRefStore::ensureRefFromObjectPath`: the path leaf must be a live `Ns::Entity`
   (liveness virtual and `PassiveRefBase::isNull`, else a nil UUID), revalidated through
   `AvkRefWrapper::isAvkRefUpToDate`. Geometry refs go through `updateGeometryRef`, then
   `VolFieldModel::onGraphChanged(true,false)` (or `createAVKContextFromPersistedState` → the
   compute-failure diagnostics, recorded in the registry); with no volumetric model: the
   no-model diagnostic, recorded in the registry. `addTransformRef` tracks a
   `Na::ET::OccurrenceDataRef` with an `ODRMatchContext`; `getTransformRefForAvkUuid` maps
   UUID → object path, missing → empty path. The transaction path (`VolFieldNodePropertyUpdateRequest<AvkUuid>::setTransformReference`,
   `onExecute`) fails a null model ref with the transform-ref diagnostic, recorded in the
   registry, and throws code 3 on a request error; the AVKCoreGraph binder propagates changes
   by memcmp (vfunction7) with an onDeserialize lambda (vfunction3). Deletion therefore drops the ref to nil/empty at the next recompute; what
   evaluation does with a nil ref — and the exact timing of move pickup relative to a given
   evaluation — is runtime-only. The pin stands.
10. **U-63 — odd `beams` length.** An odd `beams` length is not rejected by an explicit check;
    the crate accepts it (pairs are read left to right, the trailing index unpaired). Isolated in
    `properties::BeamNetwork` validation; test `uncertain_odd_beams`.
    **Checked (2026-12-21, decompiled):** `BeamNetworkData` stores the segments as a flat
    `vector<int>` (`segments()` returns `vector<int>*` at the recorded object
    offset) and the radii as a `vector<double>` (`radii()` at the recorded offset);
    `operator_bool` is only a null check. No explicit odd-length rejection appears in the dumped
    constructors or accessors, and a flat index vector is consistent with left-to-right pair
    reading where a trailing odd index is left unpaired. The pair iteration itself lives in the
    SDF consumer rather than the dumped accessors, so the exact trailing-index behaviour is not
    directly shown; the pin stands.
11. **U-86 — zero-length `primaryAxis` code.** Whether `setPlaneSampling` with a zero-length
    `primaryAxis` reports the core code 100 from `isPerpendicularTo` or its own code 3 is open;
    the crate propagates the core error (code 100). Isolated in `sampler::set_plane_sampling`;
    test `uncertain_plane_sampling_zero_axis`.
    **Resolved (2026-12-21, decompiled): code 100 propagates unwrapped.**
    `setPlaneSampling_raw` copies the axis (`copy_raw`) and normalises
    the copy — `normalize_raw` ignores the kernel's failure, so a zero-length copy
    stays zero-length. The null/`isValid` guards pass a zero-length axis: `isValid` is the
    proxy-state check (`Base::isValid_raw` → `IProxy::isValid`), not a
    magnitude check. The perpendicularity call (vtable slot recorded in the registry =
    `isPerpendicularTo_raw`, XLayer10) throws code 100 with the zero-length-vector
    diagnostic, recorded in the registry, for either zero-length vector, and the call site has no try/catch — the
    exception escapes `setPlaneSampling_raw`. The host's code-3 non-orthogonal-axis
    branch (source line recorded in the registry) is only reached for non-zero non-perpendicular
    axes. The crate's `ZeroLengthPerpendicularTest` (code 100) matches; the pin is un-ignored.
12. **U-64b — NaN or overflowing `elementSize`.** A NaN `elementSize` is not refused by the
    `≤ 0` check; the huge count passes the `≥ 2` test and the point allocation fails. The crate
    saturates the quotient and fails the allocation with code 2; the observable original result is
    open. Isolated in `sampler::set_bounding_box_sampling`; test `uncertain_nan_element_size`.
    **Mechanism traced (2026-12-21, decompiled); the original's surfaced code stands open.**
    `setBoundingBoxSampling_raw`: the `elementSize ≤ 0` test is false for NaN; each
    `extent / elementSize` quotient is NaN and its int64 conversion (cvttsd2si) yields INT64_MIN,
    which passes the unsigned `1 < count` test; the three-count product wraps to 0 (2^126 mod
    2^64), so the vector-reserve helper is called with 0 and does nothing; the
    existing points are cleared first (end = begin), and the fill loop — bounded by 2^63 per
    axis — ends in an escaping std::bad_alloc that the function does not catch (the reserve
    helper's length guard is unreachable before the allocation fails). The crate's code-2
    allocation failure (POINT_BUDGET + checked product) is a local model with no original
    counterpart; the host's logging of an escaping non-Xl exception (its bridge model: code 1,
    UnexpectedError) is runtime-only. The pin stands; the same mechanism applies to
    `setPlaneSampling_raw`.
13. **Output-node identity.** The built-in output nodes are instances of the hidden channel node
    types (`ScalarChannel`/`VectorChannel`/`ColorChannel`, confirmed by the type assertions in
    `VolumetricXLayer10` output-channel assertion strings, section 13); their names in `GraphNodes` and
    the exact channel-descriptor mapping of each output type are not settled. The crate names
    output nodes `"output:<TypeName>"` and maps descriptors per section 10.3; test
    `uncertain_output_node_names`.
    **Mapping half resolved (2026-12-21, decompiled); name half stands.** `outputNode_raw`
    switches the ordinal on the graph selector (selector offset recorded in the registry):
    primary
    0→boundary_sdf, 1→lattice_density, 2→color, 3→lattice_cellmapping, 4→voltex_density,
    5→voltex_cellmapping; cell graph 1/6→lattice_cellshape, 4/7→voltex_cellshape — the cell
    graph also accepts ordinals 1/4, which the crate rejects (its cell graph creates only
    6/7; the feature map's "primary 0–5, cell 6–7" matches the crate, not the decompiled
    acceptance). Outside the set → null without an exception; missing channel node → code 2
    with the node validation diagnostic, recorded in the registry. The ChannelDescriptor
    factories give each descriptor a kind tag ("density" = scalar,
    "lattice_coords" = vector) plus a name; the cell-mapping names are stored truncated at
    the inline-string limit (native names recorded in the registry). The
    scalar/vector/colour split matches the kind tags and the output-channel type assertions
    (boundary/lat-density/tex-density/cell channels → ScalarChannel, color → ColorChannel,
    lat/tex coords → VectorChannel; the cell graph asserts !boundary/!color/!coords
    outputs). Name half open: a node's name in Fusion is the optional "name" property
    (`GraphNode::name()` reads it from the node's property map; the setter fires
    `onGraphChanged`), `outputNode_raw` never assigns one, and VolumetricXLayer10 contains
    no built-in name string — whether graph initialisation names the channel nodes is
    runtime-only; the crate's `"output:<TypeName>"` naming is a local convention with no
    original counterpart.
14. **canEvaluateGraph for model type 3.** The decompiled branch checks every channel node for
    `VolFieldModelType::TexturedLattice` and no required-channel presence test runs; the feature
    map only describes the lattice (type 1) and textured (type 2) sets. The crate checks every
    channel node for type 3. Isolated in `graph::can_evaluate_graph`; test
    `uncertain_can_evaluate_textured_lattice`.
    **Resolved (2026-12-21, decompiled):** `canEvaluateGraph_raw` loops the model's
    channel nodes; per node it reads the node's channel descriptor and calls
    `field_ref_for_channel` (vtable slot recorded in the registry). Type 1 scans the lattice set {lattice_density,
    lattice_cellmapping, lattice_cellshape}, type 2 the voltex set {voltex_density,
    voltex_cellmapping, voltex_cellshape}; descriptors outside the set are skipped, and a hit
    must give `Outcome::ok` with a non-null payload. Type 3 has no filter — every channel node
    must give `Outcome::ok` alone. Any other model type breaks on the first channel node; an
    empty channel-node list returns the initial true. There is no presence test anywhere: a
    required channel with no channel node is never checked, so types 1/2 can return true where
    the crate reports `ChannelNotPresent`, and extra channel nodes are skipped by both.
    `field_ref_for_channel` resolves the
    descriptor's uuid in the volume registry: not found → outcome 6, out-of-range entry →
    code 9. The crate's type-3 walk structurally matches the decompiled type-3 branch; the
    pin is un-ignored with the settled `MissingRequiredInput` assertion kept as an active
    regression.
15. **Plane SDF formula.** `PlaneSDF` defaults (origin (0,0,0), normal (0,0,1)) are settled but
    its evaluation formula is not recorded. The crate uses the signed plane distance
    `dot(p − origin, normal/|normal|)`. Isolated in `eval::sdf`; test `uncertain_plane_sdf`.
    **Resolved (2026-12-21, decompiled):** the evaluator is a plain dot product with no
    normalization anywhere. `AVKPlaneSDF::getEvaluatorForPin` builds a closure
    capturing the node's stored origin/normal fields; the lambda `operator()`
    computes `d = (p.x − origin.x)·normal.x + (p.y − origin.y)·normal.y + (p.z − origin.z)·normal.z`.
    No division by |normal| exists in the constructor, the property binders, or the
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
    **Checked (2026-12-21, decompiled):** Fusion does wire a geometry reference into the
    `boundary_sdf` channel, so the channel is not necessarily empty when the BoundarySDF output
    node is unconnected. `NaVF::VolFieldModel::setBoundaryBodyDesc` (BaseModelDesc /
    VolumetricModelDesc, addresses recorded in the registry) stores the boundary body as a
    `GeomRefDesc`; a wiring helper then wires that reference to the channel — it validates the reference, checks the
    `boundary_sdf` channel descriptor, sets the object path (identity or the
    supplied transform), fetches the channel via `FieldGraph::get_channel` and connects it. The boundary body is also fed to the model as an AvkRef (object path +
    transform) by `updateBoundaryBodyAvkRef`, and a `ReferencedGeometrySDF` node type
    is registered with reference-geometry and source/target-transform properties. The sampling
    evidence is item 7's chain: `evaluateLevelSet_raw` evaluates `field_ref_for_boundary` per
    point, and that boundary field is built from the volume's boundary_sdf descriptor; the
    level-set builder cited earlier is the export-path builder (recorded in the registry as
    export-only) and is not the sampling path. Still not settled: the three callers of the
    wiring helper are model-update helpers and the
    dumped bodies do not trace the exact trigger, so whether the boundary body auto-fills the
    channel when the BoundarySDF output node is unconnected is unconfirmed; and the body's own SDF
    is computed in the geometry kernel, outside this crate's evidence base. The crate's code-3
    failure stays the documented stand-in; both pins stand (the automatic-fill trigger stays
    OPEN).
