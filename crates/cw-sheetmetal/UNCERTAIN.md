# UNCERTAIN — cw-sheetmetal open questions

Register of questions the settled spec does not answer. Each item names the behavior the
crate **models** today and the differential confirmation it needs. Ignored pins in
`tests/uncertain_pins.rs` encode the modeled behavior with
`#[ignore = "needs differential confirmation"]`; when the oracle confirms or refutes an
item, unpin the test, fix the model if refuted, and move the item to the settled record.

Never guess Fusion behavior silently: if a member's behavior is not settled in the map
specs, it goes on this list.

## Items

### SM-1 — flat-pattern face and edge ordering, bend-angle sign (map U-75)
The flat-pattern getters document no ordering: `sideFaces` order, the order of edges in
`bendLinesBody`/`extentLinesBody`, which end of a bend-line edge is its "natural direction"
(defining `isBendUp`), whether `bendAngle` is signed or positive and whether it is the bend
angle or its supplement, and what the out-params hold after a false `getBendInfo`.
**Modeled:** the flat layout is computed per bend independently (no global ordering claim);
`bendAngle` is the swept angle, always positive in the layout model.
**Needs:** multi-bend fixtures with holes, both bend directions, stationary face on each side.
**Pin:** `flat_pattern_layout_is_per_bend`.

### SM-2 — bend-table interpolation and custom equations
NaFusion10 stores only the linear unfold method (map §4.2); the toolkit's bend-table and
custom-equation paths are not reached by any traced call path. No local call path exists.
**Modeled:** the linear K-factor method only (rule K, default 0.44, spline factor 0.5 stored
but unused on the compute path).
**Needs:** a stored document with a bend-table unfold method, if one can be produced.
**Pin:** `linear_method_only`.

### SM-3 — relief-geometry corner cases
The relief shape validation bounds are settled (§4.3, §6.10, §10.4, §12.6) but the relief
*geometry* at corners (where reliefs of adjacent bends interact, remnant behavior at three
bends) is not specified beyond the toolkit's replacement failure code 86.
**Modeled:** validation only; no relief geometry.
**Needs:** measured corner fixtures (map §23 items 6, 18).
**Pin:** `relief_geometry_unmodeled`.

### SM-4 — unfold seam choices and alignment
The unfold alignment comes from the stationary entity (face or linear edge); features with
birthday below 75 get an inverted alignment transform (legacy). The seam choice (which edge
of a bend wall the unfold starts from) is not settled.
**Modeled:** the flat layout places bends in input order; no seam claim.
**Needs:** measure `flatBody` against known bends (map U-50 residue).
**Pin:** `unfold_layout_order`.

### SM-5 — hem radius reference and measurement conventions (map U-37 residue)
Which values the geometry builders reject beyond the toolkit tests (zero or negative open-hem
gap, rolled-hem angle above 2π), whether `radius` measures to the inside or outside of the
curl, and how `length`/`setback` are measured on the body.
**Modeled:** the toolkit value tests (§8.5) only.
**Needs:** measure curl and straight portions at each §8.5 boundary.
**Pin:** `hem_toolkit_tests_only`.

### SM-6 — flange angle limits beyond the toolkit test (map U-28 residue)
The toolkit accepts every angle whose magnitude differs from π by at least ε; a full fold-back
gets the open-hem test. Which angles the geometry builder rejects as too small or invalid is
not settled.
**Modeled:** the toolkit test (§6.11).
**Needs:** angle sweep against NaSheetmetal10.
**Pin:** `flange_angle_toolkit_test_only`.

### SM-7 — SheetMetalTol window vs. the crate-global tolerance
The SMTK `SheetMetalTol` constructor sets the global point and vector tolerances to the
kernel `resabs` and the destructor restores them. `cw-math` models the global tolerance as a
compile-time constant (`Tolerance::GLOBAL`) with no runtime store, so the guard models the
window as a value pair rather than a live global swap.
**Modeled:** the window's installed values (point = vector = `resabs`) and the restore pair.
**Needs:** confirmation that no predicate inside a sheet-metal callback observes a changed
global (the brep-geometry map lists the same open point).
**Pin:** `sheet_metal_tol_window_values`.

### SM-8 — rule-value expression evaluation details
§4.3 settles the set-time checks and the evaluation order, but the exact expression grammar
accepted inside a rule value (which `Thickness` self-reference forms fail: text longer than
eight characters containing `Thickness`) is modelled from the decompiled description.
**Modeled:** the eight-character self-reference guard.
**Needs:** oracle sweep of `Thickness`-referencing expressions per value kind.
**Pin:** `rule_value_expression_checks`.

### SM-9 — override value survival across shape changes (map U-21)
If an override is set with shape Tear and `shape` later changes to Straight, where width,
depth and remnant come from (rule values, last given values, or zero) is not settled; same for
two-bend size/placement through Round → Tear → Round and three-bend radius through
RoundWithRadius → FullRound → RoundWithRadius.
**Modeled:** values given to `setOverride` survive a shape change (kept in the record).
**Needs:** shape-transition fixtures in and out of feature context.
**Pin:** `override_values_survive_shape_change`.

### SM-10 — parameter name allocation per feature type (map U-4)
The order in which parameter names are allocated for each sheet-metal feature type, and
whether `set*`/redefine creates, replaces or edits parameters in place.
**Modeled:** no name allocation (the crate stores raw values, not named parameters).
**Needs:** parameter dump after each `add` per feature type.
**Pin:** `no_parameter_allocation_model`.