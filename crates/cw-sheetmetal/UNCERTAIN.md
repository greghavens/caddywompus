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

### SM-11 — thickness-refresh report text and dependent bound re-checks
§4.3 thickness row: after a successful thickness set, `updateSMRuleParametersForThicknessChange
WithChecks` refreshes the dependent rule parameters; if the refresh fails the call fails with
`"Thickness set failed: "` plus a report. The report literal is not in the dumped string table,
and whether the refresh re-checks bounds on the dependents (e.g. relief width vs. the new
thickness) is unsettled.
**Modeled:** the report is the fixed literal `"dependent rule parameters failed to update"`
(`THICKNESS_REFRESH_REPORT`); the refresh re-evaluates every non-thickness expression against
the new thickness and does **not** re-check bounds; a refresh failure fails the call and
changes nothing. The failure path is unreachable through the public API (every set-time check
keeps stored expressions evaluatable), so the literal is source-pinned only.
**Needs:** oracle capture of a real thickness set whose dependent refresh fails (corrupt
expression), and a dependent value that goes out of bounds under the new thickness.
**Pin:** `thickness_refresh_report_text`.

### SM-12 — empty-rename message
§22.1: an empty rename fails with code 3 and preserves the name; the message is not in the
dumped string table (the null-name literal `"Invalid sheetmetalrule name"` is a different
throw site).
**Modeled:** the null-check literal `"Invalid name"` (code 3).
**Needs:** oracle capture of the empty-rename message.
**Pin:** `empty_rename_message`.

### SM-13 — rename does not move the default preference
§4.2 residue: whether renaming the rule that holds the library's active-rule preference moves
the preference (or clears it) is unsettled.
**Modeled:** rename leaves the preference untouched; `defaultRule` then reads `None` for the
renamed rule (the stored active name no longer matches).
**Needs:** oracle: rename the active library rule, re-read `defaultRule`.
**Pin:** `rename_keeps_default_preference`.

### SM-14 — rename-to-self excluded from the uniqueness check
Whether setting a rule's name to its own current name passes the
`"Invalid name, rule already exists"` check is unsettled.
**Modeled:** the uniqueness check excludes the rule itself; rename-to-self succeeds.
**Needs:** oracle: rename a rule to its own name.
**Pin:** `rename_to_self_ok`.

### SM-15 — localized built-in rule names
§4.4: the built-in rule display names may be localized (LOCID keys); the dumped table gives
the English literals only.
**Modeled:** the English literals as LOCID keys; no localization table exists in the crate.
**Needs:** oracle under a non-English locale: read the built-in rule names.
**Pin:** `built_in_names_are_locid_keys`.

### SM-16 — `"ruleValue"` internal-validation literal
§4.3: reading a stored expression that cannot be evaluated is an internal inconsistency the
model surfaces as `InternalValidationError : ruleValue`. The condition literal is unverified;
the path is unreachable through the public API (setters keep every stored expression
evaluatable).
**Modeled:** `"ruleValue"` (code 2).
**Needs:** oracle capture of a corrupted-document read failure.
**Pin:** `rule_value_internal_literal`.

### SM-17 — corner-undefined override message literal (§5.6, U-23)
The corner-relief override accessors of a `CornerClosureFeature` whose `closureType` is
Undefined (0) fail with code 3 before retrieving any override; the exact literal is not
captured.
**Modeled:** `"corner relief override is not available when the corner closure type is
undefined"` (code 3).
**Needs:** oracle capture of the Undefined-type getter failure.
**Pin:** `corner_undefined_message`.

### SM-18 — `*Value` setter on an inactive override
Whether setting `bendRadiusValue` / `widthValue` / `depthValue` / `remnantValue` /
`sizeValue` / `radiusValue` on an **inactive** input override also turns the override on is
unsettled.
**Modeled:** the setter only stores; activation still requires `setOverride` (the getter
reads null until then).
**Needs:** oracle: set an `*Value` on an inactive input override, read `isOverridden` and the
value accessor.
**Pin:** `value_setter_does_not_activate`.

### SM-19 — never-activated override placeholders and the ineffective placement set
The shape/placement values a never-activated override reads before its first `setOverride`
are unsettled, and the exact return of `TwoBendCornerOverride.setPlacement` when the override
is off or the shape is not Round/Square is unsettled.
**Modeled:** the first enum value of each kind (BendReliefShapes Straight, TwoBendReliefShapes
Round, TwoBendCornerOverridePlacements Tangent, ThreeBendReliefShapes NoReplacement);
`setPlacement` returns true and changes nothing in the ineffective states.
**Needs:** oracle: read the accessors before the first `setOverride`; call `setPlacement` in
both ineffective states.
**Pin:** `override_placeholders_and_placement_return`.