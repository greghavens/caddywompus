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
**Narrowed by §22.1 (2026-12-21, single fixture):** `sideFaces` enumerate x min, y min,
x max, y max; a solid (non bend-lines-body) edge passed to `getBendInfo` raises 3;
cosmetic-bend lines return success with the supplied direction flag, and the reported
angles are the input angle for PressBrake and π/2 for Crease; after deleting the flat
pattern, immediate component flat-pattern access raises code 2.
**Checked (2026-12-21, decompiled):** the TypeScript-bridge `getBendInfo` is a
V8 wrapper that unwraps the object and delegates through a virtual call on the flat-pattern
instance; the ordering and sign conventions live in the kernel-side implementation the
bridge delegates to, not in any dumped Fusion-layer body. No dumped body answers the
ordering question.
**Needs:** multi-bend fixtures with holes, both bend directions, stationary face on each side.
**Pin:** `flat_pattern_layout_is_per_bend`.

### SM-2 — bend-table interpolation and custom equations
NaFusion10 stores only the linear unfold method (map §4.2); the toolkit's bend-table and
custom-equation paths are not reached by any traced call path. No local call path exists.
**Modeled:** the linear K-factor method only (rule K, default 0.44, spline factor 0.5 stored
but unused on the compute path).
**Confirmed (2026-12-21, decompiled):** the Na-side unfold-method surface is
`LinearUnfoldMethodData` only — `kDefaultKFactor`, `kDefaultSplineFactor`, `kFactor`, `splineFactor`;
`createFromJson`
accepts only `type` 0 or 1 and returns null for anything else, `toJson` writes
the linear record. No Na-side bend-table or custom-equation unfold class exists. The
toolkit implementations exist in SMTK only — `BendTableComputeCache::computeKFactor`, `computeKFactorFromParams` (fallback K 0.44, status 2/3
lookup
failures and status 4 degeneracy all return the fallback, bilinear table interpolation,
final K = (BA/θ − R)/T gated on θ ≥ 1.7453292519943294e-06, BA ≥ 1e-10, R ≥ 1e-10),
`createBendTableData`, `createBendTableDataFromCsv`,
`CustomEquationData::computeKFactor`, `LinearUnfoldData::computeKFactor` — and no rule-API path reaches them, so a stored document cannot carry
a
bend-table method. The pin test `linear_method_only` runs active.
**Needs:** nothing further; the differential fixture request (a stored document with a
bend-table unfold method) is answered by the export surface — none can be produced.
**Pin:** `linear_method_only` (active regression test, no longer ignored).

### SM-3 — relief-geometry corner cases
The relief shape validation bounds are settled (§4.3, §6.10, §10.4, §12.6) but the relief
*geometry* at corners (where reliefs of adjacent bends interact, remnant behavior at three
bends) is not specified beyond the toolkit's replacement failure code 86.
**Modeled:** validation only; no relief geometry.
**Checked (2026-12-21, decompiled):** the corner/relief failure surface is the
`SM_CORNER_*` and `SM_UNFOLDER_*` codes of `Na::SMTKErrorCodes::convertToString` with the user messages in `getErrorMessage` —
`SM_CORNER_INVALID_
RELIEF_GEOMETRY`, `SM_CORNER_MISSING_FLANGE`, `SM_CORNER_EDGES_DONT_MEET`,
`SM_CORNER_DISCONNECTED_FACES`, `SM_UNFOLDER_CENTERLINE_ERROR` and
`SM_UNFOLDER_REPLACEMENT_WARNING` (code 86) among them. The corner-relief implementation
is `ST::CornerReliefReplaceImpl` (`initialize`, `compute_corner_relief_location`,
`calculate_influence_radius`, `relief_was_modeled`,
`adjust_center_pos_for_two_bend_relief`, `handle_vent_edge`) alongside
`ST::JacobiCornerReliefReplaceImpl`; the `Na*Relief*::compute` classes (e.g.
`NaBendReliefRemove::compute`, `NaCornerReliefReplace::compute`,
`NaJacobiReliefReplace::compute`) are thin delegates into SMTK. The exact
geometric predicates behind the codes are not extracted; the measured corner fixtures
still decide the item.
**Needs:** measured corner fixtures (map §23 items 6, 18).
**Pin:** `relief_geometry_unmodeled`.

### SM-4 — unfold seam choices and alignment
The unfold alignment comes from the stationary entity (face or linear edge); features with
birthday below 75 get an inverted alignment transform (legacy). The seam choice (which edge
of a bend wall the unfold starts from) is not settled.
**Modeled:** the flat layout places bends in input order; no seam claim.
**Checked (2026-12-21, decompiled):** the alignment and seam logic sits in the unfold
kernel, not the Fusion layer — `NaUnfold::set_alignment` delegates to
`ST::Unfold::set_alignment` after setting body, thickness and the stationary
attribute, and `ST::Unfold::get_align_face` delegates to `SMI_UNFOLD::
get_align_face` in ASMUFLD232 (four overloads total); the kernel-side
`SMI_UNFOLD::set_alignment` takes the face, a `par_pos` and a `par_dir`. The
seam choice is an ACIS-kernel decision; the alignment transform inputs come from the
stationary entity as modeled.
**Needs:** measure `flatBody` against known bends (map U-50 residue).
**Pin:** `unfold_layout_order`.

### SM-5 — hem radius reference and measurement conventions (map U-37 residue)
Which values the geometry builders reject beyond the toolkit tests (zero or negative open-hem
gap, rolled-hem angle above 2π), whether `radius` measures to the inside or outside of the
curl, and how `length`/`setback` are measured on the body.
**Modeled:** the toolkit value tests (§8.5) only.
**Checked (2026-12-21, decompiled):** the builders fail with the `SM_HEM_*_INVALID_INPUTS`
codes (0x7e flat .. 0x83 rolled) of `Na::SMTKErrorCodes::convertToString`;
`getErrorMessage` maps them to the per-kind messages naming the fields each
kind adjusts — open: "Adjust the length or gap", teardrop: "length, gap, or radius",
double: "length, gap, or setback", rolled: "radius or angle" (flat and rope carry the code
with no dedicated message). The wire builders are `NaTagMgrFlangeProfile::tagHemWireBody` and `tag_double_hem_wire`,
`tag_open_hem_wire`,
`tag_rolled_hem_wire`, `tag_rope_hem_wire`; the SMTK option
builders run on `ManipulatorInfo` (e.g. `OpenHemOptionsImpl::vfunction3`). The
numeric thresholds and the inside/outside radius convention are not extracted from the
builder bodies; the §8.5 boundary fixtures still decide the item.
**Needs:** measure curl and straight portions at each §8.5 boundary.
**Pin:** `hem_toolkit_tests_only`.

### SM-6 — flange angle limits beyond the toolkit test (map U-28 residue)
The toolkit accepts every angle whose magnitude differs from π by at least ε; a full fold-back
gets the open-hem test. Which angles the geometry builder rejects as too small or invalid is
not settled.
**Modeled:** the toolkit test (§6.11).
**Checked (2026-12-21, decompiled):** the builder failure surface is `SM_FLANGE_ANGLE_TOO_
SMALL` (SMRESULT 0x1a) and `SM_FLANGE_ANGLE_INVALID` (0x19) of
`Na::SMTKErrorCodes::convertToString`; `getErrorMessage` maps them
to "Can't create Flange. Bend angle is too small. Adjust parameters, then try again." and
"Can't create Flange because of a problem with the bend angle. Adjust parameters, then try
again." The trim/extend path also reports "Cannot create flange because the angle is too
sharp.\nAdjust the Angle value to create a bend that is less extreme." (surfaced
as `SM_TRIM_EXTEND_FAILED`). The numeric thresholds are not extracted; the angle
sweep still decides the item.
**Needs:** angle sweep against NaSheetmetal10.
**Pin:** `flange_angle_toolkit_test_only`.

### SM-7 — SheetMetalTol window vs. the crate-global tolerance
The SMTK `SheetMetalTol` constructor sets the global point and vector tolerances to the
kernel `resabs` and the destructor restores them. `cw-math` models the global tolerance as a
compile-time constant (`Tolerance::GLOBAL`) with no runtime store, so the guard models the
window as a value pair rather than a live global swap.
**Modeled:** the window's installed values (point = vector = `resabs`) and the restore pair.
**Checked (2026-12-21, decompiled):** the constructor saves the current global
pair (`gTol_exref` point + vector slots) into the guard, then installs `ASM::get_resabs()`
into both slots; the destructor writes the saved pair back — exactly the modeled
installed values and restore pair. What decompilation does **not** answer is the register's
open point: which predicates inside a sheet-metal callback observe the swapped global during
the window.
**Needs:** confirmation that no predicate inside a sheet-metal callback observes a changed
global (the brep-geometry map lists the same open point).
**Pin:** `sheet_metal_tol_window_values`.

### SM-8 — rule-value expression evaluation details
§4.3 settles the set-time checks and the evaluation order, but the exact expression grammar
accepted inside a rule value (which `Thickness` self-reference forms fail: text longer than
eight characters containing `Thickness`) is modelled from the decompiled description.
**Modeled:** the eight-character self-reference guard.
**Confirmed (2026-12-21, decompiled):** the guard sits in the Thickness-kind branch of the
shared set routine only — a single literal `"\"Thickness\" cannot be used in Thickness param"`, a single call site, tested as `len > 8 && contains "Thickness"`; every
other
kind branch evaluates `Thickness`-referencing expressions freely. The scope binds the name
case-sensitively, so lower-case `thickness` skips the guard and fails at evaluation with
`"Invalid expression"` (0xb5). The pin test `rule_value_expression_checks` runs active.
**Needs:** nothing further for the modeled guard; an oracle sweep of other
`Thickness`-referencing forms per kind remains optional regression, not an open question.
**Pin:** `rule_value_expression_checks` (active regression test, no longer ignored).

### SM-9 — override value survival across shape changes (map U-21)
If an override is set with shape Tear and `shape` later changes to Straight, where width,
depth and remnant come from (rule values, last given values, or zero) is not settled; same for
two-bend size/placement through Round → Tear → Round and three-bend radius through
RoundWithRadius → FullRound → RoundWithRadius.
**Modeled:** values given to `setOverride` survive a shape change (kept in the record).
**Checked (2026-12-21, decompiled):** the XLayer override surface is three raw accessor
bridges — `bendReliefOverride()`, `twoBendCornerOverride()`, `threeBendCornerOverride()` on
the flange feature (their `*_raw` member names are in the string table); the shape-change
record semantics they delegate to are not visible in any dumped Fusion-layer body. No dumped
body answers the survival question.
**Needs:** shape-transition fixtures in and out of feature context.
**Pin:** `override_values_survive_shape_change`.

### SM-10 — parameter name allocation per feature type (map U-4)
The order in which parameter names are allocated for each sheet-metal feature type, and
whether `set*`/redefine creates, replaces or edits parameters in place.
**Modeled:** no name allocation (the crate stores raw values, not named parameters).
**Checked (2026-12-21, decompiled):** no sheet-metal parameter-allocation surface exists in
the decompiled export tables — the only `AllocateParameters` matches are the V8 engine's own
compiler internals; name allocation is an Ns::Parameters concern reached through feature
creation, and no dumped body fixes the per-feature-type order.
**Needs:** parameter dump after each `add` per feature type.
**Pin:** `no_parameter_allocation_model`.

### SM-11 — thickness-refresh report text and dependent bound re-checks
§4.3 thickness row: after a successful thickness set, `updateSMRuleParametersForThicknessChange
WithChecks` refreshes the dependent rule parameters; if the refresh fails the call fails with
`"Thickness set failed: "` plus a report. The report literal is not in the dumped string table,
and whether the refresh re-checks bounds on the dependents (e.g. relief width vs. the new
thickness) is unsettled.
**Confirmed (2026-12-21, decompiled):** the refresh `updateSMRuleParametersForThicknessChange
WithChecks` takes `(asset, rule)` and returns a report string; it evaluates each
dependent expression against the new thickness and re-checks the evaluated value against that
parameter's bound, short-circuiting at the first violation. Check order: miter gap, bend
radius, relief depth, relief width, remnant, two-bend size, three-bend radius. The bounds are
strict (`value < min` fails) — unlike the at-or-below set-time check — and the bend radius
additionally fails within 1e-6 of its 0.001 bound. Each site's report is the dynamic literal
`"<name> %1% < %2% min"`; on success the re-evaluated values are written back to the rule. The XLayer caller runs the refresh **before** the whole-rule Round relief check (the model had
the
order reversed), throws `"Thickness set failed: " + report` on a non-empty report (code 3,
throw line 0xaf), and the success path commits the rule through one settings request —
failures leave the live rule untouched. The model now carries the dynamic per-parameter
reports, the strict-< re-checks and the corrected ordering; `THICKNESS_REFRESH_REPORT`
survives only as the unreachable evaluation-failure fallback.
**Needs:** nothing further; the reachable failure (e.g. bend radius `"Thickness / 2"` at
thickness 0.0015 cm) is asserted by the active pin.
**Pin:** `thickness_refresh_report_text` (active regression test, no longer ignored).

### SM-12 — empty-rename message
§22.1: an empty rename fails with code 3 and preserves the name; the message is not in the
dumped string table (the null-name literal `"Invalid sheetmetalrule name"` is a different
throw site).
**Settled (2026-12-22, decompiled): the empty rename SUCCEEDS.** The rename setter
(`Xl::Fusion::SheetMetalRule::name_raw`) rejects a name only on a NULL pointer
(`"Invalid name"`, code 3, line 0x40) and on duplicates (`"Invalid name, rule already
exists"`, code 3, line 0x41). An empty string is a valid non-NULL pointer on every bridge:
the C++ wrapper passes `value.c_str()`, the JS binding (`name__set`) extracts into an SSO
buffer, and the JSON/RPC string extraction (`Ns::JSONRef::asHString`) fills a `std::string`
— all yield a valid empty pointer, never NULL. The by-name lookup (`itemByName`, vtable
slot 0xd0) compares lengths and finds no empty-named rule, so the duplicate check passes and
the rename commits, leaving the rule named `""`. The Na-side `ruleName` setter copies
unconditionally and the Na layers carry no `"Invalid name"` literal. §22.1's "empty rename
fails code 3" is not reproducible from the dumped bodies; the JSON-bridge NULL hypothesis is
refuted. The model accepts an empty rename; the NULL gate is unreachable from the `&str`
API.
**Needs:** nothing further.
**Pin:** `empty_rename_succeeds` (active regression test, no longer ignored).

### SM-13 — rename does not move the default preference
§4.2 residue: whether renaming the rule that holds the library's active-rule preference moves
the preference (or clears it) is unsettled.
**Modeled:** rename leaves the preference untouched; `defaultRule` then reads `None` for the
renamed rule (the stored active name no longer matches).
**Confirmed (2026-12-21, decompiled):** the active-rule preference is stored by **name** —
`getActiveRule` is `getRuleByName(getActiveRuleName())`, and `setActiveRule` takes a rule name; nothing on the rename path updates the stored name.
After
renaming the active rule the preference still names the old name, so `defaultRule` reads
None. The pin test `rename_keeps_default_preference` runs active.
**Needs:** nothing further.
**Pin:** `rename_keeps_default_preference` (active regression test, no longer ignored).

### SM-14 — rename-to-self excluded from the uniqueness check
Whether setting a rule's name to its own current name passes the
`"Invalid name, rule already exists"` check is unsettled.
**Modeled:** the uniqueness check excludes the rule itself; rename-to-self succeeds.
**Refuted (2026-12-21, decompiled):** the duplicate check is the collection's name lookup —
vtable slot 0xd0 of the rule collection (`itemByName_raw`): a pure name match
with **no self-exclusion** — so renaming a rule to its own current name fails with
`"Invalid name, rule already exists"` (code 3). The model's self-exclusion was dropped and
the pin rewritten as `rename_to_self_fails`, active.
**Needs:** nothing further.
**Pin:** `rename_to_self_fails` (active regression test; replaces `rename_to_self_ok`).

### SM-15 — localized built-in rule names
§4.4: the built-in rule display names may be localized (LOCID keys); the dumped table gives
the English literals only.
**Modeled:** the English literals as LOCID keys; no localization table exists in the crate.
**Checked (2026-12-21):** the built-in rule loader switches to the classic locale before
reading the built-in rule file, and only the English names are recorded — both consistent
with the names staying English regardless of UI locale. The crate gives the six rules our
own names; their GUIDs identify them. Whether a localized rule
table can still override them elsewhere is not answered by the dumped bodies.
**Needs:** oracle under a non-English locale: read the built-in rule names.
**Pin:** `built_in_names_are_locid_keys`.

### SM-16 — `"ruleValue"` internal-validation literal
§4.3: reading a stored expression that cannot be evaluated is an internal inconsistency the
model surfaces as `InternalValidationError : ruleValue`.
**Refuted (2026-12-22, decompiled):** the product's read path never evaluates. The shared set
routine evaluates through `RuleParameterizer::checkAndEvaluateExpression` (failure →
`"Invalid expression"`, code 3) and stores the evaluated `ParameterValue<double>` (value plus
expression) into the Na rule; the thickness refresh writes the re-evaluated dependents back.
The `value()`/`expression()` getters return the stored parameter — the only read-path
literals are `"InternalValidationError : rule_"` (value object without a rule, source line
0x67, code 2) and `"InternalValidationError : 0"` (unknown kind, source line 0x85, code 2),
both unrepresentable in this model. The model now stores the evaluated value with the
expression at every commit (the refresh write-back included) and the read path returns it
without evaluating.
**Needs:** nothing further.
**Pin:** `rule_value_internal_literal` (active; asserts the verified detached-setter literal
and the stored-value read).

### SM-17 — corner-undefined override message literal (§5.6, U-23)
**Refuted (2026-12-22, decompiled):** the override getters gate on the closure kind before
retrieving any override — `twoBendCornerOverride` compares the kind to 1 and
`threeBendCornerOverride` to 2 (input `0x13b`/`0x14b`, feature `0x1dd`/`0x1f1`), so the
Undefined (0) kind throws the same verified kind-gate literals as any wrong kind:
`"Not a two-bend corner closure"` / `"Not a three-bend corner closure"` (code 3). The
feature-side getters additionally carry the history-based gate first (`"This is currently
supported just with history based model"`, code 3, `0x1dc`/`0x1f0`); the modeled
`"corner relief override is not available when the corner closure type is undefined"`
literal is absent from every string table.
**Needs:** nothing further.
**Pin:** `corner_undefined_message` (active; asserts both verified literals).

### SM-18 — `*Value` setter on an inactive override
**Settled (2026-12-22, decompiled):** the behaviour splits by override type. The
`bendRadiusValue` setter (`BendRadiusOverride::vfunction58`) requires the input context,
stores the value, then writes the overridden flag (`field_0x40 = 1`), and
`isOverridden_raw` (`vfunction26`) returns exactly that flag in the input context — so
setting `bendRadiusValue` **turns the override on** and the value accessor reads it back;
the modeled "stores without activating" is refuted. The null-argument rejection
(`"Invalid bendRadiusValue argument"`, `0x9b`) is unrepresentable (the signature carries a
value, not an option).
The shape-gated overrides are the other way: `widthValue` / `depthValue` / `remnantValue`
(`BendReliefOverride::vfunction60`), `sizeValue` (`TwoBendCornerOverride::vfunction62`) and
`radiusValue` (`ThreeBendCornerOverride::vfunction60`) store the value but do **not** write
the flag, so they remain "stores without activating" as modelled. The bend-radius setter is
the only activating case — it has no shape to gate on.
**Needs:** nothing further.
**Pin:** `value_setter_activates` (active; the bend-radius activating case).

### SM-19 — never-activated override placeholders and the ineffective placement set
**Settled (2026-12-22, decompiled).** The placeholders are the constructor defaults, *not*
the first enum value: `BendReliefOverride` initialises its shape field to 1 (`Tear`),
`TwoBendCornerOverride` to shape 2 (`Tear`) and placement 1 (`Intersection`),
`ThreeBendCornerOverride` to shape 0 (`NoReplacement`). The shape/placement getters read the
stored field raw in the input context (`offset_0x48`/`offset_0x4c`; the feature-context
default is the same number), and the field stores API enum values (`setOverride` stores the
raw argument; the feature-context conversion `FUN_180756a10` is the identity for 0–6, and the
header enum orderings match the internal ones). So a never-activated input override reads
`Tear` / `Tear`+`Intersection` / `NoReplacement`. The modelled "first enum value" reading
(Straight, Round, Tangent) is refuted for BendRelief and TwoBend; ThreeBend's NoReplacement
happens to coincide.
`setPlacement` (and `shape`) follow the same three-way body in every override class: the
input context stores the value unconditionally and returns true; the feature context does
nothing when `isOverridden` is false and otherwise stores and propagates. There is **no
shape gate** — the "has no effect unless ... the current shape is Round or Square" docstring
describes the visible geometry, not the stored value; the placement is stored even for Tear.
The modelled shape/override gate on `setPlacement` is refuted.
**Needs:** nothing further.
**Pin:** `override_placeholders_and_placement_return` (active).
### SM-20 — to-object extent: negative offset, wrong kinds, rejection timing (map U-68)
What a negative `toEntityOffset` does (shorter flange or rejection), what an entity of the
wrong kind does at set time versus add time, and whether `setToObjectExtent` or `add`
rejects a second edge are unsettled. Measured (§22.1): an edge target with offset −1 fails
at set time with code 3; the XY construction plane succeeds; a two-edge input accepts plane
and −1 at set time, so the single-edge rejection is at add or nowhere.
**Modeled:** the kind gate at set time uses the verified literal (planarity/parallelism not
checkable without geometry; a ConstructionPoint has no `ExtentEntity` variant); the negative
offset is stored as given; the single-edge check runs at `add` with the verified literal.
**Checked (2026-12-21, decompiled):** the add-time single-edge check sits in the dumped
EdgeFlangeInput validation cluster (throw site, code 3, source line 0x395 of the
XLayerEdgeFlangeInput source file), alongside `"at least one edge must be defined"`,
`" call setToObjectExtent() before add()"`, `" call setDistanceExtent() before
add()"` and `"setToObjectExtent: toEntity is not reachable from the component
context"`; the set-time kind-gate literal is confirmed. The
negative-offset semantics are not answered by any dumped body.
**Needs:** oracle sweep of offsets (negative/zero/positive) × entity kinds × edge counts,
comparing set-time and add-time failures.
**Pin:** `flange_to_object_extent_questions`.

### SM-21 — changeFlangeType parameter fate and the naming counter (map U-30)
What happens to the old ModelParameters (deleted and recreated, or reused with their names),
whether the result body keeps its identity and entity tokens, whether downstream references
to its faces survive, and whether a failed call leaves the feature exactly as it was, are
unsettled. Measured (§22.1): edge→base returns true, the type reads 2, the name becomes
`BaseFlange2` and the old distance/angle parameters (d2/d3) are gone from allParameters.
The per-kind naming counter beyond that (first flange plain, `BaseFlange2` measured after a
type change) is also unsettled, as is "the next success reuses the failed feature number"
(measured after the π-angle add failure).
**Modeled:** the feature keeps its id; the name comes from a per-kind counter (first plain,
then `BaseFlange2`, …); the parameter fate is not modeled (no ModelParameters here).
**Checked (2026-12-21, decompiled):** the three base-name literals `"BaseFlange"`,
`"ContourFlange"` and `"EdgeFlange"` exist in the Na-layer string
table, but no dumped body maps the per-kind naming counter or the parameter fate across a type
change; the measured `BaseFlange2` suffix stays unresolved.
**Needs:** all six Base ↔ Contour ↔ Edge directions with parameter names, body tokens and
downstream health compared before/after.
**Pin:** `change_flange_type_renames`.

### SM-22 — contour input `distanceTwo(value)` message texts
The verified throw-site fragment is `" call setTwoSidesDirection() first"` (leading space;
the message prefix is unsettled). The TwoSides-mode null rejection (code 3) has no verified
input-side message; the modeled text is the verified definition-side literal
`"distanceTwo must not be null"`.
**Settled (2026-12-22, decompiled + binary): both messages verified verbatim.** The
input-side setter (`ContourFlangeInput::vfunction67`, the `distanceTwo(value)` body) has
two code-3 throws. The wrong-mode throw (`mode != TwoSides`, line 0xc8) points at
`&DAT_180af01a0`; reading the bytes there from the installed PE (VA = fileoff + 180000000
+ 0xe00 in this region, cross-checked against two anchor strings) gives the full message
`"distanceTwo only applies to a two-sided direction — call setTwoSidesDirection() first"`
(em dash U+2014). The dumped fragment is the contiguous tail of the same string; the
string-dump tool split on the non-ASCII em dash, which is why only the tail appeared in the
table. The null throw (line 0xcb) carries the inline literal `"distanceTwo must not be
null"` — the input body's own string, not borrowed from the definition side.
**Needs:** nothing further.
**Pin:** `contour_distance_two_messages` (active regression test, no longer ignored).

### SM-23 — edge-definition geometry, body and context checks
The §6.9 requirement checks (linear edge, outside of a sheet-metal body, `... exceeds edge
length`, `failed to resolve the end vertices of a two-offsets edge`, `all flange edges must
be from the same body`, `edge is not suitable for a sheet metal flange`, `component has no
sheet metal rule`) need real geometry and a component context this crate does not have yet
(cw-brep mid-build). The feature-context `xxxValue` setter literals for edge definitions are
modeled after the verified §1.6 override shape. The `deleteMe` restriction ("the last
definition may be removed from an input") is modeled permissively.
**Modeled:** the set/positive width literals at add; the geometry-dependent literals are
not checked; the feature-context setter literals follow the override message shape.
**Checked (2026-12-21, decompiled):** every geometry-dependent literal is confirmed in the
dumped string table — `"component has no sheet metal rule"`, `"all flange edges
must be from the same body"`, `"edge is not suitable for a sheet metal flange"`, the width-vs-edge-length pair `"symmetric flange width exceeds edge length"` / `"two-sided flange width exceeds edge length"` and `"failed
to
resolve the end vertices of a two-offsets edge"`. Their throw sites need real
geometry, so the checks stay unmodeled.
**Needs:** oracle capture of each literal's throw site and the feature-context texts.
**Pin:** `edge_definition_geometry_checks_unmodeled`.

### SM-24 — unrepresentable factory/setter null and range paths
Several verified literals sit on paths the Rust model cannot represent: `"profile must not
be null"` (ProfileId has no null), `"distance must not be null"` and the
`setOneSideDirection_raw` internal-validation literal (ValueInput has no null), `"invalid
flange orientation"` and the bend-position raw range rejection (the enums cover exactly the
accepted values), `"Unsupported flange type"` and `"input must be created by calling ..."`
(the input enum is closed to the three kinds), `"distance must be set"` at contour add (the
factory always sets a distance), and the §6.8 definition-side toEntity setter gate (the
definitions are not modeled as separate feature-context objects yet).
**Modeled:** the reachable paths with their verified literals; the unreachable ones are
documented at their members.
**Checked (2026-12-21, decompiled):** the unrepresentable-path literals are all confirmed in
the dumped string table — `"profile must not be null"`, `"Unsupported flange
type"`, the factory-gate literal `"input must be created by calling
flangeFeatures.createBaseFlangeInput(), createContourFlangeInput(), or
createEdgeFlangeInput()"` and `"invalid flange orientation"`. Whether
each path fires only for the unrepresentable inputs is not answerable from the dumped bodies.
**Needs:** oracle confirmation that each path exists only for the unrepresentable inputs.
**Pin:** `unrepresentable_factory_literals`.

### SM-25 — lofted-flange pair check deferred to profile geometry
The §7.2 profiles-setter pair check ("All profiles must be of the same type: either both
open or both closed") needs each profile's closedness, which the collection cannot
resolve from an opaque `ProfileId` (no component reference). **Modeled:** the setter runs
the null-array/count/null-entry checks with their verified literals; the pair check is the
pure helper `lofted_pair_check(start_closed, end_closed)` the caller runs with resolved
closedness, and `add` never inspects geometry (a mixed pair passes both).
**Checked (2026-12-21, decompiled):** the pair-check literal `"All profiles must be of the
same type: either both open or both
closed"` is confirmed in the dumped string table and in the Python lofted-input docstring; no dumped body maps its
throw site, so whether the setter rejects a mixed pair at set time and `add` re-runs the check
stays unsettled.
**Needs:** oracle confirmation that the setter rejects a mixed pair at set time (the
literal's throw site suggests yes) and that `add` re-runs the check.
**Pin:** `lofted_pair_check_deferred_to_geometry`.

### SM-26 — input-side facet null path and facet-number expressions
The input-side `setFacetControlBy*` setters check only for null and carry no visible
literal (§7.2, U-35). **Modeled:** null returns `false` and stores nothing (the raw return
is false either way; only the logged string differs); a facet-number `Expression` is
stored untruncated — the kernel truncates reals before the request
(`LoftedFlangeRequest::setFacetNumber`),
but whether it truncates after evaluating a string is unverified ("test a fractional
string separately").
**Checked (2026-12-21, decompiled):** the four input-side facet-setter member names are dumped with no throw literal between them —
consistent
with the modeled null-only path — and the add-path literal `"Facet control must be set before
executing"` is confirmed (already modeled and unit-tested). The string-evaluation
truncation question is not answered by any dumped body.
**Needs:** oracle capture of the input-side null log text and a fractional-string facet
number.
**Pin:** `lofted_input_facet_null_and_expression`.

### SM-27 — facetControlParameter ModelParameter integration and U-69 residue
§7.3 `facetControlParameter` is a `ModelParameter` — a named (`d<N>`), registry-owned
object; this crate has no ModelParameters (SM-21 covers the parameter fate). **Modeled:**
a lightweight `LoftedFacetParameter { value, units }` — null for DieForm and for
expression values; the feature-side facet setters accept DieForm unconditionally (no
verified gate; the edit-request/roll-back behavior of a live feature is not modeled, and
what the kernel does with the stored facet control when DieForm is the U-69 residue).
**Checked (2026-12-21, decompiled):** the feature-side member `facetControlParameter_raw` and its sibling facet-control members
(`facetControlType_raw`,
`setFacetControlByChordTolerance_raw` and friends) are dumped, but no dumped body maps the
`d<N>` parameter name/role, the DieForm outcome on a live feature, or the expression-value
parameter text — all live below the XLayer bridge.
**Needs:** oracle confirmation of the `d<N>` name/role of the facet parameter, the
DieForm facet-setter outcome on a live feature, and the expression-value parameter text.
**Pin:** `lofted_facet_parameter_modeling`.

### SM-28 — hem Undefined-type add literal and naming convention
§8.1 confirms an input whose type is still Undefined fails `add`, but the add-path
literal was not captured; the modeled candidate "Unsupported Hem Feature Definition
Type" sits in the HemFeature string region. Hem naming is modeled by
flange analogy (first plain `Hem`, nth `Hem{n}`); no hem-name measurement exists.
**Settled (2026-12-22, decompiled): both halves verified.** The literal: the
input-side type dispatch (`XLayerHemFeatureInput.cpp`, source line 0x2ee) throws
`"Unsupported Hem Feature Definition Type"` with code 3 for any definition type
outside 1..6 — Undefined (0) included. The naming: the flange-type name resolver
(`DcSMBaseFaceFeature::setBaseFeatureNameBasedOnFlangeType`) returns `"Hem"` for
the hem-flagged edge type (compiler immediate, string-table key
`"FeatureSMHemFlange"`, stored in the same name member as the flange names), and
`DcFeature::featureBaseName` composes the stored base name with a per-metatype
counter via format `"%1%%2%"` — the counter is assigned per feature metatype in
the design fragment (1-based), so the second hem is `Hem2`. The first-instance
plain form matches the measured flange convention (`EdgeFlange` first, counter
beyond); exact counter semantics remain SM-21. (Rip's base name is likewise
verified as `"Rip"`, immediate in the `DcRipFeature` constructor.)
**Needs:** nothing further.
**Pin:** `hem_undefined_type_literal_and_naming` (active regression test, no longer ignored).

### SM-29 — hem null-value literal attribution
The verified `set*Hem`-path literals are the flat bend-position check ("Invalid
bendPositionType argument") and the rolled radius check ("Invalid radius
argument"); the open/teardrop/rope/double setters expose no literal. The
add path carries the "Invalid length/gap/radius/angle/setback distance" family, and "Invalid edge." has ambiguous
attribution.
**Settled (2026-12-22, decompiled): all six setters throw the "Invalid …
argument" family, and `redefineAs*Hem` delegates to the setters.** Every
`set*Hem` vfunction checks edge→each value→bend position with the literals
`"Invalid edge argument"`, `"Invalid length argument"`, `"Invalid gap
argument"`, `"Invalid radius argument"` and `"Invalid angle argument"` (code
3 each; e.g. setFlatHem edge at source line 0x1b2, setDoubleHem edge/gap/length
at 0x261–0x263). The double-hem setback slot reuses `"Invalid length
argument"` (0x264) — no `"Invalid setback argument"` literal exists.
setTeardropHem is checked edge→length→gap→radius (0x217–0x21a), not the
argument order. `HemFeature::redefineAs*Hem` (XLayerHemFeature.cpp) calls the
input's `set*Hem` vfunctions, so the redefine path throws the same family.
The `"Invalid … distance"` family belongs to the input→definition conversion
path (same source file, source lines 0x2c4–0x2e9), which the model collapses
into the setters (all input fields private; values resolve at set time), so
the model carries only the argument family. The open setter's raw edge
resolution failure ("InternalValidationError : brepEdge->edge()", code 2)
needs a raw pointer the typed model cannot represent.
**Needs:** nothing further.
**Pin:** `hem_null_value_literal_attribution` (active regression test, no longer ignored).

### SM-30 — hem definition members are ModelParameters
The per-type definition members (§8.4) are read-only ModelParameters (named `d<N>`,
registry-owned); this crate has no ModelParameter registry. The raw `hemEdge` setter's
internal-error path ("InternalValidationError : hemEdge", code 2) is unrepresentable in
the typed model.
**Modeled:** the members are typed getters throwing the verified "This hem feature is
not a … hem" guard on another type; `hemEdge` is get/set without the internal-error path.
**Checked (2026-12-21, decompiled):** the full guard family is confirmed in the dumped string
table — `"This hem feature is not a double hem"`, `"...flat hem"`,
`"...open hem"`, `"...rolled hem"`, `"...rope hem"` and
`"...teardrop hem"` — and `"InternalValidationError : hemEdge"` is
confirmed too; the `d<N>` names/roles and the live `hemEdge` edit behavior are not answered
by any dumped body.
**Needs:** oracle confirmation of the hem members' `d<N>` names/roles and of the live
`hemEdge` edit behavior.
**Pin:** `hem_definition_member_modeling`.

### SM-31 — hem redefine residue (map U-70)
Fusion edits an existing hem through an edit request with a timeline roll-back; this
standalone model has no timeline, so the redefine methods apply immediately. Whether a
failed redefine leaves the old type and parameters unchanged, and whether the redefine
path retains the input's parameter names (`d<N>`), are unverified (map U-70).
**Modeled:** a failed call changes nothing (checks run before storing); a successful
redefine replaces type, parameters, flip and bend position and keeps `hemEdge`.
**Checked (2026-12-21, decompiled):** the redefine member names (`redefineAsFlatHem_raw`,
`redefineAsOpenHem_raw`, `redefineAsRolledHem_raw`, `redefineAsTeardropHem_raw` and friends) are dumped, but no dumped body maps the check-then-store order or
the
edit-request/roll-back path, so the failed-redefine state and the parameter-name fate stay
unsettled.
**Needs:** oracle measurement of the failed-redefine state and the parameter-name fate.
**Pin:** `hem_redefine_residue_u70`.

### SM-32 — rip naming convention
No rip-name measurement exists (the §22.1 runs measure `BaseFlange2`/`EdgeFlange2`, not
rips). The rip naming is flange/hem analogy.
**Settled (2026-12-22, decompiled): the rip base name is "Rip".** The
`DcRipFeature` constructor resolves it from the string-table key
`"FeatureSheetMetalRip"` (the name itself is a compiler immediate, which is why
no standalone string exists) and stores it in the same `+0x240` name member the
flange names use. `DcFeature::featureBaseName` composes the stored base name
with the per-metatype counter (`DcRipFeature` has its own metatype, so the
counter is per-rip), giving `Rip2`, … for later instances; the first-instance
plain form matches the flange/hem convention.
**Needs:** nothing further.
**Pin:** `rip_default_naming` (active regression test, no longer ignored).

### SM-33 — null point two in `setBetweenPoints`
The raw setter (`XLayerRipFeatureInput.cpp`) null-checks point one
("Invalid pointOneEntity argument", `0xf0`) and the gap ("Invalid gapDistance argument",
`0xf2`) but has **no** null check for point two — it dereferences the pointer directly,
and no "Invalid pointTwoEntity argument" string exists in the binary. A null point two
would crash the raw host; the typed model must reject it somehow.
**Settled (2026-12-22, decompiled): a scripted null point two fails at the binding, it
does not crash.** The TypeScript binding (`RipFeatureInput::setBetweenPoints`) extracts
each entity through its unwrap helper, which runs `v8::Value::ToObject` on the argument;
for null or undefined that returns an empty handle, the unwrap yields null, and the
binding throws `std::runtime_error("could not get Object Argument.")` before the raw
vtable function is ever called (a missing argument uses the isolate's undefined
sentinel — same path). The raw-host null dereference is therefore only reachable from a
direct C++ call passing a null pointer.
**Modeled (kept):** a null point two is rejected with the verified second type literal
("Invalid pointTwoEntity type", `0x115`) — what the raw type check would throw for a
pointer that is neither a vertex nor an edge. This matches the crate's convention of
using the raw-surface literal for null arguments (point one, gap, edge, face).
**Needs:** nothing further.
**Pin:** `rip_null_point_two_rejection` (active regression test, no longer ignored).

### SM-34 — between-points offset lifecycle across endpoint switches (map U-38)
The §9.4 header does not say whether switching an endpoint from vertex to edge creates
the offset parameter (and with what value), or whether switching to a vertex deletes it;
nor whether an out-of-range offset is clamped in the stored value or only the resolved
point moves (§22.1 measured the getter gating — each offset getter is null precisely for
its own vertex endpoint — but not the switch behavior).
**Modeled:** the resolver reading prefers the edge slot when both are set;
the entity/offset getters read through it; a kind switch writes only the new kind's slot
(residue preserved); the stored offset value is never clamped (the §9.2 snap happens at
compute).
**Checked (2026-12-21, decompiled):** the resolver body is dumped and does dispatch on the
vertex/edge entity slots (`BRepVertex::vertex` / `BRepEdge::edge` paths), but no dumped body
maps the kind-switch slot writes — whether an endpoint switch creates or deletes the offset
parameter stays unsettled.
**Needs:** oracle measurement of each endpoint switch (§23 item 21) and of an
out-of-range offset readback.
**Pin:** `rip_u38_offset_lifecycle`.

### SM-35 — rip geometric checks unmodeled
The set-time geometric validation (the face/edge must be a sheet-metal top face, an edge
must have exactly two faces, both between-points inputs must lie on the same body and the
same top face and not on the same edge, the point must be between a top face and a side
face) and the add-path path/body checks (shared-face path empty → "The input points do
not lie on the same sheet metal top face." family, differing point bodies → "Invalid
target body") need real geometry and are not evaluable standalone.
**Modeled:** arbitrary ids succeed at set time and at add (mirroring SM-23 for flange
edges); the verified literals are recorded at the setter/add doc sites.
**Checked (2026-12-21, decompiled):** the geometry literals are confirmed in the dumped string
table — `"The input points do not lie on the same sheet metal top face."`,
`"Invalid target body"` — and the dumped add-path request builder carries the
inline check cluster `"Invalid face"` (line 0x146), `"Invalid target body"` (0x14a, 0x15a),
`"Invalid edge"` (0x156) and `"Invalid gap distance"` (0x15f), all code 3; the checks need
real geometry and stay unmodeled.
**Needs:** measured fixtures (§23 item 5) with real bodies.
**Pin:** `rip_geometry_checks_unmodeled`.

### SM-36 — corner closure default naming
**Settled (2026-12-22, decompiled): base name `Corner Closure` verified.** The name is
not set by the `DcCornerFeature` constructors (they only call `DcBodyFeature::DcBodyFeature`
and zero members) but by the static `make` factory: after construction it resolves the
string-table key `CornerFeature` through `StringTable::getLocalizedString` with the built-in
fallback `Corner Closure` (a compiler immediate, so no standalone string-table entry exists),
then assigns the result into the feature's `+0x240` name member. The class does not override
`featureBaseName`, so the inherited `DcFeature::featureBaseName(true)` composes the base name
with the per-metatype counter from `DcDesignFragment::nextFeatureIndex` as `L"%1%%2%"`. The
timeline name is therefore `Corner Closure` first and `Corner Closure2` from the second on —
the same first-plain/nth composition the rip layer uses (the counter beyond the first stays
SM-21's domain).
**Modeled:** `Corner Closure` first, `Corner Closure{n}` from the second on.
**Pin:** `corner_default_naming` (active).

### SM-37 — corner geometry checks and kind recompute unmodeled
The edge-path resolution at `add` (the two edges must meet, the closure kind is derived
from the edge geometry) and the feature-side re-execute trace
("Update Corner Closure dominant/submissive edge": the toolkit
classification maps two/three-bend results to the kinds, a kind mismatch raises
CORNER_BEND_TYPE_CHANGED, a 0 result writes Undefined and raises
CORNER_INVALID_BEND_TYPE) are geometric and not evaluable standalone. The §10.4
validation runs on the stored record, which is what the model checks.
**Modeled:** arbitrary edge ids pass the resolution and the recompute leaves the stored
kind untouched; the verified validation literals and conditions are recorded at the
`add`/setter doc sites.
**Checked (2026-12-21, decompiled):** the recompute trace body is dumped and
carries the full error family inline — `"CORNER_INVALID_EDGE_SELECTION"`,
`"CORNER_NO_SHEET_METAL_DATA"`, `"CORNER_BEND_TYPE_CHANGED"`, `"CORNER_INVALID_BEND_TYPE"`,
`"CORNER_UNKNOWN_BEND_TYPE"`, `"CORNER_DETERMINE_BEND_TYPE_FAILED"`,
`"CORNER_INITIALIZATION_FAILED"` and `"CORNER_INVALID_CONTEXT"` — matching the traced
classification flow; the edge-path resolution itself needs real bodies and stays
unmodeled.
**Needs:** measured fixtures with real bodies (§23 items 5, 18) and an oracle capture of
the edge-switch recompute.
**Pin:** `corner_geometry_checks_unmodeled`.

### SM-38 — alignment setter state machine expectation
§10.3 expects the alignment switchers (`setToOverlapAlignmentType`/
`setToSymmetricGapAlignmentType`) to consult the current state (the overlap parameter is
only meaningful under Overlap), but the traced switchers run unconditionally: the
support gate always passes, a null overlap is rejected with "Invalid overlap argument"
(code 3) and the input delegation applies whatever value it is given.
**Modeled:** the unconditional path (null overlap rejected, value stored, trace
recorded); the state-machine expectation is not enforced.
**Confirmed (2026-12-21, decompiled):** the dumped feature-side switcher bodies confirm the
unconditional path — `setToOverlapAlignmentType` runs the support gate
(`"Feature not supported"`, line 0xc0, code 3), the null-overlap rejection (`"Invalid overlap
argument"`, line 0xc1, code 3) and the input delegation (to vfunction30) with **no**
state consultation; `setToSymmetricGapAlignmentType` is the same shape without
the overlap argument (lines 0xae–0xb1). The pin test `corner_alignment_state_machine` runs
active.
**Needs:** nothing further.
**Pin:** `corner_alignment_state_machine` (active regression test, no longer ignored).

### SM-39 — join geometry, body resolution and compute context unmodeled
The join's body-level behavior needs real bodies: the `createInput` same-body check
(`SM_BEND_SAME_BODY` is the matching failure), the executeRequest parent-body
resolution ("Could not determine parent bodies of the input edges") and the
distinct-body check ("edgeOne and edgeTwo must belong to different bodies"), the request-level body union (U-41: a copy of body
two
unites into body one; the original first body survives; `JOIN_BY_BEND_BODY_SPLIT`,
`JOIN_BY_BEND_EDGE_REFERENCE_LOST`), the compute failure strings
(`SM_BEND_GEOMETRY_ELIMINATES_PLATE`, `SM_BEND_JUNCTION_INTERSECTION_FAILED`) and
the `JoinByBendComputeUtil.InvalidContext` failure (no valid compute context) —
none is evaluable standalone. The joining bend's geometry (which edge moves, bend
angle sign) and the created parameters are unsettled (U-41).
**Modeled:** arbitrary edge ids pass the factory and `add`; the modelable compute
passes (radius, the Tear depth substitution, the toolkit relief check) are free
functions; the verified literals are recorded at the factory/add/setter doc sites.
**Checked (2026-12-21, decompiled):** the body-resolution literals are confirmed —
`"Could not determine parent bodies of the input edges"`, `"edgeOne and
edgeTwo must belong to different
bodies"`, `"JOIN_BY_BEND_EDGE_REFERENCE_LOST"`, `"JOIN_BY_BEND_BODY_SPLIT"` and `"SM_BEND_SAME_BODY"`,
with the compute-failure pair `"SM_BEND_JUNCTION_INTERSECTION_FAILED"` and
`"SM_BEND_GEOMETRY_ELIMINATES_PLATE"` in the NaSheetmetal table; the checks
need real bodies and stay unmodeled.
**Needs:** the U-41 fixture (two flat plates in one component with measured edge
positions: body names, entity tokens, bend face geometry, parameters, relief
readback) and persistent-token resolution through recompute (§23 items 5, 18).
**Pin:** `join_geometry_checks_unmodeled`.

### SM-40 — join shape → toolkit relief kind mapping
**Settled (2026-12-22, decompiled): the mapping is the identity — the shape value
passes through as the relief kind.** The decompiled join compute
(`Na::JoinByBendComputeUtil::compute`, `1810f78a0`) reads the relief shape via
`getReliefShapeOverride` into a `BendReliefShape` and, when that shape equals 1,
replaces the depth with a fixed 0.001 before `set_bend_relief`. Shape value 1 is
Tear, and the fixed depth is exactly what the toolkit check's kind-1 "depth ≠ 0"
requirement needs — so Tear → kind 1. The API `BendReliefShapes` enum and the
internal orderings both place Straight = 0, Tear = 1, Round = 2, and no
shape → kind conversion appears anywhere in the compute, so the shape is handed
to `set_bend_relief` unchanged (Straight → 0, Round → 2). The `ReliefType`
argument reaches the call through the SMRESULT sret stack slot the decompilation
mislabels, which is why the register itself is invisible — but the identity
mapping is forced by the enum order plus the confirmed Tear → 1 substitution.
The toolkit relief check (`SMTK`, code 99) is unchanged: negative
width/depth/remnant and kinds outside 0..3 fail; kind 0 needs width ≠ 0 and
depth ≥ width/2; kind 1 needs width ≠ 0 and depth ≠ 0.
**Needs:** nothing further.
**Pin:** `join_toolkit_kind_mapping` (active).

### SM-41 — join default naming
**Settled (2026-12-22, decompiled): base name `Join by bend` verified.** As with corner
closure, the `DcJoinByBendFeature` constructors carry no name write; the static `make`
factory resolves the string-table key `JoinByBendFeature` (a heap string filled with
`strncpy`) through `StringTable::getLocalizedString` with the built-in fallback `Join by
bend` (compiler immediates), then assigns the result into the feature's `+0x240` name
member. The class inherits `DcFeature::featureBaseName`, so the base name composes with
the per-metatype counter as `L"%1%%2%"`; the timeline name is `Join by bend` first and
`Join by bend2` from the second on (the counter beyond the first stays SM-21's domain).
**Modeled:** `Join by bend` first, `Join by bend{n}` from the second on.
**Pin:** `join_default_naming` (active).

### SM-42 — fold default naming
**Settled (2026-12-22, decompiled): base name `Fold` verified.** The
`DcSheetMetalFoldFeature` constructors carry no name write; the static `make` factory
resolves the string-table key `FeatureSheetmetalSheetMetalFold` (a heap string filled with
`strncpy`) through `StringTable::getLocalizedString` with the built-in fallback `Fold` (a
compiler immediate — the bare word exists only as an immediate, not a string-table entry),
then assigns the result into the feature's `+0x240` name member. The class inherits
`DcFeature::featureBaseName`, so the base name composes with the per-metatype counter as
`L"%1%%2%"`; the timeline name is `Fold` first and `Fold2` from the second on (the counter
beyond the first stays SM-21's domain).
**Modeled:** `Fold` first, `Fold{n}` from the second on.
**Pin:** `fold_default_naming` (active).

### SM-43 — fold geometry checks and compute failures unmodeled
The fold's geometric half is unmodeled: the stationary-face setter's body-type and
planarity checks ("The stationary face must be on a sheet metal body.", `0x71`;
"The stationary face for a fold must be planar.", `0x75`), the bend-line placement
requirement (lines must sit on the stationary face or on another sheet-metal face
joined to it, else compute reports `BEND_LINE_OUTSIDE_FACE_ERROR`), and the
compute-time geometry failures (`FOLD_LOST_STATIONARY_FACE`,
`FOLD_INVALID_BEND_LINE`, `FOLD_INSUFFICIENT_REMNANT_ERROR`,
`FOLD_UNEXPECTED_SPLIT_DETECTED`, `FOLD_RELIEF_BODY_FAILURE`,
`FOLD_WARNING_SELF_INTERSECTING_BODY`, `CORNER_RELIEF_WIRE_FAILURE`,
`CORNER_RELIEF_BODY_FAILURE`) all need real bodies. The `bendLine` getter's
curve-path resolution failure (§1.10) is likewise geometric.
**Modeled:** arbitrary face/line ids pass the factory, setters and `add`; the
modelable compute steps (§12.6 steps 4–8: angles with the resabs floor, K factor,
radius, relief bounds, corner-relief size) are free functions; the verified
literals are recorded at the factory/setter/add doc sites.
**Checked (2026-12-21, decompiled):** every literal is confirmed in the dumped string
tables — `"The stationary face must be on a sheet metal body."`, `"The
stationary face for a fold must be
planar."`, `"BEND_LINE_OUTSIDE_FACE_ERROR"` and the compute-failure family `"FOLD_INVALID_BEND_LINE"`,
`"FOLD_LOST_STATIONARY_FACE"`, `"FOLD_UNEXPECTED_SPLIT_DETECTED"`, `"FOLD_RELIEF_BODY_FAILURE"`, `"FOLD_INSUFFICIENT_REMNANT_ERROR"`, `"CORNER_RELIEF_WIRE_FAILURE"` — but no dumped body maps a
throw
site for the stationary-face or bend-line checks, so the check order stays per the
registry trace.
**Needs:** a measured fold fixture (sheet-metal body, planar stationary face,
bend lines at known positions, computed bend geometry) and persistent-token
resolution through recompute (§23 items 5, 18).
**Pin:** `fold_geometry_checks_unmodeled`.

### SM-44 — unfold/refold naming and grouping
Naming for unfolds and refolds is unmeasured; the model applies the flange/hem
convention (first plain `Unfold`/`Refold`, nth `Unfold{n}`/`Refold{n}`). The
timeline group name a user sees is not established by the internal
`UnfoldRefoldGroupModeName`: U-45 and the U-73 residue ask whether
the group exists as soon as unfold is added (§22.1), whether custom group
nesting (`UnfoldInsideOtherGroup`) and command restriction (`CommandsInsideUnfold`)
behave as documented, and how the pairing (`UnfoldFeature.refoldFeature`, often
grouped rather than guaranteed; `RefoldFeature.unfoldFeature` never null)
survives suppression and reopening. The model stands the pairing in with an
explicit link (`UnfoldFeatures::link_refold`) for the group mechanism.
**Checked (2026-12-21, decompiled):** bare `"Unfold"` and `"Refold"` strings do exist in the NaFusion table, but they sit in
the
DesignCapture metadata cluster next to the `DcUnfoldFeature`/`DcRefoldFeature` class
names and the icon paths (`"Unfold/16x16"`, `"Refold/16x16"`), so they read as feature
metadata, not timeline instance names; the `UnfoldRefoldGroupModeName` symbol
(mangled) is confirmed too. No timeline-naming measurement exists.
**Needs:** a measured unfold fixture (default names, the group name in the
timeline, pairing after suppression/reopen).
**Pin:** `unfold_refold_naming_and_grouping`.

### SM-45 — unfold geometry checks and compute failures unmodeled
The unfold's geometric half is unmodeled: the stationary-face setter's body-type
and planarity checks ("The stationary face for unfold must be planar.", `0x35`;
"Stationary face must be on a sheet metal body", `0xe0`), the bendFaces setter's
per-face cylindrical/body/context checks ("Each bend face for unfold must be
cylindrical (inner or outer bend wall on sheet metal).", `0x3c`; "All bend faces
must be on the same sheet metal body.", `0x9f`), `setUnfoldBends`' per-face
check, the add path's per-face literals ("Each bend face must belong to the same
component as this unfold input (including assembly context).", "Each bend face
must be associated with a valid body.", `0xf4`; "Each bend face must be on a
sheet metal body.", `0xf6`; "Invalid bend face", `0xec`; "One or more bend faces
are invalid for unfold (a face must be a cylindrical inner or outer bend wall on
the same sheet metal body as the stationary face)."), the feature
`bendFaces` expansion to full groups
(`Na::SheetMetalUtil::expandBendFacesToFullGroups`), and the compute failures
(`UNFOLD_FEATURE_NO_STATIONARY_FACE`, `UNFOLD_FEATURE_BENDFACE_REF_LOST`,
`UNFOLD_ERROR`, `UNFOLD_COLLISION`, `UNFOLD_NO_BENDS_FOR_STATIONARAY`,
`NoStationaryEntity`, `RefoldComputeError`, the birthday < 75 inverted
alignment transform, and the refold solver on a body copy) all need real bodies.
**Modeled:** arbitrary face ids pass the factory, setters and `add`; the
modelable §13.5 steps (the plain-membership candidate split with the
mark_deformable direction, the unfold-all discard, the refold birthday = 0 when
unassociated, `hasValidInputsForRefold`'s REFOLD_NO_BODY_INPUT →
REFOLD_NO_TARGET_COMPONENT order) are free functions; the verified literals are
recorded at the factory/setter/add doc sites.
**Checked (2026-12-21, decompiled):** every literal is confirmed in the dumped string
tables — `"Invalid bend face"`, `"Invalid bend face argument"`,
`"One or more bend faces are invalid for unfold: ..."`, `"The stationary
face for unfold must be planar."`, `"Each bend face for unfold must be
cylindrical (inner or outer bend wall on sheet metal)."`, `"All bend faces
must be on the same sheet metal body."`, `"Stationary face must be on a
sheet metal body"`, `"Each bend face must belong to the same component ..."`, `"Each bend face must be associated with a valid
body."`,
`"Each bend face must be on a sheet metal body."` — and the compute-failure
family `"UNFOLD_FEATURE_NO_STATIONARY_FACE"`, `"UNFOLD_FEATURE_BENDFACE_REF_LOST"`, `"UNFOLD_NO_BENDS_FOR_STATIONARAY"`, `"NoStationaryEntity"`, `"RefoldComputeError"` — but no dumped body maps a throw
site
for the setter checks, so their order stays per the registry trace.
**Needs:** a measured unfold fixture (sheet-metal body, planar stationary face,
known bend faces, computed flat layout) and refold pairing through recompute.
**Pin:** `unfold_geometry_checks_unmodeled`.

### SM-46 — flat-pattern naming and lifecycle
The flat pattern's default feature name is unmeasured (the model uses "FlatPattern").
The lifecycle beyond the verified factory order and `deleteMe` is unmodeled: the
one-per-component rule is modeled through the factory's `existing` argument, but the
raw component API's `flatPattern` getter (the refusal message points at it), the
product's `deleteMe` semantics beyond dropping the held pattern, the automatic
update tail of model compute (`Na::ComputeRequest::onPostExecute` with
the flat-update flag at byte +0xd1, `SheetMetalUtil::getAllOutOfDateFlats`, `Na::UpdateFlatPatternRequest::onExecute` with
the
`FlatPatternUpdateNULLAsset` / `FlatPatternUpdateInvalidAsset` /
`FlatPatternUpdateNULLDocument` / `FlatPatternUpdateNULLSourceComponent` /
`FlatPatternUpdateNULLWorkingComponent` failures), the save recompute
(`ErrorsInFlatDuringSaveMain`), the update commands (`UpdateFlatPatternCommand`,
`UpdateAllFlatPatternsCommand`, `UpdateFlatPatternFromMainDesignCommand` — no API
member corresponds) and the timeline behavior (U-49, incl. §22.1's measured
"flat pattern has a timeline object; deletion returns true; immediate component
flat-pattern access after deletion raises code 2") all need the real compute
pipeline. §22.1 also measured that after a parameter edit an immediate readback
through the same flat object still gives the old bounds — the flat pattern is
not recomputed on API edit; the model has no recompute at all.
**Modeled:** the factory's verified order (null stationary face → already-exists),
the one-per-component refusal literal, the FlatPatternComponent rejection
("createFlatPattern not allowed for FlatPatternComponent"), the
product holding the pattern and `deleteMe` dropping it, and the default name
(unmeasured).
**Checked (2026-12-21, decompiled):** the factory body itself is dumped and
confirms the modeled order — null stationary face throws `"Invalid argument
stationaryFace"` (line 0x765, code 3) first, then the existing-pattern lookup throws
`"Flat pattern already exists for component, you may want to use flatPattern instead
of createFlatPattern"` (line 0x76b, code 3), then the body-type check throws `"Body of
selected face is not sheetmetal type"` (line 0x771, code 3), then the smData null check
(code 2, line 0x774) and the stationary-face validity check; the FlatPatternComponent
refusal literal and the update failures `"FlatPatternUpdateNULLAsset"`, `"FlatPatternUpdateNULLDocument"`, `"FlatPatternUpdateInvalidAsset"`, `"ErrorsInFlatDuringSaveMain"` are confirmed in the
dumped
tables. The default name, the timeline behavior (U-49) and the automatic-update tail
stay unmeasured, so the pin stands.
**Needs:** a measured fixture (default name, timeline object after create/edit/
delete, out-of-date flats after a parameter edit).
**Pin:** `flat_pattern_creation_and_lifecycle`.

### SM-47 — flat-pattern geometry unmodeled
The flat-pattern geometry is unmodeled: the flattened body, the bend-lines and
extent-lines wire bodies, the top/bottom/side faces and the folded body stay
empty handles in the standalone model until a compute (unmodeled) records them;
`getBendInfo`'s tag read is geometric (`Na::SheetMetal::DrawingUtil::
readBendCenterEdgeTag`); the getter code-2 resolutions (`getFlatPatternBodies`
and the topFace/bottomFace/foldedBody chains) are unrepresentable; the
stationary-face geometric checks ("Body of selected face is not sheetmetal
type" 0x771, "stationaryFace is not valid, a side face may have been selected."
0x778) and the null-edge literal ("Invalid input bendEdge" 0x126) are
unmodeled. The compute failures `FLATPATTERN_ERROR`, `FLATPATTERN_COLLISION`,
`FLATPATTERN_ALIGNMENT_LOST_EDGE_REF`, `FLATPATTERN_FEATURE_NO_ALIGN_FACE` and
the warning `FLATPATTERN_USING_CACHE_ALIGN_FACE` are status-level, not API
exceptions.
**Modeled:** the verified `getBendInfo` validation order (no-bend-lines-body →
edge ownership → stored tag, `None` = the raw false return) and the §16 math
as free functions: the allowance θ × (R + K × T) measured by §22.1 (straight 7
plus π/2 × (0.25 + 0.44 × 0.25) = 7.565486677646163), the linear-K supply
(both hooks receive the same K and return it unchanged; the spline factor 0.5
is not passed), the compensation branches (S = 2(R + T); C applied a second
time above π, `bendAllowanceFromCompensation`, no fallback), the
convention fix K = (BA/θ − R)/T and `convertToKFactor` (kinds 1–4,
fallback 0.44 when θ or T < 1e-10 or unknown kind).
**Checked (2026-12-21, decompiled):** the stationary-face literals are confirmed —
`"Body of selected face is not sheetmetal type"` and `"stationaryFace is
not valid, a side face may have been selected."` — and the former now has a
dumped throw site: it is the body-type check inside the flat-pattern factory body
(line 0x771, code 3), not a standalone geometry pass; `"Invalid input
bendEdge"` is confirmed in the table with no dumped throw site; the
compute-failure family `"FLATPATTERN_ERROR"`, `"FLATPATTERN_COLLISION"`,
`"FLATPATTERN_ALIGNMENT_LOST_EDGE_REF"`,
`"FLATPATTERN_FEATURE_NO_ALIGN_FACE"` and the warning
`"FLATPATTERN_USING_CACHE_ALIGN_FACE"` are confirmed in the NaFusion table.
**Needs:** measured flat-pattern fixtures (bodies, faces, multi-bend layouts,
both bend directions, ruled/lofted transitions, cosmetic bends beyond the
single §22.1 fixture).
**Pin:** `flat_pattern_geometry_unmodeled`.
