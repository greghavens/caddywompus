# UNCERTAIN — cw-sheetmetal open questions

Register of questions the settled spec does not answer. Each item names the behavior the
crate **models** today and the differential confirmation it needs. Ignored pins in
`tests/uncertain_pins.rs` encode the modeled behavior with
`#[ignore = "needs differential confirmation"]`; when the oracle confirms or refutes an
item, unpin the test, fix the model if refuted, and move the item to the settled record.

Never guess Fusion behavior silently: if a member's behavior is not settled in the map
specs, it goes on this list. Message texts are not repeated here; each item names the
constant or member that carries the modeled text.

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
**Checked (2026-12-21):** the scripting-layer `getBendInfo` only forwards to the
flat-pattern object; the ordering and sign conventions are decided by the geometry kernel,
and nothing at the API layer answers the ordering question.
**Needs:** multi-bend fixtures with holes, both bend directions, stationary face on each side.
**Pin:** `flat_pattern_layout_is_per_bend`.

### SM-2 — bend-table interpolation and custom equations
Fusion stores only the linear unfold method (map §4.2); the bend-table and custom-equation
paths are not reached from the rule API.
**Modeled:** the linear K-factor method only (rule K, default 0.44, spline factor 0.5 stored
but unused on the compute path).
**Confirmed (2026-12-21):** the design-side unfold-method surface is the linear method
only — default K, default spline factor, K and spline factor; reading a stored method
accepts only type 0 or 1 and yields nothing for anything else, and writing produces the
linear record. The bend-table and custom-equation implementations (fallback K 0.44,
lookup failures and degeneracy return the fallback, bilinear table interpolation, final
K = (BA/θ − R)/T gated on θ ≥ 1.7453292519943294e-06, BA ≥ 1e-10, R ≥ 1e-10) exist below
the rule API and no rule-API path reaches them, so a stored document cannot carry a
bend-table method. The pin test `linear_method_only` runs active.
**Needs:** nothing further; the differential fixture request (a stored document with a
bend-table unfold method) is answered by the export surface — none can be produced.
**Pin:** `linear_method_only` (active regression test, no longer ignored).

### SM-3 — relief-geometry corner cases
The relief shape validation bounds are settled (§4.3, §6.10, §10.4, §12.6) but the relief
*geometry* at corners (where reliefs of adjacent bends interact, remnant behavior at three
bends) is not specified beyond the replacement failure code 86.
**Modeled:** validation only; no relief geometry.
**Checked (2026-12-21):** the corner/relief failure surface is the `SM_CORNER_*` and
`SM_UNFOLDER_*` codes — `SM_CORNER_INVALID_RELIEF_GEOMETRY`, `SM_CORNER_MISSING_FLANGE`,
`SM_CORNER_EDGES_DONT_MEET`, `SM_CORNER_DISCONNECTED_FACES`, `SM_UNFOLDER_CENTERLINE_ERROR`
and `SM_UNFOLDER_REPLACEMENT_WARNING` (code 86) among them. Corner-relief placement (relief
location, influence radius, the two-bend centre adjustment, vent edges) belongs to the
geometry kernel; the Fusion-layer relief features only delegate to it. The exact geometric
predicates behind the codes are not known; the measured corner fixtures still decide the
item.
**Needs:** measured corner fixtures (map §23 items 6, 18).
**Pin:** `relief_geometry_unmodeled`.

### SM-4 — unfold seam choices and alignment
The unfold alignment comes from the stationary entity (face or linear edge); features with
birthday below 75 get an inverted alignment transform (legacy). The seam choice (which edge
of a bend wall the unfold starts from) is not settled.
**Modeled:** the flat layout places bends in input order; no seam claim.
**Checked (2026-12-21):** the alignment and seam logic sits in the geometry kernel's
unfold, not the Fusion layer — the Fusion layer passes the body, thickness, stationary
face and an alignment position/direction and the kernel chooses the seam. The alignment
transform inputs come from the stationary entity as modeled.
**Needs:** measure `flatBody` against known bends (map U-50 residue).
**Pin:** `unfold_layout_order`.

### SM-5 — hem radius reference and measurement conventions (map U-37 residue)
Which values the geometry builders reject beyond the toolkit tests (zero or negative open-hem
gap, rolled-hem angle above 2π), whether `radius` measures to the inside or outside of the
curl, and how `length`/`setback` are measured on the body.
**Modeled:** the toolkit value tests (§8.5) only.
**Checked (2026-12-21):** the builders fail with the per-kind `SM_HEM_*_INVALID_INPUTS`
codes, whose user messages name the fields each kind adjusts — open: length or gap,
teardrop: length, gap or radius, double: length, gap or setback, rolled: radius or angle
(flat and rope carry the code with no dedicated message). The numeric thresholds and the
inside/outside radius convention are not known; the §8.5 boundary fixtures still decide
the item.
**Needs:** measure curl and straight portions at each §8.5 boundary.
**Pin:** `hem_toolkit_tests_only`.

### SM-6 — flange angle limits beyond the toolkit test (map U-28 residue)
The toolkit accepts every angle whose magnitude differs from π by at least ε; a full fold-back
gets the open-hem test. Which angles the geometry builder rejects as too small or invalid is
not settled.
**Modeled:** the toolkit test (§6.11).
**Checked (2026-12-21):** the builder failure surface is `SM_FLANGE_ANGLE_TOO_SMALL` and
`SM_FLANGE_ANGLE_INVALID` (a too-small bend angle, and a problem with the bend angle); the
trim/extend path also reports an angle that is too sharp (surfaced as
`SM_TRIM_EXTEND_FAILED`). The numeric thresholds are not known; the angle sweep still
decides the item.
**Needs:** angle sweep against the reference.
**Pin:** `flange_angle_toolkit_test_only`.

### SM-7 — SheetMetalTol window vs. the crate-global tolerance
The sheet-metal tolerance window sets the global point and vector tolerances to the kernel
`resabs` on entry and restores them on exit. `cw-math` models the global tolerance as a
compile-time constant (`Tolerance::GLOBAL`) with no runtime store, so the guard models the
window as a value pair rather than a live global swap.
**Modeled:** the window's installed values (point = vector = `resabs`) and the restore pair.
**Checked (2026-12-21):** entry saves the current global pair into the guard, then installs
a fresh `resabs` read into both values; exit writes the saved pair back — exactly the
modeled installed values and restore pair. Still open: which predicates inside a
sheet-metal callback observe the swapped global during the window.
**Needs:** confirmation that no predicate inside a sheet-metal callback observes a changed
global (the brep-geometry map lists the same open point).
**Pin:** `sheet_metal_tol_window_values`.

### SM-8 — rule-value expression evaluation details
§4.3 settles the set-time checks and the evaluation order, but the exact expression grammar
accepted inside a rule value (which `Thickness` self-reference forms fail: text longer than
eight characters containing `Thickness`) needed confirmation.
**Modeled:** the eight-character self-reference guard.
**Confirmed (2026-12-21):** the guard applies to the Thickness value only — tested as
`len > 8 && contains "Thickness"`, with one message; every other kind evaluates
`Thickness`-referencing expressions freely. The name binding is case-sensitive, so
lower-case `thickness` skips the guard and fails at evaluation with the invalid-expression
message. The pin test `rule_value_expression_checks` runs active.
**Needs:** nothing further for the modeled guard; an oracle sweep of other
`Thickness`-referencing forms per kind remains optional regression, not an open question.
**Pin:** `rule_value_expression_checks` (active regression test, no longer ignored).

### SM-9 — override value survival across shape changes (map U-21)
If an override is set with shape Tear and `shape` later changes to Straight, where width,
depth and remnant come from (rule values, last given values, or zero) is not settled; same for
two-bend size/placement through Round → Tear → Round and three-bend radius through
RoundWithRadius → FullRound → RoundWithRadius.
**Modeled:** values given to `setOverride` survive a shape change (kept in the record).
**Checked (2026-12-21):** the API exposes the three override accessors
(`bendReliefOverride`, `twoBendCornerOverride`, `threeBendCornerOverride`) as plain
forwards; the shape-change record semantics are decided below the API and are not known.
**Needs:** shape-transition fixtures in and out of feature context.
**Pin:** `override_values_survive_shape_change`.

### SM-10 — parameter name allocation per feature type (map U-4)
The order in which parameter names are allocated for each sheet-metal feature type, and
whether `set*`/redefine creates, replaces or edits parameters in place.
**Modeled:** no name allocation (the crate stores raw values, not named parameters).
**Checked (2026-12-21):** there is no sheet-metal-specific parameter-allocation surface;
name allocation is a generic parameter-registry concern reached through feature creation,
and the per-feature-type order is not known.
**Needs:** parameter listing after each `add` per feature type.
**Pin:** `no_parameter_allocation_model`.

### SM-11 — thickness-refresh report text and dependent bound re-checks
§4.3 thickness row: after a successful thickness set, the dependent rule parameters are
refreshed; if the refresh fails the call fails with the thickness-set-failed prefix plus a
report. Whether the refresh re-checks bounds on the dependents (e.g. relief width vs. the
new thickness) was unsettled.
**Confirmed (2026-12-21):** the refresh evaluates each dependent expression against the new
thickness and re-checks the evaluated value against that parameter's bound,
short-circuiting at the first violation. Check order: miter gap, bend radius, relief depth,
relief width, remnant, two-bend size, three-bend radius. The bounds are strict
(`value < min` fails) — unlike the at-or-below set-time check — and the bend radius
additionally fails within 1e-6 of its 0.001 bound. Each site's report is the dynamic
`"<name> %1% < %2% min"` form; on success the re-evaluated values are written back to the
rule. The API layer runs the refresh **before** the whole-rule Round relief check (the
model had the order reversed), fails with the prefix plus the report on a non-empty report
(code 3), and the success path commits the rule in one step — failures leave the live rule
untouched. The model now carries the dynamic per-parameter reports, the strict-< re-checks
and the corrected ordering; `THICKNESS_REFRESH_REPORT` survives only as the unreachable
evaluation-failure fallback.
**Needs:** nothing further; the reachable failure (e.g. bend radius `"Thickness / 2"` at
thickness 0.0015 cm) is asserted by the active pin.
**Pin:** `thickness_refresh_report_text` (active regression test, no longer ignored).

### SM-12 — empty-rename message
§22.1: an empty rename fails with code 3 and preserves the name; the message is not known
(the null-name message is a different check).
**Modeled:** the null-name message (code 3).
**Checked (2026-12-21):** no empty-name validation is known on the rename path — the name
path fails only on a null name (code 3) and on duplicates; the by-name lookup returns null
for `""`; the stored name is copied unconditionally. §22.1's "empty rename fails code 3" is
therefore not explained; the working hypothesis is that an empty string arrives as null
through the scripting bridge. The pin stands on the modeled null-name message.
**Needs:** oracle capture of the empty-rename message.
**Pin:** `empty_rename_message`.

### SM-13 — rename does not move the default preference
§4.2 residue: whether renaming the rule that holds the library's active-rule preference moves
the preference (or clears it) was unsettled.
**Modeled:** rename leaves the preference untouched; `defaultRule` then reads `None` for the
renamed rule (the stored active name no longer matches).
**Confirmed (2026-12-21):** the active-rule preference is stored by **name** — the active
rule is looked up by the stored active name, and setting it stores a rule name; nothing on
the rename path updates the stored name. After renaming the active rule the preference
still names the old name, so `defaultRule` reads None. The pin test
`rename_keeps_default_preference` runs active.
**Needs:** nothing further.
**Pin:** `rename_keeps_default_preference` (active regression test, no longer ignored).

### SM-14 — rename-to-self excluded from the uniqueness check
Whether setting a rule's name to its own current name passes the duplicate-name check was
unsettled.
**Modeled:** the uniqueness check excludes the rule itself; rename-to-self succeeds.
**Refuted (2026-12-21):** the duplicate check is the collection's by-name lookup — a pure
name match with **no self-exclusion** — so renaming a rule to its own current name fails
with the duplicate-name message (code 3). The model's self-exclusion was dropped and the pin
rewritten as `rename_to_self_fails`, active.
**Needs:** nothing further.
**Pin:** `rename_to_self_fails` (active regression test; replaces `rename_to_self_ok`).

### SM-15 — localized built-in rule names
§4.4: the built-in rule display names may be localized (LOCID keys); only the English names
are known.
**Modeled:** the English names as LOCID keys; no localization table exists in the crate.
**Checked (2026-12-21):** the built-in rules are read from their XML resource under the
classic locale, and only English names are known — both consistent with the names staying
English regardless of UI locale. Whether a localized rule table can still override them
elsewhere is not known.
**Needs:** oracle under a non-English locale: read the built-in rule names.
**Pin:** `built_in_names_are_locid_keys`.

### SM-16 — `"ruleValue"` internal-validation condition
§4.3: reading a stored expression that cannot be evaluated is an internal inconsistency the
model surfaces as an internal-validation error with the condition `ruleValue`. The real
condition text is unknown; the path is unreachable through the public API (setters keep
every stored expression evaluatable).
**Modeled:** `"ruleValue"` (code 2).
**Checked (2026-12-21):** the condition text `ruleValue` is not a known reference message;
the pin stands on the modeled text until an oracle capture of a corrupted-document read
failure names the real condition.
**Needs:** oracle capture of a corrupted-document read failure.
**Pin:** `rule_value_internal_literal`.

### SM-17 — corner-undefined override message (§5.6, U-23)
The corner-relief override accessors of a `CornerClosureFeature` whose `closureType` is
Undefined (0) fail with code 3 before retrieving any override; the exact message is not
captured.
**Modeled:** `CORNER_UNDEFINED_MSG` (code 3).
**Checked (2026-12-21):** the modeled text is not a known reference message; the known
corner-closure kind-gate messages are the not-a-two-bend and not-a-three-bend ones, but
which accessor fails with which, and the Undefined-type case, are not known. The pin stands
on the modeled message.
**Needs:** oracle capture of the Undefined-type getter failure.
**Pin:** `corner_undefined_message`.

### SM-18 — `*Value` setter on an inactive override
Whether setting `bendRadiusValue` / `widthValue` / `depthValue` / `remnantValue` /
`sizeValue` / `radiusValue` on an **inactive** input override also turns the override on is
unsettled.
**Modeled:** the setter only stores; activation still requires `setOverride` (the getter
reads null until then).
**Checked (2026-12-21):** the scripting bridge forwards the setter and getter
unconditionally, with no `isOverridden` gating at the bridge; the gating behaviour below
it is not known. The input-only settability the model assumes is confirmed (a feature-side
`*Value` set fails with the temporary-only message, and a null value with the
invalid-argument message); the reads-null-while-inactive behaviour is not known.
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
**Checked (2026-12-21):** the public API documentation confirms the no-effect reading: the
two-bend placement setter has no effect unless the override is on and the shape is Round
or Square, and both corner shape setters have no effect when no override is active. The
placeholder values a never-activated override reads before its first `setOverride`, and
the `setPlacement` return value, are not known.
**Needs:** oracle: read the accessors before the first `setOverride`; call `setPlacement` in
both ineffective states.
**Pin:** `override_placeholders_and_placement_return`.

### SM-20 — to-object extent: negative offset, wrong kinds, rejection timing (map U-68)
What a negative `toEntityOffset` does (shorter flange or rejection), what an entity of the
wrong kind does at set time versus add time, and whether `setToObjectExtent` or `add`
rejects a second edge are unsettled. Measured (§22.1): an edge target with offset −1 fails
at set time with code 3; the XY construction plane succeeds; a two-edge input accepts plane
and −1 at set time, so the single-edge rejection is at add or nowhere.
**Modeled:** the kind gate at set time with its message (planarity/parallelism not
checkable without geometry; a ConstructionPoint has no `ExtentEntity` variant); the negative
offset is stored as given; the single-edge check runs at `add` with its message.
**Checked (2026-12-21):** the add-time single-edge check sits with the other edge-flange add
checks (code 3) — no edges, extent not set (distance or to-object), and a to-object entity
not reachable from the component context; the set-time kind gate is confirmed. The
negative-offset semantics are not known.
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
**Checked (2026-12-21):** the three base names `BaseFlange`, `ContourFlange` and
`EdgeFlange` are confirmed, but the per-kind naming counter and the parameter fate across a
type change are not known; the measured `BaseFlange2` suffix stays unresolved.
**Needs:** all six Base ↔ Contour ↔ Edge directions with parameter names, body tokens and
downstream health compared before/after.
**Pin:** `change_flange_type_renames`.

### SM-22 — contour input `distanceTwo(value)` message texts
The known wrong-mode fragment is `" call setTwoSidesDirection() first"` (leading space; the
message prefix is unsettled). The TwoSides-mode null rejection (code 3) has no known
input-side message; the modeled text is the definition-side null-distance message.
**Modeled:** the fragment as-is for the wrong-mode error; the definition-side message for
the null rejection.
**Checked (2026-12-21):** the wrong-mode fragment and the definition-side null-distance
messages (one and two) are confirmed, plus an internal-validation pair for the stored
value; the input-side failure site is not known, so the message prefix stays unsettled.
**Needs:** oracle capture of both messages from `ContourFlangeInput.distanceTwo`.
**Pin:** `contour_distance_two_messages`.

### SM-23 — edge-definition geometry, body and context checks
The §6.9 requirement checks (linear edge, outside of a sheet-metal body, width exceeding the
edge length, unresolved end vertices of a two-offsets edge, flange edges from different
bodies, an edge not suitable for a sheet-metal flange, a component with no sheet-metal
rule) need real geometry and a component context this crate does not have yet (cw-brep
mid-build). The feature-context `xxxValue` setter messages for edge definitions follow the
§1.6 override shape. The `deleteMe` restriction ("the last definition may be removed from
an input") is modeled permissively.
**Modeled:** the set/positive width messages at add; the geometry-dependent checks are not
run; the feature-context setter messages follow the override message shape.
**Checked (2026-12-21):** every geometry-dependent check listed above is confirmed to exist
(no rule, different bodies, unsuitable edge, symmetric and two-sided width vs. edge length,
unresolved end vertices). They need real geometry, so the checks stay unmodeled.
**Needs:** oracle capture of each check's trigger and the feature-context texts.
**Pin:** `edge_definition_geometry_checks_unmodeled`.

### SM-24 — unrepresentable factory/setter null and range paths
Several known checks sit on paths the Rust model cannot represent: a null profile
(ProfileId has no null), a null distance and the one-side-direction internal validation
(ValueInput has no null), an invalid flange orientation and the bend-position range
rejection (the enums cover exactly the accepted values), an unsupported flange type and an
input not made by the factories (the input enum is closed to the three kinds), a missing
distance at contour add (the factory always sets a distance), and the §6.8 definition-side
toEntity setter gate (the definitions are not modeled as separate feature-context objects
yet).
**Modeled:** the reachable paths with their messages; the unreachable ones are documented at
their members.
**Checked (2026-12-21):** the unrepresentable-path checks are all confirmed to exist (null
profile, unsupported flange type, the factory gate, invalid orientation). Whether each path
fires only for the unrepresentable inputs is not known.
**Needs:** oracle confirmation that each path exists only for the unrepresentable inputs.
**Pin:** `unrepresentable_factory_literals`.

### SM-25 — lofted-flange pair check: does `add` re-run it?
The §7.2 profiles-setter pair check (both profiles open or both closed) needs each
profile's closedness. **Modeled:** the factory and both profiles setters take the
component, resolve each profile there and reject a mixed or unresolvable pair (code 3)
before anything changes, after the null-array/count checks; `add` re-checks the profile
count but does not re-run the pair check (the stored pair was checked when it was set).
**Checked (2026-12-21):** the pair check and its message are confirmed (also in the public
lofted-input documentation); the set-time rejection follows §7.2. Whether `add` re-runs the
check stays unsettled.
**Needs:** oracle confirmation that `add` re-runs the check.
**Pin:** `lofted_pair_check_deferred_to_geometry` (active regression test for the set-time
rejection).

### SM-26 — input-side facet null path and facet-number expressions
The input-side `setFacetControlBy*` setters check only for null and carry no known message
(§7.2, U-35). **Modeled:** null returns `false` and stores nothing (the API returns false
either way; only the logged text differs); a facet-number `Expression` is stored
untruncated — the kernel truncates reals before the request, but whether it truncates after
evaluating a string is unverified ("test a fractional string separately").
**Checked (2026-12-21):** no message is known for the input-side facet setters — consistent
with the modeled null-only path — and the add-path facet-control-not-set message is
confirmed (already modeled and unit-tested). The string-evaluation truncation question is
not known.
**Needs:** oracle capture of the input-side null log text and a fractional-string facet
number.
**Pin:** `lofted_input_facet_null_and_expression`.

### SM-27 — facetControlParameter ModelParameter integration and U-69 residue
§7.3 `facetControlParameter` is a `ModelParameter` — a named (`d<N>`), registry-owned
object; this crate has no ModelParameters (SM-21 covers the parameter fate). **Modeled:**
a lightweight `LoftedFacetParameter { value, units }` — null for DieForm; an expression
value is evaluated in its role's unit context (a facet count is truncated); the
feature-side facet setters accept DieForm unconditionally (no
known gate; the edit-request/roll-back behavior of a live feature is not modeled, and what
the kernel does with the stored facet control when DieForm is the U-69 residue).
**Checked (2026-12-21):** the feature-side facet members exist as documented, but the
`d<N>` parameter name/role, the DieForm outcome on a live feature, and the expression-value
parameter text are decided below the API and are not known.
**Needs:** oracle confirmation of the `d<N>` name/role of the facet parameter, the
DieForm facet-setter outcome on a live feature, and the expression-value parameter text.
**Pin:** `lofted_facet_parameter_modeling`.

### SM-28 — hem Undefined-type add message and naming convention
§8.1 confirms an input whose type is still Undefined fails `add`, but the add-path message
was not captured; the modeled candidate is the unsupported-hem-definition-type message.
Hem naming is modeled by flange analogy (first plain `Hem`, nth `Hem{n}`); no hem-name
measurement exists.
**Modeled:** `add` fails with code 3 and the candidate message; naming by flange analogy.
**Checked (2026-12-21):** the candidate message is confirmed to exist, next to the hem
create-failure wrapper and two internal-validation conditions — but which path raises the
candidate is not known, so its attribution to the Undefined-type add stays a candidate. No
hem naming string is known.
**Needs:** oracle capture of the Undefined-input add-path message and of a second
hem's timeline name.
**Pin:** `hem_undefined_type_literal_and_naming`.

### SM-29 — hem null-value message attribution
The known `set*Hem`-path messages are the flat bend-position check and the rolled radius
check; the open/teardrop/rope/double setters have no known message. The add path carries
the invalid length/gap/radius/angle/setback distance family, and the invalid-edge message
has ambiguous attribution.
**Modeled:** every setter rejects null values with the invalid-distance family —
including the rolled null radius, where the setter message is the radius-argument one —
and the add path re-checks with the same family.
**Checked (2026-12-21):** every message named here is confirmed to exist, but which setter
raises which is not known, so the per-setter attribution stays unsettled.
**Needs:** oracle capture of each setter's null-value and null-edge messages.
**Pin:** `hem_null_value_literal_attribution`.

### SM-30 — hem definition members are ModelParameters
The per-type definition members (§8.4) are read-only ModelParameters (named `d<N>`,
registry-owned); this crate has no ModelParameter registry. The `hemEdge` setter's
internal-error path (code 2) is unrepresentable in the typed model.
**Modeled:** the members are typed getters failing with the not-this-hem-kind guard on
another type; `hemEdge` is get/set (the set needs the roll-back) without the
internal-error path.
**Checked (2026-12-21):** the full guard family (one message per hem kind) and the
`hemEdge` internal-validation condition are confirmed; the `d<N>` names/roles and the live
`hemEdge` edit behavior are not known.
**Needs:** oracle confirmation of the hem members' `d<N>` names/roles and of the live
`hemEdge` edit behavior.
**Pin:** `hem_definition_member_modeling`.

### SM-31 — hem redefine residue (map U-70)
Fusion edits an existing hem through an edit request with a timeline roll-back. The
model gates the redefine members on the marker sitting immediately before the feature
(code 3 otherwise) and checks a redefine whole (arguments, then the add-time compute
checks) before writing it. Whether a
failed redefine leaves the old type and parameters unchanged, and whether the redefine
path retains the input's parameter names (`d<N>`), are unverified (map U-70).
**Modeled:** a failed call changes nothing (checks run before storing); a successful
redefine replaces type, parameters, flip and bend position and keeps `hemEdge`.
**Checked (2026-12-21):** the redefine members exist as documented, but the
check-then-store order and the edit-request/roll-back path are not known, so the
failed-redefine state and the parameter-name fate stay unsettled.
**Needs:** oracle measurement of the failed-redefine state and the parameter-name fate.
**Pin:** `hem_redefine_residue_u70`.

### SM-32 — rip naming convention
No rip-name measurement exists (the §22.1 runs measure `BaseFlange2`/`EdgeFlange2`, not
rips). The rip naming is flange/hem analogy.
**Modeled:** the first rip is `Rip`, the nth `Rip{n}` (the add counter semantics mirror
the hem collection: the counter increments per successful `add`).
**Checked (2026-12-21):** no rip naming string is known — the only `Rip`-bearing names are
type names; the counter semantics are not known.
**Needs:** oracle naming of two rip features in one design.
**Pin:** `rip_default_naming`.

### SM-33 — null point two in `setBetweenPoints`
The reference setter null-checks point one and the gap but has **no** null check for point
two, and there is no invalid-point-two-argument message. A null point two would crash the
host; the typed model must reject it somehow.
**Modeled:** a null point two is rejected with the invalid-point-two-type message.
**Checked (2026-12-21):** the asymmetry is confirmed — point one and the gap have
invalid-argument messages, point two has only an invalid-type message, and no
invalid-point-two-argument message exists. Whether a scripted null point two fails at the
binding or crashes the host stays unsettled.
**Needs:** oracle behavior of a scripted null point two (binding-level null vs crash).
**Pin:** `rip_null_point_two_rejection`.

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
**Checked (2026-12-21):** the resolver does choose between the vertex and edge endpoint
kinds, but how a kind switch writes the stored endpoints — whether it creates or deletes
the offset parameter — is not known.
**Needs:** oracle measurement of each endpoint switch (§23 item 21) and of an
out-of-range offset readback.
**Pin:** `rip_u38_offset_lifecycle`.

### SM-35 — rip geometric checks unmodeled
The set-time geometric validation (the face/edge must be a sheet-metal top face, an edge
must have exactly two faces, both between-points inputs must lie on the same body and the
same top face and not on the same edge, the point must be between a top face and a side
face) and the add-path path/body checks (no shared top face, differing point bodies) need
real geometry and are not evaluable standalone.
**Modeled:** arbitrary ids succeed at set time and at add (mirroring SM-23 for flange
edges); the messages are recorded at the setter/add doc sites.
**Checked (2026-12-21):** the geometry checks are confirmed, and the add path also checks
an invalid face, an invalid target body, an invalid edge and an invalid gap distance, all
code 3; the checks need real geometry and stay unmodeled.
**Needs:** measured fixtures (§23 item 5) with real bodies.
**Pin:** `rip_geometry_checks_unmodeled`.

### SM-36 — corner closure default naming
Corner closure naming was not measured: the timeline name of a created corner closure (and
of the second one) has no captured string. The model applies the flange/hem convention
(first plain `Corner`, nth `Corner{n}`).
**Modeled:** `Corner` first, `Corner{n}` from the second on.
**Checked (2026-12-21):** no corner-closure naming string is known — the scripting binding
exposes only the `name` get/set; the default-name convention is not known.
**Needs:** oracle capture of a created corner closure's timeline name.
**Pin:** `corner_default_naming`.

### SM-37 — corner geometry checks and kind recompute unmodeled
The edge-path resolution at `add` (the two edges must meet, the closure kind is derived
from the edge geometry) and the feature-side re-execution on an edge change (the corner
classification maps two/three-bend results to the kinds, a kind mismatch raises
CORNER_BEND_TYPE_CHANGED, a 0 result writes Undefined and raises
CORNER_INVALID_BEND_TYPE) are geometric and not evaluable standalone. The §10.4
validation runs on the stored record, which is what the model checks.
**Modeled:** arbitrary edge ids pass the resolution and the recompute leaves the stored
kind untouched; the validation messages and conditions are recorded at the
`add`/setter doc sites.
**Checked (2026-12-21):** the edge-change re-execution reports the full error family —
`CORNER_INVALID_EDGE_SELECTION`, `CORNER_NO_SHEET_METAL_DATA`, `CORNER_BEND_TYPE_CHANGED`,
`CORNER_INVALID_BEND_TYPE`, `CORNER_UNKNOWN_BEND_TYPE`, `CORNER_DETERMINE_BEND_TYPE_FAILED`,
`CORNER_INITIALIZATION_FAILED` and `CORNER_INVALID_CONTEXT` — matching the classification
flow; the edge-path resolution itself needs real bodies and stays unmodeled.
**Needs:** measured fixtures with real bodies (§23 items 5, 18) and an oracle capture of
the edge-switch recompute.
**Pin:** `corner_geometry_checks_unmodeled`.

### SM-38 — alignment setter state machine expectation
§10.3 expects the alignment switchers (`setToOverlapAlignmentType`/
`setToSymmetricGapAlignmentType`) to consult the current state (the overlap parameter is
only meaningful under Overlap), but the switchers run unconditionally: the support gate
always passes, a null overlap is rejected (code 3) and the input delegation applies
whatever value it is given.
**Modeled:** the unconditional path (null overlap rejected, value stored, re-execution
recorded); the state-machine expectation is not enforced.
**Confirmed (2026-12-21):** the feature-side switchers take the unconditional path —
`setToOverlapAlignmentType` runs the support gate (code 3), the null-overlap rejection
(code 3) and the input delegation with **no** state consultation;
`setToSymmetricGapAlignmentType` is the same shape without the overlap argument. The pin
test `corner_alignment_state_machine` runs active.
**Needs:** nothing further.
**Pin:** `corner_alignment_state_machine` (active regression test, no longer ignored).

### SM-39 — join geometry, body resolution and compute context unmodeled
The join's body-level behavior needs real bodies: the `createInput` same-body check
(`SM_BEND_SAME_BODY` is the matching failure), the request's parent-body resolution and
distinct-body check, the request-level body union (U-41: a copy of body two unites into
body one; the original first body survives; `JOIN_BY_BEND_BODY_SPLIT`,
`JOIN_BY_BEND_EDGE_REFERENCE_LOST`), the compute failure IDs
(`SM_BEND_GEOMETRY_ELIMINATES_PLATE`, `SM_BEND_JUNCTION_INTERSECTION_FAILED`) and
the `JoinByBendComputeUtil.InvalidContext` failure (no valid compute context) —
none is evaluable standalone. The joining bend's geometry (which edge moves, bend
angle sign) and the created parameters are unsettled (U-41).
**Modeled:** arbitrary edge ids pass the factory and `add`; the modelable compute
passes (radius, the Tear depth substitution, the relief check) are free
functions; the messages are recorded at the factory/add/setter doc sites.
**Checked (2026-12-21):** the body-resolution checks and the failure IDs listed above are
confirmed; the checks need real bodies and stay unmodeled.
**Needs:** the U-41 fixture (two flat plates in one component with measured edge
positions: body names, entity tokens, bend face geometry, parameters, relief
readback) and persistent-token resolution through recompute (§23 items 5, 18).
**Pin:** `join_geometry_checks_unmodeled`.

### SM-40 — join shape → relief kind mapping
The mapping from the Fusion relief shape to the relief kind the join compute checks is not
known; only the Tear depth substitution (fixed 0.001 cm) suggests kind 1 is Tear. The
relief check itself is settled (negative width/depth/remnant and kinds outside 0..3 fail;
kind 0 needs width ≠ 0 and depth ≥ width/2; kind 1 needs width ≠ 0 and depth ≠ 0).
**Modeled:** the check takes the kind explicitly; the mapping function models
Tear → 1 (the suggestion) with Straight → 0 and Round → 2 by the internal enum
order.
**Checked (2026-12-21):** the depth substitution is confirmed: the relief shape comes from
the override (with a rule width/depth/remnant fallback), and when the shape is 1 the depth
is replaced with 0.001 before the relief is applied — matching the kind-1 check's
"depth ≠ 0" requirement. The full shape → kind mapping is still not known.
**Needs:** oracle capture of the mapping or measured relief geometry for each shape.
**Pin:** `join_toolkit_kind_mapping`.

### SM-41 — join default naming
Join naming was not measured: the timeline name of a created join has no captured
string. The model applies the flange/hem convention (first plain `JoinByBend`, nth
`JoinByBend{n}`).
**Modeled:** `JoinByBend` first, `JoinByBend{n}` from the second on.
**Checked (2026-12-21):** no timeline-naming string is known for joins — the only known
names are feature-type metadata (display name and type name), the same reading as the
unfold/refold names; the counter semantics are not known.
**Needs:** oracle capture of a created join's timeline name.
**Pin:** `join_default_naming`.

### SM-42 — fold default naming
Fold naming was not measured: the timeline name of a created fold has no captured
string. The model applies the flange/hem convention (first plain `Fold`, nth
`Fold{n}`).
**Modeled:** `Fold` first, `Fold{n}` from the second on.
**Checked (2026-12-21):** no timeline-naming string is known for folds — only an icon path
and a fold configuration name; no bare `Fold` name is known, so the modeled plain first
name is analogy only.
**Needs:** oracle capture of a created fold's timeline name.
**Pin:** `fold_default_naming`.

### SM-43 — fold geometry checks and compute failures unmodeled
The fold's geometric half is unmodeled: the stationary-face setter's body-type and
planarity checks, the bend-line placement requirement (lines must sit on the stationary
face or on another sheet-metal face joined to it, else compute reports
`BEND_LINE_OUTSIDE_FACE_ERROR`), and the compute-time geometry failures
(`FOLD_LOST_STATIONARY_FACE`, `FOLD_INVALID_BEND_LINE`, `FOLD_INSUFFICIENT_REMNANT_ERROR`,
`FOLD_UNEXPECTED_SPLIT_DETECTED`, `FOLD_RELIEF_BODY_FAILURE`,
`FOLD_WARNING_SELF_INTERSECTING_BODY`, `CORNER_RELIEF_WIRE_FAILURE`,
`CORNER_RELIEF_BODY_FAILURE`) all need real bodies. The `bendLine` getter's
curve-path resolution failure (§1.10) is likewise geometric.
**Modeled:** arbitrary face/line ids pass the factory, setters and `add`; the
modelable compute steps (§12.6 steps 4–8: angles with the resabs floor, K factor,
radius, relief bounds, corner-relief size) are free functions; the messages are
recorded at the factory/setter/add doc sites.
**Checked (2026-12-21):** every check and failure ID listed above is confirmed, but the
order of the stationary-face and bend-line checks is not known beyond the spec's listing.
**Needs:** a measured fold fixture (sheet-metal body, planar stationary face,
bend lines at known positions, computed bend geometry) and persistent-token
resolution through recompute (§23 items 5, 18).
**Pin:** `fold_geometry_checks_unmodeled`.

### SM-44 — unfold/refold naming and grouping
Naming for unfolds and refolds is unmeasured; the model applies the flange/hem
convention (first plain `Unfold`/`Refold`, nth `Unfold{n}`/`Refold{n}`). The
timeline group name a user sees is not established by the internal grouping mode:
U-45 and the U-73 residue ask whether the group exists as soon as unfold is added
(§22.1), whether custom group nesting (`UnfoldInsideOtherGroup`) and command restriction
(`CommandsInsideUnfold`) behave as documented, and how the pairing
(`UnfoldFeature.refoldFeature`, often grouped rather than guaranteed;
`RefoldFeature.unfoldFeature` never null) survives suppression and reopening. The model
pairs the two features in the refold's add, which refuses an unfold of another timeline
and a second refold for the same unfold (code 3); those refusals are the model's, not
measured messages.
**Checked (2026-12-21):** bare `Unfold` and `Refold` names are known only as feature-type
metadata next to the icon paths, so they read as type names, not timeline instance names.
No timeline-naming measurement exists.
**Needs:** a measured unfold fixture (default names, the group name in the
timeline, pairing after suppression/reopen).
**Pin:** `unfold_refold_naming_and_grouping`.

### SM-45 — unfold geometry checks and compute failures unmodeled
The unfold's geometric half is unmodeled: the stationary-face setter's body-type and
planarity checks, the bendFaces setter's per-face cylindrical/body/context checks,
`setUnfoldBends`' per-face check, the add path's per-face checks (same component as the
input, a valid body, a sheet-metal body, an invalid face, an invalid face for unfold), the
feature `bendFaces` expansion to full bend groups, and the compute failures
(`UNFOLD_FEATURE_NO_STATIONARY_FACE`, `UNFOLD_FEATURE_BENDFACE_REF_LOST`,
`UNFOLD_ERROR`, `UNFOLD_COLLISION`, `UNFOLD_NO_BENDS_FOR_STATIONARAY`,
`NoStationaryEntity`, `RefoldComputeError`, the birthday < 75 inverted
alignment transform, and the refold solver on a body copy) all need real bodies.
**Modeled:** arbitrary face ids pass the factory, setters and `add`; the
modelable §13.5 steps (the plain-membership candidate split, the unfold-all discard, the
refold birthday = 0 when unassociated, the refold input check's
REFOLD_NO_BODY_INPUT → REFOLD_NO_TARGET_COMPONENT order) are free functions; the messages
are recorded at the factory/setter/add doc sites.
**Checked (2026-12-21):** every check and failure ID listed above is confirmed, but the
order of the setter checks is not known beyond the spec's listing.
**Needs:** a measured unfold fixture (sheet-metal body, planar stationary face,
known bend faces, computed flat layout) and refold pairing through recompute.
**Pin:** `unfold_geometry_checks_unmodeled`.

### SM-46 — flat-pattern naming and lifecycle
The flat pattern's default feature name is unmeasured (the model uses "FlatPattern").
The lifecycle beyond the factory order and `deleteMe` is unmodeled: the
one-per-component rule and the component API's `flatPattern` getter (the refusal message
points at it) are modeled through the component's flat-pattern state
(`ComponentFlatPattern`), but the product's `deleteMe` semantics beyond dropping the held pattern, the automatic
update tail of model compute (when the flat-update flag is set, every out-of-date flat
pattern is updated, with the `FlatPatternUpdateNULLAsset` /
`FlatPatternUpdateInvalidAsset` / `FlatPatternUpdateNULLDocument` /
`FlatPatternUpdateNULLSourceComponent` / `FlatPatternUpdateNULLWorkingComponent`
failures), the save recompute (`ErrorsInFlatDuringSaveMain`), the update commands
(`UpdateFlatPatternCommand`, `UpdateAllFlatPatternsCommand`,
`UpdateFlatPatternFromMainDesignCommand` — no API member corresponds) and the timeline
behavior (U-49, incl. §22.1's measured "flat pattern has a timeline object; deletion
returns true; immediate component flat-pattern access after deletion raises code 2") all
need the real compute pipeline. §22.1 also measured that after a parameter edit an
immediate readback through the same flat object still gives the old bounds — the flat
pattern is not recomputed on API edit; the model has no recompute at all.
**Modeled:** the factory order (null stationary face → already-exists), the
one-per-component refusal, the flat-pattern-component rejection, the product holding the
pattern and `deleteMe` dropping it, and the default name (unmeasured).
**Checked (2026-12-21):** the factory order is confirmed — null stationary face (code 3)
first, then the existing-pattern refusal (code 3), then the body-type check (code 3), then
an internal sheet-metal-data check (code 2) and the stationary-face validity check; the
flat-pattern-component refusal and the update failure IDs are confirmed. The default name,
the timeline behavior (U-49) and the automatic-update tail stay unmeasured, so the pin
stands.
**Needs:** a measured fixture (default name, timeline object after create/edit/
delete, out-of-date flats after a parameter edit).
**Pin:** `flat_pattern_creation_and_lifecycle`.

### SM-47 — flat-pattern geometry unmodeled
The flat-pattern geometry is unmodeled: the flattened body, the bend-lines and
extent-lines wire bodies, the top/bottom/side faces and the folded body stay
empty handles in the standalone model until a compute (unmodeled) records them;
`getBendInfo`'s tag read is geometric; the getter code-2 resolutions are
unrepresentable; the stationary-face geometric checks (body type, side face) and the
null-edge check of `getBendInfo` are unmodeled. The compute failures `FLATPATTERN_ERROR`,
`FLATPATTERN_COLLISION`, `FLATPATTERN_ALIGNMENT_LOST_EDGE_REF`,
`FLATPATTERN_FEATURE_NO_ALIGN_FACE` and the warning `FLATPATTERN_USING_CACHE_ALIGN_FACE`
are status-level, not API exceptions.
**Modeled:** the `getBendInfo` validation order (no-bend-lines-body →
edge ownership → stored tag, `None` = the API's false return; the edge carries the
identity of its bend-lines body, so another body's edge with the same id fails the
ownership check) and the §16 math
as free functions: the allowance θ × (R + K × T) measured by §22.1 (straight 7
plus π/2 × (0.25 + 0.44 × 0.25) = 7.565486677646163), the linear-K supply
(both hooks receive the same K and return it unchanged; the spline factor 0.5
is not passed), the compensation branches (S = 2(R + T); C applied a second
time above π, no fallback), the convention K = (BA/θ − R)/T and the custom-equation
conversion (kinds 1–4, fallback 0.44 when θ or T < 1e-10 or unknown kind).
**Checked (2026-12-21):** the stationary-face checks are confirmed, and the body-type check
is part of the flat-pattern factory (code 3), not a separate geometry pass; the null-edge
check of `getBendInfo` and the compute-failure IDs listed above are confirmed.
**Needs:** measured flat-pattern fixtures (bodies, faces, multi-bend layouts,
both bend directions, ruled/lofted transitions, cosmetic bends beyond the
single §22.1 fixture).
**Pin:** `flat_pattern_geometry_unmodeled`.
