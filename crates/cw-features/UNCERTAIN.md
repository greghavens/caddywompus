# UNCERTAIN — cw-features open questions

Register of questions the settled spec does not answer. Each item names the behavior the
crate **models** today and the differential confirmation it needs. Ignored pins in
`tests/uncertain_pins.rs` encode the modeled behavior with
`#[ignore = "needs differential confirmation"]`; when the oracle confirms or refutes an
item, unpin the test, fix the model if refuted, and move the item to the settled record.

Never guess Fusion behavior silently: if a member's behavior is not settled in the map
specs, it goes on this list.

## Items

### CF-1 — exact last-error message texts
The codes (2/3) and the message *shape* are settled, but the exact English message strings
of the shared implementation are not captured for every failure site. The crate models the
`InternalValidationError : <cond>` / `BadApiCallError` shapes, and the pin exercises them
through the last-error sink: the recorded description is the message alone, a read does
not clear it, and a code-3 record is kept against later non-3 records.
**Needs:** capture of `getLastError().message()` per failure path.
**Pin:** `last_error_message_shapes`.

### CF-2 — parameter name allocation beyond the tested fixtures
The monotonic `d1, d2, ...` allocator, no-compaction and never-reuse rules are confirmed
for the box/hole/extrusion fixtures (U-GEN4). Allocation order when a feature's *options*
change (thin wall added, counterbore added, hole target switched to a plane) beyond the
confirmed switches is not. The foundation settles options at add time (no in-place
option-change path), so the pin exercises the closest real path: a later feature with
different options (a thin extrude) continues the component-wide high-water mark.
**Needs:** oracle run per option change.
**Pin:** `param_allocation_beyond_fixtures`.

### CF-3 — FeatureList iteration order in untested cases
§3.2 settles `item`/`count`/iteration but not the order for linked features created in
several components in one UI operation. The foundation models one component, so the
multi-component case cannot be exercised here; the pin covers the modeled edges: list
order (the order of the linking operation), a self-link, and the `item` accessors.
**Needs:** oracle run with multi-component linked features.
**Pin:** `feature_list_iteration_order`.

### CF-4 — role→units mapping inference
`role_units` maps the §24.6 role names to `cm`/`rad`/`""` by reading the role names; the
two roles §24.6 does not pin down (`MidParams`, `Revolutions`) are inferred. The chamfer
`Rotate Angle` is modeled with the angle roles (radians), not unitless.
**Needs:** oracle evaluation of a parameter per role with a unit-carrying expression.
**Pin:** `role_units_mapping`.

### CF-5 — DistanceExtentDefinition standalone getter for non-−2 values
The §4.4 table types `distance` as `ModelParameter`; the §1.7 `Base` pattern says a
standalone definition returns a `ValueInput` and only an attached one a `ModelParameter`.
The two disagree. Fixture G confirms only: standalone created with distance **−2** → the
getter returned null. The crate models §1.7 (standalone → `ValueInput`) with the −2 →
null exception.
**Needs:** oracle read of `distance` on a standalone definition with values other than
−2.
**Pin:** `distance_extent_standalone_getter`.

### CF-6 — isSuppressed getter on direct designs
§3.1 says `isSuppressed` is parametric only but does not say what the getter does on a
direct feature (null? false? error?). The crate models the stored flag (no error).
**Needs:** oracle read on a direct feature.
**Pin:** `is_suppressed_on_direct_design`.

### CF-7 — deleteMe on an already-deleted feature
The dispatch record settles "already-deleted fails" but not the code. The crate models
code 2 (`InternalValidationError`).
**Needs:** oracle run deleting a deleted feature.
**Pin:** `delete_me_already_deleted`.

### CF-8 — ThroughAllExtentDefinition attached getter on a non-extrude owner
m-z §15 settles the getter for standalone (stored flag) and attached-to-extrude (inverse
of the flip flag) but not for an attached non-extrude owner. The crate models the stored
flag as the fallback.
**Needs:** oracle read with the definition attached to a non-extrude owner.
**Pin:** `through_all_attached_non_extrude`.

### CF-9 — isSuppressed setter: rollback gating and direct-design behavior
§3.1 says parametric only; whether the setter is roll-back gated (§1.6) and what it does
on a direct feature is not settled. The crate models: not gated, code 2 on a direct
feature.
**Needs:** oracle run on a rolled-back and on a direct feature.
**Pin:** `is_suppressed_setter_gating`.

### CF-10 — default-name display strings beyond Extrude1
Only `Extrude1` is confirmed (U-NM2). The §23.3 keys are settled; the localized display
values of the other keys are provisional strings in
`FeatureClass::default_name`.
**Needs:** capture of each key's localized value.
**Pin:** `default_name_display_values`.

### CF-11 — unique_name UUID-fallback suffix format
When all 8,192 counters are taken, the original builds a name from a random UUID; the
exact formatted shape is not captured. The crate models an opaque `{base} ({n}uuid)`
suffix.
**Needs:** capture of a name past the 8,192-counter exhaustion.
**Pin:** `unique_name_uuid_fallback_shape`.

### CF-12 — initial parameter expression placeholders
`Component::add_feature` allocates the class's initial parameters with the expression
`"0"`; the compute layer sets the real values. The settled fixtures do not pin what
expression text a freshly added feature's parameters carry.
**Needs:** oracle read of a fresh feature's parameter expressions.
**Pin:** `initial_param_expression_placeholder`.

### CF-13 — rename request execution failure path
§3.1 settles "a failed execution is code 2" but no execution failure is confirmed for a
feature rename. The crate models the request as always succeeding; the pin attempts the
nearest failure inducements (a taken name resolves by unique-name replacement, a deleted
feature and an empty name fail before execution, a direct design is a no-op) and none
reaches a failed execution.
**Needs:** oracle run forcing a rename-request failure (if one exists).
**Pin:** `rename_execution_always_succeeds`.

### CF-14 — ToEntity side flag → side-one/two offset parameter mapping
m-z §15 settles that the attached `offset` getter returns "the extrude's side-one or
side-two offset parameter ... chosen by the definition's side flag", but not which flag
value selects which side. A fresh definition has the side flag false. The crate models the
natural reading of a flag named `side_one`: true → `Side1Offset`, false → `Side2Offset`.
The foundation exposes the flag as plain stored state (`set_to_entity_side_one`), so the
pin exercises both flag values through actual attachment in one component.
**Needs:** oracle read of the attached offset parameter per side-flag value.
**Pin:** `to_entity_side_flag_mapping`.

### CF-15 — through-all body search and its message
§5.2 check 5 ("All") runs the farthest-body search (`calcFarthestBodyForAllExtent`); the
search internals and the exact failure message are not captured. This layer has no body
arena, so no through-all side can find a body: `add` models the failure as code 3 with the
message "no body found to extrude through", and only when no other side carries a
non-through-all extent.
**Needs:** oracle run of a through-all extrude against a real body set, and capture of the
no-body message.
**Pin:** `through_all_without_other_side_fails_code_3`.

### CF-16 — thin-wall face grouping and wall-location placement
The thin-wall fixtures settle the volume and radii for Side1 on a circle and a square
(U-EX5). The compute layer applies the thickness inward regardless of
`thinExtrudeWallLocationOne/Two`; the face grouping per wall location and the Side2/Center
placement are not settled.
**Needs:** oracle volume/radii read per wall location.
**Pin:** `thin_wall_location_does_not_change_geometry`.

### CF-17 — two-sided and to-entity compute capture
The compute layer settles only Distance and Symmetric spans (plus the profile-plane
start). Two-sided extents fail with code 2 ("two-sided extents are not settled by the
compute layer"); ToEntity, ThroughAll and All extent kinds are not evaluated at all. The
creation itself succeeds (the checks of §5.2 pass); the capture is the open part.
**Needs:** oracle volume read for a two-sided and a to-entity extrude.
**Pin:** `two_sided_compute_not_settled`.

### CF-18 — exact ASM_* health message shape
U-EX5 settles that thicknesses 0 and −0.2 report `ASM_API_FAILED` and 3 reports
`ASM_LOP_OFF_BAD_OFFSET` (all code 3). The exact full message (prefix, punctuation, the
carried values) is not captured; the crate models the message as the bare health key
(`RequestFailed` passes the text through verbatim).
**Needs:** capture of `getLastError().message()` per thin-thickness failure.
**Pin:** `asm_health_message_is_the_bare_key`.

### CF-19 — coil parameter roles beyond the fixtures
`CoilFeatureInput` has no API factory (21.2/U-CO1) and the coil parameter roles are
per-coil-type (Revolutions/Height, Revolutions/Pitch, Height/Pitch, Spiral), which the
class-level `initial_parameter_roles` does not model: a `Coil` feature carries no class-level
roles, and a `Box`/`Cylinder` feature carries the §21.1 roles with the `"0"` placeholder
expression (CF-12). The per-type coil role allocation is not settled.
**Needs:** oracle read of a real coil feature's parameters per type.
**Pin:** `coil_class_has_no_initial_parameter_roles`.

### CF-20 — target base-feature edit state
§5.2 check 1 requires the target to be a base feature **in edit state**; this layer has no
`startEdit`/`finishEdit` model (the base-feature workstream tracks it). `add_extrude`
models the check minimally: a live `FeatureClass::BaseFeature` target is accepted; any
other (or dead) target fails with code 3.
**Needs:** oracle run of an edit-targeted extrude with and without an active edit session.
**Pin:** `target_base_feature_edit_state_unmodelled`.

### CF-21 — thin-wall thickness exactly at the profile inradius
The U-EX5 fixtures settle thickness 0 and −0.2 (`ASM_API_FAILED`) and 3 on the 4 × 4
square (`ASM_LOP_OFF_BAD_OFFSET`), but not the exact boundary: whether a thickness equal
to the circle radius (or to the polygon inradius) is rejected. The crate models the
closed check: a circle fails when `radius − thickness ≤ 0`; a polygon fails when no
inward-offset polygon with at least three points remains. At exact equality the two
profile kinds disagree: the circle at `t == r` is rejected, while the 4 × 4 square at
`t == 2` passes (the collapsed offset still clips to three or more coincident points)
and the add succeeds. Exact-equality behaviour is unconfirmed for both profile kinds,
and the circular mapping is inferred by analogy from the square fixture.
**Needs:** oracle run with a thickness exactly equal to the radius / inradius.
**Pin:** `thin_thickness_boundary_at_inradius`.

### CF-22 — sideFaces for circular profiles is not modelled
U-EX9 resolves the circular membership: a tapered unit circle gives one cone face, thin
Side1 gives two cylinder faces, and a circle to a planar face gives one cylinder face.
The compute layer builds face topology only for polygon profiles (`build_prism`);
circular results carry empty face groupings, so `sideFaces` reads None for them. This
is the simplification the dispatch allows (face membership is not among the settled
observable results), but it is a known divergence for the U-EX9 cases until circular
face topology is modelled.
**Needs:** confirmation that the API returns those faces for the U-EX9 cases, and a
decision to model circular face topology or keep the simplification.
**Pin:** `side_faces_none_for_circular_profiles`.

### CF-23 — undo label text of the hole clearance redefine
The hole-owned `ClearanceHoleInfo.redefine` re-executes the edit "with its own undo
label" (§1.6, §6.7), but the label text of that request is not captured. The crate
models `"redefine hole clearance info"`: the edit leaves one undo-log entry and the
geometry unchanged.
**Needs:** capture of the undo label of the clearance-info redefine request.
**Pin:** `hole_redefine_undo_label`.

### CF-25 — the hole compute seam: cuts, orientations and vertex resolution
The hole lane stops at the stored model: the creation routine records the state, the
extent definition and the parameters, but no hole **cut** is computed. cw-topology has
no boolean/cut operations (only `validity::check`), so the cut is an UNCERTAIN seam
until the topology lane lands them. Three related gaps ride with it: (1) the
face-target extent (`OneSideToExtentDefinition`) stores the entity class and the
match-shape flag but no typed identity/direction hint — the compute input of the cut;
(2) sketch-point orientation comes from the sketch normal, which the geometry layer
must supply (the hole layer carries only the opaque `SketchRef`); (3) a
`PositionPoint::Vertex` resolves to a world point only through the geometry layer,
and the geometry-derived position definitions (`AtCenter`, `OnEdge`,
`PlaneAndOffsets`) report no world point from `first_world_point` until then.
**Needs:** the topology boolean seam plus a geometry-layer orientation/vertex
resolver; differential confirmation of the face-target edit (U-HO2 B) through the cut.
**Pin:** `hole_face_target_extent_stored_uncomputed`.

### CF-26 — the untested U-HO2 combinations
U-HO2 settles two corners: multi-point + negative all-extent → code 2 at creation (C)
and single point + positive through → healthy `AllExtentDefinition` (D). The two
other combinations are not fixture-covered: multi-point + positive through, and
single point + negative through. The crate models both as succeeding (only the
multi-point + negative combination fails): the creation check is exactly the fixture
pair, nothing more.
**Needs:** oracle runs of the two uncovered combinations.
**Pin:** `the_uncovered_u_ho2_combinations_succeed`.

### CF-27 — the counterbore/countersink factory arguments are not modelled
§6.1 signs the factories `createCounterboreInput(holeDiameter, counterboreDiameter,
counterboreDepth)` and `createCountersinkInput(holeDiameter, countersinkDiameter,
countersinkAngle)`, but the modelled factories carry only the hole diameter: the
counterbore/countersink parameters are on-demand roles (`CBDepth`/`CBDiameter`,
`CSDiameter`/`CSAngle`) allocated when the type converts (§6.3, U-GEN4/B), and the
input exposes no setter for them yet. Whether the extra factory arguments seed the
feature at creation or only exist for the conversion path is unconfirmed.
**Needs:** differential run of the counterbore/countersink factories with all
arguments, plus the conversion path's parameter allocation.
**Pin:** `counterbore_countersink_factories_carry_only_the_diameter`.

### CF-28 — ThreadFace is a three-fact topology placeholder
The crate has no face/topology model yet, so §14.1 `ThreadInfoInput`'s face
argument is represented by `ThreadFace`, carrying the three facts the settled
add-time checks consume: cylindrical, outside sense, axial length. The real
face representation (and the topology checks that need it — inside/outside
sense versus the thread gender, partial-length bounds against the axial
length) is not modelled; the uniformity checks that the placeholder can
express (non-cylindrical face, mixed hole/cylinder collection) fail with code 3.
**Needs:** the topology seam plus differential confirmation of the real face
argument and the sense/gender and length-bound checks.
**Pin:** `thread_face_is_a_topology_placeholder`.

### CF-29 — the "returns null" header divergence on lookup failure
The §14.1 header signs `ThreadInfo::create` as returning null when the
family, size, designation or entry cannot be resolved; the modelled path fails
with code 3 (`RequestFailedRuntime`) instead of a null object. Which shape the
real API takes on an unresolvable key is unsettled.
**Needs:** differential run of `create` with unresolvable keys (unknown family,
unknown designation, unknown class).
**Pin:** `thread_info_lookup_fails_with_code3`.

### CF-30 — tapered recommend echoes the designation into the class
For tapered threads the §14.2 text says a success with an empty class fails
with code 2, but the fixture-backed model echoes the designation into the
class: all six tapered families succeeded at diameter 1 with
designation == class. The model keeps the fixture behaviour.
**Needs:** differential run of `recommendThreadData` on the tapered families
with the spec-text reading, to settle which shape wins.
**Pin:** `recommend_tapered_echoes_designation_as_class`.

### CF-31 — a null class becomes the empty string
§14.1 accepts a null `threadClass` and the modelled boundary converts it to
the empty string (the model's argument type has no null variant, so the null
cannot be passed at all); an empty class then resolves through the gender-bit
fallback (CF-36). Whether the real API distinguishes null from "" at the
boundary is unsettled.
**Needs:** differential run passing a real null class versus "".
**Pin:** `null_class_becomes_the_empty_string`.

### CF-32 — a size-name input defaults to the coarse-series designation
When the input names a size instead of one of its designations, `create`
resolves the coarse series: the largest effective pitch among the
non-obsolete designations of that size (M6 → M6x1, M10 → M10x1.5). The M6x1 /
M10x1.5 defaults are inferred from the creation test and the M10 fixture, not
settled by the spec.
**Needs:** differential confirmation of the coarse default for several sizes
and families.
**Pin:** `size_name_defaults_to_coarse_designation`.

### CF-33 — the redefine re-resolution rule
`redefine` re-resolves the info against the tables with new key strings: a
successful redefine replaces the stored resolution (the standalone form
returns false, the owner form marks a recompute), and an unresolvable key
fails with code 3 leaving the previous resolution intact. Whether the real
API keeps the old resolution on failure or clears it is unsettled.
**Needs:** differential run of `redefine` with unresolvable keys on both the
standalone and owner paths.
**Pin:** `redefine_failure_keeps_previous_resolution`.

### CF-34 — duplicate designations within one family: first in table order wins
Two designations appear under two sizes of the same family: '1 9/16-6 UN'
under '1.5' (obsolete) and '1.5625' in ANSI Unified Screw Threads, and
'M330x6' under '330.0' and '340.0' in GB Metric profile. `create` walks the
family's sizes in storage order and the first size carrying the designation
wins — even when the first occurrence is obsolete. The table ambiguity and the
tie-break are both unsettled.
**Needs:** differential confirmation of the tie-break, and clarification of
the duplicated table entries.
**Pin:** `duplicate_designation_first_size_wins`.

### CF-35 — the empty face list fails with code 3
`ThreadFeatureInput::new` with an empty face list fails with code 3
(`NullArgument`); the §14.3 text does not settle what an empty collection
does (null, empty thread, or the uniformity error). The modelled choice is the
code-3 failure.
**Needs:** differential run of `createInput` with an empty face collection.
**Pin:** `empty_face_list_fails_code3`.

### CF-36 — the gender-bit fallback when the class matches no entry
Entry resolution matches the class string exactly first; when no entry of the
designation carries the class (or the class is empty), the first entry whose
gender bit matches (internal 1, external 2) wins in table order. The fallback
order is a modelled choice, not settled by the spec.
**Needs:** differential confirmation with a class matching no entry, and with
multiple gender-matching entries.
**Pin:** `class_mismatch_falls_back_to_first_gender_match`.

### CF-37 — the tapped record carries no family key: first family wins
A tapped hole's stored record carries only the designation string
(`setToTappedHole(key, designation)`), so the hidden-thread path resolves the
family by scanning the table: the first family within the mode whose
designation table carries the string wins. 'M6x1' lives in three straight
families (ANSI Metric M Profile, GB Metric profile, ISO Metric profile) and
the ANSI family is first in table order; 'Rc 1/4' lives in four tapered
families and BSP Taper Internal is first. Whether the real path keys the
family elsewhere (e.g. the fastener key) is unsettled.
**Needs:** differential confirmation of the hidden thread's family for a
multi-family designation, and of whether the fastener key participates.
**Pin:** `tapped_designation_resolves_to_first_family`.

### CF-38 — an unresolvable tapped designation leaves the hole threadless
The hidden thread is created best-effort: when the tapped record's designation
resolves to no family (e.g. the hole.rs doc example's "M6x1.0" form, which the
tables do not carry), the hole addition still succeeds and the hole owns no
thread; `compute_hole` then fails with code 2 ("tapped hole without its hidden
thread"). Whether the real API fails the hole creation instead, or resolves
".0"-suffixed designations, is unsettled.
**Needs:** differential confirmation of tapped-hole creation with an
unresolvable designation, and of the ".0" suffix form.
**Pin:** `unresolvable_tapped_designation_leaves_hole_threadless`.

### CF-39 — the hole compute head frusta need landed dimensions
The settled tool body unions
the bore frustum with the head frustum: the counterbore cylinder (`CBDepth` x
`CBDiameter`, built only for a positive depth) or the countersink cone frustum
(`CSDiameter` tapering to the bore radius at `CSAngle`, built only for an angle in
(0, π)), with the health gates `HOLE_CBORE_DEPTH_ERROR` / `HOLE_CSUNK_DEPTH_ERROR`
when the head diameter does not exceed the bore diameter. The modelled compute
carries the settled frusta, reading the on-demand parameters the hole state stores
as `Option<ParamId>` — but no API path lands them yet (the factories carry only the
diameter, CF-27; the conversion setters are the §6.3 scope): the compute skips the
head frustum while the dimensions are absent, and the two health gates apply to
landed dimensions only. The frustum volumes are summed, so the union overlap
correction rides with the CF-25 boolean seam.
**Needs:** the conversion path landing the head parameters (differential: the
factory arguments, the U-GEN4/B allocation order) plus the overlap correction.
**Pin:** `hole_compute_heads_need_landed_dimensions`.

### CF-40 — the cosmetic straight readback generalizes beyond NPT
The settled fixture (M–Z §22.1, run 20261221T152827Z) covers a cosmetic NPT
thread on a tapped bore: the add succeeds with health 0, but the attached
info reports isTapered=false. The model applies the
`cosmetic_straight_readback` flag to every cosmetic tapered add, not only
NPT; whether the real path restricts the straight readback to the NPT family
(or to pipe threads generally) is unsettled — no fixture covers a cosmetic
tapered add of another family (e.g. BSP Taper Internal).
**Needs:** differential confirmation of a cosmetic tapered add of a non-NPT
tapered family.
**Pin:** `cosmetic_tapered_readback_straight`.

### CF-41 — the empty hub library id display name is a placeholder
The settled fixture (M–Z §22.1, run 20261221T145731Z) confirms the hub
library lookup shape: the empty library id has a public-library display
name, and an unknown display-name lookup raises code 3. The fixture never
gives the string itself and the library is not modelled:
`get_hub_library_display_name("")` returns the empty string as a
placeholder. The unknown-id code 3 is fixture-confirmed.
**Needs:** the real public-library display-name string.
**Pin:** `empty_hub_id_display_name`.

### CF-42 — the full-round face-set add never fails in the model
§7.8 gives `FullRoundFilletFaceSets.add` the `areAutomaticSideFaces=true`
default, which applies only while the one-face-per-side and adjacency
conditions hold; whether the real path silently falls back to explicit
selections when they do not, or fails the add, is unsettled. The model stores
the flag as given and never fails the add (null center face is the only
`None`). The related open question is whether `addFullRoundFillet` can fail at
all on an empty or invalid face-set list: the model performs no check beyond
the (unrepresentable) null input, so an empty full-round input is created
successfully.
**Needs:** differential confirmation of a face-set add with
`areAutomaticSideFaces=true` and non-adjacent or multi-face sides, and of an
`addFullRoundFillet` with zero face sets.
**Pin:** `full_round_face_set_add_stores_flag`.

### CF-43 — deleteMe generalization across multi-set fillets and other kinds
The settled fixture (§7.7, D) covers deleting the feature's **only** edge set:
code 3, the fillet stays healthy with its one set. The model generalizes: a
multi-set fillet drops the set at the index and frees its parameters with it
(names stay burned, U-GEN4). Whether the real edit path frees the parameters
that way, and what `deleteMe` does on a full-round or rule fillet (which have
no edge sets at all), is unsettled.
**Needs:** differential confirmation of a multi-set delete (return value, the
freed parameter names, health) and of `deleteMe` on the two other kinds.
**Pin:** `delete_me_multi_set_removes_and_frees_params`.

### CF-44 — the rule fillet has no model-parameter view
The API exposes the rule fillet's radius and asymmetric offsets as
`ModelParameter`s, but §24.6 settles no parameter roles for the rule fillet
(the §24.6 fillet row covers the edge-fillet data only). The model therefore
allocates no parameters for a rule fillet and stores the radius and offsets as
`ValueInput`s: the `ModelParameter` view is a registered gap, not a settled
absence.
**Needs:** a `modelParameters` readback after a rule-fillet add (U-GEN4/B), to
learn whether parameters exist and under which roles.
**Pin:** `rule_fillet_allocates_no_parameters`.

### CF-45 — addMidPosition allocates parameters on the edit path
Adding a mid position to an existing feature-side variable-radius set makes
the model allocate the point's `MidRadius` and `MidParams` parameters at edit
time and push them onto the feature. Whether the real API allocates
parameters the same way on the edit path (rather than rebuilding the feature's
parameter set), and what the generated names are, is unsettled. The same
question covers `deleteMidPosition`, which the model frees with the point.
**Needs:** differential confirmation of the parameter list after an
`addMidPosition`/`deleteMidPosition` on an existing fillet.
**Pin:** `add_mid_position_allocates_two_params`.

### CF-46 — convert gaps: the full-round flag, the no-sets observation and the
parameter cleanup
Three `convert` gaps. (a) `FullRoundFilletFeatureInput` exposes no
`isRollingBallCorner` flag, so a full-round convert (and a full-round add)
keeps the family default (true, U-FI3); whether the converted feature reports
a different value is unsettled. (b) The §7.1 "add with zero edge sets gives
code 3" observation is about `add`; whether `convert` to a plain fillet with
an input that carries no edge sets fails the same way is unsettled — the
model applies the settled add-time checks to every converted edge set but
never rejects a converted fillet for having none. (c) The settled observations
say nothing about the feature's parameters across a conversion: the model
replaces the stored state but leaves the previous sets' parameters registered
on the feature (and in `param_ids`), so a converted feature still reports the
old parameters alongside any new ones; whether the real edit path frees them
is unsettled.
**Needs:** differential confirmation of `convert` with an empty-edge-set
input, of the `isRollingBallCorner` readback after a full-round convert, and
of the `modelParameters` list after a conversion that changes the edge sets.
**Pin:** `convert_full_round_keeps_default_flag`,
`convert_without_edge_sets_succeeds`.

### CF-47 — the fillet/chamfer compute gap
Neither blend family has a compute seam: fillet and chamfer creation records
the stored state (edge sets, parameters, flags) but no geometry is computed
for either family — the compute layer models no blends. The fillet.rs
module comment claimed the compute seam registers this gap in `UNCERTAIN.md`,
but no such entry existed; this entry is that registration (the dispatch
permits registering the compute gap). The stored state is the settled API
observable; what the kernel produces — the blend geometry and the recompute
health keys (§24.5: the branching-chain, generic-failure, invalid-distance and
no-edge-found identifiers) — is the open part.
**Needs:** oracle volume reads for a fillet and a chamfer recompute.
**Pin:** `fillet_and_chamfer_have_no_compute`.

### CF-48 — chamfer `add` failure paths
§8.1 settles only "Null on failure" for `ChamferFeatures.add`; unlike the
fillet §7.1 rule there is no settled "zero edge sets → code 3" condition for
chamfers. The model creates the feature even with zero edge sets (no
parameters, empty stored state). Whether the real API rejects an empty input,
and what other failure paths exist (e.g. a legacy single-type setting without
edge sets), is unsettled.
**Needs:** differential confirmation of `add` with an empty input.
**Pin:** `chamfer_add_without_edge_sets_succeeds`.

### CF-49 — retired members on mixed sets
The two U-CH1 fixture runs observe different codes per operation: the type
getters fail code 2; `setEqualDistance` fails code 2; `setTwoDistances` and
`setDistanceAndAngle` fail code 3; the `edges` setter fails code 2 in one run
while the `edges` getter failed code 3 without a roll-back. The model takes
the observed code per operation (mixed reads of the type members fail code 2;
`setEqualDistance` and the `edges` setter fail code 2; the other two retired
setters fail code 3; the `edges` getter fails code 3), but one general rule
across the operations is unsettled — the codes are not consistent between the
two runs.
**Needs:** differential confirmation of every retired member on a mixed-set
chamfer.
**Pin:** `mixed_set_retired_member_codes`.

### CF-50 — the legacy single-type setting and the equal-distance conversion
(a) The input's retired `setTo*` methods store a single-type setting; how it
interacts with `chamferEdgeSets` at `add` is unsettled — the model's creation
path ignores the stored setting (the edge sets win). (b) `setEqualDistance`
on an existing feature: §24.7 does not list it as failing on a chamfer of
another type (unlike the other two retired setters), so the model converts:
it frees the previous single set's parameters and builds one equal-distance
set from the surviving entities. The conversion semantics — which entities
survive, what happens to the old parameters, the readback after the
conversion — are registered, not settled.
**Needs:** differential confirmation of `add` with both a legacy setting and
edge sets, and of the readback after `setEqualDistance` on a non-equal-distance
chamfer.
**Pin:** `legacy_setting_and_equal_distance_conversion`.

### CF-51 — the per-kind §24.6 role lists
§24.6 settles the chamfer role strings (`Distance`, `Distance 1`,
`Distance 2`, `Rotate Angle` — the last three contain a space exactly as
shown) but not which set kind uses which. The model's mapping (equal distance
→ `Distance`; two distances → `Distance 1` then `Distance 2`; distance and
angle → `Distance` then `Rotate Angle`) is an inference; the data-layer
creation branches on the internal type and builds exactly these role lists
per type (registry addendum), which supports the mapping but is not a
committed observation. The parameter order within
each list follows the §24.6 creation-order convention.
**Needs:** oracle parameter lists (roles and order) for each of the three
`add*ChamferEdgeSet` methods.
**Pin:** `edge_set_role_lists_per_kind`.

### CF-52 — deleting the last chamfer edge set
The fillet lane's keep-at-least-one-set guard is a fillet fixture (§7.7);
nothing is settled for chamfers. The model removes any set, including the last
(one frees its parameters with it, U-GEN4). Whether the real API rejects
deleting the last set of a chamfer is unsettled.
**Needs:** differential confirmation of `deleteMe` on the last edge set of a
chamfer.
**Pin:** `last_chamfer_set_delete_me`.

### CF-53 — the `cornerType` raw-value path
`ChamferFeature.cornerType` takes the settled enum (0/1/2), so no range
failure is representable in the model's typed setter. Whether the raw-value
path range-checks (an out-of-range value failing code 3) is unsettled —
`cornerType` is not among the range-checked enums §24.7 enumerates. The model
validates the typed enum only.
**Needs:** differential confirmation of a raw-value set with an out-of-range
corner type.
**Pin:** `corner_type_raw_value_range`.

### CF-54 — non-parametric chamfer readbacks
U-CH4 observes a non-parametric two-distance chamfer: the retired
`chamferType` returned 1, the chain flag read false, and `edges` and the type
definition read null. The model stores no state for a chamfer on a direct
component (the §6.3 state pattern): `chamfer_type()` and `is_tangent_chain()`
fail code 2 there, while `edges()` and `chamfer_type_definition()` report
null. The null members match the observation; the type getter's value (1 vs
code 2) and the chain flag (false vs code 2) are registered divergences.
**Needs:** differential confirmation of the retired members on a
non-parametric chamfer.
**Pin:** `non_parametric_chamfer_readbacks`.

### CF-55 — retired single-set reads and the gated getters
The model's reads on a single-set chamfer — the `edges` getter reports the
set's entities, `chamfer_type()` reports the kind's discriminant — are
inferences: U-CH1 observes only mixed sets. The gated-getter behaviour is
unsettled too (§1.6 notes the crate models gates on setters only): whether
the `edges`, edge-set `edges` and `isFlipped` getters run the **[RB]** gate is
open, and the model leaves the getters ungated. The legacy `isTangentChain`
readback after `add` is likewise unsettled (U-CH1 reads chain true on a
mixed-set parametric chamfer; U-CH4 reads false on a non-parametric one — the
model stores the input flag).
**Needs:** differential confirmation of the single-set retired reads, of the
gated-getter behaviour, and of the legacy chain-flag readback after `add`.
**Pin:** `retired_single_set_reads`.

### CF-56 — loft profile-collection contiguity
§14.3 accepts an `ObjectCollection` whose Profiles touch each other (a
**contiguous** profile collection) as a loft section. Contiguity is a
geometric property the map does not settle a check for at this layer, so
`LoftSectionEntity::ProfileCollection` is accepted unconditionally: the model
stores the collection and runs no geometric adjacency test. A non-contiguous
collection failing code 3 (or being truncated) at add is unsettled.
**Needs:** differential confirmation of `LoftSectionsInput.add` with a
non-touching Profile collection.
**Pin:** `loft_profile_collection_contiguity`.

### CF-57 — loft role parameter expressions at add
§24.6 settles the loft's four role parameters (`Start Weight`, `Start
TakeOff Angle`, `End Weight`, `End TakeOff Angle`) but
the map settles no initial expressions for them: `add_feature_with_roles`
allocates the `"0"` placeholders and the loft creation path leaves them
untouched (the end conditions, not the roles, carry the settled values). The
placeholder values at add are unsettled.
**Needs:** differential confirmation of the four loft parameters' expressions
right after `add`.
**Pin:** `loft_role_parameter_expressions`.

### CF-58 — loft end-condition getter gating
§14.3 marks the `endCondition` getter **[RB]**, but the crate models gates on
setters only (CF-55): the getter reads the stored state ungated, applying only
the settled first/last-of-open-loft null rule. Whether the getter itself runs
the roll-back gate is unsettled.
**Needs:** differential confirmation of `LoftSection.endCondition` on a rolled-back
loft feature.
**Pin:** `loft_end_condition_getter_gating`.

### CF-59 — boundary-fill cell generation is a placeholder
§15.2/§15.3 settle the generation protocol (lazy rebuild through the
cell-source callbacks into the builder; a failed generation on the count path fails code 2) but the
cell geometry itself is the compute layer's selective-boolean request
(§15.3, §24.4). The model settles the protocol and
models each cell as a placeholder: tools that define no closed region fail
generation with code 2, and each tool yields one cell bounded by that tool.
The per-tool cell mapping, the cell order (U-BF2: the API order is the
ascending kernel `BODY*` pointer map — a memory artifact, so tests must match
cells by geometry, not position) and the transient cell bodies are unsettled.
`add` triggers generation when the input never enumerated cells — whether
`add` without a prior `bRepCells` access generates or fails is unsettled.
**Needs:** differential confirmation of the cell count, the per-cell
`sourceTools` and the `cellBody` for the §15.1 fixtures (box + XZ plane → 2
cells; volumes 32 − 2π and 16 − π), and of `add` without enumeration.
**Pin:** `boundary_fill_cell_generation_placeholder`.

### CF-60 — boundary-fill default cell selection
§15.3 settles `isSelected` as a get/set member and §15.1 fixture F selects
cell 0 before `add`, but the map settles no initial selection state for
freshly generated cells (the silent path, §15.3). The model defaults every
generated cell to unselected.
**Needs:** differential confirmation of `isSelected` on cells right after
generation, before any selection edit.
**Pin:** `boundary_fill_default_cell_selection`.

### CF-61 — applyCellChanges nothing-pending code
§24.7 lists "applyCellChanges with nothing pending" as a failure site on
`BoundaryFillFeature` but settles no code for it; the §24.7 convention is code
3 for caller mistakes. The model returns code 3 with the settled text.
**Needs:** differential confirmation of the last-error code after
`applyCellChanges` with no pending selection edits.
**Pin:** `apply_cell_changes_nothing_pending`.

### CF-62 — pipe sectionType default
§7.1 states Circular as the default; the constructor
zero-inits the field the getter reads, so the stored value
reads back Circular (0). The model stores Circular as the default. Whether
the zero-init is a deliberate default or an incidental object initialization,
and whether the readback is non-null on a fresh pipe before any setter ran,
are differential questions.
**Needs:** differential confirmation of the `sectionType` readback on a
fresh pipe, before any setter runs.
**Pin:** `pipe_section_type_default`.

### CF-63 — pipe distanceTwo open-path null
§7.1 settles the constructor stores 0.0 and that the open-path getter is
header-stated null, but the open-path getter was not traced. The model keeps
the stored 0.0 in the state and returns null from the open-path readback.
**Needs:** differential confirmation of the `distanceTwo` getter on an
open-path pipe.
**Pin:** `pipe_distance_two_open_path_null`.

### CF-64 — pipe participantBodies null trigger
§7.1 says participantBodies "may be null before enough is defined". The
§22.1 fixtures (items 42/51) measured zero participants for the unset and
the explicit-empty assignment alike, with identical cuts, so the model
stores a plain vector (unset and empty alike). The exact "enough defined"
trigger that would make the getter return null is unsettled.
**Needs:** differential confirmation of when `participantBodies` returns
null rather than an empty collection.
**Pin:** `pipe_participant_bodies_null_trigger`.

### CF-65 — pipe default-name key
Pipe is not in the §23.3 name-key table. The model follows the Revolve
precedent: the provisional key "FeaturePipe" and the per-class running
display name "Pipe1". The key is unsettled.
**Needs:** differential confirmation of the Pipe default-name key and
display name.
**Pin:** `pipe_default_name_key`.

### CF-66 — sweep distanceTwo header-vs-constructor conflict
§12.1's header states distanceTwo is "0 if the path is closed, otherwise
1.0", but the constructor stores `ValueInput.createByReal(1.0)`
and the §22.1 solid/profile inputs retained 1 for the closed circle. The
constructor evidence wins (the CF-62 precedent): the model stores 1.0. Whether the
header describes a compute-time adjustment the model does not make is a
differential question.
**Needs:** differential confirmation of the `distanceTwo` readback on a
closed-path sweep.
**Pin:** `sweep_distance_two_header_conflict`.

### CF-67 — sweep isDirectionFlipped default
The constructor sets both `isChainSelection` and `isDirectionFlipped` to
true; round 1 guessed false. The model stores true on the constructor
evidence. The getter's readback is a differential question.
**Needs:** differential confirmation of the `isDirectionFlipped` default on
a fresh sweep input.
**Pin:** `sweep_direction_flipped_default`.

### CF-68 — sweep default-name key
Sweep is not in the §23.3 name-key table. The model follows the Revolve
precedent: the provisional key "FeatureSweep" and the per-class running
display name "Sweep1". The key is unsettled.
**Needs:** differential confirmation of the Sweep default-name key and
display name.
**Pin:** `sweep_default_name_key`.

### CF-69 — provisional ModelParameter role names (Pipe and Sweep)
Neither §7.1 nor §12.1 states the feature-side ModelParameter role names,
and `initial_parameter_roles` has no settled entry for Pipe or Sweep. The
model uses provisional roles in member-index order: Pipe
(DistanceOne, DistanceTwo, SectionSize, SectionThickness) and Sweep
(DistanceOne, DistanceTwo, TaperAngle, TwistAngle). The role names and their
order are unsettled for both classes.
**Needs:** differential confirmation of the Pipe and Sweep parameter role
names and source order.
**Pin:** `pipe_sweep_parameter_roles_provisional`.

### CF-70 — Split default-name keys
SplitBody and SplitFace are not in the §23.3 name-key table. The model
follows the Revolve precedent: the provisional keys "FeatureSplitBody" and
"FeatureSplitFace", and the provisional display names "Split Body" and
"Split Face" with the per-class running numbers. The keys and display names
are unsettled.
**Needs:** differential confirmation of the SplitBody and SplitFace
default-name keys and display names.
**Pin:** `split_default_name_keys`.

### CF-71 — splittingTool-getter gating conflict
§10.2 and §10.3 attach "needs rollTo" to the `splittingTool` properties of
both classes, but the §21.1d gate list omits the getters for both classes
(it carries only `setSplittingTool` and the collection setters/readers). The
model gates the getters (code 3 outside the roll-back); whether the getters
are gated in the running build is a differential question.
**Needs:** differential confirmation of the `splittingTool` getter gating on
both split classes.
**Pin:** `split_splitting_tool_getter_gating`.

### CF-72 — empty splitting-tool collection at add
§10.3's classifier builds with the allow-several flag true and classifies
each collection item in turn; an empty ObjectCollection tool classifies zero
items, and the ground truth is silent on what `add` then produces. The model
rejects the empty collection with code 3.
**Needs:** differential confirmation of an empty-collection splitting tool at
SplitFace `add`.
**Pin:** `split_empty_collection_tool_code_3`.

### CF-73 — alongVector direction geometry check unmodelled
§22.1 records that a circular edge and a cylinder face failed SplitFace
`add` with code 3: the alongVector direction entity must be a straight edge
or a flat face. That check needs the geometry kernel; the API-layer model
stores the typed direction and runs no geometry check (the pipe create
precedent has no geometry checks either). The unmodelled check is a
differential question for the compute layer.
**Needs:** differential confirmation of the direction straightness/flatness
check, and where it runs (add vs compute).
**Pin:** `split_direction_geometry_check_unmodelled`.

### CF-74 — empty tool collection at Combine add
§10's prose says `createInput(targetBody, toolBodies)` takes "one or more tool
bodies", but the settled behaviour list fixes only the null checks (null
target code 3, then null collection code 3) and the ground truth is silent on
what an empty (non-null) collection produces at `createInput` or at `add` —
the request copies the tool bodies verbatim. The model
accepts the empty collection.
**Needs:** differential confirmation of an empty tool collection at Combine
`createInput`/`add`.
**Pin:** `combine_empty_tool_collection_accepted`.

### CF-75 — isNewComponent inside a base-feature edit unmodelled
§10's input table marks `isNewComponent` "Not supported inside a base
feature". That constraint lives in the base-feature edit state (§1.4's
`startEdit`/`finishEdit` window), which this layer has no model for (the
CF-20 precedent); the combine `add` copies the flag into the request
unchecked (§10 records no check at add, unlike the pipe/split l.138 target
check), so the constraint has no surface to run on at the model layer.
**Needs:** differential confirmation of Combine `add` with
`isNewComponent = true` inside an active base-feature edit (error code and
where it runs), outside it, and on a plain parametric design.
**Pin:** `combine_is_new_component_base_feature_unmodelled`.

### CF-76 — the loft compute gap
The loft family has no compute seam: `LoftFeatures::add` records the settled
state (sections, rails, centerlines, end conditions, flags) but no geometry is
computed. The stored state is the settled API observable; what the kernel
produces — the ruled/smooth loft through the sections, the rail and centerline loft
kernels (§24.4) — is the open part.
The state layer is handle-only (sections are BRepFace/BRepEdge/Profile/
SketchCurve/Path handles; the Path doc comment records that the handle layer
carries no geometry) and cw-features has no geometry registry to resolve them,
so no simplification preserves the settled observables and the dispatch permits
registering the compute gap. cw-nurbs (`NurbsSurface::create`, the ruled-surface
route) is now a workspace dependency of cw-features, reserved for when the
compute layer lands; cw-topology supplies the handle types only.
**Needs:** oracle volume reads for a loft recompute.
**Pin:** `loft_has_no_compute`.

### CF-77 — the sweep/pipe compute gap
Sweep and pipe have no compute seam: creation records the path, profile and
parameter state but no geometry is computed for either family. The kernel entry
points are settled in the map but unreachable from the handle-only state: §24.4
lists the extrude-sweep entry and the dispatch groups sweep/pipe along the
path; the §21.2 sweep line of features-m-z.md lists the perpendicular, rigid,
two-rail, guide-surface and solid sweep kernel wrappers and the
computeVersion birthday ladder. Pipe has no separate kernel line in the map. The state is
handle-only (the Path carries no geometry; the sweep profile is a ProfileId/
FaceId handle), so no simplification preserves the settled observables and the
dispatch permits registering the compute gap.
**Needs:** oracle volume reads for a sweep and a pipe recompute.
**Pin:** `sweep_and_pipe_have_no_compute`.

### CF-78 — the boundary-fill compute gap
Boundary fill has no compute seam: the creation records the tools and the
generated placeholder cells (one cell per tool, no cell bodies — CF-59) but no
geometry is computed. The kernel entry points are settled — the two-stage selective boolean
with cellular topology (§24.4's boundary-fill-cells row) — but the cell-based fill needs
resolved BRep bodies, which the handle-only tool list (BodyId/PlaneId handles)
cannot supply; no simplification preserves the settled observables and the
dispatch permits registering the compute gap.
**Needs:** oracle volume reads for a boundary-fill recompute.
**Pin:** `boundary_fill_has_no_compute`.

### CF-79 — the split/combine compute gap
Split and combine have no compute seam: creation records the target/tool body
handles but no geometry is computed. The kernel entry points are settled — the
§24.4 boolean row (`intersect`/`subtract`/...) for the combine
join/cut/intersect operations and the §24.4 prose's selective boolean plus
cell query used for split — but both
operations resolve full BRep bodies, which the handle-only state (BodyId
handles) cannot supply; no simplification preserves the settled observables and
the dispatch permits registering the compute gap.
**Needs:** oracle volume reads for a split and a combine recompute.
**Pin:** `split_and_combine_have_no_compute`.

### CF-80 — combine `itemByName` was not read
§10 settles `CombineFeatures.count` (0 in a direct design) and `item`
(null for every index without error in a direct design; code 3 out of range
on a parametric design), but the map records the collection's `itemByName`
as "was not read". The model applies the §24.7 general rule: the first exact
case-sensitive match in creation order, and an unknown name is `None` without
an error; a null name fails with code 3 (structurally unreachable here — the
parameter is `&str`). Whether the real `itemByName` records an error for an
unknown name, and its direct-design behaviour beyond "no combines exist in a
direct design", are unsettled.
**Needs:** differential confirmation of Combine `itemByName` for an unknown
name (error recording) and in a direct design.
**Pin:** `combine_item_by_name_unread`.

### CF-81 — circular-pattern role-parameter order
§24.6 settles the circular-pattern roles — `TotalAngle` (circular-pattern data)
plus the shared pattern-base role `countU` — but no fixture settles the
order the creation routine allocates them in. The
model allocates `countU` first, then `TotalAngle`.
**Needs:** differential confirmation of the allocation order of the
circular-pattern role parameters.
**Pin:** `circular_pattern_role_order`.

### CF-82 — circular-pattern expression rounding
§9.2 settles that a set `quantity` is evaluated as an integer parameter
(parametric) or straight to an integer (direct, `UnitsManagerUtils::
evaluateValueToInt`), but how a non-integer value is rounded is in the units
layer and was not read. The model evaluates an expression `quantity` through
the shared units evaluator (finding 10) and applies the same integer cast as
the real path; an expression `totalAngle` evaluates in the role's unit (rad).
The integer reading of a non-integer expression result stays unsettled.
**Needs:** differential confirmation of the expression-to-integer rounding for
the circular-pattern quantity.
**Pin:** `circular_pattern_expression_rounding`.

### CF-83 — circular-pattern count 0/1 kernel output
§9.2 settles that the compute routine rejects only a negative count (above
birthday 219) and a bad angle (above birthday 246): count 0 and 1 are not
rejected. What the shared pattern compute then produces for count 0 and 1 is
unsettled; the model produces no element angles.
**Needs:** oracle element reads for a count-0 and a count-1 circular pattern.
**Pin:** `circular_pattern_count_zero_one_kernel`.

### CF-84 — direct-modeling resultFeatures sub-features
M-Z §22 item 4 settles `resultFeatures`: null for every parametric pattern; a
direct-modeling pattern returns a new collection of every sub-feature of that
pattern (the shared pattern implementation). The sub-features are kernel output
and are not modelled at this layer, so a direct design also reads `None` here.
**Needs:** differential confirmation of the direct-pattern sub-feature
collection.
**Pin:** `direct_result_features_unmodelled`.

### CF-85 — circular-pattern empty entity collection
§9.1 settles `createInput` rejecting a null entity collection with code 3, but
the behaviour for an **empty** (non-null) collection was not read. The model
rejects an empty collection with code 3 as an invalid argument; whether the
real path rejects it the same way is unsettled.
**Needs:** differential confirmation of `createInput` with an empty entity
collection.
**Pin:** `circular_pattern_empty_entity_collection`.

### CF-86 — draft angle-setter success return
§11.2 declares `setSingleAngle(isSymmetric, angle)` and
`setTwoAngles(angleOne, angleTwo)` with a `-> bool` return, but the success
value was not read. The model returns `true` on success; a differential run
needs to confirm the settled success return of both members.
**Needs:** differential confirmation of the `setSingleAngle`/`setTwoAngles`
success return.
**Pin:** `draft_angle_setter_success_return`.

### CF-87 — draft role parameters without an angle
§24.6 settles the draft role order `Angle1`, `Angle2`,
but whether the two role parameters exist for a draft
created **without any angle** (§11.2: `add` without an angle does not fail) was
not read. The model allocates both role parameters for every draft; a
differential run needs to confirm the allocation for the angle-less draft.
**Needs:** oracle parameter reads for a draft created without an angle.
**Pin:** `draft_role_params_without_angle`.

### CF-88 — draft add without an angle: compute report
§11.2 settles that `add` without any angle does not fail and that both request
angles start at 0.0 (`alongAngle`/`againstAngle`), but what the compute then
reports for the angle-less draft is a harness item. The model settles the
request side (one side) and the unset angles; the compute report is out of
scope at this layer.
**Needs:** oracle compute report for a draft created without an angle.
**Pin:** `draft_add_without_angle`.

### CF-89 — draft face planarity unmodelled
§11.1 accepts a BRepFace as the pull plane **only when planar**, but planarity
is a kernel property this layer cannot read: the model accepts any face at the
type check. Whether the real path rejects a non-planar face with code 3 (or
how) is unsettled.
**Needs:** differential confirmation of `createInput` with a non-planar face.
**Pin:** `draft_face_planarity_unmodelled`.

### CF-90 — emboss profile co-planarity unmodelled
§12.1 requires `createInput`'s profiles to be all co-planar, but co-planarity
is a kernel property this layer cannot read: the model accepts any profile
reference at the type check. Whether the real path rejects non-co-planar
profiles with code 3 (or how) is unsettled.
**Needs:** differential confirmation of `createInput` with non-co-planar
profiles.
**Pin:** `emboss_profiles_coplanarity_unmodelled`.

### CF-91 — emboss input faces same-body/connected unmodelled
§12.2 requires the input faces to be all on the same body and §24.7 lists
"input faces that are not connected" as a failure, but both are kernel
properties this layer cannot read: the model accepts any face reference. How
the real path rejects faces on different bodies or not connected (or whether at
`createInput` or `add`) is unsettled.
**Needs:** differential confirmation of `createInput` with input faces on
different bodies.
**Pin:** `emboss_input_faces_same_body_unmodelled`.

### CF-92 — emboss creation-failure report
§24.7's emboss row says `add` reports "a failed creation" as code 3, but what
makes the creation fail (the request execution and the geometry kernel) is a
harness item: the model's `add` checks only the missing depth and otherwise
succeeds. Whether the real `add` fails for a valid input (and how) is
unsettled.
**Needs:** oracle compute/health report for an emboss created by `add`.
**Pin:** `emboss_add_creation_failure`.

### CF-93 — extend add-without-distance report
§24.7's extend row lists no `add` failure (unlike the draft/loft/emboss rows),
but `distance` has no default and comes from `createInput`; the model's `add`
rejects a missing distance with code 3. Whether the real `add` fails for an
input without a distance (and how) is unsettled — the real API can only reach
`add` through `createInput`, which requires a distance.
**Needs:** differential confirmation of `add` with an input whose distance was
cleared after `createInput`.
**Pin:** `extend_add_without_distance`.

### CF-94 — extend feature-setter check order
§1.6 notes the gate is not always the first check — several setters validate
their arguments first (null arguments, enum ranges) — but §13 does not give the
per-member order for the extend setters. The model runs the argument checks
first, then the gate (the §9.3 circular-pattern precedent). Whether the real
`setInputEntities`/`extendType`/`extendAlignment` setters check before the gate
is unsettled.
**Needs:** differential confirmation of an out-of-range/null setter call with
the marker at the end.
**Pin:** `extend_setter_check_order`.

### CF-95 — extend setInputEntities success return
§13.3's `setInputEntities(edges, isChainingEnabled = true) -> bool` returns a
bool whose success value is not settled (the CF-86 precedent); the model
returns true.
**Needs:** oracle readback of the bool returned by `setInputEntities`.
**Pin:** `extend_set_input_entities_bool_return`.

### CF-96 — extend edge rules unmodelled
§13.1's edge rules — only the outer (boundary) edges of an **open** body, all
from one body, Tangent/Perpendicular need end-point connection, chaining adds
tangent/curvature-continuous connected edges, Natural/Tangent need a positive
distance — are kernel properties this layer cannot read: the model accepts any
edge references and any distance sign. How the real path rejects violations (or
when) is unsettled.
**Needs:** differential confirmation of `createInput` with closed-body edges or
a negative distance on a Natural type.
**Pin:** `extend_edge_rules_unmodelled`.

### CF-97 — mirror stitch-tolerance role provisional
§24.6 does not confirm a role string for any of the four transform families, but
§4.1 storage settles that every API-created mirror gets a stitch-tolerance model
parameter (a length-typed parameter named internally
`mirrorStitchTolerance`), whether or not
`isCombine` is true. The model allocates the parameter with the provisional role
`mirrorStitchTolerance` (the internal name is the best evidence §4.1 gives).
**Needs:** oracle readback of the mirror feature's parameters (role string).
**Pin:** `mirror_stitch_tolerance_role`.

### CF-98 — mirror default-name key provisional
§23.3's default-name table has no key for Mirror. The model reads
`FeatureMirror` (the Revolve/Split precedent for families the table misses) and
the provisional display string `Mirror`.
**Needs:** oracle readback of the default timeline name of a mirror created by
`add`.
**Pin:** `mirror_default_name_key`.

### CF-99 — mirror plane planarity unmodelled
§4.1 accepts a planar BRepFace as `mirrorPlane`; planarity is a kernel property
this layer cannot read, so the model accepts any face reference. How the real
path rejects a non-planar face (or whether at `createInput` or `add`) is
unsettled.
**Needs:** differential confirmation of `createInput`/`add` with a non-planar
BRepFace as `mirrorPlane`.
**Pin:** `mirror_plane_planarity_unmodelled`.

### CF-100 — mirror resultFeatures on direct designs
§4.1 (resolved round 3) settles `resultFeatures` as **null when parametric** —
the shared pattern implementation returns null
for every parametric pattern, and the Mirror header wording is wrong. For direct
modeling the header says a new collection of every sub-feature
is returned; the sub-features are kernel
output and are not modelled at this layer, so the model returns null for direct
designs too.
**Needs:** oracle readback of `resultFeatures` on a direct-modeling mirror.
**Pin:** `mirror_result_features_direct`.

### CF-101 — mirror empty entity collection
§4.1's input-entity rules cover null and mixed-kind lists; an **empty** entity
collection is not covered. The model treats it as a rejected argument (code 3,
the §9.1 circular-pattern precedent).
**Needs:** differential confirmation of `createInput` with an empty entity list.
**Pin:** `mirror_empty_entity_collection`.

### CF-102 — path-pattern quantity/distance unset at add
§4.4's table lists **no default** for `quantity` or `distance`, and
`createInput` requires both non-null — but the behaviour of a
standalone `add` with either member still unset was not read. The model fails
`add` with code 3 while either is unset (the circular-pattern request-builder
fallbacks are circular-only and are not copied).
**Needs:** differential confirmation of `add` with `quantity`/`distance` unset.
**Pin:** `path_pattern_unset_quantity_distance`.

### CF-103 — path-pattern quantity/distance evaluation
§4.4 settles neither the evaluation path nor the rounding for `quantity` or
`distance`. The model evaluates a real `quantity` straight to an integer
(`as i64` truncation) and a real `distance` straight to a real (cm); an
expression member fails at this layer with code 6. The units-layer evaluation
(the circular §9.2/CF-82 open item) is the closest precedent.
**Needs:** differential confirmation of the path-pattern quantity/distance
evaluation (real rounding and expression support).
**Pin:** `path_pattern_value_evaluation`.

### CF-104 — path-pattern distance role provisional
§24.6 is silent on the path-pattern roles. The shared pattern base
(its `rCountUParam` field) confirms the `countU` role for the quantity
parameter, but the distance parameter (the persisted `rDistance` field) has
no confirmed role string. The model allocates it with the provisional
role `Distance`.
**Needs:** oracle readback of the path-pattern feature's parameters (role string).
**Pin:** `path_pattern_distance_role`.

### CF-105 — path-pattern default-name key provisional
§23.3's default-name table has no key for PathPattern. The model reads
`FeaturePathPattern` (the Revolve/Split/Mirror precedent for families the table
misses) and the provisional display string `Path Pattern`.
**Needs:** oracle readback of the default timeline name of a path pattern
created by `add`.
**Pin:** `path_pattern_default_name_key`.

### CF-106 — path-pattern role-parameter order
§24.6 settles the roles' existence but not the allocation order for the
path-pattern pair. The model allocates `countU` first, then `Distance` (the
circular-pattern order precedent, CF-81).
**Needs:** differential confirmation of the allocation order of the
path-pattern role parameters.
**Pin:** `path_pattern_role_order`.

### CF-107 — path-pattern resultFeatures on direct designs
§4.4 settles `resultFeatures` as **null when parametric** (the shared
implementation returns null for every
parametric pattern). For direct modeling the sub-feature collection
is kernel output and is not modelled at
this layer, so the model reads null for direct designs too.
**Needs:** oracle readback of `resultFeatures` on a direct-modeling path
pattern.
**Pin:** `path_pattern_result_features_direct`.

### CF-108 — path-pattern empty entity collection
§4.1's input-entity rules cover null and mixed-kind lists; an **empty** entity
collection is not covered. The model treats it as a rejected argument (code 3,
the §9.1/§4.1 precedent).
**Needs:** differential confirmation of `createInput` with an empty entity list.
**Pin:** `path_pattern_empty_entity_collection`.

### CF-109 — path-pattern path validation unmodelled
§4.4 describes `path` as an ordered chain of connected sketch curves and/or
BRep edges but settles no validation rule for it: `createInput` only requires
the member non-null. Connectivity and non-emptiness are kernel/geometry
properties this layer cannot read, so the model accepts any `Path` (including
an empty one).
**Needs:** differential confirmation of `createInput`/`add` with a
disconnected or empty path.
**Pin:** `path_pattern_path_validation_unmodelled`.

### CF-110 — rectangular-pattern direction-entity mapping
§4.5 settles the direction entities as a linear edge, a construction axis, a
sketch line or an existing RectangularPatternFeature, but this layer stores
them as id handles (`RectangularDirectionEntity`) without confirming the
kernel mapping — in particular which construction-axis id type a
`ConstructionAxis` direction entity carries.
**Needs:** differential confirmation of the direction-entity id mapping
(including the construction-axis type).
**Pin:** `rectangular_direction_entity_mapping`.

### CF-111 — rectangular-pattern direction vectors unmodelled
`directionOne`/`directionTwo` are settled Vector3D read-only values (the
positive direction), resolved from the direction entities in world space. The
default direction-two rule (round 3, called from the direction
helper, priority order: adjacent planar faces perpendicular to
direction one → cylinder/cone axes perpendicular to direction one → work
planes perpendicular to direction one → the kernel perpendicular vector;
zero-length result raises code 2; both entities parallel → direction two is
replaced by the perpendicular vector of direction one; a sketch-line sign
points away from the other entity) is compute-layer geometry resolution and is
not modelled at this layer. The state carries `Option<Vector3D>` slots the
compute layer fills; the readbacks return null until resolved.
**Needs:** differential confirmation of the resolved vectors for each
direction-entity kind, including the default-rule priorities.
**Pin:** `rectangular_direction_vectors_unmodelled`.

### CF-112 — rectangular-pattern spacing roles provisional
§24.6 is silent on the rectangular-pattern roles. `countU`
(the base `rCountUParam` field) and `countV`
(the rectangular `rCountVParam` field) are confirmed; the two spacing
parameters get the provisional roles `distanceU`/`distanceV`. §22.1 run
20261221T144608Z confirms the positions (params d3–d6 = U count, V count, U
spacing, V spacing) but not the role names.
**Needs:** oracle readback of the rectangular-pattern parameter roles.
**Pin:** `rectangular_spacing_roles_provisional`.

### CF-113 — rectangular-pattern default name key
The §23.3 default-name table has no key for the rectangular pattern family.
The model reads `FeatureRectangularPattern` (the Revolve/Split/Mirror/Path
precedent for families the table misses) and the provisional display string
`Rectangular Pattern`.
**Needs:** oracle readback of the default timeline name of a rectangular
pattern created by `add`.
**Pin:** `rectangular_default_name_key`.

### CF-114 — setDirectionTwo bool return
§4.5 `setDirectionTwo(directionTwoEntity or null, quantityTwo, distanceTwo)`
returns bool; the false path is not settled (which inputs produce false, if
any). The model stores the members and returns true.
**Needs:** differential confirmation of the bool return across input shapes.
**Pin:** `rectangular_set_direction_two_bool`.

### CF-115 — rectangular-pattern resultFeatures on direct designs
§4.5 settles `resultFeatures` as **null when parametric** (the shared
implementation returns null for every
parametric pattern). For direct modeling the sub-feature collection
is kernel output and is not modelled at
this layer, so the model reads null for direct designs too.
**Needs:** oracle readback of `resultFeatures` on a direct-modeling
rectangular pattern.
**Pin:** `rectangular_result_features_direct`.

### CF-116 — rectangular-pattern empty entity collection
§4.1's input-entity rules cover null and mixed-kind lists; an **empty** entity
collection is not covered. The model treats it as a rejected argument (code 3,
the §9.1/§4.4 precedent).
**Needs:** differential confirmation of `createInput` with an empty entity list.
**Pin:** `rectangular_empty_entity_collection`.

### CF-117 — rectangular-pattern construction-geometry validator text
§4.5 settles that construction-geometry input (`ConstructionGeometryPatternType`,
4) with more than one entity fails with code 3, and that the pattern geometry
is validated **first** (the rectangular-pattern geometry validator).
The failure text is the validator's own and is not settled here; the model
fails with code 3 and the modeled message `construction-geometry input accepts
at most one entity (§4.5)`.
**Needs:** oracle readback of the validator failure text.
**Pin:** `rectangular_construction_validator_text`.

### CF-118 — rectangular-pattern element count rule
§4.6/§22.1 settle that fresh rectangular patterns enumerate zero-based ids
along the first direction first, and that the unset-direction-two case yields
nine coincident bodies (a 3 × 3 grid); element names are `Occurrence` with
suffixes (2, 4, 7, 3, 6, 10 observed), and changing the first count keeps
existing positions/names in sequence. The model enumerates
`quantityOne × quantityTwo` zero-based ids with no name suffixes; the count
rule and the naming/ordering rules beyond the first direction are capture
items.
**Needs:** differential confirmation of the element enumeration order, names
and count rule across quantity edits.
**Pin:** `rectangular_pattern_elements_rule`.

### CF-119 — rectangular-pattern createInput null order
The §4.5 null order for `createInput`'s arguments is not settled; the model
follows the §4.4 path-pattern order precedent: `inputEntities`,
`directionOneEntity`, `quantityOne`, `distanceOne` (code 3 each), then the
`patternDistanceType` range check, then the same-kind validation.
**Needs:** differential confirmation of the `createInput` argument null order.
**Pin:** `rectangular_create_input_null_order`.

### CF-120 — move default name key
The §23.3 default-name table has no key for the move family. The model reads
`FeatureMove` (the Revolve/Split/Mirror/PathPattern/RectangularPattern
precedent for families the table misses) and the provisional display string
`Move`.
**Needs:** oracle readback of the default timeline name of a move created by
`add`.
**Pin:** `move_default_name_key`.

### CF-121 — move roles provisional
§24.6 is silent on the move families. The model allocates the parameters with
provisional role strings taken from the API member names: `XDistance`,
`YDistance`, `ZDistance` (TranslateXYZ and PointToPosition), `Distance`
(TranslateAlongEntity); Rotate reuses the existing §24.6 role
`Rotate Angle` (the header description wrongly calls the member a distance —
it is the rotation angle). FreeMove and PointToPoint carry no parameter. The
allocation order (X, Y, Z within the XYZ-style types) is also unconfirmed.
**Needs:** oracle readback of the move parameter roles and their allocation
order.
**Pin:** `move_roles_provisional`.

### CF-122 — move transform layout and tolerance
The API takes a Matrix3D for FreeMove (orthogonal: no scale, no mirror). No
matrix type exists in the workspace; the model stores the row-major entries of
a 3×4 affine matrix and checks orthogonality with unit columns, pairwise
orthogonality and det = +1 at a 1e-9 tolerance. The layout, the row/column
convention and the API's actual tolerance are capture items.
**Needs:** differential confirmation of the matrix layout and the
orthogonality tolerance.
**Pin:** `move_transform_layout`.

### CF-123 — move add returns null on direct designs
§4.2 settles that `add` returns **null** in a non-parametric design (the
helper creates the feature but returns no feature handle). The model returns
the feature view on both design kinds — the returned view carries the same
identity the API discards.
**Needs:** differential confirmation of the null return on direct designs.
**Pin:** `move_add_null_direct`.

### CF-124 — move initial moveMethodType
The request's initial `moveMethodType` is FreeMove (5, the persisted value).
The model fails `add` with code 3 when no `defineAs*` call has run (it does
not default to FreeMove).
**Needs:** differential confirmation of `add` with no `defineAs*` call.
**Pin:** `move_initial_method_type`.

### CF-125 — createInput null order
The §4.2 retired `createInput(inputEntities, transform)` null order is not
settled; the model follows the argument order: `inputEntities` (code 3), then
`transform` (code 3).
**Needs:** differential confirmation of the `createInput` argument null order.
**Pin:** `move_create_input_null_order`.

### CF-126 — createInput entity set
The non-parametric docs allow a mix of bodies and features in the retired
`createInput`; the parametric rule takes BRepBody objects only. The static
create path has no design kind, so the model uses the parametric (narrower)
rule.
**Needs:** differential confirmation of the `createInput` entity set on a
direct design.
**Pin:** `move_create_input_entity_set`.

### CF-127 — redefineAs* role re-allocation
§4.2 does not settle whether the `redefineAs*` methods re-allocate the role
parameters when they replace the move type. The model keeps the parameters
allocated at `add` (a TranslateXYZ move redefined as Rotate keeps its
`XDistance`/`YDistance`/`ZDistance` and gains no `Rotate Angle`).
**Needs:** differential confirmation of the role parameters after `redefineAs*`.
**Pin:** `move_redefine_no_reallocation`.

### CF-128 — point-to-point accepted point classes
The headers do not list the accepted point classes for point-to-point (they do
for point-to-position: SketchPoint, ConstructionPoint, BRepVertex). §22.1
settles only that BRepEdge and BRepFace failed in both slots. The model's
`MovePointEntity` follows the point-to-position set.
**Needs:** differential confirmation of the full accepted point set.
**Pin:** `move_point_to_point_point_set`.

### CF-129 — direct-design tweak-faces path unmodelled
§4.2 settles that the direct-design helper first sorts the input into faces
and features and, if there are any, runs a tweak-faces request before the
move (compute layer). The model skips the sort and the tweak entirely — the
feature record and its parameters are the same on both design kinds.
**Needs:** differential confirmation of the face-sort/tweak path on direct
designs.
**Pin:** `move_direct_tweak_faces_unmodelled`.

### CF-130 — createInput2 empty entity collection
§4.2 settles the empty-collection failure for `add` (code 3) but not for
`createInput2`. The model accepts an empty list at `createInput2` (the same
kind passes vacuously) and fails at `add`.
**Needs:** differential confirmation of `createInput2` with an empty entity
list.
**Pin:** `move_create_input2_empty`.

### CF-131 — Offset default-name key
Offset is not in the §23.3 name-key table. The model follows the Revolve
precedent: the provisional key "FeatureOffset" and the per-class running
display name "Offset1". The key is unsettled.
**Needs:** differential confirmation of the Offset default-name key and
display name.
**Pin:** `offset_default_name_key`.

### CF-132 — Offset provisional ModelParameter role name
§24.6 does not mention the offset family; §5.1 states `distance` is a
`ModelParameter` but names no role string. The model allocates the single
distance parameter with the provisional role "OffsetDistance" (`role_units`
falls back to "cm", so the parameter is a length). The role name is
unsettled.
**Needs:** differential confirmation of the Offset parameter role name.
**Pin:** `offset_parameter_roles_provisional`.

### CF-133 — Offset empty entity list at add
§5.1 states no empty-entity rule for the offset family (unlike the mirror
same-kind rule or the move empty-input failure). The model accepts an empty
entity list at `createInput` and at `add`.
**Needs:** differential confirmation of an offset with an empty entity list.
**Pin:** `offset_add_empty_entities`.

### CF-134 — Offset edit-mode operation rebuild
§5.1 settles that the creation helper rejects NewComponent (4) in edit mode
(the gated setters, §1.6) but not which operation value the rebuild passes.
The model passes the feature's stored operation, so a NewComponent feature
fails its own gated setters even after the roll.
**Needs:** differential confirmation of the gated setters on a
NewComponent offset feature.
**Pin:** `offset_edit_mode_operation_rebuild`.

### CF-135 — Patch default-name key
Patch is not in the §23.3 name-key table. The model follows the Revolve
precedent: the provisional key "FeaturePatch" and the per-class running
display name "Patch1". The key is unsettled.
**Needs:** differential confirmation of the Patch default-name key and
display name.
**Pin:** `patch_default_name_key`.

### CF-136 — Patch role-parameter allocation
§5.2 names no `ModelParameter` property for the patch family and §24.6 has
no patch row. The model allocates no role parameters on either design kind.
Whether the original allocates any parameter (even a placeholder) at patch
`add` is unsettled.
**Needs:** differential confirmation of the patch feature's parameter list
at `add`.
**Pin:** `patch_no_role_parameters`.

### CF-137 — Patch boundaryCurve readback shape
§5.2 states the read rule returns an ObjectCollection of sketch curves or
BRep edges (the resolved boundary), not the source form. The model returns
the stored source form (Profile / SketchCurve / BRepEdge / Collection /
Path). The conversion to the resolved edge collection is unsettled.
**Needs:** differential confirmation of the `boundaryCurve` getter on a
patch feature.
**Pin:** `patch_boundary_curve_readback_shape`.

### CF-138 — Patch continuity length at add
§5.2 settles the `setContinuity` input checks (lengths must agree, values in
range) but not whether `add` (or recompute) compares the array lengths
against the boundary edge count. The model accepts any lengths at `add`.
**Needs:** differential confirmation of `add` with a continuity array whose
length differs from the boundary edge count.
**Pin:** `patch_continuity_length_at_add`.

### CF-139 — Patch boundary closedness rules
§5.2 states the kernel closedness rules (an open curve/edge gets connected
curves/edges found to close the loop; a collection or Path must be closed)
but these are BRep properties the model layer cannot read. The model stores
the source and applies no closedness check.
**Needs:** differential confirmation of `add`/recompute with open and closed
boundary sources.
**Pin:** `patch_boundary_closedness_rules`.

### CF-140 — Patch setContinuity undo commit
§5.2 states the feature `setContinuity` commits the edit as one named undo
step (a failed commit is code 2). The model stores the arrays directly; the
undo-step machinery is not modelled.
**Needs:** differential confirmation of the undo-step behaviour of
`setContinuity`.
**Pin:** `patch_set_continuity_undo_commit`.

### CF-141 — Patch add without a boundary curve
§5.2 settles no rule for `add` on an input built without `createInput` (no
boundary curve). The model accepts it (the operation setter already filtered
the value; nothing else is checked).
**Needs:** differential confirmation of `add` on a boundary-less patch
input.
**Pin:** `patch_add_without_boundary_curve`.

### CF-142 — Path chained-neighbour search results
§6.1 states that single-curve inputs with `connectedChainedCurves`/
`tangentChainedCurves` (sketch curves, via the sketch connected-curve search)
and `tangentChainedCurves` (BRep edges) gather connected/tangent neighbour
entities, searching only inside the same sketch or among open edges of the
same open body. The neighbour search is a BRep property the model layer
cannot read: the model stores the input entities alone.
**Needs:** differential confirmation of the gathered chain for each option
and input kind.
**Pin:** `path_chained_neighbour_results`.

### CF-143 — Path BRepEdge option-1 closed-edge exception
§6.1 states that for a BRep edge whose curve is closed, the option is
ignored and the edge alone is used (a closed edge never fails on the
option); option 1 (`connectedChainedCurves`) otherwise fails with code 3
for a non-closed edge. The model settles the exception from the registered
curve geometry (paths.rs `record_path_entity_geometry`); for an
UNREGISTERED edge the settled handle-layer assumption is non-closed, so
option 1 fails with code 3 unconditionally there.
**Needs:** differential confirmation with a closed-edge curve and option 1.
**Pin:** `path_closed_edge_option_one`.

### CF-144 — Path BRepEdge option-3/4 free-edge precondition
§6.1 states that `openEdgesChainedCurves`/`tangentAndOpenEdgesChainedCurves`
require the edge to be a free (boundary) edge of an open BRepBody, otherwise
code 3. The model settles the precondition from the registered geometry's
free-edge flag; for an UNREGISTERED edge the settled assumption is
acceptance (the gathering is a BRep property).
**Needs:** differential confirmation with a non-free edge and options 3/4.
**Pin:** `path_free_edge_precondition`.

### CF-145 — Path collection end-to-end rule
§6.1 states that an ObjectCollection input uses exactly the given curves,
which must meet end to end. The model settles the endpoint agreement from
the registered geometry (code 3 naming the curves argument on a gap); for
UNREGISTERED entities the settled assumption is verbatim acceptance.
**Needs:** differential confirmation with a collection whose entities do not
meet end to end.
**Pin:** `path_collection_end_to_end`.

### CF-146 — Stitch default name key
§23.3 has no key for the stitch family; the model follows the Revolve
precedent with the provisional key `FeatureStitch` and the provisional
display name `Stitch`.
**Needs:** differential confirmation of the localized name of a stitch
feature created through the API.
**Pin:** `stitch_default_name_key`.

### CF-147 — Stitch tolerance role provisional
§24.6 has no row for the stitch family, but §11.1 makes the feature's
`tolerance` a `ModelParameter` and §21.2 names the persisted
stitch field `stitchingTol`. The model allocates the
tolerance parameter with the provisional role `stitchingTol` (the persisted
field name is the best evidence; the mirror internal-name precedent).
**Needs:** differential confirmation of the role string on an API-created
stitch feature.
**Pin:** `stitch_tolerance_role_provisional`.

### CF-148 — Stitch operation filter and constructor default
§11.1 documents no value filter for the `operation` argument of the stitch
family (unlike the §5.1 offset rule, where `add` rejects values outside
{3, 4}), and the input constructor default is not stated anywhere. The
model stores the raw integer everywhere and defaults the constructor to 0.
**Needs:** differential confirmation of `add` with an out-of-range operation
and of a bare-input `createInput`/`add` operation value.
**Pin:** `stitch_operation_filter_unconfirmed`.

### CF-149 — Stitch empty surface list at add
§11.1 states no empty-list rule for the stitch family (unlike the mirror
same-kind rule or the move empty-input failure). The model accepts an empty
surface list at `createInput` and at `add`.
**Needs:** differential confirmation of a stitch with an empty surface list.
**Pin:** `stitch_add_empty_surfaces`.

### CF-150 — Thicken default name key
§23.3 has no key for the thicken family; the model follows the Revolve
precedent with the provisional key `FeatureThicken` and the provisional
display name `Thicken`.
**Needs:** differential confirmation of the localized name of a thicken
feature created through the API.
**Pin:** `thicken_default_name_key`.

### CF-151 — Thicken thickness role provisional
§24.6 has no row for the thicken family, but §11.3 makes the feature's
`thickness` a `ModelParameter` and §21.2 names the persisted
thicken field `rThickness`. The model allocates the thickness
parameter with the provisional role `rThickness` (the persisted field name
is the best evidence; the mirror internal-name precedent).
**Needs:** differential confirmation of the role string on an API-created
thicken feature.
**Pin:** `thicken_thickness_role_provisional`.

### CF-152 — Thicken operation filter and constructor default
§11.3 documents no value filter for the `operation` argument of the thicken
family (unlike the §5.1 offset rule, where `add` rejects values outside
{3, 4}), and the bare-input constructor default is not stated anywhere. The
model stores the raw integer everywhere and defaults the constructor to 0.
**Needs:** differential confirmation of `add` with an out-of-range operation
and of a bare-input `createInput`/`add` operation value.
**Pin:** `thicken_operation_filter_unconfirmed`.

### CF-153 — Thicken empty face list at add
§11.3 states no empty-list rule for the thicken family. The model accepts an
empty face list at `createInput` and at `add`.
**Needs:** differential confirmation of a thicken with an empty face list.
**Pin:** `thicken_add_empty_faces`.

### CF-154 — ThickenFeatureInput targetBaseFeature member gap
The §21.1c member listing for `ThickenFeatureInput` names
no `targetBaseFeature` member, but §11.3 and the §21.1
property table list the property RW. The model stores the field.
**Needs:** differential confirmation that the input exposes a readable
`targetBaseFeature`.
**Pin:** `thicken_input_target_base_feature_gap`.

### CF-155 — Thicken symmetric thickness persisted doubling
§22.1 observed that a symmetric thickening on a radius-1 disk stored
thickness 0.5 for an input of 0.25 — the persisted `rThickness` appears to
carry the total span. The model stores the input value verbatim in the state
and allocates the ModelParameter without computing.
**Needs:** differential confirmation of the ModelParameter value read-back
for a symmetric thicken.
**Pin:** `thicken_symmetric_thickness_doubling`.

### CF-156 — SurfaceDeleteFace default name key
The §23.3 table covers only classes A–L and has no surface delete face row.
The model follows the Revolve precedent with the provisional key
`FeatureSurfaceDeleteFace` and the provisional display name
`Surface Delete Face`.
**Needs:** differential confirmation of the localized name of a surface
delete face feature created through the API.
**Pin:** `surface_delete_face_default_name_key`.

### CF-157 — SurfaceDeleteFace deletedFaces setter runs no roll-back gate
The §11.2 header says `deletedFaces` "needs rollTo", but §21.1d does not
list the surface delete face class, and its preamble settles the
consequence: a member of the area that is not listed runs no roll-back
check at the API layer, whatever its header says. The model's setter
therefore stores without the gate (and a direct feature carries no state,
so the setter is a no-op that still succeeds).
**Needs:** differential confirmation that setting `deletedFaces` on a
non-rolled-back feature succeeds without a roll-back error.
**Pin:** `surface_delete_face_setter_runs_no_rollback_gate`.

### CF-158 — SurfaceDeleteFace empty face list at add
§11.2 states no empty-list rule for the family. The model accepts an empty
face list at `add`.
**Needs:** differential confirmation of a surface delete face with an empty
face list.
**Pin:** `surface_delete_face_add_empty_faces`.

### CF-159 — Paste timeline name source
§23.3 settles the copy/paste key as `FeatureCopyPasteBodies` (U-NM1: the
paste-bodies constructor reads it) and the alternate `FeatureCopyPaste`
belongs to the paste-instance class; the crate models one feature per paste
family and uses the settled `*Bodies` keys. Which of the two modeling
classes actually names the API feature's timeline node is not settled by
the map. The model names the feature from the `*Bodies` class (provisional
display strings under CF-10).
**Needs:** differential confirmation of the timeline name of a pasted or
cut feature, and which modeling class owns it.
**Pin:** `paste_timeline_name_source`.

### CF-160 — Empty source-body list at paste add
§19 states no empty-list rule for either paste family. The model accepts an
empty source list at `add`.
**Needs:** differential confirmation of a paste/cut feature created with an
empty source list.
**Pin:** `paste_add_empty_source_bodies`.

### CF-161 — DeleteFace empty face list at add
§20 states no empty-list rule for the family. The model accepts an empty
face list at `add` (the surface delete face precedent, CF-158).
**Needs:** differential confirmation of a delete face feature with an empty
face list.
**Pin:** `delete_face_add_empty_faces`.

### CF-162 — DeleteFace heal-failure contracts unmodelled at the API layer
§20 states that `add` returns null when healing fails and that setting
`deletedFaces` can fail if the result cannot be healed (health key
`DELETE_FACES_FAILED_TO_FILL_GAP`, §24.5). Healing is geometry: the
API-layer model always succeeds at `add` and at the setter whenever the
roll-back gate passes. Whether a failed setter keeps the old face set is
also unsettled.
**Needs:** differential confirmation of the failed-heal `add` and setter
contracts, and of the stored face set after a failed setter.
**Pin:** `delete_face_heal_failure_unmodelled`.

### CF-163 — Paste sourceBody gate asymmetry
§1.6's gated-getter list includes `CutPasteBody.sourceBody` (its own
message) but not `CopyPasteBody.sourceBody`, and §24.7 agrees: only
`CutPasteBody.sourceBody when the feature is not rolled back` is listed.
The model therefore gates the cut readback and leaves the copy readback
ungated. §19's [RB] mark on `sourceBody` is a doc artifact; the
failure-site lists take precedence.
**Needs:** differential confirmation that the copy read succeeds while the
feature is not rolled back and the cut read fails with code 3.
**Pin:** `paste_source_body_gate_asymmetry`.

### CF-164 — Design identity: flat scope model
§18 `DeriveFeatures.createInput(sourceDesign: Design)` needs a design
identity to compare the source against (a design cannot derive from
itself). The crate has no `Design` type and no Design -> RootComponent
-> Component hierarchy; the model gives each component one design
identity (`Component::design_id`, process-wide allocator starting at 1)
and compares against it (flat scope model).
**Needs:** differential confirmation of the same-design rejection and of
the design identity scope (a component deriving from a design that owns
another component).
**Pin:** `derive_design_identity_flat_scope`.

### CF-165 — DeriveEntity raw representation
§18 lists the entity kinds a derive can include or exclude (BRepBody,
MeshBody, Sketch, ConstructionPlane, Occurrence, Component, FlatPattern,
Canvas, "and so on") but does not settle the raw `Base[]` representation.
The model carries the four kinds with crate id types (BRepBody,
ConstructionPlane, Occurrence, Component) as their ids and the rest as
raw `u64` handles, with `Other(u64)` for the open set.
**Needs:** differential confirmation of the raw representation and of
the full kind list.
**Pin:** `derive_entity_raw_representation`.

### CF-166 — breakLink aftermath
§18/D-B4: `breakLink()` severs the source link; the derived content
becomes base features that appear in the timeline. The model records the
severed link (`DeriveState::link_broken`) and materializes the conversion
as one base feature per included source entity (`sourceEntities` minus
`excludedEntities`); the source design and the entity lists stay stored.
How many base features the original materializes, where the nodes land
and whether downstream references survive are unsettled (U-DV2) — the
original handles content kinds separately and a fixed one-node-per-body
rule is unsupported (D-B4). The dissolve request itself is compute-layer; its request failure
carries the status text (§24.7, code 3).
**Needs:** differential confirmation of the base-feature count, node
placement and downstream-reference survival after `breakLink`.
**Pin:** `derive_break_link_aftermath`.

### CF-167 — documentReference unmodelled
§18: `documentReference -> core::DocumentReference` persists (§1.9); the
link storage lineage id/version/config row is compute/attachment layer
per D-A1/D-B5; §24.7 lists the failure site "the document reference cannot
be found". The model stores no document reference at the state layer.
The two entity mapping calls (`getSourceEntity`, `getDerivedEntity`) are
modelled per D-B1: the derive's compute records the source-to-derived id
maps (forward and reverse) and the two
calls resolve through them, failing with null on an unmapped entity
(`record_derive_id_map` is the model's compute-layer stand-in; the crate
has no derive compute layer yet).
**Needs:** differential confirmation of the document reference storage.
**Pin:** `derive_document_reference_unmodelled`.

### CF-168 — Empty source list at add
§18 states no empty-list rule for the family (§24.7 lists only the null
input at `add`). The model accepts an empty source list at `add`.
**Needs:** differential confirmation of a derive with an empty source
list.
**Pin:** `derive_add_empty_source_entities`.

### CF-169 — Timeline name at creation
§18: the `Derive` class name key is `ExternalDeriveFeatureName_Short`
(feature.rs: the name comes from the add-in or the source design). The
`sourceAsset` label (source name + version) and the stored name are
unsettled as to which lands on the timeline node (trace the callers of
`sourceAsset`). The model names the feature from the class
default (§23.3 house pattern): "Derive1".
**Needs:** differential confirmation of the timeline name at creation.
**Pin:** `derive_timeline_name`.

### CF-170 — Null excludedEntities follows the general rule
§24.7's input row lists only the null `sourceEntities` as a failure site;
the null `excludedEntities` follows the general null-object rule (the
model rejects it with code 3).
**Needs:** differential confirmation of the null `excludedEntities`
rejection.
**Pin:** `derive_input_null_excluded_entities`.

### CF-171 — Load-failure getter throws are compute-layer
§24.7 lists "the source document cannot be loaded" as a feature-getter
failure site (`sourceDesign`, `sourceEntities`, `excludedEntities`). The
load condition is compute-layer; the state layer returns the stored
value unconditionally (ungated readers, §1.6).
**Needs:** differential confirmation of the load-failure sites.
**Pin:** `derive_load_failure_getters`.

### CF-172 — setSourceEntities bool semantics
§18: `setSourceEntities(entities, excludedEntities) -> bool` replaces
both lists together. The model returns true whenever the roll-back gate
passes; what makes the original return false is unsettled.
**Needs:** differential confirmation of the false-return condition.
**Pin:** `derive_set_source_entities_bool`.

### CF-173 — Base feature owned items are opaque handles
§16: the base feature owns construction planes, construction axes,
construction points, sketches and mesh bodies. This layer models none of
those entity types as base-feature-owned handles (the crate has no
Sketch/MeshBody types; `ConstructionAxisId`/`ConstructionPointId` have no
public constructors), so the owned-item arrays are opaque `u64` handles
(the `DeriveEntity` opaque-payload precedent, CF-165).
**Needs:** differential confirmation of the owned-item handle types and
their public constructors.
**Pin:** `base_owned_items_opaque_handles`.

### CF-174 — finishEdit/updateBody body copies are compute-layer
§16: `finishEdit` makes a parametric copy of each source body (the
"result bodies", position-correspondent to the sources; `bodies` returns
the sources while editing and the results otherwise), and
`updateBody(sourceBody, newBody)` copies `newBody`'s geometry into an
existing source body. Both are compute/geometry operations (per D-A1/D-B5
the compute layer owns geometry); the state layer stores the source-body
list and the edit mode only.
**Needs:** differential confirmation of the result-body copy semantics
and the `bodies` switching rule.
**Pin:** `base_body_copies_compute_layer`.

### CF-175 — Form T-Spline members are the T-Spline map's scope
§17: `FormFeature.tSplineBodies` returns the `TSplineBodies` collection
("see the T-Spline map") and PREVIEW `tSplineManager` gives the T-Spline
manipulation API. Both are the T-Spline map's scope
(tspline-mesh-volume.md; the `cw-tspline` crate models the collection with
`BodiesOwner::FormFeature` support), not this state layer's. The model
stores the form edit mode only; the bridge (a cw-features → cw-tspline
dependency, the feature-owned collection) is a later integration step.
**Needs:** differential confirmation of the bridge shape (who owns the
`TSplineBodies` collection and how the view hands it out).
**Pin:** `form_tspline_members_unmodelled`.

### CF-176 — finishEdit not-in-edit failure text
§17 finding B settles the behaviour (on a new form outside edit mode, both
finish attempts fail with code 3; §24.7: "finishEdit when no form is in
edit") but not the status text. The model reports
`RequestFailed("no form in edit mode")`; the exact status text is the
capture item.
**Needs:** differential confirmation of the failure text.
**Pin:** `form_finish_edit_outside_edit_mode`.

### CF-177 — iconFolder setter null semantics
§22.2's `iconFolder` get/set row documents no behaviour and §24.7 lists no
failure site for the setter, while `create` requires a non-empty folder on a
new registration (finding B). The model stores `Option<String>` and treats a
null setter value as clearing the stored folder; an empty setter value stores
as given. **Needs:** differential confirmation of the null/empty setter
behaviour.
**Pin:** `custom_definition_icon_folder_setter_null_unsettled`.

### CF-178 — editCommandId representation
§22.2 documents `editCommandId` only as the add-in command id run when the
user edits the feature: no default, no setter failure mode (§24.7 lists
none), and the original's signature returns a string. The model stores the
unset state as `None` internally and reports it as the empty string; the
setter accepts a null value and stores the unset state. **Needs:**
differential confirmation of the unset representation and the setter's null
semantics.
**Pin:** `custom_definition_edit_command_id_unsettled`.

### CF-179 — setStartAndEndFeatures with a mixed start/end pair
§22.4/§22.5 document both-null (the empty custom feature; null/null moves
every item out of the group) and both-non-null (the start-through-end
range), and §24.7 lists only the "start not before the end" site. A
start-only or end-only pair is not described. The model rejects a mixed pair
with code 3 (`InvalidArgument("startFeature")`) on both the input setter and
the feature setter. **Needs:** differential confirmation of the start-only /
end-only behaviour.
**Pin:** `custom_set_start_and_end_mixed_null_unsettled`.

### CF-180 — instance-name counter scope
§22.2: each new instance is named `defaultName` plus a running number
(`Gear1`, `Gear2`, ... for a default name of `Gear`). The model keys the
counter by definition id — each definition counts its own instances, a rename
mid-series continues the counter, and two definitions sharing a default name
get independent counters (`unique_name` dedupes a collision). Open questions:
whether a rename across series resets or continues the counter, and whether
two definitions sharing a default name share or separate the series.
**Needs:** differential confirmation of the counter scope on rename and on a
shared default name.
**Pin:** `custom_instance_name_counter_scope`.

### CF-181 — duplicate id on the dependency collection's add
§22.6 documents `add(id, entity) -> CustomFeatureDependency` with the id
unique among the feature's dependencies (§22.4); the header documents the
assert-on-failure shape — an exception in Python instead of a null return.
§24.7's custom row lists no duplicate-id site for the collection's add. The
input side records duplicates as `Ok(false)`; the collection's add has a
non-null return and cannot signal false, so the model rejects the duplicate
with code 3 (`InvalidArgument("id")`) and leaves the collection unchanged.
**Needs:** differential confirmation of the duplicate-id behaviour on the
dependency collection's add.
**Pin:** `custom_dependency_add_duplicate_id`.

### CF-182 — request-failure sites on the dependency and parameter surfaces
§24.7 lists request-failure (status text) sites for the custom row's members
(including `isVisible`), and §22.6 states a dependency change affects the
timeline node's behavior. The status values are compute-layer scope and are
not modelled: the state-layer mutators (`setEntity`, `deleteMe`,
`isVisible` setter, `deleteAll`) report success — they fail only at the
listed null sites — and the recompute effect is the `recompute_pending`
flag.
**Needs:** differential confirmation of the request-failure texts and of the
timeline-node effect.
**Pin:** `custom_surface_request_failures_unmodelled`.

### CF-183 — ModelParameter inheritance deferred on CustomFeatureParameter
§22.7 derives `CustomFeatureParameter` from **ModelParameter** with every
ModelParameter member, and §22.4 states the add creates a ModelParameter the
custom feature owns. The crate's parameter registry needs a static role (§24.6
lists no Custom row) and a role-fixed unit string cannot carry the parameter's
own unit type; the registry also has no visibility flag. The model stores the
spec on the feature state and the view carries the members §22.7 adds — `id`,
`isVisible` (default true) and `parentCustomFeature`; the recorded label,
value and units read through the stored spec. The owned ModelParameter
allocation, its name/expression/comment members and the `isVisible=false`
hiding from `ModelParameters` are not modelled.
**Needs:** differential confirmation of the owned parameter's identity,
naming and visibility hiding.
**Pin:** `custom_parameter_model_parameter_inheritance_deferred`.

### CF-184 — Trim default-name key is provisional
§17.1 documents no default-name key for the trim family. The model follows
the Revolve precedent: key `FeatureTrim`, display name "Trim". The
instantiated timeline names carry the per-class running number ("Trim1",
"Trim2", ...). Open question: the real key may differ (a surface-specific
key, or no registered key at all).
**Needs:** differential confirmation of the trim family's default-name key.
**Pin:** `trim_default_name_key_provisional`.

### CF-185 — Trim candidate-cell geometry is a placeholder
§17.1/§21.2: the trim candidate cells are computed from the trim tool when
the transaction opens (`createInput`); the cell computation routine
and the compute layer's trim-sheet request (§21.2) own
the real geometry. At this layer the cells are a placeholder — the tool
yields one cell bounded by that tool, unselected (§22.1: cells start
unselected). The CF-59 boundary-fill shape applies.
**Needs:** differential confirmation of the cell geometry generation.
**Pin:** `trim_candidate_cell_placeholder`.

### CF-186 — Trim applyCellChanges nothing-pending commits and returns true
§21.1d lists `applyCellChanges` as gated; §24.7 is silent on
the nothing-pending case. The boundary-fill analog is a settled throw
(A-L CF-61), but no trim counterpart is documented; the model commits and
returns true when nothing is pending.
**Needs:** differential confirmation of the applyCellChanges
nothing-pending behavior.
**Pin:** `trim_apply_cell_changes_nothing_pending`.

### CF-187 — Trim cancel/transaction aftermath
§17.1: `cancel()` discards the open transaction and its provisional cells;
the model's cancel returns true even without a live transaction (§22.1:
two successive cancels return true) and the cell readback reports zero
cells afterwards. Open questions: whether the input stays usable after a
cancel (the transaction is aborted, not committed) and what the cell
readback reports on a cancelled input.
**Needs:** differential confirmation of the cancel aftermath.
**Pin:** `trim_cancel_transaction_aftermath`.

### CF-188 — Unstitch chain expansion is plain adjacency
§17.2: with `isChainSelection` true, the selected faces expand to their
chains. The expansion is a kernel property (plain edge adjacency); the
model stores the faces as given and leaves the expansion to the compute
layer.
**Needs:** differential confirmation of the chain expansion rule.
**Pin:** `unstitch_chain_expansion_plain_adjacency`.

### CF-189 — Untrim default-name key is provisional
§17.3 documents no default-name key for the untrim family. The model
follows the Revolve precedent: key `FeatureUntrim`, display name "Untrim".
The instantiated timeline names carry the per-class running number
("Untrim1", ...). Open question: the real key may differ.
**Needs:** differential confirmation of the untrim family's default-name
key.
**Pin:** `untrim_default_name_key_provisional`.

### CF-190 — Untrim extensionDistance ModelParameter unmodelled
§17.3: the feature-side `extensionDistance` is a
ModelParameter; §17.3 states it is null when only internal loops were
removed — a compute outcome. §24.6 is silent (no untrim row), so no role
is settled and the ModelParameter is not modelled; the state stores the
value the input carried at creation for the compute layer. Open questions:
the parameter's identity/name and the null-when-internal-only rule.
**Needs:** differential confirmation of the extensionDistance parameter.
**Pin:** `untrim_extension_distance_model_parameter_unmodelled`.

### CF-191 — Untrim targetBaseFeature member gap
Untrim **is** in the line-138 target-base-feature check family list (§1.4)
and the creation helper calls the check first, but the §21.1c
member listing and §17.3 list no `targetBaseFeature` property. The model
stores the field with **no public accessor**; the check is not modelled at
`add` (the stitch store-only precedent, CF-20). Open question: whether the
property exists under another name or the member listing is incomplete.
**Needs:** differential confirmation of the targetBaseFeature surface.
**Pin:** `untrim_target_base_feature_member_gap`.

### CF-192 — Untrim surface constraints are kernel properties
§17.3: faces and loops must belong to surface bodies (`isSolid == false`);
a loop is removable only if it is a free boundary; the extension applies
to All or External for face input, and for loop input outer-alone and
mixed use it while inner-alone ignores it geometrically but retained the
supplied parameter in the measured case. These are kernel properties — the
model stores the inputs as given.
**Needs:** differential confirmation of the constraint enforcement sites.
**Pin:** `untrim_surface_constraints_kernel`.

### CF-193 — Untrim faces-to-loops reduction at creation
§21.2: the persisted untrim feature stores `edgeDataRefs` —
"loops are stored as edge references, so face-based inputs are reduced to
their loop edges at creation". The model keeps the definition as given
(faces) and leaves the reduction to the compute layer.
**Needs:** differential confirmation of the reduction timing and shape.
**Pin:** `untrim_faces_to_loops_reduction_at_creation`.

### CF-194 — Unstitch default-name key is provisional
§17.2 documents no default-name key for the unstitch family. The model
follows the Revolve precedent: key `FeatureUnstitch`, display name
"Unstitch". The instantiated timeline names carry the per-class running
number ("Unstitch1", ...). Open question: the real key may differ.
**Needs:** differential confirmation of the unstitch family's
default-name key.
**Pin:** `unstitch_default_name_key_provisional`.

### CF-195 — Web default-name key is provisional
§20 documents no default-name key for the web family. The model follows
the Revolve precedent: key `FeatureWeb`, display name "Web". The
instantiated timeline names carry the per-class running number
("Web1", ...). Open question: the real key may differ.
**Needs:** differential confirmation of the web family's default-name
key.
**Pin:** `web_default_name_key_provisional`.

### CF-196 — Web roles are provisional
§24.6 has no Web row. The persisted web feature derives from
the rib feature, whose §21.3 fields include `rThickness`, `rDepth`,
`rDraftAngle` and `rFilletRadius`; the model allocates four role
parameters in that order, following the thicken `rThickness`/CF-151
precedent. Open question: the real role names, the allocation order and
the conditional roles (a ToNext extent may skip `rDepth`).
**Needs:** differential confirmation of the web family's parameter roles.
**Pin:** `web_parameter_roles_provisional`.

### CF-197 — Web curve chain grouping is a kernel property
§20: consecutive curves that meet end to end form one chain and each
chain produces its own web. The model stores the curve array as given
(the unstitch CF-188 precedent); the grouping is left to the kernel.
Open question: the exact chain-detection rule and whether a single web
feature carries all chains or one feature per chain.
**Needs:** differential confirmation of the chain grouping.
**Pin:** `web_chain_grouping_kernel_property`.

### CF-198 — WebFeatureInput targetBaseFeature member gap
The §21.2 `WebFeatureInput` member listing has a gap exactly where
`targetBaseFeature` belongs (as on RibFeatureInput): the property is not
a listed member in either family, so the model stores it as a plain field
(the CF-191 precedent). The target-base-feature check
step (line 138; Web is in that family list) is not modelled at `add`
(the CF-20 store-only precedent). Open question: whether the property
exists under another name or the member listing is incomplete.
**Needs:** differential confirmation of the targetBaseFeature surface.
**Pin:** `web_target_base_feature_member_gap`.

### CF-199 — Web draft/fillet zero-to-null getters
§22.1 line 2130: the draft-angle and fillet-radius getters test the
stored numeric value on every read; a missing value or |value| < 1e-8
(essentially zero) returns null; a nonzero value without a
usable wrapper raises code 2. The model treats the §21.1a constructor's
"0" as unset and reuses the `circular_pattern::essentially_zero`
threshold (exactly 1e-8 is not zero); the code-2 wrapper path is
unreachable in the model (an expression value reads back as its stored
value). Open question: the wrapper condition and whether the backing
parameter survives a zeroed value.
**Needs:** differential confirmation of the zero-to-null getters.
**Pin:** `web_draft_fillet_zero_to_null`.

### CF-200 — Web null rejections and extent-method returns are modelled readings
The §25 matrix lists `setDistanceExtent`/`setToNextExtent` as methods
without documenting their argument null behavior or return type. The
model rejects a null `targetBody` (createInput) and a null distance
(setDistanceExtent) with code 3 (§24.7 general rule) and returns
`Result<(), FeatureError>` from both extent methods. Open question: the
real return type and whether the null rejection exists.
**Needs:** differential confirmation of the extent-method shapes.
**Pin:** `web_null_rejections_and_extent_returns`.

### CF-201 — Volumetric default-name keys are provisional
§23.3 has no rows for the three volumetric families. The model follows
the Revolve precedent: keys `FeatureVolumetricModel`,
`FeatureVolumetricCustom` and `FeatureVolumetricModelToMesh`; display
names "Volumetric Model", "Volumetric Custom" and "Volumetric Model To
Mesh". The instantiated timeline names carry the per-class running
number ("Volumetric Model1", ...). Open question: the real keys may
differ.
**Needs:** differential confirmation of the volumetric families'
default-name keys.
**Pin:** `volumetric_default_name_keys_provisional`.

### CF-202 — To-mesh roles are provisional
§24.6 has no volumetric row. The persisted to-mesh feature
(§21.4, line 2017) carries the fields `paramElementSize` and
`paramSmallMeshThreshold`; the model allocates two role parameters in
that source order and `initial_parameter_roles` has no volumetric arm.
`paramResolution` is not allocated: it is not an API `ModelParameter`
(§19.3 lists only `elementSize` and `smallShellThreshold`). Open
question: the real role names and the allocation order.
**Needs:** differential confirmation of the to-mesh parameter roles.
**Pin:** `volumetric_to_mesh_roles_provisional`.

### CF-203 — The internal volumetric component/asset checks are not modelled
§19 records that the boundary body and the volumetric model must lie in
the same parent component as the collection (code 3 for the model
feature, code 2 for the to-mesh feature, line 1495) and that a custom
feature's boundary body must already have a volumetric model. The
same-component condition is resolved through the process-wide owner
registry (finding 4: `record_boundary_body` / `record_volumetric_model`;
the crate id types carry no component qualification): unregistered or
foreign handles fail with the settled codes, and the custom model-graph
check (code 2) scans the component's model states. What stays unmodelled
is the internal component/asset check (code 2): the registry is the
stand-in, so a handle registered to the component is accepted without any
check that it corresponds to a real asset. The pin uses a topology-backed
fixture (a computed prism): the prism's real body and a phantom body id that
names nothing in the same topology are both accepted, and so are a real
volumetric-model handle and a phantom model handle on the to-mesh side.
**Needs:** differential confirmation of the internal component/asset checks
(whether the phantom forms fail with code 2).
**Pin:** `volumetric_same_component_checks_unmodelled`.

### CF-204 — To-mesh computed element size and resolution reconstruction are not modelled
§19.3: the creation helper computes the resolution from the refinement
preset (High=256, Medium=128, Low=64; Custom takes 1024 or the clamped
`sideResolutionForElementSize`) and requires the computed element size
to be > 0 (code 2); the refinement getter reconstructs the type from
the computed size (64→Low, 128→Medium, 256→High, else Custom). The
computation needs the model's bounding box (the volume bounds) and
the mesh worker, which the volume layer owns: the model records the
presets but does not compute the size, and the getter reads back the
stored type.
**Needs:** differential confirmation of the computed-size paths (the
compute wiring, item 9).
**Pin:** `volumetric_computed_element_size_unmodelled`.

### CF-205 — meshBody and the volumetricModel handle are unset until the compute wiring
§19.3's `meshBody` is the feature's output, produced by
the to-mesh worker at compute time; the §19.1/§19.2
`volumetricModel` is `adsk::volume::VolumetricModel` (typed
`core::Base` in the headers), created at compute time. The model returns
null for both readbacks until the compute wiring (item 9) supplies the
handle; a mesh body is carried as a raw `u64` where a handle is needed
(the derive CF-165 precedent).
**Needs:** differential confirmation of the compute outputs.
**Pin:** `volumetric_compute_outputs_pending`.

### CF-206 — The custom collection's itemByName takes an internal name
§19.2 (line 1521): `VolumetricCustomFeatures.itemByName` matches the
feature's *internal* name, not the timeline name. The model matches the
stored timeline name like every other collection — an active regression
in the lib tests. What stays open is the internal-name FORM: whether the
API accepts the internal name where the timeline name does not match.
**Needs:** differential confirmation of the internal-name form.
**Pin:** `volumetric_custom_item_by_name_internal`.

### CF-207 — Raw volumetric parameter edits bypass the Component-level gate
§19.3 and line 157: changing the `elementSize` or `smallShellThreshold`
expression needs the roll-back marker just before the feature (the §1.6
exception). `Component::set_parameter_expression` now applies that gate
to the two to-mesh roles (an active regression). The raw
`ModelParameter::set_expression` path stays ungated — whether the reference
gated edit corresponds to the raw path or the Component-level path is
unresolved.
**Needs:** differential confirmation of which edit path the reference gate sits on.
**Pin:** `volumetric_gated_parameter_edits_unmodelled`.

### CF-208 — Volumetric null-rejection codes are modelled readings
§19 lists no code for the input-side null rejections: the model rejects
a null `volumetricModel` (the to-mesh `createInput` and the custom and
to-mesh input setters) and a null `boundaryBody` (the model and custom
input setters) with code 2 (the §19 `volumetricModel` convention; the
`boundaryBody` setter is confirmed), and a null
`entity` (the custom `createInput`) with code 3. The
creation-time threshold re-check failure (outside the closed range
[0, 1] when isSmallShellsRemoved is true) is modelled with code 3 (a
user-supplied value, matching the setter rejections); the expression
path cannot be evaluated at this layer, so only reals are checked.
**Needs:** differential confirmation of the null-rejection and
re-check codes.
**Pin:** `volumetric_null_rejection_codes`.

### CF-209 — Direct-edit default-name keys are provisional
§23.3 has no rows for OffsetFacesFeature, ReplaceFaceFeature,
ReverseNormalFeature or RemoveFeature (and MergeFaces has no feature
object at all, §3.1). The model follows the Revolve precedent:
`FeatureOffsetFaces`, `FeatureReplaceFace`, `FeatureReverseNormal`,
`FeatureRemove`, with display strings "Offset Faces", "Replace Face",
"Reverse Normal", "Remove".
**Needs:** differential confirmation of the four name keys and display
strings.
**Pin:** `direct_edit_default_name_keys_provisional`.

### CF-210 — OffsetFaces add returns null on direct designs
§1.2 line 101: in direct designs Move, Scale and OffsetFaces return
**null** even when they succeed. The model returns the feature view (the
`move_add_null_direct` precedent); the API layer discards it there. The
direct feature has no state (§6.3), so its readbacks are null; the
distance role parameter exists on both design kinds (the shared add body
allocates it).
**Needs:** differential confirmation of the direct-design return
contract for the three families.
**Pin:** `offset_faces_add_null_direct`.

### CF-211 — MergeFaces body-ownership probe is not modelled
§3.1: the creation helper admits the merge in the direct-modeling
environment — a direct design, or on a body owned by a base feature
(in `startEdit`/`finishEdit`); §22.1 line 2026 confirms the edit-mode
eligibility. The body-ownership probe behind the edit-mode branch is not
modelled: any editing base feature admits the merge.
**Needs:** differential confirmation of the ownership probe.
**Pin:** `merge_faces_base_feature_body_ownership_unmodelled`.

### CF-212 — ReverseNormal solid-body rejection is not modelled
§3.4 RESOLVED: any collection item that is not a BRepBody
or is a solid body fails `add` with code 3 ("only surface bodies are
allowed") before creation, and nothing is silently skipped. The item-type
half is enforced by the collection's element type; the body-kind half is
not modelled at this layer — bodies carry no geometry here.
**Needs:** differential confirmation of the solid-body rejection.
**Pin:** `reverse_normal_solid_body_rejection_unmodelled`.

### CF-213 — Remove type filter runs below the API layer
§3.5 RESOLVED: `itemToRemove` is exactly one solid or
surface body or one component occurrence; a null item fails with code 3,
and a direct-modeling design always fails with code 3. The type filter
for non-body, non-occurrence items runs below the API layer, so the model enforces the two allowed kinds with the
item type and leaves the filter an oracle test.
**Needs:** differential confirmation of the sub-API type filter.
**Pin:** `remove_type_filter_oracle`.

### CF-214 — Direct-edit null-rejection codes are modelled readings
§24.6/§24.7 have no rows for the five §3 families. The documented
rejections (§3.1 null face array, §3.4 null collection, §3.5 null item —
code 3 each) are settled; the undocumented ones are modelled readings:
null `inputFaces`/`faces`/`distance`/`sourceFaces`/`targetFaces` lists
and values reject with code 3 (the §24.7 general rule), in argument order
for the raw factories. The MergeFaces environment failure is code 2 with
the generic internal-validation description (§3.1); the
Remove direct-design failure is code 3 (`RequestFailed`).
**Needs:** differential confirmation of the null-rejection codes.
**Pin:** `direct_edit_null_rejection_codes`.

### CF-215 — Draft/Emboss/Extend compute gap
The three families have settled compute entry points (§24.2) but no compute
seam at this layer: draft tapers the selected faces about the draft plane and
reblends them, emboss wraps the profile onto the target faces and then
thickens it, and extend extends the sheet at the selected edges (with general,
perpendicular and ruled variants). Creation records handle-only state (face/edge/profile
handles; cw-features has no geometry registry — only the extrude `profiles`
vector is resolved geometry), so no simplification preserves the settled
observables and the dispatch permits registering the compute gap (the CF-76
precedent). cw-nurbs (`NurbsSurface::create`, the ruled-surface route) is a
workspace dependency reserved for when the compute layer lands. Finding 13:
the settled dispatch refusal — the extrude-only compute accessor failing the
three families with code 2 — is an active regression
(`compute_extrude_rejects_draft_emboss_extend_code_2` in the extrude lib
tests, with a valid-extrude contrast). The pin records the unresolved
observation on a topology-backed fixture: the three features select real
faces and edges of a computed prism (a profile id carries the emboss
profile), none of them produces a compute result, and the prism's settled
volume and face grouping read back unchanged — no taper, emboss or
extension reaches the geometry.
**Needs:** oracle face/body reads for draft, emboss and extend recomputes.
**Pin:** `draft_emboss_extend_have_no_compute`.

### CF-216 — Mirror/Move/PathPattern compute gap
The transform request values are settled and modelled (MirrorPlane/MirrorEntity
with the same-kind rule; the six `MoveFeatureDefinition` variants plus the
`MoveTransform` matrix; PathPattern's startPoint/flip/symmetric/orientation
flags and the §4.4 endpoint rule). What the kernel applies them to — the
entity geometry — is handle-only: the transform kernels are the move-faces and
local-ops move operations and the pattern wrappers. PathPattern recompute
reads the stored reference point first (for birthdays through 133 it is
retained) and from 134 replaces the
point by the path evaluation (§22.1) — path evaluation needs the resolved
Path geometry the handle layer does not carry, and the per-instance
translations are geometry-dependent. No simplification preserves the settled
observables; the dispatch permits registering the compute gap.
**Needs:** oracle instance positions for mirror, move and path-pattern
recomputes.
**Pin:** `mirror_move_path_pattern_have_no_compute`.

### CF-217 — Rectangular-pattern element positions compute gap
The per-instance spacing formula is settled and already wired:
`RectangularPatternFeature::instance_spacing` (extent type =
distance/(count − 1), spacing type = distance, 0 whenever count < 2; M-Z
§4.5), and the direction-two defaults are settled and modelled (unset
`quantityTwo` receives the helper's initial count 3, unset `distanceTwo`
receives distance 0 — the three coincident rows of §22.1). The gap is the
element positions: the direction vectors must be resolved from the direction
entities (linear edge, construction axis, sketch line or an existing
RectangularPatternFeature — all handles) and instance position = entity origin
+ i·spacing·direction needs resolved geometry. The kernel entry points are the
pattern wrappers and the pattern-bodies/pattern-faces operations. The state layer is handle-only (the CF-76 argument applies), so
the positions are registered as the compute gap.
**Needs:** oracle instance positions for a rectangular-pattern recompute.
**Pin:** `rectangular_pattern_positions_have_no_compute`.

### CF-218 — Stitch/Thicken/Offset/Patch/SurfaceDeleteFace compute gap
The five surface-utility families have settled kernel entry points but no
compute seam at this layer: stitch → the stitch operation (the expected kernel
behind Stitch, §11.1); thicken → the thicken operation (set_both =
symmetric); offset → the offset operation (the OffsetFaces use is inferred,
§11.4) with the surface and surface-body offset wrappers; patch → the
n-sided patch operation (boundaries, constraints, continuity tolerances,
weights, fit type); surface delete face →
delete faces without healing (§24.2, the surface variant of the delete-face
compute util). All five record handle-only state (body/face/edge/sketch-curve
handles; the patch boundary curve is a handle), cw-features has no geometry
registry, so no simplification preserves the settled observables and the
dispatch permits registering the compute gap.
**Needs:** oracle surface reads for stitch, thicken, offset, patch and
surface-delete-face recomputes.
**Pin:** `surface_utilities_have_no_compute`.

### CF-219 — DeleteFace compute gap
Delete face has a settled compute entry point (§24.2: delete faces with
healing versus without healing for the surface delete) and the healing
kernel is the remove-and-repair operation (M-Z kernel table). The crate records face
handles only (`add_delete_face` takes a plain `Vec<FaceId>`, no argument
checks); the healing output — gap fill and topology repair — needs resolved
geometry the handle-only state cannot supply. No simplification preserves the
settled observables; the dispatch permits registering the compute gap (the
CF-47/CF-76 precedent).
**Needs:** oracle body reads for a delete-face recompute.
**Pin:** `delete_face_have_no_compute`.

### CF-220 — Unstitch/Untrim compute gap
Untrim has the settled request and kernel entry points the dispatch names:
the parametric and direct untrim requests and the patch-hole operation for
the surface untrim; the loops are stored
as edge references, so face-based inputs are reduced to their loop edges at
creation (M-Z compute table). Unstitch is the stitch inverse
and belongs to the same patch-holes/remove-and-repair kernel family. Both families record
handle-only state (face/body/edge handles) and cw-features has no geometry
registry, so no simplification preserves the settled observables and the
dispatch permits registering the compute gap.
**Needs:** oracle surface reads for unstitch and untrim recomputes.
**Pin:** `unstitch_untrim_have_no_compute`.

### CF-221 — Web compute gap
Web (M-Z §20) computes through the persisted web feature and the rib
wrapper (the rib draft reaches a tweak-reblend operation, and the
wire-offset path uses a planar-wire offset); the health keys `INVALID_WEB_TOOL`, `INVALID_RIB_TOOL` and
`RIB_COMPUTE_FAILED` are in the §24.5 identifier map. The model records the
curve array, thickness, target-body handle and extent state (ToNext default);
the web body itself needs the chain grouping (a kernel property, CF-197) and
resolved curve/face geometry — the ToNext extent intersects with the nearest
faces of the target body. The state layer is handle-only, so no simplification
preserves the settled observables and the dispatch permits registering the
compute gap. (Rib §9.2 is not modelled as a separate family in this crate;
only `RibWebExtentTypes` is shared with Web.)
**Needs:** oracle body reads for a web recompute.
**Pin:** `web_have_no_compute`.

### CF-222 — Direct-edit families compute gap
The five §3 direct-edit families (OffsetFaces, ReplaceFace, ReverseNormal,
Remove, MergeFaces; item 8f) model the request and state only — the module
doc records "the request executes (compute layer — not modelled at this
layer)". The settled kernel entry points are: ReverseNormal →
the surface reverse-normal request; Remove → the soft-delete request;
ReplaceFace → the replace-face operation (faces, tool faces, tool body,
prepare, compute; with a reblend wrapper); OffsetFaces/MergeFaces → the
local offset/move operations and the boolean kernels; the tangent-chain
traversal is a tangent-face search restricted to convexity-2 edges. A direct design's result exists only as
the modified B-Rep (§3.1); the handle-only state cannot supply geometry, so
no simplification preserves the settled observables and the dispatch permits
registering the compute gap.
**Needs:** oracle B-Rep reads for the direct-edit operations.
**Pin:** `direct_edit_families_have_no_compute`.

### CF-223 — The custom compute event on document open
§22.9/§23.1 U-CU2: whether the `customFeatureCompute` event also fires on
document open (beyond the timeline-compute dispatch) is unsettled. The crate
models the event only through the explicit `dispatch_custom_compute` hook:
creating the component, adding the custom feature and registering the handler
fire nothing by themselves.
**Needs:** oracle observation of a document open with a custom feature whose
definition carries a handler.
**Pin:** `custom_compute_event_document_open_unsettled`.

### CF-224 — Edits inside the custom compute handler
§22.9/§23.1 U-CU2: whether edits made inside the handler are recorded in the
timeline or are transient is unsettled. The crate models the handler's view
as the feature id and the shared status only — `notify` receives no component
reference, so a handler cannot reach the timeline at all; the dispatch leaves
the node list, the marker and the feature state untouched (the §24.5 health
mapping excepted).
**Needs:** oracle observation of an edit call made inside `notify`.
**Pin:** `custom_compute_handler_edits_unsettled`.

### CF-225 — Custom compute health with unhealthy children
§22.9/§23.1 U-CU2: whether a registered handler setting only a warning or an
error reaches final health 1 or 2 respectively when the referenced feature
also has unhealthy children is unsettled (§24.5: the feature layer
also examines dependent status when there was no error). The
crate models the health as the severity conversion of the feature's own
collected status only: the dependency specs carry no health, and a
dependency's state cannot raise or lower the reported health.
**Needs:** oracle health reads for a custom feature with unhealthy children.
**Pin:** `custom_compute_child_health_unsettled`.

### CF-226 — Add-time destination validation: layer and code
§18.1 D-B2 settles the refusals at the command layer: a source equal to
the target is refused (`CANNOT_DERIVE_SAME_DOC`) and a source that
already depends on the target is refused as a cycle
(the derive command's execute step). Whether the API `add` path
itself re-runs the destination validation, and with which error code, is
unsettled: §24.7 lists only the null input at code 3 for the family. The
model re-runs the same-design check and the cycle walk at `add` and
refuses both with code 3 (the family's only documented rejection code).
**Needs:** differential confirmation that the API `add` refuses a
same-design source and a cycle, and of its error code.
**Pin:** `derive_add_destination_validation`.

### CF-227 — Sphere and Torus dimension exposure
M-Z §18: `SphereFeature` and `TorusFeature` declare no class-specific
members (§1.3: they inherit only what `Feature` declares) and their
collections `SphereFeatures`/`TorusFeatures` are read-only (`item`,
`itemByName`, `count`, iteration; no `add` — the API cannot create these
primitives, so the oracle uses fixture files with UI-made primitives). How
primitive dimensions are exposed is UNCERTAIN (M-Z §18): probably only
through the feature's model parameters (`Component.modelParameters`
filtered by `createdBy`). Storage evidence (M-Z §21.2): a sphere persists
with one dimension parameter `rRadius` plus a placement matrix and a
boolean operation; a torus with `rMajor` and `rMinor` plus a placement
matrix, a torus-type field and a boolean operation (the configurable
parameter listings). The configurable list alone does not establish the public collection order or
the API-side role names. The model allocates no initial parameter roles for
the two classes (the fixture path records the feature with its default name
and no parameters).
**Needs:** create each primitive in the UI and list its parameters (the
resolution M-Z §18 directs), then settle the role names and order.
**Pin:** `sphere_torus_dimension_exposure_open`.

### CF-228 — PathEntity `curve` getter null-flag state
M-Z §6.2: the `curve` getter
first tests a flag of the PathEntity object; when it is set
the getter returns null without recording an error. Which states set the
flag was not traced. The model resolves the registered geometry for every
entity of a settled path (a fresh copy each call, as the original makes);
no modelled state makes the readback null.
**Needs:** differential confirmation of which PathEntity states set the
flag (the §6.2 oracle: read `curve` on every entity of a
fixture path and assert non-null).
**Pin:** `path_entity_curve_null_flag_state`.

### CF-229 — Pattern element transform matrix values
M-Z §4.6: `PatternElement.transform` (Matrix3D) is the element's position
relative to the parent objects, and the first element is always identity.
The model reads the settled identity matrix for the first element and
`None` for the remaining elements: their matrix values are kernel output
the model layer cannot settle from opaque entity handles (the same
capture-item position as `faces` and `occurrences`).
**Needs:** differential confirmation of the Matrix3D values for elements
1..n of a circular-pattern fixture (position relative to the parent
objects).
**Pin:** `pattern_element_transform_values`.

### CF-230 — Replace Face stores face ids without resolution
M-Z §3.3: the ReplaceFace constructor stores `sourceFaces`/`targetFaces`
as given (`ReplaceFaceState::new(input)` clones the lists). cw-features
owns no face registry (CF-215: only the extrude `profiles` vector is
resolved geometry), so the stored face ids are never resolved against
live geometry: a stale id — one that no longer exists after a topology
change — is stored and read back exactly as given, indistinguishable
from a live face at this layer. Sol r3 finding 6: the adjacent
direct-edit constructor still stores stale face ids without resolving
them.
**Needs:** oracle confirmation of what the original does with
unresolvable source/target face ids at `add` and at compute (an error
vs a silent acceptance), and a face-resolution layer to test against.
**Pin:** `replace_face_stores_face_ids_without_resolution`.

### CF-231 — Zero-thickness Emboss and coincident-body geometry unverified
Sol r3 finding 6 records two compute-level observations the crate cannot
confirm: a zero-thickness Emboss (an emboss whose depth settles to zero)
and bodies coincident with the target geometry. Emboss has no compute
seam at this layer (CF-215), so neither observable can be produced or
asserted: creation records the handle-only state and no compute result
exists.
**Needs:** oracle compute reads for zero-thickness emboss and
coincident-body geometry (the differential confirmation CF-215 awaits
for emboss in general).
**Pin:** `zero_thickness_emboss_and_coincident_bodies_unverified`.

### CF-232 — A colliding foreign body handle resolves as local
Sol r3 finding 4: `BodyId` is an index within a topology, and two topologies
can each allocate body 0. Body and volumetric-model ownership now lives in
each component's own asset tables (registered at asset creation, forgotten
at asset deletion), so a colliding registration no longer overwrites the
other component's ownership and a deleted asset no longer resolves. The
handle itself still carries no arena identity (the topology type has no
identity field), so a foreign handle whose raw index matches a registration
in the checking component resolves as local — indistinguishable from the
local arena's own body.
**Needs:** arena identity on the handle itself (a cw-topology change, out of
this lane's scope), and oracle confirmation of the refusal the original
produces for a foreign-origin handle at the same-component check.
**Pin:** `colliding_foreign_body_resolves_as_local`.

### CF-233 — The volumetric license gate is excluded
§19 gates the creation of the three volumetric families on a license check.
Licensing is a cloud feature and out of scope (GOALS.md), so caddywompus
always allows the three families and creation never takes the license
branch. The pin records the observable on a topology-backed fixture: with no
license state of any kind, the model, custom and to-mesh features are all
created for a real body of a computed prism.
**Needs:** differential confirmation that the licensed reference creates the
same three features from the same inputs (the exclusion removes only the
refusal branch).
**Pin:** `volumetric_license_gate_excluded`.

### CF-234 — Default names of the four new sketch-driven classes
Ruled surface, scale, rib and shell are not in the §23.3 name-key table. The
model follows the Revolve precedent: keys `FeatureRuledSurface`,
`FeatureScale`, `FeatureRib`, `FeatureShell` and display strings
"Ruled Surface", "Scale", "Rib", "Shell" (so the first features read
`Ruled Surface1`, `Scale1`, `Rib1`, `Shell1`).
**Needs:** the oracle's default names for one feature of each family.
**Pin:** `sketch_driven_default_names`.

### CF-235 — Role names of the sketch-driven parameters
§24.6 has no row for the five families. The roles take the persisted field
names of each feature: ruled surface `rDistance`, `rAngle`; scale
`scaleFactor`, `xScaleFactor`, `yScaleFactor`, `zScaleFactor`; revolve
`rAlongAngle`, `rAgainstAngle`; rib `rThickness`, `rDepth`, `rDraftAngle`,
`rFilletRadius` (the Web precedent); shell the request's internal labels
`innerThickness`, `outerThickness`. The angle roles are radians, the scale
factors unitless, the rest lengths.
**Needs:** the role strings the oracle reports for each parameter.
**Pin:** `sketch_driven_provisional_roles`.

### CF-236 — Ruled-surface compute scope
The frozen B-Rep ruled-surface operation joins two straight wire sections
into a sheet; it does not cover the feature's profile + distance + angle +
direction semantics. The compute therefore composes the sheet itself: one
planar strip per straight profile edge, ruled along the edge's ruling vector
(tangent: away from the reference face, tilted by the angle about the edge;
normal: along the face normal, tilted the same way; direction: along the
entity). Curved profile edges, corners whose rulings leave the plane of the
two edges, and the direction rule with a nonzero angle fail with code 2. An
open sketch profile has no region; its outward side is to the right of the
travel direction about the plane normal.
**Needs:** oracle sheets for a curved profile, a non-planar corner, the
direction rule with an angle, and an open sketch line.
**Pin:** `ruled_surface_compute_scope`.

### CF-237 — Ruled-surface refusals without a settled stage
A Direction ruled surface whose input carries no direction entity fails
`add` with code 3; an edge profile with no edges makes the profile setter
report false, so `createInput` fails with code 2 (the setter-false rule).
**Needs:** the oracle's result for both inputs.
**Pin:** `ruled_surface_direction_without_entity`.

### CF-238 — Ruled-surface corner shapes
Between consecutive strips whose rulings differ, a rounded corner that opens
is a circular sector about the corner vertex in the corner plane, and a
mitered corner, or any corner that closes, extends both strips to the meeting
point of their offset lines. The 4 × 4 square with tangent strips of width 1
gives area 16 + π rounded and 20 mitered.
**Needs:** oracle areas and face counts for both corner types.
**Pin:** `ruled_surface_corner_shapes`.

### CF-239 — Scale unchanged-geometry threshold
§22.1 item 14 brackets the transition from unchanged geometry between 10⁻⁶
and 1.0001 × 10⁻⁶ "for this box". The model reads it as an absolute limit on
the uniform factor: at or below 10⁻⁶ the transform is the identity and the
feature stays healthy. Non-uniform factors have no limit.
**Needs:** the same bracket on a box of another size, and on a non-uniform
scale.
**Pin:** `scale_unchanged_geometry_threshold`.

### CF-240 — Non-uniform scale factor rules
A non-uniform axis factor at or below zero fails `add` with code 3 (the
uniform rule extended). The feature's `setToUniform` / `setToNonUniform`
refuse a factor at or below zero with code 2 (the edit-failure code) and
change nothing. A mode switch reuses the slot parameters of the target mode
when the feature has them and frees the other mode's parameters.
**Needs:** oracle results for a zero and a negative axis factor at `add` and
through both setters, and the parameter list after a mode switch.
**Pin:** `scale_non_uniform_factor_rules`.

### CF-241 — Scale entity rules
The API caller of the scale request was not identified. The modelled
reading of §9.3: in a parametric design a mesh body, the root component or an
occurrence fails `add` with code 3; sketches and T-Spline bodies count as
resolving targets but carry no geometry at this layer, so no copy is scaled;
the mapping of the point into an occurrence's space is not modelled.
**Needs:** oracle results for each entity kind in each design kind.
**Pin:** `scale_entity_rules`.

### CF-242 — Revolve result is measured, not built
The frozen B-Rep layer has no revolve operation. The compute gives the
§22.1 observables — the swept volume and the side, start and end face counts
— without building a topology. The volume is the angle times the first
moment of the profile about the axis taken through the profile normal, which
is exact for sweeps that do not cross themselves. The direct branch runs the
same request and keeps no parameter.
**Needs:** a revolve topology builder and oracle face/edge structure.
**Pin:** `revolve_result_is_measured_not_built`.

### CF-243 — Revolve stops beyond axial planes
To-entity stops are settled for points, vertices and planes that contain the
axis (the first half-plane reached in the turning direction; the direction
hint picks the direction). A plane that does not contain the axis — the
§22.1 two-sided stop fixture, disks at x = 2 on z = ±0.5 giving 3.18439529
with the finite faces extended — and a body are not settled: the request
fails with code 3. The persisted extend-face option has no documented
meaning and is not modelled.
**Needs:** the stop geometry for non-axial planes and bodies.
**Pin:** `revolve_stops_beyond_axial_planes`.

### CF-244 — Inclined-axis revolve angle
§22.1 items 12/41 record the inclined axis at "angle input 1.57 radians", but
the recorded volumes (8.82764254 unprojected, 9.86960440 projected) are
exactly those of a quarter turn; 1.57 gives 8.8232 and 9.8646. The model
sweeps the angle it is given.
**Needs:** the exact angle input of the recorded run.
**Pin:** `revolve_inclined_axis_recorded_angle`.

### CF-245 — Operations a surface revolve allows
"An operation not allowed for surfaces" (code 3) is not listed. The model
allows NewBody and NewComponent for `isSolid = false` and refuses Join, Cut
and Intersect.
**Needs:** the oracle result of each operation on a surface revolve.
**Pin:** `revolve_surface_operations`.

### CF-246 — Two-sided full turns and the 360° flag tolerance
Two-sided angles whose sum reaches 360° are modelled as a full turn (as
one-sided 450° and symmetric 180° are), with the full-revolve flag clear.
The exact-360° flag test reads the angle in degrees with a 10⁻⁹° tolerance
for the radian round trip.
**Needs:** the oracle geometry for two-sided sums of 360° and more, and the
flag for 2π entered as a real.
**Pin:** `revolve_two_sided_full_turn`.

### CF-247 — Rib solid not built; health only
The §22.1 rib fixtures stand on a shelled box and a union this layer does
not settle, so the rib solid is not built. The compute evaluates the four
parameters and records the health: a nonzero draft is an error with or
without a pull direction (no draft reblend is available), a nonpositive
thickness is an error, and a fillet radius alone is healthy.
**Needs:** the rib body for the hollow-box fixture, and the draft health
with a pull direction.
**Pin:** `rib_health_without_the_solid`.

### CF-248 — Stage of the rib chain check
"Must form one connected chain" names no stage. The model checks it at `add`
and in the feature's `curves` setter (code 3), not at `createInput` or in
the input setter.
**Needs:** the oracle stage and code for two disconnected curves.
**Pin:** `rib_chain_check_stage`.

### CF-249 — Rib direct branch
The rib's direct branch follows the Web precedent: the four role parameters
exist on a direct design and the thickness getter resolves, while the
state-backed members read null.
**Needs:** oracle reads of a rib in a direct design.
**Pin:** `rib_direct_branch_parameters`.

### CF-250 — Shell compute scope
The compute settles convex planar bodies: the skin pushes every kept face out
by the outside thickness, the cavity pulls every kept face in by the inside
thickness, and removed faces stay in place on both. Inward rounded offsets
equal sharp ones on a convex body; a rounded outward offset and non-convex
or curved bodies fail the request with code 3.
**Needs:** the oracle's shell of a non-convex body, a curved body and a
rounded outward offset.
**Pin:** `shell_compute_scope`.

### CF-251 — Promoted and directly selected shell bodies
A body promoted from a full face selection and a directly selected body reach
the request in different lists; the code alone does not prove they give the
same result. The model shells both the same way (the §22.1 body and
all-six-face cases agreed on the box).
**Needs:** a body where the two could differ (tangent chains, multiple
lumps).
**Pin:** `shell_promoted_equals_direct_body`.

### CF-252 — Shell explicit zero side
"Both set → two parameter values" and "only the nonzero parameter exists"
(§22.1) disagree for a side set explicitly to zero. The model allocates a
parameter for every side the input sets; the feature getter returns null for
a side whose value is zero.
**Needs:** the oracle's parameter list for (0.2, 0) given as two values.
**Pin:** `shell_explicit_zero_side`.

### CF-253 — Stage of the shell face-with-owner refusal
"The call fails if a face and the body that owns it are both included" names
no creation stage. The model stores the pair at `createInput` and fails `add`
with code 3; the feature's `setInputEntities` reports false as specified.
**Needs:** the oracle's `createInput` / `add` result for the pair.
**Pin:** `shell_face_with_owner_at_add`.

### CF-254 — Order of the shelled bodies
The result lists the partly selected bodies (by body handle), then the
promoted ones, then the directly selected ones — the order of the sorted
request.
**Needs:** the oracle's body order for a mixed selection.
**Pin:** `shell_result_order`.
