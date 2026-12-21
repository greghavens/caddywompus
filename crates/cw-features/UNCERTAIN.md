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
of the shared implementation are not captured for every throw site. The crate models the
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
values the string table yields for the other keys are provisional strings in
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
