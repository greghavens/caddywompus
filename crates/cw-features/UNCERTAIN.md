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
`InternalValidationError : <cond>` / `BadApiCallError` shapes.
**Needs:** capture of `getLastError().message()` per failure path.
**Pin:** `last_error_message_shapes`.

### CF-2 — parameter name allocation beyond the tested fixtures
The monotonic `d1, d2, ...` allocator, no-compaction and never-reuse rules are confirmed
for the box/hole/extrusion fixtures (U-GEN4). Allocation order when a feature's *options*
change (thin wall added, counterbore added, hole target switched to a plane) beyond the
confirmed switches is not.
**Needs:** oracle run per option change.
**Pin:** `param_allocation_beyond_fixtures`.

### CF-3 — FeatureList iteration order in untested cases
§3.2 settles `item`/`count`/iteration but not the order for linked features created in
several components in one UI operation. The crate models list order (creation order of
the linking operation).
**Needs:** oracle run with multi-component linked features.
**Pin:** `feature_list_iteration_order`.

### CF-4 — role→units mapping inference
`role_units` maps the §24.6 role names to `cm`/`rad`/`""` by reading the role names; the
two roles §24.6 does not pin down (`MidParams`, `Revolutions`) and the unitless-ness of
the chamfer `Rotate Angle` are inferred.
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
feature rename. The crate models the request as always succeeding.
**Needs:** oracle run forcing a rename-request failure (if one exists).
**Pin:** `rename_execution_always_succeeds`.

### CF-14 — ToEntity side flag → side-one/two offset parameter mapping
m-z §15 settles that the attached `offset` getter returns "the extrude's side-one or
side-two offset parameter ... chosen by the definition's side flag", but not which flag
value selects which side. A fresh definition has the side flag false. The crate models the
natural reading of a flag named `side_one`: true → `Side1Offset`, false → `Side2Offset`.
**Needs:** oracle read of the attached offset parameter per side-flag value.
**Pin:** `to_entity_side_flag_mapping`.
