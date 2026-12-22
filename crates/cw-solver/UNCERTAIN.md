# UNCERTAIN — cw-solver

Registry of Fusion conventions this crate models but cannot verify from the export
table and replay shapes alone. Each entry lists the unknown, the modelled choice,
and the ignored pin test(s) that encode the expected observable behaviour. Pins
live in `tests/uncertain_pins.rs` and `tests/uncertain_gaps.rs`. Run the pins with:

```
cargo test -p cw-solver -- --ignored
```

U-SOL-1 to U-SOL-4 follow the repo's solver-uncertainty table; U-SOL-5 (offset
phase) and U-SOL-8 (version string) extend that series crate-locally, as the
table stops at U-SOL-4. U-TOL and U-CRT are crate-local registries.

## U-SOL-1 — Solve order, local aborts, rollback

**Resolved (2026-12-21) — abort boundary:** a failed
one-constraint `solve` records the phase re-set `(1,0,0)` with the derived
constraint statuses reset while the bodies stay in place (native failure-path
details are in registry §11); every exit ends `(0,0,0)`.
Pose rollback placement: registry §11;
the crate keeps bodies at the VCS layer, so "bodies stay in place, derived
statuses reset" is the VCS-level observable the model records.
**Unresolved — multi-cons set effect:** the crate's `solve_transitions`
records the multi-cons entry's ordered trace `(1,0,0)` → `(1,1,0)` → `(0,0,0)`;
the abort-site presence for this entry: registry §11 — a failure
ends at `(0,0,0)` with no status re-set; the entry returns false
with a non-zero error code and the failure text (the native status-object routing,
symbols and source lines: registry §11). What a non-empty
constraint set does to the solved subset at the VCS level is still
unverified (the reference's set handling: registry §11).
**Modelled (recorded transition shapes):** the single-constraint path enters
`(1,0,0)`; a failure records the phase re-set `(1,0,0)` with all derived
constraint statuses reset to `Unsolved` and the bodies kept in place (native
failure-path details are in registry §11) — every
exit ends at `(0,0,0)`. The multi-constraint path enters `(1,0,0)` → `(1,1,0)`
(entered-transition write placement: registry §11) —
the abort-site presence for this entry: registry §11 — a failure ends at
`(0,0,0)` with no status re-set. The entry
takes a constraint set (the crate models it as the handle slice
`cons: &[usize]`; the native signature: registry §11) and fails closed on an unknown id (its
handle-validation convention) before the solve; the modelled solve covers the
whole system. Both entry points clear and record their transition sequence
(`solve_transitions`). Bodies and constraints stay in place (no pose rollback).
**Pins:** `pin_abort_resets_phase_and_keeps_system` (active),
`pin_multi_cons_set_effect_unverified`

## U-SOL-2 — Convergence internals and status analysis

**Checked 2026-12-21 — iteration cap (stands):** the cap of 100 is not
attributable to the constraint Newton loop. The candidate native iteration
loops found in the solver library were examined and classified (loop
identities, the exact bound each carries, and classifications: registry §11);
none is confirmed as the main constraint Newton loop. The cap stays a crate
convention.
**Checked 2026-12-21 — status analysis / dependency ordering (stands):** no
new evidence this wave for the full `bodyConstrainedStatusAnalysis` variant or
the parametric dependency ordering.
**Unknown:** the solver library's Newton iteration cap and disturbance handling;
the full variant of `bodyConstrainedStatusAnalysis` (rank-wise per body);
parametric dependency ordering (not observable without a per-body solve order).
**Modelled:** iteration cap 100 (crate convention; the library's cap is not
verified); convergence is decided per row — angular rows against `angTol`, the
rest against `linTol` (the crate's per-row selection rule; the native selection
evidence: registry §11; the max absolute residual is a diagnostic, not the convergence gate); both status-analysis
variants share ONE rank-wise computation (P-F7): each
body's status is the projection of the Jacobian null space onto that body's
DOF columns, the full active Jacobian and its null space rebuilt per body —
the exclusion set drops handles BEFORE the Jacobian is formed — so redundant
rows add no rank and motion coupled through a free
partner is not frozen (the earlier count-proxy description — residual rows
touching the body must cover its DOF count — was the superseded convention). The weighted Newton step is `Jᵀ(JM Jᵀ)⁻¹(−r)` with
`M = diag(w)²` (P-F4): the unscaled step's eigenvalues can fall outside (0, 2),
so the modelled weighted iteration is not guaranteed to converge — observed:
the hub-at-last ordering (weight 0.5) diverges to the iteration cap, hub-first
orderings converge. The light variant additionally takes an optional
exclusion set of constraint handle ids: excluded
handles drop out before the Jacobian is formed (the native parameter's
spelling: registry §11). Native parity of the
rank-wise reading stays open (Unknown above).
**Pins:** `pin_convergence_report_shape`, `pin_light_status_analysis_is_projected_motion`

## U-SOL-3 — Status, preference and encoding enums

**Resolved (2026-12-21) — transcript record shape:** the crate's journal
records (`JournalRecord`) carry the call name plus the complete argument
list (`JournalArg`) — the DOF records carry named arguments (body handle,
grounded body, constraint handles). The record shape (name + arguments) is
the crate's journaling convention. The native record sourcing — native replay
function names, the read mechanism and the field offset: registry §11. The
wire format / binary serialization of the typed records remains unverified
(P-F8).
**Checked 2026-12-21 — status enum (revised on review):** the status
formatter maps the status enum to strings, with a fixed
fallback string for unrecognized values (the dispatch mechanism and case
structure: registry §11). One shared status enum (`ConStatus`) covers both status
roles — return type and argument type in the crate's API (the shared-type
relationship across the status consumers: registry §11), so the earlier
"per-constraint vs system-level" framing was a false choice. The crate's four states are a projection of the native
enum; the full enum stays unverified against crate behaviour, and the
pin below remains ignored.
**Checked 2026-12-21 — DOF-mode encoding (stands):** the crate models the DOF
entry points as separate per-DOF-kind operations whose removals accumulate
(removing translation after rotation fixes the body), but the exact DOF-mode
encoding behind `setDOFMode` is not captured. The native sourcing — four
separate replay calls: registry §11.
**Checked 2026-12-21 — error codes (stands):** the crate's 0–4 code
strings are crate-assigned and not verified against the native error-code
container (its location and component: registry §11).
**Unknown (stands):** the preference enum behind `setSolvePreference`; the
wire format / binary serialization of the typed transcript records (P-F8: how
VCS serializes a replay record is not verified).
**Modelled:** four status states — three with observed transitions (fresh handle
`Unsolved`, successful solve `Met`, failed solve `Conflict` via the status
update solve always runs) and `Ignored` modelled but with NO observed
transition in this crate (no modelled call path produces it); solve preference
stored as a raw integer; freedom removals accumulate (removing translation
after rotation fixes the body); the transcript journals structured records —
call name plus the COMPLETE argument list (handles, bodies, numbers, flags,
text) and affected bodies, and mutations (add/delete constraint, change value)
are journaled while transcripting is on; error codes map to 0–4 and a
string-valued diagnostic exposes crate-assigned keys for the observable failure
classes.
**Pins:** `pin_transcript_records_structured_calls` (active),
`pin_status_enum_observable_states`, `pin_dof_mode_removals_accumulate`,
`pin_error_code_mapping`

## U-SOL-4 — Assembly-side min-movement rule

**Checked 2026-12-21 — replay shape (stands; restore mechanism refined on
review):** both replays take the modelled input lists below —
the crate models the min-movement replay as taking the constraint handles,
excluded bodies, the additional-option input, the redundancy-check flag, the
disturbance tolerance and the restore flag (restore-on is the crate convenience
wrapper's default); the native read list and the call destination are
internal (argument shape and ABI position: registry §11). The crate models the equal-cons replay as taking the two
constraint-handle groups plus the excluded bodies, the option, the redundancy
flag, the disturbance tolerance and the restore field (native replay names, slot offsets and read lists:
registry §11). The crate models both replays as taking the restore value from
the transcript's restore record, so the
equal variant uses the recorded flag — the native restore-flag routing
(init/overwrite order, the override behaviour and the replay read order: registry §11). What the slot calls do internally — which constraint set the
redundancy check covers, what the option slot selects, what the equal-cons slot
does with the restore flag — is not visible from the replay bodies.
**Unknown:** the exact solve order of joints versus assembly constraints, which
constraint set the redundancy check covers for the equal-cons variant,
what the equal-cons slot does internally with the recorded restore flag, the
internal effect of the handle/body lists beyond the disturbance band, and what
the additional-option slot (modelled as the disturbed
constraint handles) selects.
**Modelled:** the min-movement replay carries all six Rust inputs
(`new_cons`, `excluded_bodies`, `check_redundancy`, `disturbed_cons`,
`disturbance_tolerance`, `restore`;
new constraint handles, excluded bodies, redundancy-check
flag, disturbed constraint handles, disturbance tolerance, restore
flag) and the begin journal record writes them in the order new constraint
handles, excluded bodies, disturbed constraint handles, redundancy-check
flag, disturbance tolerance, restore flag (the journal write order; native
read order: registry §11). The option input is the
crate's model of the additional-option slot (the `disturbed_cons` field-to-slot
correspondence: registry §11); the crate
models it as disturbed constraint handles. The crate models the
assembly-side path as passing the option as 0 (the assembly wrapper's native
argument list: registry §11), and the slot call's argument shape
is likewise registry §11; what the option
slot selects is internal to VCS. The disturbance band snaps back bodies that
moved less than the tolerance only while the result still satisfies the active
constraint set (otherwise the Newton pose is kept); with restore on, a failed
solve rolls every body back to its pre-solve pose; changes are reported from
the committed pose.
The replay always returns true (status-check mechanics: registry §11). The crate models the
equal-constraint convenience wrapper (`minMovementSolveForEqualCons`) as delegating to the same
replay shape with restore on — that delegation is the crate's model (native
delegation routing: registry §11), and the forced restore (and the 0.0002
tolerance the crate's assembly-side wrapper passes) are the wrapper's defaults,
NOT verified properties of the equal variant: the replay itself takes the restore flag and
tolerance as inputs (the crate models the restore value as taken from the
transcript's restore record — native init/overwrite order: registry §11), and
what the equal-cons slot does with the recorded flag is unverified.
**Pins:** `pin_min_movement_replay_shape`

## U-SOL-5 — Offset phase

**Resolved (2026-12-21), refined on review:** `(1,0,1)` is the
observed offset phase (all native entry assignments and write routing —
write-site count, source lines, predicates and placement details: registry
§11). The crate has no offsets and no
offset solver, so no current crate path produces `(1,0,1)`; the active
regression keeps the crate-level claim honest. Native entry-assignment
details: registry §11.
**Modelled:** the triple is defined for parity with the observed shape, but no
solve path in this crate produces it; every modelled path ends at `(0,0,0)`,
success or failure, and records its local transition sequence separately.
**Pins:** `pin_offset_phase_never_produced_by_modelled_paths` (active).

## U-SOL-8 — Version string

**Resolved (2026-12-21):** `VCSSystem::versionNumber` is a static getter
returning a fixed build string (native literal: registry §11) — the crate's
default is its own package version (`env!("CARGO_PKG_VERSION")`). The export
table carries no version setter, so the host-settable round trip stays a
crate convention; further binary version-string evidence: registry §11.
**Pins:** `pin_version_string_roundtrip` (active).

## U-TOL-1 — Tolerance defaults

**Resolved (2026-12-21):** the linear tolerance starts at `1e-5`, the angular
tolerance at `1e-4` (native storage, field identity and slot
offsets: registry §11). The `linTol` / `angTol` getters return the current
tolerance values and `setTol` updates them — the observable update behavior:
the getters and `setTol` share one pair of fields (the getter read order
and `setTol` write order: registry §11). The native transcript
field order and read order, the native tolerance access and the
internal writer path: registry §11 (read timing, mechanism and provenance).
**Modelled:** `lin = 1e-5`, `ang = 1e-4` (corrected from the earlier kernel-typical
1e-7 pair, which the verified defaults contradict).
**Pins:** `pin_default_tolerances` (active).

## U-CRT-1 — Unmodelled creator inventory

**Resolved (2026-12-21) — inventory:** the 86 `create2d*` constraint-creator
exports (the 88 create2d exports minus the two non-constraint creators — the
body and the system: registry §11) match the export-to-implementation mapping
in private registry §11 exactly — every export spelling present, no
vector-pattern rectangular variant (the specifically absent export: registry
§11), and the four label-space divergences (`AngVecVec`/`AngleVecVec`,
`EqualCirCir`/`EqualRadii`, `TanCirCir`/`TangencyCirCir`,
`SymmPtPtLn`/`SymmetryPtPtLn`) confirmed (full classification: registry §11).
The public pin (`tests/uncertain_gaps.rs`) carries the crate-owned checks:
the 86 total and the 7-implemented/79-gap counts (a consistency check
against the recorded values), the dedup and
implemented→modelled cross-mapping, the modelled-inventory partition (ten
families: six implemented labels plus four palette-side variants) and
selected representative spellings per gap family; the exact 79-entry gap
enumeration is verified in registry §11.
**Unresolved — radii:** the export table confirms the variable-radius creators
(circle, ellipse and B-spline-curve variants) and a variable-radius geometry
handle type (the creator and handle spellings: registry §11); the crate's
static radii (`setRadius`) is a registered simplification, not a verified
reference convention. `pin_radii_are_static` stands.
**Unresolved — 3D:** the whole 3D set (`create3d*`: planes, cylinders, cones,
spheres, tori, surfaces, joints) and the BRep/external-geometry handles
(native type family: registry §11) remain unmodelled; the crate's identity 3D
operations are placeholders until the 3D creators land.
`pin_3d_operations_are_identity` stands.
**Unknown (expanded against the full `create2d*` export inventory — 86 variant
names in the VCS export table):** the remaining 2D families, in geometry terms:
line-line distance; the signed distance forms (point-line, line-line and the
circle-circle variants); the point-on-curve mates (B-spline-curve, plain-curve,
ellipse and polyline variants); curve/ellipse perpendicularity against lines;
the remaining symmetry families (body-body, circle-circle and ellipse-ellipse
over a line, line-line-line and vector-vector-line); the tangency families
beyond the modelled circle pair (line, curve, circle, ellipse and B-spline
combinations, including the numbered variants); gear and offset constraints;
the curvature families; the pattern families (body sets and point sets ×
circular/rectangular patterns, plus vector patterns — the export table has no
rectangular pattern-2 of the vector kind); the variable-radius creators; and
ellipse-ellipse equality. The exact spellings and suffix sequences of every
gap family — and the full 86-entry classification: registry §11; the public
pin carries selected representative spellings per gap family. The whole 3D
set (`create3d*`: planes, cylinders, cones, spheres, tori, surfaces, joints),
the variable-radius handles and the BRep/external-geometry handles (native
spellings: registry §11) remain unmodelled as before.
**Notes:** `EqualEllEll` (ellipse-ellipse equality) cannot be represented by the
crate's `EqualRadii` — one scalar radius per body, no ellipse geometry — so the
`EqualRadii` family covers `EqualCirCir` only. Four modelled families have no
`create2d*` export — `Perpendicular` / `Parallel` (line-line), `MatePtPt` (pt-pt
coincidence) and `PointOnLine`; they come from the sketch-palette side and are
kept, but they are not create2d creators. `SignedDistPtPt` is covered by the
modelled `DistPtPt` (its `signed` flag selects the signed projection form). The export-to-implementation
mapping (full 86-entry classification: registry §11; the public pin keeps the
counts, partition and representative gap spellings) is the checked inventory.
**Modelled:** the ten 2D families listed in `constraints.rs`; static radii set
via `setRadius`; the 3D operations (`flatten`, `globalizeBodies`,
`localizeBodies`) are identity operations returning true until the 3D creators
land.
**Pins:** `pin_modelled_creator_inventory` (active),
`pin_missing_creator_families` (active),
`pin_ellipse_equality_has_no_representation` (active),
`pin_radii_are_static`, `pin_3d_operations_are_identity`
