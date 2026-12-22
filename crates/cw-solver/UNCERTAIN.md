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

**Resolved (2026-12-21) — abort boundary:** both failure branches of the
one-constraint `solve` overload pass the same abort sequence:
status re-set `(1,0,0)` (native status-update call), transaction
aborted with false (transaction-manager abort), sketch graph
cleared (native call names and source lines: registry §11), and the epilogue ends `(0,0,0)`.
Pose rollback lives at the sketch-document layer (the document transaction
manager's abort);
the crate keeps bodies at the VCS layer, so "bodies stay in place, derived
statuses reset" is the VCS-level observable the model records.
**Unresolved — multi-cons set effect:** `solveWithMultiCons` is
verified to enter `(1,0,0)` → `(1,1,0)` with NO abort site — a failure
reaches the epilogue unchanged and is reported via the status object's
error-add method with the VCS solving-failed error code (native symbols
and source lines: registry §11). What a non-empty
constraint set does to the solved subset at the VCS level is still
unverified: the reference's iteration of the set is offset discovery, which
the crate does not model.
**Modelled (verified transition shapes):** the single-constraint path enters
`(1,0,0)`; a failure passes the abort boundary — status re-set `(1,0,0)`,
transaction aborted with false, sketch graph cleared (modelled as: all derived
constraint statuses reset to `Unsolved`) — and the epilogue always ends
`(0,0,0)`. The multi-constraint path enters `(1,0,0)` → `(1,1,0)` — the
entered transition is set inside that entry's body (attribution verified) —
and has no abort site: a failure reaches the epilogue unchanged. The entry
takes a constraint set (verified signature: constraint pointers plus a status
object); the crate models it as handles and fails closed on an unknown id (its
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
rest against `linTol` (verified per-row tolerance selection; the max absolute
residual is a diagnostic, not the convergence gate); both status-analysis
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
orderings converge. The light variant additionally takes the verified replay's
explicit exclusion set (native parameter spelling: registry §11): excluded
handles drop out before the Jacobian is formed. Native parity of the
rank-wise reading stays open (Unknown above).
**Pins:** `pin_convergence_report_shape`, `pin_light_status_analysis_is_projected_motion`

## U-SOL-3 — Status, preference and encoding enums

**Resolved (2026-12-21) — transcript record shape:** the VCS replay bodies read
the transcript's structured records — call name plus the complete argument list.
Confirmed on the DOF replays (`removeRotationFreedom`, `removeTranslationFreedom`, `restoreDOF`,
`setDOFMode`; the records read named arguments — body handle,
grounded body, constraint handles via a DOF transcript field; native replay
function names and the field offset: registry §11) and on the min-movement replays. The record shape (name + arguments) is the crate's
journaling convention; the wire format / binary serialization of the typed
records remains unverified (P-F8).
**Checked 2026-12-21 — status enum (revised on review):** the status
formatter is a case switch over the status enum, with a fixed
fallback string for values without a case (the exact case count, native case
labels, numeric ranges, the unenumerated case and the fallback string:
registry §11). The
same type is the return type of the
constraint-handle status getter AND the argument
type of the transcript-manager status logger (vtable index: registry §11),
so the earlier "per-constraint vs system-level" framing was a false
choice: one shared status enum feeds both the per-constraint getter and the
transcript logger. The crate's four states are a projection of the native
enum; the full enum stays unverified against crate behaviour, and the
pin below remains ignored.
**Checked 2026-12-21 — DOF-mode encoding (stands):** the four DOF entry points
are verified as separate replay calls (above), but the exact DOF-mode encoding
behind `setDOFMode` is not captured; the accumulate-removals model is a crate
convention consistent with separate per-DOF-kind calls.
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
review):** both replays are verified —
the min-movement replay reads the constraint handles,
excluded bodies, the additional-option slot, the redundancy-check flag, the
disturbance tolerance and the restore flag (default on), and calls the virtual
min-movement slot with a reserved zero argument (ABI position: registry §11); the equal-cons replay reads the two
constraint-handle groups plus the excluded bodies, the option, the redundancy
flag, the disturbance tolerance and the restore field, and calls its slot
with the RECORDED restore value (native replay names and slot offsets:
registry §11). Both replays initialise restore to
true as a default, then overwrite it from the transcript's restore
record, so the equal variant forwards the recorded flag and does NOT
force restore on internally. The read order matches the record shape the
crate journals. What the slot calls do internally — which constraint set the
redundancy check covers, what the option slot selects, what the equal-cons slot
does with the restore flag — is not visible from the replay bodies.
**Unknown:** the exact solve order of joints versus assembly constraints, which
constraint set the redundancy check covers for the equal-cons variant,
what the equal-cons slot does internally with the recorded restore flag, the
internal effect of the handle/body lists beyond the disturbance band, and what
the additional-option slot (the third replay field, modelled as the disturbed
constraint handles) selects.
**Modelled:** the min-movement replay carries all six verified inputs in the
reference's read order (new constraint handles, excluded bodies, disturbed
constraint handles, redundancy-check flag, disturbance tolerance, restore
flag) and the begin journal record writes them. The third field is the
replay's "additional option" slot — the option argument of the min-movement
slot call; the crate models it as disturbed constraint handles. The verified
assembly-side path passes the option as 0, and the slot call additionally
inserts a reserved zero argument (an ABI constant, not a replay input, so the
record omits it; its position in the call: registry §11); what the option
slot selects is internal to VCS. The disturbance band snaps back bodies that
moved less than the tolerance only while the result still satisfies the active
constraint set (otherwise the Newton pose is kept); with restore on, a failed
solve rolls every body back to its pre-solve pose; changes are reported from
the committed pose.
The slot always returns true without checking solve status. The equal-constraint
convenience wrapper (`minMovementSolveForEqualCons`) delegates to the same
replay shape with restore on — that forced restore (and the 0.0002 tolerance
the assembly-side wrapper passes) is the wrapper's default, NOT a verified
property of the equal variant: the replay itself takes the restore flag and
tolerance as inputs (verified: restore defaults to true, then is overwritten
from the transcript's restore record and forwarded), and what the
equal-cons slot does with the recorded flag is unverified.
**Pins:** `pin_min_movement_replay_shape`

## U-SOL-5 — Offset phase

**Resolved (2026-12-21), refined on review:** `(1,0,1)` is written on
DISTINCT paths — the exclusive-gate reading was too strong.
`solveWithMultiCons` writes `(1,0,1)` directly at TWO sites of its own body —
one branch per state of the walked-set collection built while walking the
entered set (write-site source lines, the full branch predicates including
the legacy-offset check, and the second write's placement relative to the
offset-constraint-type scan: registry §11). `solveWithOffsets` enters offset
processing through either entry family, binds the offset solver
(native binding call) and sets the triple via
the status-update call (the entry predicates, source lines and the
binding/write ordering: registry §11). The crate has no offsets and no
offset solver, so no modelled path can produce `(1,0,1)`; the active
regression keeps the crate-level claim honest, and a future offset
implementation must model both entry families.
**Modelled:** the triple is defined for parity with the observed shape, but no
solve path in this crate produces it; every modelled path ends at `(0,0,0)`,
success or failure, and records its local transition sequence separately.
**Pins:** `pin_offset_phase_never_produced_by_modelled_paths` (active).

## U-SOL-8 — Version string

**Resolved (2026-12-21):** `VCSSystem::versionNumber` is a static getter
returning a fixed build string (native literal: registry §11) — the crate's
default is its own package version (`env!("CARGO_PKG_VERSION")`). The export
table carries no version setter, so the host-settable round trip stays a
crate convention; the binary's second version-like string and the evidence
that it carries no solver-version role: registry §11.
**Pins:** `pin_version_string_roundtrip` (active).

## U-TOL-1 — Tolerance defaults

**Resolved (2026-12-21):** the literal initials of the thread-local tolerances are read
off the library's TLS template block (TLS-directory field identity and slot
offsets: registry §11): the linear slot starts at `1e-5`, the angular slot
at `1e-4`. The `linTol` / `angTol` getters read those
two slots; `setTol` writes angle first, linear second — confirmed by the
set-tolerance replay transcript field order (reads `angTol` then
`linTol`). The `VCSMathTol` constructor reads the two getters at
construction time, angle first, linear second. The template's internal
writer path is verified (mechanism and provenance: registry §11).
**Modelled:** `lin = 1e-5`, `ang = 1e-4` (corrected from the earlier kernel-typical
1e-7 pair, which the template evidence contradicts).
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
via `setRadius`; the 3D operations (`flattern`, `globalizeBodies`,
`localizeBodies`) are identity operations returning true until the 3D creators
land.
**Pins:** `pin_modelled_creator_inventory` (active),
`pin_missing_creator_families` (active),
`pin_ellipse_equality_has_no_representation` (active),
`pin_radii_are_static`, `pin_3d_operations_are_identity`
