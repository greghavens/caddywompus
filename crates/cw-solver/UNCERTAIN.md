# UNCERTAIN — cw-solver

Register of Fusion solver conventions this crate models but cannot yet confirm from
observable behaviour. Each entry lists the unknown, the modelled choice, and the ignored
pin test(s) that encode the expected observable behaviour. Pins live in
`tests/uncertain_pins.rs` and `tests/uncertain_gaps.rs`. Run the pins with:

```
cargo test -p cw-solver -- --ignored
```

U-SOL-1 to U-SOL-4 follow the repo's solver-uncertainty table; U-SOL-5 (offset
phase) and U-SOL-8 (version string) extend that series crate-locally, as the
table stops at U-SOL-4. U-TOL and U-CRT are crate-local registries.

## U-SOL-1 — Solve order, local aborts, rollback

**Resolved (2026-12-21) — abort boundary:** a failed
one-constraint `solve` records the phase re-set `(1,0,0)` with the derived
constraint statuses reset while the bodies stay in place; every exit ends
`(0,0,0)`. The crate keeps bodies at the system layer, so "bodies stay in place,
derived statuses reset" is the system-level observable the model records.
**Unresolved — subset solve effect:** the crate's `solve_transitions`
records the subset entry's ordered trace `(1,0,0)` → `(1,1,0)` → `(0,0,0)`;
a failure ends at `(0,0,0)` with no status re-set; the entry returns false
with a non-zero error code and the failure text. What a non-empty constraint set
does to the solved subset at the system level is still unverified.
**Modelled (recorded transition shapes):** the single-constraint path enters
`(1,0,0)`; a failure records the phase re-set `(1,0,0)` with all derived
constraint statuses reset to `Unsolved` and the bodies kept in place — every
exit ends at `(0,0,0)`. The subset path enters `(1,0,0)` → `(1,1,0)`;
a failure ends at `(0,0,0)` with no status re-set. The entry takes a constraint
set (the crate models it as the handle slice `cons: &[usize]`) and fails closed
on an unknown id (its handle-validation convention) before the solve; the
modelled solve covers the whole system. Both entry points clear and record their
transition sequence (`solve_transitions`). Bodies and constraints stay in place
(no pose rollback).
**Pins:** `pin_abort_resets_phase_and_keeps_system` (active),
`pin_subset_solve_effect_unverified`

## U-SOL-2 — Convergence internals and freedom report

**Checked 2026-12-21 — iteration cap (stands):** the cap of 100 is not confirmed
as the reference solver's constraint iteration cap. The cap stays a crate
convention.
**Checked 2026-12-21 — freedom report / dependency ordering (stands):** no
new evidence for the full per-body freedom report or the
dependency ordering.
**Unknown:** the reference solver's Newton iteration cap and disturbance
handling; the full per-body freedom report (rank-wise per body);
dependency ordering (not observable without a per-body solve order).
**Modelled:** iteration cap 100 (crate convention; the reference cap is not
verified); convergence is decided per row — angular rows against `angular_tolerance`, the
rest against `linear_tolerance` (the crate's per-row selection rule; the max absolute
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
orderings converge. The quick variant additionally takes an optional
exclusion set of constraint handle ids: excluded handles drop out before the
Jacobian is formed. Parity of the rank-wise reading stays open (Unknown above).
**Pins:** `pin_convergence_report_shape`, `pin_quick_freedom_report_is_projected_motion`

## U-SOL-3 — Status, preference and encoding enums

**Resolved (2026-12-21) — transcript record shape:** the crate's journal
records (`JournalRecord`) carry the call name plus the complete argument
list (`JournalArg`) — the DOF records carry named arguments (body handle,
grounded body, constraint handles). The record shape (name + arguments) is
the crate's journaling convention; the call key is a stable string per
operation that keeps its established spelling when the method is renamed.
The wire format / binary serialization of the typed records remains
unverified (P-F8).
**Checked 2026-12-21 — status enum (revised on review):** the reference maps
its status values to text, with a fixed fallback for unrecognized values. One
shared status enum (`ConstraintStatus`) covers both status roles — return type and
argument type in the crate's API — so the earlier "per-constraint vs
system-level" framing was a false choice. The crate's API exposes four status
states; the full enum stays unverified against crate behaviour, and the pin
below remains ignored.
**Checked 2026-12-21 — DOF-mode encoding (stands):** the crate models the DOF
entry points as separate per-DOF-kind operations whose removals accumulate
(removing translation after rotation fixes the body), but the exact encoding of
the reference DOF mode is not captured.
**Checked 2026-12-21 — error codes (stands):** the crate's 0–4 codes and their
keys are crate-assigned and not verified against the reference error codes.
**Unknown (stands):** the reference solve-preference enum; the wire format /
binary serialization of the typed transcript records (P-F8: how the reference
serializes a replay record is not verified).
**Modelled:** four status states — three with observed transitions (fresh handle
`Unsolved`, successful solve `Met`, failed solve `Conflict` via the status
update solve always runs) and `Ignored` modelled but with NO observed
transition in this crate (no modelled call path produces it); solve preference
stored as a raw integer; freedom removals accumulate (removing translation
after rotation fixes the body); the transcript journals structured records —
call name plus the COMPLETE argument list (handles, bodies, numbers, flags,
text) and affected bodies, and mutations (add/delete constraint, change value)
are journaled while journaling is on; error codes map to 0–4 and a
string-valued diagnostic exposes crate-assigned keys for the observable failure
classes.
**Pins:** `pin_transcript_records_structured_calls` (active),
`pin_status_enum_observable_states`, `pin_dof_mode_locks_accumulate`,
`pin_error_code_mapping`

## U-SOL-4 — Assembly-side least-motion rule

**Checked 2026-12-21 — replay shape (stands; restore mechanism refined on
review):** both crate replay entries take the modelled input lists below —
the crate models the least-motion replay as taking the constraint handles,
excluded bodies, the additional-option input, the redundancy-check flag, the
disturbance tolerance and the restore flag (restore-on is the crate convenience
wrapper's default). The crate models the equal-cons replay as taking the two
constraint-handle groups plus the excluded bodies, the option, the redundancy
flag, the disturbance tolerance and the restore field. The crate models both
replays as taking the restore value from the transcript's restore record, so the
equal variant uses the recorded flag. What the reference solver does
with these inputs — which constraint set the redundancy check covers, what the
option selects, what the equal-cons variant does with the restore flag — is not
visible from the replay behaviour.
**Unknown:** the exact solve order of joints versus assembly constraints, which
constraint set the redundancy check covers for the equal-cons variant,
what the equal-cons variant does internally with the recorded restore flag, the
internal effect of the handle/body lists beyond the disturbance band, and what
the additional-option input (modelled as the disturbed
constraint handles) selects.
**Modelled:** the least-motion replay carries all six Rust inputs
(`new_cons`, `excluded_bodies`, `check_redundancy`, `disturbed_cons`,
`disturbance_tolerance`, `restore`;
new constraint handles, excluded bodies, redundancy-check
flag, disturbed constraint handles, disturbance tolerance, restore
flag) and the begin journal record writes them in the order new constraint
handles, excluded bodies, disturbed constraint handles, redundancy-check
flag, disturbance tolerance, restore flag (the journal write order). The option
input is the crate's model of the additional-option input; the crate models it
as disturbed constraint handles. The crate models the assembly-side path as
passing the option as 0; what the option selects is not confirmed. The
disturbance band snaps back bodies that moved less than the tolerance only while
the result still satisfies the active constraint set (otherwise the Newton pose
is kept); with restore on, a failed solve rolls every body back to its
pre-solve pose; changes are reported from the committed pose.
The replay always returns true. The crate models the equal-constraint
convenience wrapper (`least_motion_solve_equal`) as delegating to the
same replay shape with restore on — that delegation is the crate's model, and
the forced restore (and the 0.0002 tolerance the crate's assembly-side wrapper
passes) are the wrapper's defaults, NOT verified properties of the equal
variant: the replay itself takes the restore flag and tolerance as inputs (the
crate models the restore value as taken from the transcript's restore record),
and what the equal-cons variant does with the recorded flag is unverified.
**Pins:** `pin_least_motion_run_shape`

## U-SOL-5 — Offset phase

**Resolved (2026-12-21), refined on review:** `(1,0,1)` is the
observed offset phase. The crate has no offsets and no offset solver, so no
current crate path produces `(1,0,1)`; the active regression keeps the
crate-level claim honest.
**Modelled:** the triple is defined for parity with the observed shape, but no
solve path in this crate produces it; every modelled path ends at `(0,0,0)`,
success or failure, and records its local transition sequence separately.
**Pins:** `pin_offset_phase_never_produced_by_modelled_paths` (active).

## U-SOL-8 — Version string

**Resolved (2026-12-21):** the reference solver reports a fixed build string
for its version — the crate's default is its own package version
(`env!("CARGO_PKG_VERSION")`). The reference offers no version setter, so the
host-settable round trip stays a crate convention.
**Pins:** `pin_version_string_roundtrip` (active).

## U-TOL-1 — Tolerance defaults

**Resolved (2026-12-21):** the linear tolerance starts at `1e-5`, the angular
tolerance at `1e-4`. The tolerance getters return the current tolerance values:
after the tolerances are set, subsequent reads return the updated values — that
is the observable update behavior. In the Rust implementation the getters and
`set_tolerances` share one pair of fields.
**Modelled:** `lin = 1e-5`, `ang = 1e-4` (corrected from the earlier kernel-typical
1e-7 pair, which the checked defaults contradict).
**Pins:** `pin_default_tolerances` (active).

## U-CRT-1 — Unmodelled creator inventory

**Resolved (2026-12-21) — inventory:** the reference 2D constraint creators
were checked against the crate's family-to-implementation mapping: seven
reference families are implemented by six Rust variants (signed and unsigned
point-point distance share `PointPointDistance`), and the remaining families are gaps.
The public pin (`tests/uncertain_gaps.rs`) carries the crate-owned checks: the
dedup and implemented→modelled cross-mapping, the modelled-inventory partition
(ten variants: six implemented labels plus four palette-side variants) and the
recorded gap families in geometry terms.
**Unresolved — radii:** the reference solver supports variable-radius circles,
ellipses and B-spline curves; the crate's static radii (`set_radius`) is a
registered simplification, not a verified reference convention.
`pin_radii_are_static` stands.
**Unresolved — 3D:** the whole 3D set (planes, cylinders, cones, spheres, tori,
surfaces, joints) and the BRep/external-geometry handles remain unmodelled; the
crate's identity 3D operations are placeholders until the 3D creators land.
`pin_3d_operations_are_identity` stands.
**Unknown (expanded against the full 2D creator inventory):** the remaining 2D
families, in geometry terms: line-line distance; the signed distance forms
(point-line, line-line and the circle-circle variants); the point-on-curve mates
(B-spline-curve, plain-curve, ellipse and polyline variants); curve/ellipse
perpendicularity against lines; the remaining mirrored families (body-body,
circle-circle and ellipse-ellipse over a line, line-line-line and
vector-vector-line); the tangency families beyond the modelled circle pair
(line, curve, circle, ellipse and B-spline combinations, including further
variants); gear and offset constraints; the curvature families; the pattern
families (body sets and point sets × circular/rectangular patterns, plus vector
patterns — the reference has no second rectangular vector-pattern form); the
variable-radius creators; and ellipse-ellipse equality. The public pin carries
one geometry-terms entry per gap family. The whole 3D set, the variable-radius
handles and the BRep/external-geometry handles remain unmodelled as before.
**Notes:** ellipse-ellipse equality cannot be represented by the crate's
`EqualRadii` — one scalar radius per body, no ellipse geometry — so the
`EqualRadii` family covers circle-circle equality only. Four modelled variants
are not reference creator families — `Perpendicular` / `Parallel` (line-line),
`CoincidentPoints` (point-point coincidence) and `PointOnLine`; they come from the
sketch-palette side and are kept, but they are not creators of their own. The
signed point-point distance is covered by the modelled `PointPointDistance` (its `signed`
flag selects the signed projection form). The family-to-implementation mapping
(the public pin keeps the partition and the gap families) is the checked
inventory.
**Modelled:** the ten 2D families listed in `constraints.rs`; static radii set
via `set_radius`; the 3D operations (`flatten`, `to_global_frames`,
`to_local_frames`) are identity operations returning true until the 3D creators
land.
**Pins:** `pin_modelled_creator_inventory` (active),
`pin_missing_creator_families` (active),
`pin_ellipse_equality_has_no_representation` (active),
`pin_radii_are_static`, `pin_3d_operations_are_identity`
