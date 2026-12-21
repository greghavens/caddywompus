# UNCERTAIN — cw-solver

Registry of Fusion conventions this crate models but cannot verify from the export
table and replay shapes alone. Each entry lists the unknown, the modelled choice,
and the ignored pin test(s) that encode the expected observable behaviour. Run the
pins with:

```
cargo test -p cw-solver -- --ignored
```

U-SOL-1 to U-SOL-4 follow the repo's solver-uncertainty table; U-SOL-5 (offset
phase) and U-SOL-8 (version string) extend that series crate-locally, as the
table stops at U-SOL-4. U-TOL and U-CRT are crate-local registries.

## U-SOL-1 — Solve order, local aborts, rollback

**Unknown:** the exact solve order across constraint sets, which failures reach
each local abort site, and whether an aborted solve path rolls back the whole
user request. Both observed abort sites reset the status triple to `(1,0,0)`,
abort with false and clear the sketch graph; the clearing is internal to the
solver library.
**Modelled:** the abort resets the phase to `(1,0,0)`, records the error code and
message, and leaves the system's bodies and constraints in place (no pose
rollback, no graph clear).
**Pins:** `pin_abort_resets_phase_and_keeps_system`

## U-SOL-2 — Convergence internals and status analysis

**Unknown:** the solver library's Newton iteration cap and disturbance handling;
the full variant of `bodyConstrainedStatusAnalysis` (rank-wise per body);
parametric dependency ordering (not observable without a per-body solve order).
**Modelled:** iteration cap 100; convergence when the max absolute residual is
within `linTol`; both status-analysis variants use the same count proxy (residual
rows touching the body must cover its DOF count).
**Pins:** `pin_convergence_report_shape`, `pin_light_status_analysis_is_count_proxy`

## U-SOL-3 — Status, preference and encoding enums

**Unknown:** the complete constraint solve-status enum; the preference enum behind
`setSolvePreference`; the exact DOF-mode encoding; the transcript format; the
complete `errorCode` value set.
**Modelled:** four observable status states (Met / Unsolved / Conflict / Ignored);
solve preference stored as a raw integer; freedom removals accumulate (removing
translation after rotation fixes the body); the transcript journals API call names
in order; error codes map to 0–4.
**Pins:** `pin_status_enum_observable_states`, `pin_dof_mode_removals_accumulate`,
`pin_transcript_records_call_names`, `pin_error_code_mapping`

## U-SOL-4 — Assembly-side min-movement rule

**Unknown:** the exact solve order of joints versus assembly constraints, and which
constraint set the redundancy check covers for `minMovementSolveForEqualCons`.
**Modelled:** the equal-constraint variant delegates to the same replay shape with
restore on; the min-movement slot always returns true without checking solve
status (disturbance tolerance 0.0002, restore on, as passed by the assembly-side
wrapper).
**Pins:** `pin_min_movement_replay_shape`

## U-SOL-5 — Offset phase

**Unknown:** the `(1,0,1)` offset-phase triple, the offset-discovery branch that
binds the sketch to an offset solver, and the dimension-scene updates around it.
**Modelled:** the triple is defined for parity with the observed shape, but no
solve path in this crate produces it (there is no offset solver here).
**Pins:** `pin_offset_phase_never_produced`

## U-SOL-8 — Version string

**Unknown:** the roles of the version-like strings `187.0.0.65535` and `6.1.4.0`
carried by the solver library.
**Modelled:** the crate stores whatever the host sets via the setter and returns
it unchanged (empty by default).
**Pins:** `pin_version_string_roundtrip`

## U-TOL-1 — Tolerance defaults

**Unknown:** the literal default values of `VCSMathTol` (the constructors'
defaults were not visible in the export table; the repo's uncertainty table
groups tolerances under U-SOL-2).
**Modelled:** `lin = ang = 1e-7`, the kernel-typical pair.
**Pins:** `pin_default_tolerances`

## U-CRT-1 — Unmodelled creator inventory

**Unknown:** the remaining 2D creator families (gear, circular/rectangular
patterns, curvature continuity, offset constraints, variable curves), the whole 3D
set (`create3d*`: planes, cylinders, cones, spheres, tori, surfaces, joints), the
variable-radius handles (`VCSVarGeomHandle`) and the BRep/external-geometry
handles.
**Modelled:** the ten 2D families listed in `constraints.rs`; static radii set via
`setRadius`; the 3D operations (`flattern`, `globalizeBodies`, `localizeBodies`)
are identity operations returning true until the 3D creators land.
**Pins:** `pin_modelled_creator_inventory`, `pin_radii_are_static`,
`pin_3d_operations_are_identity`
