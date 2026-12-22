# cw-math: behaviour confirmed against Fusion (register)

Each item below is a choice this crate made where Fusion's exact behaviour had to be confirmed.
All 26 items were resolved in a static reading pass (December 2026) against the decompiled
evidence tree: the API-layer module, the V8 wrapper module, the kernel library, the sphere-
related modules and the bounding-box type module. Module names, addresses and internal symbol
names live in the review registry; this register keeps the behavioural contracts.

Status vocabulary:

- **Confirmed** — the bodies match the model. The test is un-pinned and runs as an active
  regression.
- **Confirmed-divergent** — the bodies settled Fusion's behaviour and it differs from the model.
  The model is kept as the crate's contract; the divergence is recorded here and the test runs as
  an active regression.
- **Mechanism confirmed** — the mechanism is settled from the bodies but a specific value Fusion
  produces is not recoverable; cw-math's choice is a valid instance of the mechanism. The test is
  un-pinned with the caveat recorded.
- **Pinned** — the cited bodies did not answer the pin's assertion. The `#[ignore]` stands and
  the annotation records what was checked and where.

Dispositions (one per item): CONFIRMED ×8 (1, 2, 4, 5, 6, 14, 15, 25);
CONFIRMED-DIVERGENT ×14 (3, 7, 8, 9, 10, 11, 12, 16, 17, 18, 19, 22, 23, 24); MECHANISM
CONFIRMED ×1 (13); PINNED ×3 (20, 21, 26). Items 20, 21 and 26 keep their `#[ignore]` pins.

## Tolerances

1. **The global geometric tolerance is never changed at run time.** Equal point `1e-10` cm,
   equal vector `1e-12`. Where: `Tolerance::GLOBAL`. Test: `global_tolerance_is_never_changed`.
   CONFIRMED. The reference tolerance constructor sets the equal-point tolerance to `1e-10`
   and the equal-vector tolerance to `1e-12`; its accessors read them back; point equality is
   sum-of-squared-differences <= the equal-point tolerance squared and vector equality uses the
   equal-vector rule. No runtime mutation of the global tolerance appears in the kernel bodies.

## Points and vectors

2. **Vector `transformBy` ignores translation** (linear part only). Where:
   `Matrix3::transform_vector`, `Matrix4::transform_vector`. Test:
   `vector_transform_ignores_translation`.
   CONFIRMED. The reference vector transform applies the linear part only; the translation
   column never touches a vector.

3. **`setWithArray` with the wrong length is rejected** (including arrays that are too long)
   and leaves the object unchanged. Where: `set_with_array` on points, vectors, matrices. Test:
   `set_with_array_lengths`.
   CONFIRMED-DIVERGENT. Fusion rejects only too-SHORT arrays: the reference matrix setter throws
   only when the array is null or holds fewer than 16 values; the point and vector setters
   likewise (null or fewer than 3); extra values are silently ignored. cw-math also rejects
   too-long arrays — kept as a stricter safe-Rust contract; the too-short half of the pin
   matches Fusion exactly.

4. **NaN and infinite coordinates are stored as given** (no rejection). Storage is distinct
   from normalisation. Test: `non_finite_inputs_are_stored`.
   CONFIRMED. No storage path rejects non-finite input, and both infinities are preserved as
   given. The reference normalise divides only when |v| exceeds the equal-vector tolerance: a
   NaN length fails the guard and the vector is returned unchanged, but an infinite length passes
   it and scales the
   vector — an infinite component can become NaN (inf · 0) while finite components are zeroed.
   The test asserts storage and normalisation separately.

## Matrices

5. **`transformBy` order**: `self = M · self` ("apply self, then M"). Where:
   `Matrix4::transform_by`, `Matrix3::transform_by`. Test: `matrix_transform_by_order`.
   CONFIRMED (airtight, assembly-verified). The reference transform computes the product
   (argument, self) — pre-multiplication; the kernel matrix product is standard row-major L·R
   (return-slot handling in the review registry).

6. **Array layout**: row-major, column vectors, translation in the last column. Where:
   `as_array` / `from_array`. Test: `matrix_array_layout`.
   CONFIRMED. Cell (r, c) sits at the standard row-major offset in the reference layout
   (byte-offset formula in the review registry); its array export emits the same row-major
   order; translation occupies cells 3/7/11.

7. **`getCell`/`setCell` out of range** fail with an index error. Test:
   `matrix_cell_out_of_range`.
   CONFIRMED-DIVERGENT. Fusion never range-checks a cell: the V8 wrappers validate only argument
   count and type, and the reference cell setter indexes without any bounds check (pointer
   expression in the review registry). cw-math keeps `IndexOutOfRange` as the safe-Rust
   equivalent — it rejects out-of-range cell indices.

8. **`isEqualTo`** compares cell by cell with the equal-vector tolerance (`|Δ| <= 1e-12`).
   Where: `matrix_cells_equal`. Test: `matrix_is_equal_tolerance`.
   CONFIRMED-DIVERGENT. The reference compares per COLUMN: squared differences summed over rows
   0-2 of each column <= the equal-vector tolerance squared, and the bottom row is skipped —
   not per cell.
   Single-cell perturbations agree under both rules; cw-math's per-cell rule diverges when the
   bottom row differs or when several cells of one column aggregate past the norm (the test
   covers both). Model kept.

9. **Singular threshold for `invert`**: singular when `|det| <= 1e-12` (or NaN, or an
   overflowing infinite determinant); the matrix is left unchanged. Where:
   `SINGULAR_DETERMINANT_TOLERANCE`, `is_singular_determinant`. Test:
   `matrix_singular_threshold`.
   CONFIRMED-DIVERGENT. Fusion never rejects a singular matrix: the reference invert copies all
   16 result cells (inf/NaN included) and returns true; the kernel inverse applies a
   non-pivoted closed-form path with no singularity check for affine matrices (a pivoted
   alternative with a small pivot guard applies otherwise — algorithm names and guard value in
   the review registry); the reference singular test is not a determinant test (its predicate is
   in the review registry). cw-math's absolute `|det| <= 1e-12` rejection is stricter; kept (the
   cw-compute consumers keep compiling unchanged).

10. **Non-orthogonal coordinate systems** are accepted as given by `setWithCoordinateSystem`,
    and `setToAlignCoordinateSystems` uses the general inverse of the "from" frame (it fails
    only when that frame is singular). Test: `non_orthogonal_coordinate_systems`.
    CONFIRMED-DIVERGENT. The reference coordinate-system setter null-checks its arguments then
    calls the kernel set-coord-system — no axis validation; the coordinate-system getters
    likewise do no validation; the align-coordinate-systems builder null-checks eight args,
    throws per axis on a zero-length axis, then builds `M = M_to · inverse(M_from)` with the
    general inverse — the same formula as cw-math's `to * from.inverse()`. Divergence: the
    reference fails ONLY on zero-length axes; a coplanar-but-nonzero frame yields inf/NaN cells
    from its general inverse, while cw-math's general inverse rejects linearly dependent frames
    with `SingularMatrix`. Model kept.

11. **2D `setToRotateTo` sign**: the unsigned angle, negated when the turn is clockwise; zero
    vectors give the identity. Where: `rotate_to_angle_2d`. Test: `matrix2d_rotate_to_sign`.
    CONFIRMED-DIVERGENT. The reference 2D rotate-to computes the unsigned angle in [0, π],
    negated when cross(from, to) < 0 — cw-math's sign convention matches. Divergence:
    zero-length from/to throw an invalid-argument error in Fusion; cw-math returns the identity.
    Model kept.

12. **3D `setToRotation` with a zero axis** is rejected as an invalid `axis`. Where:
    `Matrix4::rotation`. Test: `rotation_with_zero_axis`.
    CONFIRMED-DIVERGENT. The reference set-to-rotation has NO zero-axis check: the global
    equal-vector tolerance is confirmed as 1e-12; with a zero axis the quaternion is
    (cos(θ/2), 0, 0, 0) and the matrix builder assumes a unit quaternion — the result is the
    EXACT identity rotation, no error. cw-math's `InvalidArgument("axis")` rejection is
    stricter; kept.

13. **Anti-parallel `setToRotateTo` fallback axis** is the arbitrary perpendicular of `from`
    computed from its raw (unnormalised) components. Where: `Matrix4::rotate_to_raw`. Test:
    `rotate_to_fallback_uses_unnormalised_from`.
    MECHANISM CONFIRMED (one disposition — not also a divergence), exact axis not recoverable.
    The reference quaternion constructor takes (from, to, hint): for antiparallel vectors the
    hint is used only if it is not ≈identity and is perpendicular to `from`, else an arbitrary
    perpendicular of `from` normalised iff its length > 1e-12, then a π rotation about that
    axis. The perpendicular helper's body is not recoverable from the available evidence
    (evidence-coverage notes in the review registry). Any perpendicular maps from→to under a
    π rotation but yields a different full matrix; cw-math's raw-component perpendicular is one
    consistent choice. Test un-pinned as an active regression of that choice.

14. **Point transform with a projective bottom row** divides by `w` when `w != 1`. Where:
    `Matrix4::transform_point`, `Matrix3::transform_point`. Test:
    `projective_point_transform`.
    CONFIRMED. The reference point transform multiplies the point as a 4-vector and divides by
    the resulting w — cw-math's `w != 1` guard is the same behaviour (dividing by 1 is identity).

## Bounding boxes

15. **Creating a box with `min > max` on some axis** orders the corners per axis; the min/max
    setters re-order too. Where: `order_corners_2d`, `order_corners_3d`. Test:
    `bounding_box_corner_order`.
    CONFIRMED. The reference bounding-box constructor swaps per axis so min <= max; the default
    constructor is the empty sentinel (min = +DBL_MAX, max = -DBL_MAX); the kernel bound-block
    setter does per-axis min/max selection (order-independent).

16. **3D box `contains`** uses the same exact, boundary-inclusive test as 2D; `intersects` is
    true for touching boxes (both dimensions). Test: `bounding_box_3d_boundaries`.
    CONFIRMED-DIVERGENT (partially unrecoverable). The reference 3D box contains delegates to
    the kernel bound-block contains, which is boundary-inclusive but applies an outer tolerance
    whose value is NOT recoverable (storage and dump-coverage notes in the review registry).
    The reference intersects returns the negated disjoint test. cw-math's exact
    boundary-inclusive rule corresponds to tolerance 0; kept, with the unrecovered tolerance
    noted.

17. **Oriented box**: zero sizes allowed, negative or non-finite rejected
    (`is_valid_obb_size`); length and width directions must be perpendicular under the global
    tolerance, otherwise rejected, not orthogonalised (`obb_directions_perpendicular`); an
    accepted pair that is off a right angle by less than the tolerance is stored with the
    width direction squared up to the length direction; `contains` is exact and
    boundary-inclusive. Test: `oriented_box_rules`.
    CONFIRMED-DIVERGENT. The reference constructor rejects zero-length length/width directions,
    rejects non-perpendicular width directions under the equal-vector tolerance (each vector
    normalised iff its length > 1e-12 — matches cw-math's thresholds exactly), rejects negative
    sizes, allows zero sizes; contains is the strict 3-plane test |signed distance| <= size/2;
    the orientation setter repeats the zero-length and perpendicularity validation. Two concrete
    differences: (1) the reference NORMALISES both directions before storing them, while
    cw-math additionally squares the accepted width up to the length direction — the squaring
    can affect containment as well as direction read-back (a raw near-perpendicular width
    overshoots the 3-plane width test at the corners by length·dot/2); (2) the reference accepts
    positive infinite dimensions at its size checks, while cw-math rejects every non-finite size.
    Model kept; divergences recorded.

## Evaluators

18. **Out-of-range parameters fail** rather than extrapolate (periodic evaluators accept any
    finite parameter), with a relative slack of `1e-10`. Where: `OUT_OF_RANGE_FAILS`,
    `PARAMETER_RANGE_RELATIVE_SLACK`, `check_parameter`. **A batch stops at the first failing
    element** (earlier writes remain; contract stated in the body and in `run_batch`), and an
    empty batch succeeds. Where: `run_batch`, `check_batch`.
    Test: `evaluator_out_of_range_fails`.
    CONFIRMED-DIVERGENT. The reference single-point body checks the curve's own range test and
    throws; the batch bodies validate every parameter in the batch (the same range test per
    element) and an empty batch never validates. The 2D bodies follow the same pattern. Two
    scope notes: the cited range check delegates to the curve's own on-curve test — it
    establishes fail-not-extrapolate but does NOT establish cw-math's relative `1e-10` slack (a
    cw-math design choice); and the reference throw discards every provided batch method's
    output, so its batch publishes nothing on failure, while cw-math's `run_batch` writes each
    successful result directly into the caller's slice and stops at the first error — earlier
    writes remain observable (the sentinel-output test pins this contract). Model kept.

19. **Tangent and curvature conventions**: unit tangent; unit curvature direction toward the
    centre; zero direction and zero curvature on straight pieces; an exactly zero first
    derivative is an error. Where: `curve_curvature`, `CurveEvaluator::tangent`. Test:
    `tangent_and_curvature_conventions`.
    CONFIRMED-DIVERGENT (tangent). The reference tangent returns the RAW first derivative from
    curve evaluation — no normalisation, no zero-derivative error; cw-math's unit tangent +
    `Err(Degenerate)` is stricter. Curvature matches: unsigned |cross(d1, d2)| / |d1|^3 with the
    direction the unit perpendicular toward the centre (from evaluation second derivatives),
    zero on straight pieces. Model kept.

20. **Length between parameters is never negative**, and **parameter at length fails when it
    runs past a bounded end**. Where: `numeric::arc_length`, `numeric::parameter_at_length`.
    Test: `length_sign_and_overrun`.
    PINNED (the bodies did not answer the 3D case). What was checked: the reference
    length-at-parameter validates BOTH parameters with the on-curve test (throwing an
    invalid-argument error per parameter) then delegates to the kernel curve length — both are
    virtual dispatches, so the sign convention of length(from, to) is not statically
    recoverable. Parameter-at-length: the 3D body checks the on-curve test then delegates to the
    kernel's virtual parameter-at-length routine (name and call flag in the review registry) —
    3D overrun behaviour remains unverified; the 2D body DOES clamp:
    when the requested length exceeds the remaining length to a bounded end it returns that end
    (upper/lowerBound) with success, no error. The 2D clamp structure also implies a DIRECTIONAL
    (signed) length: the lower-bound branch compares requested < length(from, lowerBound) and
    clamps, which only makes sense if length(from, lowerBound) is negative for lowerBound < from.
    cw-math's "never negative" + "fail on overrun" likely diverges from the 2D contract, but the
    pin's scenario is a 3D curve whose path has no recoverable behaviour. Pin stands.

21. **Strokes**: the stroker is our own adaptive chord-deviation sampler (midpoint and quarter
    point probes plus an end-tangent test, at most `2^20` chords), so point counts and
    placement will differ from Fusion's; a tolerance of 0 is rejected. Where:
    `numeric::adaptive_strokes`. Test: `strokes_point_counts`.
    PINNED (point count not recoverable). What was checked: the reference stroker rejects
    `tolerance <= 0` with an invalid-argument error in both the 2D and 3D bodies, and validates
    from/to with the on-curve test — cw-math's `Err(InvalidTolerance)` for tol 0 matches. The
    exact point count depends on the kernel sampling, which is virtual and not statically
    recoverable; the pin's 9-point expectation is a cw-math sampler value, not a Fusion value.
    Pin stands.

22. **Surface curvature sign and order**: a surface bending away from its normal has positive
    curvature (cw-math reports `+1/r` for a sphere with outward normals), and "max" is the
    algebraically larger value. Where: `surface_curvature_sign`, `principal_curvatures`. Test:
    `surface_curvature_sign`.
    CONFIRMED-DIVERGENT (mechanism confirmed; parity open; one edge divergence). The reference
    principal-curvature core evaluates the surface with second derivatives and REQUESTS THE
    NORMAL THROUGH SURFACE EVALUATION, negating the normal-curvature quotient — it does NOT
    build an internal cross product (the earlier derivation from an internally constructed
    normal and an inferred geographic parametrisation is WITHDRAWN; the six sphere exports
    remain unconfirmed as a parametrisation source — their names live in the review registry).
    Eigenvalues come from the quadratic formula; the maximum-curvature output is the
    algebraically larger root (a final compare-and-swap promotes the larger); both curvatures
    are written out; the tangent eigenvector is chosen by the better-conditioned candidate and
    normalised with a zero-length guard. Exact sphere and umbilic parity is OPEN pending a
    reference fixture — `+1/r` is cw-math's own convention (sign = -1), and the sphere test is
    kept as a local regression of it, together with the local umbilic fallback (max tangent =
    unit `du`). EDGE DIVERGENCE: at an umbilic both eigenvector candidates can be zero — Fusion
    skips normalisation there while cw-math falls back to du. Model kept.

23. **Iso curves**: `isUDirection = true` means the curve runs along U with V fixed, and
    geometry evaluators do return an (untrimmed) curve. Where: `iso_direction_from_flag`,
    `IsoCurve`. Test: `iso_curve_flag_and_support`.
    CONFIRMED-DIVERGENT (geometry evaluators only). The reference geometry surface evaluator
    validates the surface and then ALWAYS reports no iso curve — there is a single geometry
    implementation (no overrides recorded; body-index evidence in the review registry), and the
    V8 wrapper only marshals arguments.
    The flag semantics are therefore unobservable THROUGH THE GEOMETRY API. The FACE evaluator
    is a SEPARATE implementation that USES the flag: it passes the flag to the topology
    interface's parameter-curve call (true selects the u-parameter line, false the v-parameter
    line), trims curves to the face, and there can be several pieces (on the top XY face of a
    box, true runs along +X and false along +Y). cw-math's true→U mapping already agrees with
    the face behaviour; the divergence is limited to geometry evaluators, where Fusion reports
    no iso curve and cw-math returns the untrimmed curve. Model kept; test un-pinned as its
    regression.

24. **Parameter anomaly array** for a non-periodic direction has length 1 (`[0]`). Where:
    `NOT_PERIODIC_ARRAY_LEN`. Test: `param_anomaly_array_length`.
    CONFIRMED-DIVERGENT. The reference parameter-anomaly export ALWAYS emits fixed 2-element
    arrays: the U and V periodicity arrays are `[period, start]` with sizes always 2; a
    non-periodic direction gets `[0.0, 0.0]` (period 0, start 0), and periodic surfaces fill in
    the period plus the envelope start. cw-math's length-1 convention for non-periodic directions diverges; model
    kept, divergence recorded.

25. **`area` on a geometry (non-face) evaluator fails**. Where: `SurfaceEvaluator::area`.
    Test: `area_on_geometry_evaluator`.
    CONFIRMED. The reference area export ALWAYS throws an error stating that area is only valid
    when the evaluator is associated with a face — area on a generic surface evaluator never
    succeeds in Fusion. The throw is the same contract as cw-math's `Err(NotSupported)`; the
    verbatim reference wording lives in the review registry.

26. **Default surface normal degeneracy**: `du × dv` normalised, failing only when a partial
    is zero or the partials are parallel within a relative `1e-12` (so the result does not
    depend on how the surface is parameterised, and a sphere's pole, where `cos(π/2)` is not
    exactly zero, gets the limit normal). Where: `surface_normal`,
    `SURFACE_NORMAL_RELATIVE_TOLERANCE`. Test: `surface_normal_degeneracy_rule`.
    PINNED (generic rule not recoverable). What was checked: the reference normal export
    null-checks the parameter and delegates to the surface's own evaluation —
    the normal comes from the surface's OWN evaluation, not from a du x dv cross product with a
    tolerance. The sphere's analytic normal path likely never fails at the poles, but the
    generic degenerate-partials case is surface-specific and not statically recoverable;
    cw-math's relative 1e-12 du x dv rule is a design choice with no observed Fusion
    counterpart. Pin stands.

## Previously "not decided here" — now answered

The two open questions previously listed under this heading were answered by this pass:

- Singular `invert`: Fusion reports NO error (it returns the inf/NaN result and true) — item 9.
- Out-of-range cell indices: Fusion performs NO check, so no error code exists — item 7.

The error enum keeps these cases distinct so the API layer can map them; Fusion simply never
produces them.