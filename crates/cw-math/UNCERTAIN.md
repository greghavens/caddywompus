# cw-math: behaviour confirmed against Fusion (register)

Each item below is a choice this crate made where Fusion's exact behaviour had to be confirmed.
All 26 items were resolved against the recorded evidence in the review registry; this register
keeps the behavioural contracts.

Status vocabulary:

- **Confirmed** — the recorded evidence matches the model. The test is un-pinned and runs as an
  active regression.
- **Confirmed-divergent** — the recorded evidence settled Fusion's behaviour and it differs from
  the model. The model is kept as the crate's contract; the divergence is recorded here and the
  test runs as an active regression.
- **Mechanism confirmed** — the mechanism is settled from the recorded evidence but a specific
  value Fusion produces is not recoverable; cw-math's choice is a valid instance of the
  mechanism. The test is un-pinned with the caveat recorded.
- **Pinned** — the recorded evidence did not answer the pin's assertion. The `#[ignore]` stands
  and the annotation records what was checked and where.

Dispositions (one per item): CONFIRMED ×8 (1, 2, 4, 5, 6, 14, 15, 25);
CONFIRMED-DIVERGENT ×13 (3, 7, 8, 9, 10, 11, 12, 16, 17, 18, 19, 23, 24); MECHANISM
CONFIRMED ×2 (13, 22); PINNED ×3 (20, 21, 26). Items 20, 21 and 26 keep their `#[ignore]` pins.

## Tolerances

1. **The global geometric tolerance is never changed at run time.** Equal point `1e-10` cm,
   equal vector `1e-12`. Where: `Tolerance::GLOBAL`. Test: `global_tolerance_is_never_changed`.
   CONFIRMED. The reference equal-point tolerance is `1e-10` and the equal-vector tolerance is
   `1e-12`; the recorded 3D point-equality predicate is an inclusive distance comparison — two
   3D points are equal when the Euclidean distance between them is <= the equal-point
   tolerance, boundary inclusive (cw-math computes that boundary as a
   sum-of-squared-differences comparison) — and vector equality uses the equal-vector rule.
   The 2D point predicate is cw-math's contract of the same shape. The evidence lives in the
   review registry.

## Points and vectors

2. **Vector transform ignores translation** (linear part only). Where:
   `Matrix3::transform_vector`, `Matrix4::transform_vector`. Test:
   `vector_transform_ignores_translation`.
   CONFIRMED for 3D: the reference 3D vector transform applies the linear part only; the
   translation column never touches a vector (details in the review registry). The 2D behaviour
   is cw-math's contract: `Vector2` transforms apply the linear part only, kept as a local
   regression of the same shape in the same test.

3. **`set_with_array` with the wrong length is rejected** (including arrays that are too long)
   and leaves the object unchanged. Where: `set_with_array` on points, vectors, matrices. Test:
   `set_with_array_lengths`.
   CONFIRMED-DIVERGENT. For the 3D setters the reference rejects only too-SHORT arrays (details
   in the review registry): the 3D matrix setter throws only when the array is null or holds
   fewer than 16 values; the 3D point and vector setters likewise (null or fewer than 3);
   extra values are silently ignored. cw-math also rejects too-long arrays on every type —
   kept as a stricter safe-Rust contract. The `Vector2` setter and `Matrix4::from_array`
   assertions are cw-math's local contracts of the same rule — the recorded evidence is 3D-only.

4. **NaN and infinite coordinates are stored as given** (no rejection). Storage is distinct
   from normalisation. Test: `non_finite_inputs_are_stored`.
   CONFIRMED. No storage path rejects non-finite input, and both infinities are preserved as
   given (details in the review registry). The guarded normalisation cw-math keeps divides
   only when |v| exceeds the equal-vector tolerance: a
   NaN length fails the guard and the vector is returned unchanged, but an infinite length
   passes it and scales the vector — an infinite component can become NaN (inf · 0) while
   finite components are zeroed.
   The test asserts storage and normalisation separately.

## Matrices

5. **`transform_by` order**: `self = M · self` ("apply self, then M"). Where:
   `Matrix4::transform_by`, `Matrix3::transform_by`. Test: `matrix_transform_by_order`.
   CONFIRMED for 3D: the reference 3D transform returns the composition in the same order —
   `self` applies first, the argument second (details in the review registry); cw-math computes
   the product (argument, self) — pre-multiplication. The 2D `Matrix3::transform_by` order is
   cw-math's contract: the same pre-multiplication, chosen to match the confirmed 3D order.

6. **Array layout**: row-major, column vectors, translation in the last column. Where:
   `as_array` / `from_array`. Test: `matrix_array_layout`.
   CONFIRMED for `Matrix4`: the reference array export emits row-major order with the
   translation at cells 3/7/11 (details in the review registry). The `Matrix3` translation at
   cells 2/5 is not part of the reference statement — it is cw-math's own layout, kept as a
   local regression in `matrix_array_layout`.

7. **`get_cell`/`set_cell` out of range** fail with an index error. Test:
   `matrix_cell_out_of_range`.
   CONFIRMED-DIVERGENT. For the recorded 3D cell operations the evidence records the observed
   absence of a reported error for an out-of-range cell index (details in the review registry).
   cw-math rejects out-of-range cell indices with `IndexOutOfRange` on every matrix type —
   cw-math's own rejection; no 2D reference evidence is recorded, so the `Matrix3` assertions
   are local to cw-math.

8. **`matrix_cells_equal`** compares cell by cell with the equal-vector tolerance (`|Δ| <= 1e-12`).
   Where: `matrix_cells_equal`. Test: `matrix_is_equal_tolerance`.
   CONFIRMED-DIVERGENT. The recorded reference outcomes are that the regression's single
   bottom-row edit (cell `m[3][2]`, delta `5.0e-12`) leaves equality unchanged, and that
   the regression's paired same-column deltas (+`0.9e-12` and −`0.9e-12` in column 1) each
   compare equal on their own yet compare unequal together — outcomes of those particular
   edits, not per-cell rules.
   The named single-cell edits outside the bottom row (the tested `m[0][1]` edits,
   +`0.9e-12` accepted and `1.1e-12` rejected) agree under both rules; cw-math's per-cell
   rule diverges in the tested bottom-row-only and paired same-column cases (the test
   covers both). Model kept.

9. **Singular threshold for `invert`**: singular when `|det| <= 1e-12` (or NaN, or an
   overflowing infinite determinant); the matrix is left unchanged. Where:
   `SINGULAR_DETERMINANT_TOLERANCE`, `is_singular_determinant`. Test:
   `matrix_singular_threshold`.
   CONFIRMED-DIVERGENT. For singular affine 3D matrices Fusion never rejects: the reference
   invert returns the inf/NaN-filled result and true (details in the review registry).
   cw-math's absolute `|det| <= 1e-12`
   rejection is stricter; kept (the cw-compute consumers keep compiling unchanged).

10. **Non-orthogonal coordinate systems** are accepted as given by the coordinate-system
    setter, and the align-coordinate-systems operation uses the inverse of the "from"
    frame (it fails only when that frame is singular). Test: `non_orthogonal_coordinate_systems`.
    CONFIRMED-DIVERGENT. The reference coordinate-system setter accepts a non-orthogonal frame
    without error (details in the review registry); the coordinate-system getters return the
    stored frame without error; the align-coordinate-systems builder throws on a zero-length
    axis, and returns an alignment matrix mapping the "from" frame onto the "to" frame
    (details in the review registry); cw-math computes that matrix as
    `M = M_to · inverse(M_from)` (`to * from.inverse()`). Divergence: the
    reference fails ONLY on zero-length axes; a coplanar-but-nonzero frame yields inf/NaN cells,
    while cw-math's general inverse rejects linearly dependent frames with `SingularMatrix`.
    Model kept.

11. **2D rotate-to sign**: clockwise turns return negative angles (magnitude unsigned); zero
    vectors give the identity. Where: `rotate_to_angle_2d`. Test: `matrix2d_rotate_to_sign`.
    CONFIRMED-DIVERGENT. The reference 2D rotate-to returns negative angles for clockwise
    turns — cw-math's sign convention matches. Divergence:
    zero-length from/to throw an invalid-argument error in Fusion; cw-math returns the identity.
    Model kept.

12. **3D rotation with a zero axis** is rejected as an invalid `axis`. Where:
    `Matrix4::rotation`. Test: `rotation_with_zero_axis`.
    CONFIRMED-DIVERGENT. The reference set-to-rotation yields the EXACT identity rotation for a
    zero axis, no error; the global equal-vector tolerance is confirmed as 1e-12 (details in the
    review registry). cw-math's
    `InvalidArgument("axis")` rejection is stricter; kept.

13. **Anti-parallel rotate-to fallback axis**: cw-math uses the arbitrary perpendicular of
    `from` computed from its raw (unnormalised) components. Where: `Matrix4::rotate_to_raw`.
    Test: `rotate_to_fallback_uses_unnormalised_from`.
    MECHANISM CONFIRMED (one disposition — not also a divergence), exact axis not recoverable.
    For antiparallel vectors the reference rotation is a π rotation about an arbitrary
    perpendicular of `from` (details in the review registry). Any
    perpendicular maps from→to under a π rotation but yields a different full
    matrix;
    cw-math's raw-component perpendicular is one consistent choice. Test un-pinned as an
    active regression of that choice.

14. **Point transform with a projective bottom row** divides by `w` when `w != 1`. Where:
    `Matrix4::transform_point`, `Matrix3::transform_point`. Test:
    `projective_point_transform` (a `Matrix4` fixture with `w = 2`).
    CONFIRMED for 3D: the reference 3D point transform returns the transformed point divided
    by its resulting w component (details in the review registry) — the regression's
    `Matrix4` fixture returns the same divided coordinates in cw-math. The `w != 1` guard is
    a cw-math implementation choice (dividing by 1 is identity).

## Bounding boxes

15. **Creating a box with `min > max` on some axis** orders the corners per axis; the min/max
    setters re-order too. Where: `order_corners_2d`, `order_corners_3d`. Test:
    `bounding_box_corner_order`.
    CONFIRMED for 3D: the reference 3D bounding-box constructor returns the corners ordered per
    axis so min <= max (the default constructor is the empty sentinel: min = +DBL_MAX, max =
    -DBL_MAX), and the reference's 3D bound-setting entry points also return ordered corners
    (details in the review registry). The 2D constructor and setter re-ordering is cw-math's
    contract: the same per-axis rule, kept as a local regression of the same shape in the same
    test.

16. **3D box `contains`** uses the same exact, boundary-inclusive test as 2D; `intersects` is
    true for touching boxes (both dimensions). Test: `bounding_box_3d_boundaries`.
    CONFIRMED-DIVERGENT (partially unrecoverable). The reference 3D box contains is
    boundary-inclusive and admits points slightly beyond the exact bounds (details in the review
    registry). cw-math's exact boundary-inclusive rule corresponds to tolerance 0; kept, with
    the unrecovered tolerance noted. The touching-box `intersects` outcome is cw-math's local
    contract (exact rule, tolerance 0); no reference intersects outcome is recorded.

17. **Oriented box**: zero sizes allowed, negative or non-finite rejected
    (`is_valid_obb_size`); length and width directions must be perpendicular under the global
    tolerance, otherwise rejected, not orthogonalised (`obb_directions_perpendicular`); an
    accepted pair that is off a right angle by less than the tolerance is stored with the
    width direction squared up to the length direction; `contains` is exact and
    boundary-inclusive. Test: `oriented_box_rules`.
    CONFIRMED-DIVERGENT. The reference constructor rejects zero-length length/width directions,
    accepts the tested perpendicular pair and the tested near-perpendicular width direction,
    rejects the tested width direction further off a right angle than the accepted
    near-perpendicular one (details in the review registry), rejects negative sizes, allows
    zero sizes; the recorded contains outcomes are that the tested point exactly on a face was
    contained and the tested point just beyond the bound was not (details in the review
    registry). cw-math's local checks
    are a dot-product test (`|dot| <= 1e-12`) and |signed distance| <= size/2; the orientation
    setter rejects zero-length and non-perpendicular directions again. Two concrete differences:
    (1) the reference's direction read-back is
    normalised (details in the review registry), while cw-math additionally squares the
    accepted width up to the length direction — the squaring
    can affect containment as well as direction read-back (a raw near-perpendicular width
    overshoots the width test at the corners by length·dot/2); (2) the reference accepts
    positive infinite dimensions, while cw-math rejects every non-finite size.
    Model kept; divergences recorded.

## Evaluators

18. **Out-of-range parameters fail** rather than extrapolate (periodic evaluators accept any
    finite parameter), with a relative slack of `1e-10`. Where: `OUT_OF_RANGE_FAILS`,
    `PARAMETER_RANGE_RELATIVE_SLACK`, `check_parameter`. **A batch stops at the first failing
    element** (earlier writes remain; contract stated in the body and in `run_batch`), and an
    empty batch succeeds. Where: `run_batch`, `check_batch`.
    Test: `evaluator_out_of_range_fails`.
    CONFIRMED-DIVERGENT. The reference single-point evaluation throws on an out-of-range
    parameter; the batch evaluation throws on any out-of-range parameter and publishes nothing,
    and an empty batch succeeds. The 2D evaluation follows the same pattern (details in the
    review registry). Two scope notes: the cited behaviour establishes fail-not-extrapolate
    but does NOT establish cw-math's relative `1e-10` slack (a cw-math design choice); and the
    reference's batch publishes nothing on failure, while cw-math's
    `run_batch` writes each
    successful result directly into the caller's slice and stops at the first error — earlier
    writes remain observable (the sentinel-output test pins this contract). Model kept.

19. **Tangent and curvature conventions**: unit tangent; unit curvature direction toward the
    centre; zero direction and zero curvature on straight pieces; an exactly zero first
    derivative is an error. Where: `curve_curvature`, `CurveEvaluator::tangent`. Test:
    `tangent_and_curvature_conventions`.
    CONFIRMED-DIVERGENT (tangent). The reference tangent output is the RAW first derivative —
    unnormalised, and a zero derivative is not an error; cw-math's unit tangent +
    `Err(Degenerate)` is stricter. Curvature output conventions match: direction is the unit
    perpendicular toward the centre and zero on straight pieces; cw-math's magnitude formula is
    unsigned |cross(d1, d2)| / |d1|^3. Model kept.

20. **Length between parameters is never negative**, and **parameter at length fails when it
    runs past a bounded end**. Where: `numeric::arc_length`, `numeric::parameter_at_length`.
    Test: `length_sign_and_overrun`.
    PINNED (the recorded evidence did not answer the 3D case). What was checked: the reference
    length-at-parameter throws an invalid-argument error per parameter (details in the review
    registry). Unresolved, stated separately: the sign convention of length(from, to) and the
    3D overrun behaviour both remain open. The 2D evaluation DOES clamp:
    when the requested length exceeds the remaining length to a bounded end it returns that end
    (upper or lower bound) with success, no error (details in the review registry).
    cw-math's fail-on-overrun (`Err`) diverges from the observed 2D clamp (the bounded end is
    returned with success); the "never negative" sign rule stays unresolved separately. The
    pin's scenario is a 3D curve whose path has no recoverable behaviour. Pin stands.

21. **Strokes**: the stroker is our own adaptive chord-deviation sampler (midpoint and quarter
    point probes plus an end-tangent test, at most `2^20` chords), so point counts and
    placement are cw-math's sampler values; parity with the reference remains open. Where:
    `numeric::adaptive_strokes`. Test: `strokes_point_counts`.
    PINNED (point count not recoverable). What was checked: the reference stroker rejects
    `tolerance <= 0` with an invalid-argument error in both the 2D and 3D evaluations, and
    rejects invalid from/to parameters (details in the review registry) — cw-math's
    `Err(InvalidTolerance)` for
    tol 0 matches. Both comparisons remain open: the
    exact point count is not recoverable (details in the review registry); the
    pin's 9-point expectation is a cw-math sampler value, not a Fusion value.
    Pin stands.

22. **Surface curvature sign and order**: a surface bending away from its normal has positive
    curvature (cw-math reports `+1/r` for a sphere with outward normals), and "max" is the
    algebraically larger value. Where: `surface_curvature_sign`, `principal_curvatures`. Test:
    `surface_curvature_sign`.
    MECHANISM CONFIRMED (parity open). The
    maximum-curvature output is the algebraically larger of the two curvatures and both
    curvatures are written out (details in the review registry). Exact sphere and
    umbilic parity is OPEN pending a
    reference fixture — `+1/r` is cw-math's own convention (sign = -1), and the sphere test is
    kept as a local regression of it, together with the local umbilic fallback (max tangent =
    unit `du`): whether the reference produces the same outputs at a sphere or an umbilic is the
    open parity question stated above, so the fallback is cw-math's contract pending that
    answer. Model kept.

23. **Iso curves**: the U-direction flag set to true means the curve runs along U with V fixed,
    and geometry evaluators do return an (untrimmed) curve. Where: `iso_direction_from_flag`,
    `IsoCurve`. Test: `iso_curve_flag_and_support`.
    CONFIRMED-DIVERGENT (geometry evaluators only). The reference geometry surface evaluator
    ALWAYS reports no iso curve (details in the review registry).
    The flag semantics are therefore unobservable THROUGH THE GEOMETRY API. The FACE evaluator
    USES the flag: the flag selects the u-parameter line (true) or the v-parameter line (false)
    (details in the review registry), and there can be several
    pieces (on the top XY face of a box,
    true runs along +X and false along +Y). cw-math's true→U mapping already agrees with
    the face behaviour; the divergence is limited to geometry evaluators, where Fusion reports
    no iso curve and cw-math returns the untrimmed curve. Model kept; test un-pinned as its
    regression.

24. **Parameter anomaly array** for a non-periodic direction has length 1 (`[0]`) in cw-math. Where:
    `NOT_PERIODIC_ARRAY_LEN`. Test: `param_anomaly_array_length`.
    CONFIRMED-DIVERGENT. The reference parameter-anomaly export ALWAYS emits fixed 2-element
    arrays: the U and V periodicity arrays are `[period, start]` with sizes always 2; a
    non-periodic direction gets `[0.0, 0.0]` (period 0, start 0), and periodic surfaces fill in
    the period plus the envelope start. cw-math's length-1 convention for non-periodic directions diverges; model
    kept, divergence recorded.

25. **`area` on a geometry (non-face) evaluator fails**. Where: `SurfaceEvaluator::area`.
    Test: `area_on_geometry_evaluator`.
    CONFIRMED. The reference area export ALWAYS throws an error stating that area is only valid
    when the evaluator is associated with a face (details in the review registry) — area on a
    generic surface evaluator never succeeds in Fusion. Both report the operation as
    unsupported on a generic evaluator; cw-math's error is `Err(NotSupported)`.

26. **Default surface normal degeneracy**: `du × dv` normalised, failing only when a partial
    is zero or the partials are parallel within a relative `1e-12` (so the result does not
    depend on how the surface is parameterised, and a sphere's pole, where `cos(π/2)` is not
    exactly zero, gets the limit normal). Where: `surface_normal`,
    `SURFACE_NORMAL_RELATIVE_TOLERANCE`. Test: `surface_normal_degeneracy_rule`.
    PINNED (generic rule not recoverable). What was checked: the reference normal export
    rejects an invalid parameter argument (details in the review registry). Unresolved, stated
    separately: the generic degenerate-partials rule is surface-specific and remains open;
    cw-math's relative 1e-12 du x dv rule is a design choice with no observed Fusion
    counterpart. Pin stands.

## Previously "not decided here" — now answered

The two open questions previously listed under this heading were answered by this pass:

- Singular `invert` (affine 3D): the recorded reference evidence reports NO error for a
  singular affine 3D inversion (it returns the inf/NaN result and true) — item 9.
- Out-of-range cell indices: for the recorded 3D cell operations the evidence records the
  observed absence of an error code — item 7.

`SingularMatrix` and `IndexOutOfRange` are cw-math's local rejections — the reference never
produces these codes in the recorded evidence. The enum keeps the cases distinct, and the
API layer's mapping covers only the two documented shared failure classes (see the `error.rs`
intro).