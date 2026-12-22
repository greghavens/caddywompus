# cw-math: behaviour confirmed against Fusion (register)

Each item below is a choice this crate made where Fusion's exact behaviour had to be confirmed.
All 26 items were resolved in a static reading pass (December 2026) against the decompiled
evidence tree: XLayer10 (the Xl:: API layer), TypeScript_Core10 (V8 wrappers), acge26 / acge232
(the AcGe kernel), acgex26 / acgex232 (sphere exports), NsTypes10 (Ns::BBox). Addresses use the
underscore form (0x18xx_xxxx); DLL names carry no suffix.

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

Dispositions (one per item): CONFIRMED ×10 (1, 2, 4, 5, 6, 10, 14, 15, 18, 25);
CONFIRMED-DIVERGENT ×12 (3, 7, 8, 9, 11, 12, 16, 17, 19, 22, 23, 24); MECHANISM CONFIRMED ×1
(13); PINNED ×3 (20, 21, 26). Items 20, 21 and 26 keep their `#[ignore]` pins.

## Tolerances

1. **The global geometric tolerance is never changed at run time.** Equal point `1e-10` cm,
   equal vector `1e-12`. Where: `Tolerance::GLOBAL`. Test: `global_tolerance_is_never_changed`.
   CONFIRMED. The AcGeTol ctor (acge26 @0x1800_dcd50) sets equalPoint = 1e-10 and equalVector =
   1e-12; the accessors (acge232 @0x1800_01690 .. @0x1800_016c0) read them back; point equality
   is sum-of-squared-differences <= equalPoint^2 (AcGePoint3d::isEqualTo @0x1800_448a0 /
   @0x1800_e1290) and vector equality @0x1800_4d1c0. No runtime mutation of the global tolerance
   appears in the kernel bodies.

## Points and vectors

2. **Vector `transformBy` ignores translation** (linear part only). Where:
   `Matrix3::transform_vector`, `Matrix4::transform_vector`. Test:
   `vector_transform_ignores_translation`.
   CONFIRMED. AcGeVector3d::transformBy (acge26 @0x1800_4b6a0) applies the linear part only; the
   translation column never touches a vector.

3. **`setWithArray` with the wrong length is rejected** (including arrays that are too long)
   and leaves the object unchanged. Where: `set_with_array` on points, vectors, matrices. Test:
   `set_with_array_lengths`.
   CONFIRMED-DIVERGENT. Fusion rejects only too-SHORT arrays: Matrix3D::setWithArray_raw
   (XLayer10 @0x1801_44fd0) throws "invalid argument cells" only when the array is null or holds
   fewer than 16 values; Point3D::setWithArray_raw (@0x1801_55000) and Vector3D::setWithArray_raw
   (@0x1801_64c80) likewise (null or fewer than 3 -> "invalid argument coordinates"); extra
   values are silently ignored. cw-math also rejects too-long arrays — kept as a stricter
   safe-Rust contract; the too-short half of the pin matches Fusion exactly.

4. **NaN and infinite coordinates are stored as given** (no rejection). Storage is distinct
   from normalisation. Test: `non_finite_inputs_are_stored`.
   CONFIRMED. No storage path rejects non-finite input, and both infinities are preserved as
   given. The reference normalise divides only when |v| > equalVector: a NaN length fails the
   guard and the vector is returned unchanged, but an infinite length passes it and scales the
   vector — an infinite component can become NaN (inf · 0) while finite components are zeroed.
   The test asserts storage and normalisation separately.

## Matrices

5. **`transformBy` order**: `self = M · self` ("apply self, then M"). Where:
   `Matrix4::transform_by`, `Matrix3::transform_by`. Test: `matrix_transform_by_order`.
   CONFIRMED (airtight, assembly-verified). Xl::Matrix3D::transformBy_raw (XLayer10
   @0x1801_45590) computes operator*(arg, self) into the return slot and copies the 8 result
   cells back — pre-multiplication; AcGeMatrix3d::operator* (acge232 @0x1800_3c710) is standard
   row-major L·R.

6. **Array layout**: row-major, column vectors, translation in the last column. Where:
   `as_array` / `from_array`. Test: `matrix_array_layout`.
   CONFIRMED. Cell (r, c) sits at offset r*32 + c*8 (Xl::Matrix3D::getCell_raw @0x1801_43620);
   asArray_raw (@0x1801_43190) emits the same row-major order; translation occupies cells 3/7/11.

7. **`getCell`/`setCell` out of range** fail with an index error. Test:
   `matrix_cell_out_of_range`.
   CONFIRMED-DIVERGENT. Fusion never range-checks a cell: the V8 wrappers (TypeScript_Core10
   getCell @0x1802_a6300, setCell @0x1802_a6f10) validate only argument count and type, and
   Xl::Matrix3D::setCell_raw (@0x1801_44240) does unchecked pointer arithmetic on
   cell0[(col + row*4)*8]. cw-math keeps `IndexOutOfRange` as the safe-Rust equivalent.

8. **`isEqualTo`** compares cell by cell with the equal-vector tolerance (`|Δ| <= 1e-12`).
   Where: `matrix_cells_equal`. Test: `matrix_is_equal_tolerance`.
   CONFIRMED-DIVERGENT. The reference compares per COLUMN: squared differences summed over rows
   0-2 of each column <= equalVector^2, and the bottom row is skipped — not per cell.
   Single-cell perturbations agree under both rules; cw-math's per-cell rule diverges when the
   bottom row differs or when several cells of one column aggregate past the norm (the test
   covers both). Model kept.

9. **Singular threshold for `invert`**: singular when `|det| <= 1e-12` (or NaN, or an
   overflowing infinite determinant); the matrix is left unchanged. Where:
   `SINGULAR_DETERMINANT_TOLERANCE`, `is_singular_determinant`. Test:
   `matrix_singular_threshold`.
   CONFIRMED-DIVERGENT. Fusion never rejects a singular matrix: Xl::Matrix3D::invert_raw
   (XLayer10 @0x1801_438e0) copies all 16 result cells (inf/NaN included) and returns true;
   AcGeMatrix3d::inverse (acge232 @0x1800_3cb20) takes the adjugate/det path with no
   singularity check for affine matrices (Gauss-Jordan with a 1e-10 pivot guard, pivotIndex
   @0x1800_3da50, applies otherwise); isSingular (@0x1800_3d2d0) is a row-parallelism test, not
   a determinant test. cw-math's absolute `|det| <= 1e-12` rejection is stricter; kept (the
   cw-compute consumers keep compiling unchanged).

10. **Non-orthogonal coordinate systems** are accepted as given by `setWithCoordinateSystem`,
    and `setToAlignCoordinateSystems` uses the general inverse of the "from" frame (it fails
    only when that frame is singular). Test: `non_orthogonal_coordinate_systems`.
    CONFIRMED. Xl::Matrix3D::setWithCoordinateSystem_raw (@0x1801_45160) null-checks four args
    then calls AcGeMatrix3d::setCoordSystem (acge26 @0x1800_e7530) — no axis validation;
    getAsCoordinateSystem_raw (@0x1801_43510) -> getCoordSystem (@0x1800_3dd20) — no validation;
    setToAlignCoordinateSystems_raw (@0x1801_442d0) null-checks eight args, throws per axis on a
    zero-length axis (AcGeVector3d::isZeroLength), then AcGeMatrix3d::setToAlignCoordSys
    (@0x1800_3ea20 / acge26 @0x1800_e8200) builds `M = M_to · inverse(M_from)` with the general
    inverse — the same formula as cw-math's `to * from.inverse()`. Caveat: Fusion fails ONLY on
    zero-length axes; a coplanar-but-nonzero frame yields inf/NaN garbage rather than an error.

11. **2D `setToRotateTo` sign**: the unsigned angle, negated when the turn is clockwise; zero
    vectors give the identity. Where: `rotate_to_angle_2d`. Test: `matrix2d_rotate_to_sign`.
    CONFIRMED-DIVERGENT. Xl::Matrix2D::setToRotateTo_raw (XLayer10 @0x1801_42280): the angle is
    AcGeVector2d::angleTo (acge26 @0x1800_4a9b0) in [0, π], negated when cross(from, to) < 0 —
    cw-math's sign convention matches. Divergence: zero-length from/to THROW ("invalid argument
    from" / "invalid argument to") in Fusion; cw-math returns the identity. Model kept.

12. **3D `setToRotation` with a zero axis** is rejected as an invalid `axis`. Where:
    `Matrix4::rotation`. Test: `rotation_with_zero_axis`.
    CONFIRMED-DIVERGENT. AcGeMatrix3d::setToRotation (acge232 @0x1800_3de10; acge26
    @0x1800_e76b0) has NO zero-axis check: DAT_1801_3f0c8 is confirmed as gTol.equalVector =
    1e-12 (assembly comment); with a zero axis the quaternion is (cos(θ/2), 0, 0, 0)
    (AcGeQuaternion::setToAngleAndAxis @0x1800_467f0) and getMatrix (@0x1800_46b40) assumes a
    unit quaternion — the result is the EXACT identity rotation, no error. cw-math's
    `InvalidArgument("axis")` rejection is stricter; kept.

13. **Anti-parallel `setToRotateTo` fallback axis** is the arbitrary perpendicular of `from`
    computed from its raw (unnormalised) components. Where: `Matrix4::rotate_to_raw`. Test:
    `rotate_to_fallback_uses_unnormalised_from`.
    MECHANISM CONFIRMED (one disposition — not also a divergence), exact axis not recoverable.
    AcGeQuaternion(from, to, hint) (acge26
    @0x1800_46110): for antiparallel vectors the hint is used only if it is not ≈identity and is
    perpendicular to `from`, else gOrthoVector(from) normalised iff |o| > 1e-12, then
    setToAngleAndAxis(π, axis). The gOrthoVector body is not recoverable (link-time pointer slots
    0x1801_3f0f8 / 0x1801_650f0; target not among the recovered bodies; .data bytes absent). Any
    perpendicular maps from→to under a π rotation but yields a different full matrix; cw-math's
    raw-component perpendicular is one consistent choice. Test un-pinned as an active regression
    of that choice.

14. **Point transform with a projective bottom row** divides by `w` when `w != 1`. Where:
    `Matrix4::transform_point`, `Matrix3::transform_point`. Test:
    `projective_point_transform`.
    CONFIRMED. AcGePoint3d::transformBy (acge26 @0x1800_440b0) multiplies the point as a
    4-vector and divides by the resulting w (setToProduct @0x1800_440c0) — cw-math's `w != 1`
    guard is the same behaviour (dividing by 1 is identity).

## Bounding boxes

15. **Creating a box with `min > max` on some axis** orders the corners per axis; the min/max
    setters re-order too. Where: `order_corners_2d`, `order_corners_3d`. Test:
    `bounding_box_corner_order`.
    CONFIRMED. The Ns::BBox(min, max) ctor (NsTypes10 @0x1800_d97d0) swaps per axis so min <=
    max; the default ctor (@0x1800_d9870) is the empty sentinel (min = +DBL_MAX, max = -DBL_MAX);
    AcGeImpBoundBlock3d::set (acge26 @0x1800_d6ab0) does per-axis min/max selection
    (order-independent).

16. **3D box `contains`** uses the same exact, boundary-inclusive test as 2D; `intersects` is
    true for touching boxes (both dimensions). Test: `bounding_box_3d_boundaries`.
    CONFIRMED-DIVERGENT (partially unrecoverable). Xl::BoundingBox3D::contains_raw (XLayer10
    @0x1801_1d070) delegates to Ns::BBox::contains (@0x1800_da280), which is boundary-inclusive
    but applies an outer tolerance held in DAT_1801_c8aa8 — the value is NOT recoverable (the
    repair dump is .text only; no .rdata/.data bytes). intersects_raw (@0x1801_1d900) returns
    `!AcGeImpBoundBlock3d::isDisjoint` (@0x1800_d8380). cw-math's exact boundary-inclusive rule
    corresponds to tolerance 0; kept, with the unrecovered tolerance noted.

17. **Oriented box**: zero sizes allowed, negative or non-finite rejected
    (`is_valid_obb_size`); length and width directions must be perpendicular under the global
    tolerance, otherwise rejected, not orthogonalised (`obb_directions_perpendicular`); an
    accepted pair that is off a right angle by less than the tolerance is stored with the
    width direction squared up to the length direction; `contains` is exact and
    boundary-inclusive. Test: `oriented_box_rules`.
    CONFIRMED-DIVERGENT. The reference constructor rejects zero-length length/width directions,
    rejects non-perpendicular width directions under the equal-vector tolerance (each vector
    normalised iff its length > 1e-12 — matches cw-math's thresholds exactly), rejects negative
    sizes, allows zero sizes; contains is the strict 3-plane test |signedDistance| <= size/2;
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
    `PARAMETER_RANGE_RELATIVE_SLACK`, `check_parameter`. **A batch fails as a whole** on the
    first failing element, and an empty batch succeeds. Where: `run_batch`, `check_batch`.
    Test: `evaluator_out_of_range_fails`.
    CONFIRMED. The reference single-point body checks the curve's own range test and throws; the
    batch bodies validate every parameter in the batch (the same range test per element) and an
    empty batch never validates. The 2D bodies follow the same pattern. Two scope notes: the
    cited range check delegates to the curve's own on-curve test — it establishes
    fail-not-extrapolate but does NOT establish cw-math's relative `1e-10` slack (a cw-math
    design choice); and because the reference throw discards every provided batch method's
    output, its batch is all-or-nothing, while cw-math's `run_batch` writes each successful
    result directly into the caller's slice and stops at the first error — earlier writes remain
    observable (the sentinel-output test pins this contract).

19. **Tangent and curvature conventions**: unit tangent; unit curvature direction toward the
    centre; zero direction and zero curvature on straight pieces; an exactly zero first
    derivative is an error. Where: `curve_curvature`, `CurveEvaluator::tangent`. Test:
    `tangent_and_curvature_conventions`.
    CONFIRMED-DIVERGENT (tangent). getTangent (XLayer10 2D @0x1801_28790, 3D @0x1801_2c5e0)
    returns the RAW first derivative from evalPoint — no normalisation, no zero-derivative error;
    cw-math's unit tangent + `Err(Degenerate)` is stricter. Curvature matches: unsigned
    |cross(d1, d2)| / |d1|^3 with the direction the unit perpendicular toward the centre (from
    evalPoint second derivatives), zero on straight pieces. Model kept.

20. **Length between parameters is never negative**, and **parameter at length fails when it
    runs past a bounded end**. Where: `numeric::arc_length`, `numeric::parameter_at_length`.
    Test: `length_sign_and_overrun`.
    PINNED (the bodies did not answer the 3D case). What was checked: getLengthAtParameter
    (3D @0x1801_2ae90, 2D @0x1801_26f70) validates BOTH parameters with isOn (throws "invalid
    argument fromParameter" / "toParameter") then delegates to AcGeCurve3d::length /
    AcGeCurve2d::length — both are pure virtual dispatch handles (acge26 @0x1800_ebc90 /
    @0x1800_ec8f0), so the sign convention of length(from, to) is not statically recoverable.
    getParameterAtLength: the 3D body (@0x1801_2b030) checks isOn(fromParameter) then delegates to
    the virtual paramAtLength (flag true) — overrun behaviour unrecoverable; the 2D body
    (@0x1801_27110) DOES clamp: when the requested length exceeds the remaining length to a
    bounded end it returns that end (upper/lowerBound) with success, no error. The 2D clamp
    structure also implies a DIRECTIONAL (signed) length: the lower-bound branch compares
    requested < length(from, lowerBound) and clamps, which only makes sense if length(from,
    lowerBound) is negative for lowerBound < from. cw-math's "never negative" + "fail on
    overrun" likely diverges from the 2D contract, but the pin's scenario is a 3D curve whose
    path has no recoverable behaviour. Pin stands.

21. **Strokes**: the stroker is our own adaptive chord-deviation sampler (midpoint and quarter
    point probes plus an end-tangent test, at most `2^20` chords), so point counts and
    placement will differ from Fusion's; a tolerance of 0 is rejected. Where:
    `numeric::adaptive_strokes`. Test: `strokes_point_counts`.
    PINNED (point count not recoverable). What was checked: getStrokes rejects
    `tolerance <= 0` ("invalid argument tolerance") in both Xl::CurveEvaluator3D::getStrokes_raw
    (@0x1801_2c2a0) and Xl::CurveEvaluator2D::getStrokes_raw (@0x1801_28450), and validates
    from/to with isOn — cw-math's `Err(InvalidTolerance)` for tol 0 matches. The exact point
    count depends on the kernel sampling (AcGeCurve::getSamplePoints), which is virtual and not
    statically recoverable; the pin's 9-point expectation is a cw-math sampler value, not a
    Fusion value. Pin stands.

22. **Surface curvature sign and order**: a surface bending away from its normal has positive
    curvature (a sphere with outward normals reports `+1/r`), and "max" is the algebraically
    larger value. Where: `surface_curvature_sign`, `principal_curvatures`. Test:
    `surface_curvature_sign`.
    CONFIRMED-DIVERGENT (mechanism confirmed; parity open; one edge divergence). The reference
    principal-curvature core evaluates the surface with second derivatives and REQUESTS THE
    NORMAL THROUGH SURFACE EVALUATION, negating the normal-curvature quotient — it does NOT
    build an internal cross product (the earlier derivation from an internally constructed
    normal and an inferred geographic parametrisation is WITHDRAWN; the sphere exports
    northAxis / northPole / southPole / refAxis / anglesInU / anglesInV remain unconfirmed as a
    parametrisation source). Eigenvalues come from the quadratic formula; maxCurvature is the
    algebraically larger root (a final compare-and-swap promotes the larger); both curvatures
    are written out; the tangent eigenvector is chosen by the better-conditioned candidate and
    normalised with a zero-length guard. Exact sphere and umbilic parity is OPEN pending a
    reference fixture — the sphere assertion in the test is kept as a local regression of
    cw-math's own convention (sign = -1, `+1/r` for an outward-normalled sphere). EDGE
    DIVERGENCE: at an umbilic both eigenvector candidates can be zero — Fusion skips
    normalisation there while cw-math falls back to du. Model kept.

23. **Iso curves**: `isUDirection = true` means the curve runs along U with V fixed, and
    geometry evaluators do return an (untrimmed) curve. Where: `iso_direction_from_flag`,
    `IsoCurve`. Test: `iso_curve_flag_and_support`.
    CONFIRMED-DIVERGENT (geometry evaluators only). The reference geometry surface evaluator
    validates the surface and then ALWAYS reports no iso curve — there is a single geometry
    implementation (no overrides in the body index), and the V8 wrapper only marshals arguments.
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
    CONFIRMED-DIVERGENT. Xl::SurfaceEvaluator::getParamAnomaly_raw (@0x1801_5cda0) ALWAYS emits
    fixed 2-element arrays: periodicityU/V are `[period, start]` with sizes always 2; a
    non-periodic direction gets `[0.0, 0.0]` (period 0, start 0), and periodic surfaces fill in
    the period plus the envelope start. cw-math's length-1 convention for non-periodic directions
    diverges; model kept, divergence recorded.

25. **`area` on a geometry (non-face) evaluator fails**. Where: `SurfaceEvaluator::area`.
    Test: `area_on_geometry_evaluator`.
    CONFIRMED. Xl::SurfaceEvaluator::area_raw (@0x1801_5a4d0) ALWAYS throws "area is only valid
    when it's associated with BRepFace" — area on a generic surface evaluator never succeeds in
    Fusion. The throw is the same contract as cw-math's `Err(NotSupported)`.

26. **Default surface normal degeneracy**: `du × dv` normalised, failing only when a partial
    is zero or the partials are parallel within a relative `1e-12` (so the result does not
    depend on how the surface is parameterised, and a sphere's pole, where `cos(π/2)` is not
    exactly zero, gets the limit normal). Where: `surface_normal`,
    `SURFACE_NORMAL_RELATIVE_TOLERANCE`. Test: `surface_normal_degeneracy_rule`.
    PINNED (generic rule not recoverable). What was checked:
    Xl::SurfaceEvaluator::getNormalAtParameter_raw (@0x1801_5bfc0) null-checks the parameter and
    delegates to AcGeSurface::evalPoint (acge232 handles @0x1800_48bf0 / @0x1800_48c20 /
    @0x1800_48c60) — the normal comes from the surface's OWN evaluation, not from a du x dv
    cross product with a tolerance. The sphere's analytic normal path likely never fails at the
    poles, but the generic degenerate-partials case is surface-specific and not statically
    recoverable; cw-math's relative 1e-12 du x dv rule is a design choice with no observed
    Fusion counterpart. Pin stands.

## Previously "not decided here" — now answered

The two open questions previously listed under this heading were answered by this pass:

- Singular `invert`: Fusion reports NO error (it returns the inf/NaN result and true) — item 9,
  @0x1801_438e0 / @0x1800_3cb20.
- Out-of-range cell indices: Fusion performs NO check, so no error code exists — item 7,
  @0x1801_44240 / @0x1802_a6300.

The error enum keeps these cases distinct so the API layer can map them; Fusion simply never
produces them.