# cw-math: behaviour not yet confirmed against Fusion

Each item below is a choice this crate made where Fusion's exact behaviour is not yet
confirmed. Every choice lives in one named function or constant (listed per item), and each
has a matching ignored test in `tests/differential.rs` that pins the current behaviour and says
what to compare against Fusion. To confirm an item, run the described script in Fusion, then
update the code if needed and remove the `#[ignore]`.

## Tolerances

1. **The global geometric tolerance is never changed at run time.** Equal point `1e-10` cm,
   equal vector `1e-12`. Where: `Tolerance::GLOBAL`. Test: `global_tolerance_is_never_changed`
   (point and vector equality just inside and just outside each threshold).

## Points and vectors

2. **Vector `transformBy` ignores translation** (linear part only). Where:
   `Matrix3::transform_vector`, `Matrix4::transform_vector`. Test:
   `vector_transform_ignores_translation`.
3. **`setWithArray` with the wrong length is rejected** (including arrays that are too long)
   and leaves the object unchanged. Where: `set_with_array` on points, vectors, matrices. Test:
   `set_with_array_lengths`.
4. **NaN and infinite coordinates are stored as given** (no rejection). Test:
   `non_finite_inputs_are_stored`.

## Matrices

5. **`transformBy` order**: `self = M · self` ("apply self, then M"). Where:
   `Matrix4::transform_by`, `Matrix3::transform_by`. Test: `matrix_transform_by_order`.
6. **Array layout**: row-major, column vectors, translation in the last column. Where:
   `as_array` / `from_array`. Test: `matrix_array_layout`.
7. **`getCell`/`setCell` out of range** fail with an index error. Test:
   `matrix_cell_out_of_range`.
8. **`isEqualTo`** compares cell by cell with the equal-vector tolerance (`|Δ| <= 1e-12`).
   Where: `matrix_cells_equal`. Test: `matrix_is_equal_tolerance`.
9. **Singular threshold for `invert`**: singular when `|det| <= 1e-12` (or NaN, or an
   overflowing infinite determinant); the matrix is left unchanged. The threshold is absolute,
   so a uniform scale of `1e-4` in 3D already counts as singular. Where: `SINGULAR_DETERMINANT_TOLERANCE`, `is_singular_determinant`. Test:
   `matrix_singular_threshold`.
10. **Non-orthogonal coordinate systems** are accepted as given by `setWithCoordinateSystem`,
    and `setToAlignCoordinateSystems` uses the general inverse of the "from" frame (it fails
    only when that frame is singular). Test: `non_orthogonal_coordinate_systems`.
11. **2D `setToRotateTo` sign**: the unsigned angle, negated when the turn is clockwise; zero
    vectors give the identity. Where: `rotate_to_angle_2d`. Test: `matrix2d_rotate_to_sign`.
12. **3D `setToRotation` with a zero axis** is rejected as an invalid `axis`. Where:
    `Matrix4::rotation`. Test: `rotation_with_zero_axis`.
13. **Anti-parallel `setToRotateTo` fallback axis** is the arbitrary perpendicular of `from`
    computed from its raw (unnormalised) components. Where: `Matrix4::rotate_to_raw`. Test:
    `rotate_to_fallback_uses_unnormalised_from`.
14. **Point transform with a projective bottom row** divides by `w` when `w != 1`. Where:
    `Matrix4::transform_point`, `Matrix3::transform_point`. Test:
    `projective_point_transform`.

## Bounding boxes

15. **Creating a box with `min > max` on some axis** orders the corners per axis; the min/max
    setters re-order too. Where: `order_corners_2d`, `order_corners_3d`. Test:
    `bounding_box_corner_order`.
16. **3D box `contains`** uses the same exact, boundary-inclusive test as 2D; `intersects` is
    true for touching boxes (both dimensions). Test: `bounding_box_3d_boundaries`.
17. **Oriented box**: zero sizes allowed, negative or non-finite rejected
    (`is_valid_obb_size`); length and width directions must be perpendicular under the global
    tolerance, otherwise rejected, not orthogonalised (`obb_directions_perpendicular`); an
    accepted pair that is off a right angle by less than the tolerance is stored with the
    width direction squared up to the length direction; `contains` is exact and
    boundary-inclusive. Test: `oriented_box_rules`.

## Evaluators

18. **Out-of-range parameters fail** rather than extrapolate (periodic evaluators accept any
    finite parameter), with a relative slack of `1e-10`. Where: `OUT_OF_RANGE_FAILS`,
    `PARAMETER_RANGE_RELATIVE_SLACK`, `check_parameter`. **A batch fails as a whole** on the
    first failing element, and an empty batch succeeds. Where: `run_batch`, `check_batch`.
    Test: `evaluator_out_of_range_fails`.
19. **Tangent and curvature conventions**: unit tangent; unit curvature direction toward the
    centre; zero direction and zero curvature on straight pieces; an exactly zero first
    derivative is an error. Where: `curve_curvature`, `CurveEvaluator::tangent`. Test:
    `tangent_and_curvature_conventions`.
20. **Length between parameters is never negative**, and **parameter at length fails when it
    runs past a bounded end**. Where: `numeric::arc_length`, `numeric::parameter_at_length`.
    Test: `length_sign_and_overrun`.
21. **Strokes**: the stroker is our own adaptive chord-deviation sampler (midpoint and quarter
    point probes plus an end-tangent test, at most `2^20` chords), so point counts and
    placement will differ from Fusion's; a tolerance of 0 is rejected. Where:
    `numeric::adaptive_strokes`. Test: `strokes_point_counts`.
22. **Surface curvature sign and order**: a surface bending away from its normal has positive
    curvature (a sphere with outward normals reports `+1/r`), and "max" is the algebraically
    larger value. Where: `surface_curvature_sign`, `principal_curvatures`. Test:
    `surface_curvature_sign`.
23. **Iso curves**: `isUDirection = true` means the curve runs along U with V fixed, and
    geometry evaluators do return an (untrimmed) curve. Where: `iso_direction_from_flag`,
    `IsoCurve`. Test: `iso_curve_flag_and_support`.
24. **Parameter anomaly array** for a non-periodic direction has length 1 (`[0]`). Where:
    `NOT_PERIODIC_ARRAY_LEN`. Test: `param_anomaly_array_length`.
25. **`area` on a geometry (non-face) evaluator fails**. Where: `SurfaceEvaluator::area`.
    Test: `area_on_geometry_evaluator`.

26. **Default surface normal degeneracy**: `du × dv` normalised, failing only when a partial
    is zero or the partials are parallel within a relative `1e-12` (so the result does not
    depend on how the surface is parameterised, and a sphere's pole, where `cos(π/2)` is not
    exactly zero, gets the limit normal). Where: `surface_normal`,
    `SURFACE_NORMAL_RELATIVE_TOLERANCE`. Test: `surface_normal_degeneracy_rule`.

## Not decided here

- The error code Fusion reports for a singular `invert` and for out-of-range cell indices. The
  error enum keeps these cases distinct so the API layer can map them once confirmed.
