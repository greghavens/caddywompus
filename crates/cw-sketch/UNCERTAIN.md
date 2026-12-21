# Unconfirmed behavior in cw-sketch

Each item below is the choice the crate makes where the XLayer bodies leave a behaviour open.
Each has a test in `tests/uncertain.rs` marked `#[ignore = "needs differential confirmation"]`
that states what to compare against Fusion.

1. **The `is2D` epsilon.** The point epsilon is verified: the geometry kernel's
   `Point3D::is3D` body reads `1e-6 < |z|`, so a point is 2D when its sketch-space
   z is within `1e-6` of zero, boundary inclusive — `entity::IS_2D_POINT_TOLERANCE`, covered by
   the active unit tests in `entity.rs`. The curve/spline epsilon is a coplanarity test against
   the runtime `getResabs()` value, whose exact magnitude is not visible in the bodies; the
   recorded fixture pins a line as 2D through z = 1.01e-6 and false at z = 1e-5 (the sketch
   feature map). The crate uses `entity::IS_2D_CURVE_TOLERANCE = 1.01e-6` (inclusive) — the
   tightest value consistent with the record; the band between the two recorded values is
   unrecorded. Splines test their control points (the kernel's `Spline3D::is3D` inspects
   control points for every spline, fixed splines included — a fixed spline's curve is its
   NURBS and its stored fit points are inert data). Isolated in `entity.rs`; test
   `is2d_epsilon`.
2. **Legacy text `is2D` is identity equality.** Legacy text tests its placement matrix against
   the identity with exact equality (no tolerance); multi-line and path text instead test plane
   coplanarity with the sketch X-Y plane. Exact equality is the reading of the body, but the
   kernel may compare with a tolerance. Isolated in the text branch of `SketchEntity::is2D`;
   pinned by the ignored unit test `legacy_text_is2d_identity_equality` in `entity.rs` (the
   public API cannot construct text entities).
3. **U-39 — which point the midpoint constraint constrains.** `addByMidpoint` submits a
   midpoint request and a geometric-constraint request for the pair (a point, the new line)
   with internal code `0x1000` (the code `GeometricConstraints.addMidPoint` uses). Which point
   object is constrained — the caller's `SketchPoint` or the newly created middle point — is DT.
   The crate constrains the point at the midpoint's location: the caller's point when the input
   was a handle, a fresh point at the midpoint otherwise. Isolated in the midpoint branch of
   `Sketch::add_line_by_midpoint`; test `midpoint_constraint_target`.
4. **U-41 — an off-circle endPoint.** `SketchArcs::addByCenterStartEnd` with an endPoint not on
   the circle creates a new point on the arc; where exactly is U-41. The crate projects the
   input along the centre→end ray to the radius, and the passed point is not shared by the
   arc. Isolated in the off-circle branch of `Sketch::add_arc_by_center_start_end`; test
   `arc_end_off_circle_projection`.
5. **U-88 — the order of mirror auxiliary points.** `mirror` returns the direct mirrors in
   input order, then every auxiliary `SketchPoint` it created (line endpoints, arc/circle
   centres). The order of the auxiliary points among themselves is U-88; the crate groups them
   per source entity, in input order. Mirror of a spline creates no auxiliary points (the
   crate reflects the control polygon without adding points — registered divergence). Isolated
   in `Sketch::mirror`; tests `mirror_auxiliary_order` and `mirror_spline_no_auxiliary`.
6. **U-32 — the order of split/trim results and the constraint kinds.** `split` returns the
   original (shortened) and the new curve; which comes first is U-32 (the crate returns the
   original first). `trim` returns the kept portions; their order is U-32 (the crate follows
   the boundary order along the curve). The constraints `split`/`trim` submit at the new
   boundary are coincident, tangent or smooth — which kind is U-32 (the crate adds a
   Coincident constraint). Isolated in `Sketch::split` and `Sketch::trim`; test
   `split_result_order_and_constraint`.
7. **Spline splits are a divergence.** Splitting a spline does not keep the original in
   Fusion — two new splines replace it — but the crate builds no splines, so a spline split
   returns an empty result. Isolated in the spline branch of `Sketch::split`; pinned by the
   ignored unit test `spline_split_is_divergence` in `sketch.rs` (the public API has no spline
   creator).
8. **Arc trim boundaries are a divergence.** `trim` computes boundaries from intersections with
   line and circle curves only; an arc target is returned with an empty result (the arc
   boundary computation is not implemented). Isolated in the arc branch of `Sketch::trim`; test
   `arc_trim_is_divergence`.
9. **Mirrored copies get fresh flags.** The exact flag values a mirror copy carries are DT;
   the crate gives copies the fresh-geometry defaults (visible, not fixed, not a reference, not
   construction, not projected) rather than the source's flags. Isolated in
   `Sketch::mirror`; test `mirror_copies_get_fresh_flags`.
10. **Mirror symmetry constraints attach at entity level.** For lines, Fusion's symmetry
    constraints attach to the endpoint `SketchPoint`s; the crate models the pair at entity
    level — the constraint references the original curve and its mirror. Isolated in the
    constraint push in `Sketch::mirror`; test `mirror_symmetry_attaches_to_curves`.
11. **Mirror check message strings.** Every §6.6 mirror check fails the whole call with code 3
    (`BadApiCallError`) and an empty result, but the exact per-check message strings are not
    individually verified; only the null-mirrorLine message (`"Invalid parameter mirrorLine"`)
    follows the layer-wide null-argument pattern. The other checks report the generic
    `"invalid mirror input"` through `SketchError::MirrorInput`. Isolated in
    `SketchError::message`; test `mirror_check_codes_and_messages`.
12. **Unverified internal condition literals.** The `getAcGePoint3D` conversion checks report
    condition strings assembled from the decompiled call (`Xl::Fusion::SketchCurves::
    getAcGePoint3D(...)`); the literal the kernel logs for these is registered here rather than
    verified. Isolated in the `InternalValidation` arms of `SketchError::message`; test
    `get_ac_ge_point3d_condition_literals`.