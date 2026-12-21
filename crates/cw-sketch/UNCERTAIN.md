# Unconfirmed behavior in cw-sketch

Each item below is the choice the crate makes where the XLayer bodies leave a behaviour open, or
a divergence it registers. Items whose behaviour is verified have active regressions; the
remaining choices are pinned by tests marked `#[ignore = "needs differential confirmation"]`
that state what to compare against Fusion.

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
3. **U-39 — which point the midpoint constraint constrains. RESOLVED (verified).** The
   branch condition (X14:105403) keys on the midPoint input's SketchPoint backing: raw input
   → `SKs::AddMidPointRequest` makes a point at the line's middle and constrains it to the new
   line (NaSketch10's own body); a SketchPoint input → the body itself constrains the
   caller's point (:105483–105497). Both branches create a MidPoint constraint with internal
   code `0x1000` (the code `GeometricConstraints.addMidPoint` uses). The crate matches: it
   constrains the point at the midpoint's location — the caller's point when the input was a
   handle, a fresh point otherwise. Active regression `midpoint_constraint_target` in
   `tests/uncertain.rs`.
4. **U-41 — an off-circle endPoint. RESOLVED (verified).** The body builds the circle from
   (centre, normal, |start − centre|), takes its closest point to the given end — the radial
   projection along the centre→end ray — and shares the caller's `SketchPoint` only when the
   computed point equals the given one within the tolerance (X14:42140–42150); otherwise a
   fresh point is created at the projected position. The crate matches. Active regression
   `arc_end_off_circle_projection` in `tests/uncertain.rs`.
5. **U-88 — the order of mirror auxiliary points.** `mirror` returns the direct mirrors in
   input order, then every auxiliary `SketchPoint` it created (line endpoints, arc/circle
   centres, spline fit points, and so on). The order of the auxiliary points among themselves
   is U-88; the crate groups them per source entity, in input order. The per-kind auxiliary
   behaviour is verified (§6.6): a control-point spline mirror creates no auxiliary points (it
   carries no fit points; the crate reflects the control polygon without adding points), while
   a fitted spline's mirror returns the reflected fit points as auxiliary points — the crate
   matches both. Isolated in `Sketch::mirror`; test `mirror_auxiliary_order` (the open order)
   and the ignored in-crate pin `mirror_spline_no_auxiliary` in `sketch.rs` (the public API has
   no spline creator).
6. **U-32 — the order of split/trim results and the constraint kinds.** `split` returns the
   original (shortened) and the new curve; which comes first is U-32 (the crate returns the
   original first). `trim` returns the kept portions; their order is U-32 (the crate follows
   the boundary order along the curve — for a middle cut, the piece at the lower parameter
   first). The constraints `split`/`trim` submit at the new boundary are coincident, tangent or
   smooth — which kind is U-32 (the crate adds Coincident constraints; for a middle cut, each
   kept piece's cut end is tied to the cutter that produced it). Isolated in `Sketch::split`
   and `Sketch::trim`; tests `split_result_order_and_constraint` and
   `trim_result_order_and_constraint`.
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
11. **Mirror check message strings. RESOLVED (verified).** Every §6.6 mirror check fails the
    whole call with code 3 (`BadApiCallError`) and an empty result, and the per-check strings
    are verified verbatim (X14:28575–28853): the null-mirrorLine message is the check-specific
    `"Bad mirrorLine parameter"` — not the layer-wide null-argument pattern — and each other
    check reports its own string through `SketchError::MirrorInput`. The body validates the
    entries in input order before resolving the axis, so a simultaneous entry-and-axis fault
    reports the entry error. Isolated in `SketchError::message`; active regression
    `mirror_check_codes_and_messages` in `tests/uncertain.rs`.
12. **The `getAcGePoint3D` conversion literals. RESOLVED (verified).** The literals the kernel
    logs are verified verbatim per creator: the line creators carry the `Xl::Fusion::` prefix
    (`getAcGePoint3D(startPoint, acStartPoint, &pStartPoint)` and siblings; X14:105164/
    :105196, :105718/:105742), the arc and circle creators omit it and use per-creator
    variable names (`SketchCurves::getAcGePoint3D(centerPoint, geCenterPt, &centerPt)` etc.;
    X14:41961/:41989/:42017, :42507/:42535, :46588). Isolated in the `InternalValidation` arms
    of `SketchError::message`; active regression `get_ac_ge_point3d_condition_literals` drives
    a real creator path (a handle naming a deleted point) in `tests/uncertain.rs`.
13. **Spline trims are a divergence.** `trim` computes boundaries from intersections with line
    and circle curves only: a spline target never finds a boundary, so it is deleted with an
    empty result (the no-intersections case), and a spline as a cutter is ignored. Fusion
    computes spline boundaries and rebuilds the trimmed spline. Isolated in `Sketch::trim` and
    `Sketch::boundaries_for`; pinned by the ignored in-crate test `spline_trim_is_divergence`
    in `sketch.rs` (the public API has no spline creator). The related active test
    `trim_new_kinds_deletes_original_and_returns_empty` covers the ellipse, elliptical-arc and
    conic targets; the arc-target divergence is registered separately (item 8).