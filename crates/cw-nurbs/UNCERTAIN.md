# cw-nurbs: behaviour not yet confirmed against Fusion

Each item below is a choice this crate made where Fusion's exact behaviour is not yet
confirmed. Every choice lives in one named constant or function in `src/policy.rs` (or the
place named), and each has a matching ignored test in `tests/uncertain.rs` that pins the
current behaviour and says what to compare against Fusion. To confirm an item, run the
described script in Fusion, update the code if needed and remove the `#[ignore]`.

## Validation

1. **Knot count must be exactly `N + degree + 1`** for a non-periodic curve; Fusion refuses
    a mismatch with `invalid argument controlPoints` (the error names the control-point
    side, not the knots). A periodic curve instead requires exactly `N` knots (`invalid
    argument knots`) — see item 7. This crate refuses any mismatch with
    `invalid argument knots`. Where: `knot_count_accepted`. Test:
    `knot_count_must_be_exact`.
    **Checked (2026-12-21, decompiled):** the API factory validates the count after reading
    all arguments: non-periodic requires `knotCount == pointCount + 1 + degree`, periodic
    requires `knotCount == pointCount`, each refusal throwing the string above (source-line
    order: degree check first, then the periodic count, then the non-periodic count). The
    kernel constructor and its definition-data setter never re-check the count and never
    fail; they accept both a `N + 1` and a `degree + N + 1` knot layout (routed by an
    end-multiplicity guard: fully clamped ends copy directly, anything else is converted
    from the long format).
2. **Knot multiplicity is at most `degree + 1`** (interior and ends); knots must never
    decrease and the parameter range `[knots[degree], knots[N]]` must not be empty. Distinct
    knots must differ by at least the smallest normal number and the whole knot span must be
    finite (narrower gaps cannot be evaluated without overflow). Editing results (insertion,
    refinement, extraction, splitting, elevation, merge) are checked with the same rules and
    refused when they break them. Where: `max_knot_multiplicity`, `knot_gap_is_valid`,
    `basis::knot_vector_is_valid`. Test: `knot_multiplicity_limit_is_degree_plus_one`.
    **Checked (2026-12-21, decompiled):** Fusion enforces NONE of these at construction.
    The API factory only checks the knot count (item 1); the knots are appended one by one
    into a knot vector built with the global knot tolerance, with no monotonicity,
    multiplicity or gap check, and the kernel definition-data setter never refuses. An
    over-multiplicity or decreasing knot vector is accepted and only misbehaves at
    evaluation. This crate keeps the guards above as local policy (the basis recurrence
    divides by the gaps, so subnormal widths overflow), stricter than Fusion.
3. **Degree range 1 to 25**, and the degree must be below the control-point count
    (`invalid argument degree`). Where: `MIN_DEGREE`, `MAX_DEGREE`. Test: `degree_range`.
    **Checked (2026-12-21, decompiled):** Fusion refuses only `degree < 1`
    (`invalid argument degree`). No upper bound and no degree-versus-point-count check
    exists in the API factory or the kernel construction chain — degrees above 25 and
    degree ≥ N are accepted (with the correct knot count). This crate keeps `MAX_DEGREE`
    (25, sizing the basis buffers) and the degree-below-N rule as local policy.
4. **Weights must be finite and strictly positive**, and the largest at most `1e300` times
    the smallest (`invalid argument weights`). Weights are kept as given; evaluation rescales
    extreme weights (largest outside `[2^-256, 2^256]`) by an exact power of two, which does
    not change the geometry. Where: `weight_is_valid`, `MAX_WEIGHT_RATIO`,
    `weights_are_valid`, `weight_scale`. Test: `non_positive_weights_are_rejected`.
    **Checked (2026-12-21, decompiled):** Fusion never inspects weight VALUES at
    construction — the only weight checks are "the optional weights array, if given, is a
    non-null double array" and "its length equals the control-point count"
    (`invalid argument weights`). Zero, negative, non-finite and extreme-ratio weights are
    all accepted. This crate keeps the finiteness/positivity/ratio guards as local policy
    (evaluation rescaling would otherwise produce non-finite homogeneous points).
5. **Non-finite control-point coordinates are rejected** (`invalid argument controlPoints`),
    as are fewer than two control points. Test: `non_finite_control_points_are_rejected`.
    **Checked (2026-12-21, decompiled):** Fusion checks only that the control-point array
    exists, is a base array, and every element is a non-null `Point3D` (a null array or
    element throws `invalid argument controlPoints`; a wrong-typed element throws an
    internal-validation error). Coordinates are copied verbatim — NaN/inf pass, and there
    is no minimum point count. This crate keeps the finiteness and `N ≥ 2` guards as local
    policy.
6. **Non-rational data**: `getData` returns empty weights for a non-rational curve; `set`
   with `isRational = false` ignores the weights argument; a curve created with weights is
   rational even when all weights are equal. Where:
   `SET_IGNORES_WEIGHTS_WHEN_NON_RATIONAL`, `RATIONAL_MEANS_HAS_WEIGHTS`. Test:
   `non_rational_get_data_and_set_weights`.
   **Checked (2026-12-21, decompiled):** all three behaviours are confirmed. `getData`
   reports the weights array only when the curve's stored weight count is non-zero, so a
   non-rational curve comes back with an empty weights array and `isRational = false`. `set`
   reads the weights argument only when the `isRational` flag is true and the weights array
   is non-empty; with `isRational = false` the array is never touched, the weights-count
   check is skipped (so a non-empty or wrong-length array raises no error), and the curve is
   rebuilt through the non-rational kernel constructor. Rationality is a stored flag bit set
   from the *presence* of a weights array, never from the weight values — no code path
   inspects the values — so a curve created with weights is rational even when all weights
   are equal, which is exactly the `RATIONAL_MEANS_HAS_WEIGHTS` choice; the non-rational
   `set` ignoring its weights argument is exactly `SET_IGNORES_WEIGHTS_WHEN_NON_RATIONAL`.
   (One nuance: `set` builds a rational curve only when `isRational` is true *and* the
   weights array is non-empty; `isRational = true` with an empty array stays non-rational.)

## Periodic curves and surfaces

7. **Periodic encoding is "wrapped"**: `N + degree + 1` knots, the last `degree` control
   points repeat the first `degree`, the range is `[knots[degree], knots[N]]` and parameters
   outside it wrap. Periodic input that does not wrap is accepted (the flag is kept; it
   evaluates with a jump at the seam, and extracting through the seam keeps that jump as a
   full-multiplicity knot). The alternative Fusion might use is the unwrapped form with
   `N + 1` knots. Where:
   `PERIODIC_REQUIRES_WRAPPED_POINTS` and the curve/surface documentation. Test:
   `periodic_encoding_is_wrapped`.
   **Checked (2026-12-21, decompiled):** Fusion's API-level periodic creation form is
   confirmed and is NEITHER of the two candidates above: a periodic curve is created with
   exactly N points and N knots (the compact knot-periodic layout), and Fusion applies no
   wrap check and no multiplicity/monotonicity check on the periodic knots. The kernel
   stores that N-knot layout as-is (it matches neither of the two standard input formats the
   definition-data setter recognises — `N + 1` knots or `N + degree + 1` knots) with a
   periodic flag that drives evaluation wrapping elsewhere; the internal wrap-conversion
   entry point first closes an open curve (hardTrim, then makeClosed when the end points do
   not coincide within the global point tolerance) before setting the periodic flag. The
   crate's knot validation has no periodic special-case, so it requires the full
   `N + degree + 1` knot count for every curve: the wrapped encoding the pin exercises is a
   local representation choice, not the layout Fusion's create entry points accept. Both
   sides agree that periodic input that does not wrap is accepted, which is the part the pin
   asserts.
8. **Knot insertion, refinement, removal and degree elevation on a periodic curve or
   direction give a non-periodic (closed) result** with the same range and shape. An edit
   that changes nothing (no knot inserted or removed) keeps the curve periodic. Test:
   `editing_a_periodic_curve_drops_periodicity`.
   **Checked (2026-12-21, decompiled):** periodicity in the kernel is a stored flag (a
   `PeriodicFormat` bit read back by `getPeriodicity`), not a property of the knot layout.
   One periodicity setter drives it: making a curve periodic first closes it and validates
   that the control points repeat with the wrap period (any mismatching pair refuses the
   change), then stores a wrap/count field and sets the flag; making it non-periodic is a
   structural unwrap back to the clamped form, not a bare flag clear. The edit ops differ.
   `insertKnot` keeps periodicity unless the insertion would push the knot's multiplicity to
   `wrapField + 1` — it then unwraps and clamps the count to fit — and it first wraps a
   parameter past the last knot back to the first knot. The knot-removal ops are guarded on
   the periodic flag and are a NO-OP on a periodic curve. Degree elevation, hard trim,
   regenerate-with-kinks and interval changes always drop periodicity when the flag is set.
   The crate's uniform "any effective edit drops periodicity" matches Fusion on degree
   elevation and on no-op edits (which keep the curve) but is a local simplification for
   insertion/refinement (Fusion keeps periodicity through a plain interior insert) and for
   removal (Fusion removes nothing from a periodic curve). The pin asserts the crate's
   uniform drop, so it stays ignored.

## Closure and properties

9. **`isClosed` compares the end points with the global point tolerance** (`1e-10` cm), and a
   periodic curve is always closed. The surface Closed property compares the boundary iso
   curves with the same tolerance at `2 · degree + 3` samples in every knot span of the
   other direction (enough to bound their polynomial difference per span). Where:
   `closure_tolerance`.
   Test: `is_closed_uses_the_global_point_tolerance`.
   **Checked (2026-12-21, decompiled):** the curve rule is confirmed exactly. The API
   passes the global tolerance reference (not a caller-supplied one) into the shared
   spline-ent `isClosed`, which (1) returns true immediately when the curve is periodic —
   the periodicity flag is the same bit the periodic constructors set — and (2) otherwise
   compares the evaluated start and end points with point equality: the sum of squared
   coordinate differences is at most the squared tolerance, so a gap of 0.9e-10 is closed
   and 1.1e-10 is not (the relative-tolerance mode of the tolerance object scales the
   threshold by the point magnitudes; the default absolute tolerance is 1e-10). An
   unwrapped-periodic storage layout gets one extra comparison of the first against the
   last control point when the end knot multiplicities reach the curve order. The surface
   Closed check uses the same tolerance mechanism but a different algorithm (envelope
   flags plus two evaluated-point comparisons); the crate's per-span iso-curve sampling at
   `2 · degree + 3` points is local policy for detecting the coincidence reliably, and
   Fusion's exact surface-Closed derivation is only partially confirmed.
10. **Surface properties**: on input only the four defined bits are allowed and Open and
    Closed may not both be set; Periodic makes the direction periodic, the other flags are
    descriptive. On output exactly one of Open, Closed, Periodic is reported, plus Rational
    when the surface has weights. An invalid `propertiesU` is reported as
    `invalid argument PropertiesV` (only the V spelling is documented; a U spelling is not
    confirmed). Where:
    `properties_input_valid`, `output_properties`, `PROPERTIES_U_ERROR_NAME`. Test:
    `surface_properties`.
    **Checked (2026-12-21, decompiled):** partially confirmed. The modern surface factory
    packs per-direction `propertiesU` / `propertiesV` arguments (argument names confirmed;
    the dispatched validation body is not in the corpus). The legacy surface setter accepts
    ANY input bits — no undefined-bit rejection, no Open+Closed rejection, no failure path —
    and forces only one implication: Periodic input (bit 0x4) makes the direction Closed
    (bit 0x2 set). So the crate's strict input validation is local policy, kept. The
    legacy output bitmask uses exactly the crate's four values (Open=1, Closed=2,
    Periodic=4, Rational=8) and reports Rational as a separate OR-in bit — but it reports
    Closed|Periodic together when both hold, while the crate reports Periodic alone
    (priority periodic > closed > open); a local simplification, kept. The `PropertiesV`
    error-name spelling appears in NO string table in the corpus and stays unconfirmed;
    the crate reports `PropertiesV` for both directions. The pin stays ignored (its
    rejection cases and error name are crate-local).
11. **Surface control points are U-major** (`i * countV + j`: all V for the first U, then the
    next U). Where: `surface_point_index`. Test: `surface_control_points_are_u_major`.
    **Checked (2026-12-21, decompiled):** confirmed. The kernel surface's control-point
    getter walks the flat array with U as the outer loop and V as the inner one, indexing
    `point[u · countV + v]` and emitting the points in that order; the legacy surface setters
    memcpy the caller's flat `countU · countV` array verbatim with no reordering. (Caveat:
    this is the legacy modeler kernel path — the modern API's boundary interpretation is not
    independently confirmed, but the kernel is the geometry authority.) The crate's
    `surface_point_index(i, j, count_v)` is exactly this index; the pin is un-ignored.

## Editing

12. **`merge`** (Fusion's `join`): a periodic input makes the merge a no-op — `this` is
    returned unchanged. Otherwise both curves are clamped and brought to the higher degree;
    the second curve's leading `degree + 1` knots are dropped and the rest shifted so its
    first knot is the first curve's last knot; all control points are kept, giving a junction
    knot of multiplicity `degree + 1`. The junction knot then loses AT MOST ONE copy, and only
    when the curves meet there: the left and right limit positions at the junction are
    compared within `1e-10` cm. Ends that are apart are not moved, so the result jumps at the
    junction and the junction keeps its full multiplicity. Weights are unified when only one
    curve is rational (a common rescaling that keeps the shape). Where:
    `merge_removal_tolerance`. Test: `merge_keeps_gap_and_removes_junction_knots`.
    **Checked (2026-12-21, decompiled):** the public `join` copies this curve and joins the
    copy with the argument (a non-NURBS argument falls back to the base-curve join), so both
    inputs are left untouched. The worker `joinWith` first returns `this` unchanged when
    either input is periodic — the same periodicity flag bit the periodic constructors set.
    It then compares this curve's end point with the other's start point within the caller
    tolerance, but does not enforce the gap and does not move either end. Both curves are
    hard-trimmed to their domains; the lower degree is elevated (which keeps the end control
    points); knots are concatenated with the second curve's leading `degree + 1` knots
    dropped and the rest shifted to meet the first curve's last knot, and all control points
    are kept (weights appended only when the result is rational). Rationality is unified by
    giving one curve uniform weights equal to the other's junction weight, or by rescaling
    one curve's weights by the junction weight ratio — either way a common factor that
    leaves both shapes unchanged. Then `removeKnot` is called exactly once on the junction
    knot with the global tolerance: it first reduces the knot's multiplicity to `degree + 1`
    (a no-op here — the merged junction already has that multiplicity), then removes at most
    one copy, and only when the junction's left and right limit positions agree within the
    equal-point tolerance (1e-10, possibly scaled by the tangent magnitudes). So a merge
    removes 0 or 1 junction copies regardless of degree. The crate now matches: `merge`
    returns `this` unchanged for a periodic input and otherwise removes at most one junction
    copy behind an end-point-meets check; the former "remove up to `degree + 1` times" policy
    (`merge_max_junction_removals`) is removed.
13. **Evaluation at an interior knot of multiplicity `degree + 1`** (a jump) uses the piece to
    the right (the evaluation is right-continuous at interior knots). Where:
    `basis::find_span`. Test:
    `interior_knot_of_full_multiplicity_evaluates_from_the_right`.
    **Checked (2026-12-21, decompiled):** confirmed exactly. `evalPoint` first brings the
    parameter to the domain, then builds its evaluation data through the knot vector's
    `getInterval`: a binary search for the span with `knots[i] <= t < knots[i + 1]`, searched
    over `[degree, knotCount)` (the same range the crate's `find_span` uses), landing on the
    LAST occurrence of a repeated knot. The evaluation data is built over that half-open span,
    so at a jump the value comes from the right piece. The crate's `find_span` binary-searches
    the same half-open invariant and therefore agrees; the pin is un-ignored. (Fusion nudges a
    parameter at the DOMAIN END inward by a tiny amount instead of special-casing it; the crate
    evaluates the end parameter exactly at the last span — same endpoint value, a representation
    detail only.)
14. **`extract`**: a reversed or empty range on a non-periodic curve fails with
    `invalid argument endParam`; parameters outside the range (beyond the evaluator slack)
    fail with `startParam` / `endParam`; on a periodic curve both wrap and an end at or before
    the start runs through the seam. The result is clamped and keeps the original parameter
    values. Where: `EXTRACT_REVERSED_RANGE_FAILS`. Test: `extract_rules`.
    **Checked (2026-12-21, decompiled):** the kernel trim worker `hardTrimByParams` confirms
    the mechanics: it first brings both parameters into bounds — on a periodic curve by
    repeatedly adding or subtracting the period until inside the domain (with a slack of
    `5 · eps · |end|` at the boundary), on a non-periodic curve not at all — then, for each
    side whose parameter differs from the domain end knot by more than the curve tolerance,
    inserts a knot of multiplicity `degree + 1` at that parameter and truncates the knots,
    control points and weights there. So a trim result is clamped and keeps the original
    parameter values (no reparameterization), and a physical trim drops periodicity (it calls
    the non-periodic setter when the flag is set); when both parameters already sit at the
    domain ends within tolerance only the recorded interval is reset. The worker has NO
    failure path: a reversed range truncates to a degenerate result, and out-of-range
    parameters pass through. The two error codes are this crate's validation layer, which
    rejects those cases before trimming (its acceptance window is a relative slack of
    `1e-10` on the range ends; Fusion's evaluator-side analogues are an inward nudge of
    domain-end parameters by at most `1e-8` and the periodic wrap slack above — neither is a
    validation failure). The pin is un-ignored.
15. **`reverse` keeps the parameter range**: knot `k` becomes `start + end − k`. Where:
    `reversed_knot`. Test: `reverse_keeps_the_parameter_range`.
    **Checked (2026-12-21, decompiled):** confirmed exactly for the pinned case. The curve's
    `reverseParam` rewrites the knots incrementally — `knots[i] = knots[i−1] + (old[count−i] −
    old[count−i−1])` over a copy of the original knots — which telescopes to
    `new[i] = (old[0] + old[count−1]) − old[count−1−i]`, i.e. `k → start + end − k` over the
    reversed array; the first knot is left untouched, which equals `start` for a clamped
    curve. Control points are reversed in place, and weights are reversed too when the curve
    is rational; the evaluation data is dropped and fit data rebuilt. The standalone knot
    vector method does the same mapping directly (reverse the array, then `k → first + last −
    k`). The crate matches: `reversed_knot(start, end, k)` is `start + end − k` applied to
    the reversed knots, with points and weights reversed. Two notes: a periodic curve gets an
    extra re-wrap rotation of the points (rotate left by the degree) in Fusion, which the
    crate does not model — its reverse is confirmed for non-periodic curves only; and for an
    UNclamped curve the two differ on the outermost knots (Fusion keeps the full knot span
    and leaves the first knot fixed, the crate maps every knot through `start + end − k`,
    preserving the domain), which the pinned claim does not cover. The pin is un-ignored.

## Conversions

16. **Arcs, circles and ellipses** convert to rational quadratics with one segment per started
    quarter turn, interior knots of multiplicity 2 over `[0, 1]`, and middle weights
    `cos(Δθ / 2)`. Where: `CONIC_KNOTS_NORMALISED`, `convert::elliptical_arc`. Test:
    `conic_conversion_layout`.
    **Checked (2026-12-21, decompiled):** the layout is confirmed except for the knot range.
    Fusion's `asNurbsCurve` builds a degree-2 rational quadratic with one segment per started
    quarter turn (segment count 1/2/3/4 at the π/2, π, 3π/2 sweep thresholds), interior knots of
    multiplicity 2, end weights 1 and middle weights `cos(Δθ / 2)` (Δθ = per-segment sweep); a
    full circle (0..2π) yields 9 control points and 12 knots, matching `convert::elliptical_arc`
    and `circular_arc`. The one divergence is the knot range: Fusion's knots lie over the arc's
    raw angular range `[start_angle, end_angle]` (plus a base offset that is zero by default),
    **not** `[0, 1]` — the kernel writes the angle range directly, the geometric transform and
    the interval setter never touch the knots, and the API exposes `knotAt` verbatim. This crate
    instead normalises the knots to `[0, 1]` (`CONIC_KNOTS_NORMALISED = true`), a documented
    representation choice; the asserted knots `[0,0,0,0.5,0.5,1,1,1]` are this crate's layout,
    while Fusion returns `[0,0,0,π/2,π/2,π,π,π]` for the same 0..π arc. Degree, segment count,
    knot multiplicity, weights and point counts all match.
17. **Polylines** convert to degree-1 curves parameterised by accumulated chord length: the
    knots are `[0, 0, c₁, c₁ + c₂, …, T, T]` with `cᵢ = ‖Pᵢ − Pᵢ₋₁‖` and total chord `T` —
    `N + 2` knots for `N` points, both ends doubled. Fusion's `asNurbsCurve` returns a curve
    geometrically identical to the polyline; an ordinary (non-periodic-marked) polyline's
    degree-1 conversion always produces this clamped form. Where: `convert::polyline`. Test:
    `polyline_conversion_uses_chord_length_knots`.
    **Checked (2026-12-21, decompiled):** Fusion's public polyline→NURBS constructor (degree,
    polyline, periodicity flag) builds the knot vector inline from the polyline's own knot
    vector — the cumulative chord length the polyline computes for itself: the first and last
    `degree + 1` knots duplicate `0` and the total chord `T`, and the interior knots are
    sliding averages of `degree` consecutive accumulated-chord knots (Greville abscissae), so
    at degree 1 this reduces to pure chord-length parameterisation, not the vertex index. The
    2D and 3D public constructors share one implementation — the 2D polyline stores its
    points internally as 3D points with `z = 0` — and the API wrapper passes the polyline's
    own degree and periodicity flag. A periodic (closed) polyline takes a different branch
    producing `N` knots plus an internal periodicity flag; this crate does not model that
    branch (`polyline` always yields the clamped degree-1 curve). The previous vertex-index
    rule agreed with the true output only for unit-length chords; code and pin updated.

## Projection

18. **Points off the curve or surface** get the parameter of the closest point found by a
    sampled search refined by Newton iteration; at exact ties (for example the centre of a
    circle) any of the equally close points may be returned. When the closest point is the
    left-hand limit at a jump (or at the seam of periodic input that does not wrap), which
    no parameter evaluates to exactly, the parameter just below the jump is returned. Where:
    `NurbsCurve::closest_parameter`, `NurbsSurface::closest_parameters`. Test:
    `off_geometry_projection`.
    **Checked (2026-12-21, decompiled):** no confirmation found. The public
    `getParameterAtPoint` bindings are thin wrappers that unpack arguments and delegate via
    vtable dispatch to a core evaluator that is not in the decompiled corpus — the
    closest-point sampling and Newton machinery is unrecovered. The crate's sampled search
    refined by Newton iteration, the tie behaviour (any of the equally close points) and the
    parameter-just-below-the-jump return remain unconfirmed local behaviour; the pin stays
    ignored.

## Evaluator details

19. **Surface singularities are reported only at the ends of the parameter range**: an end
    is singular when its boundary iso curve collapses to a point (all its control points
    coincide within `closure_tolerance`; for an unclamped end these are blended from the
    boundary span's rows). An iso curve that collapses inside the range is not reported.
    Where: `NurbsSurface::singular_parameters`. Test:
    `singularities_are_reported_only_at_range_ends`.
    **Checked (2026-12-21, decompiled):** no confirmation found. The only corpus bodies named
    "singularity" are legacy surface methods that return a properties-plus-pole-count bitmask
    (see item 10) — not the crate's rule (boundary iso curve collapses to a point within
    `closure_tolerance`, reported only at range ends). The crate's end-only reporting stays
    local policy; the pin stays ignored.
20. **Strokes** bisect each knot piece's Bézier control polygon until every control point is
    within the tolerance of its chord (a certified bound), and connect the two sides of a
    jump with a segment. Fusion's own point count and placement are not reproduced. Where:
    `curve_length.rs` (`stroke`). Test: `strokes_and_inverse_length_rules`.
    **Checked (2026-12-21, decompiled):** no confirmation found (items 20 and 21 share this
    note). Corpus searches for stroke, arc-length and parameter-at-length bodies on NURBS
    curves find only unrelated code (revolve-cloud setup, font stroking, loft options,
    arc-length symbol placement). The crate's bisect-until-every-control-point-is-chord-
    certified rule, the segment connecting the two sides of a jump, and the
    first-parameter-at-length rule stay local policy; the pin stays ignored.
21. **Parameter at length** returns the first parameter at which the requested length is
    reached (where the curve stops moving, a whole range of parameters has that length).
    Running past an end of a non-periodic curve fails. Where: `curve_length.rs`
    (`parameter_at_arc_length`). Test: `strokes_and_inverse_length_rules`.
    **Checked (2026-12-21, decompiled):** see the note on item 20 — no confirming body in
    the corpus; the rule stays local policy.

## Decomposition

22. **Bézier decomposition** emits one homogeneous polygon per nonempty knot span of the
    active domain `[knots[degree], knots[N]]` — the spans `degree..N` with
    `knots[span] < knots[span + 1]` — in knot order, keeping the curve's own degree and knot
    vector: there is no target-degree argument, and degree-zero curves do not exist (item 3
    rejects them). Spans inside a repeated knot carry no polynomial piece and are skipped. A
    knot of multiplicity at most `degree` leaves the curve continuous, so consecutive polygons
    meet at the same point there; a jump knot (multiplicity `degree + 1`) is the exception:
    the two adjacent polygons end and start at the curve's different one-sided limits. The
    periodic flag wraps parameters, not the decomposition: a periodic curve's polygons still
    cover its active domain exactly once, and whether Fusion's periodic conversion wraps at
    the seam is not yet confirmed. For a rational curve the polygons are homogeneous
    (`w·x, w·y, w·z, w`); their projections are the Cartesian Bézier control points. Fusion's
    own conversion to Bézier form is not yet confirmed. Where: `NurbsCurve::bezier_segments`.
    Test: `bezier_decomposition_convention`.
    **Checked (2026-12-21, decompiled):** no confirmation found. No Bézier-conversion API
    for NURBS curves exists anywhere in the public corpus (no Bézier symbols in the curve
    geometry, layer or API-binding bodies). The crate's one-polygon-per-nonempty-span
    convention has no Fusion counterpart to confirm against and stays local; the pin stays
    ignored.

## Homogeneous representation

23. **The homogeneous control points are the authoritative evaluation data, and the Cartesian
    getters return the stored tuples as they are.** A projective `transformBy` and the spline
    edits keep the given rational tuples (`from_homogeneous`); when their dehomogenisation
    leaves the finite range the Cartesian getters report the projected values (`Inf`) even
    though evaluation stays finite, and rebuilding from the getters is rejected with
    `invalid argument controlPoints`. `dehomogenize` multiplies by `1/w`, so even a finite
    round trip can drift by 1 ulp and change a cache rebuilt from the getters. Fusion: does
    `getData` report the dehomogenised stored tuples on a projectively transformed surface,
    and does evaluation keep using the homogeneous values? Where:
    `NurbsSurface::homogeneous_points`, `from_homogeneous`, `dehomogenize`. Test:
    `homogeneous_cache_is_authoritative`.
    **Checked (2026-12-21, decompiled):** no confirmation found, and the question has no
    legacy counterpart: the legacy curve stores Cartesian points plus a separate weights
    array — there are no homogeneous tuples to dehomogenise — and the modern API's `getData`
    implementation is not in the corpus. The crate's homogeneous-authoritative model is a
    design choice; the pinned behaviours (Cartesian getters reporting the projected values,
    rejection of a rebuild from them, the 1-ulp round-trip drift via `dehomogenize`) are the
    crate's own mechanism. The pin stays ignored.
24. **Control points and weights that no common scale can store are refused** (`invalid
    argument controlPoints`): `create`/`set` (curve and surface) rescale the weights by a
    common power of two — halved while a `weight · coordinate` product overflows, enlarged
    while a nonzero coordinate flushes to zero — and refuse when not every product can then
    be kept finite and nonzero (possible when the coordinate and weight magnitudes span more
    than the finite range). The scale is tracked as an integer exponent (round-2 finding 4),
    so factors beyond the largest finite `f64` are tried too — e.g. the `2^1074` that stores
    every weight and coordinate at the smallest subnormal, which an f64-typed search could
    not represent and refused. Evaluation divides component-wise when `1/w` overflows, so
    stored subnormal weights project to finite points. Where: `point::homogeneous_points`,
    `pow2_mul`, `cache_is_exact`, `divide_by_weight`. Test:
    `unrepresentable_weight_coordinate_scales_are_refused`,
    `all_subnormal_weights_and_coordinates_are_accepted`.
    **Checked (2026-12-21, decompiled):** disposition recorded. Fusion's curve validation
    layer (settled under items 1–5) has NO weight-value checks and no rescale/refusal path —
    Fusion's validation ACCEPTS inputs no common scale can store. The crate's power-of-two
    rescale and `invalid argument controlPoints` refusal are therefore local policy (a
    stricter guard), and the evaluation-side component-wise division when `1/w` overflows is
    the local mechanism that keeps stored subnormal weights evaluable; where the kernel
    stores flushed products is unconfirmed. The ignored pin stays ignored with this
    disposition recorded; the active subnormal-acceptance test is untouched.
