# cw-geom: behaviour not yet confirmed against Fusion

Each item below is a choice this crate made where Fusion's exact behaviour is not yet
confirmed. Every choice lives in one named function or constant in `src/conventions.rs`
(listed per item; a few intersection rules live in the named function), and each has a matching
ignored test in `tests/uncertain.rs` that pins the current behaviour and says what to compare
against Fusion. To confirm an item, run the described check in Fusion, update the code if
needed and remove the `#[ignore]`.

## Validation

1. **Coincident line end points are rejected** (`argument endPoint is invalid` from the factories,
   `argument value is invalid` from the setters). Where: `LINE_REJECTS_COINCIDENT_POINTS`,
   `line_points_are_valid`. Test: `line_with_coincident_points_is_rejected`.
2. **A radius of zero is rejected** for arcs and spheres (only strictly positive, finite radii
   are accepted). Where: `curve_radius_is_valid`. Test: `zero_radius_is_rejected`. Full
   circles are settled and no longer part of this item: the `Circle2D`/`Circle3D` factories,
   `set` and radius setters accept zero and negative radii and store the absolute value
   (recorded: 0 reads back 0, −1 reads back +1, setter sequence −1, 0, 2 reads 1, 0, 2).
   Where: `circle_radius`. Test: `recorded_circle_radius_readback` (golden, active).
3. **An ellipse whose minor radius exceeds its major radius is rejected** (equal radii are
   allowed; the radii are not swapped). Where: `ellipse_radii_are_valid`. Test:
   `ellipse_minor_above_major_is_rejected`.
4. **Arcs with equal start and end angles are rejected**; a non-zero difference that is a whole
   number of turns is a full turn. Where: `arc_sweep`, `arc_sweep_is_valid`. Test:
   `arc_sweep_rules`.
5. **Arc angles are stored and returned as given** (not normalised to `[0, 2π)`), also for
   clockwise 2D arcs. Where: the `Arc2D`/`Arc3D`/elliptical-arc constructors. Test:
   `arc_angles_round_trip`.
6. **Cone half-angles are accepted without validation and stored normalised** (cw-geom accepts
   any value, including `0`, angles beyond `π/2` and NaN — the universal acceptance rule is
   cw-geom's choice). The recorded readbacks name their specific inputs: factory `0 → 0`,
   `−1 → −1`, `2 → π−2`, `±π/2 → ±π/2`; setter `−1 → +1`, `0 → 0`, `2 → π−2`. Current choice:
   every angle reflects onto `[−π/2, π/2]` by the triangle wave of period `2π` (beyond the
   recorded values this rule is derived, not confirmed; the elliptical cone follows the same
   rule, derived rather than recorded), the setter takes the absolute value
   first, and the slope derives from the normalised angle. A NaN angle is accepted as an
   argument but makes the cone unevaluable: evaluation fails with `NonFinite` and intersections
   report no hits (current choice). Where: `cone_half_angle_is_valid`, `cone_half_angle_reflect`,
   `RuledCore::evaluate`, `plane_cone`. Tests: `cone_half_angle_range` (local acceptance check
   plus the recorded readbacks named above), `cone_half_angle_reflection_beyond_records` and
   `cone_nan_half_angle_is_accepted_but_unevaluable` (ignored pins).
7. **A torus with a minor radius above its major radius (spindle torus) is accepted.** Where:
   `TORUS_ALLOWS_SPINDLE`. Test: `spindle_torus_is_accepted`.
8. **Non-finite inputs (NaN, infinity) are rejected**: the pin asserts a rejection for each
   class — circle centres and radii, the sphere origin, plane origins and
   normals, a segment's end point, an infinite line's direction, an arc's start angle, a
   cylinder's radius and a torus's minor radius — checking that each call errors, and names
   the diagnostic message for two only: the circle centre (`argument center is
   invalid`) and the sphere origin (`argument origin is invalid`); the other eight calls
   check rejection without the error variant. The arc rejects its start angle with the overload message
   (`ARC2D_OVERLOAD_MESSAGE`), not an argument-named one. The cone half-angle is the
   exception: the cone constructor and `set_half_angle` accept any half-angle including NaN
   (item 6), leaving the cone unevaluable. Test: `non_finite_inputs_are_rejected`.
9. **A failed setter, `set` or `transformBy` leaves the object unchanged.** Test:
   `failed_setter_leaves_object_unchanged`.
10. **Setter failures report `argument value is invalid`** (the setter's parameter name).
    Test: `setter_messages`.

## Parameterisation of curves

11. **Clockwise 2D arcs store frame angles and take the same parameter range as
    counter-clockwise arcs**: `C(t) = c + r·(cos t, −sin t)` over `[start, start + sweep]`, so
    the parameter runs from the start point to the end point, the world angle at `t` is `−t`,
    and the sense of rotation is carried by the conic's negated second axis, not by the range.
    Confirmed by differential probe (a clockwise arc with angles `(0, π/2)` starts at `(r, 0)`
    and ends at `(0, −r)`; the range `[start, start + sweep]` is the same in both senses).
    Where: `arc2d_parameter_range`. Test: `clockwise_arc_parameterisation`.
12. **Three-point arcs**: a 2D arc is clockwise when the points turn clockwise; the stored
    angles are the end-point angles reduced to `[0, 2π)`, mirrored (negated) for a clockwise
    arc — frame angles, as in item 11 — and stored as given for a counter-clockwise arc. A 3D
    arc uses the unit vector from the centre to the first point as reference vector, start
    angle 0 and end angle equal to the sweep, with the normal `(p2 − p1) × (p3 − p1)`. Where:
    `three_point_arc2d_angles`, `three_point_arc3d_reference`. Test: `three_point_arc_frames`.
13. **Circle parameter origin**: a 3D circle starts at the arbitrary perpendicular of its
    normal, with the input form per constructor. The centre-and-normal constructor passes
    the supplied components **as given** — cw-geom applies the rule to the raw components
    and normalises the result, not the other way round — so a normal given with a large
    enough length can land in a different rule branch than its unit direction: `(0.02, 0, 2)`
    gives `+Y`, while the unit direction gives about `+X`. The three-point constructor
    computes the unit normal first (the unit direction of `(p2 − p1) × (p3 − p1)`) and the
    rule then sees that unit normal, so normalisation precedes the rule and can change the
    selected branch relative to the raw cross product, which never reaches the rule. Where:
    `circle_reference_direction`, `three_point_circle3d_reference`. Test:
    `circle_parameter_origin`.
14. **`Line3D.asInfiniteLine` keeps the direction unnormalised** (`end − start`). Confirmed by
    the public call path: the parameter-1 endpoint — the
    point at parameter 1 is the segment's end point — and the unnormalised direction are the
    observed readings; the spec's normalised direction is the unit-vector getter reading.
    Where: `AS_INFINITE_LINE_NORMALIZES`. Test: `as_infinite_line_direction`.
15. **`isCircular` compares translated points**: cw-geom checks exact radii first (the
    translated-point comparison overflows for huge radii), then translates the centre along the
    major axis by each radius to get two points, and reads the arc as circular when they agree
    within the global point tolerance — not when the radii differ by the tolerance, so with a
    far centre the two points can round to the same coordinates and a radius gap beyond the
    tolerance still reads circular. Where: `IS_CIRCULAR_TOLERANCE`. Test:
    `is_circular_tolerance`.
16. **Colinearity**: cw-geom checks parallel directions first and the other line's origin on
    this line second, under the global tolerances — both overloads check the other line's start
    point/origin only, so a far bounded endpoint can leave the line by more than the point
    tolerance while its direction still reads parallel. Where: `Line3D::is_colinear_to`,
    `InfiniteLine3D::is_colinear_to`. Test: `colinear_rule`.

## Parameterisation of surfaces

17. **Angular surface parameters run over `[0, 2π]` with the seam along the reference
    direction**, and the reference direction of a surface built from an axis is the arbitrary
    perpendicular of the axis — of the unit axis: every constructor and setter that derives
    the reference direction normalises the axis first, so a scaled oblique axis selects the
    perpendicular of its unit direction, not of the raw argument. Fusion's angular domain is
    `[−π, π]` with the seam at `±π`, i.e. opposite the reference direction (angle 0 is the
    reference direction); our `[0, 2π]` choice diverges and is kept. Where:
    `SURFACE_ANGLE_START`, `surface_reference_direction`. Test: `surface_seams`.
18. **Which parameter is which**: for cylinders and cones `u` is the angle around the axis and
    `v` the signed distance along the axis (not along the slant); for spheres `u` is the
    longitude and `v` the latitude in `[−π/2, π/2]`; for tori `u` goes around the axis and `v`
    around the tube, starting on the outer equator. The normals point outward. Where: the
    surface modules, `SPHERE_LATITUDE_RANGE`, `SPHERE_AXIS`. Test: `surface_parameter_roles`.
19. **Cones are bounded at the apex**: the `v` range is `[apex, +∞)` for a cone widening along
    its axis and `(−∞, apex]` for a narrowing one, with the apex as the singular value; a
    cylinder (zero half-angle) skips the half-bounding. Where: `RuledCore::v_range`.
    Test: `cone_range_is_half_bounded`.
20. **Elliptical cones**: the half-angle applies to the major radius and the minor radius
    scales in proportion (similar cross-sections). Where: `EllipticalCone::create`. Test:
    `elliptical_cone_scaling`.
21. **The plane evaluator uses the unit U and V directions**, not the possibly longer vectors
    given to `createUsingDirections`. Where: `PLANE_EVALUATOR_USES_UNIT_DIRECTIONS`. Test:
    `plane_evaluator_directions`.

## Transforms

22. **`transformBy` on circular and elliptical geometry accepts only similarity transforms**
    (rotation, translation, uniform scale, mirror); a non-uniform scale or shear fails with
    `argument matrix is invalid`, as does a matrix whose result is not finite. The frame is
    carried along, so the point at a parameter maps to the new point at the same parameter:
    for 2D arcs the start angle is recomputed and a mirror flips `isClockwise`, and full 2D
    circles and ellipses carry their parameter origin and sense too (a mirrored 2D circle or
    ellipse is parameterised clockwise; `set` restores the default). Surfaces keep a
    right-handed frame with outward normals, so a
    mirror reverses the angle around the axis (`u` becomes `2π − u`), and the axial parameter
    of cylinders and cones, being a distance, scales with the transform. Planes accept any
    non-degenerate affine matrix. Where: `UNIFORM_SCALE_RELATIVE_TOLERANCE`. Test:
    `non_uniform_transform_is_rejected`.

## Intersections

23. **Overlapping geometry reports nothing** (parallel overlapping lines, a curve lying in the
    plane, a line on a surface). The NURBS line-surface path makes the same choice for the
    overlapping portion: a line lying in a NURBS surface — partly, fully or as an infinite
    line — reports nothing about the part lying in the surface, but the promise is not
    query-wide: the boundary sweep seeds Newton at every sampled sign change along the
    nonperiodic edges of the parameter domain independently of the overlap, so the same query can still report a transverse
    crossing elsewhere (a surface `S(u, v) = (u, v, f(u))` with `f` piecewise-linear, zero
    on one span and crossing zero with nonzero slope later, is overlapped by an X-directed
    line at `v = 0` on the first span while the later transverse crossing is seeded and
    reported). Where: `OVERLAP_REPORTS_NOTHING`. Tests: `overlaps_report_nothing`,
    `nurbs_overlaps_report_nothing` (ignored).
24. **Tolerance and tangency**: points within the global point tolerance count, and two
    candidate intersections are reported once, at the tangency, when the geometry stays within
    that tolerance at their midpoint. A secant passing within tolerance of a tangent (for
    example a line `5e-11` cm inside a unit circle) therefore gives one point although its two
    crossings are about `2e-5` cm apart; likewise a plane within tolerance of a sphere's pole
    gives the touching point, not a tiny circle. Confirmed by differential run (tangent
    line→circle gives exactly one point). The NURBS line-surface path diverges: a tangency is
    a singular root of the cross-product system, so the candidate iterate at the contact is
    rejected by the in-loop test and the contact is not reported — the rejection scopes to
    that candidate iterate: a query whose seeds reach a transverse crossing elsewhere (a
    surface can carry a tangent contact and a transverse crossing on one line) can pass both
    guards. Two distinct rejections guard the path: in the loop, a candidate iterate is
    rejected when its `det_s` is non-finite or `|det_s| <= 2 * SINGULAR_JACOBIAN_REL`, where
    `det_s` is a scale-free sine of the angle between the component-gradient columns, relative
    to the Jacobian's own scale (`SINGULAR_JACOBIAN_REL`); on the final iterate, the absolute
    cosine of the line direction with the surface normal is classified inclusively, rejected
    at or below `TANGENCY_COS_REL`. A crossing shallower than the sine ratio is not reported
    either, and so is a transversal crossing at a shallow angle — a direction nearly parallel
    to the surface — whose selected residual coordinates can have orthogonal Jacobian columns
    (current choice, unresolved against Fusion). Where:
    `INTERSECTION_TOLERANCE`, `src/intersect/nurbs.rs`. Tests: `tangency_gives_one_point`
    (analytic paths, confirmed), `nurbs_tangency_is_not_reported` (ignored NURBS pin).
25. **Order of results**: points along a line in ascending line parameter, points on a curve
    cut by a plane in ascending curve parameter, torus circles outer (or `+` side) first,
    cylinder lines in the order of the trace line. For a line cutting a curve
    (`intersectWithCurve`) Fusion reports hits in curve-parameter order (angle 0 first, CCW),
    while `intersectWithSurface` keeps line order; cw-geom reproduces both: the curve path
    re-orders accepted hits by their curve parameter, the surface path keeps line order.
    Confirmed by differential run. Test: `intersection_order`.
26. **`Plane.intersectWithPlane` origin**: the point of the intersection line closest to this
    plane's origin, with the unnormalised direction `n1 × n2`. Where:
    `Plane::intersect_with_plane`. Test: `plane_plane_line_origin`.
27. **Plane sections of surfaces**: result circles and ellipses use the cutting plane's normal;
    a plane through a cone's apex gives unbounded lines along the generators, which also run
    on through the missing nappe beyond the apex (Fusion may return bounded rays); a closed
    section on the missing nappe gives nothing; a section of an elliptical cylinder with a
    zero radius is a segment. Test: `plane_section_curves`.

## Definition round trips and limits

28. **`getData` of a clockwise 2D elliptical arc** returns the six values without the sense of
    rotation, so `set` with them gives the counter-clockwise arc — the reflection of the
    original across the major-axis line (the stored angles are frame angles, as in item 11).
    Where: `EllipticalArc2D::get_data`, `EllipticalArc2D::set`. Test:
    `clockwise_elliptical_arc_round_trip`.
29. **`InfiniteLine3D.getData` returns the unit direction** (as the `direction` getter does),
    so `set` with it keeps the line but makes its parameter measure distance. Where:
    `InfiniteLine3D::get_data`. Test: `infinite_line_get_data_direction`.
30. **Stroke limit**: a circle or circular arc needing more than `2^20` chords for the requested
    span and tolerance fails with `InvalidTolerance`. Where: `MAX_STROKE_SEGMENTS`. Test:
    `stroke_limit`.

31. **`asNurbsCurve` of circles, arcs and ellipses** keeps the curve's own parameter range as
    its knot range (segment joints at the curve angles of the joints; a clockwise 2D arc runs
    over its mirrored range), and a full circle or ellipse gives a closed, non-periodic curve.
    The control points and weights are the standard rational quadratic ones of the NURBS
    crate (one segment per started quarter turn). Where: `conic_nurbs_knot_range`,
    `CONIC_NURBS_IS_PERIODIC`. Test: `as_nurbs_curve_layout`.

## Cone sections

The four conventions below were closed on the verdict that the geometry layer has no
facade-level plane-cone section. That closure rested on the wrong method — the documented
plane×surface path is `Plane.intersectWithSurface`, whose cone behaviour is unverified. The
items therefore reopen against `Plane.intersectWithSurface`, and the cap extent, knot
range, direction and parabolic-boundary conventions below are cw-geom choices that stay
ignored pending differential confirmation of that path.

32. **Cone-section cap extent**: a parabolic or hyperbolic cone section is cut off in the
    mapped space the section is computed in — for an elliptical cone, the space where the
    cone becomes a circular cone by scaling the minor-axis coordinate — `CONE_SECTION_CAP_EXTENT`
    (1e4 cm) beyond the branch vertex on the side the branch opens towards. The extent is
    measured along the mapped generator parameter; because the mapping scales only the
    minor-axis coordinate, the cut-off ends also sit, in world space, on a plane
    perpendicular to the cone axis `CONE_SECTION_CAP_EXTENT` beyond the vertex plane. Where:
    `CONE_SECTION_CAP_EXTENT`. Test: `cone_section_cap_extent`.
33. **Cone-section knot range**: the rational quadratic NURBS of a parabolic or hyperbolic cone
    section runs over `[0, 1]`. Where: `CONE_SECTION_KNOT_RANGE`. Test:
    `cone_section_knot_range`.
34. **Cone-section direction**: the travel chord from the start point to the end point of a
    parabolic or hyperbolic cone section has a non-negative dot with `n_plane × N_cone` (the
    plane normal cross the cone axis); the two ends are swapped when it is negative. Where:
    `CONE_SECTION_DIRECTION_FOLLOWS_N_CROSS_AXIS`. Test: `cone_section_direction`.
35. **Cone-section parabolic-boundary rounding**: within rounding of the parabolic boundary
    (the plane parallel to a generator), two degenerate outcomes are possible, resolved as
    follows: a section whose vertex lies on the missing nappe is registered empty, and a
    section whose cap plane misses the present nappe falls through to the closed-section
    computation (an ellipse) rather than a degenerate capped curve. Where: `plane_cone`.
    Test: `cone_section_parabolic_boundary`.

## Surface parameter ranges

36. **A fully unbounded `parametricRange` is the degenerate `[0, 0]` box**: Fusion's
    `parametricRange` is a null box for a fully unbounded surface (confirmed for the plane). `BoundingBox2` cannot represent null, and cw-math's
    `fusion_parametric_range` encodes a direction with no finite end as `[0, 0]`, so
    `Plane::parametric_range` returns the degenerate `(ORIGIN, ORIGIN)` box; the unbounded
    flags of `param_anomaly` (`unbounded_u`, `unbounded_v`) carry the information that the
    plane's range is unbounded. Where: `UNBOUNDED_PARAMETRIC_RANGE_IS_ZERO_BOX`,
    `Plane::u_range`, `Plane::v_range`. Test: `plane_parametric_range_null`.

## Traced sections

37. **Villarceau branch order**: the analytic Villarceau section — a plane through the torus
    centre whose normal is bitangent to the tube (`|n⊥| = r/R`, within
    `VILLARCEAU_CENTRE_TOLERANCE` and `VILLARCEAU_ANGLE_TOLERANCE`) — is two circles of radius
    R centred at `±r·unit(n × axis)`; the circle on the + side is emitted first. Where:
    `plane_torus` in `src/intersect/plane.rs`, `VILLARCEAU_PLUS_SIDE_FIRST`. Test:
    `villarceau_plus_side_first`.

38. **Tracer loop order, start point and knot range**: a general oblique torus section (or a
    plane section of a NURBS surface) is emitted as one closed or open cubic NURBS curve per
    surviving chain over the knot range `[0, 1]` (a plane cutting a planar patch returns an
    open section; when fine refinement adds crossings under its own node IDs, one geometric
    component can survive as more than one chain), in the order the marching-squares chain
    walk discovers the chains. Discovery order scopes the chain list, not each curve's start:
    a closed chain starts at its first-discovered crossing node; an open chain's walk
    prepends one arm, so the curve usually starts at that arm's far endpoint — a boundary
    endpoint of the section, not necessarily a first-discovered crossing (a horizontal cut
    across a planar patch registers the first cell's right-edge crossing before its left
    one, yet the open chain starts at the left endpoint) — unless the first-discovered
    crossing is already a chain endpoint: the backward walk is then empty, nothing is
    prepended and the curve starts at that node. Each curve is walked in its chain's node order.
    Where: `src/intersect/tracer.rs`,
    `TRACER_LOOP_ORDER_IS_DISCOVERY_ORDER`, `TRACER_SECTION_KNOT_RANGE`. Test:
    `tracer_loop_order_and_start`.

39. **Tracer fit tolerance**: a point's deviation is the distance to the returned projection
    iterate when the projection returns a point — the Newton updates can leave the span and
    the final return checks only the plane residual, so the iterate is not certified to be
    the section's closest point — and the larger of its plane and surface distances otherwise,
    a deviation that can understate the distance to their intersection. A
    traced section is accepted when the largest such sampled deviation is at most
    `TRACER_FIT_TOLERANCE` (1e-6 cm), measured at the midpoints of the fitted-curve spans and —
    for a span whose midpoint already sits in the upper half of the tolerance — at that span's
    quarter points, taken at the quarter parameters of the span itself (not halved); refinement
    targets a quarter of it at the midpoints. Sampling does not bound the true maximum error: a
    bulge between samples can escape detection. Where: `src/intersect/tracer.rs`,
    `TRACER_FIT_TOLERANCE`. Test: `tracer_fit_tolerance`.

## Polylines

40. **Degenerate polylines**: a polyline with a zero-length segment is accepted. The
    evaluator skips zero-length segments in the span search (a binary search over the
    chord-length knots finds `knots[i] <= t < knots[i + 1]`, which a zero-length segment
    can never satisfy), and `t = L` clamps to the last non-degenerate segment. A fully
    degenerate polyline (all points identical) has the degenerate parameter range `[0, 0]`;
    `evaluate` and `parameterAtPoint` fail, and `asNurbsCurve` fails (the doubled end knots
    would repeat above the degree multiplicity). Fusion accepts repeated vertices (probed)
    but its evaluation of a degenerate polyline is untested. Where: `polyline_common`.
    Test: `polyline_degenerate`.
41. **Polyline projection and strokes**: `parameterAtPoint` returns the parameter of the
    closest polyline point — the projection onto each non-degenerate segment, clamped to the
    segment, with the smallest parameter winning ties (a fully degenerate polyline fails).
    `getStrokes` outputs the exact polyline: both end points and every vertex strictly
    between them, in the direction of travel (a reverse span visits the interior vertices in
    reverse order). Fusion's `getParameterAtPoint` and `getStrokes` on a polyline are untested.
    Where: `polyline_common`. Test: `polyline_projection_and_strokes`.
42. **Tracer enclosed components and isolated contacts**: a section component lying entirely
    inside one grid cell is searched by probing the centre and the four quarter centres of every
    monosign cell and refining the flagged cells on an 8×8 sub-lattice. Refinement triggers
    only when a monosign cell's probes flip sign, so a component that contains none of those
    probes cannot itself trigger refinement: it is still missed unless another component in
    the same cell flips a probe or refinement propagates in from a flagged neighbour (the
    probe set is a current
    choice, not a guarantee): `z = 0.001²` cuts
    `(u, v, (u−0.504)²+(v−0.507)²)` in a radius-0.001 circle
    around (0.504, 0.507), which sits inside one coarse cell and contains none of the five
    probes, and nothing else in the cell flags it, so the trace reports no components. A plane
    that only touches a surface at one
    point — a stationary zero of the
    residual with no sign change, e.g. `z = 0` against `(u, v, (u−65/128)²+(v−65/128)²)` — is
    not classified as an isolated contact and reports no hits; sampling cannot separate an
    isolated contact from a near miss, and the façade's point support does not settle whether
    Fusion reports it. Where: `trace_section`. Tests: `trapped_section_component_is_found`
    (active), `point_contact_section_is_empty` (ignored pin).

## NURBS surface line intersections

43. **A knot span one ulp wide reports no crossing whose preimage is unrepresentable**: a
    span `[a, a']` with `a' = a.next_up()` (e.g. `a = 2^33`, width `2^-19`, far above the
    `1e-12`-relative split floor) contains only two representable parameter values. A line
    crossing the image of such a surface at the unrepresentable midpoint of the span contours
    the cell's edges and corners, but Newton stalls on the clamped representable corners with
    a residual above tolerance, so nothing is reported although the geometric crossing exists
    (knots `[a, a, a', a']` in both directions with unit-square control points: the image is
    the unit square and a vertical line through `(0.5, 0.5)` crosses it, yet no hit is
    reported). Moving the vertical line to `(0.5, 0, 0)` puts the crossing on a patch edge:
    the boundary sweep samples the edge and seeds Newton, but the crossing's `u` preimage is
    still the unrepresentable midpoint of the span, the seed lands on a clamped corner whose
    residual stays above tolerance, and neither line orientation can return it. Fusion's
    treatment of degenerate parameter ranges is untested. Where:
    `line_nurbs_surface`. Tests: `ulp_width_knot_span_terminates` (active, termination),
    `ulp_span_crossing_reports_nothing` (ignored pin).
44. **Leaf-cap exhaustion contours the remainder unrefined and may omit crossings**: the
    split tree of `line_nurbs_surface` stops subdividing once it has produced
    `SURFACE_MAX_LEAVES` (`100_000`) leaves; every later cell that bounds pruning has not
    already dropped is contoured at its current size without further splitting, and any
    seeds the contouring produces run through Newton — contouring can produce zero seeds.
    A surface whose residuals do not
    localise under control-net subdivision — e.g. dense uniform knots with alternating
    control values, which oscillate across every span — consumes the whole budget, and
    crossings in cells the cap never refined are silently dropped: the result is a subset of
    the true intersections. A capped result carrying hits is distinguishable (it is
    non-empty), but a capped empty result is indistinguishable from a complete miss in the
    returned `PointHits`, which carries no exhaustion status. With extraction-based cell
    bounds (fix-cycle round 2, N3) exhaustion needs
    such a non-localising surface; the probe surface (degree 2, 40 uniform knots per
    direction, stripe-alternating values) reports 41 hits where a `300×300` residual sample
    counts ~1681 crossing cells. `NURBS_DEBUG` announces the first cap hit on stderr.
    Fusion's treatment of an exhausted subdivision budget is untested. Where:
    `line_nurbs_surface` (`SURFACE_MAX_LEAVES`). Tests:
    `unseeded_transverse_hits_are_reported` (active, N3),
    `leaf_cap_exhaustion_reports_a_subset` (ignored pin).
45. **A line meeting a patch at a corner is found in one line direction only**: the boundary
    sweep seeds Newton from sampled sign changes of the two selected residual components. On
    the patch `S(u, v) = (u, v, −u−v)` on `[0, 1]²` (degree `(1, 1)`, corner control values),
    an X-directed line through the origin meets the patch transversely at its corner
    `(0, 0, 0)` (the direction lies outside the corner's tangent plane). In the `+X` line
    direction the solver reports the hit; in the `−X` direction both selected residual
    components are nonnegative everywhere, so neither the leaves nor the boundary sweep
    produce a seed and the same geometric crossing goes unreported. Whether Fusion reports a
    transverse corner contact, and in which directions, is untested. The module doc of the
    NURBS intersection module describes the boundary sweep as a seeding pass that does not
    ensure a reportable root, citing this miss as an example.
    Where: `line_nurbs_surface` (boundary sweep). Tests:
    `corner_contact_hit_is_direction_dependent` (ignored pin).
46. **Fine refinement cannot merge crossings across a periodic seam**: the coarse pass keys
    crossing nodes by grid line and remaps the seam cell's far edge onto the first line, so a
    section crossing a periodic seam traces as one loop. The fine pass keys nodes by exact
    parameter bits, and seam-equivalent parameters differ by one period, so fine crossings on
    the two sides of a seam stay distinct nodes. If refinement propagates into the seam cell,
    such a section can come back as an open chain ending at the seam, and the open-chain
    boundary check rejects it with an error instead of tracing it. Fusion's treatment of a
    seam-crossing periodic section is untested; no pin is added because the failure mode is a
    loud `InternalValidation` and no fixture drives fine refinement onto a seam yet. Where:
    `trace_section` (fine-pass node keys, open-chain boundary check).

## Degenerate three-point circles

47. **Coincident or collinear points still give a three-point circle or arc.** Settled for the
    recorded X-axis triples `(0, 1, 2)` and `(0, 0, 1)`: all four three-point factories (2D and
    3D, circle and arc) return centre `0.5·X` and radius `0.5` (test
    `recorded_collinear_three_point_circles_and_arcs`, golden, active). Current choices beyond
    those records: the diameter runs from the first point to the second, or to the third when
    the second coincides with the first; three coincident points are still rejected; a 3D
    circle or arc lies in the plane whose normal is the arbitrary perpendicular of the diameter
    direction; the 3D arc starts at the first point (reference vector from the centre towards
    it, start angle 0) and ends at the far end of the diameter (end angle `π`); the 2D arc is
    counter-clockwise over the same half circle. Where: `degenerate_three_point_diameter`,
    `degenerate_three_point_normal`. Test: `degenerate_three_point_frames`.

## Not yet provided

- Intersections involving polylines: a line, a plane or any curve with a polyline gives no
  points (the polyline variants fall through the intersection dispatch).
