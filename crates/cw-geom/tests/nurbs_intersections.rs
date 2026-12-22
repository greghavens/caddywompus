//! Numerical regressions and rules of the NURBS intersection paths.

use cw_geom::{Curve3D, InfiniteLine3D, Line3D, Plane, PointHits, Surface};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Point2, Point3, Vector3};
use cw_nurbs::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties};

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn p2(x: f64, y: f64) -> Point2 {
    Point2::new(x, y)
}

/// Bernstein coefficients of `q(t) = t² + b·t + c` on `[0, 1]`: `(c, c + b/2, c + b + 1)`.
fn bern2(b: f64, c: f64) -> [f64; 3] {
    [c, c + b / 2.0, c + b + 1.0]
}

/// The planar patch `S(u, v) = (u, v, 0)` with parameter domain `[0, size]²` and degree-(1,1)
/// control points scaled so the geometry is the square `[0, size]²`.
fn planar_patch(size: f64) -> Surface {
    let s = size;
    // U-major: (0,0), (0,s), then (s,0), (s,s).
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, s, 0.0),
        p3(s, 0.0, 0.0),
        p3(s, s, 0.0),
    ];
    let knots = [0.0, 0.0, size, size];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    Surface::Nurbs(surf)
}

/// Finding 1: a vertical line through `(0, 0.5, 0)` meets the unit patch at its `u = 0`
/// boundary. One cross-product residual is `−u` (a sign change at the boundary), the reversed
/// line direction turns it into `u` (every sample nonnegative). Both directions must report
/// the boundary hit.
#[test]
fn vertical_line_boundary_hit_both_directions() {
    let surf = planar_patch(1.0);
    for (start, end) in [
        (p3(0.0, 0.5, -1.0), p3(0.0, 0.5, 1.0)),
        (p3(0.0, 0.5, 1.0), p3(0.0, 0.5, -1.0)),
    ] {
        let line = Line3D::create(start, end).unwrap();
        let hits = line.intersect_with_surface(&surf).unwrap();
        assert_eq!(hits.len(), 1, "dir {start:?}->{end:?}: {hits:?}");
        assert!(
            hits.as_slice()[0].distance_to(p3(0.0, 0.5, 0.0)) < 1e-12,
            "{hits:?}"
        );
    }
}

/// Finding 1: `S(u, v) = (u, v, (u − 0.51)(u − 0.52))` cut by the X-directed line at
/// `y = 0.5, z = 0`. Both roots lie between the adjacent grid samples `0.5` and `0.53125`,
/// where the residual dips to `−2.5e-5` and back without a sampled sign change.
#[test]
fn dipped_patch_two_interior_hits() {
    // Degree-2 Bernstein z values: z(0) = 0.2652, z(0.5) = 0.0002, z(1) = 0.2352.
    let z = [0.2652_f64, -0.2498, 0.2352];
    let mut cps = Vec::new();
    for (i, &u) in [0.0_f64, 0.5, 1.0].iter().enumerate() {
        for &v in [0.0_f64, 1.0].iter() {
            cps.push(p3(u, v, z[i]));
        }
    }
    let knots_u = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let knots_v = [0.0, 0.0, 1.0, 1.0];
    let surf = NurbsSurface::create(
        2,
        1,
        3,
        2,
        &cps,
        &knots_u,
        &knots_v,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(-0.1, 0.5, 0.0), p3(1.1, 0.5, 0.0)).unwrap();
    let hits = line.intersect_with_surface(&Surface::Nurbs(surf)).unwrap();
    assert_eq!(hits.len(), 2, "{hits:?}");
    let mut xs: Vec<f64> = hits.as_slice().iter().map(|p| p.x).collect();
    xs.sort_by(f64::total_cmp);
    assert!((xs[0] - 0.51).abs() < 1e-9, "{hits:?}");
    assert!((xs[1] - 0.52).abs() < 1e-9, "{hits:?}");
    for p in hits.as_slice() {
        assert!((p.y - 0.5).abs() < 1e-9 && p.z.abs() < 1e-9, "{p:?}");
    }
}

/// Finding 3: a segment from the origin to `(1e-5, 0, 0)` crosses the degree-one curve from
/// `(5e-6, −1e-6, 0)` to `(5e-6, 1e-6, 0)`. The homogeneous cross-product coefficients have
/// magnitude `1e-11`, but the curve is `1e-6` cm off the line, not on it: one crossing.
#[test]
fn short_segment_crosses_small_curve() {
    let curve = NurbsCurve3::create_non_rational(
        &[p3(5e-6, -1e-6, 0.0), p3(5e-6, 1e-6, 0.0)],
        1,
        &[0.0, 0.0, 1.0, 1.0],
        false,
    )
    .unwrap();
    let line = Line3D::create(p3(0.0, 0.0, 0.0), p3(1e-5, 0.0, 0.0)).unwrap();
    let hits = line.intersect_with_curve(&Curve3D::Nurbs(curve));
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert!(
        hits.as_slice()[0].distance_to(p3(5e-6, 0.0, 0.0)) < 1e-12,
        "{hits:?}"
    );
}

/// Finding 3: the degree-one curve from `z = −1` to `z = 1` with both weights `1e-12` is the
/// same line segment as with weights `1`; the plane `z = 0` crosses it once. The homogeneous
/// residual scales with the weight, the Cartesian distance does not.
#[test]
fn tiny_weight_curve_meets_plane() {
    let plane = Plane::create(p3(0.0, 0.0, 0.0), Vector3::Z).unwrap();
    for weights in [&[1e-12_f64, 1e-12][..], &[1.0, 1.0][..]] {
        let curve = NurbsCurve3::create_rational(
            &[p3(0.0, 0.0, -1.0), p3(0.0, 0.0, 1.0)],
            1,
            &[0.0, 0.0, 1.0, 1.0],
            weights,
            false,
        )
        .unwrap();
        let hits = plane.intersect_with_curve(&Curve3D::Nurbs(curve));
        assert_eq!(hits.len(), 1, "weights {weights:?}: {hits:?}");
        assert!(
            hits.as_slice()[0].distance_to(p3(0.0, 0.0, 0.0)) < 1e-12,
            "{hits:?}"
        );
    }
}

/// Finding 6: the unit patch reparameterised over `[0, 1e-8]²` (same geometry, knot span
/// scaled) gives contour segments whose cross products are around `1e-19`, below an absolute
/// `1e-15` segment cutoff. An ordinary interior hit must survive.
#[test]
fn tiny_parameter_patch_interior_hit() {
    // Same control points as the unit patch; the knot span carries the reparameterisation.
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let knots = [0.0, 0.0, 1e-8, 1e-8];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(0.5, 0.5, -1.0), p3(0.5, 0.5, 1.0)).unwrap();
    let hits = line.intersect_with_surface(&Surface::Nurbs(surf)).unwrap();
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert!(
        hits.as_slice()[0].distance_to(p3(0.5, 0.5, 0.0)) < 1e-12,
        "{hits:?}"
    );
}

/// Finding 6 guard: a distant line origin must not lose a true hit. The acceptance residual
/// is a subtraction of squared lengths at `1e12` scale, where rounding can swamp a real
/// miss; the unit-direction cross product must keep accepting exact hits.
#[test]
fn distant_origin_line_hit() {
    let surf = planar_patch(1.0);
    let line = Line3D::create(p3(0.5, 0.5, 1e6), p3(0.5, 0.5, -1e6)).unwrap();
    let hits = line.intersect_with_surface(&surf).unwrap();
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert!(
        hits.as_slice()[0].distance_to(p3(0.5, 0.5, 0.0)) < 1e-9,
        "{hits:?}"
    );
}

/// A distant OBLIQUE origin. The axis-aligned fixture above only
/// survives because its projection lands on representable values; an oblique unit direction
/// makes the projected vector irrational, so the subtraction that forms the perpendicular
/// residual leaves ~2 ulps of the 1e6-scale vector (~2e-10) of rounding noise, above the
/// 1e-10 point tolerance. The acceptance floor tracks that noise, so the true hit survives
/// at 1e6 and 1e9 away.
#[test]
fn oblique_distant_origin_hit_is_found() {
    let surf = planar_patch(1.0);
    let dhat = Vector3::new(1.0, 1.0, 1.0) / 3.0f64.sqrt();
    let hit = p3(0.5, 0.5, 0.0);
    for dist in [1e6_f64, 1e9] {
        let o = hit - dhat * dist;
        let line = Line3D::create(o, o + dhat * (2.0 * dist)).unwrap();
        let hits = line.intersect_with_surface(&surf).unwrap();
        assert_eq!(hits.len(), 1, "dist {dist}: {hits:?}");
        assert!(
            hits.as_slice()[0].distance_to(hit) < 1e-9,
            "dist {dist}: {hits:?}"
        );
    }
}

/// An anisotropic knot scale — the u span compressed to `[0, 1e-8]`
/// while v keeps `[0, 1]` — makes one Jacobian column a derivative of `1e8` against an entry
/// of `1`. The raw determinant then sits far below the squared-entry scale of the well-scaled
/// column and the singularity guard rejected every seed of a transversal crossing. The
/// scale-invariant guard (the sine of the angle between the component-gradient columns)
/// accepts it: the unit square reparameterised this way still gives its interior hit.
#[test]
fn anisotropic_knot_scales_keep_transversal_hit() {
    // Same control points as the unit patch; only the u knot span carries the reparameterisation.
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let ku = [0.0, 0.0, 1e-8, 1e-8];
    let kv = [0.0, 0.0, 1.0, 1.0];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &ku,
        &kv,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(0.5, 0.5, -1.0), p3(0.5, 0.5, 1.0)).unwrap();
    let hits = line.intersect_with_surface(&Surface::Nurbs(surf)).unwrap();
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert!(
        hits.as_slice()[0].distance_to(p3(0.5, 0.5, 0.0)) < 1e-12,
        "{hits:?}"
    );
}

/// A knot span one ulp wide at `2^33` (width `2^-19`, far above the
/// `1e-12`-relative split floor) has a midpoint that rounds onto an endpoint, so the naive
/// `0.5 * (u0 + u1)` split reproduced the parent cell and the stack grew until memory
/// exhaustion. The strictly-interior midpoint split turns the cell into a leaf instead. The
/// crossing of the image square exists geometrically, but its parameter preimage is the
/// unrepresentable midpoint of `[a, a']`, so no hit is reported (a hit needs the line and
/// surface points to agree within 1e-10); a regressed split hangs this test instead.
#[test]
fn ulp_width_knot_span_terminates() {
    let a = 2.0f64.powi(33);
    let ap = a.next_up();
    let knots = [a, a, ap, ap];
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(0.5, 0.5, -1.0), p3(0.5, 0.5, 1.0)).unwrap();
    let hits = line.intersect_with_surface(&Surface::Nurbs(surf)).unwrap();
    assert_eq!(hits.len(), 0, "{hits:?}");
}

/// The same `2^33` knot magnitude with a representable span
/// start (`[0, 0, a, a']`) keeps folding the unit square over two spans and reports its
/// interior hit; the strictly-interior midpoint split must not change that.
#[test]
fn folded_unit_square_over_ulp_span_reports_hit() {
    let a = 2.0f64.powi(33);
    let ap = a.next_up();
    let knots = [0.0, 0.0, a, ap];
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(0.5, 0.5, -1.0), p3(0.5, 0.5, 1.0)).unwrap();
    let hits = line.intersect_with_surface(&Surface::Nurbs(surf)).unwrap();
    assert_eq!(hits.len(), 1, "{hits:?}");
    assert!(
        hits.as_slice()[0].distance_to(p3(0.5, 0.5, 0.0)) < 1e-9,
        "{hits:?}"
    );
}

/// Two transverse interior hits below an unseeded quadrant are
/// reported. The patch `S(u, v) = (v, fY, fZ)` with `fY = (u−0.26)² + (v−0.25)² − 0.0004`
/// and `fZ = (u−0.25)² + (v−0.25)² − 0.0004` carries the circle residuals of two
/// radius-0.02 circles centred at (0.26, 0.25) and (0.25, 0.25) in UV; they cross
/// transversely at `(0.255, 0.25 ± √0.000375)`, so the X-directed line meets the patch at
/// `x = v = 0.25 ∓ √0.000375`. Both residuals stay positive on the domain boundary, so the
/// boundary sweep seeds nothing, and the hits sit below a quadrant the split tree must
/// localise on its own, with cell bounds that tighten as the cells shrink.
#[test]
fn unseeded_transverse_hits_are_reported() {
    let fy_u = bern2(-0.52, 0.0676);
    let fy_v = bern2(-0.5, 0.0625 - 0.0004);
    let fz_u = bern2(-0.5, 0.0625);
    let fz_v = fy_v;
    let mut cps = Vec::new();
    for i in 0..3 {
        for j in 0..3 {
            cps.push(p3((j as f64) / 2.0, fy_u[i] + fy_v[j], fz_u[i] + fz_v[j]));
        }
    }
    let knots = [0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let surf = NurbsSurface::create(
        2,
        2,
        3,
        3,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(0.0, 0.0, 0.0), p3(1.0, 0.0, 0.0)).unwrap();
    let hits = line.intersect_with_surface(&Surface::Nurbs(surf)).unwrap();
    assert_eq!(hits.len(), 2, "{hits:?}");
    let lo = 0.25 - 0.000375f64.sqrt();
    let hi = 0.25 + 0.000375f64.sqrt();
    assert!(
        hits.as_slice()[0].distance_to(p3(lo, 0.0, 0.0)) < 1e-9,
        "{hits:?}"
    );
    assert!(
        hits.as_slice()[1].distance_to(p3(hi, 0.0, 0.0)) < 1e-9,
        "{hits:?}"
    );
}

/// A line lying in a NURBS surface over a run reports one point at the low end of the run,
/// in line order.
#[test]
fn nurbs_overlap_reports_run_start() {
    // Planar patch [0,1]².
    let flat = Surface::Nurbs(
        NurbsSurface::create(
            1,
            1,
            2,
            2,
            &[
                p3(0.0, 0.0, 0.0),
                p3(1.0, 0.0, 0.0),
                p3(0.0, 1.0, 0.0),
                p3(1.0, 1.0, 0.0),
            ],
            &[0.0, 0.0, 1.0, 1.0],
            &[0.0, 0.0, 1.0, 1.0],
            &[],
            NurbsSurfaceProperties::OPEN,
            NurbsSurfaceProperties::OPEN,
        )
        .unwrap(),
    );
    let one = |h: PointHits, want: Point3| {
        assert_eq!(h.len(), 1, "{h:?}");
        assert!(h[0].distance_to(want) < 1e-9, "{h:?}");
    };
    // Half in, half out.
    let half = Line3D::create(p3(0.5, 0.5, 0.0), p3(1.5, 0.5, 0.0)).unwrap();
    one(
        half.intersect_with_surface(&flat).unwrap(),
        p3(0.5, 0.5, 0.0),
    );
    let back = Line3D::create(p3(1.5, 0.5, 0.0), p3(0.5, 0.5, 0.0)).unwrap();
    one(
        back.intersect_with_surface(&flat).unwrap(),
        p3(1.0, 0.5, 0.0),
    );
    // Fully inside.
    let full = Line3D::create(p3(0.2, 0.5, 0.0), p3(0.8, 0.5, 0.0)).unwrap();
    one(
        full.intersect_with_surface(&flat).unwrap(),
        p3(0.2, 0.5, 0.0),
    );
    // An infinite line in the patch's plane.
    let inf = InfiniteLine3D::create(p3(0.0, 0.5, 0.0), Vector3::X).unwrap();
    one(
        inf.intersect_with_surface(&flat).unwrap(),
        p3(0.0, 0.5, 0.0),
    );
}

/// A line tangent to a NURBS surface reports its contact once.
#[test]
fn nurbs_tangency_is_reported_once() {
    // Patch S(u,v) = (u, v, u²) on [0,2]×[0,1]: z = u² has Bernstein coefficients
    // [0, 0, 4] on u ∈ [0,2]; y = v is the identity; z is independent of v.
    let zu = [0.0_f64, 0.0, 4.0];
    let mut cps = Vec::new();
    for (i, &z) in zu.iter().enumerate() {
        for j in 0..2 {
            cps.push(p3(i as f64, j as f64, z));
        }
    }
    let par = Surface::Nurbs(
        NurbsSurface::create(
            2,
            1,
            3,
            2,
            &cps,
            &[0.0, 0.0, 0.0, 2.0, 2.0, 2.0],
            &[0.0, 0.0, 1.0, 1.0],
            &[],
            NurbsSurfaceProperties::OPEN,
            NurbsSurfaceProperties::OPEN,
        )
        .unwrap(),
    );
    // The tangent line at (1, 0.5, 1): direction S_u = (1, 0, 2u) at u = 1 is (1, 0, 2).
    let line = Line3D::create(p3(-1.0, 0.5, -3.0), p3(3.0, 0.5, 5.0)).unwrap();
    let h = line.intersect_with_surface(&par).unwrap();
    assert_eq!(h.len(), 1, "{h:?}");
    assert!(h[0].distance_to(p3(1.0, 0.5, 1.0)) < 1e-9, "{h:?}");
}

/// A crossing whose parameters cannot be represented is not reported: with knots one ulp
/// apart only the corner parameters exist, and no corner lies on the line.
#[test]
fn ulp_span_crossing_reports_nothing() {
    let a = 2.0f64.powi(33);
    let ap = a.next_up();
    let knots = [a, a, ap, ap];
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
    ];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    let line = Line3D::create(p3(0.5, 0.5, -1.0), p3(0.5, 0.5, 1.0)).unwrap();
    assert!(
        line.intersect_with_surface(&Surface::Nurbs(surf))
            .unwrap()
            .is_empty()
    );
}

/// Every transverse crossing is reported, however many there are.
#[test]
fn dense_crossings_are_all_reported() {
    // A degree-2 surface with dense uniform knots and alternating control values: y depends
    // on u only, x and z on v only, so the X axis meets it at one point per root of z(v).
    let mut knots = vec![0.0, 0.0, 0.0];
    for i in 1..40 {
        knots.push(i as f64 / 40.0);
    }
    knots.push(1.0);
    knots.push(1.0);
    knots.push(1.0);
    let ncp = knots.len() - 3;
    let mut cps = Vec::new();
    for i in 0..ncp {
        for j in 0..ncp {
            let y = if i % 2 == 0 { 1.0 } else { -1.0 };
            let z = if j % 2 == 0 { 1.0 } else { -1.0 };
            cps.push(p3(j as f64 / (ncp as f64 - 1.0), y, z));
        }
    }
    let surf = NurbsSurface::create(
        2,
        2,
        ncp,
        ncp,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    // The roots of z(v), counted on a fine grid.
    let samples = 20_000;
    let z = |v: f64| surf.point_at(p2(0.5, v)).unwrap().z;
    let mut roots = 0;
    for k in 0..samples {
        let (a, b) = (k as f64 / samples as f64, (k + 1) as f64 / samples as f64);
        if (z(a) < 0.0) != (z(b) < 0.0) {
            roots += 1;
        }
    }
    // x rises with v alone, so the surface point under a hit is found by bisection on x;
    // y(u) = 0 has solutions, so the hit is on the surface when z there is zero. (The
    // closest-point projection can settle on a local minimum of this oscillating surface.)
    let x = |v: f64| surf.point_at(p2(0.5, v)).unwrap().x;
    let surf_z_under = |hx: f64| {
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if x(mid) < hx {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        z(0.5 * (lo + hi))
    };
    let surface = Surface::Nurbs(surf.clone());
    let line = InfiniteLine3D::create(p3(0.0, 0.0, 0.0), Vector3::X).unwrap();
    let hits = line.intersect_with_surface(&surface).unwrap();
    assert_eq!(hits.len(), roots, "{hits:?}");
    for h in hits.iter() {
        let dz = surf_z_under(h.x);
        assert!(dz.abs() <= 1e-10 && h.y == 0.0 && h.z == 0.0, "{h:?} {dz}");
    }
}

/// A crossing at a corner of the parameter domain is reported from either line direction.
#[test]
fn corner_contact_hit_in_both_directions() {
    // Patch S(u, v) = (u, v, -u - v) on [0, 1]^2: the X axis meets it transversely at its
    // corner (0, 0, 0).
    let cps = [
        p3(0.0, 0.0, 0.0),
        p3(0.0, 1.0, -1.0),
        p3(1.0, 0.0, -1.0),
        p3(1.0, 1.0, -2.0),
    ];
    let knots = [0.0, 0.0, 1.0, 1.0];
    let surf = NurbsSurface::create(
        1,
        1,
        2,
        2,
        &cps,
        &knots,
        &knots,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap();
    for line in [
        InfiniteLine3D::create(p3(-1.0, 0.0, 0.0), Vector3::X).unwrap(),
        InfiniteLine3D::create(p3(1.0, 0.0, 0.0), Vector3::new(-1.0, 0.0, 0.0)).unwrap(),
    ] {
        let hits = line
            .intersect_with_surface(&Surface::Nurbs(surf.clone()))
            .unwrap();
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert!(hits[0].distance_to(p3(0.0, 0.0, 0.0)) < 1e-12, "{hits:?}");
    }
}
