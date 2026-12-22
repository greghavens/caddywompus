//! Behaviour of the provided evaluator methods and adapters, checked against closed-form
//! geometry.

mod common;

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use common::{Circle2, Cylinder, Helix3, Line3, PlaneXY, Segment3, Sphere};
use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, CurveEvaluator2, CurveEvaluator3, CurveOnSurface, EvalError,
    IsoCurve, IsoDirection, Singularities, SurfaceDerivatives, SurfaceEvaluator,
    fusion_parametric_range, iso_direction_from_flag, principal_curvatures, surface_normal,
};
use cw_math::{Interval, Point2, Point3, Vector2, Vector3};

fn close(a: f64, b: f64, eps: f64) -> bool {
    (a - b).abs() <= eps
}

#[test]
fn extents_and_end_points() {
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(3.0, 4.0, 0.0),
    };
    assert_eq!(seg.parameter_extents(), Some((0.0, 1.0)));
    assert_eq!(
        seg.end_points(),
        Ok((Some(Point3::ORIGIN), Some(Point3::new(3.0, 4.0, 0.0))))
    );
    assert!(!seg.is_closed());
    let line = Line3 {
        origin: Point3::ORIGIN,
        direction: Vector3::X,
    };
    assert_eq!(line.parameter_extents(), None);
    assert_eq!(line.end_points(), Ok((None, None)));
    let circle = Circle2 {
        center: Point2::ORIGIN,
        radius: 2.0,
    };
    assert!(circle.is_closed() && circle.is_periodic());
}

#[test]
fn out_of_range_and_batches() {
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    assert_eq!(
        seg.point_at(1.5),
        Err(EvalError::ParameterOutOfRange { parameter: 1.5 })
    );
    let params = [0.0, 0.25, 1.0];
    let mut out = [Point3::ORIGIN; 3];
    seg.points_at(&params, &mut out).unwrap();
    assert_eq!(out[1], Point3::new(0.25, 0.0, 0.0));
    let mut short = [Point3::ORIGIN; 2];
    assert_eq!(
        seg.points_at(&params, &mut short),
        Err(EvalError::LengthMismatch {
            expected: 3,
            actual: 2
        })
    );
    let bad = [0.0, 2.0];
    let mut out2 = [Point3::new(7.0, 7.0, 7.0); 2];
    assert!(seg.points_at(&bad, &mut out2).is_err());
    assert_eq!(out2, [Point3::new(7.0, 7.0, 7.0); 2]);
    let mut empty: [Point3; 0] = [];
    assert_eq!(seg.points_at(&[], &mut empty), Err(EvalError::EmptyInput));
    // A full circle accepts any finite parameter.
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    assert!(
        c.point_at(10.0 * TAU + FRAC_PI_2)
            .unwrap()
            .is_equal_to_by_tolerance(Point2::new(0.0, 1.0), 1e-12)
    );
}

#[test]
fn tangent_and_curvature() {
    let c = Circle2 {
        center: Point2::new(1.0, 1.0),
        radius: 2.0,
    };
    // The tangent is the raw first derivative: length 2 on a circle of radius 2.
    let t = c.tangent(0.0).unwrap();
    assert!(t.is_equal_to(Vector2::new(0.0, 2.0)));
    let (dir, k) = c.curvature(0.0).unwrap();
    assert!(close(k, 0.5, 1e-15));
    assert!(dir.is_equal_to(-Vector2::X));
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(2.0, 0.0, 0.0),
    };
    assert_eq!(seg.curvature(0.5), Ok((Vector3::ZERO, 0.0)));
    assert_eq!(seg.tangent(0.3), Ok(Vector3::new(2.0, 0.0, 0.0)));
    let degenerate = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::ORIGIN,
    };
    assert_eq!(degenerate.tangent(0.5), Ok(Vector3::ZERO));
    let h = Helix3 {
        radius: 2.0,
        rise_per_radian: 1.0,
        turns: 2.0,
    };
    let (_, kh) = h.curvature(1.0).unwrap();
    assert!(close(kh, 2.0 / 5.0, 1e-15));
    let params = [0.0, 1.0, 2.0];
    let mut dirs = [Vector3::ZERO; 3];
    let mut ks = [0.0; 3];
    h.curvatures(&params, &mut dirs, &mut ks).unwrap();
    assert!(ks.iter().all(|&k| close(k, 0.4, 1e-15)));
    let mut tangents = [Vector3::ZERO; 3];
    h.tangents(&params, &mut tangents).unwrap();
    assert!(
        tangents
            .iter()
            .all(|t| close(t.length(), 5f64.sqrt(), 1e-15))
    );
}

#[test]
fn arc_length_closed_forms() {
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 3.0,
    };
    assert!(close(c.length_between(0.0, TAU).unwrap(), 6.0 * PI, 1e-12));
    assert!(close(c.length_between(TAU, 0.0).unwrap(), 6.0 * PI, 1e-12));
    let h = Helix3 {
        radius: 2.0,
        rise_per_radian: 1.0,
        turns: 3.0,
    };
    let speed = 5f64.sqrt();
    assert!(close(
        h.length_between(0.5, 10.0).unwrap(),
        9.5 * speed,
        1e-11
    ));
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(3.0, 4.0, 0.0),
    };
    assert!(close(seg.length_between(0.0, 1.0).unwrap(), 5.0, 1e-14));
    assert_eq!(seg.length_between(0.5, 0.5), Ok(0.0));
}

#[test]
fn parameter_at_length() {
    let h = Helix3 {
        radius: 2.0,
        rise_per_radian: 1.0,
        turns: 3.0,
    };
    let speed = 5f64.sqrt();
    let t = h.parameter_at_length(1.0, 4.0 * speed).unwrap();
    assert!(close(t, 5.0, 1e-11));
    let back = h.parameter_at_length(5.0, -4.0 * speed).unwrap();
    assert!(close(back, 1.0, 1e-11));
    // Past the end of a bounded 3D curve: no error, the search ends just below the end.
    let end = h.parameter_at_length(1.0, 1e3).unwrap();
    assert!(end > 6.0 * PI - 1e-9 && end <= 6.0 * PI, "{end}");
    // Unbounded line.
    let line = Line3 {
        origin: Point3::ORIGIN,
        direction: Vector3::new(0.0, 2.0, 0.0),
    };
    assert!(close(
        line.parameter_at_length(0.0, 10.0).unwrap(),
        5.0,
        1e-12
    ));
    assert!(close(
        line.parameter_at_length(0.0, -10.0).unwrap(),
        -5.0,
        1e-12
    ));
    // A 2D circle clamps first: the forward length to the upper end is 2π, less than 3π.
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    assert_eq!(c.parameter_at_length(0.0, 3.0 * PI), Ok(TAU));
    assert!(close(c.parameter_at_length(0.0, 1.0).unwrap(), 1.0, 1e-15));
    // Lengths to the lower end are measured forward around the circle (2π − 1 from 1 to
    // 0), so any length below that returns the lower end.
    assert_eq!(c.parameter_at_length(1.0, 0.0), Ok(0.0));
}

#[test]
fn strokes() {
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    let mut out = Vec::new();
    seg.strokes(0.0, 1.0, 0.01, &mut out).unwrap();
    assert_eq!(out, vec![Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)]);
    assert_eq!(
        seg.strokes(0.0, 1.0, 0.0, &mut out),
        Err(EvalError::InvalidTolerance)
    );
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    let mut pts = Vec::new();
    c.strokes(0.0, TAU, 1e-3, &mut pts).unwrap();
    assert_eq!(pts.first(), Some(&Point2::new(1.0, 0.0)));
    assert!(
        pts.last()
            .unwrap()
            .is_equal_to_by_tolerance(Point2::new(1.0, 0.0), 1e-12)
    );
    // Every chord midpoint is within tolerance of the circle.
    for w in pts.windows(2) {
        let m = w[0].midpoint(w[1]);
        assert!(1.0 - m.as_vector().length() <= 1e-3 + 1e-15);
    }
}

#[test]
fn parameter_at_point() {
    let h = Helix3 {
        radius: 2.0,
        rise_per_radian: 1.0,
        turns: 3.0,
    };
    let p = h.point_at(4.0).unwrap();
    assert!(close(h.parameter_at_point(p).unwrap(), 4.0, 1e-12));
    let pts = [h.point_at(1.0).unwrap(), h.point_at(2.0).unwrap()];
    let mut out = [0.0; 2];
    h.parameters_at_points(&pts, &mut out).unwrap();
    assert!(close(out[0], 1.0, 1e-12) && close(out[1], 2.0, 1e-12));
}

#[test]
fn trait_objects() {
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    let dyn2: &dyn CurveEvaluator2 = &c;
    assert_eq!(dyn2.parameter_range(), Interval::new(0.0, TAU));
    let h = Helix3 {
        radius: 1.0,
        rise_per_radian: 0.0,
        turns: 1.0,
    };
    let dyn3: &dyn CurveEvaluator3 = &h;
    assert!(close(dyn3.length_between(0.0, PI).unwrap(), PI, 1e-12));
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    let surf: &dyn SurfaceEvaluator = &s;
    let iso = IsoCurve::with_span(surf, 0.0, IsoDirection::U, surf.u_range()).unwrap();
    assert!(close(iso.length_between(0.0, TAU).unwrap(), TAU, 1e-12));
}

#[test]
fn sphere_normals_and_curvature() {
    let s = Sphere {
        center: Point3::new(1.0, 2.0, 3.0),
        radius: 2.0,
    };
    let uv = Point2::new(0.3, 0.4);
    let p = s.point_at(uv).unwrap();
    let n = s.normal_at_parameter(uv).unwrap();
    assert!(n.is_equal_to_with((p - s.center) * 0.5, cw_math::Tolerance::new(1e-10, 1e-15)));
    let n2 = s.normal_at_point(p).unwrap();
    assert!((n2 - n).length() < 1e-15);
    // The curvature formula of the geometry evaluator (not the textbook +1/r): both outputs
    // are the same value on a sphere.
    let c = s.curvature(uv).unwrap();
    assert!(close(c.max_curvature, 0.589_377_052_905_487_6, 1e-12));
    assert!(close(c.min_curvature, 0.589_377_052_905_487_6, 1e-12));
    // Pole: the analytic normal of the fixture is exact there.
    let pole = s.normal_at_parameter(Point2::new(0.0, FRAC_PI_2)).unwrap();
    assert!((pole - Vector3::Z).length() < 1e-15);
}

fn partials(du: Vector3, dv: Vector3) -> SurfaceDerivatives {
    SurfaceDerivatives {
        du,
        dv,
        ..SurfaceDerivatives::default()
    }
}

#[test]
fn surface_normal_absolute_rule_and_limit_normals() {
    // |du × dv|² = 1e-28 is below the absolute 1e-20: with zero second partials the limit
    // normal is zero too.
    assert_eq!(
        surface_normal(
            &partials(Vector3::X * 1e-7, Vector3::Y * 1e-7),
            false,
            false
        ),
        Vector3::ZERO
    );
    // |du × dv|² = 1e-20 is enough.
    assert_eq!(
        surface_normal(
            &partials(Vector3::X * 1e-5, Vector3::Y * 1e-5),
            false,
            false
        ),
        Vector3::Z
    );
    assert_eq!(
        surface_normal(&partials(Vector3::ZERO, Vector3::ZERO), false, false),
        Vector3::ZERO
    );
    assert_eq!(
        surface_normal(&partials(Vector3::ZERO, Vector3::Y), false, false),
        Vector3::ZERO
    );
    // A zero du takes duv × dv, flipped past the V midpoint.
    let pole = SurfaceDerivatives {
        duv: Vector3::X,
        ..partials(Vector3::ZERO, Vector3::Y)
    };
    assert_eq!(surface_normal(&pole, false, false), Vector3::Z);
    assert_eq!(surface_normal(&pole, true, true), -Vector3::Z);
    // A zero dv takes du × duv, flipped past the U midpoint.
    let seam = SurfaceDerivatives {
        duv: Vector3::Y,
        ..partials(Vector3::X, Vector3::ZERO)
    };
    assert_eq!(surface_normal(&seam, false, false), Vector3::Z);
    assert_eq!(surface_normal(&seam, true, false), -Vector3::Z);
    // Parallel partials: a = duu × dv + du × duv, b = du × dvv + duv × dv; the longer wins
    // (b on a tie).
    let parallel = SurfaceDerivatives {
        duv: Vector3::Y,
        ..partials(Vector3::X, Vector3::X * 3.0)
    };
    assert_eq!(surface_normal(&parallel, false, false), -Vector3::Z);
    assert_eq!(surface_normal(&parallel, false, true), Vector3::Z);
}

#[test]
fn plane_curvature_reports_the_flat_sentinel() {
    let c = principal_curvatures(&partials(Vector3::X, Vector3::Y), Vector3::Z);
    assert_eq!((c.max_curvature, c.min_curvature), (-1e12, -1e12));
    assert_eq!(c.max_tangent, Vector3::ZERO);
}

#[test]
fn singularities_have_no_fixed_limit() {
    let s = Singularities::new(&[0.0, 1.0, 2.0, 3.0, 4.0, 5.0]);
    assert_eq!(s.as_slice(), &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0]);
    assert!(Singularities::NONE.is_empty());
}

#[test]
fn parametric_range_half_bounded() {
    let r = fusion_parametric_range(
        Interval::new(f64::NEG_INFINITY, 2.0),
        Interval::new(3.0, f64::INFINITY),
    );
    assert_eq!((r.min.x, r.max.x), (-f64::MAX, 2.0));
    assert_eq!((r.min.y, r.max.y), (3.0, f64::MAX));
    let both = fusion_parametric_range(Interval::new(-1.0, 4.0), Interval::UNBOUNDED);
    assert_eq!((both.min.x, both.max.x), (-1.0, 4.0));
    assert_eq!((both.min.y, both.max.y), (0.0, 0.0));
}

/// `(t, a·sin(2π f t))` over `[0, 1]`.
struct SineWave {
    amplitude: f64,
    frequency: f64,
}

impl CurveEvaluator for SineWave {
    type Point = Point2;
    type Vector = Vector2;
    fn parameter_range(&self) -> Interval {
        Interval::new(0.0, 1.0)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point2, Vector2>, EvalError> {
        let w = TAU * self.frequency;
        let (s, c) = (w * t).sin_cos();
        let a = self.amplitude;
        Ok(CurveDerivatives {
            point: Point2::new(t, a * s),
            d1: Vector2::new(1.0, a * w * c),
            d2: Vector2::new(0.0, -a * w * w * s),
            d3: Vector2::new(0.0, -a * w * w * w * c),
        })
    }
    fn parameter_at_point(&self, p: Point2) -> Result<f64, EvalError> {
        Ok(p.x.clamp(0.0, 1.0))
    }
}

fn distance_to_polyline(p: Point2, poly: &[Point2]) -> f64 {
    poly.windows(2)
        .map(|w| {
            let ab = w[1] - w[0];
            let ap = p - w[0];
            let t = (ap.dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
            (ap - ab * t).length()
        })
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn strokes_cover_features_between_probe_points() {
    // Every quarter point of [0, 1] is a zero of sin(8πt), so the midpoint of every
    // power-of-two span lies on its chord; the off-centre probes must still force
    // subdivision.
    let c = SineWave {
        amplitude: 1.0,
        frequency: 4.0,
    };
    let tol = 0.01;
    let mut pts = Vec::new();
    c.strokes(0.0, 1.0, tol, &mut pts).unwrap();
    assert!(pts.len() > 2);
    assert_eq!(pts.first(), Some(&Point2::ORIGIN));
    for i in 0..=4000 {
        let p = c.point_at(f64::from(i) / 4000.0).unwrap();
        assert!(distance_to_polyline(p, &pts) <= tol * 1.05, "sample {i}");
    }
    // A straight piece keeps exactly its two end points even at a tight tolerance.
    let flat = SineWave {
        amplitude: 0.0,
        frequency: 1.0,
    };
    flat.strokes(0.0, 1.0, 1e-12, &mut pts).unwrap();
    assert_eq!(pts, vec![Point2::ORIGIN, Point2::new(1.0, 0.0)]);
}

#[test]
fn strokes_full_circle_covers_the_arc() {
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    let tol = 1e-3;
    let mut pts = Vec::new();
    c.strokes(0.0, TAU, tol, &mut pts).unwrap();
    for i in 0..=2000 {
        let p = c.point_at(TAU * f64::from(i) / 2000.0).unwrap();
        assert!(distance_to_polyline(p, &pts) <= tol + 1e-12, "sample {i}");
    }
}

/// Bounded curve whose start cannot be evaluated.
struct FailsAtStart;

impl CurveEvaluator for FailsAtStart {
    type Point = Point2;
    type Vector = Vector2;
    fn parameter_range(&self) -> Interval {
        Interval::new(0.0, 1.0)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point2, Vector2>, EvalError> {
        if t == 0.0 {
            return Err(EvalError::Degenerate);
        }
        Ok(CurveDerivatives {
            point: Point2::new(t, 0.0),
            d1: Vector2::X,
            d2: Vector2::ZERO,
            d3: Vector2::ZERO,
        })
    }
    fn parameter_at_point(&self, p: Point2) -> Result<f64, EvalError> {
        Ok(p.x)
    }
}

/// Unit-parameter line whose derivative is too large to square.
struct HugeLine;

impl CurveEvaluator for HugeLine {
    type Point = Point2;
    type Vector = Vector2;
    fn parameter_range(&self) -> Interval {
        Interval::new(0.0, 1.0)
    }
    fn evaluate(
        &self,
        t: f64,
        _order: usize,
    ) -> Result<CurveDerivatives<Point2, Vector2>, EvalError> {
        Ok(CurveDerivatives {
            point: Point2::new(1e200 * t, 0.0),
            d1: Vector2::new(1e200, 0.0),
            d2: Vector2::ZERO,
            d3: Vector2::ZERO,
        })
    }
    fn parameter_at_point(&self, p: Point2) -> Result<f64, EvalError> {
        Ok(p.x / 1e200)
    }
}

#[test]
fn end_points_report_evaluation_failure() {
    assert_eq!(FailsAtStart.end_points(), Err(EvalError::Degenerate));
    assert!(!FailsAtStart.is_closed());
}

#[test]
fn length_edge_cases() {
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    // Equal bounds still validate the parameter.
    assert_eq!(
        seg.length_between(2.0, 2.0),
        Err(EvalError::ParameterOutOfRange { parameter: 2.0 })
    );
    assert_eq!(seg.length_between(0.5, 0.5), Ok(0.0));
    // An infinite speed gives an infinite length without refining.
    assert_eq!(HugeLine.length_between(0.0, 1.0), Ok(f64::INFINITY));
    // General curves have a signed length.
    let h = Helix3 {
        radius: 1.0,
        rise_per_radian: 0.0,
        turns: 1.0,
    };
    assert!(close(h.length_between(1.0, 0.0).unwrap(), -1.0, 1e-12));
    // Collapsed segment fixture: parameter of its own point is defined.
    let dot = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::ORIGIN,
    };
    assert_eq!(dot.parameter_at_point(Point3::ORIGIN), Ok(0.0));
}

#[test]
fn cylinder_curvature_and_range() {
    let c = Cylinder { radius: 4.0 };
    // dvv and duv vanish and the normal is perpendicular to dv: the flat sentinel.
    let pc = c.curvature(Point2::new(1.0, 2.0)).unwrap();
    assert_eq!((pc.max_curvature, pc.min_curvature), (-1e12, -1e12));
    assert_eq!(pc.max_tangent.length(), 0.0);
    // Curvature and normals are evaluated at any parameter.
    assert!(c.curvature(Point2::new(100.0, 2.0)).is_ok());
    let r = c.parametric_range();
    assert_eq!((r.min.x, r.max.x), (0.0, TAU));
    assert_eq!((r.min.y, r.max.y), (0.0, 0.0));
    let a = c.param_anomaly();
    assert_eq!(
        a.periodicity_u.map(|p| (p.period, p.start)),
        Some((TAU, 0.0))
    );
    assert_eq!(a.periodicity_v, None);
    assert!(!a.unbounded_u && a.unbounded_v);
    assert!(c.is_closed_in_u() && !c.is_closed_in_v());
    assert_eq!(c.area(), Err(EvalError::NotSupported));
    assert!(c.is_parameter_on_face(Point2::new(1.0, -1e9)));
    assert!(!c.is_parameter_on_face(Point2::new(7.0, 0.0)));
}

#[test]
fn sphere_anomaly() {
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    let a = s.param_anomaly();
    assert_eq!(a.singularities_v.as_slice(), &[-FRAC_PI_2, FRAC_PI_2]);
    assert!(a.singularities_u.is_empty());
    assert!(!a.unbounded_u && !a.unbounded_v);
}

#[test]
fn plane_range_and_batches() {
    let p = PlaneXY {
        origin: Point3::new(0.0, 0.0, 1.0),
    };
    let r = p.parametric_range();
    assert_eq!((r.min, r.max), (Point2::ORIGIN, Point2::ORIGIN));
    let uvs = [Point2::new(1.0, 2.0), Point2::new(-1.0, 0.5)];
    let mut pts = [Point3::ORIGIN; 2];
    p.points_at(&uvs, &mut pts).unwrap();
    assert_eq!(pts[0], Point3::new(1.0, 2.0, 1.0));
    let mut ns = [Vector3::ZERO; 2];
    p.normals_at_parameters(&uvs, &mut ns).unwrap();
    assert_eq!(ns, [Vector3::Z; 2]);
    let mut du = [Vector3::ZERO; 2];
    let mut dv = [Vector3::ZERO; 1];
    assert!(p.first_derivatives(&uvs, &mut du, &mut dv).is_err());
    let mut back = [Point2::ORIGIN; 2];
    p.parameters_at_points(&pts, &mut back).unwrap();
    assert_eq!(back, uvs);
    let c = p.curvature(Point2::new(3.0, 3.0)).unwrap();
    assert_eq!((c.max_curvature, c.min_curvature), (-1e12, -1e12));
    let mut none: [Vector3; 0] = [];
    assert_eq!(
        p.normals_at_parameters(&[], &mut none),
        Err(EvalError::EmptyInput)
    );
}

#[test]
fn iso_curves() {
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 2.0,
    };
    // Running along U at latitude π/4: a circle of radius 2 cos(π/4).
    let iso =
        IsoCurve::with_span(&s, FRAC_PI_4, iso_direction_from_flag(true), s.u_range()).unwrap();
    assert!(iso.is_closed() && iso.is_periodic());
    assert!(close(
        iso.length_between(0.0, TAU).unwrap(),
        TAU * 2.0 * FRAC_PI_4.cos(),
        1e-12
    ));
    let (_, k) = iso.curvature(0.3).unwrap();
    assert!(close(k, 1.0 / (2.0 * FRAC_PI_4.cos()), 1e-14));
    // Running along V: a half meridian.
    let mer = IsoCurve::with_span(&s, 0.5, iso_direction_from_flag(false), s.v_range()).unwrap();
    assert_eq!(mer.direction(), IsoDirection::V);
    assert!(close(
        mer.length_between(-FRAC_PI_2, FRAC_PI_2).unwrap(),
        2.0 * PI,
        1e-12
    ));
    assert!(!mer.is_closed());
    let p = mer.point_at(0.2).unwrap();
    assert!(close(mer.parameter_at_point(p).unwrap(), 0.2, 1e-12));
    // Fixed parameter outside the other direction's range.
    assert!(IsoCurve::with_span(&s, 2.0, IsoDirection::U, s.u_range()).is_err());
}

#[test]
fn trimmed_pieces_hooks_and_spans() {
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 2.0,
    };
    // Geometry evaluator: no iso curve, whatever the parameter and the flag; no error.
    let mut spans = vec![Interval::new(9.0, 9.0); 3];
    s.iso_curve_spans(0.25, IsoDirection::U, &mut spans)
        .unwrap();
    assert!(spans.is_empty());
    spans.push(Interval::new(9.0, 9.0));
    s.iso_curve_spans(0.25, IsoDirection::V, &mut spans)
        .unwrap();
    assert!(spans.is_empty());
    assert_eq!(s.iso_curve_spans(2.0, IsoDirection::U, &mut spans), Ok(()));
    assert!(spans.is_empty());
    let uv_curve = Circle2 {
        center: Point2::new(3.0, 0.1),
        radius: 0.4,
    };
    let dyn_s: &dyn SurfaceEvaluator = &s;
    dyn_s.model_curve_spans(&uv_curve, &mut spans).unwrap();
    assert_eq!(spans, vec![Interval::new(0.0, TAU)]);

    // A piece of a periodic iso curve is bounded and not periodic.
    let piece = IsoCurve::with_span(&s, 0.0, IsoDirection::U, Interval::new(1.0, 2.0)).unwrap();
    assert_eq!(piece.parameter_range(), Interval::new(1.0, 2.0));
    assert!(!piece.is_periodic() && !piece.is_closed());
    assert!(close(piece.length_between(1.0, 2.0).unwrap(), 2.0, 1e-12));
    assert_eq!(
        piece.point_at(3.0),
        Err(EvalError::ParameterOutOfRange { parameter: 3.0 })
    );
    let whole = IsoCurve::with_span(&s, 0.0, IsoDirection::U, Interval::new(0.0, TAU)).unwrap();
    assert!(whole.is_periodic() && whole.is_closed());
    assert_eq!(
        IsoCurve::with_span(&s, 0.0, IsoDirection::U, Interval::new(f64::NAN, 1.0)).err(),
        Some(EvalError::NonFinite)
    );

    // A piece of a mapped curve.
    let arc = CurveOnSurface::with_span(&s, &uv_curve, Interval::new(0.0, 1.0));
    assert!(!arc.is_periodic());
    assert!(arc.point_at(1.5).is_err());
    let full = CurveOnSurface::new(&s, &uv_curve);
    assert_eq!(arc.point_at(0.5), full.point_at(0.5));
    assert!(full.is_periodic());
}

#[test]
fn curve_on_surface_chain_rule() {
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.5,
    };
    let uv_curve = Circle2 {
        center: Point2::new(3.0, 0.1),
        radius: 0.4,
    };
    let cos = CurveOnSurface::new(&s, &uv_curve);
    // Compare derivatives with central finite differences of the next-lower derivative.
    let t = 0.7;
    let h = 1e-5;
    let d = cos.evaluate(t, 3).unwrap();
    let dp = cos.evaluate(t + h, 3).unwrap();
    let dm = cos.evaluate(t - h, 3).unwrap();
    let fd1 = (dp.point - dm.point) * (0.5 / h);
    let fd2 = (dp.d1 - dm.d1) * (0.5 / h);
    let fd3 = (dp.d2 - dm.d2) * (0.5 / h);
    assert!((fd1 - d.d1).length() < 1e-8);
    assert!((fd2 - d.d2).length() < 1e-8);
    assert!((fd3 - d.d3).length() < 1e-8);
    assert!(close(d.point.as_vector().length(), 1.5, 1e-15));
    let p = cos.point_at(1.1).unwrap();
    assert!(close(cos.parameter_at_point(p).unwrap(), 1.1, 1e-10));
}
