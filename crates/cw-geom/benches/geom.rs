//! Benchmarks of curve and surface evaluation, inverse evaluation and intersections.

use std::f64::consts::FRAC_PI_4;
use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use cw_geom::{
    Arc2D, Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, EllipticalCone, InfiniteLine3D, Line3D,
    Plane, Sphere, Surface, Torus,
};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};

fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn curve_evaluation(c: &mut Criterion) {
    let circle = Circle3D::create_by_center(Point3::ORIGIN, v(0.3, 0.2, 1.0), 2.0).unwrap();
    let ellipse = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 3.0, 1.0).unwrap();
    let arc = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, 2.0, true).unwrap();
    let mut g = c.benchmark_group("curve");
    g.bench_function("circle3d_evaluate_order3", |b| {
        b.iter(|| circle.evaluate(black_box(0.7), 3).unwrap());
    });
    g.bench_function("ellipse3d_point_at", |b| {
        b.iter(|| ellipse.point_at(black_box(0.7)).unwrap());
    });
    g.bench_function("arc2d_clockwise_point_at", |b| {
        b.iter(|| arc.point_at(black_box(0.7)).unwrap());
    });
    g.bench_function("ellipse3d_parameter_at_point", |b| {
        b.iter(|| {
            ellipse
                .parameter_at_point(black_box(p3(1.0, 2.0, 0.5)))
                .unwrap()
        });
    });
    g.bench_function("circle3d_curvature", |b| {
        b.iter(|| circle.curvature(black_box(0.7)).unwrap());
    });
    let mut out = [Point3::ORIGIN; 256];
    let params: Vec<f64> = (0..256).map(|i| f64::from(i) * 0.02).collect();
    g.bench_function("circle3d_points_at_256", |b| {
        b.iter(|| circle.points_at(black_box(&params), &mut out).unwrap());
    });
    g.finish();
}

fn v(x: f64, y: f64, z: f64) -> Vector3 {
    Vector3::new(x, y, z)
}

fn surface_evaluation(c: &mut Criterion) {
    let surfaces: [(&str, Surface); 5] = [
        (
            "plane",
            Plane::create(Point3::ORIGIN, v(0.1, 0.2, 1.0))
                .unwrap()
                .into(),
        ),
        (
            "cylinder",
            Cylinder::create(Point3::ORIGIN, Vector3::Z, 2.0)
                .unwrap()
                .into(),
        ),
        (
            "cone",
            Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4)
                .unwrap()
                .into(),
        ),
        (
            "sphere",
            Sphere::create(Point3::ORIGIN, 2.0).unwrap().into(),
        ),
        (
            "torus",
            Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0)
                .unwrap()
                .into(),
        ),
    ];
    let mut g = c.benchmark_group("surface");
    let uv = Point2::new(0.7, 0.4);
    let q = p3(1.0, 2.5, 0.7);
    for (name, s) in &surfaces {
        g.bench_function(format!("{name}_evaluate_order2"), |b| {
            b.iter(|| s.evaluate(black_box(uv), 2).unwrap());
        });
        g.bench_function(format!("{name}_normal"), |b| {
            b.iter(|| s.normal_at_parameter(black_box(uv)).unwrap());
        });
        g.bench_function(format!("{name}_parameter_at_point"), |b| {
            b.iter(|| s.parameter_at_point(black_box(q)).unwrap());
        });
    }
    let ec = EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 0.4).unwrap();
    g.bench_function("elliptical_cone_parameter_at_point", |b| {
        b.iter(|| ec.parameter_at_point(black_box(q)).unwrap());
    });
    g.finish();
}

fn intersections(c: &mut Criterion) {
    let line = Line3D::create(p3(-10.0, 0.1, 0.5), p3(10.0, -0.2, 0.4)).unwrap();
    let inf = InfiniteLine3D::create(p3(-10.0, 0.1, 0.5), v(1.0, 0.01, -0.01)).unwrap();
    let circle: Curve3D = Circle3D::create_by_center(Point3::ORIGIN, v(0.0, 0.1, 1.0), 2.0)
        .unwrap()
        .into();
    let ellipse: Curve3D = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 3.0, 1.0)
        .unwrap()
        .into();
    let torus: Surface = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0)
        .unwrap()
        .into();
    let sphere: Surface = Sphere::create(Point3::ORIGIN, 2.0).unwrap().into();
    let cyl: Surface = Cylinder::create(Point3::ORIGIN, v(0.1, 0.0, 1.0), 1.0)
        .unwrap()
        .into();
    let plane = Plane::create(p3(0.0, 0.0, 0.3), v(0.2, 0.1, 1.0)).unwrap();
    let mut g = c.benchmark_group("intersect");
    g.bench_function("line_circle", |b| {
        b.iter(|| line.intersect_with_curve(black_box(&circle)));
    });
    g.bench_function("line_ellipse", |b| {
        b.iter(|| line.intersect_with_curve(black_box(&ellipse)));
    });
    g.bench_function("line_sphere", |b| {
        b.iter(|| inf.intersect_with_surface(black_box(&sphere)).unwrap());
    });
    g.bench_function("line_cylinder", |b| {
        b.iter(|| inf.intersect_with_surface(black_box(&cyl)).unwrap());
    });
    g.bench_function("line_torus", |b| {
        b.iter(|| line.intersect_with_surface(black_box(&torus)).unwrap());
    });
    g.bench_function("plane_ellipse", |b| {
        b.iter(|| plane.intersect_with_curve(black_box(&ellipse)));
    });
    g.bench_function("plane_cylinder", |b| {
        b.iter(|| plane.intersect_with_surface(black_box(&cyl)).unwrap());
    });
    g.bench_function("plane_sphere", |b| {
        b.iter(|| plane.intersect_with_surface(black_box(&sphere)).unwrap());
    });
    let other = Plane::create(Point3::ORIGIN, v(1.0, 0.0, 0.2)).unwrap();
    g.bench_function("plane_plane", |b| {
        b.iter(|| plane.intersect_with_plane(black_box(&other)).unwrap());
    });
    g.finish();
}

criterion_group!(benches, curve_evaluation, surface_evaluation, intersections);
criterion_main!(benches);
