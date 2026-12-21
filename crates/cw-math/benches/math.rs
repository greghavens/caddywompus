//! Benchmarks of the hot value-type operations and the provided evaluator algorithms.

#[path = "../tests/common/mod.rs"]
mod common;

use std::hint::black_box;

use common::{Circle2, Helix3, Sphere};
use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{BoundingBox3, Matrix3, Matrix4, OrientedBoundingBox3, Point2, Point3, Vector3};

const N: usize = 1024;

fn points() -> Vec<Point3> {
    (0..N)
        .map(|i| {
            let t = i as f64 * 0.01;
            Point3::new(t.sin() * 10.0, t.cos() * 7.0, t)
        })
        .collect()
}

fn vectors(c: &mut Criterion) {
    let a = Vector3::new(1.0, 2.0, 3.0);
    let b = Vector3::new(-0.5, 4.0, 0.25);
    c.bench_function("vector3/normalize", |bn| {
        bn.iter(|| black_box(black_box(a).normalized()))
    });
    c.bench_function("vector3/cross", |bn| {
        bn.iter(|| black_box(black_box(a).cross(black_box(b))))
    });
    c.bench_function("vector3/angle_to", |bn| {
        bn.iter(|| black_box(black_box(a).angle_to(black_box(b))))
    });
    c.bench_function("vector3/is_parallel_to", |bn| {
        bn.iter(|| black_box(black_box(a).is_parallel_to(black_box(b))))
    });
    let p = Point3::new(1.0, 2.0, 3.0);
    let q = Point3::new(1.0, 2.0, 3.0 + 1e-11);
    c.bench_function("point3/is_equal_to", |bn| {
        bn.iter(|| black_box(black_box(p).is_equal_to(black_box(q))))
    });
}

fn matrices(c: &mut Criterion) {
    let r =
        Matrix4::rotation(0.3, Vector3::new(1.0, 2.0, 3.0), Point3::new(4.0, 5.0, 6.0)).unwrap();
    let s = Matrix4::rotate_to(Vector3::X, Vector3::new(1.0, 1.0, 1.0), None).unwrap();
    c.bench_function("matrix4/mul", |bn| {
        bn.iter(|| black_box(black_box(r) * black_box(s)))
    });
    c.bench_function("matrix4/inverse", |bn| {
        bn.iter(|| black_box(black_box(r).inverse()))
    });
    c.bench_function("matrix4/determinant", |bn| {
        bn.iter(|| black_box(black_box(r).determinant()))
    });
    c.bench_function("matrix4/rotate_to", |bn| {
        bn.iter(|| {
            black_box(Matrix4::rotate_to(
                black_box(Vector3::X),
                black_box(Vector3::new(0.3, 1.0, -2.0)),
                None,
            ))
        })
    });
    let src = points();
    let mut dst = vec![Point3::ORIGIN; N];
    c.bench_function("matrix4/transform_points_1024", |bn| {
        bn.iter(|| {
            r.transform_points(black_box(&src), &mut dst);
            black_box(&dst);
        })
    });
    let m2 = Matrix3::rotation(0.4, Point2::new(1.0, 2.0));
    c.bench_function("matrix3/inverse", |bn| {
        bn.iter(|| black_box(black_box(m2).inverse()))
    });
}

fn boxes(c: &mut Criterion) {
    let pts = points();
    c.bench_function("bbox3/from_points_1024", |bn| {
        bn.iter(|| black_box(BoundingBox3::from_points(black_box(&pts))))
    });
    let obb = OrientedBoundingBox3::new(
        Point3::ORIGIN,
        Vector3::new(1.0, 1.0, 0.0),
        Vector3::new(-1.0, 1.0, 0.0),
        10.0,
        5.0,
        3.0,
    )
    .unwrap();
    c.bench_function("obb/contains_1024", |bn| {
        bn.iter(|| black_box(pts.iter().filter(|p| obb.contains(**p)).count()))
    });
}

fn evaluators(c: &mut Criterion) {
    let h = Helix3 {
        radius: 2.0,
        rise_per_radian: 0.5,
        turns: 4.0,
    };
    let params: Vec<f64> = (0..N).map(|i| i as f64 * 0.02).collect();
    let mut out = vec![Point3::ORIGIN; N];
    c.bench_function("curve/points_at_1024", |bn| {
        bn.iter(|| {
            h.points_at(black_box(&params), &mut out).unwrap();
            black_box(&out);
        })
    });
    c.bench_function("curve/length_between", |bn| {
        bn.iter(|| black_box(h.length_between(0.0, black_box(20.0))))
    });
    c.bench_function("curve/parameter_at_length", |bn| {
        bn.iter(|| black_box(h.parameter_at_length(0.0, black_box(30.0))))
    });
    let circle = Circle2 {
        center: Point2::ORIGIN,
        radius: 10.0,
    };
    c.bench_function("curve/strokes_circle_1e-3", |bn| {
        bn.iter_batched(
            Vec::new,
            |mut v| {
                circle
                    .strokes(0.0, std::f64::consts::TAU, black_box(1e-3), &mut v)
                    .unwrap();
                v
            },
            BatchSize::SmallInput,
        )
    });
    // The intended use: one output buffer reused across calls, so no allocation after the
    // first call.
    let mut reused = Vec::new();
    c.bench_function("curve/strokes_circle_1e-3_reused_buffer", |bn| {
        bn.iter(|| {
            circle
                .strokes(0.0, std::f64::consts::TAU, black_box(1e-3), &mut reused)
                .unwrap();
            black_box(&reused);
        })
    });
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 3.0,
    };
    let uvs: Vec<Point2> = (0..N)
        .map(|i| Point2::new(i as f64 * 0.005, (i as f64 * 0.001) - 0.5))
        .collect();
    let mut normals = vec![Vector3::ZERO; N];
    c.bench_function("surface/normals_at_parameters_1024", |bn| {
        bn.iter(|| {
            s.normals_at_parameters(black_box(&uvs), &mut normals)
                .unwrap();
            black_box(&normals);
        })
    });
    c.bench_function("surface/curvature", |bn| {
        bn.iter(|| black_box(s.curvature(black_box(Point2::new(0.3, 0.4)))))
    });
}

criterion_group!(benches, vectors, matrices, boxes, evaluators);
criterion_main!(benches);
