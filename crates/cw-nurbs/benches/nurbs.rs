//! Benchmarks of the hot NURBS operations: evaluation (single and batch), projection, arc
//! length and the knot-level edits.

use std::hint::black_box;

use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_nurbs::basis::clamped_uniform_knots;
use cw_nurbs::{Direction, NurbsCurve3, NurbsSurface, NurbsSurfaceProperties, convert};

const N: usize = 1024;

/// A cubic curve with 24 control points (21 spans).
fn cubic() -> NurbsCurve3 {
    let n = 24;
    let pts: Vec<Point3> = (0..n)
        .map(|i| {
            let t = i as f64 * 0.4;
            Point3::new(t, t.sin() * 3.0, (0.7 * t).cos())
        })
        .collect();
    NurbsCurve3::create_non_rational(&pts, 3, &clamped_uniform_knots(3, n), false).unwrap()
}

/// A bicubic surface with 12 × 10 control points.
fn bicubic(rational: bool) -> NurbsSurface {
    let (nu, nv) = (12, 10);
    let mut pts = Vec::new();
    let mut ws = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let (x, y) = (i as f64, j as f64);
            pts.push(Point3::new(x, y, (0.5 * x).sin() * (0.3 * y).cos()));
            ws.push(1.0 + 0.1 * ((i + j) % 3) as f64);
        }
    }
    let w: &[f64] = if rational { &ws } else { &[] };
    NurbsSurface::create(
        3,
        3,
        nu,
        nv,
        &pts,
        &clamped_uniform_knots(3, nu),
        &clamped_uniform_knots(3, nv),
        w,
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::OPEN,
    )
    .unwrap()
}

fn params() -> Vec<f64> {
    (0..N).map(|i| i as f64 / (N - 1) as f64).collect()
}

fn curves(c: &mut Criterion) {
    let curve = cubic();
    let circle = convert::circle(Point3::ORIGIN, Vector3::X, Vector3::Y, 2.0).unwrap();
    c.bench_function("curve/cubic/point", |b| {
        b.iter(|| black_box(&curve).point_at(black_box(0.4321)))
    });
    c.bench_function("curve/cubic/derivatives3", |b| {
        b.iter(|| black_box(&curve).evaluate(black_box(0.4321), 3))
    });
    c.bench_function("curve/circle/point", |b| {
        b.iter(|| black_box(&circle).point_at(black_box(0.4321)))
    });
    c.bench_function("curve/circle/derivatives2", |b| {
        b.iter(|| black_box(&circle).evaluate(black_box(0.4321), 2))
    });
    let ts = params();
    let mut out = vec![Point3::ORIGIN; N];
    c.bench_function("curve/cubic/points_at_1024", |b| {
        b.iter(|| black_box(&curve).points_at(black_box(&ts), &mut out))
    });
    let mut d1 = vec![Vector3::ZERO; N];
    c.bench_function("curve/cubic/first_derivatives_1024", |b| {
        b.iter(|| black_box(&curve).first_derivatives(black_box(&ts), &mut d1))
    });
    let on = curve.point_at(0.637).unwrap();
    let off = Point3::new(4.0, 5.0, -2.0);
    c.bench_function("curve/cubic/parameter_at_point_on", |b| {
        b.iter(|| black_box(&curve).parameter_at_point(black_box(on)))
    });
    c.bench_function("curve/cubic/parameter_at_point_off", |b| {
        b.iter(|| black_box(&curve).parameter_at_point(black_box(off)))
    });
    c.bench_function("curve/cubic/length", |b| {
        b.iter(|| black_box(&curve).length_between(0.0, 1.0))
    });
    c.bench_function("curve/cubic/insert_knot", |b| {
        b.iter_batched(
            || curve.clone(),
            |mut k| k.insert_knot(0.5123, 2),
            BatchSize::SmallInput,
        )
    });
    c.bench_function("curve/cubic/elevate_degree", |b| {
        b.iter_batched(
            || curve.clone(),
            |mut k| k.elevate_degree(1),
            BatchSize::SmallInput,
        )
    });
    c.bench_function("curve/cubic/extract", |b| {
        b.iter(|| black_box(&curve).extract(0.2, 0.7))
    });
}

fn surfaces(c: &mut Criterion) {
    let s = bicubic(false);
    let r = bicubic(true);
    let uv = Point2::new(0.4321, 0.5678);
    c.bench_function("surface/bicubic/point", |b| {
        b.iter(|| black_box(&s).point_at(black_box(uv)))
    });
    c.bench_function("surface/bicubic/derivatives2", |b| {
        b.iter(|| black_box(&s).evaluate(black_box(uv), 2))
    });
    c.bench_function("surface/bicubic_rational/derivatives2", |b| {
        b.iter(|| black_box(&r).evaluate(black_box(uv), 2))
    });
    c.bench_function("surface/bicubic/normal", |b| {
        b.iter(|| black_box(&s).normal_at_parameter(black_box(uv)))
    });
    let uvs: Vec<Point2> = (0..32)
        .flat_map(|i| (0..32).map(move |j| Point2::new(i as f64 / 31.0, j as f64 / 31.0)))
        .collect();
    let mut out = vec![Point3::ORIGIN; uvs.len()];
    c.bench_function("surface/bicubic/points_at_1024", |b| {
        b.iter(|| black_box(&s).points_at(black_box(&uvs), &mut out))
    });
    let on = s.point_at(Point2::new(0.37, 0.61)).unwrap();
    let off = Point3::new(5.0, 4.0, 3.0);
    c.bench_function("surface/bicubic/parameter_at_point_on", |b| {
        b.iter(|| black_box(&s).parameter_at_point(black_box(on)))
    });
    c.bench_function("surface/bicubic/parameter_at_point_off", |b| {
        b.iter(|| black_box(&s).parameter_at_point(black_box(off)))
    });
    c.bench_function("surface/bicubic/insert_knot_u", |b| {
        b.iter_batched(
            || s.clone(),
            |mut k| k.insert_knot(Direction::U, 0.5123, 1),
            BatchSize::SmallInput,
        )
    });
}

criterion_group!(benches, curves, surfaces);
criterion_main!(benches);
