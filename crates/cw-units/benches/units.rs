//! Benchmarks of the hot unit operations.

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use cw_units::material::{UnitsConverter, UnitsFormatter};
use cw_units::{
    Conversion, DisplaySettings, FormatOptions, UnitContext, UnitSystem, convert, format_value_in,
    parse_unit,
};

fn bench_parse(c: &mut Criterion) {
    c.bench_function("parse_unit simple (mm)", |b| {
        b.iter(|| parse_unit(black_box("mm")))
    });
    c.bench_function("parse_unit compound (lbforce*s/ft^2)", |b| {
        b.iter(|| parse_unit(black_box("lbforce*s/ft^2")))
    });
}

fn bench_convert(c: &mut Criterion) {
    c.bench_function("convert strings (in -> ft)", |b| {
        b.iter(|| convert(black_box(18.0), black_box("in"), black_box("ft"), None))
    });
    let from = parse_unit("in").unwrap();
    let to = parse_unit("mm").unwrap();
    let conv = Conversion::new(&from, &to).unwrap();
    c.bench_function("prepared conversion apply", |b| {
        b.iter(|| conv.apply(black_box(12.5)))
    });
    let mut values = vec![1.0f64; 4096];
    c.bench_function("prepared conversion slice 4096", |b| {
        b.iter(|| conv.apply_slice(black_box(&mut values)))
    });
}

fn bench_format(c: &mut Criterion) {
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    let settings = DisplaySettings::default();
    let opts = FormatOptions::default();
    let mut buf = String::with_capacity(64);
    c.bench_function("format_value_in (in)", |b| {
        b.iter(|| {
            buf.clear();
            format_value_in(black_box(1.5), &ctx.length, &opts, &settings, &mut buf);
        })
    });
}

fn bench_material(c: &mut Criterion) {
    c.bench_function("material convert (m -> ft)", |b| {
        b.iter(|| {
            UnitsConverter::convert(black_box(1.0), black_box(0x2001), black_box(0x2017), true)
        })
    });
    let f = UnitsFormatter::new("en-US");
    c.bench_function("material parse (12.5 mm)", |b| {
        b.iter(|| f.parse(black_box("12.5 mm"), 0x2001))
    });
    c.bench_function("material parse feet-inch", |b| {
        b.iter(|| f.parse(black_box("5′3 1/2″"), 0x2016))
    });
    let mut out = String::with_capacity(64);
    c.bench_function("material format_number", |b| {
        b.iter(|| {
            out.clear();
            f.format_number(black_box(1234567.891), 0, &mut out)
        })
    });
}

criterion_group!(
    benches,
    bench_parse,
    bench_convert,
    bench_format,
    bench_material
);
criterion_main!(benches);
