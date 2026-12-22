//! Benchmarks of the hot expression operations.

use std::hint::black_box;

use criterion::{Criterion, criterion_group, criterion_main};
use cw_expr::{
    CompileOptions, Expected, Expression, NoVariables, ParameterEdit, ParameterTable,
    evaluate_expression, parse,
};
use cw_units::{UnitContext, UnitSystem, parse_unit};

const SIMPLE: &str = "10 mm + 2";
const COMPLEX: &str =
    "if(width > 20 mm; sqrt(width^2 + height^2) * sin(30) + max(1; 2 mm; 0.1 in); floor(1.5 in))";

fn table() -> ParameterTable {
    let mut t = ParameterTable::new(UnitContext::for_system(UnitSystem::MillimeterGram));
    t.add("width", "40", "mm", "").unwrap();
    t.add("height", "width / 2", "mm", "").unwrap();
    t
}

fn bench_parse(c: &mut Criterion) {
    c.bench_function("parse simple", |b| b.iter(|| parse(black_box(SIMPLE))));
    c.bench_function("parse complex", |b| b.iter(|| parse(black_box(COMPLEX))));
}

fn bench_compile(c: &mut Criterion) {
    let t = table();
    let opts = CompileOptions::expecting(Expected::Unit(parse_unit("mm").unwrap()));
    c.bench_function("compile complex", |b| {
        b.iter(|| Expression::compile(black_box(COMPLEX), &opts, &t))
    });
}

fn bench_evaluate(c: &mut Criterion) {
    let t = table();
    let opts = CompileOptions::expecting(Expected::Unit(parse_unit("mm").unwrap()));
    let simple = Expression::compile(SIMPLE, &opts, &NoVariables).unwrap();
    let complex = Expression::compile(COMPLEX, &opts, &t).unwrap();
    let values = t.values().to_vec();
    c.bench_function("evaluate simple (bytecode)", |b| {
        b.iter(|| black_box(&simple).evaluate(&NoVariables))
    });
    c.bench_function("evaluate complex (bytecode)", |b| {
        b.iter(|| black_box(&complex).evaluate(values.as_slice()))
    });
    c.bench_function("evaluate complex (tree walk)", |b| {
        b.iter(|| black_box(&complex).evaluate_tree(values.as_slice()))
    });
    let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
    c.bench_function("evaluate expression end to end", |b| {
        b.iter(|| evaluate_expression(black_box("1cm + 1in"), "mm", &ctx, &NoVariables))
    });
}

fn bench_table(c: &mut Criterion) {
    let mut t = ParameterTable::new(UnitContext::for_system(UnitSystem::MillimeterGram));
    t.add("p0", "1", "mm", "").unwrap();
    for i in 1..1000 {
        t.add(
            &format!("p{i}"),
            &format!("p{} * 1.001 + 1 mm", i - 1),
            "mm",
            "",
        )
        .unwrap();
    }
    c.bench_function("recompute_all 1000-parameter chain", |b| {
        b.iter(|| black_box(&mut t).recompute_all())
    });
    let first = t.id_by_name("p0").unwrap();
    let mut flip = false;
    c.bench_function("set_expression at head of 1000-parameter chain", |b| {
        b.iter(|| {
            flip = !flip;
            t.set_expression(first, if flip { "2" } else { "1" })
        })
    });

    // One batch that edits 1000 independent parameters.
    let mut t = ParameterTable::new(UnitContext::for_system(UnitSystem::MillimeterGram));
    let ids: Vec<_> = (0..1000)
        .map(|i| t.add(&format!("q{i}"), "1", "mm", "").unwrap())
        .collect();
    let edits_a: Vec<_> = ids
        .iter()
        .map(|&id| (id, ParameterEdit::Value(0.2)))
        .collect();
    let edits_b: Vec<_> = ids
        .iter()
        .map(|&id| (id, ParameterEdit::Value(0.1)))
        .collect();
    let mut flip = false;
    c.bench_function("modify batch of 1000 independent parameters", |b| {
        b.iter(|| {
            flip = !flip;
            t.modify(if flip { &edits_a } else { &edits_b })
        })
    });
}

criterion_group!(
    benches,
    bench_parse,
    bench_compile,
    bench_evaluate,
    bench_table
);
criterion_main!(benches);
