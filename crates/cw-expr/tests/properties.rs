//! Property tests for invariants of the expression language.

mod common;

use common::mm;
use cw_expr::{
    CompileOptions, Expected, Expression, NoVariables, ParameterTable, compile_curly_braces,
    expression_to_curly_braces, expression_to_literal_text, literal_text_to_expression, parse,
};
use proptest::prelude::*;

fn leaf() -> impl Strategy<Value = String> {
    (
        0u32..2000,
        prop::sample::select(vec!["", " mm", " cm", " in", " deg", " s", " kg"]),
    )
        .prop_map(|(n, unit)| format!("{}{unit}", f64::from(n) / 4.0))
}

fn expr() -> impl Strategy<Value = String> {
    leaf().prop_recursive(5, 48, 3, |inner| {
        prop_oneof![
            (inner.clone(), inner.clone()).prop_map(|(a, b)| format!("({a} + {b})")),
            (inner.clone(), inner.clone()).prop_map(|(a, b)| format!("({a} - {b})")),
            (inner.clone(), inner.clone()).prop_map(|(a, b)| format!("({a} * {b})")),
            (inner.clone(), inner.clone()).prop_map(|(a, b)| format!("({a} / {b})")),
            (inner.clone(), inner.clone()).prop_map(|(a, b)| format!("({a} % {b})")),
            inner.clone().prop_map(|a| format!("-{a}")),
            inner.clone().prop_map(|a| format!("({a})^2")),
            inner.clone().prop_map(|a| format!("sin({a})")),
            inner.clone().prop_map(|a| format!("sqrt({a})")),
            inner.clone().prop_map(|a| format!("abs({a})")),
            inner.clone().prop_map(|a| format!("floor({a})")),
            inner.clone().prop_map(|a| format!("round({a})")),
            inner.clone().prop_map(|a| format!("sign({a})")),
            (inner.clone(), inner.clone()).prop_map(|(a, b)| format!("max({a}; {b})")),
            (inner.clone(), inner.clone()).prop_map(|(a, b)| format!("min({a}; {b})")),
            (inner.clone(), inner.clone(), inner.clone())
                .prop_map(|(c, a, b)| format!("if({c} > {a}; {a}; {b})")),
            (inner.clone(), inner)
                .prop_map(|(a, b)| format!("if({a} == {b} or not({a} < {b}); {a}; {b})")),
        ]
    })
}

fn compile(src: &str, expected: Expected) -> Option<Expression> {
    Expression::compile(
        src,
        &CompileOptions::expecting(expected).with_context(mm()),
        &NoVariables,
    )
    .ok()
}

fn same(a: f64, b: f64) -> bool {
    a == b || (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(512))]

    /// Arbitrary text never panics the parser or the compiler.
    #[test]
    fn arbitrary_text_does_not_panic(s in "\\PC{0,40}") {
        let _ = parse(&s);
        let _ = Expression::compile(&s, &CompileOptions::default(), &NoVariables);
    }

    /// Text from the expression alphabet never panics either, and errors carry positions
    /// inside the text.
    #[test]
    fn expression_alphabet_does_not_panic(s in "[0-9a-z .;()+*/%^<>=E'\"°-]{0,30}") {
        if let Err(e) = Expression::compile(&s, &CompileOptions::default(), &NoVariables) {
            prop_assert!(e.position <= s.chars().count());
        }
    }

    /// The bytecode machine and the tree walker agree on every expression.
    #[test]
    fn bytecode_matches_tree_walk(src in expr()) {
        for expected in [Expected::Any, Expected::Unit(common::u("mm"))] {
            if let Some(e) = compile(&src, expected) {
                prop_assert!(e.is_bytecode());
                match (e.evaluate(&NoVariables), e.evaluate_tree(&NoVariables)) {
                    (Ok(a), Ok(b)) => prop_assert_eq!(a.to_bits(), b.to_bits(), "{}", src),
                    (Err(a), Err(b)) => prop_assert_eq!(a.kind, b.kind),
                    (a, b) => prop_assert!(false, "{src}: {a:?} vs {b:?}"),
                }
            }
        }
    }

    /// Rebuilt text parses again to the same value and a unit of the same dimensions, and is a
    /// fixed point.
    #[test]
    fn standardized_text_round_trips(src in expr()) {
        let mmu = Expected::Unit(common::u("mm"));
        if let Some(e) = compile(&src, mmu.clone()) {
            let text = e.standardized();
            let again = compile(&text, mmu).expect("canonical text compiles");
            // Units keep their factors as written (`( a / b ) * 1 mm` is mm mm / cm when a and
            // b are lengths), so compare dimensions; the values are compared below.
            match (e.unit(), again.unit()) {
                (Some(a), Some(b)) => prop_assert!(a.is_dimensionally_equivalent(&b), "{src} -> {text}: {a:?} vs {b:?}"),
                (a, b) => prop_assert_eq!(a, b),
            }
            // Giving a unitless branch a unit can change the unit `floor`, `ceil` and `round`
            // act in, and so the value; the reference does the same (pinned in round_if.rs).
            let unit_sensitive = ["floor(", "ceil(", "round("].iter().any(|f| src.contains(f))
                && text.contains(" * 1 ");
            match (e.evaluate(&NoVariables), again.evaluate(&NoVariables)) {
                (Ok(a), Ok(b)) => prop_assert!(unit_sensitive || same(a, b), "{src} -> {text}: {a} vs {b}"),
                (Err(a), Err(b)) => prop_assert_eq!(a.kind, b.kind),
                (a, b) => prop_assert!(false, "{src} -> {text}: {a:?} vs {b:?}"),
            }
            prop_assert_eq!(again.standardized(), text);
        }
    }

    /// The same length written in different units evaluates to the same internal value.
    #[test]
    fn unit_choice_does_not_change_value(v in -1.0e6f64..1.0e6) {
        let a = compile(&format!("{v} mm"), Expected::Any).unwrap().evaluate(&NoVariables).unwrap();
        let b = compile(&format!("{} cm", v / 10.0), Expected::Any).unwrap().evaluate(&NoVariables).unwrap();
        prop_assert!(same(a, b));
        let c = cw_expr::evaluate_expression(&format!("{v}"), "mm", &mm(), &NoVariables).unwrap();
        prop_assert!(same(a, c));
    }

    /// Addition and multiplication of bare numbers commute; subtraction is left-associative.
    #[test]
    fn arithmetic_laws(a in -1000i32..1000, b in -1000i32..1000, c in 1i32..1000) {
        let ev = |s: &str| compile(s, Expected::Any).unwrap().evaluate(&NoVariables).unwrap();
        prop_assert_eq!(ev(&format!("{a} + {b}")), ev(&format!("{b} + {a}")));
        prop_assert_eq!(ev(&format!("{a} * {b}")), ev(&format!("{b} * {a}")));
        prop_assert_eq!(ev(&format!("{a} - {b} - {c}")), f64::from(a) - f64::from(b) - f64::from(c));
        prop_assert_eq!(ev(&format!("{a} + {b} * {c}")), f64::from(a) + f64::from(b) * f64::from(c));
    }

    /// Text survives conversion to a quoted literal and back.
    #[test]
    fn literal_text_round_trips(s in "\\PC{0,30}") {
        let e = literal_text_to_expression(&s);
        prop_assert_eq!(expression_to_literal_text(&e), Some(s));
    }

    /// Curly-brace text survives compilation and conversion back: literal parts are
    /// verbatim (a `}` or a backslash is a plain character).
    #[test]
    fn curly_braces_round_trip(lit in "[a-zA-Z }\\\\:]{1,20}", name in "q_[a-z]{0,3}") {
        let template = format!("{lit}{{{name}}}{lit}");
        let mut t = ParameterTable::new(mm());
        t.add(&name, "1", "", "").unwrap();
        let e = compile_curly_braces(&template, &mm(), &t).unwrap();
        prop_assert_eq!(expression_to_curly_braces(&e), template);
    }

    /// A random dependency graph: incremental values equal a full recompute, and every
    /// parameter comes after its dependencies in the evaluation order.
    #[test]
    fn parameter_graph_consistency(edges in prop::collection::vec((0usize..30, 0usize..30, 1u32..5), 0..60)) {
        let mut t = ParameterTable::new(mm());
        let n = 30;
        let mut ids = Vec::new();
        for i in 0..n {
            ids.push(t.add(&format!("p{i}"), &format!("{}", i + 1), "mm", "").unwrap());
        }
        for (a, b, k) in edges {
            let (lo, hi) = (a.min(b), a.max(b));
            if lo == hi { continue; }
            // Only reference lower-numbered parameters, so most edits succeed; some still
            // fail when a later edit would close a cycle through earlier ones.
            let _ = t.set_expression(ids[hi], &format!("p{lo} * {k} + 1"));
            let _ = t.set_expression(ids[lo], &format!("p{hi} + 1"));
        }
        let before: Vec<f64> = t.values().to_vec();
        prop_assert_eq!(t.recompute_all(), 0);
        prop_assert_eq!(before, t.values().to_vec());
        let order = t.evaluation_order();
        let pos = |id: u32| order.iter().position(|&x| x == id).unwrap();
        for &id in order {
            for &d in t.get(id).unwrap().dependencies() {
                prop_assert!(pos(d) < pos(id));
            }
        }
    }
}
