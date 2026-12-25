//! `round` of an `if` whose first branch has no unit, recorded from the reference: the
//! standardized text gives the unitless branch the expected unit, which can change the
//! unit `round` works in, and so the value. Both values are the reference's own.

mod common;

use common::mm;
use cw_expr::{NoVariables, evaluate_expression, standardize_expression};

#[test]
fn round_of_if_matches_the_reference() {
    #[allow(clippy::type_complexity)]
    let cases: &[(&str, &str, Option<f64>, Option<&str>)] = &[
        (
            "round(if(0 > (0 cm / 0.25 mm); (0 cm / 0.25 mm); 0.25 cm))",
            "mm",
            Some(f64::from_bits(0x3fd3333333333334)),
            Some("round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm))"),
        ),
        (
            "round(if(0 > (0 cm / 0.25 mm); (0 cm / 0.25 mm); 0.25 cm))",
            "cm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 cm ); 0.25 cm))"),
        ),
        (
            "round(if(0 > (0 cm / 0.25 mm); (0 cm / 0.25 mm); 0.25 cm))",
            "",
            None,
            None,
        ),
        (
            "round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm))",
            "mm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm))"),
        ),
        (
            "round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm))",
            "cm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm))"),
        ),
        (
            "round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm))",
            "",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm))"),
        ),
        (
            "if(0 > (0 cm / 0.25 mm); (0 cm / 0.25 mm); 0.25 cm)",
            "mm",
            Some(f64::from_bits(0x3fd0000000000000)),
            Some("if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm)"),
        ),
        (
            "if(0 > (0 cm / 0.25 mm); (0 cm / 0.25 mm); 0.25 cm)",
            "cm",
            Some(f64::from_bits(0x3fd0000000000000)),
            Some("if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 cm ); 0.25 cm)"),
        ),
        (
            "if(0 > (0 cm / 0.25 mm); (0 cm / 0.25 mm); 0.25 cm)",
            "",
            None,
            None,
        ),
        (
            "if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm)",
            "mm",
            Some(f64::from_bits(0x3fd0000000000000)),
            Some("if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm)"),
        ),
        (
            "if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm)",
            "cm",
            Some(f64::from_bits(0x3fd0000000000000)),
            Some("if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm)"),
        ),
        (
            "if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm)",
            "",
            Some(f64::from_bits(0x3fd0000000000000)),
            Some("if(0 > ( 0 cm / 0.25 mm ); ( ( 0 cm / 0.25 mm ) * 1 mm ); 0.25 cm)"),
        ),
        (
            "round(if(0 > 1; 2; 0.25 cm))",
            "mm",
            Some(f64::from_bits(0x3fd3333333333334)),
            Some("round(if(0 > 1; 2 mm; 0.25 cm))"),
        ),
        (
            "round(if(0 > 1; 2; 0.25 cm))",
            "cm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > 1; 2 cm; 0.25 cm))"),
        ),
        ("round(if(0 > 1; 2; 0.25 cm))", "", None, None),
        (
            "round(if(0 > 1; 2 mm; 0.25 cm))",
            "mm",
            Some(f64::from_bits(0x3fd3333333333334)),
            Some("round(if(0 > 1; 2 mm; 0.25 cm))"),
        ),
        (
            "round(if(0 > 1; 2 mm; 0.25 cm))",
            "cm",
            Some(f64::from_bits(0x3fd3333333333334)),
            Some("round(if(0 > 1; 2 mm; 0.25 cm))"),
        ),
        (
            "round(if(0 > 1; 2 mm; 0.25 cm))",
            "",
            Some(f64::from_bits(0x3fd3333333333334)),
            Some("round(if(0 > 1; 2 mm; 0.25 cm))"),
        ),
        (
            "round(if(0 > 1; 2 cm; 0.25 cm))",
            "mm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > 1; 2 cm; 0.25 cm))"),
        ),
        (
            "round(if(0 > 1; 2 cm; 0.25 cm))",
            "cm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > 1; 2 cm; 0.25 cm))"),
        ),
        (
            "round(if(0 > 1; 2 cm; 0.25 cm))",
            "",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > 1; 2 cm; 0.25 cm))"),
        ),
        (
            "round(if(0 > 1; 0.25 cm; 2))",
            "mm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(0 > 1; 0.25 cm; 2 mm))"),
        ),
        (
            "round(if(0 > 1; 0.25 cm; 2))",
            "cm",
            Some(f64::from_bits(0x4000000000000000)),
            Some("round(if(0 > 1; 0.25 cm; 2 cm))"),
        ),
        ("round(if(0 > 1; 0.25 cm; 2))", "", None, None),
        (
            "round(0.25 cm)",
            "mm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(0.25 cm)"),
        ),
        (
            "round(0.25 cm)",
            "cm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(0.25 cm)"),
        ),
        (
            "round(0.25 cm)",
            "",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(0.25 cm)"),
        ),
        (
            "round(( 0 cm / 0.25 mm ) * 1 mm + 0.25 cm)",
            "mm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(( 0 cm / 0.25 mm ) * 1 mm + 0.25 cm)"),
        ),
        (
            "round(( 0 cm / 0.25 mm ) * 1 mm + 0.25 cm)",
            "cm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(( 0 cm / 0.25 mm ) * 1 mm + 0.25 cm)"),
        ),
        (
            "round(( 0 cm / 0.25 mm ) * 1 mm + 0.25 cm)",
            "",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(( 0 cm / 0.25 mm ) * 1 mm + 0.25 cm)"),
        ),
        (
            "round(if(1 > 0; 0.25 cm; 2 mm))",
            "mm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(1 > 0; 0.25 cm; 2 mm))"),
        ),
        (
            "round(if(1 > 0; 0.25 cm; 2 mm))",
            "cm",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(1 > 0; 0.25 cm; 2 mm))"),
        ),
        (
            "round(if(1 > 0; 0.25 cm; 2 mm))",
            "",
            Some(f64::from_bits(0x0000000000000000)),
            Some("round(if(1 > 0; 0.25 cm; 2 mm))"),
        ),
        (
            "round(if(1 > 0; (1 cm / 1 mm) * 1 mm; 2 mm))",
            "mm",
            Some(f64::from_bits(0x3ff0000000000000)),
            Some("round(if(1 > 0; ( 1 cm / 1 mm ) * 1 mm; 2 mm))"),
        ),
        (
            "round(if(1 > 0; (1 cm / 1 mm) * 1 mm; 2 mm))",
            "cm",
            Some(f64::from_bits(0x3ff0000000000000)),
            Some("round(if(1 > 0; ( 1 cm / 1 mm ) * 1 mm; 2 mm))"),
        ),
        (
            "round(if(1 > 0; (1 cm / 1 mm) * 1 mm; 2 mm))",
            "",
            Some(f64::from_bits(0x3ff0000000000000)),
            Some("round(if(1 > 0; ( 1 cm / 1 mm ) * 1 mm; 2 mm))"),
        ),
    ];
    for &(expr, units, value, text) in cases {
        let got = evaluate_expression(expr, units, &mm(), &NoVariables).ok();
        assert_eq!(
            got.map(f64::to_bits),
            value.map(f64::to_bits),
            "{expr} [{units}]"
        );
        let got = standardize_expression(expr, units, &mm(), &NoVariables).ok();
        assert_eq!(got.as_deref(), text, "{expr} [{units}]");
    }
}
