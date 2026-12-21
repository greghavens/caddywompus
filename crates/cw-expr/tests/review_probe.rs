mod common;
use common::*;
use cw_expr::*;

fn p<T: core::fmt::Debug>(label: &str, v: T) { println!("{label}: {v:?}"); }

#[test]
fn probe() {
    p("s2 1/(cm^-127*cm^-1)", std::panic::catch_unwind(|| evaluate_expression("1 / (1 cm^-127 * 1 cm^-1)", "internalUnits", &mm(), &NoVariables)));
    p("s6", ev("1 cm^100 * 1 m^50", "cm^127"));
    p("s7 10 C/s", ev("10 C/s", "C/s"));
    let mut t = ParameterTable::new(mm());
    p("s8 add_value 1/s", t.add_value("rate", 5.0, "1/s", ""));
    p("s8 std", standardize_expression("5", "1/s", &mm(), &NoVariables));
    p("s9", ev("sqrt(4 cm * 1 mm)", "cm"));
    p("s10 floor 43mm", ev("floor(43 mm)", "mm"));
    p("s10 ceil 3mm", ev("ceil(3 mm)", "mm"));
    p("s11", ev("if(sqrt(-1) > 0; 1; 2)", ""));
    p("s11 max", ev("max(1; sqrt(-1))", ""));
    p("s13", standardize_expression("20 + 5", "C", &mm(), &NoVariables));
    p("s14", standardize_expression("", "mm", &mm(), &NoVariables).map_err(|e| e.api_code()));
    p("s18", evaluate_curly_braces("Width {5\"}", &mm(), &NoVariables, &cw_units::DisplaySettings::default()));
    p("s21", ev("1 ft 2 in 3 in", "cm"));
    p("s22", ev("50% and true", ""));
    p("7 % -3", ev("7 % -3", ""));
    p("sin(PI)", ev("sin(PI)", ""));
    // s3
    let mut t = ParameterTable::new(mm());
    t.add("label", "'yes'", "Text", "").unwrap();
    let n = t.add("n", "if(label == 'yes'; 1; 2)", "", "").unwrap();
    p("s3 before", t.value(n));
    t.recompute_all();
    p("s3 after", t.value(n));
    // s5
    let mut t = ParameterTable::new(mm());
    let n = t.add("n", "1", "", "").unwrap();
    let a = t.add("area", "1 cm^2", "cm^2", "").unwrap();
    p("s5", t.modify(&[(n, ParameterEdit::Expression("2".into())), (a, ParameterEdit::Expression("(3 cm)^n".into()))]));
}

#[test]
fn deep() {
    let s = "1+".repeat(100_000) + "1";
    p("s1", ev(&s, ""));
}
