//! Behaviors chosen without confirmation against Fusion. Each test states what the port does
//! today and what to compare in a differential run (evaluate the same text with the units
//! manager, or with the expression debug text command for the unit); see `UNCERTAIN.md`.

mod common;

use common::{close, compile_any, ev, kind, mm, u};
use cw_expr::{
    ErrorKind, NoVariables, ParameterTable, construct_equation, evaluate_curly_braces, policy,
    standardize_expression,
};
use cw_units::DisplaySettings;

const DEG: f64 = core::f64::consts::PI / 180.0;

#[test]
fn precedence_of_unary_minus_and_power() {
    // Evaluating "-2^2" in an empty-units document gives 4 here (unary minus binds tighter
    // than `^`).
    assert_eq!(ev("-2^2", "").unwrap(), 4.0);
    // Fusion's power level folds left (the fold shape is recorded at registry r2 item 1):
    // `(2^3)^2`.
    assert_eq!(ev("2^3^2", "").unwrap(), 64.0);
    // Comparisons are one left-associative level; `1 < 2 < 3` compares a boolean.
    assert_eq!(ev("1 < 2 < 3", "").unwrap(), 1.0);
    assert_eq!(ev("true or false and false", "").unwrap(), 1.0);
}

#[test]
fn unary_plus_is_rejected() {
    // Fusion's atom level has no unary-plus case (recorded at registry r2 item 2), so a
    // leading "+" is a syntax error there (plain FailedToParse, no operator flag); cw
    // reports IncompleteExpression — the rejection matches, the kind diverges (UNCERTAIN.md
    // item 2).
    assert_eq!(kind("+2", ""), ErrorKind::IncompleteExpression);
    assert_eq!(kind("+ 2 + 3", ""), ErrorKind::IncompleteExpression);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: the native number tokenizer accepts ',' as a decimal separator beside '.', so 1,5 reads as 1.5 where cw rejects both comma forms; max(1, 2) fails to parse on both sides"]
fn comma_is_rejected() {
    // "max(1, 2)" fails to parse at the comma, in every locale.
    assert_eq!(kind("max(1, 2)", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("1,5", ""), ErrorKind::FailedToParse);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: native % is always the modulo token (the tokenizer dispatch order and the token string table's missing percent entry are recorded in the private registry)"]
fn percent_sign_versus_modulo() {
    // "50%" with units "%" is 50 percent; "7 % 3" is 1; "50% + 1" is 51 percent.
    // Native: `%` is unconditionally the modulo operator — `50%` tokenizes as the number,
    // the modulo token and the end token (the token spellings are recorded in the private
    // registry): the multiply level returns the left value when the right-operand parse
    // fails and the post-parse check reports the failed-parse classification with the
    // leftover-operator flag (the parse classification and the flag are recorded in the
    // private registry); `50% + 1`
    // leaves the check silent but the driver still discards the node (no value, no error);
    // `7 % 3` matches cw. The cw percent-unit reading diverges in the three `%`-unit
    // assertions (item 4).
    close(ev("50%", "%").unwrap(), 0.5);
    assert_eq!(ev("7 % 3", "").unwrap(), 1.0);
    close(ev("50% + 1", "%").unwrap(), 0.51);
    // "7 % -3" is 7 percent minus 3 percent here (0.04), not 7 modulo -3 (1).
    close(ev("7 % -3", "%").unwrap(), 0.04);
    assert_eq!(ev("7 % (-3)", "").unwrap(), 1.0);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: native text is single-quoted and a bare double-quote matches no tokenizer candidate — it fails to tokenize or falls to a flag-gated single-char fallback, it does not start text; the single-quote-text and inch-adjacency halves match"]
fn double_quote_versus_text() {
    // `5"` is five inches — confirmed; the inch sign counts only directly after a number.
    // Fusion text is single-quoted and a bare `"` matches no tokenizer candidate there (a
    // tokenize failure, not text) — cw's bare-`"`-starts-text half diverges (item 5).
    close(ev("5\"", "in").unwrap(), 12.7);
    assert_eq!(
        compile_any("\"abc\"").result_type(),
        cw_expr::ResultType::Text
    );
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: no juxtaposition rule in the native grammar; the driver discards the parse node when leftover tokens remain, so 1 ft 2 in yields no value"]
fn side_by_side_quantities() {
    // "1 ft 2 in" is 14 in; "1 ft 2" fails to parse.
    // Native: the atom consumes `1 ft` through the unit chain, the tower levels accept
    // only operands and operators (no juxtaposition rule), and the driver's leftover
    // gate discards the node — `1 ft 2 in` yields no value there. `1 ft 2` reports
    // FailedToParse at the trailing `2` (matches cw); only the first assertion
    // diverges (item 6).
    close(ev("1 ft 2 in", "in").unwrap(), 14.0 * 2.54);
    assert_eq!(kind("1 ft 2", "in"), ErrorKind::FailedToParse);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: native escape handling exists only inside single-quoted strings; curly-brace literal text has no escapes — a brace always ends the literal — so cw's backslash-brace unescaping is a port convenience"]
fn escape_character() {
    // A text parameter with expression 'it\'s' has the value it's; in curly-brace text \{
    // is a literal brace.
    assert_eq!(policy::ESCAPE_CHAR, '\\');
    let t = evaluate_curly_braces("a\\{b\\}", &mm(), &NoVariables, &DisplaySettings::default());
    assert_eq!(t.unwrap(), "a{b}");
}

#[test]
fn parameter_name_rules() {
    // Fusion validates names by tokenizing them: the name scanner rejects a leading
    // punctuation/whitespace/digit and `_` is whitelisted for names (the scanner's
    // rejection set and the whitelist are recorded at registry r2 item 8), so `_x1` is
    // valid; `mm` is refused as a unit spelling and `min` as a function name (item 8). The
    // native whitelist would also admit `°$µ"` inside names; cw does not — untested here.
    assert!(cw_expr::is_valid_parameter_name("Länge"));
    assert!(cw_expr::is_valid_parameter_name("_x1"));
    assert!(!cw_expr::is_valid_parameter_name("1x"));
    assert!(!cw_expr::is_valid_parameter_name("mm"));
    assert!(!cw_expr::is_valid_parameter_name("min"));
    // Fusion's function table holds `not` but no and/or/xor, and the booleans sit outside the
    // constant range the validator checks (both facts are recorded at registry r2 item 8),
    // so Fusion admits these as names; cw refuses them
    // (item 8 divergence — cw side pinned here, native side confirmed by decompiling).
    assert!(!cw_expr::is_valid_parameter_name("not"));
    assert!(!cw_expr::is_valid_parameter_name("and"));
    assert!(!cw_expr::is_valid_parameter_name("or"));
    assert!(!cw_expr::is_valid_parameter_name("true"));
    assert!(!cw_expr::is_valid_parameter_name("false"));
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: all six native tokenizer candidates fail on 1Em (each candidate's failure mode is recorded at registry r2 item 9); native rejects where cw reads one exametre"]
fn number_literal_forms() {
    // ".5", "5.", "1e3", "1E-3" parse; "1Em" is one exametre.
    // Native: `.5`, `5.`, `1e3`, `1E-3` all match; `1Em` fails to tokenize (every
    // candidate fails — each candidate's failure is recorded at registry r2 item 9), so
    // the parse fails. cw reads Num(1) + Name("Em") = 1 exametre = 1e20
    // internal cm (item 9).
    assert_eq!(ev(".5", "").unwrap(), 0.5);
    assert_eq!(ev("5.", "").unwrap(), 5.0);
    assert_eq!(ev("1E-3", "").unwrap(), 0.001);
    close(ev("1Em", "m").unwrap(), 1e20);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: the native function evaluator invokes the math runtime directly on the raw evaluated argument (the runtime-call mechanics are recorded in the private registry) — no document-angle-unit conversion and no angle classification for the hyperbolic functions — so sin(30) is sin(30 rad) ≈ -0.988 where cw reads 30° = 0.5"]
fn trigonometric_argument_unit() {
    // cw reads a dimensionless argument in the document angle unit; Fusion's function
    // evaluator invokes the math runtime on the raw value with no conversion (the runtime
    // call is recorded in the private registry), so `sin(30)` is 0.5 here
    // but sin(30 rad) ≈ -0.988 there, and the hyperbolic functions are not angle-taking in
    // Fusion (item 13). The values asserted are cw's confirmed behavior.
    close(ev("sin(30)", "").unwrap(), (30.0 * DEG).sin());
    close(ev("sinh(30)", "").unwrap(), (30.0 * DEG).sinh());
    assert_eq!(policy::trig_default_angle_unit(&mm()), u("deg"));
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: asin/acos/atan yield the raw CRT radians value and native function results carry no unit metadata at the function level (the returns-rad framing is cw's); the value half matches"]
fn inverse_trigonometric_result_unit() {
    // The value half is confirmed: asin yields the raw radians value in Fusion too, so
    // "asin(1) + 1" is pi/2 + 1 in both. The framing diverges: native function results carry
    // no unit at all (the "returns rad" model is cw's) and the inverse hyperbolic functions
    // are not angle-returning in Fusion (item 14).
    close(
        ev("asin(1) + 1", "deg").unwrap(),
        core::f64::consts::FRAC_PI_2 + 1.0,
    );
    assert_eq!(compile_any("asinh(1)").unit(), Some(u("rad")));
}

#[test]
fn log_base() {
    // "log(100)" is 2 (base 10).
    assert_eq!(ev("log(100)", "").unwrap(), 2.0);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: the native rounding helpers convert to the argument's own unit, floor/ceil/round there within a hair of tolerance around exact halves and convert back, so round(2.5)=3, round(-2.5)=-3 and floor(1.5 in)=1 in match cw; but native sign returns only 0 or 1 (above zero gives 1, zero, negative or NaN give 0), never -1, and native function results carry no unit, so sign(-2 in) is 0 unitless in Fusion where cw gives -1 in = -2.54 cm"]
fn rounding_rules() {
    // "round(2.5)" 3, "round(-2.5)" -3; "floor(1.5 in)" 1 in (rounded in inches).
    assert_eq!(ev("round(2.5)", "").unwrap(), 3.0);
    assert_eq!(ev("round(-2.5)", "").unwrap(), -3.0);
    close(ev("floor(1.5 in)", "in").unwrap(), 2.54);
    close(ev("sign(-2 in)", "in").unwrap(), -2.54);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (settled divergence): the native modulo path unit-evaluates both operands and requires them dimensionally equivalent before the operation, with no adoption of a dimensionless operand's sibling unit (unlike the additive path; the unit-evaluation order is recorded in the private registry), so 7 in % 2 fails unit evaluation and Fusion gives no value, where cw's unify adopts in onto the bare 2 (2 in = 5.08 cm) and returns fmod(17.78, 5.08) = 2.54 = 1 in; the value half matches: -7 % 3 = -1 in both (fmod on the raw internal values, sign of the dividend, empty result unit)"]
fn modulo_rules() {
    // "-7 % 3" is -1 (sign of the dividend); "7 in % 2" is 1 in, computed in cm.
    // Native modulo unit-evaluates both operands with no unit adoption, so the 7 in % 2 half
    // fails there (no value) while cw returns 1 in (item 17); the dividend-sign half matches.
    assert_eq!(ev("-7 % 3", "").unwrap(), -1.0);
    close(ev("7 in % 2", "in").unwrap(), 2.54);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: the native max/min fold compares the first two children's raw evaluated values with a single comparison instruction (the instruction-level comparison is recorded in the private registry) and builds the result as a bare success result with an empty unit, so a multi-argument max/min is dimensionless and only a single argument copies through with its unit; cw returns the first dimensioned argument's unit, so max(1; 2 in; 3 mm) carries in in cw and no unit in Fusion"]
fn max_min_arity_and_unit() {
    // "max(4)" is 4; the result unit is the first dimensioned argument's.
    assert_eq!(ev("max(4)", "").unwrap(), 4.0);
    assert_eq!(compile_any("max(1; 2 in; 3 mm)").unit(), Some(u("in")));
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: the native random dispatch case returns before the child-evaluation preamble, so the argument list is never evaluated and any arity is accepted, and its result lies in [0, 1] inclusive (the dispatch ordering and the result's construction are recorded at registry r2 item 19); cw enforces arity 0 at compile time and draws in [0, 1), so both the argument handling and the upper endpoint diverge"]
fn random_form() {
    // "random()" takes no argument and lies in [0, 1).
    assert_eq!(policy::RANDOM_ARITY, 0);
    let v = ev("random()", "").unwrap();
    assert!((0.0..1.0).contains(&v));
}

#[test]
fn dimensionless_result_takes_expected_unit() {
    // Evaluating ("2 * 3", "mm") gives 0.6; ("10 mm / 2 mm", "mm") 0.5.
    close(ev("2 * 3", "mm").unwrap(), 0.6);
    close(ev("10 mm / 2 mm", "mm").unwrap(), 0.5);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands (settled divergence): the native additive path dispatches on operand types (text+text and text+number concatenate, number+number adds) and rejects any other pair — including a boolean operand — with a unit/type-mismatch error, with no boolean-to-number coercion anywhere on that path (the type classification is recorded at registry r2 item 22), so true + 1 is an error in Fusion where cw reads the boolean as 1 and gives 2; a boolean as a whole result is converted to 0/1 by the value path, but that is the result path, not an operand of +; if(2; 1; 0) = 1 matches because a non-zero numeric condition picks the first branch"]
fn booleans_and_conditions() {
    // "true + 1" is 2; "if(2; 1; 0)" is 1.
    // Native rejects a boolean operand to addition (type error), so the true+1 half diverges;
    // the numeric-condition if half matches (item 22).
    assert_eq!(ev("true + 1", "").unwrap(), 2.0);
    assert_eq!(ev("if(2; 1; 0)", "").unwrap(), 1.0);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21: native's plus kind gate accepts only numeric/text operands and rejects a boolean operand on either side with a type error (the dispatch's operand classification is recorded at registry r2 item 27), while cw concatenates true/false (TEXT_CONCAT_FORMATS_NUMBERS); the numeric half delegates formatting to the unit library's standard display settings (a runtime singleton the expression tree does not carry; the text-concat path's settings-field override is recorded at registry r2 item 27), so the 3-decimal expectation is cw default-settings behavior not statically confirmable; pin asserts cw's side"]
fn text_concatenation_of_numbers() {
    // A text parameter "'w = ' + 10 mm" has the value "w = 10.000 mm" with default display
    // preferences.
    let mut t = ParameterTable::new(mm());
    let id = t.add("label", "'w = ' + 10 mm", "Text", "").unwrap();
    assert_eq!(t.text_value(id).unwrap(), "w = 10.000 mm");
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: native numeric equality is version-gated — below version 6 it is exact IEEE equality so 0.1 + 0.2 == 0.3 is false (matching cw), from version 6 it is a |difference| < 1e-8 tolerance comparison so the same expression is true (the 0.1+0.2 gap is ~5.5e-17); cw pins the exact branch and the document version is caller-injected, not derivable from the expression text"]
fn exact_equality() {
    // "0.1 + 0.2 == 0.3" is false (no tolerance).
    assert_eq!(ev("0.1 + 0.2 == 0.3", "").unwrap(), 0.0);
}

#[test]
fn non_finite_results() {
    // "1 / 0" fails (an error rather than infinity); "if(true; 1; 1/0)" is 1.
    // RESOLVED (item 24): native 1 / 0 is its own division-by-zero status (its number and the
    // divisor-magnitude threshold are recorded at registry r2 item 24), which cw folds into
    // NonFiniteResult together with the compute-error status; the general finiteness post-check
    // on every successful numeric result makes sqrt(-1) a compute error; chosen-branch-only if
    // makes if(true; 1; 1/0) = 1 (the else branch's division is never evaluated).
    assert_eq!(kind("1 / 0", ""), ErrorKind::NonFiniteResult);
    assert_eq!(ev("if(true; 1; 1/0)", "").unwrap(), 1.0);
}

#[test]
fn result_code_values() {
    // The numeric values of the parse result kinds (success 0, then table order).
    let codes: Vec<u32> = ErrorKind::ALL.iter().map(|k| k.code()).collect();
    assert_eq!(codes, (1..=12).collect::<Vec<_>>());
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: standardization is parse + evaluate + a per-node reconstruction walk (the full execution sequence — the validation stages, the parse-context build, the walk's precision configuration and the unparseable-units-string, failed-parse and failed-evaluation diagnostics — is recorded in the private registry); the walk's exact output strings for the pin's standardizer assertions are not decoded from the tree and stay differential targets (the equation-constructor assertion is separate)"]
fn standardized_layout() {
    // The standardization entry's outputs, mm document.
    let s = |e: &str, units: &str| standardize_expression(e, units, &mm(), &NoVariables).unwrap();
    assert_eq!(s("2*3", "mm"), "2 mm * 3");
    assert_eq!(s("max(1;2)", "mm"), "max(1 mm; 2 mm)");
    assert_eq!(s("2 m*m*m/s", "m^3/s"), "2 m * m * m / s");
    assert_eq!(s("10 m/s", "m/s"), "10 m / s");
    assert_eq!(s("1.123456789", ""), "1.1234568");
    assert_eq!(construct_equation("d1", "10 mm"), "d1 = 10 mm");
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-22, pin stands: in the traced creation case, an empty units string is routed through a default-distance sentinel that resolves to the active document's default length unit via the units manager's default-length-unit lookup (the full creation sequence — the value-input standardizer entry, the sentinel routing, the expected-unit resolver and the default-length-unit lookup — is recorded in the private registry), so in that case the expected unit is a real unit and the fit check applies; which case the public string call reaches, and the public call's numeric value and stored expression, are open differential checks — not a demonstrated divergence"]
fn parameter_bare_number_unit() {
    // A parameter-table add with ("a", "5", "in") in a mm document: 5 in here (12.7 cm),
    // stored as "5 in"; then a.expression = "5": 5 mm. An add with ("n", "5", ""): a
    // unitless 5 here; which case the public string call reaches, and the call's numeric
    // value and stored expression, are open differential checks (registry r2 item 31).
    let mut t = ParameterTable::new(mm());
    let id = t.add("a", "5", "in", "").unwrap();
    close(t.value(id).unwrap(), 12.7);
    assert_eq!(t.get(id).unwrap().expression(), "5 in");
    t.set_expression(id, "5").unwrap();
    close(t.value(id).unwrap(), 0.5);
    let n = t.add("n", "5", "", "").unwrap();
    assert_eq!(t.value(n).unwrap(), 5.0);
    assert_eq!(t.get(n).unwrap().expression(), "5");
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-22, pin stands: the native value setter exists (a read/write double property, gated read-only then numeric-type-only — both gate diagnostics are recorded in the private registry) and routes the value through the units-manager standardizer — a bare number formats at the standard fixed precision, a unit-bearing value converts into the parameter's unit — then the text is re-parsed as an expression (an unparseable result is rejected with the diagnostic recorded in the private registry) and applied as an expression edit (the full validation order and write path are recorded in the private registry); the written text is standardized, not shortest-round-trip, so cw's shortest-read-back shape is a divergence candidate; the exact unit interpretation and the precise strings for the pin's values are not decoded and stay differential targets"]
fn value_setter_expression_text() {
    // Parameter.value = 2.54 on an "in" parameter: expression "1 in"; on mm "25.4 mm".
    let mut t = ParameterTable::new(mm());
    let a = t.add("a", "1", "in", "").unwrap();
    let b = t.add("b", "1", "mm", "").unwrap();
    t.set_value(a, 2.54).unwrap();
    t.set_value(b, 2.54).unwrap();
    assert_eq!(t.get(a).unwrap().expression(), "1 in");
    assert_eq!(t.get(b).unwrap().expression(), "25.4 mm");
    // A unit with only a denominator: the value 5 on a "1/s" parameter is written "5 / s".
    // This half is creation coverage through the table's add-value entry, not value-setter
    // evidence; the setter's exact readback on a denominator unit stays open.
    let r = t.add_value("rate", 5.0, "1/s", "").unwrap();
    assert_eq!(t.get(r).unwrap().expression(), "5 / s");
}

#[test]
fn unit_power_binds_to_unit() {
    // "10 mm^2" is ten square millimetres (not (10 mm)^2).
    close(ev("10 mm^2", "mm^2").unwrap(), 0.1);
}

#[test]
fn standalone_units() {
    // "10 m / s" is 10 m/s; "mm" alone is 1 mm.
    close(ev("10 m / s", "m/s").unwrap(), 1000.0);
    close(ev("mm", "mm").unwrap(), 0.1);
}

#[test]
fn error_kinds_of_syntax_errors() {
    // Record the error kind and character position for each.
    assert_eq!(kind("1 +", ""), ErrorKind::IncompleteExpression);
    assert_eq!(kind("(1 + 2", ""), ErrorKind::AbruptTermination);
    assert_eq!(kind("1 2", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("pow(2)", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("Sin(1)", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("sin", ""), ErrorKind::InvalidVariable);
}

#[test]
#[ignore = "settled with divergence — re-checked 2026-12-21: native gates unit adoption on a per-class vtable predicate that only numeric-constant nodes pass (the constant node's gate always returns true, the variable node's gate always returns false; the predicate's construction, the adoption's unit assignment, the cache invalidation and the short-circuit re-evaluation are recorded at registry r2 item 21), so a unitless variable cannot adopt the sibling's unit; the adoption call's failure is ignored, the variable re-evaluates unitless, the dimensional-equivalence check fails and n + 1 mm has no value in native (no rescue follows — rescue requires a successful unit evaluation), while cw's unify adopts mm onto n and returns 4 mm = 0.4 cm internal; pin stands"]
fn unitless_parameter_next_to_length() {
    // With unitless n = 3: "n + 1 mm" is 4 mm (n is read in mm) in cw; native errors.
    let mut t = ParameterTable::new(mm());
    t.add("n", "3", "", "").unwrap();
    let id = t.add("a", "n + 1 mm", "mm", "").unwrap();
    close(t.value(id).unwrap(), 0.4);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21, pin stands: the native unit hook bakes the unit from the exponent's value at unit-evaluation time and carries no exponent guard (the unit hook's stages — the dimensionless-exponent requirement, integer powers and reciprocal-integer roots — are recorded at registry r2 item 25); rejection of a change that breaks a dependent is parameter-table policy the decompiled expression tree does not contain; the set_expression rejection of a broken dependent stays a differential-confirmation target"]
fn variable_exponent_of_a_length() {
    // With n = 2: "(3 mm)^n" has unit mm^2; changing n to 3 breaks a mm^2 parameter.
    let mut t = ParameterTable::new(mm());
    let n = t.add("n", "2", "", "").unwrap();
    t.add("a", "(3 mm)^n", "mm^2", "").unwrap();
    assert!(t.set_expression(n, "3").is_err());
}

#[test]
fn temperatures_are_absolute() {
    // "-20 C" is 253.15 K; "20 C + 5 C" adds absolute temperatures (571.3 K).
    // RESOLVED (item 26): a temperature literal is internalized at parse time (the
    // internalization, the plus value hook's numeric branch and the unary-minus in-place
    // mirror's construction are recorded at registry r2 item 26), so a binary plus
    // raw-adds the internalized values (293.15 + 278.15 = 571.3 K); a unary minus before a
    // numeric atom mirrors the value in place and reuses the same node when the unit
    // is a simple unit with a nonzero offset, so "-20 C" is 253.15 K with no wrapper. The
    // implicit offset unit over a whole bare sub-expression is cw policy and stays outside
    // this pin.
    close(ev("-20 C", "K").unwrap(), 253.15);
    close(ev("20 C + 5 C", "K").unwrap(), 571.3);
}

#[test]
fn text_comparisons() {
    // "if('a' == 'a'; 1; 2)" is 1; "'a' < 'b'" does not evaluate.
    assert_eq!(ev("if('a' == 'a'; 1; 2)", "").unwrap(), 1.0);
    assert_eq!(kind("'a' < 'b'", ""), ErrorKind::UnitsDontEval);
}

#[test]
fn offset_literal_in_a_compound_unit() {
    // Evaluating ("10 C / s", "C/s") : 10 here (10 K/s, a rate of change: the Celsius
    // offset does not apply inside a compound unit), not 283.15. "2 * 10 C" keeps the
    // offset (a dimensionless factor does not form a compound unit).
    // RESOLVED (item 26a): "10 C / s" parses as one numeric atom whose unit is the compound
    // C/s (the compound-unit parser consumes the "/"), and a compound unit with a denominator
    // converts through the factors' no-offset path, so the value stays 10. A unary minus on
    // such an atom fails the in-place mirror (which needs a simple unit with a nonzero
    // offset) and becomes a sign-flipping wrapper, so "-10 C / s" is -10. A dimensionless
    // factor keeps the offset: "2 * 10 C" raw-multiplies the internalized values
    // (2 * 283.15) and the multiply unit hook merges units without a dimension check (the
    // no-offset conversion path and the value/unit hook mechanics are recorded at registry
    // r2 item 26a).
    close(ev("10 C / s", "C/s").unwrap(), 10.0);
    close(ev("-10 C / s", "C/s").unwrap(), -10.0);
    close(ev("2 * 10 C", "C").unwrap(), 2.0 * 283.15);
}

#[test]
#[ignore = "needs differential confirmation — re-checked 2026-12-21: native's floor/ceil/round act on the value converted into the argument's own unit and absorb noise with a fixed absolute shift (the tolerance windows, the tie handling, the version boundary and the 32-bit truncation mechanics are recorded at registry r2 item 26b), while cw snaps only real unit conversions to the nearest multiple of one half within 8 machine epsilons relative; the pin's four values agree under both mechanisms (noise is far below both windows; 2.5 is a tie in both), but values between the windows diverge (ceil(5.0000000000001) = 5 native vs 6 cw; floor(4.9999999999999) = 5 vs 4; round(2.499999999) = 3 vs 2); pin asserts cw's side"]
fn rounding_ignores_conversion_noise() {
    // Evaluating ("floor(43 mm)", "mm") : 4.3 here (43 mm); a plain round trip through
    // centimetres would give 42.99999999999999 mm and floor to 42 mm.
    // "ceil(3 mm)" 3 mm, "round(2.5 mm)" 3 mm, "floor(0.7 in)" 0 in.
    close(ev("floor(43 mm)", "mm").unwrap(), 4.3);
    close(ev("ceil(3 mm)", "mm").unwrap(), 0.3);
    close(ev("round(2.5 mm)", "mm").unwrap(), 0.3);
    assert_eq!(ev("floor(0.7 in)", "in").unwrap(), 0.0);
}

#[test]
fn non_finite_intermediate_values() {
    // "max(1; sqrt(-1))" and "if(sqrt(-1) > 0; 1; 2)" fail here like "sqrt(-1)" itself; a
    // comparison or max does not hide the invalid value.
    // RESOLVED (item 24): the general finiteness post-check checks every successful numeric
    // result, so sqrt(-1) is a compute error; the min/max helper and the generic binary entry
    // copy a failed child's result wholesale, so max fails and the if condition fails before
    // branch selection; sign(1 / 0) fails with the division-by-zero status (both native
    // statuses' numbering is recorded at registry r2 item 24). cw folds both statuses into
    // NonFiniteResult.
    assert_eq!(kind("max(1; sqrt(-1))", ""), ErrorKind::NonFiniteResult);
    assert_eq!(
        kind("if(sqrt(-1) > 0; 1; 2)", ""),
        ErrorKind::NonFiniteResult
    );
    assert_eq!(kind("sign(1 / 0)", ""), ErrorKind::NonFiniteResult);
}
