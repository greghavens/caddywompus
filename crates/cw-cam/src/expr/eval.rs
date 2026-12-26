//! Evaluation of CAM expression trees: operator semantics and the `Math`/`Util` library.
//!
//! Binary operators evaluate the left operand first and return it unchanged when it is not
//! valid (the right side is then not evaluated); otherwise they evaluate the right operand and
//! return it unchanged when it is not valid. `&&` and `||` take over after the left check and
//! evaluate the right side only when needed.

use super::parse::{BinOp, Node, Number};
use super::units::{self, Unit};
use super::value::{ExprCode, Value};

/// Local strategy capabilities and defaults for tables without a flag binding.
pub fn default_feature_flag(name: &str) -> bool {
    matches!(
        name,
        "additive-subnest"
            | "machine-rotary-angles-settings"
            | "patterns-rotation-preference"
            | "reusable-selections"
            | "stock-materials"
            | "tool-gtc-import"
            | "tool-library-v4-tool-orientation"
            | "tool-p21-import"
            | "trim-colliding-drilling-holes"
            | "ASM-hole-builder"
            | "machineworks-segment-specific-tool-faceting"
            | "inspection-in-pim"
            | "simulation-disable-visualization-collisions-on"
            | "spun-profile-dmk"
            | "tool-library-v4-dynamic-tool-preview-release"
            | "Additive-Tech-DED"
            | "Additive-Tech-SLM"
            | "extension-3-axis"
            | "extension-3-plus-2"
            | "extension-multi-axis"
            | "pmi"
            | "probe-geometry-strategy"
            | "strategy-inspect-surface"
            | "tool-library-associativeTools-extensions"
            | "toolpath-modifications"
    )
}

/// Resolves bare names during evaluation (built-in constants are handled before this is asked).
pub trait Resolver {
    /// The value of `name`, or [`Value::missing`] when the name is unknown.
    fn resolve(&mut self, name: &str) -> Value;

    fn feature_flag(&self, name: &str) -> bool {
        default_feature_flag(name)
    }

    /// True when a table defines `name` itself (a defined `Math` or `Util` replaces the
    /// library object).
    fn defines(&self, _name: &str) -> bool {
        false
    }
}

/// A resolver that knows no names.
#[derive(Debug, Default)]
pub struct NoNames;

impl Resolver for NoNames {
    fn resolve(&mut self, name: &str) -> Value {
        Value::missing(name)
    }
}

/// The rounding step of `cuspToDist`/`distToCusp`.
pub const CUSP_ROUNDING_STEP: f64 = 1e-5;

/// Built-in constants, looked up before any table variable (a table entry of the same name is
/// shadowed). `Math` and `Util` are not constants: they are library objects that a table
/// entry of that name replaces.
#[must_use]
pub fn builtin_constant(name: &str) -> Option<Value> {
    match name {
        "PI" | "Math.PI" => Some(Value::Double(std::f64::consts::PI)),
        "true" => Some(Value::Bool(true)),
        "false" => Some(Value::Bool(false)),
        "NaN" | "INVALID" => Some(Value::Double(f64::NAN)),
        _ => None,
    }
}

/// Evaluates a numeric literal: `(v - offset) * factor(unit -> base)` as a unitless number;
/// an integer whose factor is exactly 1 (and offset 0) stays an integer; a NaN factor gives an
/// empty value with code 19.
#[must_use]
pub fn evaluate_number(value: Number, unit: Option<Unit>) -> Value {
    let Some(unit) = unit else {
        return match value {
            Number::Int(i) => Value::Int(i),
            Number::Double(d) => Value::Double(d),
        };
    };
    let factor = units::conversion_factor(unit, units::evaluation_base(unit));
    if factor.is_nan() {
        return Value::error(ExprCode::InvalidValueData);
    }
    let offset = units::conversion_offset(unit);
    match value {
        Number::Int(i) if factor == 1.0 && offset == 0.0 => Value::Int(i),
        Number::Int(i) => Value::Double((f64::from(i) - offset) * factor),
        Number::Double(d) => Value::Double((d - offset) * factor),
    }
}

/// Evaluates a tree.
pub fn evaluate(node: &Node, scope: &mut dyn Resolver) -> Value {
    match node {
        Node::Number { value, unit } => evaluate_number(*value, *unit),
        Node::Str(s) => Value::Str(s.clone()),
        Node::Name(name) => builtin_constant(name).unwrap_or_else(|| {
            if matches!(name.as_str(), "Math" | "Util") && !scope.defines(name) {
                Value::Object(name.clone())
            } else {
                scope.resolve(name)
            }
        }),
        // Lists only carry call arguments: as a value a list is invalid, and its elements
        // are not evaluated.
        Node::List(_) => Value::error(ExprCode::InvalidValueData),
        Node::Sign { negative, operand } => {
            let v = evaluate(operand, scope);
            match v {
                _ if v.is_not_valid() => v,
                Value::Int(i) if *negative => Value::Int(i.wrapping_neg()),
                Value::Double(d) if *negative => Value::Double(-d),
                Value::Int(_) | Value::Double(_) => v,
                _ => Value::error(ExprCode::IncompatibleTypes),
            }
        }
        Node::Not(operand) => {
            let v = evaluate(operand, scope);
            match v {
                _ if v.is_not_valid() => v,
                Value::Bool(b) => Value::Bool(!b),
                _ => Value::error(ExprCode::IncompatibleTypes),
            }
        }
        Node::IfThenElse {
            cond,
            then,
            otherwise,
        } => {
            let c = evaluate(cond, scope);
            match c {
                _ if c.is_not_valid() => c,
                Value::Bool(true) => evaluate(then, scope),
                Value::Bool(false) => evaluate(otherwise, scope),
                _ => Value::error(ExprCode::IncompatibleTypes),
            }
        }
        Node::Binary { op, left, right } => {
            let l = evaluate(left, scope);
            if l.is_not_valid() {
                return l;
            }
            match op {
                BinOp::And | BinOp::Or => logical(*op, l, right, scope),
                _ => {
                    let r = evaluate(right, scope);
                    if r.is_not_valid() {
                        return r;
                    }
                    binary(*op, &l, &r)
                }
            }
        }
        Node::Call { name, args } => call(name, args, scope),
    }
}

fn logical(op: BinOp, left: Value, right: &Node, scope: &mut dyn Resolver) -> Value {
    let Value::Bool(l) = left else {
        return Value::error(ExprCode::IncompatibleTypes);
    };
    if (op == BinOp::And && !l) || (op == BinOp::Or && l) {
        return Value::Bool(l);
    }
    let r = evaluate(right, scope);
    match r {
        Value::Bool(_) | Value::Empty { .. } => r,
        _ => Value::error(ExprCode::IncompatibleTypes),
    }
}

/// Applies a binary operator to two valid values.
#[must_use]
pub fn binary(op: BinOp, l: &Value, r: &Value) -> Value {
    use Value::{Int, Str};
    match op {
        BinOp::Add => match (l, r) {
            (Int(a), Int(b)) => Int(a.wrapping_add(*b)),
            (Str(a), Str(b)) => Str(format!("{a}{b}")),
            _ => numeric(l, r, |a, b| a + b),
        },
        BinOp::Sub => match (l, r) {
            (Int(a), Int(b)) => Int(a.wrapping_sub(*b)),
            _ => numeric(l, r, |a, b| a - b),
        },
        BinOp::Mul | BinOp::ExpMul => match (l, r) {
            (Int(a), Int(b)) => Int(a.wrapping_mul(*b)),
            _ => numeric(l, r, |a, b| a * b),
        },
        BinOp::Div => numeric(l, r, |a, b| a / b),
        BinOp::Pow => power(l, r),
        BinOp::Lt => less(l, r),
        // `<=` is "< or ==" and `>` is "not (< or ==)": with the equality treating two NaNs
        // as equal, NaN > NaN is false while NaN > 1 is true.
        BinOp::Le | BinOp::Gt => match less(l, r) {
            Value::Bool(lt) => {
                let le = lt || equal(l, r) == Value::Bool(true);
                Value::Bool(if op == BinOp::Le { le } else { !le })
            }
            other => other,
        },
        BinOp::Ge => match less(l, r) {
            Value::Bool(lt) => Value::Bool(!lt),
            other => other,
        },
        BinOp::Eq => equal(l, r),
        BinOp::Ne => match equal(l, r) {
            Value::Bool(b) => Value::Bool(!b),
            other => other,
        },
        BinOp::And | BinOp::Or => Value::error(ExprCode::IncompatibleTypes),
    }
}

fn numeric(l: &Value, r: &Value, f: impl Fn(f64, f64) -> f64) -> Value {
    match (l.as_f64(), r.as_f64()) {
        (Some(a), Some(b)) => Value::Double(f(a, b)),
        _ => Value::error(ExprCode::IncompatibleTypes),
    }
}

fn power(l: &Value, r: &Value) -> Value {
    match (l, r) {
        (Value::Int(base), Value::Int(n)) if *n >= 0 => {
            let mut acc: i32 = 1;
            for _ in 0..*n {
                acc = acc.wrapping_mul(*base);
            }
            Value::Int(acc)
        }
        (Value::Int(base), Value::Int(n)) => {
            let mut acc = 1.0f64;
            for _ in 0..n.unsigned_abs() {
                acc /= f64::from(*base);
            }
            Value::Double(acc)
        }
        (Value::Double(base), Value::Int(n)) => Value::Double(base.powf(f64::from(*n))),
        _ => numeric(l, r, f64::powf),
    }
}

/// `<`: two strings (ordinal), two numbers (a whole number against a double is widened); any
/// other pair, two bools included, is an error.
fn less(l: &Value, r: &Value) -> Value {
    match (l, r) {
        (Value::Str(a), Value::Str(b)) => Value::Bool(a < b),
        (Value::Int(a), Value::Int(b)) => Value::Bool(a < b),
        _ => match (l.as_f64(), r.as_f64()) {
            (Some(a), Some(b)) => Value::Bool(a < b),
            _ => Value::error(ExprCode::IncompatibleTypes),
        },
    }
}

/// `==`: never an error. Numbers compare with widening and two NaNs are equal; strings
/// exactly, bools by value, objects by identity; any other mix is unequal.
fn equal(l: &Value, r: &Value) -> Value {
    Value::Bool(match (l, r) {
        (Value::Str(a), Value::Str(b)) => a == b,
        (Value::Bool(a), Value::Bool(b)) => a == b,
        (Value::Int(a), Value::Int(b)) => a == b,
        (Value::Object(a), Value::Object(b)) => a == b,
        _ => match (l.as_f64(), r.as_f64()) {
            (Some(a), Some(b)) => a == b || (a.is_nan() && b.is_nan()),
            _ => false,
        },
    })
}

/// Splits a called name into its object and method (`Math.sin` -> (`Math`, `sin`); a bare
/// name is resolved on `Math`).
fn split_call(name: &str) -> (&str, &str) {
    match name.rfind('.') {
        Some(i) => (&name[..i], &name[i + 1..]),
        None => ("Math", name),
    }
}

fn arg_f64(v: &Value) -> Option<f64> {
    v.as_f64()
}

fn call(name: &str, args: &[Node], scope: &mut dyn Resolver) -> Value {
    let mut vals = Vec::with_capacity(args.len());
    for a in args {
        let v = evaluate(a, scope);
        if v.is_not_valid() {
            return v;
        }
        vals.push(v);
    }
    let (object, method) = split_call(name);
    if scope.defines(object) {
        // A table entry named `Math` or `Util` replaced the library object.
        return Value::error(ExprCode::InvalidValueData);
    }
    match object {
        "Math" => math(method, &vals).unwrap_or_else(|| Value::missing_method(name)),
        "Util" => util(method, &vals, scope).unwrap_or_else(|| Value::missing_method(name)),
        _ => Value::missing_method(name),
    }
}

fn wrong_types() -> Value {
    Value::error(ExprCode::IncompatibleTypes)
}

/// `Math.*` library; `None` for an unknown method.
fn math(method: &str, a: &[Value]) -> Option<Value> {
    let d1 = |f: fn(f64) -> f64| -> Value {
        match a {
            [x] => arg_f64(x).map_or_else(wrong_types, |x| Value::Double(f(x))),
            _ => wrong_types(),
        }
    };
    let d2 = |f: fn(f64, f64) -> f64| -> Value {
        match a {
            [x, y] => match (arg_f64(x), arg_f64(y)) {
                (Some(x), Some(y)) => Value::Double(f(x, y)),
                _ => wrong_types(),
            },
            _ => wrong_types(),
        }
    };
    let d3 = |f: fn(f64, f64, f64) -> f64| -> Value {
        match a {
            [x, y, z] => match (arg_f64(x), arg_f64(y), arg_f64(z)) {
                (Some(x), Some(y), Some(z)) => Value::Double(f(x, y, z)),
                _ => wrong_types(),
            },
            _ => wrong_types(),
        }
    };
    Some(match method {
        "abs" => d1(f64::abs),
        "sin" => d1(f64::sin),
        "cos" => d1(f64::cos),
        "tan" => d1(f64::tan),
        "asin" => d1(f64::asin),
        "acos" => d1(f64::acos),
        "atan" => d1(f64::atan),
        "sqrt" => d1(f64::sqrt),
        "floor" => d1(f64::floor),
        "ceil" => d1(f64::ceil),
        "round" => d1(round),
        "roundto" => d2(roundto),
        "floorto" => d2(floorto),
        "ceilto" => d2(ceilto),
        "minimum" | "min" => d2(minimum),
        "maximum" | "max" => d2(maximum),
        "normalizeAngleDegrees" => d1(normalize_angle_degrees),
        "isnan" => match a {
            [x] => arg_f64(x).map_or_else(wrong_types, |x| Value::Bool(x.is_nan())),
            _ => wrong_types(),
        },
        "cuspToDist" => d3(cusp_to_dist),
        "distToCusp" => d3(dist_to_cusp),
        "roundToSignificant" => match a {
            [x, Value::Int(n)] => {
                arg_f64(x).map_or_else(wrong_types, |x| Value::Double(round_to_significant(x, *n)))
            }
            _ => wrong_types(),
        },
        _ => return None,
    })
}

/// `Util.*` library; `None` for an unknown method.
fn util(method: &str, a: &[Value], scope: &dyn Resolver) -> Option<Value> {
    Some(match method {
        "toString" => match a {
            [Value::Str(s)] => Value::Str(s.clone()),
            _ => wrong_types(),
        },
        "featureFlagEnabled" => match a {
            [Value::Str(key)] => Value::Bool(scope.feature_flag(key)),
            _ => wrong_types(),
        },
        _ => return None,
    })
}

/// `round(x)` = `floor(x + 0.5)` (halves round up, also for negatives).
#[must_use]
pub fn round(x: f64) -> f64 {
    (x + 0.5).floor()
}

/// `roundto(x, step)` = `floor(x/step + 0.5) * step`; step 0 returns x.
#[must_use]
pub fn roundto(x: f64, step: f64) -> f64 {
    if step == 0.0 {
        return x;
    }
    (x / step + 0.5).floor() * step
}

/// `floorto(x, step)`: `q = floor(x*1e7/step + 0.5)`, result `floor(q/1e7) * step`.
#[must_use]
pub fn floorto(x: f64, step: f64) -> f64 {
    if step == 0.0 {
        return x;
    }
    let q = (x * 1e7 / step + 0.5).floor();
    (q / 1e7).floor() * step
}

/// `ceilto(x, step)`: as [`floorto`] with `ceil(q/1e7)`.
#[must_use]
pub fn ceilto(x: f64, step: f64) -> f64 {
    if step == 0.0 {
        return x;
    }
    let q = (x * 1e7 / step + 0.5).floor();
    (q / 1e7).ceil() * step
}

/// `roundToSignificant(x, n)`: 0 for x = 0; else `f = 10^(n - ceil(log10|x|))`,
/// `floor(x*f + 0.5) / f`.
#[must_use]
pub fn round_to_significant(x: f64, n: i32) -> f64 {
    if x == 0.0 {
        return 0.0;
    }
    let f = 10f64.powf(f64::from(n) - x.abs().log10().ceil());
    (x * f + 0.5).floor() / f
}

/// `minimum(a, b)`: a if a <= b else b (NaN in a returns b).
#[must_use]
pub fn minimum(a: f64, b: f64) -> f64 {
    if a <= b { a } else { b }
}

/// `maximum(a, b)`: a if b <= a else b.
#[must_use]
pub fn maximum(a: f64, b: f64) -> f64 {
    if b <= a { a } else { b }
}

/// Subtract 360 while a >= 180, add 360 while a < -180.
#[must_use]
pub fn normalize_angle_degrees(mut a: f64) -> f64 {
    while a >= 180.0 {
        a -= 360.0;
    }
    while a < -180.0 {
        a += 360.0;
    }
    a
}

fn round_cusp(d: f64) -> f64 {
    (d / CUSP_ROUNDING_STEP + 0.5).floor() * CUSP_ROUNDING_STEP
}

/// Stepover distance for cusp height `h`, corner radius `r`, angle `a` (radians), computed in
/// the library's exact operation order and rounded to the nearest 1e-5.
#[must_use]
pub fn cusp_to_dist(r: f64, h: f64, a: f64) -> f64 {
    if h < 0.0 || h.is_nan() {
        return f64::NAN;
    }
    let d = if r == 0.0 {
        let p = h.powf(2.0);
        (p + p).sqrt()
    } else if 2.0 * r > h {
        let s = (r.powf(2.0) - (r - h).powf(2.0)).sqrt();
        a.sin() * (s + s)
    } else {
        std::f64::consts::SQRT_2 * h - (std::f64::consts::SQRT_2 - 2.0) * r
    };
    round_cusp(d)
}

/// Cusp height for stepover `d` (the inverse of [`cusp_to_dist`]), rounded to 1e-5.
#[must_use]
pub fn dist_to_cusp(r: f64, d: f64, a: f64) -> f64 {
    if d < 0.0 || d.is_nan() {
        return f64::NAN;
    }
    let sqrt2 = std::f64::consts::SQRT_2;
    let h = if r == 0.0 {
        d / sqrt2
    } else if sqrt2 * r > d {
        let q = r.powf(2.0);
        let sn = a.sin();
        r - ((q + q) - d.powf(2.0)).sqrt() / (sn + sn)
    } else {
        (1.0 - sqrt2) * r + d / sqrt2
    };
    round_cusp(h)
}

/// Parses and evaluates an expression with no variables (a convenience for constants).
#[must_use]
pub fn evaluate_str(source: &str, default_unit: Option<Unit>) -> Value {
    match super::parse::parse(source, default_unit) {
        Ok(node) => evaluate(&node, &mut NoNames),
        Err(e) => Value::error(e.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev(s: &str) -> Value {
        evaluate_str(s, None)
    }

    #[test]
    fn arithmetic_types() {
        assert_eq!(ev("7/2"), Value::Double(3.5));
        assert_eq!(ev("2+3"), Value::Int(5));
        assert_eq!(ev("2+3.5"), Value::Double(5.5));
        assert_eq!(ev("'a'+'b'"), Value::Str("ab".into()));
        assert_eq!(ev("'a'+1").error_code(), Some(ExprCode::IncompatibleTypes));
        assert_eq!(ev("2147483647+1"), Value::Int(i32::MIN));
        assert!(matches!(ev("1/0"), Value::Double(d) if d.is_infinite()));
        assert_eq!(ev("-2^2"), Value::Int(4));
        assert_eq!(ev("2^0"), Value::Int(1));
        assert_eq!(ev("2^-2"), Value::Double(0.25));
        assert_eq!(ev("2.0^2"), Value::Double(4.0));
        assert_eq!(ev("4^0.5"), Value::Double(2.0));
        assert_eq!(ev("10-4-3"), Value::Int(3));
        assert_eq!(ev("8/4/2"), Value::Double(1.0));
    }

    #[test]
    fn exponent_notation_evaluates_through_power() {
        assert_eq!(ev("1.5e3"), Value::Double(1500.0));
        assert_eq!(ev("2e3"), Value::Int(2000));
        // 10 ^ -3 divides one at a time: 1/10/10/10.
        let expected = 2.0 * (((1.0 / 10.0) / 10.0) / 10.0);
        assert_eq!(ev("2e-3"), Value::Double(expected));
    }

    #[test]
    fn comparisons_and_nan() {
        assert_eq!(ev("1 < 2"), Value::Bool(true));
        assert_eq!(ev("'a' < 'b'"), Value::Bool(true));
        assert_eq!(ev("2 >= 2.0"), Value::Bool(true));
        assert_eq!(ev("NaN > 1"), Value::Bool(true));
        assert_eq!(ev("NaN > NaN"), Value::Bool(false));
        assert_eq!(ev("NaN == NaN"), Value::Bool(true));
        assert_eq!(ev("NaN <= NaN"), Value::Bool(true));
        assert_eq!(ev("NaN >= NaN"), Value::Bool(true));
        assert_eq!(ev("1 == 1.0"), Value::Bool(true));
        assert_eq!(ev("'a' == 1"), Value::Bool(false));
        assert_eq!(ev("'a' != true"), Value::Bool(true));
        assert_eq!(ev("true == 1"), Value::Bool(false));
        assert_eq!(ev("'a' < 'b'"), Value::Bool(true));
        assert_eq!(
            ev("true < false").error_code(),
            Some(ExprCode::IncompatibleTypes)
        );
        assert_eq!(
            ev("true >= false").error_code(),
            Some(ExprCode::IncompatibleTypes)
        );
        assert_eq!(ev("[1;2]").error_code(), Some(ExprCode::InvalidValueData));
        assert_eq!(ev("[1;2]+1").error_code(), Some(ExprCode::InvalidValueData));
        assert_eq!(
            ev("[nowhere]").error_code(),
            Some(ExprCode::InvalidValueData)
        );
        assert_eq!(ev("NaN >= 1"), Value::Bool(true));
        assert_eq!(ev("NaN < 1"), Value::Bool(false));
        assert_eq!(ev("1 == 1.0"), Value::Bool(true));
        assert_eq!(ev("1 != 2"), Value::Bool(true));
    }

    #[test]
    fn logic() {
        assert_eq!(ev("true && false"), Value::Bool(false));
        assert_eq!(ev("false || true"), Value::Bool(true));
        // Short-circuit: the unknown name on the right is never read.
        assert_eq!(ev("false && nope"), Value::Bool(false));
        assert_eq!(ev("true || nope"), Value::Bool(true));
        // A tag-0 error on the right keeps its own code and symbol.
        assert_eq!(ev("true && nope").missing_symbol_name(), Some("nope"));
        assert_eq!(
            ev("true && 1").error_code(),
            Some(ExprCode::IncompatibleTypes)
        );
        assert_eq!(
            ev("1 && true").error_code(),
            Some(ExprCode::IncompatibleTypes)
        );
        assert_eq!(ev("true ? 1 : 2"), Value::Int(1));
        assert_eq!(ev("!true"), Value::Bool(false));
    }

    #[test]
    fn not_valid_operands_propagate() {
        let v = ev("nope + 1");
        assert_eq!(v.missing_symbol_name(), Some("nope"));
        assert_eq!(ev("1 + nope").missing_symbol_name(), Some("nope"));
        assert_eq!(ev("first + second").missing_symbol_name(), Some("first"));
    }

    #[test]
    fn unit_literals_evaluate_in_base_units() {
        assert_eq!(ev("2in"), Value::Double(50.8));
        assert_eq!(ev("2mm"), Value::Int(2));
        assert_eq!(ev("1cm"), Value::Double(10.0));
        assert_eq!(ev("1rad"), Value::Double(57.295_779_513_082_32));
        assert_eq!(ev("212F"), Value::Double((212.0 - 32.0) * 0.555_556));
        assert_eq!(ev("50 percent"), Value::Int(50));
        assert_eq!(
            ev("2in\u{b2}").error_code(),
            Some(ExprCode::InvalidValueData)
        );
        assert_eq!(ev("3HRC"), Value::Int(3));
        assert_eq!(evaluate_str("2", Some(Unit::In)), Value::Double(50.8));
    }

    #[test]
    fn library() {
        assert_eq!(ev("round(-2.5)"), Value::Double(-2.0));
        assert_eq!(ev("round(2.5)"), Value::Double(3.0));
        assert_eq!(ev("min(1;2)"), Value::Double(1.0));
        assert_eq!(ev("Math.max(1;2)"), Value::Double(2.0));
        assert_eq!(ev("minimum(NaN;2)"), Value::Double(2.0));
        assert_eq!(ev("normalizeAngleDegrees(180)"), Value::Double(-180.0));
        assert_eq!(ev("normalizeAngleDegrees(-540)"), Value::Double(-180.0));
        assert_eq!(ev("roundto(7;0)"), Value::Double(7.0));
        assert_eq!(ev("roundto(7;5)"), Value::Double(5.0));
        assert_eq!(ev("isnan(NaN)"), Value::Bool(true));
        assert_eq!(ev("Util.toString('x')"), Value::Str("x".into()));
        assert_eq!(ev("Util.featureFlagEnabled('any')"), Value::Bool(false));
        assert_eq!(ev("roundToSignificant(1234.5;2)"), Value::Double(1200.0));
        assert_eq!(
            ev("roundToSignificant(1234.5;2.0)").error_code(),
            Some(ExprCode::IncompatibleTypes)
        );
        assert_eq!(ev("Math.nope(1)").missing_symbol_name(), Some("Math.nope"));
        assert_eq!(ev("PI"), Value::Double(std::f64::consts::PI));
        assert_eq!(ev("Math.PI"), Value::Double(std::f64::consts::PI));
        // sin works on radians while angle literals evaluate to degrees.
        assert_eq!(ev("sin(30deg)"), Value::Double(30f64.sin()));
    }

    #[test]
    fn cusp_functions_follow_the_branch_formulas() {
        assert!(cusp_to_dist(1.0, -0.1, 1.0).is_nan());
        assert_eq!(
            cusp_to_dist(0.0, 0.5, 1.0),
            round_cusp((0.25f64 + 0.25).sqrt())
        );
        let s = (1.0f64.powf(2.0) - (1.0f64 - 0.1).powf(2.0)).sqrt();
        assert_eq!(
            cusp_to_dist(1.0, 0.1, 0.7),
            round_cusp(0.7f64.sin() * (s + s))
        );
        let big = std::f64::consts::SQRT_2 * 3.0 - (std::f64::consts::SQRT_2 - 2.0) * 1.0;
        assert_eq!(cusp_to_dist(1.0, 3.0, 0.7), round_cusp(big));
        assert!(dist_to_cusp(1.0, f64::NAN, 1.0).is_nan());
        assert_eq!(
            dist_to_cusp(0.0, 2.0, 1.0),
            round_cusp(2.0 / std::f64::consts::SQRT_2)
        );
        // Results land on the 1e-5 grid.
        let v = cusp_to_dist(0.3, 0.01, 1.2);
        assert!(((v / 1e-5) - (v / 1e-5).round()).abs() < 1e-6);
    }
}
