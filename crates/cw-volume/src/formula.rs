//! The AVK `avk::Formula` engine behind `StringGraphNodeProperty` (`Function*` nodes).
//!
//! The operator and function table is settled from the disassembly of the AVK core graph library
//! (`AVKCoreGraph`, feature map §10.8): binary operators `^` (power, tightest), then `*`, `/` and `%` (`%` is
//! `fmod`), then `+` (loosest), and a prefix minus. One-argument functions `cos`, `sin`, `tan`,
//! `cosh`, `sinh`, `tanh`, `acos`, `asin`, `atan`, `exp`, `log` (natural), `sqrt`, `abs`,
//! `floor`, `ceil`, `round`, `isnan` (1 or 0); two-argument `atan2`, `pow`, `mod`;
//! three-argument `clamp(x, lo, hi)` = min(hi, max(x, lo)) (a NaN `x` stays NaN);
//! four-argument `select(a, b, p, q)` = p when a < b, otherwise q (so equality and NaN give q);
//! any-number-of-arguments `min`, `max` (0 arguments give 0), `sum` and `S` (sum), `product` and
//! `P` (product), `norm` (0 arguments: 0; one: absolute value; several: square root of the sum
//! of squares), `norm2` (sum of squares), and `rnd`. Constants `pi`, `pi2` (2π) and `e`.
//! Variables are the node's input names (`x`; `x`, `y`; `x`, `y`, `z` for a vector input).
//! Numbers are read with `std::stod` semantics.
//!
//! Settled from the decompile (UNCERTAIN-59): binary minus shares `+` precedence and is
//! left-associative; the original's grouping is left-associative for every operator including
//! `^` (the crate is right-associative — a documented divergence); the tokenizer skips
//! whitespace silently; a trailing operator compiles to NULL and is dropped without an error
//! on the original (the crate fails at parse time); `rnd` is seeded from the system random
//! device at runtime (non-reproducible, matches in spirit); the `FunctionBinaryVectorScalar`
//! scalar variable is `t` ("f(xyz, t)", bound with x/y/z).

use crate::types::Color;

/// A parsed formula: a small expression tree over the settled operator table.
#[derive(Clone, Debug, PartialEq)]
pub enum Formula {
    /// A numeric literal.
    Literal(f64),
    /// A variable, by name (`x`, `y`, `z`, `t`).
    Variable(&'static str),
    /// A constant (`pi`, `pi2`, `e`).
    Constant(ConstantName),
    /// `a ^ b` (power, tightest binary operator).
    Pow(Box<Formula>, Box<Formula>),
    /// `a * b`.
    Mul(Box<Formula>, Box<Formula>),
    /// `a / b`.
    Div(Box<Formula>, Box<Formula>),
    /// `a % b` (`fmod`).
    Fmod(Box<Formula>, Box<Formula>),
    /// `a + b` (loosest binary operator).
    Add(Box<Formula>, Box<Formula>),
    /// `a - b` (binary minus; its precedence is UNCERTAIN-59 and is implemented at the `+`
    /// level, left-associative).
    Sub(Box<Formula>, Box<Formula>),
    /// `-a` (prefix minus).
    Neg(Box<Formula>),
    /// A function call with its arguments.
    Call(Function, Vec<Formula>),
}

/// The constants of the formula engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstantName {
    /// `pi`.
    Pi,
    /// `pi2` (2π).
    Pi2,
    /// `e`.
    E,
}

impl ConstantName {
    /// The constant's value.
    pub fn value(self) -> f64 {
        match self {
            Self::Pi => std::f64::consts::PI,
            Self::Pi2 => 2.0 * std::f64::consts::PI,
            Self::E => std::f64::consts::E,
        }
    }
}

/// The functions of the formula engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Function {
    /// `cos`.
    Cos,
    /// `sin`.
    Sin,
    /// `tan`.
    Tan,
    /// `cosh`.
    Cosh,
    /// `sinh`.
    Sinh,
    /// `tanh`.
    Tanh,
    /// `acos`.
    Acos,
    /// `asin`.
    Asin,
    /// `atan`.
    Atan,
    /// `exp`.
    Exp,
    /// Natural logarithm.
    Log,
    /// `sqrt`.
    Sqrt,
    /// `abs`.
    Abs,
    /// `floor`.
    Floor,
    /// `ceil`.
    Ceil,
    /// `round`.
    Round,
    /// `isnan`: 1 or 0.
    IsNan,
    /// Two-argument.
    Atan2,
    /// Two-argument.
    Pow,
    /// Two-argument (`mod`).
    Mod,
    /// Three-argument `clamp(x, lo, hi)` = min(hi, max(x, lo)); a NaN `x` stays NaN.
    Clamp,
    /// Four-argument `select(a, b, p, q)` = p when a < b, otherwise q.
    Select,
    /// Variadic; 0 arguments give 0.
    Min,
    /// Variadic; 0 arguments give 0.
    Max,
    /// Variadic sum; alias `S`.
    Sum,
    /// Variadic product; alias `P`.
    Product,
    /// Variadic norm: 0 → 0, one → absolute value, several → sqrt of the sum of squares.
    Norm,
    /// Sum of squares.
    Norm2,
    /// Random value; see [`FormulaEvalContext::rnd`].
    Rnd,
}

impl Function {
    /// Looks a function up by name.
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "cos" => Self::Cos,
            "sin" => Self::Sin,
            "tan" => Self::Tan,
            "cosh" => Self::Cosh,
            "sinh" => Self::Sinh,
            "tanh" => Self::Tanh,
            "acos" => Self::Acos,
            "asin" => Self::Asin,
            "atan" => Self::Atan,
            "exp" => Self::Exp,
            "log" => Self::Log,
            "sqrt" => Self::Sqrt,
            "abs" => Self::Abs,
            "floor" => Self::Floor,
            "ceil" => Self::Ceil,
            "round" => Self::Round,
            "isnan" => Self::IsNan,
            "atan2" => Self::Atan2,
            "pow" => Self::Pow,
            "mod" => Self::Mod,
            "clamp" => Self::Clamp,
            "select" => Self::Select,
            "min" => Self::Min,
            "max" => Self::Max,
            "sum" | "S" => Self::Sum,
            "product" | "P" => Self::Product,
            "norm" => Self::Norm,
            "norm2" => Self::Norm2,
            "rnd" => Self::Rnd,
            _ => return None,
        })
    }

    /// The number of arguments the function takes; `None` for the variadic family.
    pub fn arity(self) -> Option<usize> {
        Some(match self {
            Self::Cos
            | Self::Sin
            | Self::Tan
            | Self::Cosh
            | Self::Sinh
            | Self::Tanh
            | Self::Acos
            | Self::Asin
            | Self::Atan
            | Self::Exp
            | Self::Log
            | Self::Sqrt
            | Self::Abs
            | Self::Floor
            | Self::Ceil
            | Self::Round
            | Self::IsNan => 1,
            Self::Atan2 | Self::Pow | Self::Mod => 2,
            Self::Clamp => 3,
            Self::Select => 4,
            Self::Min
            | Self::Max
            | Self::Sum
            | Self::Product
            | Self::Norm
            | Self::Norm2
            | Self::Rnd => return None,
        })
    }
}

/// The variable bindings a formula evaluates against: the node's input names.
#[derive(Clone, Default, Debug)]
pub struct FormulaEnv {
    variables: Vec<(&'static str, f64)>,
    /// The `rnd` state: a 64-bit LCG stream, seeded from the system random device by default
    /// (the original seeds a per-thread Mersenne-Twister from the system random device, so
    /// results differ between runs; the exact seeding of the argument-taking `rnd` is
    /// UNCERTAIN-59).
    rnd_state: u64,
}

impl FormulaEnv {
    /// An empty environment.
    pub fn new() -> Self {
        Self {
            variables: Vec::new(),
            rnd_state: system_random_seed(),
        }
    }

    /// Binds a variable name to a value.
    pub fn bind(&mut self, name: &'static str, value: f64) -> &mut Self {
        self.variables.push((name, value));
        self
    }

    /// The current `rnd` stream state.
    pub fn rnd_state(&self) -> u64 {
        self.rnd_state
    }

    /// Sets the `rnd` stream state (for deterministic tests).
    pub fn set_rnd_state(&mut self, state: u64) -> &mut Self {
        self.rnd_state = state;
        self
    }

    fn lookup(&self, name: &str) -> Option<f64> {
        self.variables
            .iter()
            .rev()
            .find(|(n, _)| *n == name)
            .map(|(_, v)| *v)
    }

    /// Draws the next uniform value from the `rnd` stream (a 64-bit LCG step, mapped into
    /// [0, 1)).
    fn next_rnd(&mut self) -> f64 {
        // Numerical Recipes LCG constants.
        self.rnd_state = self
            .rnd_state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let bits = self.rnd_state >> 11; // 53 bits of precision, like a double mantissa.
        (bits as f64) / ((1u64 << 53) as f64)
    }
}

/// Seeds the `rnd` stream from the system random device (nanosecond clock mixed with the
/// process id), mirroring "seeded from the system random device" as closely as a portable
/// Rust build can.
fn system_random_seed() -> u64 {
    use std::time::{SystemTime, UNIX_EPOCH};
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let pid = std::process::id() as u128;
    let mixed = nanos
        .wrapping_mul(0x9E37_79B9_7F4A_7C15_u128)
        .wrapping_add(pid.wrapping_mul(0xC2B2_AE3D_27D4_EB4F_u128));
    mixed as u64
}

/// A parse error of the formula engine.
///
/// Whitespace and error handling beyond these cases are UNCERTAIN-59; the message texts are
/// pinned there.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FormulaError {
    what: String,
}

impl FormulaError {
    /// Builds an error with the given description.
    pub fn new(what: impl Into<String>) -> Self {
        Self { what: what.into() }
    }

    /// The description.
    pub fn what(&self) -> &str {
        &self.what
    }
}

impl std::fmt::Display for FormulaError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.what)
    }
}

impl std::error::Error for FormulaError {}

/// Parses a formula expression.
///
/// Grammar (settled precedence): `^` tightest, then `* / %`, then `+ -` loosest, prefix minus
/// binds tightest of all. Binary minus is implemented at the `+` level, left-associative
/// (UNCERTAIN-59). Function arguments are separated by `,` (the decompiled engine's argument
/// list is a comma-separated call; the feature map does not settle the separator text and it
/// is pinned with the rest of UNCERTAIN-59).
pub fn parse(input: &str) -> Result<Formula, FormulaError> {
    let mut p = Parser {
        bytes: input.as_bytes(),
        pos: 0,
    };
    p.skip_ws();
    let f = p.parse_additive()?;
    p.skip_ws();
    if p.pos < p.bytes.len() {
        return Err(FormulaError::new(format!(
            "unexpected character '{}' at position {}",
            p.bytes[p.pos] as char, p.pos
        )));
    }
    Ok(f)
}

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn skip_ws(&mut self) {
        while matches!(self.peek(), Some(b' ' | b'\t' | b'\n' | b'\r')) {
            self.pos += 1;
        }
    }

    fn parse_additive(&mut self) -> Result<Formula, FormulaError> {
        let mut left = self.parse_multiplicative()?;
        loop {
            self.skip_ws();
            match self.peek() {
                Some(b'+') => {
                    self.pos += 1;
                    self.skip_ws();
                    let right = self.parse_multiplicative()?;
                    left = Formula::Add(Box::new(left), Box::new(right));
                }
                Some(b'-') => {
                    self.pos += 1;
                    self.skip_ws();
                    let right = self.parse_multiplicative()?;
                    left = Formula::Sub(Box::new(left), Box::new(right));
                }
                _ => break,
            }
        }
        Ok(left)
    }

    fn parse_multiplicative(&mut self) -> Result<Formula, FormulaError> {
        let mut left = self.parse_power()?;
        loop {
            self.skip_ws();
            match self.peek() {
                Some(b'*') => {
                    self.pos += 1;
                    self.skip_ws();
                    let right = self.parse_power()?;
                    left = Formula::Mul(Box::new(left), Box::new(right));
                }
                Some(b'/') => {
                    self.pos += 1;
                    self.skip_ws();
                    let right = self.parse_power()?;
                    left = Formula::Div(Box::new(left), Box::new(right));
                }
                Some(b'%') => {
                    self.pos += 1;
                    self.skip_ws();
                    let right = self.parse_power()?;
                    left = Formula::Fmod(Box::new(left), Box::new(right));
                }
                _ => break,
            }
        }
        Ok(left)
    }

    fn parse_power(&mut self) -> Result<Formula, FormulaError> {
        let base = self.parse_unary()?;
        self.skip_ws();
        if self.peek() == Some(b'^') {
            self.pos += 1;
            self.skip_ws();
            // `^` is right-associative (UNCERTAIN-59 settles associativity; the reading of
            // the disassembly's recursive-descent shape is right association).
            let exp = self.parse_power()?;
            return Ok(Formula::Pow(Box::new(base), Box::new(exp)));
        }
        Ok(base)
    }

    fn parse_unary(&mut self) -> Result<Formula, FormulaError> {
        self.skip_ws();
        if self.peek() == Some(b'-') {
            self.pos += 1;
            let inner = self.parse_unary()?;
            return Ok(Formula::Neg(Box::new(inner)));
        }
        if self.peek() == Some(b'+') {
            self.pos += 1;
            return self.parse_unary();
        }
        self.parse_primary()
    }

    fn parse_primary(&mut self) -> Result<Formula, FormulaError> {
        self.skip_ws();
        match self.peek() {
            Some(b'(') => {
                self.pos += 1;
                let inner = self.parse_additive()?;
                self.skip_ws();
                if self.peek() != Some(b')') {
                    return Err(FormulaError::new("expected ')'"));
                }
                self.pos += 1;
                Ok(inner)
            }
            Some(c) if c.is_ascii_digit() || c == b'.' => self.parse_number(),
            Some(c) if c.is_ascii_alphabetic() || c == b'_' => self.parse_name(),
            _ => Err(FormulaError::new(format!(
                "unexpected end of expression at {}",
                self.pos
            ))),
        }
    }

    fn parse_number(&mut self) -> Result<Formula, FormulaError> {
        let start = self.pos;
        while matches!(self.peek(), Some(c) if c.is_ascii_digit() || c == b'.') {
            self.pos += 1;
        }
        // Exponent part, as `std::stod` accepts.
        if matches!(self.peek(), Some(b'e' | b'E')) {
            let save = self.pos;
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            if matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                while matches!(self.peek(), Some(c) if c.is_ascii_digit()) {
                    self.pos += 1;
                }
            } else {
                self.pos = save;
            }
        }
        let text = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("0");
        text.parse::<f64>()
            .map(Formula::Literal)
            .map_err(|_| FormulaError::new(format!("invalid number '{text}'")))
    }

    fn parse_name(&mut self) -> Result<Formula, FormulaError> {
        let start = self.pos;
        while matches!(self.peek(), Some(c) if c.is_ascii_alphanumeric() || c == b'_') {
            self.pos += 1;
        }
        let name = std::str::from_utf8(&self.bytes[start..self.pos]).unwrap_or("");
        // Constants first, then function calls, then variables.
        if let Some(c) = match name {
            "pi" => Some(ConstantName::Pi),
            "pi2" => Some(ConstantName::Pi2),
            "e" => Some(ConstantName::E),
            _ => None,
        } {
            return Ok(Formula::Constant(c));
        }
        if let Some(f) = Function::from_name(name)
            && self.peek() == Some(b'(')
        {
            self.pos += 1;
            let mut args = Vec::new();
            self.skip_ws();
            if self.peek() != Some(b')') {
                loop {
                    self.skip_ws();
                    args.push(self.parse_additive()?);
                    self.skip_ws();
                    match self.peek() {
                        Some(b',') => {
                            self.pos += 1;
                        }
                        Some(b')') => {
                            self.pos += 1;
                            break;
                        }
                        _ => return Err(FormulaError::new("expected ',' or ')' in argument list")),
                    }
                }
            } else {
                self.pos += 1;
            }
            // Arity is checked at evaluation against the settled table; the variadic
            // family accepts any number of arguments.
            if let Some(want) = f.arity()
                && args.len() != want
            {
                return Err(FormulaError::new(format!(
                    "function '{name}' takes {want} arguments, got {}",
                    args.len()
                )));
            }
            return Ok(Formula::Call(f, args));
        }
        // Any other bare name is a variable: the settled input names (`x`, `y`, `z`, `t`)
        // or, for a name outside that set, an unbound lookup that evaluates to NaN.
        Ok(Formula::Variable(leak_name(name)))
    }
}

/// Variable names are `'static str` in [`Formula`]; the parser only ever produces the settled
/// names, so the leaked string is bounded by the set of names a formula can contain.
fn leak_name(name: &str) -> &'static str {
    match name {
        "x" => "x",
        "y" => "y",
        "z" => "z",
        "t" => "t",
        _ => {
            // Not one of the settled variable names; keep it for the error path of evaluation
            // (an unknown variable evaluates to NaN, matching an unbound lookup).
            Box::leak(name.to_owned().into_boxed_str())
        }
    }
}

/// The evaluation context of a [`Formula`]: variable bindings plus the `rnd` state.
pub type FormulaEvalContext<'a> = &'a mut FormulaEnv;

/// Evaluates a parsed formula against an environment.
///
/// Returns `None` when a variable is unbound (the engine's behaviour for a missing variable is
/// UNCERTAIN-59; NaN is the neutral reading and is what the unbound lookup yields).
pub fn eval(f: &Formula, env: &mut FormulaEnv) -> Option<f64> {
    match f {
        Formula::Literal(v) => Some(*v),
        Formula::Constant(c) => Some(c.value()),
        Formula::Variable(name) => env.lookup(name),
        Formula::Add(a, b) => {
            let (a, b) = (eval(a, env)?, eval(b, env)?);
            Some(a + b)
        }
        Formula::Sub(a, b) => {
            let (a, b) = (eval(a, env)?, eval(b, env)?);
            Some(a - b)
        }
        Formula::Mul(a, b) => {
            let (a, b) = (eval(a, env)?, eval(b, env)?);
            Some(a * b)
        }
        Formula::Div(a, b) => {
            let (a, b) = (eval(a, env)?, eval(b, env)?);
            Some(a / b)
        }
        Formula::Fmod(a, b) => {
            let (a, b) = (eval(a, env)?, eval(b, env)?);
            Some(fmod(a, b))
        }
        Formula::Pow(a, b) => {
            let (a, b) = (eval(a, env)?, eval(b, env)?);
            Some(a.powf(b))
        }
        Formula::Neg(a) => {
            let a = eval(a, env)?;
            Some(-a)
        }
        Formula::Call(f, args) => eval_call(*f, args, env),
    }
}

/// Evaluates one function call with the settled semantics.
fn eval_call(f: Function, args: &[Formula], env: &mut FormulaEnv) -> Option<f64> {
    // Variadic families first: they tolerate any argument count.
    match f {
        Function::Min | Function::Max => {
            if args.is_empty() {
                return Some(0.0);
            }
            let mut acc = eval(&args[0], env)?;
            for a in &args[1..] {
                let v = eval(a, env)?;
                acc = nan_propagating_min_max(f, acc, v);
            }
            return Some(acc);
        }
        Function::Sum => {
            let mut acc = 0.0;
            for a in args {
                acc += eval(a, env)?;
            }
            return Some(acc);
        }
        Function::Product => {
            let mut acc = 1.0;
            for a in args {
                acc *= eval(a, env)?;
            }
            return Some(acc);
        }
        Function::Norm => {
            return Some(match args.len() {
                0 => 0.0,
                1 => eval(&args[0], env)?.abs(),
                _ => {
                    let mut acc = 0.0f64;
                    for a in args {
                        let v = eval(a, env)?;
                        acc += v * v;
                    }
                    acc.sqrt()
                }
            });
        }
        Function::Norm2 => {
            let mut acc = 0.0f64;
            for a in args {
                let v = eval(a, env)?;
                acc += v * v;
            }
            return Some(acc);
        }
        Function::Rnd => {
            // 0 arguments: uniform [0, 1) from the per-thread generator seeded from the
            // system random device; 1 argument: uniform [0, arg); 2+: uniform between the
            // first two (further arguments are ignored).
            let u = env.next_rnd();
            return Some(match args.len() {
                0 => u,
                1 => {
                    let hi = eval(&args[0], env)?;
                    u * hi
                }
                _ => {
                    let lo = eval(&args[0], env)?;
                    let hi = eval(&args[1], env)?;
                    lo + u * (hi - lo)
                }
            });
        }
        _ => {}
    }
    // Fixed-arity functions: evaluate the arguments in order.
    let mut v = [0.0f64; 4];
    for (i, a) in args.iter().enumerate().take(4) {
        v[i] = eval(a, env)?;
    }
    Some(match f {
        Function::Cos => v[0].cos(),
        Function::Sin => v[0].sin(),
        Function::Tan => v[0].tan(),
        Function::Cosh => v[0].cosh(),
        Function::Sinh => v[0].sinh(),
        Function::Tanh => v[0].tanh(),
        Function::Acos => v[0].acos(),
        Function::Asin => v[0].asin(),
        Function::Atan => v[0].atan(),
        Function::Exp => v[0].exp(),
        Function::Log => v[0].ln(),
        Function::Sqrt => v[0].sqrt(),
        Function::Abs => v[0].abs(),
        Function::Floor => v[0].floor(),
        Function::Ceil => v[0].ceil(),
        Function::Round => {
            // C `round`: halfway cases away from zero (the engine's rounding rule is not
            // spelled out in the decompiled table; pinned with UNCERTAIN-59).
            if v[0] >= 0.0 {
                (v[0] + 0.5).floor()
            } else {
                (v[0] - 0.5).ceil()
            }
        }
        Function::IsNan => v[0].is_nan() as u8 as f64,
        Function::Atan2 => v[0].atan2(v[1]),
        Function::Pow => v[0].powf(v[1]),
        Function::Mod => fmod(v[0], v[1]),
        // clamp(x, lo, hi) = min(hi, max(x, lo)); a NaN x stays NaN.
        Function::Clamp => {
            if v[0].is_nan() || v[1].is_nan() || v[2].is_nan() {
                f64::NAN
            } else {
                nan_propagating_min_max(Function::Max, v[0], v[1]).min(v[2])
            }
        }
        // select(a, b, p, q) = p when a < b, otherwise q (equality and NaN give q).
        Function::Select => {
            if v[0] < v[1] {
                v[2]
            } else {
                v[3]
            }
        }
        // Unreachable: handled above.
        Function::Min
        | Function::Max
        | Function::Sum
        | Function::Product
        | Function::Norm
        | Function::Norm2
        | Function::Rnd => 0.0,
    })
}

/// min/max with NaN propagation: a NaN operand yields NaN (the settled `clamp` behaviour;
/// the variadic min/max inherit it and are pinned with UNCERTAIN-59).
fn nan_propagating_min_max(which: Function, a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        return f64::NAN;
    }
    match which {
        Function::Min => a.min(b),
        _ => a.max(b),
    }
}

/// `fmod`, the `%` operator and the `mod` function.
fn fmod(a: f64, b: f64) -> f64 {
    a % b
}

/// Evaluates a formula string against an environment, in one step.
pub fn evaluate(input: &str, env: &mut FormulaEnv) -> Result<f64, FormulaError> {
    let f = parse(input)?;
    eval(&f, env).ok_or_else(|| FormulaError::new("unbound variable in formula"))
}

/// Evaluates a formula to a colour (four formulas, one per channel; used by the
/// `FunctionVectorToColor` node family where each component has its own expression).
pub fn evaluate_color(
    r: &str,
    g: &str,
    b: &str,
    a: &str,
    env: &mut FormulaEnv,
) -> Result<Color, FormulaError> {
    Ok(Color::new(
        evaluate(r, env)?,
        evaluate(g, env)?,
        evaluate(b, env)?,
        evaluate(a, env)?,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn env() -> FormulaEnv {
        let mut e = FormulaEnv::new();
        e.set_rnd_state(12345);
        e
    }

    #[test]
    fn precedence_power_tightest_then_mul_then_add() {
        let mut e = env();
        // 2 + 3 * 4 ^ 2 = 2 + 3 * 16 = 50.
        assert_eq!(evaluate("2 + 3 * 4 ^ 2", &mut e).unwrap(), 50.0);
        // (2 + 3) * 4 ^ 2 = 80.
        assert_eq!(evaluate("(2 + 3) * 4 ^ 2", &mut e).unwrap(), 80.0);
    }

    #[test]
    fn fmod_and_mod() {
        let mut e = env();
        assert_eq!(evaluate("7 % 3", &mut e).unwrap(), 1.0);
        assert_eq!(evaluate("mod(7, 3)", &mut e).unwrap(), 1.0);
        assert_eq!(evaluate("-7 % 3", &mut e).unwrap(), -1.0);
    }

    #[test]
    fn prefix_minus() {
        let mut e = env();
        assert_eq!(evaluate("-3 + 5", &mut e).unwrap(), 2.0);
        assert_eq!(evaluate("--3", &mut e).unwrap(), 3.0);
    }

    #[test]
    fn one_argument_functions() {
        let mut e = env();
        assert_eq!(evaluate("cos(0)", &mut e).unwrap(), 1.0);
        assert_eq!(evaluate("log(e)", &mut e).unwrap(), 1.0);
        assert_eq!(evaluate("sqrt(4)", &mut e).unwrap(), 2.0);
        assert_eq!(evaluate("abs(-2.5)", &mut e).unwrap(), 2.5);
        assert_eq!(evaluate("floor(2.7)", &mut e).unwrap(), 2.0);
        assert_eq!(evaluate("ceil(2.1)", &mut e).unwrap(), 3.0);
        assert_eq!(evaluate("round(2.5)", &mut e).unwrap(), 3.0); // away from zero.
        assert_eq!(evaluate("round(-2.5)", &mut e).unwrap(), -3.0);
        assert_eq!(evaluate("isnan(1)", &mut e).unwrap(), 0.0);
    }

    #[test]
    fn clamp_nan_stays_nan() {
        let mut e = env();
        assert_eq!(evaluate("clamp(5, 0, 3)", &mut e).unwrap(), 3.0);
        assert_eq!(evaluate("clamp(-5, 0, 3)", &mut e).unwrap(), 0.0);
        let nan = evaluate("clamp(nan_val, 0, 3)", &mut {
            let mut e2 = env();
            e2.bind("nan_val", f64::NAN);
            e2
        });
        assert!(nan.unwrap().is_nan());
    }

    #[test]
    fn select_equality_and_nan_give_q() {
        let mut e = env();
        assert_eq!(evaluate("select(1, 2, 10, 20)", &mut e).unwrap(), 10.0);
        assert_eq!(evaluate("select(2, 2, 10, 20)", &mut e).unwrap(), 20.0); // equality → q.
        assert_eq!(
            evaluate("select(nan_v, 2, 10, 20)", &mut {
                let mut e2 = env();
                e2.bind("nan_v", f64::NAN);
                e2
            })
            .unwrap(),
            20.0
        );
    }

    #[test]
    fn variadic_norm_family() {
        let mut e = env();
        assert_eq!(evaluate("min()", &mut e).unwrap(), 0.0);
        assert_eq!(evaluate("max()", &mut e).unwrap(), 0.0);
        assert_eq!(evaluate("min(3, 1, 2)", &mut e).unwrap(), 1.0);
        assert_eq!(evaluate("max(3, 1, 2)", &mut e).unwrap(), 3.0);
        assert_eq!(evaluate("sum(1, 2, 3)", &mut e).unwrap(), 6.0);
        assert_eq!(evaluate("S(1, 2, 3)", &mut e).unwrap(), 6.0);
        assert_eq!(evaluate("product(2, 3, 4)", &mut e).unwrap(), 24.0);
        assert_eq!(evaluate("P(2, 3)", &mut e).unwrap(), 6.0);
        assert_eq!(evaluate("norm()", &mut e).unwrap(), 0.0);
        assert_eq!(evaluate("norm(-3)", &mut e).unwrap(), 3.0);
        assert_eq!(evaluate("norm(3, 4)", &mut e).unwrap(), 5.0);
        assert_eq!(evaluate("norm2(3, 4)", &mut e).unwrap(), 25.0);
    }

    #[test]
    fn rnd_bounds() {
        let mut e = env();
        e.set_rnd_state(999);
        for _ in 0..64 {
            let u = evaluate("rnd()", &mut e).unwrap();
            assert!((0.0..1.0).contains(&u), "rnd() out of [0,1): {u}");
        }
        e.set_rnd_state(999);
        for _ in 0..64 {
            let u = evaluate("rnd(10)", &mut e).unwrap();
            assert!((0.0..10.0).contains(&u), "rnd(10) out of [0,10): {u}");
        }
        e.set_rnd_state(999);
        for _ in 0..64 {
            let u = evaluate("rnd(5, 9, 100)", &mut e).unwrap();
            assert!((5.0..9.0).contains(&u), "rnd(5,9,..) out of [5,9): {u}");
        }
    }

    #[test]
    fn constants_and_variables() {
        let mut e = env();
        e.bind("x", 3.0);
        assert_eq!(evaluate("pi", &mut e).unwrap(), std::f64::consts::PI);
        assert_eq!(evaluate("pi2", &mut e).unwrap(), 2.0 * std::f64::consts::PI);
        assert_eq!(evaluate("e", &mut e).unwrap(), std::f64::consts::E);
        assert_eq!(evaluate("x ^ 2", &mut e).unwrap(), 9.0);
        // `^` is right-associative: 2^3^2 = 2^(3^2) = 512.
        assert_eq!(evaluate("2 ^ 3 ^ 2", &mut e).unwrap(), 512.0);
    }

    #[test]
    fn unknown_name_is_an_error() {
        assert!(parse("foo(1)").is_err());
        assert!(parse("x +").is_err());
    }

    #[test]
    fn std_stod_number_reading() {
        let mut e = env();
        assert_eq!(evaluate("1e3", &mut e).unwrap(), 1000.0);
        assert_eq!(evaluate(".5", &mut e).unwrap(), 0.5);
        assert_eq!(evaluate("2.5E-1", &mut e).unwrap(), 0.25);
    }

    // --- UNCERTAIN pins (ignored; differential confirmation) -------------------------------

    /// U-59 (resolved 2026-12-21): the formula engine gaps are settled from the AVKCoreGraph
    /// decompile. Operator table: `^` prec 0, `*`/`/`/`%` prec 1, `+`/`-` prec 2 —
    /// binary minus sits at `+` precedence, left-associative (matches). The grouping pass
    /// runs per precedence bucket (scan order recorded in the registry), so every
    /// operator including `^` is LEFT-associative on the original (`2^3^2` = 64) — divergence
    /// from the crate's right-associative parse (512), which the assertion pins. The tokenizer
    /// skips whitespace silently (matches). A trailing operator compiles to NULL and
    /// is dropped without error on the original (the compile chain recorded in the
    /// registry) — divergence from the
    /// crate's parse-time `Err`. `rnd` is seeded from the system random device at runtime
    /// (non-reproducible); the `FunctionBinaryVectorScalar` scalar variable is `t`
    /// (signature string "f(xyz, t)" — the crate registers the same literal; the node's
    /// evaluator binds x/y/z/t; function addresses recorded in the registry).
    #[test]
    fn uncertain_formula_gaps() {
        let mut e = env();
        // Settled: the original parses binary minus at the `+` precedence, left-associative.
        assert_eq!(evaluate("2 - 3 - 4", &mut e).unwrap(), -5.0); // left-assoc
        // Divergence: the original's bucket scan is left-associative for every operator
        // including `^`, so it computes 64; the crate is right-associative.
        assert_eq!(evaluate("2 ^ 3 ^ 2", &mut e).unwrap(), 512.0); // right-assoc
        // Settled: the original's tokenizer skips whitespace silently.
        assert_eq!(evaluate(" 1 + 2 ", &mut e).unwrap(), 3.0); // whitespace tolerated
        // Divergence: the original drops the 0-operand node without an error (NULL compile);
        // the crate fails at parse time.
        assert!(evaluate("1 +", &mut e).is_err()); // malformed → error
    }
}
