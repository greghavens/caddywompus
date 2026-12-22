//! The formula engine behind `StringGraphNodeProperty` (`Function*` nodes).
//!
//! **Reading.** Every byte outside `0x21..=0x7A` separates tokens (spaces, tabs, newlines,
//! `{ | } ~`, DEL and every non-ASCII byte). `(` scans forward for its matching `)`, counting
//! depth: a non-empty match is read recursively as a group, `()` is dropped, and an unmatched
//! `(` is skipped. A stray `)` is ignored (it ends the current token). `,` separates
//! arguments, and each of `^ * / % - +` is a one-character operator. Every other byte joins
//! the current token, with `A`–`Z` lowercased, so names are case-insensitive.
//!
//! **Tokens.** A token starting with a digit, or with `.` followed by a digit, is a number
//! read as the longest valid C `strtod` prefix (hexadecimal `0x…` included; an overflowing
//! literal does not compile). Since `+` and `-` are operators, `1e-3` reads as `1 − 3`. A
//! registered function or constant name is that function or constant; any other name is a
//! variable, and a variable that is not bound evaluates to 0.
//!
//! **Structure.** A function name followed by a group takes the group as its argument list;
//! the arguments are every operand the group's comma-separated pieces reduce to, operands that
//! do not compile are dropped, then the count is checked (one-argument functions need 1,
//! `atan2`/`pow`/`mod` 2, `clamp` 3, `select` 4; extra arguments are ignored). A variadic
//! function without a group takes no arguments; a variadic argument list that ends up empty
//! does not compile, and so does a fixed-arity name without a group (the constants `pi`, `pi2`
//! and `e` stand alone). In each piece a prefix `-` (first, or right after another operator)
//! takes the next operand, scanning right to left; there is no prefix `+`. Then the binary
//! levels `^`, then `* / %` (`%` is `fmod`), then `+ -` reduce left to right, **every level
//! left-associative** (`2^3^2` is 64). An operator next to another operator does not compile;
//! an operator missing an operand at the edge of a piece of three or more items does not
//! compile, while in a shorter piece it is left alone (`1 +` is 1). A group, and the whole
//! formula, compiles to its first operand (`2 3` is 2, `1,2` is 1); an empty formula, or one
//! whose first item is an operator, does not compile.
//!
//! **Functions.** One-argument `cos`, `sin`, `tan`, `cosh`, `sinh`, `tanh`, `acos`, `asin`,
//! `atan`, `exp`, `log` (natural), `sqrt`, `abs`, `floor`, `ceil`, `round`, `isnan` (1 or 0);
//! two-argument `atan2`, `pow`, `mod`; `clamp(x, lo, hi)` = min(hi, max(x, lo)) (a NaN `x`
//! stays NaN); `select(a, b, p, q)` = p when a < b, otherwise q; variadic `min`, `max`
//! (no arguments give 0), `sum`, `product`, `norm` (none: 0; one: absolute value; several:
//! square root of the sum of squares), `norm2` (sum of squares) and `rnd`. Constants `pi`,
//! `pi2` (2π) and `e`.
//!
//! **`rnd`.** Each thread has three Mersenne Twister (mt19937) generators, one per form; a
//! uniform value is `((g2 << 21) + (g1 >> 11))·2⁻⁵³` from two consecutive 32-bit draws.
//! `rnd()` uses a generator seeded from system randomness, so it differs between runs.
//! `rnd(x)` uses a generator seeded with 5489 on first use in the thread and returns
//! `lo + (hi − lo)·u` with `lo = min(0, x)`, `hi = max(0, x)`. `rnd(a, b, …)` uses a third
//! generator seeded with 5489 and returns `lo + (hi − lo)·u` with `lo = min(a, b)`,
//! `hi = max(a, b)` (further arguments are ignored).
//!
//! A compiled formula evaluates with plain IEEE arithmetic and never fails: NaN and the
//! infinities pass through. The `Function*` nodes bind `x`; `x`, `y`; `x`, `y`, `z`; or `x`,
//! `y`, `z`, `t` (`FunctionBinaryVectorScalar`).

use crate::types::Color;

/// A parsed formula: a small expression tree over the settled operator table.
#[derive(Clone, Debug, PartialEq)]
pub enum Formula {
    /// A numeric literal.
    Literal(f64),
    /// A variable, by its lowercased name; an unbound variable evaluates to 0.
    Variable(String),
    /// A constant (`pi`, `pi2`, `e`).
    Constant(ConstantName),
    /// `a ^ b` (power, tightest binary operator, left-associative).
    Pow(Box<Formula>, Box<Formula>),
    /// `a * b`.
    Mul(Box<Formula>, Box<Formula>),
    /// `a / b`.
    Div(Box<Formula>, Box<Formula>),
    /// `a % b` (`fmod`).
    Fmod(Box<Formula>, Box<Formula>),
    /// `a + b` (loosest binary operator).
    Add(Box<Formula>, Box<Formula>),
    /// `a - b` (binary minus, at the `+` level, left-associative).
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
    /// Variadic sum.
    Sum,
    /// Variadic product.
    Product,
    /// Variadic norm: 0 → 0, one → absolute value, several → sqrt of the sum of squares.
    Norm,
    /// Sum of squares.
    Norm2,
    /// Random value (see the module documentation).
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
            "sum" => Self::Sum,
            "product" => Self::Product,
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
}

impl FormulaEnv {
    /// An empty environment.
    pub fn new() -> Self {
        Self::default()
    }

    /// Binds a (lowercase) variable name to a value.
    pub fn bind(&mut self, name: &'static str, value: f64) -> &mut Self {
        self.variables.push((name, value));
        self
    }

    /// The bound value of `name`, or 0 when it is not bound.
    fn lookup(&self, name: &str) -> f64 {
        self.variables
            .iter()
            .rev()
            .find(|(n, _)| *n == name)
            .map_or(0.0, |(_, v)| *v)
    }
}

// ---------------------------------------------------------------- rnd ----------------

/// The 32-bit Mersenne Twister (mt19937) generator.
#[derive(Clone)]
struct Mt19937 {
    state: [u32; 624],
    index: usize,
}

impl Mt19937 {
    fn new(seed: u32) -> Self {
        let mut state = [0u32; 624];
        state[0] = seed;
        for i in 1..624 {
            let prev = state[i - 1];
            state[i] = 1_812_433_253u32
                .wrapping_mul(prev ^ (prev >> 30))
                .wrapping_add(i as u32);
        }
        Self { state, index: 624 }
    }

    fn twist(&mut self) {
        for i in 0..624 {
            let y = (self.state[i] & 0x8000_0000) | (self.state[(i + 1) % 624] & 0x7fff_ffff);
            let mut next = self.state[(i + 397) % 624] ^ (y >> 1);
            if y & 1 != 0 {
                next ^= 0x9908_b0df;
            }
            self.state[i] = next;
        }
        self.index = 0;
    }

    fn next_u32(&mut self) -> u32 {
        if self.index >= 624 {
            self.twist();
        }
        let mut y = self.state[self.index];
        self.index += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }

    /// A uniform value in `[0, 1)` from two consecutive draws.
    fn uniform(&mut self) -> f64 {
        let g1 = u64::from(self.next_u32());
        let g2 = u64::from(self.next_u32());
        (((g2 << 21) + (g1 >> 11)) as f64) * (1.0 / 9_007_199_254_740_992.0)
    }
}

/// A 32-bit seed from system randomness (the per-process random hasher keys).
fn system_random_seed() -> u32 {
    use std::hash::{BuildHasher, Hasher};
    let mut h = std::collections::hash_map::RandomState::new().build_hasher();
    h.write_u64(
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos() as u64),
    );
    h.finish() as u32
}

/// Which of the three per-thread `rnd` generators a call draws from.
#[derive(Clone, Copy)]
enum RndForm {
    NoArgument,
    OneArgument,
    TwoArguments,
}

thread_local! {
    static RND: std::cell::RefCell<[Option<Mt19937>; 3]> =
        const { std::cell::RefCell::new([None, None, None]) };
}

/// Draws the next uniform value from this thread's generator for `form`, seeding it on
/// first use.
fn rnd_uniform(form: RndForm) -> f64 {
    RND.with(|cell| {
        let mut gens = cell.borrow_mut();
        let slot = &mut gens[form as usize];
        let g = slot.get_or_insert_with(|| {
            Mt19937::new(match form {
                RndForm::NoArgument => system_random_seed(),
                RndForm::OneArgument | RndForm::TwoArguments => 5489,
            })
        });
        g.uniform()
    })
}

/// `std::min` / `std::max` ordering: `min(a, b)` is `b` only when `b < a`.
fn std_min(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

fn std_max(a: f64, b: f64) -> f64 {
    if a < b { b } else { a }
}

/// A parse error of the formula engine.
///
/// The message texts are the crate's own.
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

/// Compiles a formula expression (see the module documentation for the grammar).
///
/// # Errors
/// [`FormulaError`] when the formula does not compile.
pub fn parse(input: &str) -> Result<Formula, FormulaError> {
    let raw = read(input.as_bytes());
    compile_first(&raw).ok_or_else(|| FormulaError::new("the formula does not compile"))
}

/// Whether `input` compiles.
#[must_use]
pub fn compiles(input: &str) -> bool {
    parse(input).is_ok()
}

/// One item of the read formula.
#[derive(Clone, Debug)]
enum Raw {
    /// A name or number token (lowercased).
    Token(String),
    /// One of `^ * / % - +`.
    Op(u8),
    /// `,`.
    Comma,
    /// The content of a matched, non-empty parenthesis pair.
    Group(Vec<Raw>),
}

fn is_operator(b: u8) -> bool {
    matches!(b, b'^' | b'*' | b'/' | b'%' | b'-' | b'+')
}

/// Reads the bytes into items.
fn read(bytes: &[u8]) -> Vec<Raw> {
    let mut out = Vec::new();
    let mut token = Vec::new();
    let flush = |token: &mut Vec<u8>, out: &mut Vec<Raw>| {
        if !token.is_empty() {
            out.push(Raw::Token(String::from_utf8_lossy(token).into_owned()));
            token.clear();
        }
    };
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if !(0x21..=0x7a).contains(&b) {
            flush(&mut token, &mut out);
            i += 1;
        } else if b == b'(' {
            flush(&mut token, &mut out);
            let mut depth = 0usize;
            let mut close = None;
            for (k, &c) in bytes.iter().enumerate().skip(i) {
                if c == b'(' {
                    depth += 1;
                } else if c == b')' {
                    depth -= 1;
                    if depth == 0 {
                        close = Some(k);
                        break;
                    }
                }
            }
            match close {
                Some(j) => {
                    if j > i + 1 {
                        out.push(Raw::Group(read(&bytes[i + 1..j])));
                    }
                    i = j + 1;
                }
                None => i += 1,
            }
        } else if b == b')' {
            flush(&mut token, &mut out);
            i += 1;
        } else if b == b',' {
            flush(&mut token, &mut out);
            out.push(Raw::Comma);
            i += 1;
        } else if is_operator(b) {
            flush(&mut token, &mut out);
            out.push(Raw::Op(b));
            i += 1;
        } else {
            token.push(b.to_ascii_lowercase());
            i += 1;
        }
    }
    flush(&mut token, &mut out);
    out
}

/// A piece item during reduction: an operand (`None` when it does not compile) or an
/// operator.
enum Node {
    Operand(Option<Formula>),
    Op(u8),
}

impl Node {
    fn is_op(&self) -> bool {
        matches!(self, Self::Op(_))
    }
}

/// Splits items at commas, dropping empty pieces.
fn pieces(items: &[Raw]) -> Vec<&[Raw]> {
    items
        .split(|r| matches!(r, Raw::Comma))
        .filter(|p| !p.is_empty())
        .collect()
}

/// Compiles a group (or the whole formula) to its first operand.
fn compile_first(items: &[Raw]) -> Option<Formula> {
    let first = *pieces(items).first()?;
    let nodes = reduce(convert(first))?;
    match nodes.into_iter().next()? {
        Node::Operand(f) => f,
        Node::Op(_) => None,
    }
}

/// Compiles a function's argument list: every operand of every piece, dropping operands
/// (and pieces) that do not compile.
fn compile_args(items: &[Raw]) -> Vec<Formula> {
    let mut args = Vec::new();
    for piece in pieces(items) {
        if let Some(nodes) = reduce(convert(piece)) {
            for n in nodes {
                if let Node::Operand(Some(f)) = n {
                    args.push(f);
                }
            }
        }
    }
    args
}

/// Turns a piece's items into nodes, binding function names to a following group.
fn convert(items: &[Raw]) -> Vec<Node> {
    let mut nodes = Vec::new();
    let mut i = 0;
    while i < items.len() {
        match &items[i] {
            Raw::Op(c) => nodes.push(Node::Op(*c)),
            Raw::Comma => {}
            Raw::Group(g) => nodes.push(Node::Operand(compile_first(g))),
            Raw::Token(t) => {
                let first = t.as_bytes()[0];
                let is_number = first.is_ascii_digit()
                    || (first == b'.' && t.as_bytes().get(1).is_some_and(u8::is_ascii_digit));
                let operand = if is_number {
                    strtod_prefix(t).map(Formula::Literal)
                } else if let Some(c) = match t.as_str() {
                    "pi" => Some(ConstantName::Pi),
                    "pi2" => Some(ConstantName::Pi2),
                    "e" => Some(ConstantName::E),
                    _ => None,
                } {
                    Some(Formula::Constant(c))
                } else if let Some(f) = Function::from_name(t) {
                    if let Some(Raw::Group(g)) = items.get(i + 1) {
                        i += 1;
                        let args = compile_args(g);
                        let enough = match f.arity() {
                            Some(want) => args.len() >= want,
                            None => !args.is_empty(),
                        };
                        enough.then_some(Formula::Call(f, args))
                    } else if f.arity().is_none() {
                        Some(Formula::Call(f, Vec::new()))
                    } else {
                        None
                    }
                } else {
                    Some(Formula::Variable(t.clone()))
                };
                nodes.push(Node::Operand(operand));
            }
        }
        i += 1;
    }
    nodes
}

fn level_of(op: u8) -> usize {
    match op {
        b'^' => 0,
        b'*' | b'/' | b'%' => 1,
        _ => 2,
    }
}

fn combine(op: u8, a: Formula, b: Formula) -> Formula {
    let (a, b) = (Box::new(a), Box::new(b));
    match op {
        b'^' => Formula::Pow(a, b),
        b'*' => Formula::Mul(a, b),
        b'/' => Formula::Div(a, b),
        b'%' => Formula::Fmod(a, b),
        b'+' => Formula::Add(a, b),
        _ => Formula::Sub(a, b),
    }
}

/// Applies prefix minus and the three binary levels; `None` when the piece does not
/// compile.
fn reduce(mut v: Vec<Node>) -> Option<Vec<Node>> {
    // Prefix minus, right to left.
    let mut i = v.len();
    while i > 0 {
        i -= 1;
        let prefix = matches!(v[i], Node::Op(b'-')) && (i == 0 || v[i - 1].is_op());
        if prefix && i + 1 < v.len() && !v[i + 1].is_op() {
            let Node::Operand(inner) = v.remove(i + 1) else {
                unreachable!()
            };
            v[i] = Node::Operand(inner.map(|f| Formula::Neg(Box::new(f))));
        }
    }
    let initial = v.len();
    for level in 0..3 {
        let mut i = 0;
        while i < v.len() {
            let Node::Op(op) = v[i] else {
                i += 1;
                continue;
            };
            if level_of(op) != level {
                i += 1;
                continue;
            }
            let left = i.checked_sub(1).map(|k| v[k].is_op());
            let right = v.get(i + 1).map(Node::is_op);
            match (left, right) {
                (Some(false), Some(false)) => {
                    let Node::Operand(b) = v.remove(i + 1) else {
                        unreachable!()
                    };
                    v.remove(i);
                    let Node::Operand(a) = std::mem::replace(&mut v[i - 1], Node::Op(0)) else {
                        unreachable!()
                    };
                    v[i - 1] = Node::Operand(a.zip(b).map(|(a, b)| combine(op, a, b)));
                }
                (Some(true), _) | (_, Some(true)) => return None,
                _ => {
                    if initial >= 3 {
                        return None;
                    }
                    i += 1;
                }
            }
        }
    }
    Some(v)
}

/// The value of the longest valid C `strtod` prefix of an unsigned token; `None` on
/// overflow.
fn strtod_prefix(t: &str) -> Option<f64> {
    let b = t.as_bytes();
    let hex = b.len() > 2
        && b[0] == b'0'
        && b[1] == b'x'
        && (b[2].is_ascii_hexdigit()
            || (b[2] == b'.' && b.get(3).is_some_and(u8::is_ascii_hexdigit)));
    let v = if hex {
        let mut i = 2;
        let mut v = 0.0f64;
        while i < b.len() && b[i].is_ascii_hexdigit() {
            v = v * 16.0 + f64::from((b[i] as char).to_digit(16).unwrap_or(0));
            i += 1;
        }
        if i < b.len() && b[i] == b'.' {
            i += 1;
            let mut scale = 1.0 / 16.0;
            while i < b.len() && b[i].is_ascii_hexdigit() {
                v += f64::from((b[i] as char).to_digit(16).unwrap_or(0)) * scale;
                scale /= 16.0;
                i += 1;
            }
        }
        if i + 1 < b.len() && b[i] == b'p' && b[i + 1].is_ascii_digit() {
            i += 1;
            let mut e = 0i32;
            while i < b.len() && b[i].is_ascii_digit() {
                e = e.saturating_mul(10).saturating_add(i32::from(b[i] - b'0'));
                i += 1;
            }
            v *= 2f64.powi(e);
        }
        v
    } else {
        let mut i = 0;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        if i < b.len() && b[i] == b'.' {
            i += 1;
            while i < b.len() && b[i].is_ascii_digit() {
                i += 1;
            }
        }
        if i + 1 < b.len() && b[i] == b'e' && b[i + 1].is_ascii_digit() {
            i += 1;
            while i < b.len() && b[i].is_ascii_digit() {
                i += 1;
            }
        }
        t[..i].parse::<f64>().ok()?
    };
    v.is_finite().then_some(v)
}

/// Evaluates a compiled formula against an environment. Evaluation never fails.
pub fn eval(f: &Formula, env: &FormulaEnv) -> f64 {
    match f {
        Formula::Literal(v) => *v,
        Formula::Constant(c) => c.value(),
        Formula::Variable(name) => env.lookup(name),
        Formula::Add(a, b) => eval(a, env) + eval(b, env),
        Formula::Sub(a, b) => eval(a, env) - eval(b, env),
        Formula::Mul(a, b) => eval(a, env) * eval(b, env),
        Formula::Div(a, b) => eval(a, env) / eval(b, env),
        Formula::Fmod(a, b) => fmod(eval(a, env), eval(b, env)),
        Formula::Pow(a, b) => eval(a, env).powf(eval(b, env)),
        Formula::Neg(a) => -eval(a, env),
        Formula::Call(f, args) => eval_call(*f, args, env),
    }
}

/// Evaluates one function call; the argument list holds at least the function's arity.
fn eval_call(f: Function, args: &[Formula], env: &FormulaEnv) -> f64 {
    match f {
        Function::Min | Function::Max => {
            let mut values = args.iter().map(|a| eval(a, env));
            let Some(mut acc) = values.next() else {
                return 0.0;
            };
            for v in values {
                acc = nan_propagating_min_max(f, acc, v);
            }
            return acc;
        }
        Function::Sum => return args.iter().map(|a| eval(a, env)).sum(),
        Function::Product => return args.iter().map(|a| eval(a, env)).product(),
        Function::Norm => {
            return match args.len() {
                0 => 0.0,
                1 => eval(&args[0], env).abs(),
                _ => args
                    .iter()
                    .map(|a| {
                        let v = eval(a, env);
                        v * v
                    })
                    .sum::<f64>()
                    .sqrt(),
            };
        }
        Function::Norm2 => {
            return args
                .iter()
                .map(|a| {
                    let v = eval(a, env);
                    v * v
                })
                .sum();
        }
        Function::Rnd => {
            return match args.len() {
                0 => rnd_uniform(RndForm::NoArgument),
                1 => {
                    let x = eval(&args[0], env);
                    let (lo, hi) = (std_min(0.0, x), std_max(0.0, x));
                    lo + (hi - lo) * rnd_uniform(RndForm::OneArgument)
                }
                _ => {
                    let a = eval(&args[0], env);
                    let b = eval(&args[1], env);
                    let (lo, hi) = (std_min(a, b), std_max(a, b));
                    lo + (hi - lo) * rnd_uniform(RndForm::TwoArguments)
                }
            };
        }
        _ => {}
    }
    let mut v = [0.0f64; 4];
    for (i, a) in args.iter().enumerate().take(4) {
        v[i] = eval(a, env);
    }
    match f {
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
            // Halfway cases round away from zero.
            if v[0] >= 0.0 {
                (v[0] + 0.5).floor()
            } else {
                (v[0] - 0.5).ceil()
            }
        }
        Function::IsNan => f64::from(u8::from(v[0].is_nan())),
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
        // Handled above.
        Function::Min
        | Function::Max
        | Function::Sum
        | Function::Product
        | Function::Norm
        | Function::Norm2
        | Function::Rnd => 0.0,
    }
}

/// min/max with NaN propagation: a NaN operand yields NaN, as in `clamp`.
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

/// Compiles and evaluates a formula string against an environment, in one step.
///
/// # Errors
/// [`FormulaError`] when the formula does not compile.
pub fn evaluate(input: &str, env: &FormulaEnv) -> Result<f64, FormulaError> {
    Ok(eval(&parse(input)?, env))
}

/// Evaluates four formulas (one per channel) to a colour, as the `FunctionVectorToColor`
/// node does.
///
/// # Errors
/// [`FormulaError`] when any of the formulas does not compile.
pub fn evaluate_color(
    r: &str,
    g: &str,
    b: &str,
    a: &str,
    env: &FormulaEnv,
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
        e.bind("x", 3.0);
        e
    }

    fn ev(s: &str) -> f64 {
        evaluate(s, &env()).unwrap_or_else(|_| panic!("{s:?} must compile"))
    }

    #[test]
    fn precedence_power_tightest_then_mul_then_add() {
        assert_eq!(ev("2 + 3 * 4 ^ 2"), 50.0);
        assert_eq!(ev("(2 + 3) * 4 ^ 2"), 80.0);
    }

    #[test]
    fn every_level_is_left_associative() {
        let table: [(&str, f64); 7] = [
            ("2^3^2", 64.0),
            ("-2^2", 4.0),
            ("2^-1", 0.5),
            ("2*-3^2", 18.0),
            ("2-3-4", -5.0),
            ("8/2/2", 2.0),
            ("-2-3", -5.0),
        ];
        for (s, want) in table {
            assert_eq!(ev(s), want, "{s}");
        }
    }

    #[test]
    fn fmod_and_mod() {
        assert_eq!(ev("7 % 3"), 1.0);
        assert_eq!(ev("mod(7, 3)"), 1.0);
        assert_eq!(ev("-7 % 3"), -1.0);
    }

    #[test]
    fn prefix_minus() {
        assert_eq!(ev("-3 + 5"), 2.0);
        assert_eq!(ev("--3"), 3.0);
        assert_eq!(ev("x--1"), 4.0);
        assert_eq!(ev("-x"), -3.0);
    }

    #[test]
    fn lenient_reading() {
        let table: [(&str, f64); 10] = [
            ("1 +", 1.0),
            ("1 -", 1.0),
            ("(1+2", 3.0),
            ("2*(3+4", 10.0),
            ("1+2)*3", 7.0),
            ("1{+}2", 3.0),
            ("2 3", 2.0),
            ("1,2", 1.0),
            (" 1 + 2 ", 3.0),
            ("x)", 3.0),
        ];
        for (s, want) in table {
            assert_eq!(ev(s), want, "{s}");
        }
    }

    #[test]
    fn number_tokens_read_as_strtod_prefixes() {
        let table: [(&str, f64); 10] = [
            ("1e3", 1000.0),
            ("1E3", 1000.0),
            ("1e-3", -2.0),
            ("2.5E-1", 1.5),
            ("1e+2", 3.0),
            (".5", 0.5),
            ("5.", 5.0),
            ("0x10", 16.0),
            ("1.5.2", 1.5),
            ("2x", 2.0),
        ];
        for (s, want) in table {
            assert_eq!(ev(s), want, "{s}");
        }
        assert!(parse("1e400").is_err());
    }

    #[test]
    fn names_are_case_insensitive_and_unknown_names_are_zero() {
        assert_eq!(ev("SIN(0)"), 0.0);
        assert_eq!(ev("PI"), std::f64::consts::PI);
        assert_eq!(ev("E"), std::f64::consts::E);
        assert_eq!(ev("X"), 3.0);
        // There are no `S`/`P` aliases: `S(1,2)` reads the unbound variable `s`.
        assert_eq!(ev("S(1,2)"), 0.0);
        assert_eq!(ev("sum(1,2)"), 3.0);
        assert_eq!(ev("product(2,3)"), 6.0);
        assert_eq!(ev("foo"), 0.0);
        assert_eq!(ev("inf"), 0.0);
        assert_eq!(ev("nan"), 0.0);
        assert_eq!(ev("y"), 0.0);
        assert_eq!(ev("sign(x)"), 0.0);
        assert_eq!(ev("foo(2)+1"), 0.0);
        assert_eq!(ev("1+foo(2)"), 1.0);
    }

    #[test]
    fn argument_lists_drop_failures_and_ignore_extras() {
        assert_eq!(ev("sqrt(4,9)"), 2.0);
        assert_eq!(ev("pow(2,3,4)"), 8.0);
        assert_eq!(ev("pow(2 3)"), 8.0);
        assert_eq!(ev("pow(2, sin, 3)"), 8.0);
        assert_eq!(ev("min()"), 0.0);
        assert_eq!(ev("sin(x,1)"), 3f64.sin());
        assert_eq!(ev("1/0"), f64::INFINITY);
    }

    #[test]
    fn formulas_that_do_not_compile() {
        for s in [
            "atan2(1)",
            "pow(2)",
            "clamp(5,0)",
            "select(1,2,3)",
            "sin()",
            "sin",
            "sin x",
            "sin(x",
            "+5",
            "2*+3",
            "-",
            "+",
            "()",
            "",
            "  ",
            "1e400",
            "1+2+",
            "*2+3",
            "min(sin)",
        ] {
            assert!(parse(s).is_err(), "{s:?} must not compile");
            assert!(!compiles(s));
        }
    }

    #[test]
    fn one_argument_functions() {
        assert_eq!(ev("cos(0)"), 1.0);
        assert_eq!(ev("log(e)"), 1.0);
        assert_eq!(ev("sqrt(4)"), 2.0);
        assert_eq!(ev("abs(-2.5)"), 2.5);
        assert_eq!(ev("floor(2.7)"), 2.0);
        assert_eq!(ev("ceil(2.1)"), 3.0);
        assert_eq!(ev("round(2.5)"), 3.0);
        assert_eq!(ev("round(-2.5)"), -3.0);
        assert_eq!(ev("isnan(1)"), 0.0);
    }

    #[test]
    fn clamp_nan_stays_nan() {
        assert_eq!(ev("clamp(5, 0, 3)"), 3.0);
        assert_eq!(ev("clamp(-5, 0, 3)"), 0.0);
        let mut e = env();
        e.bind("nan_val", f64::NAN);
        assert!(evaluate("clamp(nan_val, 0, 3)", &e).unwrap().is_nan());
    }

    #[test]
    fn select_equality_and_nan_give_q() {
        assert_eq!(ev("select(1, 2, 10, 20)"), 10.0);
        assert_eq!(ev("select(2, 2, 10, 20)"), 20.0);
        let mut e = env();
        e.bind("nan_v", f64::NAN);
        assert_eq!(evaluate("select(nan_v, 2, 10, 20)", &e).unwrap(), 20.0);
    }

    #[test]
    fn variadic_norm_family() {
        assert_eq!(ev("max()"), 0.0);
        assert_eq!(ev("min(3, 1, 2)"), 1.0);
        assert_eq!(ev("max(3, 1, 2)"), 3.0);
        assert_eq!(ev("sum(1, 2, 3)"), 6.0);
        assert_eq!(ev("product(2, 3, 4)"), 24.0);
        assert_eq!(ev("norm()"), 0.0);
        assert_eq!(ev("norm(-3)"), 3.0);
        assert_eq!(ev("norm(3, 4)"), 5.0);
        assert_eq!(ev("norm2(3, 4)"), 25.0);
    }

    #[test]
    fn mersenne_twister_reference_stream() {
        let mut g = Mt19937::new(5489);
        let first: Vec<u32> = (0..4).map(|_| g.next_u32()).collect();
        assert_eq!(
            first,
            [3_499_211_612, 581_869_302, 3_890_346_734, 3_586_334_585]
        );
    }

    #[test]
    fn rnd_forms_on_a_fresh_thread() {
        std::thread::spawn(|| {
            let e = env();
            assert_eq!(evaluate("rnd(10)", &e).unwrap(), 1.3547700429678045);
            assert_eq!(evaluate("rnd(10)", &e).unwrap(), 8.350085899945794);
            assert_eq!(evaluate("rnd(10)", &e).unwrap(), 9.688677711242313);
            assert_eq!(evaluate("rnd(2,5)", &e).unwrap(), 2.4064310128903412);
            let u = evaluate("rnd()", &e).unwrap();
            assert!((0.0..1.0).contains(&u), "{u}");
        })
        .join()
        .unwrap();
        std::thread::spawn(|| {
            let e = env();
            assert_eq!(evaluate("rnd(5,2,100)", &e).unwrap(), 2.4064310128903412);
            assert_eq!(evaluate("rnd(-10)", &e).unwrap(), -8.645229957032196);
        })
        .join()
        .unwrap();
    }

    #[test]
    fn constants_and_variables() {
        assert_eq!(ev("pi"), std::f64::consts::PI);
        assert_eq!(ev("pi2"), 2.0 * std::f64::consts::PI);
        assert_eq!(ev("e"), std::f64::consts::E);
        assert_eq!(ev("x ^ 2"), 9.0);
    }
}
