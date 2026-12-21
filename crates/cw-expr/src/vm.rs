//! Bytecode and the stack machine that evaluates it.
//!
//! Every value on the stack is an `f64` in internal units; booleans are 1.0 and 0.0. The
//! program is produced once by the compiler and evaluated any number of times without heap
//! allocation.

use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use crate::error::ErrorKind;
use crate::policy;

/// A one-argument numeric function.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum F1 {
    Cos,
    Acos,
    Cosh,
    Acosh,
    Sin,
    Asin,
    Sinh,
    Asinh,
    Tan,
    Atan,
    Tanh,
    Atanh,
    Sqrt,
    Exp,
    Ln,
    Log,
    Abs,
}

/// Rounding-like functions that act in a display unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Rounding {
    Floor,
    Ceil,
    Round,
    Sign,
}

/// One instruction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Op {
    Const(f64),
    Var(u32),
    Neg,
    Add,
    Sub,
    Mul,
    Div,
    Mod,
    Pow,
    /// `^` whose exponent must equal the value the unit was computed with.
    PowGuard(f64),
    Gt,
    Lt,
    Ge,
    Le,
    Eq,
    Ne,
    And,
    Or,
    Not,
    F1(F1),
    /// Rounding in a display unit: `to_internal(r(from_internal(x)))` with the unit's factor
    /// and offset.
    RoundIn(Rounding, f64, f64),
    /// `x * factor + offset`: reads a dimensionless value in a unit.
    Affine(f64, f64),
    /// The larger of the top two values (the first one when they are equal or unordered).
    Max,
    /// The smaller of the top two values (the first one when they are equal or unordered).
    Min,
    Random,
    JumpIfFalse(u32),
    Jump(u32),
}

/// Applies a one-argument function.
#[inline]
pub(crate) fn apply_f1(f: F1, x: f64) -> f64 {
    match f {
        F1::Cos => x.cos(),
        F1::Acos => x.acos(),
        F1::Cosh => x.cosh(),
        F1::Acosh => x.acosh(),
        F1::Sin => x.sin(),
        F1::Asin => x.asin(),
        F1::Sinh => x.sinh(),
        F1::Asinh => x.asinh(),
        F1::Tan => x.tan(),
        F1::Atan => x.atan(),
        F1::Tanh => x.tanh(),
        F1::Atanh => x.atanh(),
        F1::Sqrt => x.sqrt(),
        F1::Exp => x.exp(),
        F1::Ln => x.ln(),
        F1::Log => {
            if policy::LOG_BASE == 10.0 {
                x.log10()
            } else {
                x.log(policy::LOG_BASE)
            }
        }
        F1::Abs => x.abs(),
    }
}

/// Applies a rounding function in the unit with the given factor and offset.
#[inline]
pub(crate) fn apply_rounding(r: Rounding, x: f64, factor: f64, offset: f64) -> f64 {
    let v = (x - offset) / factor;
    // Only a real unit conversion adds noise worth removing; the sign is taken as it is.
    let converted = factor != 1.0 || offset != 0.0;
    let s = if converted && r != Rounding::Sign {
        policy::snap_for_rounding(v)
    } else {
        v
    };
    let w = match r {
        Rounding::Floor => s.floor(),
        Rounding::Ceil => s.ceil(),
        Rounding::Round => policy::round_half(s),
        Rounding::Sign => {
            if v > 0.0 {
                1.0
            } else if v < 0.0 {
                -1.0
            } else {
                0.0
            }
        }
    };
    w * factor + offset
}

#[inline]
pub(crate) fn truthy(x: f64) -> bool {
    x != 0.0
}

#[inline]
pub(crate) fn from_bool(b: bool) -> f64 {
    if b { 1.0 } else { 0.0 }
}

/// Applies a binary arithmetic or comparison instruction.
#[inline]
pub(crate) fn apply_binary(op: Op, a: f64, b: f64) -> f64 {
    match op {
        Op::Add => a + b,
        Op::Sub => a - b,
        Op::Mul => a * b,
        Op::Div => a / b,
        Op::Mod => policy::modulo(a, b),
        Op::Pow | Op::PowGuard(_) => a.powf(b),
        Op::Gt => from_bool(a > b),
        Op::Lt => from_bool(a < b),
        Op::Ge => from_bool(a >= b),
        Op::Le => from_bool(a <= b),
        Op::Eq => from_bool(policy::values_equal(a, b)),
        Op::Ne => from_bool(!policy::values_equal(a, b)),
        Op::And => from_bool(truthy(a) && truthy(b)),
        Op::Or => from_bool(truthy(a) || truthy(b)),
        Op::Max => {
            if b > a {
                b
            } else {
                a
            }
        }
        Op::Min => {
            if b < a {
                b
            } else {
                a
            }
        }
        _ => f64::NAN,
    }
}

static RANDOM_STATE: AtomicU64 = AtomicU64::new(0);
static RANDOM_SEEDED: AtomicBool = AtomicBool::new(false);

/// Seeds the generator behind `random()`. `random` is non-deterministic in Fusion and is
/// excluded from differential tests; without a seed every process draws a different sequence,
/// and the seed exists for reproducible local tests.
pub fn set_random_seed(seed: u64) {
    RANDOM_SEEDED.store(true, Ordering::Relaxed);
    RANDOM_STATE.store(seed, Ordering::Relaxed);
}

/// Seeds the generator from the process's random hash keys and the clock, once, unless
/// [`set_random_seed`] was called.
fn ensure_seeded() {
    if RANDOM_SEEDED.load(Ordering::Relaxed) {
        return;
    }
    use std::hash::BuildHasher as _;
    let seed =
        std::collections::hash_map::RandomState::new().hash_one(std::time::SystemTime::now());
    if RANDOM_SEEDED
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Relaxed)
        .is_ok()
    {
        RANDOM_STATE.store(seed, Ordering::Relaxed);
    }
}

/// The next uniform value in `[0, 1)` (SplitMix64).
pub(crate) fn next_random() -> f64 {
    ensure_seeded();
    let s = RANDOM_STATE
        .fetch_add(0x9E37_79B9_7F4A_7C15, Ordering::Relaxed)
        .wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = s;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    (z >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
}

/// Source of variable values at evaluation time.
pub trait VariableValues {
    /// The numeric value, in internal units, of the variable with this id.
    fn number(&self, id: u32) -> f64;

    /// The text value of a text variable (`None` when the variable has none).
    fn text(&self, _id: u32) -> Option<&str> {
        None
    }
}

impl VariableValues for [f64] {
    #[inline]
    fn number(&self, id: u32) -> f64 {
        self.get(id as usize).copied().unwrap_or(f64::NAN)
    }
}

impl VariableValues for Vec<f64> {
    #[inline]
    fn number(&self, id: u32) -> f64 {
        self.as_slice().number(id)
    }
}

impl<const N: usize> VariableValues for [f64; N] {
    #[inline]
    fn number(&self, id: u32) -> f64 {
        self.as_slice().number(id)
    }
}

/// Runs a program on a caller-provided stack that holds at least the program's maximum depth.
#[inline]
pub(crate) fn run<V: VariableValues + ?Sized>(
    code: &[Op],
    vars: &V,
    stack: &mut [f64],
) -> Result<f64, ErrorKind> {
    let mut sp = 0usize;
    let mut pc = 0usize;
    while pc < code.len() {
        let op = code[pc];
        pc += 1;
        match op {
            Op::Const(c) => {
                stack[sp] = c;
                sp += 1;
            }
            Op::Var(id) => {
                stack[sp] = vars.number(id);
                sp += 1;
            }
            Op::Neg => stack[sp - 1] = -stack[sp - 1],
            Op::Not => stack[sp - 1] = from_bool(!truthy(stack[sp - 1])),
            Op::F1(f) => stack[sp - 1] = apply_f1(f, stack[sp - 1]),
            Op::RoundIn(r, f, o) => stack[sp - 1] = apply_rounding(r, stack[sp - 1], f, o),
            Op::Affine(f, o) => stack[sp - 1] = stack[sp - 1] * f + o,
            Op::PowGuard(n) => {
                sp -= 1;
                if stack[sp] != n {
                    return Err(ErrorKind::UnitsDontEval);
                }
                stack[sp - 1] = stack[sp - 1].powf(n);
            }
            Op::Random => {
                stack[sp] = next_random();
                sp += 1;
            }
            Op::JumpIfFalse(t) => {
                sp -= 1;
                if !truthy(stack[sp]) {
                    pc = t as usize;
                }
                continue;
            }
            Op::Jump(t) => {
                pc = t as usize;
                continue;
            }
            _ => {
                sp -= 1;
                stack[sp - 1] = apply_binary(op, stack[sp - 1], stack[sp]);
            }
        }
        // A non-finite intermediate fails the whole evaluation, so a later comparison, `max`,
        // `min` or condition cannot hide it.
        if policy::NON_FINITE_IS_ERROR && !stack[sp - 1].is_finite() {
            return Err(ErrorKind::NonFiniteResult);
        }
    }
    Ok(stack[0])
}
