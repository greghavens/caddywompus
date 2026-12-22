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

/// Rounding functions that act in the argument's unit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Rounding {
    Floor,
    Ceil,
    Round,
}

/// A comparison.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Cmp {
    Gt,
    Lt,
    Ge,
    Le,
    Eq,
    Ne,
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
    /// Division; a divisor within [`policy::ZERO_TOLERANCE`] of zero fails.
    Div,
    Mod,
    Pow,
    /// A comparison; the flag selects the tolerant form (expression version 6 and later).
    Cmp(Cmp, bool),
    /// `and`; the flag selects the tolerant zero test.
    And(bool),
    /// `or`; the flag selects the tolerant zero test.
    Or(bool),
    Not,
    F1(F1),
    /// Rounding: `to_internal(r(from_internal(x)))` with the unit's factor and offset, under
    /// the rules of an expression version.
    RoundIn(Rounding, f64, f64, u32),
    /// 1 when the value is above zero, else 0.
    Sign,
    /// `x * factor + offset`: reads a unitless value in a unit.
    Affine(f64, f64),
    /// The larger of the top two values (the first one when they are equal).
    Max,
    /// The smaller of the top two values (the first one when they are equal).
    Min,
    Random,
    JumpIfFalse(u32),
    Jump(u32),
    /// Fails the evaluation (a value of the wrong type reached an operation).
    Fail(ErrorKind),
}

/// Applies a one-argument function.
#[inline]
pub(crate) fn apply_f1(f: F1, x: f64) -> Result<f64, ErrorKind> {
    let unit_range = |x: f64| (-1.0..=1.0).contains(&x);
    Ok(match f {
        F1::Cos => x.cos(),
        F1::Acos if !unit_range(x) => return Err(ErrorKind::OutsideDomain),
        F1::Acos => x.acos(),
        F1::Cosh => x.cosh(),
        F1::Acosh if x < 1.0 => return Err(ErrorKind::OutsideDomain),
        F1::Acosh => x.acosh(),
        F1::Sin => x.sin(),
        F1::Asin if !unit_range(x) => return Err(ErrorKind::OutsideDomain),
        F1::Asin => x.asin(),
        F1::Sinh => x.sinh(),
        F1::Asinh => x.asinh(),
        F1::Tan => x.tan(),
        F1::Atan => x.atan(),
        F1::Tanh => x.tanh(),
        F1::Atanh if !unit_range(x) => return Err(ErrorKind::OutsideDomain),
        F1::Atanh => x.atanh(),
        F1::Sqrt => x.sqrt(),
        F1::Exp => x.exp(),
        F1::Ln => x.ln(),
        F1::Log => x.log10(),
        F1::Abs => x.abs(),
    })
}

/// `round` under the rules of a version: `i` is the value truncated to a 32-bit integer; one
/// step away from `i` is taken when the remainder is above one half or within the tie window
/// of one half, in the direction of the value's sign (from version 5) or of `i`'s sign.
fn round_value(x: f64, version: u32) -> f64 {
    let i = if x.abs() < 2_147_483_648.0 {
        x.trunc()
    } else {
        // A 32-bit truncation of a value out of range gives the smallest integer.
        f64::from(i32::MIN)
    };
    let d = (x - i).abs();
    if d > 0.5 || (d - 0.5).abs() < policy::round_tie_window(version) {
        let negative = if policy::round_steps_with_value_sign(version) {
            x < 0.0
        } else {
            i < 0.0
        };
        if negative { i - 1.0 } else { i + 1.0 }
    } else {
        i
    }
}

/// Applies a rounding function in the unit with the given factor and offset.
#[inline]
pub(crate) fn apply_rounding(r: Rounding, x: f64, factor: f64, offset: f64, version: u32) -> f64 {
    let v = (x - offset) / factor;
    let w = match r {
        Rounding::Floor => (v + policy::floor_ceil_tolerance(version)).floor(),
        Rounding::Ceil => (v - policy::floor_ceil_tolerance(version)).ceil(),
        Rounding::Round => round_value(v, version),
    };
    w * factor + offset
}

/// Whether a value is true as a condition: not zero (within the tolerance when `tolerant`).
#[inline]
pub(crate) fn truthy(x: f64, tolerant: bool) -> bool {
    if tolerant {
        x.abs() >= policy::ZERO_TOLERANCE
    } else {
        x != 0.0
    }
}

#[inline]
pub(crate) fn from_bool(b: bool) -> f64 {
    if b { 1.0 } else { 0.0 }
}

/// Applies a comparison.
#[inline]
pub(crate) fn compare(c: Cmp, a: f64, b: f64, tolerant: bool) -> bool {
    let near = if tolerant {
        (a - b).abs() < policy::ZERO_TOLERANCE
    } else {
        a == b
    };
    match c {
        Cmp::Eq => near,
        Cmp::Ne => !near,
        Cmp::Gt => !near && a > b,
        Cmp::Lt => !near && a < b,
        Cmp::Ge => a > b || near,
        Cmp::Le => a < b || near,
    }
}

/// Applies a binary arithmetic or logic instruction.
#[inline]
pub(crate) fn apply_binary(op: Op, a: f64, b: f64) -> Result<f64, ErrorKind> {
    Ok(match op {
        Op::Add => a + b,
        Op::Sub => a - b,
        Op::Mul => a * b,
        Op::Div if b.abs() < policy::ZERO_TOLERANCE => return Err(ErrorKind::DivisionByZero),
        Op::Div => a / b,
        Op::Mod => a % b,
        Op::Pow => a.powf(b),
        Op::Cmp(c, t) => from_bool(compare(c, a, b, t)),
        Op::And(t) => from_bool(truthy(a, t) && truthy(b, t)),
        Op::Or(t) => from_bool(truthy(a, t) || truthy(b, t)),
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
    })
}

static RANDOM_STATE: AtomicU64 = AtomicU64::new(0);
static RANDOM_SEEDED: AtomicBool = AtomicBool::new(false);

/// Seeds the generator behind `random()`. Without a seed every process draws a different
/// sequence; the seed exists for reproducible tests.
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

/// The next random value: a whole number from 0 to [`policy::RANDOM_MAX`] (SplitMix64) divided
/// by [`policy::RANDOM_MAX`], so both 0 and 1 occur.
pub(crate) fn next_random() -> f64 {
    ensure_seeded();
    let s = RANDOM_STATE
        .fetch_add(0x9E37_79B9_7F4A_7C15, Ordering::Relaxed)
        .wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = s;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    let n = z % (u64::from(policy::RANDOM_MAX) + 1);
    n as f64 / f64::from(policy::RANDOM_MAX)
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
            Op::Not => stack[sp - 1] = from_bool(!truthy(stack[sp - 1], true)),
            Op::F1(f) => stack[sp - 1] = apply_f1(f, stack[sp - 1])?,
            Op::RoundIn(r, f, o, v) => stack[sp - 1] = apply_rounding(r, stack[sp - 1], f, o, v),
            Op::Sign => stack[sp - 1] = from_bool(stack[sp - 1] > 0.0),
            Op::Affine(f, o) => stack[sp - 1] = stack[sp - 1] * f + o,
            Op::Random => {
                stack[sp] = next_random();
                sp += 1;
            }
            Op::JumpIfFalse(t) => {
                sp -= 1;
                if !truthy(stack[sp], true) {
                    pc = t as usize;
                }
                continue;
            }
            Op::Jump(t) => {
                pc = t as usize;
                continue;
            }
            Op::Fail(k) => return Err(k),
            _ => {
                sp -= 1;
                stack[sp - 1] = apply_binary(op, stack[sp - 1], stack[sp])?;
            }
        }
        // A non-finite intermediate fails the whole evaluation, so a later comparison, `max`,
        // `min` or condition cannot hide it.
        if !stack[sp - 1].is_finite() {
            return Err(ErrorKind::NonFiniteResult);
        }
    }
    Ok(stack[0])
}
