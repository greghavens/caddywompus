//! The nodes the kernel builds inside its own law work (derivatives, simplifications,
//! inverses), with only its constructors' own checks: none of the argument checks a law read
//! from text goes through.

use crate::data::LawData;
use crate::domain::term_domain;
use crate::eval::eval1;
use crate::interval::{Bound, Interval};
use crate::law::{Kind, Law};
use crate::problem::{LawError, Problems, Result, truncate};
use crate::registry::Class;

/// A constant.
pub(crate) fn konst(v: f64) -> Law {
    Law::constant(v)
}

/// Input `index` (zero-based), written `X`.
pub(crate) fn x(index: i32) -> Law {
    Law::identity(index, b'X')
}

/// A unary class over `sub`.
pub(crate) fn un(class: Class, sub: Law) -> Law {
    Law::new(Kind::Unary {
        class,
        sub: Some(sub),
    })
}

/// A binary class with no constructor check.
pub(crate) fn bin(class: Class, left: Law, right: Law) -> Law {
    Law::new(Kind::Binary {
        class,
        left: Some(left),
        right: Some(right),
    })
}

/// `left + right`.
pub(crate) fn plus(left: Law, right: Law) -> Law {
    bin(Class::Plus, left, right)
}

/// `left - right`.
pub(crate) fn minus(left: Law, right: Law) -> Law {
    bin(Class::Minus, left, right)
}

/// `left * right`.
pub(crate) fn times(left: Law, right: Law) -> Law {
    bin(Class::Times, left, right)
}

/// `left ^ right`.
pub(crate) fn power(left: Law, right: Law) -> Law {
    bin(Class::Exponent, left, right)
}

/// `left / right`: a divisor with more than one output is hard error 96027.
pub(crate) fn div(left: Law, right: Law) -> Result<Law> {
    if right.return_dim()? > 1 {
        return Err(LawError::Hard(0x1771b));
    }
    Ok(bin(Class::Division, left, right))
}

/// `-sub`.
pub(crate) fn neg(sub: Law) -> Law {
    un(Class::Negate, sub)
}

/// A multiple class over `subs`.
pub(crate) fn multi(class: Class, subs: Vec<Law>) -> Law {
    Law::new(Kind::Multiple {
        class,
        subs: Some(subs.into_iter().map(Some).collect()),
    })
}

/// A multiple data class over `data`.
pub(crate) fn multi_data(class: Class, data: Vec<LawData>) -> Law {
    Law::new(Kind::MultipleData { class, data })
}

/// `VEC(subs)`.
pub(crate) fn vector(subs: Vec<Law>) -> Law {
    multi(Class::Vector, subs)
}

/// `TERM(law, i)`, with no check.
pub(crate) fn term(law: Law, i: i32) -> Law {
    multi(Class::Term, vec![law, konst(f64::from(i))])
}

/// The kernel's checked `TERM` constructor: two arguments (hard error 96012), the second a
/// constant integer (96013).
pub(crate) fn term_checked(p: &mut dyn Problems, subs: Vec<Option<Law>>) -> Result<Law> {
    if subs.len() != 2 {
        return Err(LawError::Hard(0x1770c));
    }
    let k = subs[1]
        .as_ref()
        .ok_or(LawError::Crash("a missing law is used"))?;
    if !k.isa(0x17)? {
        return Err(LawError::Hard(0x1770d));
    }
    let a = eval1(p, k, 1.1)?;
    let b = eval1(p, k, 1.2)?;
    if f64::from(truncate(a)) != b {
        return Err(LawError::Hard(0x1770d));
    }
    Ok(Law::new(Kind::Multiple {
        class: Class::Term,
        subs: Some(subs),
    }))
}

/// The range a `D` of `f` by its first input keeps: `f`'s range, or the empty `[MAX, -MAX]`
/// when `f` has none or is unbounded.
pub(crate) fn derivative_range(p: &mut dyn Problems, f: &Law) -> Result<(f64, f64)> {
    let mut d = Interval::EMPTY;
    let ok = term_domain(p, f, 0, &mut d)?;
    if d.bound == Bound::Infinite || !ok {
        Ok((f64::MAX, -f64::MAX))
    } else {
        Ok((d.low, d.high))
    }
}

/// `D(f, X<which>, order)`: the numeric derivative law. Building it by the first input asks
/// `f` its range.
pub(crate) fn dlaw(p: &mut dyn Problems, f: Law, which: i32, order: i32) -> Result<Law> {
    let range = if which == 0 {
        Some(derivative_range(p, &f)?)
    } else {
        None
    };
    let d = multi(
        Class::Derivative,
        vec![f, x(which), konst(f64::from(order))],
    );
    if let Some((low, high)) = range {
        d.set_state(crate::law::State::Range(low, high));
    }
    Ok(d)
}
