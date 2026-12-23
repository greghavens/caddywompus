//! Simplification: the kernel's rewriting of a law into a simpler law with the same values.
//!
//! The kernel simplifies a law by rebuilding it from its simplified arguments and then running
//! lists of rules over each node until nothing changes:
//!
//! * the first list asks the node's class for its own rewrite (division becomes a product with
//!   a power, `0 + A` becomes `A`, and so on), puts the constant of a sum or product first, and
//!   folds constants together;
//! * the second list, run when a law is simplified past the first level, cancels a quotient
//!   whose numerator and denominator are multiples and merges powers of one base in a product;
//! * the third list, run last, turns products with negative constants back into negations.
//!
//! Each law keeps the simplified form it was given, with the level it was simplified to. A
//! simplified law that is defined on other inputs than the law it came from is wrapped in a
//! `DOMAIN` law that restores the original's domain.

use crate::build::{self, konst};
use crate::domain::term_domain;
use crate::eval::{eval_p, eval1, first, m_v};
use crate::interval::Interval;
use crate::law::{Kind, Law, Simplified, need};
use crate::make;
use crate::poly;
use crate::problem::{LawError, Problems, Result, truncate};
use crate::registry::Class;
use crate::same::{asso_list, assoc, law_eq};

const NO_LAW: LawError = LawError::Crash("a missing law is simplified");
const REBUILT_AS_NOTHING: LawError = LawError::Crash("a law rebuilt as nothing is simplified");
const SHORT_LIST: LawError = LawError::Crash("a law list shorter than two is chained");

/// The class ids the rules test for.
const CONSTANT: i32 = 0x17;
const IDENTITY: i32 = 0x3a;
const UNARY: i32 = 0x78;
const BINARY: i32 = 0x10;
const MULTIPLE: i32 = 0x4f;
const COS: i32 = 0x18;
const DIVISION: i32 = 0x28;
const EXPONENT: i32 = 0x33;
const MINUS: i32 = 0x4a;
const NEGATE: i32 = 0x51;
const PLUS: i32 = 0x5c;
const SIN: i32 = 0x66;
const TIMES: i32 = 0x73;
const VECTOR: i32 = 0x7a;

/// The level a caller asks for when it means the usual one (simplified as level 1).
const USUAL_LEVEL: i32 = 0x29a;

/// Below this kernel version a product whose constant is within 1e-14 of zero is zero.
const SMALL_ZERO_BEFORE: i32 = 2_220_200;

type Rule = fn(&mut dyn Problems, &Law) -> Result<Option<Law>>;

const FIRST_RULES: [Rule; 4] = [own_rules, constant_first, unary_of_constant, fold_constants];
const SECOND_RULES: [Rule; 2] = [quotient_of_multiples, merge_powers];
const THIRD_RULES: [Rule; 4] = [
    negated_quotient,
    minus_negation,
    plus_negation,
    negative_factor,
];

fn rules(mode: i32) -> &'static [Rule] {
    match mode {
        0 => &FIRST_RULES,
        1 => &SECOND_RULES,
        _ => &THIRD_RULES,
    }
}

/// The law's kept simplified form and the level it was simplified to.
fn cached(law: &Law) -> Option<(Law, i32)> {
    law.0.simplified.borrow().as_ref().map(|(s, level)| {
        let s = match s {
            Simplified::Itself => law.clone(),
            Simplified::Other(o) => o.clone(),
        };
        (s, *level)
    })
}

/// The kernel's `is_simplified`: a simplified form is kept, at `level` or past it.
fn is_simplified(law: &Law, level: i32) -> bool {
    cached(law).is_some_and(|(_, at)| at >= level)
}

/// The kernel's `reset_simplify`: keeps `to` as the law's simplified form at `level`.
fn store(law: &Law, to: &Law, level: i32) {
    let s = if to.same_node(law) {
        Simplified::Itself
    } else {
        Simplified::Other(to.clone())
    };
    *law.0.simplified.borrow_mut() = Some((s, level));
}

/// The kernel's `law::simplify`: the kept simplified form when it is simplified far enough,
/// otherwise the law simplified anew, wrapped in a `DOMAIN` law when its domain changed.
pub(crate) fn simplify(p: &mut dyn Problems, law: &Law, level: i32) -> Result<Law> {
    if let Some((s, at)) = cached(law)
        && at >= level
    {
        return Ok(s);
    }
    let level = if level == USUAL_LEVEL { 1 } else { level };
    let s = law_simplify(p, law, level)?;
    store(law, &s, level);
    let n = law.take_dim()?.max(1);
    let mut before = Interval::EMPTY;
    let mut after = Interval::EMPTY;
    let mut differ = false;
    for i in 0..n {
        let known = term_domain(p, law, i, &mut before)?;
        let known_after = term_domain(p, &s, i, &mut after)?;
        if !known {
            break;
        }
        if known != known_after || !before.same_as(&after) {
            differ = true;
        }
    }
    if differ {
        let mut subs = vec![s];
        for i in 0..n {
            term_domain(p, law, i, &mut before)?;
            subs.push(konst(before.low));
            subs.push(konst(before.high));
        }
        store(law, &build::multi(Class::Domain, subs), level);
    }
    cached(law).map(|(s, _)| s).ok_or(NO_LAW)
}

/// The kernel's `law_simplify`: simplify the arguments and run the first rules until nothing
/// changes, past the first level also the second rules, and then the third rules.
fn law_simplify(p: &mut dyn Problems, law: &Law, level: i32) -> Result<Law> {
    let mut cur = law.clone();
    loop {
        let mut changed = false;
        let next = if is_simplified(&cur, 0) {
            if !is_simplified(&cur, 1) {
                // The kernel simplifies such a law to level 1 by simplifying it again, which
                // finds the same kept form and starts over without end.
                return Err(LawError::Crash("a simplification starts over without end"));
            }
            simplify(p, &cur, 1)?
        } else {
            let mut res = rebuild(p, &cur, 0, &mut changed)?;
            for rule in &FIRST_RULES {
                if let Some(r) = rule(p, &res)? {
                    changed = true;
                    res = r;
                }
            }
            store(&cur, &res, 1);
            res
        };
        cur = next;
        if level > 1 {
            let mut c = false;
            cur = node(p, &cur, &mut c, 1)?;
            if c {
                changed = true;
            }
        }
        if !changed {
            loop {
                let mut c = false;
                cur = node(p, &cur, &mut c, 2)?;
                if !c {
                    return Ok(cur);
                }
            }
        }
    }
}

/// The law rebuilt through its class's constructor from its arguments simplified in `mode`;
/// the law itself when no argument changed.
fn rebuild(p: &mut dyn Problems, law: &Law, mode: i32, changed: &mut bool) -> Result<Law> {
    if law.isa(BINARY)? {
        let Kind::Binary { class, left, right } = law.kind() else {
            unreachable!("a binary law")
        };
        let (mut a, mut b) = (false, false);
        let l = node(p, need(left)?, &mut a, mode)?;
        let r = node(p, need(right)?, &mut b, mode)?;
        if a || b {
            *changed = true;
            return make::binary(p, *class, Some(l), Some(r))?.ok_or(REBUILT_AS_NOTHING);
        }
    } else if law.isa(UNARY)? {
        let Kind::Unary { class, sub } = law.kind() else {
            unreachable!("a unary law")
        };
        let mut a = false;
        let s = node(p, need(sub)?, &mut a, mode)?;
        if a {
            *changed = true;
            return make::unary(p, *class, Some(s))?.ok_or(REBUILT_AS_NOTHING);
        }
    } else if law.isa(MULTIPLE)? {
        let Kind::Multiple { class, subs } = law.kind() else {
            unreachable!("a multiple law")
        };
        let mut any = false;
        let mut out = Vec::new();
        for s in subs.as_deref().unwrap_or(&[]) {
            let mut a = false;
            out.push(Some(node(p, need(s)?, &mut a, mode)?));
            any |= a;
        }
        if any {
            *changed = true;
            return make::multiple(p, *class, out)?.ok_or(REBUILT_AS_NOTHING);
        }
    }
    Ok(law.clone())
}

/// One node simplified in `mode` (0, 1 or 2): its arguments first, then the mode's rules.
fn node(p: &mut dyn Problems, law: &Law, changed: &mut bool, mode: i32) -> Result<Law> {
    *changed = false;
    if is_simplified(law, mode) {
        return simplify(p, law, 1);
    }
    let mut res = rebuild(p, law, mode, changed)?;
    for rule in rules(mode) {
        if let Some(r) = rule(p, &res)? {
            *changed = true;
            res = r;
        }
    }
    store(law, &res, 1);
    Ok(res)
}

// ---- Access and construction ----

fn pair(law: &Law) -> Result<(&Law, &Law)> {
    match law.kind() {
        Kind::Binary { left, right, .. } => Ok((need(left)?, need(right)?)),
        _ => Err(LawError::Crash(
            "a law without two operands is read as a binary one",
        )),
    }
}

fn left(law: &Law) -> Result<&Law> {
    Ok(pair(law)?.0)
}

fn right(law: &Law) -> Result<&Law> {
    Ok(pair(law)?.1)
}

fn sub(law: &Law) -> Result<&Law> {
    match law.kind() {
        Kind::Unary { sub, .. } => need(sub),
        _ => Err(LawError::Crash(
            "a law without one argument is read as a unary one",
        )),
    }
}

/// A multiple law's arguments (none when it kept no list).
fn subs(law: &Law) -> Result<&[Option<Law>]> {
    match law.kind() {
        Kind::Multiple { subs, .. } => Ok(subs.as_deref().unwrap_or(&[])),
        _ => Err(LawError::Crash(
            "a law without a list is read as a multiple one",
        )),
    }
}

fn at(law: &Law, i: usize) -> Result<&Law> {
    subs(law)?
        .get(i)
        .ok_or(LawError::Crash("a law list is read past its end"))
        .and_then(need)
}

fn binary_class(law: &Law) -> Result<Class> {
    match law.kind() {
        Kind::Binary { class, .. } => Ok(*class),
        _ => Err(LawError::Crash("a law without two operands chains a list")),
    }
}

/// A plain binary node that may miss an operand.
fn bin(class: Class, left: Option<Law>, right: Option<Law>) -> Law {
    Law::new(Kind::Binary { class, left, right })
}

/// A plain vector node whose entries may be missing.
fn vector_of(subs: Vec<Option<Law>>) -> Law {
    Law::new(Kind::Multiple {
        class: Class::Vector,
        subs: Some(subs),
    })
}

/// The kernel's `make_list_law`: `items[0] op items[1]`, then that `op items[2]`, and so on,
/// through `proto`'s class constructor.
fn make_list(p: &mut dyn Problems, proto: &Law, items: Vec<Law>) -> Result<Option<Law>> {
    let class = binary_class(proto)?;
    if items.len() < 2 {
        return Err(SHORT_LIST);
    }
    let mut it = items.into_iter();
    let a = it.next();
    let b = it.next();
    let mut acc = make::binary(p, class, a, b)?;
    for next in it {
        acc = make::binary(p, class, acc, Some(next))?;
    }
    Ok(acc)
}

fn chained(p: &mut dyn Problems, proto: &Law, items: Vec<Law>) -> Result<Law> {
    make_list(p, proto, items)?.ok_or(NO_LAW)
}

// ---- Tests the rules share ----

/// The kernel's "not at least zero": below zero, or NaN.
fn below_or_nan(v: f64) -> bool {
    v < 0.0 || v.is_nan()
}

/// Whether the law takes no input and every value is exactly zero.
fn exact_zero(p: &mut dyn Problems, law: &Law) -> Result<bool> {
    if law.take_dim()? != 0 {
        return Ok(false);
    }
    let n = usize::try_from(law.return_dim()?).unwrap_or(0);
    let v = eval_p(p, law, &[], None)?;
    if v.len() < n {
        return Err(LawError::Crash("a law gives fewer values than it says"));
    }
    Ok(v[..n].iter().all(|x| *x == 0.0))
}

/// The kernel's `law_multiple`: `k` when `b` is `k` times `a` (1 for equal laws, 0 when not a
/// multiple or either takes no input and is zero).
fn law_multiple(p: &mut dyn Problems, a: &Law, b: &Law) -> Result<f64> {
    if law_eq(p, a, b)? {
        return Ok(1.0);
    }
    if exact_zero(p, a)? || exact_zero(p, b)? {
        return Ok(0.0);
    }
    let pa = poly::polynomial(p, a)?;
    let pb = poly::polynomial(p, b)?;
    poly::ratio(p, &pa, &pb)
}

/// The slope and intercept of a law the kernel reads as `m X + b`: a constant, a constant
/// times the first input, the first input over a constant, and sums, differences and
/// negations of those.
fn affine(p: &mut dyn Problems, law: &Law) -> Result<Option<(f64, f64)>> {
    if law.isa(CONSTANT)? {
        return Ok(Some((0.0, eval1(p, law, 1.0)?)));
    }
    if law.isa(TIMES)? {
        let (l, r) = pair(law)?;
        if !l.isa(CONSTANT)? || !r.isa(IDENTITY)? || r.take_dim()? != 1 {
            return Ok(None);
        }
        return Ok(Some((eval1(p, l, 1.0)?, 0.0)));
    }
    if law.isa(DIVISION)? {
        let (l, r) = pair(law)?;
        if !r.isa(CONSTANT)? || !l.isa(IDENTITY)? || l.take_dim()? != 1 {
            return Ok(None);
        }
        return Ok(Some((1.0 / eval1(p, r, 1.0)?, 0.0)));
    }
    if law.isa(PLUS)? || law.isa(MINUS)? {
        let plus = law.isa(PLUS)?;
        let (l, r) = pair(law)?;
        let Some((ml, bl)) = affine(p, l)? else {
            return Ok(None);
        };
        let Some((mr, br)) = affine(p, r)? else {
            return Ok(None);
        };
        return Ok(Some(if plus {
            (mr + ml, br + bl)
        } else {
            (ml - mr, bl - br)
        }));
    }
    if law.isa(NEGATE)? {
        let Some((m, b)) = affine(p, sub(law)?)? else {
            return Ok(None);
        };
        return Ok(Some((-m, -b)));
    }
    Ok(None)
}

/// The law with its inputs replaced by `list` (input `i` by `list[i]`), rebuilt through each
/// class's constructor; a law over data becomes the composition with the vector of `list`.
fn substitute(p: &mut dyn Problems, law: &Law, list: &[Law]) -> Result<Option<Law>> {
    if law.isa(IDENTITY)? {
        let t = law.take_dim()?;
        let i = usize::try_from(t - 1).map_err(|_| LawError::Crash("an input before the first"))?;
        return Ok(Some(
            list.get(i)
                .ok_or(LawError::Crash("an input past the list"))?
                .clone(),
        ));
    }
    if law.isa(UNARY)? {
        let Kind::Unary { class, sub } = law.kind() else {
            unreachable!("a unary law")
        };
        let s = substitute(p, need(sub)?, list)?;
        return make::unary(p, *class, s);
    }
    if law.isa(BINARY)? {
        let Kind::Binary { class, left, right } = law.kind() else {
            unreachable!("a binary law")
        };
        let l = substitute(p, need(left)?, list)?;
        let r = substitute(p, need(right)?, list)?;
        return make::binary(p, *class, l, r);
    }
    if law.isa(MULTIPLE)? {
        let Kind::Multiple { class, subs } = law.kind() else {
            unreachable!("a multiple law")
        };
        let mut out = Vec::new();
        for s in subs.as_deref().unwrap_or(&[]) {
            out.push(substitute(p, need(s)?, list)?);
        }
        return make::multiple(p, *class, out);
    }
    if law.isa(CONSTANT)? {
        return Ok(Some(law.clone()));
    }
    let t = usize::try_from(law.take_dim()?).unwrap_or(0);
    let inputs = list
        .get(..t)
        .ok_or(LawError::Crash("an input past the list"))?
        .iter()
        .cloned()
        .map(Some)
        .collect();
    Ok(Some(build::bin(
        Class::Composite,
        law.clone(),
        vector_of(inputs),
    )))
}

// ---- The first rules ----

/// The class's own rewrite, repeated until it has none.
fn own_rules(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let mut cur = law.clone();
    while let Some(next) = own_rule(p, &cur)? {
        cur = next;
    }
    Ok(if cur.same_node(law) { None } else { Some(cur) })
}

/// A sum or product with a constant second and a non-constant first, swapped.
fn constant_first(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if !law.isa(BINARY)? {
        return Ok(None);
    }
    let class = binary_class(law)?;
    if !assoc(class) {
        return Ok(None);
    }
    let (l, r) = pair(law)?;
    if r.isa(CONSTANT)? && !l.isa(CONSTANT)? {
        return make::binary(p, class, Some(r.clone()), Some(l.clone()));
    }
    Ok(None)
}

/// A one-argument law of a constant, as the constant it gives.
fn unary_of_constant(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if law.isa(UNARY)? && sub(law)?.isa(CONSTANT)? {
        return Ok(Some(konst(eval1(p, law, 1.0)?)));
    }
    Ok(None)
}

/// A binary law of two constants as the constant it gives; a sum or product with two or more
/// constant terms with those folded into one, last.
fn fold_constants(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if !law.isa(BINARY)? {
        return Ok(None);
    }
    let (l, r) = pair(law)?;
    if l.isa(CONSTANT)? && r.isa(CONSTANT)? {
        return Ok(Some(konst(eval1(p, law, 1.0)?)));
    }
    if !assoc(binary_class(law)?) {
        return Ok(None);
    }
    let list = asso_list(law)?;
    let mut constants = Vec::new();
    let mut others = Vec::new();
    for t in list {
        if t.isa(CONSTANT)? {
            constants.push(t);
        } else {
            others.push(t);
        }
    }
    if constants.len() < 2 {
        return Ok(None);
    }
    let folded = chained(p, law, constants)?;
    let v = eval1(p, &folded, 1.0)?;
    others.push(konst(v));
    if others.len() < 2 {
        return Ok(others.pop());
    }
    make_list(p, law, others)
}

// ---- The second rules ----

/// The kernel's numerator of a law: the factors of a product that are not powers to a
/// negative exponent (1 when none is), a power to a negative exponent as 1, any other law
/// itself. With one factor kept the kernel gives the product's first factor, kept or not.
fn numerator(p: &mut dyn Problems, law: &Law) -> Result<Law> {
    let mut out = law.clone();
    if law.isa(EXPONENT)? {
        let e = right(law)?;
        if e.isa(NEGATE)? || (e.isa(CONSTANT)? && eval1(p, e, 0.5)? < 0.0) {
            out = konst(1.0);
        }
    }
    if law.isa(TIMES)? {
        let list = asso_list(law)?;
        let mut kept = Vec::new();
        for f in &list {
            if !f.isa(EXPONENT)? {
                kept.push(f.clone());
                continue;
            }
            let e = right(f)?;
            if e.isa(NEGATE)? {
                continue;
            }
            if e.isa(CONSTANT)? && eval1(p, e, 1.0)? <= 0.0 {
                continue;
            }
            kept.push(f.clone());
        }
        out = match kept.len() {
            0 => konst(1.0),
            1 => list.first().ok_or(NO_LAW)?.clone(),
            _ => chained(p, law, kept)?,
        };
    }
    Ok(out)
}

/// The kernel's denominator of a law: a power to a negative exponent as the power to its
/// negation, the product of those among a product's factors, and 1 for any other law.
fn denominator(p: &mut dyn Problems, law: &Law) -> Result<Law> {
    if law.isa(EXPONENT)? {
        let (base, e) = pair(law)?;
        if e.isa(NEGATE)? {
            return Ok(build::power(base.clone(), sub(e)?.clone()));
        }
        if e.isa(CONSTANT)? {
            let v = eval1(p, e, 0.5)?;
            if below_or_nan(v) {
                return Ok(build::power(base.clone(), konst(-v)));
            }
        }
        return Ok(konst(1.0));
    }
    if !law.isa(TIMES)? {
        return Ok(konst(1.0));
    }
    let list = asso_list(law)?;
    let mut kept = Vec::new();
    for f in &list {
        if !f.isa(EXPONENT)? {
            continue;
        }
        let (base, e) = pair(f)?;
        if e.isa(NEGATE)? {
            kept.push(build::power(base.clone(), sub(e)?.clone()));
        } else if e.isa(CONSTANT)? && eval1(p, e, 1.0)? < 0.0 {
            let v = eval1(p, e, 1.0)?;
            kept.push(build::power(base.clone(), konst(-v)));
        }
    }
    Ok(match kept.len() {
        0 => konst(1.0),
        1 => kept.remove(0),
        _ => make_list(p, law, kept)?.unwrap_or_else(|| konst(1.0)),
    })
}

/// A quotient whose numerator is a multiple of its denominator, as that multiple.
fn quotient_of_multiples(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let n = numerator(p, law)?;
    let d = denominator(p, law)?;
    if n.isa(CONSTANT)? || d.isa(CONSTANT)? {
        return Ok(None);
    }
    let r = law_multiple(p, &d, &n)?;
    Ok((r != 0.0).then(|| konst(r)))
}

/// Two factors of a product that are multiples of one base, or of one base's powers, merged
/// into one power of the base, times the multiple.
fn merge_powers(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if !law.isa(TIMES)? {
        return Ok(None);
    }
    let mut list = asso_list(law)?;
    let n = list.len();
    let mut found: Option<(usize, usize, Law, Law, Law)> = None;
    let mut ratio = 0.0;
    'pairs: for i in 0..n {
        for j in i + 1..n {
            let a = list[i].clone();
            let b = list[j].clone();
            ratio = law_multiple(p, &a, &b)?;
            if ratio != 0.0 {
                if !a.isa(CONSTANT)? {
                    found = Some((i, j, a, konst(1.0), konst(1.0)));
                    break 'pairs;
                }
                continue;
            }
            if a.isa(EXPONENT)? {
                ratio = law_multiple(p, left(&a)?, &b)?;
                if ratio != 0.0 {
                    let e1 = right(&a)?.clone();
                    if !b.isa(CONSTANT)? || !e1.isa(CONSTANT)? {
                        found = Some((i, j, b, e1, konst(1.0)));
                        break 'pairs;
                    }
                    continue;
                }
            }
            if b.isa(EXPONENT)? {
                ratio = law_multiple(p, left(&b)?, &a)?;
                if ratio != 0.0 {
                    let e1 = right(&b)?.clone();
                    if !a.isa(CONSTANT)? || !e1.isa(CONSTANT)? {
                        found = Some((i, j, a, e1, konst(1.0)));
                        break 'pairs;
                    }
                    continue;
                }
            }
            if a.isa(EXPONENT)? && b.isa(EXPONENT)? {
                ratio = law_multiple(p, left(&b)?, left(&a)?)?;
                if ratio != 0.0 {
                    let base = left(&a)?.clone();
                    let e1 = right(&a)?.clone();
                    let e2 = right(&b)?.clone();
                    if !base.isa(CONSTANT)? || !e1.isa(CONSTANT)? || !e2.isa(CONSTANT)? {
                        found = Some((i, j, base, e1, e2));
                        break 'pairs;
                    }
                }
            }
        }
    }
    let Some((i, j, base, e1, e2)) = found else {
        return Ok(None);
    };
    let multiple = (ratio != 1.0).then(|| konst(ratio));
    list[i] = konst(1.0);
    list[j] = build::power(base, build::plus(e1, e2));
    let merged = make_list(p, law, list)?;
    Ok(Some(match multiple {
        None => return Ok(merged),
        Some(c) => bin(Class::Times, Some(c), merged),
    }))
}

// ---- The third rules ----

/// `(-A) / B` as `-(A / B)`.
fn negated_quotient(_p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if !law.isa(DIVISION)? {
        return Ok(None);
    }
    let (l, r) = pair(law)?;
    if !l.isa(NEGATE)? {
        return Ok(None);
    }
    Ok(Some(build::neg(build::div(sub(l)?.clone(), r.clone())?)))
}

/// `A - (-B)` as `A + B`.
fn minus_negation(_p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if !law.isa(MINUS)? {
        return Ok(None);
    }
    let (l, r) = pair(law)?;
    if !r.isa(NEGATE)? {
        return Ok(None);
    }
    Ok(Some(build::plus(l.clone(), sub(r)?.clone())))
}

/// `A + (-B)` as `A - B`.
fn plus_negation(_p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if !law.isa(PLUS)? {
        return Ok(None);
    }
    let (l, r) = pair(law)?;
    if !r.isa(NEGATE)? {
        return Ok(None);
    }
    Ok(Some(build::minus(l.clone(), sub(r)?.clone())))
}

/// `c * B` with `c` negative as `-B` (for `c` within 1e-14 of -1) or `-((-c) * B)`.
fn negative_factor(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if !law.isa(TIMES)? {
        return Ok(None);
    }
    let (l, r) = pair(law)?;
    if !l.isa(CONSTANT)? {
        return Ok(None);
    }
    let v = first(p, l, &[], None)?;
    if v >= 0.0 || v.is_nan() {
        return Ok(None);
    }
    if (v + 1.0).abs() < 1e-14 {
        return Ok(Some(build::neg(r.clone())));
    }
    Ok(Some(build::neg(build::times(konst(-v), r.clone()))))
}

// ---- The classes' own rewrites ----

/// The class's own rewrite of the law, or `None` when it has none.
fn own_rule(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    use Class as C;
    let Some(class) = law.class() else {
        if let Kind::Foreign = law.kind() {
            return Err(LawError::Crash("a data item is used as a law"));
        }
        return Ok(None);
    };
    match class {
        C::Composite => composite(p, law),
        C::Cos => cos(p, law),
        C::Cross => cross(p, law),
        C::Division => {
            let (a, b) = pair(law)?;
            Ok(Some(build::times(
                a.clone(),
                build::power(b.clone(), konst(-1.0)),
            )))
        }
        C::Domain => Ok(Some(at(law, 0)?.clone())),
        C::Dot => dot(p, law),
        C::Exponent => exponent(p, law),
        // The law the class built for itself (none when it was made over no law).
        C::Frenet | C::Norm | C::Size => Ok(law.helper().cloned()),
        C::Bend | C::TwistPath | C::Unbend => Ok(law.helper().cloned()),
        C::Minus => {
            let (a, b) = pair(law)?;
            Ok(Some(build::plus(
                a.clone(),
                build::times(konst(-1.0), b.clone()),
            )))
        }
        C::Negate => Ok(Some(build::times(konst(-1.0), sub(law)?.clone()))),
        C::Plus => plus(p, law),
        C::Sin => sin(p, law),
        C::Sqrt => Ok(Some(build::power(sub(law)?.clone(), konst(0.5)))),
        C::Term => term(p, law),
        C::Times => times(p, law),
        C::Transform => transform(law),
        C::Vector => vector(p, law),
        _ => Ok(None),
    }
}

/// `A o B`: a law of no input stays `A`; `A o X` is `A`; two laws of the form `m X + b`
/// compose into one; a vector composed with a law is the vector of its components composed.
fn composite(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let (a, b) = pair(law)?;
    if a.take_dim()? == 0 {
        return Ok(Some(a.clone()));
    }
    if b.take_dim()? == 1 && b.isa(IDENTITY)? {
        return Ok(Some(a.clone()));
    }
    if let Some((ma, ba)) = affine(p, a)?
        && let Some((mb, bb)) = affine(p, b)?
    {
        return Ok(Some(build::plus(
            konst(bb * ma + ba),
            build::times(konst(mb * ma), build::x(0)),
        )));
    }
    if !a.isa(VECTOR)? {
        return Ok(None);
    }
    let n = b.return_dim()?;
    let list = if n < 2 {
        vec![b.clone()]
    } else {
        (1..=n).map(|i| build::term(b.clone(), i)).collect()
    };
    substitute(p, a, &list)
}

/// The first negative constant factor of a product inside, made positive.
fn negative_factor_of(p: &mut dyn Problems, s: &Law) -> Result<Option<Option<Law>>> {
    if !s.isa(TIMES)? {
        return Ok(None);
    }
    let mut list = asso_list(s)?;
    for k in 0..list.len() {
        if list[k].isa(CONSTANT)? && eval1(p, &list[k], 0.0)? < 0.0 {
            let v = eval1(p, &list[k], 0.0)?;
            list[k] = konst(-v);
            return Ok(Some(make_list(p, s, list)?));
        }
    }
    Ok(None)
}

/// `cos(-c A)` as `cos(c A)`.
fn cos(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let Some(inner) = negative_factor_of(p, sub(law)?)? else {
        return Ok(None);
    };
    Ok(Some(Law::new(Kind::Unary {
        class: Class::Cos,
        sub: inner,
    })))
}

/// `sin(-c A)` as `-1 * sin(c A)`.
fn sin(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let Some(inner) = negative_factor_of(p, sub(law)?)? else {
        return Ok(None);
    };
    let s = Law::new(Kind::Unary {
        class: Class::Sin,
        sub: inner,
    });
    Ok(Some(build::times(konst(-1.0), s)))
}

/// `CROSS`: zero when either side is a zero of no input; the vector it gives when neither
/// side takes an input; the components of two vectors of three.
fn cross(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if exact_zero(p, at(law, 0)?)? || exact_zero(p, at(law, 1)?)? {
        return Ok(Some(konst(0.0)));
    }
    let (a, b) = (at(law, 0)?, at(law, 1)?);
    if a.take_dim()? == 0 && b.take_dim()? == 0 {
        let v = m_v(p, law, &[], None)?;
        return Ok(Some(build::vector(vec![
            konst(v[0]),
            konst(v[1]),
            konst(v[2]),
        ])));
    }
    if a.isa(VECTOR)? && b.isa(VECTOR)? && subs(a)?.len() == 3 && subs(b)?.len() == 3 {
        let u = subs(a)?;
        let w = subs(b)?;
        let t = |i: usize, j: usize| bin(Class::Times, u[i].clone(), w[j].clone());
        let m = |x: Law, y: Law| build::minus(x, y);
        return Ok(Some(build::vector(vec![
            m(t(1, 2), t(2, 1)),
            m(t(2, 0), t(0, 2)),
            m(t(0, 1), t(1, 0)),
        ])));
    }
    Ok(None)
}

/// `DOT`: zero when either side is a zero of no input; the sum of the products of two
/// vectors' components (a missing component counting as zero).
fn dot(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if exact_zero(p, at(law, 0)?)? || exact_zero(p, at(law, 1)?)? {
        return Ok(Some(konst(0.0)));
    }
    let (a, b) = (at(law, 0)?, at(law, 1)?);
    if !a.isa(VECTOR)? || !b.isa(VECTOR)? {
        return Ok(None);
    }
    let (u, w) = (subs(a)?, subs(b)?);
    let n = u.len().max(w.len());
    let terms = (0..n)
        .map(|k| {
            if k < u.len() && k < w.len() {
                bin(Class::Times, u[k].clone(), w[k].clone())
            } else {
                konst(0.0)
            }
        })
        .collect();
    let proto = bin(Class::Plus, None, None);
    make_list(p, &proto, terms)
}

/// `^`: `A ^ 1` is `A`; a product to a power is the product of the powers (for a negative
/// constant factor only to an integer power); `(A ^ b) ^ c` for integers is `A ^ (b c)`;
/// `A ^ 0` is 1.
fn exponent(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let (a, b) = pair(law)?;
    if b.isa(CONSTANT)? && (eval1(p, b, 1.0)? - 1.0).abs() < 1e-14 {
        return Ok(Some(a.clone()));
    }
    if a.isa(TIMES)? {
        let (l, r) = pair(a)?;
        // The kernel tests the left factor as "not at least zero" (NaN counts as negative) and
        // the right one as "below zero".
        let negative = if l.isa(CONSTANT)? && below_or_nan(eval1(p, l, 1.0)?) {
            true
        } else {
            r.isa(CONSTANT)? && eval1(p, r, 1.0)? < 0.0
        };
        let distribute = if negative {
            if b.isa(CONSTANT)? {
                let v = eval1(p, b, 1.0)?;
                let k = f64::from(truncate(v));
                k * 0.5 + k * 0.5 == v
            } else {
                false
            }
        } else {
            true
        };
        if distribute {
            return Ok(Some(build::times(
                build::power(l.clone(), b.clone()),
                build::power(r.clone(), b.clone()),
            )));
        }
    }
    if a.isa(EXPONENT)? {
        let (base, e) = pair(a)?;
        if e.isa(CONSTANT)? && b.isa(CONSTANT)? {
            let v1 = eval1(p, e, 1.5)?;
            let v2 = eval1(p, b, 1.5)?;
            if f64::from(truncate(v1)) == v1 && f64::from(truncate(v2)) == v2 {
                return Ok(Some(build::power(
                    base.clone(),
                    build::times(e.clone(), b.clone()),
                )));
            }
        }
    }
    if !b.isa(CONSTANT)? || eval1(p, b, 0.5)? != 0.0 {
        return Ok(None);
    }
    Ok(Some(konst(1.0)))
}

/// `+`: `0 + A` and `A + 0` are `A`; then terms that are multiples of one law are combined,
/// `cos^2 + sin^2` of one argument (or a common factor of both) is replaced, two vectors are
/// added by component, and a common factor of the two sides is taken out.
fn plus(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let (a, b) = pair(law)?;
    if a.isa(CONSTANT)? && eval1(p, a, 0.0)?.abs() < 1e-14 {
        return Ok(Some(b.clone()));
    }
    if b.isa(CONSTANT)? && eval1(p, b, 0.0)?.abs() < 1e-14 {
        return Ok(Some(a.clone()));
    }
    if let Some(r) = like_terms(p, law)? {
        return Ok(Some(r));
    }
    if let Some(r) = cos_sin(p, law)? {
        return Ok(Some(r));
    }
    let (a, b) = pair(law)?;
    if a.isa(VECTOR)? && b.isa(VECTOR)? {
        let (u, w) = (subs(a)?, subs(b)?);
        let n = u.len().max(w.len());
        let out = (0..n)
            .map(|k| {
                if k < u.len() {
                    if k >= w.len() {
                        u[k].clone()
                    } else {
                        Some(bin(Class::Plus, u[k].clone(), w[k].clone()))
                    }
                } else {
                    w[k].clone()
                }
            })
            .collect();
        return Ok(Some(vector_of(out)));
    }
    factor(p, law)
}

/// `c1 A + c2 A` as `(c1 + c2) A` (a bare `A` counting as `1 A`), for the first such pair of
/// terms of a sum.
fn like_terms(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let mut list = asso_list(law)?;
    let n = list.len();
    let mut found = None;
    'pairs: for i in 0..n {
        for j in i + 1..n {
            let x = list[i].clone();
            let y = list[j].clone();
            if law_eq(p, &x, &y)? {
                if !x.isa(CONSTANT)? {
                    found = Some((i, j, x, konst(1.0), konst(1.0)));
                    break 'pairs;
                }
            } else if x.isa(TIMES)? && law_eq(p, right(&x)?, &y)? {
                if !y.isa(CONSTANT)? {
                    found = Some((i, j, y, left(&x)?.clone(), konst(1.0)));
                    break 'pairs;
                }
            } else if y.isa(TIMES)? && law_eq(p, right(&y)?, &x)? {
                if !x.isa(CONSTANT)? {
                    found = Some((i, j, x, konst(1.0), left(&y)?.clone()));
                    break 'pairs;
                }
            } else if x.isa(TIMES)? && y.isa(TIMES)? && law_eq(p, right(&x)?, right(&y)?)? {
                let common = right(&x)?.clone();
                if !common.isa(CONSTANT)? {
                    found = Some((i, j, common, left(&x)?.clone(), left(&y)?.clone()));
                    break 'pairs;
                }
            }
        }
    }
    let Some((i, j, common, c1, c2)) = found else {
        return Ok(None);
    };
    list[i] = konst(0.0);
    list[j] = build::times(build::plus(c1, c2), common);
    make_list(p, law, list)
}

/// Whether `a` and `b` are `cos(u)` and `sin(u)`, in either order, of equal arguments.
fn cos_sin_pair(p: &mut dyn Problems, a: &Law, b: &Law) -> Result<bool> {
    let pair = (a.isa(COS)? && b.isa(SIN)?) || (b.isa(COS)? && a.isa(SIN)?);
    Ok(pair && law_eq(p, sub(a)?, sub(b)?)?)
}

/// `cos(u)^2 + sin(u)^2` as 1, and `F cos(u)^2 + F sin(u)^2` as `F`, for the first such pair
/// of terms of a sum.
fn cos_sin(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let mut list = asso_list(law)?;
    let n = list.len();
    let two = konst(2.0);
    let mut found = None;
    'pairs: for i in 0..n {
        for j in i + 1..n {
            let x = list[i].clone();
            let y = list[j].clone();
            if x.isa(EXPONENT)? && y.isa(EXPONENT)? {
                if law_eq(p, right(&x)?, &two)?
                    && law_eq(p, right(&y)?, &two)?
                    && cos_sin_pair(p, left(&x)?, left(&y)?)?
                {
                    found = Some((i, j, konst(1.0)));
                    break 'pairs;
                }
            } else if x.isa(TIMES)? && y.isa(TIMES)? {
                let (ca, xa) = pair(&x)?;
                let (cb, xb) = pair(&y)?;
                let e1 = law_eq(p, ca, cb)?;
                let e2 = law_eq(p, ca, xb)?;
                let e3 = law_eq(p, xa, cb)?;
                let e4 = law_eq(p, xa, xb)?;
                let pick = if e4 {
                    (xa, ca, cb)
                } else if e3 {
                    (xa, ca, xb)
                } else if e2 {
                    (ca, xa, cb)
                } else if e1 {
                    (ca, xa, xb)
                } else {
                    continue;
                };
                let (common, f, g) = (pick.0.clone(), pick.1.clone(), pick.2.clone());
                if f.isa(EXPONENT)?
                    && g.isa(EXPONENT)?
                    && law_eq(p, right(&f)?, &two)?
                    && law_eq(p, right(&g)?, &two)?
                    && cos_sin_pair(p, left(&f)?, left(&g)?)?
                {
                    found = Some((i, j, common));
                    break 'pairs;
                }
            }
        }
    }
    let Some((i, j, value)) = found else {
        return Ok(None);
    };
    list[i] = konst(0.0);
    list[j] = value;
    make_list(p, law, list)
}

/// The factors of a side of a sum: a product's factors, or the side itself.
fn factors(law: &Law) -> Result<Vec<Law>> {
    if law.isa(TIMES)? {
        asso_list(law)
    } else {
        Ok(vec![law.clone()])
    }
}

/// A factor's base and constant power (a factor that is not a power to a constant is its own
/// base, to the power 1).
fn base_power(p: &mut dyn Problems, f: &Law) -> Result<(Law, f64)> {
    if f.isa(EXPONENT)? && right(f)?.isa(CONSTANT)? {
        let (base, e) = pair(f)?;
        return Ok((base.clone(), eval1(p, e, 0.0)?));
    }
    Ok((f.clone(), 1.0))
}

/// `F^a G + F^b H` as `F^min(a,b) (F^(a-min) G + F^(b-min) H)`. The kernel compares the first
/// factor of the left side with each factor of the right side and never moves on to the left
/// side's other factors.
fn factor(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let (a, b) = pair(law)?;
    let mut fa = factors(a)?;
    let mut fb = factors(b)?;
    let mut ba = Vec::new();
    for f in &fa {
        ba.push(base_power(p, f)?);
    }
    let mut bb = Vec::new();
    for f in &fb {
        bb.push(base_power(p, f)?);
    }
    let (na, nb) = (fa.len(), fb.len());
    let mut kb = 0;
    for ka in 0..na {
        while kb < nb {
            if law_eq(p, &ba[ka].0, &bb[kb].0)? {
                let base = ba[ka].0.clone();
                let skip = if base.isa(CONSTANT)? {
                    let v = eval1(p, &base, 0.0)?;
                    v == 0.0 || v == 1.0
                } else {
                    false
                };
                if !skip {
                    let (pa, pb) = (ba[ka].1, bb[kb].1);
                    let power;
                    if pa < pb {
                        fa[ka] = konst(1.0);
                        fb[kb] = if pb - pa == 1.0 {
                            bb[kb].0.clone()
                        } else {
                            build::power(bb[kb].0.clone(), konst(pb - pa))
                        };
                        power = pa;
                    } else {
                        let d = pa - pb;
                        fb[kb] = konst(1.0);
                        power = pb;
                        fa[ka] = if d == 0.0 {
                            konst(1.0)
                        } else if d != 1.0 {
                            build::power(base.clone(), konst(d))
                        } else {
                            base.clone()
                        };
                    }
                    let common = if power != 1.0 {
                        build::power(base, konst(power))
                    } else {
                        base
                    };
                    let rest_a = if na < 2 {
                        Some(fa[ka].clone())
                    } else {
                        make_list(p, a, fa)?
                    };
                    let rest_b = if nb < 2 {
                        Some(fb[kb].clone())
                    } else {
                        make_list(p, b, fb)?
                    };
                    let sum = bin(Class::Plus, rest_a, rest_b);
                    return Ok(Some(build::times(common, sum)));
                }
            }
            kb += 1;
        }
    }
    Ok(None)
}

/// `TERM`: a vector's component; a zero constant stays itself.
fn term(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let v = at(law, 0)?;
    if v.isa(VECTOR)? {
        let i = truncate(eval1(p, at(law, 1)?, 1.0)?);
        let i = usize::try_from(i64::from(i) - 1)
            .map_err(|_| LawError::Crash("a vector is read before its first component"))?;
        return Ok(Some(at(v, i)?.clone()));
    }
    if v.isa(CONSTANT)? && eval1(p, v, 1.0)? == 0.0 {
        return Ok(Some(v.clone()));
    }
    Ok(None)
}

/// `*`: zero and one factors; factors that are one base or its powers merged into one power;
/// negations of both sides cancelled and a negation moved onto a negative constant; a scalar
/// times a vector as the vector of products.
fn times(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let (a, b) = pair(law)?;
    if a.isa(CONSTANT)? {
        let v = eval1(p, a, 0.0)?.abs();
        let small = p.version() < SMALL_ZERO_BEFORE && v <= 1e-14 && v != 1e-14;
        if v == 0.0 || small {
            return Ok(Some(konst(0.0)));
        }
    }
    if a.isa(CONSTANT)? && (eval1(p, a, 0.0)? - 1.0).abs() < 1e-14 {
        return Ok(Some(b.clone()));
    }
    if b.isa(CONSTANT)? && (eval1(p, b, 0.0)? - 1.0).abs() < 1e-14 {
        return Ok(Some(a.clone()));
    }
    if let Some(r) = like_factors(p, law)? {
        return Ok(Some(r));
    }
    if a.isa(NEGATE)? && b.isa(NEGATE)? {
        return Ok(Some(build::times(sub(a)?.clone(), sub(b)?.clone())));
    }
    if a.isa(NEGATE)? && b.isa(CONSTANT)? && below_or_nan(eval1(p, b, 0.0)?) {
        let v = eval1(p, b, 0.0)?;
        return Ok(Some(build::times(sub(a)?.clone(), konst(-v))));
    }
    if b.isa(NEGATE)? && a.isa(CONSTANT)? && eval1(p, a, 0.0)? < 0.0 {
        let v = eval1(p, a, 0.0)?;
        return Ok(Some(build::times(konst(-v), sub(b)?.clone())));
    }
    let (scalar, vec) = if a.return_dim()? == 1 && b.isa(VECTOR)? {
        (a, b)
    } else if b.return_dim()? == 1 && a.isa(VECTOR)? {
        (b, a)
    } else {
        return Ok(None);
    };
    let out = subs(vec)?
        .iter()
        .map(|c| Some(bin(Class::Times, Some(scalar.clone()), c.clone())))
        .collect();
    Ok(Some(vector_of(out)))
}

/// Two factors of a product that are one law, or one base and its power, or powers of one
/// base, merged into one power of the base.
fn like_factors(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    let mut list = asso_list(law)?;
    let n = list.len();
    let mut found = None;
    'pairs: for i in 0..n {
        for j in i + 1..n {
            let x = list[i].clone();
            let y = list[j].clone();
            if law_eq(p, &x, &y)? {
                if !x.isa(CONSTANT)? {
                    found = Some((i, j, x, konst(1.0), konst(1.0)));
                    break 'pairs;
                }
            } else if x.isa(EXPONENT)? && law_eq(p, left(&x)?, &y)? {
                let e1 = right(&x)?.clone();
                if !y.isa(CONSTANT)? || !e1.isa(CONSTANT)? {
                    found = Some((i, j, y, e1, konst(1.0)));
                    break 'pairs;
                }
            } else if y.isa(EXPONENT)? && law_eq(p, left(&y)?, &x)? {
                let e1 = right(&y)?.clone();
                if !x.isa(CONSTANT)? || !e1.isa(CONSTANT)? {
                    found = Some((i, j, x, e1, konst(1.0)));
                    break 'pairs;
                }
            } else if x.isa(EXPONENT)? && y.isa(EXPONENT)? && law_eq(p, left(&y)?, left(&x)?)? {
                let base = left(&x)?.clone();
                let e1 = right(&x)?.clone();
                let e2 = right(&y)?.clone();
                if !base.isa(CONSTANT)? || !e1.isa(CONSTANT)? || !e2.isa(CONSTANT)? {
                    found = Some((i, j, base, e1, e2));
                    break 'pairs;
                }
            }
        }
    }
    let Some((i, j, base, e1, e2)) = found else {
        return Ok(None);
    };
    list[i] = konst(1.0);
    list[j] = build::power(base, build::plus(e1, e2));
    make_list(p, law, list)
}

/// `TRANS` of a vector law: the transform's matrix, scale and translation applied as laws,
/// composed with the vector.
fn transform(law: &Law) -> Result<Option<Law>> {
    let Kind::MultipleData { data, .. } = law.kind() else {
        return Err(LawError::Crash("a TRANS without data is simplified"));
    };
    let held = data
        .first()
        .ok_or(LawError::Crash("a TRANS without its law is simplified"))?
        .held_law()
        .ok_or(LawError::Crash(
            "a TRANS law item without a law is simplified",
        ))?;
    if !held.isa(VECTOR)? {
        return Ok(None);
    }
    let item = data.get(1).ok_or(LawError::Crash(
        "a TRANS without its transform is simplified",
    ))?;
    if item.kind() != crate::data::DataKind::Transform {
        return Err(LawError::Crash(
            "a TRANS item that is not a transform is simplified",
        ));
    }
    // A transform item made without its transform reads as the identity.
    let t = item
        .transf()
        .copied()
        .unwrap_or(crate::transf::Transf::IDENTITY);
    let t = &t;
    let m = t.matrix;
    let column = |k: usize| {
        build::plus(
            build::plus(
                build::times(konst(m[k]), build::x(0)),
                build::times(konst(m[3 + k]), build::x(1)),
            ),
            build::times(konst(m[6 + k]), build::x(2)),
        )
    };
    let turned = build::vector(vec![column(0), column(1), column(2)]);
    let [tx, ty, tz] = t.translation;
    let moved = build::plus(
        build::times(konst(t.scale), turned),
        build::vector(vec![konst(tx), konst(ty), konst(tz)]),
    );
    Ok(Some(build::bin(Class::Composite, moved, held.clone())))
}

/// `VEC` of one law is that law; a vector of no input whose values are all zero is zero.
fn vector(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if subs(law)?.len() == 1 {
        return Ok(Some(at(law, 0)?.clone()));
    }
    if exact_zero(p, law)? {
        return Ok(Some(konst(0.0)));
    }
    Ok(None)
}
