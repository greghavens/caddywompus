//! The kernel's law equality, and the flattened operand lists of sums and products.
//!
//! Two laws are equal when they are the same node, or of one class and that class's own test
//! says so: constants by value at one point, an input by its index, other laws by their
//! arguments in order (a sum or product, or a commutative list law, in any order), data laws
//! by their data items.

use crate::data::{DataKind, LawData};
use crate::eval::eval1;
use crate::law::{Kind, Law, need};
use crate::problem::{LawError, Problems, Result};
use crate::registry::Class;

/// Whether a binary class is associative and commutative (sums and products).
pub(crate) fn assoc(class: Class) -> bool {
    matches!(class, Class::Plus | Class::Times)
}

/// Whether a list class compares its arguments in any order.
fn commutative_list(class: Class) -> bool {
    matches!(class, Class::Dot | Class::Max | Class::Min)
}

/// The operands of a chain of one associative class, left to right: `a + (b + c)` and
/// `(a + b) + c` both give `[a, b, c]`. A law of any other class gives no operands.
pub(crate) fn asso_list(law: &Law) -> Result<Vec<Law>> {
    let mut out = Vec::new();
    if let Kind::Binary { class, .. } = law.kind()
        && assoc(*class)
    {
        collect(law, law.id()?, &mut out)?;
    }
    Ok(out)
}

fn collect(law: &Law, id: i32, out: &mut Vec<Law>) -> Result<()> {
    let mut node = law.clone();
    loop {
        let (left, right) = match node.kind() {
            Kind::Binary {
                class, left, right, ..
            } if assoc(*class) => (need(left)?.clone(), need(right)?.clone()),
            _ => return Ok(()),
        };
        if left.id()? == id {
            collect(&left, id, out)?;
        } else {
            out.push(left);
        }
        if right.id()? != id {
            out.push(right);
            return Ok(());
        }
        node = right;
    }
}

/// Whether every law of `a` matches a distinct law of `b`.
fn same_list(p: &mut dyn Problems, a: &[Law], b: &[Law]) -> Result<bool> {
    let n = a.len();
    let mut used = vec![false; n];
    for x in a {
        let mut found = false;
        for (j, y) in b.iter().enumerate().take(n) {
            if !used[j] && law_eq(p, x, y)? {
                used[j] = true;
                found = true;
                break;
            }
        }
        if !found {
            return Ok(false);
        }
    }
    Ok(true)
}

fn opt_eq(p: &mut dyn Problems, a: &Option<Law>, b: &Option<Law>) -> Result<bool> {
    law_eq(p, need(a)?, need(b)?)
}

/// The kernel's `law ==`.
pub(crate) fn law_eq(p: &mut dyn Problems, a: &Law, b: &Law) -> Result<bool> {
    if a.same_node(b) {
        return Ok(true);
    }
    if a.id()? != b.id()? {
        return Ok(false);
    }
    match (a.kind(), b.kind()) {
        (Kind::Constant { .. }, Kind::Constant { .. }) => {
            if a.take_dim()? > 1 || b.take_dim()? > 1 {
                return Ok(false);
            }
            let x = eval1(p, a, 0.5)?;
            let y = eval1(p, b, 0.5)?;
            Ok((x - y).abs() < 1e-14)
        }
        (Kind::Identity { index: i, .. }, Kind::Identity { index: j, .. }) => Ok(i == j),
        (Kind::Unary { sub: s, .. }, Kind::Unary { sub: t, .. }) => opt_eq(p, s, t),
        (
            Kind::Binary {
                class,
                left: l1,
                right: r1,
            },
            Kind::Binary {
                left: l2,
                right: r2,
                ..
            },
        ) => {
            if opt_eq(p, l1, l2)? && opt_eq(p, r1, r2)? {
                return Ok(true);
            }
            if !assoc(*class) {
                return Ok(false);
            }
            let x = asso_list(a)?;
            let y = asso_list(b)?;
            if x.len() != y.len() {
                return Ok(false);
            }
            same_list(p, &x, &y)
        }
        (Kind::Multiple { class, subs: s }, Kind::Multiple { subs: t, .. }) => {
            let s: &[Option<Law>] = s.as_deref().unwrap_or(&[]);
            let t: &[Option<Law>] = t.as_deref().unwrap_or(&[]);
            if s.len() != t.len() {
                return Ok(false);
            }
            if commutative_list(*class) {
                let x: Vec<Law> = s.iter().map(|l| need(l).cloned()).collect::<Result<_>>()?;
                let y: Vec<Law> = t.iter().map(|l| need(l).cloned()).collect::<Result<_>>()?;
                return same_list(p, &x, &y);
            }
            for (x, y) in s.iter().zip(t) {
                if !opt_eq(p, x, y)? {
                    return Ok(false);
                }
            }
            Ok(true)
        }
        (Kind::UnaryData { data: d, .. }, Kind::UnaryData { data: e, .. }) => {
            let (d, e) = match (d, e) {
                (Some(d), Some(e)) => (d, e),
                _ => return Err(LawError::Crash("a missing data item is used")),
            };
            if d.same_item(e) {
                return Ok(true);
            }
            data_eq(p, d, e)
        }
        (Kind::MultipleData { data: d, .. }, Kind::MultipleData { data: e, .. }) => {
            if d.len() != e.len() {
                return Ok(false);
            }
            for (x, y) in d.iter().zip(e) {
                if !x.same_item(y) && !data_eq(p, x, y)? {
                    return Ok(false);
                }
            }
            Ok(true)
        }
        (Kind::Foreign, _) | (_, Kind::Foreign) => {
            Err(LawError::Crash("a data item without a law is used as one"))
        }
        _ => Err(LawError::Crash(
            "two laws of one class hold different things",
        )),
    }
}

/// The kernel's `law_data ==`, by the first item's kind.
pub(crate) fn data_eq(p: &mut dyn Problems, a: &LawData, b: &LawData) -> Result<bool> {
    let same_type = a.kind().type_id() == b.kind().type_id();
    match a.kind() {
        DataKind::Law => {
            if !same_type {
                return Ok(false);
            }
            match (a.held_law(), b.held_law()) {
                (Some(x), Some(y)) => law_eq(p, x, y),
                _ => Err(LawError::Crash("a law item without a law is compared")),
            }
        }
        DataKind::Pcurve | DataKind::Wire => Ok(same_type && a.range() == b.range()),
        DataKind::SweptEdge | DataKind::Pattern => Ok(false),
        DataKind::Curve => {
            if !same_type || a.range() != b.range() {
                return Ok(false);
            }
            Err(LawError::Unported(
                "comparing the curves of two curve items",
            ))
        }
        DataKind::Surface => {
            if !same_type {
                return Ok(false);
            }
            Err(LawError::Unported(
                "comparing the surfaces of two surface items",
            ))
        }
        DataKind::Transform => {
            if !same_type {
                return Ok(false);
            }
            Err(LawError::Unported(
                "comparing the transforms of two transform items",
            ))
        }
        DataKind::Spline => {
            if !same_type {
                return Ok(false);
            }
            Err(LawError::Unported("comparing two spline items"))
        }
    }
}
