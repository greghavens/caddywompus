//! Inverse laws: the law that undoes another, where the kernel knows one.

use crate::build::{self, konst, x};
use crate::data::LawData;
use crate::eval::eval1;
use crate::law::{Kind, Law, need};
use crate::problem::{LawError, Problems, Result};
use crate::props;
use crate::registry::Class;

/// The law's inverse, worked out once and kept; `None` when the kernel knows none.
pub fn inverse(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if let Some(inv) = law.0.inverse.borrow().as_ref() {
        return Ok(Some(inv.clone()));
    }
    let inv = sub_inverse(p, law)?;
    if let Some(i) = &inv {
        *law.0.inverse.borrow_mut() = Some(i.clone());
    }
    Ok(inv)
}

fn sub_inverse(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    use Class as C;
    match law.kind() {
        Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
        Kind::Binary {
            class: C::Composite,
            left,
            right,
        } => {
            let Some(ir) = inverse(p, need(right)?)? else {
                return Ok(None);
            };
            let Some(il) = inverse(p, need(left)?)? else {
                return Ok(None);
            };
            Ok(Some(build::bin(C::Composite, ir, il)))
        }
        Kind::Binary { class: C::Plus, .. } => plus(p, law),
        Kind::UnaryData { class, data } => match class {
            C::Curve | C::MinrotRail | C::Surface => {
                let data = data
                    .clone()
                    .ok_or(LawError::Crash("a missing data item is used"))?;
                let point = build::vector(vec![x(0), x(1), x(2)]);
                let perp = if *class == C::Surface {
                    C::Surfperp
                } else {
                    C::Curveperp
                };
                Ok(Some(build::multi_data(
                    perp,
                    vec![data, LawData::law(Some(point))],
                )))
            }
            _ => Ok(None),
        },
        Kind::Multiple { class, subs } => match class {
            C::Cyclide => {
                let subs = subs
                    .as_deref()
                    .ok_or(LawError::Crash("a missing law is used"))?;
                let k = crate::cyclide::Cyc::of(p, subs)?;
                let args = vec![
                    Some(konst(k.a)),
                    Some(konst(k.b)),
                    Some(konst(k.d)),
                    Some(konst(0.0)),
                ];
                crate::make::cyclide_ctor(p, &args, 3)?;
                Ok(Some(Law::new(Kind::Multiple {
                    class: C::CyclidePerp,
                    subs: Some(args),
                })))
            }
            C::MultipleCurve => Ok(Some(crate::multicur::inverse_of(
                p,
                subs.as_deref()
                    .ok_or(LawError::Crash("a missing law is used"))?,
            )?)),
            C::PermanentDomain => {
                let first = subs
                    .as_deref()
                    .and_then(|s| s.first())
                    .and_then(Option::as_ref)
                    .ok_or(LawError::Crash("a missing law is used"))?;
                inverse(p, first)
            }
            _ => Ok(None),
        },
        Kind::MultipleData {
            class: C::Transform,
            data,
        } => {
            // Only a TRANS of its own input point is undone: by the inverse transform.
            let held = data
                .first()
                .and_then(LawData::held_law)
                .ok_or(LawError::Crash("a TRANS without its law is undone"))?;
            if !props::is_identity(p, held)? {
                return Ok(None);
            }
            let item = data
                .get(1)
                .ok_or(LawError::Crash("a TRANS without its transform is undone"))?;
            let inv = match item.transf() {
                None => crate::transf::Transf::IDENTITY,
                Some(t) => t.inverse(p.version()).ok_or(LawError::Hard(0x2712))?,
            };
            let items = crate::make::transform_items(
                C::Transform,
                vec![LawData::law(Some(held.clone())), LawData::transform(inv)],
            );
            Ok(Some(Law::new(Kind::MultipleData {
                class: C::Transform,
                data: items,
            })))
        }
        _ => Ok(None),
    }
}

/// A sum of one input and one output that is linear and not constant: `(x - f(0)) / f'(0)`,
/// written `(1/a)*X + (-b/a)`, when the slope is not below the normal tolerance.
fn plus(p: &mut dyn Problems, law: &Law) -> Result<Option<Law>> {
    if law.return_dim()? != 1 || law.take_dim()? != 1 {
        return Ok(None);
    }
    if !props::linear(p, law)? || props::constant(p, law)? {
        return Ok(None);
    }
    let a = props::eval_derivative(p, law, 0.0, 1)?;
    let b = eval1(p, law, 0.0)?;
    if 1e-10 <= a.abs() {
        let scale = konst(1.0 / a);
        let shift = konst(-b / a);
        return Ok(Some(build::plus(build::times(scale, x(0)), shift)));
    }
    Ok(None)
}
