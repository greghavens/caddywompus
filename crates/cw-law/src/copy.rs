//! The kernel's deep copy of a law: every node rebuilt through its class's constructor over
//! copies of its arguments, a node met twice copied once.

use std::collections::HashMap;
use std::rc::Rc;

use crate::data::LawData;
use crate::law::{Kind, Law, Node};
use crate::make;
use crate::problem::{LawError, Problems, Result};

const REBUILT_AS_NOTHING: LawError = LawError::Crash("a copied law is rebuilt as no law");

/// A deep copy of `law`.
pub(crate) fn deep_copy(p: &mut dyn Problems, law: &Law) -> Result<Law> {
    let mut map = HashMap::new();
    copy(p, law, &mut map)
}

fn copy(p: &mut dyn Problems, law: &Law, map: &mut HashMap<*const Node, Law>) -> Result<Law> {
    let key = Rc::as_ptr(&law.0);
    if let Some(done) = map.get(&key) {
        return Ok(done.clone());
    }
    let opt = |p: &mut dyn Problems,
               l: &Option<Law>,
               map: &mut HashMap<*const Node, Law>|
     -> Result<Option<Law>> { l.as_ref().map(|l| copy(p, l, map)).transpose() };
    let out = match law.kind() {
        Kind::Constant { .. } | Kind::Identity { .. } => Law::new(law.kind().clone()),
        Kind::Foreign => return Err(LawError::Crash("a data item is used as a law")),
        Kind::Unary { class, sub } => {
            let s = opt(p, sub, map)?;
            make::unary(p, *class, s)?.ok_or(REBUILT_AS_NOTHING)?
        }
        Kind::Binary { class, left, right } => {
            let l = opt(p, left, map)?;
            let r = opt(p, right, map)?;
            make::binary(p, *class, l, r)?.ok_or(REBUILT_AS_NOTHING)?
        }
        Kind::Multiple { class, subs } => {
            let mut laws = Vec::new();
            for s in subs.as_deref().unwrap_or(&[]) {
                laws.push(opt(p, s, map)?);
            }
            make::multiple(p, *class, laws)?.ok_or(REBUILT_AS_NOTHING)?
        }
        Kind::UnaryData { class, data } => {
            let d = data.as_ref().map(|d| copy_data(p, d, map)).transpose()?;
            make::unary_data(p, *class, d)?.ok_or(REBUILT_AS_NOTHING)?
        }
        Kind::MultipleData { class, data } => {
            let mut items = Vec::with_capacity(data.len());
            for d in data {
                items.push(copy_data(p, d, map)?);
            }
            make::multiple_data(p, *class, items)?.ok_or(REBUILT_AS_NOTHING)?
        }
    };
    map.insert(key, out.clone());
    Ok(out)
}

/// A copy of a data item: a new item, holding a copy of its law when it is a law item.
fn copy_data(
    p: &mut dyn Problems,
    data: &LawData,
    map: &mut HashMap<*const Node, Law>,
) -> Result<LawData> {
    let law = data.held_law().map(|l| copy(p, l, map)).transpose()?;
    Ok(data.fresh_copy(law))
}
