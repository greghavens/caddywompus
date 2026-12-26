//! Derivatives: each class's own derivative rule, which builds a new law, and the kernel's
//! cached, simplified derivative every rule asks of its arguments.
//!
//! A rule builds its nodes directly, with no argument checks; only a division checks that its
//! divisor has one output (hard error 96027). A class with no rule has no derivative, and
//! asking for one is hard error 96001.

use crate::build::{self, dlaw, konst};
use crate::cyclide::Cyc;
use crate::data::LawData;
use crate::eval::eval1;
use crate::interval::RESABS;
use crate::law::{Kind, Law, need};
use crate::make;
use crate::problem::{LawError, Problems, Result};
use crate::props;
use crate::registry::Class;

const NO_LAW: LawError = LawError::Crash("a missing law is used");
const NO_DATA: LawError = LawError::Crash("a missing data item is used");

/// The derivative of `law` by input `which`: its class's rule, simplified, and kept on the
/// law. A class with no rule is hard error 96001.
pub(crate) fn derivative(p: &mut dyn Problems, law: &Law, which: i32) -> Result<Law> {
    let slot = usize::try_from(which).map_err(|_| LawError::Crash("a negative input is used"))?;
    if let Some(Some(d)) = law.0.derivatives.borrow().get(slot) {
        return Ok(d.clone());
    }
    let raw = deriv(p, law, which)?.ok_or(LawError::Hard(0x17701))?;
    let d = crate::simplify::simplify(p, &raw, 1)?;
    let mut cache = law.0.derivatives.borrow_mut();
    if cache.len() <= slot {
        cache.resize(slot + 1, None);
    }
    cache[slot] = Some(d.clone());
    Ok(d)
}

fn d(p: &mut dyn Problems, law: &Option<Law>, which: i32) -> Result<Law> {
    derivative(p, need(law)?, which)
}

/// A fresh node of the same class over the same arguments: the kernel's `make_one` copy.
fn copy(law: &Law) -> Law {
    Law::new(law.kind().clone())
}

fn at(subs: &Option<Vec<Option<Law>>>, i: usize) -> Result<&Law> {
    subs.as_ref()
        .and_then(|s| s.get(i))
        .and_then(Option::as_ref)
        .ok_or(NO_LAW)
}

fn list(subs: &Option<Vec<Option<Law>>>) -> Result<&[Option<Law>]> {
    subs.as_deref().ok_or(NO_LAW)
}

/// The kernel's `make_list_law`: `list[0] op list[1]`, then that `op list[2]`, and so on,
/// through the class's own constructor. Fewer than two entries reach past the list.
fn chain(p: &mut dyn Problems, class: Class, items: Vec<Law>) -> Result<Law> {
    if items.len() < 2 {
        return Err(LawError::Crash("a law list shorter than two is chained"));
    }
    let mut it = items.into_iter();
    let first = it.next().ok_or(NO_LAW)?;
    let second = it.next().ok_or(NO_LAW)?;
    let mut acc = make::binary(p, class, Some(first), Some(second))?.ok_or(NO_LAW)?;
    for next in it {
        acc = make::binary(p, class, Some(acc), Some(next))?.ok_or(NO_LAW)?;
    }
    Ok(acc)
}

/// `D(copy of law, which, 1)`: the numeric derivative the kernel falls back on.
fn numeric(p: &mut dyn Problems, law: &Law, which: i32) -> Result<Option<Law>> {
    Ok(Some(dlaw(p, copy(law), which, 1)?))
}

fn data_law(data: &[LawData], i: usize) -> Result<&Law> {
    data.get(i)
        .ok_or(NO_DATA)?
        .held_law()
        .ok_or(LawError::Crash("a data item without a law is used as one"))
}

/// A data item holding the constant `v`.
fn kdata(v: f64) -> LawData {
    LawData::law(Some(konst(v)))
}

/// The class's own derivative rule, unsimplified; `None` when the class has none.
pub(crate) fn deriv(p: &mut dyn Problems, law: &Law, which: i32) -> Result<Option<Law>> {
    use Class as C;
    use build::{div, minus, neg, plus, power, times, un};
    Ok(Some(match law.kind() {
        Kind::Constant { class, .. } => match class {
            None | Some(C::E | C::False | C::Pi | C::True | C::Mod) => konst(0.0),
            Some(_) => return Ok(None),
        },
        Kind::Identity { index, .. } => konst(if which == *index { 1.0 } else { 0.0 }),
        Kind::Foreign => return Err(LawError::Crash("a data item without a law is used as one")),
        Kind::Unary { class, sub } => {
            let s = || need(sub).cloned();
            match class {
                C::Abs => {
                    let set = un(C::Set, s()?);
                    let du = d(p, sub, which)?;
                    let a = times(set.clone(), du.clone());
                    let b = times(minus(konst(1.0), set), du);
                    minus(a, b)
                }
                C::Arccos => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, minus(one.clone(), times(s()?, s()?)));
                    let q = neg(div(one, r)?);
                    times(q, d(p, sub, which)?)
                }
                C::Arccosh => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, minus(times(s()?, s()?), one.clone()));
                    let q = div(one, r)?;
                    times(q, d(p, sub, which)?)
                }
                C::Arccot => {
                    let one = konst(1.0);
                    let q = neg(div(one.clone(), plus(one, times(s()?, s()?)))?);
                    times(q, d(p, sub, which)?)
                }
                C::Arccoth | C::Arctanh => {
                    let one = konst(1.0);
                    let q = div(one.clone(), minus(one, times(s()?, s()?)))?;
                    times(q, d(p, sub, which)?)
                }
                C::Arccsc => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, minus(times(s()?, s()?), one.clone()));
                    let q = neg(div(one, times(s()?, r))?);
                    times(q, d(p, sub, which)?)
                }
                C::Arccsch => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, plus(one, times(s()?, s()?)));
                    let m = times(un(C::Abs, s()?), r);
                    let q = div(konst(-1.0), m)?;
                    times(q, d(p, sub, which)?)
                }
                C::Arcsec => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, minus(times(s()?, s()?), one.clone()));
                    let q = div(one, times(s()?, r))?;
                    times(q, d(p, sub, which)?)
                }
                C::Arcsech => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, minus(one, times(s()?, s()?)));
                    let q = div(konst(-1.0), times(s()?, r))?;
                    times(q, d(p, sub, which)?)
                }
                C::Arcsin => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, minus(one.clone(), times(s()?, s()?)));
                    let q = div(one, r)?;
                    times(q, d(p, sub, which)?)
                }
                C::Arcsinh => {
                    let one = konst(1.0);
                    let r = un(C::Sqrt, plus(one.clone(), times(s()?, s()?)));
                    let q = div(one, r)?;
                    times(q, d(p, sub, which)?)
                }
                C::Ceil | C::Floor | C::Set => konst(0.0),
                C::Cos => times(neg(un(C::Sin, s()?)), d(p, sub, which)?),
                C::Cosh => times(un(C::Sinh, s()?), d(p, sub, which)?),
                C::Cot => {
                    let c = un(C::Csc, s()?);
                    times(neg(times(c.clone(), c)), d(p, sub, which)?)
                }
                C::Coth => {
                    let c = un(C::Csch, s()?);
                    times(neg(times(c.clone(), c)), d(p, sub, which)?)
                }
                // The kernel builds `csc(u)` and `cot(u)` and then uses neither: its rule is
                // `-u * u'`.
                C::Csc => times(neg(s()?), d(p, sub, which)?),
                C::Csch => {
                    let m = times(un(C::Csch, s()?), un(C::Coth, s()?));
                    times(neg(m), d(p, sub, which)?)
                }
                C::Exp => times(un(C::Exp, s()?), d(p, sub, which)?),
                C::Frenet | C::Norm | C::Size | C::Surfnorm => {
                    let h = law
                        .helper()
                        .ok_or(LawError::Crash("a missing law is differentiated"))?;
                    derivative(p, h, which)?
                }
                C::NaturalLog => {
                    let du = d(p, sub, which)?;
                    div(du, s()?)?
                }
                C::Negate => neg(d(p, sub, which)?),
                C::Sec => {
                    let m = times(un(C::Sec, s()?), un(C::Tan, s()?));
                    times(m, d(p, sub, which)?)
                }
                C::Sech => {
                    let m = times(un(C::Sech, s()?), un(C::Tanh, s()?));
                    times(neg(m), d(p, sub, which)?)
                }
                C::Sin => times(un(C::Cos, s()?), d(p, sub, which)?),
                C::Sinh => times(un(C::Cosh, s()?), d(p, sub, which)?),
                C::Sqrt => {
                    let r = un(C::Sqrt, s()?);
                    let q = div(konst(1.0), times(konst(2.0), r))?;
                    times(q, d(p, sub, which)?)
                }
                C::Tan => {
                    let c = un(C::Sec, s()?);
                    times(times(c.clone(), c), d(p, sub, which)?)
                }
                C::Tanh => {
                    let c = un(C::Sech, s()?);
                    times(times(c.clone(), c), d(p, sub, which)?)
                }
                _ => return Ok(None),
            }
        }
        Kind::Binary { class, left, right } => match class {
            C::Plus => {
                let a = d(p, left, which)?;
                plus(a, d(p, right, which)?)
            }
            C::Minus => {
                let a = d(p, left, which)?;
                minus(a, d(p, right, which)?)
            }
            C::Times => {
                let dl = d(p, left, which)?;
                let dr = d(p, right, which)?;
                let a = times(dl, need(right)?.clone());
                let b = times(dr, need(left)?.clone());
                plus(a, b)
            }
            C::Division => {
                let dl = d(p, left, which)?;
                let dr = d(p, right, which)?;
                let (f, g) = (need(left)?.clone(), need(right)?.clone());
                let top = minus(times(g.clone(), dl), times(f, dr));
                div(top, power(g, konst(2.0)))?
            }
            C::Exponent => exponent(p, need(left)?, need(right)?, which)?,
            C::Composite => composite(p, need(left)?, need(right)?, which)?,
            _ => return Ok(None),
        },
        Kind::Multiple { class, subs } => match class {
            // The kernel differentiates the fit: a DCUR over the fitted spline as a curve item.
            C::Draft => {
                if which != 0 {
                    return Ok(Some(konst(0.0)));
                }
                let state = law.state();
                let crate::law::State::Draft(draft) = &*state else {
                    return Err(NO_DATA);
                };
                let item = draft.fit.clone().ok_or(NO_DATA)?;
                build::multi_data(C::Dcurve, vec![item, kdata(1.0)])
            }
            C::Arctan => {
                if list(subs)?.len() != 1 {
                    let h = law
                        .helper()
                        .ok_or(LawError::Crash("a missing law is differentiated"))?;
                    return Ok(Some(derivative(p, h, which)?));
                }
                let one = konst(1.0);
                let q = div(
                    one.clone(),
                    plus(one, times(at(subs, 0)?.clone(), at(subs, 0)?.clone())),
                )?;
                times(q, d(p, &Some(at(subs, 0)?.clone()), which)?)
            }
            C::Bend | C::TwistPath | C::Unbend => {
                let h = law
                    .helper()
                    .ok_or(LawError::Crash("a missing law is differentiated"))?;
                derivative(p, h, which)?
            }
            C::Cross | C::Dot => {
                let (a, b) = (at(subs, 0)?, at(subs, 1)?);
                let da = derivative(p, a, which)?;
                let db = derivative(p, b, which)?;
                let x = build::multi(*class, vec![da, b.clone()]);
                let y = build::multi(*class, vec![a.clone(), db]);
                plus(x, y)
            }
            C::Cyclide => {
                if which >= 2 {
                    return Ok(Some(konst(0.0)));
                }
                let k = Cyc::of(p, list(subs)?)?;
                let (n1, n2) = if which == 0 { (1.0, 0.0) } else { (0.0, 1.0) };
                build::multi(
                    C::Dcyclide,
                    vec![konst(k.a), konst(k.b), konst(k.d), konst(n1), konst(n2)],
                )
            }
            C::Dcyclide => {
                let (mut n1, mut n2) = crate::cyclide::orders(p, list(subs)?)?;
                match which {
                    0 => n1 += 1,
                    1 => n2 += 1,
                    _ => return Ok(Some(konst(0.0))),
                }
                if n1 + n2 < 4 {
                    let k = Cyc::of(p, list(subs)?)?;
                    build::multi(
                        C::Dcyclide,
                        vec![
                            konst(k.a),
                            konst(k.b),
                            konst(k.d),
                            konst(f64::from(n1)),
                            konst(f64::from(n2)),
                        ],
                    )
                } else {
                    return numeric(p, law, which);
                }
            }
            C::CyclidePerp | C::MultipleCurveperp | C::Surfvec => return numeric(p, law, which),
            C::Derivative => {
                let w = at(subs, 1)?.take_dim()?.wrapping_sub(1);
                if which == w {
                    let order = eval1(p, at(subs, 2)?, 1.0)?;
                    let order = crate::problem::truncate(order).wrapping_add(1);
                    dlaw(p, at(subs, 0)?.clone(), which, order)?
                } else {
                    return numeric(p, law, which);
                }
            }
            C::Domain | C::PermanentDomain => {
                let s = list(subs)?;
                let mut out = Vec::with_capacity(s.len());
                out.push(d(p, s.first().ok_or(NO_LAW)?, which)?);
                for l in &s[1..] {
                    out.push(need(l)?.clone());
                }
                build::multi(*class, out)
            }
            C::Log => {
                let b = eval1(p, at(subs, 1)?, 1.0)?;
                if b <= 0.0 || b == 1.0 {
                    return Err(LawError::Hard(0x17712));
                }
                let f = at(subs, 0)?.clone();
                let df = derivative(p, &f, which)?;
                let q = div(konst(1.0), f)?;
                times(konst(1.0 / b.ln()), times(q, df))
            }
            C::Max | C::Min => extremum(p, *class, list(subs)?, which)?,
            C::MinRotation => {
                if which != 0 {
                    return Ok(Some(konst(0.0)));
                }
                // The kernel differentiates a MINROT made afresh from the same laws, which
                // starts again without the correction.
                let fresh = make::min_rotation(p, list(subs)?.to_vec())?;
                build::dlaw(p, fresh, 0, 1)?
            }
            C::MultipleCurve => crate::multicur::derivative_of(p, list(subs)?, which)?,
            C::Piecewise => {
                let s = list(subs)?;
                let n = s.len();
                let mut out = Vec::with_capacity(n);
                for (i, l) in s.iter().enumerate() {
                    if i % 2 == 0 && i != n - 1 {
                        out.push(need(l)?.clone());
                    } else {
                        out.push(d(p, l, which)?);
                    }
                }
                build::multi(C::Piecewise, out)
            }
            C::Step => {
                let s = list(subs)?;
                let mut out = Vec::with_capacity(s.len());
                for (i, l) in s.iter().enumerate() {
                    if i % 2 == 0 {
                        out.push(d(p, l, which)?);
                    } else {
                        out.push(need(l)?.clone());
                    }
                }
                build::multi(C::Step, out)
            }
            C::Term => {
                let s = list(subs)?;
                let first = d(p, s.first().ok_or(NO_LAW)?, which)?;
                let rest = s.get(1).ok_or(NO_LAW)?.clone();
                Law::new(Kind::Multiple {
                    class: C::Term,
                    subs: Some(vec![Some(first), rest]),
                })
            }
            C::Vector => {
                let s = list(subs)?;
                let mut out = Vec::with_capacity(s.len());
                for l in s {
                    out.push(d(p, l, which)?);
                }
                build::multi(C::Vector, out)
            }
            _ => return Ok(None),
        },
        Kind::UnaryData { class, data } => match class {
            C::Bs3Surface
            | C::Curvature
            | C::DistanceI
            | C::GaussianCurvature
            | C::IntersectI
            | C::MaxCurvature
            | C::MeanCurvature
            | C::MinCurvature => return numeric(p, law, which),
            C::Curve | C::MinrotRail | C::Pcurve | C::Wire => {
                if which != 0 {
                    return Ok(Some(konst(0.0)));
                }
                let item = data.clone().ok_or(NO_DATA)?;
                let class = match class {
                    C::Pcurve => C::Dpcurve,
                    C::Wire => C::Dwire,
                    _ => C::Dcurve,
                };
                build::multi_data(class, vec![item, kdata(1.0)])
            }
            C::Surface => {
                if which >= 2 {
                    return Ok(Some(konst(0.0)));
                }
                let item = data.clone().ok_or(NO_DATA)?;
                let (u, v) = if which == 1 { (0.0, 1.0) } else { (1.0, 0.0) };
                build::multi_data(C::Dsurface, vec![item, kdata(u), kdata(v)])
            }
            C::Spline => Law::new(Kind::UnaryData {
                class: C::Spline,
                data: Some(data.as_ref().ok_or(NO_DATA)?.differentiated_spline()?),
            }),
            _ => return Ok(None),
        },
        Kind::MultipleData { class, data } => match class {
            C::Curveperp | C::Surfperp => return numeric(p, law, which),
            C::Dcurve | C::Dpcurve | C::Dwire => {
                if which != 0 {
                    return Ok(Some(konst(0.0)));
                }
                let n = eval1(p, data_law(data, 1)?, 1.0)?;
                let next = crate::problem::truncate(n).wrapping_add(1);
                if next > 2 {
                    let mut kept = data.clone();
                    if *class == C::Dwire {
                        kept.truncate(2);
                    }
                    return Ok(Some(dlaw(p, build::multi_data(*class, kept), 0, 1)?));
                }
                let item = data.first().ok_or(NO_DATA)?.clone();
                build::multi_data(*class, vec![item, kdata(f64::from(next))])
            }
            C::Dsurface => {
                if which >= 2 {
                    return Ok(Some(konst(0.0)));
                }
                let nu = crate::problem::truncate(eval1(p, data_law(data, 1)?, 1.0)?);
                let nv = crate::problem::truncate(eval1(p, data_law(data, 2)?, 1.0)?);
                let total = nu.wrapping_add(1).wrapping_add(nv);
                if total > 2 {
                    return numeric(p, law, which);
                }
                let item = data.first().ok_or(NO_DATA)?.clone();
                let (u, v) = if which == 0 {
                    (
                        kdata(f64::from(nu) + 1.0),
                        data.get(2).ok_or(NO_DATA)?.clone(),
                    )
                } else {
                    (
                        data.get(1).ok_or(NO_DATA)?.clone(),
                        kdata(f64::from(nv) + 1.0),
                    )
                };
                build::multi_data(C::Dsurface, vec![item, u, v])
            }
            C::LengthParam => {
                if which != 0 {
                    return Err(LawError::Unported(
                        "the derivative of LENGTH_PARAM by a later input",
                    ));
                }
                let item = data.first().ok_or(NO_DATA)?.clone();
                let curve = Law::new(Kind::UnaryData {
                    class: C::Curve,
                    data: Some(item),
                });
                let dc = derivative(p, &curve, 0)?;
                let comp = build::bin(C::Composite, dc, copy(law));
                div(konst(1.0), un(C::Size, comp))?
            }
            C::Map => {
                let f = data_law(data, 0)?;
                let df = derivative(p, f, which)?;
                let range = data.get(1).ok_or(NO_DATA)?.range();
                let mapped = build::multi_data(
                    C::Map,
                    vec![LawData::law(Some(df)), data.get(1).ok_or(NO_DATA)?.clone()],
                );
                times(mapped, konst(range.1 - range.0))
            }
            C::Rotate | C::Transform => {
                let f = data_law(data, 0)?;
                let df = derivative(p, f, which)?;
                let rest = data.get(1).ok_or(NO_DATA)?.clone();
                let items = make::transform_items(C::Rotate, vec![LawData::law(Some(df)), rest]);
                Law::new(Kind::MultipleData {
                    class: C::Rotate,
                    data: items,
                })
            }
            _ => return Ok(None),
        },
    }))
}

/// `f ^ g`: a constant exponent of 1 gives `f'`; an exponent with no inputs gives
/// `g f' f^(g-1)`; any other gives `g f' f^(g-1) + ln(f) f^g g'`.
fn exponent(p: &mut dyn Problems, f: &Law, g: &Law, which: i32) -> Result<Law> {
    use build::{minus, plus, power, times, un};
    if props::constant(p, g)? && eval1(p, g, 0.0)? == 1.0 {
        return derivative(p, f, which);
    }
    if g.take_dim()? == 0 {
        let df = derivative(p, f, 0)?;
        let a = times(g.clone(), df);
        let c = konst(eval1(p, g, 0.0)? - 1.0);
        return Ok(times(a, power(f.clone(), c)));
    }
    let df = derivative(p, f, which)?;
    let a = times(g.clone(), df);
    let b = power(f.clone(), minus(g.clone(), konst(1.0)));
    let c = times(a, b);
    let ln = un(Class::NaturalLog, f.clone());
    let e = power(f.clone(), g.clone());
    let dg = derivative(p, g, which)?;
    let fg = times(e, dg);
    Ok(plus(c, times(ln, fg)))
}

/// `f o g`: with one output of `g`, `(f' o g) g'`; with more, the sum over `g`'s outputs of
/// `(D_i f o g) TERM(g', i)`, or 0 when `g'` is zero.
fn composite(p: &mut dyn Problems, f: &Law, g: &Law, which: i32) -> Result<Law> {
    use build::times;
    let n = g.return_dim()?;
    if n == 1 {
        let df = derivative(p, f, 0)?;
        let c = build::bin(Class::Composite, df, g.clone());
        return Ok(times(c, derivative(p, g, which)?));
    }
    let dg = derivative(p, g, which)?;
    if props::zero(p, &dg, RESABS)? {
        return Ok(konst(0.0));
    }
    let dg = derivative(p, g, which)?;
    let mut items = Vec::new();
    for i in 0..n {
        let dfi = derivative(p, f, i)?;
        let t = build::term_checked(p, vec![Some(dg.clone()), Some(konst(f64::from(i + 1)))])?;
        let c = build::bin(Class::Composite, dfi, g.clone());
        items.push(times(c, t));
    }
    chain(p, Class::Plus, items)
}

/// `MAX` and `MIN`: the sum over the arguments of each one's derivative times the product
/// of `SET`s that pick it.
fn extremum(p: &mut dyn Problems, class: Class, s: &[Option<Law>], which: i32) -> Result<Law> {
    let n = s.len();
    let mut terms = Vec::with_capacity(n);
    for i in 0..n {
        let mut factors = Vec::with_capacity(n);
        for j in 0..n {
            if j == i {
                continue;
            }
            let (a, b) = (need(&s[i])?.clone(), need(&s[j])?.clone());
            let diff = if class == Class::Max {
                build::minus(a, b)
            } else {
                build::minus(b, a)
            };
            factors.push(build::un(Class::Set, diff));
        }
        factors.push(d(p, &s[i], which)?);
        terms.push(chain(p, Class::Times, factors)?);
    }
    chain(p, Class::Plus, terms)
}
