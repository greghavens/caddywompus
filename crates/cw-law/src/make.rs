//! Building a law of a class from the arguments the parser read, with the kernel's checks.
//!
//! Each class checks its arguments' count, kinds and sizes. A failed check is a problem
//! ([`Problems::problem`]); a carrying-on caller goes on and builds the law anyway, sometimes
//! into a hard error or input the kernel does not survive. Most size checks are skipped once a
//! carrying-on caller has met a problem ([`Problems::checks_skipped`]).

use crate::build;
use crate::data::LawData;
use crate::eval;
use crate::frame;
use crate::interval::{Bound, Interval};
use crate::law::{Kind, Law};
use crate::problem::{LawError, Problems, Result, safe_int, truncate};
use crate::registry::Class;
use crate::transf::Transf;

const NO_LAW: LawError = LawError::Crash("a missing law is used");

fn toxic(p: &mut dyn Problems) -> Result<()> {
    p.problem()
}

/// Whether `law` gives `n` outputs; a problem when not (or when there is no law).
fn crd(p: &mut dyn Problems, law: Option<&Law>, n: i32) -> Result<bool> {
    if let Some(l) = law
        && l.return_dim()? == n
    {
        return Ok(true);
    }
    toxic(p)?;
    Ok(false)
}

/// Whether `law` takes `n` inputs; a problem when not.
fn ctd(p: &mut dyn Problems, law: Option<&Law>, n: i32) -> Result<bool> {
    if let Some(l) = law
        && l.take_dim()? == n
    {
        return Ok(true);
    }
    toxic(p)?;
    Ok(false)
}

/// Whether `law` is of the class numbered `id`; a problem when not.
fn check_type(p: &mut dyn Problems, law: Option<&Law>, id: i32) -> Result<bool> {
    if let Some(l) = law
        && l.id()? == id
    {
        return Ok(true);
    }
    toxic(p)?;
    Ok(false)
}

/// Whether `data` is of the kind numbered `id`; a problem when not.
fn cdt(p: &mut dyn Problems, data: Option<&LawData>, id: i32) -> Result<bool> {
    if let Some(d) = data
        && d.kind().type_id() == id
    {
        return Ok(true);
    }
    toxic(p)?;
    Ok(false)
}

/// The kernel's constant test on an argument it calls into.
fn constant(law: Option<&Law>) -> Result<bool> {
    law.ok_or(NO_LAW)?.is_constant()
}

fn at(laws: &[Option<Law>], i: usize) -> Option<&Law> {
    laws.get(i).and_then(Option::as_ref)
}

/// An argument the kernel reads, which may lie past the arguments given.
fn read(laws: &[Option<Law>], i: usize) -> Result<Option<&Law>> {
    match laws.get(i) {
        Some(l) => Ok(l.as_ref()),
        None => Err(LawError::Crash("an argument past the ones given is read")),
    }
}

fn held(data: &LawData) -> Option<&Law> {
    data.held_law()
}

fn unported(what: &'static str) -> Result<Option<Law>> {
    Err(LawError::Unported(what))
}

/// A binary class over `left` and `right`.
pub(crate) fn binary(
    p: &mut dyn Problems,
    class: Class,
    left: Option<Law>,
    right: Option<Law>,
) -> Result<Option<Law>> {
    use Class as C;
    match class {
        C::Composite => {
            if left.is_none() || right.is_none() {
                toxic(p)?;
            }
            if !p.checks_skipped() {
                let r = right.as_ref().ok_or(NO_LAW)?.return_dim()?;
                let t = left.as_ref().ok_or(NO_LAW)?.take_dim()?;
                if r < t {
                    toxic(p)?;
                }
            }
        }
        C::Division => {
            if left.is_none() {
                toxic(p)?;
            }
            if !p.checks_skipped() {
                crd(p, right.as_ref(), 1)?;
            }
        }
        C::Minus | C::Plus | C::Times => {
            if left.is_none() || right.is_none() {
                toxic(p)?;
            }
        }
        _ => {
            if !p.checks_skipped() {
                crd(p, left.as_ref(), 1)?;
                crd(p, right.as_ref(), 1)?;
            }
        }
    }
    let law = Law::new(Kind::Binary {
        class,
        left,
        right: right.clone(),
    });
    if class == C::Division
        && let Some(r) = &right
        && r.return_dim()? > 1
    {
        return Err(LawError::Hard(0x1771b));
    }
    Ok(Some(law))
}

/// A unary class over `sub`.
pub(crate) fn unary(p: &mut dyn Problems, class: Class, sub: Option<Law>) -> Result<Option<Law>> {
    use Class as C;
    match class {
        C::Negate => {
            if sub.is_none() {
                toxic(p)?;
            }
        }
        C::Norm | C::Size => {
            if sub.is_none() {
                toxic(p)?;
            }
            let helper = sub.as_ref().map(|f| {
                let dot = two(Class::Dot, Some(f.clone()), Some(f.clone()));
                if class == C::Norm {
                    build::times(f.clone(), build::power(dot, build::konst(-0.5)))
                } else {
                    build::un(Class::Sqrt, dot)
                }
            });
            return Ok(Some(Law::with_helper(Kind::Unary { class, sub }, helper)));
        }
        C::Surfnorm => {
            if sub.is_none() {
                toxic(p)?;
            }
            if !p.checks_skipped() {
                if sub.as_ref().ok_or(NO_LAW)?.take_dim()? > 2 {
                    toxic(p)?;
                }
                crd(p, sub.as_ref(), 3)?;
            }
            let helper = match &sub {
                Some(f) => Some(two(
                    Class::Cross,
                    Some(crate::deriv::derivative(p, f, 0)?),
                    Some(crate::deriv::derivative(p, f, 1)?),
                )),
                None => None,
            };
            return Ok(Some(Law::with_helper(Kind::Unary { class, sub }, helper)));
        }
        C::Frenet => {
            if !p.checks_skipped() {
                crd(p, sub.as_ref(), 3)?;
            }
            let helper = match &sub {
                Some(f) => Some(frenet_helper(p, f)?),
                None => None,
            };
            return Ok(Some(Law::with_helper(Kind::Unary { class, sub }, helper)));
        }
        _ => {
            if !p.checks_skipped() {
                crd(p, sub.as_ref(), 1)?;
            }
        }
    }
    Ok(Some(Law::new(Kind::Unary { class, sub })))
}

/// The kernel's two-law constructor of a list class (`DOT`, `CROSS`): the list is `[a, b]`,
/// or no list at all when `a` is missing.
fn two(class: Class, a: Option<Law>, b: Option<Law>) -> Law {
    let subs = a.map(|a| vec![Some(a), b]);
    Law::new(Kind::Multiple { class, subs })
}

/// A NORM of `f`, carrying its helper.
fn norm_of(f: Law) -> Law {
    let dot = two(Class::Dot, Some(f.clone()), Some(f.clone()));
    let helper = build::times(f.clone(), build::power(dot, build::konst(-0.5)));
    Law::with_helper(
        Kind::Unary {
            class: Class::Norm,
            sub: Some(f),
        },
        Some(helper),
    )
}

/// The law a FRENET of `f` builds: the curve's own law form when `f` is a curve law whose curve
/// has one (else `f` simplified), differentiated, normalised, simplified, differentiated again
/// and normalised.
fn frenet_helper(p: &mut dyn Problems, f: &Law) -> Result<Law> {
    let form = if f.isa(Class::Curve.id())? {
        match f.kind() {
            Kind::UnaryData {
                data: Some(data), ..
            } => data.law_form()?,
            _ => return Err(LawError::Crash("a curve law without its curve is used")),
        }
    } else {
        None
    };
    let s = match form {
        Some(s) => s,
        None => crate::simplify::simplify(p, f, 1)?,
    };
    let a = crate::deriv::derivative(p, &s, 0)?;
    let t = norm_of(a);
    let t = crate::simplify::simplify(p, &t, 1)?;
    let b = crate::deriv::derivative(p, &t, 0)?;
    Ok(norm_of(b))
}

/// A named constant.
pub(crate) fn constant_class(class: Class) -> Law {
    let value = match class {
        Class::True => 1.0,
        Class::E => std::f64::consts::E,
        Class::Pi => std::f64::consts::PI,
        _ => 0.0,
    };
    Law::new(Kind::Constant {
        class: Some(class),
        value,
    })
}

/// A binary node over operands that may be missing, as the kernel's constructors take them.
fn bin_opt(class: Class, left: Option<Law>, right: Option<Law>) -> Law {
    Law::new(Kind::Binary { class, left, right })
}

/// The piecewise law a two-argument `ARCTAN(A, B)` builds, which its derivative goes through:
/// `atan(A/B)` where `0 < B`, less or more `PI` where `B < 0` and `A` is negative or not, and
/// `-PI/2` or `PI/2` where `B = 0` and `A` is negative or positive.
fn arctan_pieces(a: Option<Law>, b: Option<Law>) -> Result<Law> {
    use Class as C;
    let zero = build::konst(0.0);
    let b_positive = bin_opt(C::LessThan, Some(zero.clone()), b.clone());
    if let Some(b) = &b
        && b.return_dim()? > 1
    {
        return Err(LawError::Hard(0x1771b));
    }
    let ratio = bin_opt(C::Division, a.clone(), b.clone());
    let atan = Law::new(Kind::Multiple {
        class: C::Arctan,
        subs: Some(vec![Some(ratio)]),
    });
    let b_negative = bin_opt(C::LessThan, b.clone(), Some(zero.clone()));
    let a_negative = bin_opt(C::LessThan, a.clone(), Some(zero.clone()));
    let third = build::bin(C::And, b_negative.clone(), a_negative.clone());
    let pi = constant_class(C::Pi);
    let less_pi = build::bin(C::Minus, atan.clone(), pi.clone());
    let a_positive = bin_opt(C::LessThan, Some(zero.clone()), a.clone());
    let a_not_negative = bin_opt(C::LessThanOrEqual, Some(zero.clone()), a);
    let fourth = build::bin(C::And, b_negative, a_not_negative);
    let more_pi = build::bin(C::Plus, atan.clone(), pi);
    let b_zero = bin_opt(C::Equal, b, Some(zero));
    let fifth = build::bin(C::And, b_zero.clone(), a_negative);
    let sixth = build::bin(C::And, b_zero, a_positive);
    let half = std::f64::consts::FRAC_PI_2;
    let pieces = vec![
        b_positive,
        atan,
        third,
        less_pi,
        fourth,
        more_pi,
        fifth,
        build::konst(-half),
        sixth,
        build::konst(half),
    ];
    Ok(Law::new(Kind::Multiple {
        class: C::Piecewise,
        subs: Some(pieces.into_iter().map(Some).collect()),
    }))
}

/// The law a `BEND(C, A, B, R)` builds for itself. Its four arguments are read at `0`: the
/// centre `C` as a position, the directions `B` and `A` as unit vectors, the radius `R` as a
/// number. The bend starts at `P = C - R B`; `u` is `A x B` and `w` is `u x A`, both made unit.
/// With `D = V - P` for the input point `V`, `theta = (D . u) / R` and `m = R - D . w`, the
/// point goes to `V + (m sin theta - D . u) u + (m - m cos theta) w`.
fn bend_helper(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<Law> {
    use Class as C;
    let arg = |i: usize| -> Result<&Law> {
        match laws.get(i) {
            Some(Some(l)) => Ok(l),
            Some(None) => Err(LawError::Crash("a missing law is evaluated")),
            None => Err(LawError::Crash("an argument past the ones given is read")),
        }
    };
    let c = frame::position_at(p, arg(0)?, 0.0)?;
    let b = frame::unit_at(p, arg(2)?, 0.0)?;
    let a = frame::unit_at(p, arg(1)?, 0.0)?;
    let r = frame::number_at(p, arg(3)?, 0.0)?;
    let start = [c[0] - b[0] * r, c[1] - b[1] * r, c[2] - b[2] * r];
    let u = frame::unit(frame::cross(a, b));
    let w = frame::unit(frame::cross(u, a));
    let vec3 = |v: [f64; 3]| build::vector(v.iter().map(|&x| build::konst(x)).collect());
    let input = build::vector(vec![build::x(0), build::x(1), build::x(2)]);
    let (start, w_law, u_law) = (vec3(start), vec3(w), vec3(u));
    let radius = build::konst(r);
    let d = build::minus(input.clone(), start);
    let du = two(C::Dot, Some(d.clone()), Some(u_law.clone()));
    let dw = two(C::Dot, Some(d), Some(w_law.clone()));
    let theta = build::bin(C::Division, du.clone(), radius.clone());
    let m = build::minus(radius, dw);
    let cos = build::un(C::Cos, theta.clone());
    let sin = build::un(C::Sin, theta);
    let along_u = build::minus(build::times(m.clone(), sin), du);
    let along_w = build::minus(m.clone(), build::times(m, cos));
    let moved = build::plus(build::times(along_u, u_law), build::times(along_w, w_law));
    Ok(build::plus(input, moved))
}

/// Argument `i` of a list read by a routine that does not check the list's length.
fn arg_of(laws: &[Option<Law>], i: usize) -> Result<Law> {
    match laws.get(i) {
        Some(Some(l)) => Ok(l.clone()),
        Some(None) => Err(LawError::Crash("a missing law is used")),
        None => Err(LawError::Crash("an argument past the ones given is read")),
    }
}

fn input_point() -> Law {
    build::vector(vec![build::x(0), build::x(1), build::x(2)])
}

/// The law an `UNBEND(A0, A1, A2, A3[, A4])` builds for itself, simplified: the input point
/// `V` is projected onto the axis through `A0` along `A1` (`Q = A0 + ((V - A0) . A1) A1`), moved
/// back along `A2` by its distance from the axis, and along `A1 x A2` by `A3` times the angle
/// `2 PI A4 + acos((-A2) . E / |E|)` (`E = V - Q`), forward or back by the side of the plane
/// of `A1` and `A2` it is on. `A4` is `0` when not given.
fn unbend_helper(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<Law> {
    use Class as C;
    let (a0, a1, a2, a3) = (
        arg_of(laws, 0)?,
        arg_of(laws, 1)?,
        arg_of(laws, 2)?,
        arg_of(laws, 3)?,
    );
    let a4 = if laws.len() > 4 {
        arg_of(laws, 4)?
    } else {
        build::konst(0.0)
    };
    let v = input_point();
    let d = build::minus(v.clone(), a0.clone());
    let along = build::times(two(C::Dot, Some(d.clone()), Some(a1.clone())), a1.clone());
    let q = build::plus(a0, along);
    let e = build::minus(v.clone(), q.clone());
    let e_len = unary(p, C::Size, Some(e.clone()))?.ok_or(NO_LAW)?;
    let back = two(C::Dot, Some(build::neg(a2.clone())), Some(e));
    let angle = build::un(C::Arccos, build::bin(C::Division, back, e_len));
    let turns = build::times(build::times(build::konst(2.0), constant_class(C::Pi)), a4);
    let swept = build::times(build::plus(turns, angle), a3);
    let e2 = build::minus(v, q.clone());
    let e2_len = unary(p, C::Size, Some(e2))?.ok_or(NO_LAW)?;
    let base = build::minus(q, build::times(a2.clone(), e2_len));
    let normal = two(C::Cross, Some(a1), Some(a2));
    let side = two(C::Dot, Some(normal.clone()), Some(d));
    let offset = build::times(swept, normal);
    let pieces = vec![
        build::bin(C::GreaterThan, side, build::konst(0.0)),
        build::plus(base.clone(), offset.clone()),
        build::minus(base, offset),
    ];
    let piecewise = Law::new(Kind::Multiple {
        class: C::Piecewise,
        subs: Some(pieces.into_iter().map(Some).collect()),
    });
    crate::simplify::simplify(p, &piecewise, 1)
}

/// The derivative an `UNBEND` sets on its law for input `i` (0, 1 or 2), as the kernel writes it.
fn unbend_derivative(laws: &[Option<Law>], i: i32) -> Result<Law> {
    use Class as C;
    let (a0, a1, a2, a3) = (
        arg_of(laws, 0)?,
        arg_of(laws, 1)?,
        arg_of(laws, 2)?,
        arg_of(laws, 3)?,
    );
    let d = build::minus(input_point(), a0);
    let c = two(C::Cross, Some(a1.clone()), Some(a2.clone()));
    let d_a2 = two(C::Dot, Some(d.clone()), Some(a2.clone()));
    let d_c = two(C::Dot, Some(d), Some(c.clone()));
    let n = build::plus(
        build::times(d_a2.clone(), a2.clone()),
        build::times(d_c.clone(), c.clone()),
    );
    let size = Law::with_helper(
        Kind::Unary {
            class: C::Size,
            sub: Some(n.clone()),
        },
        Some(build::un(C::Sqrt, two(C::Dot, Some(n.clone()), Some(n)))),
    );
    let k = i + 1;
    let t1 = build::term(a1.clone(), k);
    let t2 = build::term(a2.clone(), k);
    let tc = build::term(c.clone(), k);
    let first = build::times(a1, t1);
    let q_a2 = build::bin(C::Division, d_a2, size.clone());
    let q_c = build::bin(C::Division, d_c, size.clone());
    let into_a2 = build::times(build::neg(q_a2.clone()), a2.clone());
    let into_c = build::times(
        build::times(
            build::bin(C::Division, q_c.clone(), size.clone()),
            a3.clone(),
        ),
        c.clone(),
    );
    let second = build::times(build::plus(into_a2, into_c), t2);
    let back = build::plus(
        build::times(q_c, a2),
        build::times(build::bin(C::Division, build::times(q_a2, a3), size), c),
    );
    let third = build::neg(build::times(back, tc));
    Ok(build::plus(build::plus(first, second), third))
}

fn multiple_node(class: Class, laws: Vec<Option<Law>>) -> Option<Law> {
    Some(Law::new(Kind::Multiple {
        class,
        subs: Some(laws),
    }))
}

/// The checks of the conic lines: four arguments, two positions and two scalars.
fn conic_check(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<()> {
    if laws.len() == 4 {
        if !p.checks_skipped() {
            crd(p, at(laws, 0), 3)?;
            crd(p, at(laws, 1), 3)?;
            crd(p, at(laws, 2), 1)?;
            crd(p, at(laws, 3), 1)?;
        }
    } else {
        toxic(p)?;
    }
    Ok(())
}

/// The checks POSTRANS, VECTRANS and SCALETRANS share.
fn postrans_check(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<()> {
    if laws.len() == 2 {
        if p.checks_skipped() {
            return Ok(());
        }
        match at(laws, 0) {
            None => toxic(p)?,
            Some(l) => {
                let r = l.return_dim()?;
                if r != 1 && r != 3 {
                    toxic(p)?;
                }
            }
        }
        if let Some(l) = at(laws, 1) {
            let r = l.return_dim()?;
            if r == 1 || r == 13 {
                return Ok(());
            }
        }
    }
    toxic(p)
}

/// The constructor checks of the cyclides: at least `need` arguments, the first `need`
/// constants, and the first two giving a real square root.
pub(crate) fn cyclide_ctor(p: &mut dyn Problems, laws: &[Option<Law>], need: usize) -> Result<()> {
    if laws.len() < need {
        return Err(LawError::Hard(0x17716));
    }
    for i in 0..need {
        if !constant(at(laws, i))? {
            return Err(LawError::Hard(0x17711));
        }
    }
    let a = eval::eval1(p, at(laws, 0).ok_or(NO_LAW)?, 0.0)?;
    let b = eval::eval1(p, at(laws, 1).ok_or(NO_LAW)?, 0.0)?;
    for i in 2..need {
        eval::eval1(p, at(laws, i).ok_or(NO_LAW)?, 0.0)?;
    }
    if a * a - b * b < 0.0 {
        return Err(LawError::Hard(0x1772c));
    }
    Ok(())
}

/// A multiple class over `laws`.
pub(crate) fn multiple(
    p: &mut dyn Problems,
    class: Class,
    laws: Vec<Option<Law>>,
) -> Result<Option<Law>> {
    use Class as C;
    let n = laws.len();
    match class {
        C::Arctan => {
            if n > 2 {
                toxic(p)?;
            }
            if !p.checks_skipped() {
                for l in &laws {
                    crd(p, l.as_ref(), 1)?;
                }
            }
            let helper = if n < 2 {
                None
            } else {
                Some(arctan_pieces(laws[0].clone(), laws[1].clone())?)
            };
            Ok(Some(Law::with_helper(
                Kind::Multiple {
                    class,
                    subs: Some(laws),
                },
                helper,
            )))
        }
        C::Bend => {
            if n != 4 {
                toxic(p)?;
            } else if !p.checks_skipped() {
                crd(p, at(&laws, 0), 3)?;
                crd(p, at(&laws, 1), 3)?;
                crd(p, at(&laws, 2), 3)?;
                if crd(p, at(&laws, 3), 1)? && at(&laws, 3).ok_or(NO_LAW)?.take_dim()? > 1 {
                    toxic(p)?;
                }
            }
            let helper = if n == 0 {
                None
            } else {
                Some(bend_helper(p, &laws)?)
            };
            Ok(Some(Law::with_helper(
                Kind::Multiple {
                    class,
                    subs: Some(laws),
                },
                helper,
            )))
        }
        C::ConicLine | C::ConicTroughLine => {
            conic_check(p, &laws)?;
            Ok(multiple_node(class, laws))
        }
        C::Cross | C::Dot => {
            if class == C::Cross {
                if n != 2 {
                    toxic(p)?;
                }
                if read(&laws, 0)?.is_none() || read(&laws, 1)?.is_none() {
                    toxic(p)?;
                }
                if n != 2 {
                    return Err(LawError::Hard(0x1770f));
                }
            } else if n != 2 || at(&laws, 0).is_none() || at(&laws, 1).is_none() {
                toxic(p)?;
                if n != 2 {
                    return Err(LawError::Hard(0x1770e));
                }
            }
            Ok(multiple_node(class, laws))
        }
        C::Cyclide | C::CyclidePerp => {
            cyclide_ctor(p, &laws, 3)?;
            Ok(multiple_node(class, laws))
        }
        C::Dcyclide => {
            if n != 5 {
                toxic(p)?;
            }
            for l in &laws {
                let ok = match l {
                    None => false,
                    Some(l) => l.is_constant()?,
                };
                if !ok {
                    toxic(p)?;
                    break;
                }
            }
            cyclide_ctor(p, &laws, 5)?;
            Ok(multiple_node(class, laws))
        }
        C::Derivative => derivative(p, laws),
        C::Domain => {
            if n == 0 || n.is_multiple_of(2) || at(&laws, 0).is_none() {
                toxic(p)?;
            } else if !p.checks_skipped() {
                for l in &laws[1..] {
                    crd(p, l.as_ref(), 1)?;
                    ctd(p, l.as_ref(), 0)?;
                }
            }
            Ok(multiple_node(class, laws))
        }
        C::Log => {
            if n > 2 {
                toxic(p)?;
            } else if !p.checks_skipped() {
                crd(p, at(&laws, 0), 1)?;
                if n == 2 {
                    crd(p, at(&laws, 1), 1)?;
                }
            }
            let laws = match n {
                1 => vec![laws[0].clone(), Some(Law::constant(10.0))],
                2 => laws,
                _ => return Err(LawError::Hard(0x17711)),
            };
            if !constant(at(&laws, 1))? {
                return Err(LawError::Hard(0x17711));
            }
            Ok(multiple_node(class, laws))
        }
        C::Max | C::Min | C::Vector => {
            if !p.checks_skipped() {
                for l in &laws {
                    crd(p, l.as_ref(), 1)?;
                }
            }
            Ok(multiple_node(class, laws))
        }
        C::MinRotation => {
            min_rotation_check(p, &laws)?;
            Ok(Some(min_rotation(p, laws)?))
        }
        C::Mod => {
            if n == 2 {
                if !p.checks_skipped() {
                    crd(p, at(&laws, 0), 1)?;
                    crd(p, at(&laws, 1), 1)?;
                }
            } else {
                toxic(p)?;
            }
            let second = read(&laws, 1)?.cloned();
            let subs = laws[0].clone().map(|first| vec![Some(first), second]);
            Ok(Some(Law::new(Kind::Multiple { class, subs })))
        }
        C::MultipleCurve => {
            multiple_curve_check(p, &laws)?;
            Ok(Some(crate::multicur::multiple_curve(p, &laws)?))
        }
        C::MultipleCurveperp => {
            multiple_curve_check(p, &laws)?;
            Ok(Some(crate::multicur::multiple_curveperp(p, &laws)?))
        }
        C::PermanentDomain => {
            if n.is_multiple_of(2) || at(&laws, 0).is_none() {
                toxic(p)?;
            } else if !p.checks_skipped() {
                for l in &laws[1..] {
                    crd(p, l.as_ref(), 1)?;
                    ctd(p, l.as_ref(), 0)?;
                }
            }
            Ok(multiple_node(class, laws))
        }
        C::Piecewise => {
            match laws.last() {
                Some(Some(last)) if n > 1 => {
                    if !p.checks_skipped() {
                        let r = last.return_dim()?;
                        for (i, l) in laws[..n - 1].iter().enumerate() {
                            crd(p, l.as_ref(), if i % 2 == 0 { 1 } else { r })?;
                        }
                    }
                }
                _ => toxic(p)?,
            }
            Ok(multiple_node(class, laws))
        }
        C::Postrans | C::Scaletrans | C::Vectrans => {
            postrans_check(p, &laws)?;
            if n != 2 {
                return Err(LawError::Hard(match class {
                    C::Postrans => 0x1775c,
                    C::Scaletrans => 0x1775b,
                    _ => 0x1775d,
                }));
            }
            let subs = match (&laws[0], &laws[1]) {
                (Some(_), Some(_)) => Some(laws),
                _ => None,
            };
            Ok(Some(Law::new(Kind::Multiple { class, subs })))
        }
        C::Step => {
            step(p, &laws)?;
            Ok(multiple_node(class, laws))
        }
        C::Surfvec => {
            if n == 3 {
                if !p.checks_skipped() {
                    crd(p, at(&laws, 0), 3)?;
                    crd(p, at(&laws, 1), 3)?;
                    crd(p, at(&laws, 2), 2)?;
                }
            } else {
                toxic(p)?;
            }
            let (b, c) = (read(&laws, 1)?.cloned(), read(&laws, 2)?.cloned());
            let subs = laws[0].clone().map(|a| vec![Some(a), b, c]);
            Ok(Some(Law::new(Kind::Multiple { class, subs })))
        }
        C::Term => {
            term(p, &laws)?;
            Ok(multiple_node(class, laws))
        }
        C::TwistPath => {
            if n == 3 {
                if !p.checks_skipped() {
                    crd(p, at(&laws, 0), 3)?;
                    crd(p, at(&laws, 1), 3)?;
                    crd(p, at(&laws, 2), 1)?;
                }
            } else {
                toxic(p)?;
                return Err(LawError::Hard(0x17710));
            }
            // The constructor takes the first three arguments; with no first argument it keeps
            // no list and builds nothing.
            let Some(a0) = laws[0].clone() else {
                return Ok(Some(Law::new(Kind::Multiple { class, subs: None })));
            };
            let (a1, a2) = (arg_of(&laws, 1)?, arg_of(&laws, 2)?);
            let tangent = norm_of(crate::deriv::derivative(p, &a1, 0)?);
            let helper = build::plus(
                build::times(
                    build::un(C::Sin, a2.clone()),
                    two(C::Cross, Some(tangent), Some(a0.clone())),
                ),
                build::times(build::un(C::Cos, a2), a0),
            );
            Ok(Some(Law::with_helper(
                Kind::Multiple {
                    class,
                    subs: Some(laws),
                },
                Some(helper),
            )))
        }
        C::Unbend => {
            if !(4..=5).contains(&n) {
                toxic(p)?;
            } else if !p.checks_skipped() {
                match at(&laws, 0) {
                    Some(l) if l.return_dim()? <= 3 => {}
                    _ => toxic(p)?,
                }
                crd(p, at(&laws, 1), 3)?;
                crd(p, at(&laws, 2), 3)?;
                crd(p, at(&laws, 3), 1)?;
                if n == 5 {
                    crd(p, at(&laws, 4), 1)?;
                }
            }
            if n == 0 {
                return Ok(Some(Law::new(Kind::Multiple {
                    class,
                    subs: Some(laws),
                })));
            }
            let helper = unbend_helper(p, &laws)?;
            for i in 0..3 {
                let d = unbend_derivative(&laws, i)?;
                let d = crate::copy::deep_copy(p, &d)?;
                helper.set_derivative(i, d);
            }
            Ok(Some(Law::with_helper(
                Kind::Multiple {
                    class,
                    subs: Some(laws),
                },
                Some(helper),
            )))
        }
        C::Draft => {
            if n != 9 {
                toxic(p)?;
            } else {
                check_type(p, at(&laws, 0), Class::Dcurve.id())?;
                if !p.checks_skipped() {
                    for (i, dim) in [3, 1, 1, 1, 3, 3, 3, 3].into_iter().enumerate() {
                        crd(p, at(&laws, i + 1), dim)?;
                    }
                }
            }
            unported("the directions a DRAFT works out for itself")
        }
        _ => unreachable!("not a multiple class"),
    }
}

fn derivative(p: &mut dyn Problems, laws: Vec<Option<Law>>) -> Result<Option<Law>> {
    let n = laws.len();
    let mut ok = false;
    if (2..=3).contains(&n) && at(&laws, 0).is_some() && at(&laws, 1).is_some() {
        if p.checks_skipped() {
            ok = true;
        } else {
            if at(&laws, 1).ok_or(NO_LAW)?.take_dim()? < 1 {
                toxic(p)?;
            }
            if n != 3 || !crd(p, at(&laws, 2), 1)? {
                ok = true;
            } else {
                let order = at(&laws, 2).ok_or(NO_LAW)?;
                if order.take_dim()? > 1 {
                    toxic(p)?;
                }
                let v = eval::eval1(p, order, 1.0)?;
                let k = safe_int(p, v)?;
                ok = (0..=1000).contains(&k);
            }
        }
    }
    if !ok {
        toxic(p)?;
    }
    match n {
        2 | 3 => {
            let order = if n == 3 {
                let v = eval::eval1(p, read(&laws, 2)?.ok_or(NO_LAW)?, 1.0)?;
                safe_int(p, v)?
            } else {
                1
            };
            let index = read(&laws, 1)?.ok_or(NO_LAW)?.take_dim()?.wrapping_sub(1);
            match laws[0].clone() {
                Some(f) => Ok(Some(build::dlaw(p, f, index, order)?)),
                None => Ok(Some(build::multi(Class::Derivative, Vec::new()))),
            }
        }
        _ => Err(LawError::Hard(0x1770b)),
    }
}

fn min_rotation_check(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<()> {
    let n = laws.len();
    if n == 2 || n == 4 {
        if p.checks_skipped() {
            return Ok(());
        }
        if n == 2 {
            crd(p, at(laws, 1), 3)?;
            if !crd(p, at(laws, 0), 3)? {
                return Ok(());
            }
            let d = domain_of(p, at(laws, 0).ok_or(NO_LAW)?)?;
            if d.bound == Bound::Finite {
                return Ok(());
            }
            return toxic(p);
        }
        crd(p, at(laws, 0), 3)?;
        crd(p, at(laws, 1), 3)?;
        let third = crd(p, at(laws, 2), 1)?;
        if !third || at(laws, 2).ok_or(NO_LAW)?.take_dim()? < 2 {
            if !crd(p, at(laws, 3), 1)? {
                return Ok(());
            }
            if at(laws, 3).ok_or(NO_LAW)?.take_dim()? < 2 {
                return Ok(());
            }
        }
    }
    toxic(p)
}

fn multiple_curve_check(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<()> {
    let n = laws.len();
    if n < 2 {
        return toxic(p);
    }
    if p.checks_skipped() {
        return Ok(());
    }
    crd(p, at(laws, 0), 3)?;
    for l in &laws[..n - 1] {
        match l {
            None => toxic(p)?,
            Some(l) => {
                let d = domain_of(p, l)?;
                if d.bound != Bound::Finite || l.return_dim()? > 3 {
                    toxic(p)?;
                }
            }
        }
    }
    match &laws[n - 1] {
        None => toxic(p)?,
        Some(last) => {
            let d = domain_of(p, last)?;
            let r = last.return_dim()?;
            if (d.bound != Bound::Finite && r != 1) || last.return_dim()? > 3 {
                toxic(p)?;
            }
            if last.return_dim()? == 1 && last.take_dim()? > 1 {
                toxic(p)?;
            }
            crd(p, at(laws, n - 2), 3)?;
        }
    }
    Ok(())
}

fn step(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<()> {
    let n = laws.len();
    if n.is_multiple_of(2) {
        toxic(p)?;
    }
    if laws.iter().any(Option::is_none) {
        toxic(p)?;
    } else if !p.checks_skipped() {
        let mut i = 1;
        while i < n {
            let l = at(laws, i).ok_or(NO_LAW)?;
            if !l.is_constant()? {
                toxic(p)?;
            }
            if i > 1 {
                let before = eval::eval1(p, at(laws, i - 2).ok_or(NO_LAW)?, 0.0)?;
                let this = eval::eval1(p, l, 0.0)?;
                if this < before {
                    toxic(p)?;
                }
            }
            i += 2;
        }
    }
    if n.is_multiple_of(2) {
        return Err(LawError::Hard(0x17713));
    }
    let mut i = 1;
    while i < n {
        if !constant(at(laws, i))? {
            return Err(LawError::Hard(0x17714));
        }
        if i > 1 {
            let this = eval::eval1(p, at(laws, i).ok_or(NO_LAW)?, 0.0)?;
            let before = eval::eval1(p, at(laws, i - 2).ok_or(NO_LAW)?, 0.0)?;
            if this < before {
                return Err(LawError::Hard(0x17715));
            }
        }
        i += 2;
    }
    Ok(())
}

fn term(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<()> {
    let n = laws.len();
    if n == 2
        && let Some(of) = at(laws, 0)
    {
        let ok = if !check_type(p, at(laws, 1), 0x17)? || p.checks_skipped() {
            true
        } else {
            let v = eval::eval1(p, at(laws, 1).ok_or(NO_LAW)?, 1.0)?;
            let k = safe_int(p, v)?;
            k > 0 && k <= of.return_dim()?
        };
        if !ok {
            toxic(p)?;
        }
    } else {
        toxic(p)?;
    }
    if n != 2 {
        return Err(LawError::Hard(0x1770c));
    }
    let index = read(laws, 1)?;
    if !constant(index)? {
        return Err(LawError::Hard(0x1770d));
    }
    let index = index.ok_or(NO_LAW)?;
    let a = eval::eval1(p, index, 1.1)?;
    let b = eval::eval1(p, index, 1.2)?;
    if f64::from(truncate(a)) != b {
        return Err(LawError::Hard(0x1770d));
    }
    Ok(())
}

/// A unary data class over `data`.
pub(crate) fn unary_data(
    p: &mut dyn Problems,
    class: Class,
    data: Option<LawData>,
) -> Result<Option<Law>> {
    use Class as C;
    let kind = match class {
        C::Bs3Surface
        | C::GaussianCurvature
        | C::MaxCurvature
        | C::MeanCurvature
        | C::MinCurvature
        | C::Surface => 5,
        C::Curvature => 1,
        C::Curve | C::DistanceI | C::IntersectI | C::MinrotRail => 3,
        C::Patterntrans => 9,
        C::Pcurve => 4,
        C::Spline => 10,
        C::Wire => 2,
        _ => unreachable!("not a unary data class"),
    };
    cdt(p, data.as_ref(), kind)?;
    Ok(Some(Law::new(Kind::UnaryData { class, data })))
}

/// A multiple data class over `data`.
pub(crate) fn multiple_data(
    p: &mut dyn Problems,
    class: Class,
    data: Vec<LawData>,
) -> Result<Option<Law>> {
    use Class as C;
    let n = data.len();
    let d = |i: usize| data.get(i);
    match class {
        C::Curveperp | C::Surfperp => {
            let (kind, last) = if class == C::Curveperp {
                (3, 1)
            } else {
                (5, 2)
            };
            if !(2..=3).contains(&n) {
                toxic(p)?;
            } else {
                cdt(p, d(0), kind)?;
                if !p.checks_skipped() {
                    if cdt(p, d(1), 6)? {
                        crd(p, d(1).and_then(held), 3)?;
                    }
                    if n == 3 && cdt(p, d(2), 6)? {
                        crd(p, d(2).and_then(held), last)?;
                    }
                }
            }
        }
        C::Dcurve | C::Dpcurve | C::Dwire => {
            let kind = match class {
                C::Dcurve => 3,
                C::Dpcurve => 4,
                _ => 2,
            };
            let count_ok = if class == C::Dpcurve { n >= 2 } else { n == 2 };
            if !count_ok {
                toxic(p)?;
            } else if cdt(p, d(0), kind)? && cdt(p, d(1), 6)? && !p.checks_skipped() {
                let l = d(1).and_then(held);
                if crd(p, l, 1)? && l.ok_or(NO_LAW)?.take_dim()? > 1 {
                    toxic(p)?;
                }
            }
        }
        C::Dsurface | C::LengthParam => {
            if n != 3 {
                toxic(p)?;
            } else {
                cdt(p, d(0), if class == C::Dsurface { 5 } else { 3 })?;
                if cdt(p, d(1), 6)? && cdt(p, d(2), 6)? && !p.checks_skipped() {
                    let (a, b) = (d(1).and_then(held), d(2).and_then(held));
                    let bad = if class == C::Dsurface {
                        let first = crd(p, a, 1)?;
                        if !first || a.ok_or(NO_LAW)?.take_dim()? < 2 {
                            crd(p, b, 1)? && b.ok_or(NO_LAW)?.take_dim()? >= 2
                        } else {
                            true
                        }
                    } else {
                        crd(p, a, 1)?
                            && crd(p, b, 1)?
                            && (a.ok_or(NO_LAW)?.take_dim()? >= 2
                                || b.ok_or(NO_LAW)?.take_dim()? >= 2)
                    };
                    if bad {
                        toxic(p)?;
                    }
                }
            }
        }
        C::Map => {}
        C::Rotate | C::Transform => {
            if n == 1 {
                cdt(p, d(0), 7)?;
            } else if n != 2 {
                toxic(p)?;
            } else {
                let mut skip_rest = false;
                if cdt(p, d(0), 6)? {
                    if p.checks_skipped() {
                        skip_rest = true;
                    } else {
                        match d(0).and_then(held) {
                            Some(l) if l.return_dim()? < 4 => {}
                            _ => toxic(p)?,
                        }
                    }
                }
                if !skip_rest {
                    cdt(p, d(1), 7)?;
                }
            }
            let data = transform_items(class, data);
            return Ok(Some(Law::new(Kind::MultipleData { class, data })));
        }
        _ => unreachable!("not a multiple data class"),
    }
    Ok(Some(Law::new(Kind::MultipleData { class, data })))
}

/// A law's domain in its first input, from the empty interval the kernel's callers start with.
fn domain_of(p: &mut dyn Problems, law: &Law) -> Result<Interval> {
    let mut d = Interval::EMPTY;
    crate::domain::term_domain(p, law, 0, &mut d)?;
    Ok(d)
}

/// A MINROT over its arguments: given only a curve and a starting vector, it spans the curve's
/// range, which must be bounded; it then works out its frames.
pub(crate) fn min_rotation(p: &mut dyn Problems, mut laws: Vec<Option<Law>>) -> Result<Law> {
    if laws.len() != 4 {
        let mut range = Interval::EMPTY;
        crate::domain::term_domain(p, at(&laws, 0).ok_or(NO_LAW)?, 0, &mut range)?;
        if laws.len() == 2 && range.bound == Bound::Finite {
            laws.push(Some(Law::constant(range.low)));
            laws.push(Some(Law::constant(range.high)));
        } else {
            return Err(LawError::Hard(0x17716));
        }
    }
    let frames = crate::minrot::frames(p, &laws, false)?;
    let law = Law::new(Kind::Multiple {
        class: Class::MinRotation,
        subs: Some(laws),
    });
    law.set_state(crate::law::State::MinRotation {
        frames,
        corrected: false,
    });
    Ok(law)
}

/// What a ROTATE or TRANSFORM keeps: given only a transform, it moves its input point
/// (`VEC(X0,X1,X2)`); over a ROTATE (or, for a TRANSFORM, over a TRANSFORM), it takes that
/// law's vector and the two transforms composed, the inner one first.
pub(crate) fn transform_items(class: Class, data: Vec<LawData>) -> Vec<LawData> {
    let mut data = data;
    if data.len() == 1 {
        let input = build::multi(
            Class::Vector,
            vec![
                Law::identity(0, b'X'),
                Law::identity(1, b'X'),
                Law::identity(2, b'X'),
            ],
        );
        data.insert(0, LawData::law(Some(input)));
    }
    if data.len() != 2 {
        return data;
    }
    let Some(inner) = data[0].held_law().cloned() else {
        return data;
    };
    let merge = match inner.class() {
        Some(Class::Rotate) => true,
        Some(Class::Transform) => class == Class::Transform,
        _ => false,
    };
    if !merge {
        return data;
    }
    let Kind::MultipleData { data: own, .. } = inner.kind() else {
        return data;
    };
    let (Some(vector), Some(first)) = (own.first(), own.get(1)) else {
        return data;
    };
    let before = first.transf().copied().unwrap_or(Transf::IDENTITY);
    let t = match data[1].transf() {
        Some(after) => before.then(after),
        None => before,
    };
    vec![vector.clone(), LawData::transform(t)]
}
