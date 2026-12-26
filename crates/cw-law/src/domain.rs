//! Where a law is defined: the interval each input ranges over ([`term_domain`]) and whether
//! a point lies where the law can be evaluated ([`in_domain`]).

use std::f64::consts::{FRAC_PI_2, PI};

use crate::base::{is_equal, map_into_range};
use crate::eval::{eval_p, eval1, first};
use crate::interval::Interval;
use crate::inverse::inverse;
use crate::law::{Kind, Law, need};
use crate::problem::{LawError, Problems, Result};
use crate::registry::Class;

const RESNOR: f64 = 1e-10;
const NO_DATA: LawError = LawError::Crash("a missing data item is used");

fn nth(subs: Option<&[Option<Law>]>, i: usize) -> Result<&Law> {
    subs.and_then(|s| s.get(i))
        .and_then(Option::as_ref)
        .ok_or(LawError::Crash("a missing law is used"))
}

/// The interval input `term` of `law` ranges over, written into `out`; whether the law
/// knows one. Some laws leave `out` as it was when they do not.
pub fn term_domain(p: &mut dyn Problems, law: &Law, term: i32, out: &mut Interval) -> Result<bool> {
    use Class as C;
    match law.kind() {
        Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
        Kind::Constant { .. } | Kind::Identity { .. } => {
            *out = Interval::INFINITE;
            Ok(true)
        }
        Kind::Unary { class, sub } => match class {
            C::Arcsec => Ok(false),
            C::Arccos => {
                let Some(inv) = inverse(p, need(sub)?)? else {
                    return Ok(false);
                };
                let a = eval1(p, &inv, -1.0)?;
                let b = eval1(p, &inv, 1.0)?;
                *out = if b < a {
                    Interval::new(b, a)
                } else {
                    Interval::new(a, b)
                };
                Ok(true)
            }
            C::Arccosh => {
                *out = Interval::from(1.0);
                Ok(true)
            }
            C::Arcsech => {
                *out = Interval::new(0.0, 1.0);
                Ok(true)
            }
            C::Arcsin | C::Arctanh => {
                *out = Interval::new(-1.0, 1.0);
                Ok(true)
            }
            _ => term_domain(p, need(sub)?, term, out),
        },
        Kind::Binary { class, left, right } => {
            if *class == C::Composite {
                return composite(p, need(left)?, need(right)?, term, out);
            }
            *out = Interval::INFINITE;
            let mut tmp = Interval::EMPTY;
            let a = term_domain(p, need(left)?, term, &mut tmp)?;
            out.intersect(&tmp);
            let b = term_domain(p, need(right)?, term, &mut tmp)?;
            out.intersect(&tmp);
            Ok(b && a)
        }
        Kind::Multiple {
            class: Class::MultipleCurve,
            subs,
        } => {
            *out = crate::multicur::domain(
                p,
                law,
                subs.as_deref()
                    .ok_or(LawError::Crash("a missing law is used"))?,
            )?;
            Ok(true)
        }
        Kind::Multiple { class, subs } => multiple(p, *class, subs.as_deref(), term, out),
        Kind::UnaryData { class, data } => {
            let data = data.as_ref().ok_or(NO_DATA)?;
            match class {
                C::Bs3Surface
                | C::GaussianCurvature
                | C::MaxCurvature
                | C::MeanCurvature
                | C::MinCurvature
                | C::Surface => {
                    *out = data.surface_range(term);
                    Ok(true)
                }
                C::Curvature | C::Curve | C::MinrotRail | C::Pcurve | C::Wire => {
                    let (a, b) = data.range();
                    *out = Interval::new(a, b);
                    Ok(true)
                }
                C::Patterntrans => {
                    if let Some(interval) = data.pattern_domain(term)? {
                        *out = interval;
                        Ok(true)
                    } else {
                        Ok(false)
                    }
                }
                // CURD, CURI and SPLINE_LAW inherit the unbounded domain.
                _ => {
                    *out = Interval::INFINITE;
                    Ok(true)
                }
            }
        }
        Kind::MultipleData { class, data } => {
            let held = |i: usize| -> Result<&Law> {
                data.get(i)
                    .ok_or(NO_DATA)?
                    .held_law()
                    .ok_or(LawError::Crash("a data item without a law is used as one"))
            };
            match class {
                C::Dcurve | C::Dpcurve => {
                    let (a, b) = data.first().ok_or(NO_DATA)?.range();
                    *out = Interval::new(a, b);
                    Ok(true)
                }
                C::Rotate | C::Transform => term_domain(p, held(0)?, term, out),
                C::Surfperp => term_domain(p, held(1)?, term, out),
                C::LengthParam => {
                    let distance = held(2)?;
                    let start = held(1)?;
                    if !distance.isa(0x3a)? || distance.take_dim()? >= 2 || !start.is_constant()? {
                        return Ok(false);
                    }
                    let item = data.first().ok_or(NO_DATA)?;
                    let a = eval1(p, start, 1.)?;
                    let length = crate::geometry::curve_length(item, a, item.range().1)?;
                    *out = Interval::new(0., length);
                    Ok(true)
                }
                // CURVEPERP, DSURF, DWIRE, MAP.
                _ => {
                    *out = Interval::INFINITE;
                    Ok(true)
                }
            }
        }
    }
}

fn composite(
    p: &mut dyn Problems,
    left: &Law,
    right: &Law,
    term: i32,
    out: &mut Interval,
) -> Result<bool> {
    *out = Interval::INFINITE;
    let mut tmp = Interval::EMPTY;
    let inv = inverse(p, right)?;
    let simple = right.take_dim()? == 1 && right.return_dim()? == 1;
    if let Some(inv) = inv
        && simple
        && term_domain(p, left, 0, &mut tmp)?
        && tmp.bound == crate::interval::Bound::Finite
    {
        let a = eval1(p, &inv, tmp.low)?;
        let b = eval1(p, &inv, tmp.high)?;
        if RESNOR <= (a - b).abs() {
            tmp = Interval::new(a, b);
        } else {
            tmp = Interval {
                low: a,
                high: a,
                bound: crate::interval::Bound::Finite,
            };
        }
        out.intersect(&tmp);
    }
    let r = term_domain(p, right, term, &mut tmp)?;
    out.intersect(&tmp);
    Ok(r)
}

fn multiple(
    p: &mut dyn Problems,
    class: Class,
    subs: Option<&[Option<Law>]>,
    term: i32,
    out: &mut Interval,
) -> Result<bool> {
    use Class as C;
    match class {
        C::Derivative => term_domain(p, nth(subs, 0)?, term, out),
        C::Domain | C::PermanentDomain => {
            let n = subs.map_or(0, <[_]>::len) as i64;
            let i = i64::from(term) * 2;
            if i + 1 < n {
                let i = i as usize;
                let a = first(p, nth(subs, i + 1)?, &[], None)?;
                let b = first(p, nth(subs, i + 2)?, &[], None)?;
                let tmp = Interval::new(a, b);
                let r = term_domain(p, nth(subs, 0)?, term, out)?;
                *out = tmp;
                Ok(r)
            } else {
                Ok(false)
            }
        }
        C::MinRotation => {
            let a = eval1(p, nth(subs, 2)?, 1.0)?;
            let b = eval1(p, nth(subs, 3)?, 1.0)?;
            *out = Interval::new(a, b);
            Ok(true)
        }
        C::Postrans | C::Scaletrans | C::Vectrans => {
            *out = Interval::INFINITE;
            Ok(true)
        }
        _ => {
            *out = Interval::INFINITE;
            let Some(subs) = subs else {
                return Ok(true);
            };
            let step = if class == C::Step { 2 } else { 1 };
            let mut ok = true;
            let mut i = 0;
            while i < subs.len() {
                let mut tmp = Interval::EMPTY;
                let r = term_domain(p, need(&subs[i])?, term, &mut tmp)?;
                ok = r && ok;
                if !ok {
                    break;
                }
                if class == C::Step {
                    out.join(&tmp);
                } else {
                    out.intersect(&tmp);
                }
                i += step;
            }
            Ok(ok)
        }
    }
}

/// Whether `law` can be evaluated at `x`.
pub fn in_domain(p: &mut dyn Problems, law: &Law, x: &[f64]) -> Result<bool> {
    use Class as C;
    match law.kind() {
        Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
        Kind::Unary { class, sub } => {
            let s = need(sub)?;
            if !in_domain(p, s, x)? {
                return Ok(false);
            }
            let mut v = || first(p, s, x, None);
            Ok(match class {
                C::Arccos | C::Arcsin => (-1.0..=1.0).contains(&v()?),
                C::Arccoth => {
                    let v = v()?;
                    1.0 < v || v < -1.0
                }
                C::Arccsc | C::Arcsec => {
                    let v = v()?;
                    v <= -1.0 || 1.0 <= v
                }
                C::Arccsch | C::Coth | C::Csch => !is_equal(v()?, 0.0),
                C::Arcsech => {
                    let v = v()?;
                    0.0 < v && v <= 1.0
                }
                C::Arctanh => {
                    let v = v()?;
                    -1.0 < v && v < 1.0
                }
                C::Cosh | C::Sinh => v()?.abs() < 200.0,
                C::Cot | C::Csc => {
                    let mut m = v()?;
                    map_into_range(0.0, PI, &mut m, PI, 8)?;
                    !is_equal(m, 0.0)
                }
                C::Exp => v()? < 100.0,
                C::NaturalLog => 0.0 < v()?,
                C::Sec | C::Tan => {
                    let mut m = v()?;
                    map_into_range(-FRAC_PI_2, FRAC_PI_2, &mut m, PI, 7)?;
                    !is_equal(m, FRAC_PI_2)
                }
                C::Sqrt => 0.0 <= v()?,
                _ => true,
            })
        }
        Kind::Binary { class, left, right } => {
            let (l, r) = (need(left)?, need(right)?);
            match class {
                C::Composite => {
                    if !in_domain(p, r, x)? {
                        return Ok(false);
                    }
                    let inner = eval_p(p, r, x, None)?;
                    in_domain(p, l, &inner)
                }
                C::Division => {
                    Ok(in_domain(p, l, x)? && in_domain(p, r, x)? && first(p, r, x, None)? != 0.0)
                }
                C::Exponent => {
                    if !in_domain(p, l, x)? {
                        return Ok(false);
                    }
                    let a = first(p, l, x, None)?;
                    if !in_domain(p, r, x)? {
                        return Ok(false);
                    }
                    let b = first(p, r, x, None)?;
                    Ok(
                        if (a == 0.0 && b <= 0.0) || (a < 0.0 && 1e-11 < b - b.floor()) {
                            false
                        } else if a <= 1.0 {
                            true
                        } else {
                            a.ln() * b <= 100.0
                        },
                    )
                }
                _ => Ok(in_domain(p, l, x)? && in_domain(p, r, x)?),
            }
        }
        Kind::Multiple { class, subs } => {
            let subs = subs.as_deref().unwrap_or(&[]);
            if *class == C::Log {
                let f = need(
                    subs.first()
                        .ok_or(LawError::Crash("a missing law is used"))?,
                )?;
                if !in_domain(p, f, x)? {
                    return Ok(false);
                }
                let v = first(p, f, x, None)?;
                if v <= 0.0 || v.is_nan() {
                    return Ok(false);
                }
                let mut ok = true;
                for s in &subs[1..] {
                    if !ok {
                        return Ok(ok);
                    }
                    ok = in_domain(p, need(s)?, x)?;
                }
                return Ok(ok);
            }
            let mut ok = true;
            for s in subs {
                if !ok {
                    break;
                }
                ok = in_domain(p, need(s)?, x)?;
            }
            Ok(ok)
        }
        _ => Ok(true),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{LawData, Session, str_to_law, transf::Transf};
    #[test]
    fn pattern_inputs_have_separate_index_ranges() {
        let mut session = Session::STOP;
        let data = LawData::with_pattern(vec![2, 3], vec![Transf::IDENTITY; 6]);
        let law = str_to_law(b"PATTRANS(PAT1)", &[data], &mut session)
            .unwrap()
            .unwrap();
        let mut r = Interval::EMPTY;
        for term in [0, 1] {
            assert!(term_domain(&mut session, &law, term, &mut r).unwrap());
            assert_eq!(r, Interval::new(0., f64::from(term + 1)));
        }
        assert!(!term_domain(&mut session, &law, 2, &mut r).unwrap());
    }

    #[test]
    fn curve_law_domains_use_distance_only_for_a_free_length_input() {
        use cw_geom::kernel::{curve::KernelCurve, interval::Interval as Range};
        use cw_math::{Point3, Vector3};
        let edge = LawData::with_curve(
            crate::DataKind::Curve,
            KernelCurve::Straight {
                root: Point3::new(0., 0., 0.),
                direction: Vector3::X,
                scale: 2.,
                subset: Range::new(0., 5.),
            },
            0.,
            5.,
        );
        let check = |text: &str| {
            let mut p = Session::STOP;
            let law = str_to_law(text.as_bytes(), &[Some(edge.clone())], &mut p)
                .unwrap()
                .unwrap();
            let mut range = Interval::EMPTY;
            term_domain(&mut p, &law, 0, &mut range)
                .unwrap()
                .then_some(range)
        };
        assert_eq!(
            check("LENGTH_PARAM(EDGE1,1,X)"),
            Some(Interval::new(0., 8.))
        );
        assert_eq!(check("LENGTH_PARAM(EDGE1,X,1)"), None);
        let mut carry = Session::CARRY_ON;
        let y = str_to_law(
            b"LENGTH_PARAM(EDGE1,1,Y)",
            &[Some(edge.clone())],
            &mut carry,
        )
        .unwrap()
        .unwrap();
        assert!(carry.problem_found());
        let mut range = Interval::EMPTY;
        assert!(!term_domain(&mut carry, &y, 0, &mut range).unwrap());
        assert_eq!(check("LENGTH_PARAM(EDGE1,1,2*X)"), None);
        assert_eq!(check("CURD(EDGE1)"), Some(Interval::INFINITE));
        assert_eq!(check("CURI(EDGE1)"), Some(Interval::INFINITE));
        let law = str_to_law(b"LENGTH_PARAM(EDGE1,1,X)", &[Some(edge)], &mut {
            Session::STOP
        })
        .unwrap()
        .unwrap();
        assert!(matches!(
            law.derivative(&mut { Session::STOP }, 1),
            Err(LawError::Hard(0x17701))
        ));
    }
}
