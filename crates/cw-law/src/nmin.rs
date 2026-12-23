//! The kernel's numeric minimum search: a coordinate pattern search with a gradient step, and
//! the quick one-input searches built on it.

#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::Result;
use crate::eval::{RESNOR, eval1};
use crate::interval::Interval;
use crate::law::Law;
use crate::problem::Problems;

/// The smallest step the search keeps going with (the law module's default root tolerance).
const MIN_STEP: f64 = 1e-14;

/// The most function evaluations the search makes (the law module's default).
const MAX_EVALS: i32 = 10000;

/// The kernel's largest double, standing for a point outside the domain.
const OUTSIDE: f64 = f64::MAX;

/// The largest absolute coordinate (`nvector::max_coord`).
fn max_coord(v: &[f64]) -> f64 {
    let mut m = 0.0;
    for &c in v {
        let a = c.abs();
        m = if a <= m { m } else { a };
    }
    m
}

/// The vector scaled to length one, or zero when shorter than `1e-14` (`nvector::norm`).
fn norm(v: &[f64]) -> Vec<f64> {
    let mut s = 0.0;
    for &c in v {
        s += c * c;
    }
    let len = s.sqrt();
    v.iter()
        .map(|&c| if len <= 1e-14 { 0.0 } else { c / len })
        .collect()
}

fn scale(v: &[f64], k: f64) -> Vec<f64> {
    v.iter().map(|&c| k * c).collect()
}

/// What the search leaves: the best point, its value, and the last step (doubled).
pub(crate) struct Minimum {
    pub x: Vec<f64>,
    pub value: f64,
    pub step: Vec<f64>,
}

/// The kernel's `NminND` with no stopping law: searches from `x0` with steps `step0` for the
/// least value of `f` among points where `domain` is positive, stopping once a value falls
/// below `stop`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn nmin_nd(
    p: &mut dyn Problems,
    f: &mut dyn FnMut(&mut dyn Problems, &[f64]) -> Result<f64>,
    domain: &mut dyn FnMut(&mut dyn Problems, &[f64]) -> Result<f64>,
    x0: &[f64],
    step0: &[f64],
    stop: f64,
) -> Result<Minimum> {
    let n = x0.len();
    let mut x = x0.to_vec();
    let mut plus = vec![vec![0.0; n]; n];
    let mut minus = vec![vec![0.0; n]; n];
    let mut fplus = vec![0.0; n];
    let mut fminus = vec![0.0; n];
    let mut trial_x = vec![0.0; n];
    let mut fx = f(p, &x)?;
    let mut step = step0.to_vec();
    let mut evals: i32 = 1;
    let mut fails = 0;
    let mut dir = 0;
    let mut flips: i32 = 0;
    let mut last: i64 = 0;
    if !(max_coord(&step) > MIN_STEP) {
        return Ok(Minimum {
            x,
            value: fx,
            step: scale(&step, 2.0),
        });
    }
    loop {
        let mut code: i64 = 0;
        let mut trial = OUTSIDE;
        let mut all_in = true;
        for i in 0..n {
            plus[i].clone_from(&x);
            plus[i][i] = step[i] + plus[i][i];
            minus[i].clone_from(&x);
            minus[i][i] -= step[i];
        }
        for i in 0..n {
            fplus[i] = if 0.0 >= domain(p, &plus[i])? {
                all_in = false;
                OUTSIDE
            } else if last == !(i as i64) {
                fx
            } else {
                evals += 1;
                f(p, &plus[i])?
            };
            fminus[i] = if 0.0 >= domain(p, &minus[i])? {
                all_in = false;
                OUTSIDE
            } else if last == i as i64 + 1 {
                fx
            } else {
                evals += 1;
                f(p, &minus[i])?
            };
        }
        if all_in {
            let g: Vec<f64> = (0..n).map(|i| fminus[i] - fplus[i]).collect();
            let g: Vec<f64> = norm(&g)
                .iter()
                .zip(&step)
                .map(|(&gi, &si)| si * gi)
                .collect();
            if max_coord(&g) > RESNOR {
                trial_x = g.iter().zip(&x).map(|(&gi, &xi)| gi + xi).collect();
                if !(0.0 >= domain(p, &trial_x)?) {
                    trial = f(p, &trial_x)?;
                    evals += 1;
                }
            }
        }
        for i in 0..n {
            if fx > fplus[i] {
                x.clone_from(&plus[i]);
                fx = fplus[i];
                code = i as i64 + 1;
            }
            if fx > fminus[i] {
                x.clone_from(&minus[i]);
                fx = fminus[i];
                code = !(i as i64);
            }
        }
        let grow;
        if fx > trial {
            x.clone_from(&trial_x);
            fx = trial;
            code = 0x7fff_ffff;
            fails += 1;
            grow = true;
        } else {
            fails += 1;
            if code != 0 {
                grow = true;
            } else {
                step = scale(&step, 0.5);
                fails = 0;
                if dir == 1 {
                    flips += 1;
                }
                dir = -1;
                grow = false;
            }
        }
        if grow && (fails == 3 || (code != 0 && code == last)) {
            step = scale(&step, 2.0);
            fails = 0;
            if dir == -1 {
                flips += 1;
            }
            dir = 1;
        }
        last = code;
        if evals > MAX_EVALS || 1e-14 > max_coord(&step) || stop > fx {
            break;
        }
        let ni = n as i32;
        if flips > ni * 10 && f64::from(flips) > f64::from(evals.wrapping_mul(ni)) * 0.1 {
            break;
        }
        if !(max_coord(&step) > MIN_STEP) {
            break;
        }
    }
    Ok(Minimum {
        x,
        value: fx,
        step: scale(&step, 2.0),
    })
}

/// The kernel's `Nmin_quick`: the input in `[a, b]` at which `f` is least, searched from the
/// best of `samples` evenly spaced inputs with first step `step`.
pub(crate) fn nmin_quick(
    p: &mut dyn Problems,
    f: &mut dyn FnMut(&mut dyn Problems, f64) -> Result<f64>,
    a: f64,
    b: f64,
    samples: i32,
    step: f64,
    stop: f64,
) -> Result<f64> {
    let (lo, hi) = if a > b { (b, a) } else { (a, b) };
    let iv = Interval::new(lo, hi);
    let mut best_t = lo;
    let mut best = f(p, lo)?;
    let mut i = 1;
    while i < samples {
        let t = iv.interpolate(f64::from(i) / f64::from(samples - 1));
        let v = f(p, t)?;
        if best > v {
            best = v;
            best_t = t;
        }
        i += 1;
    }
    let mut g = |p: &mut dyn Problems, x: &[f64]| f(p, x[0]);
    let mut domain = |_: &mut dyn Problems, x: &[f64]| -> Result<f64> {
        Ok(if !(x[0] < lo) && !(hi < x[0]) {
            1.0
        } else {
            0.0
        })
    };
    let m = nmin_nd(p, &mut g, &mut domain, &[best_t], &[step], stop)?;
    Ok(m.x[0])
}

/// The kernel's `Nmax_quick`: [`nmin_quick`] of the law's negation.
pub(crate) fn nmax_quick(
    p: &mut dyn Problems,
    law: &Law,
    a: f64,
    b: f64,
    samples: i32,
    step: f64,
    stop: f64,
) -> Result<f64> {
    let mut f = |p: &mut dyn Problems, x: f64| -> Result<f64> { Ok(-eval1(p, law, x)?) };
    nmin_quick(p, &mut f, a, b, samples, step, -stop)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::problem::Session;

    #[test]
    fn the_quick_search_finds_the_least_value() {
        let s = &mut { Session::STOP };
        let mut f = |_: &mut dyn Problems, x: f64| -> Result<f64> { Ok((x - 0.3) * (x - 0.3)) };
        let t = nmin_quick(s, &mut f, 0.0, 1.0, 3, 1.0 / 6.0, -1.0).unwrap();
        assert!((t - 0.3).abs() < 1e-6, "{t}");
    }

    #[test]
    fn the_quick_search_stays_inside_the_range() {
        let s = &mut { Session::STOP };
        let mut f = |_: &mut dyn Problems, x: f64| -> Result<f64> { Ok(x) };
        let t = nmin_quick(s, &mut f, 2.0, 1.0, 3, 0.25, -1e300).unwrap();
        assert_eq!(t, 1.0);
    }

    #[test]
    fn the_search_stops_below_its_stopping_value() {
        let s = &mut { Session::STOP };
        let mut f = |_: &mut dyn Problems, x: f64| -> Result<f64> { Ok(-x) };
        let t = nmin_quick(s, &mut f, 0.0, 1.0, 3, 0.1, 10.0).unwrap();
        assert_eq!(t, 1.0);
    }

    #[test]
    fn norm_and_max_coord_follow_the_kernel() {
        assert_eq!(max_coord(&[-3.0, 2.0]), 3.0);
        assert_eq!(max_coord(&[]), 0.0);
        assert_eq!(norm(&[3.0, 4.0]), vec![0.6, 0.8]);
        assert_eq!(norm(&[1e-15]), vec![0.0]);
    }
}
