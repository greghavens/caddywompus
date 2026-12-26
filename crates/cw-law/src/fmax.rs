//! The kernel's search for the largest value of a one-variable function between two samples.
//!
//! The search splits the stretch where the function turns back (at a zero of its derivative)
//! and follows each monotonic piece to its larger end. A budget of 50 steps bounds the whole
//! search; once it runs out, a piece contributes nothing and its larger end stands.

use cw_geom::kernel::cvec::{NULL_VALUE, RESNOR};
use cw_geom::kernel::function::{RootFunction, extreme, monotonic};
use cw_geom::kernel::fval::Fval;

/// How many pieces one search may process.
const BUDGET: i32 = 50;

/// The kernel's evaluation side code for "either side".
const SIDE_ANY: i32 = 0x55;

/// The sample with the larger value; `a` when neither is larger.
fn larger(a: &Fval, b: &Fval) -> Fval {
    if a.f[0] > b.f[0] { *a } else { *b }
}

/// The largest value of `f` between `a` and `b`, as a sample; `None` where the search was
/// aborted or a needed sample could not be taken.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub fn find_maximum<F: RootFunction + ?Sized>(f: &mut F, a: &Fval, b: &Fval) -> Option<Fval> {
    if a.f[1] == NULL_VALUE || b.f[1] == NULL_VALUE {
        return Some(if a.f[0] > b.f[0] { *a } else { *b });
    }
    f.prepare_interval(a, b);
    let mut budget = BUDGET;
    let found = 'search: {
        if f.flat(a) && f.flat(b) && (a.f[0] - b.f[0]).abs() < f.epsilon() {
            let mid = (a.t + b.t) * 0.5;
            let m = f.fval(mid, SIDE_ANY)?;
            if f.state().abort != 0 {
                return None;
            }
            let top = if a.f[0] > b.f[0] { a.f[0] } else { b.f[0] };
            if m.f[0] > top + RESNOR {
                let r = if 0.0 > m.f[1] {
                    if 0.0 > a.f[1] {
                        process_mono_maximum(f, &mut budget, a, &m)
                    } else {
                        process_maximum(f, &mut budget, a, &m)
                    }
                } else if b.f[1] > 0.0 {
                    process_mono_maximum(f, &mut budget, &m, b)
                } else {
                    process_maximum(f, &mut budget, &m, b)
                };
                return Some(match r {
                    Some(r) if !(m.f[0] > r.f[0]) => r,
                    _ => m,
                });
            }
            if f.flat(&m) {
                break 'search None;
            }
            if 0.0 > m.f[1] {
                process_mono_maximum(f, &mut budget, a, &m)
            } else {
                process_mono_maximum(f, &mut budget, &m, b)
            }
        } else if a.f[1] > 0.0 && 0.0 > b.f[1] {
            process_maximum(f, &mut budget, a, b)
        } else if a.f[1] * b.f[1] < 0.0 {
            None
        } else {
            process_mono_maximum(f, &mut budget, a, b)
        }
    };
    Some(found.unwrap_or_else(|| larger(a, b)))
}

/// The largest value between `a` and `b`, whose derivatives have opposite signs: the turning
/// point between them, or, where the function is flat there, the larger of the two pieces it
/// splits the stretch into.
fn process_maximum<F: RootFunction + ?Sized>(
    f: &mut F,
    budget: &mut i32,
    a: &Fval,
    b: &Fval,
) -> Option<Fval> {
    if *budget <= 0 {
        return None;
    }
    *budget -= 1;
    let x = extreme(f, a, b, false);
    if f.state().abort != 0 {
        return None;
    }
    // The kernel reads the result without a test here: a search that finds nothing and
    // does not abort ends the restore. Nothing is found in that case.
    let x = x?;
    if !f.flat(&x) {
        return Some(x);
    }
    let mut best = x;
    if let Some(r) = process_mono_maximum(f, budget, a, &x)
        && r.f[0] > x.f[0]
    {
        best = r;
    }
    if let Some(r) = process_mono_maximum(f, budget, &x, b)
        && r.f[0] > best.f[0]
    {
        best = r;
    }
    Some(best)
}

/// The largest value between `a` and `b`, where the function may still turn back between
/// them: the turning point the monotonic test finds splits the stretch, and each part is
/// searched again.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn process_mono_maximum<F: RootFunction + ?Sized>(
    f: &mut F,
    budget: &mut i32,
    a: &Fval,
    b: &Fval,
) -> Option<Fval> {
    if *budget <= 0 {
        return None;
    }
    *budget -= 1;
    if f.fvals_equal(a, b) {
        return None;
    }
    let x = monotonic(f, a, b, None, 0);
    if f.state().abort != 0 {
        return None;
    }
    let x = x?;
    let r = if 0.0 > x.f[1] {
        if a.f[1] > 0.0 {
            process_maximum(f, budget, a, &x)
        } else {
            process_mono_maximum(f, budget, a, &x)
        }
    } else if 0.0 > b.f[1] {
        process_maximum(f, budget, &x, b)
    } else {
        process_mono_maximum(f, budget, &x, b)
    };
    let mut best = match r {
        Some(r) if !(a.f[0] > r.f[0]) => r,
        _ => *a,
    };
    if b.f[0] > best.f[0] {
        best = *b;
    }
    Some(best)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::kernel::function::Finder;

    /// `f(t) = 1 - (t - 0.3)^2`.
    struct Bump(Finder);

    impl RootFunction for Bump {
        fn state(&mut self) -> &mut Finder {
            &mut self.0
        }
        fn epsilon(&self) -> f64 {
            1e-10
        }
        fn fval(&mut self, t: f64, _side: i32) -> Option<Fval> {
            let d = t - 0.3;
            Some(Fval::new(t, 1.0 - d * d, -2.0 * d, -2.0, 0))
        }
        fn fvals_equal(&self, a: &Fval, b: &Fval) -> bool {
            (a.t - b.t).abs() < 1e-11
        }
    }

    #[test]
    fn the_turning_point_is_found() {
        let mut f = Bump(Finder::default());
        let a = f.fval(0.0, 0).unwrap();
        let b = f.fval(1.0, 0).unwrap();
        let m = find_maximum(&mut f, &a, &b).unwrap();
        assert!((m.t - 0.3).abs() < 1e-8, "{m:?}");
        assert!((m.f[0] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn a_rising_stretch_gives_its_upper_end() {
        let mut f = Bump(Finder::default());
        let a = f.fval(-1.0, 0).unwrap();
        let b = f.fval(0.0, 0).unwrap();
        let m = find_maximum(&mut f, &a, &b).unwrap();
        assert_eq!(m.t, 0.0);
    }

    #[test]
    fn a_missing_derivative_takes_the_larger_end() {
        let mut f = Bump(Finder::default());
        let mut a = f.fval(0.0, 0).unwrap();
        a.f[1] = NULL_VALUE;
        let b = f.fval(1.0, 0).unwrap();
        let m = find_maximum(&mut f, &a, &b).unwrap();
        assert_eq!(m.t, 0.0);
    }
}
