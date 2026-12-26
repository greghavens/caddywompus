//! The kernel's spline fit of a law curve (`sg_curve_law`) and the parameter-space spline it
//! makes for a law parameter curve (`law_par_cur::make_bs2_curve`).

use cw_geom::kernel::spline_curve::Bs3;

use crate::Result;
use crate::approx::{Settings, SplineForm, make_approx};
use crate::build;
use crate::data::LawData;
use crate::eval::eval1;
use crate::fit::{KnotRemoval, RESFIT, law_to_spline};
use crate::interval::{Interval, RESABS};
use crate::law::{Kind, Law};
use crate::lawcur::{Form, LawCurve, end_form};
use crate::nmin::nmax_quick;
use crate::problem::{LawError, Problems};
use crate::registry::Class;

/// The version from which the fit is the kernel's general curve approximation.
const CUSTOM_CUR_FROM: i32 = 2_200_000;

/// The approximation settings of `intcurve::custom_cur` (through `int_cur::build_approx`).
pub(crate) const CUSTOM_CUR: Settings = Settings {
    allow_kinks: false,
    keep_on_hull_failure: false,
    reduce_tolerance: false,
    skip_chord_test: false,
    hull_resabs: RESABS,
    max_pieces: 50000,
    coord_limit: 1e18,
};

/// A law curve with the spline the kernel fits to it.
#[derive(Clone, Debug)]
pub struct LawFit {
    /// The curve, following the law chosen for it.
    pub curve: LawCurve,
    /// The fitted cubic spline and its form; none when the fit failed or was not asked for.
    pub fit: Option<(Bs3, SplineForm)>,
    /// The largest error of the fit: `-1` when the fit failed, the tolerance asked for when none
    /// was made.
    pub fitol: f64,
}

/// The kernel's `sg_curve_law` with splits at known breaks: the curve of `law` over `[t0, t1]`
/// (the law's simplified form, unless that strays `resabs` or more from it), fitted to `tol`
/// (`resfit` below `1e-11`; no fit when negative).
pub fn sg_curve_law(
    p: &mut dyn Problems,
    law: &Law,
    t0: f64,
    t1: f64,
    tol_in: f64,
) -> Result<LawFit> {
    let simple = crate::simplify::simplify(p, law, 1)?;
    let diff = build::minus(law.clone(), simple.clone());
    let size = crate::make::unary(p, Class::Size, Some(diff))?
        .ok_or(LawError::Crash("a SIZE law was not made"))?;
    let step = Interval::new(t0, t1).length() / 6.0;
    let at = nmax_quick(p, &size, t0, t1, 3, step, RESABS)?;
    let e = eval1(p, &size, at)?;
    let chosen = if RESABS <= e { law.clone() } else { simple };
    let tol = if 0.0 <= tol_in {
        if tol_in < 1e-11 { RESFIT } else { tol_in }
    } else {
        -1.0
    };
    let curve = LawCurve::new(p, chosen, t0, t1)?;
    if 0.0 <= tol && p.version() < CUSTOM_CUR_FROM {
        return legacy_fit(p, curve, tol);
    }
    let mut fit = None;
    let mut fitol = tol_in;
    if 0.0 <= tol {
        let a = make_approx(&curve, p, curve.range(), tol, CUSTOM_CUR)?;
        fitol = if a.spline.is_some() { a.max_err } else { -1.0 };
        fit = a.spline;
    }
    Ok(LawFit { curve, fit, fitol })
}

/// The earlier path refines Bézier spans, then measures the resulting spline
/// independently at two samples per control point plus the two endpoints.
fn legacy_fit(p: &mut dyn Problems, curve: LawCurve, tol: f64) -> Result<LawFit> {
    let (lo, hi) = curve.range();
    let fit = law_to_spline(p, curve.law(), lo, hi, tol, KnotRemoval::Tolerant)?;
    let spline = Bs3 {
        degree: 3,
        points: fit.points,
        knots: fit.knots,
        weights: None,
        periodic: false,
    };
    let intervals = 2 * spline.points.len() + 1;
    let step = (fit.end - fit.start) / intervals as f64;
    let mut t = fit.start;
    let mut worst = 0_f64;
    for _ in 0..=intervals {
        let point = crate::frame::position_side(p, curve.law(), t, None)?;
        let approx = spline.evaluate_sided(t, 0, 0)[0];
        let d = std::array::from_fn(|i| point[i] - approx[i]);
        worst = worst.max(cw_geom::kernel::cvec::len_sq(d));
        t += step;
    }
    let form = match curve.form() {
        Form::Open => SplineForm::Open,
        Form::Closed => SplineForm::Closed,
        Form::Periodic => SplineForm::Periodic,
    };
    Ok(LawFit {
        curve,
        fit: Some((spline, form)),
        fitol: worst.sqrt(),
    })
}

/// A cubic spline in a surface's parameter space.
#[derive(Clone, Debug, PartialEq)]
pub struct Bs2 {
    /// The degree.
    pub degree: usize,
    /// The knots.
    pub knots: Vec<f64>,
    /// The control points, `(u, v)`.
    pub points: Vec<[f64; 2]>,
    /// How its ends meet.
    pub form: Form,
}

/// The kernel's `law_par_cur::make_bs2_curve`: the spline through the first two outputs of
/// `law` over `[t0, t1]`, fitted to `tol`, given the form the surface curve it maps to takes
/// (periodic only when `not_periodic` is false). None when the fit fails.
pub fn make_bs2_curve(
    p: &mut dyn Problems,
    law: &Law,
    t0: f64,
    t1: f64,
    surface: LawData,
    tol: f64,
    not_periodic: bool,
) -> Result<Option<Bs2>> {
    let uv = build::vector(vec![
        build::term(law.clone(), 1),
        build::term(law.clone(), 2),
        build::konst(0.0),
    ]);
    let fit = sg_curve_law(p, &uv, t0, t1, tol)?;
    let Some((bs3, _)) = fit.fit else {
        return Ok(None);
    };
    let surf = Law::new(Kind::UnaryData {
        class: Class::Surface,
        data: Some(surface),
    });
    let on_surface = build::bin(Class::Composite, surf, law.clone());
    let form = match end_form(p, &on_surface, t0, t1)? {
        Form::Periodic if not_periodic => Form::Closed,
        f => f,
    };
    Ok(Some(Bs2 {
        degree: bs3.degree,
        knots: bs3.knots,
        points: bs3.points.iter().map(|q| [q[0], q[1]]).collect(),
        form,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parse::str_to_law;
    use crate::problem::Session;

    #[test]
    fn legacy_fit_uses_refined_spans_and_measures_the_result() {
        let s = &mut Session::STOP.at_version(CUSTOM_CUR_FROM - 1);
        let law = str_to_law(b"VEC(X,X^4,0)", &[], s).unwrap().unwrap();
        let f = sg_curve_law(s, &law, 0., 1., 1e-4).unwrap();
        let (bs, form) = f.fit.unwrap();
        assert_eq!(form, SplineForm::Open);
        assert!(bs.points.len() > 4);
        assert!(f.fitol > 0. && f.fitol <= 1e-4);
        for i in 0..=100 {
            let t = f64::from(i) / 100.;
            let q = bs.evaluate_sided(t, 0, 0)[0];
            assert!((q[0] - t).abs() < 1e-4 && (q[1] - t.powi(4)).abs() < 1e-4);
        }
    }

    #[test]
    fn a_circle_law_is_fitted_within_its_tolerance() {
        let s = &mut { Session::STOP };
        let law = str_to_law("VEC(COS(X),SIN(X),0)".as_bytes(), &[], s)
            .unwrap()
            .unwrap();
        let f = sg_curve_law(s, &law, 0.0, 1.0, 1e-6).unwrap();
        let (bs, form) = f.fit.unwrap();
        assert_eq!(form, SplineForm::Open);
        assert_eq!(bs.degree, 3);
        assert!(f.fitol > 0.0 && f.fitol <= 1e-6);
    }

    #[test]
    fn a_negative_tolerance_asks_for_no_fit() {
        let s = &mut { Session::STOP };
        let law = str_to_law("VEC(X,X^2,0)".as_bytes(), &[], s)
            .unwrap()
            .unwrap();
        let f = sg_curve_law(s, &law, 0.0, 1.0, -1.0).unwrap();
        assert!(f.fit.is_none());
        assert_eq!(f.fitol, -1.0);
    }

    #[test]
    fn the_law_is_simplified_when_that_keeps_its_values() {
        let s = &mut { Session::STOP };
        let law = str_to_law("VEC(X+0,X*1,0)".as_bytes(), &[], s)
            .unwrap()
            .unwrap();
        let f = sg_curve_law(s, &law, 0.0, 1.0, 1e-6).unwrap();
        assert!(!std::rc::Rc::ptr_eq(&f.curve.law().0, &law.0));
    }
}
