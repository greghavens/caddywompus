//! Curves given by laws of one input.

use cw_law::lawcur::{Form, LawCurve};
use cw_law::{Law, Session, str_to_law};
use std::f64::consts::PI;

fn law(text: &str) -> Law {
    str_to_law(text.as_bytes(), &[], &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law")
}

fn curve(text: &str, lo: f64, hi: f64) -> LawCurve {
    LawCurve::new(&mut { Session::STOP }, law(text), lo, hi).expect("makes the curve")
}

#[test]
fn ends_decide_the_form() {
    assert_eq!(
        curve("VEC(COS(X),SIN(X),0)", 0.0, 2.0 * PI).form(),
        Form::Periodic
    );
    assert_eq!(curve("VEC(COS(X),SIN(X),0)", 0.0, PI).form(), Form::Open);
    // The ends meet but the direction turns back.
    assert_eq!(curve("VEC(X*(1-X),0,0)", 0.0, 1.0).form(), Form::Closed);
}

#[test]
fn points_and_derivatives_are_the_law_s() {
    let c = curve("VEC(X,X^2,X^3)", 0.0, 2.0);
    let e = c
        .evaluate(&mut { Session::STOP }, 1.5, 0, 2)
        .unwrap()
        .unwrap();
    assert_eq!(e.point, [1.5, 2.25, 3.375]);
    assert_eq!(e.derivs.len(), 2);
    assert!((e.derivs[0][2] - 6.75).abs() < 1e-12);
    assert!((e.derivs[1][1] - 2.0).abs() < 1e-12);
}

#[test]
fn a_periodic_curve_wraps_at_its_ends() {
    let c = curve("VEC(COS(X),SIN(X),X*0)", 0.0, 2.0 * PI);
    let s = &mut { Session::STOP };
    let above = c.evaluate(s, 2.0 * PI, 1, 0).unwrap().unwrap();
    let start = c.evaluate(s, 0.0, 1, 0).unwrap().unwrap();
    assert_eq!(above.point, start.point);
    let past = c.evaluate(s, 2.0 * PI + 1.0, 0, 0).unwrap().unwrap();
    let one = c.evaluate(s, 1.0, 0, 0).unwrap().unwrap();
    assert!((past.point[0] - one.point[0]).abs() < 1e-12);
}
