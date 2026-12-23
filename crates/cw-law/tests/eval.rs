//! Evaluating laws read from text.

use cw_law::{LawError, Session, evaluate, str_to_law};

fn at(text: &str, x: &[f64]) -> Result<Vec<f64>, LawError> {
    let law = str_to_law(text.as_bytes(), &[], &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law");
    evaluate(&law, x, None)
}

#[test]
fn arithmetic() {
    assert_eq!(at("X^2+1", &[3.0]).unwrap(), vec![10.0]);
    assert_eq!(at("X*Y-Z", &[2.0, 3.0, 1.0]).unwrap(), vec![5.0]);
    assert_eq!(at("VEC(X,1,2)*2", &[1.5]).unwrap(), vec![3.0, 2.0, 4.0]);
    assert_eq!(
        at("VEC(X,1)+VEC(1,1,1)", &[1.0]).unwrap(),
        vec![2.0, 2.0, 1.0]
    );
    assert_eq!(at("1-VEC(X,1,2)", &[0.5]).unwrap(), vec![0.5, -1.0, -2.0]);
}

#[test]
fn the_kernels_quirks() {
    // DOT of two scalars adds them; ARCCOT of a positive number lies above pi.
    assert_eq!(at("DOT(X,2)", &[3.0]).unwrap(), vec![5.0]);
    assert_eq!(at("DOT(VEC(1,2,3),VEC(X,1,1))", &[2.0]).unwrap(), vec![7.0]);
    let v = at("ARCCOT(1)", &[0.0]).unwrap()[0];
    assert!((v - (std::f64::consts::FRAC_PI_4 + std::f64::consts::PI)).abs() < 1e-15);
    assert_eq!(at("PRIME?(1)", &[0.0]).unwrap(), vec![1.0]);
    assert_eq!(at("PRIME?(9)", &[0.0]).unwrap(), vec![0.0]);
    assert_eq!(at("PRIME?(13)", &[0.0]).unwrap(), vec![1.0]);
}

#[test]
fn evaluation_errors() {
    assert_eq!(at("SQRT(X)", &[-1.0]).unwrap_err(), LawError::Hard(0x1772c));
    assert_eq!(at("SQRT(X)", &[-1e-12]).unwrap(), vec![0.0]);
    assert_eq!(at("1/X", &[1e-12]).unwrap_err(), LawError::Hard(0x1771c));
    assert_eq!(at("LN(X)", &[0.0]).unwrap_err(), LawError::Hard(0x1772a));
    assert_eq!(at("(-2)^X", &[0.5]).unwrap_err(), LawError::Hard(0x1773e));
    assert_eq!(at("(-2)^X", &[3.0]).unwrap(), vec![-8.0]);
    assert_eq!(
        at("VEC(1,X)*VEC(1,1)", &[1.0]).unwrap_err(),
        LawError::Hard(0x1771a)
    );
}

#[test]
fn conditions_and_pieces() {
    assert_eq!(at("STEP(X,1,2*X)", &[0.5]).unwrap(), vec![0.5]);
    assert_eq!(at("STEP(X,1,2*X)", &[2.0]).unwrap(), vec![4.0]);
    assert_eq!(at("PIECEWISE(X<0,-X,X)", &[-2.0]).unwrap(), vec![2.0]);
    assert_eq!(at("TERM(VEC(4,5,6),2)", &[0.0]).unwrap(), vec![5.0]);
    assert_eq!(at("MOD(X,3)", &[-1.0]).unwrap(), vec![2.0]);
    assert_eq!(at("MAX(X,1,3)", &[2.0]).unwrap(), vec![3.0]);
}

#[test]
fn too_few_inputs_is_a_crash() {
    assert!(matches!(at("X+Y", &[1.0]), Err(LawError::Crash(_))));
}

#[test]
fn transforms() {
    let frame = "VEC(0,1,0,-1,0,0,0,0,1,5,6,7,2)";
    // The x axis goes to y; the scale applies before the translation.
    assert_eq!(
        at(&format!("POSTRANS(VEC(X,0,0),{frame})"), &[1.0]).unwrap(),
        vec![5.0, 8.0, 7.0]
    );
    assert_eq!(
        at(&format!("VECTRANS(VEC(X,0,0),{frame})"), &[1.0]).unwrap(),
        vec![0.0, 2.0, 0.0]
    );
    assert_eq!(
        at(&format!("SCALETRANS(X,{frame})"), &[3.0]).unwrap(),
        vec![6.0]
    );
    // A scalar transform law is the identity.
    assert_eq!(at("SCALETRANS(X,2)", &[3.0]).unwrap(), vec![3.0]);
    // A scalar position that is not zero at the kernel's probe point is an error.
    assert_eq!(
        at(&format!("POSTRANS(X,{frame})"), &[1.0]).unwrap_err(),
        LawError::Hard(0x17703)
    );
    // CROSS takes scalars as zero vectors.
    assert_eq!(
        at("CROSS(X,VEC(1,0,0))", &[1.0]).unwrap(),
        vec![0.0, 0.0, 0.0]
    );
    assert_eq!(
        at("CROSS(VEC(1,0,0),VEC(0,1,0))", &[0.0]).unwrap(),
        vec![0.0, 0.0, 1.0]
    );
}
