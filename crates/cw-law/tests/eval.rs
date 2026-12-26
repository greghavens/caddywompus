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

#[test]
fn cyclides() {
    // a = 5, b = 3 (so c = 4), d = 1.
    let p = at("CYCLIDE(5,3,1)", &[0.3, 0.7]).unwrap();
    let (cu, cv) = (0.3f64.cos(), 0.7f64.cos());
    let w = 1.0 / (5.0 - cu * 3.0 * cv);
    assert_eq!(p[0], ((3.0 - cu * 5.0 * cv) * 1.0 + 16.0 * cu) * w);
    // The angles of a point on the cyclide give it back.
    let uv = at("CYCLIDE_PERP(5,3,1)", &p).unwrap();
    let q = at("CYCLIDE(5,3,1)", &uv).unwrap();
    for (a, b) in p.iter().zip(&q) {
        assert!((a - b).abs() < 1e-9, "{p:?} vs {q:?}");
    }
    // DCYCLIDE of order (1, 0) is the derivative along u.
    let h = 1e-6;
    let d = at("DCYCLIDE(5,3,1,1,0)", &[0.3, 0.7]).unwrap();
    let up = at("CYCLIDE(5,3,1)", &[0.3 + h, 0.7]).unwrap();
    let dn = at("CYCLIDE(5,3,1)", &[0.3 - h, 0.7]).unwrap();
    for i in 0..3 {
        assert!((d[i] - (up[i] - dn[i]) / (2.0 * h)).abs() < 1e-6, "{d:?}");
    }
    // Every order is the numeric derivative of the order below it.
    let law = |n1: i32, n2: i32, u: f64, v: f64| {
        if n1 == 0 && n2 == 0 {
            at("CYCLIDE(5,3,1)", &[u, v]).unwrap()
        } else {
            at(&format!("DCYCLIDE(5,3,1,{n1},{n2})"), &[u, v]).unwrap()
        }
    };
    for (n1, n2) in [
        (0, 1),
        (1, 1),
        (2, 0),
        (0, 2),
        (3, 0),
        (2, 1),
        (1, 2),
        (0, 3),
    ] {
        let (du, lower) = if n1 > 0 {
            (true, (n1 - 1, n2))
        } else {
            (false, (n1, n2 - 1))
        };
        let d = law(n1, n2, 0.3, 0.7);
        let (up, dn) = if du {
            (
                law(lower.0, lower.1, 0.3 + h, 0.7),
                law(lower.0, lower.1, 0.3 - h, 0.7),
            )
        } else {
            (
                law(lower.0, lower.1, 0.3, 0.7 + h),
                law(lower.0, lower.1, 0.3, 0.7 - h),
            )
        };
        for i in 0..3 {
            let num = (up[i] - dn[i]) / (2.0 * h);
            assert!(
                (d[i] - num).abs() < 1e-5,
                "order ({n1},{n2}): {d:?} vs {num}"
            );
        }
    }
    // Orders summing past 3 are an error.
    assert_eq!(
        at("DCYCLIDE(5,3,1,2,2)", &[0.3, 0.7]).unwrap_err(),
        LawError::Hard(0x17701)
    );
}

fn with_transform(text: &str, x: &[f64]) -> Vec<f64> {
    let t = cw_law::transf::Transf::scale(2.0)
        .then(&cw_law::transf::Transf::translate([1.0, 2.0, 3.0]));
    let data = [Some(cw_law::data::LawData::transform(t))];
    let law = str_to_law(text.as_bytes(), &data, &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law");
    cw_law::evaluate(&law, x, None).expect("evaluates")
}

#[test]
fn rotate_moves_a_vector_and_transform_a_point() {
    assert_eq!(
        with_transform("ROTATE(VEC(X,0,0),TRANS1)", &[1.5]),
        vec![3.0, 0.0, 0.0]
    );
    assert_eq!(
        with_transform("TRANS(VEC(X,0,0),TRANS1)", &[1.5]),
        vec![4.0, 2.0, 3.0]
    );
    // Given only a transform, the law moves its input point.
    assert_eq!(
        with_transform("TRANS(TRANS1)", &[1.0, 1.0, 1.0]),
        vec![3.0, 4.0, 5.0]
    );
    // A ROTATE inside another takes both transforms, the inner first.
    assert_eq!(
        with_transform("ROTATE(ROTATE(VEC(X,0,0),TRANS1),TRANS1)", &[1.0]),
        vec![4.0, 0.0, 0.0]
    );
    assert_eq!(
        with_transform("TRANS(TRANS(VEC(X,0,0),TRANS1),TRANS1)", &[1.0]),
        vec![7.0, 6.0, 9.0]
    );
}

#[test]
fn a_trans_of_the_input_point_inverts() {
    let t = cw_law::transf::Transf::scale(2.0)
        .then(&cw_law::transf::Transf::translate([1.0, 2.0, 3.0]));
    let data = [Some(cw_law::data::LawData::transform(t))];
    let mut s = Session::STOP;
    let law = str_to_law(b"TRANS(VEC(X,Y,Z),TRANS1)", &data, &mut s)
        .expect("reads")
        .expect("gives a law");
    let inv = law
        .inverse(&mut s)
        .expect("inverts")
        .expect("has an inverse");
    let back = evaluate(&inv, &[3.0, 4.0, 5.0], None).expect("evaluates");
    assert_eq!(back, vec![1.0, 1.0, 1.0]);
    // A TRANS of anything else has none.
    let law = str_to_law(b"TRANS(VEC(X,0,0),TRANS1)", &data, &mut s)
        .expect("reads")
        .expect("gives a law");
    assert!(law.inverse(&mut s).expect("inverts").is_none());
}

#[test]
fn vanishing_scalar_quotients_use_the_first_derivatives() {
    assert_eq!(at("SIN(X)/X", &[0.]).unwrap(), [1.]);
    assert_eq!(at("(3*X)/(2*X)", &[0.]).unwrap(), [1.5]);
    assert_eq!(at("(X*X)/X", &[0.]).unwrap(), [0.]);
    assert_eq!(at("(X*X)/(X*X)", &[0.]), Err(LawError::Hard(0x1773a)));
    assert_eq!(at("1/X", &[0.]), Err(LawError::Hard(0x1771c)));
}
