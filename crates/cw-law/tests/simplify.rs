//! Simplifying laws and taking their derivatives.

use cw_law::{Class, Law, Session, evaluate, str_to_law};

fn law(text: &str) -> Law {
    str_to_law(text.as_bytes(), &[], &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law")
}

fn simple(text: &str) -> Law {
    law(text)
        .simplified(&mut { Session::STOP })
        .expect("simplifies")
}

fn value(l: &Law, x: &[f64]) -> Vec<f64> {
    evaluate(l, x, None).expect("evaluates")
}

fn close(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(p, q)| (p - q).abs() <= 1e-9 * (1.0 + q.abs()))
}

#[test]
fn constant_arithmetic_folds() {
    for (text, want) in [
        ("2+3", 5.0),
        ("2*3", 6.0),
        ("6/3", 2.0),
        ("2^3", 8.0),
        ("5-2", 3.0),
    ] {
        let s = simple(text);
        assert!(s.is_constant().unwrap(), "{text}");
        assert_eq!(value(&s, &[]), vec![want], "{text}");
    }
}

#[test]
fn identities_drop_out() {
    for text in ["X+0", "0+X", "X*1", "1*X", "X^1"] {
        let s = simple(text);
        assert_eq!(s.class(), None, "{text}");
        assert!(!s.is_constant().unwrap(), "{text}");
        assert_eq!(value(&s, &[2.5]), vec![2.5], "{text}");
    }
    let zero = simple("0*X");
    assert!(zero.is_constant().unwrap());
    assert_eq!(value(&zero, &[7.0]), vec![0.0]);
}

#[test]
fn division_is_rewritten() {
    assert_ne!(simple("X/Y").class(), Some(Class::Division));
}

#[test]
fn pythagorean_sum_is_one() {
    let s = simple("cos(X)^2+sin(X)^2");
    assert!(s.is_constant().unwrap());
    assert_eq!(value(&s, &[0.3]), vec![1.0]);
}

#[test]
fn simplification_keeps_the_value() {
    let samples: [&[f64]; 3] = [&[0.4, 1.3, -0.7], &[1.1, -2.0, 0.5], &[2.0, 0.25, 3.0]];
    for text in [
        "X+X",
        "2*X+3*X",
        "X*X*X",
        "(X+1)*(X-1)",
        "X/Y+Z",
        "-X+Y*2-Z",
        "sin(X)*cos(Y)+X^2",
        "DOT(VEC(X,Y,Z),VEC(1,2,3))",
        "exp(X)*exp(Y)",
        "(X+Y)^2-X",
    ] {
        let original = law(text);
        let s = simple(text);
        for x in samples {
            assert!(
                close(&value(&s, x), &value(&original, x)),
                "{text} at {x:?}"
            );
        }
    }
}

#[test]
fn simplifying_again_gives_the_same_law() {
    let s = simple("2*X+3*X+sin(Y)");
    let again = s.simplified(&mut { Session::STOP }).unwrap();
    assert!(again.same_node(&s));
}

#[test]
fn derivatives() {
    let cases: [(&str, &[f64], f64); 6] = [
        ("X^2", &[3.0], 6.0),
        ("sin(X)", &[0.0], 1.0),
        ("cos(X)", &[0.0], 0.0),
        ("exp(X)", &[0.0], 1.0),
        ("X*Y", &[2.0, 5.0], 5.0),
        ("3*X+7", &[1.0], 3.0),
    ];
    for (text, x, want) in cases {
        let d = law(text)
            .derivative(&mut { Session::STOP }, 0)
            .expect("differentiates");
        assert!(close(&value(&d, x), &[want]), "d/dx {text} at {x:?}");
    }
    let dy = law("X*Y").derivative(&mut { Session::STOP }, 1).unwrap();
    assert!(close(&value(&dy, &[2.0, 5.0]), &[2.0]));
}
