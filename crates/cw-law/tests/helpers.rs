//! Laws that build a law for themselves when they are made: FRENET, NORM, SIZE and SURFNORM.

use cw_law::{Law, Session, evaluate, str_to_law};

fn law(text: &str) -> Law {
    str_to_law(text.as_bytes(), &[], &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law")
}

fn at(text: &str, x: &[f64]) -> Vec<f64> {
    evaluate(&law(text), x, None).expect("evaluates")
}

fn close(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(p, q)| (p - q).abs() <= 1e-12)
}

#[test]
fn norm_is_the_unit_vector() {
    let v = at("NORM(VEC(X,2*X,2*X))", &[3.0]);
    assert!(close(&v, &[1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0]), "{v:?}");
}

#[test]
fn size_is_the_length() {
    assert!(close(&at("SIZE(VEC(3,4,0))", &[]), &[5.0]));
    assert!(close(&at("SIZE(VEC(X,0,0))", &[-2.0]), &[2.0]));
}

#[test]
fn surfnorm_is_the_cross_product_of_the_partials() {
    let v = at("SURFNORM(VEC(X,Y,X*Y))", &[2.0, 3.0]);
    // d/dX = (1, 0, Y), d/dY = (0, 1, X); their cross product is (-Y, -X, 1).
    assert!(close(&v, &[-3.0, -2.0, 1.0]), "{v:?}");
}

#[test]
fn frenet_is_the_principal_normal() {
    let v = at("FRENET(VEC(COS(X),SIN(X),0))", &[0.0]);
    assert!(close(&v, &[-1.0, 0.0, 0.0]), "{v:?}");
    let v = at("FRENET(VEC(2*COS(X),2*SIN(X),X))", &[0.0]);
    assert!(close(&v, &[-1.0, 0.0, 0.0]), "{v:?}");
}

#[test]
fn helpers_differentiate_and_simplify() {
    let n = law("NORM(VEC(X,1,0))");
    let d = n
        .derivative(&mut { Session::STOP }, 0)
        .expect("differentiates");
    // d/dX of (X, 1, 0)/sqrt(X^2+1) at X = 0 is (1, 0, 0).
    let v = evaluate(&d, &[0.0], None).expect("evaluates");
    assert!(close(&v, &[1.0, 0.0, 0.0]), "{v:?}");
    let s = law("SIZE(VEC(3,4,0))")
        .simplified(&mut { Session::STOP })
        .expect("simplifies");
    assert!(s.is_constant().unwrap());
    assert!(close(&evaluate(&s, &[], None).unwrap(), &[5.0]));
}

#[test]
fn two_argument_arctan_differentiates_through_its_pieces() {
    let d = |text: &str, which: i32, x: &[f64]| {
        let d = law(text)
            .derivative(&mut { Session::STOP }, which)
            .expect("differentiates");
        evaluate(&d, x, None).expect("evaluates")
    };
    // d/dX atan2(X, 1) = 1 / (1 + X^2).
    assert!(close(&d("ARCTAN(X,1)", 0, &[0.0]), &[1.0]));
    // d/dX atan2(1, X) = -1 / (1 + X^2), on each side of X = 0.
    assert!(close(&d("ARCTAN(1,X)", 0, &[1.0]), &[-0.5]));
    assert!(close(&d("ARCTAN(1,X)", 0, &[-1.0]), &[-0.5]));
    assert!(close(
        &evaluate(&law("ARCTAN(1,X)"), &[-1.0], None).unwrap(),
        &[0.75 * std::f64::consts::PI]
    ));
}

#[test]
fn bend_wraps_a_line_round_a_circle() {
    let half_pi = std::f64::consts::FRAC_PI_2;
    let v = at(
        "BEND(VEC(0,0,0),VEC(1,0,0),VEC(0,1,0),1)",
        &[0.0, -1.0, half_pi],
    );
    assert!(close(&v, &[0.0, 0.0, 1.0]), "{v:?}");
    let v = at(
        "BEND(VEC(0,0,0),VEC(1,0,0),VEC(0,1,0),1)",
        &[0.0, -1.0, 0.0],
    );
    assert!(close(&v, &[0.0, -1.0, 0.0]), "{v:?}");
}

#[test]
fn unbend_unrolls_a_circle_onto_a_line() {
    let text = "UNBEND(VEC(0,0,0),VEC(0,0,1),VEC(1,0,0),1)";
    let half_pi = std::f64::consts::FRAC_PI_2;
    assert!(close(&at(text, &[0.0, 1.0, 0.0]), &[-1.0, half_pi, 0.0]));
    assert!(close(&at(text, &[-1.0, 0.0, 2.0]), &[-1.0, 0.0, 2.0]));
    let u = law(text);
    for i in 0..3 {
        let d = u
            .derivative(&mut { Session::STOP }, i)
            .expect("differentiates");
        assert_eq!(
            evaluate(&d, &[0.0, 1.0, 0.0], None)
                .expect("evaluates")
                .len(),
            3
        );
    }
}

#[test]
fn twist_turns_a_vector_about_the_tangent() {
    let half_pi = std::f64::consts::FRAC_PI_2;
    let v = at("TWIST(VEC(1,0,0),VEC(0,0,X),X)", &[half_pi]);
    assert!(close(&v, &[0.0, 1.0, 0.0]), "{v:?}");
    let v = at("TWIST(VEC(1,0,0),VEC(0,0,X),X)", &[0.0]);
    assert!(close(&v, &[1.0, 0.0, 0.0]), "{v:?}");
}

#[test]
fn d_is_the_numeric_derivative() {
    let v = at("D(X^3,X)", &[2.0]);
    assert!((v[0] - 12.0).abs() <= 1e-6, "{v:?}");
    let v = at("D(X^3,X,2)", &[2.0]);
    assert!((v[0] - 12.0).abs() <= 1e-4, "{v:?}");
    let v = at("D(X*Y,Y)", &[5.0, 1.0]);
    assert!((v[0] - 5.0).abs() <= 1e-6, "{v:?}");
}

#[test]
fn minrot_carries_a_vector_along_a_curve() {
    // The normal of a planar circle is carried unchanged.
    let v = at("MINROT(VEC(COS(X),SIN(X),0),VEC(0,0,1),0,3)", &[1.5]);
    assert!(close(&v, &[0.0, 0.0, 1.0]), "{v:?}");
    // On a line, the starting vector loses its part along the line.
    let v = at("MINROT(VEC(X,0,0),VEC(1,1,0),0,1)", &[0.25]);
    assert!(close(&v, &[0.0, 1.0, 0.0]), "{v:?}");
    // Given a curve with a bounded range, it spans that range.
    let v = at("MINROT(DOMAIN(VEC(X,0,0),0,1),VEC(0,1,0))", &[0.5]);
    assert!(close(&v, &[0.0, 1.0, 0.0]), "{v:?}");
}

#[test]
fn minrot_with_the_correction_stays_perpendicular() {
    let l = law("MINROT(VEC(COS(X),SIN(X),X),VEC(0,0,1),0,2)");
    l.set_alt_eval(&mut { Session::STOP }, true).expect("steps");
    let v = evaluate(&l, &[1.0], None).expect("evaluates");
    let t = [-(1.0f64).sin(), (1.0f64).cos(), 1.0];
    let along = v[0] * t[0] + v[1] * t[1] + v[2] * t[2];
    assert!(along.abs() <= 1e-6, "{v:?}");
}

#[test]
fn minrot_differentiates_numerically() {
    let l = law("MINROT(VEC(X,0,0),VEC(0,1,0),0,1)");
    let d = l
        .derivative(&mut { Session::STOP }, 0)
        .expect("differentiates");
    let v = evaluate(&d, &[0.5], None).expect("evaluates");
    assert!(close(&v, &[0.0, 0.0, 0.0]), "{v:?}");
}

const TWO_LINES: &str = "MULTI_CUR(DOMAIN(VEC(X,0,0),0,1),DOMAIN(VEC(1,X,0),0,1),0)";

#[test]
fn multi_cur_joins_curves_end_to_end() {
    assert!(close(&at(TWO_LINES, &[0.5]), &[0.5, 0.0, 0.0]));
    assert!(close(&at(TWO_LINES, &[1.5]), &[1.0, 0.5, 0.0]));
    // At the join, either side gives the shared point.
    let l = law(TWO_LINES);
    for side in [-1, 1] {
        let v = evaluate(&l, &[1.0], Some(side)).expect("evaluates");
        assert!(close(&v, &[1.0, 0.0, 0.0]), "{side}: {v:?}");
    }
    // The last argument moves where the joined parameter starts.
    let v = at(
        "MULTI_CUR(DOMAIN(VEC(X,0,0),0,1),DOMAIN(VEC(1,X,0),0,1),10)",
        &[11.5],
    );
    assert!(close(&v, &[1.0, 0.5, 0.0]), "{v:?}");
}

#[test]
fn multi_cur_differentiates_segment_by_segment() {
    let d = law(TWO_LINES)
        .derivative(&mut { Session::STOP }, 0)
        .expect("differentiates");
    assert!(close(
        &evaluate(&d, &[0.5], None).expect("evaluates"),
        &[1.0, 0.0, 0.0]
    ));
    assert!(close(
        &evaluate(&d, &[1.5], None).expect("evaluates"),
        &[0.0, 1.0, 0.0]
    ));
}

#[test]
fn surfvec_projects_a_vector_onto_the_parameters() {
    let v = at("SURFVEC(VEC(X,Y,0),VEC(1,2,3),VEC(X,0))", &[0.25]);
    let l = 5f64.sqrt();
    assert!(close(&v, &[1.0 / l, 2.0 / l, 0.25, 0.0]), "{v:?}");
    let v = at("SURFVEC(VEC(X,X+Y,Y),VEC(0,1,1),VEC(X,X))", &[0.5]);
    assert!(close(&v, &[0.0, 1.0, 0.5, 0.5]), "{v:?}");
}

#[test]
fn surfvec_steps_off_a_degenerate_parameter() {
    // Where one parameter's derivative vanishes the direction is the other parameter's,
    // pointing in from the nearer end of the domain (here the unbounded one, read as [1, 0]),
    // and the vanishing parameter is where the surface, a step inside that end, reaches
    // furthest along the vector.
    let v = at("SURFVEC(VEC(X*Y,Y,0),VEC(1,2,3),VEC(X,0))", &[0.5]);
    assert_eq!(v, vec![0.0, -1.0, 0.0, 0.0]);
    let v = at(
        "SURFVEC(VEC(X*Y,Y,Y*(X-0.3)*(X-0.3)),VEC(0,0,1),VEC(X,0))",
        &[0.5],
    );
    assert_eq!(&v[..2], &[0.0, -1.0]);
    assert!((v[2] - 0.3).abs() < 1e-7 && v[3] == 0.0, "{v:?}");
    let v = at("SURFVEC(VEC(X,X*Y,0),VEC(1,2,3),VEC(0,X))", &[0.5]);
    assert_eq!(v, vec![-1.0, 0.0, 0.0, 0.0]);
    let v = at(
        "SURFVEC(VEC(X,X*Y,X*(Y-0.7)*(Y-0.7)),VEC(0,0,1),VEC(0,X))",
        &[0.5],
    );
    assert_eq!(&v[..3], &[-1.0, 0.0, 0.0]);
    assert!((v[3] - 0.7).abs() < 1e-7, "{v:?}");
}
