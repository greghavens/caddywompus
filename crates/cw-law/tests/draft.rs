//! DRAFT: its exact direction and the fit it is evaluated on.
//!
//! The kernel requires the first argument to be a DCUR; a restore that carries on past that
//! problem still makes the law, which lets these tests give it a plain tangent law.

use cw_law::{Law, Session, evaluate, str_to_law};

fn law(text: &str) -> Law {
    str_to_law(text.as_bytes(), &[], &mut { Session::CARRY_ON })
        .expect("reads")
        .expect("gives a law")
}

const CIRCLE_TANGENT: &str = "DOMAIN(VEC(-SIN(X),COS(X),0),0,1)";

fn draft(angle: &str) -> String {
    format!(
        "DRAFT({CIRCLE_TANGENT},VEC(0,0,1),{angle},0,0,VEC(1,0,0),VEC(1,0,0),VEC(1,0,0),VEC(1,0,0))"
    )
}

/// The exact value: the unit vector of `axis × D` turned by the angle about `D`.
fn exact(t: f64, angle: f64) -> [f64; 3] {
    let d = [-t.sin(), t.cos(), 0.0];
    // (0,0,1) × d = (-d.y, d.x, 0), the outward normal of the circle.
    let c = [-d[1], d[0], 0.0];
    // Rodrigues' rotation of c about d (perpendicular to c, both unit).
    let dxc = [
        d[1] * c[2] - d[2] * c[1],
        d[2] * c[0] - d[0] * c[2],
        d[0] * c[1] - d[1] * c[0],
    ];
    std::array::from_fn(|i| c[i] * angle.cos() + dxc[i] * angle.sin())
}

#[test]
fn a_draft_follows_its_exact_direction_within_the_fit() {
    for angle in [0.0, 0.3] {
        let l = law(&draft(&angle.to_string()));
        for s in 0..=20 {
            let t = f64::from(s) / 20.0;
            let v = evaluate(&l, &[t], None).expect("evaluates");
            let e = exact(t, angle);
            let d = ((v[0] - e[0]).powi(2) + (v[1] - e[1]).powi(2) + (v[2] - e[2]).powi(2)).sqrt();
            assert!(d < 1e-3, "angle {angle} at {t}: {v:?} against {e:?}");
        }
    }
}

#[test]
fn a_draft_is_exact_at_the_ends_of_its_fit() {
    let l = law(&draft("0.3"));
    for t in [0.0, 1.0] {
        let v = evaluate(&l, &[t], None).expect("evaluates");
        let e = exact(t, 0.3);
        assert!(
            v.iter().zip(e).all(|(a, b)| (a - b).abs() < 1e-12),
            "{v:?} {e:?}"
        );
    }
}

#[test]
fn a_closed_draft_repeats_outside_the_fit_interval() {
    // Parameterize slowly enough for the one-sided fitted tangents to agree at the seam.
    let period = 4.0 * std::f64::consts::TAU;
    let text = draft("0.3").replace("(X)", "(X/4)");
    let l = law(&text.replace("),0,1)", &format!("),0,{period})")));
    let derivative = l.derivative(&mut { Session::CARRY_ON }, 0).unwrap();
    for l in [l, derivative] {
        for t in [0.0, 0.5, 2.125] {
            let base = evaluate(&l, &[t], None).unwrap();
            for n in [-2.0, -1.0, 1.0, 3.0] {
                let v = evaluate(&l, &[t + n * period], None).unwrap();
                assert!(
                    v.iter().zip(&base).all(|(a, b)| (a - b).abs() < 1e-10),
                    "{t} {n}: {v:?}, {base:?}"
                );
            }
        }
    }
}

#[test]
fn draft_derivatives_follow_the_fitted_curve() {
    let l = law(&draft("0.3"));
    let first = l.derivative(&mut { Session::CARRY_ON }, 0).unwrap();
    let second = first.derivative(&mut { Session::CARRY_ON }, 0).unwrap();
    for (base, deriv) in [(&l, &first), (&first, &second)] {
        let h = 1e-5;
        let t = 0.37;
        let hi = evaluate(base, &[t + h], None).unwrap();
        let lo = evaluate(base, &[t - h], None).unwrap();
        let value = evaluate(deriv, &[t], None).unwrap();
        for i in 0..3 {
            assert!(((hi[i] - lo[i]) / (2. * h) - value[i]).abs() < 1e-7);
        }
    }
}
