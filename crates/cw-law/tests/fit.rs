//! The kernel's spline fit to a law.

use cw_law::fit::{Fit, KnotRemoval, RESFIT, law_to_spline};
use cw_law::{Law, Session, evaluate, str_to_law};

fn law(text: &str) -> Law {
    str_to_law(text.as_bytes(), &[], &mut { Session::STOP })
        .expect("reads")
        .expect("gives a law")
}

fn fit(text: &str, lo: f64, hi: f64, removal: KnotRemoval) -> Fit {
    law_to_spline(&mut { Session::STOP }, &law(text), lo, hi, RESFIT, removal).expect("fits")
}

/// A point of the fitted cubic by de Boor's algorithm (plain, for checking only).
fn point(f: &Fit, t: f64) -> [f64; 3] {
    let k = &f.knots;
    let n = f.points.len();
    let mut span = 3;
    while span + 1 < n && k[span + 1] <= t {
        span += 1;
    }
    let mut d: Vec<[f64; 3]> = (0..4).map(|j| f.points[span - 3 + j]).collect();
    for r in 1..4 {
        for j in (r..4).rev() {
            let i = span - 3 + j;
            let den = k[i + 4 - r] - k[i];
            let a = if den == 0.0 { 0.0 } else { (t - k[i]) / den };
            for c in 0..3 {
                d[j][c] = (1.0 - a) * d[j - 1][c] + a * d[j][c];
            }
        }
    }
    d[3]
}

#[test]
fn a_line_is_one_piece_through_its_ends() {
    let f = fit("VEC(X,2*X,0)", 0.0, 1.0, KnotRemoval::Tolerant);
    assert_eq!(f.knots, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
    assert_eq!(f.points.len(), 4);
    assert_eq!(f.points[0], [0.0, 0.0, 0.0]);
    assert_eq!(f.points[3], [1.0, 2.0, 0.0]);
    assert_eq!((f.start, f.end), (0.0, 1.0));
}

#[test]
fn a_curve_is_fitted_within_the_tolerance() {
    for removal in [KnotRemoval::Tolerant, KnotRemoval::Keep, KnotRemoval::All] {
        let f = fit("VEC(COS(X),SIN(X),X)", 0.0, 3.0, removal);
        assert_eq!(f.knots.len(), f.points.len() + 4);
        assert!(f.knots.windows(2).all(|w| w[0] <= w[1]));
        for s in 0..=300 {
            let t = 3.0 * f64::from(s) / 300.0;
            let q = point(&f, t);
            let e = evaluate(&law("VEC(COS(X),SIN(X),X)"), &[t], None).expect("evaluates");
            let d = ((q[0] - e[0]).powi(2) + (q[1] - e[1]).powi(2) + (q[2] - e[2]).powi(2)).sqrt();
            assert!(d < 2.0 * RESFIT, "{removal:?} at {t}: {d}");
        }
    }
}

#[test]
fn kept_knots_are_doubled_inside() {
    let f = fit("VEC(COS(X),SIN(X),0)", 0.0, 3.0, KnotRemoval::Keep);
    let inner = &f.knots[4..f.knots.len() - 4];
    assert!(!inner.is_empty());
    assert!(
        inner.chunks(2).all(|c| c.len() == 2 && c[0] == c[1]),
        "{:?}",
        f.knots
    );
}

#[test]
fn removing_all_leaves_single_inner_knots() {
    let f = fit("VEC(COS(X),SIN(X),0)", 0.0, 3.0, KnotRemoval::All);
    let inner = &f.knots[4..f.knots.len() - 4];
    assert!(inner.windows(2).all(|w| w[0] < w[1]), "{:?}", f.knots);
}
