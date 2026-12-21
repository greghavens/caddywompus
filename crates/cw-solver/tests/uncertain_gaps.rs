//! Ignored pins for the confirmed creator-inventory gaps registered under
//! U-CRT-1 in `UNCERTAIN.md`.
//!
//! The gap list was checked against the full `create2d*` export inventory
//! (86 variant names in the VCS export table). The exhaustive match in
//! [`modelled_variant_name`] is the tripwire: adding a `Constraint2D` variant
//! without updating it fails to compile, which forces the gap list and
//! `UNCERTAIN.md` to be re-checked.

use cw_solver::constraints::{pose_fn, Constraint2D, GeomPair, Local};
use cw_solver::rigid::RigidBody;

fn geom() -> GeomPair {
    GeomPair {
        geom1: Some(0),
        geom2: Some(1),
    }
}

/// Exhaustive over the current `Constraint2D` variants: adding one without
/// updating this match fails to compile, which forces the gap list and
/// `UNCERTAIN.md` to be re-checked.
fn modelled_variant_name(c: &Constraint2D) -> &'static str {
    match c {
        Constraint2D::DistPtPt { .. } => "DistPtPt",
        Constraint2D::DistPtLn { .. } => "DistPtLn",
        Constraint2D::AngleVecVec { .. } => "AngleVecVec",
        Constraint2D::EqualRadii { .. } => "EqualRadii",
        Constraint2D::MatePtPt { .. } => "MatePtPt",
        Constraint2D::Perpendicular { .. } => "Perpendicular",
        Constraint2D::Parallel { .. } => "Parallel",
        Constraint2D::TangencyCirCir { .. } => "TangencyCirCir",
        Constraint2D::PointOnLine { .. } => "PointOnLine",
        Constraint2D::SymmetryPtPtLn { .. } => "SymmetryPtPtLn",
    }
}

/// One representative of every modelled variant, paired with its export-family
/// label.
fn modelled_reps() -> Vec<(&'static str, Constraint2D)> {
    vec![
        (
            "DistPtPt",
            Constraint2D::DistPtPt {
                geom: geom(),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            },
        ),
        (
            "DistPtLn",
            Constraint2D::DistPtLn {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            },
        ),
        (
            "AngleVecVec",
            Constraint2D::AngleVecVec {
                geom: geom(),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(1.0, 0.0),
                value: 0.0,
            },
        ),
        ("EqualRadii", Constraint2D::EqualRadii { geom: geom() }),
        (
            "MatePtPt",
            Constraint2D::MatePtPt {
                geom: geom(),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            },
        ),
        (
            "Perpendicular",
            Constraint2D::Perpendicular {
                geom: geom(),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(0.0, 1.0),
            },
        ),
        (
            "Parallel",
            Constraint2D::Parallel {
                geom: geom(),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(2.0, 0.0),
            },
        ),
        (
            "TangencyCirCir",
            Constraint2D::TangencyCirCir {
                geom: geom(),
                internal: false,
            },
        ),
        (
            "PointOnLine",
            Constraint2D::PointOnLine {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
            },
        ),
        (
            "SymmetryPtPtLn",
            Constraint2D::SymmetryPtPtLn {
                geom: geom(),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(1.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line1_body: 2,
                line2: Local::pt(1.0, 0.0),
                line2_body: 2,
            },
        ),
    ]
}

/// U-CRT-1: the confirmed `create2d*` gap families. None of these may appear
/// among the modelled variants until the family lands.
const GAP_FAMILIES: &[&str] = &[
    // Remaining distance forms.
    "DistLnLn",
    "SignedDistPtLn",
    "SignedDistLnLn",
    "SignedDistCirCir",
    "SignedDistCirCir2",
    "SignedDistCirCir3",
    // Point-on-curve mates.
    "MatePtBSCur",
    "MatePtCir",
    "MatePtCir2",
    "MatePtCur",
    "MatePtEll",
    "MatePtEll2",
    "MatePtPolyline",
    // Curve/ellipse perpendicularity.
    "PerpLnBSCur",
    "PerpLnCur",
    "PerpLnEll",
    "PerpLnEll2",
    // Other symmetry families.
    "SymmBodyBodyLn",
    "SymmCirCirLn",
    "SymmCirCirLn2",
    "SymmCirCirLn3",
    "SymmEllEllLn",
    "SymmEllEllLn2",
    "SymmEllEllLn3",
    "SymmLnLnLn",
    "SymmVecVecLn",
    // Tangency families beyond the modelled circle pair.
    "TanBSCurBSCur",
    "TanBSCurCur",
    "TanCirBSCur1",
    "TanCirBSCur2",
    "TanCirCir2",
    "TanCirCir3",
    "TanCirCir4",
    "TanCirCir5",
    "TanCirCir6",
    "TanCirCur",
    "TanCirCur2",
    "TanCirEll",
    "TanCirEll2",
    "TanCirEll3",
    "TanCirEll4",
    "TanCurCur",
    "TanEllBSCur1",
    "TanEllBSCur2",
    "TanEllCur",
    "TanEllCur2",
    "TanEllEll",
    "TanEllEll2",
    "TanEllEll3",
    "TanLnBSCur",
    "TanLnCir",
    "TanLnCir2",
    "TanLnCir3",
    "TanLnCir4",
    "TanLnCur",
    "TanLnEll",
    "TanLnEll2",
    // Misc families.
    "GearCon",
    "OffsetCon1",
    "OffsetCon2",
    "CurvatureBSCurBSCur",
    "CurvatureBSCurCur",
    "CurvatureCirBSCur1",
    "CurvatureCirBSCur2",
    "CurvatureEllBSCur1",
    "CurvatureEllBSCur2",
    "CurvatureLnBSCur",
    "BodiesCircularPattern",
    "BodiesRectangularPattern",
    "BodiesRectangularPattern2",
    "PtsCircularPattern",
    "PtsRectangularPattern",
    "PtsRectangularPattern2",
    "VectorsCircularPattern",
    "VectorsRectangularPattern",
    "VectorsRectangularPattern2",
    "VariableCircle",
    "VariableEllipse",
    "VariableBSplineCurve",
    // Ellipse equality: unrepresentable by the scalar-radius EqualRadii (see
    // pin_ellipse_equality_has_no_representation).
    "EqualEllEll",
];

/// U-CRT-1: every confirmed gap family is still absent from the modelled
/// creator inventory. The exhaustive match over `Constraint2D` in
/// [`modelled_reps`] is the compile-time tripwire.
#[test]
#[ignore = "U-CRT-1: creator inventory gaps unverified"]
fn pin_missing_creator_families() {
    let reps = modelled_reps();
    // The exhaustive match keeps the label list in sync with the variant list.
    let modelled: Vec<&str> = reps
        .iter()
        .map(|(n, c)| {
            assert_eq!(*n, modelled_variant_name(c));
            *n
        })
        .collect();
    assert_eq!(modelled.len(), 10, "modelled inventory size changed");
    for gap in GAP_FAMILIES {
        assert!(
            !modelled.contains(gap),
            "gap family {gap} has landed — update U-CRT-1 and the gap list"
        );
    }
}

/// U-CRT-1: `EqualEllEll` (ellipse-ellipse radius equality) has no
/// representation in the crate. An ellipse carries two radii; `EqualRadii`
/// holds one scalar per body (the residual is `r1 - r2` over the radius table)
/// and the crate has no ellipse geometry, so the `EqualRadii` family covers
/// `EqualCirCir` only.
#[test]
#[ignore = "U-CRT-1: ellipse equality unrepresentable"]
fn pin_ellipse_equality_has_no_representation() {
    let c = Constraint2D::EqualRadii { geom: geom() };
    assert_eq!(c.rows(), 1);
    let bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 0.0, 0.0),
    ];
    let mut out = Vec::new();
    // Equal radii → satisfied.
    c.residuals(0, pose_fn(&bs, &[2.0, 2.0]), &mut out);
    assert!(out[0].abs() < 1e-12);
    // One radius slot per body: the residual is the plain difference r1 - r2 —
    // there is no second radius to carry an ellipse's minor axis.
    c.residuals(0, pose_fn(&bs, &[2.0, 3.0]), &mut out);
    assert!((out[0] + 1.0).abs() < 1e-12, "residual {}", out[0]);
    c.residuals(0, pose_fn(&bs, &[3.0, 2.0]), &mut out);
    assert!((out[0] - 1.0).abs() < 1e-12, "residual {}", out[0]);
}
