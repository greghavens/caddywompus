//! Pin tests for the confirmed creator-inventory gaps registered under
//! U-CRT-1 in `UNCERTAIN.md` (active since the 2026-12-21 inventory
//! resolution — the gap list matches the export table exactly).
//!
//! The gap list was checked against the full `create2d*` export inventory
//! (86 variant names in the VCS export table) and is recorded as the explicit
//! export-to-implementation mapping — [`EXPORT_IMPLEMENTED`] plus the
//! [`EXPORT_GAPS`] spellings (P-F11; the full 86-entry classification is in
//! private registry §11). The exhaustive
//! match in [`modelled_variant_name`] is the second tripwire: adding a
//! `Constraint2D` variant without updating it fails to compile, which forces
//! the mapping and `UNCERTAIN.md` to be re-checked.

use cw_solver::constraints::{Constraint2D, GeomPair, Local, pose_fn};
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

/// Explicit export-to-implementation mapping for the full `create2d*`
/// inventory (P-F11): the 86 constraint-creator export spellings paired with
/// the Rust variant label that implements them, or a confirmed gap. The full
/// 86-entry classification is in private registry §11; the committed form
/// keeps the two partitions the pin checks — the implemented exports paired
/// with their labels, and the confirmed-gap spellings. Export spellings and
/// Rust labels diverge for four families (`AngVecVec` vs `AngleVecVec`,
/// `EqualCirCir` vs `EqualRadii`, `TanCirCir` vs `TangencyCirCir`,
/// `SymmPtPtLn` vs `SymmetryPtPtLn`), so comparing the two label spaces
/// directly could miss a landed family under its other label — and the
/// hand-written label list the gap pin used to check had itself drifted (it
/// carried a `VectorsRectangularPattern2` the export table does not have).
/// `SignedDistPtPt` and `DistPtPt` are both implemented by the `DistPtPt`
/// variant (its `signed` flag selects the signed projection form), so two
/// exports map to one label.
const EXPORT_IMPLEMENTED: &[(&str, &str)] = &[
    ("AngVecVec", "AngleVecVec"),
    ("DistPtLn", "DistPtLn"),
    ("DistPtPt", "DistPtPt"),
    ("EqualCirCir", "EqualRadii"),
    ("SignedDistPtPt", "DistPtPt"),
    ("SymmPtPtLn", "SymmetryPtPtLn"),
    ("TanCirCir", "TangencyCirCir"),
];

/// The confirmed-gap export spellings (no implementation) — 79 of the 86
/// exports; the remaining 7 are in [`EXPORT_IMPLEMENTED`]. Full
/// per-entry classification: private registry §11.
const EXPORT_GAPS: &[&str] = &[
    "BodiesCircularPattern",
    "BodiesRectangularPattern",
    "BodiesRectangularPattern2",
    "CurvatureBSCurBSCur",
    "CurvatureBSCurCur",
    "CurvatureCirBSCur1",
    "CurvatureCirBSCur2",
    "CurvatureEllBSCur1",
    "CurvatureEllBSCur2",
    "CurvatureLnBSCur",
    "DistLnLn",
    "EqualEllEll",
    "GearCon",
    "MatePtBSCur",
    "MatePtCir",
    "MatePtCir2",
    "MatePtCur",
    "MatePtEll",
    "MatePtEll2",
    "MatePtPolyline",
    "OffsetCon1",
    "OffsetCon2",
    "PerpLnBSCur",
    "PerpLnCur",
    "PerpLnEll",
    "PerpLnEll2",
    "PtsCircularPattern",
    "PtsRectangularPattern",
    "PtsRectangularPattern2",
    "SignedDistCirCir",
    "SignedDistCirCir2",
    "SignedDistCirCir3",
    "SignedDistLnLn",
    "SignedDistPtLn",
    "SymmBodyBodyLn",
    "SymmCirCirLn",
    "SymmCirCirLn2",
    "SymmCirCirLn3",
    "SymmEllEllLn",
    "SymmEllEllLn2",
    "SymmEllEllLn3",
    "SymmLnLnLn",
    "SymmVecVecLn",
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
    "VariableBSplineCurve",
    "VariableCircle",
    "VariableEllipse",
    "VectorsCircularPattern",
    "VectorsRectangularPattern",
];

/// Modelled variants with no `create2d*` export (P-F11: checked against the
/// export table — there is no `create2dMatePtPt`, `create2dPerpendicular`,
/// `create2dParallel` or `create2dPointOnLine`). They come from the
/// sketch-palette side and are kept, but they are not create2d creators
/// (UNCERTAIN U-CRT-1).
const PALETTE_SIDE_VARIANTS: &[&str] = &["MatePtPt", "Perpendicular", "Parallel", "PointOnLine"];

/// U-CRT-1: every confirmed gap family is still absent from the modelled
/// creator inventory. The check runs through the explicit export-to-
/// implementation mapping (P-F11), verified 2026-12-21 against the export
/// table exactly (86 exports, identical spellings). The partition check is
/// the tripwire: every modelled variant must be accounted for by the mapping
/// or the palette-side list, so a gap family landing under a new Rust label
/// fails the pin even when its export spelling differs (the failure mode the
/// hand-written label comparison had). The exhaustive match over
/// `Constraint2D` in [`modelled_reps`] is the compile-time companion.
#[test]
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

    // The mapping covers the export inventory exactly once.
    assert_eq!(
        EXPORT_IMPLEMENTED.len() + EXPORT_GAPS.len(),
        86,
        "create2d export inventory size changed"
    );
    let mut exports: Vec<&str> = EXPORT_IMPLEMENTED
        .iter()
        .map(|(e, _)| *e)
        .chain(EXPORT_GAPS.iter().copied())
        .collect();
    exports.sort_unstable();
    exports.dedup();
    assert_eq!(
        exports.len(),
        86,
        "duplicate export spellings in the mapping"
    );

    // Every implemented export maps onto a modelled variant label.
    for (export, impl_label) in EXPORT_IMPLEMENTED {
        assert!(
            modelled.contains(impl_label),
            "export {export} maps to {impl_label}, which is not a modelled variant"
        );
    }

    // The partition: every modelled variant is either an implemented export
    // or registered palette-side. A landed gap family is neither — the pin
    // fails and the mapping plus U-CRT-1 must be updated.
    let mut implemented: Vec<&str> = EXPORT_IMPLEMENTED.iter().map(|(_, label)| *label).collect();
    implemented.sort_unstable();
    implemented.dedup();
    for label in &modelled {
        assert!(
            implemented.contains(label) || PALETTE_SIDE_VARIANTS.contains(label),
            "{label} is neither an implemented export nor palette-side — update the mapping and U-CRT-1"
        );
    }
    assert_eq!(
        implemented.len() + PALETTE_SIDE_VARIANTS.len(),
        modelled.len(),
        "the mapping and the palette-side list must partition the modelled inventory"
    );

    // The gap families — the exports with no implementation — are still absent.
    for export in EXPORT_GAPS {
        assert!(
            !modelled.contains(export),
            "gap family {export} has landed — update U-CRT-1 and the mapping"
        );
    }
}

/// U-CRT-1: `EqualEllEll` (ellipse-ellipse radius equality) has no
/// representation in the crate. Verified 2026-12-21: `EqualEllEll` is a
/// confirmed export (present in the export table, a gap in the mapping). An
/// ellipse carries two radii; `EqualRadii`
/// holds one scalar per body (the residual is `r1 - r2` over the radius table)
/// and the crate has no ellipse geometry, so the `EqualRadii` family covers
/// `EqualCirCir` only.
#[test]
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
