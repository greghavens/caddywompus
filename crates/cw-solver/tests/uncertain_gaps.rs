//! Pin tests for the creator-inventory gaps registered under U-CRT-1 in
//! `UNCERTAIN.md` (active since the 2026-12-21 inventory resolution).
//!
//! The pin keeps the crate-owned checks: the family-to-implementation mapping
//! ([`IMPLEMENTED_FAMILIES`]), the dedup and cross-mapping tripwires, the
//! implemented/palette-side partition of the modelled inventory, and the
//! recorded gap families in geometry terms ([`GAP_FAMILIES`]). The exhaustive
//! match in [`modelled_variant_name`] is the second tripwire: adding a
//! `Constraint2D` variant without updating it fails to compile, which forces
//! the mapping and `UNCERTAIN.md` to be re-checked.

use cw_solver::constraints::{BodyPair, Constraint2D, Local, pose_fn};
use cw_solver::rigid::RigidBody;

fn geom() -> BodyPair {
    BodyPair {
        body_a: Some(0),
        body_b: Some(1),
    }
}

/// Exhaustive over the current `Constraint2D` variants: adding one without
/// updating this match fails to compile, which forces the gap list and
/// `UNCERTAIN.md` to be re-checked.
fn modelled_variant_name(c: &Constraint2D) -> &'static str {
    match c {
        Constraint2D::PointPointDistance { .. } => "PointPointDistance",
        Constraint2D::PointLineDistance { .. } => "PointLineDistance",
        Constraint2D::DirectionAngle { .. } => "DirectionAngle",
        Constraint2D::EqualRadii { .. } => "EqualRadii",
        Constraint2D::CoincidentPoints { .. } => "CoincidentPoints",
        Constraint2D::Perpendicular { .. } => "Perpendicular",
        Constraint2D::Parallel { .. } => "Parallel",
        Constraint2D::TangentCircles { .. } => "TangentCircles",
        Constraint2D::PointOnLine { .. } => "PointOnLine",
        Constraint2D::MirroredPoints { .. } => "MirroredPoints",
    }
}

/// One representative of every modelled variant, paired with its variant
/// label.
fn modelled_reps() -> Vec<(&'static str, Constraint2D)> {
    vec![
        (
            "PointPointDistance",
            Constraint2D::PointPointDistance {
                geom: geom(),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            },
        ),
        (
            "PointLineDistance",
            Constraint2D::PointLineDistance {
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
            "DirectionAngle",
            Constraint2D::DirectionAngle {
                geom: geom(),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(1.0, 0.0),
                value: 0.0,
            },
        ),
        ("EqualRadii", Constraint2D::EqualRadii { geom: geom() }),
        (
            "CoincidentPoints",
            Constraint2D::CoincidentPoints {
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
            "TangentCircles",
            Constraint2D::TangentCircles {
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
            "MirroredPoints",
            Constraint2D::MirroredPoints {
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

/// The implemented partition of the family-to-implementation mapping (P-F11):
/// the seven reference constraint families the crate implements, described in
/// geometry terms and paired with the Rust variant label that implements them.
/// Comparing family descriptions with Rust labels through this explicit
/// mapping keeps a landed family visible even when its label differs from its
/// description. The signed and unsigned point-point distances are both
/// implemented by the `PointPointDistance` variant (its `signed` flag selects the signed
/// projection form), so two families map to one label.
const IMPLEMENTED_FAMILIES: &[(&str, &str)] = &[
    ("angle between two directions", "DirectionAngle"),
    ("point-line distance", "PointLineDistance"),
    ("point-point distance", "PointPointDistance"),
    ("circle-circle equal radius", "EqualRadii"),
    ("signed point-point distance", "PointPointDistance"),
    ("point pair symmetric about a line", "MirroredPoints"),
    ("circle-circle tangency", "TangentCircles"),
];

/// The recorded gap families (no implementation), in geometry terms — one
/// entry per family, a few for the tangency subfamilies.
const GAP_FAMILIES: &[&str] = &[
    "body-set rectangular pattern",
    "curvature continuity between a line and a B-spline curve",
    "line-line distance",
    "ellipse-ellipse equal radii",
    "gear",
    "point on a polyline",
    "offset",
    "line-ellipse perpendicularity",
    "point-set rectangular pattern",
    "signed circle-circle distance",
    "line-line symmetry about a line",
    "circle-circle tangency variants beyond the modelled pair",
    "ellipse-ellipse tangency",
    "line-ellipse tangency",
    "variable-radius B-spline curve",
    "vector-set rectangular pattern",
];

/// Modelled variants that are not reference creator families. They come from
/// the sketch-palette side and are kept, but they are not creators of their
/// own (UNCERTAIN U-CRT-1).
const PALETTE_SIDE_VARIANTS: &[&str] = &[
    "CoincidentPoints",
    "Perpendicular",
    "Parallel",
    "PointOnLine",
];

/// U-CRT-1: every recorded gap family is still absent from the modelled
/// creator inventory. The check runs through the explicit family-to-
/// implementation mapping (P-F11), checked 2026-12-21. The partition check is
/// the tripwire: every modelled variant must be accounted for by the mapping
/// or the palette-side list, so a gap family landing under a new Rust label
/// fails the pin even when its description differs from the label (the
/// failure mode a hand-written label comparison had). The exhaustive match
/// over `Constraint2D` in [`modelled_reps`] is the compile-time companion.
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

    // The implemented families and the gap families are distinct entries.
    let mut families: Vec<&str> = IMPLEMENTED_FAMILIES
        .iter()
        .map(|(f, _)| *f)
        .chain(GAP_FAMILIES.iter().copied())
        .collect();
    families.sort_unstable();
    families.dedup();
    assert_eq!(
        families.len(),
        IMPLEMENTED_FAMILIES.len() + GAP_FAMILIES.len(),
        "duplicate family entries in the mapping"
    );

    // Every implemented family maps onto a modelled variant label.
    for (family, impl_label) in IMPLEMENTED_FAMILIES {
        assert!(
            modelled.contains(impl_label),
            "family {family} maps to {impl_label}, which is not a modelled variant"
        );
    }

    // The partition: every modelled variant is either an implemented family
    // or registered palette-side. A landed gap family is neither — the pin
    // fails and the mapping plus U-CRT-1 must be updated.
    let mut implemented: Vec<&str> = IMPLEMENTED_FAMILIES
        .iter()
        .map(|(_, label)| *label)
        .collect();
    implemented.sort_unstable();
    implemented.dedup();
    for label in &modelled {
        assert!(
            implemented.contains(label) || PALETTE_SIDE_VARIANTS.contains(label),
            "{label} is neither an implemented family nor palette-side — update the mapping and U-CRT-1"
        );
    }
    assert_eq!(
        implemented.len() + PALETTE_SIDE_VARIANTS.len(),
        modelled.len(),
        "the mapping and the palette-side list must partition the modelled inventory"
    );
    // The gap families are descriptions, not variant labels: a landed gap family
    // shows up as a new variant that breaks the partition above, not here.
}

/// U-CRT-1: ellipse-ellipse radius equality has no representation in the
/// crate. Checked 2026-12-21: it is a reference constraint family and a gap in
/// the mapping. An ellipse carries two radii; `EqualRadii` holds one scalar
/// per body (the residual is `r1 - r2` over the radius table) and the crate
/// has no ellipse geometry, so the `EqualRadii` family covers circle-circle
/// equality only.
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
