//! The constraint inventory: one representative of every `Constraint2D` variant, its
//! row count, the bodies it addresses and its residual forms. The exhaustive match in
//! [`modelled_variant_name`] fails to compile when a variant is added without updating
//! this file.

use cw_solver::constraints::{BodyPair, Constraint2D, DimVar, Local, pose_fn};
use cw_solver::rigid::RigidBody;

fn geom() -> BodyPair {
    BodyPair {
        body_a: Some(0),
        body_b: Some(1),
    }
}

/// Exhaustive over the current `Constraint2D` variants: adding one without updating
/// this match fails to compile.
fn modelled_variant_name(c: &Constraint2D) -> &'static str {
    match c {
        Constraint2D::PointPointDistance { .. } => "PointPointDistance",
        Constraint2D::PointLineDistance { .. } => "PointLineDistance",
        Constraint2D::LineLineDistance { .. } => "LineLineDistance",
        Constraint2D::SignedLineLineDistance { .. } => "SignedLineLineDistance",
        Constraint2D::SignedPointLineDistance { .. } => "SignedPointLineDistance",
        Constraint2D::DirectionAngle { .. } => "DirectionAngle",
        Constraint2D::EqualRadii { .. } => "EqualRadii",
        Constraint2D::CoincidentPoints { .. } => "CoincidentPoints",
        Constraint2D::Perpendicular { .. } => "Perpendicular",
        Constraint2D::Parallel { .. } => "Parallel",
        Constraint2D::TangentCircles { .. } => "TangentCircles",
        Constraint2D::TangentLineCircle { .. } => "TangentLineCircle",
        Constraint2D::PointOnCircle { .. } => "PointOnCircle",
        Constraint2D::RadiusDistance { .. } => "RadiusDistance",
        Constraint2D::SignedPointLineRadius { .. } => "SignedPointLineRadius",
        Constraint2D::SignedPointLineLimit { .. } => "SignedPointLineLimit",
        Constraint2D::PointPointLimit { .. } => "PointPointLimit",
        Constraint2D::PointLineLimit { .. } => "PointLineLimit",
        Constraint2D::PointOnLine { .. } => "PointOnLine",
        Constraint2D::MirroredPoints { .. } => "MirroredPoints",
        Constraint2D::CircleDistance { .. } => "CircleDistance",
        Constraint2D::SignedCircleDistance { .. } => "SignedCircleDistance",
        Constraint2D::OffsetCircles { .. } => "OffsetCircles",
        Constraint2D::AngleLimit { .. } => "AngleLimit",
        Constraint2D::PointPointVarDistance { .. } => "PointPointVarDistance",
        Constraint2D::PointLineVarDistance { .. } => "PointLineVarDistance",
        Constraint2D::SignedPointLineVarDistance { .. } => "SignedPointLineVarDistance",
        Constraint2D::CircleVarDistance { .. } => "CircleVarDistance",
        Constraint2D::OffsetCirclesVar { .. } => "OffsetCirclesVar",
        Constraint2D::EqualPointLineDistances { .. } => "EqualPointLineDistances",
        Constraint2D::SymmetricCircles { .. } => "SymmetricCircles",
        Constraint2D::SymmetricEllipses { .. } => "SymmetricEllipses",
        Constraint2D::SymmetricDirections { .. } => "SymmetricDirections",
        Constraint2D::SymmetricLines { .. } => "SymmetricLines",
        Constraint2D::PointOnEllipse { .. } => "PointOnEllipse",
        Constraint2D::PointOnPolyline { .. } => "PointOnPolyline",
        Constraint2D::PointOnBSpline { .. } => "PointOnBSpline",
        Constraint2D::PatternSlot { .. } => "PatternSlot",
        Constraint2D::PatternGridSlot { .. } => "PatternGridSlot",
        Constraint2D::PointOnCurve { .. } => "PointOnCurve",
        Constraint2D::PerpendicularLineEllipse { .. } => "PerpendicularLineEllipse",
        Constraint2D::TangentLineEllipse { .. } => "TangentLineEllipse",
        Constraint2D::TangentCircleEllipse { .. } => "TangentCircleEllipse",
        Constraint2D::TangentEllipses { .. } => "TangentEllipses",
        Constraint2D::EqualEllipses { .. } => "EqualEllipses",
        Constraint2D::TangentCurves { .. } => "TangentCurves",
        Constraint2D::TangentCircleCurve { .. } => "TangentCircleCurve",
        Constraint2D::TangentEllipseCurve { .. } => "TangentEllipseCurve",
        Constraint2D::PerpendicularLineBSpline { .. } => "PerpendicularLineBSpline",
        Constraint2D::TangentLineBSpline { .. } => "TangentLineBSpline",
        Constraint2D::PerpendicularLineCurve { .. } => "PerpendicularLineCurve",
        Constraint2D::TangentLineCurve { .. } => "TangentLineCurve",
    }
}

/// One representative of every modelled variant, paired with its variant
/// label.
fn modelled_reps() -> Vec<(&'static str, Constraint2D)> {
    vec![
        (
            "AngleLimit",
            Constraint2D::AngleLimit {
                geom: geom(),
                v1: Local::dir(1.0, 0.0),
                v2: Local::dir(1.0, 0.0),
                upper: true,
                lower_bound: -3.0,
                upper_bound: 3.0,
            },
        ),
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
            "SignedPointLineDistance",
            Constraint2D::SignedPointLineDistance {
                geom: geom(),
                point: Local::pt(0.0, 1.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                value: 1.0,
            },
        ),
        (
            "SignedLineLineDistance",
            Constraint2D::SignedLineLineDistance {
                geom: geom(),
                a1: Local::pt(0.0, 0.0),
                a2: Local::pt(1.0, 0.0),
                b1: Local::pt(0.0, 0.0),
                b2: Local::pt(1.0, 0.0),
                value: 1.0,
            },
        ),
        (
            "LineLineDistance",
            Constraint2D::LineLineDistance {
                geom: geom(),
                a1: Local::pt(0.0, 0.0),
                a2: Local::pt(1.0, 0.0),
                b1: Local::pt(0.0, 0.0),
                b2: Local::pt(1.0, 0.0),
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
                gap: 0.0,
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
                value: 0.0,
            },
        ),
        (
            "CircleDistance",
            Constraint2D::CircleDistance {
                geom: geom(),
                value: 1.0,
                swap: false,
            },
        ),
        (
            "SignedCircleDistance",
            Constraint2D::SignedCircleDistance {
                geom: geom(),
                value: 1.0,
                sqrt: [0, 1],
            },
        ),
        (
            "OffsetCircles",
            Constraint2D::OffsetCircles {
                geom: geom(),
                value: 1.0,
                swap: false,
            },
        ),
        (
            "TangentLineCircle",
            Constraint2D::TangentLineCircle {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                gap: 0.0,
                tangent_point: None,
                con_type: 0,
                mode: 0,
            },
        ),
        (
            "PointOnCircle",
            Constraint2D::PointOnCircle {
                geom: geom(),
                point: Local::pt(1.0, 0.0),
            },
        ),
        (
            "RadiusDistance",
            Constraint2D::RadiusDistance {
                geom: geom(),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(1.0, 0.0),
                radius_body: 0,
            },
        ),
        (
            "SignedPointLineRadius",
            Constraint2D::SignedPointLineRadius {
                geom: geom(),
                point: Local::pt(0.0, 1.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
            },
        ),
        (
            "SignedPointLineLimit",
            Constraint2D::SignedPointLineLimit {
                geom: geom(),
                point: Local::pt(0.0, 1.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                value: 0.0,
                at_most: false,
            },
        ),
        (
            "PointPointLimit",
            Constraint2D::PointPointLimit {
                geom: geom(),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(1.0, 0.0),
                value: 2.0,
                at_most: true,
            },
        ),
        (
            "PointLineLimit",
            Constraint2D::PointLineLimit {
                geom: geom(),
                point: Local::pt(0.0, 1.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 2.0,
                at_most: false,
            },
        ),
        (
            "PointPointVarDistance",
            Constraint2D::PointPointVarDistance {
                geom: geom(),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                var: DimVar::Host(0),
            },
        ),
        (
            "PointLineVarDistance",
            Constraint2D::PointLineVarDistance {
                geom: geom(),
                point: Local::pt(0.0, 1.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                var: DimVar::Host(0),
            },
        ),
        (
            "SignedPointLineVarDistance",
            Constraint2D::SignedPointLineVarDistance {
                geom: geom(),
                point: Local::pt(0.0, 1.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                var: DimVar::Host(0),
            },
        ),
        (
            "CircleVarDistance",
            Constraint2D::CircleVarDistance {
                geom: geom(),
                swap: false,
                var: DimVar::Own(0),
            },
        ),
        (
            "OffsetCirclesVar",
            Constraint2D::OffsetCirclesVar {
                geom: geom(),
                swap: false,
                var: DimVar::Own(0),
            },
        ),
        ("EqualPointLineDistances", equal_point_line(false)),
        (
            "PointOnBSpline",
            Constraint2D::PointOnBSpline {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                curve: cw_solver::geom::BSpline {
                    degree: 1,
                    knots: vec![0.0, 0.0, 1.0, 1.0],
                    points: vec![
                        cw_solver::geom::V2::new(0.0, 0.0),
                        cw_solver::geom::V2::new(2.0, 0.0),
                    ],
                    weights: vec![],
                    periodic: false,
                },
                param: 0,
                bias: Local::pt(0.0, 0.0),
                fixed: None,
            },
        ),
        (
            "PatternSlot",
            Constraint2D::PatternSlot {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                centre: Local::pt(0.0, 0.0),
                k: 1.0,
                radius: 1.0,
                var: DimVar::Own(0),
            },
        ),
        (
            "PatternGridSlot",
            Constraint2D::PatternGridSlot {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                origin: Local::pt(0.0, 0.0),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(0.0, 1.0),
                cell: [1.0, 0.0],
                spacing: [1.0, 1.0],
                vars: [None, None],
            },
        ),
        (
            "PointOnCurve",
            Constraint2D::PointOnCurve {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                curve: Box::new(Segment),
                param: 0,
                bias: Local::pt(0.0, 0.0),
                fixed: None,
            },
        ),
        (
            "PerpendicularLineEllipse",
            Constraint2D::PerpendicularLineEllipse {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                ellipse: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    3.0,
                    2.0,
                ),
                mate: None,
                angle: 0.0,
                aux: [0, 0],
                linked: false,
            },
        ),
        (
            "SymmetricEllipses",
            Constraint2D::SymmetricEllipses {
                geom: geom(),
                ellipse1: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    2.0,
                    1.0,
                ),
                ellipse2: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    2.0,
                    1.0,
                ),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(0.0, 1.0),
                line_body: 0,
            },
        ),
        (
            "EqualEllipses",
            Constraint2D::EqualEllipses {
                geom: geom(),
                ellipse1: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    2.0,
                    1.0,
                ),
                ellipse2: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    2.0,
                    1.0,
                ),
            },
        ),
        (
            "TangentLineBSpline",
            Constraint2D::TangentLineBSpline {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                curve: cw_solver::geom::BSpline {
                    degree: 1,
                    knots: vec![0.0, 0.0, 1.0, 1.0],
                    points: vec![
                        cw_solver::geom::V2::new(0.0, 0.0),
                        cw_solver::geom::V2::new(2.0, 0.0),
                    ],
                    weights: vec![],
                    periodic: false,
                },
                aux: [0; 3],
                bias: Local::pt(0.0, 0.0),
                foot: Local::pt(0.0, 0.0),
                end_bias: None,
            },
        ),
        (
            "PerpendicularLineBSpline",
            Constraint2D::PerpendicularLineBSpline {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(0.0, 1.0),
                curve: cw_solver::geom::BSpline {
                    degree: 1,
                    knots: vec![0.0, 0.0, 1.0, 1.0],
                    points: vec![
                        cw_solver::geom::V2::new(0.0, 0.0),
                        cw_solver::geom::V2::new(2.0, 0.0),
                    ],
                    weights: vec![],
                    periodic: false,
                },
                param: 0,
                bias: Local::pt(0.0, 0.0),
                fixed: None,
            },
        ),
        (
            "PerpendicularLineCurve",
            Constraint2D::PerpendicularLineCurve {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(0.0, 1.0),
                curve: Box::new(Segment),
                param: 0,
                bias: Local::pt(0.0, 0.0),
                fixed: None,
            },
        ),
        (
            "TangentLineCurve",
            Constraint2D::TangentLineCurve {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                curve: Box::new(Segment),
                param: 0,
                bias: Local::pt(0.0, 0.0),
                fixed: None,
                value: 0.0,
            },
        ),
        (
            "TangentCurves",
            Constraint2D::TangentCurves {
                geom: geom(),
                curve1: Box::new(Segment),
                curve2: Box::new(Segment),
                bias1: Local::pt(0.0, 0.0),
                bias2: Local::pt(0.0, 0.0),
                aux: [0, 0, 0],
            },
        ),
        (
            "TangentCircleCurve",
            Constraint2D::TangentCircleCurve {
                geom: geom(),
                curve: Box::new(Segment),
                bias: Local::pt(0.0, 0.0),
                aux: [0],
            },
        ),
        (
            "TangentEllipseCurve",
            Constraint2D::TangentEllipseCurve {
                geom: geom(),
                ellipse: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    3.0,
                    2.0,
                ),
                curve: Box::new(Segment),
                bias: Local::pt(0.0, 0.0),
                aux: [0, 0, 0],
            },
        ),
        (
            "TangentEllipses",
            Constraint2D::TangentEllipses {
                geom: geom(),
                ellipse1: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    3.0,
                    2.0,
                ),
                ellipse2: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    2.0,
                    1.0,
                ),
                bias1: Local::pt(0.0, 0.0),
                bias2: Local::pt(0.0, 0.0),
                angle: 0.0,
                aux: [0, 0, 0],
            },
        ),
        (
            "TangentCircleEllipse",
            Constraint2D::TangentCircleEllipse {
                geom: geom(),
                ellipse: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    3.0,
                    2.0,
                ),
                bias: Local::pt(0.0, 0.0),
                angle: 0.0,
                tangent_point: None,
                anchor: None,
                aux: [0],
            },
        ),
        (
            "TangentLineEllipse",
            Constraint2D::TangentLineEllipse {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                ellipse: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    3.0,
                    2.0,
                ),
                use_bias: false,
                bias: Local::pt(0.0, 0.0),
                angle: 0.0,
                aux: [0, 0],
                linked: false,
            },
        ),
        (
            "PointOnPolyline",
            Constraint2D::PointOnPolyline {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                polyline: cw_solver::geom::Polyline::new(
                    vec![
                        cw_solver::geom::V2::new(0.0, 0.0),
                        cw_solver::geom::V2::new(2.0, 0.0),
                    ],
                    false,
                ),
                param: 0,
                bias: None,
            },
        ),
        (
            "PointOnEllipse",
            Constraint2D::PointOnEllipse {
                geom: geom(),
                point: Local::pt(0.0, 0.0),
                ellipse: cw_solver::geom::Ellipse::new(
                    cw_solver::geom::V2::new(0.0, 0.0),
                    cw_solver::geom::V2::new(1.0, 0.0),
                    2.0,
                    1.0,
                ),
                param: 0,
                fixed: false,
            },
        ),
        (
            "SymmetricLines",
            Constraint2D::SymmetricLines {
                geom: geom(),
                line1a: Local::pt(0.0, 0.0),
                line1b: Local::pt(1.0, 0.0),
                line2a: Local::pt(0.0, 0.0),
                line2b: Local::pt(1.0, 0.0),
                axis1: Local::pt(0.0, 0.0),
                axis2: Local::pt(1.0, 0.0),
                axis_body: 0,
            },
        ),
        (
            "SymmetricDirections",
            Constraint2D::SymmetricDirections {
                geom: geom(),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(1.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                line_body: 0,
            },
        ),
        (
            "SymmetricCircles",
            Constraint2D::SymmetricCircles {
                geom: geom(),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                line_body: 0,
            },
        ),
    ]
}

/// Point (0, 2) of body 0 and point (0, −2) of body 1 against the x axis of body 0, the
/// second against the axis reversed.
fn equal_point_line(absolute: bool) -> Constraint2D {
    Constraint2D::EqualPointLineDistances {
        geom: geom(),
        point1: Local::pt(0.0, 2.0),
        point1_body: 0,
        line1a: Local::pt(0.0, 0.0),
        line1b: Local::pt(1.0, 0.0),
        line1_body: 0,
        point2: Local::pt(0.0, -2.0),
        point2_body: 1,
        line2a: Local::pt(0.0, 0.0),
        line2b: Local::pt(-1.0, 0.0),
        line2_body: 0,
        absolute,
        passive: false,
    }
}

/// Equal point-line distances compare the signed distances (left of each line positive),
/// or their sizes when absolute.
#[test]
fn equal_point_line_distances_compare_signed_distances() {
    let bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 0.0, 0.0),
    ];
    let mut out = Vec::new();
    // Mirrored across the axis, against the reversed axis: both on the left at 2.
    equal_point_line(false).residuals(0, pose_fn(&bs, &[0.0, 0.0]), &mut out);
    assert!(out[0].abs() < 1e-12, "residual {}", out[0]);
    // Body 1 lifted by 1: the second point is 1 from the reversed axis, on its left.
    let bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 1.0, 0.0),
    ];
    equal_point_line(false).residuals(0, pose_fn(&bs, &[0.0, 0.0]), &mut out);
    assert!((out[0] - 1.0).abs() < 1e-12, "residual {}", out[0]);
    // Lifted by 4 the second point crosses to the right at −2: equal only in size.
    let bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 4.0, 0.0),
    ];
    equal_point_line(false).residuals(0, pose_fn(&bs, &[0.0, 0.0]), &mut out);
    assert!((out[0] - 4.0).abs() < 1e-12, "residual {}", out[0]);
    equal_point_line(true).residuals(0, pose_fn(&bs, &[0.0, 0.0]), &mut out);
    assert!(out[0].abs() < 1e-12, "residual {}", out[0]);
}

#[test]
fn every_variant_is_represented_once() {
    let reps = modelled_reps();
    let mut names: Vec<&str> = reps
        .iter()
        .map(|(n, c)| {
            assert_eq!(*n, modelled_variant_name(c));
            assert_eq!(*n, c.kind_name());
            *n
        })
        .collect();
    assert_eq!(names.len(), 52);
    names.sort_unstable();
    names.dedup();
    assert_eq!(names.len(), 52);
}

#[test]
fn row_counts_and_bodies() {
    // Mirrored points, line-line distances and circle offsets carry two rows; every other kind one (a
    // coincidence is measured as one distance row).
    for (name, c) in modelled_reps() {
        let rows = match name {
            "MirroredPoints"
            | "LineLineDistance"
            | "SignedLineLineDistance"
            | "OffsetCircles"
            | "OffsetCirclesVar" => 2,
            _ => 1,
        };
        assert_eq!(c.rows(), rows, "{name} row count");
    }
    let (_, mirrored) = modelled_reps()
        .into_iter()
        .find(|(n, _)| *n == "MirroredPoints")
        .unwrap();
    let bodies = mirrored.bodies();
    for b in [0, 1, 2] {
        assert!(bodies.contains(&b), "body {b} missing from {bodies:?}");
    }
    let dpl = Constraint2D::PointLineDistance {
        geom: BodyPair {
            body_a: Some(0),
            body_b: None,
        },
        point: Local::pt(0.0, 0.0),
        point_body: 3,
        line1: Local::pt(0.0, 0.0),
        line1_body: 4,
        line2: Local::pt(1.0, 0.0),
        line2_body: 5,
        value: 1.0,
    };
    assert_eq!(dpl.bodies(), vec![3, 4, 5]);
}

/// Equal radii holds one radius per body and compares them by the size of the
/// difference.
#[test]
fn equal_radii_compare_one_radius_per_body() {
    let c = Constraint2D::EqualRadii { geom: geom() };
    assert_eq!(c.rows(), 1);
    let bs = vec![
        RigidBody::new(0, 0.0, 0.0, 0.0),
        RigidBody::new(1, 0.0, 0.0, 0.0),
    ];
    let mut out = Vec::new();
    c.residuals(0, pose_fn(&bs, &[2.0, 2.0]), &mut out);
    assert!(out[0].abs() < 1e-12);
    c.residuals(0, pose_fn(&bs, &[2.0, 3.0]), &mut out);
    assert!((out[0] - 1.0).abs() < 1e-12, "residual {}", out[0]);
    c.residuals(0, pose_fn(&bs, &[3.0, 2.0]), &mut out);
    assert!((out[0] - 1.0).abs() < 1e-12, "residual {}", out[0]);
}

/// A host curve for the inventory: the unit segment along x.
#[derive(Clone, Debug)]
struct Segment;

impl cw_solver::geom::HostCurve for Segment {
    fn eval(&self, t: f64) -> [cw_solver::geom::V2<f64>; 3] {
        use cw_solver::geom::V2;
        [V2::new(t, 0.0), V2::new(1.0, 0.0), V2::new(0.0, 0.0)]
    }
    fn range(&self) -> (f64, f64) {
        (0.0, 1.0)
    }
    fn box_clone(&self) -> Box<dyn cw_solver::geom::HostCurve> {
        Box::new(self.clone())
    }
}
