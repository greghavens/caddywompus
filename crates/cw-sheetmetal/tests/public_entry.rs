//! Regressions through the crate's public entry points only: each test builds its design
//! the way a caller would (a component profile, a base flange, edge flanges) and checks
//! the required refusal or the computed result, by error code and observable state.

use cw_features::extrude::{ProfileGeometry, ProfileId, ProfileShape};
use cw_features::{Component, FeatureErrorCode, ValueInput};
use cw_math::{Point3, Vector3};
use cw_sheetmetal::body::{EdgeRef, FaceKind, FaceRef, SheetBody};
use cw_sheetmetal::enums::{BendPositionTypes, LoftedFlangeFacetControlTypes};
use cw_sheetmetal::flanges::{FlangeFeatureInput, FlangeFeatures};
use cw_sheetmetal::flatpattern::ComponentFlatPattern;
use cw_sheetmetal::hem::HemFeatures;
use cw_sheetmetal::lofted::LoftedFlangeFeatures;
use cw_sheetmetal::rules::SheetMetalRules;
use cw_sheetmetal::timeline::Timeline;
use cw_sheetmetal::unfold::UnfoldFeatures;

fn assert_near(got: f64, want: f64) {
    assert!((got - want).abs() < 1e-9, "{got} != {want}");
}

/// A 10 × 6 cm rectangle at the origin in the XY plane.
fn rectangle(component: &mut Component) -> ProfileId {
    component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(10.0, 0.0, 0.0),
                Point3::new(10.0, 6.0, 0.0),
                Point3::new(0.0, 6.0, 0.0),
            ],
            closed: true,
        },
    })
}

/// A design holding the base flange of the rectangle, with the default rule.
fn plate() -> Timeline {
    let mut component = Component::new();
    let rect = rectangle(&mut component);
    let timeline = Timeline::new();
    let mut flanges = FlangeFeatures::with_timeline(&timeline);
    let input = flanges
        .create_base_flange_input(&component, vec![rect])
        .unwrap();
    flanges.add(FlangeFeatureInput::Base(input)).unwrap();
    timeline
}

fn body(timeline: &Timeline) -> SheetBody {
    timeline.bodies().into_iter().next().unwrap()
}

fn edge(timeline: &Timeline, a: [f64; 3], b: [f64; 3]) -> EdgeRef {
    body(timeline)
        .find_edge(Point3::new(a[0], a[1], a[2]), Point3::new(b[0], b[1], b[2]))
        .unwrap()
}

/// The largest flat face of the first body on the side away from the profile.
fn top_face(timeline: &Timeline) -> FaceRef {
    let body = body(timeline);
    body.faces()
        .into_iter()
        .filter(|&f| body.face_kind(f) == Some(FaceKind::Opposite))
        .max_by(|&a, &b| {
            let area = |f| body.face_area(f).unwrap_or(0.0);
            area(a).total_cmp(&area(b))
        })
        .unwrap()
}

#[test]
fn a_base_flange_builds_the_sheet() {
    let timeline = plate();
    let bb = body(&timeline).bounding_box();
    for (got, want) in [
        (bb.min.x, 0.0),
        (bb.min.y, 0.0),
        (bb.min.z, 0.0),
        (bb.max.x, 10.0),
        (bb.max.y, 6.0),
        (bb.max.z, 0.25),
    ] {
        assert_near(got, want);
    }
}

#[test]
fn an_added_edge_flange_keeps_persistent_definitions() {
    // The definition read back from the created feature is not temporary, and its
    // input-only value accessor reads nothing, without any test reaching into the
    // definition's state.
    let timeline = plate();
    let mut flanges = FlangeFeatures::with_timeline(&timeline);
    let mut input = flanges.create_edge_flange_input(Vec::new(), Some(ValueInput::Real(2.0)));
    let index = input.add_symmetric_edge(
        edge(&timeline, [0.0, 6.0, 0.0], [10.0, 6.0, 0.0]),
        ValueInput::Real(2.0),
    );
    assert_eq!(index, 0);
    assert!(input.edge_definitions()[0].is_temporary());
    assert!(input.edge_definitions()[0].width_value().is_some());
    let feature = flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
    let FlangeFeatureInput::Edge(kept) = feature.input() else {
        panic!("an edge flange keeps an edge-flange input");
    };
    let definition = &kept.edge_definitions()[0];
    assert!(!definition.is_temporary());
    assert!(definition.width_value().is_none());
}

#[test]
fn a_flat_pattern_lays_the_bent_sheet_flat() {
    // The plate with a 2 cm legacy-position flange on its far edge: the flat body runs
    // 5.5 and 1.5 cm of straight legs plus the quarter-turn allowance.
    let timeline = plate();
    let mut flanges = FlangeFeatures::with_timeline(&timeline);
    let mut input = flanges.create_edge_flange_input(
        vec![edge(&timeline, [0.0, 6.0, 0.0], [10.0, 6.0, 0.0])],
        Some(ValueInput::Real(2.0)),
    );
    assert!(input.set_bend_position_type(BendPositionTypes::Legacy));
    flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
    let mut component = ComponentFlatPattern::with_timeline(&timeline);
    let pattern = component
        .create_flat_pattern(Some(top_face(&timeline)))
        .unwrap();
    let bb = pattern.flat_body().bounding_box();
    assert_near(bb.min.y, 0.0);
    assert_near(bb.max.x, 10.0);
    assert_near(bb.max.y, 7.565486677646163);
    assert_near(bb.max.z - bb.min.z, 0.25);
    assert_eq!(pattern.bend_line_edges().len(), 2);
    // A second flat pattern in the same component is refused.
    let err = component
        .create_flat_pattern(Some(top_face(&timeline)))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

#[test]
fn a_flat_pattern_refuses_a_face_of_another_design() {
    let timeline = plate();
    let other = plate();
    let mut component = ComponentFlatPattern::with_timeline(&timeline);
    let err = component
        .create_flat_pattern(Some(top_face(&other)))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(component.flat_pattern().is_none());
}

#[test]
fn an_unfold_refuses_a_face_that_is_not_on_a_body_of_the_design() {
    let timeline = plate();
    let other = plate();
    let unfolds = UnfoldFeatures::with_timeline(&timeline);
    let err = unfolds.create_input(Some(top_face(&other))).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

#[test]
fn a_lofted_flange_refuses_a_mixed_profile_pair() {
    let mut component = Component::new();
    let circle = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(15.0, 3.0, 0.0),
        shape: ProfileShape::Circle {
            center: Point3::new(15.0, 3.0, 0.0),
            radius: 2.0,
        },
    });
    let line = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(0.0, 0.0, 5.0),
        shape: ProfileShape::Polygon {
            points: vec![Point3::new(14.0, 3.0, 5.0), Point3::new(16.0, 3.0, 5.0)],
            closed: false,
        },
    });
    let other_circle = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(15.0, 3.0, 5.0),
        shape: ProfileShape::Circle {
            center: Point3::new(15.0, 3.0, 5.0),
            radius: 1.0,
        },
    });
    let lofts = LoftedFlangeFeatures::new();
    let err = lofts.create_input(&component, circle, line).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // A matching pair is accepted; the setter then refuses the mixed pair, which stays
    // stored.
    let mut input = lofts
        .create_input(&component, circle, other_circle)
        .unwrap();
    let err = input
        .set_profiles(&component, Some(vec![Some(circle), Some(line)]))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(input.profiles(), [circle, line]);
    assert_eq!(
        input.facet_control(),
        LoftedFlangeFacetControlTypes::ChordTolerance
    );
}

#[test]
fn a_lofted_flange_builds_its_body() {
    // The measured two-circle loft, brake-formed at 8 facets on a 0.25 cm sheet with
    // 0.25 cm bends: the outer face of a bend reaches x = 17.2249174668.
    let mut component = Component::new();
    let mut circle = |z: f64, radius: f64| {
        let center = Point3::new(15.0, 3.0, z);
        component.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: center,
            shape: ProfileShape::Circle { center, radius },
        })
    };
    let (start, end) = (circle(0.0, 2.0), circle(5.0, 1.0));
    let library = SheetMetalRules::library();
    let design = SheetMetalRules::design("Loft");
    let rule = design
        .add_by_copy(&library.item(0).unwrap(), "Loft rule")
        .unwrap();
    rule.thickness().set_value(0.25).unwrap();
    rule.bend_radius().set_value(0.25).unwrap();
    let mut lofts = LoftedFlangeFeatures::new();
    lofts.set_active_rule(Some(rule));
    let mut input = lofts.create_input(&component, start, end).unwrap();
    input
        .set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)))
        .unwrap();
    let feature = lofts.add(input).unwrap();
    assert_eq!(feature.name(), "LoftedFlange1");
    let bodies = lofts.timeline().bodies();
    assert_eq!(bodies.len(), 1);
    assert_near(bodies[0].bounding_box().max.x, 17.224_917_466_8);
}

#[test]
fn rule_values_guard_their_expressions() {
    let library = SheetMetalRules::library();
    let rule = library.item(0).unwrap();
    let before = rule.thickness().expression();
    // The thickness cannot refer to itself; the other values may refer to it.
    let err = rule
        .thickness()
        .set_expression("Thickness / 2")
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = rule
        .thickness()
        .set_expression("thickness / 2")
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(rule.thickness().expression(), before);
    // A thinner sheet that would push a dependent value below its bound is refused and
    // changes nothing.
    rule.bend_radius().set_expression("Thickness / 2").unwrap();
    let err = rule.thickness().set_value(0.0015).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(rule.thickness().expression(), before);
    rule.thickness().set_value(0.5).unwrap();
    assert_near(rule.bend_radius().value().unwrap(), 0.25);
}

#[test]
fn renaming_rules() {
    let library = SheetMetalRules::library();
    let default_name = library.default_rule().unwrap().name();
    // The default is kept by name: renaming the default rule leaves no default.
    library.item(0).unwrap().set_name("Renamed").unwrap();
    assert_eq!(library.active_rule_name(), Some(default_name));
    assert!(library.default_rule().is_none());
    // A rule cannot be renamed to a name its collection already holds, its own included.
    let design = SheetMetalRules::design("Design");
    let rule = design.add_by_copy(&library.item(1).unwrap(), "R").unwrap();
    let err = rule.set_name("R").unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(rule.name(), "R");
    let err = rule.set_name("").unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(rule.name(), "R");
}

/// The names of the design's listed parameters, in listing order.
fn names(timeline: &Timeline) -> Vec<String> {
    timeline.all_parameters().iter().map(|p| p.name()).collect()
}

#[test]
fn parameters_are_numbered_and_listed_as_measured() {
    // The base flange brings the rule into the design: its hidden Thickness takes d1 and
    // the base flange lists nothing. The edge flange's distance and angle are d2 and d3;
    // a real distance of 2 cm reads "20 mm".
    let timeline = plate();
    assert!(names(&timeline).is_empty());
    let mut flanges = FlangeFeatures::with_timeline(&timeline);
    let input = flanges.create_edge_flange_input(
        vec![edge(&timeline, [0.0, 6.0, 0.0], [10.0, 6.0, 0.0])],
        Some(ValueInput::Real(2.0)),
    );
    let feature = flanges.add(FlangeFeatureInput::Edge(input)).unwrap();
    assert_eq!(names(&timeline), ["d2", "d3"]);
    let distance = feature.distance().unwrap();
    assert_eq!(distance.role(), Some("FlangeHeight"));
    assert_eq!(distance.expression().as_deref(), Some("20 mm"));
    assert_eq!(feature.angle().unwrap().role(), Some("FlangeAngle"));
    // Turning it into a base flange removes both.
    assert!(feature.timeline_object().roll_to(true));
    let mut component = Component::new();
    let rect = rectangle(&mut component);
    let base = flanges
        .create_base_flange_input(&component, vec![rect])
        .unwrap();
    assert!(
        feature
            .change_flange_type(FlangeFeatureInput::Base(base))
            .unwrap()
    );
    assert!(names(&timeline).is_empty());
    assert!(!distance.is_valid());

    // A flat hem's length is d2; redefined as open, the new gap d3 is listed before the
    // kept length d2.
    let timeline = plate();
    let mut hems = HemFeatures::with_timeline(&timeline);
    let mut input = hems.create_hem_feature_input();
    input
        .set_flat_hem(
            Some(edge(&timeline, [0.0, 6.0, 0.0], [10.0, 6.0, 0.0])),
            Some(ValueInput::Real(2.0)),
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap();
    let hem = hems.add(input).unwrap();
    assert_eq!(names(&timeline), ["d2"]);
    assert!(hem.timeline_object().roll_to(true));
    hem.redefine_as_open_hem(
            Some(ValueInput::Real(2.0)),
            Some(ValueInput::Real(0.2)),
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap();
    assert_eq!(names(&timeline), ["d3", "d2"]);
    // A parameter edit applies at once; one that names the parameter itself is refused
    // with code 3 and changes nothing.
    let gap = hem.definition().open_gap().unwrap();
    assert!(gap.set_expression("Thickness").unwrap());
    assert_near(gap.value().unwrap(), 0.25);
    let err = gap.set_expression("d3 + 1 mm").unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(gap.expression().as_deref(), Some("Thickness"));
}
