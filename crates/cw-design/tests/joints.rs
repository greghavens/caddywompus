//! Joints, joint origins, as-built joints, rigid groups and motion links
//! (design-structure.md §10.2, §11, §12).

use cw_design::assemblies::api::AssemblyKey;
use cw_design::assemblies::geometry::JointGeometry;
use cw_design::assemblies::input::{InputDirection, InputMotion, JointSide};
use cw_design::assemblies::motion::{JointMotionType, JointType, Limits};
use cw_design::construction::{ConstructionEntity, OriginItem};
use cw_design::types::{IDENTITY, OccurrencePath, translation};
use cw_design::{ComponentKey, Design, DesignResult, HealthState, ValueInput};

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

fn root(d: &Design) -> ComponentKey {
    d.root_component_key()
}

/// A new empty component placed at `x` cm.
fn occurrence(d: &mut Design, x: f64) -> OccurrencePath {
    let r = root(d);
    d.add_new_component(r, translation(x, 0.0, 0.0))
        .expect("occurrence")
        .into()
}

/// The origin point of an occurrence's component, seen through the occurrence.
fn origin_point(d: &Design, o: &OccurrencePath) -> JointSide {
    let c = d.occurrence_component(o.clone()).expect("component");
    let k = d.origin_construction(c, OriginItem::Point).expect("origin");
    let proxy = d
        .construction_create_for_assembly_context(&k, o)
        .expect("proxy");
    JointSide::Geometry(
        JointGeometry::create_by_point(Some(&ConstructionEntity::Construction(proxy)))
            .expect("geometry"),
    )
}

fn x_of(d: &Design, o: &OccurrencePath) -> f64 {
    d.occurrence_transform2(o.clone()).expect("transform")[3]
}

/// Two free occurrences after a first one, and a joint between their origin points.
fn joined(
    d: &mut Design,
    motion: Option<InputMotion>,
) -> (OccurrencePath, OccurrencePath, AssemblyKey) {
    // The first occurrence of a component may be held; the joint uses the next two.
    occurrence(d, -50.0);
    let a = occurrence(d, 0.0);
    let b = occurrence(d, 10.0);
    d.set_occurrence_grounded(b.clone(), true).expect("ground");
    let one = origin_point(d, &a);
    let two = origin_point(d, &b);
    let r = root(d);
    let mut input = d
        .create_joint_input(r, Some(one), Some(two))
        .expect("input");
    match motion {
        Some(InputMotion::Revolute(InputDirection::Z)) => {
            input
                .motion_mut()
                .set_as_revolute(2, None)
                .expect("revolute");
        }
        Some(InputMotion::Cylindrical(InputDirection::Z)) => {
            input
                .motion_mut()
                .set_as_cylindrical(2, None)
                .expect("cylindrical");
        }
        Some(InputMotion::Slider(InputDirection::X)) => {
            input.motion_mut().set_as_slider(0, None).expect("slider");
        }
        _ => {}
    }
    let j = d.add_joint(&input).expect("joint");
    (a, b, j)
}

#[test]
fn null_sides_and_a_grounded_first_side_are_refused() {
    let mut d = Design::new_parametric();
    let a = occurrence(&mut d, 0.0);
    let b = occurrence(&mut d, 10.0);
    let r = root(&d);
    let one = origin_point(&d, &a);
    assert_eq!(code(d.create_joint_input(r, None, Some(one.clone()))), 3);
    assert_eq!(code(d.create_joint_input(r, Some(one.clone()), None)), 3);
    d.set_occurrence_grounded(a.clone(), true).unwrap();
    let two = origin_point(&d, &b);
    let input = d
        .create_joint_input(r, Some(one.clone()), Some(two))
        .unwrap();
    assert_eq!(code(d.add_joint(&input)), 3);
    // Both sides on one occurrence.
    d.set_occurrence_grounded(a.clone(), false).unwrap();
    let input = d
        .create_joint_input(r, Some(one.clone()), Some(one))
        .unwrap();
    assert_eq!(code(d.add_joint(&input)), 3);
}

#[test]
fn a_joint_moves_side_one_onto_a_grounded_side_two_and_names_its_parameters() {
    let mut d = Design::new_parametric();
    let (a, b, j) = joined(&mut d, None);
    assert!((x_of(&d, &a) - 10.0).abs() < 1e-9);
    assert!((x_of(&d, &b) - 10.0).abs() < 1e-9);
    assert_eq!(d.assembly_name(&j).unwrap(), "Rigid 1");
    let roles: Vec<String> = d
        .joint_parameters(&j)
        .unwrap()
        .into_iter()
        .map(|p| d.parameter_role(p).unwrap().unwrap())
        .collect();
    assert_eq!(
        roles,
        [
            "alignAngleX",
            "alignAngleY",
            "alignAngle",
            "alignOffsetX",
            "alignOffsetY",
            "alignOffsetZ"
        ]
    );
    assert_eq!(
        d.assembly_health_state(&j).unwrap(),
        HealthState::HealthyFeatureHealthState
    );
    assert_eq!(d.joint_motion(&j).unwrap().joint_type, JointType::Rigid);
}

#[test]
fn the_offset_parameter_moves_side_one_along_z() {
    let mut d = Design::new_parametric();
    let (a, _, j) = joined(&mut d, None);
    let offset = d.joint_parameters(&j).unwrap()[5];
    d.set_parameter_expression(offset, "2 cm").unwrap();
    let t = d.occurrence_transform2(a).unwrap();
    assert!((t[3] - 10.0).abs() < 1e-9 && (t[11] - 2.0).abs() < 1e-9);
}

#[test]
fn driving_a_revolute_joint_turns_side_one_and_locking_stops_it() {
    let mut d = Design::new_parametric();
    let (a, _, j) = joined(&mut d, Some(InputMotion::Revolute(InputDirection::Z)));
    assert_eq!(d.assembly_name(&j).unwrap(), "Revolute 1");
    assert!(
        d.set_joint_value(&j, 0, std::f64::consts::FRAC_PI_2)
            .unwrap()
    );
    assert!((d.joint_value(&j, 0).unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-7);
    let t = d.occurrence_transform2(a.clone()).unwrap();
    // X of side one turned onto Y.
    assert!((t[4] - 1.0).abs() < 1e-7, "{t:?}");
    assert!(d.set_joint_is_locked(&j, true).unwrap());
    assert!(d.joint_is_locked(&j).unwrap());
    // Driving a locked degree of freedom is refused by the drive request (code 2).
    assert_eq!(code(d.set_joint_value(&j, 0, 0.3)), 2);
    assert!((d.joint_value(&j, 0).unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-7);
}

#[test]
fn a_rigid_joint_cannot_be_locked() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, None);
    assert_eq!(code(d.set_joint_is_locked(&j, true)), 3);
}

#[test]
fn a_drive_outside_enabled_limits_changes_nothing() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, Some(InputMotion::Slider(InputDirection::X)));
    let limits = Limits {
        minimum: -1.0,
        maximum: 1.0,
        minimum_enabled: true,
        maximum_enabled: true,
        ..Limits::default()
    };
    assert!(d.set_joint_limits(&j, 0, limits).unwrap());
    assert!(d.set_joint_value(&j, 0, 0.5).unwrap());
    assert!((d.joint_value(&j, 0).unwrap() - 0.5).abs() < 1e-7);
    assert!(d.set_joint_value(&j, 0, 3.0).unwrap());
    assert!((d.joint_value(&j, 0).unwrap() - 0.5).abs() < 1e-7);
    let bad = Limits {
        minimum: 2.0,
        maximum: 1.0,
        minimum_enabled: true,
        maximum_enabled: true,
        ..Limits::default()
    };
    assert_eq!(code(d.set_joint_limits(&j, 0, bad)), 3);
}

#[test]
fn roll_back_first_setters_refuse_a_live_joint() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, None);
    assert_eq!(code(d.set_joint_is_flipped(&j, true)), 3);
    let entry = d.assembly_timeline_object(&j).unwrap().unwrap();
    d.roll_to(entry, true).unwrap();
    assert!(d.set_joint_is_flipped(&j, true).unwrap());
    assert!(d.joint_is_flipped(&j).unwrap());
}

#[test]
fn a_linked_cylindrical_joint_slides_by_the_value_ratio() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, Some(InputMotion::Cylindrical(InputDirection::Z)));
    let r = root(&d);
    let mut input = d.create_motion_link_input(r, Some(&j), None).unwrap();
    assert_eq!(input.motion_one, JointMotionType::CylindricalRotate);
    assert_eq!(input.motion_two, JointMotionType::CylindricalSlide);
    input.value_one = ValueInput::Real(2.0);
    input.value_two = ValueInput::Real(5.0);
    let link = d.add_motion_link(&input).unwrap();
    assert_eq!(d.assembly_name(&link).unwrap(), "Motion Link 2");
    d.set_joint_value(&j, 0, 1.0).unwrap();
    // The drive is passed on as 57.3 deg; the slide follows at 5/2 cm per radian.
    let rotation = d.joint_value(&j, 0).unwrap();
    let slide = d.joint_value(&j, 1).unwrap();
    assert!(
        (rotation - 1.000_073_661_392_750_8).abs() < 1e-9,
        "{rotation}"
    );
    assert!((slide - 2.500_184_153_481_877).abs() < 1e-9, "{slide}");
    let (p1, p2) = d.motion_link_values(&link).unwrap().unwrap();
    // Reversal is refused on a link of one joint's two motions.
    assert_eq!(code(d.set_motion_link_is_reversed(&link, true)), 3);
    assert_eq!(
        code(d.set_motion_link_data(
            &link,
            JointMotionType::CylindricalRotate,
            Some("2"),
            JointMotionType::CylindricalSlide,
            Some("5"),
            false
        )),
        3
    );
    assert_eq!(d.parameter_role(p1).unwrap().as_deref(), Some("Value1"));
    assert_eq!(d.parameter_role(p2).unwrap().as_deref(), Some("Value2"));
}

#[test]
fn a_reversed_link_slides_the_other_way() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, Some(InputMotion::Cylindrical(InputDirection::Z)));
    let r = root(&d);
    let mut input = d.create_motion_link_input(r, Some(&j), None).unwrap();
    input.value_one = ValueInput::Real(2.0);
    input.value_two = ValueInput::Real(5.0);
    input.is_reversed = true;
    d.add_motion_link(&input).unwrap();
    d.set_joint_value(&j, 0, 1.0).unwrap();
    let slide = d.joint_value(&j, 1).unwrap();
    assert!((slide + 2.500_184_153_481_877).abs() < 1e-9, "{slide}");
    // The same motions cannot be linked twice.
    let again = d.create_motion_link_input(r, Some(&j), None).unwrap();
    assert_eq!(code(d.add_motion_link(&again)), 3);
}

#[test]
fn motion_link_inputs_refuse_rigid_and_single_motion_joints() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, None);
    let r = root(&d);
    assert_eq!(code(d.create_motion_link_input(r, Some(&j), None)), 3);
    assert_eq!(code(d.create_motion_link_input(r, None, None)), 3);
}

#[test]
fn a_rigid_group_moves_its_members_together() {
    let mut d = Design::new_parametric();
    occurrence(&mut d, -50.0);
    let a = occurrence(&mut d, 0.0);
    let c = occurrence(&mut d, 3.0);
    let b = occurrence(&mut d, 10.0);
    d.set_occurrence_grounded(b.clone(), true).unwrap();
    let r = root(&d);
    let g = d
        .add_rigid_group(r, Some(&[a.clone(), c.clone()]), false)
        .unwrap();
    assert_eq!(d.assembly_name(&g).unwrap(), "Rigid Group 1");
    assert_eq!(code(d.add_rigid_group(r, Some(&[]), false)), 3);
    assert_eq!(code(d.add_rigid_group(r, None, false)), 3);
    let one = origin_point(&d, &a);
    let two = origin_point(&d, &b);
    let input = d.create_joint_input(r, Some(one), Some(two)).unwrap();
    let j = d.add_joint(&input).unwrap();
    assert_eq!(d.assembly_name(&j).unwrap(), "Rigid 2");
    assert!((x_of(&d, &a) - 10.0).abs() < 1e-7);
    assert!((x_of(&d, &c) - 13.0).abs() < 1e-7);
}

#[test]
fn an_as_built_joint_keeps_the_current_positions() {
    let mut d = Design::new_parametric();
    occurrence(&mut d, -50.0);
    let a = occurrence(&mut d, 0.0);
    let b = occurrence(&mut d, 10.0);
    let r = root(&d);
    let mut input = d
        .create_as_built_joint_input(r, a.clone(), b.clone(), None)
        .unwrap();
    input.motion_mut().set_as_revolute(2, None).unwrap();
    assert_eq!(code(d.add_as_built_joint(&input)), 3);
    let input = d
        .create_as_built_joint_input(r, a.clone(), b.clone(), None)
        .unwrap();
    let j = d.add_as_built_joint(&input).unwrap();
    assert_eq!(d.assembly_name(&j).unwrap(), "Rigid 1");
    assert!((x_of(&d, &a)).abs() < 1e-9);
    assert!((x_of(&d, &b) - 10.0).abs() < 1e-9);
    // The rigid placement reports occurrence two's placement.
    let (one, _) = d.joint_world_frames(&j).unwrap();
    assert!((one[3] - 10.0).abs() < 1e-9);
    assert!(d.joint_parameters(&j).unwrap().is_empty());
}

#[test]
fn joint_origins_take_their_offsets_and_names() {
    let mut d = Design::new_parametric();
    let r = root(&d);
    let p = d.origin_construction(r, OriginItem::Point).unwrap();
    let g = JointGeometry::create_by_point(Some(&ConstructionEntity::Construction(p))).unwrap();
    let mut input = d.create_joint_origin_input(r, Some(g)).unwrap();
    assert!(input.offset_x().is_none());
    assert_eq!(code(input.set_offset_x(None)), 3);
    input.set_offset_x(Some(ValueInput::Real(1.5))).unwrap();
    let o = d.add_joint_origin(&input).unwrap();
    assert_eq!(d.joint_origin_name(o).unwrap(), "Joint Origin1");
    let roles: Vec<String> = d
        .joint_origin_parameters(o)
        .unwrap()
        .into_iter()
        .map(|p| d.parameter_role(p).unwrap().unwrap())
        .collect();
    assert_eq!(roles, ["OffsetX", "OffsetY", "OffsetZ", "AngleZ"]);
    let t = d.joint_origin_transform(o, None).unwrap();
    assert!((t[3] - 1.5).abs() < 1e-12);
    assert_eq!(code(d.create_joint_origin_input(r, None)), 3);
    let _ = IDENTITY;
}

#[test]
fn a_default_joint_name_follows_the_joint_type_and_keeps_its_number() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, None);
    assert_eq!(d.assembly_name(&j).unwrap(), "Rigid 1");
    let entry = d.assembly_timeline_object(&j).unwrap().unwrap();
    d.roll_to(entry, true).unwrap();
    d.set_joint_motion(&j, &InputMotion::Revolute(InputDirection::Z), None)
        .unwrap();
    assert_eq!(d.assembly_name(&j).unwrap(), "Revolute 1");
    // A name set explicitly is kept.
    d.set_assembly_name(&j, "Hinge").unwrap();
    d.set_joint_motion(&j, &InputMotion::Slider(InputDirection::Z), None)
        .unwrap();
    assert_eq!(d.assembly_name(&j).unwrap(), "Hinge");
}

/// The roles of the model parameters whose role ends with a limit word.
fn limit_roles(d: &Design) -> Vec<(String, String)> {
    d.all_parameters()
        .into_iter()
        .filter_map(|p| {
            let role = d.parameter_role(p).ok()??;
            (role.ends_with("Minimum") || role.ends_with("Maximum") || role.ends_with("Rest"))
                .then(|| (role, d.parameter_expression(p).unwrap()))
        })
        .collect()
}

#[test]
fn enabled_limits_become_model_parameters_named_by_motion_and_limit() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, Some(InputMotion::Slider(InputDirection::X)));
    let mut limits = Limits {
        minimum: -1.0,
        maximum: 1.0,
        minimum_enabled: true,
        maximum_enabled: true,
        ..Limits::default()
    };
    d.set_joint_limits(&j, 0, limits).unwrap();
    assert_eq!(
        limit_roles(&d),
        vec![
            ("SlideMinimum".to_owned(), "-10 mm".to_owned()),
            ("SlideMaximum".to_owned(), "10 mm".to_owned())
        ]
    );
    // Turning the minimum off removes its parameter.
    limits.minimum_enabled = false;
    d.set_joint_limits(&j, 0, limits).unwrap();
    assert_eq!(
        limit_roles(&d),
        vec![("SlideMaximum".to_owned(), "10 mm".to_owned())]
    );
    assert!(d.joint_limits(&j, 0).unwrap().maximum_enabled);
}

#[test]
fn a_rotation_with_one_limit_end_has_no_limit_parameters() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, Some(InputMotion::Revolute(InputDirection::Z)));
    let mut limits = Limits {
        minimum: -0.5,
        rest: 0.25,
        minimum_enabled: true,
        rest_enabled: true,
        ..Limits::default()
    };
    d.set_joint_limits(&j, 0, limits).unwrap();
    assert!(limit_roles(&d).is_empty());
    limits.maximum = 0.5;
    limits.maximum_enabled = true;
    d.set_joint_limits(&j, 0, limits).unwrap();
    let roles: Vec<String> = limit_roles(&d).into_iter().map(|(r, _)| r).collect();
    assert_eq!(roles, ["RotateMinimum", "RotateMaximum", "RotateRest"]);
    assert_eq!(limit_roles(&d)[0].1, "-28.6 deg");
}

#[test]
fn a_joint_is_visible_only_with_its_bulb_and_its_components_joints_folder_on() {
    let mut d = Design::new_parametric();
    let (_, _, j) = joined(&mut d, None);
    assert!(d.joint_is_visible(&j).unwrap());
    let r = root(&d);
    d.set_component_folder_light_bulb(r, cw_design::types::ComponentFolder::Joints, false)
        .unwrap();
    assert!(!d.joint_is_visible(&j).unwrap());
    assert!(d.joint_light_bulb(&j).unwrap());
    d.set_component_folder_light_bulb(r, cw_design::types::ComponentFolder::Joints, true)
        .unwrap();
    d.set_joint_light_bulb(&j, false).unwrap();
    assert!(!d.joint_is_visible(&j).unwrap());
}

#[test]
fn deleting_a_joined_occurrence_takes_its_joint_with_it() {
    let mut d = Design::new_parametric();
    let (a, _, j) = joined(&mut d, None);
    let r = root(&d);
    assert_eq!(d.joints(r).unwrap().len(), 1);
    d.delete_occurrence(a).unwrap();
    assert!(d.joints(r).unwrap().is_empty());
    d.undo().unwrap();
    assert_eq!(d.joints(r).unwrap(), vec![j]);
}

#[test]
fn two_free_occurrences_joined_on_their_origins_meet_at_the_first() {
    let mut d = Design::new_parametric();
    let a = occurrence(&mut d, 0.0);
    let b = occurrence(&mut d, 10.0);
    let one = origin_point(&d, &a);
    let two = origin_point(&d, &b);
    let r = root(&d);
    let input = d.create_joint_input(r, Some(one), Some(two)).unwrap();
    let j = d.add_joint(&input).unwrap();
    assert_eq!(d.joint_motion(&j).unwrap().joint_type(), JointType::Rigid);
    assert!(x_of(&d, &a).abs() < 1e-9);
    assert!(x_of(&d, &b).abs() < 1e-9);
}
