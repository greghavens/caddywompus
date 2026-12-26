use super::*;

fn geom(kind: GeomType, tags: &str) -> Geometry {
    Geometry {
        geom_type: kind,
        tags: tags.into(),
        sequence_id: Some(4),
        body_tag: Some("b1".into()),
        work_geom_info: None,
    }
}

fn origin(name: &str, tags: &str, x: f64) -> JointOrigin {
    JointOrigin {
        global_reorient: None,
        name: name.into(),
        position_mode: PositionMode::Simple,
        reference_geometry1: Geometry::default(),
        reference_geometry2: Geometry::default(),
        reorient: Reorient {
            angle_z: 0.0,
            offset_x: x,
            offset_y: 0.0,
            offset_z: 0.0,
            x_axis: Geometry::default(),
            z_axis: Geometry::default(),
            z_flipped: false,
        },
        secondary_snap_geometry: Geometry::default(),
        secondary_snap_geometry_point: "CenterKeyPoint".into(),
        snap_geometry: geom(GeomType::Face, tags),
        snap_geometry_point: "CenterKeyPoint".into(),
        snap_parameters: SnapParameters {
            raw_t: Some(0.25),
            ..Default::default()
        },
        tags: tags.into(),
        transform: IDENTITY,
        x_axis_reference: Geometry::default(),
    }
}

fn joint() -> ExportJoint {
    ExportJoint {
        name: "Rev1".into(),
        display_name: "Rev1".into(),
        entity_id: Some(17),
        document_guid: None,
        occurrences: ["occA".into(), "occB".into()],
        components: [String::new(), String::new()],
        group_occurrences: Vec::new(),
        joint_type: RelationshipType::Joint,
        motion_type: MotionType::Revolute,
        alignment: JointAlignment {
            angle_z: 0.0,
            angle_x: 0.0,
            angle_y: 0.0,
            offset_x: 1.0,
            offset_y: 0.0,
            offset_z: 0.0,
            z_axis_alignment: AxisAlignment::Aligned,
            x_axis_alignment: AxisAlignment::AntiAligned,
        },
        motion: JointMotion {
            rotation: Rotation::Z,
            translation: Translation::None,
            primary_direction: Geometry::default(),
            primary_direction_relative_to_operand1: true,
            secondary_direction: Geometry::default(),
            secondary_direction_relative_to_operand1: false,
        },
        dofs: vec![Dof {
            dof_type: "Rotate".into(),
            home: 0.0,
            min: None,
            max: Some(1.5),
            rest: None,
            reverse: false,
            current_value: 0.3,
            is_locked: false,
        }],
        component1_joint_origin: origin("o1", "t1", 0.0),
        component2_joint_origin: origin("o2", "t2", 2.0),
        joint_with_root: false,
        is_operand_swapped: false,
        is_suppressed: false,
        is_visible: true,
        topology_signatures: vec![("t1".into(), vec![1.0, 2.0])],
    }
}

fn constraint(kind: RelationshipType, g1: Geometry, g2: Geometry) -> ExportConstraint {
    ExportConstraint {
        name: "C1".into(),
        display_name: "C1".into(),
        entity_id: None,
        document_guid: Some("doc".into()),
        occurrences: ["occA".into(), "occB".into()],
        constraint_type: kind,
        sub_type: Some(6),
        component1_geometry1: g1,
        component2_geometry1: g2,
        component1_geometry2: Geometry::default(),
        component2_geometry2: Geometry::default(),
        geoms_normal_sense: AxisAlignment::Parallel,
        offset: ConstraintOffset {
            value: 0.5,
            ..Default::default()
        },
        offset_as_rest: false,
        constraint_with_root: false,
        is_operand_swapped: false,
        is_suppressed: false,
        topology_signatures: Vec::new(),
        reference: None,
    }
}

fn keys(v: &Json) -> Vec<String> {
    match v {
        Json::Object(e) => e.iter().map(|(k, _)| k.clone()).collect(),
        _ => panic!("not an object"),
    }
}

fn get<'a>(v: &'a Json, key: &str) -> &'a Json {
    match v {
        Json::Object(e) => &e.iter().find(|(k, _)| k == key).unwrap().1,
        _ => panic!("not an object"),
    }
}

#[test]
fn stems_follow_the_traced_sanitising_order() {
    assert_eq!(default_export_stem("Gearbox.f3d", "R1"), "Gearbox_R1");
    assert_eq!(default_export_stem("Gearbox.F3D", "R1"), "Gearbox_R1");
    assert_eq!(default_export_stem("Gearbox.step", "R1"), "Gearbox.step_R1");
    assert_eq!(default_export_stem("a<b>:c?.f3d", "R"), "a_b__c__R");
    assert_eq!(default_export_stem("tab\there\u{1f}", "R"), "tabhere_R");
    assert_eq!(default_export_stem("trail. .f3d", "R"), "trail_R");
    assert_eq!(default_export_stem(".f3d", "R"), "Unnamed_R");
    assert_eq!(default_export_stem("..", "R"), "Unnamed_R");
    assert_eq!(default_export_stem("\u{7f}", "R"), "\u{7f}_R");
}

#[test]
fn default_path_layout() {
    assert_eq!(
        default_export_path(Path::new("tmp"), "G_R1"),
        Path::new("tmp/Neutron/derivative/AssemblyRelationshipsInfo/G_R1/G_R1.json")
    );
}

#[test]
fn joint_keys_are_in_written_order_and_components_only_when_set() {
    let mut j = joint();
    let v = j.json();
    assert_eq!(
        keys(&v),
        [
            "name",
            "display_name",
            "entity_id",
            "document_guid",
            "occurrences",
            "group_occurrences",
            "type",
            "motion_type",
            "alignment",
            "motion",
            "dofs",
            "component1_joint_origin",
            "component2_joint_origin",
            "joint_with_root",
            "is_operand_swapped",
            "is_suppressed",
            "is_visible",
            "topology_signatures",
            "hash"
        ]
    );
    assert_eq!(
        keys(get(&v, "alignment")),
        [
            "angle_z",
            "angle_x",
            "angle_y",
            "offset_x",
            "offset_y",
            "offset_z",
            "z_axis_alignment",
            "x_axis_alignment"
        ]
    );
    let origin = get(&v, "component1_joint_origin");
    let mut sorted = keys(origin);
    sorted.sort();
    assert_eq!(keys(origin), sorted);
    assert_eq!(get(origin, "global_reorient").dump(), "{}");
    assert_eq!(get(origin, "reference_geometry1").dump(), "{}");
    assert_eq!(
        get(&v, "dofs").dump(),
        r#"[{"dof_type":"Rotate","home":0.0,"min":null,"max":1.5,"rest":null,"reverse":false,"current_value":0.3,"is_locked":false}]"#
    );
    assert_eq!(get(&v, "entity_id").dump(), "17");
    assert_eq!(get(&v, "document_guid").dump(), "null");
    j.components = ["c1".into(), String::new()];
    let v = j.json();
    assert_eq!(keys(&v)[5], "components");
    assert_eq!(get(&v, "components").dump(), r#"["c1",""]"#);
}

#[test]
fn geometry_and_snap_parameter_forms() {
    let g = Geometry {
        sequence_id: Some(-1),
        body_tag: Some(String::new()),
        ..geom(GeomType::SketchProfile, "x")
    };
    assert_eq!(
        g.json().dump(),
        r#"{"body_tag":null,"geom_type":"sketch_profile","sequence_id":null,"tags":"x"}"#
    );
    let unset = SnapParameters {
        tangent_params: Some([-1.0, -1.000_000_5, -0.999_999_5]),
        local_point: Some(Xyz {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        }),
        bounding_box_index: Some(2),
        ..Default::default()
    };
    let text = unset.json().dump();
    assert!(text.contains(r#""tangent_params":{}"#), "{text}");
    assert!(text.contains(r#""local_point":{"x":1.0,"y":2.0,"z":3.0}"#));
    assert!(text.starts_with(r#"{"bounding_box_index":2,"#));
    let set = SnapParameters {
        tangent_params: Some([0.5, -1.0, -1.0]),
        ..Default::default()
    };
    assert!(
        set.json()
            .dump()
            .contains(r#""tangent_params":{"param0":0.5,"param1":-1.0,"param2":-1.0}"#)
    );
}

#[test]
fn constraint_keys_reference_and_center_geometry() {
    let mut c = constraint(
        RelationshipType::Angle,
        geom(GeomType::Plane, "p1"),
        geom(GeomType::Plane, "p2"),
    );
    c.reference = Some(AngleReference {
        component: String::new(),
        geom_origin: Xyz::default(),
        geom_direction: Xyz {
            x: 0.0,
            y: 0.0,
            z: 1.0,
        },
        geom_type: "vector".into(),
        geometry: Geometry::default(),
        transform_in_comp1_cs: Some(IDENTITY),
    });
    let v = c.json();
    let k = keys(&v);
    assert_eq!(
        &k[..7],
        [
            "name",
            "display_name",
            "entity_id",
            "document_guid",
            "occurrences",
            "type",
            "sub_type"
        ]
    );
    assert_eq!(
        &k[k.len() - 3..],
        ["topology_signatures", "reference", "hash"]
    );
    assert_eq!(
        keys(get(&v, "reference")),
        ["geom", "transform_in_comp1_cs"]
    );
    assert_eq!(get(&v, "sub_type").dump(), r#""PlanePlane""#);
    assert_eq!(
        get(&v, "offset").dump(),
        r#"{"max":null,"min":null,"rest":null,"value":0.5}"#
    );
    c.reference.as_mut().unwrap().transform_in_comp1_cs = None;
    assert!(!keys(&c.json()).contains(&"reference".to_string()));

    let center = constraint(
        RelationshipType::Center,
        geom(GeomType::Edge, "e1"),
        geom(GeomType::Edge, "e2"),
    );
    let k = keys(&center.json());
    assert_eq!(
        &k[k.len() - 3..],
        ["component1_geometry2", "component2_geometry2", "hash"]
    );
    assert_eq!(constraint_sub_type_name(Some(27)), "Transitional");
    assert_eq!(constraint_sub_type_name(Some(28)), "");
    assert_eq!(constraint_sub_type_name(None), "");
}

#[test]
fn hash_rounding_matches_the_original_arithmetic() {
    assert_eq!(hash_round(1.0), 1.0);
    assert_eq!(hash_round(0.000_000_4), 0.0);
    assert!(hash_round(-0.000_000_4).is_sign_positive());
    assert!(hash_round(-0.0).is_sign_positive());
    assert_eq!(hash_round(0.123_456_5), (123_457.0_f64) * 1e-6);
    assert_eq!(hash_round(-0.123_456_5), (-123_457.0_f64) * 1e-6);
    assert_eq!(hash_round(2.5e-6), 3.0 * 1e-6);
    assert!(hash_round(f64::NAN).is_nan());
}

#[test]
fn normalised_payload_strips_prunes_rounds_and_stamps() {
    let payload = Json::ordered(vec![
        ("name", Json::str("dropped")),
        ("z", Json::Int(3)),
        ("empty", Json::str("")),
        ("u", Json::str("Unknown")),
        ("kept", Json::str("UNKNOWN")),
        (
            "arr",
            Json::Array(vec![Json::Null, Json::Object(Vec::new())]),
        ),
        ("nested", Json::ordered(vec![("tags", Json::Null)])),
        ("schema_version", Json::Int(9)),
        ("a", Json::Float(0.123_456_7)),
    ]);
    let expected = r#"{"a":0.123457,"arr":[null,{}],"kept":"UNKNOWN","schema_version":1,"z":3.0}"#;
    assert_eq!(normalised_hash(payload), Some(digest(expected)));
    let bad = Json::ordered(vec![("x", Json::Float(f64::INFINITY))]);
    assert_eq!(normalised_hash(bad), None);
}

#[test]
fn digests_are_unpadded_base64url_sha256() {
    assert_eq!(
        digest(r#"{"relations":[{"joints":["a"]}],"schema_version":1}"#),
        "Nkx_38fGuAtYFxM1ziVtTDs4mT8xK07-7mTS_OHCfeM"
    );
}

#[test]
fn joint_hash_ignores_identity_and_side_order() {
    let j = joint();
    let h = joint_hash(&j);
    assert_eq!(h.len(), 43);
    let mut renamed = j.clone();
    renamed.name = "Other".into();
    renamed.entity_id = Some(99);
    renamed.is_suppressed = true;
    renamed.is_visible = false;
    renamed.dofs[0].current_value = 1.0;
    renamed.component1_joint_origin.snap_parameters.raw_t = Some(9.0);
    renamed.component1_joint_origin.transform[3] = 5.0;
    assert_eq!(joint_hash(&renamed), h);
    let mut swapped = j.clone();
    std::mem::swap(
        &mut swapped.component1_joint_origin,
        &mut swapped.component2_joint_origin,
    );
    swapped.occurrences.swap(0, 1);
    assert_eq!(joint_hash(&swapped), h);
    let mut moved = j.clone();
    moved.alignment.offset_x = 2.0;
    assert_ne!(joint_hash(&moved), h);
    let mut bad = j.clone();
    bad.dofs[0].current_value = f64::NAN;
    assert_eq!(joint_hash(&bad), "");
    let mut bad = j;
    bad.component2_joint_origin.transform[0] = f64::INFINITY;
    assert_eq!(joint_hash(&bad), "");
}

#[test]
fn rigid_group_joints_hash_a_small_ordered_payload() {
    let mut j = joint();
    j.motion_type = MotionType::RigidGroup;
    j.components = ["c1".into(), "c2".into()];
    assert_eq!(
        joint_hash(&j),
        "eJayN6PsA-Ukd2-fDwP5yuoqQ93k9Cf3HwiyxY5a8RQ"
    );
}

#[test]
fn constraint_hash_is_side_independent_and_checks_offsets() {
    let c = constraint(
        RelationshipType::Align,
        geom(GeomType::Face, "f2"),
        geom(GeomType::Face, "f1"),
    );
    let h = constraint_hash(&c);
    assert_eq!(h.len(), 43);
    let mut swapped = c.clone();
    std::mem::swap(
        &mut swapped.component1_geometry1,
        &mut swapped.component2_geometry1,
    );
    swapped.occurrences.swap(0, 1);
    swapped.is_suppressed = true;
    assert_eq!(constraint_hash(&swapped), h);
    let mut bad = c;
    bad.offset.max = Some(f64::NAN);
    assert_eq!(constraint_hash(&bad), "");
}

#[test]
fn empty_geometry_on_side_one_sorts_last() {
    let empty_first = constraint(
        RelationshipType::Align,
        Geometry::default(),
        geom(GeomType::Face, "f"),
    );
    let empty_second = constraint(
        RelationshipType::Align,
        geom(GeomType::Face, "f"),
        Geometry {
            sequence_id: Some(4),
            body_tag: Some("b1".into()),
            ..Geometry::default()
        },
    );
    let mut flipped = empty_first.clone();
    flipped.component1_geometry1 = empty_second.component1_geometry1.clone();
    flipped.component2_geometry1 = empty_second.component2_geometry1.clone();
    flipped.occurrences.swap(0, 1);
    assert_eq!(constraint_hash(&empty_first), constraint_hash(&flipped));
}

#[test]
fn relationship_hash_orders_constraints_and_skips_suppressed() {
    let member = |t: &str, s: &str, h: &str, suppressed| ConstraintMember {
        type_name: t.into(),
        sub_type_name: s.into(),
        hash: h.into(),
        suppressed,
    };
    let relations = vec![
        Relation {
            constraint_hashes: vec![
                member("Center", "LineLine", "x", false),
                member("Align", "PlanePlane", "y", false),
                member("Align", "PlanePlane", "w", true),
            ],
            joint_hashes: vec![
                ("j1".into(), false),
                ("j2".into(), true),
                ("j3".into(), false),
            ],
            ..Default::default()
        },
        Relation::default(),
        Relation {
            joint_hashes: vec![("j4".into(), true)],
            ..Default::default()
        },
    ];
    assert_eq!(
        relationship_hash(&relations),
        "XVf-So5eur1bolYk18tSW85iyMTVrpXi4Cc09PunBRQ"
    );
    let failed = vec![Relation {
        joint_hashes: vec![(String::new(), false)],
        ..Default::default()
    }];
    assert_eq!(relationship_hash(&failed), "");
}

#[test]
fn pairs_are_keyed_and_ordered_byte_wise() {
    let s = |a: &str, b: &str| [a.to_string(), b.to_string()];
    let joints = [s("b", "a"), s("a", "c"), s("", "a"), s("a", "b")];
    let constraints = [s("c", "a"), s("a", "b")];
    let groups = group_pairs(&joints, &constraints);
    let keys: Vec<&str> = groups.iter().map(|g| g.key.as_str()).collect();
    assert_eq!(keys, ["a|b", "a|c"]);
    assert_eq!(groups[0].joints, [0, 3]);
    assert_eq!(groups[0].constraints, [1]);
    assert_eq!(groups[0].occurrences, s("a", "b"));
    assert_eq!(groups[1].occurrences, s("c", "a"));
    let only_joints = group_pairs(&[s("z", "y")], &[]);
    assert_eq!(only_joints[0].key, "y|z");
    assert_eq!(only_joints[0].occurrences, s("z", "y"));
}

fn document() -> AssemblyRelationships {
    AssemblyRelationships {
        source_component: "root".into(),
        components_instances: vec![ComponentInstances {
            component: "root".into(),
            component_instances: vec![ComponentInstance {
                instance: "self".into(),
                occurrence_index: "0".into(),
                occurrence_path: Vec::new(),
                transform: IDENTITY,
            }],
        }],
        constraints: Vec::new(),
        joints: Vec::new(),
        motion_links: Vec::new(),
        relationships: vec![RelationshipEntry::default()],
        relationship_metadata: Vec::new(),
    }
}

#[test]
fn empty_document_is_written_compact_and_exact() {
    let text = String::from_utf8(document().to_bytes()).unwrap();
    assert_eq!(
        text,
        concat!(
            r#"{"source_component":"root","components_instances":[{"component":"root","#,
            r#""component_instances":[{"instance":"self","occurrence_index":"0","#,
            r#""occurrence_path":[],"transform":[1.0,0.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,0.0,"#,
            r#"1.0,0.0,0.0,0.0,0.0,1.0]}]}],"units":{"angle_unit":"radian","#,
            r#""length_unit":"centimeter"},"motion_links":[],"relationships":[{}],"#,
            r#""relationship_metadata":[]}"#
        )
    );
}

#[test]
fn constraints_come_before_joints_and_metadata_is_sorted() {
    let mut doc = document();
    doc.joints.push(joint());
    doc.constraints.push(constraint(
        RelationshipType::Align,
        geom(GeomType::Face, "f1"),
        geom(GeomType::Face, "f2"),
    ));
    doc.relationships = vec![RelationshipEntry {
        constraints: vec![
            RelationshipConstraint::Single("0".into()),
            RelationshipConstraint::Set(ConstraintSet {
                name: "S".into(),
                display_name: "S".into(),
                entity_id: Some(3),
                constraint_ids: vec![String::new()],
            }),
        ],
        joint_ids: vec!["0".into()],
    }];
    doc.relationship_metadata.push(RelationshipMetadata {
        occurrences: ["occA".into(), "occB".into()],
        component2_xform_in_component1: None,
        relations: vec![Relation {
            constraint_ids: vec!["0".into()],
            joint_ids: vec!["0".into()],
            constraint_hashes: vec![ConstraintMember::of(&doc.constraints[0])],
            joint_hashes: vec![(joint_hash(&doc.joints[0]), false)],
        }],
        relative_motion: RelativeMotion {
            diagnostics: Vec::new(),
            dof_count: 1,
            freedoms: vec![Freedom {
                direction: [0.0, 0.0, 1.0],
                kind: "rotation",
                origin: [0.0; 3],
                pitch: 0.0,
            }],
            is_accurate: true,
            max_residual: None,
            solve_state: Some("consistent"),
            status: "solved",
            twist_basis: vec![[0.0, 0.0, 1.0, 0.0, 0.0, 0.0]],
        },
    });
    let v = doc.json();
    assert_eq!(
        keys(&v),
        [
            "source_component",
            "components_instances",
            "units",
            "constraints",
            "joints",
            "motion_links",
            "relationships",
            "relationship_metadata"
        ]
    );
    assert_eq!(
        get(&v, "relationships").dump(),
        concat!(
            r#"[{"constraints":[{"constraint_id":"0"},{"constraints":[{"constraint_id":""}],"#,
            r#""display_name":"S","entity_id":3,"name":"S"}],"joints":[{"joint_id":"0"}]}]"#
        )
    );
    let meta = &get(&v, "relationship_metadata");
    let Json::Array(items) = meta else { panic!() };
    assert_eq!(
        keys(&items[0]),
        ["component_pair_relationship", "occurrences"]
    );
    let pair = get(&items[0], "component_pair_relationship");
    assert_eq!(
        keys(pair),
        [
            "component2_xform_in_component1",
            "relations",
            "relationship_hash",
            "relative_motion"
        ]
    );
    assert_eq!(get(pair, "component2_xform_in_component1"), &Json::Null);
    assert_eq!(
        get(pair, "relations").dump(),
        r#"[{"constraints_set":{"constraints":[{"constraint_id":"0"}]},"joints":[{"joint_id":"0"}]}]"#
    );
    let motion = get(pair, "relative_motion");
    assert_eq!(
        keys(motion),
        [
            "diagnostics",
            "dof_count",
            "freedoms",
            "geometry_frame",
            "is_accurate",
            "max_residual",
            "solve_state",
            "status",
            "twist_basis"
        ]
    );
    assert_eq!(
        get(motion, "geometry_frame").dump(),
        r#""component1_local""#
    );
    let Json::Str(h) = get(pair, "relationship_hash") else {
        panic!()
    };
    assert_eq!(h.len(), 43);
}

#[test]
fn motion_links_keep_their_written_order() {
    let link = MotionLink {
        name: "L".into(),
        entity_id: None,
        joint1_id: "0".into(),
        joint2_id: "1".into(),
        dof1_type: "Rotate".into(),
        dof2_type: "Translate".into(),
        relation_type: "Gear".into(),
        value1: 1.0,
        value2: 2.0,
        offset: 0.0,
        reverse: true,
        is_suppressed: false,
    };
    assert_eq!(
        link.json().dump(),
        concat!(
            r#"{"name":"L","entity_id":null,"joint1_id":"0","joint2_id":"1","#,
            r#""dof1_type":"Rotate","dof2_type":"Translate","relation_type":"Gear","#,
            r#""value1":1.0,"value2":2.0,"offset":0.0,"reverse":true,"is_suppressed":false}"#
        )
    );
}

fn scratch(name: &str) -> PathBuf {
    let base = std::env::var_os("CARGO_TARGET_TMPDIR")
        .map(PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);
    base.join(format!("cw-pim-export-{name}-{}", std::process::id()))
}

#[test]
fn export_refusals() {
    let t = Path::new("unused");
    assert_eq!(
        export_active_document(ActiveDocument::None, None, t),
        Err(ExportError::NoActiveDocument)
    );
    assert_eq!(
        export_active_document(ActiveDocument::NotADesign, None, t),
        Err(ExportError::NoDesign)
    );
    let doc = ActiveDocument::Design {
        display_name: "P.f3d",
        root_component_id: "R",
        relationships: None,
        extraction_issues: &[],
    };
    assert_eq!(
        export_active_document(doc, None, t),
        Err(ExportError::NoRootComponent)
    );
}

/// The export has no entitlement or user-class gate: a single-part design with a root
/// component exports for anyone, and the only refusals are the document ones above.
#[test]
fn export_is_open_to_every_user() {
    let dir = scratch("open");
    let data = document();
    let doc = ActiveDocument::Design {
        display_name: "Part.f3d",
        root_component_id: "R",
        relationships: Some(&data),
        extraction_issues: &[],
    };
    let outcome = export_active_document(doc, None, &dir).unwrap();
    assert_eq!(outcome.path, default_export_path(&dir, "Part_R"));
    assert_eq!(std::fs::read(&outcome.path).unwrap(), data.to_bytes());
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn export_writes_the_given_and_the_default_path() {
    let dir = scratch("write");
    let data = document();
    let explicit = dir.join("new/folder/out.json");
    let issues = vec!["occurrence transform missing".to_string()];
    let doc = ActiveDocument::Design {
        display_name: "Gearbox.f3d",
        root_component_id: "R1",
        relationships: Some(&data),
        extraction_issues: &issues,
    };
    let written = export_active_document(doc.clone(), Some(&explicit), &dir).unwrap();
    assert_eq!(written.path, explicit);
    assert!(written.partial);
    assert_eq!(std::fs::read(&explicit).unwrap(), data.to_bytes());
    let doc = ActiveDocument::Design {
        display_name: "Gearbox.f3d",
        root_component_id: "R1",
        relationships: Some(&data),
        extraction_issues: &[],
    };
    let default = export_active_document(doc.clone(), None, &dir).unwrap();
    assert_eq!(default.path, default_export_path(&dir, "Gearbox_R1"));
    assert!(!default.partial);
    assert!(default.path.exists());

    let blocker = dir.join("file");
    std::fs::write(&blocker, b"x").unwrap();
    let under_file = blocker.join("sub/out.json");
    assert_eq!(
        export_active_document(doc.clone(), Some(&under_file), &dir),
        Err(ExportError::CreateFolder(blocker.join("sub")))
    );
    let onto_folder = dir.join("new");
    assert_eq!(
        export_active_document(doc, Some(&onto_folder), &dir),
        Err(ExportError::Write(Vec::new()))
    );
    std::fs::remove_dir_all(&dir).unwrap();
}
